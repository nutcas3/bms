//! ISO 14229 (UDS) diagnostic server core, service-dispatch level.
//! Transport lives in `isotp`; this module turns reassembled request
//! payloads into response payloads. Service formats and negative response
//! codes are cross-checked against mature open implementations
//! (udsoncan) — they are functional protocol facts.
//!
//! Implemented service subset, chosen for a BMS diagnostic endpoint:
//! - 0x10 DiagnosticSessionControl (default/extended/programming)
//! - 0x11 ECUReset (hard reset — backend hook, bootloader re-entry)
//! - 0x31 RoutineControl (image-verify routine, programming session)
//! - 0x34/0x36/0x37 RequestDownload/TransferData/RequestTransferExit
//!   (firmware update pipeline, programming session)
//! - 0x3E TesterPresent (session keepalive)
//! - 0x22 ReadDataByIdentifier (backend-provided data identifiers)
//! - 0x19 ReadDTCInformation (count/list by status mask, supported DTCs)
//! - 0x14 ClearDiagnosticInformation (all-DTC group only)
//! - 0x85 ControlDTCSetting (requires extended session)
//!
//! Negative response codes used: 0x10 generalReject, 0x11 serviceNot-
//! Supported, 0x12 subFunctionNotSupported, 0x13 incorrectMessageLength-
//! OrInvalidFormat, 0x22 conditionsNotCorrect, 0x24 requestSequenceError,
//! 0x31 requestOutOfRange, 0x72 generalProgrammingFailure.

/// S3 server timeout: without tester present the server drops back to
/// the default session, per ISO 14229.
pub const S3_TIMEOUT_MS: u64 = 5_000;

/// P2/P2* timing advertised in session-control responses: P2 = 50 ms,
/// P2* = 5000 ms in 10 ms units.
pub const P2_MS: u16 = 50;
pub const P2_STAR_10MS: u16 = 500;

pub mod nrc {
    pub const GENERAL_REJECT: u8 = 0x10;
    pub const SERVICE_NOT_SUPPORTED: u8 = 0x11;
    pub const SUBFUNCTION_NOT_SUPPORTED: u8 = 0x12;
    pub const INCORRECT_LENGTH: u8 = 0x13;
    pub const CONDITIONS_NOT_CORRECT: u8 = 0x22;
    pub const REQUEST_SEQUENCE_ERROR: u8 = 0x24;
    pub const REQUEST_OUT_OF_RANGE: u8 = 0x31;
    pub const GENERAL_PROGRAMMING_FAILURE: u8 = 0x72;
}

/// DTC format identifier reported in count responses: ISO 14229-1 format
/// (two-byte DTC plus failure-type byte, we emit zero FTB since the
/// project-internal code space does not subdivide failure types).
pub const DTC_FORMAT_ISO14229: u8 = 0x01;

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum Session {
    Default,
    Extended,
    Programming,
}

/// Backend bridge into the host application: data identifiers, DTC store
/// access, and clearing. Implemented by firmware/simulation glue over the
/// engine's diagnostic log; the UDS layer itself stays platform-free.
pub trait DiagBackend {
    /// Writes the DID payload into buf, returning the length written, or
    /// None when the identifier is unsupported.
    fn read_did(&mut self, did: u16, buf: &mut [u8]) -> Option<usize>;
    /// Appends 4-byte records (3-byte DTC + status byte) for every stored
    /// DTC whose status byte shares any bit with `mask`. Returns bytes
    /// written. A mask of 0xFF matches everything stored.
    fn write_dtcs_by_mask(&mut self, mask: u8, out: &mut [u8]) -> usize;
    /// Count of stored DTC records matching the mask.
    fn dtc_count_by_mask(&mut self, mask: u8) -> u16;
    /// The status-availability mask: which status bits this server can
    /// possibly report. Used in the positive response headers.
    fn status_availability_mask(&mut self) -> u8;
    /// Clears all diagnostic trouble codes and freeze frames.
    fn clear_dtcs(&mut self);

    /// Hard-reset request (ECUReset 0x11). Default refusal: the engine
    /// backend in the application does not reset itself on demand —
    /// resets into update mode flow through the programming-session
    /// request, which sets the boot flag before resetting.
    fn ecu_reset(&mut self) -> Result<(), u8> {
        Err(nrc::SERVICE_NOT_SUPPORTED)
    }

    /// RequestDownload: total image size. The backend erases metadata
    /// first, then the application region, then arms the transfer machine.
    /// Default refusal — backends without flash write access reject.
    fn request_download(&mut self, _size: u32) -> Result<(), u8> {
        Err(nrc::SERVICE_NOT_SUPPORTED)
    }

    /// TransferData: one block with its ISO sequence counter.
    fn transfer_data(&mut self, _block_counter: u8, _data: &[u8]) -> Result<(), u8> {
        Err(nrc::SERVICE_NOT_SUPPORTED)
    }

    /// RequestTransferExit: finalize the transfer.
    fn transfer_exit(&mut self) -> Result<(), u8> {
        Err(nrc::SERVICE_NOT_SUPPORTED)
    }

    /// RoutineControl: start/stop/requestResults on a routine ID. The
    /// verify-image routine (0xFF00) recomputes the flash CRC and writes
    /// the metadata record — magic last — on match.
    fn routine_control(
        &mut self,
        _sub: u8,
        _routine: u16,
        _data: &[u8],
        _out: &mut [u8],
    ) -> Result<usize, u8> {
        Err(nrc::SERVICE_NOT_SUPPORTED)
    }
}

pub struct UdsServer {
    session: Session,
    last_tester_activity_ms: u64,
    dtc_setting_on: bool,
}

impl Default for UdsServer {
    fn default() -> Self {
        Self::new()
    }
}

impl UdsServer {
    pub fn new() -> Self {
        Self {
            session: Session::Default,
            last_tester_activity_ms: 0,
            dtc_setting_on: true,
        }
    }

    pub fn session(&self) -> Session {
        self.session
    }

    pub fn dtc_setting_on(&self) -> bool {
        self.dtc_setting_on
    }

    /// Periodic timeout maintenance: S3 session fallback.
    pub fn poll(&mut self, now_ms: u64) {
        if self.session != Session::Default
            && now_ms.saturating_sub(self.last_tester_activity_ms) >= S3_TIMEOUT_MS
        {
            self.session = Session::Default;
        }
    }

    /// Dispatches one request payload, writing the response payload into
    /// `resp` and returning its length. Returns 0 when the response is
    /// suppressed (suppressPosRspMsgIndicationBit) — bit 7 of the
    /// subfunction byte suppresses positive but never negative responses.
    pub fn handle_request<B: DiagBackend>(
        &mut self,
        req: &[u8],
        backend: &mut B,
        now_ms: u64,
        resp: &mut [u8],
    ) -> usize {
        if req.is_empty() {
            return 0;
        }
        self.last_tester_activity_ms = now_ms;
        let sid = req[0];
        match sid {
            0x10 => self.session_control(req, resp),
            0x3E => self.tester_present(req, resp),
            0x22 => self.read_data_by_identifier(req, backend, resp),
            0x19 => self.read_dtc_information(req, backend, resp),
            0x14 => self.clear_diagnostic_information(req, backend, resp),
            0x85 => self.control_dtc_setting(req, resp),
            0x11 => self.ecu_reset(req, backend, resp),
            0x31 => self.routine_control(req, backend, resp),
            0x34 => self.request_download(req, backend, resp),
            0x36 => self.transfer_data(req, backend, resp),
            0x37 => self.transfer_exit(req, backend, resp),
            _ => negative(resp, sid, nrc::SERVICE_NOT_SUPPORTED),
        }
    }

    fn session_control(&mut self, req: &[u8], resp: &mut [u8]) -> usize {
        if req.len() != 2 {
            return negative(resp, 0x10, nrc::INCORRECT_LENGTH);
        }
        let suppress = req[1] & 0x80 != 0;
        let sub = req[1] & 0x7F;
        self.session = match sub {
            0x01 => Session::Default,
            0x02 => Session::Programming,
            0x03 => Session::Extended,
            // The safety-system session is meaningless for this endpoint.
            _ => return negative(resp, 0x10, nrc::SUBFUNCTION_NOT_SUPPORTED),
        };
        if suppress {
            return 0;
        }
        if resp.len() < 6 {
            return 0;
        }
        resp[0] = 0x50;
        resp[1] = sub;
        resp[2..4].copy_from_slice(&P2_MS.to_be_bytes());
        resp[4..6].copy_from_slice(&P2_STAR_10MS.to_be_bytes());
        6
    }

    fn tester_present(&mut self, req: &[u8], resp: &mut [u8]) -> usize {
        if req.len() != 2 {
            return negative(resp, 0x3E, nrc::INCORRECT_LENGTH);
        }
        let suppress = req[1] & 0x80 != 0;
        if req[1] & 0x7F != 0 {
            return negative(resp, 0x3E, nrc::SUBFUNCTION_NOT_SUPPORTED);
        }
        if suppress {
            return 0;
        }
        resp[0] = 0x7E;
        resp[1] = 0x00;
        2
    }

    fn read_data_by_identifier<B: DiagBackend>(
        &mut self,
        req: &[u8],
        backend: &mut B,
        resp: &mut [u8],
    ) -> usize {
        // One or more 2-byte DIDs: length after SID must be even and >= 2.
        let did_bytes = &req[1..];
        if did_bytes.is_empty() || !did_bytes.len().is_multiple_of(2) {
            return negative(resp, 0x22, nrc::INCORRECT_LENGTH);
        }
        let mut written = 1usize;
        resp[0] = 0x62;
        for pair in did_bytes.as_chunks::<2>().0 {
            let did = u16::from_be_bytes([pair[0], pair[1]]);
            let Some(data_len) = backend.read_did(did, &mut resp[written + 2..]) else {
                return negative(resp, 0x22, nrc::REQUEST_OUT_OF_RANGE);
            };
            resp[written] = pair[0];
            resp[written + 1] = pair[1];
            written += 2 + data_len;
        }
        written
    }

    fn read_dtc_information<B: DiagBackend>(
        &mut self,
        req: &[u8],
        backend: &mut B,
        resp: &mut [u8],
    ) -> usize {
        if req.len() < 2 {
            return negative(resp, 0x19, nrc::INCORRECT_LENGTH);
        }
        let sub = req[1];
        match sub {
            // reportNumberOfDTCByStatusMask
            0x01 => {
                if req.len() != 3 {
                    return negative(resp, 0x19, nrc::INCORRECT_LENGTH);
                }
                let mask = req[2];
                let count = backend.dtc_count_by_mask(mask);
                if resp.len() < 6 {
                    return 0;
                }
                resp[0] = 0x59;
                resp[1] = 0x01;
                resp[2] = backend.status_availability_mask();
                resp[3] = DTC_FORMAT_ISO14229;
                resp[4..6].copy_from_slice(&count.to_be_bytes());
                6
            }
            // reportDTCByStatusMask / reportSupportedDTCs: record lists.
            0x02 | 0x0A => {
                let mask = if sub == 0x02 {
                    if req.len() != 3 {
                        return negative(resp, 0x19, nrc::INCORRECT_LENGTH);
                    }
                    req[2]
                } else {
                    if req.len() != 2 {
                        return negative(resp, 0x19, nrc::INCORRECT_LENGTH);
                    }
                    0xFF
                };
                resp[0] = 0x59;
                resp[1] = sub;
                resp[2] = backend.status_availability_mask();
                let written = backend.write_dtcs_by_mask(mask, &mut resp[3..]);
                3 + written
            }
            _ => negative(resp, 0x19, nrc::SUBFUNCTION_NOT_SUPPORTED),
        }
    }

    fn clear_diagnostic_information<B: DiagBackend>(
        &mut self,
        req: &[u8],
        backend: &mut B,
        resp: &mut [u8],
    ) -> usize {
        if req.len() != 4 {
            return negative(resp, 0x14, nrc::INCORRECT_LENGTH);
        }
        if self.session != Session::Extended {
            return negative(resp, 0x14, nrc::CONDITIONS_NOT_CORRECT);
        }
        // Only the all-groups value is meaningful for this store.
        if req[1] != 0xFF || req[2] != 0xFF || req[3] != 0xFF {
            return negative(resp, 0x14, nrc::REQUEST_OUT_OF_RANGE);
        }
        backend.clear_dtcs();
        resp[0] = 0x54;
        1
    }

    fn control_dtc_setting(&mut self, req: &[u8], resp: &mut [u8]) -> usize {
        if req.len() != 2 {
            return negative(resp, 0x85, nrc::INCORRECT_LENGTH);
        }
        if self.session != Session::Extended {
            return negative(resp, 0x85, nrc::CONDITIONS_NOT_CORRECT);
        }
        let suppress = req[1] & 0x80 != 0;
        match req[1] & 0x7F {
            0x01 => self.dtc_setting_on = true,
            0x02 => self.dtc_setting_on = false,
            _ => return negative(resp, 0x85, nrc::SUBFUNCTION_NOT_SUPPORTED),
        }
        if suppress {
            return 0;
        }
        resp[0] = 0xC5;
        resp[1] = req[1] & 0x7F;
        2
    }

    /// ECUReset 0x11: hard reset only (0x01). The positive response is
    /// emitted before the backend acts — the reset itself prevents any
    /// later response, per ISO sequencing guidance.
    fn ecu_reset<B: DiagBackend>(&mut self, req: &[u8], backend: &mut B, resp: &mut [u8]) -> usize {
        if req.len() != 2 {
            return negative(resp, 0x11, nrc::INCORRECT_LENGTH);
        }
        let suppress = req[1] & 0x80 != 0;
        if req[1] & 0x7F != 0x01 {
            return negative(resp, 0x11, nrc::SUBFUNCTION_NOT_SUPPORTED);
        }
        match backend.ecu_reset() {
            Ok(()) => {
                if suppress {
                    0
                } else {
                    resp[0] = 0x51;
                    resp[1] = 0x01;
                    2
                }
            }
            Err(code) => negative(resp, 0x11, code),
        }
    }

    /// RequestDownload 0x34, simplified automotive-bootloader format:
    /// dataFormatIdentifier 0x00 (uncompressed/unencrypted), then the
    /// memory size as a 4-byte big-endian value. The address is implicit:
    /// this endpoint owns exactly one updatable region.
    fn request_download<B: DiagBackend>(
        &mut self,
        req: &[u8],
        backend: &mut B,
        resp: &mut [u8],
    ) -> usize {
        if req.len() != 7 {
            return negative(resp, 0x34, nrc::INCORRECT_LENGTH);
        }
        if self.session != Session::Programming {
            return negative(resp, 0x34, nrc::CONDITIONS_NOT_CORRECT);
        }
        if req[1] != 0x00 {
            // Compression/encryption unsupported.
            return negative(resp, 0x34, nrc::REQUEST_OUT_OF_RANGE);
        }
        let size = u32::from_be_bytes([req[3], req[4], req[5], req[6]]);
        match backend.request_download(size) {
            Ok(()) => {
                // Positive response: lengthFormatIdentifier 0x20 (2-byte
                // maxNumberOfBlockLength) then the value. Blocks are
                // bounded by the ISO-TP reassembly buffer; cap below it
                // to keep the response honest.
                resp[0] = 0x74;
                resp[1] = 0x20;
                let max_block = (crate::isotp::MAX_PAYLOAD - 2) as u16;
                resp[2..4].copy_from_slice(&max_block.to_be_bytes());
                4
            }
            Err(code) => negative(resp, 0x34, code),
        }
    }

    /// TransferData 0x36: block sequence counter plus payload bytes.
    fn transfer_data<B: DiagBackend>(
        &mut self,
        req: &[u8],
        backend: &mut B,
        resp: &mut [u8],
    ) -> usize {
        if req.len() < 3 {
            return negative(resp, 0x36, nrc::INCORRECT_LENGTH);
        }
        if self.session != Session::Programming {
            return negative(resp, 0x36, nrc::CONDITIONS_NOT_CORRECT);
        }
        let counter = req[1];
        match backend.transfer_data(counter, &req[2..]) {
            Ok(()) => {
                resp[0] = 0x76;
                resp[1] = counter;
                2
            }
            Err(code) => negative(resp, 0x36, code),
        }
    }

    /// RequestTransferExit 0x37: no parameters.
    fn transfer_exit<B: DiagBackend>(
        &mut self,
        req: &[u8],
        backend: &mut B,
        resp: &mut [u8],
    ) -> usize {
        if req.len() != 1 {
            return negative(resp, 0x37, nrc::INCORRECT_LENGTH);
        }
        if self.session != Session::Programming {
            return negative(resp, 0x37, nrc::CONDITIONS_NOT_CORRECT);
        }
        match backend.transfer_exit() {
            Ok(()) => {
                resp[0] = 0x77;
                1
            }
            Err(code) => negative(resp, 0x37, code),
        }
    }

    /// RoutineControl 0x31: start/stop/requestResults on a 2-byte routine
    /// identifier. The image-verify routine is backend-owned.
    fn routine_control<B: DiagBackend>(
        &mut self,
        req: &[u8],
        backend: &mut B,
        resp: &mut [u8],
    ) -> usize {
        if req.len() < 4 {
            return negative(resp, 0x31, nrc::INCORRECT_LENGTH);
        }
        if self.session != Session::Programming {
            return negative(resp, 0x31, nrc::CONDITIONS_NOT_CORRECT);
        }
        let sub = req[1];
        if !(0x01..=0x03).contains(&sub) {
            return negative(resp, 0x31, nrc::SUBFUNCTION_NOT_SUPPORTED);
        }
        let routine = u16::from_be_bytes([req[2], req[3]]);
        match backend.routine_control(sub, routine, &req[4..], &mut resp[4..]) {
            Ok(out_len) => {
                resp[0] = 0x71;
                resp[1] = sub;
                resp[2] = req[2];
                resp[3] = req[3];
                4 + out_len
            }
            Err(code) => negative(resp, 0x31, code),
        }
    }
}

fn negative(resp: &mut [u8], sid: u8, code: u8) -> usize {
    if resp.len() < 3 {
        return 0;
    }
    resp[0] = 0x7F;
    resp[1] = sid;
    resp[2] = code;
    3
}
