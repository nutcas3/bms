//! ISO 14229 (UDS) diagnostic server core, service-dispatch level.
//! Transport lives in `isotp`; this module turns reassembled request
//! payloads into response payloads. Service formats and negative response
//! codes are cross-checked against mature open implementations
//! (udsoncan) — they are functional protocol facts.
//!
//! Implemented service subset, chosen for a BMS diagnostic endpoint:
//! - 0x10 DiagnosticSessionControl (default/extended; programming and
//!   safety-system sessions rejected as unsupported for now)
//! - 0x3E TesterPresent (session keepalive)
//! - 0x22 ReadDataByIdentifier (backend-provided data identifiers)
//! - 0x19 ReadDTCInformation (count/list by status mask, supported DTCs)
//! - 0x14 ClearDiagnosticInformation (all-DTC group only)
//! - 0x85 ControlDTCSetting (requires extended session)
//!
//! Negative response codes used: 0x10 generalReject, 0x11 serviceNot-
//! Supported, 0x12 subFunctionNotSupported, 0x13 incorrectMessageLength-
//! OrInvalidFormat, 0x22 conditionsNotCorrect, 0x31 requestOutOfRange.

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
    pub const REQUEST_OUT_OF_RANGE: u8 = 0x31;
}

/// DTC format identifier reported in count responses: ISO 14229-1 format
/// (two-byte DTC plus failure-type byte, we emit zero FTB since the
/// project-internal code space does not subdivide failure types).
pub const DTC_FORMAT_ISO14229: u8 = 0x01;

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum Session {
    Default,
    Extended,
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
            0x03 => Session::Extended,
            // Programming/safety sessions exist in the standard but are
            // meaningless for this endpoint until OTA exists.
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
