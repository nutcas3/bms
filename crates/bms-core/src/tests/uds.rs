use super::*;
use crate::isotp::{CanFrame, Event, IsoTp, MAX_PAYLOAD, TRANSFER_TIMEOUT_MS};
use crate::uds::{self, DiagBackend, Session, UdsServer};
use std::vec;
use std::vec::Vec;

// ---------- ISO-TP transport tests ----------

fn can_frame(id: u32, data: &[u8]) -> CanFrame {
    CanFrame::new(id, data)
}

/// Collects consecutive frames by polling until no more are emitted.
fn drain_tx(tp: &mut IsoTp, now: u64) -> Vec<CanFrame> {
    let mut out = Vec::new();
    let mut t = now;
    for _ in 0..64 {
        let o = tp.poll(t);
        if let Some(f) = o.frame {
            out.push(f);
            t += 1; // STmin pacing advance
        } else {
            break;
        }
    }
    out
}

#[test]
fn isotp_single_frame_round_trip() {
    let mut server = IsoTp::new(0x700, 0x708);
    let o = server.on_frame(&can_frame(0x700, &[0x03, 0x22, 0xF1, 0x90]), 0);
    assert_eq!(o.event, Some(Event::RxComplete));
    assert_eq!(server.rx_payload(), &[0x22, 0xF1, 0x90]);
}

#[test]
fn isotp_ignores_wrong_id() {
    let mut server = IsoTp::new(0x700, 0x708);
    let o = server.on_frame(&can_frame(0x123, &[0x03, 0x22, 0xF1, 0x90]), 0);
    assert_eq!(o.event, None);
}

#[test]
fn isotp_multiframe_reassembly_emits_flow_control() {
    let mut server = IsoTp::new(0x700, 0x708);
    // 20-byte payload: FF carries 6, then two full CF (7+7=14) — wait, 6+7+7 = 20 exactly.
    let payload: Vec<u8> = (0..20u8).collect();
    let mut ff = vec![0x10, 20u8];
    ff.extend_from_slice(&payload[..6]);
    let o = server.on_frame(&can_frame(0x700, &ff), 0);
    let fc = o.frame.expect("must emit flow control after FF");
    assert_eq!(fc.id, 0x708);
    assert_eq!(fc.data[0] & 0xF0, 0x30);
    assert_eq!(fc.data[0] & 0x0F, 0, "status must be clear-to-send");

    // CF sn=1 with bytes 6..13
    let mut cf1 = vec![0x21];
    cf1.extend_from_slice(&payload[6..13]);
    let o = server.on_frame(&can_frame(0x700, &cf1), 1);
    assert_eq!(o.event, None, "transfer incomplete");
    // CF sn=2 with bytes 13..20
    let mut cf2 = vec![0x22];
    cf2.extend_from_slice(&payload[13..20]);
    let o = server.on_frame(&can_frame(0x700, &cf2), 2);
    assert_eq!(o.event, Some(Event::RxComplete));
    assert_eq!(server.rx_payload(), &payload[..]);
}

#[test]
fn isotp_sequence_error_aborts() {
    let mut server = IsoTp::new(0x700, 0x708);
    let mut ff = vec![0x10, 20];
    ff.extend_from_slice(&[0u8; 6]);
    server.on_frame(&can_frame(0x700, &ff), 0);
    // Wrong sequence number: expected 1, sent 2.
    let mut cf = vec![0x22];
    cf.extend_from_slice(&[0u8; 7]);
    let o = server.on_frame(&can_frame(0x700, &cf), 1);
    assert_eq!(o.event, Some(Event::RxAborted));
}

#[test]
fn isotp_receive_timeout_aborts() {
    let mut server = IsoTp::new(0x700, 0x708);
    let mut ff = vec![0x10, 20];
    ff.extend_from_slice(&[0u8; 6]);
    server.on_frame(&can_frame(0x700, &ff), 0);
    let o = server.poll(TRANSFER_TIMEOUT_MS + 1);
    assert_eq!(o.event, Some(Event::RxAborted));
}

#[test]
fn isotp_single_frame_transmit() {
    let mut server = IsoTp::new(0x700, 0x708);
    assert!(server.start_send(&[0x62, 0xF1, 0x90, 1, 2, 3]));
    let out = drain_tx(&mut server, 0);
    assert_eq!(out.len(), 1);
    assert_eq!(out[0].data[0], 6, "SF length nibble");
    assert_eq!(&out[0].data[1..7], &[0x62, 0xF1, 0x90, 1, 2, 3]);
}

#[test]
fn isotp_multiframe_transmit_waits_for_flow_control() {
    let mut server = IsoTp::new(0x700, 0x708);
    let payload: Vec<u8> = (0..30u8).collect();
    assert!(server.start_send(&payload));
    // First poll emits the FF.
    let o = server.poll(0);
    let ff = o.frame.expect("must emit FF");
    assert_eq!(ff.data[0] & 0xF0, 0x10);
    assert_eq!(
        (((ff.data[0] & 0x0F) as usize) << 8) | ff.data[1] as usize,
        30
    );
    assert_eq!(&ff.data[2..8], &payload[..6]);
    // Without FC no CFs come out.
    assert!(server.poll(1).frame.is_none());
    // Tester sends flow control: CTS, no block limit, no spacing.
    server.on_frame(&can_frame(0x700, &[0x30, 0, 0]), 2);
    // Drain consecutive frames.
    let mut collected = Vec::new();
    for t in 3..40 {
        let o = server.poll(t);
        if let Some(f) = o.frame {
            collected.push(f);
        }
        if o.event == Some(Event::TxComplete) {
            break;
        }
    }
    // 30 bytes total: 6 in FF + 24 in CFs = 3 full CF (21) + 1 CF of 3.
    assert_eq!(collected.len(), 4);
    assert_eq!(collected[0].data[0], 0x21, "first CF sequence number 1");
    let mut reassembled: Vec<u8> = payload[..6].to_vec();
    for cf in &collected {
        let len = (cf.len - 1) as usize;
        reassembled.extend_from_slice(&cf.data[1..1 + len]);
    }
    assert_eq!(reassembled, payload);
}

#[test]
fn isotp_tx_aborts_on_fc_timeout() {
    let mut server = IsoTp::new(0x700, 0x708);
    let payload: Vec<u8> = (0..30u8).collect();
    assert!(server.start_send(&payload));
    server.poll(0);
    let o = server.poll(TRANSFER_TIMEOUT_MS + 1);
    assert_eq!(o.event, Some(Event::TxAborted));
}

#[test]
fn isotp_tx_aborts_on_overflow_flow_control() {
    let mut server = IsoTp::new(0x700, 0x708);
    let payload: Vec<u8> = (0..30u8).collect();
    assert!(server.start_send(&payload));
    server.poll(0);
    let o = server.on_frame(&can_frame(0x700, &[0x32, 0, 0]), 1);
    assert_eq!(o.event, Some(Event::TxAborted));
}

#[test]
fn isotp_max_payload_boundary() {
    let mut server = IsoTp::new(0x700, 0x708);
    let payload = vec![0xAA; MAX_PAYLOAD];
    assert!(server.start_send(&payload));
    assert!(!server.start_send(&payload), "busy must reject new send");
    let oversized = vec![0u8; MAX_PAYLOAD + 1];
    let mut server2 = IsoTp::new(0x700, 0x708);
    assert!(!server2.start_send(&oversized), "oversized must reject");
}

// ---------- UDS service dispatch tests ----------

struct MockBackend {
    did_data: &'static [u8],
    dtc_records: Vec<u8>,
    cleared: bool,
}

impl MockBackend {
    fn new() -> Self {
        // Two DTC records: code 0x0001 status 0x09, code 0x0002 status 0x08.
        Self {
            did_data: &[1, 2, 3, 4],
            dtc_records: vec![0x00, 0x01, 0x00, 0x09, 0x00, 0x02, 0x00, 0x08],
            cleared: false,
        }
    }
}

impl DiagBackend for MockBackend {
    fn read_did(&mut self, did: u16, buf: &mut [u8]) -> Option<usize> {
        if did != 0xF200 {
            return None;
        }
        buf[..self.did_data.len()].copy_from_slice(self.did_data);
        Some(self.did_data.len())
    }

    fn write_dtcs_by_mask(&mut self, mask: u8, out: &mut [u8]) -> usize {
        let mut written = 0;
        for record in self.dtc_records.as_chunks::<4>().0 {
            if record[3] & mask != 0 {
                out[written..written + 4].copy_from_slice(record);
                written += 4;
            }
        }
        written
    }

    fn dtc_count_by_mask(&mut self, mask: u8) -> u16 {
        self.dtc_records
            .as_chunks::<4>()
            .0
            .iter()
            .filter(|r| r[3] & mask != 0)
            .count() as u16
    }

    fn status_availability_mask(&mut self) -> u8 {
        0x2F
    }

    fn clear_dtcs(&mut self) {
        self.cleared = true;
        self.dtc_records.clear();
    }
}

fn handle(server: &mut UdsServer, req: &[u8], backend: &mut MockBackend) -> Vec<u8> {
    let mut resp = [0u8; 256];
    let len = server.handle_request(req, backend, 1_000, &mut resp);
    resp[..len].to_vec()
}

#[test]
fn uds_session_control_extended_then_default() {
    let mut server = UdsServer::new();
    let mut backend = MockBackend::new();
    let resp = handle(&mut server, &[0x10, 0x03], &mut backend);
    assert_eq!(resp[0], 0x50);
    assert_eq!(resp[1], 0x03);
    assert_eq!(server.session(), Session::Extended);
    // Timing parameters: P2 = 50 ms, P2* = 500 units of 10 ms.
    assert_eq!(&resp[2..4], &50u16.to_be_bytes());
    assert_eq!(&resp[4..6], &500u16.to_be_bytes());

    let resp = handle(&mut server, &[0x10, 0x01], &mut backend);
    assert_eq!(resp[0], 0x50);
    assert_eq!(server.session(), Session::Default);
}

#[test]
fn uds_session_control_accepts_programming_session() {
    // Programming sessions are the entry point of the firmware-update
    // pipeline (item 5x-e); the safety-system session remains unsupported.
    let mut server = UdsServer::new();
    let mut backend = MockBackend::new();
    let resp = handle(&mut server, &[0x10, 0x02], &mut backend);
    assert_eq!(&resp[..2], &[0x50, 0x02]);
    assert_eq!(server.session(), Session::Programming);
    let resp = handle(&mut server, &[0x10, 0x04], &mut backend);
    assert_eq!(resp, &[0x7F, 0x10, uds::nrc::SUBFUNCTION_NOT_SUPPORTED]);
}

#[test]
fn uds_suppress_bit_silences_positive_response() {
    let mut server = UdsServer::new();
    let mut backend = MockBackend::new();
    let resp = handle(&mut server, &[0x10, 0x83], &mut backend);
    assert!(
        resp.is_empty(),
        "suppress bit must silence positive response"
    );
    assert_eq!(
        server.session(),
        Session::Extended,
        "service still executes"
    );
    // Negative responses are never suppressed. 0x84 is the unsupported
    // safety-system session with the suppress bit set.
    let resp = handle(&mut server, &[0x10, 0x84], &mut backend);
    assert_eq!(resp[0], 0x7F);
}

#[test]
fn uds_tester_present() {
    let mut server = UdsServer::new();
    let mut backend = MockBackend::new();
    let resp = handle(&mut server, &[0x3E, 0x00], &mut backend);
    assert_eq!(resp, &[0x7E, 0x00]);
    let resp = handle(&mut server, &[0x3E, 0x80], &mut backend);
    assert!(resp.is_empty(), "suppressed tester present");
}

#[test]
fn uds_session_times_out_to_default() {
    let mut server = UdsServer::new();
    let mut backend = MockBackend::new();
    handle(&mut server, &[0x10, 0x03], &mut backend);
    assert_eq!(server.session(), Session::Extended);
    server.poll(1_000 + uds::S3_TIMEOUT_MS + 1);
    assert_eq!(server.session(), Session::Default);
}

#[test]
fn uds_read_data_by_identifier() {
    let mut server = UdsServer::new();
    let mut backend = MockBackend::new();
    let resp = handle(&mut server, &[0x22, 0xF2, 0x00], &mut backend);
    assert_eq!(resp, &[0x62, 0xF2, 0x00, 1, 2, 3, 4]);
}

#[test]
fn uds_read_unknown_did_rejects() {
    let mut server = UdsServer::new();
    let mut backend = MockBackend::new();
    let resp = handle(&mut server, &[0x22, 0x12, 0x34], &mut backend);
    assert_eq!(resp, &[0x7F, 0x22, uds::nrc::REQUEST_OUT_OF_RANGE]);
}

#[test]
fn uds_read_ddtc_count_by_mask() {
    let mut server = UdsServer::new();
    let mut backend = MockBackend::new();
    let resp = handle(&mut server, &[0x19, 0x01, 0xFF], &mut backend);
    assert_eq!(resp[0], 0x59);
    assert_eq!(resp[1], 0x01);
    assert_eq!(resp[2], 0x2F, "status availability echo");
    assert_eq!(resp[3], uds::DTC_FORMAT_ISO14229);
    assert_eq!(&resp[4..6], &2u16.to_be_bytes());
}

#[test]
fn uds_read_ddtc_records_filtered_by_mask() {
    let mut server = UdsServer::new();
    let mut backend = MockBackend::new();
    // Mask 0x01 matches only the first record (status 0x09 has bit0).
    let resp = handle(&mut server, &[0x19, 0x02, 0x01], &mut backend);
    assert_eq!(resp[0], 0x59);
    assert_eq!(resp.len(), 3 + 4, "one matching record");
    assert_eq!(&resp[3..7], &[0x00, 0x01, 0x00, 0x09]);
}

#[test]
fn uds_read_supported_dtcs_lists_all() {
    let mut server = UdsServer::new();
    let mut backend = MockBackend::new();
    let resp = handle(&mut server, &[0x19, 0x0A], &mut backend);
    assert_eq!(resp.len(), 3 + 8, "both records regardless of mask");
}

#[test]
fn uds_clear_requires_extended_session() {
    let mut server = UdsServer::new();
    let mut backend = MockBackend::new();
    let resp = handle(&mut server, &[0x14, 0xFF, 0xFF, 0xFF], &mut backend);
    assert_eq!(resp, &[0x7F, 0x14, uds::nrc::CONDITIONS_NOT_CORRECT]);
    assert!(!backend.cleared);

    handle(&mut server, &[0x10, 0x03], &mut backend);
    let resp = handle(&mut server, &[0x14, 0xFF, 0xFF, 0xFF], &mut backend);
    assert_eq!(resp, &[0x54]);
    assert!(backend.cleared);
}

#[test]
fn uds_clear_rejects_non_all_groups() {
    let mut server = UdsServer::new();
    let mut backend = MockBackend::new();
    handle(&mut server, &[0x10, 0x03], &mut backend);
    let resp = handle(&mut server, &[0x14, 0x00, 0x01, 0x00], &mut backend);
    assert_eq!(resp, &[0x7F, 0x14, uds::nrc::REQUEST_OUT_OF_RANGE]);
}

#[test]
fn uds_control_dtc_setting() {
    let mut server = UdsServer::new();
    let mut backend = MockBackend::new();
    handle(&mut server, &[0x10, 0x03], &mut backend);
    let resp = handle(&mut server, &[0x85, 0x02], &mut backend);
    assert_eq!(resp, &[0xC5, 0x02]);
    assert!(!server.dtc_setting_on());
    handle(&mut server, &[0x85, 0x01], &mut backend);
    assert!(server.dtc_setting_on());
}

#[test]
fn uds_unsupported_service_negative_response() {
    let mut server = UdsServer::new();
    let mut backend = MockBackend::new();
    let resp = handle(&mut server, &[0x99, 0x00], &mut backend);
    assert_eq!(resp, &[0x7F, 0x99, uds::nrc::SERVICE_NOT_SUPPORTED]);
}

#[test]
fn uds_incorrect_length_negative_response() {
    let mut server = UdsServer::new();
    let mut backend = MockBackend::new();
    let resp = handle(&mut server, &[0x22, 0xF2], &mut backend);
    assert_eq!(resp, &[0x7F, 0x22, uds::nrc::INCORRECT_LENGTH]);
}

// ---------- End-to-end: ISO-TP + UDS layered ----------

#[test]
fn uds_end_to_end_over_isotp() {
    let mut tp = IsoTp::new(0x700, 0x708);
    let mut server = UdsServer::new();
    let mut backend = MockBackend::new();

    // Tester sends a single-frame ReadDataByIdentifier request.
    let o = tp.on_frame(&can_frame(0x700, &[0x03, 0x22, 0xF2, 0x00]), 0);
    assert_eq!(o.event, Some(Event::RxComplete));
    let request: Vec<u8> = tp.rx_payload().to_vec();

    let mut resp_buf = [0u8; 256];
    let len = server.handle_request(&request, &mut backend, 1_000, &mut resp_buf);
    assert!(len > 0);
    assert!(tp.start_send(&resp_buf[..len]));
    let out = drain_tx(&mut tp, 100);
    assert_eq!(out.len(), 1, "short response fits one frame");
    assert_eq!(
        &out[0].data[1..out[0].len as usize],
        &[0x62, 0xF2, 0x00, 1, 2, 3, 4]
    );
}

// ---------- Engine integration: real faults through the backend ----------

#[test]
fn engine_faults_appear_in_uds_dtc_readout() {
    use crate::uds_backend::{EngineDiagBackend, STATUS_AVAILABILITY};

    let config = profiles::synthetic_test();
    let mut engine = BmsEngine::new(config.clone()).unwrap();
    // Drive a cell overvoltage past the trip debounce so it latches.
    let values = [4_500, 3_300, 3_300, 3_300];
    let f = frame(config.series_count, &values, 0);
    let mut output = None;
    for step in 0..30u64 {
        let out = engine.step(&f, BmsCommand::None, Milliseconds(step * 10));
        // Capture the output while the fault is active. In this fault
        // model recoverable trips stay active rather than latching, and
        // the DTC status byte must reflect readout-time state.
        if output.is_none() && out.active_faults.0 != 0 {
            output = Some(out);
        }
    }
    let output = output.expect("overvoltage must become active");
    assert!(
        engine.diagnostics().frames_oldest_first().count() > 0,
        "scenario must capture a freeze frame"
    );

    // Read DTC records through the UDS backend with a full mask.
    let mut records = [0u8; 128];
    let written = {
        let mut backend = EngineDiagBackend {
            engine: &mut engine,
            output: &output,
        };
        backend.write_dtcs_by_mask(0xFF, &mut records)
    };
    assert!(written >= 4, "at least one record expected");
    // First record: 3-byte DTC + status. Code for CellOverVoltage is 1.
    assert_eq!(records[0], 0x00);
    assert_eq!(records[1], 0x01);
    let status = records[3];
    assert_ne!(status & 0x08, 0, "confirmed bit set for latched fault");
    assert_ne!(status & 0x20, 0, "failed-since-clear set with occurrence");
    // Availability mask covers exactly the honest bits.
    assert_eq!(STATUS_AVAILABILITY, 0x01 | 0x02 | 0x04 | 0x08 | 0x20 | 0x80);
}

#[test]
fn engine_clear_diagnostics_through_uds_path() {
    use crate::uds::UdsServer;
    use crate::uds_backend::EngineDiagBackend;

    let config = profiles::synthetic_test();
    let mut engine = BmsEngine::new(config.clone()).unwrap();
    let values = [4_500, 3_300, 3_300, 3_300];
    let f = frame(config.series_count, &values, 0);
    let mut output = None;
    for step in 0..30u64 {
        output = Some(engine.step(&f, BmsCommand::None, Milliseconds(step * 10)));
    }
    let output = output.unwrap();

    let mut server = UdsServer::new();
    let mut resp = [0u8; 64];
    // Enter extended session, then clear all DTCs.
    let len = {
        let mut backend = EngineDiagBackend {
            engine: &mut engine,
            output: &output,
        };
        server.handle_request(&[0x10, 0x03], &mut backend, 1_000, &mut resp)
    };
    assert!(len > 0);
    let len = {
        let mut backend = EngineDiagBackend {
            engine: &mut engine,
            output: &output,
        };
        server.handle_request(&[0x14, 0xFF, 0xFF, 0xFF], &mut backend, 1_100, &mut resp)
    };
    assert_eq!(&resp[..len], &[0x54]);
    // ISO semantics: a still-active fault keeps reporting even after a
    // clear (it immediately re-registers), so the honest assertion is
    // that the freeze-frame history and occurrence counts are gone.
    assert_eq!(
        engine.diagnostics().frames_oldest_first().count(),
        0,
        "freeze-frame log cleared"
    );
    use crate::fault::FaultKind;
    assert_eq!(
        engine
            .diagnostics()
            .occurrence_count(FaultKind::CellOverVoltage),
        0,
        "occurrence counters cleared"
    );
}

#[test]
fn engine_did_readout_reports_live_values() {
    use crate::uds_backend::{DID_PACK_VOLTAGE_CURRENT, EngineDiagBackend};

    let config = profiles::synthetic_test();
    let mut engine = BmsEngine::new(config.clone()).unwrap();
    let values = [3_300, 3_300, 3_300, 3_300];
    let f = frame(config.series_count, &values, 0);
    let output = engine.step(&f, BmsCommand::None, Milliseconds(0));

    let mut buf = [0u8; 16];
    let mut backend = EngineDiagBackend {
        engine: &mut engine,
        output: &output,
    };
    let len = backend
        .read_did(DID_PACK_VOLTAGE_CURRENT, &mut buf)
        .unwrap();
    assert_eq!(len, 8);
    let pack_mv = u32::from_be_bytes([buf[0], buf[1], buf[2], buf[3]]);
    assert_eq!(pack_mv, 13_200, "four cells at 3300 mV");
}
