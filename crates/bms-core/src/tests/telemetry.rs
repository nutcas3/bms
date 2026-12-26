use super::*;

#[test]
fn telemetry_encoding_is_deterministic() {
    let config = profiles::synthetic_test();
    let mut engine = BmsEngine::new(config.clone()).unwrap();
    let values = [3_300, 3_300, 3_300, 3_300];
    let f = frame(config.series_count, &values, 0);
    let out = engine.step(&f, BmsCommand::None, Milliseconds(0));
    assert_eq!(
        encode_fast_frame(&out.telemetry),
        encode_fast_frame(&out.telemetry)
    );
    let charger = crate::telemetry::charger_target(&config, PowerLimits::default().charge, false);
    assert_eq!(charger_command_frame(charger)[4], 1);
}

#[test]
fn frame_scheduler_produces_fast_and_slow_frames_at_configured_periods() {
    use crate::telemetry::FrameScheduler;
    let mut scheduler = FrameScheduler::new(4, 10, 100);
    let first = scheduler.update(Milliseconds(0));
    assert!(first.fast && first.slow);
    assert_eq!(first.cell_index, Some(0));

    let mut fast_count = 0;
    let mut slow_count = 0;
    let mut cell_indices = [u8::MAX; 8];
    let mut cell_count = 0usize;
    for t in 1..=200u64 {
        let schedule = scheduler.update(Milliseconds(t));
        fast_count += schedule.fast as usize;
        slow_count += schedule.slow as usize;
        if let Some(index) = schedule.cell_index {
            cell_indices[cell_count] = index;
            cell_count += 1;
        }
    }
    // Fast frames every 10 ms over 200 ms after the initial frame: 20.
    assert_eq!(fast_count, 20);
    // Slow frames every 100 ms: 2.
    assert_eq!(slow_count, 2);
    // Cell indices rotate through the four series cells.
    assert_eq!(&cell_indices[..cell_count], &[1, 2]);
}

#[test]
fn can_command_decoding_roundtrips_and_rejects_unknown_bytes() {
    use crate::telemetry::{
        CAN_CMD_CHARGE, CAN_CMD_CLEAR_FAULTS, CAN_CMD_DISABLE, CAN_CMD_ENABLE, CAN_CMD_SLEEP,
        decode_command_frame,
    };
    assert_eq!(
        decode_command_frame(&[CAN_CMD_ENABLE]),
        Some(BmsCommand::RequestEnable)
    );
    assert_eq!(
        decode_command_frame(&[CAN_CMD_DISABLE]),
        Some(BmsCommand::RequestShutdown)
    );
    assert_eq!(
        decode_command_frame(&[CAN_CMD_CHARGE]),
        Some(BmsCommand::RequestCharge)
    );
    assert_eq!(
        decode_command_frame(&[CAN_CMD_CLEAR_FAULTS]),
        Some(BmsCommand::ClearFaults)
    );
    assert_eq!(
        decode_command_frame(&[CAN_CMD_SLEEP]),
        Some(BmsCommand::RequestSleep)
    );
    assert_eq!(decode_command_frame(&[]), None);
    assert_eq!(decode_command_frame(&[0]), None);
    assert_eq!(decode_command_frame(&[99]), None);
}

#[test]
fn engine_reports_frame_schedule_in_output() {
    let config = profiles::synthetic_test();
    let mut engine = BmsEngine::new(config.clone()).unwrap();
    let values = [3_300, 3_300, 3_300, 3_300];
    let f = frame(config.series_count, &values, 0);
    let first = engine.step(&f, BmsCommand::None, Milliseconds(0));
    assert!(first.frame_schedule.fast);
    assert!(first.frame_schedule.slow);
    let second = engine.step(&f, BmsCommand::None, Milliseconds(1));
    assert!(
        !second.frame_schedule.fast,
        "fast frame must not be due again after 1 ms"
    );
}

#[test]
fn slow_frame_encodes_full_fault_bitset_and_power_limits() {
    use crate::telemetry::TelemetrySnapshot;
    use crate::telemetry::encode_slow_frame;
    let mut snapshot = TelemetrySnapshot::default();
    snapshot.faults.0 = 0x0001_0203;
    snapshot.power_limits.charge = MilliAmps(12_000);
    snapshot.power_limits.discharge = MilliAmps(34_000);
    let encoded = encode_slow_frame(&snapshot);
    assert_eq!(&encoded[0..4], &[0x03, 0x02, 0x01, 0x00]);
    assert_eq!(u16::from_le_bytes([encoded[4], encoded[5]]), 120);
    assert_eq!(u16::from_le_bytes([encoded[6], encoded[7]]), 340);
}

#[test]
fn encode_dtc_frame_layout() {
    let frame = crate::telemetry::encode_dtc_frame(0x0F, 3, 0x03);
    assert_eq!(frame, [0x0F, 0x00, 0x03, 0x00, 0x03, 0, 0, 0]);
}

#[test]
fn scheduler_raises_dtc_once_per_slow_period() {
    let mut scheduler = crate::telemetry::FrameScheduler::new(4, 10, 100);
    scheduler.set_dtc_pending(true);
    // First slow boundary: dtc raised.
    let mut raised = false;
    for t in 0..200u64 {
        let schedule = scheduler.update(Milliseconds(t));
        if schedule.dtc {
            assert!(!raised, "dtc must be raised exactly once");
            raised = true;
            assert!(schedule.slow, "dtc rides on slow boundaries");
        }
    }
    assert!(raised);
    // Without a new event nothing further is raised.
    for t in 200..500u64 {
        assert!(!scheduler.update(Milliseconds(t)).dtc);
    }
    // A new event re-arms the broadcast.
    scheduler.set_dtc_pending(true);
    let mut again = false;
    for t in 500..800u64 {
        if scheduler.update(Milliseconds(t)).dtc {
            again = true;
        }
    }
    assert!(again);
}

#[test]
fn scheduler_no_dtc_when_never_signaled() {
    let mut scheduler = crate::telemetry::FrameScheduler::new(4, 10, 100);
    for t in 0..1000u64 {
        assert!(!scheduler.update(Milliseconds(t)).dtc);
    }
}

#[test]
fn engine_broadcasts_newest_dtc_after_latch() {
    let config = profiles::synthetic_test();
    let mut engine = BmsEngine::new(config.clone()).unwrap();
    let mut values = [3_300, 3_300, 3_300, 4_500];
    let mut saw_dtc = None;
    for step in 0..500u64 {
        let now = step * 10;
        let f = frame(config.series_count, &values, now);
        let out = engine.step(&f, BmsCommand::None, Milliseconds(now));
        if let Some((code, occurrence, status)) = out.newest_dtc {
            saw_dtc = Some((code, occurrence, status));
            break;
        }
        values = [3_300, 3_300, 3_300, 4_500];
    }
    let (code, occurrence, status) = saw_dtc.expect("a DTC broadcast must follow the latch");
    assert_eq!(code, 0x01, "cell overvoltage DTC");
    assert!(occurrence >= 1);
    assert!(status & crate::telemetry::DTC_STATUS_ACTIVE != 0);
}

#[test]
fn engine_omits_dtc_when_log_empty() {
    let config = profiles::synthetic_test();
    let mut engine = BmsEngine::new(config.clone()).unwrap();
    let values = [3_300, 3_300, 3_300, 3_300];
    for step in 0..200u64 {
        let now = step * 10;
        let f = frame(config.series_count, &values, now);
        let out = engine.step(&f, BmsCommand::None, Milliseconds(now));
        assert!(out.newest_dtc.is_none());
    }
}

#[test]
fn engine_marks_healed_when_fault_clears_before_broadcast() {
    let config = profiles::synthetic_test();
    let mut engine = BmsEngine::new(config.clone()).unwrap();
    // Drive overvoltage until the freeze frame capture happens, then clear
    // the condition and the latched fault before the next slow boundary.
    let mut captured_at = None;
    for step in 0..500u64 {
        let now = step * 10;
        let values = [3_300, 3_300, 3_300, 4_500];
        let f = frame(config.series_count, &values, now);
        engine.step(&f, BmsCommand::None, Milliseconds(now));
        if engine.diagnostics().newest().is_some() {
            captured_at = Some(now);
            break;
        }
    }
    assert!(
        captured_at.is_some(),
        "capture must occur under sustained OV"
    );
    let mut healed_status = None;
    for step in 0..200u64 {
        let now = captured_at.unwrap() + 10 + step * 10;
        let values = [3_300, 3_300, 3_300, 3_300];
        let f = frame(config.series_count, &values, now);
        let out = engine.step(&f, BmsCommand::ClearFaults, Milliseconds(now));
        if let Some((code, _, status)) = out.newest_dtc {
            healed_status = Some((code, status));
            break;
        }
    }
    let (code, status) = healed_status.expect("broadcast must still occur");
    assert_eq!(code, 0x01);
    assert_eq!(status & crate::telemetry::DTC_STATUS_ACTIVE, 0, "cleared");
    if status & crate::telemetry::DTC_STATUS_LATCHED == 0 {
        assert_ne!(status & crate::telemetry::DTC_STATUS_HEALED, 0);
    }
}
