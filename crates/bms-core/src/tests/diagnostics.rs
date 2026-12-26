use super::*;

#[test]
fn latched_fault_captures_freeze_frame_with_pack_state() {
    use crate::diagnostics::dtc_code;
    let config = profiles::synthetic_test();
    let mut engine = BmsEngine::new(config.clone()).unwrap();
    // Overvolt cell 0; welded detection needs the link low so use link=0.
    let values = [4_500, 3_300, 3_300, 3_300];
    let f = frame(config.series_count, &values, 0);
    // Run past the trip debounce so the fault latches.
    for step in 0..30 {
        engine.step(&f, BmsCommand::None, Milliseconds(step * 10));
    }
    let frame = engine
        .diagnostics()
        .frames_oldest_first()
        .find(|fr| fr.fault_code == dtc_code(FaultKind::CellOverVoltage))
        .expect("latching overvoltage must capture a freeze frame");
    assert_eq!(frame.max_cell.raw(), 4_500);
    assert_eq!(frame.occurrence_count, 1);
    assert!(frame.pack_voltage.raw() > 0);
}

#[test]
fn repeated_latching_increments_occurrence_counter() {
    use crate::diagnostics::{DiagnosticLog, FreezeFrame, dtc_code};
    let mut log = DiagnosticLog::new();
    for _ in 0..3 {
        log.capture(FreezeFrame {
            fault_code: dtc_code(FaultKind::HvilOpen),
            ..FreezeFrame::default()
        });
    }
    assert_eq!(log.occurrence_count(FaultKind::HvilOpen), 3);
    let last = log.frames_oldest_first().last().unwrap();
    assert_eq!(last.occurrence_count, 3);
}

#[test]
fn dtc_codes_are_stable_and_unique() {
    use crate::diagnostics::dtc_code;
    use crate::fault::FaultSet;
    let mut codes = [0u16; 17];
    for (slot, kind) in FaultSet(u32::MAX).iter_kinds().enumerate() {
        codes[slot] = dtc_code(kind);
    }
    let count = FaultSet(u32::MAX).iter_kinds().count();
    for i in 0..count {
        assert_ne!(codes[i], 0);
        for j in (i + 1)..count {
            assert_ne!(codes[i], codes[j], "DTC codes must be unique");
        }
    }
}
