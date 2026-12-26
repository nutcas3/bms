use super::*;

#[test]
fn persistent_record_roundtrips_and_rejects_corruption() {
    use crate::persist::{decode_record, encode_record};
    use bms_hal::PersistentState;
    let state = PersistentState {
        measured_capacity_mah: 0,
        state_of_charge: Some(PercentMilli::clamped(62_500)),
        accumulated_charge_mah: 12_345,
        accumulated_discharge_mah: 54_321,
        charge_cycles_milli: 5_400,
        fault_generation: 7,
    };
    let record = encode_record(&state);
    let decoded = decode_record(&record).expect("valid record must decode");
    assert_eq!(decoded.state_of_charge, state.state_of_charge);
    assert_eq!(decoded.accumulated_charge_mah, 12_345);
    assert_eq!(decoded.accumulated_discharge_mah, 54_321);
    assert_eq!(decoded.charge_cycles_milli, 5_400);
    assert_eq!(decoded.fault_generation, 7);

    for byte in [0usize, 9, 17, 27] {
        let mut corrupted = record;
        corrupted[byte] ^= 0xFF;
        assert!(
            decode_record(&corrupted).is_none(),
            "corrupting byte {byte} must invalidate the record"
        );
    }
}

#[test]
fn select_newest_picks_higher_generation_and_survives_one_corrupt_slot() {
    use crate::persist::{encode_record, select_newest};
    use bms_hal::PersistentState;
    let older = PersistentState {
        state_of_charge: Some(PercentMilli::clamped(40_000)),
        fault_generation: 3,
        ..PersistentState::default()
    };
    let mut newer = older.clone();
    newer.state_of_charge = Some(PercentMilli::clamped(41_000));
    newer.fault_generation = 4;
    let slot_a = encode_record(&older);
    let slot_b = encode_record(&newer);
    let picked = select_newest(&slot_a, &slot_b).unwrap();
    assert_eq!(picked.fault_generation, 4);

    let mut corrupt_b = slot_b;
    corrupt_b[10] ^= 0xFF;
    let picked = select_newest(&slot_a, &corrupt_b).unwrap();
    assert_eq!(
        picked.fault_generation, 3,
        "a corrupt newer slot must fall back to the older valid one"
    );
    assert!(select_newest(&[0; 32], &[0; 32]).is_none());
}

#[test]
fn engine_export_import_restores_soc_and_throughput() {
    use bms_hal::PersistentState;
    let config = profiles::synthetic_test();
    let mut engine = BmsEngine::new(config.clone()).unwrap();
    let state = PersistentState {
        measured_capacity_mah: 0,
        state_of_charge: Some(PercentMilli::clamped(77_000)),
        accumulated_charge_mah: 2_000,
        accumulated_discharge_mah: 9_000,
        charge_cycles_milli: 900,
        fault_generation: 1,
    };
    engine.import_persistent_state(&state);
    let exported = engine.export_persistent_state(2);
    assert_eq!(
        exported.state_of_charge,
        Some(PercentMilli::clamped(77_000))
    );
    assert_eq!(exported.accumulated_discharge_mah, 9_000);
    assert_eq!(exported.accumulated_charge_mah, 2_000);
}

#[test]
fn persistence_dirty_flags_soc_drift_and_clears_after_write() {
    let config = profiles::synthetic_test();
    let mut engine = BmsEngine::new(config.clone()).unwrap();
    let values = [3_300, 3_300, 3_300, 3_300];
    let mut f = frame(config.series_count, &values, 0);
    f.current = Some(MilliAmps(10_000));

    // Discharge at 10 A: after 36 seconds 100 mAh is throughput, and the SoC
    // of the 10 Ah test pack drifts by exactly one percent.
    let mut dirty_at_end = false;
    for step in 0..400 {
        let now = step * 100;
        let out = engine.step(&f, BmsCommand::None, Milliseconds(now));
        dirty_at_end = out.persistence_dirty;
    }
    assert!(
        dirty_at_end,
        "one percent of SoC drift must mark persistence dirty"
    );
    engine.persistence_written();
    let out = engine.step(&f, BmsCommand::None, Milliseconds(40_100));
    assert!(
        !out.persistence_dirty,
        "the dirty flag must clear once the host confirms the write"
    );
}

#[test]
fn persist_v2_roundtrips_full_i64_throughput() {
    use crate::persist::{decode_record, encode_record};
    use bms_hal::PersistentState;
    // Beyond the v1 u32 wrap point of ~4.3M mAh: v2 must preserve the full
    // i64 range, since lifetime throughput accumulates far past it.
    let state = PersistentState {
        accumulated_charge_mah: 15_000_000_000,
        accumulated_discharge_mah: 14_500_000_000,
        ..PersistentState::default()
    };
    let decoded = decode_record(&encode_record(&state)).unwrap();
    assert_eq!(decoded.accumulated_charge_mah, 15_000_000_000);
    assert_eq!(decoded.accumulated_discharge_mah, 14_500_000_000);
}

#[test]
fn persistent_capacity_roundtrips_and_old_records_decode_zero() {
    use crate::persist::{decode_record, encode_record};
    use bms_hal::PersistentState;
    let state = PersistentState {
        measured_capacity_mah: 9_400,
        ..PersistentState::default()
    };
    let decoded = decode_record(&encode_record(&state)).unwrap();
    assert_eq!(decoded.measured_capacity_mah, 9_400);

    // A record with zeroed capacity bytes (the old reserved layout) decodes
    // as unknown-capacity rather than failing.
    let mut legacy = encode_record(&PersistentState {
        state_of_charge: Some(PercentMilli::clamped(50_000)),
        ..PersistentState::default()
    });
    legacy[12..16].copy_from_slice(&0u32.to_le_bytes());
    // Re-stamp CRC after mutation so only the semantic difference remains.
    let crc = crate::persist::crc32(&legacy[..36]);
    legacy[36..40].copy_from_slice(&crc.to_le_bytes());
    let decoded = decode_record(&legacy).unwrap();
    assert_eq!(decoded.measured_capacity_mah, 0);
}
