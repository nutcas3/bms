use super::*;

#[test]
fn profiles_are_valid_and_cover_requested_topologies() {
    let lfp = profiles::lfp_16s_48v();
    let liion = profiles::liion_32s_ev();
    let formula = profiles::formula_hv_7x16_nmc();
    assert_eq!(lfp.series_count, 16);
    assert_eq!(liion.series_count, 32);
    assert_eq!(formula.series_count, 112);
    assert_eq!(formula.segment_count(), 7);
    lfp.validate().unwrap();
    liion.validate().unwrap();
    formula.validate().unwrap();
}

#[test]
fn lfp_ocv_table_has_flat_region_anchors() {
    assert_eq!(lookup_ocv(Chemistry::Lfp, MilliVolts(2_500)).raw(), 0);
    assert_eq!(lookup_ocv(Chemistry::Lfp, MilliVolts(3_650)).raw(), 100_000);
    let low = lookup_ocv(Chemistry::Lfp, MilliVolts(3_250)).raw();
    assert!(low > 20_000 && low < 80_000);
}

#[test]
fn internal_resistance_uses_milliohm_scaling() {
    let config = profiles::synthetic_test();
    let mut estimator = SocEstimator::new(PercentMilli::clamped(50_000));
    // Identification requires a steady pre-step current (3+ samples) so
    // the jump reflects the instantaneous R0 response: hold zero current
    // for several samples before applying the load step.
    let values_high = [3_300, 3_300, 3_300, 3_300];
    for sample in 0..4u64 {
        let mut f0 = frame(config.series_count, &values_high, sample * 10);
        f0.current = Some(MilliAmps(0));
        estimator.update(&config, &f0, Milliseconds(sample * 10));
    }

    let values_low = [3_200, 3_200, 3_200, 3_200];
    let mut f1 = frame(config.series_count, &values_low, 10);
    f1.current = Some(MilliAmps(10_000));
    estimator.update(&config, &f1, Milliseconds(10));

    assert_eq!(
        estimator
            .state_of_health(&config)
            .internal_resistance
            .map(|r| r.raw()),
        Some(10)
    );
}
