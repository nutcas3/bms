use super::*;

#[test]
fn coulomb_counting_decreases_soc_on_discharge() {
    let config = profiles::synthetic_test();
    let mut estimator = SocEstimator::new(PercentMilli::clamped(50_000));
    let values = [3_300, 3_300, 3_300, 3_300];
    let mut f = frame(config.series_count, &values, 0);
    f.current = Some(MilliAmps(10_000));
    estimator.update(&config, &f, Milliseconds(0));
    estimator.update(&config, &f, Milliseconds(3_600_000));
    assert!(estimator.soc().raw() < 50_000);
}

#[test]
fn power_limits_taper_near_voltage_limits() {
    let config = profiles::synthetic_test();
    let values = [2_850, 4_150, 3_300, 3_300];
    let f = frame(config.series_count, &values, 0);
    let limits = power_limits(&config, &f, PercentMilli::clamped(50_000), None);
    assert!(limits.discharge < config.protection.max_discharge_current);
    assert!(limits.charge < config.protection.max_charge_current);
}

#[test]
fn parallel_capacity_slows_coulomb_counting_drain() {
    let mut config = profiles::synthetic_test();
    // Coulomb-counting semantics test: force legacy mode since profiles
    // default-enable the EKF.
    config.estimator.ekf = None;
    config.parallel_count = 2;
    let mut estimator = SocEstimator::new(PercentMilli::clamped(50_000));
    let values = [3_300, 3_300, 3_300, 3_300];
    let mut f = frame(config.series_count, &values, 0);
    f.current = Some(MilliAmps(10_000));
    estimator.update(&config, &f, Milliseconds(0));
    estimator.update(&config, &f, Milliseconds(1_800_000));
    // 5 Ah drawn in half an hour: half of the 10 Ah 1P pack, a quarter of the
    // 20 Ah 2P pack, so the 2P estimate must drain at half the 1P rate.
    let drained = 50_000 - estimator.soc().raw();
    let mut config_1p = config.clone();
    config_1p.parallel_count = 1;
    let mut est_1p = SocEstimator::new(PercentMilli::clamped(50_000));
    est_1p.update(&config_1p, &f, Milliseconds(0));
    est_1p.update(&config_1p, &f, Milliseconds(1_800_000));
    let drained_1p = 50_000 - est_1p.soc().raw();
    assert!(
        drained * 2 <= drained_1p + 1,
        "2P capacity must drain at half the 1P rate: {drained} vs {drained_1p}"
    );
}

#[test]
fn throughput_and_cycle_count_accumulate() {
    let config = profiles::synthetic_test();
    let mut estimator = SocEstimator::new(PercentMilli::clamped(50_000));
    let values = [3_300, 3_300, 3_300, 3_300];
    let mut f = frame(config.series_count, &values, 0);
    f.current = Some(MilliAmps(10_000));
    estimator.update(&config, &f, Milliseconds(0));
    estimator.update(&config, &f, Milliseconds(3_600_000));
    let stats = estimator.statistics(&config);
    // 10 A for one hour is 10_000 mAh, exactly one full cycle of the 10 Ah pack.
    assert_eq!(stats.discharge_throughput_mah, 10_000);
    assert_eq!(stats.cycle_count_milli, 1_000);
    assert_eq!(stats.charge_throughput_mah, 0);
}

#[test]
fn estimated_resistance_limits_discharge_current_by_voltage_sag() {
    let config = profiles::synthetic_test();
    // Weakest cell at 3000 mV, UV limit 2800 mV: 200 mV of sag headroom.
    // With 20 mOhm per cell the physical limit is 10 A.
    let values = [3_000, 3_300, 3_300, 3_300];
    let f = frame(config.series_count, &values, 0);
    let limits = power_limits(
        &config,
        &f,
        PercentMilli::clamped(50_000),
        Some(bms_hal::MilliOhms(20)),
    );
    assert!(limits.discharge.raw() <= 10_000);
    assert!(limits.discharge.raw() > 9_000);
}

#[test]
fn capacity_learning_converges_from_rest_to_rest_measurement() {
    let mut config = profiles::synthetic_test();
    config.estimator.rest_time_ms = 100;
    config.estimator.ocv_correction_percent = 0;
    let mut estimator = SocEstimator::new(PercentMilli::clamped(80_000));
    // Anchor the first rest at exactly the 65% table point (3850 mV).
    let rest_high = frame(config.series_count, &[3_850, 3_850, 3_850, 3_850], 0);
    estimator.update(&config, &rest_high, Milliseconds(0));
    estimator.update(&config, &rest_high, Milliseconds(200));

    // Discharge exactly 5 Ah (half of the 10 Ah pack): soc drops 50 points.
    let mut f = frame(config.series_count, &[3_500, 3_500, 3_500, 3_500], 0);
    f.current = Some(MilliAmps(10_000));
    let mut now = 200u64;
    for _ in 0..1800 {
        now += 1000;
        estimator.update(&config, &f, Milliseconds(now));
    }

    // Rest again at exactly the 10% table point (3200 mV): the 55-point span
    // over 5 Ah of net throughput implies a measured capacity of 9090 mAh.
    let mut idle = frame(config.series_count, &[3_200, 3_200, 3_200, 3_200], 0);
    idle.current = Some(MilliAmps(0));
    estimator.update(&config, &idle, Milliseconds(now + 50));
    estimator.update(&config, &idle, Milliseconds(now + 300));

    // If the table interpolation puts the two rests 50+20 points apart, a
    // capacity measurement should exist and land near the nominal 10 Ah.
    let measured = estimator
        .measured_capacity_mah()
        .expect("a 55-point rest-to-rest span must produce a measurement");
    assert!(
        (8_500..=9_500).contains(&measured),
        "measured capacity {measured} should be near 9091 (5 Ah over 55%)"
    );
}

#[test]
fn cold_temperature_tapers_charge_to_zero_at_freezing() {
    use bms_hal::DeciCelsius;
    let config = profiles::synthetic_test();
    let values = [3_300, 3_300, 3_300, 3_300];
    let mut f = frame(config.series_count, &values, 0);
    // 5 C: half of the 10 C taper window, so charge should be halved.
    f.temperatures.clear();
    f.temperatures.push(DeciCelsius(50)).ok();
    let limits = power_limits(&config, &f, PercentMilli::clamped(50_000), None);
    let full = config.protection.max_charge_current.raw();
    assert!(
        limits.charge.raw() <= full / 2 + 1 && limits.charge.raw() >= full / 2 - 1,
        "at 5 C charge current should taper to half, got {}",
        limits.charge.raw()
    );
    // -5 C: charge must be fully inhibited.
    f.temperatures.clear();
    f.temperatures.push(DeciCelsius(-50)).ok();
    let limits = power_limits(&config, &f, PercentMilli::clamped(50_000), None);
    assert_eq!(limits.charge.raw(), 0, "no charging below freezing");
}

#[test]
fn low_soc_tapers_discharge_before_hard_cutoff() {
    let config = profiles::synthetic_test();
    let values = [3_300, 3_300, 3_300, 3_300];
    let f = frame(config.series_count, &values, 0);
    let full = power_limits(&config, &f, PercentMilli::clamped(50_000), None)
        .discharge
        .raw();
    let tapered = power_limits(&config, &f, PercentMilli::clamped(6_000), None)
        .discharge
        .raw();
    assert!(
        tapered < full,
        "6% SoC must derate discharge below the 50% value"
    );
    assert!(
        tapered > 0,
        "6% SoC must still allow some discharge before the cutoff"
    );
    let cutoff = power_limits(&config, &f, PercentMilli::clamped(1_000), None)
        .discharge
        .raw();
    assert_eq!(cutoff, 0, "below 2% the hard cutoff applies");
}
