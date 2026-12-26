use super::*;

#[test]
fn precharge_completes_and_enters_active_state() {
    let config = profiles::synthetic_test();
    let mut engine = BmsEngine::new(config.clone()).unwrap();
    let values = [3_300, 3_300, 3_300, 3_300];
    let mut f = frame(config.series_count, &values, 0);
    let out0 = engine.step(&f, BmsCommand::None, Milliseconds(0));
    assert_eq!(out0.state, PackState::SelfTest);
    let out1 = engine.step(&f, BmsCommand::None, Milliseconds(1));
    assert_eq!(out1.state, PackState::Standby);
    let out2 = engine.step(&f, BmsCommand::RequestEnable, Milliseconds(2));
    assert_eq!(out2.state, PackState::Precharge);
    assert!(out2.contactor_command.negative_closed);
    let out3 = engine.step(&f, BmsCommand::None, Milliseconds(3));
    assert!(out3.contactor_command.precharge_closed);
    f.link_voltage = Some(MilliVolts(12_000));
    let out4 = engine.step(&f, BmsCommand::None, Milliseconds(4));
    assert_eq!(out4.state, PackState::ActiveDischarge);
    assert!(out4.contactor_command.main_positive_closed);
    assert!(!out4.contactor_command.precharge_closed);
}

#[test]
fn faulted_engine_zeroes_power_limits_and_opens_contactors() {
    let config = profiles::synthetic_test();
    let mut engine = BmsEngine::new(config.clone()).unwrap();
    let mut values = [3_300, 3_300, 3_300, 3_300];
    let mut f = frame(config.series_count, &values, 0);
    engine.step(&f, BmsCommand::None, Milliseconds(0));
    engine.step(&f, BmsCommand::None, Milliseconds(1));
    engine.step(&f, BmsCommand::RequestEnable, Milliseconds(2));
    engine.step(&f, BmsCommand::None, Milliseconds(3));
    f.link_voltage = Some(MilliVolts(12_000));
    let active = engine.step(&f, BmsCommand::None, Milliseconds(4));
    assert_eq!(active.state, PackState::ActiveDischarge);

    values[0] = 4_300;
    let f5 = frame(config.series_count, &values, 5);
    engine.step(&f5, BmsCommand::None, Milliseconds(5));
    let f15 = frame(config.series_count, &values, 15);
    let faulted = engine.step(&f15, BmsCommand::None, Milliseconds(15));
    assert_eq!(faulted.state, PackState::FaultLatched);
    assert_eq!(faulted.contactor_command, bms_hal::ContactorCommand::OPEN);
    assert_eq!(faulted.power_limits, PowerLimits::ZERO);
}

#[test]
fn soft_disconnect_delays_contactor_open_under_load() {
    let config = profiles::synthetic_test();
    let mut engine = BmsEngine::new(config.clone()).unwrap();
    let values = [3_300, 3_300, 3_300, 3_300];
    let mut f = frame(config.series_count, &values, 0);
    f.current = Some(MilliAmps(20_000));
    engine.step(&f, BmsCommand::None, Milliseconds(0));
    engine.step(&f, BmsCommand::None, Milliseconds(1));
    engine.step(&f, BmsCommand::RequestEnable, Milliseconds(2));
    engine.step(&f, BmsCommand::None, Milliseconds(3));
    f.link_voltage = Some(MilliVolts(12_000));
    let active = engine.step(&f, BmsCommand::None, Milliseconds(4));
    assert_eq!(active.state, PackState::ActiveDischarge);
    assert!(active.contactor_command.main_positive_closed);

    // Trip a cell overvoltage while significant current is flowing. The
    // contactors must stay closed during the soft-disconnect window while the
    // power limits are already zeroed.
    let ov = [4_300, 3_300, 3_300, 3_300];
    let mut f5 = frame(config.series_count, &ov, 5);
    f5.current = Some(MilliAmps(20_000));
    f5.link_voltage = Some(MilliVolts(12_000));
    engine.step(&f5, BmsCommand::None, Milliseconds(5));
    let mut f15 = frame(config.series_count, &ov, 15);
    f15.current = Some(MilliAmps(20_000));
    f15.link_voltage = Some(MilliVolts(12_000));
    let tripped = engine.step(&f15, BmsCommand::None, Milliseconds(15));
    assert_eq!(tripped.state, PackState::FaultLatched);
    assert_eq!(tripped.power_limits, PowerLimits::ZERO);
    assert!(
        tripped.contactor_command.main_positive_closed,
        "contactors should remain closed during the soft-disconnect window"
    );

    // Once the current has decayed below the safe-open threshold the
    // contactors open immediately, well before the delay expires.
    let mut f20 = frame(config.series_count, &ov, 20);
    f20.current = Some(MilliAmps(500));
    f20.link_voltage = Some(MilliVolts(12_000));
    let drained = engine.step(&f20, BmsCommand::None, Milliseconds(20));
    assert_eq!(drained.contactor_command, bms_hal::ContactorCommand::OPEN);
}

#[test]
fn soft_disconnect_window_expires_and_opens_contactors() {
    let config = profiles::synthetic_test();
    let mut engine = BmsEngine::new(config.clone()).unwrap();
    let values = [3_300, 3_300, 3_300, 3_300];
    let mut f = frame(config.series_count, &values, 0);
    f.current = Some(MilliAmps(20_000));
    engine.step(&f, BmsCommand::None, Milliseconds(0));
    engine.step(&f, BmsCommand::None, Milliseconds(1));
    engine.step(&f, BmsCommand::RequestEnable, Milliseconds(2));
    engine.step(&f, BmsCommand::None, Milliseconds(3));
    f.link_voltage = Some(MilliVolts(12_000));
    engine.step(&f, BmsCommand::None, Milliseconds(4));

    let ov = [4_300, 3_300, 3_300, 3_300];
    let mut f5 = frame(config.series_count, &ov, 5);
    f5.current = Some(MilliAmps(20_000));
    f5.link_voltage = Some(MilliVolts(12_000));
    engine.step(&f5, BmsCommand::None, Milliseconds(5));
    let mut f15 = frame(config.series_count, &ov, 15);
    f15.current = Some(MilliAmps(20_000));
    f15.link_voltage = Some(MilliVolts(12_000));
    engine.step(&f15, BmsCommand::None, Milliseconds(15));

    // Current never decays: after contactor_open_delay_ms the contactors must
    // open anyway rather than wait forever.
    let expiry = 15 + config.protection.contactor_open_delay_ms as u64 + 1;
    let mut late = frame(config.series_count, &ov, expiry);
    late.current = Some(MilliAmps(20_000));
    late.link_voltage = Some(MilliVolts(12_000));
    let opened = engine.step(&late, BmsCommand::None, Milliseconds(expiry));
    assert_eq!(opened.contactor_command, bms_hal::ContactorCommand::OPEN);
}

#[test]
fn measurement_invalid_opens_immediately_even_under_load() {
    let config = profiles::synthetic_test();
    let mut engine = BmsEngine::new(config.clone()).unwrap();
    let values = [3_300, 3_300, 3_300, 3_300];
    let mut f = frame(config.series_count, &values, 0);
    f.current = Some(MilliAmps(20_000));
    engine.step(&f, BmsCommand::None, Milliseconds(0));
    engine.step(&f, BmsCommand::None, Milliseconds(1));
    engine.step(&f, BmsCommand::RequestEnable, Milliseconds(2));
    engine.step(&f, BmsCommand::None, Milliseconds(3));
    f.link_voltage = Some(MilliVolts(12_000));
    engine.step(&f, BmsCommand::None, Milliseconds(4));

    let mut bad = frame(config.series_count, &values, 5);
    bad.current = Some(MilliAmps(20_000));
    bad.link_voltage = Some(MilliVolts(12_000));
    bad.afe_ok = false;
    let out = engine.step(&bad, BmsCommand::None, Milliseconds(5));
    assert_eq!(out.state, PackState::FaultLatched);
    assert_eq!(out.contactor_command, bms_hal::ContactorCommand::OPEN);
}

#[test]
fn engine_wakes_from_deep_sleep_on_enable_command() {
    let (mut engine, mut now) = engine_in_standby();
    assert_eq!(engine.state(), PackState::Standby);
    let f = frame(4, &[3_300; 4], now);
    engine.step(&f, BmsCommand::RequestSleep, bms_hal::Milliseconds(now));
    assert_eq!(engine.state(), PackState::DeepSleep);
    now += 10;
    let f = frame(4, &[3_300; 4], now);
    engine.step(&f, BmsCommand::RequestEnable, bms_hal::Milliseconds(now));
    assert_eq!(
        engine.state(),
        PackState::Standby,
        "wake goes through standby, not directly into precharge"
    );
    now += 10;
    // The same enable command at the next tick starts the precharge sequence.
    let f = frame(4, &[3_300; 4], now);
    engine.step(&f, BmsCommand::RequestEnable, bms_hal::Milliseconds(now));
    assert_eq!(engine.state(), PackState::Precharge);
}

#[test]
fn engine_wakes_from_deep_sleep_on_charge_command() {
    let (mut engine, mut now) = engine_in_standby();
    let f = frame(4, &[3_300; 4], now);
    engine.step(&f, BmsCommand::RequestSleep, bms_hal::Milliseconds(now));
    assert_eq!(engine.state(), PackState::DeepSleep);
    now += 10;
    let f = frame(4, &[3_300; 4], now);
    engine.step(&f, BmsCommand::RequestCharge, bms_hal::Milliseconds(now));
    assert_eq!(engine.state(), PackState::Standby);
}

#[test]
fn engine_ignores_non_wake_commands_in_deep_sleep() {
    // Validated policy: the only valid wake sources are RequestEnable and
    // RequestCharge (charger detect). Everything else is ignored so noise
    // on the command channel cannot wake a sleeping pack.
    let (mut engine, mut now) = engine_in_standby();
    let f = frame(4, &[3_300; 4], now);
    engine.step(&f, BmsCommand::RequestSleep, bms_hal::Milliseconds(now));
    assert_eq!(engine.state(), PackState::DeepSleep);
    for command in [
        BmsCommand::None,
        BmsCommand::ClearFaults,
        BmsCommand::RequestSleep,
    ] {
        now += 10;
        let f = frame(4, &[3_300; 4], now);
        engine.step(&f, command, bms_hal::Milliseconds(now));
        assert_eq!(
            engine.state(),
            PackState::DeepSleep,
            "command {:?} must not wake the pack",
            command
        );
    }
}

#[test]
fn engine_cannot_sleep_while_contactors_closing() {
    // Safety property: sleep is only reachable from Standby. A sleep
    // request during precharge or active operation is ignored, so the pack
    // can never enter sleep with contactors closed or closing.
    let (mut engine, mut now) = engine_in_standby();
    let f = frame(4, &[3_300; 4], now);
    engine.step(&f, BmsCommand::RequestEnable, bms_hal::Milliseconds(now));
    assert_eq!(engine.state(), PackState::Precharge);
    now += 10;
    let f = frame(4, &[3_300; 4], now);
    engine.step(&f, BmsCommand::RequestSleep, bms_hal::Milliseconds(now));
    assert_ne!(
        engine.state(),
        PackState::DeepSleep,
        "sleep request during precharge must be ignored"
    );
}

#[test]
fn engine_zeroes_limits_and_opens_contactors_in_deep_sleep() {
    let (mut engine, now) = engine_in_standby();
    let f = frame(4, &[3_300; 4], now);
    let output = engine.step(&f, BmsCommand::RequestSleep, bms_hal::Milliseconds(now));
    assert_eq!(output.state, PackState::DeepSleep);
    assert!(
        !output.contactor_command.negative_closed
            && !output.contactor_command.precharge_closed
            && !output.contactor_command.main_positive_closed,
        "all contactors open in deep sleep"
    );
    assert_eq!(
        output.telemetry.power_limits.charge.raw(),
        0,
        "CCL zeroed while asleep"
    );
    assert_eq!(
        output.telemetry.power_limits.discharge.raw(),
        0,
        "DCL zeroed while asleep"
    );
}

#[test]
fn engine_flags_implausible_pack_sum_divergence() {
    let config = profiles::synthetic_test();
    let trip_ms = config.protection.fault_trip_ms as u64;
    let mut engine = BmsEngine::new(config).unwrap();
    let mut now = 0u64;
    // Cells sum to 4*3300 = 13200 mV but the independent pack divider
    // reads 10% high — one of the two paths is lying.
    let mut step = |now: u64| {
        let mut f = frame(4, &[3_300; 4], now);
        f.pack_voltage = Some(MilliVolts(14_520));
        engine.step(&f, BmsCommand::None, Milliseconds(now))
    };
    // Before the debounce window the fault must not be latched yet.
    step(now);
    now += trip_ms / 2;
    let mut last = step(now);
    assert!(
        !last.latched_faults.contains(FaultKind::MeasurementInvalid),
        "divergence must debounce, not trip instantly"
    );
    // After the debounce window the divergence is persistent → latched.
    now += trip_ms;
    last = step(now);
    assert!(
        last.active_faults.contains(FaultKind::MeasurementInvalid)
            || last.latched_faults.contains(FaultKind::MeasurementInvalid),
        "persistent 10% divergence must raise MeasurementInvalid"
    );
}

#[test]
fn engine_accepts_matching_pack_sum() {
    // The default test frame sets pack voltage equal to the cell sum, so
    // the cross-check must stay silent — this guards against false trips
    // in every other scenario.
    let config = profiles::synthetic_test();
    let mut engine = BmsEngine::new(config).unwrap();
    for step in 0..30 {
        let f = frame(4, &[3_300; 4], step * 10);
        let out = engine.step(&f, BmsCommand::None, Milliseconds(step * 10));
        assert!(
            !out.active_faults.contains(FaultKind::MeasurementInvalid),
            "consistent measurements must never trip the cross-check"
        );
    }
}
