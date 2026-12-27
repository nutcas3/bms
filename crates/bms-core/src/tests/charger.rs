use super::*;

#[test]
fn elcon_command_encoding_matches_documented_layout() {
    use crate::charger::{ChargerProfile, ElconUhfProfile};
    use bms_hal::ChargerCommand;
    let profile = ElconUhfProfile;
    // 58.4 V target, 10.0 A limit, enabled.
    let command = ChargerCommand {
        enabled: true,
        target_voltage: MilliVolts(58_400),
        current_limit: MilliAmps(10_000),
    };
    let frame = profile.encode_command(&command);
    assert_eq!(&frame[..2], &584u16.to_be_bytes());
    assert_eq!(&frame[2..4], &100u16.to_be_bytes());
    assert_eq!(frame[4], 0, "enabled must encode as 0 per Elcon semantics");

    let inhibited = profile.encode_command(&ChargerCommand {
        enabled: false,
        ..command
    });
    assert_eq!(inhibited[4], 1, "disabled must encode as inhibit flag");
    assert_eq!(profile.command_id(), 0x1806_E5F4);
}

#[test]
fn elcon_status_decoding_roundtrips_flags_and_measurements() {
    use crate::charger::{ChargerProfile, ElconUhfProfile};
    let profile = ElconUhfProfile;
    // 57.9 V output, 3.2 A, overheating flag (bit 1).
    let frame = [0x02, 0x43, 0x00, 0x20, 0x02, 0, 0, 0];
    let status = profile.decode_status(&frame).unwrap();
    assert_eq!(status.output_voltage.raw(), 57_900);
    assert_eq!(status.output_current.raw(), 3_200);
    assert!(status.overheating);
    assert!(status.is_faulted());
    assert!(!status.hardware_failure);

    let clean = profile
        .decode_status(&[0x02, 0x43, 0x00, 0x20, 0x00, 0, 0, 0])
        .unwrap();
    assert!(!clean.is_faulted());
    assert!(
        profile.decode_status(&[0x01]).is_none(),
        "truncated frames rejected"
    );
}

#[test]
fn taper_detection_requires_both_voltage_and_current_conditions() {
    use crate::charger::taper_detected;
    let target = MilliVolts(58_400);
    // At target voltage with tail current: complete.
    assert!(taper_detected(
        target,
        98,
        MilliVolts(58_000),
        MilliAmps(-800),
        MilliAmps(1_000)
    ));
    // Same current but voltage too low: not complete.
    assert!(!taper_detected(
        target,
        98,
        MilliVolts(50_000),
        MilliAmps(-800),
        MilliAmps(1_000)
    ));
    // Voltage fine but current still high: not complete.
    assert!(!taper_detected(
        target,
        98,
        MilliVolts(58_000),
        MilliAmps(-5_000),
        MilliAmps(1_000)
    ));
}

/// Drives the engine into Charging state with the given cell voltages.
fn charging_engine(cells_mv: [i32; 4]) -> (BmsEngine, u64) {
    let config = profiles::synthetic_test();
    let mut engine = BmsEngine::new(config.clone()).unwrap();
    let mut now = 0u64;
    let mut f = frame(config.series_count, &cells_mv, now);
    engine.step(&f, BmsCommand::None, Milliseconds(now));
    now += 1;
    engine.step(&f, BmsCommand::None, Milliseconds(now));
    now += 1;
    engine.step(&f, BmsCommand::RequestCharge, Milliseconds(now));
    now += 1;
    engine.step(&f, BmsCommand::None, Milliseconds(now));
    now += 1;
    f.link_voltage = Some(MilliVolts(13_200));
    f.current = Some(MilliAmps(-5_000));
    let out = engine.step(&f, BmsCommand::None, Milliseconds(now));
    assert_eq!(out.state, PackState::Charging, "setup must reach Charging");
    (engine, now)
}

#[test]
fn charge_terminates_on_cv_taper_and_inhibits_microcycling() {
    let config = profiles::synthetic_test();
    let (mut engine, mut now) = charging_engine([3_300; 4]);

    // CV tail: the fullest cell reaches the 4150 mV charge target while
    // charge current has tapered below the 2.5 A termination threshold.
    let full = [4_150, 4_150, 4_150, 4_150];
    let mut f = frame(config.series_count, &full, now);
    f.link_voltage = Some(MilliVolts(16_600));
    f.current = Some(MilliAmps(-2_000));
    now += 10;
    let out = engine.step(&f, BmsCommand::None, Milliseconds(now));
    assert_eq!(
        out.state,
        PackState::Standby,
        "taper at target voltage must terminate the cycle"
    );
    assert!(!out.charger_command.enabled);
    assert_eq!(out.contactor_command, bms_hal::ContactorCommand::OPEN);

    // The charger is still connected and pushing current — without the
    // inhibit the pack would micro-cycle around the target voltage.
    f.current = Some(MilliAmps(-5_000));
    for _ in 0..20 {
        now += 10;
        f.timestamp = Milliseconds(now);
        let out = engine.step(&f, BmsCommand::None, Milliseconds(now));
        assert_ne!(
            out.state,
            PackState::Charging,
            "recharge inhibit must prevent restart while the pack stays full"
        );
    }
}

#[test]
fn charging_continues_below_target_or_above_taper() {
    let config = profiles::synthetic_test();
    let (mut engine, mut now) = charging_engine([3_300; 4]);

    // Cells below the target even at zero current: not complete.
    let mut f = frame(config.series_count, &[4_100; 4], now);
    f.link_voltage = Some(MilliVolts(16_400));
    f.current = Some(MilliAmps(-500));
    now += 10;
    let out = engine.step(&f, BmsCommand::None, Milliseconds(now));
    assert_eq!(out.state, PackState::Charging);

    // At target but still pulling real current: the CV tail has not
    // tapered yet, so the cycle continues.
    let f2 = frame(config.series_count, &[4_150; 4], now);
    let mut f2 = f2;
    f2.link_voltage = Some(MilliVolts(16_600));
    f2.current = Some(MilliAmps(-8_000));
    now += 10;
    let out = engine.step(&f2, BmsCommand::None, Milliseconds(now));
    assert_eq!(out.state, PackState::Charging);
}

#[test]
fn recharge_inhibit_releases_after_meaningful_discharge() {
    let config = profiles::synthetic_test();
    let (mut engine, mut now) = charging_engine([3_300; 4]);

    // Terminate a cycle.
    let mut f = frame(config.series_count, &[4_150; 4], now);
    f.link_voltage = Some(MilliVolts(16_600));
    f.current = Some(MilliAmps(-1_000));
    now += 10;
    let out = engine.step(&f, BmsCommand::None, Milliseconds(now));
    assert_eq!(out.state, PackState::Standby);

    // Re-enable with no current flowing — the physical reality of open
    // contactors. The link starts low and rises once the precharge path
    // connects the pack, mirroring real hardware behavior.
    now += 10;
    let mut f = frame(config.series_count, &[3_150; 4], now);
    f.link_voltage = Some(MilliVolts(0));
    f.current = Some(MilliAmps(0));
    let out = engine.step(&f, BmsCommand::RequestEnable, Milliseconds(now));
    assert_eq!(out.state, PackState::Precharge);
    let mut reached_active = false;
    for _ in 0..200 {
        now += 10;
        f.timestamp = Milliseconds(now);
        let out = engine.step(&f, BmsCommand::None, Milliseconds(now));
        if out.contactor_command.precharge_closed {
            f.link_voltage = Some(MilliVolts(12_600));
        }
        if out.state == PackState::ActiveDischarge {
            reached_active = true;
            break;
        }
    }
    assert!(
        reached_active,
        "precharge must complete into ActiveDischarge"
    );

    // Discharge at 8 A: the estimate must fall through the 95% inhibit
    // threshold. Synthetic capacity is 10 Ah; stepping coarsely keeps
    // the test fast while the integrator does the same math.
    let mut entered_charging = false;
    for _ in 0..4_000 {
        now += 500;
        f.timestamp = Milliseconds(now);
        f.current = Some(MilliAmps(8_000));
        engine.step(&f, BmsCommand::None, Milliseconds(now));
        // Probe with charge current: once the inhibit releases, the
        // negative current transitions the machine into Charging.
        now += 10;
        f.timestamp = Milliseconds(now);
        f.current = Some(MilliAmps(-5_000));
        let probe = engine.step(&f, BmsCommand::None, Milliseconds(now));
        if probe.state == PackState::Charging {
            entered_charging = true;
            break;
        }
    }
    assert!(
        entered_charging,
        "inhibit must release once the pack has discharged below the hysteresis band"
    );
}

#[test]
fn charger_target_uses_charge_voltage_not_fault_threshold() {
    let config = profiles::synthetic_test();
    let command = crate::telemetry::charger_target(&config, MilliAmps(10_000), true);
    // 4 series cells at the 4150 mV end-of-charge target — not the
    // 4200 mV overvoltage fault threshold. Regulating at the fault
    // threshold would make protection the control loop.
    assert_eq!(command.target_voltage, MilliVolts(4_150 * 4));
    assert!(
        command.target_voltage.raw() < config.protection.cell_ov.raw() * config.series_count as i32
    );
}
