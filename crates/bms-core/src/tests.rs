use bms_hal::{
    CellMeasurement, DeciCelsius, MeasurementFrame, MilliAmps, MilliVolts, Milliseconds,
    PercentMilli,
};

use crate::balance::plan_balancing;
use crate::estimate::{PowerLimits, SocEstimator, lookup_ocv, power_limits};
use crate::fault::{FaultKind, FaultManager, FaultSet};
use crate::profiles;
use crate::state::BmsCommand;
use crate::telemetry::{charger_command_frame, encode_fast_frame};
use crate::{BmsEngine, Chemistry, PackState};

fn frame(config_cells: usize, voltages: &[i32], now: u64) -> MeasurementFrame {
    let mut frame = MeasurementFrame::new(Milliseconds(now), now as u32);
    for index in 0..config_cells {
        let mv = voltages.get(index).copied().unwrap_or(3_300);
        frame
            .cells
            .push(CellMeasurement::valid(MilliVolts(mv)))
            .ok()
            .unwrap();
    }
    frame.temperatures.push(DeciCelsius(250)).ok().unwrap();
    frame.pack_voltage = Some(MilliVolts(
        voltages.iter().take(config_cells).sum::<i32>()
            + 3_300 * (config_cells - voltages.len()) as i32,
    ));
    frame.link_voltage = Some(MilliVolts(0));
    frame.current = Some(MilliAmps(0));
    frame
}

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
fn fault_manager_trips_cell_overvoltage_after_debounce() {
    let config = profiles::synthetic_test();
    let mut manager = FaultManager::default();
    let mut values = [3_300, 3_300, 3_300, 4_300];
    let f0 = frame(config.series_count, &values, 0);
    assert!(
        !manager
            .evaluate(
                &config,
                &f0,
                Milliseconds(0),
                bms_hal::ContactorCommand::OPEN,
                true
            )
            .contains(FaultKind::CellOverVoltage)
    );
    values[3] = 4_300;
    let f1 = frame(config.series_count, &values, 10);
    assert!(
        manager
            .evaluate(
                &config,
                &f1,
                Milliseconds(10),
                bms_hal::ContactorCommand::OPEN,
                true
            )
            .contains(FaultKind::CellOverVoltage)
    );
}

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
fn balancing_mask_selects_high_cells_without_adjacent_pairs() {
    let config = profiles::synthetic_test();
    let values = [3_300, 3_340, 3_350, 3_300];
    let f = frame(config.series_count, &values, 0);
    let mask = plan_balancing(&config, &f, crate::FaultSet::NONE, PackState::Standby);
    assert!(mask.get(1));
    assert!(!mask.get(2), "adjacent cell should be suppressed");
    assert!(!mask.get(0));
}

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
fn voltage_faults_use_independent_recovery_hysteresis() {
    let config = profiles::synthetic_test();
    let mut manager = FaultManager::default();
    let mut values = [3_300, 3_300, 3_300, 4_300];
    let f0 = frame(config.series_count, &values, 0);
    manager.evaluate(
        &config,
        &f0,
        Milliseconds(0),
        bms_hal::ContactorCommand::OPEN,
        true,
    );
    let f1 = frame(config.series_count, &values, 10);
    assert!(
        manager
            .evaluate(
                &config,
                &f1,
                Milliseconds(10),
                bms_hal::ContactorCommand::OPEN,
                true
            )
            .contains(FaultKind::CellOverVoltage)
    );

    // 4100 mV is below the 4200 mV trip point but above the 4080 mV recovery
    // threshold, so the active fault must not flap off immediately.
    values[3] = 4_100;
    let f2 = frame(config.series_count, &values, 20);
    assert!(
        manager
            .evaluate(
                &config,
                &f2,
                Milliseconds(20),
                bms_hal::ContactorCommand::OPEN,
                true
            )
            .contains(FaultKind::CellOverVoltage)
    );

    values[3] = 4_000;
    let f3 = frame(config.series_count, &values, 30);
    assert!(
        manager
            .evaluate(
                &config,
                &f3,
                Milliseconds(30),
                bms_hal::ContactorCommand::OPEN,
                true
            )
            .contains(FaultKind::CellOverVoltage),
        "recovery debounce should still be running"
    );
    let f4 = frame(config.series_count, &values, 40);
    assert!(
        !manager
            .evaluate(
                &config,
                &f4,
                Milliseconds(40),
                bms_hal::ContactorCommand::OPEN,
                true
            )
            .contains(FaultKind::CellOverVoltage)
    );
}

#[test]
fn external_recoverable_latch_can_clear_but_weld_cannot() {
    let mut manager = FaultManager::default();
    manager.raise_external(FaultKind::PrechargeTimeout);
    assert!(manager.latched.contains(FaultKind::PrechargeTimeout));
    manager.clear_recoverable_latches();
    assert!(!manager.latched.contains(FaultKind::PrechargeTimeout));

    manager.raise_external(FaultKind::WeldedContactor);
    manager.clear_recoverable_latches();
    assert!(manager.latched.contains(FaultKind::WeldedContactor));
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
fn internal_resistance_uses_milliohm_scaling() {
    let config = profiles::synthetic_test();
    let mut estimator = SocEstimator::new(PercentMilli::clamped(50_000));
    let values_high = [3_300, 3_300, 3_300, 3_300];
    let mut f0 = frame(config.series_count, &values_high, 0);
    f0.current = Some(MilliAmps(0));
    estimator.update(&config, &f0, Milliseconds(0));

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

#[test]
fn invalid_measurements_disable_balancing() {
    let config = profiles::synthetic_test();
    let values = [3_300, 3_350, 3_300, 3_300];
    let mut f = frame(config.series_count, &values, 0);
    f.cells[1].valid = false;
    let mask = plan_balancing(&config, &f, crate::FaultSet::NONE, PackState::Charging);
    assert_eq!(mask.enabled_count(), 0);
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
fn post_open_link_voltage_that_does_not_decay_is_reported_welded() {
    use crate::contactor::PrechargeSequencer;
    let config = profiles::synthetic_test();
    let mut seq = PrechargeSequencer::default();
    let values = [3_300, 3_300, 3_300, 3_300];
    // Link is low before closing so the pre-close welded check passes.
    let mut closed_frame = frame(config.series_count, &values, 0);
    closed_frame.link_voltage = Some(MilliVolts(0));
    seq.step(&config.precharge, &closed_frame, Milliseconds(0), true);

    // After opening, the link voltage stays stuck near pack voltage.
    let mut f = frame(config.series_count, &values, 0);
    f.link_voltage = Some(MilliVolts(12_000));
    seq.step(&config.precharge, &f, Milliseconds(1), false);
    let mut welded_step = None;
    for t in 2..60 {
        let out = seq.step(&config.precharge, &f, Milliseconds(t), false);
        if out.suspected_welded {
            welded_step = Some(t);
            break;
        }
    }
    assert!(
        welded_step.is_some(),
        "a link voltage stuck at pack voltage after opening must be reported as welded"
    );
    assert!(welded_step.unwrap() > config.precharge.weld_check_ms as u64);
}

#[test]
fn post_open_decayed_link_is_not_reported_welded() {
    use crate::contactor::PrechargeSequencer;
    let config = profiles::synthetic_test();
    let mut seq = PrechargeSequencer::default();
    let values = [3_300, 3_300, 3_300, 3_300];
    let mut f = frame(config.series_count, &values, 0);
    f.link_voltage = Some(MilliVolts(2_000));

    seq.step(&config.precharge, &f, Milliseconds(0), true);
    seq.step(&config.precharge, &f, Milliseconds(1), false);
    for t in 2..60 {
        let out = seq.step(&config.precharge, &f, Milliseconds(t), false);
        assert!(!out.suspected_welded);
    }
}

#[test]
fn contactor_feedback_mismatch_trips_contactor_fault() {
    let config = profiles::synthetic_test();
    let mut manager = FaultManager::default();
    let values = [3_300, 3_300, 3_300, 3_300];
    let mut f = frame(config.series_count, &values, 0);
    f.contactor_feedback = Some(bms_hal::ContactorFeedback {
        negative_closed: false,
        precharge_closed: false,
        main_positive_closed: false,
        auxiliary_feedback_valid: true,
    });
    let command = bms_hal::ContactorCommand {
        negative_closed: true,
        precharge_closed: false,
        main_positive_closed: true,
    };
    manager.evaluate(&config, &f, Milliseconds(0), command, true);
    let out = manager.evaluate(&config, &f, Milliseconds(10), command, true);
    assert!(out.contains(FaultKind::ContactorFault));
}

#[test]
fn main_feedback_closed_while_commanded_open_latches_welded() {
    let config = profiles::synthetic_test();
    let mut manager = FaultManager::default();
    let values = [3_300, 3_300, 3_300, 3_300];
    let mut f = frame(config.series_count, &values, 0);
    f.contactor_feedback = Some(bms_hal::ContactorFeedback {
        negative_closed: false,
        precharge_closed: false,
        main_positive_closed: true,
        auxiliary_feedback_valid: true,
    });
    manager.evaluate(
        &config,
        &f,
        Milliseconds(0),
        bms_hal::ContactorCommand::OPEN,
        true,
    );
    manager.evaluate(
        &config,
        &f,
        Milliseconds(10),
        bms_hal::ContactorCommand::OPEN,
        true,
    );
    assert!(manager.latched.contains(FaultKind::WeldedContactor));
}

#[test]
fn parallel_capacity_slows_coulomb_counting_drain() {
    let mut config = profiles::synthetic_test();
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
fn balancing_hysteresis_holds_cell_until_below_half_delta() {
    use crate::balance::BalancingController;
    let config = profiles::synthetic_test();
    let mut controller = BalancingController::new();
    // Cell 0 is 35 mV above the 3300 mV minimum: above the 30 mV entry delta.
    let values = [3_335, 3_300, 3_300, 3_300];
    let f = frame(config.series_count, &values, 0);
    let mask = controller.update(
        &config,
        &f,
        FaultSet::default(),
        PackState::Standby,
        Milliseconds(0),
    );
    assert!(mask.get(0));

    // At 20 mV above minimum the cell is below the entry delta but above the
    // 15 mV exit threshold: hysteresis keeps it balancing after refresh.
    let values = [3_320, 3_300, 3_300, 3_300];
    let f = frame(config.series_count, &values, 0);
    let mask = controller.update(
        &config,
        &f,
        FaultSet::default(),
        PackState::Standby,
        Milliseconds(config.balancing.refresh_ms as u64 + 1),
    );
    assert!(mask.get(0), "hysteresis must keep balancing active");

    // At 10 mV above minimum the cell is below the exit threshold: it stops.
    let values = [3_310, 3_300, 3_300, 3_300];
    let f = frame(config.series_count, &values, 0);
    let mask = controller.update(
        &config,
        &f,
        FaultSet::default(),
        PackState::Standby,
        Milliseconds((config.balancing.refresh_ms as u64 + 1) * 2),
    );
    assert!(!mask.get(0));
}

#[test]
fn balancing_mask_is_held_stable_between_refreshes() {
    use crate::balance::BalancingController;
    let config = profiles::synthetic_test();
    let mut controller = BalancingController::new();
    let values = [3_335, 3_300, 3_300, 3_300];
    let f = frame(config.series_count, &values, 0);
    controller.update(
        &config,
        &f,
        FaultSet::default(),
        PackState::Standby,
        Milliseconds(0),
    );

    // One step later, before the refresh interval expires, even a frame that
    // would no longer trigger entry must keep the previous mask.
    let values = [3_300, 3_300, 3_300, 3_300];
    let f = frame(config.series_count, &values, 0);
    let mask = controller.update(
        &config,
        &f,
        FaultSet::default(),
        PackState::Standby,
        Milliseconds(1),
    );
    assert!(mask.get(0), "mask must be held stable between refreshes");
}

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

fn engine_in_standby() -> (BmsEngine, u64) {
    let config = profiles::synthetic_test();
    let cells = config.series_count;
    let mut engine = BmsEngine::new(config).unwrap();
    let mut now = 0u64;
    // Step until SelfTest completes into Standby.
    for _ in 0..8 {
        let f = frame(cells, &[3_300; 4], now);
        engine.step(&f, BmsCommand::None, bms_hal::Milliseconds(now));
        now += 10;
    }
    (engine, now)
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
