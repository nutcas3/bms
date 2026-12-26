use super::*;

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
