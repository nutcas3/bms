use super::*;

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
fn invalid_measurements_disable_balancing() {
    let config = profiles::synthetic_test();
    let values = [3_300, 3_350, 3_300, 3_300];
    let mut f = frame(config.series_count, &values, 0);
    f.cells[1].valid = false;
    let mask = plan_balancing(&config, &f, crate::FaultSet::NONE, PackState::Charging);
    assert_eq!(mask.enabled_count(), 0);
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
