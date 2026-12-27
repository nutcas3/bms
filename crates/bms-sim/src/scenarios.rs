use bms_core::profiles;
use bms_core::{BmsCommand, BmsEngine, PackConfig, PackState};
use bms_hal::Milliseconds;

use crate::afe::SimulatedAfe;
use crate::pack::VirtualPack;

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum Scenario {
    NormalDischarge,
    ChargeBalancing,
    PrechargeTimeout,
    WeldedContactor,
    AfeCommunicationLoss,
    CellOverVoltage,
    CellUnderVoltage,
    Overtemperature,
    DischargeOverCurrent,
    InvalidMeasurements,
    OpenWire,
    HvilOpen,
    IsolationFault,
    FaultRecovery,
    Undertemperature,
    ChargeOverCurrent,
    PrechargeBackout,
}

#[derive(Clone, Debug)]
pub struct SimulationRow {
    pub time_ms: u64,
    pub state: PackState,
    pub soc_percent: f32,
    pub pack_voltage: f32,
    pub link_voltage: f32,
    pub current_a: f32,
    pub min_cell_mv: i32,
    pub max_cell_mv: i32,
    pub faults: u32,
    pub contactors: (bool, bool, bool),
    pub balancing_count: u8,
    pub ccl_a: f32,
    pub dcl_a: f32,
    /// Newest diagnostic trouble code broadcast since the previous row, if
    /// any: (dtc code, occurrence count, status bitmask).
    pub dtc: Option<(u16, u16, u8)>,
}

pub fn profile_by_name(name: &str) -> Option<PackConfig> {
    match name {
        "lfp16" | "lfp" => Some(profiles::lfp_16s_48v()),
        "liion32" | "liion" => Some(profiles::liion_32s_ev()),
        "formula" | "formula-hv" | "hv" => Some(profiles::formula_hv_7x16_nmc()),
        "synthetic" | "test" => Some(profiles::synthetic_test()),
        _ => None,
    }
}

pub fn scenario_by_name(name: &str) -> Option<Scenario> {
    match name {
        "discharge" | "normal" => Some(Scenario::NormalDischarge),
        "charge" | "balancing" => Some(Scenario::ChargeBalancing),
        "precharge-timeout" => Some(Scenario::PrechargeTimeout),
        "welded" | "welded-contactor" => Some(Scenario::WeldedContactor),
        "comms-loss" | "afe-loss" => Some(Scenario::AfeCommunicationLoss),
        "cell-ov" | "overvoltage" => Some(Scenario::CellOverVoltage),
        "cell-uv" | "undervoltage" => Some(Scenario::CellUnderVoltage),
        "overtemp" | "overtemperature" => Some(Scenario::Overtemperature),
        "overcurrent" | "discharge-overcurrent" => Some(Scenario::DischargeOverCurrent),
        "invalid" | "invalid-measurements" => Some(Scenario::InvalidMeasurements),
        "open-wire" => Some(Scenario::OpenWire),
        "hvil" | "hvil-open" => Some(Scenario::HvilOpen),
        "isolation" | "isolation-fault" => Some(Scenario::IsolationFault),
        "recovery" | "fault-recovery" => Some(Scenario::FaultRecovery),
        "undertemp" | "undertemperature" => Some(Scenario::Undertemperature),
        "charge-overcurrent" => Some(Scenario::ChargeOverCurrent),
        "precharge-backout" => Some(Scenario::PrechargeBackout),
        _ => None,
    }
}

pub fn run_scenario(
    config: PackConfig,
    scenario: Scenario,
    steps: usize,
    dt_ms: u64,
) -> Vec<SimulationRow> {
    run_scenario_with_diagnostics(config, scenario, steps, dt_ms).0
}

/// Owns the virtual hardware for one scenario run and produces the
/// per-tick stimulus: measurement frame plus host command. Extracted so
/// the scenario runner and the HIL recorder drive bit-identical engines;
/// any stimulus change must happen here, once.
pub struct ScenarioStimulus {
    afe: SimulatedAfe,
    scenario: Scenario,
    pending_current: i32,
}

pub fn scenario_stimulus(scenario: Scenario, config: PackConfig) -> ScenarioStimulus {
    let mut pack = VirtualPack::from_config(config);
    pack.precharge_disabled = scenario == Scenario::PrechargeTimeout;
    if scenario == Scenario::WeldedContactor {
        pack.link_voltage = pack.pack_voltage(0);
        pack.welded_contactor = true;
    }
    ScenarioStimulus {
        afe: SimulatedAfe::new(pack),
        scenario,
        pending_current: 0,
    }
}

impl ScenarioStimulus {
    /// Produces the measurement frame and host command for tick `now`.
    pub fn tick(&mut self, now: u64) -> (bms_hal::MeasurementFrame, BmsCommand) {
        let scenario = self.scenario;
        let current = match scenario {
            Scenario::ChargeBalancing => -10_000,
            Scenario::NormalDischarge | Scenario::CellUnderVoltage => 15_000,
            Scenario::DischargeOverCurrent => {
                if now > 100 {
                    200_000
                } else {
                    15_000
                }
            }
            Scenario::ChargeOverCurrent => {
                if now > 100 {
                    -200_000
                } else {
                    -10_000
                }
            }
            _ => 0,
        };
        self.afe.communication_ok = !(scenario == Scenario::AfeCommunicationLoss && now > 100);
        if scenario == Scenario::CellUnderVoltage
            && now >= 150
            && let Some(cell) = self.afe.pack.cells.first_mut()
        {
            cell.soc = bms_hal::PercentMilli::clamped(1_000);
        }
        if scenario == Scenario::CellOverVoltage
            && now >= 150
            && let Some(cell) = self.afe.pack.cells.first_mut()
        {
            cell.soc = bms_hal::PercentMilli::clamped(100_000);
        }
        if scenario == Scenario::FaultRecovery
            && let Some(cell) = self.afe.pack.cells.first_mut()
        {
            // Overvoltage only between t=100 and t=400 so the recoverable
            // trip must first engage and then clear after the stimulus ends.
            cell.soc = if (100..400).contains(&now) {
                bms_hal::PercentMilli::clamped(100_000)
            } else {
                bms_hal::PercentMilli::clamped(60_000)
            };
        }
        if scenario == Scenario::Overtemperature && now > 100 {
            // 850 deci-Celsius (85 C) is far above the balancing and
            // protection thresholds of every profile.
            self.afe.pack.temperature_deci_c = 850;
        }
        if scenario == Scenario::Undertemperature && now > 100 {
            // -150 deci-Celsius (-15 C) is below every profile's limit.
            self.afe.pack.temperature_deci_c = -150;
        }
        self.afe.invalidate_measurements = scenario == Scenario::InvalidMeasurements && now > 100;
        self.afe.open_wire_cell = if scenario == Scenario::OpenWire && now > 100 {
            Some(1)
        } else {
            None
        };
        self.afe.hvil_closed = !(scenario == Scenario::HvilOpen && now > 100);
        self.afe.isolation_ok = !(scenario == Scenario::IsolationFault && now > 100);
        let frame = self.afe.frame(current, now);
        let command = if scenario == Scenario::PrechargeBackout && now == 60 {
            // Operator changes their mind in the middle of precharge: the
            // sequencer must back out cleanly instead of welding itself
            // into a half-closed configuration.
            BmsCommand::RequestShutdown
        } else if now == 20 {
            if scenario == Scenario::ChargeBalancing {
                BmsCommand::RequestCharge
            } else {
                BmsCommand::RequestEnable
            }
        } else {
            BmsCommand::None
        };
        self.pending_current = current;
        (frame, command)
    }

    /// Steps the virtual hardware after the engine output is known.
    pub fn advance(&mut self, output: &bms_core::EngineOutput, _now: u64, dt_ms: u64) {
        self.afe.pack.balancing_mask = output.balancing_mask.clone();
        self.afe
            .pack
            .step(output.contactor_command, self.pending_current, dt_ms);
    }
}

/// Runs a scenario and additionally returns a clone of the engine's
/// diagnostic log so host tooling can inspect freeze frames after the run.
pub fn run_scenario_with_diagnostics(
    config: PackConfig,
    scenario: Scenario,
    steps: usize,
    dt_ms: u64,
) -> (Vec<SimulationRow>, bms_core::diagnostics::DiagnosticLog) {
    let mut engine = BmsEngine::new(config.clone()).expect("valid profile");
    let mut stimulus = scenario_stimulus(scenario, config);
    let mut rows = Vec::new();
    // DTC broadcasts are sparse edge events; capture them every step and
    // flush into the next emitted row so sampling never loses one.
    let mut pending_dtc: Option<(u16, u16, u8)> = None;
    for step in 0..steps {
        let now = step as u64 * dt_ms;
        let (frame, command) = stimulus.tick(now);
        let output = engine.step(&frame, command, Milliseconds(now));
        if output.newest_dtc.is_some() {
            pending_dtc = output.newest_dtc;
        }

        if step % 10 == 0 || step + 1 == steps {
            rows.push(SimulationRow {
                time_ms: now,
                state: output.state,
                soc_percent: output.telemetry.soc.as_percent(),
                pack_voltage: output.telemetry.pack_voltage.as_volts(),
                link_voltage: frame.link_voltage.unwrap_or_default().as_volts(),
                current_a: output.telemetry.current.as_amps(),
                min_cell_mv: output.telemetry.min_cell.raw(),
                max_cell_mv: output.telemetry.max_cell.raw(),
                faults: output.telemetry.faults.0,
                contactors: (
                    output.contactor_command.negative_closed,
                    output.contactor_command.precharge_closed,
                    output.contactor_command.main_positive_closed,
                ),
                balancing_count: output.telemetry.balancing_count,
                ccl_a: output.power_limits.charge.as_amps(),
                dcl_a: output.power_limits.discharge.as_amps(),
                dtc: pending_dtc.take(),
            });
        }

        stimulus.advance(&output, now, dt_ms);
    }

    (rows, engine.diagnostics().clone())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::scenarios;

    #[test]
    fn normal_discharge_reaches_active_state() {
        let rows = scenarios::run_scenario(
            profiles::synthetic_test(),
            Scenario::NormalDischarge,
            100,
            10,
        );
        assert!(
            rows.iter()
                .any(|row| row.state == PackState::ActiveDischarge)
        );
        assert!(rows.iter().all(|row| row.faults == 0));
    }

    #[test]
    fn charge_to_full_terminates_without_overvoltage_fault() {
        // End-to-end charge cycle driving the engine against the virtual
        // pack directly, with a CC/CV charger model that obeys the
        // engine's charger command: constant current until the pack
        // approaches the target voltage, proportional taper in the CV
        // region, zero output once the BMS disables the charger.
        // Validates the termination path against real cell dynamics —
        // critically that a full charge completes WITHOUT the
        // overvoltage fault ever tripping. Before the charge-voltage
        // config existed, the target sat at the fault threshold and
        // protection was the only thing ending a charge.
        let config = profiles::synthetic_test();
        let mut engine = BmsEngine::new(config.clone()).expect("valid profile");
        let mut afe =
            crate::afe::SimulatedAfe::new(crate::pack::VirtualPack::from_config(config.clone()));
        // Nearly full so the test length stays reasonable, with enough
        // headroom for a real CC phase before the taper region.
        for cell in afe.pack.cells.iter_mut() {
            cell.soc = bms_hal::PercentMilli::clamped(95_000);
        }
        let target_mv = config.protection.charge_cell_mv.raw() * config.series_count as i32;
        let dt = 10u64;
        let mut applied_current = 0i32;
        let mut saw_charging = false;
        let mut terminated = false;
        let mut ov_fault_seen = false;
        let mut charger_disabled_at_end = false;
        for step in 0..120_000u32 {
            let now = step as u64 * dt;
            let frame = afe.frame(applied_current, now);
            let command = if now == 20 {
                BmsCommand::RequestCharge
            } else {
                BmsCommand::None
            };
            let output = engine.step(&frame, command, Milliseconds(now));
            if output.state == PackState::Charging {
                saw_charging = true;
            }
            if output.telemetry.faults.0 & 1 != 0 {
                ov_fault_seen = true;
            }
            afe.pack.balancing_mask = output.balancing_mask.clone();
            afe.pack.step(output.contactor_command, applied_current, dt);
            // CC/CV charger emulation responding to the engine command.
            // Real chargers voltage-regulate in the CV region: they hold
            // the pack terminals at the target voltage and the current
            // decays on its own as the cells saturate. Modeled as a tight
            // proportional band — 20 mV of droop across the full current
            // range — rather than a wide droop, which would pin the pack
            // below the target forever regardless of saturation.
            if output.charger_command.enabled {
                let pack_mv = output.telemetry.pack_voltage.raw();
                let headroom = target_mv - pack_mv;
                let limit = output.charger_command.current_limit.raw().min(20_000);
                applied_current = -(limit as i64 * headroom.clamp(0, 20) as i64 / 20) as i32;
            } else {
                applied_current = 0;
            }
            if saw_charging && output.state == PackState::Standby {
                terminated = true;
                charger_disabled_at_end = !output.charger_command.enabled;
                break;
            }
        }
        assert!(saw_charging, "the cycle must pass through Charging");
        assert!(terminated, "the cycle must terminate back to Standby");
        assert!(
            charger_disabled_at_end,
            "termination must disable the charger output"
        );
        assert!(
            !ov_fault_seen,
            "a full charge must complete without tripping overvoltage protection"
        );
    }

    #[test]
    fn charge_scenario_enables_balancing() {
        let rows = scenarios::run_scenario(
            profiles::synthetic_test(),
            Scenario::ChargeBalancing,
            150,
            10,
        );
        assert!(rows.iter().any(|row| row.state == PackState::Charging));
        assert!(rows.iter().any(|row| row.balancing_count > 0));
    }

    #[test]
    fn precharge_timeout_latches_fault() {
        let rows = scenarios::run_scenario(
            profiles::synthetic_test(),
            Scenario::PrechargeTimeout,
            180,
            10,
        );
        let last = rows.last().unwrap();
        assert_eq!(last.state, PackState::FaultLatched);
        assert_ne!(last.faults & (1 << 13), 0);
    }

    #[test]
    fn welded_contactor_latches_fault() {
        let rows = scenarios::run_scenario(
            profiles::synthetic_test(),
            Scenario::WeldedContactor,
            100,
            10,
        );
        let last = rows.last().unwrap();
        assert_eq!(last.state, PackState::FaultLatched);
        assert_ne!(last.faults & (1 << 14), 0);
    }

    #[test]
    fn communication_loss_opens_contactors() {
        let rows = scenarios::run_scenario(
            profiles::synthetic_test(),
            Scenario::AfeCommunicationLoss,
            180,
            10,
        );
        let last = rows.last().unwrap();
        assert_eq!(last.state, PackState::FaultLatched);
        assert_eq!(last.contactors, (false, false, false));
    }

    #[test]
    fn undervoltage_eventually_trips() {
        let rows = scenarios::run_scenario(
            profiles::synthetic_test(),
            Scenario::CellUnderVoltage,
            180,
            10,
        );
        assert!(rows.iter().any(|row| row.state == PackState::FaultLatched));
    }
    #[test]
    fn overtemperature_trips_fault() {
        let rows = run_scenario(
            profiles::synthetic_test(),
            Scenario::Overtemperature,
            150,
            10,
        );
        assert!(
            rows.iter().any(|row| row.faults != 0),
            "overtemperature stimulus must raise a fault"
        );
    }

    #[test]
    fn discharge_overcurrent_trips_fault() {
        let rows = run_scenario(
            profiles::synthetic_test(),
            Scenario::DischargeOverCurrent,
            150,
            10,
        );
        assert!(
            rows.iter().any(|row| row.faults != 0),
            "200 A through a small test pack must raise an overcurrent fault"
        );
    }

    #[test]
    fn invalid_measurements_trip_fault() {
        let rows = run_scenario(
            profiles::synthetic_test(),
            Scenario::InvalidMeasurements,
            150,
            10,
        );
        assert!(rows.iter().any(|row| row.faults != 0));
    }

    #[test]
    fn open_wire_trips_fault() {
        let rows = run_scenario(profiles::synthetic_test(), Scenario::OpenWire, 150, 10);
        assert!(rows.iter().any(|row| row.faults != 0));
    }

    #[test]
    fn hvil_open_trips_fault() {
        let rows = run_scenario(profiles::synthetic_test(), Scenario::HvilOpen, 150, 10);
        assert!(rows.iter().any(|row| row.faults != 0));
    }

    #[test]
    fn isolation_fault_trips() {
        let rows = run_scenario(
            profiles::synthetic_test(),
            Scenario::IsolationFault,
            150,
            10,
        );
        assert!(rows.iter().any(|row| row.faults != 0));
    }

    #[test]
    fn fault_recovery_clears_after_stimulus_ends() {
        let rows = run_scenario(profiles::synthetic_test(), Scenario::FaultRecovery, 200, 10);
        let faulted = rows.iter().any(|row| row.faults != 0);
        assert!(faulted, "the overvoltage stimulus must raise a fault");
        let last = rows.last().unwrap();
        assert_eq!(
            last.faults, 0,
            "once the stimulus ends the recoverable fault must clear"
        );
    }
    #[test]
    fn undertemperature_raises_warning_or_fault() {
        let rows = run_scenario(
            profiles::synthetic_test(),
            Scenario::Undertemperature,
            150,
            10,
        );
        assert!(rows.iter().any(|row| row.faults != 0));
    }

    #[test]
    fn charge_overcurrent_trips_fault() {
        let rows = run_scenario(
            profiles::synthetic_test(),
            Scenario::ChargeOverCurrent,
            150,
            10,
        );
        assert!(
            rows.iter().any(|row| row.faults != 0),
            "-200 A charge must raise a charge overcurrent fault"
        );
    }

    #[test]
    fn precharge_backout_leaves_contactors_open_without_latching() {
        let rows = run_scenario(
            profiles::synthetic_test(),
            Scenario::PrechargeBackout,
            150,
            10,
        );
        let last = rows.last().unwrap();
        assert_eq!(
            last.contactors,
            (false, false, false),
            "backing out of precharge must leave all contactors open"
        );
        assert_eq!(
            last.faults, 0,
            "a clean operator backout must not be treated as a fault"
        );
    }
}
