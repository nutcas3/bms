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
        _ => None,
    }
}

pub fn run_scenario(
    config: PackConfig,
    scenario: Scenario,
    steps: usize,
    dt_ms: u64,
) -> Vec<SimulationRow> {
    let mut pack = VirtualPack::from_config(config.clone());
    pack.precharge_disabled = scenario == Scenario::PrechargeTimeout;
    if scenario == Scenario::WeldedContactor {
        pack.link_voltage = pack.pack_voltage(0);
        pack.welded_contactor = true;
    }
    if scenario == Scenario::CellOverVoltage
        && let Some(cell) = pack.cells.first_mut()
    {
        cell.soc = bms_hal::PercentMilli::clamped(100_000);
    }

    let mut afe = SimulatedAfe::new(pack);
    let mut engine = BmsEngine::new(config.clone()).expect("valid profile");
    let mut rows = Vec::new();
    for step in 0..steps {
        let now = step as u64 * dt_ms;
        let current = match scenario {
            Scenario::ChargeBalancing => -20_000,
            Scenario::NormalDischarge | Scenario::CellUnderVoltage => 15_000,
            _ => 0,
        };
        afe.communication_ok = !(scenario == Scenario::AfeCommunicationLoss && now > 100);
        if scenario == Scenario::CellUnderVoltage
            && now >= 150
            && let Some(cell) = afe.pack.cells.first_mut()
        {
            cell.soc = bms_hal::PercentMilli::clamped(1_000);
        }
        let frame = afe.frame(current, now);
        let bms_command = if now == 20 {
            if scenario == Scenario::ChargeBalancing {
                BmsCommand::RequestCharge
            } else {
                BmsCommand::RequestEnable
            }
        } else {
            BmsCommand::None
        };
        let output = engine.step(&frame, bms_command, Milliseconds(now));
        let command = output.contactor_command;
        let output_mask = output.balancing_mask.clone();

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
            });
        }

        afe.pack.balancing_mask = output_mask.clone();
        afe.pack.step(command, current, dt_ms);
    }

    rows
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
}
