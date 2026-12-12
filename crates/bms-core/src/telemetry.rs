use bms_hal::{ChargerCommand, MilliAmps, MilliVolts, PercentMilli};

use crate::config::PackConfig;
use crate::estimate::PowerLimits;
use crate::fault::FaultSet;
use crate::state::PackState;

#[derive(Copy, Clone, Debug, Default)]
pub struct TelemetrySnapshot {
    pub state: PackState,
    pub soc: PercentMilli,
    pub pack_voltage: MilliVolts,
    pub current: MilliAmps,
    pub min_cell: MilliVolts,
    pub max_cell: MilliVolts,
    pub faults: FaultSet,
    pub power_limits: PowerLimits,
    pub balancing_count: u8,
}

pub fn encode_fast_frame(snapshot: &TelemetrySnapshot) -> [u8; 8] {
    let pack_dv = (snapshot.pack_voltage.raw() / 100).clamp(0, u16::MAX as i32) as u16;
    let current_da = (snapshot.current.raw() / 100).clamp(i16::MIN as i32, i16::MAX as i32) as i16;
    [
        (pack_dv & 0xff) as u8,
        (pack_dv >> 8) as u8,
        (current_da & 0xff) as u8,
        ((current_da >> 8) & 0xff) as u8,
        (snapshot.soc.raw() / 1000).clamp(0, 100) as u8,
        (snapshot.faults.0 & 0xff) as u8,
        ((snapshot.faults.0 >> 8) & 0xff) as u8,
        ((snapshot.state as u8) << 4) | (snapshot.balancing_count.min(15)),
    ]
}

pub fn encode_cell_frame(
    index: u8,
    voltage: MilliVolts,
    temperature_deci_c: i16,
    flags: u8,
) -> [u8; 8] {
    let mv = voltage.raw().clamp(0, u16::MAX as i32) as u16;
    [
        index,
        (mv & 0xff) as u8,
        (mv >> 8) as u8,
        (temperature_deci_c & 0xff) as u8,
        ((temperature_deci_c >> 8) & 0xff) as u8,
        flags,
        0,
        0,
    ]
}

pub fn charger_command_frame(command: ChargerCommand) -> [u8; 8] {
    let voltage_dv = (command.target_voltage.raw() / 100).clamp(0, u16::MAX as i32) as u16;
    let current_da = (command.current_limit.raw() / 100).clamp(0, u16::MAX as i32) as u16;
    [
        (voltage_dv >> 8) as u8,
        (voltage_dv & 0xff) as u8,
        (current_da >> 8) as u8,
        (current_da & 0xff) as u8,
        if command.enabled { 0 } else { 1 },
        0,
        0,
        0,
    ]
}

pub fn charger_target(
    config: &PackConfig,
    current_limit: MilliAmps,
    enabled: bool,
) -> ChargerCommand {
    ChargerCommand {
        enabled,
        target_voltage: MilliVolts(config.protection.cell_ov.raw() * config.series_count as i32),
        current_limit,
    }
}
