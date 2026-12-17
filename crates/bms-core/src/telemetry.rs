use bms_hal::{ChargerCommand, MilliAmps, MilliVolts, Milliseconds, PercentMilli};

use crate::state::BmsCommand;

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

/// Encodes the slow status frame: full fault bitset, power limits and the
/// highest/lowest cell voltages for detailed diagnostics.
pub fn encode_slow_frame(snapshot: &TelemetrySnapshot) -> [u8; 8] {
    let ccl_da = (snapshot.power_limits.charge.raw() / 100).clamp(0, u16::MAX as i32) as u16;
    let dcl_da = (snapshot.power_limits.discharge.raw() / 100).clamp(0, u16::MAX as i32) as u16;
    [
        (snapshot.faults.0 & 0xff) as u8,
        ((snapshot.faults.0 >> 8) & 0xff) as u8,
        ((snapshot.faults.0 >> 16) & 0xff) as u8,
        ((snapshot.faults.0 >> 24) & 0xff) as u8,
        (ccl_da & 0xff) as u8,
        (ccl_da >> 8) as u8,
        (dcl_da & 0xff) as u8,
        (dcl_da >> 8) as u8,
    ]
}

/// Which frames are due for transmission in the current step.
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct FrameSchedule {
    pub fast: bool,
    pub slow: bool,
    /// Rotating index of the next cell to broadcast, if any is due.
    pub cell_index: Option<u8>,
    pub charger: bool,
}

/// Deterministic fast/slow/cell-frame scheduler. The fast and slow periods
/// come from the telemetry configuration; cell frames rotate through the
/// series string one index per slow period so full-pack visibility does not
/// depend on CAN bandwidth-heavy broadcasts.
pub struct FrameScheduler {
    series_count: usize,
    fast_period_ms: u32,
    slow_period_ms: u32,
    last_fast: Option<Milliseconds>,
    last_slow: Option<Milliseconds>,
    next_cell: u8,
}

impl FrameScheduler {
    pub fn new(series_count: usize, fast_period_ms: u32, slow_period_ms: u32) -> Self {
        Self {
            series_count,
            fast_period_ms,
            slow_period_ms,
            last_fast: None,
            last_slow: None,
            next_cell: 0,
        }
    }

    pub fn update(&mut self, now: Milliseconds) -> FrameSchedule {
        let mut schedule = FrameSchedule::default();
        let fast_due = self
            .last_fast
            .is_none_or(|last| now.raw().saturating_sub(last.raw()) >= self.fast_period_ms as u64);
        if fast_due {
            schedule.fast = true;
            schedule.charger = true;
            self.last_fast = Some(now);
        }
        let slow_due = self
            .last_slow
            .is_none_or(|last| now.raw().saturating_sub(last.raw()) >= self.slow_period_ms as u64);
        if slow_due {
            schedule.slow = true;
            if self.series_count > 0 {
                schedule.cell_index = Some(self.next_cell);
                self.next_cell = (self.next_cell + 1) % self.series_count as u8;
            }
            self.last_slow = Some(now);
        }
        schedule
    }
}

/// CAN command identifiers understood by the BMS, byte 0 of a command frame.
pub const CAN_CMD_ENABLE: u8 = 1;
pub const CAN_CMD_DISABLE: u8 = 2;
pub const CAN_CMD_CHARGE: u8 = 3;
pub const CAN_CMD_CLEAR_FAULTS: u8 = 4;
pub const CAN_CMD_SLEEP: u8 = 5;

/// Decodes a host-issued CAN command frame. Returns `None` for empty frames
/// or unknown command bytes so malformed traffic can never trigger actions.
pub fn decode_command_frame(data: &[u8]) -> Option<BmsCommand> {
    match *data.first()? {
        CAN_CMD_ENABLE => Some(BmsCommand::RequestEnable),
        CAN_CMD_DISABLE => Some(BmsCommand::RequestShutdown),
        CAN_CMD_CHARGE => Some(BmsCommand::RequestCharge),
        CAN_CMD_CLEAR_FAULTS => Some(BmsCommand::ClearFaults),
        CAN_CMD_SLEEP => Some(BmsCommand::RequestSleep),
        _ => None,
    }
}
