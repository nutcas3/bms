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
        target_voltage: MilliVolts(
            config.protection.charge_cell_mv.raw() * config.series_count as i32,
        ),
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

/// DTC frame status bit: the fault condition is currently active.
pub const DTC_STATUS_ACTIVE: u8 = 0x01;
/// DTC frame status bit: the fault has been latched by the fault manager.
pub const DTC_STATUS_LATCHED: u8 = 0x02;
/// DTC frame status bit: the fault condition has healed since latching.
pub const DTC_STATUS_HEALED: u8 = 0x04;

/// Encodes a diagnostic-trouble-code broadcast frame. Layout,
/// little-endian: bytes 0-1 DTC code, bytes 2-3 occurrence count, byte 4
/// status bitmask (DTC_STATUS_*), bytes 5-7 reserved zero so the
/// failure-type byte of a future UDS-compatible 3-byte DTC stays free.
pub fn encode_dtc_frame(code: u16, occurrence: u16, status: u8) -> [u8; 8] {
    [
        (code & 0xff) as u8,
        (code >> 8) as u8,
        (occurrence & 0xff) as u8,
        (occurrence >> 8) as u8,
        status,
        0,
        0,
        0,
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
    /// A diagnostic trouble code broadcast is due this tick.
    pub dtc: bool,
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
    dtc_pending: bool,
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
            dtc_pending: false,
        }
    }

    /// Flags that a diagnostic trouble code should be broadcast at the
    /// next slow-frame boundary. The broadcast is an edge, not a level:
    /// once emitted the pending flag clears and a new event must re-raise
    /// it, so a persistent fault does not spam the bus.
    pub fn set_dtc_pending(&mut self, pending: bool) {
        self.dtc_pending = pending;
    }

    pub fn dtc_pending(&self) -> bool {
        self.dtc_pending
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
            if self.dtc_pending {
                schedule.dtc = true;
                self.dtc_pending = false;
            }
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

/// Inverse of [`decode_command_frame`]: encodes a host command as the
/// single-byte command payload. Needed so simulation recordings can
/// represent injected commands exactly as they would arrive on the bus.
pub fn encode_command_frame(command: BmsCommand) -> Option<[u8; 8]> {
    let byte = match command {
        BmsCommand::RequestEnable => CAN_CMD_ENABLE,
        BmsCommand::RequestShutdown => CAN_CMD_DISABLE,
        BmsCommand::RequestCharge => CAN_CMD_CHARGE,
        BmsCommand::ClearFaults => CAN_CMD_CLEAR_FAULTS,
        BmsCommand::RequestSleep => CAN_CMD_SLEEP,
        BmsCommand::None => return None,
    };
    let mut data = [0u8; 8];
    data[0] = byte;
    Some(data)
}

/// CAN identifier layout shared between firmware and simulation. The
/// values are the production identifiers; a future board configuration
/// crate should own them.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct CanIdLayout {
    pub fast: u32,
    pub slow: u32,
    pub cell_base: u32,
    pub charger: u32,
    pub dtc: u32,
    pub host_command: u32,
}

impl Default for CanIdLayout {
    fn default() -> Self {
        Self {
            fast: 0xB000,
            slow: 0xB001,
            cell_base: 0xB100,
            charger: 0x1806_E5F4,
            dtc: 0xB040,
            host_command: 0xB020,
        }
    }
}

/// One frame the schedule says to transmit this tick.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct ScheduledFrame {
    pub id: u32,
    pub data: [u8; 8],
}

/// Transforms one tick's frame schedule into the concrete CAN frames the
/// bus would carry. Shared between firmware and simulation so HIL
/// recordings exercise exactly the production encoding; the closure sink
/// keeps this dependency-free (no heapless in core) and allocation-free.
pub fn encode_scheduled_frames(
    schedule: FrameSchedule,
    telemetry: &TelemetrySnapshot,
    measurement: &bms_hal::MeasurementFrame,
    charger: bms_hal::ChargerCommand,
    newest_dtc: Option<(u16, u16, u8)>,
    ids: &CanIdLayout,
    mut emit: impl FnMut(ScheduledFrame),
) {
    if schedule.fast {
        emit(ScheduledFrame {
            id: ids.fast,
            data: encode_fast_frame(telemetry),
        });
        if charger.enabled {
            emit(ScheduledFrame {
                id: ids.charger,
                data: charger_command_frame(charger),
            });
        }
    }
    if schedule.slow {
        emit(ScheduledFrame {
            id: ids.slow,
            data: encode_slow_frame(telemetry),
        });
    }
    if schedule.dtc
        && let Some((code, occurrence, status)) = newest_dtc
    {
        emit(ScheduledFrame {
            id: ids.dtc,
            data: encode_dtc_frame(code, occurrence, status),
        });
    }
    if let Some(cell_index) = schedule.cell_index
        && let Some(cell) = measurement.cells.get(cell_index as usize)
    {
        let temp = measurement
            .temperatures
            .get(cell_index as usize)
            .map(|t| t.raw())
            .unwrap_or(0);
        emit(ScheduledFrame {
            id: ids.cell_base + cell_index as u32,
            data: encode_cell_frame(cell_index, cell.voltage, temp, 0),
        });
    }
}
