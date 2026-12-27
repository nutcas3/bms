//! Diagnostic trouble codes and freeze-frame capture.
//!
//! This is a project-internal diagnostic model, not a UDS implementation.
//! The code assignment is stable and documented so a future ISO 14229 layer
//! can map it onto standard DTC reporting without renumbering.

use bms_hal::{MilliAmps, MilliVolts, Milliseconds, PercentMilli};

use crate::fault::{FaultKind, FaultSet};
use crate::state::PackState;

/// Maximum number of freeze frames retained in RAM. The oldest entry is
/// overwritten in circular order; persistence to NVM is a host concern.
pub const MAX_FREEZE_FRAMES: usize = 8;

/// Stable diagnostic code assignment. Codes stay below 0x100 so the high
/// byte of a future UDS-compatible 3-byte DTC remains available for the
/// failure-type byte.
pub const fn dtc_code(kind: FaultKind) -> u16 {
    match kind {
        FaultKind::CellOverVoltage => 0x01,
        FaultKind::CellUnderVoltage => 0x02,
        FaultKind::PackOverVoltage => 0x03,
        FaultKind::PackUnderVoltage => 0x04,
        FaultKind::ChargeOverCurrent => 0x05,
        FaultKind::DischargeOverCurrent => 0x06,
        FaultKind::Overtemperature => 0x07,
        FaultKind::Undertemperature => 0x08,
        FaultKind::CellImbalance => 0x09,
        FaultKind::MeasurementInvalid => 0x0A,
        FaultKind::AfeCommunication => 0x0B,
        FaultKind::HvilOpen => 0x0C,
        FaultKind::IsolationFault => 0x0D,
        FaultKind::PrechargeTimeout => 0x0E,
        FaultKind::WeldedContactor => 0x0F,
        FaultKind::ContactorFault => 0x10,
    }
}

/// One-line human description of each fault kind for diagnostic output.
pub const fn describe(kind: FaultKind) -> &'static str {
    match kind {
        FaultKind::CellOverVoltage => {
            "cell overvoltage: a cell exceeded the configured OV threshold"
        }
        FaultKind::CellUnderVoltage => {
            "cell undervoltage: a cell fell below the configured UV threshold"
        }
        FaultKind::PackOverVoltage => "pack overvoltage: total pack voltage above limit",
        FaultKind::PackUnderVoltage => "pack undervoltage: total pack voltage below limit",
        FaultKind::ChargeOverCurrent => "charge overcurrent: charging current exceeded the limit",
        FaultKind::DischargeOverCurrent => {
            "discharge overcurrent: discharge current exceeded the limit"
        }
        FaultKind::Overtemperature => "overtemperature: a sensor exceeded the temperature limit",
        FaultKind::Undertemperature => {
            "undertemperature: a sensor fell below the temperature limit"
        }
        FaultKind::CellImbalance => {
            "cell imbalance: cell voltage spread above the configured delta"
        }
        FaultKind::MeasurementInvalid => "invalid measurements: AFE data missing or implausible",
        FaultKind::AfeCommunication => "AFE communication loss: monitor chain not responding",
        FaultKind::HvilOpen => "HVIL open: high-voltage interlock loop interrupted",
        FaultKind::IsolationFault => "isolation fault: pack-to-chassis isolation compromised",
        FaultKind::PrechargeTimeout => "precharge timeout: DC link failed to rise in time",
        FaultKind::WeldedContactor => "welded contactor: contactor stuck closed",
        FaultKind::ContactorFault => "contactor fault: feedback does not match command",
    }
}

/// Snapshot of the pack state at the moment a fault latched.
#[derive(Copy, Clone, Debug, Default)]
pub struct FreezeFrame {
    pub timestamp: Milliseconds,
    pub fault_code: u16,
    pub state: PackState,
    pub soc: PercentMilli,
    pub pack_voltage: MilliVolts,
    pub current: MilliAmps,
    pub min_cell: MilliVolts,
    pub max_cell: MilliVolts,
    pub active_faults: FaultSet,
    /// Number of times this fault code has latched over the device lifetime
    /// of the volatile log; persistence of counters is a host concern.
    pub occurrence_count: u16,
}

/// Circular freeze-frame buffer plus per-code occurrence counters.
#[derive(Clone)]
pub struct DiagnosticLog {
    frames: [FreezeFrame; MAX_FREEZE_FRAMES],
    next: usize,
    occurrences: [u16; 17],
}

impl Default for DiagnosticLog {
    fn default() -> Self {
        Self::new()
    }
}

impl DiagnosticLog {
    pub fn new() -> Self {
        Self {
            frames: [FreezeFrame::default(); MAX_FREEZE_FRAMES],
            next: 0,
            occurrences: [0; 17],
        }
    }

    /// Captures a freeze frame for a newly latched fault. Repeated latching
    /// of the same code increments the occurrence counter but still captures
    /// a fresh frame, since conditions may differ each time.
    pub fn capture(&mut self, mut frame: FreezeFrame) {
        let index = (frame.fault_code as usize).min(self.occurrences.len() - 1);
        self.occurrences[index] = self.occurrences[index].saturating_add(1);
        frame.occurrence_count = self.occurrences[index];
        self.frames[self.next] = frame;
        self.next = (self.next + 1) % MAX_FREEZE_FRAMES;
    }

    /// Iterates over captured frames oldest-first. Empty slots are skipped.
    pub fn frames_oldest_first(&self) -> impl Iterator<Item = &FreezeFrame> {
        let start = self.next;
        (0..MAX_FREEZE_FRAMES).filter_map(move |offset| {
            let frame = &self.frames[(start + offset) % MAX_FREEZE_FRAMES];
            if frame.fault_code == 0 && frame.timestamp.raw() == 0 {
                None
            } else {
                Some(frame)
            }
        })
    }

    /// The most recently captured freeze frame, if any.
    pub fn newest(&self) -> Option<&FreezeFrame> {
        let index = if self.next == 0 {
            MAX_FREEZE_FRAMES - 1
        } else {
            self.next - 1
        };
        let frame = &self.frames[index];
        if frame.fault_code == 0 && frame.timestamp.raw() == 0 {
            None
        } else {
            Some(frame)
        }
    }

    pub fn occurrence_count(&self, kind: FaultKind) -> u16 {
        self.occurrences[(dtc_code(kind) as usize).min(self.occurrences.len() - 1)]
    }

    /// Clears all freeze frames and occurrence counters, backing the UDS
    /// ClearDiagnosticInformation service. In-memory only: the persisted
    /// fault generation keeps monotonic history for warranty analysis.
    pub fn clear(&mut self) {
        self.frames = [FreezeFrame::default(); MAX_FREEZE_FRAMES];
        self.next = 0;
        self.occurrences = [0; 17];
    }
}
