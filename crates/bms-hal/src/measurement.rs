use heapless::Vec;

use crate::traits::ContactorFeedback;
use crate::units::{DeciCelsius, MilliAmps, MilliVolts, Milliseconds};

pub const MAX_CELLS: usize = 192;
pub const MAX_TEMPS: usize = 64;

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct CellMeasurement {
    pub voltage: MilliVolts,
    pub valid: bool,
    pub open_wire: bool,
    pub balancing: bool,
}

impl CellMeasurement {
    pub const fn invalid() -> Self {
        Self {
            voltage: MilliVolts::ZERO,
            valid: false,
            open_wire: false,
            balancing: false,
        }
    }

    pub const fn valid(voltage: MilliVolts) -> Self {
        Self {
            voltage,
            valid: true,
            open_wire: false,
            balancing: false,
        }
    }
}

impl Default for CellMeasurement {
    fn default() -> Self {
        Self::invalid()
    }
}

#[derive(Clone, Debug)]
pub struct MeasurementFrame {
    pub cells: Vec<CellMeasurement, MAX_CELLS>,
    pub temperatures: Vec<DeciCelsius, MAX_TEMPS>,
    pub pack_voltage: Option<MilliVolts>,
    pub link_voltage: Option<MilliVolts>,
    pub current: Option<MilliAmps>,
    pub timestamp: Milliseconds,
    pub sequence: u32,
    pub afe_ok: bool,
    pub hvil_closed: bool,
    pub isolation_ok: bool,
    pub contactor_feedback: Option<ContactorFeedback>,
}

impl Default for MeasurementFrame {
    fn default() -> Self {
        Self {
            cells: Vec::new(),
            temperatures: Vec::new(),
            pack_voltage: None,
            link_voltage: None,
            current: None,
            timestamp: Milliseconds::ZERO,
            sequence: 0,
            afe_ok: false,
            hvil_closed: false,
            isolation_ok: false,
            contactor_feedback: None,
        }
    }
}

impl MeasurementFrame {
    pub fn new(timestamp: Milliseconds, sequence: u32) -> Self {
        Self {
            timestamp,
            sequence,
            afe_ok: true,
            hvil_closed: true,
            isolation_ok: true,
            ..Self::default()
        }
    }

    pub fn valid_cell_count(&self) -> usize {
        self.cells
            .iter()
            .filter(|cell| cell.valid && !cell.open_wire)
            .count()
    }

    pub fn measurements_valid(&self) -> bool {
        self.afe_ok
            && !self.cells.is_empty()
            && self.cells.iter().all(|cell| cell.valid && !cell.open_wire)
    }
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct CellBalancingMask {
    bits: [bool; MAX_CELLS],
    len: usize,
}

impl Default for CellBalancingMask {
    fn default() -> Self {
        Self::new(0)
    }
}

impl CellBalancingMask {
    pub const fn new(len: usize) -> Self {
        Self {
            bits: [false; MAX_CELLS],
            len,
        }
    }

    pub fn len(&self) -> usize {
        self.len
    }

    pub fn is_empty(&self) -> bool {
        self.len == 0
    }

    pub fn clear(&mut self) {
        self.bits = [false; MAX_CELLS];
    }

    pub fn set(&mut self, index: usize, enabled: bool) -> bool {
        if index < self.len && index < MAX_CELLS {
            self.bits[index] = enabled;
            true
        } else {
            false
        }
    }

    pub fn get(&self, index: usize) -> bool {
        index < self.len && index < MAX_CELLS && self.bits[index]
    }

    pub fn iter(&self) -> impl Iterator<Item = bool> + '_ {
        self.bits.iter().take(self.len).copied()
    }

    pub fn enabled_count(&self) -> usize {
        self.iter().filter(|enabled| *enabled).count()
    }
}
