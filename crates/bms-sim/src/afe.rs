use bms_hal::{CellBalancingMask, CellMonitorBlocking, MeasurementFrame};

use crate::pack::VirtualPack;

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum SimulatedAfeError {
    Communication,
}

pub struct SimulatedAfe {
    pub pack: VirtualPack,
    pub communication_ok: bool,
    pub open_wire_cell: Option<usize>,
    pub noise_mv: i32,
    /// Marks every cell measurement invalid without dropping communication,
    /// modeling plausibility-check or conversion failures inside a real AFE.
    pub invalidate_measurements: bool,
    pub hvil_closed: bool,
    pub isolation_ok: bool,
    sequence: u32,
}

impl SimulatedAfe {
    pub fn new(pack: VirtualPack) -> Self {
        Self {
            pack,
            communication_ok: true,
            open_wire_cell: None,
            noise_mv: 0,
            invalidate_measurements: false,
            hvil_closed: true,
            isolation_ok: true,
            sequence: 0,
        }
    }

    pub fn frame(&mut self, current_ma: i32, now_ms: u64) -> MeasurementFrame {
        self.sequence = self.sequence.wrapping_add(1);
        let mut frame = self
            .pack
            .measurement_frame(current_ma, now_ms, self.sequence);
        frame.afe_ok = self.communication_ok;
        frame.hvil_closed = self.hvil_closed;
        frame.isolation_ok = self.isolation_ok;
        if self.invalidate_measurements {
            for cell in frame.cells.iter_mut() {
                cell.valid = false;
            }
        }
        if let Some(open) = self.open_wire_cell
            && let Some(cell) = frame.cells.get_mut(open)
        {
            cell.open_wire = true;
            cell.valid = false;
        }
        if self.noise_mv != 0 {
            for (index, cell) in frame.cells.iter_mut().enumerate() {
                let direction = if index % 2 == 0 { 1 } else { -1 };
                cell.voltage = bms_hal::MilliVolts(cell.voltage.raw() + direction * self.noise_mv);
            }
        }
        frame
    }
}

impl CellMonitorBlocking for SimulatedAfe {
    type Error = SimulatedAfeError;

    fn read_measurements(&mut self, frame: &mut MeasurementFrame) -> Result<(), Self::Error> {
        if !self.communication_ok {
            return Err(SimulatedAfeError::Communication);
        }
        *frame = self.frame(
            frame.current.map(|c| c.raw()).unwrap_or(0),
            frame.timestamp.raw(),
        );
        Ok(())
    }

    fn apply_balancing_mask(&mut self, mask: &CellBalancingMask) -> Result<(), Self::Error> {
        self.pack.balancing_mask = mask.clone();
        Ok(())
    }
}
