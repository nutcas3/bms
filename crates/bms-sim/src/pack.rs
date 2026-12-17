use bms_core::PackConfig;
use bms_hal::{
    CellBalancingMask, CellMeasurement, ContactorCommand, ContactorFeedback, DeciCelsius,
    MeasurementFrame, MilliAmps, MilliVolts, Milliseconds, PercentMilli,
};

use crate::cell::CellModel;

#[derive(Clone, Debug)]
pub struct VirtualPack {
    pub config: PackConfig,
    pub cells: Vec<CellModel>,
    pub link_voltage: MilliVolts,
    pub temperature_deci_c: i16,
    pub balancing_mask: CellBalancingMask,
    pub precharge_disabled: bool,
    pub welded_contactor: bool,
    pub last_command: ContactorCommand,
    /// When true the auxiliary feedback honestly reports the welded main
    /// contactor as closed; when false the feedback idealizes the command.
    pub feedback_follows_weld: bool,
}

impl VirtualPack {
    pub fn from_config(config: PackConfig) -> Self {
        let mut cells = Vec::new();
        for index in 0..config.series_count {
            let soc_offset = if index % 9 == 0 { 700 } else { 0 };
            cells.push(CellModel::new(
                config.chemistry,
                config.estimator.capacity_mah,
                PercentMilli::clamped(60_000 + soc_offset),
                20 + (index % 3) as i32,
            ));
        }
        Self {
            balancing_mask: CellBalancingMask::new(config.series_count),
            config,
            cells,
            link_voltage: MilliVolts::ZERO,
            temperature_deci_c: 250,
            precharge_disabled: false,
            welded_contactor: false,
            last_command: ContactorCommand::OPEN,
            feedback_follows_weld: true,
        }
    }

    pub fn pack_voltage(&self, current_ma: i32) -> MilliVolts {
        MilliVolts(
            self.cells
                .iter()
                .map(|cell| cell.terminal_voltage(current_ma).raw())
                .sum(),
        )
    }

    pub fn step(&mut self, command: ContactorCommand, current_ma: i32, dt_ms: u64) {
        self.last_command = command;
        for (index, cell) in self.cells.iter_mut().enumerate() {
            cell.step(current_ma, self.balancing_mask.get(index), dt_ms);
        }

        let pack = self.pack_voltage(current_ma).raw() as i64;
        let link = self.link_voltage.raw() as i64;
        let next_link = if command.main_positive_closed || self.welded_contactor {
            pack
        } else if command.precharge_closed && !self.precharge_disabled {
            let rise = (pack - link).max(1) / 3;
            link + rise
        } else {
            link * 7 / 8
        };
        self.link_voltage = MilliVolts(next_link.clamp(0, i32::MAX as i64) as i32);
    }

    pub fn measurement_frame(&self, current_ma: i32, now: u64, sequence: u32) -> MeasurementFrame {
        let mut frame = MeasurementFrame::new(Milliseconds(now), sequence);
        for cell in &self.cells {
            frame
                .cells
                .push(CellMeasurement::valid(cell.terminal_voltage(current_ma)))
                .ok();
        }
        for _ in 0..self.config.series_count.min(bms_hal::MAX_TEMPS) {
            frame
                .temperatures
                .push(DeciCelsius(self.temperature_deci_c))
                .ok();
        }
        frame.pack_voltage = Some(self.pack_voltage(current_ma));
        frame.link_voltage = Some(self.link_voltage);
        frame.current = Some(MilliAmps(current_ma));
        let main_closed = if self.welded_contactor && self.feedback_follows_weld {
            true
        } else {
            self.last_command.main_positive_closed
        };
        frame.contactor_feedback = Some(ContactorFeedback {
            negative_closed: self.last_command.negative_closed,
            precharge_closed: self.last_command.precharge_closed,
            main_positive_closed: main_closed,
            auxiliary_feedback_valid: true,
        });
        frame
    }
}
