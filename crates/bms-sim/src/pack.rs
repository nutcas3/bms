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
    /// Ambient temperature in deci-Celsius used by the thermal model.
    pub ambient_deci_c: i16,
    /// Thermal capacity of the whole pack in milli-joules per kelvin.
    pub thermal_mass_mj_per_k: u32,
    /// Cooling coefficient in milliwatts per kelvin above ambient.
    pub cooling_mw_per_k: u32,
    /// Constant current-sensor offset in milliamps added to measurements.
    pub current_offset_ma: i32,
    /// Peak amplitude in milliamps of deterministic current-sensor noise.
    /// Zero disables noise injection.
    pub current_noise_ma: i32,
    /// Noise accumulator phase in the deterministic low-frequency noise model.
    pub sample_counter: u32,
    thermal_energy_mj: i64,
}

impl VirtualPack {
    pub fn from_config(config: PackConfig) -> Self {
        let mut cells = Vec::new();
        for index in 0..config.series_count {
            let soc_offset = if index % 9 == 0 { 10_000 } else { 0 };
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
            ambient_deci_c: 250,
            // 2 kJ/K is a rough small-pack heat capacity and 2 W/K a rough
            // passive cooling coefficient; both are knobs for scenarios.
            thermal_mass_mj_per_k: 2_000_000,
            cooling_mw_per_k: 2_000,
            current_offset_ma: 0,
            current_noise_ma: 0,
            sample_counter: 0,
            thermal_energy_mj: 0,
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
        // Mirror the pack temperature into the cells before stepping so
        // their temperature-dependent resistances track the thermal
        // model. All cells share the lumped temperature — per-cell
        // thermal spread is a documented simplification.
        for cell in self.cells.iter_mut() {
            cell.temperature_deci_c = self.temperature_deci_c;
        }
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

        // Lumped thermal model. Heating is I^2*R over the cells plus the
        // balancing bleed power; cooling is Newtonian toward ambient.
        let current_a = current_ma as i64 / 1_000;
        let resistive_mw: i64 = self
            .cells
            .iter()
            .map(|cell| current_a * current_a * cell.internal_resistance_mohm as i64)
            .sum();
        let bleed_mw: i64 = self
            .cells
            .iter()
            .enumerate()
            .filter(|(index, _)| self.balancing_mask.get(*index))
            .map(|(_, cell)| cell.open_circuit_voltage().raw() as i64 * 50 / 1_000)
            .sum();
        let heat_mw = resistive_mw + bleed_mw;
        // mW * ms == mJ, so the energy integral stays in integer milli-joules.
        self.thermal_energy_mj = self
            .thermal_energy_mj
            .saturating_add(heat_mw.saturating_mul(dt_ms as i64));
        let mass = self.thermal_mass_mj_per_k.max(1) as i64;
        let temp_mk = self.ambient_deci_c as i64 * 10_000
            + self.thermal_energy_mj.saturating_mul(10_000) / mass;
        let above_ambient_mk = temp_mk - self.ambient_deci_c as i64 * 10_000;
        if above_ambient_mk > 0 {
            let cooling_mw = above_ambient_mk * self.cooling_mw_per_k as i64 / 10_000;
            self.thermal_energy_mj = self
                .thermal_energy_mj
                .saturating_sub(cooling_mw.saturating_mul(dt_ms as i64))
                .max(0);
        }
        let net_mk = self.ambient_deci_c as i64 * 10_000
            + self.thermal_energy_mj.max(0).saturating_mul(10_000) / mass;
        self.temperature_deci_c = (net_mk / 10_000).clamp(i16::MIN as i64, i16::MAX as i64) as i16;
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
        // Deterministic sensor model: a constant offset plus a pseudo-noise
        // component derived from the sample counter (a 7/11/13 mixing hash),
        // so scenarios stay reproducible without a random seed.
        let noise = if self.current_noise_ma != 0 {
            let mixed = sequence
                .wrapping_mul(7)
                .wrapping_add(sequence / 11)
                .wrapping_add(sequence / 13);
            if mixed.is_multiple_of(2) {
                self.current_noise_ma
            } else {
                -self.current_noise_ma
            }
        } else {
            0
        };
        frame.current = Some(MilliAmps(current_ma + self.current_offset_ma + noise));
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
