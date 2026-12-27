use bms_hal::{MeasurementFrame, MilliAmps, MilliOhms, MilliVolts, Milliseconds, PercentMilli};

use crate::config::{Chemistry, PackConfig};
use crate::ekf::Ekf;
use crate::stats::collect;

#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct PowerLimits {
    pub charge: MilliAmps,
    pub discharge: MilliAmps,
}

impl PowerLimits {
    pub const ZERO: Self = Self {
        charge: MilliAmps::ZERO,
        discharge: MilliAmps::ZERO,
    };
}

#[derive(Copy, Clone, Debug)]
pub struct StateOfHealth {
    pub capacity_percent: PercentMilli,
    pub internal_resistance: Option<MilliOhms>,
}

impl Default for StateOfHealth {
    fn default() -> Self {
        Self {
            capacity_percent: PercentMilli::FULL,
            internal_resistance: None,
        }
    }
}

#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct BatteryStatistics {
    pub charge_throughput_mah: u64,
    pub discharge_throughput_mah: u64,
    /// Discharge-throughput-derived full equivalent cycles in milli-cycles.
    pub cycle_count_milli: u32,
}

#[derive(Clone, Debug)]
pub struct SocEstimator {
    soc: PercentMilli,
    integrated_mas: i64,
    last_update: Option<Milliseconds>,
    rest_since: Option<Milliseconds>,
    internal_resistance: Option<MilliOhms>,
    last_current: Option<MilliAmps>,
    last_average_voltage: Option<MilliVolts>,
    /// Count of consecutive samples within 500 mA of one another. A
    /// resistance measurement is only qualified when the pre-step current
    /// was steady: the diffusion overpotentials are then at equilibrium
    /// for the old current, so the first post-step voltage jump is the
    /// instantaneous R0 response rather than relaxation noise.
    steady_current_samples: u32,
    charge_throughput_mas: u64,
    discharge_throughput_mas: u64,
    net_discharge_mas: i64,
    capacity_anchor: Option<(PercentMilli, i64)>,
    measured_capacity_mah: Option<u32>,
    /// Continuously-correcting Kalman filter state, present when enabled
    /// in config. Constructed lazily on the first update because the
    /// constructor receives no config.
    ekf: Option<Ekf>,
}

impl SocEstimator {
    pub fn new(initial_soc: PercentMilli) -> Self {
        Self {
            soc: initial_soc,
            integrated_mas: 0,
            last_update: None,
            rest_since: None,
            internal_resistance: None,
            last_current: None,
            last_average_voltage: None,
            steady_current_samples: 0,
            charge_throughput_mas: 0,
            discharge_throughput_mas: 0,
            net_discharge_mas: 0,
            capacity_anchor: None,
            measured_capacity_mah: None,
            ekf: None,
        }
    }

    pub fn soc(&self) -> PercentMilli {
        self.soc
    }

    pub fn set_soc(&mut self, soc: PercentMilli) {
        self.soc = PercentMilli::clamped(soc.raw());
        self.integrated_mas = 0;
        if let Some(ekf) = &mut self.ekf {
            ekf.force_soc(self.soc.raw() as f32 / 100_000.0);
        }
    }

    pub fn state_of_health(&self, config: &PackConfig) -> StateOfHealth {
        let nominal_mah =
            config.estimator.capacity_mah as i64 * config.parallel_count.max(1) as i64;
        let capacity_percent = match self.measured_capacity_mah {
            Some(measured) if nominal_mah > 0 => PercentMilli::clamped(
                (measured as i64 * 100_000 / nominal_mah).min(i32::MAX as i64) as i32,
            ),
            _ => PercentMilli::FULL,
        };
        StateOfHealth {
            capacity_percent,
            internal_resistance: self.internal_resistance,
        }
    }

    /// Best available series-resistance estimate in milliohms at the
    /// current operating point: the online identification when it has
    /// produced a value, otherwise the model reference the EKF runs with
    /// (including its temperature scaling). Power limiting needs a
    /// resistance from the very first charge — before any identification
    /// step has occurred — because the ohmic rise of an freshly connected
    /// charger is instantaneous and scales with exactly this resistance.
    pub fn effective_resistance(&self) -> Option<MilliOhms> {
        if self.internal_resistance.is_some() {
            return self.internal_resistance;
        }
        self.ekf
            .as_ref()
            .map(|ekf| MilliOhms(ekf.effective_r0_mohm()))
    }

    /// Replaces the state of charge, used when restoring a persisted value
    /// after boot. Integration restarts from this anchor.
    pub fn restore_soc(&mut self, soc: PercentMilli) {
        self.soc = soc;
        self.integrated_mas = 0;
        if let Some(ekf) = &mut self.ekf {
            ekf.force_soc(self.soc.raw() as f32 / 100_000.0);
        }
    }

    /// Restores persisted lifetime throughput counters (in milliamp-hours).
    pub fn restore_throughput(&mut self, charge_mah: u64, discharge_mah: u64) {
        self.charge_throughput_mas = charge_mah.saturating_mul(3_600_000);
        self.discharge_throughput_mas = discharge_mah.saturating_mul(3_600_000);
    }

    pub fn statistics(&self, config: &PackConfig) -> BatteryStatistics {
        let charge_mah = self.charge_throughput_mas / 3_600_000;
        let discharge_mah = self.discharge_throughput_mas / 3_600_000;
        let capacity = config.estimator.capacity_mah as u64 * config.parallel_count.max(1) as u64;
        let cycles = discharge_mah
            .checked_mul(1_000)
            .and_then(|scaled| scaled.checked_div(capacity))
            .unwrap_or(0)
            .min(u32::MAX as u64) as u32;
        BatteryStatistics {
            charge_throughput_mah: charge_mah,
            discharge_throughput_mah: discharge_mah,
            cycle_count_milli: cycles,
        }
    }

    pub fn update(&mut self, config: &PackConfig, frame: &MeasurementFrame, now: Milliseconds) {
        let dt = self
            .last_update
            .map(|last| now.raw().saturating_sub(last.raw()))
            .unwrap_or(0);
        self.last_update = Some(now);

        let current = frame.current.unwrap_or(MilliAmps::ZERO);

        // Lazy EKF construction: the first update with an enabled config
        // builds the filter at the current SoC estimate.
        if self.ekf.is_none()
            && let Some(params) = config.estimator.ekf
        {
            self.ekf = Some(Ekf::new(
                params,
                config.chemistry,
                self.soc.raw() as f32 / 100_000.0,
            ));
        }

        if dt > 0 {
            self.integrated_mas = self
                .integrated_mas
                .saturating_add(current.raw() as i64 * dt as i64);
            let throughput = current.raw().unsigned_abs() as u64 * dt;
            if current.raw() < 0 {
                self.charge_throughput_mas = self.charge_throughput_mas.saturating_add(throughput);
            } else if current.raw() > 0 {
                self.discharge_throughput_mas =
                    self.discharge_throughput_mas.saturating_add(throughput);
            }
            self.net_discharge_mas = self
                .net_discharge_mas
                .saturating_add(current.raw() as i64 * dt as i64);
            // Manual coulomb counting only applies in legacy mode; with
            // the EKF active its prediction step integrates charge instead
            // and applying both would double-count.
            if self.ekf.is_none() {
                let units_per_percent_milli = config.estimator.capacity_mah as i64
                    * config.parallel_count.max(1) as i64
                    * 3_600_000i64
                    / 100_000i64;
                if units_per_percent_milli > 0 {
                    let delta = self.integrated_mas / units_per_percent_milli;
                    if delta != 0 {
                        self.soc = PercentMilli::clamped(self.soc.raw() - delta as i32);
                        self.integrated_mas -= delta * units_per_percent_milli;
                    }
                }
            }
        }

        // Continuous EKF correction: voltage feedback operates during
        // operation, not just at rest, and the filter output is the SoC.
        if let Some(ekf) = &mut self.ekf
            && let Some(stats) = collect(frame)
        {
            let mean_mv = stats.sum_cell_voltage.raw() / config.series_count.max(1) as i32;
            // Temperature-compensated resistance baseline: the filter
            // scales its 25 degC reference parameters by the measured
            // pack temperature, so the cold-resistance rise is handled
            // by the model rather than misread as state error.
            if let Some(mean_temp) = mean_temperature(frame) {
                ekf.set_temperature(mean_temp.raw());
            }
            ekf.update(current.raw(), mean_mv, now.raw());
            self.soc = PercentMilli::clamped((ekf.soc() * 100_000.0) as i32);
        }

        // Rest-OCV correction only runs in legacy mode. With the EKF
        // active the continuous voltage feedback supersedes it, but the
        // capacity-learning anchors inside the correction path still need
        // rest qualification, so those run regardless.
        let magnitude = current.raw().abs();
        if magnitude <= config.estimator.rest_current_threshold.raw() {
            let since = self.rest_since.unwrap_or(now);
            self.rest_since = Some(since);
            if now.raw().saturating_sub(since.raw()) >= config.estimator.rest_time_ms as u64 {
                if self.ekf.is_none() {
                    self.apply_ocv_correction(config, frame);
                } else {
                    self.update_capacity_anchor_only(config, frame);
                }
            }
        } else {
            self.rest_since = None;
        }

        let resistance_before = self.internal_resistance;
        self.estimate_resistance(frame, current);
        // Feed identified resistance into the filter model. Only on
        // change: adapt_r0 itself blends, and calling it every frame
        // would compound the blending far beyond its design rate.
        if self.internal_resistance != resistance_before
            && let (Some(ekf), Some(r)) = (&mut self.ekf, self.internal_resistance)
        {
            // The identified resistance is the actual value at the
            // current temperature; the filter's reference parameters are
            // 25 degC values scaled at use time. Normalizing here keeps
            // adaptation commensurable across temperature swings —
            // otherwise a cold identification would permanently inflate
            // the reference and double-count the compensation.
            let factor = mean_temperature(frame)
                .map(|t| crate::ekf::temperature_resistance_factor(t.raw()))
                .unwrap_or(1.0)
                .max(0.5);
            let normalized = (r.raw() as f32 / factor) as i32;
            ekf.adapt_r0(normalized);
        }
    }

    fn apply_ocv_correction(&mut self, config: &PackConfig, frame: &MeasurementFrame) {
        let Some(stats) = collect(frame) else {
            return;
        };
        let average_mv = stats.sum_cell_voltage.raw() / config.series_count as i32;
        let average = MilliVolts(average_mv);
        if config.chemistry == Chemistry::Lfp && (3_200..=3_350).contains(&average_mv) {
            return;
        }
        let ocv_soc = lookup_ocv(config.chemistry, average);
        self.update_capacity_measurement(config, ocv_soc);
        let diff = ocv_soc.raw() - self.soc.raw();
        let correction = diff * config.estimator.ocv_correction_percent as i32 / 100;
        self.soc = PercentMilli::clamped(self.soc.raw() + correction);
    }

    /// Capacity learning: compares the OCV-anchored state of charge at two
    /// qualified rest periods against the net charge passed between them.
    /// A measurement is only accepted when the SoC span is at least twenty
    /// percentage points and the result is physically plausible (30-200% of
    /// nominal), then low-pass blended to reject outliers.
    fn update_capacity_measurement(&mut self, config: &PackConfig, ocv_soc: PercentMilli) {
        let nominal_mah =
            config.estimator.capacity_mah as i64 * config.parallel_count.max(1) as i64;
        if let Some((anchor_soc, anchor_net)) = self.capacity_anchor {
            let delta_soc = ocv_soc.raw() as i64 - anchor_soc.raw() as i64;
            let delta_q = self.net_discharge_mas - anchor_net;
            // Discharging raises net while lowering soc: the signs of the
            // two deltas oppose, and capacity is the positive ratio.
            if delta_soc.abs() >= 20_000
                && delta_q.abs() > 0
                && delta_soc.signum() != delta_q.signum()
            {
                let measured_mas = (-delta_q) * 100_000 / delta_soc;
                let measured_mah = measured_mas.unsigned_abs() as i64 / 3_600_000;
                let plausible_low = nominal_mah * 30 / 100;
                let plausible_high = nominal_mah * 200 / 100;
                if (plausible_low..=plausible_high).contains(&measured_mah) {
                    let blended = match self.measured_capacity_mah {
                        Some(previous) => (previous as i64 * 9 + measured_mah) / 10,
                        None => measured_mah,
                    };
                    self.measured_capacity_mah = Some(blended.clamp(0, u32::MAX as i64) as u32);
                }
            }
        }
        self.capacity_anchor = Some((ocv_soc, self.net_discharge_mas));
    }

    /// EKF-active variant of the rest handler: updates the capacity
    /// learning anchor without touching the filter-owned SoC.
    fn update_capacity_anchor_only(&mut self, config: &PackConfig, frame: &MeasurementFrame) {
        let Some(stats) = collect(frame) else {
            return;
        };
        let average_mv = stats.sum_cell_voltage.raw() / config.series_count as i32;
        if config.chemistry == Chemistry::Lfp && (3_200..=3_350).contains(&average_mv) {
            return;
        }
        let ocv_soc = lookup_ocv(config.chemistry, MilliVolts(average_mv));
        self.update_capacity_measurement(config, ocv_soc);
    }

    /// Capacity learned from rest-to-rest measurement, if any qualified
    /// measurement exists yet.
    pub fn measured_capacity_mah(&self) -> Option<u32> {
        self.measured_capacity_mah
    }

    fn estimate_resistance(&mut self, frame: &MeasurementFrame, current: MilliAmps) {
        let Some(stats) = collect(frame) else {
            return;
        };
        let avg_mv = stats.sum_cell_voltage.raw() / frame.cells.len().max(1) as i32;
        let avg = MilliVolts(avg_mv);
        if let (Some(last_i), Some(last_v)) = (self.last_current, self.last_average_voltage) {
            let di = current.raw() - last_i.raw();
            // Measurement requires a step large enough for a measurable
            // voltage jump AND a steady pre-step current (at least three
            // samples), so the diffusion states were near equilibrium and
            // the first post-step jump is the instantaneous R0 response.
            if di.abs() >= 5_000 && self.steady_current_samples >= 3 {
                let dv = last_v.raw() - avg.raw();
                let resistance = (dv as i64 * 1_000i64 / di as i64).unsigned_abs() as i32;
                // Plausibility window for small-format lithium cells:
                // 1-500 milliohms per cell. Rejects artifacts outright.
                if (1..500).contains(&resistance) {
                    // Exponential blend at 1/8 weight per qualified sample:
                    // a single noisy event cannot replace the estimate,
                    // while aging drift is tracked within minutes of use.
                    let blended = match self.internal_resistance {
                        Some(previous) => (previous.raw() as i64 * 7 + resistance as i64) / 8,
                        None => resistance as i64,
                    };
                    self.internal_resistance = Some(MilliOhms(blended as i32));
                }
            }
            if di.abs() <= 500 {
                self.steady_current_samples = self.steady_current_samples.saturating_add(1);
            } else {
                self.steady_current_samples = 0;
            }
        }
        self.last_current = Some(current);
        self.last_average_voltage = Some(avg);
    }
}

fn lookup_table(table: &[(i32, i32)], voltage_mv: i32) -> PercentMilli {
    if voltage_mv <= table[0].0 {
        return PercentMilli::clamped(table[0].1);
    }
    for window in table.windows(2) {
        let (v0, s0) = window[0];
        let (v1, s1) = window[1];
        if voltage_mv <= v1 {
            let span = v1 - v0;
            let offset = voltage_mv - v0;
            return PercentMilli::clamped(s0 + (s1 - s0) * offset / span);
        }
    }
    PercentMilli::clamped(table[table.len() - 1].1)
}

/// OCV tables as (voltage mV, SoC percent-milli) pairs, monotonic in both
/// directions. Module-level so the EKF forward/inverse measurement model
/// uses exactly the same curve as the rest-correction path.
pub(crate) const OCV_LFP: &[(i32, i32)] = &[
    (2_500, 0),
    (3_000, 10_000),
    (3_200, 20_000),
    (3_300, 80_000),
    (3_400, 90_000),
    (3_500, 96_000),
    (3_650, 100_000),
];
pub(crate) const OCV_NMC: &[(i32, i32)] = &[
    (3_000, 0),
    (3_300, 10_000),
    (3_600, 30_000),
    (3_800, 55_000),
    (4_000, 85_000),
    (4_200, 100_000),
];
pub(crate) const OCV_LIION: &[(i32, i32)] = &[
    (2_800, 0),
    (3_200, 10_000),
    (3_600, 35_000),
    (3_850, 65_000),
    (4_050, 90_000),
    (4_200, 100_000),
];

pub(crate) fn ocv_table(chemistry: Chemistry) -> &'static [(i32, i32)] {
    match chemistry {
        Chemistry::Lfp => OCV_LFP,
        Chemistry::Nmc => OCV_NMC,
        Chemistry::LiIon | Chemistry::Custom => OCV_LIION,
    }
}

pub fn lookup_ocv(chemistry: Chemistry, voltage: MilliVolts) -> PercentMilli {
    lookup_table(ocv_table(chemistry), voltage.raw())
}

pub fn power_limits(
    config: &PackConfig,
    frame: &MeasurementFrame,
    soc: PercentMilli,
    internal_resistance: Option<MilliOhms>,
) -> PowerLimits {
    let mut charge = config.protection.max_charge_current.raw() as i64;
    let mut discharge = config.protection.max_discharge_current.raw() as i64;

    if let Some(stats) = collect(frame) {
        // Resistance-aware sag limits: at discharge current I the weakest
        // cell sags by I*R0, and at charge current I the strongest cell rises
        // by I*R0. 1 mV per mOhm is exactly 1 A.
        if let Some(r0) = internal_resistance
            && r0.raw() > 0
        {
            let discharge_headroom = stats.min_cell.raw() - config.protection.cell_uv.raw();
            if discharge_headroom <= 0 {
                discharge = 0;
            } else {
                let sag_limited_ma = discharge_headroom as i64 * 1_000 / r0.raw() as i64;
                discharge = discharge.min(sag_limited_ma);
            }
            // Charge-side rise limiting is rate-aware rather than
            // absolute: the measured terminal voltage already contains
            // the ohmic rise of the CURRENT current, so the resistance
            // margin may only bound the increase from here. As an absolute
            // limit it double-counts the rise under CV regulation and pins
            // the equilibrium below the charge target (the cycle never
            // terminates — reproduced in the simulator); as an increase
            // limit it correctly constrains the slam transient when a
            // charger first connects (current zero, full rise budget
            // available) while never throttling a regulated equilibrium.
            let charge_headroom = config.protection.charge_cell_mv.raw() - stats.max_cell.raw();
            if charge_headroom <= 0 {
                charge = 0;
            } else {
                let rise_budget_ma = charge_headroom as i64 * 1_000 / r0.raw() as i64;
                let charging_now_ma = frame.current.map(|c| (-c.raw()).max(0) as i64).unwrap_or(0);
                charge = charge.min(charging_now_ma + rise_budget_ma);
            }
        }
        let charge_headroom = config.protection.charge_cell_mv.raw() - stats.max_cell.raw();
        if charge_headroom < 200 {
            charge = charge * charge_headroom.max(0) as i64 / 200;
        }
        let discharge_headroom = stats.min_cell.raw() - config.protection.cell_uv.raw();
        if discharge_headroom < 200 {
            discharge = discharge * discharge_headroom.max(0) as i64 / 200;
        }
        if let Some(max_temp) = stats.max_temp {
            let temp_headroom = config.protection.max_temp.raw() - max_temp.raw();
            if temp_headroom < 100 {
                let scale = temp_headroom.max(0) as i64;
                charge = charge * scale / 100;
                discharge = discharge * scale / 100;
            }
        }
        // Cold-temperature derates. Charging lithium cells below freezing
        // risks plating, so charge current tapers to zero at 0 C starting
        // from 10 C; discharge tapers to zero at the configured minimum
        // temperature starting from 0 C. Temperatures are deci-Celsius.
        if let Some(min_temp) = stats.min_temp {
            if min_temp.raw() < 100 {
                let scale = min_temp.raw().max(0) as i64;
                charge = charge * scale / 100;
            }
            if min_temp.raw() < 0 {
                let floor = config.protection.min_temp.raw() as i64;
                let span = floor.abs().max(1);
                let headroom = min_temp.raw() as i64 - floor;
                let scale = (headroom * 100 / span).clamp(0, 100);
                discharge = discharge * scale / 100;
            }
        }
    }

    if soc.raw() >= 98_000 {
        charge = 0;
    }
    // Low-SoC taper: below 10% the discharge limit falls linearly, reaching
    // zero at the 2% hard cutoff, so loads see a gradual power reduction
    // instead of a cliff edge.
    if soc.raw() <= 2_000 {
        discharge = 0;
    } else if soc.raw() < 10_000 {
        discharge = discharge * (soc.raw() - 2_000) as i64 / 8_000;
    }
    // High-SoC charge taper mirrors the discharge side.
    if soc.raw() >= 98_000 {
        charge = 0;
    } else if soc.raw() > 90_000 {
        charge = charge * (98_000 - soc.raw()) as i64 / 8_000;
    }

    PowerLimits {
        charge: MilliAmps(
            charge.clamp(0, config.protection.max_charge_current.raw() as i64) as i32,
        ),
        discharge: MilliAmps(
            discharge.clamp(0, config.protection.max_discharge_current.raw() as i64) as i32,
        ),
    }
}

/// Mean of the valid temperature channels in deci-celsius, or None when
/// no channel is populated. Temperature is a pack-level quantity for
/// the compensation purpose; per-cell thermal spread is out of scope.
fn mean_temperature(frame: &MeasurementFrame) -> Option<bms_hal::DeciCelsius> {
    if frame.temperatures.is_empty() {
        return None;
    }
    let sum: i64 = frame.temperatures.iter().map(|t| t.raw() as i64).sum();
    Some(bms_hal::DeciCelsius(
        (sum / frame.temperatures.len() as i64) as i16,
    ))
}
