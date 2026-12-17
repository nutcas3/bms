use bms_core::Chemistry;
use bms_core::estimate::lookup_ocv;
use bms_hal::{MilliVolts, PercentMilli};

#[derive(Clone, Debug)]
pub struct CellModel {
    pub chemistry: Chemistry,
    pub capacity_mah: u32,
    pub soc: PercentMilli,
    pub internal_resistance_mohm: i32,
    integrated_mas: i64,
}

impl CellModel {
    pub fn new(
        chemistry: Chemistry,
        capacity_mah: u32,
        soc: PercentMilli,
        internal_resistance_mohm: i32,
    ) -> Self {
        Self {
            chemistry,
            capacity_mah,
            soc,
            internal_resistance_mohm,
            integrated_mas: 0,
        }
    }

    pub fn open_circuit_voltage(&self) -> MilliVolts {
        // Invert the core OCV table exactly by binary search: the table is
        // monotonic non-decreasing in voltage, so the SoC whose table voltage
        // is closest below the target reproduces the real curve shape
        // (including the flat LFP plateau) instead of a linear approximation.
        let target = self.soc.raw().clamp(0, 100_000);
        let mut lo = 1_800i32;
        let mut hi = 4_500i32;
        while hi - lo > 1 {
            let mid = (lo + hi) / 2;
            if lookup_ocv(self.chemistry, MilliVolts(mid)).raw() <= target {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        MilliVolts(lo)
    }

    pub fn terminal_voltage(&self, current_ma: i32) -> MilliVolts {
        let ocv = self.open_circuit_voltage().raw();
        let sag_mv = current_ma as i64 * self.internal_resistance_mohm as i64 / 1_000;
        MilliVolts((ocv as i64 - sag_mv).clamp(0, i32::MAX as i64) as i32)
    }

    pub fn step(&mut self, current_ma: i32, balancing: bool, dt_ms: u64) {
        let bleed_ma = if balancing { 50 } else { 0 };
        let total_current = current_ma.saturating_add(bleed_ma);
        self.integrated_mas = self
            .integrated_mas
            .saturating_add(total_current as i64 * dt_ms as i64);
        let units_per_percent_milli = self.capacity_mah as i64 * 3_600_000i64 / 100_000i64;
        if units_per_percent_milli > 0 {
            let delta = self.integrated_mas / units_per_percent_milli;
            if delta != 0 {
                self.soc = PercentMilli::clamped(self.soc.raw() - delta as i32);
                self.integrated_mas -= delta * units_per_percent_milli;
            }
        }
    }
}
