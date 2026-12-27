use bms_core::Chemistry;
use bms_core::estimate::lookup_ocv;
use bms_hal::{MilliVolts, PercentMilli, scaling::exp_neg};

/// Two-RC equivalent-circuit cell model: the terminal voltage is
/// OCV(soc) - I*R0 - v1 - v2 where v1/v2 are diffusion overpotentials
/// relaxing with time constants tau1/tau2. This is strictly richer than
/// the estimator-side model assumptions, which is what makes EKF
/// validation against this sim meaningful rather than circular.
#[derive(Clone, Debug)]
pub struct CellModel {
    pub chemistry: Chemistry,
    pub capacity_mah: u32,
    pub soc: PercentMilli,
    pub internal_resistance_mohm: i32,
    /// First RC-pair resistance in milliohms (fast diffusion, tau ~ 10 s).
    pub r1_mohm: i32,
    /// First RC-pair time constant in milliseconds.
    pub tau1_ms: u32,
    /// Second RC-pair resistance in milliohms (slow diffusion, tau ~ 120 s).
    pub r2_mohm: i32,
    /// Second RC-pair time constant in milliseconds.
    pub tau2_ms: u32,
    /// Diffusion overpotential of the first RC pair in microvolts.
    v1_uv: i64,
    /// Diffusion overpotential of the second RC pair in microvolts.
    v2_uv: i64,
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
            // Order-of-magnitude realistic values for small lithium cells;
            // scenario knobs can override them per-pack.
            r1_mohm: 8,
            tau1_ms: 10_000,
            r2_mohm: 12,
            tau2_ms: 120_000,
            v1_uv: 0,
            v2_uv: 0,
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
        let ocv = self.open_circuit_voltage().raw() as i64;
        let sag_mv = current_ma as i64 * self.internal_resistance_mohm as i64 / 1_000;
        let over_mv = (self.v1_uv + self.v2_uv) / 1_000;
        MilliVolts((ocv - sag_mv - over_mv).clamp(0, i32::MAX as i64) as i32)
    }

    /// Exact discrete update of the RC overpotentials for a constant
    /// current over dt: v' = v*a + I*R*(1-a) with a = exp(-dt/tau).
    /// exp_neg is a small no_std approximation accurate to ~1e-7 for the
    /// argument ranges here (dt/tau is always small).
    fn relax_rc(v_uv: i64, current_ma: i32, r_mohm: i32, tau_ms: u32, dt_ms: u64) -> i64 {
        if tau_ms == 0 {
            return v_uv;
        }
        let x = dt_ms as f32 / tau_ms as f32;
        let a = exp_neg(x);
        // mA * mOhm is already microvolts (1e-3 A * 1e-3 Ohm = 1e-6 V).
        let target_uv = current_ma as f32 * r_mohm as f32;
        (v_uv as f32 * a + target_uv * (1.0 - a)) as i64
    }

    pub fn step(&mut self, current_ma: i32, balancing: bool, dt_ms: u64) {
        let bleed_ma = if balancing { 50 } else { 0 };
        let total_current = current_ma.saturating_add(bleed_ma);
        self.v1_uv = Self::relax_rc(self.v1_uv, total_current, self.r1_mohm, self.tau1_ms, dt_ms);
        self.v2_uv = Self::relax_rc(self.v2_uv, total_current, self.r2_mohm, self.tau2_ms, dt_ms);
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
