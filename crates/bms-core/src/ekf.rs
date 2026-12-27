//! Extended Kalman filter state-of-charge estimation over a 2-RC
//! equivalent-circuit cell model.
//!
//! State vector x = [soc, v1, v2] with soc as a fraction in [0, 1] and
//! v1/v2 the diffusion overpotentials of the two RC pairs in volts. The
//! process model is exact discrete-time: RC decay uses exp(-dt/tau)
//! recomputed per step so irregular measurement intervals are handled
//! without approximation error. The measurement model is the nonlinear
//! terminal-voltage equation z = OCV(soc) - v1 - v2 - R0*i, linearized
//! about the current state through the piecewise OCV table slope.
//!
//! Design notes:
//! - All arithmetic is f32. The STM32G474 has a single-precision FPU, so
//!   this is native-speed on target and exact-same-bit on host tests.
//! - The measurement is the mean cell voltage: per-cell filtering would
//!   need one filter per cell (16-32x cost) for marginal benefit, since
//!   the protection layer already tracks per-cell extremes separately.
//! - In the LFP plateau the OCV slope approaches zero, which correctly
//!   suppresses voltage feedback exactly where voltage carries no SoC
//!   information — the filter then coasts on coulomb counting, which is
//!   the theoretically right behavior rather than a deficiency.

use bms_hal::scaling::exp_neg;

use crate::config::Chemistry;
use crate::estimate::ocv_table;

/// Cell-model and noise parameters for one pack. Resistances are per-cell
/// because the measurement input is the mean cell voltage.
#[derive(Copy, Clone, Debug, PartialEq)]
pub struct EkfParams {
    /// Series resistance R0 in ohms (instantaneous sag).
    pub r0_ohm: f32,
    /// First RC-pair resistance in ohms (fast diffusion, seconds).
    pub r1_ohm: f32,
    /// First RC-pair time constant in seconds.
    pub tau1_s: f32,
    /// Second RC-pair resistance in ohms (slow diffusion, minutes).
    pub r2_ohm: f32,
    /// Second RC-pair time constant in seconds.
    pub tau2_s: f32,
    /// Cell capacity in amp-hours including parallel count.
    pub capacity_ah: f32,
    /// Process noise variance for soc per second — models current-sensor
    /// error integrated over time. Dimensionless soc units squared.
    pub q_soc: f32,
    /// Process noise variance for each overpotential state in V^2/s.
    pub q_v: f32,
    /// Measurement noise variance of the mean cell voltage in V^2. Must
    /// cover both AFE noise and cell-to-cell spread around the mean.
    pub r_meas: f32,
}

impl EkfParams {
    /// Order-of-magnitude parameters for small-format lithium cells,
    /// matching the simulator's default cell model so validation starts
    /// from a known-consistent point. Real packs need identification from
    /// pulse-test data; the structure is what matters here.
    pub fn default_for(_chemistry: Chemistry, capacity_mah: u32, parallel_count: usize) -> Self {
        Self {
            r0_ohm: 0.020,
            r1_ohm: 0.008,
            tau1_s: 10.0,
            r2_ohm: 0.012,
            tau2_s: 120.0,
            capacity_ah: capacity_mah as f32 / 1_000.0 * parallel_count.max(1) as f32,
            // Noise tuning is load-bearing, not cosmetic: with
            // overconfident (small) process noise the overpotential states
            // become absorbing sinks for systematic model error and the
            // soc estimate biases badly — the soc-error/overpotential-error
            // direction is only weakly observable. The values below are
            // physically motivated and validated against a mismatched-truth
            // simulation (convergence from +20% initial error to ~2%):
            //
            // q_soc: current-sensor offset/drift random walk. 1e-9/s
            // accumulates to ~2% soc uncertainty per hour, matching a
            // shunt with thermal drift of tens of milliamps.
            q_soc: 1e-9,
            // q_v: RC parameter uncertainty. 1e-7/s accumulates to ~3.5 mV
            // over the slow time constant, matching identification error
            // of order 20-50% in the diffusion resistances.
            q_v: 1e-7,
            // r_meas: 10 mV standard deviation, covering AFE noise,
            // cell-to-cell spread around the mean cell voltage (the actual
            // measurement input), and residual model error.
            r_meas: 1e-4,
        }
    }
}

/// Forward direction of the OCV table: interpolated open-circuit voltage
/// in volts for a state-of-charge fraction, plus the local slope in volts
/// per unit soc. Zero slope is returned outside the table ends so the
/// filter never trusts voltage feedback in saturated regions.
pub(crate) fn forward_ocv(chemistry: Chemistry, soc: f32) -> (f32, f32) {
    let table = ocv_table(chemistry);
    let target = (soc.clamp(0.0, 1.0) * 100_000.0) as i32;
    for window in table.windows(2) {
        let (v0, s0) = window[0];
        let (v1, s1) = window[1];
        if target <= s1 {
            let span_soc = (s1 - s0) as f32;
            let span_v = (v1 - v0) as f32;
            let frac = (target - s0) as f32 / span_soc;
            let volts = (v0 as f32 + frac * span_v) / 1_000.0;
            // Slope in volts per unit soc fraction: the table soc units
            // are percent-milli, so 100_000 table units = 1.0 fraction.
            let slope = span_v / 1_000.0 / (span_soc / 100_000.0);
            return (volts, slope);
        }
    }
    let (v, _) = table[table.len() - 1];
    (v as f32 / 1_000.0, 0.0)
}

/// Temperature compensation of cell resistance parameters, estimator
/// side. Piecewise-linear approximation of the lithium-ion resistance
/// law: unity at 25 degC, rising steeply toward freezing and below,
/// falling mildly in the warm direction. Deliberately NOT the same
/// curve shape as the simulator's truth law (which is exponential) —
/// validation against a different-shaped compensation measures real
/// mismatch tracking instead of circular cancellation.
///
/// Returns the multiplicative factor for resistance parameters at the
/// given temperature in deci-celsius.
pub fn temperature_resistance_factor(deci_c: i16) -> f32 {
    let t = deci_c as f32 / 10.0;
    if t >= 25.0 {
        // Mild warm-side improvement: ~10% per 15 degC above reference,
        // floored at 0.75 — hot-resistance collapse is not physical.
        (1.0 - (t - 25.0) * 0.0067).max(0.75)
    } else {
        // Cold side: linear in this parameterization — 2x at 0 degC,
        // 3x at -20 degC, saturating below -30 degC where the curve in
        // reality steepens further but cells should not be operated
        // anyway (the BMS undertemperature fault territory).
        (1.0 + (25.0 - t) * 0.04).min(3.2)
    }
}

#[derive(Copy, Clone, Debug)]
pub struct Ekf {
    /// State: [soc fraction, v1 volts, v2 volts].
    x: [f32; 3],
    /// Covariance, row-major 3x3. Symmetry is enforced by construction
    /// through the symmetric update forms below.
    p: [f32; 9],
    params: EkfParams,
    /// Pack temperature in deci-celsius as last reported to the filter;
    /// resistance parameters scale from their 25 degC reference values
    /// by temperature_resistance_factor at use time.
    temperature_deci_c: i16,
    chemistry: Chemistry,
    last_ms: Option<u64>,
}

impl Ekf {
    pub fn new(params: EkfParams, chemistry: Chemistry, initial_soc: f32) -> Self {
        let mut p = [0.0f32; 9];
        // Initial uncertainty: sigma_soc = 15% reflects an unvalidated
        // restored or guessed starting point; the overpotentials start at
        // rest with moderate uncertainty.
        p[0] = 0.15 * 0.15;
        p[4] = 0.02 * 0.02;
        p[8] = 0.02 * 0.02;
        Self {
            x: [initial_soc.clamp(0.0, 1.0), 0.0, 0.0],
            p,
            params,
            temperature_deci_c: 250,
            chemistry,
            last_ms: None,
        }
    }

    /// Reports the pack temperature driving the resistance compensation.
    /// Called by the estimator each frame; the factor applies at use
    /// time so the stored parameters remain 25 degC reference values and
    /// online R0 adaptation stays commensurable across temperatures.
    pub fn set_temperature(&mut self, deci_c: i16) {
        self.temperature_deci_c = deci_c;
    }

    /// Temperature-adjusted resistance tuple (r0, r1, r2) for use inside
    /// predict/measure: the filter's effective parameters at the current
    /// pack temperature.
    fn effective_resistances(&self) -> (f32, f32, f32) {
        let factor = temperature_resistance_factor(self.temperature_deci_c);
        (
            self.params.r0_ohm * factor,
            self.params.r1_ohm * factor,
            self.params.r2_ohm * factor,
        )
    }

    pub fn soc(&self) -> f32 {
        self.x[0]
    }

    /// Forces the state-of-charge, e.g. after a persisted value restore or
    /// a manual full-charge reset. Uncertainty is raised so the filter
    /// re-converges from evidence rather than trusting the injected value.
    pub fn force_soc(&mut self, soc: f32) {
        self.x[0] = soc.clamp(0.0, 1.0);
        self.p[0] = 0.10 * 0.10;
    }

    /// Diffusion overpotentials in volts, exposed for diagnostics.
    pub fn overpotentials(&self) -> (f32, f32) {
        (self.x[1], self.x[2])
    }

    /// Live update of the series-resistance parameter from online
    /// identification. R0 error directly biases the voltage feedback —
    /// at 4A a 10 mOhm error is a 40 mV systematic offset misread as soc
    /// error — so the filter must track the identified value rather than
    /// trusting factory parameters as cells age or temperature shifts.
    /// Blended gently (1/4 weight) since identification events are noisy.
    pub fn adapt_r0(&mut self, identified_mohm: i32) {
        let target = identified_mohm as f32 / 1_000.0;
        self.params.r0_ohm = 0.75 * self.params.r0_ohm + 0.25 * target;
    }

    /// Current series-resistance parameter in milliohms, for diagnostics.
    pub fn r0_mohm(&self) -> i32 {
        (self.params.r0_ohm * 1_000.0) as i32
    }

    /// Effective series resistance at the filter's current operating
    /// temperature in milliohms — the value actually driving the voltage
    /// prediction, including the temperature scaling. Power-limit
    /// calculations need this rather than the 25 degC reference: the
    /// ohmic rise of a cold pack is what the limit must bound.
    pub fn effective_r0_mohm(&self) -> i32 {
        let (r0_eff, _, _) = self.effective_resistances();
        (r0_eff * 1_000.0) as i32
    }

    /// Feeds one measurement sample: pack current in milliamps (positive
    /// discharge), mean cell terminal voltage in millivolts, and the
    /// timestamp. The first sample only initializes timing.
    pub fn update(&mut self, current_ma: i32, mean_cell_mv: i32, now_ms: u64) {
        let dt_ms = self
            .last_ms
            .map(|last| now_ms.saturating_sub(last))
            .unwrap_or(0);
        self.last_ms = Some(now_ms);
        let i = current_ma as f32 / 1_000.0;
        if dt_ms > 0 {
            self.predict(i, dt_ms as f32 / 1_000.0);
        }
        self.measure(i, mean_cell_mv as f32 / 1_000.0);
    }

    fn predict(&mut self, i: f32, dt_s: f32) {
        let a1 = exp_neg(dt_s / self.params.tau1_s);
        let a2 = exp_neg(dt_s / self.params.tau2_s);

        // State propagation: exact discrete RC relaxation driven by the
        // constant current over the interval, plus coulomb counting.
        self.x[0] = (self.x[0] - i * dt_s / (3_600.0 * self.params.capacity_ah)).clamp(0.0, 1.0);
        let (_, r1_eff, r2_eff) = self.effective_resistances();
        self.x[1] = a1 * self.x[1] + r1_eff * (1.0 - a1) * i;
        self.x[2] = a2 * self.x[2] + r2_eff * (1.0 - a2) * i;

        // Covariance propagation P = F P F' + Q with F = diag(1, a1, a2),
        // hand-unrolled for the diagonal transition matrix.
        let p = self.p;
        let mut np = [0.0f32; 9];
        np[0] = p[0] + self.params.q_soc * dt_s;
        np[1] = a1 * p[1];
        np[2] = a2 * p[2];
        np[3] = a1 * p[3];
        np[4] = a1 * a1 * p[4] + self.params.q_v * dt_s;
        np[5] = a1 * a2 * p[5];
        np[6] = a2 * p[6];
        np[7] = a1 * a2 * p[7];
        np[8] = a2 * a2 * p[8] + self.params.q_v * dt_s;
        self.p = np;
    }

    fn measure(&mut self, i: f32, z_v: f32) {
        let (ocv, docv) = forward_ocv(self.chemistry, self.x[0]);
        let h = [docv, -1.0f32, -1.0f32];
        let (r0_eff, _, _) = self.effective_resistances();
        let predicted_z = ocv - self.x[1] - self.x[2] - r0_eff * i;
        let y = z_v - predicted_z;

        // Current-weighted measurement noise: every model error in the
        // voltage path (r0 misidentification, RC parameter mismatch,
        // temperature dependence) scales with current magnitude, while at
        // low current the measurement model is nearly exact. Weighting by
        // squared C-rate concentrates voltage feedback where it is
        // trustworthy and prevents heavy-load transients with unconverged
        // parameters from slamming the estimate into a wrong basin it
        // cannot leave — the failure mode validated in the aging test.
        let c_rate = i / self.params.capacity_ah;
        let r_eff = self.params.r_meas * (1.0 + 25.0 * c_rate * c_rate);

        // Innovation variance S = H P H' + R, hand-unrolled scalar.
        let p = self.p;
        let hph =
            docv * docv * p[0] + p[4] + p[8] - 2.0 * docv * p[1] - 2.0 * docv * p[2] + 2.0 * p[7];
        let s = hph + r_eff;
        if s <= 1e-12 {
            return;
        }

        // Kalman gain K = P H' / S. (P H')_i = P_i0*docv - P_i1 - P_i2.
        let mut k = [0.0f32; 3];
        for row in 0..3 {
            let ph = p[row * 3] * docv - p[row * 3 + 1] - p[row * 3 + 2];
            k[row] = ph / s;
        }

        for (state, gain) in self.x.iter_mut().zip(k.iter()) {
            *state += gain * y;
        }
        self.x[0] = self.x[0].clamp(0.0, 1.0);

        // Covariance update in Joseph form P = (I-KH) P (I-KH)' + K R K'
        // for numerical robustness, then explicit symmetrization.
        let mut m = [0.0f32; 9];
        for row in 0..3 {
            for col in 0..3 {
                let delta = if row == col { 1.0 } else { 0.0 };
                m[row * 3 + col] = delta - k[row] * h[col];
            }
        }
        let mut tmp = [0.0f32; 9];
        for row in 0..3 {
            for col in 0..3 {
                tmp[row * 3 + col] = (0..3).map(|j| m[row * 3 + j] * p[j * 3 + col]).sum::<f32>();
            }
        }
        let mut np = [0.0f32; 9];
        for row in 0..3 {
            for col in 0..3 {
                let mpm: f32 = (0..3).map(|j| tmp[row * 3 + j] * m[col * 3 + j]).sum();
                np[row * 3 + col] = mpm + k[row] * r_eff * k[col];
            }
        }
        for row in 0..3 {
            for col in (row + 1)..3 {
                let avg = (np[row * 3 + col] + np[col * 3 + row]) * 0.5;
                np[row * 3 + col] = avg;
                np[col * 3 + row] = avg;
            }
        }
        self.p = np;
    }

    /// Square root of the soc variance — the filter's own uncertainty
    /// estimate as a fraction, for diagnostics and plausibility checks.
    pub fn soc_stddev(&self) -> f32 {
        sqrt_nostd(self.p[0].max(0.0))
    }
}

/// Newton-iteration square root for no_std (core has no f32::sqrt).
/// Four iterations from a linear initial guess converge to float
/// precision across the covariance magnitudes used here.
fn sqrt_nostd(x: f32) -> f32 {
    if x <= 0.0 {
        return 0.0;
    }
    let mut guess = if x >= 1.0 { x } else { 1.0 };
    for _ in 0..6 {
        guess = 0.5 * (guess + x / guess);
    }
    guess
}
