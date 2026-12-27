use super::*;
use crate::ekf::{Ekf, EkfParams, forward_ocv};
use bms_hal::scaling::exp_neg;

/// Independent 2-RC truth model for validation. Deliberately parameterized
/// separately from the filter so tests can introduce realistic model
/// mismatch — validation against identical parameters would only check
/// arithmetic, not estimation quality.
struct TruthCell {
    soc: f32,
    v1: f32,
    v2: f32,
    r0: f32,
    r1: f32,
    tau1: f32,
    r2: f32,
    tau2: f32,
    cap_ah: f32,
}

impl TruthCell {
    fn mismatched(soc: f32) -> Self {
        // Truth parameters deviate 15-50% from the filter's defaults:
        // real identification error, not a circular test.
        let p = EkfParams::default_for(Chemistry::Nmc, 5_000, 1);
        Self {
            soc,
            v1: 0.0,
            v2: 0.0,
            r0: p.r0_ohm * 1.2,
            r1: p.r1_ohm * 1.15,
            tau1: p.tau1_s * 0.8,
            r2: p.r2_ohm * 1.3,
            tau2: p.tau2_s * 1.5,
            cap_ah: p.capacity_ah,
        }
    }

    fn step(&mut self, i_a: f32, dt_s: f32) {
        let a1 = exp_neg(dt_s / self.tau1);
        let a2 = exp_neg(dt_s / self.tau2);
        self.v1 = a1 * self.v1 + self.r1 * (1.0 - a1) * i_a;
        self.v2 = a2 * self.v2 + self.r2 * (1.0 - a2) * i_a;
        self.soc = (self.soc - i_a * dt_s / (3_600.0 * self.cap_ah)).clamp(0.0, 1.0);
    }

    fn terminal_mv(&self, i_a: f32) -> i32 {
        let (ocv, _) = forward_ocv(Chemistry::Nmc, self.soc);
        let v = ocv - self.v1 - self.v2 - self.r0 * i_a;
        (v * 1_000.0) as i32
    }
}

/// Dynamic excitation profile in amps: discharge pulses, charge pulses,
/// and short rests — no long rest periods, so legacy rest-OCV correction
/// never engages and the comparison isolates continuous voltage feedback.
fn profile_amps(t_s: u32) -> f32 {
    match t_s % 60 {
        0..=19 => 4.0,
        20..=29 => 0.5,
        30..=44 => -2.0,
        _ => 2.0,
    }
}

fn run_match(truth_start: f32, filter_start: f32, seconds: u32) -> (f32, f32, f32) {
    let params = EkfParams::default_for(Chemistry::Nmc, 5_000, 1);
    let mut truth = TruthCell::mismatched(truth_start);
    let mut ekf = Ekf::new(params, Chemistry::Nmc, filter_start);
    let dt_ms = 100u64;
    let mut max_err_after_convergence = 0.0f32;
    let convergence_point = seconds / 2;
    for step in 0..(seconds * 1_000 / dt_ms as u32) {
        let t_s = step * dt_ms as u32 / 1_000;
        let i = profile_amps(t_s);
        truth.step(i, dt_ms as f32 / 1_000.0);
        let mv = truth.terminal_mv(i);
        ekf.update((i * 1_000.0) as i32, mv, step as u64 * dt_ms);
        if step * dt_ms as u32 / 1_000 >= convergence_point {
            max_err_after_convergence =
                max_err_after_convergence.max((ekf.soc() - truth.soc).abs());
        }
    }
    (truth.soc, ekf.soc(), max_err_after_convergence)
}

#[test]
fn ekf_converges_from_wrong_initial_soc_under_dynamic_load() {
    // Truth at 70%, filter initialized at 50% — a 20-point error that
    // legacy coulomb counting can never correct without a qualified rest.
    let (truth, estimate, max_err) = run_match(0.70, 0.50, 600);
    let initial_err = 0.20f32;
    let final_err = (estimate - truth).abs();
    assert!(
        final_err < 0.05,
        "final error {final_err} should be below 5%, truth {truth} estimate {estimate}"
    );
    assert!(
        max_err < initial_err / 2.0,
        "post-convergence max error {max_err} should be well below initial {initial_err}"
    );
}

#[test]
fn ekf_error_remains_bounded_after_convergence() {
    // With correct tuning convergence is fast (order a minute), after
    // which the error must stay bounded small indefinitely rather than
    // drifting — the weakly-observable soc/overpotential direction is the
    // classical slow-drift failure mode of ECM Kalman filters.
    let params = EkfParams::default_for(Chemistry::Nmc, 5_000, 1);
    let mut truth = TruthCell::mismatched(0.65);
    let mut ekf = Ekf::new(params, Chemistry::Nmc, 0.45);
    let mut max_late_err = 0.0f32;
    for step in 0..6_000u32 {
        let t_s = step / 10;
        let i = profile_amps(t_s);
        truth.step(i, 0.1);
        let mv = truth.terminal_mv(i);
        ekf.update((i * 1_000.0) as i32, mv, step as u64 * 100);
        if step > 1_200 {
            max_late_err = max_late_err.max((ekf.soc() - truth.soc).abs());
        }
    }
    assert!(
        max_late_err < 0.04,
        "post-convergence error must stay bounded below 4%, got {max_late_err}"
    );
}

#[test]
fn ekf_lfp_plateau_suppresses_voltage_feedback() {
    // In the LFP flat region the OCV slope is small, so the measurement
    // gain on soc must be small: feeding a voltage slightly off the
    // plateau expectation must not yank the estimate. This test pins the
    // theoretically-correct behavior.
    let mut ekf = Ekf::new(
        EkfParams::default_for(Chemistry::Lfp, 5_000, 1),
        Chemistry::Lfp,
        0.50,
    );
    let before = ekf.soc();
    // Plateau voltage at rest, slightly below the nominal curve value.
    for step in 0..100u32 {
        ekf.update(0, 3_240, step as u64 * 100);
    }
    let drift = (ekf.soc() - before).abs();
    assert!(
        drift < 0.15,
        "plateau feedback drift {drift} should stay bounded, not runaway"
    );
}

#[test]
fn ekf_overpotentials_track_step_current() {
    let params = EkfParams::default_for(Chemistry::Nmc, 5_000, 1);
    let mut ekf = Ekf::new(params, Chemistry::Nmc, 0.50);
    // Step into a 4 A discharge: after several tau1 the fast overpotential
    // state should be visibly charged even though voltage feedback opposes.
    for step in 0..300u32 {
        // Feed the filter voltages consistent with its own model so the
        // measurement does not correct the overpotentials back: the point
        // is checking prediction dynamics, not convergence.
        let (v1, _) = ekf.overpotentials();
        let (ocv, _) = forward_ocv(Chemistry::Nmc, ekf.soc());
        let consistent_mv =
            ((ocv - v1 - ekf.overpotentials().1 - params.r0_ohm * 4.0) * 1_000.0) as i32;
        ekf.update(4_000, consistent_mv, step as u64 * 100);
    }
    let (v1, _) = ekf.overpotentials();
    assert!(
        v1 > 0.010,
        "fast overpotential should charge under load, got {v1} V"
    );
}

#[test]
fn ekf_force_soc_raises_uncertainty() {
    let mut ekf = Ekf::new(
        EkfParams::default_for(Chemistry::Nmc, 5_000, 1),
        Chemistry::Nmc,
        0.50,
    );
    for step in 0..500u32 {
        ekf.update(1_000, 3_800, step as u64 * 100);
    }
    let settled = ekf.soc_stddev();
    ekf.force_soc(0.80);
    assert!((ekf.soc() - 0.80).abs() < 1e-6);
    assert!(
        ekf.soc_stddev() > settled,
        "force must raise uncertainty so evidence can re-correct"
    );
}

#[test]
fn soc_estimator_ekf_mode_corrects_wrong_start_without_rest() {
    // Integration through the production path: SocEstimator with an
    // ekf-enabled config must converge under load even though the legacy
    // rest correction never qualifies.
    let mut config = profiles::synthetic_test();
    config.estimator.ekf = Some(EkfParams::default_for(
        config.chemistry,
        config.estimator.capacity_mah,
        config.parallel_count,
    ));
    let mut estimator = SocEstimator::new(PercentMilli::clamped(50_000));
    // Drive a constant moderate discharge with voltages following the
    // truth model at 70% actual soc.
    let mut truth = TruthCell::mismatched(0.70);
    for step in 0..3_000u32 {
        let now = step as u64 * 100;
        let i = 2.0f32;
        truth.step(i, 0.1);
        let mv = truth.terminal_mv(i);
        let values = [mv, mv, mv, mv];
        let mut f = frame(config.series_count, &values, now);
        f.current = Some(MilliAmps((i * 1_000.0) as i32));
        estimator.update(&config, &f, Milliseconds(now));
    }
    let err = (estimator.soc().raw() as f32 / 100_000.0 - truth.soc).abs();
    assert!(
        err < 0.06,
        "production-path estimate error {err} should converge below 6%"
    );
}

/// Temperature-transient experiment harness: the truth cell's resistances
/// scale with temperature per the sim's exponential law while the filter
/// and adaptation stay temperature-unaware. Measures how well online R0
/// identification tracks a moving target.
struct TempTruth {
    base: TruthCell,
    factor: f32,
}

impl TempTruth {
    fn step(&mut self, i_a: f32, dt_s: f32) {
        // Scale diffusion resistances for the step dynamics.
        let r1 = self.base.r1;
        let r2 = self.base.r2;
        self.base.r1 *= self.factor;
        self.base.r2 *= self.factor;
        self.base.step(i_a, dt_s);
        self.base.r1 = r1;
        self.base.r2 = r2;
    }

    fn terminal_mv(&self, i_a: f32) -> i32 {
        let (ocv, _) = forward_ocv(Chemistry::Nmc, self.base.soc);
        let v = ocv - self.base.v1 - self.base.v2 - self.base.r0 * self.factor * i_a;
        (v * 1_000.0) as i32
    }
}

#[test]
fn temperature_transient_remains_bounded_with_compensation() {
    // Regression test for the temperature-compensation finding: without
    // the compensated baseline the cold transition pinned ~5% error
    // indefinitely (adaptation tracks R0 only; the scaled diffusion
    // resistances traded against SoC through weak observability). With
    // compensation the error must stay bounded near 1% — note the
    // compensation law shape deliberately differs from the truth law,
    // so this measures real mismatch tolerance, not cancellation.
    let mut config = profiles::synthetic_test();
    config.estimator.ekf = Some(EkfParams::default_for(
        config.chemistry,
        config.estimator.capacity_mah,
        config.parallel_count,
    ));
    let mut estimator = SocEstimator::new(PercentMilli::clamped(70_000));
    let mut truth = TempTruth {
        base: TruthCell::mismatched(0.70),
        factor: 1.0,
    };
    let mut max_err_warm = 0.0f32;
    let mut max_err_cold = 0.0f32;
    for step in 0..6_000u32 {
        let now = step as u64 * 100;
        let t_s = step / 10;
        let i = profile_amps(t_s);
        // Temperature transition at 120 s: resistance factor jumps
        // toward 1.9x and settles there (step change, worst case).
        truth.factor = if t_s < 120 { 1.0 } else { 1.9 };
        truth.step(i, 0.1);
        let mv = truth.terminal_mv(i);
        let values = [mv, mv, mv, mv];
        let mut f = frame(config.series_count, &values, now);
        f.current = Some(MilliAmps((i * 1_000.0) as i32));
        // The measurement frame reports the actual pack temperature —
        // the compensation input. 25 degC warm, 0 degC after transition.
        f.temperatures.clear();
        f.temperatures
            .push(DeciCelsius(if t_s < 120 { 250 } else { 0 }))
            .ok();
        estimator.update(&config, &f, Milliseconds(now));
        let err = (estimator.soc().raw() as f32 / 100_000.0 - truth.base.soc).abs();
        if (60..120).contains(&t_s) {
            max_err_warm = max_err_warm.max(err);
        }
        if t_s >= 480 {
            max_err_cold = max_err_cold.max(err);
        }
    }
    assert!(
        max_err_warm < 0.05,
        "warm error {max_err_warm} should stay in the converged band"
    );
    assert!(
        max_err_cold < 0.025,
        "cold-settled error {max_err_cold} should stay below 2.5% (was ~6.7% uncompensated)"
    );
}

#[test]
fn temperature_compensation_factor_shape() {
    // Pin the compensation curve itself: unity at reference, steep cold
    // rise, mild warm fall, saturation at the extremes.
    use crate::ekf::temperature_resistance_factor as f;
    assert!((f(250) - 1.0).abs() < 1e-6);
    assert!((f(0) - 2.0).abs() < 1e-6);
    assert!((f(-200) - 2.8).abs() < 1e-6);
    assert!(f(450) < 1.0 && f(450) >= 0.75);
    assert!(f(-400) <= 3.2, "cold saturation");
}
