//! End-to-end estimator validation: drives the 2-RC virtual pack through a
//! dynamic profile and compares legacy coulomb-count estimation against
//! the EKF, both fed identical imperfect measurements (current-sensor
//! offset and noise included). This is the honest validation harness: the
//! sim truth model is strictly richer than the estimator's model, and the
//! estimators only see what production firmware would see.

use bms_core::ekf::EkfParams;
use bms_core::estimate::SocEstimator;
use bms_core::profiles;
use bms_hal::{ContactorCommand, MeasurementFrame, MilliAmps, Milliseconds, PercentMilli};

use crate::pack::VirtualPack;

pub struct ValidationReport {
    /// Root-mean-square soc error of the legacy estimator after the
    /// convergence window, as a fraction.
    pub legacy_rmse: f32,
    /// Same for the EKF estimator.
    pub ekf_rmse: f32,
    /// Worst-case absolute EKF error after the convergence window.
    pub ekf_max_err: f32,
    /// Worst-case absolute legacy error after the convergence window.
    pub legacy_max_err: f32,
}

/// Runs the comparison. The pack starts at 70% true soc while both
/// estimators initialize at 50% — the 20-point error a rest-OCV boot
/// correction or a stale persisted value can produce. The dynamic profile
/// never rests long enough to qualify the legacy OCV correction, so any
/// legacy convergence reflects coulomb counting alone.
pub fn validate(seconds: u32, current_offset_ma: i32, noise_ma: i32) -> ValidationReport {
    validate_as(
        bms_core::Chemistry::Nmc,
        seconds,
        current_offset_ma,
        noise_ma,
    )
}

pub fn validate_as(
    chemistry: bms_core::Chemistry,
    seconds: u32,
    current_offset_ma: i32,
    noise_ma: i32,
) -> ValidationReport {
    let mut config = profiles::synthetic_test();
    config.chemistry = chemistry;
    // The comparison baseline must be genuine legacy behavior — profiles
    // now default-enable the EKF, so force it off explicitly.
    config.estimator.ekf = None;
    let mut ekf_config = config.clone();
    ekf_config.estimator.ekf = Some(EkfParams::default_for(
        config.chemistry,
        config.estimator.capacity_mah,
        config.parallel_count,
    ));

    let mut pack = VirtualPack::from_config(config.clone());
    // Uniform starting point across the pack for a clean comparison.
    for cell in pack.cells.iter_mut() {
        cell.soc = PercentMilli::clamped(70_000);
    }
    pack.current_offset_ma = current_offset_ma;
    pack.current_noise_ma = noise_ma;

    let mut legacy = SocEstimator::new(PercentMilli::clamped(50_000));
    let mut with_ekf = SocEstimator::new(PercentMilli::clamped(50_000));

    let dt_ms = 100u64;
    let convergence_s = seconds / 3;
    let mut legacy_sq = 0.0f32;
    let mut ekf_sq = 0.0f32;
    let mut legacy_max = 0.0f32;
    let mut ekf_max = 0.0f32;
    let mut samples = 0u32;

    for step in 0..(seconds as u64 * 1_000 / dt_ms) {
        let now = step * dt_ms;
        let t_s = (now / 1_000) as u32;
        // Dynamic profile: no rest long enough for OCV qualification.
        let current_ma = match t_s % 60 {
            0..=19 => 4_000,
            20..=29 => 500,
            30..=44 => -2_000,
            _ => 2_000,
        };
        pack.step(
            ContactorCommand {
                negative_closed: true,
                precharge_closed: false,
                main_positive_closed: true,
            },
            current_ma,
            dt_ms,
        );
        let frame = pack.measurement_frame(current_ma, now, step as u32);

        legacy.update(&config, &frame, Milliseconds(now));
        with_ekf.update(&ekf_config, &frame, Milliseconds(now));

        if t_s >= convergence_s {
            let truth = mean_true_soc(&pack);
            let le = legacy.soc().raw() as f32 / 100_000.0 - truth;
            let ee = with_ekf.soc().raw() as f32 / 100_000.0 - truth;
            legacy_sq += le * le;
            ekf_sq += ee * ee;
            legacy_max = legacy_max.max(le.abs());
            ekf_max = ekf_max.max(ee.abs());
            samples += 1;
        }
    }

    ValidationReport {
        legacy_rmse: (legacy_sq / samples.max(1) as f32).sqrt(),
        ekf_rmse: (ekf_sq / samples.max(1) as f32).sqrt(),
        ekf_max_err: ekf_max,
        legacy_max_err: legacy_max,
    }
}

fn mean_true_soc(pack: &VirtualPack) -> f32 {
    let sum: i64 = pack.cells.iter().map(|c| c.soc.raw() as i64).sum();
    sum as f32 / (pack.cells.len().max(1) as f32 * 100_000.0)
}

/// Helper for frame-driven manual stepping used in tests elsewhere.
pub fn frame_current(frame: &MeasurementFrame) -> MilliAmps {
    frame.current.unwrap_or(MilliAmps::ZERO)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ekf_outperforms_legacy_with_current_sensor_offset() {
        // Systematic 80 mA sensor offset: pure coulomb counting integrates
        // the offset as drift with no way to correct it absent rest; the
        // EKF's voltage feedback bounds it.
        let report = validate(900, 80, 30);
        std::println!(
            "legacy rmse {:.3} max {:.3} | ekf rmse {:.3} max {:.3}",
            report.legacy_rmse,
            report.legacy_max_err,
            report.ekf_rmse,
            report.ekf_max_err
        );
        assert!(
            report.ekf_rmse < report.legacy_rmse,
            "ekf rmse {} must beat legacy {}",
            report.ekf_rmse,
            report.legacy_rmse
        );
        assert!(
            report.ekf_max_err < 0.06,
            "ekf max error {} should stay within 6 points",
            report.ekf_max_err
        );
    }

    #[test]
    fn ekf_lfp_converges_more_slowly_but_still_beats_legacy() {
        // LFPs flat OCV region weakens voltage feedback — the filter must
        // coast on coulomb counting there — but the comparison against
        // legacy (which gets nothing at all without rest) must still hold.
        let report = validate_as(bms_core::Chemistry::Lfp, 900, 80, 30);
        std::println!(
            "lfp legacy rmse {:.3} | ekf rmse {:.3} max {:.3}",
            report.legacy_rmse,
            report.ekf_rmse,
            report.ekf_max_err
        );
        assert!(
            report.ekf_rmse < report.legacy_rmse,
            "lfp ekf rmse {} must beat legacy {}",
            report.ekf_rmse,
            report.legacy_rmse
        );
    }

    #[test]
    fn ekf_converges_even_with_clean_sensors() {
        let report = validate(900, 0, 0);
        assert!(
            report.ekf_max_err < 0.06,
            "ekf max error {} should converge within 6 points",
            report.ekf_max_err
        );
    }
}
