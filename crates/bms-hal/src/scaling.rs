//! ADC-to-physical scaling math for the board analog front end. Pure
//! functions in the hal crate so host `cargo test` covers them and both
//! firmware and simulation share one implementation.

/// Converts a ratiometric Hall-sensor ADC reading into milliamps.
/// Positive current is discharge by the core sign convention; the sign of
/// the result is determined by `adc_mv` relative to `zero_mv` — boards
/// whose sensor orientation reads charge-positive must flip the sign at
/// the call site or in calibration, documented at the constant.
///
/// `mv_per_amp_x1000` is the sensor sensitivity times 1000 (40000 =
/// 40 mV/A); the scaled encoding keeps fractional sensitivities exact in
/// integer math.
pub fn hall_current_ma(adc_mv: u32, zero_mv: u32, mv_per_amp_x1000: u32) -> i32 {
    if mv_per_amp_x1000 == 0 {
        return 0;
    }
    let swing_mv = adc_mv as i64 - zero_mv as i64;
    (swing_mv * 1_000_000 / mv_per_amp_x1000 as i64) as i32
}

/// Scales a high-voltage divider ADC reading back to the rail voltage in
/// millivolts. `ratio_x1000` is the divider ratio times 1000 (33000 =
/// 33:1, meaning the rail is 33 times the pin voltage).
pub fn divider_mv(adc_mv: u32, ratio_x1000: u32) -> i32 {
    ((adc_mv as u64 * ratio_x1000 as u64) / 1000) as i32
}

/// Runtime zero-offset calibration accumulator for the current channel.
/// Averaging the first N samples with contactors confirmed open — zero
/// current guaranteed — removes the sensor's zero-point error, which for
/// ratiometric Hall parts dominates the total error budget near zero
/// current. RAM-only by design: NVM storage of calibration is a future
/// refinement and must not be assumed.
pub struct ZeroCalibration {
    sum_mv: i64,
    count: u32,
}

impl ZeroCalibration {
    pub const fn new() -> Self {
        Self {
            sum_mv: 0,
            count: 0,
        }
    }

    pub fn feed(&mut self, adc_mv: u32) {
        self.sum_mv += adc_mv as i64;
        self.count += 1;
    }

    /// The averaged zero point, or `None` if no samples have accumulated.
    pub fn zero_mv(&self) -> Option<u32> {
        if self.count == 0 {
            None
        } else {
            Some((self.sum_mv / self.count as i64) as u32)
        }
    }
}

impl Default for ZeroCalibration {
    fn default() -> Self {
        Self::new()
    }
}

/// Computes exp(-x) for x >= 0 without libm: argument halving plus a
/// 6th-order Taylor series. Accurate to better than 1e-6 relative for
/// x in [0, 4], covering every dt/tau ratio in estimators and models.
/// Shared between the core EKF and the simulator cell model so both use
/// bit-identical relaxation math.
pub fn exp_neg(x: f32) -> f32 {
    if x <= 0.0 {
        return 1.0;
    }
    let mut reduced = x;
    let mut squarings = 0u32;
    while reduced > 0.25 {
        reduced *= 0.5;
        squarings += 1;
    }
    let mut term = 1.0f32;
    let mut sum = 1.0f32;
    for n in 1..=6u32 {
        term *= -reduced / n as f32;
        sum += term;
    }
    for _ in 0..squarings {
        sum *= sum;
    }
    sum
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn hall_current_bipolar_around_zero() {
        // 20 mV/A sensor with 2500 mV zero point.
        assert_eq!(hall_current_ma(2500, 2500, 20_000), 0);
        assert_eq!(
            hall_current_ma(2700, 2500, 20_000),
            10_000,
            "+200 mV = +10 A"
        );
        assert_eq!(
            hall_current_ma(2300, 2500, 20_000),
            -10_000,
            "-200 mV = -10 A"
        );
    }

    #[test]
    fn hall_current_zero_sensitivity_is_zero_not_panic() {
        assert_eq!(hall_current_ma(3000, 2500, 0), 0);
    }

    #[test]
    fn hall_current_rail_saturation() {
        // Sensor railed at 4.5 V output with a 20 mV/A part referenced to
        // 2.5 V: (4500-2500)/20 = 100 A.
        assert_eq!(hall_current_ma(4500, 2500, 20_000), 100_000);
    }

    #[test]
    fn divider_scales_exact_ratio() {
        // 33:1 divider: 522 mV at the pin means 17.226 V at the rail.
        assert_eq!(divider_mv(522, 33_000), 17_226);
        assert_eq!(divider_mv(0, 33_000), 0);
    }

    #[test]
    fn divider_large_voltage_no_overflow() {
        // 1000 V rail through a 330:1 divider = 3.03 V at the pin; the
        // u64 intermediate must not overflow.
        assert_eq!(divider_mv(3030, 330_000), 999_900);
    }

    #[test]
    fn zero_calibration_averages() {
        let mut cal = ZeroCalibration::new();
        assert_eq!(cal.zero_mv(), None);
        for sample in [2490, 2500, 2510, 2500] {
            cal.feed(sample);
        }
        assert_eq!(cal.zero_mv(), Some(2500));
    }
}
