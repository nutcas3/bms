//! NTC thermistor lookup-table conversion for ratiometric aux inputs.

/// Converts a measured GPIO voltage into a temperature. A trait (not a
/// closure) so board integrations can carry calibration state; input is the
/// GPIO channel voltage in millivolts, output is decidegrees Celsius.
/// Whether the measurement is ratiometric to the AFE's regulator depends
/// on the board's NTC divider topology — pass the conversion that matches
/// the hardware.
pub trait NtcConverter {
    fn convert(&self, adc_mv: i32) -> i32;
}

use bms_hal::MilliVolts;

/// Table-driven NTC conversion with linear interpolation. `table` holds
/// `(millivolts, decidegrees)` pairs sorted by ascending voltage for a
/// high-side-pullup divider, or descending for a low-side one — either
/// monotonic direction is accepted, mixed order is rejected. Inputs
/// outside the table clamp at the endpoints rather than extrapolating,
/// since a broken sensor wire rails the ADC and should report the
/// limiting temperature, not a fantasy value.
pub struct LookupNtc<const N: usize> {
    table: [(i32, i32); N],
}

/// Constructor failure for [`LookupNtc`]: the table must contain at least
/// two entries and be strictly monotonic in voltage (either direction).
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct NtcTableError;

impl<const N: usize> LookupNtc<N> {
    pub fn new(table: [(i32, i32); N]) -> Result<Self, NtcTableError> {
        if N < 2 {
            return Err(NtcTableError);
        }
        let ascending = table[1].0 > table[0].0;
        for pair in table.windows(2) {
            let consistent = if ascending {
                pair[1].0 > pair[0].0
            } else {
                pair[1].0 < pair[0].0
            };
            if !consistent {
                return Err(NtcTableError);
            }
        }
        Ok(Self { table })
    }
}

impl<const N: usize> NtcConverter for LookupNtc<N> {
    fn convert(&self, adc_mv: i32) -> i32 {
        let ascending = self.table[1].0 > self.table[0].0;
        let beyond_low = if ascending {
            adc_mv <= self.table[0].0
        } else {
            adc_mv >= self.table[0].0
        };
        let beyond_high = if ascending {
            adc_mv >= self.table[N - 1].0
        } else {
            adc_mv <= self.table[N - 1].0
        };
        if beyond_low {
            return self.table[0].1;
        }
        if beyond_high {
            return self.table[N - 1].1;
        }
        for pair in self.table.windows(2) {
            let (v0, t0) = pair[0];
            let (v1, t1) = pair[1];
            let inside = if ascending {
                adc_mv >= v0 && adc_mv <= v1
            } else {
                adc_mv <= v0 && adc_mv >= v1
            };
            if inside {
                // i64 intermediate: the voltage span times the temperature
                // span can overflow i32 for wide tables.
                let num = (t1 - t0) as i64 * (adc_mv - v0) as i64;
                let den = (v1 - v0) as i64;
                return t0 + (num / den) as i32;
            }
        }
        self.table[N - 1].1
    }
}

/// Reads GPIO channels and converts them through the board's NTC model
/// into decidegrees Celsius. Only the first `NTEMP` channels are
/// returned; boards populate fewer thermistors than the GPIO count.
pub fn convert_temperatures<const NTEMP: usize>(
    gpio_mv: &[MilliVolts],
    converter: &impl NtcConverter,
    out: &mut [i32; NTEMP],
) {
    for (index, slot) in out.iter_mut().enumerate() {
        let mv = gpio_mv.get(index).map(|v| v.raw()).unwrap_or(0);
        *slot = converter.convert(mv);
    }
}
