//! Open-wire detection: comparative delta algorithm per the datasheet —
//! a wire is open when the cell above collapses and the cell below jumps by
//! more than the delta threshold across a discharge-permitted conversion.

use crate::commands::CELLS_PER_BOARD;
use bms_hal::MilliVolts;

/// Detects open sense wires by comparing a normal conversion against an
/// open-wire conversion, implementing the datasheet algorithm exactly:
///
/// (1) convert with STCVAD, read into `cells_normal`; (2) convert with
/// STOWAD (100 uA current sources active), read into `cells_openwire`;
/// (3) for each pin CN with N in 1..=11: if cell B(N+1) — array index N —
/// reads at least +200 mV higher with the current sources on, pin CN is
/// open. Bit N of the returned mask marks pin CN. Bits 0 (bottom/V-) and
/// 12 (top) are never set: the top pin needs the sum-of-cells comparison
/// against an auxiliary pack measurement, which the acquisition layer owns
/// because the codec has no access to that measurement.
pub fn detect_open_wires(
    cells_normal: &[MilliVolts; CELLS_PER_BOARD],
    cells_openwire: &[MilliVolts; CELLS_PER_BOARD],
) -> u16 {
    const DELTA_THRESHOLD_MV: i32 = 200;
    let mut mask = 0u16;
    for n in 1..=11usize {
        let delta = cells_openwire[n].raw() - cells_normal[n].raw();
        if delta >= DELTA_THRESHOLD_MV {
            mask |= 1 << n;
        }
    }
    mask
}
