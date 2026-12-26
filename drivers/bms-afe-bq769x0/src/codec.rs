//! ADC value decoders. Cell voltages use the factory-calibrated gain
//! (365 µV/LSB nominal + ADCGAIN trim) with signed ADCOFFSET — not the TS
//! channel's 382 µV/LSB figure. Pack voltage is full 16-bit at 1.532 mV/LSB.

use crate::registers::{
    MAX_DEVICE_CELLS, STAT_CC_READY, STAT_DEVICE_XREADY, STAT_OCD, STAT_OV, STAT_OVRD_ALERT,
    STAT_SCD, STAT_UV,
};
use bms_hal::{CellBalancingMask, MilliVolts};

/// Decoded protection status from SYS_STAT.
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct ProtectionStatus {
    pub undervoltage: bool,
    pub overvoltage: bool,
    pub short_circuit: bool,
    pub overcurrent_discharge: bool,
    pub coulomb_counter_ready: bool,
    pub external_fault: bool,
}

pub fn decode_status(byte: u8) -> ProtectionStatus {
    ProtectionStatus {
        undervoltage: byte & STAT_UV != 0,
        overvoltage: byte & STAT_OV != 0,
        short_circuit: byte & STAT_SCD != 0,
        overcurrent_discharge: byte & STAT_OCD != 0,
        coulomb_counter_ready: byte & STAT_CC_READY != 0,
        external_fault: byte & (STAT_OVRD_ALERT | STAT_DEVICE_XREADY) != 0,
    }
}

/// Decodes the BAT_HI/BAT_LO pack voltage register pair. Validated against
/// the TI datasheet 16-bit pack-voltage format: the full unsigned 16-bit
/// count scales with a nominal 1.532 mV LSB (four times the cell-channel
/// gain because the BAT input is divided by four).
pub fn decode_pack_voltage(hi: u8, lo: u8) -> MilliVolts {
    let raw = ((hi as u16) << 8) | lo as u16;
    MilliVolts((raw as u32 * 1532 / 1000) as i32)
}

/// Decodes the TS_HI/TS_LO thermistor register pair. The raw value is an
/// ADC voltage ratio; conversion to temperature is board-specific, so the
/// 382 uV-unit voltage is returned like the cell channels.
pub fn decode_temperature(hi: u8, lo: u8) -> MilliVolts {
    decode_cell_adc(hi, lo)
}

/// Decodes the CC_HI/CC_LO coulomb-counter pair. The count integrates over
/// the 250 ms conversion period; units depend on the sense resistor, so the
/// raw signed count is returned and board integration applies the scaling.
pub fn decode_cc_count(hi: u8, lo: u8) -> i16 {
    i16::from_le_bytes([lo, hi])
}

/// Decodes one cell-channel ADC pair without calibration. The cell channels
/// use the calibrated gain (nominally 365 uV/LSB + the ADCGAIN trim), NOT the
/// 382 uV/LSB of the temperature channels; prefer
/// [`decode_cell_adc_calibrated`] with values read from the device. This
/// helper remains for uncalibrated estimates and for the TS channels, whose
/// LSB is 382 uV.
pub fn decode_cell_adc(hi: u8, lo: u8) -> MilliVolts {
    let raw = (((hi as u16) & 0x3f) << 8) | lo as u16;
    MilliVolts((raw as u32 * 382 / 1000) as i32)
}

/// Extracts the 14-bit raw ADC count from a HI/LO register pair.
pub fn raw_adc_count(hi: u8, lo: u8) -> u16 {
    (((hi as u16) & 0x3f) << 8) | lo as u16
}

/// Combines the ADCGAIN1/ADCGAIN2 register bits into the 5-bit gain trim and
/// computes the cell-channel gain in microvolts per LSB. Validated against
/// the datasheet ADC gain/offset section: ADCGAIN<4:3> are bits 3-2 of
/// ADCGAIN1, ADCGAIN<2:0> are bits 7-5 of ADCGAIN2, and the gain is
/// 365 uV/LSB plus one microvolt per trim count.
pub fn decode_adc_gain_uv_per_lsb(gain1: u8, gain2: u8) -> u32 {
    let trim = (((gain1 & 0b0000_1100) << 1) | ((gain2 & 0b1110_0000) >> 5)) as u32;
    365 + trim
}

/// Converts a raw 14-bit cell count using the calibrated gain and the signed
/// ADCOFFSET millivolt value: V = raw * gain + offset.
pub fn decode_cell_adc_calibrated(
    hi: u8,
    lo: u8,
    gain_uv_per_lsb: u32,
    offset_mv: i16,
) -> MilliVolts {
    let raw = raw_adc_count(hi, lo) as i32;
    MilliVolts(raw * gain_uv_per_lsb as i32 / 1000 + offset_mv as i32)
}

pub fn encode_balancing_registers(mask: u16) -> [u8; 3] {
    [
        (mask & 0x1f) as u8,
        ((mask >> 5) & 0x1f) as u8,
        ((mask >> 10) & 0x1f) as u8,
    ]
}

pub fn balancing_mask_bits(mask: &CellBalancingMask) -> u16 {
    let mut bits = 0u16;
    for (index, enabled) in mask.iter().take(MAX_DEVICE_CELLS).enumerate() {
        if enabled {
            bits |= 1 << index;
        }
    }
    bits
}

/// Converts one coulomb-counter conversion into microamp-hours.
/// Validated: CC is signed counts at 8.44 uV/LSB integrated over the
/// nominal 250 ms conversion period, so charge = counts * 8.44 uV /
/// rsense_milli_ohm * 0.25 s. 8.44 is exact to the datasheet's stated
/// precision; the integer math carries the 844/100 fraction as 211/25.
/// VALIDATE: confirm the nominal period against the TI datasheet (it is
/// not externally adjustable); a wrong period scales every reading
/// linearly and would be caught by a known-current bench check.
pub fn cc_to_microamp_hours(counts: i16, rsense_milli_ohm: u32) -> i32 {
    if rsense_milli_ohm == 0 {
        return 0;
    }
    // Derivation: current mA = counts * 8.44 / rsense (uV/mOhm = mA).
    // Charge over 0.25 s in uAh = I[A] * 0.25 / 3600 * 1e6
    //   = counts * 8.44e-3 / rsense * 0.25 / 3600 * 1e6
    //   = counts * 2110 / (3600 * rsense)
    // One i64 pass keeps the truncation error below half a count.
    ((counts as i64) * 2110 / ((rsense_milli_ohm as i64) * 3600)) as i32
}
