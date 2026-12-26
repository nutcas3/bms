//! Register payload encode/decode helpers for both register families.

use bms_hal::MilliVolts;

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum DecodeError {
    Truncated,
}

/// Decodes three legacy-family cell voltages: unsigned 16-bit little-endian
/// values in 100 microvolt units.
pub fn decode_cell_group_ltc(data: &[u8], out: &mut [MilliVolts; 3]) -> Result<(), DecodeError> {
    if data.len() < 6 {
        return Err(DecodeError::Truncated);
    }
    for cell in 0..3 {
        let lo = data[cell * 2] as u16;
        let hi = data[cell * 2 + 1] as u16;
        let raw_100uv = lo | (hi << 8);
        out[cell] = MilliVolts((raw_100uv / 10) as i32);
    }
    Ok(())
}

/// Decodes one ADBMS6830 cell voltage: signed 16-bit little-endian where
/// voltage = (raw + 10000) * 150 uV, validated against ADI's getVoltage().
pub fn decode_cell_6830(lo: u8, hi: u8) -> MilliVolts {
    let raw = (lo as u16 | ((hi as u16) << 8)) as i16 as i32;
    MilliVolts((raw + 10000) * 15 / 100)
}

/// Decodes a three-cell group of ADBMS6830 voltages.
pub fn decode_cell_group_6830(data: &[u8], out: &mut [MilliVolts; 3]) -> Result<(), DecodeError> {
    if data.len() < 6 {
        return Err(DecodeError::Truncated);
    }
    for cell in 0..3 {
        out[cell] = decode_cell_6830(data[cell * 2], data[cell * 2 + 1]);
    }
    Ok(())
}

/// Encodes a UV/OV comparison value for the ADBMS6830: 12 bits in units of
/// 2.4 mV above a 1.5 V offset, validated against ADI's
/// SetOverVoltageThreshold/SetUnderVoltageThreshold (the +4096 in the float
/// reference is modular arithmetic that vanishes under the 12-bit mask for
/// in-range voltages).
pub fn encode_threshold_6830(mv: u16) -> u16 {
    let max_mv = 1500u32 + 4095 * 24 / 10;
    let clamped = (mv as u32).clamp(1500, max_mv) as u16;
    let steps = ((clamped as u32 - 1500) * 10 + 12) / 24;
    (steps as u16) & 0x0FFF
}

/// Legacy-family CFGA encoding: UV/OV comparison values in 16 mV units and
/// discharge bits inside configuration register A.
pub fn encode_config_ltc(uv_mv: u16, ov_mv: u16, discharge_bits: u16) -> [u8; 6] {
    let uv_val = (uv_mv / 16).saturating_sub(1);
    let ov_val = ov_mv / 16;
    [
        0x04, // REFON enabled; GPIO/ADCOPT bits are board-specific and belong in the board crate
        (uv_val & 0xff) as u8,
        (((ov_val & 0x0f) << 4) | ((uv_val >> 8) & 0x0f)) as u8,
        (ov_val >> 4) as u8,
        (discharge_bits & 0xff) as u8,
        ((discharge_bits >> 8) & 0x0f) as u8,
    ]
}

/// ADBMS6830 CFGA layout, validated byte-for-byte against ADI's
/// adBms6830CreateConfiga. `reference_on` keeps the reference powered for
/// faster conversions; `gpo` carries the ten GPIO output bits.
pub fn encode_config_a_6830(reference_on: bool, gpo: u16) -> [u8; 6] {
    [
        ((reference_on as u8) << 7) | 0x07, // refon | cth[2:0]; cth selects the CADC corner, midrange default
        0x00,                               // flag_d: no flag outputs asserted
        0x00, // soakon/owrng/owa: no soak, open-wire on all channels off
        (gpo & 0xff) as u8,
        ((gpo >> 8) & 0x03) as u8,
        0x00, // snap/mute_st/comm_bk/fc
    ]
}

/// ADBMS6830 CFGB layout, validated byte-for-byte against ADI's
/// adBms6830CreateConfigb. Carries the UV/OV thresholds, discharge timer and
/// the 16 discharge-control bits.
pub fn encode_config_b_6830(
    uv_mv: u16,
    ov_mv: u16,
    discharge_bits: u16,
    discharge_timeout: u8,
) -> [u8; 6] {
    let vuv = encode_threshold_6830(uv_mv);
    let vov = encode_threshold_6830(ov_mv);
    [
        (vuv & 0xff) as u8,
        (((vov & 0x0f) << 4) | ((vuv >> 8) & 0x0f)) as u8,
        ((vov >> 4) & 0xff) as u8,
        discharge_timeout.min(0x3f), // dtmen/dtrng off; dcto in the low 6 bits
        (discharge_bits & 0xff) as u8,
        (discharge_bits >> 8) as u8,
    ]
}
