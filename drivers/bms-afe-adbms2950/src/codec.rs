//! Register payload decoders for the ADBMS2950B, validated against
//! datasheet Tables 43-45, 51-53, 64-65, 73-77 (docs/adbms2950b.pdf).

/// Decodes a signed 24-bit little-endian value.
pub const fn decode_i24(le: [u8; 3]) -> i32 {
    let raw = le[0] as i32 | ((le[1] as i32) << 8) | ((le[2] as i32) << 16);
    // Sign-extend from bit 23.
    if raw & 0x80_0000 != 0 {
        raw - 0x100_0000
    } else {
        raw
    }
}

/// Shunt voltage in microvolts from the I1 register: VSHUNT = I1 x 1 uV
/// per datasheet Table 43.
pub const fn i1_to_uv(le: [u8; 3]) -> i32 {
    decode_i24(le)
}

/// Shunt voltage in microvolts from the I2 register: inverted gain,
/// VSHUNT = -(I2 x 1 uV) per datasheet Table 43.
pub const fn i2_to_uv(le: [u8; 3]) -> i32 {
    -decode_i24(le)
}

/// Battery voltage in microvolts from the VB1 register: VB1 x 100 uV.
pub const fn vb1_to_uv(le: [u8; 2]) -> i32 {
    i16::from_le_bytes(le) as i32 * 100
}

/// Battery voltage in microvolts from the VB2 register: inverted gain,
/// -(VB2 x 85 uV) per datasheet Table 43.
pub const fn vb2_to_uv(le: [u8; 2]) -> i32 {
    -(i16::from_le_bytes(le) as i32) * 85
}

/// Decoded current-channel pair. `i1_uv` and `i2_uv` should agree within
/// the datasheet gain-mismatch spec; a large discrepancy is a sensor or
/// wiring fault indicator.
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct CurrentReading {
    pub i1_uv: i32,
    pub i2_uv: i32,
}

/// Decodes the 6-byte RDI data block: bytes 0-2 are I1 little-endian,
/// bytes 3-5 are I2 little-endian per datasheet Table 45.
pub fn decode_rdi(data: &[u8; 6]) -> CurrentReading {
    CurrentReading {
        i1_uv: i1_to_uv([data[0], data[1], data[2]]),
        i2_uv: i2_to_uv([data[3], data[4], data[5]]),
    }
}

/// Decoded battery-voltage pair in microvolts at the VBAT pins. Note the
/// VBAT input range is only ±2.6 V — the pack voltage reaches the pins
/// through the board's resistor divider, so system-level conversion must
/// apply the divider ratio.
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct VoltageReading {
    pub vb1_uv: i32,
    pub vb2_uv: i32,
}

/// Decodes the RDVB data block. Validated against datasheet Table 45 with
/// layout-preserved extraction: BYTE5 = VB2 hi, BYTE4 = VB2 lo, BYTE3 =
/// VB1 hi, BYTE2 = VB1 lo, BYTE0 = 0xFF padding (BYTE1 empty/padding), so
/// the wire order is byte0-1 padding, bytes 2-3 VB1 little-endian, bytes
/// 4-5 VB2 little-endian.
pub fn decode_rdvb(data: &[u8; 6]) -> VoltageReading {
    VoltageReading {
        vb1_uv: vb1_to_uv([data[2], data[3]]),
        vb2_uv: vb2_to_uv([data[4], data[5]]),
    }
}

// --- V1-V10 general purpose voltage inputs (Tables 51/52/57) ---
//
// V1-V6 are measured redundantly by both voltage ADCs: the V1ADC result
// scales at +100 uV/LSB, the V2ADC result at -85 uV/LSB (inverted gain is
// intentional redundancy design). V7/V8 are V1ADC-only, V9/V10 V2ADC-only,
// so pairing V7 with V9 (or V8 with V10) on the same physical node gives
// host-side redundancy for those channels as well.

/// Signed 16-bit V1ADC channel result in microvolts: raw x 100 uV.
pub const fn vx_a_to_uv(le: [u8; 2]) -> i32 {
    i16::from_le_bytes(le) as i32 * 100
}

/// Signed 16-bit V2ADC channel result in microvolts: raw x -85 uV.
pub const fn vx_b_to_uv(le: [u8; 2]) -> i32 {
    -(i16::from_le_bytes(le) as i32) * 85
}

/// VREF2 measured by V1ADC in microvolts: raw x 240 uV (100 uV x 3/1.25).
pub const fn vref2a_to_uv(le: [u8; 2]) -> i32 {
    i16::from_le_bytes(le) as i32 * 240
}

/// VREF2 measured by V2ADC in microvolts: raw x -204 uV.
pub const fn vref2b_to_uv(le: [u8; 2]) -> i32 {
    -(i16::from_le_bytes(le) as i32) * 204
}

/// Decoded general-purpose voltages in microvolts. Channels not measured
/// by a given ADC are `None`. All values are primary-referenced: `vx_uv[n]`
/// is the voltage at pin V(n+1).
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct VoltageGroup {
    /// Redundant measurement of V1-V6 from both ADCs, indexed [v1..v6]
    /// as (V1ADC result, V2ADC result). Hosts should cross-check the pair.
    pub redundant_uv: [(i32, i32); 6],
    /// V7 and V8 from V1ADC only.
    pub v7_uv: i32,
    pub v8_uv: i32,
    /// V9 and V10 from V2ADC only.
    pub v9_uv: i32,
    pub v10_uv: i32,
    /// Reference measurements for diagnostic cross-checking.
    pub vref2a_uv: i32,
    pub vref2b_uv: i32,
}

fn triple(data: &[u8; 6]) -> ([u8; 2], [u8; 2], [u8; 2]) {
    ([data[0], data[1]], [data[2], data[3]], [data[4], data[5]])
}

/// Merges the four read groups into one decoded voltage set. Each group
/// layout follows datasheet Table 52:
/// - RDV1A: V1A, V2A, V3A / RDV1B: V4A, V5A, V6A / RDV1C: V7A, V8A, VREF2A
/// - RDV2A: V1B, V2B, V3B / RDV2B: V4B, V5B, V6B / RDV2C: V9B, V10B, VREF2B
pub fn decode_voltage_groups(
    rdv1a: &[u8; 6],
    rdv1b: &[u8; 6],
    rdv1c: &[u8; 6],
    rdv2a: &[u8; 6],
    rdv2b: &[u8; 6],
    rdv2c: &[u8; 6],
) -> VoltageGroup {
    let (v1a, v2a, v3a) = triple(rdv1a);
    let (v4a, v5a, v6a) = triple(rdv1b);
    let (v7a, v8a, vref2a) = triple(rdv1c);
    let (v1b, v2b, v3b) = triple(rdv2a);
    let (v4b, v5b, v6b) = triple(rdv2b);
    let (v9b, v10b, vref2b) = triple(rdv2c);
    VoltageGroup {
        redundant_uv: [
            (vx_a_to_uv(v1a), vx_b_to_uv(v1b)),
            (vx_a_to_uv(v2a), vx_b_to_uv(v2b)),
            (vx_a_to_uv(v3a), vx_b_to_uv(v3b)),
            (vx_a_to_uv(v4a), vx_b_to_uv(v4b)),
            (vx_a_to_uv(v5a), vx_b_to_uv(v5b)),
            (vx_a_to_uv(v6a), vx_b_to_uv(v6b)),
        ],
        v7_uv: vx_a_to_uv(v7a),
        v8_uv: vx_a_to_uv(v8a),
        v9_uv: vx_b_to_uv(v9b),
        v10_uv: vx_b_to_uv(v10b),
        vref2a_uv: vref2a_to_uv(vref2a),
        vref2b_uv: vref2b_to_uv(vref2b),
    }
}

// --- AUX ADC diagnostic channels (Tables 51/52) ---

/// Decoded AUX ADC results. Voltages in microvolts, die temperatures in
/// deci-degrees Celsius, oscillator count raw.
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct AuxReading {
    /// 1.25 V reference measurement, x 100 uV.
    pub vref1p25_uv: i32,
    /// Divided reference diagnostic, x 100 uV.
    pub vdiv_uv: i32,
    /// Regulator voltage, x 240 uV.
    pub vreg_uv: i32,
    /// Main supply voltage, x 1 mV.
    pub vdd_uv: i32,
    /// Digital supply voltage, x 240 uV.
    pub vdig_uv: i32,
    /// Exposed-pad voltage, x 100 uV.
    pub epad_uv: i32,
    /// Die temperature 1 in deci-Celsius: T = raw / 61.8 - 250 degC.
    pub tmp1_deci_c: i32,
    /// Die temperature 2 in deci-Celsius: T = raw / 20.5 - 267 degC.
    pub tmp2_deci_c: i32,
    /// Clock frequency monitor count (OSC1 clocks per OSC2 half period).
    pub osc_count: u8,
}

const fn aux_uv(le: [u8; 2], scale: i32) -> i32 {
    i16::from_le_bytes(le) as i32 * scale
}

/// Die temperature 1 in deci-Celsius from the raw signed register.
pub const fn tmp1_to_deci_c(raw: i16) -> i32 {
    // T = raw / 61.8 - 250 degC -> deciC = raw * 100 / 618 - 2500.
    (raw as i32 * 100) / 618 - 2500
}

/// Die temperature 2 in deci-Celsius from the raw signed register.
pub const fn tmp2_to_deci_c(raw: i16) -> i32 {
    // T = raw / 20.5 - 267 degC -> deciC = raw * 100 / 205 - 2670.
    (raw as i32 * 100) / 205 - 2670
}

/// Merges the three AUX read groups per datasheet Table 52:
/// - RDXA: VREF1P25, TMP1, VREG / RDXB: VDD, VDIG, EPAD
/// - RDXC: VDIV, TMP2, OSCCNT at byte 4
pub fn decode_aux(rdxa: &[u8; 6], rdxb: &[u8; 6], rdxc: &[u8; 6]) -> AuxReading {
    let (vref1p25, tmp1, vreg) = triple(rdxa);
    let (vdd, vdig, epad) = triple(rdxb);
    let (vdiv, tmp2, _) = triple(rdxc);
    AuxReading {
        vref1p25_uv: aux_uv(vref1p25, 100),
        vdiv_uv: aux_uv(vdiv, 100),
        vreg_uv: aux_uv(vreg, 240),
        vdd_uv: aux_uv(vdd, 1000),
        vdig_uv: aux_uv(vdig, 240),
        epad_uv: aux_uv(epad, 100),
        tmp1_deci_c: tmp1_to_deci_c(i16::from_le_bytes(tmp1)),
        tmp2_deci_c: tmp2_to_deci_c(i16::from_le_bytes(tmp2)),
        osc_count: rdxc[4],
    }
}

// --- Overcurrent ADC results (Tables 64/65, RDOC layout Table 66) ---

/// Decoded overcurrent channel results in microvolts at the OC inputs.
/// Each result is a sign-extended 8-bit value times the channel's LSB
/// (5 mV at gain 1, 2.5 mV at gain 2).
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct OvercurrentReading {
    pub oc1_uv: i32,
    pub oc2_uv: i32,
    pub oc3_uv: i32,
    pub oc3_max_uv: i32,
    pub oc3_min_uv: i32,
}

/// Sign-extends an 8-bit overcurrent result and scales by the LSB in
/// microvolts.
pub const fn oc_to_uv(byte: u8, lsb_uv: i32) -> i32 {
    (byte as i8 as i32) * lsb_uv
}

/// Decodes the RDOC block: BYTE0 = OC1R, BYTE1 = OC2R, BYTE2 = OC3R,
/// BYTE3 reserved, BYTE4 = OC3MAX, BYTE5 = OC3MIN per datasheet Table 66.
/// `lsb_uv` carries each channel's LSB in microvolts (5000 or 2500) from
/// its gain configuration.
pub fn decode_rdoc(data: &[u8; 6], lsb_uv: [i32; 3]) -> OvercurrentReading {
    OvercurrentReading {
        oc1_uv: oc_to_uv(data[0], lsb_uv[0]),
        oc2_uv: oc_to_uv(data[1], lsb_uv[1]),
        oc3_uv: oc_to_uv(data[2], lsb_uv[2]),
        oc3_max_uv: oc_to_uv(data[4], lsb_uv[2]),
        oc3_min_uv: oc_to_uv(data[5], lsb_uv[2]),
    }
}

// --- FLAG register (Table 73, bit positions verified by coordinate
// extraction: the RESERVED field spans bits 7-6 in bytes 0 and 1) ---

/// Decoded FLAG register. Fault bits are sticky RW1C latches that reset
/// to 1 — they must be cleared with CLRFLAG after power-up before they
/// can signal new events. Bits marked FAULT in the datasheet contribute
/// to the hardware fault output pins.
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct FlagRegister {
    // Byte 0
    pub vdruv: bool,
    pub ocmm: bool,
    pub oc3l: bool,
    pub ocagd: bool,
    pub ocal: bool,
    pub oc1l: bool,
    // Byte 1
    pub vdduv: bool,
    pub noclk: bool,
    pub refflt: bool,
    pub ocbgd: bool,
    pub ocbl: bool,
    pub oc2l: bool,
    // Bytes 2-3: conversion counters (read-only, not clearable)
    pub i2cnt: u8,
    pub i1cntpha: u16,
    // Byte 4
    pub vregov: bool,
    pub vreguv: bool,
    pub vdigov: bool,
    pub vdiguv: bool,
    pub sed1: bool,
    pub med1: bool,
    pub sed2: bool,
    pub med2: bool,
    // Byte 5
    pub vdel: bool,
    pub vde: bool,
    pub spiflt: bool,
    pub reset: bool,
    pub thsd: bool,
    pub tmode: bool,
    pub oscflt: bool,
}

/// Decodes the 6-byte FLAG register per datasheet Table 73. Byte order on
/// the wire is byte0 first.
pub fn decode_flags(data: &[u8; 6]) -> FlagRegister {
    let b0 = data[0];
    let b1 = data[1];
    let b4 = data[4];
    let b5 = data[5];
    FlagRegister {
        vdruv: b0 & 0x20 != 0,
        ocmm: b0 & 0x10 != 0,
        oc3l: b0 & 0x08 != 0,
        ocagd: b0 & 0x04 != 0,
        ocal: b0 & 0x02 != 0,
        oc1l: b0 & 0x01 != 0,
        vdduv: b1 & 0x20 != 0,
        noclk: b1 & 0x10 != 0,
        refflt: b1 & 0x08 != 0,
        ocbgd: b1 & 0x04 != 0,
        ocbl: b1 & 0x02 != 0,
        oc2l: b1 & 0x01 != 0,
        i2cnt: (data[2] >> 5) & 0x07,
        i1cntpha: (((data[2] & 0x1F) as u16) << 8 | data[3] as u16),
        vregov: b4 & 0x80 != 0,
        vreguv: b4 & 0x40 != 0,
        vdigov: b4 & 0x20 != 0,
        vdiguv: b4 & 0x10 != 0,
        sed1: b4 & 0x08 != 0,
        med1: b4 & 0x04 != 0,
        sed2: b4 & 0x02 != 0,
        med2: b4 & 0x01 != 0,
        vdel: b5 & 0x80 != 0,
        vde: b5 & 0x40 != 0,
        spiflt: b5 & 0x10 != 0,
        reset: b5 & 0x08 != 0,
        thsd: b5 & 0x04 != 0,
        tmode: b5 & 0x02 != 0,
        oscflt: b5 & 0x01 != 0,
    }
}

/// True if any flag indicating a genuine fault condition is set, as
/// opposed to status/operational bits. Used to feed AFE-reported faults
/// into the core fault model.
pub fn any_fault(flags: &FlagRegister) -> bool {
    flags.oc1l
        || flags.oc2l
        || flags.oc3l
        || flags.refflt
        || flags.ocmm
        || flags.noclk
        || flags.med1
        || flags.med2
        || flags.oscflt
        || flags.spiflt
        || flags.thsd
}

// --- STAT register (Table 75) ---

/// Decoded STAT register: pin readbacks and device revision.
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct StatusRegister {
    /// OCA/OCB output pin readback levels.
    pub ocap: bool,
    pub ocbp: bool,
    /// ADC calibration-busy indicators.
    pub i1cal: bool,
    pub i2cal: bool,
    /// GPO output pin readback, bit n = GPOn+1 high-side drive.
    pub gpo_high: u8,
    /// GPO/GPIO pin level readback, bit n = pin n+1 logic level.
    pub gpo_low_levels: u8,
    pub gpio_levels: u8,
    /// Device revision ID.
    pub rev_id: u8,
}

/// Decodes the 6-byte STAT register per datasheet Table 75.
pub fn decode_status(data: &[u8; 6]) -> StatusRegister {
    StatusRegister {
        ocbp: data[0] & 0x02 != 0,
        ocap: data[0] & 0x01 != 0,
        i2cal: data[1] & 0x80 != 0,
        i1cal: data[1] & 0x40 != 0,
        gpo_high: data[3] >> 2,
        gpo_low_levels: ((data[3] & 0x03) << 4) | (data[4] >> 4),
        gpio_levels: data[4] & 0x0F,
        rev_id: data[5] >> 4,
    }
}

/// Converts a shunt voltage to milliamps given the shunt resistance in
/// microohms. Kept as a free function because the shunt value is a board
/// property, not a device property.
pub const fn shunt_uv_to_ma(shunt_uv: i32, shunt_uohms: u32) -> i32 {
    if shunt_uohms == 0 {
        return 0;
    }
    // I = V / R: uV / uOhm = mA exactly.
    shunt_uv / shunt_uohms as i32
}
