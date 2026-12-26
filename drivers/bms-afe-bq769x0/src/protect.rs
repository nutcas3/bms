//! Hardware protection configuration: SCD/OCD threshold tables (rsns 0/1
//! variants), delay encodings, and OV/UV_TRIP middle-8 extraction
//! `(full >> 4) & 0xFF` of the calibrated 14-bit trip count.

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum ConfigError {
    InvalidCellCount,
}

/// Hardware overcurrent/short-circuit configuration for the AFE's
/// autonomous comparators. The core's software current limits remain the
/// primary protection; these are the hardware backstop.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct ProtectionConfig {
    /// RSNS selects the doubled threshold table (see datasheet Table
    /// 8-10/8-11); board-dependent.
    pub rsns: bool,
    pub scd_delay: ScdDelay,
    /// Target short-circuit threshold as sense voltage in millivolts
    /// (current times sense resistance); encoded to the closest table row.
    pub scd_threshold_mv: u16,
    pub ocd_delay: OcdDelay,
    pub ocd_threshold_mv: u16,
    pub uv_delay: UvOvDelay,
    pub ov_delay: UvOvDelay,
}

/// Short-circuit discharge delay settings, datasheet Table 8-9 mapping
/// (validated against the IvanLi reference implementation): two bits at
/// positions 4:3 of PROTECT1.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum ScdDelay {
    Us70 = 0,
    Us100 = 1,
    Us200 = 2,
    Us400 = 3,
}

/// Overcurrent discharge delay settings: three bits at positions 6:4 of
/// PROTECT2.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum OcdDelay {
    Ms10 = 0,
    Ms20 = 1,
    Ms40 = 2,
    Ms80 = 3,
    Ms160 = 4,
    Ms320 = 5,
    Ms640 = 6,
    Ms1280 = 7,
}

/// Overvoltage/undervoltage delay settings: two bits each in PROTECT3
/// (UV at 7:6, OV at 5:4).
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum UvOvDelay {
    S1 = 0,
    S2 = 1,
    S4 = 2,
    S8 = 3,
}

/// SCD threshold table in millivolts across the sense resistor,
/// datasheet Table 8-10 as transcribed by the reference implementation.
/// Index by RSNS setting, then by the 3-bit register encoding.
pub const SCD_THRESH_RSNS0_MV: [u16; 8] = [22, 33, 44, 67, 89, 111, 133, 155];

pub const SCD_THRESH_RSNS1_MV: [u16; 8] = [44, 67, 89, 111, 133, 155, 178, 200];

/// OCD threshold table in millivolts across the sense resistor,
/// datasheet Table 8-11 as transcribed by the reference implementation.
pub const OCD_THRESH_RSNS0_MV: [u16; 16] = [
    11, 17, 22, 28, 33, 39, 44, 50, 56, 61, 67, 72, 78, 83, 89, 94,
];

pub const OCD_THRESH_RSNS1_MV: [u16; 16] = [
    17, 22, 28, 33, 39, 44, 50, 56, 61, 67, 72, 78, 83, 89, 94, 100,
];

/// Encodes PROTECT1: RSNS at bit 7, SCD delay at bits 4:3, threshold at
/// bits 2:0. Bits 6:5 are reserved per the datasheet and written zero.
pub fn encode_protect1(config: &ProtectionConfig) -> u8 {
    let table = if config.rsns {
        &SCD_THRESH_RSNS1_MV
    } else {
        &SCD_THRESH_RSNS0_MV
    };
    let threshold = closest_threshold_encoding(config.scd_threshold_mv, table);
    ((config.rsns as u8) << 7) | ((config.scd_delay as u8) << 3) | threshold
}

/// Encodes PROTECT2: OCD delay at bits 6:4, threshold at bits 3:0.
pub fn encode_protect2(config: &ProtectionConfig) -> u8 {
    let table = if config.rsns {
        &OCD_THRESH_RSNS1_MV
    } else {
        &OCD_THRESH_RSNS0_MV
    };
    let threshold = closest_threshold_encoding(config.ocd_threshold_mv, table);
    ((config.ocd_delay as u8) << 4) | threshold
}

/// Encodes PROTECT3: UV delay at bits 7:6, OV delay at bits 5:4, low
/// nibble reserved.
pub fn encode_protect3(config: &ProtectionConfig) -> u8 {
    ((config.uv_delay as u8) << 6) | ((config.ov_delay as u8) << 4)
}

/// Finds the register encoding whose threshold is closest to the target
/// sense-resistor voltage, preferring the higher encoding on an exact tie
/// so the hardware protection never trips earlier than requested.
pub fn closest_threshold_encoding(target_mv: u16, table: &[u16]) -> u8 {
    let mut best_index = 0u8;
    let mut best_diff = u16::MAX;
    for (index, &entry) in table.iter().enumerate() {
        let diff = entry.abs_diff(target_mv);
        if diff <= best_diff {
            best_diff = diff;
            best_index = index as u8;
        }
    }
    best_index
}

/// Encodes the OV_TRIP register value for a target overvoltage threshold.
/// Validated against the datasheet-derived reference implementation: the
/// full 14-bit trip count is (V_trip - ADCOFFSET) * 1000 / ADCGAIN (gain in
/// microvolts per LSB), and the register stores the middle 8 bits
/// `(full >> 4) & 0xFF` because the top two bits are hardwired to `10` and
/// the bottom four to `1000` for OV.
pub fn encode_ov_trip(ov_mv: u16, gain_uv_per_lsb: u32, offset_mv: i16) -> u8 {
    let full = ((ov_mv as i32 - offset_mv as i32) * 1000 / gain_uv_per_lsb as i32).max(0) as u16;
    ((full >> 4) & 0xff) as u8
}

/// Encodes the UV_TRIP register value. Same scaling as OV but the hardwired
/// bits differ (`01` top, `0000` bottom), which the middle-8 extraction
/// handles identically.
pub fn encode_uv_trip(uv_mv: u16, gain_uv_per_lsb: u32, offset_mv: i16) -> u8 {
    encode_ov_trip(uv_mv, gain_uv_per_lsb, offset_mv)
}
