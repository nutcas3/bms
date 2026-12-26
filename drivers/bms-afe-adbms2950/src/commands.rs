//! ADBMS2950B command words and bus timing, validated against datasheet
//! Table 33 (docs/adbms2950b.pdf). Commands marked "ADBMS6830B compatible"
//! intentionally share code values so mixed daisy chains can use single
//! broadcast commands.

pub const SRST: [u8; 2] = [0x00, 0x27];
pub const RSTCC: [u8; 2] = [0x00, 0x2E];
pub const SNAP: [u8; 2] = [0x00, 0x2D];
pub const UNSNAP: [u8; 2] = [0x00, 0x2F];
pub const RDI: [u8; 2] = [0x00, 0x04];
pub const RDVB: [u8; 2] = [0x00, 0x06];
pub const RDIVB1: [u8; 2] = [0x00, 0x08];
pub const RDIACC: [u8; 2] = [0x00, 0x14];
pub const RDVBACC: [u8; 2] = [0x00, 0x16];
pub const RDIVB1ACC: [u8; 2] = [0x00, 0x18];
pub const RDOC: [u8; 2] = [0x00, 0x0B];
pub const RDSID: [u8; 2] = [0x00, 0x2C];
pub const RDFLAG: [u8; 2] = [0x00, 0x32];
pub const RDSTAT: [u8; 2] = [0x00, 0x34];
pub const RDCFGA: [u8; 2] = [0x00, 0x02];
pub const RDCFGB: [u8; 2] = [0x00, 0x26];
pub const WRCFGA: [u8; 2] = [0x00, 0x01];
pub const WRCFGB: [u8; 2] = [0x00, 0x24];
pub const CLRFLAG: [u8; 2] = [0x07, 0x17];
pub const PLADC: [u8; 2] = [0x07, 0x18];

/// V1ADC/V2ADC general-purpose voltage result registers (Table 33/52).
/// RDV1A/RDV1B/RDV1C carry the V1ADC primary channels, RDV1D a mix.
pub const RDV1A: [u8; 2] = [0x00, 0x0A];
pub const RDV1B: [u8; 2] = [0x00, 0x09];
pub const RDV1C: [u8; 2] = [0x00, 0x03];
pub const RDV1D: [u8; 2] = [0x00, 0x1B];
pub const RDV2A: [u8; 2] = [0x00, 0x07];
pub const RDV2B: [u8; 2] = [0x00, 0x0D];
pub const RDV2C: [u8; 2] = [0x00, 0x05];
pub const RDV2D: [u8; 2] = [0x00, 0x0F];

/// AUX ADC result registers (Table 33/52).
pub const RDXA: [u8; 2] = [0x00, 0x30];
pub const RDXB: [u8; 2] = [0x00, 0x31];
pub const RDXC: [u8; 2] = [0x00, 0x33];

/// Clear commands (Table 68). CLRI is bit-compatible with the ADBMS6830B
/// CLRCELL, CLRA with CLRFC.
pub const CLRI: [u8; 2] = [0x07, 0x11];
pub const CLRA: [u8; 2] = [0x07, 0x14];
pub const CLRVX: [u8; 2] = [0x07, 0x12];
pub const CLRO: [u8; 2] = [0x07, 0x13];

/// Builds an ADI1 conversion command validated against datasheet Tables 33
/// and 41. The command is bit-compatible with the ADBMS6830B ADCV command
/// so one broadcast starts cell and pack measurements in a mixed chain.
/// `redundant` synchronously enables the I2ADC/VB2ADC channel; `continuous`
/// selects free-running 1 kHz conversions over a single shot.
pub const fn adi1(redundant: bool, continuous: bool) -> [u8; 2] {
    // OPT encoding per Table 41: single-shot measurement = 0b0000,
    // continuous measurement = 0b1000. Bit positions in the 11-bit code:
    // 0 1 RD OPT3 1 1 OPT2 0 x OPT1 OPT0, which assembles to the bytes
    // below (identical bit pattern to the ADBMS6830 ADCV encoding).
    let opt3 = continuous as u8;
    [
        0x02 + redundant as u8,
        0x60 + (opt3 << 7), // OPT2..OPT0 are zero for the plain measurement modes
    ]
}

/// Single-shot conversion command, no redundancy.
pub const ADI1_SINGLE: [u8; 2] = adi1(false, false);
/// Continuous conversion command with redundant channel enabled — the
/// datasheet-recommended typical operating mode.
pub const ADI1_CONTINUOUS_REDUNDANT: [u8; 2] = adi1(true, true);

/// Builds an ADV conversion command for the V1/V2 voltage ADCs per
/// datasheet Table 33: bit pattern `1 0 0 OW[1:0] 1 1 VCH[3:0]`.
/// `ow` enables the 10 µA open-wire pull-up current sources (01 = positive
/// direction, 10 = negative, 00 = off). `vch` selects the channel or
/// multichannel sequence per Tables 57/58: 0-8 single channel, 9 = all
/// nine channels, 10-15 partial sequences.
pub const fn adv(ow: u8, vch: u8) -> [u8; 2] {
    [0x04, ((ow & 0x03) << 6) | 0x30 | (vch & 0x0F)]
}

/// Multichannel conversion of all nine voltage channels (V1-V8 plus
/// VREF2), no open-wire current. Takes ~2.4 ms without soak time.
pub const ADV_ALL: [u8; 2] = adv(0, 9);

/// Starts an AUX ADC conversion measuring the internal diagnostic channels
/// (VREF1P25, TMP1/2, VREG, VDD, VDIG, EPAD, VDIV). Bit pattern
/// `1 0 1 0 0 1 1 0 x x x` per Table 33.
pub const ADX: [u8; 2] = [0x05, 0x30];

/// Single-shot conversion time budget for IxADC/VBxADC: the update rate is
/// 1 kHz, so one conversion completes in ~1.1 ms; the same REFUP penalty
/// as the cell monitor applies when starting from standby.
pub const CONVERSION_TIME_US: u32 = 5_500;

/// VxADC single-channel conversion time including multiplexer settling
/// per datasheet Table 57.
pub const VX_CHANNEL_TIME_US: u32 = 270;

/// Nine-channel multichannel conversion time without soak per Table 58.
pub const VX_ALL_CHANNELS_TIME_US: u32 = 2_390;

/// Overcurrent ADC conversion rate: one result every ~62 µs (16 kHz).
pub const OC_CONVERSION_TIME_US: u32 = 62;
