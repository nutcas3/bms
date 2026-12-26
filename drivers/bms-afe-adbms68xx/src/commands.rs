//! ADBMS68xx/LTC681x command words and bus timing constants.
//!
//! Command codes are validated against Analog Devices' official
//! adBms6830CmdList.c (as vendored in reference firmware projects) for the
//! ADBMS6830B, and against the LTC6811 datasheet command table for the legacy
//! family. The two families share the PEC15 command frame format but diverge
//! in register organization, data integrity, and voltage scaling — do not mix.

// Command codes below are validated against Analog Devices' official
// adBms6830CmdList.c (as vendored in reference firmware projects) for the
// ADBMS6830B, and against the LTC6811 datasheet command table for the legacy
// family. The two families share the PEC15 command frame format but diverge
// in register organization, data integrity, and voltage scaling — do not mix.

// Shared / legacy LTC681x commands.
pub const WRCFGA: [u8; 2] = [0x00, 0x01];

pub const RDCFGA: [u8; 2] = [0x00, 0x02];

pub const RDCVA: [u8; 2] = [0x00, 0x04];

pub const RDCVB: [u8; 2] = [0x00, 0x06];

pub const RDCVC: [u8; 2] = [0x00, 0x08];

pub const RDCVD: [u8; 2] = [0x00, 0x0A];

pub const RDCVE: [u8; 2] = [0x00, 0x09];

pub const RDCVF: [u8; 2] = [0x00, 0x0B];

// ADBMS6830-specific commands (validated against ADI adBms6830CmdList.c).
pub const WRCFGB: [u8; 2] = [0x00, 0x24];

pub const RDCFGB: [u8; 2] = [0x00, 0x26];

pub const RDCVALL: [u8; 2] = [0x00, 0x0C];

pub const RDSALL: [u8; 2] = [0x00, 0x10];

pub const RDCSALL: [u8; 2] = [0x00, 0x11];

pub const RDAUXA_6830: [u8; 2] = [0x00, 0x19];

pub const RDAUXB_6830: [u8; 2] = [0x00, 0x1A];

pub const RDAUXC_6830: [u8; 2] = [0x00, 0x1B];

pub const RDAUXD_6830: [u8; 2] = [0x00, 0x1F];

/// Composes an ADAX (auxiliary ADC conversion start) command for the
/// ADBMS6830. Bit layout validated against datasheet Table 23/24: the
/// 11-bit command code is `1 0 OW PUP CH[4] 0 1 CH[3:0]` with the code
/// mapping directly onto command-word bits 10..0 (same convention as
/// ADCV). `pup` selects pull-up rather than pull-down current sources for
/// open-wire conversions; `ch` selects the input channel, with 0 cycling
/// through all auxiliary inputs.
pub const fn adax(pup: bool, ch: u8) -> [u8; 2] {
    let command: u16 =
        0x410 | ((pup as u16) << 7) | (((ch as u16) & 0x10) << 2) | ((ch as u16) & 0x0F);
    [(command >> 8) as u8, (command & 0xff) as u8]
}

/// ADAX conversion start measuring all auxiliary inputs.
pub const ADAX_ALL: [u8; 2] = adax(false, 0);

pub const WRPWM1: [u8; 2] = [0x00, 0x20];

pub const WRPWM2: [u8; 2] = [0x00, 0x21];

pub const RDPWM1: [u8; 2] = [0x00, 0x22];

pub const RDPWM2: [u8; 2] = [0x00, 0x23];

pub const MUTE: [u8; 2] = [0x00, 0x28];

pub const UNMUTE: [u8; 2] = [0x00, 0x29];

pub const SRST: [u8; 2] = [0x00, 0x27];

pub const SNAP: [u8; 2] = [0x00, 0x2D];

pub const UNSNAP: [u8; 2] = [0x00, 0x2F];

pub const RDSID: [u8; 2] = [0x00, 0x2C];

pub const CLRCELL: [u8; 2] = [0x07, 0x11];

pub const CLRAUX: [u8; 2] = [0x07, 0x12];

pub const CLRFLAG: [u8; 2] = [0x07, 0x17];

pub const PLADC_6830: [u8; 2] = [0x07, 0x18];

// Legacy LTC681x-only commands.
pub const RDAUXA_LTC: [u8; 2] = [0x00, 0x0C];

pub const RDAUXB_LTC: [u8; 2] = [0x00, 0x0E];

pub const WRPWMA_LTC: [u8; 2] = [0x00, 0x20];

pub const RDPWMA_LTC: [u8; 2] = [0x00, 0x22];

pub const WRPWMB_LTC: [u8; 2] = [0x00, 0x23];

pub const RDPWMB_LTC: [u8; 2] = [0x00, 0x24];

pub const PLADC_LTC: [u8; 2] = [0x07, 0x14];

/// Builds an ADCV conversion command. Validated against datasheet Table 18:
/// the 11-bit command code is `0 1 RD CONT 1 1 DCP 0 RSTF OW[1] OW[0]`,
/// which assembles to byte0 = 0x02 + rd and byte1 = 0x60 + (cont << 7) +
/// (dcp << 4) + (rstf << 2) + owcs. The common single-shot, discharge-off
/// conversion is [0x02, 0x60]. Note the datasheet behavior that DCP = 0 with
/// CONT = 0 or RD = 1 interrupts PWM discharge for the measurement duration,
/// which is the accurate-measurement default used here.
pub const fn adcv(rd: bool, continuous: bool, discharge_permitted: bool, owcs: u8) -> [u8; 2] {
    [
        0x02 + rd as u8,
        0x60 + ((continuous as u8) << 7) + ((discharge_permitted as u8) << 4) + (owcs & 0x03),
    ]
}

pub const ADCV: [u8; 2] = adcv(false, false, false, 0);

/// Worst-case wake time validated against the ADBMS6830B datasheet: when the
/// core is in the sleep state, the IC transitions to ready within tWAKE
/// (500 us max, regulator start-up). From the standby state the transition
/// takes only tREADY (10 us). The constant uses the worst case; the wakeup
/// signal itself is a CSB low-high pulse per device in the chain, and the
/// wait after it must stay below tIDLE (4.3 ms minimum) so the chain does
/// not fall back to idle before the first command.
pub const WAKEUP_READY_US: u32 = 500;

/// Maximum idle timeout (min 4.3 ms): if no wakeup activity happens within
/// this window the isoSPI ports power down again.
pub const IDLE_TIMEOUT_US: u32 = 4_300;

/// Wakeup pulse dwell validated against the ADBMS6821/ADBMS6822 transceiver
/// datasheet: taking CS low and back high generates a long isoSPI pulse
/// that wakes one device position down the chain. Each device in a daisy
/// chain needs its own pulse iteration — the datasheet pseudocode loops
/// `repeat(NUMDEV) { CSB low; CSB high; wait(500us) }`. The wait must stay
/// below tIDLE so woken devices do not fall back to idle before the first
/// command. Firmware generates the pulses with plain chip-select
/// manipulation before the first SPI transaction after a silent period.
pub const WAKEUP_PULSE_WAIT_US: u32 = 500;

/// Single-shot C-ADC conversion time budget validated against the datasheet:
/// the C-ADC update rate is 1 kHz (0.9-1.1), so one conversion takes at most
/// ~1.1 ms; starting from the standby state adds tREFUP (4.4 ms max). The
/// constant covers the worst-case standby-start single shot. Poll with
/// PLCADC/PLADC in production firmware instead of relying on fixed delays.
pub const ADC_CONVERSION_TIME_US: u32 = 5_500;

/// Redundant single-shot comparison (ADCV with RD = 1) time: the datasheet
/// specifies 8 ms because the S-ADCs update at a 125 Hz nominal rate.
pub const REDUNDANT_CONVERSION_TIME_US: u32 = 8_000;
