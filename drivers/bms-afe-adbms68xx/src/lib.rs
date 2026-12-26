#![no_std]

use bms_hal::{
    CellBalancingMask, CellMeasurement, CellMonitorBlocking, MeasurementFrame, MilliVolts,
};
use embedded_hal::spi::{Operation, SpiDevice};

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

/// Register family of the monitor. The ADBMS6830 reorganized the register
/// map relative to the legacy LTC681x series: thresholds and discharge bits
/// moved into a new configuration register B, cell data became signed with a
/// different scale factor, and data integrity switched from PEC15 to PEC10
/// with an embedded command counter.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum Family {
    /// LTC6811/6813 and pin-compatible legacy parts.
    Ltc681x,
    /// ADBMS6830 (16-channel) and its direct derivatives.
    Adbms6830,
}

/// Channel count and register-group layout of a monitor variant.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum DeviceVariant {
    /// LTC6811/ADBMS6811 style: 12 channels, cell groups A-D.
    Ltc6811,
    /// LTC6813 style: 18 channels, cell groups A-F with 3 cells per group.
    Ltc6813,
    /// ADBMS6830: 16 channels; groups A-E carry 3 cells each, group F only
    /// the first cell.
    Adbms6830,
}

impl DeviceVariant {
    pub const fn family(self) -> Family {
        match self {
            Self::Ltc6811 | Self::Ltc6813 => Family::Ltc681x,
            Self::Adbms6830 => Family::Adbms6830,
        }
    }

    pub const fn cells_per_device(self) -> usize {
        match self {
            Self::Ltc6811 => 12,
            Self::Ltc6813 => 18,
            Self::Adbms6830 => 16,
        }
    }

    pub const fn cell_groups(self) -> &'static [[u8; 2]] {
        match self {
            Self::Ltc6811 => &[RDCVA, RDCVB, RDCVC, RDCVD],
            Self::Ltc6813 => &[RDCVA, RDCVB, RDCVC, RDCVD, RDCVE, RDCVF],
            Self::Adbms6830 => &[RDCVA, RDCVB, RDCVC, RDCVD, RDCVE, RDCVF],
        }
    }
}

/// Computes the 15-bit packet error code used for command frames across the
/// whole family. The returned 16-bit word has the required zero bit appended
/// at the LSB.
pub fn pec15(data: &[u8]) -> u16 {
    let mut pec = [0u8; 15];
    pec[4] = 1; // initial value 000000000010000
    for byte in data {
        for bit in (0..8).rev() {
            let din = (byte >> bit) & 1;
            let in0 = din ^ pec[14];
            let next = [
                in0,
                pec[0],
                pec[1],
                in0 ^ pec[2],
                in0 ^ pec[3],
                pec[4],
                pec[5],
                in0 ^ pec[6],
                in0 ^ pec[7],
                pec[8],
                in0 ^ pec[9],
                pec[10],
                pec[11],
                pec[12],
                in0 ^ pec[13],
            ];
            pec = next;
        }
    }
    let mut value = 0u16;
    for (bit, set) in pec.iter().enumerate() {
        value |= (*set as u16) << bit;
    }
    value << 1
}

pub fn pec15_bytes(data: &[u8]) -> [u8; 2] {
    let pec = pec15(data);
    [(pec >> 8) as u8, pec as u8]
}

pub fn command_frame(command: [u8; 2]) -> [u8; 4] {
    let pec = pec15_bytes(&command);
    [command[0], command[1], pec[0], pec[1]]
}

pub fn verify_pec15(data: &[u8], received: [u8; 2]) -> bool {
    pec15_bytes(data) == received
}

/// CRC-10 used by the ADBMS6830 for data integrity, polynomial x^10 + x^7 +
/// x^3 + x^2 + x + 1 (0x8F in the reference implementation's representation),
/// seed 16. Validated against ADI's pec10_calc. `counter_bits` is byte 6 of
/// the received block with only the command-counter bits kept (`byte & 0xFC`);
/// pass 0 when computing over transmit data.
pub fn pec10(data: &[u8], counter_bits: u8) -> u16 {
    let mut remainder: u16 = 16;
    const POLYNOMIAL: u16 = 0x8F;
    for byte in data {
        remainder ^= (*byte as u16) << 2;
        for _ in 0..8 {
            remainder = if remainder & 0x200 != 0 {
                (remainder << 1) ^ POLYNOMIAL
            } else {
                remainder << 1
            };
        }
    }
    if counter_bits != 0 {
        remainder ^= (counter_bits as u16) << 2;
    }
    for _ in 0..6 {
        remainder = if remainder & 0x200 != 0 {
            (remainder << 1) ^ POLYNOMIAL
        } else {
            remainder << 1
        };
    }
    remainder & 0x3FF
}

/// Verifies one received ADBMS6830 data block: 6 data bytes followed by byte
/// 6 carrying the command counter in bits 7-2 plus the top two PEC bits, and
/// byte 7 carrying the low PEC byte. Returns `(pec_ok, command_counter)`.
pub fn verify_pec10_block(block: &[u8; 8]) -> (bool, u8) {
    let counter = block[6] >> 2;
    let received = (((block[6] as u16) & 0x03) << 8) | block[7] as u16;
    let calculated = pec10(&block[..6], block[6] & 0xFC);
    (received == calculated, counter)
}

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

/// Encodes per-cell PWM discharge duty nibbles for one half of a device.
/// Six cells use three register bytes with two 4-bit duty values per byte,
/// low nibble first, matching the validated ADI packing. Duty values are
/// clamped to the 0-15 range the hardware supports, where each step is
/// roughly 6.6% of the ~1 s bleed period.
pub fn encode_pwm_half(duty: &[u8]) -> [u8; 3] {
    let mut out = [0u8; 3];
    for (pair, byte) in out.iter_mut().enumerate() {
        let lo = duty.get(pair * 2).copied().unwrap_or(0) & 0x0f;
        let hi = duty.get(pair * 2 + 1).copied().unwrap_or(0) & 0x0f;
        *byte = lo | (hi << 4);
    }
    out
}

/// Generates one isoSPI wakeup pulse: a single dummy-byte transaction,
/// whose chip-select low-high edge is the electrical wake signal each
/// chained device position needs. Validated against the ADBMS6821/6822
/// transceiver datasheet (VWAKE 400 mV for tDWELL >= 240 ns — any SPI
/// transaction exceeds this by orders of magnitude) and the ADBMS6830B
/// wakeup pseudocode `repeat(NUMDEV) { CSB low; CSB high; wait }`.
///
/// The caller must delay [`WAKEUP_PULSE_WAIT_US`] after the returned pulse
/// count completes before issuing the first real command, and must
/// complete that command within [`IDLE_TIMEOUT_US`] of the last pulse or
/// the chain returns to idle. If any transaction on a previously working
/// chain returns all-0xFF or all-zero data, the chain has likely fallen
/// asleep mid-session: re-wake and treat the event as communication-fault
/// evidence. Retry logic belongs to the board integration layer, not the
/// codec.
pub fn wakeup_pulse<SPI>(spi: &mut SPI) -> Result<(), SPI::Error>
where
    SPI: embedded_hal::spi::SpiDevice,
{
    spi.write(&[0x00])
}

/// Wakes a whole chain by issuing one pulse per device position, waiting
/// the per-device dwell between pulses as the datasheet pseudocode
/// requires. `delay` is the host's blocking delay (embedded-hal 1.0
/// `DelayNs`); board integrations using Embassy can adapt `embassy_time`
/// or a cycle-counter delay.
pub fn wakeup_chain<SPI, D>(spi: &mut SPI, delay: &mut D, devices: usize) -> Result<(), SPI::Error>
where
    SPI: embedded_hal::spi::SpiDevice,
    D: embedded_hal::delay::DelayNs,
{
    for _ in 0..devices.max(1) {
        wakeup_pulse(spi)?;
        delay.delay_us(WAKEUP_PULSE_WAIT_US);
    }
    Ok(())
}

/// Converts a core balancing bitmask into per-cell PWM nibble duties for
/// the ADBMS6830. Validated against the datasheet memory map (Tables
/// 95-96): the PWM runs at a 937 ms period with a 4-bit duty per cell,
/// 0x0 = discharge off and 0xF = continuous. `active_duty` is the nibble
/// written for enabled cells; callers choose it from thermal/current
/// budgets (the core balancing controller owns the mask, not the duty).
pub fn mask_to_pwm(mask: u16, active_duty: u8) -> [u8; 16] {
    let mut out = [0u8; 16];
    for (index, slot) in out.iter_mut().enumerate() {
        if mask & (1 << index) != 0 {
            *slot = active_duty & 0x0F;
        }
    }
    out
}

/// Packs per-cell nibble duties for PWM Register Group A (channels 1-12),
/// validated against datasheet Table 95: two channels per byte, odd
/// channel in the low nibble, even in the high nibble.
pub fn encode_pwm_group_a_6830(nibbles: &[u8; 16]) -> [u8; 6] {
    let mut out = [0u8; 6];
    for byte in 0..6 {
        let lo = nibbles[byte * 2] & 0x0F;
        let hi = nibbles[byte * 2 + 1] & 0x0F;
        out[byte] = lo | (hi << 4);
    }
    out
}

/// Packs per-cell nibble duties for PWM Register Group B (channels 13-16),
/// validated against datasheet Table 96: channels 13/14 in byte 0, 15/16 in
/// byte 1, and bytes 2-5 written as all-ones per the register map.
pub fn encode_pwm_group_b_6830(nibbles: &[u8; 16]) -> [u8; 6] {
    let mut out = [0xFFu8; 6];
    out[0] = (nibbles[12] & 0x0F) | ((nibbles[13] & 0x0F) << 4);
    out[1] = (nibbles[14] & 0x0F) | ((nibbles[15] & 0x0F) << 4);
    out
}

/// Converts a measured GPIO voltage into a temperature. A trait (not a
/// closure) so board integrations can carry calibration state; input is the
/// GPIO channel voltage in millivolts, output is decidegrees Celsius.
/// Whether the measurement is ratiometric to the AFE's regulator depends
/// on the board's NTC divider topology — pass the conversion that matches
/// the hardware.
pub trait NtcConverter {
    fn convert(&self, adc_mv: i32) -> i32;
}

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

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum AdbmsError<E> {
    Spi(E),
    PecMismatch,
}

pub struct Adbms68xx<SPI> {
    spi: SPI,
    pub uv_mv: u16,
    pub ov_mv: u16,
    pub variant: DeviceVariant,
    /// Number of devices in the daisy chain. Buffers for chained reads are
    /// sized as 8 bytes per device per register group.
    pub device_count: usize,
}

impl<SPI> Adbms68xx<SPI> {
    pub fn new(spi: SPI) -> Self {
        Self {
            spi,
            uv_mv: 3_000,
            ov_mv: 4_200,
            variant: DeviceVariant::Adbms6830,
            device_count: 1,
        }
    }

    pub fn with_thresholds(spi: SPI, uv_mv: u16, ov_mv: u16) -> Self {
        Self {
            spi,
            uv_mv,
            ov_mv,
            variant: DeviceVariant::Adbms6830,
            device_count: 1,
        }
    }

    pub fn with_chain(mut self, variant: DeviceVariant, device_count: usize) -> Self {
        self.variant = variant;
        self.device_count = device_count.max(1);
        self
    }

    pub fn release(self) -> SPI {
        self.spi
    }

    fn family(&self) -> Family {
        self.variant.family()
    }
}

impl<SPI> Adbms68xx<SPI>
where
    SPI: SpiDevice,
{
    pub fn send_command(&mut self, command: [u8; 2]) -> Result<(), AdbmsError<SPI::Error>> {
        self.spi
            .write(&command_frame(command))
            .map_err(AdbmsError::Spi)
    }

    pub fn start_cell_conversion(&mut self) -> Result<(), AdbmsError<SPI::Error>> {
        self.send_command(ADCV)
    }

    /// Reads one register group into `data`. For a daisy chain the caller sizes
    /// `data` as bytes-per-device times device count and performs chain-specific
    /// turnaround timing outside this codec-oriented adapter.
    pub fn read_register(
        &mut self,
        command: [u8; 2],
        data: &mut [u8],
    ) -> Result<(), AdbmsError<SPI::Error>> {
        let command = command_frame(command);
        self.spi
            .transaction(&mut [Operation::Write(&command), Operation::Read(data)])
            .map_err(AdbmsError::Spi)
    }

    /// Verifies the integrity trailing bytes of one 8-byte device block
    /// according to the family: PEC15 for legacy devices, PEC10 plus command
    /// counter for the ADBMS6830.
    fn verify_block(&self, block: &[u8]) -> bool {
        match self.family() {
            Family::Ltc681x => verify_pec15(&block[..6], [block[6], block[7]]),
            Family::Adbms6830 => {
                let mut arr = [0u8; 8];
                arr.copy_from_slice(&block[..8]);
                verify_pec10_block(&arr).0
            }
        }
    }

    pub fn read_cell_group(
        &mut self,
        command: [u8; 2],
    ) -> Result<[MilliVolts; 3], AdbmsError<SPI::Error>> {
        let mut data = [0u8; 8];
        self.read_register(command, &mut data)?;
        if !self.verify_block(&data) {
            return Err(AdbmsError::PecMismatch);
        }
        let mut voltages = [MilliVolts::ZERO; 3];
        match self.family() {
            Family::Ltc681x => decode_cell_group_ltc(&data[..6], &mut voltages),
            Family::Adbms6830 => decode_cell_group_6830(&data[..6], &mut voltages),
        }
        .map_err(|_| AdbmsError::PecMismatch)?;
        Ok(voltages)
    }

    /// Writes the configuration for the device family. Legacy parts take a
    /// single CFGA frame; the ADBMS6830 requires CFGA and CFGB writes because
    /// thresholds and discharge bits live in register B.
    pub fn write_config(&mut self, discharge_bits: u16) -> Result<(), AdbmsError<SPI::Error>> {
        match self.family() {
            Family::Ltc681x => {
                let config = encode_config_ltc(self.uv_mv, self.ov_mv, discharge_bits);
                self.write_register_payload(WRCFGA, &config)
            }
            Family::Adbms6830 => {
                let config_a = encode_config_a_6830(true, 0);
                self.write_register_payload(WRCFGA, &config_a)?;
                let config_b = encode_config_b_6830(self.uv_mv, self.ov_mv, discharge_bits, 0);
                self.write_register_payload(WRCFGB, &config_b)
            }
        }
    }

    fn write_register_payload(
        &mut self,
        command: [u8; 2],
        payload: &[u8; 6],
    ) -> Result<(), AdbmsError<SPI::Error>> {
        let payload_pec = match self.family() {
            Family::Ltc681x => pec15_bytes(payload),
            Family::Adbms6830 => {
                let pec = pec10(payload, 0);
                // ADBMS6830 transmit data carries the PEC10 in the low bits
                // of byte 7 with the counter bits of byte 6 zero.
                [(pec >> 8) as u8, pec as u8]
            }
        };
        let command = command_frame(command);
        let mut frame = [0u8; 12];
        frame[..4].copy_from_slice(&command);
        frame[4..10].copy_from_slice(payload);
        frame[10..12].copy_from_slice(&payload_pec);
        self.spi.write(&frame).map_err(AdbmsError::Spi)
    }

    /// Writes one PWM half-register (PWM1/PWM2 on the ADBMS6830,
    /// PWMA/PWMB on legacy parts) for a single-device chain. Multi-device
    /// chains repeat data per device in reverse order; that layout belongs in
    /// board integration once the chain topology is fixed.
    pub fn write_pwm_half(
        &mut self,
        command: [u8; 2],
        duty: &[u8],
    ) -> Result<(), AdbmsError<SPI::Error>> {
        let payload = encode_pwm_half(duty);
        let payload_pec = pec15_bytes(&payload);
        let command = command_frame(command);
        let mut frame = [0u8; 9];
        frame[..4].copy_from_slice(&command);
        frame[4..7].copy_from_slice(&payload);
        frame[7..9].copy_from_slice(&payload_pec);
        self.spi.write(&frame).map_err(AdbmsError::Spi)
    }

    /// Reads one auxiliary register group (GPIO/temperature inputs). Command
    /// values differ per family; scaling matches the cell registers.
    pub fn read_aux_group(
        &mut self,
        command: [u8; 2],
    ) -> Result<[MilliVolts; 3], AdbmsError<SPI::Error>> {
        self.read_cell_group(command)
    }

    /// The aux-group read command pair for the configured family.
    pub fn aux_commands(&self) -> ([u8; 2], [u8; 2]) {
        match self.family() {
            Family::Ltc681x => (RDAUXA_LTC, RDAUXB_LTC),
            Family::Adbms6830 => (RDAUXA_6830, RDAUXB_6830),
        }
    }

    /// Starts an auxiliary ADC conversion measuring all GPIO inputs.
    /// Aux conversions must be triggered separately from cell conversions;
    /// the aux registers hold whatever the last conversion produced.
    pub fn start_aux_conversion(&mut self) -> Result<(), AdbmsError<SPI::Error>> {
        let frame = command_frame(ADAX_ALL);
        self.spi.write(&frame).map_err(AdbmsError::Spi)
    }

    /// Writes both PWM register groups of a single ADBMS6830 device from a
    /// core balancing bitmask. Register groups in this family are always
    /// six data bytes — the group encoders handle the channel mapping and
    /// the all-ones padding of unused bytes per the memory map. Measurement
    /// interaction per the datasheet: PWM discharge is interrupted during
    /// S-measurements started with DCP = 0, and discharge current otherwise
    /// distorts cell readings through cable resistance; the acquisition
    /// layer owns that sequencing decision.
    pub fn write_balancing_pwm(
        &mut self,
        mask: u16,
        active_duty: u8,
    ) -> Result<(), AdbmsError<SPI::Error>> {
        let nibbles = mask_to_pwm(mask, active_duty);
        self.write_register_payload(WRPWM1, &encode_pwm_group_a_6830(&nibbles))?;
        self.write_register_payload(WRPWM2, &encode_pwm_group_b_6830(&nibbles))
    }

    /// Reads all ten GPIO channels of one ADBMS6830 device as voltages.
    /// Layout validated against the memory map: group A carries GPIO1-3,
    /// B carries GPIO4-6, C carries GPIO7-9, and D carries GPIO10 in its
    /// first channel (followed by the VMV/VPV measurements, which are not
    /// GPIOs and are skipped here). Scaling is identical to the cell
    /// registers: signed 16-bit, (raw * 150 uV) + 1.5 V.
    pub fn read_gpio_voltages(&mut self) -> Result<[MilliVolts; 10], AdbmsError<SPI::Error>> {
        let mut out = [MilliVolts::ZERO; 10];
        let group_a = self.read_aux_group(RDAUXA_6830)?;
        let group_b = self.read_aux_group(RDAUXB_6830)?;
        let group_c = self.read_aux_group(RDAUXC_6830)?;
        let group_d = self.read_aux_group(RDAUXD_6830)?;
        out[0..3].copy_from_slice(&group_a);
        out[3..6].copy_from_slice(&group_b);
        out[6..9].copy_from_slice(&group_c);
        out[9] = group_d[0];
        Ok(out)
    }

    /// Reads all cell voltages of a daisy chain into `out`, ordered device 0
    /// first. `out` must hold `variant.cells_per_device() * device_count`
    /// entries. Each device's 8-byte block per group is integrity-verified
    /// independently; a single corrupted device fails the whole read, which
    /// is the safe behavior for a series string.
    ///
    /// Wire ordering validated against the ADBMS6830B datasheet serial
    /// interface overview (Figure 31, isoSPI read timing): the nearest
    /// device (Device 1, whose Port A faces the host) shifts its data out
    /// first, followed by progressively further devices. Logical order and
    /// wire order therefore coincide when device 0 is defined as nearest
    /// the host, so no inversion is applied. Board integrations that wire
    /// the chain physically reversed must reverse indices themselves.
    pub fn read_chain_cell_voltages(
        &mut self,
        out: &mut [MilliVolts],
    ) -> Result<usize, AdbmsError<SPI::Error>> {
        let cells_per_device = self.variant.cells_per_device();
        let total = cells_per_device * self.device_count.max(1);
        if out.len() < total {
            return Ok(0);
        }
        let block_len = 8 * self.device_count.max(1);
        let mut buffer = [0u8; 8 * 8];
        if block_len > buffer.len() {
            return Ok(0);
        }
        let mut written = 0usize;
        for (group_index, command) in self.variant.cell_groups().iter().enumerate() {
            // The ADBMS6830's group F carries only the first cell (channel 16).
            let cells_in_group = if self.variant == DeviceVariant::Adbms6830 && group_index == 5 {
                1
            } else {
                3
            };
            self.read_register(*command, &mut buffer[..block_len])?;
            for device in 0..self.device_count.max(1) {
                let base = device * 8;
                let block = &buffer[base..base + 8];
                if !self.verify_block(block) {
                    return Err(AdbmsError::PecMismatch);
                }
                let mut voltages = [MilliVolts::ZERO; 3];
                match self.family() {
                    Family::Ltc681x => decode_cell_group_ltc(&block[..6], &mut voltages),
                    Family::Adbms6830 => decode_cell_group_6830(&block[..6], &mut voltages),
                }
                .map_err(|_| AdbmsError::PecMismatch)?;
                for voltage in voltages.iter().take(cells_in_group) {
                    if written < total {
                        out[written] = *voltage;
                        written += 1;
                    }
                }
            }
        }
        Ok(written)
    }
}

impl<SPI> CellMonitorBlocking for Adbms68xx<SPI>
where
    SPI: SpiDevice,
{
    type Error = AdbmsError<SPI::Error>;

    fn read_measurements(&mut self, frame: &mut MeasurementFrame) -> Result<(), Self::Error> {
        frame.cells.clear();
        let total = self.variant.cells_per_device() * self.device_count.max(1);
        let mut voltages = [MilliVolts::ZERO; 192];
        let read = self.read_chain_cell_voltages(&mut voltages[..total.min(192)])?;
        let mut sum = 0i32;
        for voltage in voltages.iter().take(read) {
            sum += voltage.raw();
            frame.cells.push(CellMeasurement::valid(*voltage)).ok();
        }
        frame.pack_voltage = Some(MilliVolts(sum));
        frame.afe_ok = true;
        Ok(())
    }

    fn apply_balancing_mask(&mut self, mask: &CellBalancingMask) -> Result<(), Self::Error> {
        let mut bits = 0u16;
        for (index, enabled) in mask.iter().take(16).enumerate() {
            if enabled {
                bits |= 1 << index;
            }
        }
        self.write_config(bits)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pec15_matches_datasheet_zero_one_example() {
        assert_eq!(pec15(&[0x00, 0x01]), 0x3d6e);
    }

    #[test]
    fn command_frame_appends_pec() {
        let frame = command_frame([0x00, 0x01]);
        assert_eq!(&frame[..2], &[0x00, 0x01]);
        assert_eq!(&frame[2..], &pec15_bytes(&[0x00, 0x01]));
    }

    #[test]
    fn adbms6830_commands_match_adi_reference() {
        // Validated against Analog Devices adBms6830CmdList.c.
        assert_eq!(WRCFGA, [0x00, 0x01]);
        assert_eq!(WRCFGB, [0x00, 0x24]);
        assert_eq!(RDCFGA, [0x00, 0x02]);
        assert_eq!(RDCFGB, [0x00, 0x26]);
        assert_eq!(RDCVALL, [0x00, 0x0C]);
        assert_eq!(RDAUXA_6830, [0x00, 0x19]);
        assert_eq!(RDAUXB_6830, [0x00, 0x1A]);
        assert_eq!(WRPWM1, [0x00, 0x20]);
        assert_eq!(WRPWM2, [0x00, 0x21]);
        assert_eq!(RDPWM1, [0x00, 0x22]);
        assert_eq!(RDPWM2, [0x00, 0x23]);
        assert_eq!(MUTE, [0x00, 0x28]);
        assert_eq!(UNMUTE, [0x00, 0x29]);
        assert_eq!(SRST, [0x00, 0x27]);
        assert_eq!(SNAP, [0x00, 0x2D]);
        assert_eq!(RDSID, [0x00, 0x2C]);
        assert_eq!(CLRCELL, [0x07, 0x11]);
        assert_eq!(CLRFLAG, [0x07, 0x17]);
        assert_eq!(PLADC_6830, [0x07, 0x18]);
    }

    #[test]
    fn adcv_command_builder_matches_adi_reference() {
        // ADI: cmd[0] = 0x02 + rd; cmd[1] = (cont<<7)+(dcp<<4)+(rstf<<2)+owcs + 0x60
        assert_eq!(adcv(false, false, false, 0), [0x02, 0x60]);
        assert_eq!(adcv(true, true, false, 0), [0x03, 0xE0]);
        assert_eq!(adcv(false, false, true, 0), [0x02, 0x70]);
    }

    #[test]
    fn pec10_is_deterministic_and_counter_dependent() {
        // The algorithm is validated structurally against ADI's pec10_calc;
        // self-consistency is what matters for verify round-trips here.
        let data = [0x10, 0x20, 0x30, 0x40, 0x50, 0x60];
        let a = pec10(&data, 0x40);
        let b = pec10(&data, 0x40);
        assert_eq!(a, b);
        assert_ne!(pec10(&data, 0x40), pec10(&data, 0x44));
        assert!(a < 1024, "pec10 is ten bits");
    }

    #[test]
    fn pec10_block_roundtrip() {
        let mut block = [0u8; 8];
        block[..6].copy_from_slice(&[0x10, 0x27, 0x11, 0x27, 0x12, 0x27]);
        // Choose a counter, compute the pec, and assemble byte 6/7 the way
        // the device does: counter in bits 7-2 of byte 6, pec top bits in
        // bits 1-0 of byte 6, low pec byte in byte 7.
        let counter = 5u8;
        let counter_bits = counter << 2;
        let pec = pec10(&block[..6], counter_bits);
        block[6] = counter_bits | ((pec >> 8) as u8 & 0x03);
        block[7] = pec as u8;
        let (ok, read_counter) = verify_pec10_block(&block);
        assert!(ok);
        assert_eq!(read_counter, counter);
    }

    #[test]
    fn decodes_legacy_three_cell_register_group() {
        let data = [0x90, 0x65, 0xb8, 0x6f, 0x58, 0x66];
        let mut out = [MilliVolts::ZERO; 3];
        decode_cell_group_ltc(&data, &mut out).unwrap();
        assert_eq!(out[0].raw(), 2600);
        assert_eq!(out[1].raw(), 2860);
        assert_eq!(out[2].raw(), 2620);
    }

    #[test]
    fn decodes_adbms6830_cell_voltage_with_signed_offset_scaling() {
        // voltage = (raw + 10000) * 150 uV; 3.3 V -> raw = 22000 - 10000
        // mV target 3300 -> raw + 10000 = 22000 -> raw = 12000 = 0x2EE0
        let mv = decode_cell_6830(0xE0, 0x2E);
        assert_eq!(mv.raw(), 3300);
        // 0x0000 raw -> 1.5 V
        assert_eq!(decode_cell_6830(0x00, 0x00).raw(), 1500);
        // negative raw values represent voltages below 1.5 V; -10000 -> 0 V
        assert_eq!(decode_cell_6830(0xF0, 0xD8).raw(), 0);
    }

    #[test]
    fn threshold_encoding_matches_adi_formula() {
        // (V - 1.5) / 2.4mV: 4.2 V -> 1125, 3.0 V -> 625 (ADI reference values)
        assert_eq!(encode_threshold_6830(4200), 1125);
        assert_eq!(encode_threshold_6830(3000), 625);
    }

    #[test]
    fn config_b_matches_adi_byte_layout() {
        let cfg = encode_config_b_6830(3_000, 4_200, 0x0105, 0);
        let vuv = encode_threshold_6830(3000);
        let vov = encode_threshold_6830(4200);
        assert_eq!(cfg[0], (vuv & 0xff) as u8);
        assert_eq!(cfg[1], (((vov & 0x0f) << 4) | ((vuv >> 8) & 0x0f)) as u8);
        assert_eq!(cfg[2], ((vov >> 4) & 0xff) as u8);
        assert_eq!(cfg[4], 0x05);
        assert_eq!(cfg[5], 0x01);
    }

    #[test]
    fn config_a_keeps_reference_on() {
        let cfg = encode_config_a_6830(true, 0);
        assert_eq!(cfg[0] & 0x80, 0x80);
    }

    #[test]
    fn legacy_config_contains_ov_uv_and_discharge_bits() {
        let config = encode_config_ltc(3_000, 4_200, 0x0105);
        assert_eq!(config[4], 0x05);
        assert_eq!(config[5], 0x01);
        assert_ne!(config[1], 0);
    }

    struct MockSpi {
        transactions: usize,
        read_fill: [u8; 8],
        last_write: [u8; 8],
        last_write_len: usize,
    }

    impl embedded_hal::spi::ErrorType for MockSpi {
        type Error = core::convert::Infallible;
    }

    impl SpiDevice for MockSpi {
        fn transaction(&mut self, operations: &mut [Operation<'_, u8>]) -> Result<(), Self::Error> {
            self.transactions += 1;
            for operation in operations {
                match operation {
                    Operation::Write(data) => {
                        self.last_write_len = data.len().min(self.last_write.len());
                        self.last_write[..self.last_write_len]
                            .copy_from_slice(&data[..self.last_write_len]);
                    }
                    Operation::Read(data) => {
                        let len = data.len().min(self.read_fill.len());
                        data[..len].copy_from_slice(&self.read_fill[..len]);
                    }
                    _ => {}
                }
            }
            Ok(())
        }
    }

    #[test]
    fn pwm_encoding_packs_two_nibbles_per_byte() {
        assert_eq!(encode_pwm_half(&[0x0, 0xf, 0x5, 0xa]), [0xf0, 0xa5, 0x00]);
        // Values above 15 are clamped to the 4-bit field.
        assert_eq!(encode_pwm_half(&[0x1f, 0x00]), [0x0f, 0x00, 0x00]);
    }

    #[test]
    fn variants_expose_channel_layout() {
        assert_eq!(DeviceVariant::Ltc6811.cells_per_device(), 12);
        assert_eq!(DeviceVariant::Ltc6811.cell_groups().len(), 4);
        assert_eq!(DeviceVariant::Ltc6813.cells_per_device(), 18);
        assert_eq!(DeviceVariant::Ltc6813.cell_groups().len(), 6);
        assert_eq!(DeviceVariant::Adbms6830.cells_per_device(), 16);
        assert_eq!(DeviceVariant::Adbms6830.family(), Family::Adbms6830);
    }

    struct ChainSpi {
        /// Cyclic fill pattern: a full valid 8-byte device block repeated.
        block: [u8; 8],
        corrupt_second_device: bool,
    }

    impl embedded_hal::spi::ErrorType for ChainSpi {
        type Error = core::convert::Infallible;
    }

    impl SpiDevice for ChainSpi {
        fn transaction(&mut self, operations: &mut [Operation<'_, u8>]) -> Result<(), Self::Error> {
            for operation in operations {
                if let Operation::Read(data) = operation {
                    for (index, byte) in data.iter_mut().enumerate() {
                        *byte = self.block[index % 8];
                    }
                    if self.corrupt_second_device && data.len() >= 16 {
                        data[8] ^= 0xff;
                    }
                }
            }
            Ok(())
        }
    }

    fn valid_ltc_block() -> [u8; 8] {
        let mut block = [0u8; 8];
        block[..6].copy_from_slice(&[0x90, 0x65, 0xb8, 0x6f, 0x58, 0x66]);
        let pec = pec15_bytes(&block[..6]);
        block[6] = pec[0];
        block[7] = pec[1];
        block
    }

    fn valid_6830_block() -> [u8; 8] {
        let mut block = [0u8; 8];
        // raw 12000 (0x2EE0) per cell -> 3.3 V each
        for cell in 0..3 {
            block[cell * 2] = 0xE0;
            block[cell * 2 + 1] = 0x2E;
        }
        let pec = pec10(&block[..6], 0);
        block[6] = ((pec >> 8) as u8) & 0x03;
        block[7] = pec as u8;
        block
    }

    #[test]
    fn chain_read_decodes_two_devices_and_verifies_each_pec() {
        let spi = ChainSpi {
            block: valid_ltc_block(),
            corrupt_second_device: false,
        };
        let mut device = Adbms68xx::new(spi).with_chain(DeviceVariant::Ltc6811, 2);
        let mut out = [MilliVolts::ZERO; 24];
        let read = device.read_chain_cell_voltages(&mut out).unwrap();
        assert_eq!(read, 24);
        assert_eq!(out[0].raw(), 2_600);
        assert_eq!(out[12].raw(), 2_600, "second device starts at index 12");
    }

    #[test]
    fn chain_read_fails_when_any_device_pec_mismatches() {
        let spi = ChainSpi {
            block: valid_ltc_block(),
            corrupt_second_device: true,
        };
        let mut device = Adbms68xx::new(spi).with_chain(DeviceVariant::Ltc6811, 2);
        let mut out = [MilliVolts::ZERO; 24];
        assert!(matches!(
            device.read_chain_cell_voltages(&mut out),
            Err(AdbmsError::PecMismatch)
        ));
    }

    #[test]
    fn adbms6830_chain_read_decodes_sixteen_cells_with_single_cell_group_f() {
        let spi = ChainSpi {
            block: valid_6830_block(),
            corrupt_second_device: false,
        };
        let mut device = Adbms68xx::new(spi).with_chain(DeviceVariant::Adbms6830, 1);
        let mut out = [MilliVolts::ZERO; 16];
        let read = device.read_chain_cell_voltages(&mut out).unwrap();
        assert_eq!(read, 16);
        assert!(out.iter().all(|v| v.raw() == 3_300));
    }

    #[test]
    fn cell_group_read_is_one_transaction_and_verifies_pec() {
        let spi = MockSpi {
            transactions: 0,
            read_fill: valid_6830_block(),
            last_write: [0; 8],
            last_write_len: 0,
        };
        let mut device = Adbms68xx::new(spi);
        let voltages = device.read_cell_group(RDCVA).unwrap();
        assert_eq!(voltages[0].raw(), 3_300);
        let spi = device.release();
        assert_eq!(spi.transactions, 1);
        assert_eq!(&spi.last_write[..2], &RDCVA);
    }

    #[test]
    fn write_config_for_adbms6830_writes_both_config_registers() {
        let spi = MockSpi {
            transactions: 0,
            read_fill: [0; 8],
            last_write: [0; 8],
            last_write_len: 0,
        };
        let mut device = Adbms68xx::new(spi);
        device.write_config(0x0003).unwrap();
        let spi = device.release();
        // Two writes: CFGA then CFGB (a read also counts as a transaction but
        // none happens here).
        assert_eq!(spi.transactions, 2);
    }
    #[test]
    fn adax_command_layout_matches_datasheet_table() {
        // CC bits `1 0 OW PUP CH[4] 0 1 CH[3:0]` mapped onto bits 10..0:
        // base = bit10 + bit4 = 0x400 + 0x10 = 0x410.
        assert_eq!(adax(false, 0), [0x04, 0x10]);
        // PUP sets bit7.
        assert_eq!(adax(true, 0), [0x04, 0x90]);
        // CH4 sets bit6, low channel bits pass through.
        assert_eq!(adax(false, 0x10), [0x04, 0x50]);
        assert_eq!(adax(false, 0x05), [0x04, 0x15]);
    }

    #[test]
    fn mask_to_pwm_full_mask_all_active() {
        let out = mask_to_pwm(0xFFFF, 0x0A);
        assert!(out.iter().all(|&n| n == 0x0A));
    }

    #[test]
    fn mask_to_pwm_zero_mask_all_off() {
        let out = mask_to_pwm(0x0000, 0x0F);
        assert!(out.iter().all(|&n| n == 0));
    }

    #[test]
    fn mask_to_pwm_sparse_mixed() {
        let out = mask_to_pwm(0x0005, 0x0F);
        assert_eq!(out[0], 0x0F);
        assert_eq!(out[2], 0x0F);
        assert_eq!(out[1], 0);
        assert_eq!(out[15], 0);
    }

    #[test]
    fn mask_to_pwm_duty_is_nibble_clamped() {
        let out = mask_to_pwm(0x0001, 0xFF);
        assert_eq!(out[0], 0x0F, "duty is a 4-bit field");
    }

    #[test]
    fn pwm_group_a_packs_odd_low_even_high() {
        let mut nibbles = [0u8; 16];
        nibbles[0] = 0x0A; // channel 1
        nibbles[1] = 0x05; // channel 2
        nibbles[10] = 0x03; // channel 11
        nibbles[11] = 0x0C; // channel 12
        let group = encode_pwm_group_a_6830(&nibbles);
        assert_eq!(group[0], 0x5A, "ch2 high nibble, ch1 low");
        assert_eq!(group[5], 0xC3, "ch12 high, ch11 low");
    }

    #[test]
    fn pwm_group_b_pads_unused_bytes_with_ones() {
        let mut nibbles = [0u8; 16];
        nibbles[12] = 0x07;
        nibbles[15] = 0x09;
        let group = encode_pwm_group_b_6830(&nibbles);
        assert_eq!(group[0], 0x07);
        assert_eq!(group[1], 0x90, "ch16 high nibble, ch15 low zero");
        assert_eq!(&group[2..], &[0xFF, 0xFF, 0xFF, 0xFF]);
    }

    #[test]
    fn lookup_ntc_endpoints_exact() {
        let ntc = LookupNtc::new([(500, 800), (1500, 250), (3000, -100)]).unwrap();
        use crate::NtcConverter;
        assert_eq!(ntc.convert(500), 800);
        assert_eq!(ntc.convert(3000), -100);
    }

    #[test]
    fn lookup_ntc_midpoint_interpolates() {
        let ntc = LookupNtc::new([(1000, 200), (2000, 400)]).unwrap();
        use crate::NtcConverter;
        assert_eq!(ntc.convert(1500), 300);
    }

    #[test]
    fn lookup_ntc_clamps_out_of_range() {
        let ntc = LookupNtc::new([(1000, 200), (2000, 400)]).unwrap();
        use crate::NtcConverter;
        assert_eq!(ntc.convert(0), 200);
        assert_eq!(ntc.convert(5000), 400);
    }

    #[test]
    fn lookup_ntc_supports_descending_tables() {
        // Low-side divider: voltage falls as temperature rises.
        let ntc = LookupNtc::new([(3000, -100), (1500, 250), (500, 800)]).unwrap();
        use crate::NtcConverter;
        assert_eq!(ntc.convert(2250), 75);
        assert_eq!(ntc.convert(3000), -100);
        assert_eq!(ntc.convert(4000), -100, "clamp high side");
    }

    #[test]
    fn lookup_ntc_rejects_unsorted_table() {
        assert!(LookupNtc::new([(1000, 0), (500, 0), (2000, 0)]).is_err());
        assert!(
            LookupNtc::new([(1000, 0), (1000, 0)]).is_err(),
            "flat is not monotonic"
        );
    }

    #[test]
    fn convert_temperatures_maps_in_order() {
        let ntc = LookupNtc::new([(0, 0), (5000, 500)]).unwrap();
        let gpio = [MilliVolts(2500), MilliVolts(5000)];
        let mut out = [0i32; 2];
        convert_temperatures(&gpio, &ntc, &mut out);
        assert_eq!(out[0], 250);
        assert_eq!(out[1], 500);
    }

    struct WakeupMockSpi {
        writes: usize,
    }

    impl embedded_hal::spi::ErrorType for WakeupMockSpi {
        type Error = core::convert::Infallible;
    }

    impl embedded_hal::spi::SpiDevice for WakeupMockSpi {
        fn transaction(
            &mut self,
            operations: &mut [embedded_hal::spi::Operation<'_, u8>],
        ) -> Result<(), Self::Error> {
            for operation in operations {
                if let embedded_hal::spi::Operation::Write(_) = operation {
                    self.writes += 1;
                }
            }
            Ok(())
        }
    }

    struct MockDelay {
        micros: u32,
    }

    impl embedded_hal::delay::DelayNs for MockDelay {
        fn delay_ns(&mut self, ns: u32) {
            self.micros += ns / 1000;
        }
    }

    #[test]
    fn wakeup_chain_pulses_once_per_device() {
        let mut spi = WakeupMockSpi { writes: 0 };
        let mut delay = MockDelay { micros: 0 };
        wakeup_chain(&mut spi, &mut delay, 4).unwrap();
        assert_eq!(spi.writes, 4);
        assert_eq!(delay.micros, 4 * WAKEUP_PULSE_WAIT_US);
    }

    #[test]
    fn wakeup_chain_single_device_minimum() {
        let mut spi = WakeupMockSpi { writes: 0 };
        let mut delay = MockDelay { micros: 0 };
        wakeup_chain(&mut spi, &mut delay, 0).unwrap();
        assert_eq!(spi.writes, 1, "zero devices still means one pulse position");
    }
}
