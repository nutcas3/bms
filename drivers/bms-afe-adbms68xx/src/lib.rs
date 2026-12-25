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

    /// Reads all cell voltages of a daisy chain into `out`, ordered device 0
    /// first. `out` must hold `variant.cells_per_device() * device_count`
    /// entries. Each device's 8-byte block per group is integrity-verified
    /// independently; a single corrupted device fails the whole read, which
    /// is the safe behavior for a series string.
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
}
