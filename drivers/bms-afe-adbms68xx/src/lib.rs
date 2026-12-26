#![no_std]

use bms_hal::{
    CellBalancingMask, CellMeasurement, CellMonitorBlocking, MeasurementFrame, MilliVolts,
};
use embedded_hal::spi::{Operation, SpiDevice};

mod codec;
mod commands;
mod ntc;
mod pec;
mod pwm;

pub use codec::*;
pub use commands::*;
pub use ntc::*;
pub use pec::*;
pub use pwm::*;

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
mod tests;
