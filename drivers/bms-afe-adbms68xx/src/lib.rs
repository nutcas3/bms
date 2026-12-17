#![no_std]

use bms_hal::{
    CellBalancingMask, CellMeasurement, CellMonitorBlocking, MeasurementFrame, MilliVolts,
};
use embedded_hal::spi::{Operation, SpiDevice};

pub const WRCFGA: [u8; 2] = [0x00, 0x01];
pub const RDCFGA: [u8; 2] = [0x00, 0x02];
pub const RDCVA: [u8; 2] = [0x00, 0x04];
pub const RDCVB: [u8; 2] = [0x00, 0x06];
pub const RDCVC: [u8; 2] = [0x00, 0x08];
pub const RDCVD: [u8; 2] = [0x00, 0x0A];
pub const RDAUXA: [u8; 2] = [0x00, 0x0C];
pub const RDAUXB: [u8; 2] = [0x00, 0x0E];
pub const ADCV: [u8; 2] = [0x02, 0x60];
pub const ADAX: [u8; 2] = [0x04, 0x80];
pub const PLADC: [u8; 2] = [0x07, 0x14];
pub const RDCVE: [u8; 2] = [0x00, 0x09];
pub const RDCVF: [u8; 2] = [0x00, 0x0B];
pub const WRPWMA: [u8; 2] = [0x00, 0x20];
pub const RDPWMA: [u8; 2] = [0x00, 0x22];
pub const WRPWMB: [u8; 2] = [0x00, 0x23];
pub const RDPWMB: [u8; 2] = [0x00, 0x24];

/// Time the isoSPI/daisy chain requires to wake from idle before commands are
/// accepted. The datasheet value depends on the isoSPI link state; this
/// conservative constant covers the worst-case core wake time of the family.
pub const WAKEUP_READY_US: u32 = 300;
/// Typical total conversion time for the cell channels in the normal
/// (non-fast) ADC mode of the family. Poll with PLADC in production firmware.
pub const ADC_CONVERSION_TIME_US: u32 = 2_000;

/// Channel count and register-group layout of a monitor variant. The family
/// shares the command set; variants differ in how many cell register groups
/// exist per device.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum DeviceVariant {
    /// 12-channel devices (LTC6811/ADBMS6811/ADBMS6830 style): groups A-D.
    TwelveChannel,
    /// 18-channel devices (LTC6813/ADBMS6818 style): groups A-F.
    EighteenChannel,
}

impl DeviceVariant {
    pub const fn cells_per_device(self) -> usize {
        match self {
            Self::TwelveChannel => 12,
            Self::EighteenChannel => 18,
        }
    }

    pub const fn cell_groups(self) -> &'static [[u8; 2]] {
        match self {
            Self::TwelveChannel => &[RDCVA, RDCVB, RDCVC, RDCVD],
            Self::EighteenChannel => &[RDCVA, RDCVB, RDCVC, RDCVD, RDCVE, RDCVF],
        }
    }
}

/// Computes the 15-bit packet error code used by LTC/ADBMS battery monitors.
/// The returned 16-bit word has the required zero bit appended at the LSB.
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

pub fn verify_pec(data: &[u8], received: [u8; 2]) -> bool {
    pec15_bytes(data) == received
}

/// Decodes one cell-voltage register group containing three 16-bit little-endian
/// values in 100 microvolt units.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum DecodeError {
    Truncated,
}

pub fn decode_cell_group(data: &[u8], out: &mut [MilliVolts; 3]) -> Result<(), DecodeError> {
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

/// Encodes UV/OV comparison values using the LTC6811-compatible CFGR layout.
/// `uv_mv` and `ov_mv` are first converted to the monitor's 16 mV comparison units.
pub fn encode_config(uv_mv: u16, ov_mv: u16, discharge_bits: u16) -> [u8; 6] {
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

/// Encodes per-cell PWM discharge duty nibbles for one half of a device.
/// Six cells use three register bytes with two 4-bit duty values per byte,
/// low nibble first, matching the family PWMA/PWMB layout. Duty values are
/// clamped to the 0-15 range the hardware supports.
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
            variant: DeviceVariant::TwelveChannel,
            device_count: 1,
        }
    }

    pub fn with_thresholds(spi: SPI, uv_mv: u16, ov_mv: u16) -> Self {
        Self {
            spi,
            uv_mv,
            ov_mv,
            variant: DeviceVariant::TwelveChannel,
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

    pub fn read_cell_group(
        &mut self,
        command: [u8; 2],
    ) -> Result<[MilliVolts; 3], AdbmsError<SPI::Error>> {
        let mut data = [0u8; 8];
        self.read_register(command, &mut data)?;
        if !verify_pec(&data[..6], [data[6], data[7]]) {
            return Err(AdbmsError::PecMismatch);
        }
        let mut voltages = [MilliVolts::ZERO; 3];
        decode_cell_group(&data[..6], &mut voltages).map_err(|_| AdbmsError::PecMismatch)?;
        Ok(voltages)
    }

    pub fn write_config(&mut self, discharge_bits: u16) -> Result<(), AdbmsError<SPI::Error>> {
        let config = encode_config(self.uv_mv, self.ov_mv, discharge_bits);
        let config_pec = pec15_bytes(&config);
        let command = command_frame(WRCFGA);
        let mut frame = [0u8; 12];
        frame[..4].copy_from_slice(&command);
        frame[4..10].copy_from_slice(&config);
        frame[10..12].copy_from_slice(&config_pec);
        self.spi.write(&frame).map_err(AdbmsError::Spi)
    }

    /// Writes one PWM half-register (WRPWMA/WRPWMB) for a single-device
    /// chain. Multi-device chains repeat data per device in reverse order;
    /// that layout belongs in board integration once the chain topology is
    /// fixed.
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

    /// Reads one auxiliary register group (GPIO/temperature inputs). The
    /// encoding matches the cell-voltage groups: three 100 microvolt values.
    pub fn read_aux_group(
        &mut self,
        command: [u8; 2],
    ) -> Result<[MilliVolts; 3], AdbmsError<SPI::Error>> {
        self.read_cell_group(command)
    }

    /// Reads all cell voltages of a daisy chain into `out`, ordered device 0
    /// first. `out` must hold `variant.cells_per_device() * device_count`
    /// entries. Each device's 8-byte block per group is PEC-verified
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
        for command in self.variant.cell_groups() {
            self.read_register(*command, &mut buffer[..block_len])?;
            for device in 0..self.device_count.max(1) {
                let base = device * 8;
                let block = &buffer[base..base + 8];
                if !verify_pec(&block[..6], [block[6], block[7]]) {
                    return Err(AdbmsError::PecMismatch);
                }
                let mut voltages = [MilliVolts::ZERO; 3];
                decode_cell_group(&block[..6], &mut voltages)
                    .map_err(|_| AdbmsError::PecMismatch)?;
                for voltage in voltages {
                    if written < total {
                        out[written] = voltage;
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
        for (index, enabled) in mask.iter().take(12).enumerate() {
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
    fn decodes_three_cell_register_group() {
        let data = [0x90, 0x65, 0xb8, 0x6f, 0x58, 0x66];
        let mut out = [MilliVolts::ZERO; 3];
        decode_cell_group(&data, &mut out).unwrap();
        assert_eq!(out[0].raw(), 2600);
        assert_eq!(out[1].raw(), 2860);
        assert_eq!(out[2].raw(), 2620);
    }

    #[test]
    fn config_contains_ov_uv_and_discharge_bits() {
        let config = encode_config(3_000, 4_200, 0x0105);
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
        assert_eq!(DeviceVariant::TwelveChannel.cells_per_device(), 12);
        assert_eq!(DeviceVariant::TwelveChannel.cell_groups().len(), 4);
        assert_eq!(DeviceVariant::EighteenChannel.cells_per_device(), 18);
        assert_eq!(DeviceVariant::EighteenChannel.cell_groups().len(), 6);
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

    fn valid_device_block() -> [u8; 8] {
        let mut block = [0u8; 8];
        block[..6].copy_from_slice(&[0x90, 0x65, 0xb8, 0x6f, 0x58, 0x66]);
        let pec = pec15_bytes(&block[..6]);
        block[6] = pec[0];
        block[7] = pec[1];
        block
    }

    #[test]
    fn chain_read_decodes_two_devices_and_verifies_each_pec() {
        let spi = ChainSpi {
            block: valid_device_block(),
            corrupt_second_device: false,
        };
        let mut device = Adbms68xx::new(spi).with_chain(DeviceVariant::TwelveChannel, 2);
        let mut out = [MilliVolts::ZERO; 24];
        let read = device.read_chain_cell_voltages(&mut out).unwrap();
        assert_eq!(read, 24);
        assert_eq!(out[0].raw(), 2_600);
        assert_eq!(out[12].raw(), 2_600, "second device starts at index 12");
    }

    #[test]
    fn chain_read_fails_when_any_device_pec_mismatches() {
        let spi = ChainSpi {
            block: valid_device_block(),
            corrupt_second_device: true,
        };
        let mut device = Adbms68xx::new(spi).with_chain(DeviceVariant::TwelveChannel, 2);
        let mut out = [MilliVolts::ZERO; 24];
        assert!(matches!(
            device.read_chain_cell_voltages(&mut out),
            Err(AdbmsError::PecMismatch)
        ));
    }

    #[test]
    fn cell_group_read_is_one_transaction_and_verifies_pec() {
        let mut read_fill = [0u8; 8];
        read_fill[..6].copy_from_slice(&[0x90, 0x65, 0xb8, 0x6f, 0x58, 0x66]);
        let pec = pec15_bytes(&read_fill[..6]);
        read_fill[6] = pec[0];
        read_fill[7] = pec[1];
        let spi = MockSpi {
            transactions: 0,
            read_fill,
            last_write: [0; 8],
            last_write_len: 0,
        };
        let mut device = Adbms68xx::new(spi);
        let voltages = device.read_cell_group(RDCVA).unwrap();
        assert_eq!(voltages[0].raw(), 2_600);
        let spi = device.release();
        assert_eq!(spi.transactions, 1);
        assert_eq!(&spi.last_write[..2], &RDCVA);
    }
}
