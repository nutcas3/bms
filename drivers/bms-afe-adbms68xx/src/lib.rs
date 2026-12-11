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

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum AdbmsError<E> {
    Spi(E),
    PecMismatch,
}

pub struct Adbms68xx<SPI> {
    spi: SPI,
    pub uv_mv: u16,
    pub ov_mv: u16,
}

impl<SPI> Adbms68xx<SPI> {
    pub fn new(spi: SPI) -> Self {
        Self {
            spi,
            uv_mv: 3_000,
            ov_mv: 4_200,
        }
    }

    pub fn with_thresholds(spi: SPI, uv_mv: u16, ov_mv: u16) -> Self {
        Self { spi, uv_mv, ov_mv }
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
}

impl<SPI> CellMonitorBlocking for Adbms68xx<SPI>
where
    SPI: SpiDevice,
{
    type Error = AdbmsError<SPI::Error>;

    fn read_measurements(&mut self, frame: &mut MeasurementFrame) -> Result<(), Self::Error> {
        frame.cells.clear();
        let mut sum = 0i32;
        for command in [RDCVA, RDCVB, RDCVC, RDCVD] {
            let voltages = self.read_cell_group(command)?;
            for voltage in voltages {
                sum += voltage.raw();
                frame.cells.push(CellMeasurement::valid(voltage)).ok();
            }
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
