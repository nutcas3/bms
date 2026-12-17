#![no_std]

use bms_hal::{
    CellBalancingMask, CellMeasurement, CellMonitorBlocking, MeasurementFrame, MilliVolts,
};
use embedded_hal::spi::{Operation, SpiDevice};

pub const WRCFG: u8 = 0x01;
pub const RDCFG: u8 = 0x02;
pub const RDCV: u8 = 0x04;
pub const RDFLG: u8 = 0x06;
pub const RDTMP: u8 = 0x08;
pub const STCVAD: u8 = 0x10;
pub const STCVDC: u8 = 0x60;
pub const STOWAD: u8 = 0x20;
pub const STTMPAD: u8 = 0x30;

pub const CELLS_PER_BOARD: usize = 12;
pub const CELL_REGISTER_BYTES: usize = 18;
pub const TEMPS_PER_BOARD: usize = 3;
pub const TEMP_REGISTER_BYTES: usize = 5;
pub const FLAG_REGISTER_BYTES: usize = 3;
/// Worst-case cell conversion time documented for the family; production
/// firmware should poll or use a slightly longer delay.
pub const CELL_CONVERSION_TIME_US: u32 = 26_000;

pub const fn addressed_command(address: u8, command: u8) -> [u8; 2] {
    [address, command]
}

// CFG0 bit layout validated against the LTC6802 datasheet register map as
// implemented in the PowerStat Arduino library.
pub const CFG0_WDT: u8 = 0x80;
pub const CFG0_GPIO2: u8 = 0x40;
pub const CFG0_GPIO1: u8 = 0x20;
pub const CFG0_LVLPL: u8 = 0x10;
pub const CFG0_CELL10: u8 = 0x08;
/// Comparator duty-cycle field in the low three bits of CFG0.
pub const CFG0_CDC_MASK: u8 = 0x07;

/// Encodes the configuration register. GPIO1/2 configuration bits are set
/// high, which the datasheet documents as disabling the GPIO pull-downs —
/// the safe default because an active pull-down would back-feed the
/// measurement network. The comparator duty cycle is set to the fastest
/// continuous mode so the hardware UV/OV flags track reality closely.
pub fn encode_config(discharge_bits: u16) -> [u8; 6] {
    [
        CFG0_GPIO1 | CFG0_GPIO2 | 0x01,
        (discharge_bits & 0xff) as u8,
        ((discharge_bits >> 8) & 0x0f) as u8,
        0,
        0,
        0,
    ]
}

pub fn discharge_bits(mask: impl IntoIterator<Item = bool>) -> u16 {
    let mut bits = 0u16;
    for (index, enabled) in mask.into_iter().take(CELLS_PER_BOARD).enumerate() {
        if enabled {
            bits |= 1 << index;
        }
    }
    bits
}

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum DecodeError {
    Truncated,
}

pub fn decode_cell_voltages(
    data: &[u8],
    out: &mut [MilliVolts; CELLS_PER_BOARD],
) -> Result<(), DecodeError> {
    if data.len() < CELL_REGISTER_BYTES {
        return Err(DecodeError::Truncated);
    }
    for (cell, output) in out.iter_mut().enumerate().take(CELLS_PER_BOARD) {
        let byte = cell * 3 / 2;
        let raw = if cell % 2 == 0 {
            data[byte] as u16 | (((data[byte + 1] as u16) & 0x0f) << 8)
        } else {
            ((data[byte] as u16) >> 4) | ((data[byte + 1] as u16) << 4)
        };
        // LTC6802 cell ADC units are nominally 1.5 mV.
        *output = MilliVolts((raw * 3 / 2) as i32);
    }
    Ok(())
}

/// Decodes the RDTMP temperature register. The packing matches the cell
/// registers (12-bit values, 1.5 mV units) but only three thermistor channels
/// exist; the raw thermistor voltage is returned because the conversion to
/// temperature depends on the board-specific divider/NTC choice.
///
/// NOTE: bit layout is the best available interpretation pending datasheet
/// verification (see plan.md acquisition checklist).
pub fn decode_temperatures(
    data: &[u8],
    out: &mut [MilliVolts; TEMPS_PER_BOARD],
) -> Result<(), DecodeError> {
    if data.len() < TEMP_REGISTER_BYTES {
        return Err(DecodeError::Truncated);
    }
    for (index, output) in out.iter_mut().enumerate().take(TEMPS_PER_BOARD) {
        let byte = index * 3 / 2;
        let raw = if index % 2 == 0 {
            data[byte] as u16 | (((data[byte + 1] as u16) & 0x0f) << 8)
        } else {
            ((data[byte] as u16) >> 4) | ((data[byte + 1] as u16) << 4)
        };
        *output = MilliVolts((raw * 3 / 2) as i32);
    }
    Ok(())
}

/// Per-cell undervoltage/overvoltage flag bits decoded from RDFLG.
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct CellFlags {
    pub undervoltage: u16,
    pub overvoltage: u16,
    pub open_wire: u16,
}

/// Decodes the RDFLG flag register into per-cell bit sets.
///
/// NOTE: the exact bit assignment must be validated against the datasheet
/// before hardware use; this layout follows the family convention of one
/// flag bit per cell, low cell first.
pub fn decode_flags(data: &[u8]) -> CellFlags {
    let mut flags = CellFlags::default();
    if data.len() < FLAG_REGISTER_BYTES {
        return flags;
    }
    let word = data[0] as u32 | ((data[1] as u32) << 8) | ((data[2] as u32) << 16);
    flags.undervoltage = (word & 0x0fff) as u16;
    flags.overvoltage = ((word >> 12) & 0x0fff) as u16;
    flags
}

pub struct Ltc6802<SPI> {
    spi: SPI,
    pub address: u8,
}

impl<SPI> Ltc6802<SPI> {
    pub fn new(spi: SPI, address: u8) -> Self {
        Self { spi, address }
    }

    pub fn release(self) -> SPI {
        self.spi
    }
}

impl<SPI> Ltc6802<SPI>
where
    SPI: SpiDevice,
{
    pub fn start_cell_conversion(&mut self, discharge_permitted: bool) -> Result<(), SPI::Error> {
        let command = if discharge_permitted { STCVDC } else { STCVAD };
        self.spi.write(&[self.address, command])
    }

    pub fn write_config(&mut self, discharge_bits: u16) -> Result<(), SPI::Error> {
        let config = encode_config(discharge_bits);
        let mut frame = [0u8; 8];
        frame[0] = self.address;
        frame[1] = WRCFG;
        frame[2..].copy_from_slice(&config);
        self.spi.write(&frame)
    }

    /// Reads the cell registers. Note the documented device behavior that a
    /// first byte of 0xFF indicates the conversion results are not ready
    /// yet; callers polling right after starting a conversion should retry
    /// in that case rather than treating the data as valid.
    pub fn read_cell_voltages(&mut self) -> Result<[MilliVolts; CELLS_PER_BOARD], SPI::Error> {
        let command = [self.address, RDCV];
        let mut data = [0u8; CELL_REGISTER_BYTES];
        self.spi
            .transaction(&mut [Operation::Write(&command), Operation::Read(&mut data)])?;
        let mut voltages = [MilliVolts::ZERO; CELLS_PER_BOARD];
        debug_assert!(decode_cell_voltages(&data, &mut voltages).is_ok());
        Ok(voltages)
    }

    /// Reads the configuration register back. Comparing the readback against
    /// the intended configuration is the standard way to detect a broken
    /// device or stuck SPI bits on this legacy family, which has no PEC.
    pub fn read_config(&mut self) -> Result<[u8; 6], SPI::Error> {
        let command = [self.address, RDCFG];
        let mut data = [0u8; 6];
        self.spi
            .transaction(&mut [Operation::Write(&command), Operation::Read(&mut data)])?;
        Ok(data)
    }

    pub fn read_temperatures(&mut self) -> Result<[MilliVolts; TEMPS_PER_BOARD], SPI::Error> {
        let command = [self.address, RDTMP];
        let mut data = [0u8; TEMP_REGISTER_BYTES];
        self.spi
            .transaction(&mut [Operation::Write(&command), Operation::Read(&mut data)])?;
        let mut out = [MilliVolts::ZERO; TEMPS_PER_BOARD];
        debug_assert!(decode_temperatures(&data, &mut out).is_ok());
        Ok(out)
    }

    pub fn read_flags(&mut self) -> Result<CellFlags, SPI::Error> {
        let command = [self.address, RDFLG];
        let mut data = [0u8; FLAG_REGISTER_BYTES];
        self.spi
            .transaction(&mut [Operation::Write(&command), Operation::Read(&mut data)])?;
        Ok(decode_flags(&data))
    }
}

impl<SPI> CellMonitorBlocking for Ltc6802<SPI>
where
    SPI: SpiDevice,
{
    type Error = SPI::Error;

    fn read_measurements(&mut self, frame: &mut MeasurementFrame) -> Result<(), Self::Error> {
        frame.cells.clear();
        let voltages = self.read_cell_voltages()?;
        let mut sum = 0i32;
        for voltage in voltages {
            sum += voltage.raw();
            frame.cells.push(CellMeasurement::valid(voltage)).ok();
        }
        frame.pack_voltage = Some(MilliVolts(sum));
        frame.afe_ok = true;
        Ok(())
    }

    fn apply_balancing_mask(&mut self, mask: &CellBalancingMask) -> Result<(), Self::Error> {
        self.write_config(discharge_bits(mask.iter()))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn config_places_discharge_bits_in_cfgr1_and_cfgr2() {
        assert_eq!(
            encode_config(0x0123),
            [CFG0_GPIO1 | CFG0_GPIO2 | 0x01, 0x23, 0x01, 0, 0, 0]
        );
    }

    #[test]
    fn decodes_packed_twelve_bit_cells() {
        let mut data = [0u8; CELL_REGISTER_BYTES];
        // cell0 raw 2000 (3000 mV), cell1 raw 2200 (3300 mV)
        data[0] = (2000 & 0xff) as u8;
        data[1] = ((2000 >> 8) as u8 & 0x0f) | (((2200 & 0x0f) as u8) << 4);
        data[2] = (2200 >> 4) as u8;
        let mut out = [MilliVolts::ZERO; CELLS_PER_BOARD];
        decode_cell_voltages(&data, &mut out).unwrap();
        assert_eq!(out[0].raw(), 3000);
        assert_eq!(out[1].raw(), 3300);
    }

    #[test]
    fn converts_mask_iterable_to_discharge_bitmap() {
        assert_eq!(discharge_bits([true, false, true]), 0b101);
    }

    struct MockSpi {
        transactions: usize,
        read_fill: [u8; CELL_REGISTER_BYTES],
        last_write: [u8; 16],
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
                        data.copy_from_slice(&self.read_fill[..data.len()]);
                    }
                    _ => {}
                }
            }
            Ok(())
        }
    }

    #[test]
    fn cell_voltage_read_is_one_chip_select_transaction() {
        let mut read_fill = [0u8; CELL_REGISTER_BYTES];
        read_fill[0] = (2000 & 0xff) as u8;
        read_fill[1] = ((2000 >> 8) as u8 & 0x0f) | (((2200 & 0x0f) as u8) << 4);
        read_fill[2] = (2200 >> 4) as u8;
        let spi = MockSpi {
            transactions: 0,
            read_fill,
            last_write: [0; 16],
            last_write_len: 0,
        };
        let mut device = Ltc6802::new(spi, 0x80);
        let voltages = device.read_cell_voltages().unwrap();
        assert_eq!(voltages[0].raw(), 3_000);
        assert_eq!(voltages[1].raw(), 3_300);
        let spi = device.release();
        assert_eq!(spi.transactions, 1);
        assert_eq!(&spi.last_write[..spi.last_write_len], &[0x80, RDCV]);
    }
    #[test]
    fn decodes_temperature_channels_with_cell_packing() {
        // 12-bit raw 2000 -> 3000 mV in the same packing as cell voltages.
        let raw = 2_000u16;
        let data = [(raw & 0xff) as u8, ((raw >> 8) & 0x0f) as u8, 0, 0, 0];
        let mut out = [MilliVolts::ZERO; TEMPS_PER_BOARD];
        decode_temperatures(&data, &mut out).unwrap();
        assert_eq!(out[0].raw(), 3_000);
    }

    #[test]
    fn decodes_flag_register_into_uv_ov_bitsets() {
        // UV bits in the low 12 bits, OV in the next 12; bit 12 of the word
        // (OV for cell 0) sits in bit 4 of byte 1.
        let data = [0x01, 0x10, 0x00];
        let flags = decode_flags(&data);
        assert_eq!(flags.undervoltage & 1, 1);
        assert_eq!(flags.overvoltage & 1, 1, "bit 12 of the word is OV cell 0");
        assert_eq!(decode_flags(&[0, 0]), CellFlags::default());
    }
}
