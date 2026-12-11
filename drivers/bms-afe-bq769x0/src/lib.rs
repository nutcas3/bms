#![no_std]

use bms_hal::{
    CellBalancingMask, CellMeasurement, CellMonitorBlocking, MeasurementFrame, MilliVolts,
};
use embedded_hal::i2c::I2c;

pub const SYS_STAT: u8 = 0x00;
pub const CELLBAL1: u8 = 0x01;
pub const CELLBAL2: u8 = 0x02;
pub const CELLBAL3: u8 = 0x03;
pub const SYS_CTRL1: u8 = 0x04;
pub const SYS_CTRL2: u8 = 0x05;
pub const CC_CFG: u8 = 0x0b;
pub const VC1_HI: u8 = 0x0c;
pub const BAT_HI: u8 = 0x2a;
pub const TS1_HI: u8 = 0x2c;

pub const MAX_DEVICE_CELLS: usize = 15;

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum DeviceVariant {
    Bq76920,
    Bq76930,
    Bq76940,
}

impl DeviceVariant {
    pub const fn max_cells(self) -> usize {
        match self {
            Self::Bq76920 => 5,
            Self::Bq76930 => 10,
            Self::Bq76940 => 15,
        }
    }
}

pub fn decode_cell_adc(hi: u8, lo: u8) -> MilliVolts {
    let raw = (((hi as u16) & 0x3f) << 8) | lo as u16;
    // The nominal BQ769x0 ADC LSB is 382 microvolts.
    MilliVolts((raw as u32 * 382 / 1000) as i32)
}

pub fn encode_balancing_registers(mask: u16) -> [u8; 3] {
    [
        (mask & 0x1f) as u8,
        ((mask >> 5) & 0x1f) as u8,
        ((mask >> 10) & 0x1f) as u8,
    ]
}

pub fn balancing_mask_bits(mask: &CellBalancingMask) -> u16 {
    let mut bits = 0u16;
    for (index, enabled) in mask.iter().take(MAX_DEVICE_CELLS).enumerate() {
        if enabled {
            bits |= 1 << index;
        }
    }
    bits
}

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum ConfigError {
    InvalidCellCount,
}

pub struct Bq769x0<I2C> {
    i2c: I2C,
    pub address: u8,
    pub variant: DeviceVariant,
    pub cell_count: usize,
}

impl<I2C> Bq769x0<I2C> {
    pub fn new(
        i2c: I2C,
        address: u8,
        variant: DeviceVariant,
        cell_count: usize,
    ) -> Result<Self, ConfigError> {
        if cell_count == 0 || cell_count > variant.max_cells() {
            return Err(ConfigError::InvalidCellCount);
        }
        Ok(Self {
            i2c,
            address,
            variant,
            cell_count,
        })
    }
}

impl<I2C> Bq769x0<I2C>
where
    I2C: I2c,
{
    pub fn read_cell(&mut self, zero_based_cell: usize) -> Result<MilliVolts, I2C::Error> {
        let register = VC1_HI + (zero_based_cell as u8) * 2;
        let mut data = [0u8; 2];
        self.i2c.write_read(self.address, &[register], &mut data)?;
        Ok(decode_cell_adc(data[0], data[1]))
    }

    pub fn write_balancing_bits(&mut self, bits: u16) -> Result<(), I2C::Error> {
        let regs = encode_balancing_registers(bits);
        for (offset, value) in regs.iter().enumerate() {
            self.i2c
                .write(self.address, &[CELLBAL1 + offset as u8, *value])?;
        }
        Ok(())
    }

    pub fn read_status(&mut self) -> Result<u8, I2C::Error> {
        let mut data = [0u8; 1];
        self.i2c.write_read(self.address, &[SYS_STAT], &mut data)?;
        Ok(data[0])
    }
}

impl<I2C> CellMonitorBlocking for Bq769x0<I2C>
where
    I2C: I2c,
{
    type Error = I2C::Error;

    fn read_measurements(&mut self, frame: &mut MeasurementFrame) -> Result<(), Self::Error> {
        frame.cells.clear();
        let mut sum = 0i32;
        for index in 0..self.cell_count.min(MAX_DEVICE_CELLS) {
            let voltage = self.read_cell(index)?;
            sum += voltage.raw();
            frame.cells.push(CellMeasurement::valid(voltage)).ok();
        }
        frame.pack_voltage = Some(MilliVolts(sum));
        frame.afe_ok = true;
        Ok(())
    }

    fn apply_balancing_mask(&mut self, mask: &CellBalancingMask) -> Result<(), Self::Error> {
        self.write_balancing_bits(balancing_mask_bits(mask))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use bms_hal::MAX_CELLS;

    #[test]
    fn decodes_nominal_382uv_adc_units() {
        // Raw 10_000 * 0.382 mV = 3820 mV.
        assert_eq!(
            decode_cell_adc((10_000 >> 8) as u8, (10_000 & 0xff) as u8).raw(),
            3_820
        );
    }

    #[test]
    fn balancing_registers_split_cells_into_groups_of_five() {
        assert_eq!(
            encode_balancing_registers(0b1_00001_00001),
            [0b00001, 0b00001, 0b00001]
        );
    }

    #[test]
    fn cell_balancing_mask_converts_to_bitmap() {
        let mut mask = CellBalancingMask::new(MAX_CELLS.min(15));
        assert!(mask.set(0, true));
        assert!(mask.set(5, true));
        assert_eq!(balancing_mask_bits(&mask), 0b100001);
    }

    #[test]
    fn variants_have_expected_cell_counts() {
        assert_eq!(DeviceVariant::Bq76920.max_cells(), 5);
        assert_eq!(DeviceVariant::Bq76930.max_cells(), 10);
        assert_eq!(DeviceVariant::Bq76940.max_cells(), 15);
    }
}
