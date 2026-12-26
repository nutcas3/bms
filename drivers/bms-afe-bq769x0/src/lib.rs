#![no_std]

use bms_hal::{
    CellBalancingMask, CellMeasurement, CellMonitorBlocking, MeasurementFrame, MilliVolts,
};
use embedded_hal::i2c::I2c;

mod codec;
mod crc;
mod protect;
mod registers;

pub use codec::*;
pub use crc::*;
pub use protect::*;
pub use registers::*;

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
    /// CRC-verified single-register read, datasheet transaction format as
    /// transcribed from the reference implementation: every data byte is
    /// followed by its own CRC byte; the first byte's CRC covers
    /// `[address << 1 | 1, data]` and subsequent bytes cover `[data]`.
    /// Returns `Ok(None)` when the bus answered but the CRC did not match —
    /// callers must treat that as a communication fault, never as data.
    pub fn read_register_crc(&mut self, register: u8) -> Result<Option<u8>, I2C::Error> {
        let mut data = [0u8; 2];
        self.i2c.write_read(self.address, &[register], &mut data)?;
        let expected = crc8(&[(self.address << 1) | 1, data[0]]);
        if expected == data[1] {
            Ok(Some(data[0]))
        } else {
            Ok(None)
        }
    }

    /// CRC-verified block read of `len` bytes starting at `register`.
    /// First byte CRC seeds include the address; subsequent bytes seed on
    /// the data byte alone. Any mismatch fails the whole block.
    pub fn read_block_crc<const N: usize>(
        &mut self,
        register: u8,
    ) -> Result<Option<[u8; N]>, I2C::Error> {
        let mut raw = [0u8; 60];
        let need = N * 2;
        if need > raw.len() {
            return Ok(None);
        }
        self.i2c
            .write_read(self.address, &[register], &mut raw[..need])?;
        let mut out = [0u8; N];
        for index in 0..N {
            let data = raw[index * 2];
            let expected = if index == 0 {
                crc8(&[(self.address << 1) | 1, data])
            } else {
                crc8(&[data])
            };
            if expected != raw[index * 2 + 1] {
                return Ok(None);
            }
            out[index] = data;
        }
        Ok(Some(out))
    }

    /// CRC-appended single-register write: the CRC covers
    /// `[address << 1, register, data]` and follows the data byte.
    /// Validated chicken-and-egg note: the first write to a bus that has
    /// not yet been put in CRC mode must be sent WITHOUT the CRC byte, or
    /// use this function only after mode selection — see `init_variant`.
    /// VALIDATE: whether the BQ769x0 CRC mode is a persistent device
    /// setting or purely a host-side transaction choice could not be
    /// confirmed without the TI datasheet; the reference implementation
    /// treats it as compile-time host behavior, which this driver copies.
    pub fn write_register_crc(&mut self, register: u8, value: u8) -> Result<(), I2C::Error> {
        let crc = crc8(&[self.address << 1, register, value]);
        self.i2c.write(self.address, &[register, value, crc])
    }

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

    pub fn read_protection_status(&mut self) -> Result<ProtectionStatus, I2C::Error> {
        Ok(decode_status(self.read_status()?))
    }

    /// Clears latched protection status bits by writing the mask back to
    /// SYS_STAT, the documented clear mechanism of the family.
    pub fn clear_status(&mut self, bits: u8) -> Result<(), I2C::Error> {
        self.i2c.write(self.address, &[SYS_STAT, bits])
    }

    pub fn read_pack_voltage(&mut self) -> Result<MilliVolts, I2C::Error> {
        let mut data = [0u8; 2];
        self.i2c.write_read(self.address, &[BAT_HI], &mut data)?;
        Ok(decode_pack_voltage(data[0], data[1]))
    }

    pub fn read_temperature(&mut self, ts_register_hi: u8) -> Result<MilliVolts, I2C::Error> {
        let mut data = [0u8; 2];
        self.i2c
            .write_read(self.address, &[ts_register_hi], &mut data)?;
        Ok(decode_temperature(data[0], data[1]))
    }

    /// Reads the instantaneous coulomb-counter count and clears the CC_READY
    /// flag, the documented consume sequence.
    pub fn read_coulomb_count(&mut self) -> Result<i16, I2C::Error> {
        let mut data = [0u8; 2];
        self.i2c.write_read(self.address, &[CC_HI], &mut data)?;
        self.clear_status(STAT_CC_READY)?;
        Ok(decode_cc_count(data[0], data[1]))
    }

    fn read_sys_ctrl2(&mut self) -> Result<u8, I2C::Error> {
        let mut data = [0u8; 1];
        self.i2c.write_read(self.address, &[SYS_CTRL2], &mut data)?;
        Ok(data[0])
    }

    fn write_sys_ctrl2(&mut self, value: u8) -> Result<(), I2C::Error> {
        self.i2c.write(self.address, &[SYS_CTRL2, value])
    }

    /// Enables or disables the charge and discharge FET drive bits while
    /// preserving unrelated control bits. Clearing both FETs is the normal
    /// protective reaction; the BMS core decides when.
    pub fn set_fets(&mut self, charge: bool, discharge: bool) -> Result<(), I2C::Error> {
        let mut ctrl2 = self.read_sys_ctrl2()?;
        ctrl2 &= !(CTRL2_CHG_ON | CTRL2_DSG_ON);
        if charge {
            ctrl2 |= CTRL2_CHG_ON;
        }
        if discharge {
            ctrl2 |= CTRL2_DSG_ON;
        }
        self.write_sys_ctrl2(ctrl2)
    }

    /// Enables continuous coulomb counting.
    pub fn enable_coulomb_counter(&mut self) -> Result<(), I2C::Error> {
        let ctrl2 = self.read_sys_ctrl2()? | CTRL2_CC_EN;
        self.write_sys_ctrl2(ctrl2)
    }

    /// Reads the ADC calibration registers and returns
    /// `(gain_uv_per_lsb, offset_mv)`. Calibration is factory-programmed per
    /// device; reading it every measurement cycle is cheap insurance against
    /// using the wrong device and matches the reference implementations.
    pub fn read_adc_calibration(&mut self) -> Result<(u32, i16), I2C::Error> {
        let mut byte = [0u8; 1];
        self.i2c.write_read(self.address, &[ADCGAIN1], &mut byte)?;
        let gain1 = byte[0];
        self.i2c.write_read(self.address, &[ADCGAIN2], &mut byte)?;
        let gain2 = byte[0];
        self.i2c.write_read(self.address, &[ADCOFFSET], &mut byte)?;
        let offset = byte[0] as i8 as i16;
        Ok((decode_adc_gain_uv_per_lsb(gain1, gain2), offset))
    }

    /// Programs the hardware OV/UV comparators. These are advisory
    /// redundancy only — the BMS core performs authoritative software
    /// protection — but a correctly programmed hardware comparator catches
    /// faults even if the host processor stalls.
    pub fn write_trip_thresholds(&mut self, uv_mv: u16, ov_mv: u16) -> Result<(), I2C::Error> {
        let (gain, offset) = self.read_adc_calibration()?;
        self.i2c.write(
            self.address,
            &[OV_TRIP, encode_ov_trip(ov_mv, gain, offset)],
        )?;
        self.i2c.write(
            self.address,
            &[UV_TRIP, encode_uv_trip(uv_mv, gain, offset)],
        )
    }

    /// Writes the hardware overcurrent/short-circuit protection
    /// configuration into PROTECT1-3 and verifies the readback. Returns
    /// `Err` side is the bus error; `Ok(false)` means the echo mismatched
    /// and the configuration must not be trusted — the hardware backstop
    /// is then in an unknown state, which the caller should surface as a
    /// communication fault.
    pub fn write_protection_config_verified(
        &mut self,
        config: &ProtectionConfig,
    ) -> Result<bool, I2C::Error> {
        let p1 = encode_protect1(config);
        let p2 = encode_protect2(config);
        let p3 = encode_protect3(config);
        for (register, value) in [(PROTECT1, p1), (PROTECT2, p2), (PROTECT3, p3)] {
            self.i2c.write(self.address, &[register, value])?;
        }
        for (register, expected) in [(PROTECT1, p1), (PROTECT2, p2), (PROTECT3, p3)] {
            let mut echo = [0u8; 1];
            self.i2c.write_read(self.address, &[register], &mut echo)?;
            if echo[0] != expected {
                return Ok(false);
            }
        }
        Ok(true)
    }

    /// Reads the coulomb counter converted to microamp-hours for one
    /// conversion period. The CC register clears after every read, so the
    /// caller must integrate the returned values without gaps; missed
    /// reads lose charge silently. The core's coulomb counting is the
    /// primary SoC estimator — this hardware accumulator is a cross-check.
    pub fn read_cc_microamp_hours(&mut self, rsense_milli_ohm: u32) -> Result<i32, I2C::Error> {
        let counts = self.read_coulomb_count()?;
        Ok(cc_to_microamp_hours(counts, rsense_milli_ohm))
    }

    /// Variant-aware initialization sequence. Enables the continuous
    /// coulomb counter, clears latched status bits, and applies the trip
    /// thresholds as the hardware backstop. Cell-count-dependent register
    /// semantics are handled inside the encoders; the variant itself only
    /// gates the maximum cell count at construction.
    ///
    /// Ordering constraint validated against the reference implementation:
    /// SYS_CTRL writes precede trip-threshold writes because the comparators
    /// evaluate continuously once the ADC is enabled — programming
    /// thresholds first could trip on power-on-reset residue values.
    pub fn init_variant(&mut self, uv_mv: u16, ov_mv: u16) -> Result<(), I2C::Error> {
        self.enable_coulomb_counter()?;
        // Clear any latched fault status from power-on: SYS_STAT is
        // write-1-to-clear, so echoing the current value clears everything.
        let latched = self.read_status()?;
        if latched != 0 {
            self.clear_status(latched)?;
        }
        self.write_trip_thresholds(uv_mv, ov_mv)
    }

    /// Reads one cell channel using the device calibration.
    pub fn read_cell_calibrated(
        &mut self,
        zero_based_cell: usize,
        gain_uv_per_lsb: u32,
        offset_mv: i16,
    ) -> Result<MilliVolts, I2C::Error> {
        let register = VC1_HI + (zero_based_cell as u8) * 2;
        let mut data = [0u8; 2];
        self.i2c.write_read(self.address, &[register], &mut data)?;
        Ok(decode_cell_adc_calibrated(
            data[0],
            data[1],
            gain_uv_per_lsb,
            offset_mv,
        ))
    }
}

impl<I2C> CellMonitorBlocking for Bq769x0<I2C>
where
    I2C: I2c,
{
    type Error = I2C::Error;

    fn read_measurements(&mut self, frame: &mut MeasurementFrame) -> Result<(), Self::Error> {
        frame.cells.clear();
        let (gain, offset) = self.read_adc_calibration()?;
        let mut sum = 0i32;
        for index in 0..self.cell_count.min(MAX_DEVICE_CELLS) {
            let voltage = self.read_cell_calibrated(index, gain, offset)?;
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
mod tests;
