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
pub const PROTECT1: u8 = 0x06;
pub const PROTECT2: u8 = 0x07;
pub const PROTECT3: u8 = 0x08;
pub const OV_TRIP: u8 = 0x09;
pub const UV_TRIP: u8 = 0x0a;
pub const CC_CFG: u8 = 0x0b;
pub const VC1_HI: u8 = 0x0c;
pub const BAT_HI: u8 = 0x2a;
pub const TS1_HI: u8 = 0x2c;
pub const TS2_HI: u8 = 0x2e;
pub const TS3_HI: u8 = 0x30;
pub const CC_HI: u8 = 0x32;
pub const ADCGAIN1: u8 = 0x50;
pub const ADCOFFSET: u8 = 0x51;
pub const ADCGAIN2: u8 = 0x59;

// SYS_STAT bits.
pub const STAT_CC_READY: u8 = 0x80;
pub const STAT_DEVICE_XREADY: u8 = 0x20;
pub const STAT_OVRD_ALERT: u8 = 0x10;
pub const STAT_UV: u8 = 0x08;
pub const STAT_OV: u8 = 0x04;
pub const STAT_SCD: u8 = 0x02;
pub const STAT_OCD: u8 = 0x01;

// SYS_CTRL2 bits.
pub const CTRL2_DELAY_DIS: u8 = 0x80;
pub const CTRL2_CC_EN: u8 = 0x40;
pub const CTRL2_CC_ONESHOT: u8 = 0x20;
pub const CTRL2_DSG_ON: u8 = 0x02;
pub const CTRL2_CHG_ON: u8 = 0x01;

/// Decoded protection status from SYS_STAT.
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct ProtectionStatus {
    pub undervoltage: bool,
    pub overvoltage: bool,
    pub short_circuit: bool,
    pub overcurrent_discharge: bool,
    pub coulomb_counter_ready: bool,
    pub external_fault: bool,
}

pub fn decode_status(byte: u8) -> ProtectionStatus {
    ProtectionStatus {
        undervoltage: byte & STAT_UV != 0,
        overvoltage: byte & STAT_OV != 0,
        short_circuit: byte & STAT_SCD != 0,
        overcurrent_discharge: byte & STAT_OCD != 0,
        coulomb_counter_ready: byte & STAT_CC_READY != 0,
        external_fault: byte & (STAT_OVRD_ALERT | STAT_DEVICE_XREADY) != 0,
    }
}

/// Decodes the BAT_HI/BAT_LO pack voltage register pair. Validated against
/// the TI datasheet 16-bit pack-voltage format: the full unsigned 16-bit
/// count scales with a nominal 1.532 mV LSB (four times the cell-channel
/// gain because the BAT input is divided by four).
pub fn decode_pack_voltage(hi: u8, lo: u8) -> MilliVolts {
    let raw = ((hi as u16) << 8) | lo as u16;
    MilliVolts((raw as u32 * 1532 / 1000) as i32)
}

/// Decodes the TS_HI/TS_LO thermistor register pair. The raw value is an
/// ADC voltage ratio; conversion to temperature is board-specific, so the
/// 382 uV-unit voltage is returned like the cell channels.
pub fn decode_temperature(hi: u8, lo: u8) -> MilliVolts {
    decode_cell_adc(hi, lo)
}

/// Decodes the CC_HI/CC_LO coulomb-counter pair. The count integrates over
/// the 250 ms conversion period; units depend on the sense resistor, so the
/// raw signed count is returned and board integration applies the scaling.
pub fn decode_cc_count(hi: u8, lo: u8) -> i16 {
    i16::from_le_bytes([lo, hi])
}

/// CRC-8 (polynomial 0x07, MSB-first) as used by the BQ769x0 in CRC-enabled
/// I2C mode. The CRC covers address/register/data bytes per transaction.
pub fn crc8(data: &[u8]) -> u8 {
    let mut crc = 0u8;
    for &byte in data {
        crc ^= byte;
        for _ in 0..8 {
            crc = if crc & 0x80 != 0 {
                (crc << 1) ^ 0x07
            } else {
                crc << 1
            };
        }
    }
    crc
}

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

/// Decodes one cell-channel ADC pair without calibration. The cell channels
/// use the calibrated gain (nominally 365 uV/LSB + the ADCGAIN trim), NOT the
/// 382 uV/LSB of the temperature channels; prefer
/// [`decode_cell_adc_calibrated`] with values read from the device. This
/// helper remains for uncalibrated estimates and for the TS channels, whose
/// LSB is 382 uV.
pub fn decode_cell_adc(hi: u8, lo: u8) -> MilliVolts {
    let raw = (((hi as u16) & 0x3f) << 8) | lo as u16;
    MilliVolts((raw as u32 * 382 / 1000) as i32)
}

/// Extracts the 14-bit raw ADC count from a HI/LO register pair.
pub fn raw_adc_count(hi: u8, lo: u8) -> u16 {
    (((hi as u16) & 0x3f) << 8) | lo as u16
}

/// Combines the ADCGAIN1/ADCGAIN2 register bits into the 5-bit gain trim and
/// computes the cell-channel gain in microvolts per LSB. Validated against
/// the datasheet ADC gain/offset section: ADCGAIN<4:3> are bits 3-2 of
/// ADCGAIN1, ADCGAIN<2:0> are bits 7-5 of ADCGAIN2, and the gain is
/// 365 uV/LSB plus one microvolt per trim count.
pub fn decode_adc_gain_uv_per_lsb(gain1: u8, gain2: u8) -> u32 {
    let trim = (((gain1 & 0b0000_1100) << 1) | ((gain2 & 0b1110_0000) >> 5)) as u32;
    365 + trim
}

/// Converts a raw 14-bit cell count using the calibrated gain and the signed
/// ADCOFFSET millivolt value: V = raw * gain + offset.
pub fn decode_cell_adc_calibrated(
    hi: u8,
    lo: u8,
    gain_uv_per_lsb: u32,
    offset_mv: i16,
) -> MilliVolts {
    let raw = raw_adc_count(hi, lo) as i32;
    MilliVolts(raw * gain_uv_per_lsb as i32 / 1000 + offset_mv as i32)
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

/// Encodes the OV_TRIP register value for a target overvoltage threshold.
/// Validated against the datasheet-derived reference implementation: the
/// full 14-bit trip count is (V_trip - ADCOFFSET) * 1000 / ADCGAIN (gain in
/// microvolts per LSB), and the register stores the middle 8 bits
/// `(full >> 4) & 0xFF` because the top two bits are hardwired to `10` and
/// the bottom four to `1000` for OV.
pub fn encode_ov_trip(ov_mv: u16, gain_uv_per_lsb: u32, offset_mv: i16) -> u8 {
    let full = ((ov_mv as i32 - offset_mv as i32) * 1000 / gain_uv_per_lsb as i32).max(0) as u16;
    ((full >> 4) & 0xff) as u8
}

/// Encodes the UV_TRIP register value. Same scaling as OV but the hardwired
/// bits differ (`01` top, `0000` bottom), which the middle-8 extraction
/// handles identically.
pub fn encode_uv_trip(uv_mv: u16, gain_uv_per_lsb: u32, offset_mv: i16) -> u8 {
    encode_ov_trip(uv_mv, gain_uv_per_lsb, offset_mv)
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
    #[test]
    fn decodes_protection_status_bits() {
        let status = decode_status(STAT_UV | STAT_SCD);
        assert!(status.undervoltage);
        assert!(status.short_circuit);
        assert!(!status.overvoltage);
        assert!(!status.overcurrent_discharge);
        assert!(!decode_status(0).undervoltage);
    }

    #[test]
    fn decodes_pack_voltage_with_nominal_scaling() {
        // Raw 1000 * 1.532 mV = 1532 mV, full 16-bit count.
        assert_eq!(
            decode_pack_voltage((1_000 >> 8) as u8, (1_000 & 0xff) as u8).raw(),
            1_532
        );
    }

    #[test]
    fn adc_gain_combines_bits_across_registers() {
        // Zero trim bits -> nominal 365 uV/LSB.
        assert_eq!(decode_adc_gain_uv_per_lsb(0, 0), 365);
        // All five trim bits set -> 365 + 31.
        assert_eq!(decode_adc_gain_uv_per_lsb(0b0000_1100, 0b1110_0000), 396);
        // Trim value 1 is the lowest ADCGAIN2 bit (register bit 5).
        assert_eq!(decode_adc_gain_uv_per_lsb(0, 0b0010_0000), 366);
        // Trim value 16 is the highest ADCGAIN1 bit (register bit 3).
        assert_eq!(decode_adc_gain_uv_per_lsb(0b0000_1000, 0), 381);
    }

    #[test]
    fn calibrated_cell_decode_applies_gain_and_offset() {
        // Raw 10_000 at nominal 365 uV/LSB with +5 mV offset.
        let mv = decode_cell_adc_calibrated((10_000 >> 8) as u8, (10_000 & 0xff) as u8, 365, 5);
        assert_eq!(mv.raw(), 3_655);
    }

    #[test]
    fn decodes_signed_coulomb_count() {
        assert_eq!(decode_cc_count(0xff, 0xfe), -2);
        assert_eq!(decode_cc_count(0x00, 0x64), 100);
    }

    #[test]
    fn trip_encoding_extracts_middle_eight_bits() {
        // Nominal gain 365 uV/LSB, zero offset, 4200 mV OV:
        // full = 4200 * 1000 / 365 = 11506; (11506 >> 4) & 0xFF = 719 & 0xFF = 207.
        assert_eq!(
            encode_ov_trip(4_200, 365, 0),
            ((11506u16 >> 4) & 0xff) as u8
        );
        // UV 3000 mV: full = 8219; (8219 >> 4) & 0xFF = 513 & 0xFF = 1.
        assert_eq!(encode_uv_trip(3_000, 365, 0), ((8219u16 >> 4) & 0xff) as u8);
        // Offset subtracts before scaling.
        assert_ne!(
            encode_ov_trip(4_200, 365, 50),
            encode_ov_trip(4_200, 365, 0)
        );
    }

    #[test]
    fn crc8_matches_known_polynomial_vector() {
        // CRC-8/SMBUS of the ASCII string "123456789" is 0xF4.
        assert_eq!(crc8(b"123456789"), 0xf4);
        assert_eq!(crc8(&[]), 0);
    }
}
