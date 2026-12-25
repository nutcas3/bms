#![no_std]

//! ADBMS2950B battery pack monitor driver.
//!
//! The ADBMS2950B measures pack current through a shunt with two redundant
//! 24-bit ADCs (I1ADC/I2ADC) and pack voltage through two redundant 16-bit
//! ADCs (VB1ADC/VB2ADC). It shares the isoSPI network layer with the
//! ADBMS6830B — same command frame, PEC15 command integrity, PEC10 plus
//! command counter data integrity, and wakeup behavior — so this driver
//! reuses the codec from `bms-afe-adbms68xx` and only models the
//! pack-monitor-specific commands and register decodes, validated against
//! the ADBMS2950B datasheet (docs/adbms2950b.pdf).

use bms_afe_adbms68xx::{command_frame, pec10, verify_pec10_block};
use embedded_hal::spi::{Operation, SpiDevice};

// Command codes validated against datasheet Table 33. Commands marked
// "ADBMS6830B compatible" intentionally share code values so mixed
// daisy chains can use single broadcast commands.
pub const SRST: [u8; 2] = [0x00, 0x27];
pub const RSTCC: [u8; 2] = [0x00, 0x2E];
pub const SNAP: [u8; 2] = [0x00, 0x2D];
pub const UNSNAP: [u8; 2] = [0x00, 0x2F];
pub const RDI: [u8; 2] = [0x00, 0x04];
pub const RDVB: [u8; 2] = [0x00, 0x06];
pub const RDIVB1: [u8; 2] = [0x00, 0x08];
pub const RDIACC: [u8; 2] = [0x00, 0x14];
pub const RDVBACC: [u8; 2] = [0x00, 0x16];
pub const RDIVB1ACC: [u8; 2] = [0x00, 0x18];
pub const RDOC: [u8; 2] = [0x00, 0x0B];
pub const RDSID: [u8; 2] = [0x00, 0x2C];
pub const RDFLAG: [u8; 2] = [0x00, 0x32];
pub const RDSTAT: [u8; 2] = [0x00, 0x34];
pub const RDCFGA: [u8; 2] = [0x00, 0x02];
pub const RDCFGB: [u8; 2] = [0x00, 0x26];
pub const WRCFGA: [u8; 2] = [0x00, 0x01];
pub const WRCFGB: [u8; 2] = [0x00, 0x24];
pub const CLRFLAG: [u8; 2] = [0x07, 0x17];
pub const PLADC: [u8; 2] = [0x07, 0x18];

/// Builds an ADI1 conversion command validated against datasheet Tables 33
/// and 41. The command is bit-compatible with the ADBMS6830B ADCV command
/// so one broadcast starts cell and pack measurements in a mixed chain.
/// `redundant` synchronously enables the I2ADC/VB2ADC channel; `continuous`
/// selects free-running 1 kHz conversions over a single shot.
pub const fn adi1(redundant: bool, continuous: bool) -> [u8; 2] {
    // OPT encoding per Table 41: single-shot measurement = 0b0000,
    // continuous measurement = 0b1000. Bit positions in the 11-bit code:
    // 0 1 RD OPT3 1 1 OPT2 0 x OPT1 OPT0, which assembles to the bytes
    // below (identical bit pattern to the ADBMS6830 ADCV encoding).
    let opt3 = continuous as u8;
    [
        0x02 + redundant as u8,
        0x60 + (opt3 << 7), // OPT2..OPT0 are zero for the plain measurement modes
    ]
}

/// Single-shot conversion command, no redundancy.
pub const ADI1_SINGLE: [u8; 2] = adi1(false, false);
/// Continuous conversion command with redundant channel enabled — the
/// datasheet-recommended typical operating mode.
pub const ADI1_CONTINUOUS_REDUNDANT: [u8; 2] = adi1(true, true);

/// Single-shot conversion time budget: the IxADC/VBxADC update rate is
/// 1 kHz, so one conversion completes in ~1.1 ms; the same REFUP penalty
/// as the cell monitor applies when starting from standby.
pub const CONVERSION_TIME_US: u32 = 5_500;

/// Decodes a signed 24-bit little-endian value.
pub const fn decode_i24(le: [u8; 3]) -> i32 {
    let raw = le[0] as i32 | ((le[1] as i32) << 8) | ((le[2] as i32) << 16);
    // Sign-extend from bit 23.
    if raw & 0x80_0000 != 0 {
        raw - 0x100_0000
    } else {
        raw
    }
}

/// Shunt voltage in microvolts from the I1 register: VSHUNT = I1 x 1 uV
/// per datasheet Table 43.
pub const fn i1_to_uv(le: [u8; 3]) -> i32 {
    decode_i24(le)
}

/// Shunt voltage in microvolts from the I2 register: inverted gain,
/// VSHUNT = -(I2 x 1 uV) per datasheet Table 43.
pub const fn i2_to_uv(le: [u8; 3]) -> i32 {
    -decode_i24(le)
}

/// Battery voltage in microvolts from the VB1 register: VB1 x 100 uV.
pub const fn vb1_to_uv(le: [u8; 2]) -> i32 {
    i16::from_le_bytes(le) as i32 * 100
}

/// Battery voltage in microvolts from the VB2 register: inverted gain,
/// -(VB2 x 85 uV) per datasheet Table 43.
pub const fn vb2_to_uv(le: [u8; 2]) -> i32 {
    -(i16::from_le_bytes(le) as i32) * 85
}

/// Decoded current-channel pair. `i1_uv` and `i2_uv` should agree within
/// the datasheet gain-mismatch spec; a large discrepancy is a sensor or
/// wiring fault indicator.
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct CurrentReading {
    pub i1_uv: i32,
    pub i2_uv: i32,
}

/// Decodes the 6-byte RDI data block: bytes 0-2 are I1 little-endian,
/// bytes 3-5 are I2 little-endian per datasheet Table 45.
pub fn decode_rdi(data: &[u8; 6]) -> CurrentReading {
    CurrentReading {
        i1_uv: i1_to_uv([data[0], data[1], data[2]]),
        i2_uv: i2_to_uv([data[3], data[4], data[5]]),
    }
}

/// Decoded battery-voltage pair in microvolts at the VBAT pins. Note the
/// VBAT input range is only ±2.6 V — the pack voltage reaches the pins
/// through the board's resistor divider, so system-level conversion must
/// apply the divider ratio.
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct VoltageReading {
    pub vb1_uv: i32,
    pub vb2_uv: i32,
}

/// Decodes the RDVB data block. Validated against datasheet Table 45 with
/// layout-preserved extraction: BYTE5 = VB2 hi, BYTE4 = VB2 lo, BYTE3 =
/// VB1 hi, BYTE2 = VB1 lo, BYTE0 = 0xFF padding (BYTE1 empty/padding), so
/// the wire order is byte0-1 padding, bytes 2-3 VB1 little-endian, bytes
/// 4-5 VB2 little-endian.
pub fn decode_rdvb(data: &[u8; 6]) -> VoltageReading {
    VoltageReading {
        vb1_uv: vb1_to_uv([data[2], data[3]]),
        vb2_uv: vb2_to_uv([data[4], data[5]]),
    }
}

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum Adbms2950Error<E> {
    Spi(E),
    PecMismatch,
}

pub struct Adbms2950<SPI> {
    spi: SPI,
}

impl<SPI> Adbms2950<SPI> {
    pub fn new(spi: SPI) -> Self {
        Self { spi }
    }

    pub fn release(self) -> SPI {
        self.spi
    }
}

impl<SPI> Adbms2950<SPI>
where
    SPI: SpiDevice,
{
    pub fn send_command(&mut self, command: [u8; 2]) -> Result<(), Adbms2950Error<SPI::Error>> {
        self.spi
            .write(&command_frame(command))
            .map_err(Adbms2950Error::Spi)
    }

    /// Starts continuous redundant current+voltage conversion, the
    /// datasheet-recommended operating mode.
    pub fn start_continuous(&mut self) -> Result<(), Adbms2950Error<SPI::Error>> {
        self.send_command(ADI1_CONTINUOUS_REDUNDANT)
    }

    /// Reads a 6-byte register group plus its trailing counter/PEC bytes
    /// and verifies the PEC10 integrity per the datasheet network layer.
    fn read_verified(&mut self, command: [u8; 2]) -> Result<[u8; 6], Adbms2950Error<SPI::Error>> {
        let cmd = command_frame(command);
        let mut data = [0u8; 8];
        self.spi
            .transaction(&mut [Operation::Write(&cmd), Operation::Read(&mut data)])
            .map_err(Adbms2950Error::Spi)?;
        let mut block = [0u8; 8];
        block.copy_from_slice(&data);
        if !verify_pec10_block(&block).0 {
            return Err(Adbms2950Error::PecMismatch);
        }
        let mut out = [0u8; 6];
        out.copy_from_slice(&data[..6]);
        Ok(out)
    }

    /// Reads the instantaneous redundant shunt voltages.
    pub fn read_current(&mut self) -> Result<CurrentReading, Adbms2950Error<SPI::Error>> {
        Ok(decode_rdi(&self.read_verified(RDI)?))
    }

    /// Reads the redundant battery voltages at the VBAT pins.
    pub fn read_voltage(&mut self) -> Result<VoltageReading, Adbms2950Error<SPI::Error>> {
        Ok(decode_rdvb(&self.read_verified(RDVB)?))
    }

    /// Reads the averaged accumulator pair and divides by the accumulation
    /// count, giving lower-noise shunt voltage. `accn` is the configured
    /// accumulation count (power of two per the datasheet ACCI setting).
    pub fn read_current_averaged(
        &mut self,
        accn: u8,
    ) -> Result<CurrentReading, Adbms2950Error<SPI::Error>> {
        let data = self.read_verified(RDIACC)?;
        let accn = (accn as i32).max(1);
        Ok(CurrentReading {
            i1_uv: i1_to_uv([data[0], data[1], data[2]]) / accn,
            i2_uv: i2_to_uv([data[3], data[4], data[5]]) / accn,
        })
    }

    /// Writes a 6-byte configuration register group. Write data PEC uses
    /// zero command-counter bits per the datasheet write format.
    pub fn write_config(
        &mut self,
        command: [u8; 2],
        payload: &[u8; 6],
    ) -> Result<(), Adbms2950Error<SPI::Error>> {
        let pec = pec10(payload, 0);
        let cmd = command_frame(command);
        let mut frame = [0u8; 12];
        frame[..4].copy_from_slice(&cmd);
        frame[4..10].copy_from_slice(payload);
        frame[10] = (pec >> 8) as u8;
        frame[11] = pec as u8;
        self.spi.write(&frame).map_err(Adbms2950Error::Spi)
    }
}

/// Converts a shunt voltage to milliamps given the shunt resistance in
/// microohms. Kept as a free function because the shunt value is a board
/// property, not a device property.
pub const fn shunt_uv_to_ma(shunt_uv: i32, shunt_uohms: u32) -> i32 {
    if shunt_uohms == 0 {
        return 0;
    }
    // I = V / R: uV / uOhm = mA exactly.
    shunt_uv / shunt_uohms as i32
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn command_codes_match_datasheet_table_33() {
        assert_eq!(SRST, [0x00, 0x27]);
        assert_eq!(RSTCC, [0x00, 0x2E]);
        assert_eq!(SNAP, [0x00, 0x2D]);
        assert_eq!(UNSNAP, [0x00, 0x2F]);
        assert_eq!(RDI, [0x00, 0x04]);
        assert_eq!(RDVB, [0x00, 0x06]);
        assert_eq!(RDIACC, [0x00, 0x14]);
        assert_eq!(RDVBACC, [0x00, 0x16]);
        assert_eq!(RDSID, [0x00, 0x2C]);
        assert_eq!(WRCFGA, [0x00, 0x01]);
        assert_eq!(WRCFGB, [0x00, 0x24]);
    }

    #[test]
    fn adi1_encoding_matches_command_compatible_layout() {
        // Single-shot plain measurement: same bit pattern as ADBMS6830 ADCV.
        assert_eq!(adi1(false, false), [0x02, 0x60]);
        // Continuous measurement: OPT3 set, matching the 6830 CONT bit position.
        assert_eq!(adi1(true, true), [0x03, 0xE0]);
    }

    #[test]
    fn decodes_signed_24bit_values() {
        assert_eq!(decode_i24([0x01, 0x00, 0x00]), 1);
        assert_eq!(decode_i24([0xFF, 0xFF, 0x7F]), 0x7F_FFFF);
        assert_eq!(decode_i24([0xFF, 0xFF, 0xFF]), -1);
        assert_eq!(decode_i24([0x00, 0x00, 0x80]), -0x80_0000);
    }

    #[test]
    fn current_decode_applies_correct_signs() {
        // I1 raw +1000 -> +1000 uV; I2 raw +1000 -> -1000 uV (inverted gain).
        let mut data = [0u8; 6];
        data[0..3].copy_from_slice(&(1000i32).to_le_bytes()[..3]);
        data[3..6].copy_from_slice(&(1000i32).to_le_bytes()[..3]);
        let reading = decode_rdi(&data);
        assert_eq!(reading.i1_uv, 1000);
        assert_eq!(reading.i2_uv, -1000);
    }

    #[test]
    fn voltage_decode_applies_per_channel_scaling() {
        // Table 45 wire order: bytes 0-1 padding, bytes 2-3 VB1 LE, bytes 4-5
        // VB2 LE. VB1 raw 100 -> 10_000 uV; VB2 raw 100 -> -8_500 uV.
        let mut data = [0u8; 6];
        data[2] = 100;
        data[4] = 100;
        let reading = decode_rdvb(&data);
        assert_eq!(reading.vb1_uv, 10_000);
        assert_eq!(reading.vb2_uv, -8_500);
        // Padding bytes carry no data.
        let mut zeroed = [0u8; 6];
        zeroed[0] = 0xff;
        zeroed[1] = 0xff;
        assert_eq!(decode_rdvb(&zeroed), VoltageReading::default());
    }

    #[test]
    fn shunt_conversion_uses_exact_units() {
        // 1000 uV across 100 uOhm = 10 mA.
        assert_eq!(shunt_uv_to_ma(1_000, 100), 10);
        // 50 mV across 100 uOhm shunt = 500 A.
        assert_eq!(shunt_uv_to_ma(50_000, 100), 500);
        assert_eq!(shunt_uv_to_ma(1_000, 0), 0, "zero shunt is a no-op");
    }

    struct MockSpi {
        read_fill: [u8; 8],
        transactions: usize,
    }

    impl embedded_hal::spi::ErrorType for MockSpi {
        type Error = core::convert::Infallible;
    }

    impl SpiDevice for MockSpi {
        fn transaction(&mut self, operations: &mut [Operation<'_, u8>]) -> Result<(), Self::Error> {
            self.transactions += 1;
            for operation in operations {
                if let Operation::Read(data) = operation {
                    data.copy_from_slice(&self.read_fill[..data.len()]);
                }
            }
            Ok(())
        }
    }

    fn valid_block(payload: [u8; 6]) -> [u8; 8] {
        let mut block = [0u8; 8];
        block[..6].copy_from_slice(&payload);
        let pec = pec10(&block[..6], 0);
        block[6] = ((pec >> 8) as u8) & 0x03;
        block[7] = pec as u8;
        block
    }

    #[test]
    fn read_current_verifies_pec_and_decodes() {
        let mut payload = [0u8; 6];
        payload[0..3].copy_from_slice(&(2000i32).to_le_bytes()[..3]);
        payload[3..6].copy_from_slice(&(2000i32).to_le_bytes()[..3]);
        let spi = MockSpi {
            read_fill: valid_block(payload),
            transactions: 0,
        };
        let mut device = Adbms2950::new(spi);
        let reading = device.read_current().unwrap();
        assert_eq!(reading.i1_uv, 2000);
        assert_eq!(reading.i2_uv, -2000);
    }

    #[test]
    fn read_rejects_corrupt_pec() {
        let mut block = valid_block([1, 2, 3, 4, 5, 6]);
        block[0] ^= 0xff;
        let spi = MockSpi {
            read_fill: block,
            transactions: 0,
        };
        let mut device = Adbms2950::new(spi);
        assert!(matches!(
            device.read_current(),
            Err(Adbms2950Error::PecMismatch)
        ));
    }
}
