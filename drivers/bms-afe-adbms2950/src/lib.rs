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

mod codec;
mod commands;
mod config;

pub use codec::*;
pub use commands::*;
pub use config::*;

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

impl<SPI> Adbms2950<SPI>
where
    SPI: SpiDevice,
{
    /// Writes both configuration register groups. Per the datasheet, CFGB
    /// must be configured before CFGA's OCEN bit enables the overcurrent
    /// ADCs, because the 0-to-1 OCEN transition latches the configuration —
    /// this method writes CFGB first for that reason.
    pub fn write_configuration(
        &mut self,
        cfga: &ConfigA,
        cfgb: &ConfigB,
    ) -> Result<(), Adbms2950Error<SPI::Error>> {
        self.write_config(WRCFGB, &cfgb.encode())?;
        self.write_config(WRCFGA, &cfga.encode())
    }

    /// Starts a multichannel conversion of all nine Vx channels plus
    /// VREF2 (~2.4 ms without soak time).
    pub fn start_voltage_conversion(&mut self) -> Result<(), Adbms2950Error<SPI::Error>> {
        self.send_command(ADV_ALL)
    }

    /// Starts an AUX ADC conversion of the internal diagnostic channels.
    pub fn start_aux_conversion(&mut self) -> Result<(), Adbms2950Error<SPI::Error>> {
        self.send_command(ADX)
    }

    /// Reads all general-purpose voltage inputs as one merged redundant
    /// set. Requires a completed ADV conversion.
    pub fn read_voltage_groups(&mut self) -> Result<VoltageGroup, Adbms2950Error<SPI::Error>> {
        let rdv1a = self.read_verified(RDV1A)?;
        let rdv1b = self.read_verified(RDV1B)?;
        let rdv1c = self.read_verified(RDV1C)?;
        let rdv2a = self.read_verified(RDV2A)?;
        let rdv2b = self.read_verified(RDV2B)?;
        let rdv2c = self.read_verified(RDV2C)?;
        Ok(decode_voltage_groups(
            &rdv1a, &rdv1b, &rdv1c, &rdv2a, &rdv2b, &rdv2c,
        ))
    }

    /// Reads the AUX ADC diagnostic channels (references, supplies, die
    /// temperatures, oscillator monitor). Requires a completed ADX
    /// conversion.
    pub fn read_aux(&mut self) -> Result<AuxReading, Adbms2950Error<SPI::Error>> {
        let rdxa = self.read_verified(RDXA)?;
        let rdxb = self.read_verified(RDXB)?;
        let rdxc = self.read_verified(RDXC)?;
        Ok(decode_aux(&rdxa, &rdxb, &rdxc))
    }

    /// Reads the overcurrent ADC results. `cfgb` supplies the per-channel
    /// gain configuration needed to scale the raw counts.
    pub fn read_overcurrent(
        &mut self,
        cfgb: &ConfigB,
    ) -> Result<OvercurrentReading, Adbms2950Error<SPI::Error>> {
        let data = self.read_verified(RDOC)?;
        Ok(decode_rdoc(&data, cfgb.oc_lsb_uv()))
    }

    /// Reads the sticky fault/status latches. Note the bits reset to 1:
    /// after power-up, issue `clear_flags` once, then read again — only
    /// bits set after the clear represent real events.
    pub fn read_flags(&mut self) -> Result<FlagRegister, Adbms2950Error<SPI::Error>> {
        Ok(decode_flags(&self.read_verified(RDFLAG)?))
    }

    /// Reads the pin-level status register.
    pub fn read_status(&mut self) -> Result<StatusRegister, Adbms2950Error<SPI::Error>> {
        Ok(decode_status(&self.read_verified(RDSTAT)?))
    }

    /// Clears the sticky fault latches. `mask` selects which flag bits to
    /// clear per the CLRFLAG semantics: 1 bits clear, 0 bits leave
    /// unchanged. Pass `[0xFF; 6]` to clear everything after power-up.
    pub fn clear_flags(&mut self, mask: &[u8; 6]) -> Result<(), Adbms2950Error<SPI::Error>> {
        let pec = pec10(mask, 0);
        let cmd = command_frame(CLRFLAG);
        let mut frame = [0u8; 12];
        frame[..4].copy_from_slice(&cmd);
        frame[4..10].copy_from_slice(mask);
        frame[10] = (pec >> 8) as u8;
        frame[11] = pec as u8;
        self.spi.write(&frame).map_err(Adbms2950Error::Spi)
    }

    /// Clears the overcurrent result registers back to their clamped
    /// reset state per the CLRO command.
    pub fn clear_overcurrent(&mut self) -> Result<(), Adbms2950Error<SPI::Error>> {
        self.send_command(CLRO)
    }

    /// Reads the averaged battery voltage accumulators, divided by the
    /// accumulation count.
    pub fn read_voltage_averaged(
        &mut self,
        accn: u8,
    ) -> Result<VoltageReading, Adbms2950Error<SPI::Error>> {
        let data = self.read_verified(RDVBACC)?;
        let accn = (accn as i32).max(1);
        // Table 45 layout: bytes 0-2 = VB1ACC little-endian, bytes 3-5 =
        // VB2ACC little-endian. Table 44 scaling: VBAT_AVERAGED =
        // VB1ACC x 100 uV / ACCN (VB2ACC inverted at -85 uV); the
        // accumulator is the plain sum of the conversion results.
        let vb1 = decode_i24([data[0], data[1], data[2]]) * 100 / accn;
        let vb2 = -decode_i24([data[3], data[4], data[5]]) * 85 / accn;
        Ok(VoltageReading {
            vb1_uv: vb1,
            vb2_uv: vb2,
        })
    }
}

#[cfg(test)]
mod tests;
