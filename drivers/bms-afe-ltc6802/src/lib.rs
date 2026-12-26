#![no_std]

use bms_hal::{
    CellBalancingMask, CellMeasurement, CellMonitorBlocking, MeasurementFrame, MilliVolts,
};
use embedded_hal::spi::{Operation, SpiDevice};

mod codec;
mod commands;
mod openwire;

pub use codec::*;
pub use commands::*;
pub use openwire::*;

/// Device variant. The two members of the family have incompatible serial
/// architectures, validated against the LTC6802-1/-2 datasheets:
///
/// - `Dash1`: level-shifted daisy chain. Commands are single broadcast
///   bytes; chained devices act as one long shift register. On reads, data
///   arrives bottom-device-first with each device's register group followed
///   by its own PEC byte. On writes, data must be sent top-device-first
///   (the stream shifts up the stack). Writes carry no PEC.
/// - `Dash2`: parallel bus with 4-bit address pins (A0-A3, up to 16
///   devices). Addressed commands are two bytes: `0x80 | address` then the
///   command byte. Broadcast commands are the single command byte alone.
///   Broadcast reads must NOT be used in the parallel configuration.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum Ltc6802Variant {
    Dash1,
    Dash2,
}

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum Ltc6802Error<SPIE> {
    Spi(SPIE),
    /// Packet-error-code verification failed on a register-group read.
    Pec,
    /// Config readback after a write differs from what was written.
    ConfigMismatch {
        byte_index: usize,
    },
}

impl<SPIE> From<SPIE> for Ltc6802Error<SPIE> {
    fn from(error: SPIE) -> Self {
        Ltc6802Error::Spi(error)
    }
}

pub struct Ltc6802<SPI> {
    spi: SPI,
    variant: Ltc6802Variant,
    /// Logical address 0-15, only meaningful for `Dash2` devices.
    pub address: u8,
    pub uv_mv: u16,
    pub ov_mv: u16,
}

impl<SPI> Ltc6802<SPI> {
    /// Creates a driver for one device. `address` is the logical A0-A3 pin
    /// address for the -2; pass 0 for a -1 (the daisy-chain variant has no
    /// addressing — use `Ltc6802Chain` for stacked -1 configurations).
    pub fn new(spi: SPI, variant: Ltc6802Variant, address: u8) -> Self {
        Self {
            spi,
            variant,
            address,
            uv_mv: 3_000,
            ov_mv: 4_200,
        }
    }

    pub fn with_thresholds(mut self, uv_mv: u16, ov_mv: u16) -> Self {
        self.uv_mv = uv_mv;
        self.ov_mv = ov_mv;
        self
    }

    pub fn release(self) -> SPI {
        self.spi
    }

    /// Command framing for this device: -2 addressed commands are the
    /// address byte followed by the command byte; -1 and broadcast traffic
    /// is the command byte alone.
    fn command_bytes(&self, command: u8) -> ([u8; 2], usize) {
        match self.variant {
            Ltc6802Variant::Dash1 => ([command, 0], 1),
            Ltc6802Variant::Dash2 => ([dash2_address_byte(self.address), command], 2),
        }
    }
}

impl<SPI> Ltc6802<SPI>
where
    SPI: SpiDevice,
{
    pub fn start_cell_conversion(&mut self, discharge_permitted: bool) -> Result<(), SPI::Error> {
        let command = if discharge_permitted { STCVDC } else { STCVAD };
        let (bytes, len) = self.command_bytes(command);
        self.spi.write(&bytes[..len])
    }

    /// Starts the open-wire conversion, which connects the internal 100 uA
    /// current sources during measurement. Datasheet algorithm: compare
    /// these readings against a normal conversion; see [`detect_open_wires`].
    /// With capacitors larger than 0.1 uF on a pin the command may need to
    /// be repeated several times before the delta reaches the 200 mV
    /// detection threshold.
    pub fn start_open_wire_conversion(&mut self) -> Result<(), SPI::Error> {
        let (bytes, len) = self.command_bytes(STOWAD);
        self.spi.write(&bytes[..len])
    }

    pub fn write_config(&mut self, discharge_bits: u16) -> Result<(), SPI::Error> {
        let config = encode_config(discharge_bits, self.uv_mv, self.ov_mv);
        let (cmd, cmd_len) = self.command_bytes(WRCFG);
        let mut frame = [0u8; 8];
        frame[..cmd_len].copy_from_slice(&cmd[..cmd_len]);
        frame[cmd_len..cmd_len + 6].copy_from_slice(&config);
        self.spi.write(&frame[..cmd_len + 6])
    }

    /// Writes the configuration and verifies it with a readback — the
    /// standard broken-device/stuck-bit detection on this family. Must not
    /// run while an A/D conversion is in progress: the datasheet documents
    /// reads returning 0xFF in that window, which would be misreported as
    /// a mismatch.
    pub fn write_config_verified(
        &mut self,
        discharge_bits: u16,
    ) -> Result<(), Ltc6802Error<SPI::Error>> {
        self.write_config(discharge_bits)?;
        let expected = encode_config(discharge_bits, self.uv_mv, self.ov_mv);
        let readback = self.read_config()?;
        for (index, (want, got)) in expected.iter().zip(readback.iter()).enumerate() {
            if want != got {
                return Err(Ltc6802Error::ConfigMismatch { byte_index: index });
            }
        }
        Ok(())
    }

    /// Reads the cell registers with PEC verification. The datasheet
    /// documents that cells read as 0xFFF while an A/D conversion is in
    /// progress; callers polling right after starting a conversion should
    /// treat all-0xFFF readings as not-ready rather than valid data (0xFFF
    /// would otherwise decode as a physically impossible ~6.1 V cell).
    pub fn read_cell_voltages(
        &mut self,
    ) -> Result<[MilliVolts; CELLS_PER_BOARD], Ltc6802Error<SPI::Error>> {
        let (cmd, cmd_len) = self.command_bytes(RDCV);
        let mut data = [0u8; CELL_GROUP_PEC_BYTES];
        self.spi
            .transaction(&mut [
                Operation::Write(&cmd[..cmd_len]),
                Operation::Read(&mut data),
            ])
            .map_err(Ltc6802Error::Spi)?;
        verify_pec(&data[..CELL_REGISTER_BYTES], data[CELL_REGISTER_BYTES])?;
        let mut voltages = [MilliVolts::ZERO; CELLS_PER_BOARD];
        debug_assert!(decode_cell_voltages(&data[..CELL_REGISTER_BYTES], &mut voltages).is_ok());
        Ok(voltages)
    }

    /// Reads the configuration register back with PEC verification.
    pub fn read_config(&mut self) -> Result<[u8; 6], Ltc6802Error<SPI::Error>> {
        let (cmd, cmd_len) = self.command_bytes(RDCFG);
        let mut data = [0u8; 7];
        self.spi
            .transaction(&mut [
                Operation::Write(&cmd[..cmd_len]),
                Operation::Read(&mut data),
            ])
            .map_err(Ltc6802Error::Spi)?;
        verify_pec(&data[..6], data[6])?;
        let mut out = [0u8; 6];
        out.copy_from_slice(&data[..6]);
        Ok(out)
    }

    pub fn read_temperatures(
        &mut self,
    ) -> Result<[MilliVolts; TEMPS_PER_BOARD], Ltc6802Error<SPI::Error>> {
        let (cmd, cmd_len) = self.command_bytes(RDTMP);
        let mut data = [0u8; TEMP_REGISTER_BYTES + 1];
        self.spi
            .transaction(&mut [
                Operation::Write(&cmd[..cmd_len]),
                Operation::Read(&mut data),
            ])
            .map_err(Ltc6802Error::Spi)?;
        verify_pec(&data[..TEMP_REGISTER_BYTES], data[TEMP_REGISTER_BYTES])?;
        let mut out = [MilliVolts::ZERO; TEMPS_PER_BOARD];
        debug_assert!(decode_temperatures(&data[..TEMP_REGISTER_BYTES], &mut out).is_ok());
        Ok(out)
    }

    pub fn read_flags(&mut self) -> Result<CellFlags, Ltc6802Error<SPI::Error>> {
        let (cmd, cmd_len) = self.command_bytes(RDFLG);
        let mut data = [0u8; FLAG_REGISTER_BYTES + 1];
        self.spi
            .transaction(&mut [
                Operation::Write(&cmd[..cmd_len]),
                Operation::Read(&mut data),
            ])
            .map_err(Ltc6802Error::Spi)?;
        verify_pec(&data[..FLAG_REGISTER_BYTES], data[FLAG_REGISTER_BYTES])?;
        Ok(decode_flags(&data[..FLAG_REGISTER_BYTES]))
    }
}

impl<SPI> CellMonitorBlocking for Ltc6802<SPI>
where
    SPI: SpiDevice,
{
    type Error = Ltc6802Error<SPI::Error>;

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
            .map_err(Ltc6802Error::Spi)
    }
}

/// Multi-board chain driver. Construction determines the architecture:
///
/// - `Dash1` chain: boards are positional in the level-shifted daisy chain,
///   board 0 = bottom (nearest the host SPI). No addresses exist.
/// - `Dash2` parallel bus: each board has a logical A0-A3 address; all
///   share one SPI chip select. Broadcast conversion/writes reach all
///   boards simultaneously; reads are addressed per board.
pub struct Ltc6802Chain<SPI> {
    spi: SPI,
    variant: Ltc6802Variant,
    count: usize,
    addresses: [u8; MAX_CHAIN],
    uv_mv: u16,
    ov_mv: u16,
}

impl<SPI> Ltc6802Chain<SPI> {
    /// Creates a positional daisy chain of `count` LTC6802-1 devices.
    pub fn new_dash1(spi: SPI, count: usize) -> Self {
        debug_assert!((1..=MAX_CHAIN).contains(&count));
        Self {
            spi,
            variant: Ltc6802Variant::Dash1,
            count,
            addresses: [0; MAX_CHAIN],
            uv_mv: 3_000,
            ov_mv: 4_200,
        }
    }

    /// Creates a parallel bus of addressed LTC6802-2 devices.
    pub fn new_dash2(spi: SPI, addresses: &[u8]) -> Self {
        debug_assert!(!addresses.is_empty() && addresses.len() <= MAX_CHAIN);
        let mut stored = [0u8; MAX_CHAIN];
        stored[..addresses.len()].copy_from_slice(addresses);
        Self {
            spi,
            variant: Ltc6802Variant::Dash2,
            count: addresses.len(),
            addresses: stored,
            uv_mv: 3_000,
            ov_mv: 4_200,
        }
    }

    pub fn with_thresholds(mut self, uv_mv: u16, ov_mv: u16) -> Self {
        self.uv_mv = uv_mv;
        self.ov_mv = ov_mv;
        self
    }

    pub fn release(self) -> SPI {
        self.spi
    }

    pub fn board_count(&self) -> usize {
        self.count
    }
}

impl<SPI> Ltc6802Chain<SPI>
where
    SPI: SpiDevice,
{
    /// Starts conversion on every board simultaneously with a single
    /// broadcast command — the datasheet-documented benefit of the
    /// broadcast mechanism is synchronized sampling across the stack.
    pub fn start_chain_conversion(&mut self, discharge_permitted: bool) -> Result<(), SPI::Error> {
        let command = if discharge_permitted { STCVDC } else { STCVAD };
        self.spi.write(&[command])
    }

    /// Writes the same configuration to every board with one broadcast
    /// transaction. For the -1 the single byte stream shifts up the chain
    /// so each device receives the same data; for the -2 all devices on
    /// the parallel bus latch the broadcast simultaneously.
    pub fn broadcast_write_config(&mut self, discharge_bits: u16) -> Result<(), SPI::Error> {
        let config = encode_config(discharge_bits, self.uv_mv, self.ov_mv);
        let mut frame = [0u8; 1 + 6 * MAX_CHAIN];
        frame[0] = WRCFG;
        for board in 0..self.count {
            frame[1 + board * 6..1 + (board + 1) * 6].copy_from_slice(&config);
        }
        self.spi.write(&frame[..1 + self.count * 6])
    }

    /// Writes per-board configurations to a -1 daisy chain. Datasheet
    /// serial-command examples: the byte stream must be ordered
    /// top-device-first because writes shift up the stack. `configs` is
    /// indexed in logical order (0 = bottom); the inversion happens here.
    /// -2 parallel buses cannot broadcast distinct data; use per-board
    /// addressed writes through `write_config_addressed` instead.
    pub fn write_configs_dash1(&mut self, configs: &[[u8; 6]]) -> Result<(), SPI::Error> {
        debug_assert_eq!(self.variant, Ltc6802Variant::Dash1);
        debug_assert_eq!(configs.len(), self.count);
        let mut frame = [0u8; 1 + 6 * MAX_CHAIN];
        frame[0] = WRCFG;
        for (logical, config) in configs.iter().enumerate().take(self.count) {
            // Logical board 0 is the bottom device, which is written LAST
            // in the wire stream.
            let wire_slot = self.count - 1 - logical;
            frame[1 + wire_slot * 6..1 + (wire_slot + 1) * 6].copy_from_slice(config);
        }
        self.spi.write(&frame[..1 + self.count * 6])
    }

    /// Addressed write to one board of a -2 parallel bus.
    pub fn write_config_addressed(
        &mut self,
        address: u8,
        discharge_bits: u16,
    ) -> Result<(), SPI::Error> {
        debug_assert_eq!(self.variant, Ltc6802Variant::Dash2);
        let config = encode_config(discharge_bits, self.uv_mv, self.ov_mv);
        let mut frame = [0u8; 8];
        frame[0] = dash2_address_byte(address);
        frame[1] = WRCFG;
        frame[2..].copy_from_slice(&config);
        self.spi.write(&frame)
    }

    /// Reads all boards' cell voltages with per-board PEC verification.
    /// `out` is indexed logically: board 0 first (bottom of the -1 chain,
    /// or the first address passed at construction for the -2). Returns
    /// the number of boards read.
    ///
    /// -1 wire order validated against the datasheet serial-command
    /// examples: bottom device data first, 18 bytes + 1 PEC per device,
    /// then progressively higher devices. Since logical order equals wire
    /// order for reads, no inversion is applied — the shift-register
    /// reversal only affects writes.
    pub fn read_all_cell_voltages(
        &mut self,
        out: &mut [[MilliVolts; CELLS_PER_BOARD]; MAX_CHAIN],
    ) -> Result<usize, Ltc6802Error<SPI::Error>> {
        match self.variant {
            Ltc6802Variant::Dash1 => {
                let mut wire = [0u8; MAX_CHAIN * CELL_GROUP_PEC_BYTES];
                let len = self.count * CELL_GROUP_PEC_BYTES;
                self.spi
                    .transaction(&mut [
                        Operation::Write(&[RDCV]),
                        Operation::Read(&mut wire[..len]),
                    ])
                    .map_err(Ltc6802Error::Spi)?;
                for (board, slot) in out.iter_mut().enumerate().take(self.count) {
                    let base = board * CELL_GROUP_PEC_BYTES;
                    let data = &wire[base..base + CELL_REGISTER_BYTES];
                    verify_pec(data, wire[base + CELL_REGISTER_BYTES])?;
                    decode_cell_voltages(data, slot).map_err(|_| Ltc6802Error::Pec)?;
                }
                Ok(self.count)
            }
            Ltc6802Variant::Dash2 => {
                for (board, slot) in out.iter_mut().enumerate().take(self.count) {
                    let command = [dash2_address_byte(self.addresses[board]), RDCV];
                    let mut data = [0u8; CELL_GROUP_PEC_BYTES];
                    self.spi
                        .transaction(&mut [Operation::Write(&command), Operation::Read(&mut data)])
                        .map_err(Ltc6802Error::Spi)?;
                    verify_pec(&data[..CELL_REGISTER_BYTES], data[CELL_REGISTER_BYTES])?;
                    decode_cell_voltages(&data[..CELL_REGISTER_BYTES], slot)
                        .map_err(|_| Ltc6802Error::Pec)?;
                }
                Ok(self.count)
            }
        }
    }
}

#[cfg(test)]
mod tests;
