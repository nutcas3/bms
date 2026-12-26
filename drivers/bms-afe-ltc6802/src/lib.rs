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
///
/// Layout validated against datasheet Table 10: CFGR1 carries DCC1-8,
/// CFGR2 carries DCC9-12 in the low nibble with the MC1I-MC4I interrupt
/// mask bits in the high nibble (zero = interrupts enabled, the correct
/// default for a monitored pack), CFGR3 carries MC5I-MC12I, and CFGR4/5
/// are the VUV/VOV comparison bytes. Writing zero VUV/VOV would make the
/// hardware flags meaningless (OV permanently set), so both thresholds are
/// encoded from millivolt inputs.
pub fn encode_config(discharge_bits: u16, uv_mv: u16, ov_mv: u16) -> [u8; 6] {
    [
        CFG0_GPIO1 | CFG0_GPIO2 | 0x01,
        (discharge_bits & 0xff) as u8,
        ((discharge_bits >> 8) & 0x0f) as u8,
        0,
        encode_threshold_24mv(uv_mv),
        encode_threshold_24mv(ov_mv),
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
/// Validated against the LTC6802 datasheet Table 12: the three flag bytes
/// carry interleaved OV/UV pairs per cell, low cell first. FLGR0 covers
/// cells 1-4 with bit0 = C1UV, bit1 = C1OV, bit2 = C2UV, bit3 = C2OV and so
/// on, so cell x (1-based) has its UV flag at bit (x-1)*2 and its OV flag at
/// bit (x-1)*2+1 of the 24-bit little-endian word.
pub fn decode_flags(data: &[u8]) -> CellFlags {
    let mut flags = CellFlags::default();
    if data.len() < FLAG_REGISTER_BYTES {
        return flags;
    }
    let word = data[0] as u32 | ((data[1] as u32) << 8) | ((data[2] as u32) << 16);
    let mut uv = 0u16;
    let mut ov = 0u16;
    for cell in 0..CELLS_PER_BOARD {
        if word & (1 << (cell * 2)) != 0 {
            uv |= 1 << cell;
        }
        if word & (1 << (cell * 2 + 1)) != 0 {
            ov |= 1 << cell;
        }
    }
    flags.undervoltage = uv;
    flags.overvoltage = ov;
    flags
}

/// CRC-8 with polynomial x8 + x2 + x + 1 (0x07), MSB first — the packet
/// error code the LTC6802 appends to every register-group read, validated
/// against the datasheet PEC section. Identical to SMBus CRC-8.
pub fn pec8(data: &[u8]) -> u8 {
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

/// Encodes a UV/OV comparison value: the datasheet specifies the comparison
/// voltage as VxV * 16 * 1.5 mV = VxV * 24 mV. Values that do not land
/// exactly on a step are rounded toward the safer direction by the caller's
/// choice of input; the conversion here rounds to nearest.
pub fn encode_threshold_24mv(mv: u16) -> u8 {
    ((mv as u32 + 12) / 24).min(255) as u8
}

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

/// Encodes the LTC6802-2 addressed-command first byte: datasheet network
/// layer specifies 4 bits of value 1000 followed by the 4 address bits.
pub const fn dash2_address_byte(address: u8) -> u8 {
    0x80 | (address & 0x0F)
}

/// Maximum boards supported by the chain driver. The -2 parallel bus
/// allows 16 addresses; 8 keeps chain buffers small and covers realistic
/// pack sizes for this legacy family.
pub const MAX_CHAIN: usize = 8;

/// Bytes per device in a chain read of the cell group: 18 data + 1 PEC.
pub const CELL_GROUP_PEC_BYTES: usize = CELL_REGISTER_BYTES + 1;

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

/// PEC verification helper: the datasheet specifies the PEC is calculated
/// over all bits of a register group in the order they are read.
pub fn verify_pec<SPIE>(data: &[u8], pec: u8) -> Result<(), Ltc6802Error<SPIE>> {
    if pec8(data) == pec {
        Ok(())
    } else {
        Err(Ltc6802Error::Pec)
    }
}

/// Detects open sense wires by comparing a normal conversion against an
/// open-wire conversion, implementing the datasheet algorithm exactly:
///
/// (1) convert with STCVAD, read into `cells_normal`; (2) convert with
/// STOWAD (100 uA current sources active), read into `cells_openwire`;
/// (3) for each pin CN with N in 1..=11: if cell B(N+1) — array index N —
/// reads at least +200 mV higher with the current sources on, pin CN is
/// open. Bit N of the returned mask marks pin CN. Bits 0 (bottom/V-) and
/// 12 (top) are never set: the top pin needs the sum-of-cells comparison
/// against an auxiliary pack measurement, which the acquisition layer owns
/// because the codec has no access to that measurement.
pub fn detect_open_wires(
    cells_normal: &[MilliVolts; CELLS_PER_BOARD],
    cells_openwire: &[MilliVolts; CELLS_PER_BOARD],
) -> u16 {
    const DELTA_THRESHOLD_MV: i32 = 200;
    let mut mask = 0u16;
    for n in 1..=11usize {
        let delta = cells_openwire[n].raw() - cells_normal[n].raw();
        if delta >= DELTA_THRESHOLD_MV {
            mask |= 1 << n;
        }
    }
    mask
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn config_places_discharge_bits_in_cfgr1_and_cfgr2() {
        assert_eq!(
            encode_config(0x0123, 3_000, 4_200),
            [
                CFG0_GPIO1 | CFG0_GPIO2 | 0x01,
                0x23,
                0x01,
                0,
                encode_threshold_24mv(3_000),
                encode_threshold_24mv(4_200)
            ]
        );
    }

    #[test]
    fn threshold_encoding_uses_24mv_steps() {
        // Datasheet: comparison voltage = VxV * 16 * 1.5 mV = 24 mV per count.
        assert_eq!(encode_threshold_24mv(3_000), 125);
        assert_eq!(encode_threshold_24mv(4_200), 175);
        assert_eq!(encode_threshold_24mv(0), 0);
    }

    #[test]
    fn pec8_matches_smbus_crc_vector() {
        // CRC-8/SMBUS of "123456789" is 0xF4; the LTC6802 PEC uses the same
        // polynomial per the datasheet.
        assert_eq!(pec8(b"123456789"), 0xf4);
    }

    #[test]
    fn dash2_address_encoding_places_nibble_below_1000_pattern() {
        assert_eq!(dash2_address_byte(0), 0x80);
        assert_eq!(dash2_address_byte(5), 0x85);
        assert_eq!(dash2_address_byte(15), 0x8F);
        // Out-of-range high bits are masked off.
        assert_eq!(dash2_address_byte(0xF5), 0x85);
    }

    #[test]
    fn decodes_packed_twelve_bit_cells() {
        let mut data = [0u8; CELL_REGISTER_BYTES];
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

    /// SPI mock that answers reads from a scripted byte stream and records
    /// writes. When `auto_pec` is set the final byte of every read is
    /// replaced with the correct PEC of the preceding bytes, modelling a
    /// healthy device; tests for PEC failures flip it off.
    struct MockSpi {
        transactions: usize,
        read_fill: [u8; 192],
        auto_pec: bool,
        writes: [u8; 64],
        write_len: usize,
        write_count: usize,
    }

    impl MockSpi {
        fn new() -> Self {
            Self {
                transactions: 0,
                read_fill: [0; 192],
                auto_pec: true,
                writes: [0; 64],
                write_len: 0,
                write_count: 0,
            }
        }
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
                        self.write_count += 1;
                        self.write_len = data.len().min(self.writes.len());
                        self.writes[..self.write_len].copy_from_slice(&data[..self.write_len]);
                    }
                    Operation::Read(data) => {
                        data.copy_from_slice(&self.read_fill[..data.len()]);
                        if self.auto_pec && !data.is_empty() {
                            let last = data.len() - 1;
                            data[last] = pec8(&data[..last]);
                        }
                    }
                    _ => {}
                }
            }
            Ok(())
        }
    }

    /// Fills a script buffer with one board's cell data: cell0 = 3000 mV,
    /// cell1 = 3300 mV at the given byte offset.
    fn script_cells(buf: &mut [u8], offset: usize) {
        buf[offset] = (2000 & 0xff) as u8;
        buf[offset + 1] = ((2000 >> 8) as u8 & 0x0f) | (((2200 & 0x0f) as u8) << 4);
        buf[offset + 2] = (2200 >> 4) as u8;
    }

    #[test]
    fn cell_voltage_read_is_one_chip_select_transaction() {
        let mut spi = MockSpi::new();
        script_cells(&mut spi.read_fill, 0);
        let mut device = Ltc6802::new(spi, Ltc6802Variant::Dash2, 0);
        let voltages = device.read_cell_voltages().unwrap();
        assert_eq!(voltages[0].raw(), 3_000);
        assert_eq!(voltages[1].raw(), 3_300);
        let spi = device.release();
        assert_eq!(spi.transactions, 1);
        assert_eq!(&spi.writes[..spi.write_len], &[0x80, RDCV]);
    }

    #[test]
    fn dash1_commands_are_single_broadcast_bytes() {
        let spi = MockSpi::new();
        let mut device = Ltc6802::new(spi, Ltc6802Variant::Dash1, 0);
        device.start_cell_conversion(false).unwrap();
        let spi = device.release();
        assert_eq!(&spi.writes[..spi.write_len], &[STCVAD]);
    }

    #[test]
    fn read_rejects_corrupted_pec() {
        let mut spi = MockSpi::new();
        script_cells(&mut spi.read_fill, 0);
        spi.auto_pec = false; // final byte stays 0, almost certainly wrong
        spi.read_fill[CELL_REGISTER_BYTES] = 0xAA; // definitely wrong PEC
        let mut device = Ltc6802::new(spi, Ltc6802Variant::Dash2, 0);
        assert!(matches!(
            device.read_cell_voltages(),
            Err(Ltc6802Error::Pec)
        ));
    }

    #[test]
    fn write_config_verified_accepts_exact_echo() {
        let mut spi = MockSpi::new();
        // The read must echo exactly what write_config produces.
        let config = encode_config(0x0001, 3_000, 4_200);
        spi.read_fill[..6].copy_from_slice(&config);
        let mut device = Ltc6802::new(spi, Ltc6802Variant::Dash2, 0);
        device.write_config_verified(0x0001).unwrap();
    }

    #[test]
    fn write_config_verified_detects_echo_mismatch() {
        let mut spi = MockSpi::new();
        let mut config = encode_config(0x0001, 3_000, 4_200);
        config[3] ^= 0xFF; // corrupted echo in byte 3
        spi.read_fill[..6].copy_from_slice(&config);
        let mut device = Ltc6802::new(spi, Ltc6802Variant::Dash2, 0);
        match device.write_config_verified(0x0001) {
            Err(Ltc6802Error::ConfigMismatch { byte_index }) => assert_eq!(byte_index, 3),
            other => panic!("expected mismatch, got {:?}", other.is_ok()),
        }
    }

    #[test]
    fn chain_broadcast_write_repeats_config_per_board() {
        let spi = MockSpi::new();
        let mut chain = Ltc6802Chain::new_dash1(spi, 3);
        chain.broadcast_write_config(0x0005).unwrap();
        let spi = chain.release();
        let written = &spi.writes[..spi.write_len];
        let config = encode_config(0x0005, 3_000, 4_200);
        assert_eq!(written.len(), 1 + 3 * 6);
        assert_eq!(written[0], WRCFG);
        for board in 0..3 {
            assert_eq!(&written[1 + board * 6..1 + (board + 1) * 6], &config);
        }
    }

    #[test]
    fn chain_conversion_is_single_broadcast_regardless_of_size() {
        let spi = MockSpi::new();
        let mut chain = Ltc6802Chain::new_dash1(spi, 5);
        chain.start_chain_conversion(true).unwrap();
        let spi = chain.release();
        assert_eq!(&spi.writes[..spi.write_len], &[STCVDC]);
        assert_eq!(spi.write_count, 1);
    }

    #[test]
    fn dash1_per_device_writes_are_top_first_on_the_wire() {
        let spi = MockSpi::new();
        let mut chain = Ltc6802Chain::new_dash1(spi, 2);
        let bottom = [0xB0; 6];
        let top = [0x70; 6];
        chain.write_configs_dash1(&[bottom, top]).unwrap();
        let spi = chain.release();
        let written = &spi.writes[..spi.write_len];
        assert_eq!(written[0], WRCFG);
        // Wire stream: top device's config first, then bottom's.
        assert_eq!(&written[1..7], &top);
        assert_eq!(&written[7..13], &bottom);
    }

    #[test]
    fn chain_read_bottom_first_needs_no_inversion() {
        // Two boards: bottom (board 0) cells read 3000/3300, board 1 cells
        // read zero-filled — distinct enough to detect ordering mistakes.
        // Per-device PEC bytes are scripted explicitly: each device's
        // 18-byte group is followed by its own PEC in the wire stream.
        let mut spi = MockSpi::new();
        spi.auto_pec = false;
        script_cells(&mut spi.read_fill, 0); // board 0 first on the wire
        for board in 0..2 {
            let base = board * CELL_GROUP_PEC_BYTES;
            let pec = pec8(&spi.read_fill[base..base + CELL_REGISTER_BYTES]);
            spi.read_fill[base + CELL_REGISTER_BYTES] = pec;
        }
        let mut chain = Ltc6802Chain::new_dash1(spi, 2);
        let mut out = [[MilliVolts::ZERO; CELLS_PER_BOARD]; MAX_CHAIN];
        let count = chain.read_all_cell_voltages(&mut out).unwrap();
        assert_eq!(count, 2);
        assert_eq!(out[0][0].raw(), 3_000, "logical board 0 = bottom");
        assert_eq!(out[1][0].raw(), 0);
    }

    #[test]
    fn dash2_chain_reads_are_addressed_per_board() {
        let mut spi = MockSpi::new();
        script_cells(&mut spi.read_fill, 0);
        let mut chain = Ltc6802Chain::new_dash2(spi, &[3, 7]);
        let mut out = [[MilliVolts::ZERO; CELLS_PER_BOARD]; MAX_CHAIN];
        chain.read_all_cell_voltages(&mut out).unwrap();
        let spi = chain.release();
        // The last write must be the second board's addressed read command.
        assert_eq!(&spi.writes[..spi.write_len], &[dash2_address_byte(7), RDCV]);
    }

    #[test]
    fn open_wire_detects_positive_200mv_delta_per_datasheet_algorithm() {
        // Datasheet algorithm: pin CN (N in 1..=11) is open when cell
        // B(N+1) — array index N — reads >= +200 mV higher with the 100 uA
        // current sources active. Simulate an open at pin C3: index-3 cell
        // jumps by 250 mV.
        let normal = [MilliVolts(3_300); CELLS_PER_BOARD];
        let mut openwire = [MilliVolts(3_300); CELLS_PER_BOARD];
        openwire[3] = MilliVolts(3_550);
        let mask = detect_open_wires(&normal, &openwire);
        assert_eq!(mask, 1 << 3, "bit 3 marks pin C3 open");
    }

    #[test]
    fn open_wire_ignores_small_measurement_differences() {
        let normal = [MilliVolts(3_300); CELLS_PER_BOARD];
        let mut openwire = [MilliVolts(3_300); CELLS_PER_BOARD];
        // IR drop across MUX switches shifts everything slightly; the 200 mV
        // threshold must tolerate that.
        for cell in openwire.iter_mut() {
            *cell = MilliVolts(3_300 + 30);
        }
        assert_eq!(detect_open_wires(&normal, &openwire), 0);
    }

    #[test]
    fn open_wire_adjacent_breaks_flag_both() {
        let normal = [MilliVolts(3_300); CELLS_PER_BOARD];
        let mut openwire = [MilliVolts(3_300); CELLS_PER_BOARD];
        openwire[4] = MilliVolts(3_600);
        openwire[5] = MilliVolts(3_550);
        let mask = detect_open_wires(&normal, &openwire);
        assert_eq!(mask, (1 << 4) | (1 << 5));
    }

    #[test]
    fn open_wire_never_flags_bottom_or_top_pin() {
        // Index 0 cell (B1) and index 11 cell (B12) deltas must not produce
        // bits 0/12 even with large deltas: those pins need the
        // sum-comparison method the codec cannot perform.
        let normal = [MilliVolts(3_300); CELLS_PER_BOARD];
        let mut openwire = [MilliVolts(3_300); CELLS_PER_BOARD];
        openwire[0] = MilliVolts(3_900);
        openwire[11] = MilliVolts(3_900);
        let mask = detect_open_wires(&normal, &openwire);
        assert_eq!(mask & 1, 0);
        assert_eq!(mask & (1 << 12), 0);
    }

    #[test]
    fn decodes_temperature_channels_with_cell_packing() {
        let raw = 2_000u16;
        let data = [(raw & 0xff) as u8, ((raw >> 8) & 0x0f) as u8, 0, 0, 0];
        let mut out = [MilliVolts::ZERO; TEMPS_PER_BOARD];
        decode_temperatures(&data, &mut out).unwrap();
        assert_eq!(out[0].raw(), 3_000);
    }

    #[test]
    fn decodes_flag_register_into_uv_ov_bitsets() {
        // Datasheet Table 12: interleaved pairs, bit0 = C1UV, bit1 = C1OV.
        let data = [0x03, 0x00, 0x00];
        let flags = decode_flags(&data);
        assert_eq!(flags.undervoltage & 1, 1, "bit 0 is C1UV");
        assert_eq!(flags.overvoltage & 1, 1, "bit 1 is C1OV");
        let flags = decode_flags(&[0xc0, 0x00, 0x00]);
        assert_eq!(flags.undervoltage, 1 << 3);
        assert_eq!(flags.overvoltage, 1 << 3);
        let flags = decode_flags(&[0x00, 0x01, 0x00]);
        assert_eq!(flags.undervoltage, 1 << 4);
        assert_eq!(flags.overvoltage, 0);
        let flags = decode_flags(&[0x00, 0x00, 0x80]);
        assert_eq!(flags.overvoltage, 1 << 11);
        assert_eq!(decode_flags(&[0, 0]), CellFlags::default());
    }
}
