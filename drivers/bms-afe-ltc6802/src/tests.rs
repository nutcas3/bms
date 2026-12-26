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
