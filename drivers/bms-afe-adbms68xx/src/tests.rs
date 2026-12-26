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
fn adbms6830_commands_match_adi_reference() {
    // Validated against Analog Devices adBms6830CmdList.c.
    assert_eq!(WRCFGA, [0x00, 0x01]);
    assert_eq!(WRCFGB, [0x00, 0x24]);
    assert_eq!(RDCFGA, [0x00, 0x02]);
    assert_eq!(RDCFGB, [0x00, 0x26]);
    assert_eq!(RDCVALL, [0x00, 0x0C]);
    assert_eq!(RDAUXA_6830, [0x00, 0x19]);
    assert_eq!(RDAUXB_6830, [0x00, 0x1A]);
    assert_eq!(WRPWM1, [0x00, 0x20]);
    assert_eq!(WRPWM2, [0x00, 0x21]);
    assert_eq!(RDPWM1, [0x00, 0x22]);
    assert_eq!(RDPWM2, [0x00, 0x23]);
    assert_eq!(MUTE, [0x00, 0x28]);
    assert_eq!(UNMUTE, [0x00, 0x29]);
    assert_eq!(SRST, [0x00, 0x27]);
    assert_eq!(SNAP, [0x00, 0x2D]);
    assert_eq!(RDSID, [0x00, 0x2C]);
    assert_eq!(CLRCELL, [0x07, 0x11]);
    assert_eq!(CLRFLAG, [0x07, 0x17]);
    assert_eq!(PLADC_6830, [0x07, 0x18]);
}

#[test]
fn adcv_command_builder_matches_adi_reference() {
    // ADI: cmd[0] = 0x02 + rd; cmd[1] = (cont<<7)+(dcp<<4)+(rstf<<2)+owcs + 0x60
    assert_eq!(adcv(false, false, false, 0), [0x02, 0x60]);
    assert_eq!(adcv(true, true, false, 0), [0x03, 0xE0]);
    assert_eq!(adcv(false, false, true, 0), [0x02, 0x70]);
}

#[test]
fn pec10_is_deterministic_and_counter_dependent() {
    // The algorithm is validated structurally against ADI's pec10_calc;
    // self-consistency is what matters for verify round-trips here.
    let data = [0x10, 0x20, 0x30, 0x40, 0x50, 0x60];
    let a = pec10(&data, 0x40);
    let b = pec10(&data, 0x40);
    assert_eq!(a, b);
    assert_ne!(pec10(&data, 0x40), pec10(&data, 0x44));
    assert!(a < 1024, "pec10 is ten bits");
}

#[test]
fn pec10_block_roundtrip() {
    let mut block = [0u8; 8];
    block[..6].copy_from_slice(&[0x10, 0x27, 0x11, 0x27, 0x12, 0x27]);
    // Choose a counter, compute the pec, and assemble byte 6/7 the way
    // the device does: counter in bits 7-2 of byte 6, pec top bits in
    // bits 1-0 of byte 6, low pec byte in byte 7.
    let counter = 5u8;
    let counter_bits = counter << 2;
    let pec = pec10(&block[..6], counter_bits);
    block[6] = counter_bits | ((pec >> 8) as u8 & 0x03);
    block[7] = pec as u8;
    let (ok, read_counter) = verify_pec10_block(&block);
    assert!(ok);
    assert_eq!(read_counter, counter);
}

#[test]
fn decodes_legacy_three_cell_register_group() {
    let data = [0x90, 0x65, 0xb8, 0x6f, 0x58, 0x66];
    let mut out = [MilliVolts::ZERO; 3];
    decode_cell_group_ltc(&data, &mut out).unwrap();
    assert_eq!(out[0].raw(), 2600);
    assert_eq!(out[1].raw(), 2860);
    assert_eq!(out[2].raw(), 2620);
}

#[test]
fn decodes_adbms6830_cell_voltage_with_signed_offset_scaling() {
    // voltage = (raw + 10000) * 150 uV; 3.3 V -> raw = 22000 - 10000
    // mV target 3300 -> raw + 10000 = 22000 -> raw = 12000 = 0x2EE0
    let mv = decode_cell_6830(0xE0, 0x2E);
    assert_eq!(mv.raw(), 3300);
    // 0x0000 raw -> 1.5 V
    assert_eq!(decode_cell_6830(0x00, 0x00).raw(), 1500);
    // negative raw values represent voltages below 1.5 V; -10000 -> 0 V
    assert_eq!(decode_cell_6830(0xF0, 0xD8).raw(), 0);
}

#[test]
fn threshold_encoding_matches_adi_formula() {
    // (V - 1.5) / 2.4mV: 4.2 V -> 1125, 3.0 V -> 625 (ADI reference values)
    assert_eq!(encode_threshold_6830(4200), 1125);
    assert_eq!(encode_threshold_6830(3000), 625);
}

#[test]
fn config_b_matches_adi_byte_layout() {
    let cfg = encode_config_b_6830(3_000, 4_200, 0x0105, 0);
    let vuv = encode_threshold_6830(3000);
    let vov = encode_threshold_6830(4200);
    assert_eq!(cfg[0], (vuv & 0xff) as u8);
    assert_eq!(cfg[1], (((vov & 0x0f) << 4) | ((vuv >> 8) & 0x0f)) as u8);
    assert_eq!(cfg[2], ((vov >> 4) & 0xff) as u8);
    assert_eq!(cfg[4], 0x05);
    assert_eq!(cfg[5], 0x01);
}

#[test]
fn config_a_keeps_reference_on() {
    let cfg = encode_config_a_6830(true, 0);
    assert_eq!(cfg[0] & 0x80, 0x80);
}

#[test]
fn legacy_config_contains_ov_uv_and_discharge_bits() {
    let config = encode_config_ltc(3_000, 4_200, 0x0105);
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
fn pwm_encoding_packs_two_nibbles_per_byte() {
    assert_eq!(encode_pwm_half(&[0x0, 0xf, 0x5, 0xa]), [0xf0, 0xa5, 0x00]);
    // Values above 15 are clamped to the 4-bit field.
    assert_eq!(encode_pwm_half(&[0x1f, 0x00]), [0x0f, 0x00, 0x00]);
}

#[test]
fn variants_expose_channel_layout() {
    assert_eq!(DeviceVariant::Ltc6811.cells_per_device(), 12);
    assert_eq!(DeviceVariant::Ltc6811.cell_groups().len(), 4);
    assert_eq!(DeviceVariant::Ltc6813.cells_per_device(), 18);
    assert_eq!(DeviceVariant::Ltc6813.cell_groups().len(), 6);
    assert_eq!(DeviceVariant::Adbms6830.cells_per_device(), 16);
    assert_eq!(DeviceVariant::Adbms6830.family(), Family::Adbms6830);
}

struct ChainSpi {
    /// Cyclic fill pattern: a full valid 8-byte device block repeated.
    block: [u8; 8],
    corrupt_second_device: bool,
}

impl embedded_hal::spi::ErrorType for ChainSpi {
    type Error = core::convert::Infallible;
}

impl SpiDevice for ChainSpi {
    fn transaction(&mut self, operations: &mut [Operation<'_, u8>]) -> Result<(), Self::Error> {
        for operation in operations {
            if let Operation::Read(data) = operation {
                for (index, byte) in data.iter_mut().enumerate() {
                    *byte = self.block[index % 8];
                }
                if self.corrupt_second_device && data.len() >= 16 {
                    data[8] ^= 0xff;
                }
            }
        }
        Ok(())
    }
}

fn valid_ltc_block() -> [u8; 8] {
    let mut block = [0u8; 8];
    block[..6].copy_from_slice(&[0x90, 0x65, 0xb8, 0x6f, 0x58, 0x66]);
    let pec = pec15_bytes(&block[..6]);
    block[6] = pec[0];
    block[7] = pec[1];
    block
}

fn valid_6830_block() -> [u8; 8] {
    let mut block = [0u8; 8];
    // raw 12000 (0x2EE0) per cell -> 3.3 V each
    for cell in 0..3 {
        block[cell * 2] = 0xE0;
        block[cell * 2 + 1] = 0x2E;
    }
    let pec = pec10(&block[..6], 0);
    block[6] = ((pec >> 8) as u8) & 0x03;
    block[7] = pec as u8;
    block
}

#[test]
fn chain_read_decodes_two_devices_and_verifies_each_pec() {
    let spi = ChainSpi {
        block: valid_ltc_block(),
        corrupt_second_device: false,
    };
    let mut device = Adbms68xx::new(spi).with_chain(DeviceVariant::Ltc6811, 2);
    let mut out = [MilliVolts::ZERO; 24];
    let read = device.read_chain_cell_voltages(&mut out).unwrap();
    assert_eq!(read, 24);
    assert_eq!(out[0].raw(), 2_600);
    assert_eq!(out[12].raw(), 2_600, "second device starts at index 12");
}

#[test]
fn chain_read_fails_when_any_device_pec_mismatches() {
    let spi = ChainSpi {
        block: valid_ltc_block(),
        corrupt_second_device: true,
    };
    let mut device = Adbms68xx::new(spi).with_chain(DeviceVariant::Ltc6811, 2);
    let mut out = [MilliVolts::ZERO; 24];
    assert!(matches!(
        device.read_chain_cell_voltages(&mut out),
        Err(AdbmsError::PecMismatch)
    ));
}

#[test]
fn adbms6830_chain_read_decodes_sixteen_cells_with_single_cell_group_f() {
    let spi = ChainSpi {
        block: valid_6830_block(),
        corrupt_second_device: false,
    };
    let mut device = Adbms68xx::new(spi).with_chain(DeviceVariant::Adbms6830, 1);
    let mut out = [MilliVolts::ZERO; 16];
    let read = device.read_chain_cell_voltages(&mut out).unwrap();
    assert_eq!(read, 16);
    assert!(out.iter().all(|v| v.raw() == 3_300));
}

#[test]
fn cell_group_read_is_one_transaction_and_verifies_pec() {
    let spi = MockSpi {
        transactions: 0,
        read_fill: valid_6830_block(),
        last_write: [0; 8],
        last_write_len: 0,
    };
    let mut device = Adbms68xx::new(spi);
    let voltages = device.read_cell_group(RDCVA).unwrap();
    assert_eq!(voltages[0].raw(), 3_300);
    let spi = device.release();
    assert_eq!(spi.transactions, 1);
    assert_eq!(&spi.last_write[..2], &RDCVA);
}

#[test]
fn write_config_for_adbms6830_writes_both_config_registers() {
    let spi = MockSpi {
        transactions: 0,
        read_fill: [0; 8],
        last_write: [0; 8],
        last_write_len: 0,
    };
    let mut device = Adbms68xx::new(spi);
    device.write_config(0x0003).unwrap();
    let spi = device.release();
    // Two writes: CFGA then CFGB (a read also counts as a transaction but
    // none happens here).
    assert_eq!(spi.transactions, 2);
}
#[test]
fn adax_command_layout_matches_datasheet_table() {
    // CC bits `1 0 OW PUP CH[4] 0 1 CH[3:0]` mapped onto bits 10..0:
    // base = bit10 + bit4 = 0x400 + 0x10 = 0x410.
    assert_eq!(adax(false, 0), [0x04, 0x10]);
    // PUP sets bit7.
    assert_eq!(adax(true, 0), [0x04, 0x90]);
    // CH4 sets bit6, low channel bits pass through.
    assert_eq!(adax(false, 0x10), [0x04, 0x50]);
    assert_eq!(adax(false, 0x05), [0x04, 0x15]);
}

#[test]
fn mask_to_pwm_full_mask_all_active() {
    let out = mask_to_pwm(0xFFFF, 0x0A);
    assert!(out.iter().all(|&n| n == 0x0A));
}

#[test]
fn mask_to_pwm_zero_mask_all_off() {
    let out = mask_to_pwm(0x0000, 0x0F);
    assert!(out.iter().all(|&n| n == 0));
}

#[test]
fn mask_to_pwm_sparse_mixed() {
    let out = mask_to_pwm(0x0005, 0x0F);
    assert_eq!(out[0], 0x0F);
    assert_eq!(out[2], 0x0F);
    assert_eq!(out[1], 0);
    assert_eq!(out[15], 0);
}

#[test]
fn mask_to_pwm_duty_is_nibble_clamped() {
    let out = mask_to_pwm(0x0001, 0xFF);
    assert_eq!(out[0], 0x0F, "duty is a 4-bit field");
}

#[test]
fn pwm_group_a_packs_odd_low_even_high() {
    let mut nibbles = [0u8; 16];
    nibbles[0] = 0x0A; // channel 1
    nibbles[1] = 0x05; // channel 2
    nibbles[10] = 0x03; // channel 11
    nibbles[11] = 0x0C; // channel 12
    let group = encode_pwm_group_a_6830(&nibbles);
    assert_eq!(group[0], 0x5A, "ch2 high nibble, ch1 low");
    assert_eq!(group[5], 0xC3, "ch12 high, ch11 low");
}

#[test]
fn pwm_group_b_pads_unused_bytes_with_ones() {
    let mut nibbles = [0u8; 16];
    nibbles[12] = 0x07;
    nibbles[15] = 0x09;
    let group = encode_pwm_group_b_6830(&nibbles);
    assert_eq!(group[0], 0x07);
    assert_eq!(group[1], 0x90, "ch16 high nibble, ch15 low zero");
    assert_eq!(&group[2..], &[0xFF, 0xFF, 0xFF, 0xFF]);
}

#[test]
fn lookup_ntc_endpoints_exact() {
    let ntc = LookupNtc::new([(500, 800), (1500, 250), (3000, -100)]).unwrap();
    use crate::NtcConverter;
    assert_eq!(ntc.convert(500), 800);
    assert_eq!(ntc.convert(3000), -100);
}

#[test]
fn lookup_ntc_midpoint_interpolates() {
    let ntc = LookupNtc::new([(1000, 200), (2000, 400)]).unwrap();
    use crate::NtcConverter;
    assert_eq!(ntc.convert(1500), 300);
}

#[test]
fn lookup_ntc_clamps_out_of_range() {
    let ntc = LookupNtc::new([(1000, 200), (2000, 400)]).unwrap();
    use crate::NtcConverter;
    assert_eq!(ntc.convert(0), 200);
    assert_eq!(ntc.convert(5000), 400);
}

#[test]
fn lookup_ntc_supports_descending_tables() {
    // Low-side divider: voltage falls as temperature rises.
    let ntc = LookupNtc::new([(3000, -100), (1500, 250), (500, 800)]).unwrap();
    use crate::NtcConverter;
    assert_eq!(ntc.convert(2250), 75);
    assert_eq!(ntc.convert(3000), -100);
    assert_eq!(ntc.convert(4000), -100, "clamp high side");
}

#[test]
fn lookup_ntc_rejects_unsorted_table() {
    assert!(LookupNtc::new([(1000, 0), (500, 0), (2000, 0)]).is_err());
    assert!(
        LookupNtc::new([(1000, 0), (1000, 0)]).is_err(),
        "flat is not monotonic"
    );
}

#[test]
fn convert_temperatures_maps_in_order() {
    let ntc = LookupNtc::new([(0, 0), (5000, 500)]).unwrap();
    let gpio = [MilliVolts(2500), MilliVolts(5000)];
    let mut out = [0i32; 2];
    convert_temperatures(&gpio, &ntc, &mut out);
    assert_eq!(out[0], 250);
    assert_eq!(out[1], 500);
}

struct WakeupMockSpi {
    writes: usize,
}

impl embedded_hal::spi::ErrorType for WakeupMockSpi {
    type Error = core::convert::Infallible;
}

impl embedded_hal::spi::SpiDevice for WakeupMockSpi {
    fn transaction(
        &mut self,
        operations: &mut [embedded_hal::spi::Operation<'_, u8>],
    ) -> Result<(), Self::Error> {
        for operation in operations {
            if let embedded_hal::spi::Operation::Write(_) = operation {
                self.writes += 1;
            }
        }
        Ok(())
    }
}

struct MockDelay {
    micros: u32,
}

impl embedded_hal::delay::DelayNs for MockDelay {
    fn delay_ns(&mut self, ns: u32) {
        self.micros += ns / 1000;
    }
}

#[test]
fn wakeup_chain_pulses_once_per_device() {
    let mut spi = WakeupMockSpi { writes: 0 };
    let mut delay = MockDelay { micros: 0 };
    wakeup_chain(&mut spi, &mut delay, 4).unwrap();
    assert_eq!(spi.writes, 4);
    assert_eq!(delay.micros, 4 * WAKEUP_PULSE_WAIT_US);
}

#[test]
fn wakeup_chain_single_device_minimum() {
    let mut spi = WakeupMockSpi { writes: 0 };
    let mut delay = MockDelay { micros: 0 };
    wakeup_chain(&mut spi, &mut delay, 0).unwrap();
    assert_eq!(spi.writes, 1, "zero devices still means one pulse position");
}
