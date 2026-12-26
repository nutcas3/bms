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

// --- expansion surface tests (5x-a) ---

#[test]
fn adv_encoding_matches_bit_pattern() {
    // Table 33: 1 0 0 OW[1:0] 1 1 VCH[3:0]
    assert_eq!(adv(0, 0), [0x04, 0x30]);
    assert_eq!(adv(0, 9), [0x04, 0x39], "all-channels sequence");
    assert_eq!(adv(0b01, 0), [0x04, 0x70], "open-wire positive");
    assert_eq!(adv(0b10, 5), [0x04, 0xB5], "open-wire negative ch5");
    assert_eq!(ADV_ALL, [0x04, 0x39]);
}

#[test]
fn adx_encoding_matches_bit_pattern() {
    // Table 33: 1 0 1 0 0 1 1 0 x x x
    assert_eq!(ADX, [0x05, 0x30]);
}

#[test]
fn voltage_group_scaling_matches_table_51() {
    // V1ADC raw 1000 -> +100_000 uV; V2ADC raw 1000 -> -85_000 uV.
    assert_eq!(vx_a_to_uv((1000i16).to_le_bytes()), 100_000);
    assert_eq!(vx_b_to_uv((1000i16).to_le_bytes()), -85_000);
    assert_eq!(vref2a_to_uv((1000i16).to_le_bytes()), 240_000);
    assert_eq!(vref2b_to_uv((1000i16).to_le_bytes()), -204_000);
}

#[test]
fn voltage_group_decode_places_channels_correctly() {
    // RDV1A carries V1A,V2A,V3A in bytes 0-5 little-endian.
    let mut rdv1a = [0u8; 6];
    rdv1a[0..2].copy_from_slice(&(1000i16).to_le_bytes()); // V1A = 100mV
    let zero = [0u8; 6];
    let group = decode_voltage_groups(&rdv1a, &zero, &zero, &zero, &zero, &zero);
    assert_eq!(group.redundant_uv[0].0, 100_000, "V1 via V1ADC");
    assert_eq!(group.redundant_uv[0].1, 0, "V1 via V2ADC unread");
    assert_eq!(group.redundant_uv[1].0, 0, "V2 not set");
}

#[test]
fn die_temperature_decodes_match_datasheet_formula() {
    // TMP1: raw 6180 -> 6180/61.8 - 250 = 100 - 250 = -150C?? use exact:
    // raw 15500 -> 15500/61.8 - 250 = 250.8 - 250 ~= 0.8 degC -> ~8 deciC
    let t = tmp1_to_deci_c(15500);
    assert!((t - 8).abs() <= 1, "tmp1 {} deciC", t);
    // raw 0 -> -250 degC exactly
    assert_eq!(tmp1_to_deci_c(0), -2500);
    // TMP2: raw 0 -> -267 degC
    assert_eq!(tmp2_to_deci_c(0), -2670);
}

#[test]
fn flag_decode_matches_coordinate_verified_bit_positions() {
    // Byte 0: bit5=VDRUV bit4=OCMM bit3=OC3L bit2=OCAGD bit1=OCAL bit0=OC1L
    let mut data = [0u8; 6];
    data[0] = 0b0010_1101; // VDRUV + OC3L + OCAGD + OC1L
    let flags = decode_flags(&data);
    assert!(flags.vdruv);
    assert!(!flags.ocmm);
    assert!(flags.oc3l);
    assert!(flags.ocagd);
    assert!(!flags.ocal);
    assert!(flags.oc1l);
    // Byte 1: bit3=REFFLT bit0=OC2L
    let mut data = [0u8; 6];
    data[1] = 0b0000_1001;
    let flags = decode_flags(&data);
    assert!(flags.refflt);
    assert!(flags.oc2l);
    assert!(!flags.vdduv);
    // Byte 4 exact 8-for-8: bit7=VREGOV ... bit0=MED2
    let mut data = [0u8; 6];
    data[4] = 0b1000_0001;
    let flags = decode_flags(&data);
    assert!(flags.vregov);
    assert!(flags.med2);
    assert!(!flags.vreguv);
    // Byte 5: bit4=SPIFLT bit0=OSCFLT
    let mut data = [0u8; 6];
    data[5] = 0b0001_0001;
    let flags = decode_flags(&data);
    assert!(flags.spiflt);
    assert!(flags.oscflt);
    assert!(!flags.reset);
}

#[test]
fn flag_counters_decode_from_bytes_2_3() {
    let mut data = [0u8; 6];
    data[2] = 0b1010_0101; // I2CNT=101, I1CNT[10:6]=00101
    data[3] = 0b1111_0010; // I1CNT[5:0]=111100, I1PHA=10
    let flags = decode_flags(&data);
    assert_eq!(flags.i2cnt, 0b101);
    assert_eq!(flags.i1cntpha, (0b00101u16 << 8) | 0b1111_0010);
}

#[test]
fn config_a_encodes_register_map_positions() {
    // Default config: all zeros except ACCI default N4 = 0 in field.
    let cfga = ConfigA::default();
    assert_eq!(cfga.encode(), [0u8; 6], "defaults are all-zero");
    // OCEN at byte0 bit7.
    let cfga = ConfigA {
        ocen: true,
        ..ConfigA::default()
    };
    assert_eq!(cfga.encode()[0], 0x80);
    // ACCI N32 = field 7 at byte5 bits2-0.
    let cfga = ConfigA {
        acci: Accumulation::N32,
        ..ConfigA::default()
    };
    assert_eq!(cfga.encode()[5], 0x07);
    assert_eq!(Accumulation::N32.count(), 32);
    // VB1MUX at byte5 bit6.
    let cfga = ConfigA {
        vb1mux_differential: true,
        ..ConfigA::default()
    };
    assert_eq!(cfga.encode()[5], 0x40);
    // VS1 ratiometric (01) at byte0 bits1-0; VS10 at byte2 bit4.
    let mut cfga = ConfigA {
        vs1: VReference::Vref1p25,
        ..ConfigA::default()
    };
    cfga.vs_ratiometric[7] = true; // VS10
    let enc = cfga.encode();
    assert_eq!(enc[0] & 0x03, 0x01);
    assert_eq!(enc[2] & 0x10, 0x10);
}

#[test]
fn config_b_encodes_overcurrent_fields() {
    // Threshold 10 in byte0 bits6-0.
    let cfgb = ConfigB {
        oc_threshold: [Some(10), None, Some(63)],
        ..ConfigB::default()
    };
    let enc = cfgb.encode();
    assert_eq!(enc[0], 10);
    assert_eq!(enc[1], 0x40, "disabled channel asserts bit6");
    assert_eq!(enc[2], 63);
    // Deglitch at byte3 bits1-0, OCDP at bit3.
    let cfgb = ConfigB {
        deglitch: OcDeglitch::FourOfEight,
        fast_output_enable: true,
        ..ConfigB::default()
    };
    assert_eq!(cfgb.encode()[3], 0x08 | 0x02);
    // Byte4: OCMODE static (11) at bits5-4, OC2GC at bit2, OCOD at bit0.
    let cfgb = ConfigB {
        output_mode: OcOutputMode::Static,
        oc_gain2x: [false, true, false],
        open_drain: true,
        ..ConfigB::default()
    };
    assert_eq!(cfgb.encode()[4], 0x30 | 0x04 | 0x01);
    // Byte5: DIAGSEL at bits2-0, GPIO2EOC at bit3, GPIO control nibble at bits7-4.
    let cfgb = ConfigB {
        diagsel: 5,
        gpio2_eoc: true,
        gpio_disabled: 0x0F,
        ..ConfigB::default()
    };
    assert_eq!(cfgb.encode()[5], 0xF0 | 0x08 | 0x05);
}

#[test]
fn threshold_computation_uses_gain_dependent_lsb() {
    // 25 mV trip at gain 1 (5 mV/LSB) = 5 counts.
    assert_eq!(ConfigB::threshold_for_uv(25_000, false), Some(5));
    // Same trip at gain 2 (2.5 mV/LSB) = 10 counts.
    assert_eq!(ConfigB::threshold_for_uv(25_000, true), Some(10));
    // 320 mV trip at gain 1 exceeds 63 counts.
    assert_eq!(ConfigB::threshold_for_uv(320_000, false), None);
}

#[test]
fn rdoc_decode_sign_extends_and_scales() {
    // byte0=OC1R byte1=OC2R byte2=OC3R byte4=OC3MAX byte5=OC3MIN
    let data = [0x0A, 0xF6, 0x00, 0x00, 0x7F, 0x80];
    let reading = decode_rdoc(&data, [5_000, 5_000, 2_500]);
    assert_eq!(reading.oc1_uv, 10 * 5_000);
    assert_eq!(reading.oc2_uv, -10 * 5_000, "0xF6 = -10 sign-extended");
    assert_eq!(reading.oc3_max_uv, 127 * 2_500, "max positive");
    assert_eq!(reading.oc3_min_uv, -128 * 2_500, "max negative");
}

#[test]
fn stat_decode_extracts_pin_levels_and_revision() {
    let mut data = [0u8; 6];
    data[0] = 0b0000_0011; // OCBP + OCAP
    data[5] = 0xA0; // REVID = 1010
    let stat = decode_status(&data);
    assert!(stat.ocap && stat.ocbp);
    assert_eq!(stat.rev_id, 0xA);
}

#[test]
fn aux_decode_scales_supply_channels() {
    // RDXA: VREF1P25(100uV) TMP1 VREG(240uV); RDXB: VDD(1mV) VDIG(240) EPAD(100)
    let mut rdxa = [0u8; 6];
    rdxa[4..6].copy_from_slice(&(23_000i16).to_le_bytes()); // VREG raw
    let mut rdxb = [0u8; 6];
    rdxb[0..2].copy_from_slice(&(40i16).to_le_bytes()); // VDD raw 40 -> 40 mV?? check: x1mV
    let zero = [0u8; 6];
    let aux = decode_aux(&rdxa, &rdxb, &zero);
    assert_eq!(aux.vreg_uv, 23_000 * 240);
    assert_eq!(aux.vdd_uv, 40 * 1_000);
}

#[test]
fn any_fault_distinguishes_faults_from_status() {
    let mut flags = FlagRegister::default();
    assert!(!any_fault(&flags));
    flags.tmode = true; // test-mode status, not a fault
    assert!(!any_fault(&flags));
    flags.oc1l = true;
    assert!(any_fault(&flags));
}
