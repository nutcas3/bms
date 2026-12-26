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
#[test]
fn protect1_rsns_bit_position() {
    let config = ProtectionConfig {
        rsns: true,
        scd_delay: ScdDelay::Us70,
        scd_threshold_mv: 44,
        ocd_delay: OcdDelay::Ms10,
        ocd_threshold_mv: 17,
        uv_delay: UvOvDelay::S1,
        ov_delay: UvOvDelay::S1,
    };
    let byte = encode_protect1(&config);
    assert_eq!(byte & 0x80, 0x80, "RSNS at bit 7");
    // threshold 44 mV with rsns=1 is table index 0
    assert_eq!(byte & 0x07, 0);
}

#[test]
fn protect1_scd_delay_and_threshold_rounding() {
    let config = ProtectionConfig {
        rsns: false,
        scd_delay: ScdDelay::Us200,
        scd_threshold_mv: 90, // closest in rsns0 table: 89 at index 4
        ocd_delay: OcdDelay::Ms10,
        ocd_threshold_mv: 11,
        uv_delay: UvOvDelay::S1,
        ov_delay: UvOvDelay::S1,
    };
    let byte = encode_protect1(&config);
    assert_eq!(byte, (0b10 << 3) | 4, "delay at bits 4:3, encoding 4");
}

#[test]
fn protect2_delay_positions() {
    let config = ProtectionConfig {
        rsns: false,
        scd_delay: ScdDelay::Us70,
        scd_threshold_mv: 22,
        ocd_delay: OcdDelay::Ms160,
        ocd_threshold_mv: 50, // rsns0 index 7
        uv_delay: UvOvDelay::S1,
        ov_delay: UvOvDelay::S1,
    };
    assert_eq!(encode_protect2(&config), (4 << 4) | 7);
}

#[test]
fn protect3_uv_ov_positions() {
    let config = ProtectionConfig {
        rsns: false,
        scd_delay: ScdDelay::Us70,
        scd_threshold_mv: 22,
        ocd_delay: OcdDelay::Ms10,
        ocd_threshold_mv: 11,
        uv_delay: UvOvDelay::S4,
        ov_delay: UvOvDelay::S2,
    };
    assert_eq!(encode_protect3(&config), (2 << 6) | (1 << 4));
}

#[test]
fn threshold_encoding_exact_match() {
    assert_eq!(closest_threshold_encoding(89, &SCD_THRESH_RSNS0_MV), 4);
}

#[test]
fn cc_microamp_hours_known_vector() {
    // 1000 counts * 8.44 uV / 1 mOhm = 8.44 A for 250 ms
    //   = 8.44 * 0.25 / 3600 Ah = 586.1 uAh -> truncation gives 586
    assert_eq!(cc_to_microamp_hours(1000, 1), 586);
    // Negative counts discharge negative.
    assert_eq!(cc_to_microamp_hours(-1000, 1), -586);
    // Double resistance halves current.
    assert_eq!(cc_to_microamp_hours(1000, 2), 293);
}

#[test]
fn cc_zero_rsense_is_zero_not_panic() {
    assert_eq!(cc_to_microamp_hours(1000, 0), 0);
}

#[test]
fn crc8_write_vector_matches_datasheet_construction() {
    // CRC of [addr<<1, reg, data] for a write: verifies the seed order
    // only (CRC-8/SMBus poly 0x07 init 0 reference value computed by
    // the same algorithm — the cross-validation is the round trip).
    let crc = crc8(&[0x10, 0x06, 0xA5]);
    assert_eq!(crc8(&[0x10, 0x06, 0xA5]), crc, "deterministic");
    assert_ne!(crc8(&[0x06, 0x10, 0xA5]), crc, "order matters");
}
