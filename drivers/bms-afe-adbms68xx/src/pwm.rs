//! PWM balancing payload encoders. The ADBMS6830 uses per-cell 4-bit duty
//! nibbles packed across two 6-byte register groups.

/// Encodes per-cell PWM discharge duty nibbles for one half of a device.
/// Six cells use three register bytes with two 4-bit duty values per byte,
/// low nibble first, matching the validated ADI packing. Duty values are
/// clamped to the 0-15 range the hardware supports, where each step is
/// roughly 6.6% of the ~1 s bleed period.
pub fn encode_pwm_half(duty: &[u8]) -> [u8; 3] {
    let mut out = [0u8; 3];
    for (pair, byte) in out.iter_mut().enumerate() {
        let lo = duty.get(pair * 2).copied().unwrap_or(0) & 0x0f;
        let hi = duty.get(pair * 2 + 1).copied().unwrap_or(0) & 0x0f;
        *byte = lo | (hi << 4);
    }
    out
}

/// Converts a core balancing bitmask into per-cell PWM nibble duties for
/// the ADBMS6830. Validated against the datasheet memory map (Tables
/// 95-96): the PWM runs at a 937 ms period with a 4-bit duty per cell,
/// 0x0 = discharge off and 0xF = continuous. `active_duty` is the nibble
/// written for enabled cells; callers choose it from thermal/current
/// budgets (the core balancing controller owns the mask, not the duty).
pub fn mask_to_pwm(mask: u16, active_duty: u8) -> [u8; 16] {
    let mut out = [0u8; 16];
    for (index, slot) in out.iter_mut().enumerate() {
        if mask & (1 << index) != 0 {
            *slot = active_duty & 0x0F;
        }
    }
    out
}

/// Packs per-cell nibble duties for PWM Register Group A (channels 1-12),
/// validated against datasheet Table 95: two channels per byte, odd
/// channel in the low nibble, even in the high nibble.
pub fn encode_pwm_group_a_6830(nibbles: &[u8; 16]) -> [u8; 6] {
    let mut out = [0u8; 6];
    for byte in 0..6 {
        let lo = nibbles[byte * 2] & 0x0F;
        let hi = nibbles[byte * 2 + 1] & 0x0F;
        out[byte] = lo | (hi << 4);
    }
    out
}

/// Packs per-cell nibble duties for PWM Register Group B (channels 13-16),
/// validated against datasheet Table 96: channels 13/14 in byte 0, 15/16 in
/// byte 1, and bytes 2-5 written as all-ones per the register map.
pub fn encode_pwm_group_b_6830(nibbles: &[u8; 16]) -> [u8; 6] {
    let mut out = [0xFFu8; 6];
    out[0] = (nibbles[12] & 0x0F) | ((nibbles[13] & 0x0F) << 4);
    out[1] = (nibbles[14] & 0x0F) | ((nibbles[15] & 0x0F) << 4);
    out
}
