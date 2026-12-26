//! Persistent-state record encoding with integrity protection.
//!
//! The layout is a fixed 32-byte record so it fits a single small flash page
//! or EEPROM slot on essentially any target. Implementations are expected to
//! keep two slots and alternate writes, using the generation counter to pick
//! the newest valid record after a brownout or interrupted write.

use bms_hal::PercentMilli;
use bms_hal::PersistentState;

pub const RECORD_LEN: usize = 40;
// Record format v2: throughput counters widened from u32 to full i64
// after the safety review found the v1 truncation wrapped at ~4.3M mAh —
// under a year of cycling for a real pack. The magic change means v1
// records decode as blank (safe cold start), which is correct because no
// v1 record ever shipped on hardware.
const MAGIC: u32 = 0x424D_5351; // "BMSQ" — v2

/// CRC-32 (IEEE 802.3, polynomial 0xEDB88320) over the record payload.
/// Implemented in const-friendly form so no external dependency is needed in
/// this no_std crate.
pub fn crc32(bytes: &[u8]) -> u32 {
    let mut crc = 0xFFFF_FFFFu32;
    for &byte in bytes {
        crc ^= byte as u32;
        for _ in 0..8 {
            let mask = (crc & 1).wrapping_neg();
            crc = (crc >> 1) ^ (0xEDB8_8320 & mask);
        }
    }
    !crc
}

/// Serializes the state into the fixed-size record. Layout, little-endian:
/// magic u32 | generation u32 | soc percent-milli i32 | measured capacity
/// mAh u32 | accumulated charge mAh i64 | accumulated discharge mAh i64 |
/// charge cycles-milli u32 | crc32 u32. 40 bytes total — aligned to the
/// STM32G4 8-byte flash write granularity.
pub fn encode_record(state: &PersistentState) -> [u8; RECORD_LEN] {
    let mut out = [0u8; RECORD_LEN];
    out[0..4].copy_from_slice(&MAGIC.to_le_bytes());
    out[4..8].copy_from_slice(&state.fault_generation.to_le_bytes());
    let soc = state.state_of_charge.map(|s| s.raw()).unwrap_or(-1);
    out[8..12].copy_from_slice(&soc.to_le_bytes());
    out[12..16].copy_from_slice(&state.measured_capacity_mah.to_le_bytes());
    out[16..24].copy_from_slice(&state.accumulated_charge_mah.to_le_bytes());
    out[24..32].copy_from_slice(&state.accumulated_discharge_mah.to_le_bytes());
    out[32..36].copy_from_slice(&state.charge_cycles_milli.to_le_bytes());
    let crc = crc32(&out[..36]);
    out[36..40].copy_from_slice(&crc.to_le_bytes());
    out
}

/// Decodes a record, returning `None` when the magic or CRC does not match.
/// A corrupted or never-written slot therefore simply yields no state instead
/// of garbage measurements.
pub fn decode_record(bytes: &[u8]) -> Option<PersistentState> {
    if bytes.len() < RECORD_LEN {
        return None;
    }
    if u32::from_le_bytes(bytes[0..4].try_into().ok()?) != MAGIC {
        return None;
    }
    let crc = u32::from_le_bytes(bytes[36..40].try_into().ok()?);
    if crc32(&bytes[..36]) != crc {
        return None;
    }
    let soc_raw = i32::from_le_bytes(bytes[8..12].try_into().ok()?);
    let state_of_charge = if (0..=100_000).contains(&soc_raw) {
        Some(PercentMilli::clamped(soc_raw))
    } else {
        None
    };
    Some(PersistentState {
        state_of_charge,
        fault_generation: u32::from_le_bytes(bytes[4..8].try_into().ok()?),
        accumulated_charge_mah: i64::from_le_bytes(bytes[16..24].try_into().ok()?),
        accumulated_discharge_mah: i64::from_le_bytes(bytes[24..32].try_into().ok()?),
        charge_cycles_milli: u32::from_le_bytes(bytes[32..36].try_into().ok()?),
        measured_capacity_mah: u32::from_le_bytes(bytes[12..16].try_into().ok()?),
    })
}

/// Picks the newer of two double-buffered slots, validating both. Returns
/// `None` when both are corrupt or blank, which is the correct outcome after
/// a first boot or total flash corruption.
pub fn select_newest(slot_a: &[u8], slot_b: &[u8]) -> Option<PersistentState> {
    match (decode_record(slot_a), decode_record(slot_b)) {
        (Some(a), Some(b)) => {
            // Generation counters wrap; subtraction-based comparison handles
            // wraparound as long as slots are written alternately.
            if b.fault_generation.wrapping_sub(a.fault_generation) as i32 > 0 {
                Some(b)
            } else {
                Some(a)
            }
        }
        (Some(a), None) => Some(a),
        (None, Some(b)) => Some(b),
        (None, None) => None,
    }
}
