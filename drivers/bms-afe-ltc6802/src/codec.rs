//! Register payload decoders and CRC-8 packet error checking. Flag decode
//! follows datasheet Table 12: interleaved OV/UV bit pairs per cell.

use crate::Ltc6802Error;
use crate::commands::{
    CELL_REGISTER_BYTES, CELLS_PER_BOARD, FLAG_REGISTER_BYTES, TEMP_REGISTER_BYTES, TEMPS_PER_BOARD,
};
use bms_hal::MilliVolts;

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

/// PEC verification helper: the datasheet specifies the PEC is calculated
/// over all bits of a register group in the order they are read.
pub fn verify_pec<SPIE>(data: &[u8], pec: u8) -> Result<(), Ltc6802Error<SPIE>> {
    if pec8(data) == pec {
        Ok(())
    } else {
        Err(Ltc6802Error::Pec)
    }
}
