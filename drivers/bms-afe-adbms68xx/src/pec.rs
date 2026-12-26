//! Packet error code algorithms: PEC15 for command frames (both families)
//! and PEC10 with embedded command counter for data blocks (ADBMS6830).

/// Computes the 15-bit packet error code used for command frames across the
/// whole family. The returned 16-bit word has the required zero bit appended
/// at the LSB.
pub fn pec15(data: &[u8]) -> u16 {
    let mut pec = [0u8; 15];
    pec[4] = 1; // initial value 000000000010000
    for byte in data {
        for bit in (0..8).rev() {
            let din = (byte >> bit) & 1;
            let in0 = din ^ pec[14];
            let next = [
                in0,
                pec[0],
                pec[1],
                in0 ^ pec[2],
                in0 ^ pec[3],
                pec[4],
                pec[5],
                in0 ^ pec[6],
                in0 ^ pec[7],
                pec[8],
                in0 ^ pec[9],
                pec[10],
                pec[11],
                pec[12],
                in0 ^ pec[13],
            ];
            pec = next;
        }
    }
    let mut value = 0u16;
    for (bit, set) in pec.iter().enumerate() {
        value |= (*set as u16) << bit;
    }
    value << 1
}

pub fn pec15_bytes(data: &[u8]) -> [u8; 2] {
    let pec = pec15(data);
    [(pec >> 8) as u8, pec as u8]
}

pub fn command_frame(command: [u8; 2]) -> [u8; 4] {
    let pec = pec15_bytes(&command);
    [command[0], command[1], pec[0], pec[1]]
}

pub fn verify_pec15(data: &[u8], received: [u8; 2]) -> bool {
    pec15_bytes(data) == received
}

/// CRC-10 used by the ADBMS6830 for data integrity, polynomial x^10 + x^7 +
/// x^3 + x^2 + x + 1 (0x8F in the reference implementation's representation),
/// seed 16. Validated against ADI's pec10_calc. `counter_bits` is byte 6 of
/// the received block with only the command-counter bits kept (`byte & 0xFC`);
/// pass 0 when computing over transmit data.
pub fn pec10(data: &[u8], counter_bits: u8) -> u16 {
    let mut remainder: u16 = 16;
    const POLYNOMIAL: u16 = 0x8F;
    for byte in data {
        remainder ^= (*byte as u16) << 2;
        for _ in 0..8 {
            remainder = if remainder & 0x200 != 0 {
                (remainder << 1) ^ POLYNOMIAL
            } else {
                remainder << 1
            };
        }
    }
    if counter_bits != 0 {
        remainder ^= (counter_bits as u16) << 2;
    }
    for _ in 0..6 {
        remainder = if remainder & 0x200 != 0 {
            (remainder << 1) ^ POLYNOMIAL
        } else {
            remainder << 1
        };
    }
    remainder & 0x3FF
}

/// Verifies one received ADBMS6830 data block: 6 data bytes followed by byte
/// 6 carrying the command counter in bits 7-2 plus the top two PEC bits, and
/// byte 7 carrying the low PEC byte. Returns `(pec_ok, command_counter)`.
pub fn verify_pec10_block(block: &[u8; 8]) -> (bool, u8) {
    let counter = block[6] >> 2;
    let received = (((block[6] as u16) & 0x03) << 8) | block[7] as u16;
    let calculated = pec10(&block[..6], block[6] & 0xFC);
    (received == calculated, counter)
}
