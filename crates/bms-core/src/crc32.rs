//! Software CRC-32 (zlib variant: reflected polynomial 0xEDB88320, init
//! and final XOR 0xFFFFFFFF). The same algorithm runs in the bootloader,
//! the application self-check, and the host update client, so firmware
//! image integrity verification is bit-consistent across all three.
//! Software rather than the STM32 CRC peripheral: the peripheral uses
//! the MPEG-2 variant (MSB-first, no reflection), which the host side
//! would have to match exactly — a needless coupling when a table-driven
//! software CRC costs only 1 KiB of flash in the bootloader.

const fn build_table() -> [u32; 256] {
    let mut table = [0u32; 256];
    let mut i = 0;
    while i < 256 {
        let mut crc = i as u32;
        let mut bit = 0;
        while bit < 8 {
            crc = if crc & 1 != 0 {
                (crc >> 1) ^ 0xEDB8_8320
            } else {
                crc >> 1
            };
            bit += 1;
        }
        table[i] = crc;
        i += 1;
    }
    table
}

static TABLE: [u32; 256] = build_table();

/// Streaming CRC-32 state for block-wise image transfer accumulation.
pub struct Crc32 {
    state: u32,
}

impl Default for Crc32 {
    fn default() -> Self {
        Self::new()
    }
}

impl Crc32 {
    pub fn new() -> Self {
        Self { state: 0xFFFF_FFFF }
    }

    pub fn update(&mut self, bytes: &[u8]) {
        for &byte in bytes {
            let index = ((self.state ^ byte as u32) & 0xFF) as usize;
            self.state = (self.state >> 8) ^ TABLE[index];
        }
    }

    pub fn finalize(&self) -> u32 {
        self.state ^ 0xFFFF_FFFF
    }
}

/// One-shot convenience.
pub fn crc32(bytes: &[u8]) -> u32 {
    let mut crc = Crc32::new();
    crc.update(bytes);
    crc.finalize()
}
