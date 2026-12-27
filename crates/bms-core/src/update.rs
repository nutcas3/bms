//! Firmware-update transfer state machine and image metadata format.
//! The logic is flash-technology-independent and host-testable; the
//! bootloader supplies the real flash backend, the tests supply a RAM
//! mock. Power-loss safety ordering (validated against the reference
//! bootloader's hardware tests): metadata erase precedes application
//! erase, and within the metadata record the magic is written last.

use crate::crc32::Crc32;

/// Marks a metadata record as describing a complete, verified image.
pub const IMAGE_MAGIC: u32 = 0xB051_DA11;

/// Serialized metadata record length in bytes: magic, size, crc32, plus
/// a format-version word reserved for future fields.
pub const METADATA_RECORD_LEN: usize = 16;

/// Maximum image bytes accepted: the application region size. The host
/// client enforces the same bound, but the embedded side is authoritative.
pub const MAX_IMAGE_SIZE: u32 = crate::flash_layout::APP_SIZE;

/// Metadata record describing one programmed application image.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct ImageMetadata {
    pub magic: u32,
    pub size: u32,
    pub crc32: u32,
    pub version: u32,
}

impl ImageMetadata {
    /// Deserializes from raw page bytes; returns None when the record is
    /// absent or invalid — erased flash (0xFF) fails the magic check,
    /// which is exactly the interrupted-update detection mechanism.
    pub fn parse(bytes: &[u8]) -> Option<Self> {
        if bytes.len() < METADATA_RECORD_LEN {
            return None;
        }
        let magic = u32::from_le_bytes([bytes[0], bytes[1], bytes[2], bytes[3]]);
        if magic != IMAGE_MAGIC {
            return None;
        }
        let size = u32::from_le_bytes([bytes[4], bytes[5], bytes[6], bytes[7]]);
        let crc32 = u32::from_le_bytes([bytes[8], bytes[9], bytes[10], bytes[11]]);
        let version = u32::from_le_bytes([bytes[12], bytes[13], bytes[14], bytes[15]]);
        // Size-bounds validation matters independently of the CRC: a
        // corrupt-but-magic-bearing record must never direct a jump into
        // out-of-range flash.
        if size == 0 || size > MAX_IMAGE_SIZE {
            return None;
        }
        Some(Self {
            magic,
            size,
            crc32,
            version,
        })
    }

    pub fn serialize(&self) -> [u8; METADATA_RECORD_LEN] {
        let mut out = [0u8; METADATA_RECORD_LEN];
        out[0..4].copy_from_slice(&self.magic.to_le_bytes());
        out[4..8].copy_from_slice(&self.size.to_le_bytes());
        out[8..12].copy_from_slice(&self.crc32.to_le_bytes());
        out[12..16].copy_from_slice(&self.version.to_le_bytes());
        out
    }
}

/// Errors the transfer state machine can report; the UDS layer maps them
/// onto negative response codes.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum UpdateError {
    /// Download size out of range.
    SizeOutOfRange,
    /// TransferData outside an active download.
    SequenceError,
    /// Block sequence counter mismatch — the tester must repeat the block.
    BlockCounterMismatch { expected: u8 },
    /// TransferExit before every declared byte arrived.
    IncompleteImage,
    /// Streaming CRC mismatch at verification time.
    CrcMismatch,
}

/// Transfer states. `Armed` means the metadata and application regions
/// have been erased and the flash backend is ready for writes.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Phase {
    Idle,
    Armed,
    Receiving,
}

/// The download/transfer state machine. Deliberately decoupled from flash
/// writes: the machine validates sequence and accumulates position/CRC,
/// while the caller performs the actual erase/program operations. This
/// keeps every power-loss-relevant decision testable on the host.
pub struct UpdateTransfer {
    phase: Phase,
    declared_size: u32,
    received: u32,
    block_counter: u8,
    crc: Crc32,
}

impl Default for UpdateTransfer {
    fn default() -> Self {
        Self::new()
    }
}

impl UpdateTransfer {
    pub fn new() -> Self {
        Self {
            phase: Phase::Idle,
            declared_size: 0,
            received: 0,
            block_counter: 0,
            crc: Crc32::new(),
        }
    }

    /// Validates a RequestDownload. On success the caller erases metadata
    /// first, then the application region, then the transfer is armed.
    /// The reference format carries size and the expected CRC up front.
    pub fn request_download(&mut self, size: u32) -> Result<(), UpdateError> {
        if size == 0 || size > MAX_IMAGE_SIZE {
            return Err(UpdateError::SizeOutOfRange);
        }
        self.phase = Phase::Armed;
        self.declared_size = size;
        self.received = 0;
        self.block_counter = 0;
        self.crc = Crc32::new();
        Ok(())
    }

    pub fn is_armed(&self) -> bool {
        self.phase != Phase::Idle
    }

    /// Validates one TransferData block. Returns the flash offset the
    /// caller writes the data at. The block counter starts at 1 per ISO
    /// convention and wraps modulo 256; a mismatch is a tester bug (or
    /// frame loss in multi-frame segmentation, which ISO-TP ordering
    /// normally prevents — either way the transfer aborts rather than
    /// silently mis-ordering image bytes).
    pub fn transfer_data(&mut self, block_counter: u8, data: &[u8]) -> Result<u32, UpdateError> {
        if self.phase == Phase::Idle {
            return Err(UpdateError::SequenceError);
        }
        let expected = self.block_counter.wrapping_add(1);
        if block_counter != expected {
            return Err(UpdateError::BlockCounterMismatch { expected });
        }
        if self.received + data.len() as u32 > self.declared_size {
            // More bytes than declared — the image would exceed what the
            // metadata will claim, so the transfer is invalid.
            return Err(UpdateError::SequenceError);
        }
        let offset = self.received;
        self.crc.update(data);
        self.received += data.len() as u32;
        self.block_counter = block_counter;
        self.phase = Phase::Receiving;
        Ok(offset)
    }

    /// Validates RequestTransferExit. Returns the CRC the caller compares
    /// against the image bytes now in flash before writing metadata.
    pub fn transfer_exit(&mut self) -> Result<(u32, u32), UpdateError> {
        if self.phase == Phase::Idle {
            return Err(UpdateError::SequenceError);
        }
        if self.received != self.declared_size {
            return Err(UpdateError::IncompleteImage);
        }
        let size = self.declared_size;
        let crc = self.crc.finalize();
        self.phase = Phase::Idle;
        Ok((size, crc))
    }

    /// Abandoning a session (timeout, reset request) resets the machine.
    /// The already-erased metadata guarantees no stale-valid image.
    pub fn abort(&mut self) {
        self.phase = Phase::Idle;
    }

    pub fn bytes_received(&self) -> u32 {
        self.received
    }
}

/// Verifies that the flash content of `image` matches `size` bytes whose
/// CRC32 equals `expected_crc`. Runs in the bootloader's verify routine
/// and in the boot-decision validation.
pub fn verify_image(image: &[u8], size: u32, expected_crc: u32) -> bool {
    if size as usize > image.len() {
        return false;
    }
    crate::crc32::crc32(&image[..size as usize]) == expected_crc
}
