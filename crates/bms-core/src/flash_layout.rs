//! Flash layout for the STM32G474RE (512 KiB, single-bank, 4 KiB erase
//! pages). This table is the single source of truth shared by the
//! bootloader, the application, and the host update client — a mismatch
//! here is a bricked device, so every consumer uses these constants
//! rather than re-deriving its own copy.
//!
//! ```text
//! pages 0-7    ( 32 KiB)  bootloader            offset 0x00000
//! page  8      (  4 KiB)  image metadata        offset 0x08000
//! pages 9-125  (468 KiB)  application           offset 0x09000
//! pages 126-127(  8 KiB)  NVM slots A/B         offset 0x7E000
//! ```
//!
//! Design decisions, validated against the stm32-uds-bootloader
//! reference power-loss testing:
//! - The bootloader is never erased by any update path: an interrupted
//!   update always leaves a bootable device that accepts the next update.
//! - Metadata is erased FIRST when a download begins, before any
//!   application page: an interrupted update can never leave stale-valid
//!   metadata pointing at a partially-written image.
//! - Within the metadata record the magic word is written LAST, after
//!   size and CRC: a power loss mid-record-write leaves invalid metadata.
//! - The NVM slots sit outside the application erase range so learned
//!   capacity/throughput survive firmware updates.
//! - All offsets are relative to the flash base, matching the embassy
//!   flash API convention used elsewhere in this firmware.

/// Total flash size of the STM32G474RE.
pub const FLASH_SIZE: u32 = 512 * 1024;

/// Erase granularity in single-bank mode.
pub const PAGE_SIZE: u32 = 4096;

/// Bootloader region: pages 0-7, never touched by update paths.
pub const BOOTLOADER_OFFSET: u32 = 0;

pub const BOOTLOADER_SIZE: u32 = 8 * PAGE_SIZE;

/// Image metadata page: single dedicated page since erase granularity
/// forces isolation of anything rewritten per-update.
pub const METADATA_OFFSET: u32 = BOOTLOADER_OFFSET + BOOTLOADER_SIZE;

pub const METADATA_SIZE: u32 = PAGE_SIZE;

/// Application region: everything between metadata and the NVM slots.
pub const APP_OFFSET: u32 = METADATA_OFFSET + METADATA_SIZE;

pub const NVM_SIZE: u32 = 2 * PAGE_SIZE;

pub const APP_SIZE: u32 = FLASH_SIZE - APP_OFFSET - NVM_SIZE;

/// NVM slots preserved across updates (existing allocation, unchanged).
pub const NVM_SLOT_A_OFFSET: u32 = FLASH_SIZE - NVM_SIZE;

pub const NVM_SLOT_B_OFFSET: u32 = FLASH_SIZE - PAGE_SIZE;

const _: () = assert!(APP_OFFSET.is_multiple_of(PAGE_SIZE));
const _: () = assert!(METADATA_OFFSET.is_multiple_of(PAGE_SIZE));
const _: () = assert!(NVM_SLOT_A_OFFSET.is_multiple_of(PAGE_SIZE));
const _: () = assert!(APP_OFFSET + APP_SIZE == NVM_SLOT_A_OFFSET);
