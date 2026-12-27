//! Boot-mode flag contract between the application and the bootloader.
//! The flag lives in a TAMP backup register (battery-backed domain on
//! the STM32G4), which survives soft resets — unlike regular SRAM, whose
//! retention across reset is implementation detail rather than contract.
//!
//! Flow: the running application receives a UDS programming-session
//! request, writes UPDATE_REQUESTED into the flag, and soft-resets. The
//! bootloader reads the flag FIRST, clears it immediately (one-shot
//! semantics: a failed update must not re-arm itself), and enters update
//! mode. Without the flag, the bootloader jumps to the application when
//! the image validates. A device with an invalid image stays in update
//! mode regardless of the flag — that is the recovery path after an
//! interrupted update, and it needs no tester cooperation.

/// Written by the application before resetting into the bootloader.
pub const UPDATE_REQUESTED: u32 = 0xB007_10AD;

/// The backup register index carrying the flag (TAMP bkpr(0)).
pub const FLAG_REGISTER_INDEX: usize = 0;

/// Boot decision inputs, host-testable independent of any register IO.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum BootDecision {
    /// Jump to the application.
    JumpToApplication,
    /// Stay in the bootloader's update mode.
    EnterUpdateMode,
}

/// Pure decision function: update mode wins whenever the flag requests
/// it OR the image fails validation. The ordering matters — the flag is
/// checked first so a valid-image device can still be updated, and the
/// image check is the fallback recovery path.
pub fn decide(update_flag_set: bool, image_valid: bool) -> BootDecision {
    if update_flag_set || !image_valid {
        BootDecision::EnterUpdateMode
    } else {
        BootDecision::JumpToApplication
    }
}
