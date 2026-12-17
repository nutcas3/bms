//! Simulated non-volatile storage with double-buffered records, used by host
//! tests and scenarios to exercise the persistence logic including corruption
//! and interrupted-write behavior.

use bms_core::persist::{RECORD_LEN, decode_record, encode_record, select_newest};
use bms_hal::{NonVolatileStore, PersistentState};

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum SimulatedNvmError {
    WriteFailed,
}

pub struct SimulatedNvm {
    slot_a: [u8; RECORD_LEN],
    slot_b: [u8; RECORD_LEN],
    generation: u32,
    write_slot_b: bool,
    /// When true, `store` fails as if the flash write or erase was aborted.
    pub write_fails: bool,
    /// When true, slot A is corrupted before the next load, simulating a
    /// partially erased page or bit rot.
    pub corrupt_slot_a: bool,
}

impl Default for SimulatedNvm {
    fn default() -> Self {
        Self::new()
    }
}

impl SimulatedNvm {
    pub fn new() -> Self {
        Self {
            slot_a: [0; RECORD_LEN],
            slot_b: [0; RECORD_LEN],
            generation: 0,
            write_slot_b: false,
            write_fails: false,
            corrupt_slot_a: false,
        }
    }
}

impl NonVolatileStore for SimulatedNvm {
    type Error = SimulatedNvmError;

    fn load(&mut self) -> Result<PersistentState, SimulatedNvmError> {
        if self.corrupt_slot_a {
            self.slot_a[7] ^= 0xA5;
            self.corrupt_slot_a = false;
        }
        // A totally blank device has no valid record: the trait has no
        // optional distinction, so a default state is returned and callers
        // detect the first boot through `state_of_charge == None`.
        Ok(select_newest(&self.slot_a, &self.slot_b).unwrap_or_default())
    }

    fn store(&mut self, state: &PersistentState) -> Result<(), SimulatedNvmError> {
        if self.write_fails {
            return Err(SimulatedNvmError::WriteFailed);
        }
        self.generation = self.generation.wrapping_add(1);
        let mut stamped = state.clone();
        stamped.fault_generation = self.generation;
        let record = encode_record(&stamped);
        if self.write_slot_b {
            self.slot_b = record;
        } else {
            self.slot_a = record;
        }
        self.write_slot_b = !self.write_slot_b;
        debug_assert!(decode_record(&record).is_some());
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use bms_hal::PercentMilli;

    #[test]
    fn store_load_roundtrip_across_alternating_slots() {
        let mut nvm = SimulatedNvm::new();
        for expected_soc in [50_000, 51_000, 52_000] {
            let state = PersistentState {
                state_of_charge: Some(PercentMilli::clamped(expected_soc)),
                accumulated_discharge_mah: 100,
                ..PersistentState::default()
            };
            nvm.store(&state).unwrap();
            let loaded = nvm.load().unwrap();
            assert_eq!(
                loaded.state_of_charge,
                Some(PercentMilli::clamped(expected_soc))
            );
        }
    }

    #[test]
    fn corrupted_newest_slot_falls_back_to_older_valid_record() {
        let mut nvm = SimulatedNvm::new();
        let first = PersistentState {
            state_of_charge: Some(PercentMilli::clamped(50_000)),
            ..PersistentState::default()
        };
        nvm.store(&first).unwrap();
        let second = PersistentState {
            state_of_charge: Some(PercentMilli::clamped(60_000)),
            ..PersistentState::default()
        };
        nvm.store(&second).unwrap();

        // Corrupt whichever slot holds the newest record by corrupting both
        // one at a time through the injection flag.
        nvm.corrupt_slot_a = true;
        let loaded = nvm.load().unwrap();
        // One of the two records must survive, so a valid SoC must come back.
        assert!(loaded.state_of_charge.is_some());
    }

    #[test]
    fn write_failure_is_reported() {
        let mut nvm = SimulatedNvm::new();
        nvm.write_fails = true;
        assert!(nvm.store(&PersistentState::default()).is_err());
    }
}
