use super::*;

use bms_core::persist::{RECORD_LEN, encode_record, select_newest};
use bms_hal::{NonVolatileStore, PersistentState};
use embassy_stm32::flash::{Blocking, Error as FlashError, Flash};

use super::board::{NVM_PAGE_SIZE, NVM_SLOT_A_OFFSET, NVM_SLOT_B_OFFSET};

pub struct FlashNvm {
    flash: Flash<'static, Blocking>,
    generation: u32,
    write_to_b: bool,
}

impl FlashNvm {
    pub fn new(flash: Flash<'static, Blocking>) -> Self {
        Self {
            flash,
            generation: 0,
            write_to_b: false,
        }
    }

    fn read_slot(&mut self, offset: u32, out: &mut [u8; RECORD_LEN]) {
        let mut buffer = [0u8; RECORD_LEN];
        // Embassy flash offsets are relative to the flash base.
        // A failed read leaves the buffer zeroed, which decodes as
        // a blank slot and is therefore safe.
        if self.flash.blocking_read(offset, &mut buffer).is_err() {
            buffer = [0u8; RECORD_LEN];
        }
        *out = buffer;
    }

    /// Boot-time read of both slots; returns the newest valid
    /// decoded state, if any.
    pub fn read_latest(&mut self) -> Option<PersistentState> {
        let mut a = [0u8; RECORD_LEN];
        let mut b = [0u8; RECORD_LEN];
        self.read_slot(NVM_SLOT_A_OFFSET, &mut a);
        self.read_slot(NVM_SLOT_B_OFFSET, &mut b);
        select_newest(&a, &b)
    }

    /// Writes one already-encoded record into the alternate slot.
    /// Erase-before-write: a power loss between the two leaves the
    /// other slot valid, which is the point of the double buffer.
    pub fn write_slot(&mut self, record: &[u8; RECORD_LEN]) -> Result<(), FlashError> {
        let offset = if self.write_to_b {
            NVM_SLOT_B_OFFSET
        } else {
            NVM_SLOT_A_OFFSET
        };
        self.flash.blocking_erase(offset, offset + NVM_PAGE_SIZE)?;
        self.flash.blocking_write(offset, record)?;
        self.write_to_b = !self.write_to_b;
        self.generation = self.generation.wrapping_add(1);
        Ok(())
    }

    pub fn generation(&self) -> u32 {
        self.generation
    }

    /// Returns the flash object so the boot reader can hand it to
    /// the write path after the initial read.
    pub fn into_flash(self) -> Flash<'static, Blocking> {
        self.flash
    }
}

// Keep the trait import used: the store implementation is exercised
// through write_slot/read_latest in the task wiring, and the trait
// impl remains for the sim/host reuse path.
impl NonVolatileStore for FlashNvm {
    type Error = FlashError;

    fn load(&mut self) -> Result<PersistentState, Self::Error> {
        Ok(self.read_latest().unwrap_or_default())
    }

    fn store(&mut self, state: &PersistentState) -> Result<(), Self::Error> {
        let mut stamped = state.clone();
        stamped.fault_generation = self.generation.wrapping_add(1);
        let record = encode_record(&stamped);
        self.write_slot(&record)
    }
}

/// Writes encoded persistence records received from the engine task.
/// The throttle lives on the engine side (event writes bypass it,
/// periodic SoC-drift writes do not); every record that arrives here is
/// written immediately because the send-side already decided it is
/// worth a flash cycle.
#[embassy_executor::task]
pub(crate) async fn persistence_task(
    flash: embassy_stm32::flash::Flash<'static, embassy_stm32::flash::Blocking>,
) {
    let mut store = nvm::FlashNvm::new(flash);
    loop {
        let record = PERSIST_RECORDS.receive().await;
        match store.write_slot(&record) {
            Ok(()) => {
                let count = NVM_WRITE_COUNT.fetch_add(1, Ordering::Relaxed) + 1;
                info!(
                    "nvm write {=u32} generation {=u32}",
                    count,
                    store.generation()
                );
            }
            Err(_) => {
                defmt::error!("nvm write failed");
            }
        }
    }
}
