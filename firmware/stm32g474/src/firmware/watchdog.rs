use super::*;

/// Feeds the independent watchdog only when every registered task has
/// checked in since the last feed. The window must exceed the slowest
/// task period with margin; tasks run at 10-100 ms, so 500 ms is
/// conservative.
#[embassy_executor::task]
pub(crate) async fn watchdog_task() {
    let mut watchdog = embassy_stm32::wdg::IndependentWatchdog::new(
        // SAFETY: IWDG is used exactly once, here — no other code
        // references the peripheral, so stealing the singleton cannot
        // alias. embassy requires the steal pattern for peripherals
        // not passed through the init struct.
        unsafe { embassy_stm32::peripherals::IWDG::steal() },
        500_000,
    );
    watchdog.unleash();
    loop {
        let arrived = TASK_CHECKIN.load(Ordering::Relaxed);
        if arrived & ALL_TASK_BITS == ALL_TASK_BITS {
            TASK_CHECKIN.store(0, Ordering::Relaxed);
            watchdog.pet();
        }
        Timer::after_millis(100).await;
    }
}
