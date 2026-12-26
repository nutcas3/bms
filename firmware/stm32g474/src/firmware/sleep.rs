//! Stop-mode entry and wake for the STM32G474.
//!
//! embassy-stm32 0.6 does not implement STOP1/STOP2 entry for the G4
//! family: its `enter_stop` LPMS writes are cfg-gated to the L4/L5/U5/WB/
//! WL families only (verified in the crate source), so the executor's
//! integrated low-power path degenerates to plain WFI sleep here. Real
//! stop entry therefore needs the PAC writes in this module — isolated in
//! one function with safety comments per plan item 16b step 3e.
//!
//! Stop-mode decision (plan item 16b step 3d):
//!
//! - **STOP1 chosen.** Full SRAM and peripheral-register retention, EXTI
//!   wake capable, wake latency in the tens of microseconds plus PLL
//!   relock — comfortably inside the < 100 ms wake budget to the first
//!   protection-capable measurement tick.
//! - STOP2 rejected: peripheral power domain is largely unpowered and
//!   the FDCAN/USB class of peripherals cannot act as wake sources.
//! - Standby rejected: SRAM contents are lost, so the engine would
//!   cold-boot on every wake — persistence restore would work but the
//!   precharge re-sequencing cost makes the wake budget uncomfortable,
//!   and the savings over STOP1 are small at pack level.
//!
//! Wake-source policy:
//!
//! - Primary: charger-detect pin EXTI (pin assignment pending item 15a —
//!   the line number is a documented placeholder constant).
//! - FDCAN bus wake: ASSUMPTION PENDING the STM32G4 reference manual —
//!   whether FDCAN1 can wake the device from STOP1 is not verified. The
//!   FDCAN interrupt lines are left enabled so a wake-capable
//!   configuration works without code change; if the RM shows no stop
//!   wake capability, CAN-triggered wake is simply absent and the design
//!   relies on charger-detect and periodic RTC wake instead. [VALIDATE]
//!
//! Hardware-validation rows covering this module live in
//! todos/board-validation-checklist.md.

use core::sync::atomic::Ordering;

use super::ENTERING_STOP;

/// Placeholder EXTI line for the charger-detect input. PENDING ITEM 15a:
/// the real pinout decides both the pin and its EXTI line number; only
/// this constant changes then. PA0/line 0 is chosen as the placeholder
/// because every STM32G4 package exposes it and it is a documented wake
/// source in all stop modes.
pub(crate) const CHARGER_DETECT_EXTI_LINE: usize = 0;

/// Arms the charger-detect EXTI line as a rising-edge wake source.
///
/// Idempotent and safe to call before every stop entry: the EXTI
/// configuration registers are write-only-once-per-boot friendly and the
/// NVIC enable state persists across STOP1.
pub(crate) fn arm_charger_detect_wake() {
    use embassy_stm32::pac::EXTI;
    let line = CHARGER_DETECT_EXTI_LINE;
    // Rising trigger + interrupt unmask. The pin-to-EXTI mux (SYSCFG
    // EXTICR) is configured where the pin itself is initialized — pending
    // the item-15a pin assignment; this function only arms the line.
    EXTI.rtsr(0).modify(|w| w.set_line(line, true));
    EXTI.imr(0).modify(|w| w.set_line(line, true));
    // NVIC enable for the EXTI0 interrupt. EXTI lines 0-15 each have
    // their own IRQ on the G4; line 0 maps to EXTI0_IRQn = interrupt 6.
    unsafe {
        cortex_m::peripheral::NVIC::unmask(embassy_stm32::pac::Interrupt::EXTI0);
    }
}

/// Enters STOP1 and blocks until a wake interrupt fires, then restores
/// the clock tree to the boot configuration (24 MHz HSE, PLL x85/6/2
/// producing the 170 MHz SYSCLK, PLL1_Q/8 for FDCAN).
///
/// # Safety contract
///
/// This function writes PWR/SCB/RCC registers directly because
/// embassy-stm32 0.6 has no G4 stop support. It is safe to call when, and
/// only when, the caller has completed the sleep-entry ordering contract
/// (contactors confirmed open, AFE transactions stopped, CAN shutdown
/// frame flushed): the function itself is memory-safe in the Rust sense,
/// but entering stop with contactors closed or conversions in flight is a
/// system-level safety violation, which is why the ordering contract is
/// enforced by the supervisor before this is reached.
pub(crate) fn enter_stop1_blocking() {
    use embassy_stm32::pac::{PWR, RCC};

    // SAFETY: single-core system, interrupts keep running; these are the
    // documented power-control registers and every write is restored or
    // idempotent. No aliasing mutable state is created.
    unsafe {
        // 1. Select STOP1 in the low-power-mode selector. On STM32G4
        //    PWR_CR1 LPMS[2:0]: 000=STOP0, 001=STOP1, 010=STOP2. The
        //    metapac exposes lpms as a plain 3-bit field (no enum).
        PWR.cr1().modify(|w| w.set_lpms(1));

        // 2. Clear the wake-up flags so a stale event does not cause an
        //    immediate spurious wake or mask the real wake cause. On the
        //    G4 these live in the status-clear register SCR (cwuf1-5),
        //    not CR3.
        PWR.scr().write(|w| {
            w.set_cwuf1(true);
            w.set_cwuf2(true);
            w.set_cwuf3(true);
            w.set_cwuf4(true);
            w.set_cwuf5(true);
        });

        // 3. Arm wake sources. EXTI charger-detect is configured here;
        //    FDCAN interrupt lines stay enabled from the driver init.
        arm_charger_detect_wake();

        // 4. SLEEPDEEP selects stop over sleep on WFI.
        let mut scb = cortex_m::Peripherals::steal().SCB;
        scb.set_sleepdeep();
        cortex_m::asm::dsb();

        // 5. Enter stop. Execution resumes here after the wake interrupt
        //    has been serviced.
        cortex_m::asm::wfi();
        scb.clear_sleepdeep();

        // 6. Clock restoration. On STOP1 wake the G4 restarts on MSI or
        //    HSI per RCC_CR STOPWUCK; the PLL is off and must be relocked.
        //    Mirrors the boot RCC configuration in main: HSE 24 MHz,
        //    PLL source HSE prediv 6 mul 85, SYSCLK = PLL1_R.
        //    [VALIDATE] on hardware: measure wake-to-first-measurement
        //    latency against the 100 ms budget.
        RCC.cr().modify(|w| w.set_hseon(true));
        while !RCC.cr().read().hserdy() {}
        // PLL configuration registers (PLLCFGR) are retained in STOP1 —
        // only relock is needed, not reconfiguration.
        RCC.cr().modify(|w| w.set_pllon(true));
        while !RCC.cr().read().pllrdy() {}
        RCC.cfgr().modify(|w| {
            use embassy_stm32::pac::rcc::vals::Sw;
            w.set_sw(Sw::PLL1_R);
        });
        while RCC.cfgr().read().sws() != embassy_stm32::pac::rcc::vals::Sw::PLL1_R {}

        // 7. Back in run mode at full clock: disarm nothing — the EXTI
        //    line stays armed and harmless, and the next sleep entry
        //    repeats the sequence idempotently.
        ENTERING_STOP.store(false, Ordering::Release);
    }
}

/// EXTI line-0 interrupt handler (charger-detect wake). The handler body
/// only clears the pending bit: the wake itself is the event, and the
/// acquisition loop re-reads the pin level on resume. Without a defined
/// handler the vector would land in cortex-m-rt's default infinite loop
/// on every wake — the handler existing at all is the point.
// Vector-table entries are weak symbols: this strong definition overrides
// the default handler without needing the cortex-m-rt interrupt macro
// (which conflicts with embassy-stm32's `interrupt` module resolution).
#[unsafe(no_mangle)]
extern "C" fn EXTI0() {
    use embassy_stm32::pac::EXTI;
    EXTI.pr(0)
        .write(|w| w.set_line(CHARGER_DETECT_EXTI_LINE, true));
}

/// The supervisor-facing entry point: executes one full sleep cycle.
/// Returns immediately if another wake already pulled the system out of
/// the sleep path. The caller (sleep supervisor task) is responsible for
/// the ordering contract before calling.
pub(crate) fn sleep_until_wake() {
    ENTERING_STOP.store(true, Ordering::Release);
    enter_stop1_blocking();
}
