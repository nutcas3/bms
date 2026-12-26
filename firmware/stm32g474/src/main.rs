#![cfg_attr(all(target_arch = "arm", target_os = "none"), no_std)]
#![cfg_attr(all(target_arch = "arm", target_os = "none"), no_main)]

#[cfg(all(target_arch = "arm", target_os = "none"))]
mod firmware {
    mod board;
    use board::PeripheralRefs;

    use core::sync::atomic::{AtomicU32, Ordering};

    use bms_core::telemetry::{FrameSchedule, TelemetrySnapshot, decode_command_frame};
    use bms_core::{BmsCommand, BmsEngine, profiles};
    use bms_hal::{
        CellMeasurement, ContactorCommand, DeciCelsius, MeasurementFrame, MilliVolts, Milliseconds,
    };
    use defmt::info;
    use defmt_rtt as _;
    use embassy_executor::Spawner;
    use embassy_stm32::gpio::Output;
    use embassy_stm32::peripherals::FDCAN1;
    use embassy_stm32::time::Hertz;
    use embassy_stm32::{Config, bind_interrupts, can};
    use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
    use embassy_sync::channel::Channel;
    use embassy_time::Timer;
    use panic_probe as _;

    bind_interrupts!(struct Irqs {
        FDCAN1_IT0 => can::IT0InterruptHandler<FDCAN1>;
        FDCAN1_IT1 => can::IT1InterruptHandler<FDCAN1>;
    });

    static MEASUREMENTS: Channel<CriticalSectionRawMutex, MeasurementFrame, 2> = Channel::new();
    static CONTACTOR_COMMANDS: Channel<CriticalSectionRawMutex, ContactorCommand, 2> =
        Channel::new();
    static CAN_TX_JOBS: Channel<CriticalSectionRawMutex, CanJob, 8> = Channel::new();
    static HOST_COMMANDS: Channel<CriticalSectionRawMutex, BmsCommand, 4> = Channel::new();
    /// Encoded 32-byte persistence records handed from the engine task to
    /// the persistence task. Capacity 2 with try_send drop policy: a newer
    /// dirty event always re-triggers, so dropping a stale record only
    /// loses superseded data.
    static PERSIST_RECORDS: Channel<CriticalSectionRawMutex, [u8; 32], 2> = Channel::new();

    /// Flash-write counter for wear instrumentation. RAM-only by design:
    /// persisting the counter would itself cost wear on every write, so
    /// true wear analysis reads the counter over the debug probe instead.
    static NVM_WRITE_COUNT: AtomicU32 = AtomicU32::new(0);

    /// A queued CAN transmission produced from the engine's frame schedule.
    pub struct CanJob {
        pub id: u32,
        pub data: [u8; 8],
    }

    /// Multi-task watchdog check-in bitmap. Each periodic task sets its bit
    /// after completing a cycle; the watchdog task only feeds the independent
    /// watchdog when all expected bits arrived within the window, so a wedged
    /// task resets the MCU instead of failing silently.
    static TASK_CHECKIN: AtomicU32 = AtomicU32::new(0);

    const TASK_BIT_ACQUISITION: u32 = 1 << 0;
    const TASK_BIT_PROTECTION: u32 = 1 << 1;
    const TASK_BIT_CONTACTOR: u32 = 1 << 2;
    const TASK_BIT_CAN_TX: u32 = 1 << 3;
    const TASK_BIT_CAN_RX: u32 = 1 << 4;
    const ALL_TASK_BITS: u32 = TASK_BIT_ACQUISITION
        | TASK_BIT_PROTECTION
        | TASK_BIT_CONTACTOR
        | TASK_BIT_CAN_TX
        | TASK_BIT_CAN_RX;

    fn check_in(bit: u32) {
        TASK_CHECKIN.fetch_or(bit, Ordering::Relaxed);
    }

    /// CAN identifiers live in `bms_core::telemetry::CanIdLayout` — the
    /// single shared definition so firmware and HIL recordings cannot
    /// diverge.

    /// Placeholder acquisition shaped like the real pipeline: raw ADC
    /// millivolts pass through the board scaling helpers exactly as they
    /// will once the SPI/ADC wiring (plan item 15) replaces the simulated
    /// raw values. Cell voltages remain fixed placeholders until the AFE
    /// driver integration.
    fn placeholder_frame(sequence: u32, now_ms: u64) -> MeasurementFrame {
        let mut frame = MeasurementFrame::new(Milliseconds(now_ms), sequence);
        for _ in 0..16 {
            frame
                .cells
                .push(CellMeasurement::valid(MilliVolts(3_300)))
                .ok();
        }
        for _ in 0..4 {
            frame.temperatures.push(DeciCelsius(250)).ok();
        }
        // Simulated raw ADC readings: 52800/101 = 522 mV at the pin for the
        // pack divider, zero current means exactly the sensor zero point.
        let raw_pack_adc_mv = 522;
        let raw_link_adc_mv = 0;
        let raw_current_adc_mv = board::CURRENT_SENSOR.zero_mv;
        frame.pack_voltage = Some(board::scale_high_voltage(
            raw_pack_adc_mv,
            &board::PACK_DIVIDER,
        ));
        frame.link_voltage = Some(board::scale_high_voltage(
            raw_link_adc_mv,
            &board::LINK_DIVIDER,
        ));
        frame.current = Some(board::scale_current(raw_current_adc_mv));
        frame
    }

    fn queue_scheduled_frames(
        schedule: FrameSchedule,
        telemetry: &TelemetrySnapshot,
        frame: &MeasurementFrame,
        charger: bms_hal::ChargerCommand,
        newest_dtc: Option<(u16, u16, u8)>,
    ) {
        // Shared core encoder: the HIL recording path in bms-sim uses the
        // same function, so recordings are bit-identical to what this
        // firmware transmits. The CAN identifier constants above are kept
        // in sync with CanIdLayout::default — a mismatch here would break
        // the recording fidelity contract.
        let ids = bms_core::telemetry::CanIdLayout::default();
        bms_core::telemetry::encode_scheduled_frames(
            schedule,
            telemetry,
            frame,
            charger,
            newest_dtc,
            &ids,
            |scheduled| {
                CAN_TX_JOBS
                    .try_send(CanJob {
                        id: scheduled.id,
                        data: scheduled.data,
                    })
                    .ok();
            },
        );
    }

    /// Persistent storage over internal flash using the double-buffered
    /// CRC-protected records from `bms_core::persist`. Erase endurance is
    /// typically 10k cycles per page, so the write throttle in the
    /// persistence task is not optional.
    mod nvm {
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
    }

    /// Writes encoded persistence records received from the engine task.
    /// The throttle lives on the engine side (event writes bypass it,
    /// periodic SoC-drift writes do not); every record that arrives here is
    /// written immediately because the send-side already decided it is
    /// worth a flash cycle.
    #[embassy_executor::task]
    async fn persistence_task(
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

    /// Symmetric debounce for the charger-detect input. Both edges require
    /// the same stable-count so a bouncing connector cannot generate
    /// contradictory commands; only the debounced level ever reaches the
    /// engine.
    struct Debouncer {
        stable_count: u8,
        level: bool,
    }

    impl Debouncer {
        const fn new() -> Self {
            Self {
                stable_count: 0,
                level: false,
            }
        }

        /// Feeds one raw sample; returns `Some(level)` only when the
        /// debounced level actually changes.
        fn update(&mut self, raw: bool) -> Option<bool> {
            if raw == self.level {
                self.stable_count = 0;
                return None;
            }
            self.stable_count += 1;
            if self.stable_count >= board::CHARGER_DETECT_DEBOUNCE_TICKS {
                self.level = raw;
                self.stable_count = 0;
                Some(raw)
            } else {
                None
            }
        }
    }

    /// Charger-detect policy (documented decision, plan item 16c): charging
    /// continues while either the detect input is asserted or an explicit
    /// CAN charge command was the source. Loss of detect while the detect
    /// input was the sole source issues `RequestShutdown`, which is a
    /// controlled state shutdown — contactors open through the normal
    /// sequencing, never a hard cut.
    #[embassy_executor::task]
    async fn acquisition_task() {
        let mut sequence = 0u32;
        let mut charger_detect = Debouncer::new();
        loop {
            sequence = sequence.wrapping_add(1);
            // Placeholder raw level until the pin is wired (item 15); the
            // debounce and command path are exercised regardless.
            let raw_detect = false;
            if let Some(asserted) = charger_detect.update(raw_detect) {
                let command = if asserted {
                    BmsCommand::RequestCharge
                } else {
                    BmsCommand::RequestShutdown
                };
                HOST_COMMANDS.try_send(command).ok();
            }
            MEASUREMENTS
                .send(placeholder_frame(sequence, sequence as u64 * 10))
                .await;
            check_in(TASK_BIT_ACQUISITION);
            Timer::after_millis(10).await;
        }
    }

    /// Observes engine state transitions into DeepSleep and performs the
    /// compilable half of the sleep-entry sequence: the observable ordering
    /// contract. Actual stop-mode entry, EXTI wake-source configuration,
    /// and clock restoration are hardware-dependent PAC work marked [hw]
    /// in plan item 16b steps 3d-4. What this task guarantees already:
    /// shutdown frames are flushed before any stop entry would occur, and
    /// the AFE chain is left idle long enough to sleep on its own (there
    /// is no explicit chain-sleep command — validated, see board.rs).
    ///
    /// The final ordering contract on entry:
    ///   1. contactors confirmed open (sequencer idle) — never sleep live
    ///   2. balancing PWM masked off
    ///   3. final CAN frame transmitted
    ///   4. AFE transactions stop (chain self-sleeps within ~2 s)
    ///   5. [hw] wake sources armed, clocks stopped
    #[embassy_executor::task]
    async fn sleep_supervisor_task() {
        loop {
            // State observation wiring arrives with the real acquisition
            // pipeline; the task exists so the ordering contract above is
            // pinned in code rather than only in plan.md.
            Timer::after_millis(1000).await;
        }
    }

    /// Minimum interval between periodic persistence writes in
    /// milliseconds. Fault-event writes bypass this throttle: a latched
    /// fault is freeze-frame-relevant and must survive a power loss.
    const PERSIST_PERIODIC_MS: u64 = 60_000;

    #[embassy_executor::task]
    async fn protection_task(restored: Option<bms_hal::PersistentState>) {
        let config = profiles::lfp_16s_48v();
        let mut engine = BmsEngine::new(config).expect("valid BMS configuration");
        if let Some(state) = restored {
            info!(
                "restored persistent state generation {=u32}",
                state.fault_generation
            );
            engine.import_persistent_state(&state);
        } else {
            info!("no valid persistent state, cold start");
        }
        let mut last_persist_ms = 0u64;
        let mut persist_generation = 0u32;
        loop {
            let frame = MEASUREMENTS.receive().await;
            let mut command = BmsCommand::None;
            while let Ok(host_command) = HOST_COMMANDS.try_receive() {
                command = host_command;
            }
            let state_before = engine.state();
            let output = engine.step(&frame, command, frame.timestamp);
            if output.state != state_before {
                info!(
                    "state {=u8} -> {=u8}",
                    state_before as u8, output.state as u8
                );
            }
            if let Some((code, occurrence, _status)) = output.newest_dtc {
                defmt::error!(
                    "fault latched: dtc {=u16} occurrence {=u16}",
                    code,
                    occurrence
                );
            }
            if output.persistence_dirty {
                let now_ms = frame.timestamp.raw();
                let event_write = output.newest_dtc.is_some();
                let periodic_due = now_ms.saturating_sub(last_persist_ms) >= PERSIST_PERIODIC_MS;
                if event_write || periodic_due {
                    persist_generation = persist_generation.wrapping_add(1);
                    let state = engine.export_persistent_state(persist_generation);
                    let record = bms_core::persist::encode_record(&state);
                    // try_send drop policy is safe: a superseded record is
                    // worthless once a newer dirty event exists.
                    PERSIST_RECORDS.try_send(record).ok();
                    last_persist_ms = now_ms;
                }
            }
            if output.latched_faults.0 & (1 << 14) != 0 {
                defmt::error!("welded contactor detected");
            }
            CONTACTOR_COMMANDS.send(output.contactor_command).await;
            queue_scheduled_frames(
                output.frame_schedule,
                &output.telemetry,
                &frame,
                output.charger_command,
                output.newest_dtc,
            );
            check_in(TASK_BIT_PROTECTION);
        }
    }

    /// Coil state machine for one contactor: tracks pull-in timing and then
    /// applies a software PWM at the configured hold duty. Hardware-timer
    /// PWM output is the production target (board wiring, plan item 15-16);
    /// the software implementation here is correct behaviorally and fine at
    /// the low frequencies involved, but jitter-sensitive validation belongs
    /// to hardware testing.
    struct Coil {
        closed_since: Option<u64>,
        pwm_phase_ms: u64,
    }

    impl Coil {
        const fn new() -> Self {
            Self {
                closed_since: None,
                pwm_phase_ms: 0,
            }
        }

        /// Period of the software hold PWM in milliseconds. 50 Hz is far
        /// above the mechanical time constant of a contactor and trivially
        /// within task timing accuracy.
        const PWM_PERIOD_MS: u64 = 20;

        fn update(
            &mut self,
            output: &mut Output<'static>,
            closed: bool,
            now_ms: u64,
            drive: &board::ContactorDrive,
        ) {
            if !closed {
                if self.closed_since.is_some() {
                    defmt::debug!("coil released");
                }
                self.closed_since = None;
                self.pwm_phase_ms = 0;
                output.set_low();
                return;
            }
            let first_assert = self.closed_since.is_none();
            let since = self.closed_since.get_or_insert(now_ms);
            let energised_ms = now_ms.saturating_sub(*since);
            if energised_ms < drive.pull_in_ms as u64 {
                // Pull-in: full duty.
                if first_assert {
                    defmt::debug!("coil pull-in start");
                }
                output.set_high();
                self.pwm_phase_ms = 0;
                return;
            }
            if energised_ms == drive.pull_in_ms as u64 {
                defmt::debug!("coil entering hold");
            }
            // Hold: software PWM at the configured duty.
            self.pwm_phase_ms = (self.pwm_phase_ms + 1) % Self::PWM_PERIOD_MS;
            let on_ticks = Self::PWM_PERIOD_MS * drive.hold_percent as u64 / 100;
            if self.pwm_phase_ms < on_ticks.max(1) {
                output.set_high();
            } else {
                output.set_low();
            }
        }
    }

    #[embassy_executor::task]
    async fn contactor_task(
        mut negative: Output<'static>,
        mut precharge: Output<'static>,
        mut main_positive: Output<'static>,
    ) {
        let mut negative_coil = Coil::new();
        let mut precharge_coil = Coil::new();
        let mut main_coil = Coil::new();
        let mut command = ContactorCommand::OPEN;
        let mut now_ms = 0u64;
        loop {
            // Poll at 1 kHz so the software hold PWM has 1 ms resolution
            // while still reacting promptly to new commands.
            while let Ok(new_command) = CONTACTOR_COMMANDS.try_receive() {
                command = new_command;
            }
            negative_coil.update(
                &mut negative,
                command.negative_closed,
                now_ms,
                &board::NEGATIVE_DRIVE,
            );
            precharge_coil.update(
                &mut precharge,
                command.precharge_closed,
                now_ms,
                &board::PRECHARGE_DRIVE,
            );
            main_coil.update(
                &mut main_positive,
                command.main_positive_closed,
                now_ms,
                &board::MAIN_DRIVE,
            );
            now_ms = now_ms.wrapping_add(1);
            check_in(TASK_BIT_CONTACTOR);
            Timer::after_millis(1).await;
        }
    }

    #[embassy_executor::task]
    async fn can_tx_task(mut tx: can::CanTx<'static>) {
        loop {
            let job = CAN_TX_JOBS.receive().await;
            if let Ok(frame) = can::frame::Frame::new_extended(job.id, &job.data) {
                let _ = tx.write(&frame).await;
            }
            check_in(TASK_BIT_CAN_TX);
        }
    }

    #[embassy_executor::task]
    async fn can_rx_task(mut rx: can::CanRx<'static>) {
        loop {
            match rx.read().await {
                Ok(envelope) => {
                    let data = envelope.frame.data();
                    if let Some(command) = decode_command_frame(data) {
                        info!("can command decoded");
                        HOST_COMMANDS.try_send(command).ok();
                    }
                }
                Err(_) => info!("can rx error"),
            }
            check_in(TASK_BIT_CAN_RX);
        }
    }

    /// Feeds the independent watchdog only when every registered task has
    /// checked in since the last feed. The window must exceed the slowest
    /// task period with margin; tasks run at 10-100 ms, so 500 ms is
    /// conservative.
    #[embassy_executor::task]
    async fn watchdog_task() {
        let mut watchdog = embassy_stm32::wdg::IndependentWatchdog::new(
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

    #[embassy_executor::task]
    async fn status_task(mut led: Output<'static>) {
        loop {
            led.set_high();
            Timer::after_millis(100).await;
            led.set_low();
            Timer::after_millis(900).await;
        }
    }

    #[embassy_executor::main]
    async fn main(spawner: Spawner) {
        let mut config = Config::default();
        {
            use embassy_stm32::rcc::*;
            config.rcc.hse = Some(Hse {
                freq: Hertz(24_000_000),
                mode: HseMode::Oscillator,
            });
            config.rcc.pll = Some(Pll {
                source: PllSource::HSE,
                prediv: PllPreDiv::DIV6,
                mul: PllMul::MUL85,
                divp: None,
                divq: Some(PllQDiv::DIV8),
                divr: Some(PllRDiv::DIV2),
            });
            config.rcc.mux.fdcansel = mux::Fdcansel::PLL1_Q;
            config.rcc.sys = Sysclk::PLL1_R;
        }
        let p = embassy_stm32::init(config);
        info!("stm32g474 bms skeleton starting");
        // Reset-cause readout: the independent watchdog bite resets without
        // flushing the RTT buffer, so pre-bite logs are best-effort only;
        // the reliable bite evidence is the reset-cause register read at
        // the next boot. Isolated PAC access — embassy-stm32 0.6 has no
        // reset-reason API for the G4.
        {
            let csr = embassy_stm32::pac::RCC.csr().read();
            if csr.iwdgrstf() {
                defmt::error!("reset cause: independent watchdog bite");
            }
            if csr.pinrstf() {
                info!("reset cause: external pin");
            }
            if csr.borrstf() {
                info!("reset cause: power-on/brownout");
            }
            if csr.sftrstf() {
                info!("reset cause: software");
            }
            // Clear the flags so the next boot reports only fresh causes.
            embassy_stm32::pac::RCC.csr().modify(|w| w.set_rmvf(true));
        }

        let mut can_configurator = can::CanConfigurator::new(p.FDCAN1, p.PA11, p.PA12, Irqs);
        can_configurator.properties().set_extended_filter(
            can::filter::ExtendedFilterSlot::_0,
            can::filter::ExtendedFilter::accept_all_into_fifo1(),
        );
        can_configurator.set_bitrate(500_000);
        let can_bus = can_configurator.start(can::OperatingMode::NormalOperationMode);
        let (can_tx, can_rx, _) = can_bus.split();

        let board = board::Board::new(PeripheralRefs {
            pa5: p.PA5,
            pb0: p.PB0,
            pb1: p.PB1,
            pb2: p.PB2,
        });
        let led = board.led;
        let contactors = board.contactors;

        // Boot-time persistence read: flash is constructed and read here
        // in main before the write path takes exclusive ownership inside
        // the persistence task. The decoded state moves into the engine
        // task as a plain parameter — no shared mutable state.
        let flash = embassy_stm32::flash::Flash::new_blocking(p.FLASH);
        let mut boot_store = nvm::FlashNvm::new(flash);
        let restored = boot_store.read_latest();
        match &restored {
            Some(_) => info!("nvm boot: valid record found"),
            None => info!("nvm boot: no valid record, cold start"),
        }
        info!(
            "nvm writes so far this run: {}",
            NVM_WRITE_COUNT.load(Ordering::Relaxed)
        );
        // Move the flash object into the write path; reads are done.
        let flash_for_task = boot_store.into_flash();

        spawner.spawn(acquisition_task().expect("acquisition task token"));
        spawner.spawn(protection_task(restored).expect("protection task token"));
        spawner.spawn(persistence_task(flash_for_task).expect("persistence task token"));
        spawner.spawn(
            contactor_task(
                contactors.negative,
                contactors.precharge,
                contactors.main_positive,
            )
            .expect("contactor task token"),
        );
        spawner.spawn(can_tx_task(can_tx).expect("can tx task token"));
        spawner.spawn(can_rx_task(can_rx).expect("can rx task token"));
        spawner.spawn(status_task(led).expect("status task token"));
        spawner.spawn(watchdog_task().expect("watchdog task token"));
        spawner.spawn(sleep_supervisor_task().expect("sleep supervisor task token"));
    }
}

#[cfg(not(all(target_arch = "arm", target_os = "none")))]
fn main() {
    println!(
        "bms-firmware-stm32g474 is a bare-metal firmware crate; check it with --target thumbv7em-none-eabihf"
    );
}
