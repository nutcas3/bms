#![cfg_attr(all(target_arch = "arm", target_os = "none"), no_std)]
#![cfg_attr(all(target_arch = "arm", target_os = "none"), no_main)]

#[cfg(all(target_arch = "arm", target_os = "none"))]
mod firmware {
    mod board;
    use board::PeripheralRefs;

    use core::sync::atomic::{AtomicU32, Ordering};

    use bms_core::telemetry::{
        FrameSchedule, TelemetrySnapshot, decode_command_frame, encode_cell_frame,
        encode_fast_frame, encode_slow_frame,
    };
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

    /// Base CAN identifiers; a future board configuration crate should own these.
    const CAN_ID_FAST: u32 = 0xB000;
    const CAN_ID_SLOW: u32 = 0xB001;
    const CAN_ID_CELL_BASE: u32 = 0xB100;
    const CAN_ID_CHARGER: u32 = 0x1806_E5F4;
    const CAN_ID_DTC: u32 = 0xB040;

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
        if schedule.fast {
            CAN_TX_JOBS
                .try_send(CanJob {
                    id: CAN_ID_FAST,
                    data: encode_fast_frame(telemetry),
                })
                .ok();
            if charger.enabled {
                CAN_TX_JOBS
                    .try_send(CanJob {
                        id: CAN_ID_CHARGER,
                        data: bms_core::telemetry::charger_command_frame(charger),
                    })
                    .ok();
            }
        }
        if schedule.slow {
            CAN_TX_JOBS
                .try_send(CanJob {
                    id: CAN_ID_SLOW,
                    data: encode_slow_frame(telemetry),
                })
                .ok();
        }
        if schedule.dtc
            && let Some((code, occurrence, status)) = newest_dtc
        {
            CAN_TX_JOBS
                .try_send(CanJob {
                    id: CAN_ID_DTC,
                    data: bms_core::telemetry::encode_dtc_frame(code, occurrence, status),
                })
                .ok();
        }
        if let Some(cell_index) = schedule.cell_index
            && let Some(cell) = frame.cells.get(cell_index as usize)
        {
            let temp = frame
                .temperatures
                .get(cell_index as usize)
                .map(|t| t.raw())
                .unwrap_or(0);
            CAN_TX_JOBS
                .try_send(CanJob {
                    id: CAN_ID_CELL_BASE + cell_index as u32,
                    data: encode_cell_frame(cell_index, cell.voltage, temp, 0),
                })
                .ok();
        }
    }

    /// Persistent storage over internal flash using the double-buffered
    /// CRC-protected records from `bms_core::persist`.
    ///
    /// ASSUMPTIONS — must be validated against the exact part before use:
    /// the STM32G474RE in single-bank mode has 4 KiB pages; the last two
    /// pages are reserved here. Erase endurance is typically 10k cycles, so
    /// the write throttle in the persistence task is not optional.
    // Intentionally not yet instantiated: the flash peripheral hand-off is
    // wired when the board module lands (plan item 15). The implementation is
    // compile-checked here so API drift is caught early.
    #[allow(dead_code)]
    mod nvm {
        use bms_core::persist::{RECORD_LEN, encode_record, select_newest};
        use bms_hal::{NonVolatileStore, PersistentState};
        use embassy_stm32::flash::{Blocking, Error as FlashError, Flash};

        /// STM32G474RE flash size is 512 KiB; in single-bank mode pages are
        /// 2 KiB per the reference manual flash organization. VALIDATE.
        pub const PAGE_SIZE: usize = 2048;
        pub const FLASH_BASE: u32 = 0x0800_0000;
        pub const SLOT_A_OFFSET: u32 = 512 * 1024 - 2 * PAGE_SIZE as u32;
        pub const SLOT_B_OFFSET: u32 = 512 * 1024 - PAGE_SIZE as u32;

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
                // Blocking flash reads are simple memory accesses through the
                // embassy API; failures leave the buffer zeroed, which decodes
                // as a blank slot and is therefore safe.
                if self
                    .flash
                    .blocking_read(FLASH_BASE + offset, &mut buffer)
                    .is_err()
                {
                    buffer = [0u8; RECORD_LEN];
                }
                *out = buffer;
            }
        }

        impl NonVolatileStore for FlashNvm {
            type Error = FlashError;

            fn load(&mut self) -> Result<PersistentState, Self::Error> {
                let mut a = [0u8; RECORD_LEN];
                let mut b = [0u8; RECORD_LEN];
                self.read_slot(SLOT_A_OFFSET, &mut a);
                self.read_slot(SLOT_B_OFFSET, &mut b);
                Ok(select_newest(&a, &b).unwrap_or_default())
            }

            fn store(&mut self, state: &PersistentState) -> Result<(), Self::Error> {
                self.generation = self.generation.wrapping_add(1);
                let mut stamped = state.clone();
                stamped.fault_generation = self.generation;
                let record = encode_record(&stamped);
                let offset = if self.write_to_b {
                    SLOT_B_OFFSET
                } else {
                    SLOT_A_OFFSET
                };
                // Erase before write; a power loss between the two leaves the
                // other slot valid, which is the point of the double buffer.
                self.flash
                    .blocking_erase(FLASH_BASE + offset, FLASH_BASE + offset + PAGE_SIZE as u32)?;
                self.flash.blocking_write(FLASH_BASE + offset, &record)?;
                self.write_to_b = !self.write_to_b;
                Ok(())
            }
        }
    }

    /// Watches the engine's persistence-dirty signal and writes snapshots to
    /// flash. Writes are throttled to at most one per minute during normal
    /// operation because flash endurance is finite; a newly latched fault is
    /// written immediately as a freeze-frame-relevant event.
    #[embassy_executor::task]
    async fn persistence_task() {
        // NOTE: flash peripheral hand-off into this task requires the
        // peripheral to be passed at spawn time; wiring is completed when the
        // board module lands (item 15). The task body is intentionally
        // minimal until then and documented in plan.md.
        loop {
            Timer::after_millis(60_000).await;
        }
    }

    #[embassy_executor::task]
    async fn acquisition_task() {
        let mut sequence = 0u32;
        loop {
            sequence = sequence.wrapping_add(1);
            MEASUREMENTS
                .send(placeholder_frame(sequence, sequence as u64 * 10))
                .await;
            check_in(TASK_BIT_ACQUISITION);
            Timer::after_millis(10).await;
        }
    }

    #[embassy_executor::task]
    async fn protection_task() {
        let config = profiles::lfp_16s_48v();
        let mut engine = BmsEngine::new(config).expect("valid BMS configuration");
        loop {
            let frame = MEASUREMENTS.receive().await;
            let mut command = BmsCommand::None;
            while let Ok(host_command) = HOST_COMMANDS.try_receive() {
                command = host_command;
            }
            let output = engine.step(&frame, command, frame.timestamp);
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
                self.closed_since = None;
                self.pwm_phase_ms = 0;
                output.set_low();
                return;
            }
            let since = self.closed_since.get_or_insert(now_ms);
            let energised_ms = now_ms.saturating_sub(*since);
            if energised_ms < drive.pull_in_ms as u64 {
                // Pull-in: full duty.
                output.set_high();
                self.pwm_phase_ms = 0;
                return;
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

        spawner.spawn(acquisition_task().expect("acquisition task token"));
        spawner.spawn(protection_task().expect("protection task token"));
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
    }
}

#[cfg(not(all(target_arch = "arm", target_os = "none")))]
fn main() {
    println!(
        "bms-firmware-stm32g474 is a bare-metal firmware crate; check it with --target thumbv7em-none-eabihf"
    );
}
