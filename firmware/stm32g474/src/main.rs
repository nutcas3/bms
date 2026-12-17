#![cfg_attr(all(target_arch = "arm", target_os = "none"), no_std)]
#![cfg_attr(all(target_arch = "arm", target_os = "none"), no_main)]

#[cfg(all(target_arch = "arm", target_os = "none"))]
mod firmware {
    use core::sync::atomic::{AtomicU32, Ordering};

    use bms_core::telemetry::{
        FrameSchedule, TelemetrySnapshot, decode_command_frame, encode_cell_frame,
        encode_fast_frame, encode_slow_frame,
    };
    use bms_core::{BmsCommand, BmsEngine, profiles};
    use bms_hal::{
        CellMeasurement, ContactorCommand, DeciCelsius, MeasurementFrame, MilliAmps, MilliVolts,
        Milliseconds,
    };
    use defmt::info;
    use defmt_rtt as _;
    use embassy_executor::Spawner;
    use embassy_stm32::gpio::{Level, Output, Speed};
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
        frame.pack_voltage = Some(MilliVolts(52_800));
        frame.link_voltage = Some(MilliVolts(0));
        frame.current = Some(MilliAmps(0));
        frame
    }

    fn queue_scheduled_frames(
        schedule: FrameSchedule,
        telemetry: &TelemetrySnapshot,
        frame: &MeasurementFrame,
        charger: bms_hal::ChargerCommand,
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
            );
            check_in(TASK_BIT_PROTECTION);
        }
    }

    #[embassy_executor::task]
    async fn contactor_task(
        mut negative: Output<'static>,
        mut precharge: Output<'static>,
        mut main_positive: Output<'static>,
    ) {
        loop {
            let command = CONTACTOR_COMMANDS.receive().await;
            if command.negative_closed {
                negative.set_high();
            } else {
                negative.set_low();
            }
            if command.precharge_closed {
                precharge.set_high();
            } else {
                precharge.set_low();
            }
            if command.main_positive_closed {
                main_positive.set_high();
            } else {
                main_positive.set_low();
            }
            check_in(TASK_BIT_CONTACTOR);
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

        let led = Output::new(p.PA5, Level::Low, Speed::Low);
        let negative = Output::new(p.PB0, Level::Low, Speed::Low);
        let precharge = Output::new(p.PB1, Level::Low, Speed::Low);
        let main_positive = Output::new(p.PB2, Level::Low, Speed::Low);

        spawner.spawn(acquisition_task().expect("acquisition task token"));
        spawner.spawn(protection_task().expect("protection task token"));
        spawner.spawn(
            contactor_task(negative, precharge, main_positive).expect("contactor task token"),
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
