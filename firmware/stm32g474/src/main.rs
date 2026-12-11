#![cfg_attr(all(target_arch = "arm", target_os = "none"), no_std)]
#![cfg_attr(all(target_arch = "arm", target_os = "none"), no_main)]

#[cfg(all(target_arch = "arm", target_os = "none"))]
use defmt::info;
#[cfg(all(target_arch = "arm", target_os = "none"))]
use defmt_rtt as _;
#[cfg(all(target_arch = "arm", target_os = "none"))]
use panic_probe as _;

#[cfg(all(target_arch = "arm", target_os = "none"))]
use bms_core::telemetry::encode_fast_frame;
#[cfg(all(target_arch = "arm", target_os = "none"))]
use bms_core::{BmsCommand, BmsEngine, profiles};
#[cfg(all(target_arch = "arm", target_os = "none"))]
use bms_hal::{
    CellMeasurement, ContactorCommand, DeciCelsius, MeasurementFrame, MilliAmps, MilliVolts,
    Milliseconds,
};
#[cfg(all(target_arch = "arm", target_os = "none"))]
use embassy_executor::Spawner;
#[cfg(all(target_arch = "arm", target_os = "none"))]
use embassy_stm32::gpio::{Level, Output, Speed};
#[cfg(all(target_arch = "arm", target_os = "none"))]
use embassy_stm32::peripherals::FDCAN1;
#[cfg(all(target_arch = "arm", target_os = "none"))]
use embassy_stm32::time::Hertz;
#[cfg(all(target_arch = "arm", target_os = "none"))]
use embassy_stm32::{Config, bind_interrupts, can};
#[cfg(all(target_arch = "arm", target_os = "none"))]
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
#[cfg(all(target_arch = "arm", target_os = "none"))]
use embassy_sync::channel::Channel;
#[cfg(all(target_arch = "arm", target_os = "none"))]
use embassy_time::Timer;

#[cfg(all(target_arch = "arm", target_os = "none"))]
bind_interrupts!(struct Irqs {
    FDCAN1_IT0 => can::IT0InterruptHandler<FDCAN1>;
    FDCAN1_IT1 => can::IT1InterruptHandler<FDCAN1>;
});

#[cfg(all(target_arch = "arm", target_os = "none"))]
static MEASUREMENTS: Channel<CriticalSectionRawMutex, MeasurementFrame, 2> = Channel::new();
#[cfg(all(target_arch = "arm", target_os = "none"))]
static CONTACTOR_COMMANDS: Channel<CriticalSectionRawMutex, ContactorCommand, 2> = Channel::new();
#[cfg(all(target_arch = "arm", target_os = "none"))]
static TELEMETRY: Channel<CriticalSectionRawMutex, bms_core::telemetry::TelemetrySnapshot, 2> =
    Channel::new();

#[cfg(all(target_arch = "arm", target_os = "none"))]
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

#[cfg(all(target_arch = "arm", target_os = "none"))]
#[embassy_executor::task]
async fn acquisition_task() {
    let mut sequence = 0u32;
    loop {
        sequence = sequence.wrapping_add(1);
        MEASUREMENTS
            .send(placeholder_frame(sequence, sequence as u64 * 10))
            .await;
        Timer::after_millis(10).await;
    }
}

#[cfg(all(target_arch = "arm", target_os = "none"))]
#[embassy_executor::task]
async fn protection_task() {
    let config = profiles::lfp_16s_48v();
    let mut engine = BmsEngine::new(config).expect("valid BMS configuration");
    loop {
        let frame = MEASUREMENTS.receive().await;
        let output = engine.step(&frame, BmsCommand::None, frame.timestamp);
        CONTACTOR_COMMANDS.send(output.contactor_command).await;
        TELEMETRY.send(output.telemetry).await;
    }
}

#[cfg(all(target_arch = "arm", target_os = "none"))]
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
    }
}

#[cfg(all(target_arch = "arm", target_os = "none"))]
#[embassy_executor::task]
async fn can_tx_task(mut tx: can::CanTx<'static>) {
    loop {
        let telemetry = TELEMETRY.receive().await;
        let data = encode_fast_frame(&telemetry);
        if let Ok(frame) = can::frame::Frame::new_extended(0xB000, &data) {
            let _ = tx.write(&frame).await;
        }
    }
}

#[cfg(all(target_arch = "arm", target_os = "none"))]
#[embassy_executor::task]
async fn can_rx_task(mut rx: can::CanRx<'static>) {
    loop {
        match rx.read().await {
            Ok(envelope) => info!("can rx len={}", envelope.frame.header().len()),
            Err(_) => info!("can rx error"),
        }
    }
}

#[cfg(all(target_arch = "arm", target_os = "none"))]
#[embassy_executor::task]
async fn status_task(mut led: Output<'static>) {
    loop {
        led.set_high();
        Timer::after_millis(100).await;
        led.set_low();
        Timer::after_millis(900).await;
    }
}

#[cfg(all(target_arch = "arm", target_os = "none"))]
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
    spawner
        .spawn(contactor_task(negative, precharge, main_positive).expect("contactor task token"));
    spawner.spawn(can_tx_task(can_tx).expect("can tx task token"));
    spawner.spawn(can_rx_task(can_rx).expect("can rx task token"));
    spawner.spawn(status_task(led).expect("status task token"));
}

#[cfg(not(all(target_arch = "arm", target_os = "none")))]
fn main() {
    println!(
        "bms-firmware-stm32g474 is a bare-metal firmware crate; check it with --target thumbv7em-none-eabihf"
    );
}
