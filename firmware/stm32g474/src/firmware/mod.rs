pub(crate) use bms_core::telemetry::{FrameSchedule, TelemetrySnapshot, decode_command_frame};
pub(crate) use bms_core::{BmsCommand, BmsEngine, profiles};
pub(crate) use bms_hal::{
    CellMeasurement, ContactorCommand, DeciCelsius, MeasurementFrame, Milliseconds,
};
pub(crate) use board::PeripheralRefs;
pub(crate) use core::sync::atomic::{AtomicBool, AtomicU8, AtomicU32, Ordering};
pub(crate) use defmt::info;
pub(crate) use defmt_rtt as _;
pub(crate) use embassy_executor::Spawner;
pub(crate) use embassy_stm32::gpio::Output;
pub(crate) use embassy_stm32::peripherals::FDCAN1;
pub(crate) use embassy_stm32::time::Hertz;
pub(crate) use embassy_stm32::{Config, bind_interrupts, can};
pub(crate) use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
pub(crate) use embassy_sync::channel::Channel;
pub(crate) use embassy_time::Timer;
pub(crate) use panic_probe as _;

pub(crate) mod acquisition;
pub(crate) mod board;
pub(crate) mod canbus;
pub(crate) mod contactor;
pub(crate) mod input;
pub(crate) mod nvm;
pub(crate) mod protection;
pub(crate) mod sleep;
pub(crate) mod watchdog;

pub(crate) use acquisition::*;
pub(crate) use canbus::*;
pub(crate) use contactor::*;
pub(crate) use input::*;
pub(crate) use nvm::*;
pub(crate) use protection::*;
pub(crate) use watchdog::*;

bind_interrupts!(struct Irqs {
    FDCAN1_IT0 => can::IT0InterruptHandler<FDCAN1>;
    FDCAN1_IT1 => can::IT1InterruptHandler<FDCAN1>;
});

pub(crate) static MEASUREMENTS: Channel<CriticalSectionRawMutex, MeasurementFrame, 2> =
    Channel::new();

pub(crate) static CONTACTOR_COMMANDS: Channel<CriticalSectionRawMutex, ContactorCommand, 2> =
    Channel::new();

pub(crate) static CAN_TX_JOBS: Channel<CriticalSectionRawMutex, CanJob, 8> = Channel::new();

pub(crate) static HOST_COMMANDS: Channel<CriticalSectionRawMutex, BmsCommand, 4> = Channel::new();

/// Encoded 32-byte persistence records handed from the engine task to
/// the persistence task. Capacity 2 with try_send drop policy: a newer
/// dirty event always re-triggers, so dropping a stale record only
/// loses superseded data.
pub(crate) static PERSIST_RECORDS: Channel<
    CriticalSectionRawMutex,
    [u8; bms_core::persist::RECORD_LEN],
    2,
> = Channel::new();

/// Flash-write counter for wear instrumentation. RAM-only by design:
/// persisting the counter would itself cost wear on every write, so
/// true wear analysis reads the counter over the debug probe instead.
pub(crate) static NVM_WRITE_COUNT: AtomicU32 = AtomicU32::new(0);

/// Latest engine state published by the protection task as the `PackState`
/// discriminant. Read by the sleep supervisor to observe DeepSleep entry.
pub(crate) static ENGINE_STATE: AtomicU8 = AtomicU8::new(0);

/// Set while the sleep supervisor is executing the stop-entry sequence.
/// The acquisition task pauses AFE transactions while this is set, which
/// is also what lets the AFE chain self-sleep (validated: no explicit
/// chain-sleep command exists).
pub(crate) static ENTERING_STOP: AtomicBool = AtomicBool::new(false);

/// A queued CAN transmission produced from the engine's frame schedule.
/// The extended flag selects the identifier format: telemetry uses
/// 29-bit project IDs, UDS diagnostic responses use standard 11-bit IDs
/// per ISO-TP normal-addressing convention.
pub(crate) struct CanJob {
    pub id: u32,
    pub data: [u8; 8],
    pub extended: bool,
}

/// UDS diagnostic endpoint identifiers, ISO-TP normal addressing:
/// tester requests arrive on 0x7E0, the BMS answers on 0x7E8 — the
/// conventional first-ECU pair in automotive diagnostics.
pub(crate) const UDS_RX_ID: u16 = 0x7E0;

pub(crate) const UDS_TX_ID: u32 = 0x7E8;

/// Diagnostic request frames forwarded from the CAN receive task to the
/// protection task, which owns the engine and therefore the diagnostic
/// backend. Capacity small: diagnostic traffic is transactional.
pub(crate) static DIAG_FRAMES: Channel<CriticalSectionRawMutex, CanJob, 4> = Channel::new();

/// Multi-task watchdog check-in bitmap. Each periodic task sets its bit
/// after completing a cycle; the watchdog task only feeds the independent
/// watchdog when all expected bits arrived within the window, so a wedged
/// task resets the MCU instead of failing silently.
pub(crate) static TASK_CHECKIN: AtomicU32 = AtomicU32::new(0);

pub(crate) const TASK_BIT_ACQUISITION: u32 = 1 << 0;

pub(crate) const TASK_BIT_PROTECTION: u32 = 1 << 1;

pub(crate) const TASK_BIT_CONTACTOR: u32 = 1 << 2;

pub(crate) const TASK_BIT_CAN_TX: u32 = 1 << 3;

pub(crate) const TASK_BIT_CAN_RX: u32 = 1 << 4;

pub(crate) const ALL_TASK_BITS: u32 = TASK_BIT_ACQUISITION
    | TASK_BIT_PROTECTION
    | TASK_BIT_CONTACTOR
    | TASK_BIT_CAN_TX
    | TASK_BIT_CAN_RX;

pub(crate) fn check_in(bit: u32) {
    TASK_CHECKIN.fetch_or(bit, Ordering::Relaxed);
}

#[embassy_executor::task]
async fn status_task(mut led: Option<Output<'static>>) {
    loop {
        if let Some(pin) = led.as_mut() {
            pin.set_high();
            Timer::after_millis(100).await;
            pin.set_low();
            Timer::after_millis(900).await;
        } else {
            // No LED available (real-hardware mode: SPI owns PA5).
            // The task still exists so spawn wiring is uniform.
            Timer::after_millis(1000).await;
        }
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
    // Standard-ID accept-all: UDS diagnostic requests arrive on 11-bit
    // IDs (0x7E0) — without a matching standard filter the FDCAN global
    // filter rejects them and the diagnostic endpoint is deaf.
    can_configurator.properties().set_standard_filter(
        can::filter::StandardFilterSlot::_0,
        can::filter::StandardFilter::accept_all_into_fifo0(),
    );
    can_configurator.set_bitrate(500_000);
    let can_bus = can_configurator.start(can::OperatingMode::NormalOperationMode);
    let (can_tx, can_rx, _) = can_bus.split();

    let board = board::Board::new(PeripheralRefs {
        // PA5 goes to the LED only in simulated mode; in real mode it
        // is owned by SPI1 below — see board.rs conflict note.
        #[cfg(feature = "simulated-hardware")]
        pa5: Some(p.PA5),
        #[cfg(not(feature = "simulated-hardware"))]
        pa5: None,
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

    #[cfg(feature = "simulated-hardware")]
    spawner.spawn(acquisition_task().expect("acquisition task token"));

    #[cfg(not(feature = "simulated-hardware"))]
    {
        // SPI1 for the AFE chain. PA5/PA6/PA7 = SCK/MISO/MOSI, PA4 =
        // chip select. DOCUMENTED CONFLICT RESOLUTION: PA5 is also the
        // Nucleo user LED — in real-hardware mode the SPI bus owns PA5
        // and the status LED task is compiled out; the production
        // board moves the LED (board.rs pin table note). SPI Mode 3
        // validated against the ADBMS6830B datasheet ("ADBMS6830B
        // supports SPI Mode 3 (CPHA = 1, CPOL = 1)"); 1 MHz clock is
        // conservative for direct attach — the isoSPI transceiver, if
        // present (open question 4), is a transparent bridge.
        let mut spi_config = embassy_stm32::spi::Config::default();
        spi_config.mode = embassy_stm32::spi::MODE_3;
        spi_config.frequency = Hertz(1_000_000);
        let spi_bus =
            embassy_stm32::spi::Spi::new_blocking(p.SPI1, p.PA5, p.PA7, p.PA6, spi_config);
        let cs = Output::new(
            p.PA4,
            embassy_stm32::gpio::Level::High,
            embassy_stm32::gpio::Speed::VeryHigh,
        );
        let spi = AfeSpiDevice { bus: spi_bus, cs };

        // ADC1 with maximum sampling time per channel — the HV divider
        // inputs are high-impedance (documented in real_frame).
        let adc = embassy_stm32::adc::Adc::new(p.ADC1, embassy_stm32::adc::AdcConfig::default());

        // Digital inputs. Pull choices are ASSUMPTIONS pending item 15a:
        // HVIL loop closure pulls low (pull-up input), isolation monitor
        // fault output is active-low (pull-up), contactor aux contacts
        // pull high when closed (pull-down).
        use embassy_stm32::gpio::{Input, Pull};
        let hw = AcquisitionHw {
            adc,
            current_pin: p.PA0,
            pack_pin: p.PA1,
            link_pin: p.PA2,
            hvil: Input::new(p.PB12, Pull::Up),
            isolation: Input::new(p.PB13, Pull::Up),
            fb_negative: Input::new(p.PB14, Pull::Down),
            fb_precharge: Input::new(p.PB15, Pull::Down),
            fb_main: Input::new(p.PA8, Pull::Down),
        };
        spawner.spawn(
            acquisition_task(AcquisitionTaskArgs { spi, hw }).expect("acquisition task token"),
        );
    }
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
