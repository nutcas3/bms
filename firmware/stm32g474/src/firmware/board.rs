//! Board-specific pin and peripheral assignments for the STM32G474RE BMS.
//!
//! IMPORTANT: these are PROPOSED DEFAULTS, not a confirmed production pinout.
//! Every entry must be checked against the actual board schematic before
//! first power-up; see plan.md item 15. When the real pinout is confirmed,
//! this file is the only place that should need changes.
//!
//! | Function              | Pin/peripheral | Notes                                        |
//! |-----------------------|----------------|----------------------------------------------|
//! | Status LED            | PA5            | Nucleo user LED                              |
//! | FDCAN1 TX/RX          | PA12/PA11      | 500 kbit/s, extended frames                  |
//! | Contactor negative    | PB0            | low-side driver enable                       |
//! | Contactor precharge   | PB1            | precharge resistor path                      |
//! | Contactor main pos    | PB2            | main positive contactor                      |
//! | AFE SPI               | SPI1 PA5-PA7*  | PA5 conflicts with LED - see note below      |
//! | AFE chip select       | PA4            | isoSPI bridge or direct SPI                  |
//! | Current sense ADC     | ADC1_IN1 (PA0) | ratiometric Hall sensor 0.5-4.5 V            |
//! | Pack voltage ADC      | ADC1_IN2 (PA1) | HV divider, ratio in board config            |
//! | Link voltage ADC      | ADC1_IN3 (PA2) | HV divider after contactors                  |
//! | HVIL input            | PB12           | digital loop status                          |
//! | Isolation monitor     | PB13           | digital fault output of IMD                  |
//! | Contactor aux feedback| PB14/PB15/PA8  | negative/precharge/main aux contacts         |
//!
//! *PA5 is the Nucleo LED; on a production board the LED moves or SPI1 uses
//! alternate pins. This conflict is documented rather than resolved because
//! the target hardware is not yet confirmed.

use embassy_stm32::Peri;
use embassy_stm32::gpio::{Level, Output, Speed};
use embassy_stm32::peripherals;

/// GPIO outputs driving the three contactor control lines.
pub struct ContactorPins {
    pub negative: Output<'static>,
    pub precharge: Output<'static>,
    pub main_positive: Output<'static>,
}

/// All board resources constructed in one place so the peripheral
/// assignments stay auditable.
pub struct Board {
    /// The Nucleo user LED shares PA5 with SPI1 SCK — a documented pin
    /// conflict. In real-hardware mode the SPI bus owns PA5 and the LED is
    /// `None`; the production board must move the LED off PA5 or remap the
    /// SPI bus. Simulated-hardware mode keeps the LED for bench debugging.
    pub led: Option<Output<'static>>,
    pub contactors: ContactorPins,
}

/// Analog scaling for the current sensor input. A ratiometric Hall sensor
/// outputs `zero_mv` at zero current and swings `mv_per_amp` per ampere.
pub struct CurrentSensorScaling {
    pub zero_mv: i32,
    pub mv_per_amp_x1000: i32,
}

/// Voltage divider scaling for high-voltage measurements, expressed as
/// milliVolts at the divider input per millivolt at the ADC pin times 1000.
pub struct DividerScaling {
    pub ratio_x1000: u32,
}

pub const CURRENT_SENSOR: CurrentSensorScaling = CurrentSensorScaling {
    // Typical Hall sensor: 2.5 V zero, 40 mV/A sensitivity.
    zero_mv: 2_500,
    mv_per_amp_x1000: 40_000,
};

pub const PACK_DIVIDER: DividerScaling = DividerScaling {
    // e.g. 1M over 10k gives input/adc ratio of 101.
    ratio_x1000: 101_000,
};

pub const LINK_DIVIDER: DividerScaling = DividerScaling {
    ratio_x1000: 101_000,
};

impl Board {
    pub fn new(p: PeripheralRefs) -> Self {
        Self {
            led: p.pa5.map(|pin| Output::new(pin, Level::Low, Speed::Low)),
            contactors: ContactorPins {
                negative: Output::new(p.pb0, Level::Low, Speed::Low),
                precharge: Output::new(p.pb1, Level::Low, Speed::Low),
                main_positive: Output::new(p.pb2, Level::Low, Speed::Low),
            },
        }
    }
}

/// Peripheral references passed by value from `embassy_stm32::init`; using a
/// struct keeps `Board::new` extensible without changing its signature shape.
pub struct PeripheralRefs {
    /// `None` in real-hardware mode, where SPI1 owns PA5.
    pub pa5: Option<Peri<'static, peripherals::PA5>>,
    pub pb0: Peri<'static, peripherals::PB0>,
    pub pb1: Peri<'static, peripherals::PB1>,
    pub pb2: Peri<'static, peripherals::PB2>,
}

/// Converts a raw ADC millivolt reading into signed pack current.
#[cfg(feature = "simulated-hardware")]
pub fn scale_current(adc_mv: i32) -> bms_hal::MilliAmps {
    bms_hal::MilliAmps(bms_hal::hall_current_ma(
        adc_mv.max(0) as u32,
        CURRENT_SENSOR.zero_mv.max(0) as u32,
        CURRENT_SENSOR.mv_per_amp_x1000.max(0) as u32,
    ))
}

/// Converts a raw ADC millivolt reading through a divider into the
/// high-side voltage.
#[cfg(feature = "simulated-hardware")]
pub fn scale_high_voltage(adc_mv: i32, divider: &DividerScaling) -> bms_hal::MilliVolts {
    bms_hal::MilliVolts(bms_hal::divider_mv(
        adc_mv.max(0) as u32,
        divider.ratio_x1000,
    ))
}

/// Contactor coil drive configuration. Contactors need full voltage to
/// pull in but only a fraction to hold; driving them at full voltage
/// continuously wastes several watts per coil and overheats them.
pub struct ContactorDrive {
    /// Time at 100% duty before dropping to hold, in milliseconds.
    pub pull_in_ms: u32,
    /// Hold duty in percent (permille would be overkill at this precision).
    pub hold_percent: u32,
}

pub const NEGATIVE_DRIVE: ContactorDrive = ContactorDrive {
    pull_in_ms: 150,
    hold_percent: 45,
};
pub const PRECHARGE_DRIVE: ContactorDrive = ContactorDrive {
    pull_in_ms: 100,
    hold_percent: 50,
};
pub const MAIN_DRIVE: ContactorDrive = ContactorDrive {
    pull_in_ms: 150,
    hold_percent: 45,
};

/// NVM layout constants for the double-buffered persistent-state slots.
/// Validated against the embassy-stm32 generated chip metadata for
/// stm32g474re with the `single-bank` feature: flash is 512 KiB and the
/// erase granularity (page size in single-bank mode) is 4 KiB. Embassy
/// flash APIs take offsets relative to the flash base, so these constants
/// are plain offsets.
// Aliases onto the core layout module — that module is the single
// source of truth shared with the bootloader and update client.
pub const NVM_FLASH_SIZE: u32 = bms_core::flash_layout::FLASH_SIZE;
pub const NVM_PAGE_SIZE: u32 = bms_core::flash_layout::PAGE_SIZE;
pub const NVM_SLOT_A_OFFSET: u32 = bms_core::flash_layout::NVM_SLOT_A_OFFSET;
pub const NVM_SLOT_B_OFFSET: u32 = bms_core::flash_layout::NVM_SLOT_B_OFFSET;

const _: () = assert!(
    NVM_SLOT_A_OFFSET.is_multiple_of(NVM_PAGE_SIZE)
        && NVM_SLOT_B_OFFSET.is_multiple_of(NVM_PAGE_SIZE),
    "NVM slots must be page-aligned"
);
const _: () = assert!(
    NVM_SLOT_B_OFFSET + NVM_PAGE_SIZE <= NVM_FLASH_SIZE,
    "NVM slots must fit inside flash"
);

/// Charger-detect / wake input. PIN ASSIGNMENT PENDING (plan item 15a) —
/// the debounce and command logic in main.rs is complete against this
/// constant and only the pin number changes once the real pinout lands.
/// Requirements for the eventual pin: must support EXTI wake from the
/// chosen stop mode so a charger plug-in can wake a sleeping pack.
pub const CHARGER_DETECT_PIN_NOTE: &str = "unassigned pending pinout confirmation";

// Keep the documentation constants referenced so they survive dead-code
// analysis: they are part of the board contract, not dead code.
const _: &str = CHARGER_DETECT_PIN_NOTE;

/// Charger-detect debounce: the level must be stable for this many
/// consecutive acquisition ticks (10 ms each) before a command is
/// generated, symmetric on both edges. 10 ticks = 100 ms.
pub const CHARGER_DETECT_DEBOUNCE_TICKS: u8 = 10;

/// Sleep-mode policy notes, validated against the ADBMS6830B datasheet:
/// the AFE chain has no explicit sleep command — devices enter idle after
/// tIDLE (4.3-6.7 ms) without valid commands and full sleep after tSLEEP
/// (~2 s). Firmware therefore enters chain sleep by simply stopping SPI
/// transactions; no driver call is needed or exists. The discharge timer
/// (DCTO) governs whether PWM balancing continues during extended
/// low-power states — balancing must be masked off before sleeping.
pub const AFE_SLEEP_NOTE: &str = "chain sleeps automatically; stop transacting";

const _: &str = AFE_SLEEP_NOTE;
