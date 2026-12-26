#![no_std]

pub mod measurement;
pub mod scaling;
pub mod traits;
pub mod units;

pub use measurement::{CellBalancingMask, CellMeasurement, MAX_CELLS, MAX_TEMPS, MeasurementFrame};
pub use scaling::{ZeroCalibration, divider_mv, hall_current_ma};
pub use traits::{
    CanBus, CellMonitorBlocking, ChargerCommand, ChargerControl, ContactorBank, ContactorCommand,
    ContactorFeedback, CurrentSensorBlocking, NonVolatileStore, PersistentState,
};
pub use units::{
    DeciCelsius, MilliAmpHours, MilliAmps, MilliOhms, MilliVolts, Milliseconds, PercentMilli,
};

/// Compatibility alias for milliampere-hour accounting.
pub type AmpereHourMilli = MilliAmpHours;
