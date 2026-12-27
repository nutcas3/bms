//! Test suite split by topic. Shared helpers and imports live here;
//! topic modules use `use super::*;`.

pub use crate::balance::plan_balancing;
pub use crate::estimate::{PowerLimits, SocEstimator, lookup_ocv, power_limits};
pub use crate::fault::{FaultKind, FaultManager, FaultSet};
pub use crate::profiles;
pub use crate::state::BmsCommand;
pub use crate::telemetry::{charger_command_frame, encode_fast_frame};
pub use crate::{BmsEngine, Chemistry, PackState};
pub use bms_hal::{
    CellMeasurement, DeciCelsius, MeasurementFrame, MilliAmps, MilliVolts, Milliseconds,
    PercentMilli,
};

mod balancing;
mod charger;
mod chemistry;
mod diagnostics;
mod ekf;
mod engine;
mod estimate;
mod faults;
mod persist;
mod telemetry;
mod uds;
mod update;

pub(crate) fn frame(config_cells: usize, voltages: &[i32], now: u64) -> MeasurementFrame {
    let mut frame = MeasurementFrame::new(Milliseconds(now), now as u32);
    for index in 0..config_cells {
        let mv = voltages.get(index).copied().unwrap_or(3_300);
        frame
            .cells
            .push(CellMeasurement::valid(MilliVolts(mv)))
            .ok()
            .unwrap();
    }
    frame.temperatures.push(DeciCelsius(250)).ok().unwrap();
    frame.pack_voltage = Some(MilliVolts(
        voltages.iter().take(config_cells).sum::<i32>()
            + 3_300 * (config_cells - voltages.len()) as i32,
    ));
    frame.link_voltage = Some(MilliVolts(0));
    frame.current = Some(MilliAmps(0));
    frame
}

pub(crate) fn engine_in_standby() -> (BmsEngine, u64) {
    let config = profiles::synthetic_test();
    let cells = config.series_count;
    let mut engine = BmsEngine::new(config).unwrap();
    let mut now = 0u64;
    // Step until SelfTest completes into Standby.
    for _ in 0..8 {
        let f = frame(cells, &[3_300; 4], now);
        engine.step(&f, BmsCommand::None, bms_hal::Milliseconds(now));
        now += 10;
    }
    (engine, now)
}
