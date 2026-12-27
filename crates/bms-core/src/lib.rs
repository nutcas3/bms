#![no_std]

#[cfg(test)]
extern crate std;

pub mod balance;
pub mod bootflag;
pub mod charger;
pub mod config;
pub mod contactor;
pub mod crc32;
pub mod diagnostics;
pub mod ekf;
pub mod engine;
pub mod estimate;
pub mod fault;
pub mod flash_layout;
pub mod isotp;
pub mod persist;
pub mod profiles;
pub mod state;
pub mod stats;
pub mod telemetry;
pub mod uds;
pub mod uds_backend;
pub mod update;

pub use config::{Chemistry, ConfigError, PackConfig};
pub use engine::{BmsEngine, EngineOutput};
pub use fault::{FaultKind, FaultSet, FaultSeverity};
pub use state::{BmsCommand, PackState};

#[cfg(test)]
mod tests;
