use crate::measurement::{CellBalancingMask, MeasurementFrame};
use crate::units::{MilliAmps, MilliVolts, PercentMilli};

#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct ContactorCommand {
    pub negative_closed: bool,
    pub precharge_closed: bool,
    pub main_positive_closed: bool,
}

impl ContactorCommand {
    pub const OPEN: Self = Self {
        negative_closed: false,
        precharge_closed: false,
        main_positive_closed: false,
    };
}

#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct ContactorFeedback {
    pub negative_closed: bool,
    pub precharge_closed: bool,
    pub main_positive_closed: bool,
    pub auxiliary_feedback_valid: bool,
}

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct ChargerCommand {
    pub enabled: bool,
    pub target_voltage: MilliVolts,
    pub current_limit: MilliAmps,
}

pub trait CellMonitorBlocking {
    type Error;

    fn read_measurements(&mut self, frame: &mut MeasurementFrame) -> Result<(), Self::Error>;
    fn apply_balancing_mask(&mut self, mask: &CellBalancingMask) -> Result<(), Self::Error>;
}

pub trait CurrentSensorBlocking {
    type Error;

    fn read_current(&mut self) -> Result<MilliAmps, Self::Error>;
    fn calibrate_zero_offset(&mut self) -> Result<(), Self::Error>;
}

pub trait ContactorBank {
    type Error;

    fn apply_command(&mut self, command: ContactorCommand) -> Result<(), Self::Error>;
    fn read_feedback(&mut self) -> Result<ContactorFeedback, Self::Error>;
}

pub trait CanBus {
    type Error;

    fn send(&mut self, id: u32, extended: bool, data: &[u8]) -> Result<(), Self::Error>;
}

pub trait ChargerControl {
    type Error;

    fn apply_command(&mut self, command: ChargerCommand) -> Result<(), Self::Error>;
}

#[derive(Clone, Debug, Default)]
pub struct PersistentState {
    pub state_of_charge: Option<PercentMilli>,
    pub accumulated_charge_mah: i64,
    pub accumulated_discharge_mah: i64,
    pub charge_cycles_milli: u32,
    pub fault_generation: u32,
    /// Capacity learned from rest-to-rest coulomb counting, zero when the
    /// estimator has not produced a qualified measurement yet.
    pub measured_capacity_mah: u32,
}

pub trait NonVolatileStore {
    type Error;

    fn load(&mut self) -> Result<PersistentState, Self::Error>;
    fn store(&mut self, state: &PersistentState) -> Result<(), Self::Error>;
}
