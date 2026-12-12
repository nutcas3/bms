#[derive(Copy, Clone, Debug, Default, PartialEq, Eq, PartialOrd, Ord)]
pub enum PackState {
    #[default]
    Init,
    SelfTest,
    Standby,
    Precharge,
    ActiveDischarge,
    Charging,
    FaultLatched,
    DeepSleep,
}

impl PackState {
    pub const fn contactors_expected_closed(self) -> bool {
        matches!(self, Self::ActiveDischarge | Self::Charging)
    }

    pub const fn balancing_allowed_state(self) -> bool {
        matches!(self, Self::Standby | Self::Charging)
    }
}

#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub enum BmsCommand {
    #[default]
    None,
    RequestEnable,
    RequestCharge,
    RequestShutdown,
    RequestSleep,
    ClearFaults,
}
