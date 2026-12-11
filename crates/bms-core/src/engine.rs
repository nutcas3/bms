use bms_hal::{
    CellBalancingMask, ChargerCommand, ContactorCommand, MeasurementFrame, Milliseconds,
    PercentMilli,
};

use crate::balance::plan_balancing;
use crate::config::{ConfigError, PackConfig};
use crate::contactor::PrechargeSequencer;
use crate::estimate::{PowerLimits, SocEstimator, power_limits};
use crate::fault::{FaultKind, FaultManager, FaultSet};
use crate::state::{BmsCommand, PackState};
use crate::stats::collect;
use crate::telemetry::{TelemetrySnapshot, charger_target};

#[derive(Clone, Debug)]
pub struct EngineOutput {
    pub state: PackState,
    pub active_faults: FaultSet,
    pub latched_faults: FaultSet,
    pub contactor_command: ContactorCommand,
    pub balancing_mask: CellBalancingMask,
    pub power_limits: PowerLimits,
    pub telemetry: TelemetrySnapshot,
    pub charger_command: ChargerCommand,
    pub persistence_dirty: bool,
}

pub struct BmsEngine {
    config: PackConfig,
    state: PackState,
    faults: FaultManager,
    sequencer: PrechargeSequencer,
    estimator: SocEstimator,
    contactor_command: ContactorCommand,
    last_charge_command: bool,
}

impl BmsEngine {
    pub fn new(config: PackConfig) -> Result<Self, ConfigError> {
        config.validate()?;
        Ok(Self {
            config,
            state: PackState::Init,
            faults: FaultManager::default(),
            sequencer: PrechargeSequencer::default(),
            estimator: SocEstimator::new(PercentMilli::clamped(50_000)),
            contactor_command: ContactorCommand::OPEN,
            last_charge_command: false,
        })
    }

    pub fn state(&self) -> PackState {
        self.state
    }

    pub fn config(&self) -> &PackConfig {
        &self.config
    }

    pub fn set_initial_soc(&mut self, soc: PercentMilli) {
        self.estimator.set_soc(soc);
    }

    pub fn step(
        &mut self,
        frame: &MeasurementFrame,
        command: BmsCommand,
        now: Milliseconds,
    ) -> EngineOutput {
        let _active = self.faults.evaluate(&self.config, frame, now);
        self.estimator.update(&self.config, frame, now);

        self.transition_state(command, frame);
        let mut enable_contactors = matches!(
            self.state,
            PackState::Precharge | PackState::ActiveDischarge | PackState::Charging
        );

        if enable_contactors && self.faults.prevents_closure() {
            self.state = PackState::FaultLatched;
            enable_contactors = false;
        }

        let sequence = self
            .sequencer
            .step(&self.config.precharge, frame, now, enable_contactors);
        self.contactor_command = sequence.command;

        if sequence.timed_out {
            self.faults.raise_external(FaultKind::PrechargeTimeout);
            self.state = PackState::FaultLatched;
        }
        if sequence.suspected_welded {
            self.faults.raise_external(FaultKind::WeldedContactor);
            self.state = PackState::FaultLatched;
        }

        if self.state == PackState::Precharge && sequence.complete {
            self.state = if self.last_charge_command
                || frame.current.is_some_and(|current| current.raw() < 0)
            {
                PackState::Charging
            } else {
                PackState::ActiveDischarge
            };
        }

        if matches!(self.state, PackState::ActiveDischarge | PackState::Charging)
            && self.faults.prevents_closure()
        {
            self.state = PackState::FaultLatched;
            self.sequencer.reset();
            self.contactor_command = ContactorCommand::OPEN;
        }

        let soc = self.estimator.soc();
        let mut limits = power_limits(&self.config, frame, soc);
        if self.state == PackState::FaultLatched || self.faults.prevents_closure() {
            limits = PowerLimits::ZERO;
        }
        let mut all_faults = self.faults.active;
        all_faults.0 |= self.faults.latched.0;
        let balancing_mask = plan_balancing(&self.config, frame, all_faults, self.state);
        let stats = collect(frame).unwrap_or_default();
        let charger_enabled =
            self.state == PackState::Charging && self.faults.blocking_faults().is_empty();
        let charger_command = charger_target(&self.config, limits.charge, charger_enabled);

        let telemetry = TelemetrySnapshot {
            state: self.state,
            soc,
            pack_voltage: frame.pack_voltage.unwrap_or(stats.sum_cell_voltage),
            current: frame.current.unwrap_or_default(),
            min_cell: stats.min_cell,
            max_cell: stats.max_cell,
            faults: all_faults,
            power_limits: limits,
            balancing_count: balancing_mask.enabled_count().min(u8::MAX as usize) as u8,
        };

        EngineOutput {
            state: self.state,
            active_faults: self.faults.active,
            latched_faults: self.faults.latched,
            contactor_command: self.contactor_command,
            balancing_mask,
            power_limits: limits,
            telemetry,
            charger_command,
            persistence_dirty: false,
        }
    }

    fn transition_state(&mut self, command: BmsCommand, frame: &MeasurementFrame) {
        match self.state {
            PackState::Init => {
                self.state = PackState::SelfTest;
            }
            PackState::SelfTest => {
                if frame.measurements_valid() {
                    self.state = PackState::Standby;
                }
            }
            PackState::Standby => {
                if matches!(
                    command,
                    BmsCommand::RequestEnable | BmsCommand::RequestCharge
                ) && !self.faults.prevents_closure()
                {
                    self.last_charge_command = command == BmsCommand::RequestCharge;
                    self.sequencer.reset();
                    self.state = PackState::Precharge;
                } else if command == BmsCommand::RequestSleep {
                    self.state = PackState::DeepSleep;
                }
            }
            PackState::Precharge => {
                if command == BmsCommand::RequestShutdown {
                    self.sequencer.reset();
                    self.state = PackState::Standby;
                }
            }
            PackState::ActiveDischarge | PackState::Charging => {
                if command == BmsCommand::RequestShutdown {
                    self.sequencer.reset();
                    self.contactor_command = ContactorCommand::OPEN;
                    self.state = PackState::Standby;
                } else if command == BmsCommand::RequestCharge
                    || (self.state == PackState::ActiveDischarge
                        && frame.current.is_some_and(|current| current.raw() < -1_000))
                {
                    self.state = PackState::Charging;
                } else if self.state == PackState::Charging
                    && frame.current.is_some_and(|current| current.raw() > 1_000)
                {
                    self.state = PackState::ActiveDischarge;
                }
            }
            PackState::FaultLatched => {
                if command == BmsCommand::ClearFaults {
                    self.faults.clear_recoverable_latches();
                    if !self.faults.prevents_closure() {
                        self.sequencer.reset();
                        self.state = PackState::Standby;
                    }
                }
            }
            PackState::DeepSleep => {
                if matches!(
                    command,
                    BmsCommand::RequestEnable | BmsCommand::RequestCharge
                ) {
                    self.state = PackState::Standby;
                }
            }
        }
    }
}
