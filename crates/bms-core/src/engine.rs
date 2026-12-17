use bms_hal::{
    CellBalancingMask, ChargerCommand, ContactorCommand, MeasurementFrame, Milliseconds,
    PercentMilli,
};

use crate::balance::BalancingController;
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
    balancing: BalancingController,
    contactor_command: ContactorCommand,
    last_charge_command: bool,
    pending_open_since: Option<Milliseconds>,
    command_since: Milliseconds,
    command_initialized: bool,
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
            balancing: BalancingController::new(),
            contactor_command: ContactorCommand::OPEN,
            last_charge_command: false,
            pending_open_since: None,
            command_since: Milliseconds::ZERO,
            command_initialized: false,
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
        let command_age = if self.command_initialized {
            now.raw().saturating_sub(self.command_since.raw())
        } else {
            0
        };
        let command_stable = command_age >= self.config.precharge.feedback_timeout_ms as u64;
        let _active = self.faults.evaluate(
            &self.config,
            frame,
            now,
            self.contactor_command,
            command_stable,
        );
        self.estimator.update(&self.config, frame, now);

        self.transition_state(command, frame);

        let blocking = self.faults.prevents_closure();
        if blocking
            && matches!(
                self.state,
                PackState::Precharge | PackState::ActiveDischarge | PackState::Charging
            )
        {
            self.state = PackState::FaultLatched;
        }

        // Staged fault opening: the current limits are zeroed first so the
        // load or charger can ramp down, then the contactors open. Severe
        // faults, low current, or an expired soft-disconnect window cause an
        // immediate open.
        let mut force_open = blocking;
        if blocking {
            let contactors_closed = self.contactor_command.main_positive_closed
                || self.contactor_command.precharge_closed
                || self.contactor_command.negative_closed;
            let immediate = self.requires_immediate_open(frame);
            let current_small = frame
                .current
                .map(|current| current.raw().abs())
                .unwrap_or(0)
                <= self.config.protection.safe_open_current.raw();
            if contactors_closed && !immediate && !current_small {
                let since = *self.pending_open_since.get_or_insert(now);
                let elapsed = now.raw().saturating_sub(since.raw());
                if elapsed >= self.config.protection.contactor_open_delay_ms as u64 {
                    self.pending_open_since = None;
                } else {
                    force_open = false;
                }
            } else {
                self.pending_open_since = None;
            }
        } else {
            self.pending_open_since = None;
        }

        let enable_contactors = !force_open
            && (matches!(
                self.state,
                PackState::Precharge | PackState::ActiveDischarge | PackState::Charging
            ) || (self.state == PackState::FaultLatched && blocking));

        let sequence = self
            .sequencer
            .step(&self.config.precharge, frame, now, enable_contactors);
        if !self.command_initialized || sequence.command != self.contactor_command {
            self.command_since = now;
            self.command_initialized = true;
        }
        self.contactor_command = sequence.command;

        if sequence.timed_out {
            self.faults.raise_external(FaultKind::PrechargeTimeout);
            self.state = PackState::FaultLatched;
        }
        if sequence.suspected_welded {
            self.faults.raise_external(FaultKind::WeldedContactor);
            self.state = PackState::FaultLatched;
        }

        if self.state == PackState::Precharge && sequence.complete && !blocking {
            self.state = if self.last_charge_command
                || frame.current.is_some_and(|current| current.raw() < 0)
            {
                PackState::Charging
            } else {
                PackState::ActiveDischarge
            };
        }

        let soc = self.estimator.soc();
        let mut limits = power_limits(
            &self.config,
            frame,
            soc,
            self.estimator.state_of_health().internal_resistance,
        );
        if self.state == PackState::FaultLatched || self.faults.prevents_closure() {
            limits = PowerLimits::ZERO;
        }
        let mut all_faults = self.faults.active;
        all_faults.0 |= self.faults.latched.0;
        let balancing_mask =
            self.balancing
                .update(&self.config, frame, all_faults, self.state, now);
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

    fn requires_immediate_open(&self, frame: &MeasurementFrame) -> bool {
        let severe = self.faults.active.0 | self.faults.latched.0;
        let hard_bits = FaultKind::WeldedContactor.bit()
            | FaultKind::PrechargeTimeout.bit()
            | FaultKind::HvilOpen.bit()
            | FaultKind::IsolationFault.bit()
            | FaultKind::AfeCommunication.bit()
            | FaultKind::MeasurementInvalid.bit();
        if severe & hard_bits != 0 {
            return true;
        }
        // Extreme overcurrent is treated as a short circuit and bypasses the
        // soft-disconnect window.
        if let Some(current) = frame.current {
            let discharge_sc = self.config.protection.max_discharge_current.raw() * 2;
            let charge_sc = self.config.protection.max_charge_current.raw() * 2;
            if current.raw() >= discharge_sc || current.raw() <= -charge_sc {
                return true;
            }
        }
        false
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
