use bms_hal::{
    CellBalancingMask, ChargerCommand, ContactorCommand, MeasurementFrame, Milliseconds,
    PercentMilli,
};

use crate::balance::BalancingController;
use crate::config::{ConfigError, PackConfig};
use crate::contactor::PrechargeSequencer;
use crate::diagnostics::{DiagnosticLog, FreezeFrame, dtc_code};
use crate::estimate::{PowerLimits, SocEstimator, power_limits};
use crate::fault::{FaultKind, FaultManager, FaultSet};
use crate::state::{BmsCommand, PackState};
use crate::stats::collect;
use crate::telemetry::{FrameSchedule, FrameScheduler, TelemetrySnapshot, charger_target};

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
    pub frame_schedule: FrameSchedule,
    /// Newest diagnostic trouble code due for broadcast this tick:
    /// (dtc code, occurrence count, status bitmask). Populated only when
    /// the frame schedule raises the dtc flag.
    pub newest_dtc: Option<(u16, u16, u8)>,
}

pub struct BmsEngine {
    config: PackConfig,
    state: PackState,
    faults: FaultManager,
    sequencer: PrechargeSequencer,
    estimator: SocEstimator,
    balancing: BalancingController,
    scheduler: FrameScheduler,
    contactor_command: ContactorCommand,
    last_charge_command: bool,
    /// Recharge inhibit: set when a charge cycle terminates on the CV
    /// taper, cleared only when the state of charge falls back below
    /// 95%. Without this hysteresis a connected charger micro-cycles
    /// the pack around the target voltage — termination, relaxation,
    /// restart — which ages the cells and never lets the pack rest.
    charge_inhibited: bool,
    pending_open_since: Option<Milliseconds>,
    command_since: Milliseconds,
    command_initialized: bool,
    last_persisted_soc: PercentMilli,
    last_persisted_discharge_mah: u64,
    last_persisted_latched: FaultSet,
    persistence_dirty: bool,
    diagnostics: DiagnosticLog,
    seen_latched: FaultSet,
}

impl BmsEngine {
    pub fn new(config: PackConfig) -> Result<Self, ConfigError> {
        config.validate()?;
        let scheduler = FrameScheduler::new(
            config.series_count,
            config.telemetry.fast_frame_period_ms,
            config.telemetry.slow_frame_period_ms,
        );
        Ok(Self {
            config,
            state: PackState::Init,
            faults: FaultManager::default(),
            sequencer: PrechargeSequencer::default(),
            estimator: SocEstimator::new(PercentMilli::clamped(50_000)),
            balancing: BalancingController::new(),
            scheduler,
            contactor_command: ContactorCommand::OPEN,
            last_charge_command: false,
            charge_inhibited: false,
            pending_open_since: None,
            command_since: Milliseconds::ZERO,
            command_initialized: false,
            last_persisted_soc: PercentMilli::clamped(50_000),
            last_persisted_discharge_mah: 0,
            last_persisted_latched: FaultSet::NONE,
            persistence_dirty: false,
            diagnostics: DiagnosticLog::new(),
            seen_latched: FaultSet::NONE,
        })
    }

    /// Builds the persistent-state snapshot a host should write to NVM when
    /// [`EngineOutput::persistence_dirty`] is set.
    pub fn export_persistent_state(&self, generation: u32) -> bms_hal::PersistentState {
        let stats = self.estimator.statistics(&self.config);
        bms_hal::PersistentState {
            state_of_charge: Some(self.estimator.soc()),
            accumulated_charge_mah: stats.charge_throughput_mah as i64,
            accumulated_discharge_mah: stats.discharge_throughput_mah as i64,
            charge_cycles_milli: stats.cycle_count_milli,
            fault_generation: generation,
            measured_capacity_mah: self.estimator.measured_capacity_mah().unwrap_or(0),
        }
    }

    /// Restores a snapshot loaded from NVM after boot. The state of charge is
    /// only applied when it is plausible; throughput counters always restore.
    pub fn import_persistent_state(&mut self, state: &bms_hal::PersistentState) {
        if let Some(soc) = state.state_of_charge {
            self.estimator.restore_soc(soc);
            self.last_persisted_soc = soc;
        }
        self.estimator.restore_throughput(
            state.accumulated_charge_mah.max(0) as u64,
            state.accumulated_discharge_mah.max(0) as u64,
        );
        self.last_persisted_discharge_mah = state.accumulated_discharge_mah.max(0) as u64;
        self.persistence_dirty = false;
    }

    /// State-of-health view of the estimator, for diagnostic readout.
    pub fn state_of_health(&self) -> crate::estimate::StateOfHealth {
        self.estimator.state_of_health(&self.config)
    }

    /// Clears the diagnostic log (UDS ClearDiagnosticInformation).
    pub fn clear_diagnostics(&mut self) {
        self.diagnostics.clear();
    }

    pub fn diagnostics(&self) -> &DiagnosticLog {
        &self.diagnostics
    }

    /// Marks the snapshot as written; the dirty flag is re-evaluated against
    /// this anchor on subsequent steps.
    pub fn persistence_written(&mut self) {
        self.last_persisted_soc = self.estimator.soc();
        self.last_persisted_discharge_mah = self
            .estimator
            .statistics(&self.config)
            .discharge_throughput_mah;
        self.last_persisted_latched = self.faults.latched;
        self.persistence_dirty = false;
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
            self.state = if !self.charge_inhibited
                && (self.last_charge_command
                    || frame.current.is_some_and(|current| current.raw() < 0))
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
            self.estimator.effective_resistance(),
        );
        if self.state == PackState::FaultLatched || self.faults.prevents_closure() {
            limits = PowerLimits::ZERO;
        }
        // A sleeping pack advertises zero capability: the contactors are
        // open by construction (DeepSleep is only reachable from Standby,
        // whose sequencer never enables closure) and the zeroed limits
        // tell any listener the pack is offline rather than merely idle.
        if self.state == PackState::DeepSleep {
            limits = PowerLimits::ZERO;
        }
        let mut all_faults = self.faults.active;
        all_faults.0 |= self.faults.latched.0;
        let balancing_mask =
            self.balancing
                .update(&self.config, frame, all_faults, self.state, now);
        // Capture a freeze frame whenever a fault first becomes
        // trip-active or latched. Recoverable trips never enter the latched
        // bitset, so both sources must be observed; the pack-opening moment
        // is exactly the state worth capturing.
        let mut severe_active = FaultSet::NONE;
        for kind in self.faults.active.iter_kinds() {
            if crate::fault::severity(kind) >= crate::fault::FaultSeverity::RecoverableTrip {
                severe_active.insert(kind);
            }
        }
        let capture_candidates = severe_active.0 | self.faults.latched.0;
        let newly_latched = capture_candidates & !self.seen_latched.0;
        if newly_latched != 0 {
            let stats_now = collect(frame).unwrap_or_default();
            for kind in FaultSet(newly_latched).iter_kinds() {
                {
                    self.diagnostics.capture(FreezeFrame {
                        timestamp: now,
                        fault_code: dtc_code(kind),
                        state: self.state,
                        soc,
                        pack_voltage: frame.pack_voltage.unwrap_or(stats_now.sum_cell_voltage),
                        current: frame.current.unwrap_or_default(),
                        min_cell: stats_now.min_cell,
                        max_cell: stats_now.max_cell,
                        active_faults: self.faults.active,
                        occurrence_count: 0,
                    });
                }
            }
            self.seen_latched.0 |= newly_latched;
            self.scheduler.set_dtc_pending(true);
        }
        // Once a fault fully recovers (neither active nor latched), forget
        // it so a genuinely new occurrence captures a fresh frame.
        self.seen_latched.0 &= capture_candidates;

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

        // Persistence becomes dirty when the state of charge has drifted at
        // least one percent since the last write, when a meaningful amount of
        // charge has been throughput, or when a fault latched (freeze-frame
        // information should be captured).
        let soc_drift = (soc.raw() - self.last_persisted_soc.raw()).unsigned_abs();
        let throughput_drift = self
            .estimator
            .statistics(&self.config)
            .discharge_throughput_mah
            .saturating_sub(self.last_persisted_discharge_mah);
        if soc_drift >= 1_000
            || throughput_drift >= self.config.estimator.capacity_mah as u64 / 10
            || self.faults.latched != self.last_persisted_latched
        {
            self.persistence_dirty = true;
        }

        let frame_schedule = self.scheduler.update(now);
        let newest_dtc = if frame_schedule.dtc {
            self.diagnostics.newest().map(|frame| {
                let mut status = 0u8;
                let kind = crate::fault::FaultSet(0xFFFF)
                    .iter_kinds()
                    .find(|kind| dtc_code(*kind) == frame.fault_code);
                if let Some(kind) = kind {
                    if self.faults.active.contains(kind) {
                        status |= crate::telemetry::DTC_STATUS_ACTIVE;
                    }
                    if self.faults.latched.contains(kind) {
                        status |= crate::telemetry::DTC_STATUS_LATCHED;
                    }
                    if !self.faults.active.contains(kind) && !self.faults.latched.contains(kind) {
                        status |= crate::telemetry::DTC_STATUS_HEALED;
                    }
                }
                (frame.fault_code, frame.occurrence_count, status)
            })
        } else {
            None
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
            persistence_dirty: self.persistence_dirty,
            frame_schedule,
            newest_dtc,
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
        // Recharge hysteresis: the inhibit releases only once the pack has
        // actually discharged meaningfully since the terminated cycle.
        if self.charge_inhibited && self.estimator.soc().raw() < 95_000 {
            self.charge_inhibited = false;
        }
        // End-of-charge termination. The CV taper criterion: the fullest
        // cell (not the pack average — imbalance must not overcharge the
        // rest) has reached the per-cell charge target while the actual
        // current has fallen below the taper threshold. Without this path
        // the charger target sits at the top of the pack indefinitely,
        // floating the cells at maximum voltage for hours — accelerated
        // aging, and in the worst case the overvoltage fault becoming the
        // regulation mechanism. Per-cell voltage is the safe reference:
        // the first full cell ends the cycle, exactly as balancing-aware
        // chargers are expected to behave.
        if self.state == PackState::Charging
            && let Some(stats) = collect(frame)
            // Voltage tolerance window: exact-target termination is
            // physically unreachable: diffusion overpotentials, the
            // charger regulation droop and the limiting feedback loops
            // all pin the terminal slightly below the target at the
            // tail of a real CV charge, exactly as they do on cell
            // gauges in production BMSes (which terminate with a
            // tolerance window for this reason). 30 mV per cell errs
            // toward slightly undercharging, the conservative side.
            && stats.max_cell.raw() >= self.config.protection.charge_cell_mv.raw() - 30
            && let Some(current) = frame.current
            && current.raw() > -self.config.protection.charge_taper_ma.raw()
            && current.raw() < 1_000
        {
            self.charge_inhibited = true;
            self.sequencer.reset();
            self.contactor_command = ContactorCommand::OPEN;
            self.state = PackState::Standby;
        }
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
                } else if !self.charge_inhibited
                    && (command == BmsCommand::RequestCharge
                        || (self.state == PackState::ActiveDischarge
                            && frame.current.is_some_and(|current| current.raw() < -1_000)))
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
