use bms_hal::{MeasurementFrame, MilliAmps, MilliVolts, Milliseconds};

use crate::config::PackConfig;
use crate::stats::collect;

pub const FAULT_KIND_COUNT: usize = 16;

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum FaultKind {
    CellOverVoltage = 0,
    CellUnderVoltage = 1,
    PackOverVoltage = 2,
    PackUnderVoltage = 3,
    ChargeOverCurrent = 4,
    DischargeOverCurrent = 5,
    Overtemperature = 6,
    Undertemperature = 7,
    CellImbalance = 8,
    MeasurementInvalid = 9,
    AfeCommunication = 10,
    HvilOpen = 11,
    IsolationFault = 12,
    PrechargeTimeout = 13,
    WeldedContactor = 14,
    ContactorFault = 15,
}

impl FaultKind {
    pub const fn bit(self) -> u32 {
        1u32 << (self as u8)
    }
}

#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct FaultSet(pub u32);

impl FaultSet {
    pub const NONE: Self = Self(0);

    pub const fn contains(self, kind: FaultKind) -> bool {
        self.0 & kind.bit() != 0
    }

    pub fn insert(&mut self, kind: FaultKind) {
        self.0 |= kind.bit();
    }

    pub fn remove(&mut self, kind: FaultKind) {
        self.0 &= !kind.bit();
    }

    pub const fn is_empty(self) -> bool {
        self.0 == 0
    }

    pub fn iter_kinds(self) -> impl Iterator<Item = FaultKind> {
        [
            FaultKind::CellOverVoltage,
            FaultKind::CellUnderVoltage,
            FaultKind::PackOverVoltage,
            FaultKind::PackUnderVoltage,
            FaultKind::ChargeOverCurrent,
            FaultKind::DischargeOverCurrent,
            FaultKind::Overtemperature,
            FaultKind::Undertemperature,
            FaultKind::CellImbalance,
            FaultKind::MeasurementInvalid,
            FaultKind::AfeCommunication,
            FaultKind::HvilOpen,
            FaultKind::IsolationFault,
            FaultKind::PrechargeTimeout,
            FaultKind::WeldedContactor,
            FaultKind::ContactorFault,
        ]
        .into_iter()
        .filter(move |kind| self.contains(*kind))
    }
}

#[derive(Copy, Clone, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum FaultSeverity {
    Warning,
    Derate,
    RecoverableTrip,
    PermanentLatch,
}

pub fn severity(kind: FaultKind) -> FaultSeverity {
    match kind {
        FaultKind::CellImbalance | FaultKind::Undertemperature => FaultSeverity::Warning,
        FaultKind::Overtemperature
        | FaultKind::MeasurementInvalid
        | FaultKind::AfeCommunication => FaultSeverity::Derate,
        FaultKind::CellOverVoltage
        | FaultKind::CellUnderVoltage
        | FaultKind::PackOverVoltage
        | FaultKind::PackUnderVoltage
        | FaultKind::ChargeOverCurrent
        | FaultKind::DischargeOverCurrent
        | FaultKind::HvilOpen
        | FaultKind::IsolationFault
        | FaultKind::PrechargeTimeout => FaultSeverity::RecoverableTrip,
        FaultKind::WeldedContactor => FaultSeverity::PermanentLatch,
        FaultKind::ContactorFault => FaultSeverity::RecoverableTrip,
    }
}

#[derive(Clone, Debug)]
pub struct FaultManager {
    pub active: FaultSet,
    pub latched: FaultSet,
    violation_ms: [u64; FAULT_KIND_COUNT],
    recovery_ms: [u64; FAULT_KIND_COUNT],
    last_update: Option<Milliseconds>,
}

impl Default for FaultManager {
    fn default() -> Self {
        Self {
            active: FaultSet::NONE,
            latched: FaultSet::NONE,
            violation_ms: [0; FAULT_KIND_COUNT],
            recovery_ms: [0; FAULT_KIND_COUNT],
            last_update: None,
        }
    }
}

impl FaultManager {
    pub fn evaluate(
        &mut self,
        config: &PackConfig,
        frame: &MeasurementFrame,
        now: Milliseconds,
        contactor_command: bms_hal::ContactorCommand,
        contactor_command_stable: bool,
    ) -> FaultSet {
        let dt = self
            .last_update
            .map(|last| now.raw().saturating_sub(last.raw()))
            .unwrap_or(0);
        self.last_update = Some(now);

        let mut present = FaultSet::NONE;
        let valid_count = frame.valid_cell_count();
        let measurements_invalid = !frame.afe_ok || valid_count != config.series_count;
        if measurements_invalid {
            present.insert(FaultKind::MeasurementInvalid);
        }
        if !frame.afe_ok {
            present.insert(FaultKind::AfeCommunication);
        }
        if !frame.hvil_closed {
            present.insert(FaultKind::HvilOpen);
        }
        if !frame.isolation_ok {
            present.insert(FaultKind::IsolationFault);
        }

        if let Some(stats) = collect(frame) {
            let cell_ov_present = if self.active.contains(FaultKind::CellOverVoltage) {
                stats.max_cell > config.protection.cell_ov_recover
            } else {
                stats.max_cell >= config.protection.cell_ov
            };
            if cell_ov_present {
                present.insert(FaultKind::CellOverVoltage);
            }

            let cell_uv_present = if self.active.contains(FaultKind::CellUnderVoltage) {
                stats.min_cell < config.protection.cell_uv_recover
            } else {
                stats.min_cell <= config.protection.cell_uv
            };
            if cell_uv_present {
                present.insert(FaultKind::CellUnderVoltage);
            }

            if stats.delta_cell >= config.protection.max_cell_delta {
                present.insert(FaultKind::CellImbalance);
            }

            let pack_voltage = frame.pack_voltage.unwrap_or(stats.sum_cell_voltage);
            let series = config.series_count as i32;
            let pack_ov = MilliVolts(config.protection.cell_ov.raw() * series);
            let pack_uv = MilliVolts(config.protection.cell_uv.raw() * series);
            let pack_ov_recover = MilliVolts(config.protection.cell_ov_recover.raw() * series);
            let pack_uv_recover = MilliVolts(config.protection.cell_uv_recover.raw() * series);
            let pack_ov_present = if self.active.contains(FaultKind::PackOverVoltage) {
                pack_voltage > pack_ov_recover
            } else {
                pack_voltage >= pack_ov
            };
            if pack_ov_present {
                present.insert(FaultKind::PackOverVoltage);
            }
            let pack_uv_present = if self.active.contains(FaultKind::PackUnderVoltage) {
                pack_voltage < pack_uv_recover
            } else {
                pack_voltage <= pack_uv
            };
            if pack_uv_present {
                present.insert(FaultKind::PackUnderVoltage);
            }

            // Plausibility cross-check: the summed cell voltages and the
            // independently measured pack voltage share no hardware, so a
            // persistent divergence means one measurement path is lying.
            // Only evaluated when the pack divider reading genuinely exists
            // — the sum-fallback cannot diverge from itself. Percent is
            // taken of the measured pack voltage rather than a nominal
            // constant because the check must work across the full
            // operating range, including a deeply discharged pack.
            if let Some(pack_measured) = frame.pack_voltage {
                let divergence = (stats.sum_cell_voltage.raw() - pack_measured.raw()).abs();
                let tolerance = pack_measured.raw().abs() as i64
                    * config.protection.pack_sum_divergence_percent as i64
                    / 100;
                if divergence as i64 > tolerance.max(500) {
                    present.insert(FaultKind::MeasurementInvalid);
                }
            }

            if let Some(max_temp) = stats.max_temp
                && max_temp >= config.protection.max_temp
            {
                present.insert(FaultKind::Overtemperature);
            }
            if let Some(min_temp) = stats.min_temp
                && min_temp <= config.protection.min_temp
            {
                present.insert(FaultKind::Undertemperature);
            }
        } else {
            present.insert(FaultKind::MeasurementInvalid);
        }

        if let Some(current) = frame.current {
            if current >= config.protection.max_discharge_current {
                present.insert(FaultKind::DischargeOverCurrent);
            }
            if current <= MilliAmps(-config.protection.max_charge_current.raw()) {
                present.insert(FaultKind::ChargeOverCurrent);
            }
        }

        // Contactor auxiliary feedback is only trusted once the command has
        // been stable long enough for the physical contacts to actuate.
        if let Some(feedback) = frame.contactor_feedback
            && feedback.auxiliary_feedback_valid
            && contactor_command_stable
        {
            let mismatch = feedback.main_positive_closed != contactor_command.main_positive_closed
                || feedback.negative_closed != contactor_command.negative_closed
                || feedback.precharge_closed != contactor_command.precharge_closed;
            if mismatch {
                present.insert(FaultKind::ContactorFault);
            }
            if !contactor_command.main_positive_closed && feedback.main_positive_closed {
                present.insert(FaultKind::WeldedContactor);
            }
        }

        self.update_debounced(config, present, dt)
    }

    fn update_debounced(&mut self, config: &PackConfig, present: FaultSet, dt: u64) -> FaultSet {
        for kind in [
            FaultKind::CellOverVoltage,
            FaultKind::CellUnderVoltage,
            FaultKind::PackOverVoltage,
            FaultKind::PackUnderVoltage,
            FaultKind::ChargeOverCurrent,
            FaultKind::DischargeOverCurrent,
            FaultKind::Overtemperature,
            FaultKind::Undertemperature,
            FaultKind::CellImbalance,
            FaultKind::MeasurementInvalid,
            FaultKind::AfeCommunication,
            FaultKind::HvilOpen,
            FaultKind::IsolationFault,
            FaultKind::WeldedContactor,
            FaultKind::ContactorFault,
        ] {
            let index = kind as usize;
            if present.contains(kind) {
                self.recovery_ms[index] = 0;
                self.violation_ms[index] = self.violation_ms[index].saturating_add(dt);
                let immediate = matches!(
                    kind,
                    FaultKind::MeasurementInvalid
                        | FaultKind::AfeCommunication
                        | FaultKind::HvilOpen
                        | FaultKind::IsolationFault
                );
                if immediate || self.violation_ms[index] >= config.protection.fault_trip_ms as u64 {
                    self.active.insert(kind);
                    if severity(kind) == FaultSeverity::PermanentLatch {
                        self.latched.insert(kind);
                    }
                }
            } else {
                self.violation_ms[index] = 0;
                if self.active.contains(kind) {
                    self.recovery_ms[index] = self.recovery_ms[index].saturating_add(dt);
                    if self.recovery_ms[index] >= config.protection.fault_recover_ms as u64 {
                        self.active.remove(kind);
                        self.recovery_ms[index] = 0;
                    }
                } else {
                    self.recovery_ms[index] = 0;
                }
            }
        }
        self.active
    }

    pub fn raise_external(&mut self, kind: FaultKind) {
        if matches!(
            kind,
            FaultKind::PrechargeTimeout | FaultKind::WeldedContactor | FaultKind::HvilOpen
        ) {
            self.latched.insert(kind);
        } else {
            self.active.insert(kind);
        }
    }

    pub fn clear_recoverable_latches(&mut self) {
        let mut retained = FaultSet::NONE;
        for kind in self.latched.iter_kinds() {
            if self.active.contains(kind) || severity(kind) == FaultSeverity::PermanentLatch {
                retained.insert(kind);
            }
        }
        self.latched = retained;
    }

    pub fn blocking_faults(&self) -> FaultSet {
        let mut blocking = FaultSet::NONE;
        for kind in self.active.iter_kinds().chain(self.latched.iter_kinds()) {
            if severity(kind) >= FaultSeverity::RecoverableTrip {
                blocking.insert(kind);
            }
        }
        blocking
    }

    pub fn prevents_closure(&self) -> bool {
        !self.blocking_faults().is_empty()
            || self.active.contains(FaultKind::MeasurementInvalid)
            || self.active.contains(FaultKind::AfeCommunication)
    }
}
