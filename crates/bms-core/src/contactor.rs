use bms_hal::{ContactorCommand, MeasurementFrame, MilliVolts, Milliseconds};

use crate::config::PrechargeConfig;
use crate::stats::collect;

#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub enum PrechargePhase {
    #[default]
    Idle,
    NegativeClosed {
        since: Milliseconds,
    },
    Precharging {
        since: Milliseconds,
    },
    Closed {
        since: Milliseconds,
    },
    Failed,
}

#[derive(Copy, Clone, Debug, Default)]
pub struct PrechargeStep {
    pub command: ContactorCommand,
    pub complete: bool,
    pub timed_out: bool,
    pub suspected_welded: bool,
}

#[derive(Copy, Clone, Debug, Default)]
pub struct PrechargeSequencer {
    pub phase: PrechargePhase,
    open_since: Option<Milliseconds>,
    weld_check_pending: bool,
}

impl PrechargeSequencer {
    pub fn reset(&mut self) {
        self.phase = PrechargePhase::Idle;
        self.open_since = None;
        self.weld_check_pending = false;
    }

    pub fn step(
        &mut self,
        config: &PrechargeConfig,
        frame: &MeasurementFrame,
        now: Milliseconds,
        enable: bool,
    ) -> PrechargeStep {
        if !enable {
            // Post-open welded-contactor check: once the contactors have been
            // open long enough for the DC link to decay, a link voltage that
            // still tracks the pack voltage indicates welded contacts.
            let was_closed = matches!(
                self.phase,
                PrechargePhase::NegativeClosed { .. }
                    | PrechargePhase::Precharging { .. }
                    | PrechargePhase::Closed { .. }
            );
            if was_closed && self.open_since.is_none() {
                self.open_since = Some(now);
                self.weld_check_pending = true;
            }
            self.phase = PrechargePhase::Idle;
            let mut step = PrechargeStep::default();
            if self.weld_check_pending
                && let Some(since) = self.open_since
                && now.raw().saturating_sub(since.raw()) >= config.weld_check_ms as u64
            {
                self.weld_check_pending = false;
                let pack_voltage = frame
                    .pack_voltage
                    .or_else(|| collect(frame).map(|stats| stats.sum_cell_voltage));
                let link_voltage = frame.link_voltage.unwrap_or(MilliVolts::ZERO);
                if pack_voltage.is_some_and(|pack| {
                    pack.raw() > 1_000
                        && link_voltage.raw()
                            >= pack.raw() * config.welded_detect_percent as i32 / 100
                }) {
                    step.suspected_welded = true;
                }
            }
            return step;
        }
        self.open_since = None;
        self.weld_check_pending = false;

        let pack_voltage = frame
            .pack_voltage
            .or_else(|| collect(frame).map(|stats| stats.sum_cell_voltage));
        let link_voltage = frame.link_voltage.unwrap_or(MilliVolts::ZERO);

        if matches!(self.phase, PrechargePhase::Idle)
            && pack_voltage.is_some_and(|pack| {
                link_voltage.raw() >= pack.raw() * config.welded_detect_percent as i32 / 100
                    && pack.raw() > 1_000
            })
        {
            self.phase = PrechargePhase::Failed;
            return PrechargeStep {
                command: ContactorCommand::OPEN,
                suspected_welded: true,
                ..PrechargeStep::default()
            };
        }

        match self.phase {
            PrechargePhase::Idle => {
                self.phase = PrechargePhase::NegativeClosed { since: now };
                PrechargeStep {
                    command: ContactorCommand {
                        negative_closed: true,
                        precharge_closed: false,
                        main_positive_closed: false,
                    },
                    ..PrechargeStep::default()
                }
            }
            PrechargePhase::NegativeClosed { since } => {
                if now.raw().saturating_sub(since.raw()) >= config.negative_settle_ms as u64 {
                    self.phase = PrechargePhase::Precharging { since: now };
                    PrechargeStep {
                        command: ContactorCommand {
                            negative_closed: true,
                            precharge_closed: true,
                            main_positive_closed: false,
                        },
                        ..PrechargeStep::default()
                    }
                } else {
                    PrechargeStep {
                        command: ContactorCommand {
                            negative_closed: true,
                            precharge_closed: false,
                            main_positive_closed: false,
                        },
                        ..PrechargeStep::default()
                    }
                }
            }
            PrechargePhase::Precharging { since } => {
                let elapsed = now.raw().saturating_sub(since.raw());
                let complete = pack_voltage.is_some_and(|pack| {
                    link_voltage.raw() >= pack.raw() * config.minimum_rise_percent as i32 / 100
                });

                if complete {
                    self.phase = PrechargePhase::Closed { since: now };
                    PrechargeStep {
                        command: ContactorCommand {
                            negative_closed: true,
                            precharge_closed: config.main_overlap_ms > 0,
                            main_positive_closed: true,
                        },
                        complete: true,
                        ..PrechargeStep::default()
                    }
                } else if elapsed >= config.timeout_ms as u64 {
                    self.phase = PrechargePhase::Failed;
                    PrechargeStep {
                        command: ContactorCommand::OPEN,
                        timed_out: true,
                        ..PrechargeStep::default()
                    }
                } else {
                    PrechargeStep {
                        command: ContactorCommand {
                            negative_closed: true,
                            precharge_closed: true,
                            main_positive_closed: false,
                        },
                        ..PrechargeStep::default()
                    }
                }
            }
            PrechargePhase::Closed { since } => {
                let overlap_done =
                    now.raw().saturating_sub(since.raw()) >= config.main_overlap_ms as u64;
                PrechargeStep {
                    command: ContactorCommand {
                        negative_closed: true,
                        precharge_closed: !overlap_done,
                        main_positive_closed: true,
                    },
                    complete: true,
                    ..PrechargeStep::default()
                }
            }
            PrechargePhase::Failed => PrechargeStep::default(),
        }
    }
}
