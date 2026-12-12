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
    Closed,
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
}

impl PrechargeSequencer {
    pub fn reset(&mut self) {
        self.phase = PrechargePhase::Idle;
    }

    pub fn step(
        &mut self,
        config: &PrechargeConfig,
        frame: &MeasurementFrame,
        now: Milliseconds,
        enable: bool,
    ) -> PrechargeStep {
        if !enable {
            self.phase = PrechargePhase::Idle;
            return PrechargeStep::default();
        }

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
                    self.phase = PrechargePhase::Closed;
                    PrechargeStep {
                        command: ContactorCommand {
                            negative_closed: true,
                            precharge_closed: false,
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
            PrechargePhase::Closed => PrechargeStep {
                command: ContactorCommand {
                    negative_closed: true,
                    precharge_closed: false,
                    main_positive_closed: true,
                },
                complete: true,
                ..PrechargeStep::default()
            },
            PrechargePhase::Failed => PrechargeStep::default(),
        }
    }
}
