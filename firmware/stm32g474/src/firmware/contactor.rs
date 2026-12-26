use super::*;

/// Coil state machine for one contactor: tracks pull-in timing and then
/// applies a software PWM at the configured hold duty. Hardware-timer
/// PWM output is the production target (board wiring, plan item 15-16);
/// the software implementation here is correct behaviorally and fine at
/// the low frequencies involved, but jitter-sensitive validation belongs
/// to hardware testing.
pub(crate) struct Coil {
    closed_since: Option<u64>,
    pwm_phase_ms: u64,
}

impl Coil {
    const fn new() -> Self {
        Self {
            closed_since: None,
            pwm_phase_ms: 0,
        }
    }

    /// Period of the software hold PWM in milliseconds. 50 Hz is far
    /// above the mechanical time constant of a contactor and trivially
    /// within task timing accuracy.
    const PWM_PERIOD_MS: u64 = 20;

    fn update(
        &mut self,
        output: &mut Output<'static>,
        closed: bool,
        now_ms: u64,
        drive: &board::ContactorDrive,
    ) {
        if !closed {
            if self.closed_since.is_some() {
                defmt::debug!("coil released");
            }
            self.closed_since = None;
            self.pwm_phase_ms = 0;
            output.set_low();
            return;
        }
        let first_assert = self.closed_since.is_none();
        let since = self.closed_since.get_or_insert(now_ms);
        let energised_ms = now_ms.saturating_sub(*since);
        if energised_ms < drive.pull_in_ms as u64 {
            // Pull-in: full duty.
            if first_assert {
                defmt::debug!("coil pull-in start");
            }
            output.set_high();
            self.pwm_phase_ms = 0;
            return;
        }
        if energised_ms == drive.pull_in_ms as u64 {
            defmt::debug!("coil entering hold");
        }
        // Hold: software PWM at the configured duty.
        self.pwm_phase_ms = (self.pwm_phase_ms + 1) % Self::PWM_PERIOD_MS;
        let on_ticks = Self::PWM_PERIOD_MS * drive.hold_percent as u64 / 100;
        if self.pwm_phase_ms < on_ticks.max(1) {
            output.set_high();
        } else {
            output.set_low();
        }
    }
}

#[embassy_executor::task]
pub(crate) async fn contactor_task(
    mut negative: Output<'static>,
    mut precharge: Output<'static>,
    mut main_positive: Output<'static>,
) {
    let mut negative_coil = Coil::new();
    let mut precharge_coil = Coil::new();
    let mut main_coil = Coil::new();
    let mut command = ContactorCommand::OPEN;
    let mut now_ms = 0u64;
    loop {
        // Poll at 1 kHz so the software hold PWM has 1 ms resolution
        // while still reacting promptly to new commands.
        while let Ok(new_command) = CONTACTOR_COMMANDS.try_receive() {
            command = new_command;
        }
        negative_coil.update(
            &mut negative,
            command.negative_closed,
            now_ms,
            &board::NEGATIVE_DRIVE,
        );
        precharge_coil.update(
            &mut precharge,
            command.precharge_closed,
            now_ms,
            &board::PRECHARGE_DRIVE,
        );
        main_coil.update(
            &mut main_positive,
            command.main_positive_closed,
            now_ms,
            &board::MAIN_DRIVE,
        );
        now_ms = now_ms.wrapping_add(1);
        check_in(TASK_BIT_CONTACTOR);
        Timer::after_millis(1).await;
    }
}
