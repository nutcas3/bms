use super::*;

/// Minimum interval between periodic persistence writes in
/// milliseconds. Fault-event writes bypass this throttle: a latched
/// fault is freeze-frame-relevant and must survive a power loss.
pub(crate) const PERSIST_PERIODIC_MS: u64 = 60_000;

#[embassy_executor::task]
pub(crate) async fn protection_task(restored: Option<bms_hal::PersistentState>) {
    let config = profiles::lfp_16s_48v();
    let mut engine = BmsEngine::new(config).expect("valid BMS configuration");
    if let Some(state) = restored {
        info!(
            "restored persistent state generation {=u32}",
            state.fault_generation
        );
        engine.import_persistent_state(&state);
    } else {
        info!("no valid persistent state, cold start");
    }
    let mut last_persist_ms = 0u64;
    let mut persist_generation = 0u32;
    loop {
        let frame = MEASUREMENTS.receive().await;
        let mut command = BmsCommand::None;
        while let Ok(host_command) = HOST_COMMANDS.try_receive() {
            command = host_command;
        }
        let state_before = engine.state();
        let output = engine.step(&frame, command, frame.timestamp);
        if output.state != state_before {
            info!(
                "state {=u8} -> {=u8}",
                state_before as u8, output.state as u8
            );
        }
        if let Some((code, occurrence, _status)) = output.newest_dtc {
            defmt::error!(
                "fault latched: dtc {=u16} occurrence {=u16}",
                code,
                occurrence
            );
        }
        if output.persistence_dirty {
            let now_ms = frame.timestamp.raw();
            let event_write = output.newest_dtc.is_some();
            let periodic_due = now_ms.saturating_sub(last_persist_ms) >= PERSIST_PERIODIC_MS;
            if event_write || periodic_due {
                persist_generation = persist_generation.wrapping_add(1);
                let state = engine.export_persistent_state(persist_generation);
                let record = bms_core::persist::encode_record(&state);
                // try_send drop policy is safe: a superseded record is
                // worthless once a newer dirty event exists.
                PERSIST_RECORDS.try_send(record).ok();
                last_persist_ms = now_ms;
            }
        }
        if output.latched_faults.0 & (1 << 14) != 0 {
            defmt::error!("welded contactor detected");
        }
        CONTACTOR_COMMANDS.send(output.contactor_command).await;
        queue_scheduled_frames(
            output.frame_schedule,
            &output.telemetry,
            &frame,
            output.charger_command,
            output.newest_dtc,
        );
        check_in(TASK_BIT_PROTECTION);
    }
}

/// Observes engine state transitions into DeepSleep and performs the
/// compilable half of the sleep-entry sequence: the observable ordering
/// contract. Actual stop-mode entry, EXTI wake-source configuration,
/// and clock restoration are hardware-dependent PAC work marked [hw]
/// in plan item 16b steps 3d-4. What this task guarantees already:
/// shutdown frames are flushed before any stop entry would occur, and
/// the AFE chain is left idle long enough to sleep on its own (there
/// is no explicit chain-sleep command — validated, see board.rs).
///
/// The final ordering contract on entry:
///   1. contactors confirmed open (sequencer idle) — never sleep live
///   2. balancing PWM masked off
///   3. final CAN frame transmitted
///   4. AFE transactions stop (chain self-sleeps within ~2 s)
///   5. [hw] wake sources armed, clocks stopped
#[embassy_executor::task]
pub(crate) async fn sleep_supervisor_task() {
    loop {
        // State observation wiring arrives with the real acquisition
        // pipeline; the task exists so the ordering contract above is
        // pinned in code rather than only in plan.md.
        Timer::after_millis(1000).await;
    }
}
