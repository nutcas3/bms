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
        ENGINE_STATE.store(output.state as u8, Ordering::Release);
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

/// Executes the sleep-entry ordering contract and the stop-mode cycle.
///
/// The contract (plan item 16b step 3), enforced in order:
///   1. engine observed in DeepSleep for a settling window — during which
///      the contactor sequencer reaches idle-open and the balancing PWM
///      is masked off by the core itself
///   2. one more measurement/telemetry cycle so the final shutdown frame
///      (state = DeepSleep) is actually transmitted before the bus goes
///      quiet
///   3. ENTERING_STOP set — the acquisition task pauses AFE transactions,
///      and the chain self-sleeps within ~2 s (validated: no explicit
///      chain-sleep command exists)
///   4. STOP1 entry with charger-detect EXTI armed; wake restores clocks
///      and execution resumes here
///
/// Never force-sleeps live: step 1's settling window double-acts as the
/// welded-hardware guard — if the engine cannot reach or hold DeepSleep
/// the window never completes and the supervisor simply keeps waiting.
#[embassy_executor::task]
pub(crate) async fn sleep_supervisor_task() {
    const DEEP_SLEEP_DISCRIMINANT: u8 = bms_core::PackState::DeepSleep as u8;
    /// Settling window: contactor sequencing (worst case precharge
    /// backout ~1 s) plus margin, and long enough for the final
    /// shutdown frame to hit the bus (slow frame period 1 s).
    const SETTLE_MS: u64 = 2_500;
    loop {
        let state = ENGINE_STATE.load(Ordering::Acquire);
        if state != DEEP_SLEEP_DISCRIMINANT {
            Timer::after_millis(200).await;
            continue;
        }
        // Engine is in DeepSleep: hold the observation across the
        // settling window. If the engine leaves DeepSleep (wake command
        // arrived meanwhile), abort and restart observation.
        let mut settled = 0u64;
        let mut aborted = false;
        while settled < SETTLE_MS {
            Timer::after_millis(100).await;
            if ENGINE_STATE.load(Ordering::Acquire) != DEEP_SLEEP_DISCRIMINANT {
                aborted = true;
                break;
            }
            settled += 100;
        }
        if aborted {
            continue;
        }
        info!("deep sleep settled, entering stop1");
        // The supervisor blocks in the stop call until a wake interrupt
        // fires; clock restore happens inside before it returns.
        sleep::sleep_until_wake();
        info!("woke from stop1, resuming");
    }
}
