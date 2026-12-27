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
    // UDS diagnostic endpoint state: ISO-TP transport plus the service
    // dispatcher. The endpoint lives in this task because the engine —
    // which the diagnostic backend needs mutable access to for clearing
    // — is owned here exclusively.
    let mut isotp = bms_core::isotp::IsoTp::new(UDS_RX_ID as u32, UDS_TX_ID);
    let mut uds_server = bms_core::uds::UdsServer::new();
    let mut reset_at_ms: Option<u64> = None;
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

        // Diagnostic service pump. Request frames arrived since the last
        // cycle are fed into the transport; completed messages dispatch
        // through the UDS server over the live engine; response frames
        // queue into the shared CAN transmit path. Pacing note: transport
        // poll runs once per measurement cycle (~100 ms), so consecutive
        // frames of multi-frame responses emit at that cadence — slower
        // than the advertised STmin=0 is legal (STmin is a minimum), just
        // not fast. Diagnostic sessions are low-rate by nature.
        let now_ms = frame.timestamp.raw();
        uds_server.poll(now_ms);
        while let Ok(job) = DIAG_FRAMES.try_receive() {
            let incoming = bms_core::isotp::CanFrame::new(job.id, &job.data);
            let result = isotp.on_frame(&incoming, now_ms);
            if let Some(f) = result.frame {
                queue_diag_frame(f);
            }
            if result.event == Some(bms_core::isotp::Event::RxComplete) {
                let mut response = [0u8; bms_core::isotp::MAX_PAYLOAD];
                let response_len = {
                    let mut backend = bms_core::uds_backend::EngineDiagBackend {
                        engine: &mut engine,
                        output: &output,
                    };
                    uds_server.handle_request(
                        isotp.rx_payload(),
                        &mut backend,
                        now_ms,
                        &mut response,
                    )
                };
                if response_len > 0 {
                    // start_send refuses while a previous response is still
                    // segmenting; the drop is deliberate — a tester
                    // pipelining requests before the previous response
                    // completes violates ISO-TP transaction semantics, and
                    // its response times out at the tester, which retries.
                    let _ = isotp.start_send(&response[..response_len]);
                }
            }
        }
        // Pump transmit segmentation: at most a few frames per cycle.
        for _ in 0..8 {
            let result = isotp.poll(now_ms);
            match result.frame {
                Some(f) => queue_diag_frame(f),
                None => break,
            }
        }

        // Firmware-update entry: a tester entering the programming
        // session is a request to reboot into the bootloader. ISO
        // sequencing demands the positive response first, so the reset
        // is deferred — the boot flag is written immediately (even a
        // premature reset then still lands in update mode), and the
        // system reset fires once the response frames have had time to
        // emit. The flag is one-shot: the bootloader clears it.
        if uds_server.session() == bms_core::uds::Session::Programming && reset_at_ms.is_none() {
            arm_update_boot_flag();
            reset_at_ms = Some(now_ms + 500);
        }
        if let Some(deadline) = reset_at_ms
            && now_ms >= deadline
        {
            cortex_m::peripheral::SCB::sys_reset();
        }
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

/// Queues one ISO-TP output frame (standard 11-bit ID) into the shared
/// CAN transmit queue. Drop on full queue is deliberate: the diagnostic
/// transfer then times out at the tester, which retries — a slow or
/// missed diagnostic response is never safety-relevant.
fn queue_diag_frame(f: bms_core::isotp::CanFrame) {
    CAN_TX_JOBS
        .try_send(CanJob {
            id: f.id,
            data: f.data,
            extended: false,
        })
        .ok();
}

/// Writes the update-request flag into the TAMP backup register. Same
/// backup-domain access sequence as the bootloader's reader: RTC APB
/// clock plus the PWR backup-write-enable bit. The register survives
/// the soft reset, which is exactly what SRAM cannot contractually
/// guarantee.
fn arm_update_boot_flag() {
    use embassy_stm32::pac::{PWR, RCC, TAMP};
    RCC.apb1enr1().modify(|w| w.set_rtcapben(true));
    PWR.cr1().modify(|w| w.set_dbp(true));
    TAMP.bkpr(bms_core::bootflag::FLAG_REGISTER_INDEX)
        .write_value(embassy_stm32::pac::tamp::regs::Bkpr(
            bms_core::bootflag::UPDATE_REQUESTED,
        ));
    info!("update boot flag armed, reset pending");
}
