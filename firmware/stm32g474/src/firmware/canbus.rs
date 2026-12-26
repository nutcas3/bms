use super::*;

pub(crate) fn queue_scheduled_frames(
    schedule: FrameSchedule,
    telemetry: &TelemetrySnapshot,
    frame: &MeasurementFrame,
    charger: bms_hal::ChargerCommand,
    newest_dtc: Option<(u16, u16, u8)>,
) {
    // Shared core encoder: the HIL recording path in bms-sim uses the
    // same function, so recordings are bit-identical to what this
    // firmware transmits. The CAN identifier constants above are kept
    // in sync with CanIdLayout::default — a mismatch here would break
    // the recording fidelity contract.
    let ids = bms_core::telemetry::CanIdLayout::default();
    bms_core::telemetry::encode_scheduled_frames(
        schedule,
        telemetry,
        frame,
        charger,
        newest_dtc,
        &ids,
        |scheduled| {
            CAN_TX_JOBS
                .try_send(CanJob {
                    id: scheduled.id,
                    data: scheduled.data,
                })
                .ok();
        },
    );
}

#[embassy_executor::task]
pub(crate) async fn can_tx_task(mut tx: can::CanTx<'static>) {
    loop {
        let job = CAN_TX_JOBS.receive().await;
        if let Ok(frame) = can::frame::Frame::new_extended(job.id, &job.data) {
            let _ = tx.write(&frame).await;
        }
        check_in(TASK_BIT_CAN_TX);
    }
}

#[embassy_executor::task]
pub(crate) async fn can_rx_task(mut rx: can::CanRx<'static>) {
    loop {
        match rx.read().await {
            Ok(envelope) => {
                let data = envelope.frame.data();
                if let Some(command) = decode_command_frame(data) {
                    info!("can command decoded");
                    HOST_COMMANDS.try_send(command).ok();
                }
            }
            Err(_) => info!("can rx error"),
        }
        check_in(TASK_BIT_CAN_RX);
    }
}
