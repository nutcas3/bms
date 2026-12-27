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
                    extended: true,
                })
                .ok();
        },
    );
}

#[embassy_executor::task]
pub(crate) async fn can_tx_task(mut tx: can::CanTx<'static>) {
    loop {
        let job = CAN_TX_JOBS.receive().await;
        let frame = if job.extended {
            can::frame::Frame::new_extended(job.id, &job.data)
        } else {
            can::frame::Frame::new_standard(job.id as u16, &job.data)
        };
        if let Ok(frame) = frame {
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
                // Diagnostic requests (standard 11-bit ID matching the UDS
                // endpoint) route to the protection task, which owns the
                // engine and therefore the diagnostic backend.
                use embedded_can::Id;
                if let Id::Standard(std) = envelope.frame.id()
                    && std.as_raw() == UDS_RX_ID
                {
                    let mut job_data = [0u8; 8];
                    let len = data.len().min(8);
                    job_data[..len].copy_from_slice(&data[..len]);
                    DIAG_FRAMES
                        .try_send(CanJob {
                            id: std.as_raw() as u32,
                            data: job_data,
                            extended: false,
                        })
                        .ok();
                } else if let Some(command) = decode_command_frame(data) {
                    info!("can command decoded");
                    HOST_COMMANDS.try_send(command).ok();
                }
            }
            Err(_) => info!("can rx error"),
        }
        check_in(TASK_BIT_CAN_RX);
    }
}
