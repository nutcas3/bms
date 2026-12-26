//! HIL frame recording: replays a scenario and captures the exact CAN
//! frame timeline in the v1 replay format specified in
//! `todos/hil-design.md`. The encoding path is the shared core function
//! `encode_scheduled_frames`, so recordings match production firmware
//! behavior bit for bit.

use bms_core::telemetry::{CanIdLayout, encode_command_frame, encode_scheduled_frames};
use bms_core::{BmsEngine, PackConfig};
use bms_hal::Milliseconds;

use crate::scenarios::Scenario;
use crate::scenarios::scenario_stimulus;

/// One line of the replay timeline.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct HilFrame {
    pub timestamp_ms: u64,
    /// `true` = frame the BMS-under-test transmits (host captures);
    /// `false` = frame the host injects into the BMS.
    pub tx: bool,
    pub can_id: u32,
    pub data: [u8; 8],
}

pub const FORMAT_HEADER: &str = "# bms-hil replay format v1 — CSV, one frame per line\n# timestamp_ms,direction,can_id_hex,dlc,data_hex";

/// Formats one frame as a v1 CSV line (no trailing newline).
pub fn format_frame_line(frame: &HilFrame) -> String {
    let mut hex = String::with_capacity(16);
    for byte in frame.data {
        hex.push_str(&format!("{byte:02X}"));
    }
    format!(
        "{},{},{:X},8,{}",
        frame.timestamp_ms,
        if frame.tx { "tx" } else { "rx" },
        frame.can_id,
        hex
    )
}

/// Parses one v1 CSV line. Returns `None` for comments, blank lines, and
/// malformed rows — the format is strict about field count but tolerant
/// of whitespace.
pub fn parse_frame_line(line: &str) -> Option<HilFrame> {
    let line = line.trim();
    if line.is_empty() || line.starts_with('#') {
        return None;
    }
    let fields: Vec<&str> = line.split(',').collect();
    if fields.len() != 5 {
        return None;
    }
    let timestamp_ms = fields[0].trim().parse().ok()?;
    let tx = match fields[1].trim() {
        "tx" => true,
        "rx" => false,
        _ => return None,
    };
    let can_id = u32::from_str_radix(fields[2].trim(), 16).ok()?;
    let dlc: usize = fields[3].trim().parse().ok()?;
    if dlc != 8 {
        return None;
    }
    let hex = fields[4].trim();
    if hex.len() != 16 {
        return None;
    }
    let mut data = [0u8; 8];
    for index in 0..8 {
        data[index] = u8::from_str_radix(&hex[index * 2..index * 2 + 2], 16).ok()?;
    }
    Some(HilFrame {
        timestamp_ms,
        tx,
        can_id,
        data,
    })
}

/// Runs a scenario recording both directions of the CAN timeline:
/// injected host commands become `rx` rows and every frame the schedule
/// emits becomes a `tx` row at its tick timestamp.
pub fn record_scenario(
    config: PackConfig,
    scenario: Scenario,
    steps: usize,
    dt_ms: u64,
) -> Vec<HilFrame> {
    let mut engine = BmsEngine::new(config.clone()).expect("valid profile");
    let mut stimulus = scenario_stimulus(scenario, config.clone());
    let ids = CanIdLayout::default();
    let mut frames = Vec::new();
    for step in 0..steps {
        let now = step as u64 * dt_ms;
        let (frame, command) = stimulus.tick(now);
        if let Some(data) = encode_command_frame(command) {
            frames.push(HilFrame {
                timestamp_ms: now,
                tx: false,
                can_id: ids.host_command,
                data,
            });
        }
        let output = engine.step(&frame, command, Milliseconds(now));
        encode_scheduled_frames(
            output.frame_schedule,
            &output.telemetry,
            &frame,
            output.charger_command,
            output.newest_dtc,
            &ids,
            |scheduled| {
                frames.push(HilFrame {
                    timestamp_ms: now,
                    tx: true,
                    can_id: scheduled.id,
                    data: scheduled.data,
                });
            },
        );
        stimulus.advance(&output, now, dt_ms);
    }
    frames
}

/// Serializes a timeline as the v1 format including the header comment.
pub fn format_timeline(frames: &[HilFrame]) -> String {
    let mut out = String::from(FORMAT_HEADER);
    out.push('\n');
    for frame in frames {
        out.push_str(&format_frame_line(frame));
        out.push('\n');
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn record_format_roundtrip() {
        let frame = HilFrame {
            timestamp_ms: 12340,
            tx: false,
            can_id: 0x1806_E5F4,
            data: [0xDE, 0xAD, 0xBE, 0xEF, 0, 1, 2, 3],
        };
        let line = format_frame_line(&frame);
        assert_eq!(line, "12340,rx,1806E5F4,8,DEADBEEF00010203");
        let parsed = parse_frame_line(&line).expect("roundtrip parses");
        assert_eq!(parsed, frame);
    }

    #[test]
    fn parse_skips_comments_and_blanks() {
        assert!(parse_frame_line("# comment").is_none());
        assert!(parse_frame_line("").is_none());
        assert!(parse_frame_line("   ").is_none());
    }

    #[test]
    fn parse_rejects_malformed() {
        assert!(parse_frame_line("1,tx,100").is_none());
        assert!(parse_frame_line("1,sideways,100,8,0000000000000000").is_none());
        assert!(parse_frame_line("1,tx,100,4,0000000000000000").is_none());
        assert!(parse_frame_line("1,tx,100,8,ZZZZZZZZZZZZZZZZ").is_none());
    }

    #[test]
    fn record_scenario_emits_frames() {
        let frames = record_scenario(
            bms_core::profiles::synthetic_test(),
            Scenario::NormalDischarge,
            200,
            10,
        );
        assert!(!frames.is_empty());
        // The enable command at t=20 must appear as an rx row.
        assert!(
            frames
                .iter()
                .any(|f| !f.tx && f.timestamp_ms == 20 && f.data[0] == 1),
            "enable command recorded as rx frame"
        );
        // Fast frames appear on the tx side.
        assert!(frames.iter().any(|f| f.tx && f.can_id == 0xB000));
    }
}
