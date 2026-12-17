//! Charger-control abstraction and the Elcon UHF CAN protocol profile.
//!
//! The core knows nothing about specific chargers; a `ChargerProfile`
//! translates the generic `ChargerCommand` into bus frames and decodes
//! charger status frames back into a vendor-independent `ChargerStatus`.

use bms_hal::{ChargerCommand, MilliAmps, MilliVolts};

/// Vendor-independent charger status decoded from a status frame.
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct ChargerStatus {
    pub output_voltage: MilliVolts,
    pub output_current: MilliAmps,
    pub hardware_failure: bool,
    pub overheating: bool,
    pub input_voltage_fault: bool,
    /// Charger reports no battery connected (or reverse polarity on some
    /// models), meaning our enable command cannot take effect.
    pub no_battery: bool,
    pub communication_timeout: bool,
}

impl ChargerStatus {
    /// Any flag that must stop charging immediately.
    pub fn is_faulted(&self) -> bool {
        self.hardware_failure || self.overheating || self.input_voltage_fault || self.no_battery
    }
}

/// Translation layer between the generic charger model and a specific
/// charger family's CAN protocol.
pub trait ChargerProfile {
    /// CAN identifier used for commands toward the charger.
    fn command_id(&self) -> u32;
    /// CAN identifier the charger uses for status broadcasts.
    fn status_id(&self) -> u32;
    /// Encodes the BMS charge request into the charger-specific frame.
    fn encode_command(&self, command: &ChargerCommand) -> [u8; 8];
    /// Decodes a charger status frame. Returns `None` when the frame layout
    /// is not a valid status message for this profile.
    fn decode_status(&self, data: &[u8]) -> Option<ChargerStatus>;
}

/// Elcon UHF/TC charger profile. Frame layout follows the publicly
/// documented reverse-engineered format (see karlding/elcon-charger-dbc and
/// collin80/bms): commands on 0x1806E5F4, status on 0x18FF50E5, both using
/// big-endian voltage/current in 0.1 units and a flag byte.
///
/// NOTE: the exact flag bit meanings must be validated against the DBC
/// before relying on them in production; they are marked in decode_status.
#[derive(Copy, Clone, Debug, Default)]
pub struct ElconUhfProfile;

impl ChargerProfile for ElconUhfProfile {
    fn command_id(&self) -> u32 {
        0x1806_E5F4
    }

    fn status_id(&self) -> u32 {
        0x18FF_50E5
    }

    fn encode_command(&self, command: &ChargerCommand) -> [u8; 8] {
        let voltage_dv = (command.target_voltage.raw() / 100).clamp(0, u16::MAX as i32) as u16;
        let current_da = (command.current_limit.raw() / 100).clamp(0, u16::MAX as i32) as u16;
        [
            (voltage_dv >> 8) as u8,
            (voltage_dv & 0xff) as u8,
            (current_da >> 8) as u8,
            (current_da & 0xff) as u8,
            // Elcon semantics: 0 = start charging, 1 = stop/inhibit.
            if command.enabled { 0 } else { 1 },
            0,
            0,
            0,
        ]
    }

    fn decode_status(&self, data: &[u8]) -> Option<ChargerStatus> {
        if data.len() < 5 {
            return None;
        }
        let voltage_dv = u16::from_be_bytes([data[0], data[1]]) as i32;
        let current_da = u16::from_be_bytes([data[2], data[3]]) as i32;
        let flags = data[4];
        Some(ChargerStatus {
            output_voltage: MilliVolts(voltage_dv * 100),
            output_current: MilliAmps(current_da * 100),
            // Bit meanings per public reverse engineering; validate against
            // the DBC before production use.
            hardware_failure: flags & 0x01 != 0,
            overheating: flags & 0x02 != 0,
            input_voltage_fault: flags & 0x04 != 0,
            no_battery: flags & 0x08 != 0,
            communication_timeout: false,
        })
    }
}

/// End-of-charge taper detection: charging is considered complete when the
/// pack voltage has reached at least `voltage_percent` of the target while
/// the actual charge current has fallen below `taper_current`. This is the
/// standard CV-phase tail detection used by simple CAN chargers without a
/// dedicated "done" indication.
pub fn taper_detected(
    target_voltage: MilliVolts,
    voltage_percent: u32,
    pack_voltage: MilliVolts,
    charge_current: MilliAmps,
    taper_current: MilliAmps,
) -> bool {
    let threshold = target_voltage.raw() as i64 * voltage_percent as i64 / 100;
    pack_voltage.raw() as i64 >= threshold
        && charge_current.raw().abs() <= taper_current.raw().abs()
}
