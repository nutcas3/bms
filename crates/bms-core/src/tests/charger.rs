use super::*;

#[test]
fn elcon_command_encoding_matches_documented_layout() {
    use crate::charger::{ChargerProfile, ElconUhfProfile};
    use bms_hal::ChargerCommand;
    let profile = ElconUhfProfile;
    // 58.4 V target, 10.0 A limit, enabled.
    let command = ChargerCommand {
        enabled: true,
        target_voltage: MilliVolts(58_400),
        current_limit: MilliAmps(10_000),
    };
    let frame = profile.encode_command(&command);
    assert_eq!(&frame[..2], &584u16.to_be_bytes());
    assert_eq!(&frame[2..4], &100u16.to_be_bytes());
    assert_eq!(frame[4], 0, "enabled must encode as 0 per Elcon semantics");

    let inhibited = profile.encode_command(&ChargerCommand {
        enabled: false,
        ..command
    });
    assert_eq!(inhibited[4], 1, "disabled must encode as inhibit flag");
    assert_eq!(profile.command_id(), 0x1806_E5F4);
}

#[test]
fn elcon_status_decoding_roundtrips_flags_and_measurements() {
    use crate::charger::{ChargerProfile, ElconUhfProfile};
    let profile = ElconUhfProfile;
    // 57.9 V output, 3.2 A, overheating flag (bit 1).
    let frame = [0x02, 0x43, 0x00, 0x20, 0x02, 0, 0, 0];
    let status = profile.decode_status(&frame).unwrap();
    assert_eq!(status.output_voltage.raw(), 57_900);
    assert_eq!(status.output_current.raw(), 3_200);
    assert!(status.overheating);
    assert!(status.is_faulted());
    assert!(!status.hardware_failure);

    let clean = profile
        .decode_status(&[0x02, 0x43, 0x00, 0x20, 0x00, 0, 0, 0])
        .unwrap();
    assert!(!clean.is_faulted());
    assert!(
        profile.decode_status(&[0x01]).is_none(),
        "truncated frames rejected"
    );
}

#[test]
fn taper_detection_requires_both_voltage_and_current_conditions() {
    use crate::charger::taper_detected;
    let target = MilliVolts(58_400);
    // At target voltage with tail current: complete.
    assert!(taper_detected(
        target,
        98,
        MilliVolts(58_000),
        MilliAmps(-800),
        MilliAmps(1_000)
    ));
    // Same current but voltage too low: not complete.
    assert!(!taper_detected(
        target,
        98,
        MilliVolts(50_000),
        MilliAmps(-800),
        MilliAmps(1_000)
    ));
    // Voltage fine but current still high: not complete.
    assert!(!taper_detected(
        target,
        98,
        MilliVolts(58_000),
        MilliAmps(-5_000),
        MilliAmps(1_000)
    ));
}
