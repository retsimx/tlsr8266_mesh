//! The deployed 28-handle platform profile: its shape, discovery, identity,
//! descriptor persistence and declaration property bytes.
//!
//! These are the `tests/fixtures/gatt_compat.txt` expectations; the wire bytes
//! are the contract.

use super::*;
use crate::api::Product;
use mesh_protocol::service::TELINK_SPP_DATA_PAIR;
use tlsr8266_radio::AttrRole;

#[test]
fn legacy_profile_is_28_platform_handles_with_an_empty_product_slice() {
    let _serial = serial();
    reset_gatt();

    let profile = PlatformGatt::<TestProduct>::legacy_profile();
    assert_eq!(profile.platform.len(), 28);
    assert_eq!(profile.total_handles(), 28);
    assert!(
        profile.product.is_empty(),
        "the test product appends nothing"
    );
    for handle in 1..=28 {
        assert!(
            profile.get(handle).is_some(),
            "handle {handle} must resolve"
        );
    }
    assert!(profile.get(0).is_none(), "handle 0 is never an attribute");
    assert!(profile.get(29).is_none(), "there is no handle 29");
}

#[test]
fn discovery_reports_mtu_uuid_pairs_service_groups_and_declarations() {
    let _serial = serial();
    reset_gatt();

    // Exchange MTU: 23 bytes.
    let mtu = server()
        .handle_packet(&att_packet(0x02, 3, 0, &[]))
        .expect("mtu response");
    assert_eq!(mtu.att_mtu().opcode, 0x03);
    assert_eq!(mtu.att_mtu().mtu, [0x17, 0x00]);

    // Find Information from handle 1: format 0x01 and handle/uuid pairs.
    let info = server()
        .handle_packet(&att_packet(0x04, 5, 1, &[28, 0]))
        .expect("find info response");
    let rsp = info.att_read_rsp();
    assert_eq!(rsp.opcode, 0x05);
    assert_eq!(rsp.value[0], 1, "format byte selects 16-bit UUIDs");
    assert_eq!(u16::from_le_bytes([rsp.value[1], rsp.value[2]]), 1);
    assert_eq!(u16::from_le_bytes([rsp.value[3], rsp.value[4]]), 0x2800);
    assert_eq!(u16::from_le_bytes([rsp.value[5], rsp.value[6]]), 2);
    assert_eq!(u16::from_le_bytes([rsp.value[7], rsp.value[8]]), 0x2803);

    // Read By Group Type from handle 1: GAP 1..=6 / Device Info 7..=9.
    let groups = server()
        .handle_packet(&att_packet(0x10, 7, 1, &[28, 0, 0x00, 0x28]))
        .expect("group response");
    let rsp = groups.att_read_rsp();
    assert_eq!(rsp.opcode, 0x11);
    assert_eq!(rsp.value[0], 6, "start(2) + end(2) + uuid16(2)");
    assert_eq!(u16::from_le_bytes([rsp.value[1], rsp.value[2]]), 1);
    assert_eq!(u16::from_le_bytes([rsp.value[3], rsp.value[4]]), 6);
    assert_eq!(u16::from_le_bytes([rsp.value[5], rsp.value[6]]), 0x1800);
    assert_eq!(u16::from_le_bytes([rsp.value[7], rsp.value[8]]), 7);
    assert_eq!(u16::from_le_bytes([rsp.value[9], rsp.value[10]]), 9);
    assert_eq!(u16::from_le_bytes([rsp.value[11], rsp.value[12]]), 0x180a);

    // The 128-bit SPP service is its own group row (16..=28).
    let spp = server()
        .handle_packet(&att_packet(0x10, 7, 16, &[28, 0, 0x00, 0x28]))
        .expect("spp group response");
    let rsp = spp.att_read_rsp();
    assert_eq!(rsp.opcode, 0x11);
    assert_eq!(rsp.value[0], 20, "start(2) + end(2) + uuid128(16)");
    assert_eq!(u16::from_le_bytes([rsp.value[1], rsp.value[2]]), 16);
    assert_eq!(u16::from_le_bytes([rsp.value[3], rsp.value[4]]), 28);
    assert_eq!(
        &rsp.value[5..21],
        &mesh_protocol::service::TELINK_SPP_UUID_SERVICE[..]
    );

    // Read By Type for 0x2803: declaration rows carry properties + value handle.
    let decls = server()
        .handle_packet(&att_packet(0x08, 7, 1, &[28, 0, 0x03, 0x28]))
        .expect("declaration response");
    let rsp = decls.att_read_rsp();
    assert_eq!(rsp.opcode, 0x09);
    assert_eq!(
        rsp.value[0], 7,
        "entry: handle(2) + props(1) + value(2) + uuid(2)"
    );
    assert_eq!(u16::from_le_bytes([rsp.value[1], rsp.value[2]]), 2);
    assert_eq!(rsp.value[3], 0x02, "Device Name declaration is read-only");
    assert_eq!(u16::from_le_bytes([rsp.value[4], rsp.value[5]]), 3);
    assert_eq!(u16::from_le_bytes([rsp.value[6], rsp.value[7]]), 0x2a00);
}

#[test]
fn every_handle_serves_the_fixture_value() {
    let _serial = serial();
    reset_gatt();

    assert_eq!(read_handle(3).as_deref(), Some(&b"Telink tLight"[..]));
    assert_eq!(read_handle(4).as_deref(), Some(&b"DevName"[..]));
    assert_eq!(read_handle(6).as_deref(), Some(&[0x00, 0x00][..]));
    assert_eq!(read_handle(9).as_deref(), Some(&[0u8; 4][..]));
    assert_eq!(read_handle(11).as_deref(), Some(&b"out_of_mesh"[..]));
    assert_eq!(read_handle(13).as_deref(), Some(&b"model id 123"[..]));
    assert_eq!(read_handle(15).as_deref(), Some(&[0x22; 4][..]));
    assert_eq!(read_handle(18).as_deref(), Some(&[0u8][..]));
    assert_eq!(read_handle(19).as_deref(), Some(&[0x01, 0x00][..]));
    assert_eq!(read_handle(21).as_deref(), Some(&[0u8; 16][..]));
    assert_eq!(read_handle(22).as_deref(), Some(&b"Command"[..]));
    assert_eq!(read_handle(24).as_deref(), Some(&[0xe0; 16][..]));
    assert_eq!(read_handle(25).as_deref(), Some(&b"OTA"[..]));
    assert_eq!(read_handle(28).as_deref(), Some(&b"Pair"[..]));

    // Handle 27 answers discovery with the legacy filler; a plain read defers.
    let pair = read_by_type128(27, 27, &TELINK_SPP_DATA_PAIR).expect("pair by type");
    let rsp = pair.att_read_rsp();
    assert_eq!(rsp.opcode, 0x09);
    assert_eq!(rsp.value[0], 18);
    assert_eq!(u16::from_le_bytes([rsp.value[1], rsp.value[2]]), 27);
    assert_eq!(&rsp.value[3..19], &[0xe0; 16]);
}

#[test]
fn identity_is_clamped_and_firmware_is_little_endian() {
    let _serial = serial();
    reset_gatt();

    static LONG_NAME: [u8; 25] = [b'A'; 25];
    let mut cfg = tlsr8266_radio::radio_config();
    cfg.default_mesh_name = "abcdefghijklmnopqrst";
    let identity = crate::config::FirmwareIdentity {
        name: &LONG_NAME,
        firmware_version: 0x1234_5678,
        ..crate::config::FirmwareIdentity::default()
    };
    super::seed_identity(&identity, &cfg);

    assert_eq!(read_handle(3).as_deref(), Some(&[b'A'; 19][..]));
    assert_eq!(read_handle(11).as_deref(), Some(&b"abcdefghijklmnop"[..]));
    assert_eq!(
        read_handle(9).as_deref(),
        Some(&0x1234_5678u32.to_le_bytes()[..])
    );

    super::base::reset_identity_for_test();
    assert_eq!(read_handle(3).as_deref(), Some(&b"Telink tLight"[..]));
    assert_eq!(read_handle(11).as_deref(), Some(&b"out_of_mesh"[..]));
}

#[test]
fn seeded_identity_serves_the_fixture_bytes() {
    let _serial = serial();
    reset_gatt();

    // The deployed product composition: the same device name and mesh network
    // name the profile serves today, seeded through the identity path.
    let identity = crate::config::FirmwareIdentity {
        name: b"Telink tLight",
        firmware_version: 0,
        ..crate::config::FirmwareIdentity::default()
    };
    // Production installs the board configuration before the radio starts and
    // the profile is seeded from it; a host test must inject the same fixture
    // rather than rely on a shipped default.
    tlsr8266_radio::reset_radio_state_for_test();
    let cfg = tlsr8266_radio::radio_config();
    super::seed_identity(&identity, &cfg);

    assert_eq!(read_handle(3).as_deref(), Some(&b"Telink tLight"[..]));
    assert_eq!(read_handle(11).as_deref(), Some(&b"out_of_mesh"[..]));
    assert_eq!(read_handle(9).as_deref(), Some(&[0u8; 4][..]));
    assert_eq!(
        read_handle(13).as_deref(),
        Some(&b"model id 123"[..]),
        "the model-number characteristic stays the static profile value"
    );

    super::base::reset_identity_for_test();
}

#[test]
fn response_matrix_matches_the_att_case_fixture() {
    let _serial = serial();
    reset_gatt();

    // Silent: non-ATT channel, unsupported opcode, malformed handles.
    let mut off_channel = att_packet(0x02, 3, 0, &[]);
    off_channel.head_mut().chan_id = 5;
    assert!(server().handle_packet(&off_channel).is_none());
    assert!(server()
        .handle_packet(&att_packet(0x1e, 3, 0, &[]))
        .is_none());
    assert!(server()
        .handle_packet(&att_packet(0x0a, 3, 0, &[]))
        .is_none());
    assert!(server()
        .handle_packet(&att_packet(0x0a, 3, 29, &[]))
        .is_none());
    assert!(server()
        .handle_packet(&att_packet(0x0a, 3, 0x0300, &[]))
        .is_none());

    // Silent writes: handle 0, handle 1, out of range, high byte.
    assert!(server()
        .handle_packet(&att_packet(0x12, 5, 0, &[1, 0]))
        .is_none());
    assert!(server()
        .handle_packet(&att_packet(0x12, 5, 1, &[1, 0]))
        .is_none());
    assert!(server()
        .handle_packet(&att_packet(0x12, 5, 29, &[1, 0]))
        .is_none());
    assert!(server()
        .handle_packet(&att_packet(0x12, 5, 0x0300, &[1, 0]))
        .is_none());

    // A write request to a read-only attribute is acknowledged, not applied.
    let ack = server()
        .handle_packet(&att_packet(0x12, 4, 3, &[0xaa]))
        .expect("read-only write is acknowledged");
    assert_eq!(ack.att_write_rsp().opcode, 0x13);
    assert_eq!(read_handle(3).as_deref(), Some(&b"Telink tLight"[..]));

    // Discovery range errors become ATT errors, never silent success.
    assert_att_error(
        server().handle_packet(&att_packet(0x04, 5, 0, &[28, 0])),
        0x04,
        0x0a,
    );
    assert_att_error(
        server().handle_packet(&att_packet(0x04, 5, 5, &[3, 0])),
        0x04,
        0x0a,
    );
    assert_att_error(
        server().handle_packet(&att_packet(0x06, 9, 1, &[28, 0, 0x00, 0x28, 0xff, 0xff])),
        0x06,
        0x0a,
    );
    assert_att_error(
        server().handle_packet(&att_packet(0x08, 7, 1, &[28, 0, 0xff, 0xff])),
        0x08,
        0x0a,
    );
    let mut unknown128 = [0u8; 18];
    unknown128[..2].copy_from_slice(&28u16.to_le_bytes());
    unknown128[2..].copy_from_slice(&[0xaa; 16]);
    assert_att_error(
        server().handle_packet(&att_packet(0x08, 21, 1, &unknown128)),
        0x08,
        0x0a,
    );
    assert_att_error(
        server().handle_packet(&att_packet(0x10, 7, 0, &[28, 0, 0x00, 0x28])),
        0x10,
        0x0a,
    );
    assert_att_error(
        server().handle_packet(&att_packet(0x10, 7, 5, &[3, 0, 0x00, 0x28])),
        0x10,
        0x0a,
    );
    assert_att_error(
        server().handle_packet(&att_packet(0x10, 7, 1, &[28, 0, 0x34, 0x12])),
        0x10,
        0x0a,
    );
}

#[test]
fn cccd_defaults_enabled_persists_writes_and_rejects_short_values() {
    let _serial = serial();
    reset_gatt();

    assert_eq!(read_handle(19).as_deref(), Some(&[0x01, 0x00][..]));

    let written = server()
        .handle_packet(&att_packet(0x12, 5, 19, &[0x02, 0x00]))
        .expect("cccd write response");
    assert_eq!(written.att_write_rsp().opcode, 0x13);
    assert_eq!(read_handle(19).as_deref(), Some(&[0x02, 0x00][..]));

    assert_att_error(
        server().handle_packet(&att_packet(0x12, 4, 19, &[0x01])),
        0x12,
        0x0d,
    );
    assert_eq!(
        read_handle(19).as_deref(),
        Some(&[0x02, 0x00][..]),
        "a rejected short write must not mutate the CCCD"
    );
}

#[test]
fn characteristic_declarations_pin_the_fixture_property_bytes() {
    let profile = PlatformGatt::<TestProduct>::legacy_profile();

    // Fixture rows 2, 17, 20, 23 and 26: one declaration row per
    // characteristic. These property bytes are wire contract, not decoration.
    for (handle, expected) in [
        (2u16, 0x02u8),
        (17, 0x1a),
        (20, 0x0e),
        (23, 0x06),
        (26, 0x0a),
    ] {
        match profile
            .get(handle)
            .unwrap_or_else(|| panic!("handle {handle} must resolve"))
            .role
        {
            AttrRole::CharacteristicDecl { properties, .. } => assert_eq!(
                properties, expected,
                "handle {handle} declaration properties must match the fixture"
            ),
            other => panic!("handle {handle} is not a characteristic declaration: {other:?}"),
        }
    }
}

#[test]
fn test_product_owns_no_attributes() {
    assert!(<TestProduct as Product>::PROFILE.is_empty());
    assert_eq!(
        <TestProduct as Product>::PROFILE.len(),
        0,
        "the empty product slice is the third side of the two-slice contract"
    );
}
