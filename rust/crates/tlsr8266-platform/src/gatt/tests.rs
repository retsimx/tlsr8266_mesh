//! Response-matrix tests for the platform-owned legacy GATT profile.
//!
//! Every assertion is derived from `tests/fixtures/gatt_compat.txt`: handle
//! values, group ends, property bytes, descriptor text and the `att.case.*`
//! behaviours (deferred pair read, consume-on-read, silent vs ATT error).
//!
//! Host tests share process-wide statics, so each test starts from a known reset
//! and they are serialised against each other.

use core::sync::atomic::{AtomicU32, Ordering};
use std::sync::Mutex;

use mesh_protocol::mesh_types::OtaState;
use mesh_protocol::packet_types::{Packet, PacketAttRawValue, PacketL2capHead};
use mesh_protocol::platform::PAIR_OP_EXCHANGE_RANDOM;
use mesh_protocol::service::{
    TELINK_SPP_DATA_CLIENT2SERVER, TELINK_SPP_DATA_OTA, TELINK_SPP_DATA_PAIR,
};
use tlsr8266_hal::common::sync::SimplifyLS;
use tlsr8266_radio::{AttrPermissions, AttrRole, AttrUuid, CompiledAttr, GattServer};

use super::{AttrBinding, PlatformGatt};
use crate::api::{
    MeshRequest, MeshResponse, PlatformEvent, Product, ProductAttribute, ProductResult,
    RebootIndication, StatusRequest, StatusResponse, UartRequest, UartResponse,
};
use crate::ota::test_product::TestProduct;

static GATT_SERIAL: Mutex<()> = Mutex::new(());

fn serial() -> std::sync::MutexGuard<'static, ()> {
    GATT_SERIAL
        .lock()
        .unwrap_or_else(|error| error.into_inner())
}

/// Restore every GATT-owned global, then serve the power-on defaults.
fn reset_gatt() {
    super::base::reset_identity_for_test();
}

fn att_packet(opcode: u8, l2cap_len: u16, handle: u16, value: &[u8]) -> Packet {
    let mut raw = [0u8; 30];
    let copy_len = value.len().min(raw.len());
    raw[..copy_len].copy_from_slice(&value[..copy_len]);
    Packet {
        att_val: PacketAttRawValue {
            head: PacketL2capHead {
                dma_len: 0,
                _type: 2,
                rf_len: 0,
                l2cap_len,
                chan_id: 4,
            },
            opcode,
            handle: handle as u8,
            handle1: (handle >> 8) as u8,
            value: raw,
        },
    }
}

fn server() -> GattServer<PlatformGatt<TestProduct>> {
    GattServer::new(PlatformGatt::<TestProduct>::legacy_profile())
}

/// Read one handle and return the served value bytes.
fn read_handle(handle: u16) -> Option<Vec<u8>> {
    let response = server().handle_packet(&att_packet(0x0a, 3, handle, &[]))?;
    let len = response.head().l2cap_len as usize - 1;
    let rsp = response.att_read_rsp();
    assert_eq!(rsp.opcode, 0x0b);
    Some(rsp.value[..len].to_vec())
}

/// Read By Type for a 128-bit UUID starting at `start`; single-value response.
fn read_by_type128(start: u16, end: u16, uuid: &[u8; 16]) -> Option<Packet> {
    let mut value = [0u8; 18];
    value[0..2].copy_from_slice(&end.to_le_bytes());
    value[2..18].copy_from_slice(uuid);
    server().handle_packet(&att_packet(0x08, 21, start, &value))
}

fn assert_att_error(response: Option<Packet>, request_opcode: u8, reason: u8) {
    let response = response.expect("expected an ATT error response");
    let rsp = response.att_err_rsp();
    assert_eq!(rsp.opcode, 0x01, "error response opcode");
    assert_eq!(rsp.err_opcode, request_opcode, "failed request opcode");
    assert_eq!(rsp.err_reason, reason, "ATT error reason");
}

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
fn mesh_status_write_is_gated_and_a_long_write_uses_the_mask_path() {
    let _serial = serial();
    reset_gatt();
    crate::mesh::security::reset_security_state_for_test();
    crate::mesh::node::reset_for_test();
    crate::mesh::node::MESH_NODE_MAX.set(2);

    // Unauthenticated: the ACK is sent but the status buffer never changes.
    let ack = server()
        .handle_packet(&att_packet(0x12, 7, 18, &[0x05, 0, 0, 0]))
        .expect("an unauthenticated status write is still acknowledged");
    assert_eq!(ack.att_write_rsp().opcode, 0x13);
    assert_eq!(read_handle(18).as_deref(), Some(&[0u8][..]));
    assert!(!crate::mesh::node::MESH_NODE_REPORT_ENABLE.get());

    crate::mesh::security::set_paired_login(true);

    // Short write (l2cap_len <= 4): only the enable flag is set.
    let ack = server()
        .handle_packet(&att_packet(0x12, 4, 18, &[0x01]))
        .expect("authenticated status write response");
    assert_eq!(ack.att_write_rsp().opcode, 0x13);
    assert_eq!(read_handle(18).as_deref(), Some(&[0x01][..]));
    assert!(crate::mesh::node::MESH_NODE_REPORT_ENABLE.get());
    let bulk = crate::mesh::node::report_mask_for_test();
    assert_eq!(bulk[0], 0x3, "a short write bulk-enables every known node");
    assert!(bulk[1..].iter().all(|&word| word == 0));

    // Long write (l2cap_len > 4): the mask path runs. The selected addresses
    // match no node, so the mask stays empty instead of being bulk-enabled.
    crate::mesh::node::reset_for_test();
    crate::mesh::node::MESH_NODE_MAX.set(2);
    let ack = server()
        .handle_packet(&att_packet(0x12, 7, 18, &[0x01, 0x22, 0x33, 0x44]))
        .expect("authenticated long status write response");
    assert_eq!(ack.att_write_rsp().opcode, 0x13);
    assert_eq!(read_handle(18).as_deref(), Some(&[0x01][..]));
    assert!(crate::mesh::node::MESH_NODE_REPORT_ENABLE.get());
    assert!(
        crate::mesh::node::report_mask_for_test()
            .iter()
            .all(|&word| word == 0),
        "the long write must take the selective mask path, not bulk enable"
    );

    crate::mesh::security::set_paired_login(false);
    crate::mesh::node::reset_for_test();
    reset_gatt();
}

#[test]
fn spp_write_command_reaches_the_typed_mesh_rx_queue() {
    let _serial = serial();
    reset_gatt();
    crate::mesh::security::reset_security_state_for_test();
    crate::mesh::queues::reset_for_test();

    let mut payload = [0u8; 20];
    for (index, byte) in payload.iter_mut().enumerate() {
        *byte = index as u8;
    }
    let write = att_packet(0x52, 23, 21, &payload);

    // Unauthenticated writes never reach the bridge.
    assert!(server().handle_packet(&write).is_none());
    assert_eq!(crate::mesh::queues::MESH_RX_CHANNEL.len(), 0);

    crate::mesh::security::set_paired_login(true);
    assert!(
        server().handle_packet(&write).is_none(),
        "a write command has no ATT response"
    );

    let queued_frame = crate::mesh::queues::MESH_RX_CHANNEL
        .try_receive()
        .expect("the authenticated command must enter mesh RX");
    assert!(matches!(
        queued_frame.tag,
        tlsr8266_radio::FrameIngressTag::GattBridge
    ));
    assert!(!queued_frame.rf_validated);
    let queued = queued_frame.packet;
    let head = queued.head();
    let l2cap_len = head.l2cap_len;
    let rf_len = head.rf_len;
    let dma_len = head.dma_len;
    let chan_id = head.chan_id;
    assert_eq!(l2cap_len, 23);
    assert_eq!(rf_len, 27);
    assert_eq!(dma_len, 29);
    assert_eq!(chan_id, 4);
    let queued_write = queued.att_write();
    assert_eq!(queued_write.opcode, 0x52);
    assert_eq!(queued_write.handle, 21);
    assert_eq!(queued_write.handle1, 0);
    assert_eq!(&queued_write.value.sno[..], &payload[0..3]);
    assert_eq!(&queued_write.value.src[..], &payload[3..5]);
    assert_eq!(&queued_write.value.dst[..], &payload[5..7]);
    assert_eq!(
        &queued_write.value.val[..payload.len() - 7],
        &payload[7..],
        "the ATT payload crosses the adapter byte for byte"
    );

    crate::mesh::security::set_paired_login(false);
    crate::mesh::queues::reset_for_test();
}

#[test]
fn ota_write_reaches_the_engine_and_a_completed_read_arms_termination() {
    let _serial = serial();
    reset_gatt();
    crate::mesh::security::reset_security_state_for_test();
    crate::ota::engine::reset_for_test();
    crate::mesh::security::set_paired_login(true);

    // One valid bridge frame: index (2) + 16 payload bytes + CRC-16 over 18.
    let mut frame = [0xA5u8; 20];
    frame[0..2].copy_from_slice(&0u16.to_le_bytes());
    let crc = mesh_protocol::crc::crc16(&frame[0..18]).to_le_bytes();
    frame[18..20].copy_from_slice(&crc);

    let ack = server()
        .handle_packet(&att_packet(0x12, 23, 24, &frame))
        .expect("OTA write response");
    assert_eq!(ack.att_write_rsp().opcode, 0x13);
    assert!(
        crate::ota::engine::is_gatt_ota_in_progress(),
        "the write must start a GATT OTA session"
    );
    assert_eq!(
        crate::ota::engine::staged_slot_count(),
        1,
        "the payload must reach the shared OTA window"
    );

    // Discovery (Read By Type) must not terminate the transfer.
    crate::ota::engine::set_finished_flag_for_test(OtaState::Ok);
    let discovered = read_by_type128(24, 24, &TELINK_SPP_DATA_OTA).expect("OTA by type");
    assert_eq!(discovered.att_read_rsp().opcode, 0x09);
    assert!(!crate::ota::engine::is_termination_requested());

    // A plain read is the terminate notification request.
    assert_eq!(read_handle(24).as_deref(), Some(&[0xe0; 16][..]));
    assert!(crate::ota::engine::is_termination_requested());

    crate::mesh::security::set_paired_login(false);
    crate::ota::engine::reset_for_test();
    reset_gatt();
}

#[test]
fn pair_write_reaches_pairing_state_and_a_plain_read_defers() {
    let _serial = serial();
    reset_gatt();
    crate::mesh::pairing::reset_pairing_state_for_test();
    crate::mesh::security::reset_security_state_for_test();

    // Exchange-random: the platform stores the challenge in the pairing state.
    let mut payload = [0u8; 9];
    payload[0] = PAIR_OP_EXCHANGE_RANDOM;
    payload[1..].copy_from_slice(&[0x5A; 8]);
    let ack = server()
        .handle_packet(&att_packet(0x12, 12, 27, &payload))
        .expect("pair write response");
    assert_eq!(ack.att_write_rsp().opcode, 0x13);
    assert_eq!(
        crate::mesh::pairing::pair_credentials_snapshot().pair_randm,
        [0x5A; 8],
        "the ATT payload must reach pair_write_payload"
    );

    // A plain read defers; the armed reply is produced by pair_proc. The random
    // exchange reply is gated on an authenticated session.
    crate::mesh::security::set_paired_login(true);
    assert!(server()
        .handle_packet(&att_packet(0x0a, 3, 27, &[]))
        .is_none());
    assert!(
        crate::mesh::pairing::pair_proc().is_some(),
        "the deferred read armed the pairing reply"
    );

    // Discovery still serves the 16-byte filler.
    let discovered = read_by_type128(27, 27, &TELINK_SPP_DATA_PAIR).expect("pair by type");
    assert_eq!(discovered.att_read_rsp().opcode, 0x09);
    assert_eq!(&discovered.att_read_rsp().value[3..19], &[0xe0; 16]);

    crate::mesh::security::reset_security_state_for_test();
    crate::mesh::pairing::reset_pairing_state_for_test();
}

#[test]
fn spp_command_consumes_only_on_a_plain_read() {
    let _serial = serial();
    reset_gatt();

    super::set_spp_command_for_test(&[0x11; 16]);

    // Read By Type discovers the value without consuming it.
    let discovered = read_by_type128(21, 21, &TELINK_SPP_DATA_CLIENT2SERVER).expect("spp by type");
    let rsp = discovered.att_read_rsp();
    assert_eq!(rsp.opcode, 0x09);
    assert_eq!(rsp.value[0], 18);
    assert_eq!(&rsp.value[3..19], &[0x11; 16]);

    // An ordinary read consumes: the same bytes, then zeros.
    assert_eq!(read_handle(21).as_deref(), Some(&[0x11; 16][..]));
    assert_eq!(read_handle(21).as_deref(), Some(&[0u8; 16][..]));
}

#[test]
fn pair_read_defers_and_pair_read_by_type_serves_the_filler() {
    let _serial = serial();
    reset_gatt();
    crate::mesh::pairing::reset_pairing_state_for_test();

    assert!(
        server()
            .handle_packet(&att_packet(0x0a, 3, 27, &[]))
            .is_none(),
        "a plain pair read defers to the platform"
    );
    assert!(
        crate::mesh::pairing::pair_proc().is_some(),
        "the deferred read armed the pairing reply"
    );

    let pair = read_by_type128(27, 27, &TELINK_SPP_DATA_PAIR).expect("pair by type");
    let rsp = pair.att_read_rsp();
    assert_eq!(rsp.value[0], 18);
    assert_eq!(&rsp.value[3..19], &[0xe0; 16]);
}

#[test]
fn ota_read_serves_the_filler_without_ota_state() {
    let _serial = serial();
    reset_gatt();

    // No engine reset: a read must be safe in whatever OTA state it finds.
    assert_eq!(read_handle(24).as_deref(), Some(&[0xe0; 16][..]));
}

// --- product slice: one appended characteristic at handle 29 -----------------

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum AppendedGattId {
    Blink,
}

struct AppendedProduct;

static APPENDED_WRITES: AtomicU32 = AtomicU32::new(0);

static APPENDED_PROFILE: [CompiledAttr<AttrBinding<AppendedGattId>>; 1] = [CompiledAttr {
    role: AttrRole::CharacteristicValue {
        permissions: AttrPermissions {
            read: true,
            write: true,
            write_without_rsp: true,
        },
    },
    uuid: AttrUuid::Uuid16(0x2a56),
    len: 1,
    max_len: 1,
    binding: AttrBinding::Product(AppendedGattId::Blink),
}];

impl Product for AppendedProduct {
    type GattId = AppendedGattId;
    const PROFILE: &'static [ProductAttribute<Self::GattId>] = &APPENDED_PROFILE;

    fn on_mesh(_request: MeshRequest<'_>, _response: &mut MeshResponse) -> ProductResult {
        ProductResult::Ignored
    }

    fn on_uart(_request: UartRequest<'_>, _response: &mut UartResponse) -> ProductResult {
        ProductResult::Ignored
    }

    fn on_gatt_read(
        _id: Self::GattId,
        request: tlsr8266_radio::GattReadRequest<'_>,
    ) -> tlsr8266_radio::GattReadOutcome {
        request.out[0] = 0x42;
        tlsr8266_radio::GattReadOutcome::Value(1)
    }

    fn on_gatt_write(
        _id: Self::GattId,
        _request: tlsr8266_radio::GattWriteRequest<'_>,
    ) -> tlsr8266_radio::GattWriteOutcome {
        APPENDED_WRITES.fetch_add(1, Ordering::Relaxed);
        tlsr8266_radio::GattWriteOutcome::Accepted
    }

    fn on_status(_request: StatusRequest, _response: &mut StatusResponse) -> ProductResult {
        ProductResult::Ignored
    }

    fn on_event(_event: PlatformEvent) {}

    fn on_pre_reboot(_indication: RebootIndication) {}
}

#[test]
fn product_slice_appends_handle_29_and_routes_to_the_product() {
    let _serial = serial();
    reset_gatt();
    APPENDED_WRITES.store(0, Ordering::Relaxed);

    let profile = PlatformGatt::<AppendedProduct>::legacy_profile();
    assert_eq!(profile.platform.len(), 28);
    assert_eq!(profile.product.len(), 1);
    assert_eq!(profile.total_handles(), 29);
    assert!(matches!(
        profile.get(29).map(|attr| attr.binding),
        Some(AttrBinding::Product(AppendedGattId::Blink))
    ));

    let server = GattServer::<PlatformGatt<AppendedProduct>>::new(profile);
    let read = server
        .handle_packet(&att_packet(0x0a, 3, 29, &[]))
        .expect("product read response");
    assert_eq!(read.att_read_rsp().opcode, 0x0b);
    assert_eq!(read.att_read_rsp().value[0], 0x42);

    let write = server
        .handle_packet(&att_packet(0x12, 4, 29, &[0x01]))
        .expect("product write response");
    assert_eq!(write.att_write_rsp().opcode, 0x13);
    assert_eq!(APPENDED_WRITES.load(Ordering::Relaxed), 1);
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
