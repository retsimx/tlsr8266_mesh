//! Dispatch for the platform-owned bindings: mesh status, SPP, OTA and the pair
//! exchange.
//!
//! Each test drives the `GattServer` the firmware serves and asserts the binding
//! reached (or refused) the platform module behind it.

use super::*;
use mesh_protocol::mesh_types::OtaState;
use mesh_protocol::platform::PAIR_OP_EXCHANGE_RANDOM;
use mesh_protocol::service::{
    TELINK_SPP_DATA_CLIENT2SERVER, TELINK_SPP_DATA_OTA, TELINK_SPP_DATA_PAIR,
};
use tlsr8266_hal::common::sync::SimplifyLS;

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
