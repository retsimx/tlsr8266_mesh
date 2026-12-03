//! Product GATT notify (#148): handle resolution, the two-entry mailbox, the
//! exact ATT notification bytes and the connection-event drain order.
//!
//! The mailbox and the drain are process-wide, so every test resets the radio
//! link state, the status window, the node table and the mailbox first.

use super::product_service::{reset_fixture_product, FixtureGattId, FixtureProduct};
use super::*;
use crate::api::PlatformError;
use crate::coex::PlatformRadio;
use crate::gatt::notify;
use crate::mesh::node;
use crate::mesh::response::poll_status_notification;
use crate::test_product::TestProduct;
use crate::window::{self, StatusEnqueueOutcome};
use mesh_protocol::packet_types::PacketAttData;
use tlsr8266_hal::common::sync::SimplifyLS;
use tlsr8266_radio::RadioCoexistence;

/// Restore every process-wide state a notify test touches.
fn reset_notify_state() {
    reset_gatt();
    reset_fixture_product();
    crate::mesh::security::reset_security_state_for_test();
    crate::mesh::response::reset_for_test();
    node::reset_for_test();
    window::stop_status_window();
    tlsr8266_radio::set_ble_connected(false);
}

/// The ATT value bytes of a drained notification packet.
fn value_bytes(packet: &Packet) -> &[u8] {
    let raw = packet.att_val();
    let head = packet.head();
    let l2cap_len = head.l2cap_len;
    &raw.value[..usize::from(l2cap_len - 3)]
}

#[test]
fn notify_requires_a_connected_central() {
    let _serial = serial();
    reset_notify_state();

    assert!(
        !tlsr8266_radio::is_ble_connected(),
        "no central is connected"
    );
    assert_eq!(
        notify::<FixtureProduct>(FixtureGattId::State, &[0x01]),
        Err(PlatformError::NotConnected)
    );
}

#[test]
fn notify_refuses_a_descriptor_and_an_id_with_no_row() {
    let _serial = serial();
    reset_notify_state();
    tlsr8266_radio::set_ble_connected(true);

    // The fixture's CCCD id is bound to a Descriptor row, never a value row.
    assert_eq!(
        notify::<FixtureProduct>(FixtureGattId::StateCccd, &[0x01]),
        Err(PlatformError::UnknownAttribute)
    );

    // A product with an empty profile cannot name a handle at all.
    assert_eq!(
        notify::<TestProduct>((), &[0x01]),
        Err(PlatformError::UnknownAttribute)
    );
}

#[test]
fn notify_refuses_a_value_longer_than_twenty_bytes() {
    let _serial = serial();
    reset_notify_state();

    // The length is checked before the connection, so the error is TooLong even
    // with no central connected.
    let value = [0u8; 21];
    assert_eq!(
        notify::<FixtureProduct>(FixtureGattId::State, &value),
        Err(PlatformError::TooLong)
    );
}

#[test]
fn notify_mailbox_holds_two_values_then_reports_queue_full() {
    let _serial = serial();
    reset_notify_state();
    tlsr8266_radio::set_ble_connected(true);

    assert_eq!(
        notify::<FixtureProduct>(FixtureGattId::State, &[0x01]),
        Ok(())
    );
    assert_eq!(
        notify::<FixtureProduct>(FixtureGattId::State, &[0x02]),
        Ok(())
    );
    assert_eq!(
        notify::<FixtureProduct>(FixtureGattId::State, &[0x03]),
        Err(PlatformError::QueueFull),
        "the third value does not fit the two-entry mailbox"
    );

    // The two accepted values survive, oldest first.
    let first = poll_status_notification::<FixtureProduct>().expect("first value");
    assert_eq!(value_bytes(&first.packet), &[0x01]);
    let second = poll_status_notification::<FixtureProduct>().expect("second value");
    assert_eq!(value_bytes(&second.packet), &[0x02]);
    assert!(poll_status_notification::<FixtureProduct>().is_none());
}

#[test]
fn notify_drain_builds_the_exact_att_notification() {
    let _serial = serial();
    reset_notify_state();
    tlsr8266_radio::set_ble_connected(true);

    let value = [0x11, 0x22, 0x33];
    assert_eq!(
        notify::<FixtureProduct>(FixtureGattId::State, &value),
        Ok(())
    );

    let packet = poll_status_notification::<FixtureProduct>()
        .expect("queued product notification")
        .packet;

    let head = packet.head();
    // Copy the multi-byte packed fields out before comparing: a reference to an
    // unaligned field of the packed header is not allowed.
    let dma_len = head.dma_len;
    let rf_len = head.rf_len;
    let l2cap_len = head.l2cap_len;
    let chan_id = head.chan_id;
    assert_eq!(head._type, 2);
    assert_eq!(chan_id, 0x0004);
    assert_eq!(dma_len, 9 + value.len() as u32);
    assert_eq!(rf_len, 7 + value.len() as u8);
    assert_eq!(l2cap_len, 3 + value.len() as u16);
    assert_eq!(packet.att_cmd().opcode, 0x1b, "ATT Handle Value Notify");
    assert_eq!(
        packet.att_cmd().handle,
        31,
        "the fixture state value row is product index 2"
    );
    assert_eq!(packet.att_cmd().handle1, 0);

    let raw = packet.att_val();
    assert_eq!(&raw.value[..value.len()], &value);
    assert!(
        raw.value[value.len()..].iter().all(|byte| *byte == 0),
        "every byte past the value stays zero"
    );
}

#[test]
fn notify_waits_behind_a_status_response_and_ahead_of_a_node_report() {
    let _serial = serial();
    reset_notify_state();
    tlsr8266_radio::set_ble_connected(true);

    // 1. A queued status-window response, marked so the test can recognise it.
    assert!(window::start_status_window(), "the window opens");
    let mut window_packet = Packet {
        att_data: PacketAttData::default(),
    };
    window_packet.head_mut()._type = 2;
    window_packet.head_mut().chan_id = 4;
    window_packet.att_data_mut().att = 0x1b;
    window_packet.att_data_mut().hl = 0x12;
    window_packet.att_data_mut().dat[7] = 0x5a;
    assert_eq!(
        window::enqueue_status_response(0x1f, &window_packet),
        StatusEnqueueOutcome::Added
    );

    // 2. A product notification.
    assert_eq!(
        notify::<FixtureProduct>(FixtureGattId::State, &[0x07]),
        Ok(())
    );

    // 3. A pending node-status report.
    node::MESH_NODE_REPORT_ENABLE.set(true);
    node::init_table();
    node::update_local_status([0x11, 0x22]);

    let first = poll_status_notification::<FixtureProduct>().expect("window response first");
    assert_eq!(
        first.packet.att_data().dat[7],
        0x5a,
        "a queued query reply goes first"
    );

    let second = poll_status_notification::<FixtureProduct>().expect("product notification second");
    assert_eq!(second.packet.att_cmd().handle, 31);
    assert_eq!(value_bytes(&second.packet), &[0x07]);

    let third = poll_status_notification::<FixtureProduct>().expect("node report third");
    assert_eq!(
        third.packet.att_cmd().value.val[0],
        0xdc,
        "the node-status report drains last"
    );

    assert!(poll_status_notification::<FixtureProduct>().is_none());
}

#[test]
fn link_reset_drops_a_queued_notification() {
    let _serial = serial();
    reset_notify_state();
    tlsr8266_radio::set_ble_connected(true);

    assert_eq!(
        notify::<FixtureProduct>(FixtureGattId::State, &[0x01]),
        Ok(())
    );

    PlatformRadio::<FixtureProduct>::on_connection_reset();

    assert!(
        poll_status_notification::<FixtureProduct>().is_none(),
        "the mailbox is empty after a link reset"
    );
}
