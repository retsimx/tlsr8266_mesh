//! Host tests for the fixture product: the mesh and UART command sets, the
//! four-row GATT service and the latch/report split.

use super::*;
use std::sync::Mutex;
use tlsr8266_platform::gatt::{GattReadKind, GattWriteKind, PlatformGatt, PRODUCT_FIRST_HANDLE};
use tlsr8266_platform::mesh::node;
use tlsr8266_platform::test_support;

/// The switch state, the report latch and the CCCD are process-wide statics,
/// so the tests that move them serialize on this lock instead of depending on
/// `--test-threads=1`.
static TEST_LOCK: Mutex<()> = Mutex::new(());

/// Put every process-wide static this product touches back to its power-on
/// state so the suite does not depend on test order.
fn reset_for_test() {
    SWITCH_ON.store(false, Ordering::Relaxed);
    REPORT_DUE.store(false, Ordering::Relaxed);
    CCCD_LO.store(0, Ordering::Relaxed);
    CCCD_HI.store(0, Ordering::Relaxed);
    node::reset_for_test();
    test_support::reset_observations_for_test();
    tlsr8266_platform::uart::reset_for_test();
    // The outbound ports own process-wide state too: the mesh queues and their
    // drop counters, the radio and BLE link flags, and the GATT notification
    // mailbox. The platform exposes no separate mailbox reset; the link-reset
    // hook `set_connected_for_test` runs is what drops a queued notification in
    // production.
    test_support::reset_mesh_queues_for_test();
    tlsr8266_platform::reset_radio_state_for_test();
    test_support::set_connected_for_test::<FixtureProduct>(false);
}

/// The status pair the node table holds for this device (index 0): what the
/// platform advertises, reports over BLE and forwards to the UART host.
fn published_status() -> [u8; 2] {
    node::local_par_for_test()
}

/// Count the node-status frames the report path queued, draining the queue.
fn node_status_frames() -> usize {
    let mut frames = 0;
    while let Some(frame) = tlsr8266_platform::uart::queues::try_receive_for_test() {
        if frame.data[2] == mesh_protocol::uart::UartMsg::NodeStatus as u8 {
            frames += 1;
        }
    }
    frames
}

/// Drain the UART TX channel and return the `0x81` state-report payloads.
///
/// The node-status frames the same report may queue are dropped here; a test
/// that needs them uses [`node_status_frames`] instead.
fn uart_state_reports() -> Vec<u8> {
    let mut reports = Vec::new();
    while let Some(frame) = tlsr8266_platform::uart::queues::try_receive_for_test() {
        if frame.data[2] == OP_STATE_REPORT {
            reports.push(frame.data[3]);
        }
    }
    reports
}

/// The one queued mesh state report: op without the `0xc0` marker, and dst.
fn queued_mesh_report() -> (u8, u16) {
    assert_eq!(
        test_support::mesh_tx_len_for_test(),
        1,
        "exactly one mesh frame"
    );
    let packet = test_support::try_receive_mesh_tx_for_test()
        .expect("the queued mesh frame")
        .pkt;
    let value = packet.ll_app().value;
    let dst = value.dst;
    (value.op & 0x3f, dst)
}

/// Drain the GATT mailbox and return the state-notification payloads.
///
/// The private state characteristic is handle 31, so node-status reports the
/// same drain may return are filtered out.
fn state_notifications() -> Vec<u8> {
    let mut values = Vec::new();
    while let Some(tx) = test_support::poll_status_notification_for_test::<FixtureProduct>() {
        let packet = tx.packet;
        if packet.att_cmd().handle == 31 {
            values.push(packet.att_val().value[0]);
        }
    }
    values
}

fn mesh_response(op: u8) -> MeshResponse {
    let mut response = MeshResponse::new();
    FixtureProduct::on_mesh(
        MeshRequest {
            op,
            params: [0; 16],
        },
        &mut response,
    );
    response
}

/// Read one product attribute into a fresh slot.
fn gatt_read(id: FixtureAttr, handle: u16) -> (GattReadOutcome, [u8; 8]) {
    let mut out = [0u8; 8];
    let outcome = FixtureProduct::on_gatt_read(
        id,
        GattReadRequest {
            handle,
            kind: GattReadKind::Read,
            out: &mut out,
        },
    );
    (outcome, out)
}

/// Write one product attribute with a Write Request of exactly `payload`.
fn gatt_write(id: FixtureAttr, handle: u16, payload: &[u8]) -> GattWriteOutcome {
    FixtureProduct::on_gatt_write(
        id,
        GattWriteRequest {
            handle,
            kind: GattWriteKind::Request,
            l2cap_len: payload.len() as u16 + 3,
            payload,
        },
    )
}

#[test]
fn query_replies_present_and_leaves_the_switch_alone() {
    let _guard = TEST_LOCK.lock();
    reset_for_test();

    let response = mesh_response(OP_QUERY);

    assert_eq!(response.op, OP_STATUS);
    assert_eq!(response.len, 1);
    assert_eq!(&response.payload[..1], &[PRESENT]);
    assert_eq!(
        &response.payload[1..],
        &[0u8; 7],
        "the reply carries no trailing bytes"
    );
    assert!(!is_on(), "a query must not apply anything");
    assert!(
        !REPORT_DUE.load(Ordering::Relaxed),
        "a query latches no report"
    );
}

#[test]
fn toggle_flips_the_state_and_answers_with_it() {
    let _guard = TEST_LOCK.lock();
    reset_for_test();

    let first = mesh_response(OP_TOGGLE);

    assert_eq!(first.op, OP_STATUS);
    assert_eq!(first.len, 1);
    assert_eq!(&first.payload[..1], &[1], "off -> on");
    assert!(is_on());
    assert!(
        REPORT_DUE.load(Ordering::Relaxed),
        "the toggle latches a report"
    );

    let second = mesh_response(OP_TOGGLE);

    assert_eq!(&second.payload[..1], &[0], "on -> off");
    assert!(!is_on());
}

/// The regression this migration exists for: the fixture must publish its
/// state, not leave the node advertising `[0, 0]` forever. Publication moved
/// out of `on_mesh` into the main loop, so the test drives it.
#[test]
fn toggle_publishes_status_to_the_node_table() {
    let _guard = TEST_LOCK.lock();
    reset_for_test();
    assert_eq!(published_status(), [0, 0], "power-on record");

    mesh_response(OP_TOGGLE);
    assert_eq!(published_status(), [0, 0], "a toggle only latches");
    report_if_due();
    assert_eq!(published_status(), [1, 0], "on");

    mesh_response(OP_TOGGLE);
    report_if_due();
    assert_eq!(published_status(), [0, 0], "off");
}

/// Two changes inside one main-loop interval are one report, and it carries
/// the state the last change left behind.
#[test]
fn two_toggles_before_one_report_coalesce_into_the_latest_state() {
    let _guard = TEST_LOCK.lock();
    reset_for_test();
    test_support::set_observations_enabled_for_test(true);
    // Start on while the advertised record is still at its power-on value,
    // so "the latest state" differs from what is published.
    SWITCH_ON.store(true, Ordering::Relaxed);
    assert_eq!(published_status(), [0, 0]);

    mesh_response(OP_TOGGLE); // on -> off
    mesh_response(OP_TOGGLE); // off -> on
    assert_eq!(published_status(), [0, 0], "neither toggle publishes");

    report_if_due();

    assert_eq!(published_status(), [1, 0], "the report is the latest state");
    assert_eq!(node_status_frames(), 1, "two latches, one report");
}

/// The boot announcement skips the node-record write `start` already made, and
/// still sends every outbound frame.
#[test]
fn announce_sends_the_outbound_frames_without_writing_the_node_record() {
    let _guard = TEST_LOCK.lock();
    reset_for_test();
    // Enabled so a stray node-record write would show up as a NodeStatus frame.
    test_support::set_observations_enabled_for_test(true);

    announce(1);

    assert_eq!(
        published_status(),
        [0, 0],
        "the node record belongs to `start` at boot"
    );
    let mut state_reports = Vec::new();
    let mut node_status_frames = 0;
    while let Some(frame) = tlsr8266_platform::uart::queues::try_receive_for_test() {
        if frame.data[2] == mesh_protocol::uart::UartMsg::NodeStatus as u8 {
            node_status_frames += 1;
        } else if frame.data[2] == OP_STATE_REPORT {
            state_reports.push(frame.data[3]);
        }
    }
    assert_eq!(
        node_status_frames, 0,
        "announce must not queue a node-status frame"
    );
    assert_eq!(state_reports, vec![1], "one UART state report");
    assert_eq!(queued_mesh_report(), (OP_STATUS, 0xffff));
}

#[test]
fn report_if_due_publishes_nothing_when_nothing_latched() {
    let _guard = TEST_LOCK.lock();
    reset_for_test();
    test_support::set_observations_enabled_for_test(true);

    report_if_due();

    assert_eq!(node_status_frames(), 0);
}

#[test]
fn foreign_opcodes_are_ignored() {
    let _guard = TEST_LOCK.lock();
    reset_for_test();

    // The lamp's own on/off opcode, an administration opcode and the OTA
    // start opcode are all somebody else's.
    for op in [
        0x10u8, // LGT_CMD_LIGHT_ONOFF
        0x17,   // LGT_CMD_LIGHT_CONFIG_GRP
        0x24,   // LGT_CMD_START_OTA_REQ
        0x00,   // the platform's status-poll opcode
    ] {
        let response = mesh_response(op);

        assert_eq!(response.len, 0, "op {op:#04x} must not answer");
    }
    assert!(!is_on(), "a foreign opcode must not move the state");
    assert!(
        !REPORT_DUE.load(Ordering::Relaxed),
        "a foreign opcode must not latch a report"
    );
}

#[test]
fn uart_read_state_replies_one_byte() {
    let _guard = TEST_LOCK.lock();
    reset_for_test();

    SWITCH_ON.store(true, Ordering::Relaxed);
    let mut response = UartResponse::new();
    FixtureProduct::on_uart(
        UartRequest {
            op: OP_READ_STATE,
            payload: &[],
        },
        &mut response,
    );
    assert_eq!(response.len, 1);
    assert_eq!(&response.payload[..1], &[1]);

    SWITCH_ON.store(false, Ordering::Relaxed);
    let mut response = UartResponse::new();
    FixtureProduct::on_uart(
        UartRequest {
            op: OP_READ_STATE,
            payload: &[],
        },
        &mut response,
    );
    assert_eq!(response.len, 1);
    assert_eq!(&response.payload[..1], &[0]);
}

#[test]
fn other_uart_opcodes_are_not_answered() {
    let _guard = TEST_LOCK.lock();
    reset_for_test();
    SWITCH_ON.store(true, Ordering::Relaxed);

    for op in [0x81u8, 0xfe, 0x00] {
        let mut response = UartResponse::new();
        FixtureProduct::on_uart(UartRequest { op, payload: &[] }, &mut response);

        assert_eq!(response.len, 0, "op {op:#04x} must not answer");
    }
}

/// The profile is a real 4-row service after the platform's 28 handles, and
/// reading it here is also what forces the platform's compile-time profile
/// assert in a fixture-only test build.
#[test]
fn profile_is_the_four_row_product_service() {
    let profile = PlatformGatt::<FixtureProduct>::legacy_profile();

    assert_eq!(profile.platform.len(), 28);
    assert_eq!(profile.product.len(), 4);
    assert_eq!(profile.total_handles(), 32);

    let service = profile.get(PRODUCT_FIRST_HANDLE).expect("handle 29");
    assert_eq!(service.role, AttrRole::PrimaryService { end_handle: 32 });
    assert_eq!(service.uuid, AttrUuid::Uuid16(GATT_UUID_PRIMARY_SERVICE));
    assert_eq!(service.len, 16);
    assert_eq!(service.max_len, 16);

    let decl = profile.get(PRODUCT_FIRST_HANDLE + 1).expect("handle 30");
    assert_eq!(
        decl.role,
        AttrRole::CharacteristicDecl {
            properties: 0x1a,
            value_handle: 31,
        }
    );

    let state = profile.get(31).expect("handle 31");
    assert_eq!(state.uuid, AttrUuid::Uuid128(&FIXTURE_STATE_UUID));
    assert_eq!(
        state.binding,
        AttrBinding::Product {
            id: FixtureAttr::State,
            read: Access::LoginRequired,
            write: Access::LoginRequired,
        }
    );

    let cccd = profile.get(32).expect("handle 32");
    assert_eq!(cccd.uuid, AttrUuid::Uuid16(GATT_UUID_CLIENT_CHAR_CFG));
    assert_eq!(
        cccd.binding,
        AttrBinding::Product {
            id: FixtureAttr::StateCccd,
            read: Access::LoginRequired,
            write: Access::LoginRequired,
        }
    );
}

#[test]
fn gatt_state_reads_the_switch() {
    let _guard = TEST_LOCK.lock();
    reset_for_test();

    let (outcome, out) = gatt_read(FixtureAttr::State, 31);
    assert_eq!(outcome, GattReadOutcome::Value(1));
    assert_eq!(out[0], 0, "off");

    set_state(true);
    let (outcome, out) = gatt_read(FixtureAttr::State, 31);
    assert_eq!(outcome, GattReadOutcome::Value(1));
    assert_eq!(out[0], 1, "on");
}

#[test]
fn gatt_state_write_accepts_only_zero_and_one() {
    let _guard = TEST_LOCK.lock();
    reset_for_test();

    assert_eq!(
        gatt_write(FixtureAttr::State, 31, &[1]),
        GattWriteOutcome::Accepted
    );
    assert!(is_on());
    assert!(REPORT_DUE.load(Ordering::Relaxed), "the write latches");

    assert_eq!(
        gatt_write(FixtureAttr::State, 31, &[0]),
        GattWriteOutcome::Accepted
    );
    assert!(!is_on());
}

#[test]
fn gatt_state_write_refuses_other_single_bytes() {
    let _guard = TEST_LOCK.lock();
    reset_for_test();

    assert_eq!(
        gatt_write(FixtureAttr::State, 31, &[0x02]),
        GattWriteOutcome::Error(AttError::WriteNotPermitted)
    );
    assert!(!is_on(), "a refused value must not move the state");
    assert!(
        !REPORT_DUE.load(Ordering::Relaxed),
        "a refused value must not latch a report"
    );
}

#[test]
fn gatt_state_write_refuses_wrong_lengths() {
    let _guard = TEST_LOCK.lock();
    reset_for_test();

    for payload in [&[][..], &[0, 1][..], &[1, 0, 0][..]] {
        assert_eq!(
            gatt_write(FixtureAttr::State, 31, payload),
            GattWriteOutcome::Error(AttError::InvalidAttributeValueLength),
            "a {}-byte write is not a switch state",
            payload.len()
        );
    }
    assert!(!is_on());
    assert!(!REPORT_DUE.load(Ordering::Relaxed));
}

#[test]
fn gatt_cccd_write_is_stored_and_read_back() {
    let _guard = TEST_LOCK.lock();
    reset_for_test();

    let (outcome, out) = gatt_read(FixtureAttr::StateCccd, 32);
    assert_eq!(outcome, GattReadOutcome::Value(2));
    assert_eq!(&out[..2], &[0, 0], "power-on value");

    assert_eq!(
        gatt_write(FixtureAttr::StateCccd, 32, &[0x01, 0x00]),
        GattWriteOutcome::Accepted
    );
    let (outcome, out) = gatt_read(FixtureAttr::StateCccd, 32);
    assert_eq!(outcome, GattReadOutcome::Value(2));
    assert_eq!(&out[..2], &[0x01, 0x00], "the written value must read back");

    assert_eq!(
        gatt_write(FixtureAttr::StateCccd, 32, &[0x00]),
        GattWriteOutcome::Error(AttError::InvalidAttributeValueLength)
    );
    let (_, out) = gatt_read(FixtureAttr::StateCccd, 32);
    assert_eq!(
        &out[..2],
        &[0x01, 0x00],
        "a refused write must not alter the value"
    );
}

/// A GATT write runs in the RF RX interrupt and only latches: no UART frame, no
/// mesh frame and no notification is queued until the main loop reports.
#[test]
fn gatt_write_queues_nothing_until_the_report_runs() {
    let _guard = TEST_LOCK.lock();
    reset_for_test();
    test_support::set_connected_for_test::<FixtureProduct>(true);
    assert_eq!(
        gatt_write(FixtureAttr::StateCccd, 32, &[0x01, 0x00]),
        GattWriteOutcome::Accepted
    );

    assert_eq!(
        gatt_write(FixtureAttr::State, 31, &[1]),
        GattWriteOutcome::Accepted
    );

    assert!(is_on(), "the write latches the state");
    assert!(
        REPORT_DUE.load(Ordering::Relaxed),
        "the write latches the report"
    );
    assert_eq!(
        tlsr8266_platform::uart::queues::tx_len_for_test(),
        0,
        "the write queues no UART frame"
    );
    assert_eq!(
        test_support::mesh_tx_len_for_test(),
        0,
        "the write queues no mesh frame"
    );
    assert!(
        test_support::poll_status_notification_for_test::<FixtureProduct>().is_none(),
        "the write queues no notification"
    );
}

/// One latched change is one report on each of the four outbound directions.
#[test]
fn report_queues_one_frame_per_port() {
    let _guard = TEST_LOCK.lock();
    reset_for_test();
    test_support::set_connected_for_test::<FixtureProduct>(true);
    assert_eq!(
        gatt_write(FixtureAttr::StateCccd, 32, &[0x01, 0x00]),
        GattWriteOutcome::Accepted
    );
    assert_eq!(
        gatt_write(FixtureAttr::State, 31, &[1]),
        GattWriteOutcome::Accepted
    );

    report_if_due();

    assert_eq!(uart_state_reports(), vec![1], "one 0x81 state report");
    assert_eq!(
        queued_mesh_report(),
        (OP_STATUS, 0xffff),
        "one 0x3e broadcast"
    );
    assert_eq!(state_notifications(), vec![1], "one queued notification");
    assert_eq!(
        published_status(),
        [1, 0],
        "the node record carries the state"
    );
}

/// The notification is the product's own subscription decision: with the CCCD
/// at its power-on zero the other three directions still report.
#[test]
fn report_skips_the_notification_when_the_cccd_is_disabled() {
    let _guard = TEST_LOCK.lock();
    reset_for_test();
    test_support::set_connected_for_test::<FixtureProduct>(true);
    assert_eq!(
        gatt_write(FixtureAttr::State, 31, &[1]),
        GattWriteOutcome::Accepted
    );

    report_if_due();

    assert_eq!(uart_state_reports(), vec![1], "one 0x81 state report");
    assert_eq!(
        queued_mesh_report(),
        (OP_STATUS, 0xffff),
        "one 0x3e broadcast"
    );
    assert!(
        state_notifications().is_empty(),
        "an unsubscribed characteristic is not notified"
    );
    assert_eq!(
        published_status(),
        [1, 0],
        "the node record carries the state"
    );
}

/// A full mailbox refuses the report's own notification with `QueueFull` inside
/// `publish`; the drop is ignored and the other three effects still happen.
#[test]
fn report_ignores_a_full_mailbox() {
    let _guard = TEST_LOCK.lock();
    reset_for_test();
    test_support::set_connected_for_test::<FixtureProduct>(true);
    assert_eq!(
        gatt_write(FixtureAttr::StateCccd, 32, &[0x01, 0x00]),
        GattWriteOutcome::Accepted
    );
    assert_eq!(
        tlsr8266_platform::gatt::notify::<FixtureProduct>(FixtureAttr::State, &[0x02]),
        Ok(())
    );
    assert_eq!(
        tlsr8266_platform::gatt::notify::<FixtureProduct>(FixtureAttr::State, &[0x03]),
        Ok(())
    );
    assert_eq!(
        gatt_write(FixtureAttr::State, 31, &[1]),
        GattWriteOutcome::Accepted
    );

    report_if_due();

    assert_eq!(
        published_status(),
        [1, 0],
        "the node record still publishes"
    );
    assert_eq!(uart_state_reports(), vec![1], "one 0x81 state report");
    assert_eq!(
        queued_mesh_report(),
        (OP_STATUS, 0xffff),
        "one 0x3e broadcast"
    );
    assert_eq!(
        state_notifications(),
        vec![0x02, 0x03],
        "the two queued notifications survive and no third is added"
    );
}
