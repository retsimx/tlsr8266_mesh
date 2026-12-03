//! Host tests for the fixture product: the mesh and UART command sets, the
//! four-row GATT service and the latch/report split.

use super::*;
use std::sync::Mutex;
use tlsr8266_platform::gatt::{GattReadKind, GattWriteKind, PlatformGatt, PRODUCT_FIRST_HANDLE};
use tlsr8266_platform::mesh::node;
use tlsr8266_platform::mesh::observations;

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
    observations::reset_for_test();
    tlsr8266_platform::uart::reset_for_test();
}

/// The status pair the node table holds for this device (index 0): what the
/// platform advertises, reports over BLE and forwards to the UART host.
fn published_status() -> [u8; 2] {
    node::MESH_NODE_ST.lock()[0].val.par
}

/// Count the node-status frames the report path queued, draining the queue.
fn node_status_frames() -> usize {
    let mut frames = 0;
    while let Ok(frame) = tlsr8266_platform::uart::queues::TX_CHANNEL.try_receive() {
        if frame.data[2] == mesh_protocol::uart::UartMsg::NodeStatus as u8 {
            frames += 1;
        }
    }
    frames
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
    observations::set_enabled(true);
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

#[test]
fn report_if_due_publishes_nothing_when_nothing_latched() {
    let _guard = TEST_LOCK.lock();
    reset_for_test();
    observations::set_enabled(true);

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
