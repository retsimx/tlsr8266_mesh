//! Host tests for [`super`]: moved verbatim from `response/mod.rs`.

use super::*;
use crate::test_product::TestProduct;
use tlsr8266_hal::mcu::clock::fake_clock;

// Numeric legacy opcodes: the platform does not name product constants.
const CMD_READ_STATUS: u8 = 0x1a;
const RSP_STATUS: u8 = 0x1b;
const CMD_SET_LEVEL: u8 = 0x30;
/// The platform's acknowledgement opcode: reserved, so never a product reply.
const RSP_ACK: u8 = 0x35;

/// Reset the process-wide fakes, tables, queues and response statics.
fn reset_response_state() {
    fake_clock::reset();
    tlsr8266_radio::host_mmio::FakeMmio::reset();
    crate::window::stop_status_window();
    crate::mesh::queues::reset_for_test();
    crate::mesh::node::reset_for_test();
    crate::mesh::addressing::reset_for_test();
    crate::mesh::addressing::set_device_address(0x10);
    reset_for_test();
}

/// One mesh packet with a status response body for `src`.
fn status_packet(src: u16, dst: u16, sno: [u8; 3]) -> Packet {
    let mut pkt = Packet {
        mesh: mesh_protocol::packet_types::MeshPkt {
            head: PacketL2capHead {
                dma_len: 0x27,
                _type: 2,
                rf_len: 0x25,
                l2cap_len: 0x21,
                chan_id: 0xff03,
            },
            src_tx: src,
            handle1: 0,
            sno,
            src_adr: src,
            dst_adr: dst,
            op: 0,
            vendor_id: 0,
            par: [0; 10],
            internal_par1: [0; 5],
            ttl: 0,
            internal_par2: [0; 4],
            no_use: [0; 4],
        },
    };
    let val = &mut pkt.att_cmd_mut().value.val;
    val[0] = RSP_STATUS | RESPONSE_MARKER;
    val[1..3].copy_from_slice(&0x1234u16.to_le_bytes());
    val[3] = 0x11;
    val[4] = 0x22;
    val[5] = 0x33;
    val[6] = 0x44;
    val[7] = 0x55;
    val[8] = 0x66;
    pkt.att_cmd_mut().value.src = src.to_le_bytes();
    pkt.att_cmd_mut().value.dst = dst.to_le_bytes();
    pkt
}

fn queue_bridge_command(opcode: u8) {
    {
        let mut pkt = PKT_COMMAND.lock();
        pkt.head_mut()._type = 0;
        pkt.att_cmd_mut().value.val[0] = opcode;
        pkt.att_cmd_mut().value.val[PKT_VAL_MAC_APP_RELAY_TIMING] = 0;
    }
    BRIDGE_DATA_VALID.set(2);
    SLAVE_READ_STATUS_BUSY.set(0);
}

// --- status read window ------------------------------------------------

#[test]
fn test_read_status_par_init_opens_window_and_resets_sequence() {
    reset_response_state();
    *STATUS_MESSAGE_SEQUENCE_NUMBER.lock() = [1, 2, 3];

    assert!(read_status_par_init());
    assert_eq!(*STATUS_MESSAGE_SEQUENCE_NUMBER.lock(), [0, 0, 0]);

    // The opened window accepts a status response.
    let pkt = status_packet(0x1f, 0x10, [1, 2, 3]);
    assert_eq!(
        window::enqueue_status_response(0x1f, &pkt),
        StatusEnqueueOutcome::Added
    );
}

#[test]
fn test_read_status_abort_leaves_window_open() {
    reset_response_state();
    read_status_par_init();

    SLAVE_READ_STATUS_BUSY.set(1);
    DEVICE_STATUS_READ_UNICAST_MODE.set(true);
    BRIDGE_DATA_VALID.set(5);
    *STATUS_MESSAGE_SEQUENCE_NUMBER.lock() = [3, 2, 1];

    read_status_abort();

    assert_eq!(SLAVE_READ_STATUS_BUSY.get(), 0);
    assert!(!DEVICE_STATUS_READ_UNICAST_MODE.get());
    assert_eq!(BRIDGE_DATA_VALID.get(), 0);
    assert_eq!(*STATUS_MESSAGE_SEQUENCE_NUMBER.lock(), [0, 0, 0]);

    let pkt = status_packet(0x1f, 0x10, [1, 2, 3]);
    assert_eq!(
        window::enqueue_status_response(0x1f, &pkt),
        StatusEnqueueOutcome::Added,
        "abort must not stop the window"
    );
}

#[test]
fn test_abort_read_status_if_busy_only_runs_when_busy() {
    reset_response_state();
    read_status_par_init();

    // Idle: the helper must leave unrelated bridge state alone.
    BRIDGE_DATA_VALID.set(5);
    abort_read_status_if_busy();
    assert_eq!(BRIDGE_DATA_VALID.get(), 5, "idle state is untouched");

    // Busy: the whole abort path runs.
    SLAVE_READ_STATUS_BUSY.set(1);
    DEVICE_STATUS_READ_UNICAST_MODE.set(true);
    *STATUS_MESSAGE_SEQUENCE_NUMBER.lock() = [3, 2, 1];

    abort_read_status_if_busy();

    assert_eq!(SLAVE_READ_STATUS_BUSY.get(), 0);
    assert!(!DEVICE_STATUS_READ_UNICAST_MODE.get());
    assert_eq!(BRIDGE_DATA_VALID.get(), 0);
    assert_eq!(*STATUS_MESSAGE_SEQUENCE_NUMBER.lock(), [0, 0, 0]);
}

#[test]
fn test_read_status_stop_closes_window() {
    reset_response_state();
    read_status_par_init();

    SLAVE_READ_STATUS_BUSY.set(1);
    DEVICE_STATUS_READ_UNICAST_MODE.set(true);
    BRIDGE_DATA_VALID.set(5);
    *STATUS_MESSAGE_SEQUENCE_NUMBER.lock() = [3, 2, 1];

    read_status_stop();

    assert_eq!(SLAVE_READ_STATUS_BUSY.get(), 0);
    assert!(!DEVICE_STATUS_READ_UNICAST_MODE.get());
    assert_eq!(BRIDGE_DATA_VALID.get(), 0);
    assert_eq!(*STATUS_MESSAGE_SEQUENCE_NUMBER.lock(), [0, 0, 0]);

    let pkt = status_packet(0x1f, 0x10, [1, 2, 3]);
    assert_eq!(
        window::enqueue_status_response(0x1f, &pkt),
        StatusEnqueueOutcome::Rejected,
        "stop closes the window"
    );
}

#[test]
fn test_read_status_start_records_mode_and_response_type() {
    reset_response_state();
    let mut pkt = status_packet(0x1f, 0x10, [1, 2, 3]);
    pkt.att_cmd_mut().value.val[0] = CMD_READ_STATUS | RESPONSE_MARKER;
    pkt.att_cmd_mut().value.dst = 0x10u16.to_le_bytes();

    fake_clock::set_ticks(1234);
    read_status_start(&mut pkt);

    assert_eq!(SLAVE_READ_STATUS_BUSY.get(), RSP_STATUS);
    assert!(DEVICE_STATUS_READ_UNICAST_MODE.get());
    assert_eq!(DEVICE_STATUS_READ_BUSY_TIMESTAMP.get(), 1234);
    assert_eq!(pkt.att_cmd().value.val[12], 1);
    assert_eq!(pkt.att_cmd().value.val[3], 0);
    assert_eq!(NOTIFICATION_REQUEST_MASK_INDEX.get(), 0);
}

// --- status read timeout -------------------------------------------------

/// The busy window is stopped one tick past the radio's timeout and the
/// status window closes with it.
#[test]
fn test_on_status_timeout_stops_a_busy_window_after_the_timeout() {
    reset_response_state();
    read_status_par_init();
    SLAVE_READ_STATUS_BUSY.set(RSP_STATUS);
    DEVICE_STATUS_READ_BUSY_TIMESTAMP.set(1000);

    let timeout =
        SLAVE_READ_STATUS_BUSY_TIMEOUT * tlsr8266_hal::mcu::clock::CLOCK_SYS_CLOCK_1US * 1000;

    // The comparison is strict: the boundary tick is still inside.
    on_status_timeout(1000 + timeout);
    assert_eq!(SLAVE_READ_STATUS_BUSY.get(), RSP_STATUS);

    on_status_timeout(1000 + timeout + 1);
    assert_eq!(SLAVE_READ_STATUS_BUSY.get(), 0, "the busy read is stopped");

    let pkt = status_packet(0x1f, 0x10, [1, 2, 3]);
    assert_eq!(
        window::enqueue_status_response(0x1f, &pkt),
        StatusEnqueueOutcome::Rejected,
        "the timeout closes the status window"
    );
}

/// An idle window is never touched by the timeout supervisor, however long
/// the clock has run.
#[test]
fn test_on_status_timeout_leaves_an_idle_window_open() {
    reset_response_state();
    read_status_par_init();
    SLAVE_READ_STATUS_BUSY.set(0);
    DEVICE_STATUS_READ_BUSY_TIMESTAMP.set(1000);

    on_status_timeout(u32::MAX);

    assert_eq!(SLAVE_READ_STATUS_BUSY.get(), 0);
    let pkt = status_packet(0x1f, 0x10, [1, 2, 3]);
    assert_eq!(
        window::enqueue_status_response(0x1f, &pkt),
        StatusEnqueueOutcome::Added,
        "an idle window stays open"
    );
}

// --- bridge countdown --------------------------------------------------

#[test]
fn test_app_bridge_cmd_handle_no_valid_data() {
    reset_response_state();
    BRIDGE_DATA_VALID.set(0);

    app_bridge_cmd_handle(1000);

    assert_eq!(crate::mesh::queues::tx_len_for_test(), 0);
}

#[test]
fn test_app_bridge_cmd_handle_countdown_decrements() {
    reset_response_state();
    BRIDGE_DATA_VALID.set(3);

    app_bridge_cmd_handle(1000);

    assert_eq!(BRIDGE_DATA_VALID.get(), 2);
}

#[test]
fn test_app_bridge_cmd_handle_immediate_transmission_queues_nothing() {
    reset_response_state();
    queue_bridge_command(0x10);

    BRIDGE_DATA_VALID.set(1);
    app_bridge_cmd_handle(1000);

    assert_eq!(BRIDGE_DATA_VALID.get(), 0);
    assert_eq!(crate::mesh::queues::tx_len_for_test(), 0);
}

#[test]
fn test_app_bridge_cmd_handle_notify_request_timing() {
    reset_response_state();
    queue_bridge_command(CMD_READ_STATUS);

    // ((16768 / 32) + 500) >> 10 = 1
    fake_clock::set_ticks(1000 + 16_768);

    app_bridge_cmd_handle(1000);

    let pkt = PKT_COMMAND.lock();
    assert_ne!(pkt.head()._type & MESH_TX_FLAG, 0);
    assert_eq!(pkt.att_cmd().value.val[PKT_VAL_MAC_APP_RELAY_TIMING], 1);
    drop(pkt);

    assert_eq!(crate::mesh::queues::tx_len_for_test(), 1);
}

#[test]
fn test_app_bridge_cmd_handle_non_notify_request() {
    reset_response_state();
    queue_bridge_command(CMD_SET_LEVEL);

    fake_clock::set_ticks(1000 + 16_768);
    app_bridge_cmd_handle(1000);

    let pkt = PKT_COMMAND.lock();
    assert_ne!(pkt.head()._type & MESH_TX_FLAG, 0);
    assert_eq!(pkt.att_cmd().value.val[PKT_VAL_MAC_APP_RELAY_TIMING], 0);
    drop(pkt);

    assert_eq!(crate::mesh::queues::tx_len_for_test(), 1);
}

#[test]
fn test_app_bridge_cmd_handle_busy_state_blocks_transmission() {
    reset_response_state();
    BRIDGE_DATA_VALID.set(2);
    SLAVE_READ_STATUS_BUSY.set(1);

    app_bridge_cmd_handle(1000);

    assert_eq!(BRIDGE_DATA_VALID.get(), 1);
    let pkt = PKT_COMMAND.lock();
    assert_eq!(pkt.head()._type & MESH_TX_FLAG, 0);
    drop(pkt);
    assert_eq!(crate::mesh::queues::tx_len_for_test(), 0);
}

#[test]
fn test_app_bridge_cmd_handle_timing_clamps_to_255() {
    reset_response_state();
    queue_bridge_command(CMD_READ_STATUS);

    let bridge_cmd_time = 1000;
    fake_clock::set_ticks((bridge_cmd_time + (0xff << 10) * CLOCK_SYS_CLOCK_1US + 1000) as u64);

    app_bridge_cmd_handle(bridge_cmd_time);

    let pkt = PKT_COMMAND.lock();
    assert_eq!(pkt.att_cmd().value.val[PKT_VAL_MAC_APP_RELAY_TIMING], 255);
    drop(pkt);

    assert_eq!(crate::mesh::queues::tx_len_for_test(), 1);
}

#[test]
fn test_service_bridge_drives_the_same_countdown() {
    reset_response_state();
    queue_bridge_command(CMD_SET_LEVEL);

    service_bridge::<TestProduct>(1000);

    assert_eq!(BRIDGE_DATA_VALID.get(), 1);
    assert_eq!(crate::mesh::queues::tx_len_for_test(), 1);
}

// --- notification mask -------------------------------------------------

#[test]
fn test_notify_req_mask_broadcast_adds_address() {
    reset_response_state();
    DEVICE_STATUS_READ_UNICAST_MODE.set(false);
    SLAVE_READ_STATUS_BUSY.set(1);

    notify_req_mask(0x56);

    assert_eq!(PKT_COMMAND.lock().att_cmd().value.val[8], 0x56);
    assert_eq!(NOTIFICATION_REQUEST_MASK_INDEX.get(), 1);
}

#[test]
fn test_notify_req_mask_broadcast_rejects_duplicate() {
    reset_response_state();
    DEVICE_STATUS_READ_UNICAST_MODE.set(false);
    SLAVE_READ_STATUS_BUSY.set(1);
    PKT_COMMAND.lock().att_cmd_mut().value.val[9] = 0x56;

    notify_req_mask(0x56);

    assert_eq!(NOTIFICATION_REQUEST_MASK_INDEX.get(), 0);
    let pkt = PKT_COMMAND.lock();
    assert_eq!(pkt.att_cmd().value.val[9], 0x56);
    assert_eq!(pkt.att_cmd().value.val[8], 0);
}

#[test]
fn test_notify_req_mask_broadcast_wraps_index() {
    reset_response_state();
    DEVICE_STATUS_READ_UNICAST_MODE.set(false);
    SLAVE_READ_STATUS_BUSY.set(1);
    NOTIFICATION_REQUEST_MASK_INDEX.set(4);

    notify_req_mask(0x78);

    assert_eq!(PKT_COMMAND.lock().att_cmd().value.val[12], 0x78);
    assert_eq!(NOTIFICATION_REQUEST_MASK_INDEX.get(), 0);
}

#[test]
fn test_notify_req_mask_unicast_clears_bridge_countdown() {
    reset_response_state();
    DEVICE_STATUS_READ_UNICAST_MODE.set(true);
    SLAVE_READ_STATUS_BUSY.set(1);
    BRIDGE_DATA_VALID.set(1);

    notify_req_mask(0x56);

    assert_eq!(BRIDGE_DATA_VALID.get(), 0);
    assert_eq!(PKT_COMMAND.lock().att_cmd().value.val[8], 0);
}

#[test]
fn test_notify_req_mask_inactive_status_ignores_request() {
    reset_response_state();
    DEVICE_STATUS_READ_UNICAST_MODE.set(false);
    SLAVE_READ_STATUS_BUSY.set(0);

    notify_req_mask(0x56);

    assert_eq!(PKT_COMMAND.lock().att_cmd().value.val[8], 0);
    assert_eq!(NOTIFICATION_REQUEST_MASK_INDEX.get(), 0);
}

#[test]
fn test_notify_req_mask_same_address_special_case() {
    reset_response_state();
    DEVICE_STATUS_READ_UNICAST_MODE.set(false);
    SLAVE_READ_STATUS_BUSY.set(0x21);

    notify_req_mask(0x10);

    assert_eq!(PKT_COMMAND.lock().att_cmd().value.val[8], 0x10);
    assert_eq!(NOTIFICATION_REQUEST_MASK_INDEX.get(), 1);
}

#[test]
fn test_notify_req_mask_same_address_blocked() {
    reset_response_state();
    DEVICE_STATUS_READ_UNICAST_MODE.set(false);
    SLAVE_READ_STATUS_BUSY.set(1);

    notify_req_mask(0x10);

    assert_eq!(PKT_COMMAND.lock().att_cmd().value.val[8], 0);
    assert_eq!(NOTIFICATION_REQUEST_MASK_INDEX.get(), 0);
}

// --- add_status --------------------------------------------------------

#[test]
fn test_add_status_queues_the_ble_notification() {
    reset_response_state();
    read_status_par_init();

    let pkt = status_packet(0x1f, 0x0010, [0xAA, 0xBB, 0xCC]);
    add_status(&pkt);

    let queued = window::peek_status_response().expect("status window entry");
    let head = queued.head();
    let dma_len = head.dma_len;
    let l2cap_len = head.l2cap_len;
    let chan_id = head.chan_id;
    assert_eq!(dma_len, 0x1d);
    assert_eq!(head._type, 2);
    assert_eq!(head.rf_len, 0x1b);
    assert_eq!(l2cap_len, 0x17);
    assert_eq!(chan_id, 4);
    assert_eq!(queued.att_data().att, 0x1b);
    assert_eq!(queued.att_data().hl, 0x12);
    assert_eq!(&queued.att_data().dat[0..3], &[0xAA, 0xBB, 0xCC]);
    assert_eq!(&queued.att_data().dat[3..5], &[0x1f, 0x00]);
    assert_eq!(&queued.att_data().dat[5..7], &[0x1f, 0x00]);
    assert_eq!(queued.att_data().dat[7], RSP_STATUS | RESPONSE_MARKER);
    assert_eq!(&queued.att_data().dat[8..10], &0x1234u16.to_le_bytes());
    assert_eq!(
        &queued.att_data().dat[10..16],
        &[0x11, 0x22, 0x33, 0x44, 0x55, 0x66]
    );
}

#[test]
fn test_add_status_duplicate_source_adds_one_entry() {
    reset_response_state();
    read_status_par_init();

    let pkt = status_packet(0x1f, 0x0010, [1, 2, 3]);
    add_status(&pkt);
    add_status(&pkt);

    assert!(window::peek_status_response().is_some());
    window::advance_status_response();
    assert!(
        window::peek_status_response().is_none(),
        "a duplicate source must not add a second entry"
    );
}

#[test]
fn test_add_status_holds_fifteen_distinct_sources() {
    reset_response_state();
    read_status_par_init();

    // Capacity is 16 with one slot reserved.
    for source in 0..15u16 {
        let pkt = status_packet(source, 0x0010, [source as u8, 0, 0]);
        add_status(&pkt);
    }

    for _ in 0..15 {
        assert!(window::peek_status_response().is_some());
        window::advance_status_response();
    }
    assert!(window::peek_status_response().is_none());
}

// --- product replies ---------------------------------------------------

/// A product reply writes only its own payload slot: the envelope fields the
/// RF frame reserves around it stay on the template, and a reply wider than
/// the honest 8-byte cap or with an opcode above `0x3f` is refused instead of
/// silently corrupting the frame.
///
/// Regression for #145: the old `build_product_reply` accepted up to 20 bytes,
/// so a 9-byte reply overwrote the response-indicator/hop/TTC block and a
/// `0x40` opcode wrote into the command marker.
#[test]
fn product_reply_never_touches_envelope() {
    reset_response_state();

    let request = status_packet(0x1f, 0x0010, [0xAA, 0xBB, 0xCC]);
    let request_value = request.att_cmd().value;
    let template = *PKT_RESPONSE.lock();

    let mut response = MeshResponse::new();
    response.op = RSP_STATUS;
    response.payload = [1, 2, 3, 4, 5, 6, 7, 8];
    response.len = 8;

    let reply = build_product_reply(&request_value, &response).expect("8-byte reply accepted");

    // The reply reuses the historical response-frame template: the product
    // cannot change the head lengths, and the mesh-TX marker is the only head
    // edit the builder makes.
    let head = reply.head();
    let dma_len = head.dma_len;
    let l2cap_len = head.l2cap_len;
    assert_eq!(dma_len, 0x27);
    assert_eq!(head.rf_len, 0x25);
    assert_eq!(l2cap_len, 0x21);
    assert_ne!(head._type & MESH_TX_FLAG, 0, "reply is marked for mesh TX");

    let value = reply.att_cmd().value;

    assert_eq!(&value.val[1..3], &0x1234u16.to_le_bytes());
    assert_eq!(&value.val[3..11], &[1, 2, 3, 4, 5, 6, 7, 8]);
    assert_eq!(&value.val[11..13], &[0, 0], "the payload stops at 8 bytes");
    assert_eq!(
        &value.val[13..15],
        &template.att_cmd().value.val[13..15],
        "TTC and hop count stay on the template"
    );
    assert_eq!(
        value.val[PKT_VAL_MAC_APP_RESPONSE_TYPE],
        response_indicator(request_value.val[0] & 0x3f, &request_value.val[3..13])
    );
    assert_eq!(
        &value.val[16..18],
        &template.att_cmd().value.val[16..18],
        "link interval and relay timing stay on the template"
    );
    assert_eq!(value.val[0], RSP_STATUS | RESPONSE_MARKER);

    // Nine bytes no longer fits between the payload and the indicator, and an
    // opcode above the six-bit vendor range would overwrite the command
    // marker. Both are refused and queue nothing.
    let mut too_long = response;
    too_long.len = 9;
    assert!(
        !enqueue_product_reply_with_retry(&request_value, 0, &too_long),
        "a 9-byte reply must be rejected"
    );

    let mut bad_op = response;
    bad_op.op = 0x40;
    assert!(
        !enqueue_product_reply_with_retry(&request_value, 0, &bad_op),
        "an op above 0x3f must be rejected"
    );
    assert_eq!(
        crate::mesh::queues::tx_len_for_test(),
        0,
        "a rejected reply queues nothing"
    );
}

/// A reply opcode from the platform's reserved namespace is refused before it
/// can become a frame, exactly like an over-long payload or an opcode above
/// `0x3f`: nothing is queued on the RF mesh and nothing enters the status
/// window.
#[test]
fn reserved_reply_op_is_refused() {
    reset_response_state();

    let request = status_packet(0x1f, 0x0010, [0xAA, 0xBB, 0xCC]);
    let request_value = request.att_cmd().value;

    let mut response = MeshResponse::new();
    response.op = RSP_ACK;
    response.payload[0] = 0x5a;
    response.len = 1;
    assert!(
        build_product_reply(&request_value, &response).is_none(),
        "the acknowledgement opcode can never be a product reply"
    );

    for op in mesh_protocol::legacy::platform::RESERVED_MESH_OPS {
        let mut reserved = response;
        reserved.op = op;

        assert!(
            build_product_reply(&request_value, &reserved).is_none(),
            "op {op:#04x} is reserved and must be refused"
        );
        assert!(
            !enqueue_product_reply_with_retry(&request_value, 0, &reserved),
            "op {op:#04x} must not queue a mesh frame"
        );
        assert_eq!(
            crate::mesh::queues::tx_len_for_test(),
            0,
            "op {op:#04x} leaves the RF mesh queue empty"
        );
        assert!(
            crate::window::peek_status_response().is_none(),
            "op {op:#04x} leaves the status window empty"
        );
    }

    // A free reply opcode is still accepted, so the gate is the namespace and
    // not the whole space above it.
    let mut free = response;
    free.op = 0x3e;
    assert!(build_product_reply(&request_value, &free).is_some());
}

#[test]
fn test_product_reply_keeps_the_request_retry_budget() {
    reset_response_state();

    let request = status_packet(0x1f, 0x0010, [1, 2, 3]);
    let mut response = MeshResponse::new();
    response.op = RSP_STATUS;
    response.payload[0] = 0x42;
    response.len = 1;

    assert!(enqueue_product_reply_with_retry(
        &request.att_cmd().value,
        3,
        &response
    ));

    let queue = crate::mesh::queues::MESH_TX_QUEUE.lock();
    assert_eq!(queue[0].send_count, 3);
}

// --- poll_status_notification ------------------------------------------

#[test]
fn test_poll_status_notification_drains_the_window() {
    reset_response_state();
    read_status_par_init();

    let pkt = status_packet(0x1f, 0x0010, [1, 2, 3]);
    add_status(&pkt);

    let first = poll_status_notification::<TestProduct>().expect("window entry");
    let chan_id = first.packet.head().chan_id;
    assert_eq!(chan_id, 4);
    assert_eq!(first.packet.att_data().dat[7], RSP_STATUS | RESPONSE_MARKER);
    assert!(
        poll_status_notification::<TestProduct>().is_none(),
        "one packet per poll; the window is drained"
    );
}

#[test]
fn test_poll_status_notification_builds_a_node_report() {
    reset_response_state();
    node::MESH_NODE_REPORT_ENABLE.set(true);
    node::init_table();
    node::update_local_status([0x11, 0x22]);

    let report = poll_status_notification::<TestProduct>().expect("node report");
    let packet = report.packet;
    let head = packet.head();
    let dma_len = head.dma_len;
    let l2cap_len = head.l2cap_len;
    let chan_id = head.chan_id;
    assert_eq!(dma_len, 0x1d);
    assert_eq!(head._type, 2);
    assert_eq!(head.rf_len, 0x1b);
    assert_eq!(l2cap_len, 0x17);
    assert_eq!(chan_id, 4);
    assert_eq!(packet.att_cmd().opcode, 0x1b);
    assert_eq!(packet.att_cmd().handle, 0x12);
    assert_eq!(packet.att_cmd().value.val[0], 0xdc);
    let vendor_id = radio_config().vendor_id;
    assert_eq!(packet.att_cmd().value.val[1], vendor_id as u8);
    assert_eq!(packet.att_cmd().value.val[2], (vendor_id >> 8) as u8);
    assert_eq!(packet.att_cmd().value.val[3], 0x10, "self address");
    assert_eq!(packet.att_cmd().value.val[4], 1, "self sequence");
    assert_eq!(&packet.att_cmd().value.val[5..7], &[0x11, 0x22]);
}

#[test]
fn test_poll_status_notification_idle_returns_none() {
    reset_response_state();

    assert!(poll_status_notification::<TestProduct>().is_none());
}
