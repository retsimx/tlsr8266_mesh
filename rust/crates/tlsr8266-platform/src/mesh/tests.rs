//! Host tests for [`super::send`]: which queue the result reports, the opcode
//! and length gates, and the documented self-delivery rule.

use mesh_protocol::legacy::platform::RESERVED_MESH_OPS;
use mesh_protocol::packet_types::{PacketAttCmd, PacketAttValue, PacketL2capHead};
use tlsr8266_hal::mcu::clock::fake_clock;
use tlsr8266_radio::host_mmio::FakeMmio;

use crate::api::PlatformError;
use crate::mesh::queues::{self, dropped_mesh_rx, enqueue_mesh_tx, submit_frame};
use crate::mesh::router::{self, RouteContext};
use crate::test_product;

/// This node's address in these tests.
const DEVICE: u16 = 0x1234;
/// A destination that matches neither this node nor any group.
const OTHER_NODE: u16 = 0x0100;
/// A group this node belongs to in these tests.
const GROUP: u16 = 0x8001;
/// A free product opcode (`0x30`) used by the accepted sends.
const PRODUCT_OP: u8 = 0x30;

/// One minimal packet, enough for the queue and delivery-rule tests.
fn test_packet(dst: u16, sno: u8) -> mesh_protocol::packet_types::Packet {
    mesh_protocol::packet_types::Packet {
        att_cmd: PacketAttCmd {
            head: PacketL2capHead {
                dma_len: 0,
                _type: 0,
                rf_len: 0,
                l2cap_len: 0,
                chan_id: 0,
            },
            opcode: 0,
            handle: 0,
            handle1: 0,
            value: PacketAttValue {
                sno: [sno, 0, 0],
                src: DEVICE.to_le_bytes(),
                dst: dst.to_le_bytes(),
                val: [0; 23],
            },
        },
    }
}

/// One auxiliary RF frame, as [`crate::mesh::queues::queue_mesh_packet`] builds
/// it for local delivery.
fn test_frame(dst: u16, sno: u8) -> tlsr8266_radio::RadioFrame {
    tlsr8266_radio::RadioFrame {
        tag: tlsr8266_radio::FrameIngressTag::RfValidatedAux,
        packet: test_packet(dst, sno),
    }
}

/// Every process-wide input [`super::send`] reads or writes starts clean.
fn reset() {
    fake_clock::reset();
    FakeMmio::reset();
    tlsr8266_hal::drivers::flash::fake_flash::FakeFlash::reset();
    tlsr8266_radio::reset_radio_state_for_test();
    queues::reset_for_test();
    crate::mesh::codec::reset_for_test();
    crate::mesh::node::reset_for_test();
    crate::mesh::addressing::reset_for_test();
    crate::mesh::response::reset_for_test();
    crate::window::stop_status_window();
    crate::mesh::security::reset_security_state_for_test();
    crate::mesh::observations::reset_for_test();
    crate::mesh::router::reset_for_test();
    test_product::reset();
    crate::mesh::addressing::set_device_address(DEVICE);
}

/// Fill the transmit queue with packets for another node.
fn fill_tx_queue() {
    let filler = test_packet(OTHER_NODE, 1);
    for _ in 0..queues::MESH_TX_QUEUE_CAPACITY {
        assert!(enqueue_mesh_tx(&filler, 0, 0));
    }
}

/// Fill the local receive queue with a frame this node matches.
fn fill_rx_queue() {
    let frame = test_frame(DEVICE, 1);
    for _ in 0..queues::MESH_RX_QUEUE_CAPACITY {
        assert!(submit_frame(frame));
    }
}

/// A full transmit queue is reported, and once a slot frees the send succeeds
/// with the sequence number stamped on the queued frame.
#[test]
fn send_reports_queue_full() {
    reset();
    fill_tx_queue();

    assert_eq!(
        super::send(0x01, &[], OTHER_NODE, 0, false),
        Err(PlatformError::QueueFull),
        "a dropped frame must not report a sequence number"
    );

    queues::MESH_TX_QUEUE.lock().pop();
    let sno = super::send(0x01, &[], OTHER_NODE, 0, false).expect("one free slot");
    let queued = *queues::MESH_TX_QUEUE
        .lock()
        .last()
        .expect("the send queued one frame");
    assert_eq!(sno, queued.pkt.mesh().sno);
}

/// The result reports the queue that carries the frame off this node: the
/// transmit queue for a group frame, the local receive queue only for a
/// device-addressed frame.
#[test]
fn send_result_follows_the_transmit_queue() {
    reset();
    crate::mesh::addressing::set_group_addresses([GROUP, 0, 0, 0, 0, 0, 0, 0]);

    // Group frame with the local RX copy refused: the TX queue still carries it,
    // so the send succeeds and only the RX drop counter moves.
    fill_rx_queue();
    let dropped = dropped_mesh_rx();
    assert!(
        super::send(0x01, &[], GROUP, 0, false).is_ok(),
        "a transmitted group frame is a success even without a local copy"
    );
    assert_eq!(dropped_mesh_rx(), dropped + 1);

    // The same group with the TX queue full is a failure.
    let filler = test_packet(OTHER_NODE, 1);
    for _ in 0..queues::MESH_TX_QUEUE_CAPACITY - queues::tx_len_for_test() {
        assert!(enqueue_mesh_tx(&filler, 0, 0));
    }
    assert_eq!(
        super::send(0x01, &[], GROUP, 0, false),
        Err(PlatformError::QueueFull)
    );

    // Device-addressed frames are delivered locally only, so the local receive
    // queue decides: full means the frame went nowhere.
    for dst in [DEVICE, 0] {
        let dropped = dropped_mesh_rx();
        assert_eq!(
            super::send(0x01, &[], dst, 0, false),
            Err(PlatformError::QueueFull),
            "dst {dst:#06x} is device-addressed"
        );
        assert_eq!(dropped_mesh_rx(), dropped + 1);
    }

    // With receive room the same frames are accepted and never transmitted.
    for _ in 0..queues::MESH_RX_QUEUE_CAPACITY {
        let _ = queues::MESH_RX_CHANNEL.try_receive();
    }
    for dst in [DEVICE, 0] {
        assert!(
            super::send(0x01, &[], dst, 0, false).is_ok(),
            "dst {dst:#06x} is delivered locally"
        );
    }
    assert_eq!(
        queues::tx_len_for_test(),
        queues::MESH_TX_QUEUE_CAPACITY,
        "a device-addressed frame is never transmitted"
    );
}

/// Reserved opcodes and an oversized parameter block are refused before
/// anything is queued.
#[test]
fn send_rejects_reserved_opcodes_and_long_params() {
    reset();

    assert_eq!(
        super::send(0x40, &[], OTHER_NODE, 0, false),
        Err(PlatformError::ReservedOpcode),
        "outside the product range"
    );

    for op in RESERVED_MESH_OPS {
        assert_eq!(
            super::send(op, &[], OTHER_NODE, 0, false),
            Err(PlatformError::ReservedOpcode),
            "op {op:#04x} is reserved by the platform"
        );
    }

    let params = [0u8; 11];
    assert_eq!(
        super::send(0x01, &params, OTHER_NODE, 0, false),
        Err(PlatformError::TooLong)
    );

    assert_eq!(queues::tx_len_for_test(), 0, "nothing reached the TX queue");
    assert_eq!(
        queues::MESH_RX_CHANNEL.len(),
        0,
        "nothing reached the RX channel"
    );
    assert_eq!(dropped_mesh_rx(), 0, "nothing was dropped either");
    assert_eq!(queues::dropped_mesh_tx(), 0);
}

/// The full ten-byte parameter block is accepted and copied into `val[3..13]`;
/// nothing is truncated and the padding past it stays zero.
#[test]
fn send_accepts_a_full_ten_byte_param_block() {
    reset();

    let params = [1u8, 2, 3, 4, 5, 6, 7, 8, 9, 10];
    let sno = super::send(0x01, &params, OTHER_NODE, 0, false).expect("ten bytes are the cap");

    let queued = *queues::MESH_TX_QUEUE
        .lock()
        .last()
        .expect("the send queued one frame");
    assert_eq!(sno, queued.pkt.mesh().sno);
    assert_eq!(
        queued.pkt.att_cmd().value.val[3..13],
        params,
        "every parameter byte reached the frame"
    );
}

/// A command sent to a group this node belongs to reaches the product through
/// the router, exactly like a received frame.
#[test]
fn send_to_own_group_is_delivered_locally() {
    reset();
    crate::mesh::addressing::set_group_addresses([GROUP, 0, 0, 0, 0, 0, 0, 0]);

    let sno = super::send(PRODUCT_OP, &[1, 2], GROUP, 0, false).expect("queued");
    assert_eq!(
        queues::tx_len_for_test(),
        1,
        "the frame is also transmitted"
    );

    let frame = queues::MESH_RX_CHANNEL
        .try_receive()
        .expect("the local self-delivery copy");
    assert_eq!(frame.packet.mesh().sno, sno, "same frame, same sequence");

    // The context the `mesh_rx` task stamps at ingress.
    router::route::<test_product::TestProduct>(
        frame,
        RouteContext {
            connected: false,
            allow_aux_rx: true,
            link_interval_ms: 7,
        },
    );

    assert_eq!(test_product::mesh_calls(), 1);
}

/// Regression: `QueueFull` from a send to this node's own group or to the
/// broadcast means nothing was sent, so no local copy reaches the product.
#[test]
fn send_to_own_group_with_tx_full_delivers_nothing() {
    for dst in [GROUP, 0xffff] {
        reset();
        crate::mesh::addressing::set_group_addresses([GROUP, 0, 0, 0, 0, 0, 0, 0]);
        fill_tx_queue();

        assert_eq!(
            super::send(PRODUCT_OP, &[1, 2], dst, 0, false),
            Err(PlatformError::QueueFull),
            "dst {dst:#06x}"
        );
        assert_eq!(
            queues::MESH_RX_CHANNEL.len(),
            0,
            "dst {dst:#06x}: no local copy after QueueFull"
        );
        assert_eq!(dropped_mesh_rx(), 0, "dst {dst:#06x}");
    }
}
