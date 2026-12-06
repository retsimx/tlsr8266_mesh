//! Host tests for [`super`]: what each host opcode does and, just as important,
//! what it must never reach.
//!
//! The recording product below is the assertion vehicle for the routing
//! guarantee: `0x02`/`0x03` are consumed by the platform, so its call counter
//! must stay at zero for them and move exactly once for a reserved opcode.

use super::*;
use core::sync::atomic::{AtomicU32, Ordering};

use mesh_protocol::uart::{compute_crc, verify_crc, UartMsg, UART_DATA_LEN, UART_PAYLOAD_MAX_SIZE};
use tlsr8266_hal::common::sync::{CriticalSectionMutex, SimplifyLS};
use tlsr8266_hal::mcu::clock::fake_clock;
use tlsr8266_radio::host_mmio::FakeMmio;

use crate::api::{MeshRequest, MeshResponse, Product, ProductAttribute, UartRequest, UartResponse};
use crate::mesh::{addressing, node, queues as mesh_queues};
use crate::uart::queues;

/// Wire byte of the mesh-bridge send opcode.
const BRIDGE_SEND: u8 = UartMsg::LightCtrl as u8;
/// Wire byte of the status-refresh opcode.
const STATUS_REFRESH: u8 = UartMsg::LightStatus as u8;
/// A device-to-host class the platform only acknowledges (`0x05`, panic record).
const PANIC_MESSAGE: u8 = UartMsg::PanicMessage as u8;
/// First opcode of the product-local range.
const PRODUCT_OP: u8 = 0x80;

/// How many times the product's UART ingress ran.
static UART_CALLS: AtomicU32 = AtomicU32::new(0);
/// Opcode the product last observed.
static REQUEST_OP: AtomicU32 = AtomicU32::new(0);
/// Payload length the product last observed.
static REQUEST_LEN: AtomicU32 = AtomicU32::new(0);
/// Payload bytes the product last observed.
static REQUEST_BYTES: CriticalSectionMutex<[u8; UART_PAYLOAD_MAX_SIZE]> =
    CriticalSectionMutex::new([0; UART_PAYLOAD_MAX_SIZE]);
/// How many payload bytes the product answers with; `0` means no reply.
static REPLY_LEN: AtomicU32 = AtomicU32::new(0);

/// A product that records what it was handed and answers on demand.
struct RecordingProduct;

impl Product for RecordingProduct {
    type GattId = ();

    const PROFILE: &'static [ProductAttribute<Self::GattId>] = &[];

    fn on_mesh(_request: MeshRequest, _response: &mut MeshResponse) {}

    fn on_uart(request: UartRequest<'_>, response: &mut UartResponse) {
        UART_CALLS.fetch_add(1, Ordering::Relaxed);
        REQUEST_OP.store(u32::from(request.op), Ordering::Relaxed);
        REQUEST_LEN.store(request.payload.len() as u32, Ordering::Relaxed);
        let copied = request.payload.len().min(UART_PAYLOAD_MAX_SIZE);
        REQUEST_BYTES.lock()[..copied].copy_from_slice(&request.payload[..copied]);

        let requested = REPLY_LEN.load(Ordering::Relaxed) as usize;
        if requested == 0 {
            return;
        }

        let len = requested.min(response.payload.len());
        for (index, byte) in response.payload[..len].iter_mut().enumerate() {
            *byte = 0xA0 + index as u8;
        }
        response.len = len as u8;
    }
}

/// Every process-wide input the bridge reads or writes starts clean.
fn reset() {
    FakeMmio::reset();
    fake_clock::reset();
    crate::uart::reset_for_test();
    mesh_queues::reset_for_test();
    addressing::set_device_address(0);
    node::reset_for_test();
    UART_CALLS.store(0, Ordering::Relaxed);
    REQUEST_OP.store(0, Ordering::Relaxed);
    REQUEST_LEN.store(0, Ordering::Relaxed);
    REQUEST_BYTES.lock().fill(0);
    REPLY_LEN.store(0, Ordering::Relaxed);
}

/// An empty, CRC-sealed frame carrying `op` at the command byte.
fn frame_with_op(op: u8) -> UartData {
    let mut frame = UartData {
        len: UART_DATA_LEN as u32,
        data: [0; UART_DATA_LEN],
    };
    frame.data[MSG_TYPE_INDEX] = op;
    compute_crc(&mut frame);
    frame
}

/// A bridge send frame with every field distinct, addressed to a peer.
fn bridge_send_frame(dst: u16) -> UartData {
    let mut frame = UartData {
        len: UART_DATA_LEN as u32,
        data: [0; UART_DATA_LEN],
    };
    frame.data[MSG_TYPE_INDEX] = BRIDGE_SEND;
    frame.data[protocol::CTRL_DESTINATION_RANGE].copy_from_slice(&dst.to_le_bytes());
    for (index, byte) in frame.data[protocol::CTRL_PAYLOAD_RANGE]
        .iter_mut()
        .enumerate()
    {
        *byte = (index as u8) + 1;
    }
    frame.data[protocol::CTRL_RETRANSMIT_INDEX] = 2;
    frame.data[protocol::CTRL_ACK_FLAG_INDEX] = 1;
    compute_crc(&mut frame);
    frame
}

/// An ACK-marked frame (`data[1] == 0xff`) that also carries a command byte.
fn ack_marked_frame(op: u8) -> UartData {
    let mut frame = frame_with_op(op);
    frame.data[protocol::ACK_MARKER_INDEX] = u8::from(UartMsg::Ack);
    compute_crc(&mut frame);
    frame
}

/// `0x02` relays into the mesh and the ACK carries the sequence number the mesh
/// actually assigned, not zeros.
#[test]
fn test_bridge_send_forwards_to_the_mesh_and_acks_the_mesh_sno() {
    reset();
    // A non-zero identity makes the seeded mesh sequence number non-zero, so a
    // dispatch that ACKed with `[0; 3]` could not pass.
    addressing::set_device_address(0x1234);

    let frame = bridge_send_frame(0x2000);
    let dispatch = dispatch::<RecordingProduct>(&frame);

    let queued = mesh_queues::MESH_TX_QUEUE.lock();
    assert_eq!(queued.len(), 1, "the command travels the one mesh TX path");
    assert_eq!(
        dispatch.sno,
        queued[0].pkt.mesh().sno,
        "the ACK must carry the mesh's own sequence number"
    );
    assert_ne!(dispatch.sno, [0; 3]);
    assert!(dispatch.reply.is_none());
    drop(queued);

    assert_eq!(
        UART_CALLS.load(Ordering::Relaxed),
        0,
        "a platform opcode must never reach the product"
    );
}

/// With the mesh transmit queue full, a `0x02` frame is ACKed with `00 00 00`:
/// the frame never reached the queue that carries it off this node. A broadcast
/// this node also matches is not applied locally either.
///
/// Regression evidence for #148: on `2b85e02` the ACK carried the sequence
/// number the dropped frame would have had, so this test fails there. Before
/// #126 the broadcast's local copy was still delivered.
#[test]
fn bridge_ack_reports_no_sequence_when_mesh_queue_full() {
    // A peer destination and a broadcast are both transmitted, so the transmit
    // queue decides whether the frame went anywhere.
    for dst in [0x2000, 0xffff] {
        reset();
        addressing::set_device_address(0x1234);

        let filler = crate::mesh::codec::construct_packet(0, 0x0100, &[0x01, 0, 0], 0, false);
        for _ in 0..mesh_queues::MESH_TX_QUEUE_CAPACITY {
            assert!(mesh_queues::enqueue_mesh_tx(&filler, 0, 0));
        }

        let dispatch = dispatch::<RecordingProduct>(&bridge_send_frame(dst));

        assert_eq!(
            dispatch.sno, [0; 3],
            "dst {dst:#06x}: a dropped mesh frame must not be ACKed with a sequence number"
        );
        assert!(dispatch.reply.is_none());
        assert_eq!(
            mesh_queues::tx_len_for_test(),
            mesh_queues::MESH_TX_QUEUE_CAPACITY,
            "dst {dst:#06x}: the frame was dropped, not queued"
        );
        assert_eq!(
            mesh_queues::MESH_RX_CHANNEL.len(),
            0,
            "dst {dst:#06x}: nothing is delivered locally"
        );
    }
}

/// The send fingerprint is recorded before the mesh can echo the frame back, and
/// the decoded command keeps every field from its own offset.
#[test]
fn test_bridge_send_records_the_send_fingerprint() {
    reset();

    let frame = bridge_send_frame(0x1234);

    assert_eq!(
        protocol::decode_command(&frame),
        Some(BridgeCommand::Send {
            dst: 0x1234,
            payload: [1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13],
            retransmit: 2,
            ack: true,
        })
    );

    let _ = dispatch::<RecordingProduct>(&frame);

    let expected_fingerprint = protocol::fingerprint(&frame);
    let sent = transport::UART_SENT_DEDUP.lock();
    assert_eq!(sent.len(), 1);
    assert_eq!(sent.front().unwrap(), &expected_fingerprint);
}

/// An ACK-marked frame is the retry logic's business, whatever command byte it
/// carries: it is never dispatched, never reaches the product and never relays
/// into the mesh.
#[test]
fn test_ack_marked_frame_is_not_dispatched_to_the_product() {
    reset();
    let mesh_len_before = mesh_queues::tx_len_for_test();

    let dispatch = dispatch::<RecordingProduct>(&ack_marked_frame(PRODUCT_OP));

    assert_eq!(
        UART_CALLS.load(Ordering::Relaxed),
        0,
        "an ACK frame must never reach the product"
    );
    assert!(dispatch.reply.is_none());
    assert_eq!(dispatch.sno, [0; 3]);
    assert_eq!(queues::TX_CHANNEL.len(), 0);
    assert_eq!(
        mesh_queues::tx_len_for_test(),
        mesh_len_before,
        "an ACK frame queues no mesh transmission"
    );
}

/// The same holds for the bridge-send opcode: an ACK-marked `0x02` is not a
/// second mesh command.
#[test]
fn test_ack_marked_bridge_send_never_reaches_the_mesh() {
    reset();
    let mesh_len_before = mesh_queues::tx_len_for_test();

    let dispatch = dispatch::<RecordingProduct>(&ack_marked_frame(BRIDGE_SEND));

    assert_eq!(dispatch.sno, [0; 3]);
    assert!(dispatch.reply.is_none());
    assert_eq!(
        mesh_queues::tx_len_for_test(),
        mesh_len_before,
        "an ACK-marked 0x02 must not be relayed"
    );
    assert_eq!(UART_CALLS.load(Ordering::Relaxed), 0);
}

/// `0x03` enables both report paths and is acknowledged with zeros.
///
/// The host-attached latch also enables them, so the frame that consumes the
/// latch is dispatched first and the reporting it turned on is switched back
/// off: what is left is exactly the refresh policy.
#[test]
fn test_status_refresh_enables_both_report_paths() {
    reset();

    let _ = dispatch::<RecordingProduct>(&frame_with_op(PANIC_MESSAGE));
    observations::set_enabled(false);
    node::report_enable(false);
    assert!(!observations::enabled());
    assert!(!node::MESH_NODE_REPORT_ENABLE.get());

    let frame = frame_with_op(STATUS_REFRESH);
    assert_eq!(
        protocol::decode_command(&frame),
        Some(BridgeCommand::RefreshStatus),
        "0x03 decodes to the platform refresh, never to a product command"
    );

    let dispatch = dispatch::<RecordingProduct>(&frame);

    assert_eq!(dispatch.sno, [0; 3]);
    assert_eq!(dispatch.reply, None);
    assert!(
        observations::enabled(),
        "the refresh enables the UART node observations"
    );
    assert!(
        node::MESH_NODE_REPORT_ENABLE.get(),
        "the refresh enables the mesh node reports"
    );
    assert_eq!(mesh_queues::tx_len_for_test(), 0);
    assert_eq!(
        UART_CALLS.load(Ordering::Relaxed),
        0,
        "a platform opcode must never reach the product"
    );
}

/// Neither platform opcode is routed to the product, however many times the host
/// sends them.
#[test]
fn test_platform_opcodes_never_reach_the_product() {
    reset();

    for op in [BRIDGE_SEND, STATUS_REFRESH] {
        let _ = dispatch::<RecordingProduct>(&frame_with_op(op));
    }

    assert_eq!(
        UART_CALLS.load(Ordering::Relaxed),
        0,
        "the platform routes 0x02/0x03 before the product arm"
    );
}

/// A reserved opcode reaches the product with exactly the 39-byte payload span
/// and never touches the mesh.
#[test]
fn test_reserved_opcode_reaches_the_product_with_the_39_byte_payload() {
    reset();

    let mut frame = frame_with_op(PRODUCT_OP);
    for (index, byte) in frame.data[UART_PAYLOAD_OFFSET..UART_CRC_OFFSET]
        .iter_mut()
        .enumerate()
    {
        *byte = (index as u8) + 1;
    }
    compute_crc(&mut frame);

    let dispatch = dispatch::<RecordingProduct>(&frame);

    assert_eq!(UART_CALLS.load(Ordering::Relaxed), 1);
    assert_eq!(
        REQUEST_LEN.load(Ordering::Relaxed) as usize,
        UART_PAYLOAD_MAX_SIZE,
        "the product sees the whole payload span"
    );
    assert_eq!(
        REQUEST_BYTES.lock().as_slice(),
        &frame.data[UART_PAYLOAD_OFFSET..UART_CRC_OFFSET]
    );
    assert_eq!(dispatch.sno, [0; 3]);
    assert!(
        dispatch.reply.is_none(),
        "an empty response (len == 0) emits nothing"
    );
    assert_eq!(
        mesh_queues::tx_len_for_test(),
        0,
        "a product opcode never queues a mesh transmission"
    );
    assert_eq!(mesh_queues::MESH_RX_CHANNEL.len(), 0);
    assert_eq!(queues::TX_CHANNEL.len(), 0);
}

/// Two distinct product opcodes reach the product as distinct requests, and
/// each reply is framed with the opcode the host sent.
///
/// Regression for #145: before `Product::on_uart` carried `request.op`, a
/// product could only guess its command from the payload, so `0x80` and `0x81`
/// were indistinguishable requests.
#[test]
fn product_receives_its_opcode() {
    reset();
    REPLY_LEN.store(2, Ordering::Relaxed);

    for op in [0x80u8, 0x81] {
        let dispatch = dispatch::<RecordingProduct>(&frame_with_op(op));

        assert_eq!(
            REQUEST_OP.load(Ordering::Relaxed) as u8,
            op,
            "the product must see the opcode it was sent"
        );
        let reply = dispatch.reply.expect("a non-empty response emits a frame");
        assert_eq!(
            reply.data[MSG_TYPE_INDEX], op,
            "the reply is framed with the request's opcode"
        );
        assert_eq!(
            &reply.data[UART_PAYLOAD_OFFSET..UART_PAYLOAD_OFFSET + 2],
            &[0xA0, 0xA1]
        );
    }

    assert_eq!(UART_CALLS.load(Ordering::Relaxed), 2);
}

/// A non-empty response emits a frame with the same opcode, the response length
/// and a valid CRC.
#[test]
fn test_product_reply_emits_a_frame_with_the_same_opcode_and_a_valid_crc() {
    reset();
    REPLY_LEN.store(4, Ordering::Relaxed);

    let dispatch = dispatch::<RecordingProduct>(&frame_with_op(PRODUCT_OP));
    let reply = dispatch.reply.expect("a Reply result emits a frame");

    assert_eq!(reply.data[MSG_TYPE_INDEX], PRODUCT_OP);
    assert_eq!(reply.len, UART_DATA_LEN as u32);
    assert_eq!(
        &reply.data[UART_PAYLOAD_OFFSET..UART_PAYLOAD_OFFSET + 4],
        &[0xA0, 0xA1, 0xA2, 0xA3]
    );
    assert_eq!(
        reply.data[UART_PAYLOAD_OFFSET + 4],
        0,
        "only the reported length is copied"
    );
    assert!(verify_crc(&reply), "the reply must carry a valid CRC");
    assert_eq!(dispatch.sno, [0; 3]);
    assert_eq!(
        mesh_queues::tx_len_for_test(),
        0,
        "a product reply is a UART frame, not a mesh packet"
    );
}

/// An empty response emits nothing and is still ACKed with zeros.
#[test]
fn test_product_unsupported_emits_no_reply() {
    reset();
    REPLY_LEN.store(0, Ordering::Relaxed);

    let dispatch = dispatch::<RecordingProduct>(&frame_with_op(PRODUCT_OP));

    assert_eq!(UART_CALLS.load(Ordering::Relaxed), 1);
    assert!(dispatch.reply.is_none());
    assert_eq!(dispatch.sno, [0; 3]);
    assert_eq!(queues::TX_CHANNEL.len(), 0);
}

/// An opcode with no handler is acknowledged with zeros, executes nothing and
/// records nothing.
#[test]
fn test_unknown_host_opcode_is_acknowledged_with_zeros() {
    reset();

    let dispatch = dispatch::<RecordingProduct>(&frame_with_op(PANIC_MESSAGE));

    assert_eq!(dispatch.sno, [0; 3]);
    assert_eq!(dispatch.reply, None);
    assert_eq!(
        UART_CALLS.load(Ordering::Relaxed),
        0,
        "an outbound-only class is not a product opcode"
    );
    assert!(transport::UART_SENT_DEDUP.lock().is_empty());
    assert_eq!(mesh_queues::tx_len_for_test(), 0);
}

/// The first valid frame starts the bridge exactly once, and it does so before
/// the frame's own command so reporting is on before the first node dump — which
/// is what puts this node's status frame on the wire.
#[test]
fn test_first_valid_frame_starts_the_bridge_once() {
    reset();
    // The node table must hold this node for the dump enabling performs to have
    // something to report.
    addressing::set_device_address(0x0034);
    node::init_table();
    assert!(!observations::host_started());
    assert!(!transport::UART_STARTED_SIGNAL.signaled());

    let first = frame_with_op(PANIC_MESSAGE);
    let _ = dispatch::<RecordingProduct>(&first);

    assert!(
        observations::host_started(),
        "the first valid frame attaches the host"
    );
    assert!(
        transport::UART_STARTED_SIGNAL.signaled(),
        "the parked send task must be woken"
    );
    assert!(observations::enabled());

    // Attaching reaches the wire, not just the flags: enabling the reports emits
    // this node's initial dump onto the transmit channel.
    assert_eq!(
        queues::TX_CHANNEL.len(),
        1,
        "the attach dump must reach the host"
    );
    let dump = queues::TX_CHANNEL
        .try_receive()
        .expect("the node dump frame");
    assert_eq!(dump.data[MSG_TYPE_INDEX], u8::from(UartMsg::NodeStatus));
    assert_eq!(dump.data[3], 0x34, "the dump reports this node");
    assert_eq!(dump.data[4], 1, "this node is online");

    // A second valid frame must not run the start-up policy again.
    observations::set_enabled(false);
    node::report_enable(false);
    let _ = dispatch::<RecordingProduct>(&first);
    assert!(!observations::enabled(), "the bridge starts exactly once");
    assert!(!node::MESH_NODE_REPORT_ENABLE.get());
}
