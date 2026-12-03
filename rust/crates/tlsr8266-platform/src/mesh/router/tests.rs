//! Host tests for [`super`]: moved verbatim from `router/mod.rs`.

use super::*;
use core::sync::atomic::{AtomicBool, AtomicU32};

use mesh_protocol::legacy::light as wire_light;
use mesh_protocol::legacy::platform as wire;
use mesh_protocol::packet_types::{MeshPkt, PacketAttWrite, PacketL2capHead};
use tlsr8266_hal::common::sync::SimplifyLS;
use tlsr8266_hal::mcu::clock::fake_clock;
use tlsr8266_radio::host_mmio::FakeMmio;
use tlsr8266_radio::types::{
    INTERNAL_PAR_PACKET_FORMAT_MODE, INTERNAL_PAR_RETRANSMIT_COUNT, INTERNAL_PAR_SEND_ACK,
    INTERNAL_PAR_STATUS_DATA, MESH_PAR_STATUS_TICK, PACKET_FORMAT_STANDARD_PARAMS,
};

use crate::api::{MeshRequest, MeshResponse, Product, ProductAttribute};
use crate::mesh::codec::RC_PKT_BUF;
use crate::mesh::node::{MESH_NODE_MAX, MESH_NODE_ST};
use crate::mesh::queues::{
    dropped_mesh_tx, tx_len_for_test, MESH_TX_QUEUE, MESH_TX_QUEUE_CAPACITY,
};

/// The node this device is in these tests.
const DEVICE: u16 = 0x0010;

static PRODUCT_CALLS: AtomicU32 = AtomicU32::new(0);
static PRODUCT_REPLY: AtomicBool = AtomicBool::new(false);
static PRODUCT_OP: AtomicU32 = AtomicU32::new(0);
static PRODUCT_PARAMS: CriticalSectionMutex<[u8; 16]> = CriticalSectionMutex::new([0; 16]);
static PRODUCT_RESPONSE: CriticalSectionMutex<MeshResponse> =
    CriticalSectionMutex::new(MeshResponse::new());

struct RecordingProduct;

impl Product for RecordingProduct {
    type GattId = ();

    const PROFILE: &'static [ProductAttribute<Self::GattId>] = &[];

    fn on_mesh(request: MeshRequest, response: &mut MeshResponse) {
        PRODUCT_CALLS.fetch_add(1, Ordering::Relaxed);
        PRODUCT_OP.store(u32::from(request.op), Ordering::Relaxed);
        *PRODUCT_PARAMS.lock() = request.params;
        if PRODUCT_REPLY.load(Ordering::Relaxed) {
            *response = *PRODUCT_RESPONSE.lock();
        }
    }
}

/// Every process-wide input the router reads or writes starts clean.
fn reset() {
    fake_clock::reset();
    FakeMmio::reset();
    tlsr8266_hal::drivers::flash::fake_flash::FakeFlash::reset();
    tlsr8266_radio::reset_radio_state_for_test();
    crate::mesh::queues::reset_for_test();
    crate::mesh::codec::reset_for_test();
    crate::mesh::node::reset_for_test();
    crate::mesh::addressing::reset_for_test();
    crate::mesh::response::reset_for_test();
    crate::window::stop_status_window();
    crate::mesh::security::reset_security_state_for_test();
    crate::mesh::observations::reset_for_test();
    reset_for_test();
    addressing::set_device_address(DEVICE);
    PRODUCT_CALLS.store(0, Ordering::Relaxed);
    PRODUCT_REPLY.store(false, Ordering::Relaxed);
    PRODUCT_OP.store(0, Ordering::Relaxed);
    PRODUCT_PARAMS.lock().fill(0);
    *PRODUCT_RESPONSE.lock() = MeshResponse::new();
}

fn context(connected: bool) -> RouteContext {
    RouteContext {
        connected,
        allow_aux_rx: true,
        link_interval_ms: 7,
    }
}

fn aux_frame(packet: Packet) -> RadioFrame {
    RadioFrame {
        tag: FrameIngressTag::RfValidatedAux,
        rf_validated: true,
        packet,
    }
}

fn bridge_frame(packet: Packet) -> RadioFrame {
    RadioFrame {
        tag: FrameIngressTag::GattBridge,
        rf_validated: true,
        packet,
    }
}

/// One auxiliary RF command frame: 3-byte opcode, configured vendor id and
/// up to ten parameters.
fn aux_packet(
    op: u8,
    params: &[u8],
    sno: [u8; 3],
    src: u16,
    dst: u16,
    send_ack: bool,
    retransmit: u8,
) -> Packet {
    let mut packet = Packet {
        mesh: MeshPkt {
            head: PacketL2capHead {
                dma_len: MESH_COMMAND_DMA_LEN,
                _type: 2,
                rf_len: MESH_COMMAND_RF_LEN,
                l2cap_len: MESH_COMMAND_L2CAP_LEN,
                chan_id: MESH_VENDOR_CHANNEL,
            },
            src_tx: src,
            sno,
            src_adr: src,
            dst_adr: dst,
            ..Default::default()
        },
    };
    let vendor = radio_config().vendor_id.to_le_bytes();
    {
        let value = &mut packet.att_cmd_mut().value;
        value.val[0] = op | RESPONSE_MARKER;
        value.val[1] = vendor[0];
        value.val[2] = vendor[1];
        value.val[3..3 + params.len()].copy_from_slice(params);
    }
    packet.mesh_mut().internal_par1[INTERNAL_PAR_SEND_ACK] = u8::from(send_ack);
    packet.mesh_mut().internal_par1[INTERNAL_PAR_RETRANSMIT_COUNT] = retransmit;
    packet
}

/// One auxiliary RF frame carrying the 1-byte command form.
///
/// No `0xc0` marker, so everything after the operation byte is a parameter
/// and the frame carries no vendor id at all.
fn aux_short_packet(
    op: u8,
    params: &[u8],
    sno: [u8; 3],
    src: u16,
    dst: u16,
    send_ack: bool,
    retransmit: u8,
) -> Packet {
    let mut packet = Packet {
        mesh: MeshPkt {
            head: PacketL2capHead {
                dma_len: MESH_COMMAND_DMA_LEN,
                _type: 2,
                rf_len: MESH_COMMAND_RF_LEN,
                l2cap_len: (20 + 1 + params.len()) as u16,
                chan_id: MESH_VENDOR_CHANNEL,
            },
            src_tx: src,
            sno,
            src_adr: src,
            dst_adr: dst,
            ..Default::default()
        },
    };
    {
        let value = &mut packet.att_cmd_mut().value;
        value.val[0] = op;
        value.val[1..1 + params.len()].copy_from_slice(params);
    }
    packet.mesh_mut().internal_par1[INTERNAL_PAR_SEND_ACK] = u8::from(send_ack);
    packet.mesh_mut().internal_par1[INTERNAL_PAR_RETRANSMIT_COUNT] = retransmit;
    packet
}

/// One GATT SPP bridge write: the bridge length layout is
/// `10 + opcode + parameters`.
fn bridge_packet(op: u8, params: &[u8], sno: [u8; 3], src: u16, dst: u16) -> Packet {
    let mut packet = Packet {
        att_write: PacketAttWrite {
            head: PacketL2capHead {
                rf_len: BRIDGE_MIN_RF_LEN,
                l2cap_len: (10 + 3 + params.len()) as u16,
                chan_id: 4,
                ..Default::default()
            },
            opcode: 0x12,
            handle: 21,
            ..Default::default()
        },
    };
    let vendor = radio_config().vendor_id.to_le_bytes();
    let value = &mut packet.att_write_mut().value;
    value.val[0] = op | RESPONSE_MARKER;
    value.val[1] = vendor[0];
    value.val[2] = vendor[1];
    value.val[3..3 + params.len()].copy_from_slice(params);
    value.sno = sno;
    value.src = src.to_le_bytes();
    value.dst = dst.to_le_bytes();
    packet
}

/// A node-status advertisement with two remote records and the a5 signature.
fn status_advertisement() -> Packet {
    let mut packet = Packet {
        att_write: PacketAttWrite {
            head: PacketL2capHead {
                dma_len: MESH_COMMAND_DMA_LEN,
                _type: 2,
                rf_len: MESH_COMMAND_RF_LEN,
                l2cap_len: MESH_COMMAND_L2CAP_LEN,
                chan_id: STATUS_ADV_CHANNEL,
            },
            opcode: 0x12,
            ..Default::default()
        },
    };
    let value = &mut packet.att_write_mut().value;
    // Record 0: [0x0a, 1, 0x80, 0x00]
    // Record 1: [0x14, 5, 0xff, 0x01]
    value.sno = [0x0a, 0x01, 0x80];
    value.src = [0x00, 0x14];
    value.dst = [0x05, 0xff];
    value.val[0] = 0x01;
    value.val[17..21].copy_from_slice(&STATUS_SIGNATURE);
    packet
}

fn queued(index: usize) -> crate::mesh::queues::SendPkt {
    *MESH_TX_QUEUE.lock().get(index).expect("queued mesh packet")
}

/// Drain the BLE status window into `(source, first 20 data bytes)` pairs.
///
/// Reading the window is the only observable the bridge path has: the window
/// owns source de-duplication, so a duplicate reply is a source that is not
/// added again. Entries come back oldest first and the window is left empty.
fn drain_status_window() -> std::vec::Vec<(u8, [u8; 20])> {
    let mut entries = std::vec::Vec::new();
    while let Some(packet) = crate::window::peek_status_response() {
        let mut dat = [0u8; 20];
        dat.copy_from_slice(&packet.att_data().dat[..20]);
        // `add_status` overwrites `dat[3..5]` with the source address.
        entries.push((dat[3], dat));
        crate::window::advance_status_response();
    }
    entries
}

// --- numeric constants -------------------------------------------------

#[test]
fn numeric_legacy_constants_match_the_wire_protocol() {
    assert_eq!(CMD_CONFIG_GROUP, wire::LGT_CMD_LIGHT_CONFIG_GRP);
    assert_eq!(CMD_CONFIG_DEV_ADDR, wire::LGT_CMD_CONFIG_DEV_ADDR);
    assert_eq!(CMD_READ_STATUS, wire_light::LGT_CMD_LIGHT_READ_STATUS);
    assert_eq!(CMD_GROUP_REQ, wire_light::LGT_CMD_LIGHT_GRP_REQ);
    assert_eq!(CMD_USER_NOTIFY_REQ, wire::LGT_CMD_USER_NOTIFY_REQ);
    assert_eq!(CMD_ACK, wire_light::LGT_CMD_LIGHT_ACK);

    assert_eq!(IND_STATUS, wire::GET_STATUS);
    assert_eq!(IND_GROUP1, wire::GET_GROUP1);
    assert_eq!(IND_DEV_ADDR, wire::GET_DEV_ADDR);
    assert_eq!(IND_USER_NOTIFY, wire::GET_USER_NOTIFY);
}

// --- auxiliary RF path -------------------------------------------------

#[test]
fn status_advertisement_updates_the_node_table_and_routes_nowhere() {
    reset();
    node::init_table();

    route::<RecordingProduct>(aux_frame(status_advertisement()), context(false));

    assert_eq!(MESH_NODE_MAX.load(Ordering::Relaxed), 3);
    {
        let table = MESH_NODE_ST.lock();
        assert_eq!(table[1].val.dev_adr, 0x0a);
        assert_eq!(table[1].val.sn, 1);
        assert_eq!(table[1].val.par, [0x80, 0x00]);
        assert_eq!(table[2].val.dev_adr, 0x14);
        assert_eq!(table[2].val.sn, 5);
        assert_eq!(table[2].val.par, [0xff, 0x01]);
    }
    assert_eq!(PRODUCT_CALLS.load(Ordering::Relaxed), 0);
    assert_eq!(tx_len_for_test(), 0);
    assert_eq!(RC_PKT_BUF.lock().len(), 0);
}

#[test]
fn foreign_vendor_and_malformed_frames_are_dropped() {
    reset();

    let mut foreign = aux_packet(0x30, &[1, 2], [1, 2, 3], 0x20, DEVICE, false, 0);
    foreign.att_write_mut().value.val[1] ^= 0xff;
    route::<RecordingProduct>(aux_frame(foreign), context(false));

    let mut malformed = aux_packet(0x30, &[1, 2], [4, 5, 6], 0x20, DEVICE, false, 0);
    malformed.head_mut().l2cap_len = 4;
    route::<RecordingProduct>(aux_frame(malformed), context(false));

    assert_eq!(PRODUCT_CALLS.load(Ordering::Relaxed), 0);
    assert_eq!(tx_len_for_test(), 0);
    assert_eq!(
        RC_PKT_BUF.lock().len(),
        0,
        "no side effect before validation"
    );
}

/// A 1-byte command carries no vendor id. It must still be acknowledged
/// when addressed to us and relayed when it is not, but it must never reach
/// the product decoder.
#[test]
fn one_byte_opcode_frames_are_acked_and_relayed_but_never_dispatched() {
    reset();

    // Addressed to this device and asking for an acknowledgement.
    route::<RecordingProduct>(
        aux_frame(aux_short_packet(
            0x07,
            &[],
            [1, 2, 3],
            0x44,
            DEVICE,
            true,
            2,
        )),
        context(false),
    );

    assert_eq!(PRODUCT_CALLS.load(Ordering::Relaxed), 0);
    assert_eq!(tx_len_for_test(), 1);
    let ack = queued(0);
    assert_eq!(ack.send_count, 2, "the ACK inherits the retry budget");
    let value = ack.pkt.att_cmd().value;
    assert_eq!(value.val[0], CMD_ACK | RESPONSE_MARKER);
    assert_eq!(value.val[3], 0x07, "the acknowledged opcode");
    assert_eq!(&value.val[4..7], &[1, 2, 3]);

    // Addressed elsewhere: relayed on without a product call.
    crate::mesh::queues::reset_for_test();
    reset_for_test();
    route::<RecordingProduct>(
        aux_frame(aux_short_packet(
            0x07,
            &[],
            [4, 5, 6],
            0x22,
            0x4321,
            false,
            0,
        )),
        context(false),
    );

    assert_eq!(PRODUCT_CALLS.load(Ordering::Relaxed), 0);
    assert_eq!(tx_len_for_test(), 1, "a 1-byte frame is still relayed");
    let relay = queued(0);
    assert_eq!(relay.pkt.mesh().dst_adr, 0x4321);
    assert_ne!(relay.pkt.head()._type & MESH_TX_FLAG, 0);
}

/// The reserved namespace never reaches the product, on either ingress path.
///
/// `0x17` with an unknown group sub-parameter is the interesting case: the
/// administration decoder refuses it, so without the platform gate it would
/// fall through to `P::on_mesh` as if it were a product opcode. `0x1a` (the
/// status read) is a product opcode and must still arrive.
#[test]
fn reserved_op_never_reaches_product() {
    for op in wire::RESERVED_MESH_OPS {
        let params = [0x05, 0x00];

        reset();
        route::<RecordingProduct>(
            aux_frame(aux_packet(op, &params, [1, 2, 3], 0x20, DEVICE, false, 0)),
            context(false),
        );
        assert_eq!(
            PRODUCT_CALLS.load(Ordering::Relaxed),
            0,
            "op {op:#04x} must not reach the product on the auxiliary path"
        );

        reset();
        route::<RecordingProduct>(
            bridge_frame(bridge_packet(op, &params, [1, 2, 3], 0x55, DEVICE)),
            context(false),
        );
        assert_eq!(
            PRODUCT_CALLS.load(Ordering::Relaxed),
            0,
            "op {op:#04x} must not reach the product on the bridge path"
        );
    }

    // An unknown group sub-parameter is refused by the administration decoder.
    reset();
    route::<RecordingProduct>(
        aux_frame(aux_packet(
            CMD_CONFIG_GROUP,
            &[0x05],
            [1, 2, 3],
            0x20,
            DEVICE,
            false,
            0,
        )),
        context(false),
    );
    assert_eq!(
        PRODUCT_CALLS.load(Ordering::Relaxed),
        0,
        "an unknown group sub-parameter is not a product request"
    );

    reset();
    route::<RecordingProduct>(
        bridge_frame(bridge_packet(
            CMD_CONFIG_GROUP,
            &[0x05],
            [1, 2, 3],
            0x55,
            DEVICE,
        )),
        context(false),
    );
    assert_eq!(
        PRODUCT_CALLS.load(Ordering::Relaxed),
        0,
        "an unknown group sub-parameter is not a product request (bridge)"
    );

    // A free opcode still reaches the product.
    reset();
    route::<RecordingProduct>(
        aux_frame(aux_packet(
            CMD_READ_STATUS,
            &[0x08],
            [1, 2, 3],
            0x20,
            DEVICE,
            false,
            0,
        )),
        context(false),
    );
    assert_eq!(
        PRODUCT_CALLS.load(Ordering::Relaxed),
        1,
        "0x1a stays a product opcode"
    );
}

#[test]
fn duplicate_frame_is_delivered_once() {
    reset();

    let packet = aux_packet(0x30, &[1, 2], [9, 8, 7], 0x20, DEVICE, false, 0);
    route::<RecordingProduct>(aux_frame(packet), context(false));
    route::<RecordingProduct>(aux_frame(packet), context(false));

    assert_eq!(PRODUCT_CALLS.load(Ordering::Relaxed), 1);
    assert_eq!(RC_PKT_BUF.lock().len(), 1);
}

#[test]
fn local_product_request_is_called_once_and_admin_never_reaches_it() {
    reset();

    let params = [1, 2, 3, 4, 5, 6, 7, 8, 9, 10];
    route::<RecordingProduct>(
        aux_frame(aux_packet(0x30, &params, [1, 2, 3], 0x20, DEVICE, false, 0)),
        context(false),
    );

    assert_eq!(PRODUCT_CALLS.load(Ordering::Relaxed), 1);
    assert_eq!(PRODUCT_OP.load(Ordering::Relaxed), 0x30);
    let request_params = *PRODUCT_PARAMS.lock();
    assert_eq!(&request_params[..10], &params);
    assert_eq!(&request_params[10..], &[0; 6]);

    // A legacy group add is executed by the platform and never reaches the
    // product.
    route::<RecordingProduct>(
        aux_frame(aux_packet(
            CMD_CONFIG_GROUP,
            &[0x01, 0x01, 0x80],
            [4, 5, 6],
            0x20,
            DEVICE,
            false,
            0,
        )),
        context(false),
    );

    assert_eq!(PRODUCT_CALLS.load(Ordering::Relaxed), 1);
    assert_eq!(addressing::group_addresses()[0], 0x8001);
}

#[test]
fn product_reply_is_enveloped_and_enqueued() {
    reset();

    let mut response = MeshResponse::new();
    response.op = 0x1b;
    response.payload[..3].copy_from_slice(&[1, 2, 3]);
    response.len = 3;
    *PRODUCT_RESPONSE.lock() = response;
    PRODUCT_REPLY.store(true, Ordering::Relaxed);

    route::<RecordingProduct>(
        aux_frame(aux_packet(
            0x30,
            &[4, 5],
            [0xaa, 0xbb, 0xcc],
            0x33,
            DEVICE,
            false,
            2,
        )),
        context(false),
    );

    assert_eq!(PRODUCT_CALLS.load(Ordering::Relaxed), 1);
    assert_eq!(tx_len_for_test(), 1);
    let sent = queued(0);
    assert_eq!(
        sent.send_count, 2,
        "the reply inherits the request's retry budget"
    );
    let value = sent.pkt.att_cmd().value;
    assert_eq!(value.sno, [0xaa, 0xbb, 0xcc]);
    assert_eq!(value.dst, 0x33u16.to_le_bytes());
    assert_eq!(value.src, DEVICE.to_le_bytes());
    assert_eq!(value.val[0], 0x1b | RESPONSE_MARKER);
    assert_eq!(&value.val[3..6], &[1, 2, 3]);
    assert_ne!(sent.pkt.head()._type & MESH_TX_FLAG, 0);
}

#[test]
fn ack_is_built_for_send_ack_requests_but_not_for_notify_requests() {
    reset();
    fake_clock::set_ticks(0x1000);

    let request_sno = [0x11, 0x22, 0x33];
    route::<RecordingProduct>(
        aux_frame(aux_packet(
            0x30,
            &[1, 2],
            request_sno,
            0x44,
            DEVICE,
            true,
            3,
        )),
        context(false),
    );

    assert_eq!(tx_len_for_test(), 1);
    let ack = queued(0);
    assert_eq!(ack.send_count, 3, "the ACK inherits the retry budget");
    let value = ack.pkt.att_cmd().value;
    let expected_sno = (0x1000u32 + u32::from(DEVICE)).to_le_bytes();
    assert_eq!(
        value.sno,
        [expected_sno[0], expected_sno[1], expected_sno[2]]
    );
    assert_eq!(value.dst, 0x44u16.to_le_bytes());
    assert_eq!(value.src, DEVICE.to_le_bytes());
    assert_eq!(value.val[0], CMD_ACK | RESPONSE_MARKER);
    assert_eq!(value.val[3], 0x30);
    assert_eq!(&value.val[4..7], &request_sno);
    assert_ne!(ack.pkt.head()._type & MESH_TX_FLAG, 0);

    // A notification request that asks for an ACK is answered through the
    // notification path, never with an acknowledgement.
    reset();
    route::<RecordingProduct>(
        aux_frame(aux_packet(
            CMD_READ_STATUS,
            &[0x08],
            [4, 5, 6],
            0x44,
            DEVICE,
            true,
            0,
        )),
        context(false),
    );

    assert_eq!(PRODUCT_CALLS.load(Ordering::Relaxed), 1);
    assert_eq!(tx_len_for_test(), 0, "no ACK and no product reply");
}

#[test]
fn relay_only_packet_uses_the_connected_delay() {
    reset();
    fake_clock::set_ticks(1000);

    route::<RecordingProduct>(
        aux_frame(aux_packet(0x30, &[1], [1, 2, 3], 0x22, 0x4321, false, 5)),
        context(true),
    );

    assert_eq!(PRODUCT_CALLS.load(Ordering::Relaxed), 0);
    assert_eq!(tx_len_for_test(), 1);
    let relay = queued(0);
    assert_eq!(relay.send_count, 5);
    assert_eq!(
        relay.delay,
        1000 + u64::from(RELAY_DELAY_CONNECTED_US) * u64::from(CLOCK_SYS_CLOCK_1US)
    );
    let dst = relay.pkt.mesh().dst_adr;
    assert_eq!(dst, 0x4321);
    assert_ne!(relay.pkt.head()._type & MESH_TX_FLAG, 0);
}

#[test]
fn mesh_only_relay_uses_the_sixteen_slot_jitter() {
    reset();
    fake_clock::set_ticks(1000);

    let slot = u32::from(rand() % RELAY_JITTER_SLOTS);
    route::<RecordingProduct>(
        aux_frame(aux_packet(0x30, &[1], [7, 7, 7], 0x22, 0x4321, false, 0)),
        context(false),
    );

    let relay = queued(0);
    let expected_us = RELAY_JITTER_MAX_US - slot * RELAY_JITTER_STEP_US;
    assert_eq!(
        relay.delay,
        1000 + u64::from(expected_us) * u64::from(CLOCK_SYS_CLOCK_1US)
    );
}

#[test]
fn group_and_global_broadcast_deliver_locally_and_relay() {
    reset();
    addressing::set_group_addresses([0x8001, 0, 0, 0, 0, 0, 0, 0]);

    for dst in [0x8001u16, 0xffff] {
        crate::mesh::queues::reset_for_test();
        reset_for_test();
        PRODUCT_CALLS.store(0, Ordering::Relaxed);
        route::<RecordingProduct>(
            aux_frame(aux_packet(
                0x30,
                &[1],
                [dst as u8, 0, 0],
                0x22,
                dst,
                false,
                0,
            )),
            context(true),
        );
        assert_eq!(PRODUCT_CALLS.load(Ordering::Relaxed), 1, "dst {dst:#06x}");
        assert_eq!(tx_len_for_test(), 1, "dst {dst:#06x} is relayed on");
    }

    // A device-space broadcast (`0`) is local and is not relayed.
    crate::mesh::queues::reset_for_test();
    reset_for_test();
    PRODUCT_CALLS.store(0, Ordering::Relaxed);
    route::<RecordingProduct>(
        aux_frame(aux_packet(
            0x30,
            &[1],
            [0x55, 0x66, 0x77],
            0x22,
            0,
            false,
            0,
        )),
        context(true),
    );
    assert_eq!(PRODUCT_CALLS.load(Ordering::Relaxed), 1);
    assert_eq!(tx_len_for_test(), 0);
}

#[test]
fn a_full_transmit_queue_drops_the_relay_without_panicking() {
    reset();

    let filler = aux_packet(0x30, &[], [0, 0, 0], 1, 2, false, 0);
    for _ in 0..MESH_TX_QUEUE_CAPACITY {
        assert!(queues::enqueue_mesh_tx(&filler, 0, 0));
    }
    let before = dropped_mesh_tx();

    route::<RecordingProduct>(
        aux_frame(aux_packet(0x30, &[1], [7, 7, 7], 0x22, 0x4321, false, 0)),
        context(true),
    );

    assert_eq!(dropped_mesh_tx(), before + 1);
    assert_eq!(tx_len_for_test(), MESH_TX_QUEUE_CAPACITY);
}

// --- GATT SPP bridge path ----------------------------------------------

#[test]
fn bridge_non_notify_updates_the_maximum_bridge_countdown() {
    reset();

    route::<RecordingProduct>(
        bridge_frame(bridge_packet(0x30, &[0x10], [1, 2, 3], 0x55, 0x4321)),
        context(false),
    );

    assert_eq!(PRODUCT_CALLS.load(Ordering::Relaxed), 0);
    assert_eq!(
        response::BRIDGE_DATA_VALID.load(Ordering::Relaxed),
        BRIDGE_MAX_CNT + 1,
        "a foreign non-zero destination waits the maximum bridge delay"
    );

    let command = *PKT_COMMAND.lock();
    let value = command.att_cmd().value;
    assert_eq!(value.src, DEVICE.to_le_bytes());
    assert_eq!(value.dst, 0x4321u16.to_le_bytes());
    assert_eq!(command.att_cmd().opcode, DEVICE as u8);
    let chan_id = command.head().chan_id;
    assert_eq!(chan_id, MESH_VENDOR_CHANNEL);
}

#[test]
fn bridge_admin_is_executed_and_answered_without_the_product() {
    reset();

    let params = [0x22, 0x22, 0x00, 0, 0, 0, 0, 0, 0, 0];
    route::<RecordingProduct>(
        bridge_frame(bridge_packet(
            CMD_CONFIG_DEV_ADDR,
            &params,
            [1, 2, 3],
            0x55,
            DEVICE,
        )),
        context(false),
    );

    assert_eq!(PRODUCT_CALLS.load(Ordering::Relaxed), 0);
    assert_eq!(addressing::device_address(), 0x2222);
    assert_eq!(
        response::BRIDGE_DATA_VALID.load(Ordering::Relaxed),
        0,
        "a direct device match answers immediately"
    );
    assert_eq!(
        response::SLAVE_READ_STATUS_BUSY.load(Ordering::Relaxed),
        wire::LGT_CMD_DEV_ADDR_RSP
    );

    let status = crate::window::peek_status_response().expect("bridged admin answer");
    assert_eq!(
        status.att_data().dat[7],
        wire::LGT_CMD_DEV_ADDR_RSP | RESPONSE_MARKER
    );
}

#[test]
fn bridge_group_request_uses_the_parameterised_slot() {
    reset();

    route::<RecordingProduct>(
        bridge_frame(bridge_packet(
            CMD_GROUP_REQ,
            &[0x05, wire::GET_GROUP2],
            [4, 5, 6],
            0x55,
            0xffff,
        )),
        context(false),
    );

    assert_eq!(
        response::BRIDGE_DATA_VALID.load(Ordering::Relaxed),
        11,
        "params[0] * 2 + 1"
    );
    assert_eq!(
        response::SLAVE_READ_STATUS_BUSY.load(Ordering::Relaxed),
        wire_light::LGT_CMD_LIGHT_GRP_RSP2
    );
}

#[test]
fn bridge_device_space_zero_behaves_like_the_own_address() {
    for dst in [0u16, DEVICE] {
        reset();
        addressing::set_device_address(DEVICE);

        route::<RecordingProduct>(
            bridge_frame(bridge_packet(0x30, &[1, 2], [1, 2, 3], 0x55, dst)),
            context(false),
        );

        assert_eq!(
            PRODUCT_CALLS.load(Ordering::Relaxed),
            1,
            "dst {dst:#06x} is local"
        );
        assert_eq!(
            response::BRIDGE_DATA_VALID.load(Ordering::Relaxed),
            0,
            "dst {dst:#06x} needs no bridge forwarding"
        );
    }

    // The removed product-specific rewrite of `dst == 0` to this node's
    // address could not change the forwarding rule: the packet is already a
    // device match.
    assert_eq!(
        bridge_needs_forwarding(true, 0),
        bridge_needs_forwarding(true, DEVICE)
    );
    assert!(!bridge_needs_forwarding(true, 0));
    assert!(bridge_needs_forwarding(false, 0xffff));
}

#[test]
fn bridge_product_reply_goes_to_the_ble_status_window() {
    reset();

    let mut response = MeshResponse::new();
    response.op = wire_light::LGT_CMD_LIGHT_STATUS;
    response.payload[..2].copy_from_slice(&[0xab, 0xcd]);
    response.len = 2;
    *PRODUCT_RESPONSE.lock() = response;
    PRODUCT_REPLY.store(true, Ordering::Relaxed);

    route::<RecordingProduct>(
        bridge_frame(bridge_packet(
            CMD_READ_STATUS,
            &[0x08, 0, 0, 0],
            [0xaa, 0xbb, 0xcc],
            0x55,
            DEVICE,
        )),
        context(false),
    );

    assert_eq!(PRODUCT_CALLS.load(Ordering::Relaxed), 1);
    assert_eq!(
        tx_len_for_test(),
        0,
        "a bridged product reply must not be queued on the RF mesh"
    );

    let status = crate::window::peek_status_response().expect("bridged product reply");
    assert_eq!(
        status.att_data().dat[7],
        wire_light::LGT_CMD_LIGHT_STATUS | RESPONSE_MARKER
    );
    assert_eq!(&status.att_data().dat[10..12], &[0xab, 0xcd]);

    crate::window::advance_status_response();
    assert!(
        crate::window::peek_status_response().is_none(),
        "exactly one window entry"
    );
}

#[test]
fn aux_product_reply_still_goes_to_the_rf_queue() {
    reset();

    let mut response = MeshResponse::new();
    response.op = wire_light::LGT_CMD_LIGHT_STATUS;
    response.payload[..2].copy_from_slice(&[0xab, 0xcd]);
    response.len = 2;
    *PRODUCT_RESPONSE.lock() = response;
    PRODUCT_REPLY.store(true, Ordering::Relaxed);

    route::<RecordingProduct>(
        aux_frame(aux_packet(
            CMD_READ_STATUS,
            &[0x08],
            [0xaa, 0xbb, 0xcc],
            0x55,
            DEVICE,
            false,
            0,
        )),
        context(false),
    );

    assert_eq!(PRODUCT_CALLS.load(Ordering::Relaxed), 1);
    assert_eq!(tx_len_for_test(), 1, "the aux reply is transmitted on RF");
    assert!(
        crate::window::peek_status_response().is_none(),
        "the aux path must not touch the BLE status window"
    );
}

#[test]
fn bridge_duplicate_sequence_is_ignored() {
    reset();

    let packet = bridge_packet(0x30, &[1], [0xaa, 0xbb, 0xcc], 0x55, DEVICE);
    route::<RecordingProduct>(bridge_frame(packet), context(false));
    route::<RecordingProduct>(bridge_frame(packet), context(false));

    assert_eq!(PRODUCT_CALLS.load(Ordering::Relaxed), 1);
}

// --- bridged product replies (issue #146) ------------------------------

/// The product opcode of the bridged request in these tests (a lamp command the
/// platform does not own) and its reply opcode.
const CMD_BRIDGED_PRODUCT: u8 = 0x3c;
const RSP_BRIDGED_PRODUCT: u8 = 0x3e;

/// A bridged product request answered by this node becomes the `0x1d`/`0x12`
/// notification the central drains: one packet, the product payload, and the
/// template's framing bytes after it.
#[test]
fn bridged_product_reply_reaches_central() {
    reset();
    fake_clock::set_ticks(1000);

    let payload = [1, 2, 3, 4, 5, 6, 7, 8];
    let mut response = MeshResponse::new();
    response.op = RSP_BRIDGED_PRODUCT;
    response.payload[..payload.len()].copy_from_slice(&payload);
    response.len = payload.len() as u8;
    *PRODUCT_RESPONSE.lock() = response;
    PRODUCT_REPLY.store(true, Ordering::Relaxed);

    let sno = [0xaa, 0xbb, 0xcc];
    // Seed the reply template's status slot and its `val[13..15]` alias with the
    // same distinct non-zero pair, so the "carries the template's TTC/hop"
    // assertion below cannot pass on a zeroed template.
    {
        let mut template = PKT_RESPONSE.lock();
        template.mesh_mut().internal_par1[INTERNAL_PAR_PACKET_FORMAT_MODE] =
            PACKET_FORMAT_STANDARD_PARAMS;
        template.mesh_mut().par[MESH_PAR_STATUS_TICK] = 0x5a;
        template.mesh_mut().internal_par1[INTERNAL_PAR_STATUS_DATA] = 0xa5;
        template.att_cmd_mut().value.val[PKT_VAL_MAC_APP_TTC] = 0x5a;
        template.att_cmd_mut().value.val[PKT_VAL_MAC_APP_HOP_COUNT] = 0xa5;
    }
    route::<RecordingProduct>(
        bridge_frame(bridge_packet(
            CMD_BRIDGED_PRODUCT,
            &[0x01, 0x02],
            sno,
            0x55,
            DEVICE,
        )),
        context(true),
    );

    assert_eq!(PRODUCT_CALLS.load(Ordering::Relaxed), 1);
    assert_eq!(
        tx_len_for_test(),
        0,
        "a bridged product reply is never queued on the RF mesh"
    );

    let entries = drain_status_window();
    assert_eq!(entries.len(), 1, "exactly one status-window packet");
    let (source, dat) = entries[0];
    assert_eq!(source, (DEVICE & 0xff) as u8);
    assert_eq!(&dat[0..3], &sno, "the request sequence is echoed");
    assert_eq!(dat[7], RSP_BRIDGED_PRODUCT | RESPONSE_MARKER);
    assert_eq!(&dat[10..18], &payload, "the product payload");
    // `add_status` overwrites the two bytes after an 8-byte payload with its
    // status tick/data slot, read from the reply template's `par[9]` and
    // `internal_par1[0]`. The template's TTC/hop-count pair lands in the same
    // `val[13..15]` alias, which is why the two pairs agree in this fixture.
    let template = *PKT_RESPONSE.lock();
    assert_eq!(
        dat[18],
        template.mesh().par[MESH_PAR_STATUS_TICK],
        "the status tick comes from the template's par slot"
    );
    assert_eq!(
        dat[19],
        template.mesh().internal_par1[INTERNAL_PAR_STATUS_DATA],
        "the status data comes from the template's internal slot"
    );
    assert_eq!(
        &dat[18..20],
        &template.att_cmd().value.val[PKT_VAL_MAC_APP_TTC..=PKT_VAL_MAC_APP_HOP_COUNT],
        "the reply carries the template's TTC/hop pair"
    );
    assert!(
        crate::window::peek_status_response().is_none(),
        "advancing drained the only entry"
    );
}

/// A peer's answer to a bridged product request belongs to the phone: it is
/// delivered to the status window and never dispatched to `on_mesh`, relayed or
/// acknowledged.
#[test]
fn peer_reply_to_bridged_request_is_forwarded_not_dispatched() {
    reset();
    fake_clock::set_ticks(1000);

    let sno = [0x11, 0x22, 0x33];
    route::<RecordingProduct>(
        bridge_frame(bridge_packet(CMD_BRIDGED_PRODUCT, &[0x42], sno, 0x55, 0x05)),
        context(true),
    );
    assert_eq!(
        PRODUCT_CALLS.load(Ordering::Relaxed),
        0,
        "a bridged request for a peer is not dispatched here"
    );
    assert!(
        crate::window::peek_status_response().is_none(),
        "the request itself is not a reply"
    );

    fake_clock::set_ticks(2000);
    route::<RecordingProduct>(
        aux_frame(aux_packet(
            RSP_BRIDGED_PRODUCT,
            &[0x01, 0x02],
            sno,
            0x05,
            DEVICE,
            false,
            0,
        )),
        context(true),
    );

    assert_eq!(
        PRODUCT_CALLS.load(Ordering::Relaxed),
        0,
        "the peer reply never reaches on_mesh"
    );
    assert_eq!(
        tx_len_for_test(),
        0,
        "the peer reply is neither relayed nor answered"
    );

    let entries = drain_status_window();
    assert_eq!(entries.len(), 1);
    assert_eq!(entries[0].0, 0x05, "the peer is the notification source");
    assert_eq!(&entries[0].1[0..3], &sno);
    assert_eq!(entries[0].1[7], RSP_BRIDGED_PRODUCT | RESPONSE_MARKER);
}

/// Two consecutive bridged requests in one connection each produce exactly one
/// notification. The second request re-arms the window, so its reply is not
/// de-duplicated against the first (the same node is the source both times).
#[test]
fn consecutive_bridged_replies_from_one_node() {
    // This node answers both requests.
    reset();
    fake_clock::set_ticks(1000);

    let mut response = MeshResponse::new();
    response.op = RSP_BRIDGED_PRODUCT;
    response.payload[..2].copy_from_slice(&[0xa1, 0xb2]);
    response.len = 2;
    *PRODUCT_RESPONSE.lock() = response;
    PRODUCT_REPLY.store(true, Ordering::Relaxed);

    for sno in [[0x01, 0x01, 0x01], [0x02, 0x02, 0x02]] {
        route::<RecordingProduct>(
            bridge_frame(bridge_packet(
                CMD_BRIDGED_PRODUCT,
                &[0x01],
                sno,
                0x55,
                DEVICE,
            )),
            context(true),
        );

        let entries = drain_status_window();
        assert_eq!(
            entries.len(),
            1,
            "request {sno:?} produced one notification"
        );
        assert_eq!(&entries[0].1[0..3], &sno);
    }
    assert_eq!(PRODUCT_CALLS.load(Ordering::Relaxed), 2);

    // A peer answers both requests.
    reset();
    fake_clock::set_ticks(1000);

    for sno in [[0x03, 0x03, 0x03], [0x04, 0x04, 0x04]] {
        route::<RecordingProduct>(
            bridge_frame(bridge_packet(CMD_BRIDGED_PRODUCT, &[0x01], sno, 0x55, 0x05)),
            context(true),
        );
        route::<RecordingProduct>(
            aux_frame(aux_packet(
                RSP_BRIDGED_PRODUCT,
                &[0xa1, 0xb2],
                sno,
                0x05,
                DEVICE,
                false,
                0,
            )),
            context(true),
        );

        let entries = drain_status_window();
        assert_eq!(
            entries.len(),
            1,
            "request {sno:?} produced one notification"
        );
        assert_eq!(entries[0].0, 0x05);
    }
}

/// A peer reply that lands while a status read is running shares that read's
/// window; the running read is never restarted, so the answer node `0x06`
/// already queued survives next to the peer's reply.
#[test]
fn running_status_read_is_not_restarted() {
    reset();
    fake_clock::set_ticks(1000);

    let awaited = [0x0a, 0x0b, 0x0c];
    route::<RecordingProduct>(
        bridge_frame(bridge_packet(
            CMD_BRIDGED_PRODUCT,
            &[0x01],
            awaited,
            0x55,
            0x05,
        )),
        context(true),
    );

    // The phone now reads status; node 0x06 answers it.
    let read_sno = [0x0d, 0x0e, 0x0f];
    route::<RecordingProduct>(
        bridge_frame(bridge_packet(
            CMD_READ_STATUS,
            &[0x08, 0, 0, 0],
            read_sno,
            0x55,
            DEVICE,
        )),
        context(true),
    );
    assert_ne!(
        response::SLAVE_READ_STATUS_BUSY.get(),
        0,
        "the status read is running"
    );
    route::<RecordingProduct>(
        aux_frame(aux_packet(
            0x1b,
            &[0x01, 0x02],
            read_sno,
            0x06,
            DEVICE,
            false,
            0,
        )),
        context(true),
    );

    // The awaited peer reply arrives while the read is still busy.
    fake_clock::set_ticks(2000);
    route::<RecordingProduct>(
        aux_frame(aux_packet(
            RSP_BRIDGED_PRODUCT,
            &[0x03, 0x04],
            awaited,
            0x05,
            DEVICE,
            false,
            0,
        )),
        context(true),
    );

    let entries = drain_status_window();
    assert_eq!(entries.len(), 2, "the read's answer and the peer reply");
    assert_eq!(entries[0].0, 0x06, "0x06's queued read answer survives");
    assert_eq!(entries[0].1[7], 0x1b | RESPONSE_MARKER);
    assert_eq!(entries[1].0, 0x05);
    assert_eq!(entries[1].1[7], RSP_BRIDGED_PRODUCT | RESPONSE_MARKER);
}

/// A group request is answered by several nodes with the same sequence number;
/// each responder becomes one notification, and a relayed copy of an answer
/// already in the window is a duplicate source, not a second entry and not a
/// drop.
#[test]
fn group_bridged_request_delivers_every_responder() {
    reset();
    fake_clock::set_ticks(1000);
    addressing::set_group_addresses([0x8010, 0, 0, 0, 0, 0, 0, 0]);

    let sno = [0x21, 0x22, 0x23];
    route::<RecordingProduct>(
        bridge_frame(bridge_packet(
            CMD_BRIDGED_PRODUCT,
            &[0x01],
            sno,
            0x55,
            0x8010,
        )),
        context(true),
    );
    assert_eq!(
        PRODUCT_CALLS.load(Ordering::Relaxed),
        1,
        "a group request to this node is dispatched locally too"
    );
    assert_eq!(
        response::BRIDGE_DATA_VALID.load(Ordering::Relaxed),
        BRIDGE_MAX_CNT + 1,
        "the group request is forwarded to the mesh"
    );

    for source in [0x05u16, 0x06] {
        route::<RecordingProduct>(
            aux_frame(aux_packet(
                RSP_BRIDGED_PRODUCT,
                &[0x31, 0x32],
                sno,
                source,
                DEVICE,
                false,
                0,
            )),
            context(true),
        );
    }

    let entries = drain_status_window();
    assert_eq!(entries.len(), 2, "one notification per responder");
    assert_eq!(entries[0].0, 0x05);
    assert_eq!(entries[1].0, 0x06);

    // A relayed copy of 0x05's reply repeats a source already in the window.
    let dropped = crate::window::status_dropped_count();
    let product_calls = PRODUCT_CALLS.load(Ordering::Relaxed);
    route::<RecordingProduct>(
        aux_frame(aux_packet(
            RSP_BRIDGED_PRODUCT,
            &[0x31, 0x32],
            sno,
            0x05,
            DEVICE,
            false,
            0,
        )),
        context(true),
    );
    assert_eq!(
        PRODUCT_CALLS.load(Ordering::Relaxed),
        product_calls,
        "the duplicate never falls through to `on_mesh`"
    );
    assert!(
        crate::window::peek_status_response().is_none(),
        "the repeat adds no third entry (`StatusEnqueueOutcome::Duplicate`)"
    );
    assert_eq!(
        crate::window::status_dropped_count(),
        dropped,
        "the repeat was a duplicate source, not a rejected slot"
    );
}

/// Stopping the read clears the armed flag, so the next reply re-opens the
/// window. Known limitation 3 is pinned here on purpose: after that re-arm a
/// relayed copy of an already-delivered reply is accepted a second time.
#[test]
fn stopped_read_rearms_bridged_window() {
    reset();
    fake_clock::set_ticks(1000);

    let sno = [0x31, 0x32, 0x33];
    route::<RecordingProduct>(
        bridge_frame(bridge_packet(CMD_BRIDGED_PRODUCT, &[0x01], sno, 0x55, 0x05)),
        context(true),
    );
    fake_clock::set_ticks(2000);
    route::<RecordingProduct>(
        aux_frame(aux_packet(
            RSP_BRIDGED_PRODUCT,
            &[0x01],
            sno,
            0x05,
            DEVICE,
            false,
            0,
        )),
        context(true),
    );
    let entries = drain_status_window();
    assert_eq!(entries.len(), 1, "the first reply is delivered");

    response::read_status_stop();

    // A second reply for the same awaited sequence, from another node.
    fake_clock::set_ticks(3000);
    route::<RecordingProduct>(
        aux_frame(aux_packet(
            RSP_BRIDGED_PRODUCT,
            &[0x02],
            sno,
            0x06,
            DEVICE,
            false,
            0,
        )),
        context(true),
    );
    let entries = drain_status_window();
    assert_eq!(entries.len(), 1, "the stopped window re-armed");
    assert_eq!(entries[0].0, 0x06);

    // Known limitation 3: the re-armed window no longer remembers that 0x05
    // already answered, so a relayed copy is delivered again.
    route::<RecordingProduct>(
        aux_frame(aux_packet(
            RSP_BRIDGED_PRODUCT,
            &[0x01],
            sno,
            0x05,
            DEVICE,
            false,
            0,
        )),
        context(true),
    );
    let entries = drain_status_window();
    assert_eq!(
        entries.len(),
        1,
        "the relayed copy is delivered a second time"
    );
    assert_eq!(entries[0].0, 0x05);
}

/// A platform notify response (`0x1b`) is never mistaken for a peer reply, even
/// when its sequence number equals the awaited bridged one: it stays on the
/// existing status-read interception.
#[test]
fn remote_0x1b_with_bridged_sno_is_not_a_peer_reply() {
    // (a) No read is running: the frame is dropped.
    reset();
    fake_clock::set_ticks(1000);

    let awaited = [0x41, 0x42, 0x43];
    route::<RecordingProduct>(
        bridge_frame(bridge_packet(
            CMD_BRIDGED_PRODUCT,
            &[0x01],
            awaited,
            0x55,
            0x05,
        )),
        context(true),
    );
    assert_eq!(response::SLAVE_READ_STATUS_BUSY.get(), 0);

    let calls = PRODUCT_CALLS.load(Ordering::Relaxed);
    route::<RecordingProduct>(
        aux_frame(aux_packet(0x1b, &[0x01], awaited, 0x05, DEVICE, false, 0)),
        context(true),
    );
    assert_eq!(
        PRODUCT_CALLS.load(Ordering::Relaxed),
        calls,
        "on_mesh is not called"
    );
    assert!(
        crate::window::peek_status_response().is_none(),
        "no notification without a running read"
    );

    // (b) A read is running with its own sequence: the existing interception
    // answers it.
    let read_sno = [0x51, 0x52, 0x53];
    route::<RecordingProduct>(
        bridge_frame(bridge_packet(
            CMD_READ_STATUS,
            &[0x08, 0, 0, 0],
            read_sno,
            0x55,
            DEVICE,
        )),
        context(true),
    );
    let calls = PRODUCT_CALLS.load(Ordering::Relaxed);
    route::<RecordingProduct>(
        aux_frame(aux_packet(0x1b, &[0x01], read_sno, 0x05, DEVICE, false, 0)),
        context(true),
    );
    assert_eq!(
        PRODUCT_CALLS.load(Ordering::Relaxed),
        calls,
        "on_mesh is not called"
    );

    let entries = drain_status_window();
    assert_eq!(entries.len(), 1);
    assert_eq!(entries[0].0, 0x05);
    assert_eq!(entries[0].1[7], 0x1b | RESPONSE_MARKER);
}

/// A group echo of the bridged request is a request, not a reply: it is
/// dispatched as today and never forwarded into the status window.
#[test]
fn group_echo_is_not_a_peer_reply() {
    reset();
    fake_clock::set_ticks(1000);
    addressing::set_group_addresses([0x8010, 0, 0, 0, 0, 0, 0, 0]);

    let sno = [0x61, 0x62, 0x63];
    route::<RecordingProduct>(
        bridge_frame(bridge_packet(
            CMD_BRIDGED_PRODUCT,
            &[0x01],
            sno,
            0x55,
            0x8010,
        )),
        context(true),
    );
    assert_eq!(PRODUCT_CALLS.load(Ordering::Relaxed), 1);

    route::<RecordingProduct>(
        aux_frame(aux_packet(
            CMD_BRIDGED_PRODUCT,
            &[0x01],
            sno,
            0x05,
            0x8010,
            false,
            0,
        )),
        context(true),
    );

    assert_eq!(
        PRODUCT_CALLS.load(Ordering::Relaxed),
        2,
        "the echo is dispatched as a request"
    );
    assert!(
        crate::window::peek_status_response().is_none(),
        "the echo is not a bridged reply"
    );
}

/// Guard: a bridged command the platform does not answer still forwards with
/// the same bridge countdown and the same command bytes, and touches no window.
#[test]
fn bridged_lamp_command_forwards_unchanged_and_leaves_window_idle() {
    reset();
    fake_clock::set_ticks(1000);

    route::<RecordingProduct>(
        bridge_frame(bridge_packet(
            0x10,
            &[0x01, 0x02],
            [0x71, 0x72, 0x73],
            0x55,
            0x4321,
        )),
        context(false),
    );

    assert_eq!(PRODUCT_CALLS.load(Ordering::Relaxed), 0);
    assert_eq!(
        response::BRIDGE_DATA_VALID.load(Ordering::Relaxed),
        BRIDGE_MAX_CNT + 1,
        "a foreign non-zero destination keeps the maximum bridge delay"
    );
    assert!(
        crate::window::peek_status_response().is_none(),
        "the status window stays idle"
    );

    let command = *PKT_COMMAND.lock();
    let head = command.head();
    let chan_id = head.chan_id;
    let dma_len = head.dma_len;
    let rf_len = head.rf_len;
    let l2cap_len = head.l2cap_len;
    assert_eq!(chan_id, MESH_VENDOR_CHANNEL);
    assert_eq!(dma_len, MESH_COMMAND_DMA_LEN);
    assert_eq!(rf_len, MESH_COMMAND_RF_LEN);
    assert_eq!(l2cap_len, MESH_COMMAND_L2CAP_LEN);
    assert_eq!(command.att_cmd().opcode, DEVICE as u8);
    let value = command.att_cmd().value;
    assert_eq!(value.sno, [0x71, 0x72, 0x73]);
    assert_eq!(value.src, DEVICE.to_le_bytes());
    assert_eq!(value.dst, 0x4321u16.to_le_bytes());
    assert_eq!(value.val[0], 0x10 | RESPONSE_MARKER);
    assert_eq!(&value.val[1..3], &radio_config().vendor_id.to_le_bytes());
    assert_eq!(&value.val[3..5], &[0x01, 0x02]);

    // The bridge countdown forwards the same frame one slot later.
    response::app_bridge_cmd_handle(1000);
    assert_eq!(
        response::BRIDGE_DATA_VALID.load(Ordering::Relaxed),
        BRIDGE_MAX_CNT
    );
    assert_eq!(tx_len_for_test(), 1, "the bridged command still forwards");
    let forwarded = queued(0);
    assert_eq!(forwarded.pkt.mesh().dst_adr, 0x4321);
    assert_ne!(forwarded.pkt.head()._type & MESH_TX_FLAG, 0);
    assert_eq!(forwarded.pkt.att_cmd().value.val[0], 0x10 | RESPONSE_MARKER);
    assert!(
        crate::window::peek_status_response().is_none(),
        "forwarding never opens the status window"
    );
}
