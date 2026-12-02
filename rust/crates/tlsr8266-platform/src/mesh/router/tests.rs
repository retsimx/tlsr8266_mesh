//! Host tests for [`super`]: moved verbatim from `router/mod.rs`.

use super::*;
use core::sync::atomic::{AtomicBool, AtomicU32};

use mesh_protocol::legacy::light as wire_light;
use mesh_protocol::legacy::platform as wire;
use mesh_protocol::packet_types::{MeshPkt, PacketAttWrite, PacketL2capHead};
use tlsr8266_hal::mcu::clock::fake_clock;
use tlsr8266_radio::host_mmio::FakeMmio;
use tlsr8266_radio::types::{INTERNAL_PAR_RETRANSMIT_COUNT, INTERNAL_PAR_SEND_ACK};
use tlsr8266_radio::{GattReadOutcome, GattReadRequest, GattWriteOutcome, GattWriteRequest};

use crate::api::{
    PlatformEvent, ProductAttribute, RebootIndication, StatusRequest, StatusResponse, UartRequest,
    UartResponse,
};
use crate::mesh::codec::RC_PKT_BUF;
use crate::mesh::node::{MESH_NODE_MAX, MESH_NODE_ST};
use crate::mesh::queues::{
    dropped_mesh_tx, tx_len_for_test, MESH_TX_QUEUE, MESH_TX_QUEUE_CAPACITY,
};

/// The node this device is in these tests.
const DEVICE: u16 = 0x0010;

static PRODUCT_CALLS: AtomicU32 = AtomicU32::new(0);
static PRODUCT_REPLY: AtomicBool = AtomicBool::new(false);
static PRODUCT_PAYLOAD: CriticalSectionMutex<[u8; 17]> = CriticalSectionMutex::new([0; 17]);
static PRODUCT_RESPONSE: CriticalSectionMutex<MeshResponse> =
    CriticalSectionMutex::new(MeshResponse::new());

struct RecordingProduct;

impl Product for RecordingProduct {
    type GattId = ();

    const PROFILE: &'static [ProductAttribute<Self::GattId>] = &[];

    fn on_mesh(request: MeshRequest<'_>, response: &mut MeshResponse) -> ProductResult {
        PRODUCT_CALLS.fetch_add(1, Ordering::Relaxed);
        {
            let mut payload = PRODUCT_PAYLOAD.lock();
            payload.fill(0);
            let len = request.payload.len().min(payload.len());
            payload[..len].copy_from_slice(&request.payload[..len]);
        }
        if PRODUCT_REPLY.load(Ordering::Relaxed) {
            *response = *PRODUCT_RESPONSE.lock();
            ProductResult::Reply
        } else {
            ProductResult::Ignored
        }
    }

    fn on_uart(_request: UartRequest<'_>, _response: &mut UartResponse) -> ProductResult {
        ProductResult::Ignored
    }

    fn on_gatt_read(_id: Self::GattId, _request: GattReadRequest<'_>) -> GattReadOutcome {
        GattReadOutcome::Value(0)
    }

    fn on_gatt_write(_id: Self::GattId, _request: GattWriteRequest<'_>) -> GattWriteOutcome {
        GattWriteOutcome::Accepted
    }

    fn on_status(_request: StatusRequest, _response: &mut StatusResponse) -> ProductResult {
        ProductResult::Ignored
    }

    fn on_event(_event: PlatformEvent) {}

    fn on_pre_reboot(_indication: RebootIndication) {}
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
    PRODUCT_PAYLOAD.lock().fill(0);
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
    let payload = *PRODUCT_PAYLOAD.lock();
    assert_eq!(payload[0], 0x30);
    assert_eq!(&payload[1..11], &params);
    assert_eq!(&payload[11..], &[0; 6]);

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
    response.command = [0x1b, 0, 0];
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
    response.command = [wire_light::LGT_CMD_LIGHT_STATUS, 0, 0];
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
    response.command = [wire_light::LGT_CMD_LIGHT_STATUS, 0, 0];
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
