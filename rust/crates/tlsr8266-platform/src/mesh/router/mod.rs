//! The platform mesh router: validate, dedup, observe, respond, deliver, relay.
//!
//! [`route`] is the single decision point every validated mesh frame passes
//! through. It replaces the radio's `rf_link_rc_data` (auxiliary RF path) and
//! `rf_link_slave_data_write_no_dec` (GATT SPP bridge path) branch for branch:
//!
//! 1. a node-status advertisement updates the node table and stops;
//! 2. everything else is parsed, vendor-checked and deduplicated;
//! 3. a response addressed to a connected central is forwarded into the status
//!    window;
//! 4. a locally addressed request is dispatched: legacy administration first,
//!    then the product for a vendor opcode it owns; the platform replies iff the
//!    product left a non-zero reply length;
//! 5. a request that asks for it is acknowledged, a notification request is
//!    answered, and a frame for another node is relayed with the historical
//!    delay and retransmit count.
//!
//! The module never names a product opcode and never logs. Queue overflow is
//! counted by [`crate::mesh::queues`] and dropped, never panicked or blocked.
//!
//! # Host observation
//!
//! Every accepted, non-duplicate command frame is also reported to the host as
//! a transport observation. That is a platform concern, not routing policy:
//! [`crate::mesh::observations::observe_frame`] owns the host-facing decision
//! and the wire frame, and the product never sees the raw packet.

use core::sync::atomic::{AtomicU8, Ordering};

use mesh_protocol::legacy::platform::is_reserved_mesh_op;
use mesh_protocol::mesh_types::MeshNodeStValT;
use mesh_protocol::packet_types::{Packet, PacketAttValue};
use mesh_protocol::platform::{MESH_NODE_ST_PAR_LEN, MESH_NODE_ST_VAL_LEN, MESH_STATUS_VALUE_LEN};
use tlsr8266_hal::common::sync::CriticalSectionMutex;
use tlsr8266_hal::mcu::clock::{clock_time, clock_time64, CLOCK_SYS_CLOCK_1US};
use tlsr8266_hal::mcu::random::rand;
use tlsr8266_radio::types::{
    PKT_VAL_MAC_APP_HOP_COUNT, PKT_VAL_MAC_APP_LINK_INTERVAL, PKT_VAL_MAC_APP_RESPONSE_TYPE,
    PKT_VAL_MAC_APP_TTC,
};
use tlsr8266_radio::{radio_config, FrameAuth, FrameIngressTag, RadioFrame};

use crate::api::{MeshRequest, MeshResponse, Product};
use crate::mesh::codec::{self, ParsedFrame, PKT_COMMAND, PKT_RESPONSE};
use crate::mesh::response::{self, BRIDGE_MAX_CNT};
use crate::mesh::{addressing, admin, legacy, node, observations, queues, security};

// Numeric legacy wire values. The mesh protocol's constants are not named in
// this crate (`sdk/check_layering.py` keeps concrete product identifiers out);
// the unit tests pin every value back to `mesh_protocol::legacy`.
const CMD_CONFIG_GROUP: u8 = 0x17;
const CMD_CONFIG_DEV_ADDR: u8 = 0x20;
const CMD_READ_STATUS: u8 = 0x1a;
const CMD_GROUP_REQ: u8 = 0x1d;
const CMD_USER_NOTIFY_REQ: u8 = 0x2a;
const CMD_ACK: u8 = 0x35;

const IND_STATUS: u8 = 0;
const IND_GROUP1: u8 = 1;
const IND_DEV_ADDR: u8 = 4;
const IND_USER_NOTIFY: u8 = 7;

/// The reply-type marker the protocol sets on the first command byte.
const RESPONSE_MARKER: u8 = 0xc0;
/// Mesh transmit flag the sender sets so a packet leaves the RF FIFO.
const MESH_TX_FLAG: u8 = 0x80;

/// Channel id of a node-status advertisement.
const STATUS_ADV_CHANNEL: u16 = 0xffff;
/// Signature at `val[17..21]` of a node-status advertisement.
const STATUS_SIGNATURE: [u8; 4] = [0xa5; 4];

/// Vendor-specific mesh channel id carried by bridged commands.
const MESH_VENDOR_CHANNEL: u16 = 0xff03;
/// Header/length prologue of a bridged mesh command.
const MESH_COMMAND_DMA_LEN: u32 = 0x27;
const MESH_COMMAND_RF_LEN: u8 = 0x25;
const MESH_COMMAND_L2CAP_LEN: u16 = 0x21;

/// Shortest bridge write that can hold a command.
const BRIDGE_MIN_RF_LEN: u8 = 0x11;
/// Relay delay while a central is connected, in microseconds.
const RELAY_DELAY_CONNECTED_US: u32 = 100;
/// Longest mesh-only relay delay, in microseconds.
const RELAY_JITTER_MAX_US: u32 = 8000;
/// Collision-avoidance slots and their width.
const RELAY_JITTER_SLOTS: u16 = 16;
const RELAY_JITTER_STEP_US: u32 = 500;

/// State the router shares between the auxiliary and bridge paths.
///
/// Everything a frame needs to answer correctly: the last accepted sequence
/// number (used by both bridge duplicate detection and the status window), and
/// the opcode of the last accepted link command (the historical
/// `BLE_PERIPHERAL_LINK_COMMAND`, which suppresses a second answer to the same
/// command within one sequence).
pub static GENERAL_MESSAGE_SEQUENCE_NUMBER: CriticalSectionMutex<[u8; 3]> =
    CriticalSectionMutex::new([0; 3]);

/// Opcode of the last accepted link command; `0` is the power-on value.
pub static LAST_LINK_COMMAND: AtomicU8 = AtomicU8::new(0);

/// Everything the router needs to know about the frame it is routing.
///
/// `connected`, `allow_aux_rx` and `link_interval_ms` are captured by the
/// runtime from the radio/coexistence state at ingress time: policy must not
/// read radio statics from inside the router.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct RouteContext {
    /// A BLE central is connected (changes the relay delay and enables the
    /// status response forwarding).
    pub connected: bool,
    /// Auxiliary RX may service notification requests (`C::allow_aux_rx`).
    pub allow_aux_rx: bool,
    /// The BLE link interval in whole milliseconds, stamped into a bridged
    /// command's `val[16]`.
    pub link_interval_ms: u8,
}

/// Where a locally addressed request entered the platform.
///
/// The product reply path differs: an auxiliary RF request answers on RF, while
/// a GATT SPP bridge request must answer the connected central through the BLE
/// status window (the deployed `rf_link_slave_add_status` path).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Origin {
    Aux,
    GattBridge,
}

/// Route one validated frame to its mesh policy.
///
/// `#[inline(never)]` and monomorphized over `P`: the stack analysis gate sees
/// one direct call edge into the product dispatch and no indirect branch.
#[inline(never)]
pub fn route<P: Product>(frame: RadioFrame, context: RouteContext) {
    match frame.tag {
        FrameIngressTag::RfValidatedAux => route_aux::<P>(frame.packet, context),
        FrameIngressTag::GattBridge => route_bridge::<P>(frame, context),
    }
}

/// The auxiliary RF decision tree, from `rf_link_rc_data`.
#[inline(never)]
fn route_aux<P: Product>(mut packet: Packet, context: RouteContext) {
    // A status advertisement is not a command frame: channel id plus the a5
    // signature select it, and it never reaches the rest of the tree.
    if packet.head().chan_id == STATUS_ADV_CHANNEL {
        if packet.att_write().value.val[17..21] == STATUS_SIGNATURE {
            update_remote_status(&packet);
        }
        return;
    }

    let Some(parsed) = codec::parse_aux_frame(&packet) else {
        return;
    };

    // A foreign vendor id is a corrupt or alien frame: drop it before it can
    // touch the duplicate cache, the node table or the product. Only the
    // 3-byte form carries a vendor id; a 1-byte frame still participates in
    // acknowledgement and relay exactly as the deployed router did.
    if command_len(&parsed) == 3 && vendor_id_of(&parsed) != radio_config().vendor_id {
        return;
    }

    // A peer's reply to a bridged product request: addressed to this node, not
    // reserved, not a platform notify response, and matching the awaited
    // sequence. It belongs to the phone, so it skips the duplicate cache, the
    // host observation, the acknowledgement and the link-state update below.
    if command_len(&parsed) == 3
        && !is_reserved_mesh_op(parsed.op)
        && !codec::rf_link_is_notify_rsp(parsed.op)
        && packet.mesh().dst_adr == addressing::device_address()
        && response::is_awaited_bridged_reply(&packet)
    {
        if context.connected {
            response::deliver_bridged_status(&packet);
        }
        return;
    }

    let not_slave_message = packet.att_cmd().value.sno != *GENERAL_MESSAGE_SEQUENCE_NUMBER.lock();

    if codec::is_exist_in_rc_pkt_buf(parsed.op, &packet) {
        return;
    }
    // The host observation sits at the historical point: every accepted,
    // non-duplicate command frame is reported before the duplicate cache makes
    // it unreachable. Status advertisements, malformed frames, foreign vendors
    // and the bridge path never reach here.
    observations::observe_frame(&packet);
    codec::rc_pkt_buf_push(parsed.op, &packet);

    // A response for a connected central that matches the open status window is
    // forwarded to BLE instead of being routed further.
    if codec::rf_link_is_notify_rsp(parsed.op)
        && packet.mesh().dst_adr == addressing::device_address()
        && context.connected
    {
        if response::SLAVE_READ_STATUS_BUSY.load(Ordering::Relaxed) != parsed.op
            || packet.att_cmd().value.sno != *response::STATUS_MESSAGE_SEQUENCE_NUMBER.lock()
        {
            return;
        }
        response::add_status(&packet);
        return;
    }

    let (group_match, device_match) = addressing::match_destination(&packet);
    let notify_req = codec::rf_link_is_notify_req(parsed.op) && context.allow_aux_rx;

    if group_match || device_match {
        // The historical application callback only dispatched a 3-byte command;
        // a 1-byte frame still participates in acknowledgement and relay.
        if command_len(&parsed) == 3 {
            dispatch_local::<P>(&parsed, &packet.att_cmd().value, Origin::Aux);
        }

        if !notify_req
            && parsed.send_ack
            && (not_slave_message || LAST_LINK_COMMAND.load(Ordering::Relaxed) != parsed.op)
        {
            packet.mesh_mut().src_tx = addressing::device_address();
            let ack = build_ack(&packet, &parsed);
            let _ = queues::enqueue_mesh_tx(&ack, 0, parsed.retransmit);
        }
    }

    let mut respond = device_match;
    if notify_req {
        if codec::req_cmd_is_notify_ok(parsed.op, &packet) {
            respond = false;
        } else {
            codec::req_cmd_set_notify_ok_flag(parsed.op, &packet);
        }
    }

    // The relay header is recomputed from the (possibly changed) L2CAP length,
    // exactly as the deployed router did before relaying.
    packet.head_mut().dma_len = u32::from(packet.head().l2cap_len) + 6;
    packet.head_mut().rf_len = packet.head().l2cap_len as u8 + 4;

    if not_slave_message || LAST_LINK_COMMAND.load(Ordering::Relaxed) != parsed.op {
        packet.mesh_mut().src_tx = addressing::device_address();
        *GENERAL_MESSAGE_SEQUENCE_NUMBER.lock() = packet.att_cmd().value.sno;
        LAST_LINK_COMMAND.store(parsed.op, Ordering::Relaxed);
    }

    // The condition is evaluated after the state update, exactly like the
    // legacy code, so a suppressed duplicate still answers when its parameter
    // byte asks for a report.
    let response_due = not_slave_message
        || LAST_LINK_COMMAND.load(Ordering::Relaxed) != parsed.op
        || parsed.params[1] != 0;

    if notify_req && respond && response_due {
        let mut response = *PKT_RESPONSE.lock();
        let mut value = response.att_cmd().value;
        value.sno = packet.att_cmd().value.sno;
        value.src = packet.mesh().src_adr.to_le_bytes();
        value.val[3..13].fill(0);
        let param_len = usize::from(parsed.params_len.min(10));
        value.val[3..3 + param_len].copy_from_slice(&parsed.params[..param_len]);
        value.val[PKT_VAL_MAC_APP_RESPONSE_TYPE] =
            codec::response_indicator(parsed.op, &parsed.params);
        response.att_cmd_mut().value = value;

        if admin::respond_to_request::<P>(
            &packet.att_cmd().value,
            &mut response.att_cmd_mut().value,
        )
        .is_ok()
        {
            response.head_mut()._type |= MESH_TX_FLAG;
            let _ = queues::enqueue_mesh_tx(&response, 0, parsed.retransmit);
        }
    }

    if !device_match {
        packet.head_mut()._type |= MESH_TX_FLAG;

        // `rand()` is `clock_time() ^ read_reg_rnd_number()`, the platform
        // equivalent of the legacy `system_tick ^ rnd_number` jitter source.
        let delay_us = if context.connected {
            RELAY_DELAY_CONNECTED_US
        } else {
            RELAY_JITTER_MAX_US - (u32::from(rand() % RELAY_JITTER_SLOTS) * RELAY_JITTER_STEP_US)
        };
        let delay = clock_time64() + u64::from(delay_us) * u64::from(CLOCK_SYS_CLOCK_1US);
        let _ = queues::enqueue_mesh_tx(&packet, delay, parsed.retransmit);
    }
}

/// The GATT SPP bridge decision tree, from `rf_link_slave_data_write_no_dec`.
#[inline(never)]
fn route_bridge<P: Product>(frame: RadioFrame, context: RouteContext) {
    let mut packet = frame.packet;

    if !frame.rf_validated
        && security::security_enabled()
        && security::auth_gatt_frame(&mut packet) != FrameAuth::Accepted
    {
        return;
    }

    if packet.head().rf_len < BRIDGE_MIN_RF_LEN {
        return;
    }

    let sno = packet.att_write().value.sno;
    if sno == *GENERAL_MESSAGE_SEQUENCE_NUMBER.lock() {
        return;
    }

    let Some(parsed) = codec::parse_frame(&packet) else {
        return;
    };
    // The bridge command area is always the 3-byte form; anything else is
    // treated as opcode 0, as the deployed bridge did.
    let op = if command_len(&parsed) == 3 {
        parsed.op
    } else {
        0
    };
    let parsed = ParsedFrame { op, ..parsed };

    let (group_match, device_match) = addressing::match_destination(&packet);
    let dst_addr = u16::from_le_bytes(packet.att_write().value.dst);

    // A broadcast device-address configuration with the high destination bit
    // set is only valid with both mandatory parameters at 0xff.
    if op == CMD_CONFIG_DEV_ADDR
        && (packet.att_write().value.dst[1] & MESH_TX_FLAG) != 0
        && (parsed.params[0] != 0xff || parsed.params[1] != 0xff)
    {
        return;
    }

    let address = addressing::device_address();
    {
        let mut command = PKT_COMMAND.lock();
        *command = packet;
        command.head_mut().chan_id = MESH_VENDOR_CHANNEL;
        command.head_mut().dma_len = MESH_COMMAND_DMA_LEN;
        command.head_mut().rf_len = MESH_COMMAND_RF_LEN;
        command.head_mut().l2cap_len = MESH_COMMAND_L2CAP_LEN;
        command.att_cmd_mut().opcode = address as u8;
        command.att_cmd_mut().value.src = address.to_le_bytes();
    }

    // Bridged responses historically addressed this node, so the request view
    // handed to the response builders carries its own address as the source.
    let mut request = packet.att_cmd().value;
    request.src = address.to_le_bytes();

    let mut product_reply = None;
    if group_match || device_match {
        product_reply = dispatch_local::<P>(&parsed, &request, Origin::GattBridge);
    }

    *GENERAL_MESSAGE_SEQUENCE_NUMBER.lock() = sno;
    LAST_LINK_COMMAND.store(op, Ordering::Relaxed);

    let notify_req = codec::rf_link_is_notify_req(op);
    if !notify_req {
        if response::SLAVE_READ_STATUS_BUSY.load(Ordering::Relaxed) != 0 {
            response::read_status_stop();
        }

        // The phone is now waiting for this sequence's answer: this node
        // answers it from `dispatch_local`, a peer answers it on the aux path.
        response::await_bridged_reply(sno, clock_time());
        queue_bridge_product_reply(product_reply, &request);
        let needs_bridge = bridge_needs_forwarding(device_match, dst_addr);
        response::BRIDGE_DATA_VALID.store(
            if needs_bridge { BRIDGE_MAX_CNT + 1 } else { 0 },
            Ordering::Relaxed,
        );
        return;
    }

    let base_indicator = bridge_response_indicator(op, &parsed.params);
    let has_mac_flag = addressing::dev_addr_with_mac_flag(&parsed.params);
    let is_special_addr_config = dst_addr != 0 && op == CMD_CONFIG_DEV_ADDR && has_mac_flag;

    // The exact timing branches of the deployed bridge: immediate for a direct
    // device match, a per-request slot for the three parameterised requests,
    // the MAC-slot form for an address configuration, and the maximum delay for
    // everything else.
    let (timing, indicator) = if device_match && !is_special_addr_config {
        (0, base_indicator)
    } else if matches!(op, CMD_GROUP_REQ | CMD_READ_STATUS | CMD_USER_NOTIFY_REQ) {
        (u32::from(parsed.params[0]) * 2 + 1, base_indicator)
    } else if op == CMD_CONFIG_DEV_ADDR {
        if has_mac_flag {
            (u32::from(parsed.params[3]) * 2 + 1, IND_DEV_ADDR)
        } else {
            (BRIDGE_MAX_CNT * 2 + 1, IND_DEV_ADDR)
        }
    } else {
        (BRIDGE_MAX_CNT * 2 + 1, IND_GROUP1)
    };
    response::BRIDGE_DATA_VALID.store(timing, Ordering::Relaxed);

    // Prepare the queued command, then run the status-window start on a copy:
    // the window transition takes its own locks and must not run under the
    // command mutex.
    let mut command_copy = {
        let mut command = PKT_COMMAND.lock();
        {
            let value = &mut command.att_cmd_mut().value;
            value.val[PKT_VAL_MAC_APP_TTC] = 0;
            value.val[PKT_VAL_MAC_APP_HOP_COUNT] = 0;
            value.val[PKT_VAL_MAC_APP_LINK_INTERVAL] = context.link_interval_ms;
            value.val[PKT_VAL_MAC_APP_RESPONSE_TYPE] = indicator;
        }
        *command
    };
    response::read_status_start(&mut command_copy);
    PKT_COMMAND.lock().att_cmd_mut().value = command_copy.att_cmd().value;

    *response::STATUS_MESSAGE_SEQUENCE_NUMBER.lock() = sno;

    // The product answered inside `dispatch_local`; the window is open now, so
    // the reply can become the 0x1d/0x12 notification the central drains.
    queue_bridge_product_reply(product_reply, &request);

    if group_match || device_match {
        let mut response_value = PacketAttValue {
            sno,
            src: address.to_le_bytes(),
            ..Default::default()
        };
        response_value.val[PKT_VAL_MAC_APP_RESPONSE_TYPE] = indicator;
        let param_len = usize::from(parsed.params_len.min(10));
        response_value.val[3..3 + param_len].copy_from_slice(&parsed.params[..param_len]);

        if admin::respond_to_request::<P>(&request, &mut response_value).is_ok() {
            let mut status = *PKT_RESPONSE.lock();
            status.att_cmd_mut().value = response_value;
            response::add_status(&status);
        }
    }
}

/// Decode the target node's status records from an advertisement and apply them.
///
/// The advertisement stores six 4-byte records in the first
/// [`MESH_STATUS_VALUE_LEN`] bytes of the value area (sequence, source,
/// destination, then the parameter bytes). Rebuilding the records field by
/// field avoids a raw unaligned view in the router.
fn update_remote_status(packet: &Packet) {
    let value = packet.att_write().value;
    let mut raw = [0u8; MESH_STATUS_VALUE_LEN];
    raw[..3].copy_from_slice(&value.sno);
    raw[3..5].copy_from_slice(&value.src);
    raw[5..7].copy_from_slice(&value.dst);
    raw[7..].copy_from_slice(&value.val[..MESH_STATUS_VALUE_LEN - 7]);

    let mut records = [MeshNodeStValT {
        dev_adr: 0,
        sn: 0,
        par: [0; MESH_NODE_ST_PAR_LEN],
    }; MESH_STATUS_VALUE_LEN / MESH_NODE_ST_VAL_LEN];

    for (record, bytes) in records
        .iter_mut()
        .zip(raw.as_chunks::<MESH_NODE_ST_VAL_LEN>().0)
    {
        record.dev_adr = bytes[0];
        record.sn = bytes[1];
        record.par.copy_from_slice(&bytes[2..]);
    }

    node::update_remote(&records);
}

/// Dispatch one locally addressed request: legacy administration first, then
/// the product, which never sees a platform opcode.
///
/// [`is_reserved_mesh_op`] is the platform's ownership gate: administration,
/// OTA, ACK, the link reports and their responses are answered by their own
/// paths above and never reach `P::on_mesh`. An auxiliary RF request sends a
/// product reply on RF immediately, inheriting the request's retransmit budget.
/// A bridged request returns it to the caller, which delivers it through the
/// BLE status window after the status read has opened that window.
fn dispatch_local<P: Product>(
    parsed: &ParsedFrame,
    request: &PacketAttValue,
    origin: Origin,
) -> Option<MeshResponse> {
    if let Some(command) = legacy::decode_admin(parsed.op, &parsed.params) {
        admin::execute::<P>(command);
        return None;
    }

    if is_reserved_mesh_op(parsed.op) {
        return None;
    }

    let mut response = MeshResponse::new();
    P::on_mesh(
        MeshRequest {
            op: parsed.op,
            params: parsed.params,
        },
        &mut response,
    );

    // The product "replied" iff it left a non-zero length behind.
    if response.len == 0 {
        return None;
    }

    match origin {
        Origin::Aux => {
            let _ =
                response::enqueue_product_reply_with_retry(request, parsed.retransmit, &response);
            None
        }
        Origin::GattBridge => Some(response),
    }
}

/// Deliver a bridged product reply through the BLE status window.
///
/// A bridged request is answered to the connected central as the same
/// `0x1d`/`0x12` notification the mesh status readers use; it must never be
/// queued on the RF mesh transmit queue. The first reply of an awaited sequence
/// opens the window (see [`response::deliver_bridged_status`]); a notify request
/// that already opened one keeps it, so its queued answers are not lost.
fn queue_bridge_product_reply(reply: Option<MeshResponse>, request: &PacketAttValue) {
    let Some(reply) = reply else {
        return;
    };
    if let Some(packet) = response::build_product_reply(request, &reply) {
        response::deliver_bridged_status(&packet);
    }
}

/// Build the acknowledgement the deployed router sent for a non-notify request.
///
/// Wire layout: `PKT_RESPONSE` prologue, a fresh `clock_time + address`
/// sequence, the requester as destination, this node as source, the vendor id
/// at `val[1..3]`, the acknowledged opcode at `val[3]` and the request sequence
/// at `val[4..7]`.
fn build_ack(packet: &Packet, parsed: &ParsedFrame) -> Packet {
    let address = addressing::device_address();
    let sno = clock_time().wrapping_add(u32::from(address));

    let mut ack = *PKT_RESPONSE.lock();
    {
        let value = &mut ack.att_cmd_mut().value;
        value.sno.copy_from_slice(&sno.to_le_bytes()[..3]);
        value.dst = packet.att_cmd().value.src;
        value.src = address.to_le_bytes();
        value.val.fill(0);
        value.val[0] = CMD_ACK | RESPONSE_MARKER;
        value.val[1..3].copy_from_slice(&radio_config().vendor_id.to_le_bytes());
        value.val[3] = parsed.op;
        value.val[4..7].copy_from_slice(&packet.att_cmd().value.sno);
    }
    ack.head_mut()._type |= MESH_TX_FLAG;
    ack
}

/// The response indicator a bridged notify request stamps into `val[15]`.
fn bridge_response_indicator(op: u8, params: &[u8]) -> u8 {
    match op {
        CMD_GROUP_REQ => params.get(1).copied().unwrap_or(IND_STATUS),
        CMD_CONFIG_GROUP => IND_GROUP1,
        CMD_CONFIG_DEV_ADDR => IND_DEV_ADDR,
        CMD_USER_NOTIFY_REQ => IND_USER_NOTIFY,
        _ => IND_STATUS,
    }
}

/// Whether a bridged non-notify command needs forwarding to the mesh.
///
/// `dst == 0` is the device-space broadcast and matches this node, so it never
/// forwards; a group or global broadcast (`0xffff`) does. The deployed
/// product-specific rewrite of `dst == 0` to this node's address was a no-op
/// for this rule because `device_match` is already true.
fn bridge_needs_forwarding(device_match: bool, dst_addr: u16) -> bool {
    !device_match && dst_addr != 0
}

/// Command length encoded in the frame's first command byte (1 or 3).
fn command_len(parsed: &ParsedFrame) -> u8 {
    let first = parsed.op_codes[0];
    if first & 0x80 == 0 {
        1
    } else if first & 0x40 != 0 {
        3
    } else {
        0
    }
}

/// Vendor id carried by the two command bytes after the operation.
fn vendor_id_of(parsed: &ParsedFrame) -> u16 {
    u16::from_le_bytes([parsed.op_codes[1], parsed.op_codes[2]])
}

/// Restore the router's own statics to their power-on values.
#[cfg(not(target_os = "none"))]
pub fn reset_for_test() {
    GENERAL_MESSAGE_SEQUENCE_NUMBER.lock().fill(0);
    LAST_LINK_COMMAND.store(0, Ordering::Relaxed);
}

#[cfg(test)]
mod tests;
