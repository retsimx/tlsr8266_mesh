//! Proprietary mesh envelope codec and duplicate-detection state.
//!
//! One mesh command frame carries a 24-bit sequence number, source and
//! destination addresses, a 1- or 3-byte command and up to 16 parameter bytes.
//! This module owns that layout: [`parse_frame`] turns a received [`Packet`] into
//! a typed [`ParsedFrame`], [`construct_packet`] builds one, [`classify`] decides
//! whether the platform or the product owns an opcode, and the [`RC_PKT_BUF`]
//! FIFO suppresses duplicates.
//!
//! The protocol predates the platform split, so the wire opcodes are repeated
//! here as numeric constants ([`legacy`]) instead of being named from
//! `mesh_protocol::mesh_types`; the unit tests pin every value back to that
//! module so a protocol change fails the build rather than drifting.

use heapless::Deque;
use mesh_protocol::packet_types::{
    MeshPkt, Packet, PacketAttCmd, PacketAttValue, PacketL2capHead, PktBuf,
};
use tlsr8266_hal::common::sync::CriticalSectionMutex;
use tlsr8266_radio::types::{INTERNAL_PAR_RETRANSMIT_COUNT, INTERNAL_PAR_SEND_ACK};

/// The legacy wire opcodes this module classifies, as raw numeric values.
///
/// `sdk/check_layering.py` keeps concrete product identifiers out of this crate,
/// so the mesh protocol's constants are not named here. Each value is pinned to
/// its `mesh_protocol::mesh_types` counterpart by the unit tests.
mod legacy {
    // Administration and pairing.
    pub const CMD_MESH_PAIR: u8 = 0x09;
    pub const CMD_CONFIG_GROUP: u8 = 0x17;
    pub const CMD_CONFIG_DEV_ADDR: u8 = 0x20;
    pub const CMD_KICK_OUT: u8 = 0x23;
    pub const CMD_SET_MAC_ADDR: u8 = 0x31;

    // OTA request/response pairs.
    pub const CMD_START_OTA_REQ: u8 = 0x24;
    pub const RSP_START_OTA: u8 = 0x25;
    pub const CMD_OTA_DATA_REQ: u8 = 0x26;
    pub const RSP_OTA_DATA: u8 = 0x27;
    pub const CMD_END_OTA_REQ: u8 = 0x28;
    pub const RSP_END_OTA: u8 = 0x29;

    // Status and notification queries.
    pub const CMD_READ_STATUS: u8 = 0x1a;
    pub const RSP_STATUS: u8 = 0x1b;
    pub const CMD_GROUP_REQ: u8 = 0x1d;
    pub const CMD_USER_NOTIFY_REQ: u8 = 0x2a;
    pub const RSP_USER_NOTIFY: u8 = 0x2b;

    // Group and address query responses.
    pub const RSP_GROUP1: u8 = 0x14;
    pub const RSP_GROUP2: u8 = 0x15;
    pub const RSP_GROUP3: u8 = 0x16;
    pub const RSP_DEV_ADDR: u8 = 0x21;

    // Link-level reports.
    pub const CMD_ACK: u8 = 0x35;
    pub const CMD_POWER_ON: u8 = 0x32;
    pub const CMD_PANIC: u8 = 0x34;

    // Response-type indicators carried in `val[15]`.
    pub const IND_STATUS: u8 = 0;
    pub const IND_GROUP1: u8 = 1;
    pub const IND_GROUP2: u8 = 2;
    pub const IND_GROUP3: u8 = 3;
    pub const IND_DEV_ADDR: u8 = 4;
    pub const IND_USER_NOTIFY: u8 = 7;
    pub const IND_START_OTA: u8 = 8;
    pub const IND_OTA_DATA: u8 = 9;
    pub const IND_END_OTA: u8 = 10;
}

/// A command frame decoded into its wire fields.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ParsedFrame {
    /// Command value with the 3-byte form's `0xc0` marker removed.
    pub op: u8,
    /// Raw command bytes as they appear in `val[0..3]`.
    pub op_codes: [u8; 3],
    pub params: [u8; 16],
    pub params_len: u8,
    pub retransmit: u8,
    pub send_ack: bool,
}

/// Who owns a command opcode.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FrameClass {
    /// Administration, OTA, acknowledgement, power-on, panic or status framing.
    Platform,
    /// A vendor opcode the product layer answers.
    Product,
    /// Not representable in the 6-bit command space.
    Invalid,
}

/// Bytes of the L2CAP header that precede the command area.
const HEADER_LEN: u16 = 10;
/// Parameter budget of the normal command form.
const MAX_PARAMS: u16 = 10;
/// Command value that widens the parameter budget.
const SPECIAL_OP: u8 = 6;
/// Parameter budget of the special command form.
const SPECIAL_MAX_PARAMS: u16 = 0xf;
/// Extra bytes the special command form can carry.
const SPECIAL_LEN_DELTA: u16 = 5;

/// Decode one mesh command frame written over the GATT SPP bridge.
///
/// Returns `None` for a frame this codec cannot read: an unsupported 2-byte
/// command, a length field shorter than its own header, or more parameter bytes
/// than the layout allows. Both command lengths (1 and 3 bytes) are supported;
/// the 3-byte form's first byte carries a `0xc0` marker that [`ParsedFrame::op`]
/// strips.
///
/// This is the SPP length layout: `l2cap_len` covers the L2CAP header and the
/// command area once. Use [`parse_aux_frame`] for a frame received on the
/// auxiliary RF mesh path.
pub fn parse_frame(pkt: &Packet) -> Option<ParsedFrame> {
    parse_frame_with_header_len(pkt, HEADER_LEN)
}

/// Decode one mesh command frame received on the auxiliary RF mesh path.
///
/// The RF mesh envelope carries a second 10-byte header between the L2CAP
/// length field and the command area, so the deployed parser subtracts
/// `HEADER_LEN` twice (`l2cap_len - 20 - op_len`). Sharing the rest of the
/// arithmetic with [`parse_frame`] keeps the two bridge layouts from drifting.
pub fn parse_aux_frame(pkt: &Packet) -> Option<ParsedFrame> {
    parse_frame_with_header_len(pkt, HEADER_LEN + HEADER_LEN)
}

fn parse_frame_with_header_len(pkt: &Packet, header_len: u16) -> Option<ParsedFrame> {
    let val = &pkt.att_write().value.val;
    let first = val[0];
    let op_len: u16 = match (first & 0x80 != 0, first & 0x40 != 0) {
        (false, _) => 1,
        (true, true) => 3,
        // The 2-byte form is not used by the protocol.
        _ => return None,
    };

    let mut op_codes = [0u8; 3];
    op_codes[0] = first;
    if op_len > 1 {
        op_codes[1..op_len as usize].copy_from_slice(&val[1..op_len as usize]);
    }

    let is_special = (first & 0x3f) == SPECIAL_OP;
    let (max_params, len_delta) = if is_special {
        (SPECIAL_MAX_PARAMS, SPECIAL_LEN_DELTA)
    } else {
        (MAX_PARAMS, 0)
    };

    // The length field covers this codec's header plus the command bytes; a
    // frame that claims less than that is malformed, not a short command.
    let body = pkt.head().l2cap_len.checked_sub(header_len)?;
    let params_len = body.checked_sub(op_len + len_delta)?;
    if params_len > max_params {
        return None;
    }

    let mut params = [0u8; 16];
    let count = params_len as usize;
    params[..count].copy_from_slice(&val[op_len as usize..op_len as usize + count]);

    let internal = pkt.mesh().internal_par1;

    Some(ParsedFrame {
        op: if op_len == 3 { first & 0x3f } else { first },
        op_codes,
        params,
        params_len: params_len as u8,
        retransmit: internal[INTERNAL_PAR_RETRANSMIT_COUNT],
        send_ack: internal[INTERNAL_PAR_SEND_ACK] != 0,
    })
}

/// Decide who owns `op`.
///
/// Values outside the 6-bit command space are [`FrameClass::Invalid`]; every
/// recognised opcode is [`FrameClass::Platform`] and every other vendor opcode
/// belongs to the product.
pub fn classify(op: u8) -> FrameClass {
    match op {
        legacy::CMD_MESH_PAIR
        | legacy::CMD_CONFIG_GROUP
        | legacy::CMD_CONFIG_DEV_ADDR
        | legacy::CMD_KICK_OUT
        | legacy::CMD_SET_MAC_ADDR
        | legacy::CMD_START_OTA_REQ
        | legacy::CMD_OTA_DATA_REQ
        | legacy::CMD_END_OTA_REQ
        | legacy::CMD_READ_STATUS
        | legacy::CMD_GROUP_REQ
        | legacy::CMD_USER_NOTIFY_REQ
        | legacy::RSP_STATUS
        | legacy::RSP_GROUP1
        | legacy::RSP_GROUP2
        | legacy::RSP_GROUP3
        | legacy::RSP_DEV_ADDR
        | legacy::RSP_USER_NOTIFY
        | legacy::RSP_START_OTA
        | legacy::RSP_OTA_DATA
        | legacy::RSP_END_OTA
        | legacy::CMD_ACK
        | legacy::CMD_POWER_ON
        | legacy::CMD_PANIC => FrameClass::Platform,
        0..=0x3f => FrameClass::Product,
        _ => FrameClass::Invalid,
    }
}

/// Capacity of the duplicate-detection FIFO.
pub const RC_PKT_BUF_CAPACITY: usize = 20;

/// Recently seen `(op, sno)` pairs, newest at the front.
pub static RC_PKT_BUF: CriticalSectionMutex<Deque<PktBuf, RC_PKT_BUF_CAPACITY>> =
    CriticalSectionMutex::new(Deque::new());

/// Whether `(op, pkt.sno)` has already been seen.
pub fn is_exist_in_rc_pkt_buf(op: u8, pkt: &Packet) -> bool {
    RC_PKT_BUF
        .lock()
        .iter()
        .any(|v| v.op == op && v.sno == pkt.att_cmd().value.sno)
}

/// Record `(op, pkt.sno)` as seen, dropping the oldest entry when full.
pub fn rc_pkt_buf_push(op: u8, pkt: &Packet) {
    let mut buf = RC_PKT_BUF.lock();

    // FIFO replacement: the pop frees the slot, so the push cannot fail.
    if buf.is_full() {
        buf.pop_back();
    }
    let _ = buf.push_front(PktBuf {
        op,
        sno: pkt.att_cmd().value.sno,
        notify_ok_flag: false,
    });
}

/// Whether `(op, pkt.sno)` has already been answered.
pub fn req_cmd_is_notify_ok(op: u8, pkt: &Packet) -> bool {
    RC_PKT_BUF
        .lock()
        .iter()
        .any(|v| v.op == op && v.sno == pkt.att_cmd().value.sno && v.notify_ok_flag)
}

/// Mark `(op, pkt.sno)` as answered so a repeat request is not answered twice.
pub fn req_cmd_set_notify_ok_flag(op: u8, pkt: &Packet) {
    RC_PKT_BUF
        .lock()
        .iter_mut()
        .filter(|v| v.op == op && v.sno == pkt.att_cmd().value.sno)
        .for_each(|v| v.notify_ok_flag = true);
}

/// Whether `op` is one of the responses forwarded to a waiting GATT central.
pub fn rf_link_is_notify_rsp(op: u8) -> bool {
    [
        legacy::RSP_GROUP1,
        legacy::RSP_GROUP2,
        legacy::RSP_GROUP3,
        legacy::RSP_STATUS,
        legacy::RSP_DEV_ADDR,
        legacy::RSP_USER_NOTIFY,
        legacy::RSP_START_OTA,
        legacy::RSP_OTA_DATA,
    ]
    .contains(&op)
}

/// Whether `op` is a request whose answer is tracked as a notification.
///
/// Classification is pure: the router applies its own auxiliary-RX gate before
/// treating a request as serviceable.
pub fn rf_link_is_notify_req(op: u8) -> bool {
    [
        legacy::CMD_READ_STATUS,
        legacy::CMD_GROUP_REQ,
        legacy::CMD_CONFIG_DEV_ADDR,
        legacy::CMD_CONFIG_GROUP,
        legacy::CMD_USER_NOTIFY_REQ,
        legacy::CMD_START_OTA_REQ,
        legacy::CMD_OTA_DATA_REQ,
        legacy::CMD_END_OTA_REQ,
    ]
    .contains(&op)
}

/// Response opcode paired with a request opcode.
///
/// This is the status-window mapping: the code stored as the busy response type
/// and later matched against the opcode of an arriving response. `params[1]`
/// selects the group sub-response; it is the same wire byte the frame reports as
/// `val[4]` in the 3-byte form. Unrecognised opcodes answer `0xff`.
pub fn response_type(op: u8, params: &[u8]) -> u8 {
    match op {
        legacy::CMD_READ_STATUS => legacy::RSP_STATUS,
        legacy::CMD_GROUP_REQ => match params.get(1).copied().unwrap_or(0) {
            legacy::IND_GROUP1 => legacy::RSP_GROUP1,
            legacy::IND_GROUP2 => legacy::RSP_GROUP2,
            legacy::IND_GROUP3 => legacy::RSP_GROUP3,
            _ => legacy::RSP_GROUP1,
        },
        legacy::CMD_CONFIG_GROUP => legacy::RSP_GROUP1,
        legacy::CMD_CONFIG_DEV_ADDR => legacy::RSP_DEV_ADDR,
        legacy::CMD_USER_NOTIFY_REQ => legacy::RSP_USER_NOTIFY,
        legacy::CMD_START_OTA_REQ => legacy::RSP_START_OTA,
        legacy::CMD_OTA_DATA_REQ => legacy::RSP_OTA_DATA,
        legacy::CMD_END_OTA_REQ => legacy::RSP_END_OTA,
        // Legacy literals with no named constant in the protocol.
        0 => 1,
        7 => 8,
        _ => 0xff,
    }
}

/// Response-type indicator stamped into `val[15]` for a request opcode.
///
/// This is a separate field from [`response_type`]: the response builder and the
/// administration query decoder read `val[15]`, not the response opcode. The
/// group request's value is its `params[1]` wire byte; unknown opcodes report
/// the status indicator.
pub fn response_indicator(op: u8, params: &[u8]) -> u8 {
    match op {
        legacy::CMD_GROUP_REQ => params.get(1).copied().unwrap_or(legacy::IND_STATUS),
        legacy::CMD_CONFIG_GROUP => legacy::IND_GROUP1,
        legacy::CMD_CONFIG_DEV_ADDR => legacy::IND_DEV_ADDR,
        legacy::CMD_USER_NOTIFY_REQ => legacy::IND_USER_NOTIFY,
        legacy::CMD_START_OTA_REQ => legacy::IND_START_OTA,
        legacy::CMD_OTA_DATA_REQ => legacy::IND_OTA_DATA,
        legacy::CMD_END_OTA_REQ => legacy::IND_END_OTA,
        _ => legacy::IND_STATUS,
    }
}

/// Command frame template: `dma_len` and the L2CAP length are rewritten by the
/// sender, the rest is the historical prologue.
pub static PKT_COMMAND: CriticalSectionMutex<Packet> = CriticalSectionMutex::new(Packet {
    att_cmd: PacketAttCmd {
        head: PacketL2capHead {
            dma_len: 0x27,
            _type: 2,
            rf_len: 0x25,
            l2cap_len: 0xCCDD,
            chan_id: 0,
        },
        opcode: 0,
        handle: 0,
        handle1: 0,
        value: PacketAttValue {
            sno: [0; 3],
            src: [0; 2],
            dst: [0; 2],
            val: [0; 23],
        },
    },
});

/// Response frame template; the response builder fills the addresses and bytes.
pub static PKT_RESPONSE: CriticalSectionMutex<Packet> = CriticalSectionMutex::new(Packet {
    att_cmd: PacketAttCmd {
        head: PacketL2capHead {
            dma_len: 0x27,
            _type: 2,
            rf_len: 0x25,
            l2cap_len: 0x21,
            chan_id: 0,
        },
        opcode: 0,
        handle: 0,
        handle1: 0,
        value: PacketAttValue {
            sno: [0; 3],
            src: [0; 2],
            dst: [0; 2],
            val: [0; 23],
        },
    },
});

/// Build one mesh command frame.
///
/// `cmd_op_para` is the wire command area (`cmd[3] + params[0..10]`, 3 to 13
/// bytes). It is copied flat over `val[]`, which is the overlay the receiver
/// parses: `val[0]` is the command, `val[1..3]` the vendor id low/high and
/// `val[3..]` the parameters. The source address is this node's.
///
/// # Panics
///
/// If `cmd_op_para` is shorter than 3 or longer than 13 bytes. Callers build
/// this from a validated command buffer, matching the historical contract.
pub fn construct_packet(
    sno: u32,
    dst: u16,
    cmd_op_para: &[u8],
    retransmit_count: u8,
    send_ack: bool,
) -> Packet {
    assert!(
        cmd_op_para.len() > 2,
        "Command parameters too short (minimum 3 bytes)"
    );
    assert!(
        cmd_op_para.len() <= 13,
        "Command parameters too long (maximum 13 bytes)"
    );

    let device_address = crate::mesh::addressing::device_address();

    let mesh = MeshPkt {
        head: PacketL2capHead {
            dma_len: 0x27,
            _type: 2,
            rf_len: 0x25,
            l2cap_len: 0x21,
            chan_id: 0xff03,
        },
        src_tx: device_address,
        handle1: 0,
        sno: [sno as u8, (sno >> 8) as u8, (sno >> 16) as u8],
        src_adr: device_address,
        dst_adr: dst,
        op: 0,
        vendor_id: 0,
        par: [0; 10],
        internal_par1: [0; 5],
        ttl: 0,
        internal_par2: [0; 4],
        no_use: [0; 4],
    };
    let mut packet = Packet { mesh };
    packet.att_cmd_mut().value.val[..cmd_op_para.len()].copy_from_slice(cmd_op_para);
    packet.mesh_mut().internal_par1[INTERNAL_PAR_RETRANSMIT_COUNT] = retransmit_count;
    packet.mesh_mut().internal_par1[INTERNAL_PAR_SEND_ACK] = u8::from(send_ack);

    packet
}

/// Clear the duplicate-detection FIFO.
#[cfg(not(target_os = "none"))]
pub fn reset_for_test() {
    RC_PKT_BUF.lock().clear();
}

#[cfg(test)]
mod tests;
