//! Mesh response scheduling: the BLE status window, node reports, the bridge
//! countdown and product reply enveloping.
//!
//! Two response paths leave this node and neither is the radio's business:
//!
//! * a GATT central waiting for responses, drained one packet per connection
//!   event through [`poll_status_notification`], which picks a status-window
//!   response, then a product notification, then the BLE node-status report; and
//! * a locally owned mesh command relayed from the BLE bridge, paced by the
//!   countdown in [`app_bridge_cmd_handle`].
//!
//! # Drain order
//!
//! [`poll_status_notification`] returns at most one packet per call and picks,
//! in this order:
//!
//! 1. a queued status-window response, so a query the central sent is answered
//!    as fast as the link allows;
//! 2. the oldest product notification queued by [`crate::gatt::notify`]; and
//! 3. the node-status report, which is periodic background state.
//!
//! The radio calls the poll in a `while is_add_packet_buf_ready()` loop for
//! every connection event, so several packets may go per event. The order is
//! what bounds product latency: a product notification only waits behind pending
//! query replies and cannot be starved by a continuous stream of node reports.
//!
//! The status-read window state ([`SLAVE_READ_STATUS_BUSY`], unicast mode, tick
//! counter, notification mask index and busy timestamp) lives here because it is
//! response policy, not RF timing. The radio keeps only its slot timing: it asks
//! through the coexistence hooks and transports whatever packet comes back.
//!
//! # Product replies
//!
//! A product fills [`MeshResponse`] and never writes a frame. [`build_product_reply`]
//! stamps the same envelope the legacy `GET_STATUS` answer always had: the
//! requester as destination, this node as source, the request's vendor id at
//! `val[1..3]`, the reply opcode (at most `0x3f`) in the low six bits of
//! `val[0]`, the response indicator at `val[15]`, the payload from `val[3]`, and
//! the request sequence number. The honest payload limit is 8 bytes for every
//! origin: the RF envelope occupies `val[13..18]` and a bridged reply also loses
//! two bytes to [`add_status`]. An opcode from the platform's reserved namespace
//! is refused outright.
//!
//! # Bridged product replies
//!
//! A product request that arrives over the GATT SPP bridge is forwarded to the
//! mesh, and its answer comes back as an ordinary auxiliary RF frame from this
//! node or from a peer. The platform remembers one awaited sequence
//! ([`await_bridged_reply`]) and delivers matching replies into the status
//! window ([`deliver_bridged_status`]) for the phone to drain.
//!
//! Three limits of that single slot are deliberate:
//!
//! * only one sequence is awaited at a time, so a second bridged request
//!   replaces the first;
//! * a reply that arrives while a status read is running shares the read's
//!   window, which is never restarted: a reply from a node that already
//!   answered the read is therefore de-duplicated away;
//! * a window re-armed after [`read_status_stop`] accepts a relayed copy of an
//!   already-delivered reply a second time.

use core::cmp::min;
use core::sync::atomic::{AtomicBool, AtomicU32, AtomicU8, Ordering};

use mesh_protocol::legacy::platform::is_reserved_mesh_op;
use mesh_protocol::packet_types::{
    Packet, PacketAttCmd, PacketAttData, PacketAttValue, PacketL2capHead,
};
use mesh_protocol::platform::{
    INTERNAL_PAR_PACKET_FORMAT_MODE, INTERNAL_PAR_STATUS_DATA, MESH_NODE_ST_VAL_LEN,
    MESH_PAR_STATUS_TICK, PACKET_FORMAT_STANDARD_PARAMS, PKT_ATT_DATA_STATUS_DATA,
    PKT_ATT_DATA_STATUS_PARAM, PKT_VAL_MAC_APP_RELAY_TIMING, PKT_VAL_MAC_APP_RESPONSE_TYPE,
    SLAVE_READ_STATUS_BUSY_TIMEOUT,
};
use tlsr8266_hal::common::sync::{CriticalSectionMutex, SimplifyLS};
use tlsr8266_hal::mcu::clock::{clock_time, CLOCK_SYS_CLOCK_1US};
use tlsr8266_radio::{radio_config, AttTxPacket};

use crate::api::{MeshResponse, Product};
use crate::mesh::addressing::device_address;
use crate::mesh::codec::{self, response_indicator, response_type, PKT_COMMAND, PKT_RESPONSE};
use crate::mesh::node;
use crate::mesh::queues::enqueue_mesh_tx;
use crate::window;
use crate::window::StatusEnqueueOutcome;

/// Response opcode of a status read, i.e. `codec::legacy::CMD_READ_STATUS`.
///
/// The codec keeps its opcode table private, so the one value this module needs
/// to special-case is repeated here as a numeric legacy constant. The codec
/// tests pin the same value to the protocol crate.
const CMD_READ_STATUS: u8 = 0x1a;

/// The reply-type marker the protocol sets on the first command byte.
const RESPONSE_MARKER: u8 = 0xc0;

/// Mesh transmit flag the sender sets so a packet leaves the RF FIFO.
const MESH_TX_FLAG: u8 = 0x80;

/// Status indicating the slave is busy reading mesh node state.
///
/// Holds the response opcode being waited for (`0` = idle), so an arriving
/// response can be matched against it. Crate-private: the router, in this same
/// crate, reads it to decide whether a frame belongs to the status window.
pub(crate) static SLAVE_READ_STATUS_BUSY: AtomicU8 = AtomicU8::new(0);

/// Whether the pending status read was addressed to this device alone.
pub(crate) static DEVICE_STATUS_READ_UNICAST_MODE: AtomicBool = AtomicBool::new(false);

/// Status tick counter written into a status request's `val[3]` (`0`..`255`).
pub(crate) static DEVICE_STATUS_TICK_COUNTER: AtomicU8 = AtomicU8::new(0);

/// Round-robin cursor into the five-slot notification mask.
pub(crate) static NOTIFICATION_REQUEST_MASK_INDEX: AtomicU8 = AtomicU8::new(0);

/// Tick at which the current status read started, for timeout supervision.
pub(crate) static DEVICE_STATUS_READ_BUSY_TIMESTAMP: AtomicU32 = AtomicU32::new(0);

/// Bridge-command countdown, mirroring the radio's `SLAVE_DATA_VALID`.
///
/// `0` means no command is pending. A non-zero value is decremented once per
/// bridge slot; while the countdown is above `1` and no status read is in
/// progress the pending command is queued on the mesh transmit queue.
pub(crate) static BRIDGE_DATA_VALID: AtomicU32 = AtomicU32::new(0);

/// Sequence number of the status request this node is answering.
///
/// The status window compares an arriving response against it, exactly like the
/// radio's `STATUS_MESSAGE_SEQUENCE_NUMBER`.
pub(crate) static STATUS_MESSAGE_SEQUENCE_NUMBER: CriticalSectionMutex<[u8; 3]> =
    CriticalSectionMutex::new([0; 3]);

/// Sequence number and receipt tick of the bridged product request whose reply
/// the phone is waiting for. `None` when no bridged product request is awaited.
static AWAITED_BRIDGED_SEQUENCE: CriticalSectionMutex<Option<([u8; 3], u32)>> =
    CriticalSectionMutex::new(None);

/// Whether the status window has been armed for the awaited bridged sequence.
static BRIDGED_WINDOW_ARMED: AtomicBool = AtomicBool::new(false);

/// Clear the status window's sequence number.
fn read_status_params_reset() {
    *STATUS_MESSAGE_SEQUENCE_NUMBER.lock() = [0; 3];
}

/// Open the platform status window and reset its sequence tracking.
///
/// Returns whether the window was opened; an OTA claim in progress rejects it.
pub fn read_status_par_init() -> bool {
    let started = window::start_status_window();
    read_status_params_reset();
    started
}

/// Abort a status read without touching the platform window lifecycle.
///
/// The OTA begin path calls this while it already holds the window transition
/// lock; normal disconnect and timeout paths use [`read_status_stop`], which
/// also stops the window.
pub fn read_status_abort() {
    SLAVE_READ_STATUS_BUSY.set(0);
    DEVICE_STATUS_READ_UNICAST_MODE.set(false);
    BRIDGE_DATA_VALID.set(0);
    // An aborted read also stops arming the bridged-reply window; the next
    // awaited bridged sequence opens it again. Every stop path goes through
    // here, so a disconnect, timeout, OTA start or claim failure all clear it.
    BRIDGED_WINDOW_ARMED.set(false);
    read_status_params_reset();
}

/// Terminate a status read and stop the platform status window.
pub fn read_status_stop() {
    read_status_abort();
    window::stop_status_window();
    // Kept explicit for callers and tests that reset sequence state separately
    // from the radio-only abort path.
    read_status_params_reset();
}

/// Record the bridged product request whose reply the phone is waiting for.
///
/// A bridged product request is forwarded to the mesh and answered later by this
/// node or by a peer; the answer arrives as an ordinary auxiliary RF frame that
/// carries the request's sequence number. One sequence is awaited at a time: a
/// second request replaces the first, so a stale reply for the previous request
/// is no longer recognised.
pub fn await_bridged_reply(sno: [u8; 3], tick: u32) {
    *AWAITED_BRIDGED_SEQUENCE.lock() = Some((sno, tick));
    // A new request starts a new reply window: the first reply must arm it.
    BRIDGED_WINDOW_ARMED.set(false);
}

/// Stop awaiting a bridged product reply.
///
/// Called when the BLE link goes away: the phone that asked is gone, so a late
/// reply must not open or feed a status window for the next central.
pub fn clear_awaited_bridged_reply() {
    *AWAITED_BRIDGED_SEQUENCE.lock() = None;
    BRIDGED_WINDOW_ARMED.set(false);
}

/// Whether `packet` answers the awaited bridged product request.
///
/// The sequence number must match the awaited one and the request must be
/// younger than the status read's own busy timeout, so a reply that arrives long
/// after its request cannot be attributed to it.
pub fn is_awaited_bridged_reply(packet: &Packet) -> bool {
    let awaited = *AWAITED_BRIDGED_SEQUENCE.lock();
    let Some((sno, tick)) = awaited else {
        return false;
    };
    packet.att_cmd().value.sno == sno
        && clock_time().wrapping_sub(tick)
            <= SLAVE_READ_STATUS_BUSY_TIMEOUT * CLOCK_SYS_CLOCK_1US * 1000
}

/// Deliver one bridged product reply (local or peer) into the status window.
///
/// Arms the window once per awaited sequence: the first reply opens the status
/// window unless a status read is already running. A running read is never
/// restarted, so the answers it already queued survive. Later replies for the
/// same sequence land in the open window, where the window's source
/// de-duplication decides whether each one is new or a repeat.
pub fn deliver_bridged_status(packet: &Packet) {
    if !BRIDGED_WINDOW_ARMED.load(Ordering::Relaxed) {
        if SLAVE_READ_STATUS_BUSY.get() == 0 {
            let _ = window::start_status_window();
        }
        BRIDGED_WINDOW_ARMED.set(true);
    }
    add_status(packet);
}

/// Abort an in-flight status read only when one is running.
///
/// This is the OTA start seam: beginning an OTA claim must clear a pending
/// status read (and any bridge countdown it owns) without disturbing an idle
/// window. The platform window lifecycle itself stays with
/// [`window::begin_ota`], which holds the transition lock across the claim.
pub fn abort_read_status_if_busy() {
    if SLAVE_READ_STATUS_BUSY.get() != 0 {
        read_status_abort();
    }
}

/// Arm the status read for one received request.
///
/// Records the start tick, maps the request opcode to the response opcode being
/// awaited, selects unicast or broadcast mode, clears the per-response fields and
/// opens the platform window. The request packet is the one being prepared for
/// transmission, so this mutates its parameters in place.
pub fn read_status_start(pkt: &mut Packet) {
    DEVICE_STATUS_READ_BUSY_TIMESTAMP.set(clock_time());

    let opcode = pkt.att_cmd().value.val[0] & 0x3f;
    let params = &pkt.att_cmd().value.val[3..13];
    SLAVE_READ_STATUS_BUSY.set(response_type(opcode, params));

    let is_unicast = (pkt.att_cmd().value.dst[1] & MESH_TX_FLAG) == 0;
    DEVICE_STATUS_READ_UNICAST_MODE.set(is_unicast);

    if is_unicast {
        pkt.att_cmd_mut().value.val[8..12].fill(0);
        pkt.att_cmd_mut().value.val[12] = 1;
    } else {
        pkt.att_cmd_mut().value.val[12] = 0;
    }

    if opcode == CMD_READ_STATUS {
        pkt.att_cmd_mut().value.val[4..12].fill(0);
        pkt.att_cmd_mut().value.val[3] = DEVICE_STATUS_TICK_COUNTER.get();
    }

    if !read_status_par_init() {
        read_status_abort();
    }
    NOTIFICATION_REQUEST_MASK_INDEX.set(0);
}

/// Track one response source in the five-slot notification mask.
///
/// The mask is carried in the platform command slot ([`PKT_COMMAND`]), the same
/// place the radio kept it in `PKT_LIGHT_DATA`. A request is only tracked while
/// a status read is active, and only for a source other than this device unless
/// the busy opcode is the `0x21` special case.
pub fn notify_req_mask(adr: u8) {
    let status_busy = SLAVE_READ_STATUS_BUSY.get();
    let device_addr = device_address() as u8;

    let should_process = status_busy != 0 && (device_addr != adr || status_busy == 0x21);
    if !should_process {
        return;
    }

    if DEVICE_STATUS_READ_UNICAST_MODE.get() {
        // A directed read answers from this node alone: drop any pending bridge
        // command so the next slot refreshes it.
        BRIDGE_DATA_VALID.set(0);
        return;
    }

    {
        let pkt = PKT_COMMAND.lock();
        if pkt.att_cmd().value.val[8..0xd].contains(&adr) {
            return;
        }
    }

    let mask_index = (NOTIFICATION_REQUEST_MASK_INDEX.get() + 8) as usize;
    PKT_COMMAND.lock().att_cmd_mut().value.val[mask_index] = adr;
    NOTIFICATION_REQUEST_MASK_INDEX.set((NOTIFICATION_REQUEST_MASK_INDEX.get() + 1) % 5);
}

/// Format one mesh status response as the BLE notification a central expects and
/// add it to the platform status window.
///
/// The wire bytes are the historical ones: a `0x1d`/`0x12` ATT write carrying the
/// response sequence number, this node's address, the response opcode, its vendor
/// id and up to ten parameter bytes. The status tick and data are copied only in
/// the standard format mode; otherwise both bytes are `0xff`.
pub fn add_status(packet: &Packet) {
    let source_address = packet.mesh().src_adr as u8;

    let mut formatted = Packet {
        att_data: PacketAttData::default(),
    };

    formatted.head_mut().dma_len = 0x1d;
    formatted.head_mut()._type = 2;
    formatted.head_mut().rf_len = 0x1b;
    formatted.head_mut().l2cap_len = 0x17;
    formatted.head_mut().chan_id = 4;

    formatted.att_data_mut().att = 0x1b;
    formatted.att_data_mut().hl = 0x12;

    formatted.att_data_mut().dat[0..3].copy_from_slice(&packet.mesh().sno);
    let dst_bytes = packet.mesh().dst_adr.to_le_bytes();
    formatted.att_data_mut().dat[3..5].copy_from_slice(&dst_bytes);
    let src_bytes = packet.mesh().src_adr.to_le_bytes();
    formatted.att_data_mut().dat[5..7].copy_from_slice(&src_bytes);

    let val = &packet.att_cmd().value.val;
    formatted.att_data_mut().dat[7] = val[0];
    formatted.att_data_mut().dat[8..10].copy_from_slice(&val[1..3]);
    formatted.att_data_mut().dat[10..20].copy_from_slice(&val[3..13]);

    let format_mode = packet.mesh().internal_par1[INTERNAL_PAR_PACKET_FORMAT_MODE];
    if format_mode == PACKET_FORMAT_STANDARD_PARAMS {
        formatted.att_data_mut().dat[PKT_ATT_DATA_STATUS_PARAM] =
            packet.mesh().par[MESH_PAR_STATUS_TICK];
        formatted.att_data_mut().dat[PKT_ATT_DATA_STATUS_DATA] =
            packet.mesh().internal_par1[INTERNAL_PAR_STATUS_DATA];
    } else {
        formatted.att_data_mut().dat[PKT_ATT_DATA_STATUS_PARAM..=PKT_ATT_DATA_STATUS_DATA]
            .fill(0xff);
    }

    // The historical layout puts the source address in `dat[3..5]`, overwriting
    // the destination bytes copied above.
    formatted.att_data_mut().dat[3] = packet.mesh().src_adr as u8;
    formatted.att_data_mut().dat[4] = (packet.mesh().src_adr >> 8) as u8;

    match window::enqueue_status_response(source_address, &formatted) {
        StatusEnqueueOutcome::Added | StatusEnqueueOutcome::Duplicate => {
            notify_req_mask(source_address);
        }
        StatusEnqueueOutcome::Rejected => {}
    }
}

/// Advance the bridge-command countdown and queue the pending command.
///
/// `bridge_cmd_time` is the tick at which the bridge received the command; the
/// queue delay grows with the elapsed processing time so a busy node does not
/// flood the mesh with an immediate relay:
///
/// ```text
/// relay_time = min(((now - bridge_cmd_time) / 1us + 500) >> 10, 0xff)
/// ```
///
/// The countdown step matches the legacy state machine exactly: decrement once
/// per slot, do nothing on the step that reaches zero, and queue while the
/// remaining count is above one and no status read is in progress.
pub fn app_bridge_cmd_handle(bridge_cmd_time: u32) {
    let mut pkt = PKT_COMMAND.lock();

    if BRIDGE_DATA_VALID.get() != 0 {
        BRIDGE_DATA_VALID.dec();

        if BRIDGE_DATA_VALID.get() == 0 {
            // Final countdown step: nothing is transmitted.
        } else if SLAVE_READ_STATUS_BUSY.get() == 0 {
            pkt.head_mut()._type |= MESH_TX_FLAG;

            if codec::rf_link_is_notify_req(pkt.att_cmd().value.val[0] & 0x3f) {
                let relay_time = min(
                    (((clock_time() - bridge_cmd_time) / CLOCK_SYS_CLOCK_1US) + 500) >> 10,
                    0xff,
                );
                pkt.att_cmd_mut().value.val[PKT_VAL_MAC_APP_RELAY_TIMING] = relay_time as u8;
            }

            enqueue_mesh_tx(&pkt, 0, 0);
        }
    }
}

/// The platform half of the radio's bridge slot.
///
/// The radio keeps the RF reconfiguration, the 100 µs settle and the online
/// status cadence; it hands the stored bridge-command timestamp here, and this
/// only advances the platform countdown. `P` keeps the hook uniformly
/// monomorphized with the coexistence adapter; no product code runs.
#[allow(clippy::extra_unused_type_parameters)] // product seam; callers stay generic
pub fn service_bridge<P: Product>(tick: u32) {
    app_bridge_cmd_handle(tick);
}

/// The next notification the central owes, if any.
///
/// One packet is returned per call, picked in this order:
///
/// 1. one queued status-window response, whose slot is released;
/// 2. the oldest product notification from [`crate::gatt::notify`]; and
/// 3. one BLE node-status report built from the pending table changes: the same
///    `0x1d`/`0x12` notification with the `0xdc` report marker, the configured
///    vendor id and up to two record bytes.
///
/// A product notification therefore waits behind pending query replies and
/// cannot be starved by continuous node reports.
#[allow(clippy::extra_unused_type_parameters)] // product seam; callers stay generic
pub fn poll_status_notification<P: Product>() -> Option<AttTxPacket> {
    if let Some(packet) = window::peek_status_response() {
        window::advance_status_response();
        return Some(AttTxPacket { packet });
    }

    if let Some(packet) = crate::gatt::take_pending_notification() {
        return Some(AttTxPacket { packet });
    }

    let mut data = [0u8; 20];
    let count = node::report_status(&mut data, 10 / MESH_NODE_ST_VAL_LEN);
    if count == 0 {
        return None;
    }

    let vendor_id = radio_config().vendor_id;
    let mut pkt = Packet {
        att_cmd: PacketAttCmd {
            head: PacketL2capHead {
                dma_len: 0x1d,
                _type: 2,
                rf_len: 0x1b,
                l2cap_len: 0x17,
                chan_id: 4,
            },
            opcode: 0x1b,
            handle: 0x12,
            handle1: 0,
            value: PacketAttValue {
                sno: [0; 3],
                src: [0; 2],
                dst: [0; 2],
                val: [0; 23],
            },
        },
    };
    pkt.att_cmd_mut().value.val[0] = 0xdc;
    pkt.att_cmd_mut().value.val[1] = vendor_id as u8;
    pkt.att_cmd_mut().value.val[2] = (vendor_id >> 8) as u8;
    pkt.att_cmd_mut().value.val[3..].copy_from_slice(&data);

    Some(AttTxPacket { packet: pkt })
}

/// Envelope one product reply into the historical response frame.
///
/// The product supplies only the reply opcode and payload bytes; everything else
/// is stamped here: the request sequence number, the requester as destination,
/// this node as source, the request vendor id and the response indicator.
///
/// Returns `None` for no reply (`len == 0`), a reply longer than the honest
/// 8-byte limit (the RF envelope occupies `val[13..18]` and a bridged reply also
/// loses two bytes to [`add_status`]), a reply opcode above `0x3f` (it would
/// overwrite the command-length marker in `val[0]`), or a reply opcode from the
/// platform's reserved namespace (`mesh_protocol::legacy::platform::
/// is_reserved_mesh_op`): those opcodes belong to the platform and are never a
/// product reply.
pub fn build_product_reply(request: &PacketAttValue, response: &MeshResponse) -> Option<Packet> {
    let payload_len = usize::from(response.len);
    if payload_len == 0 || payload_len > 8 || response.op > 0x3f || is_reserved_mesh_op(response.op)
    {
        return None;
    }

    let op = request.val[0] & 0x3f;
    let address = device_address();

    let mut pkt = PKT_RESPONSE.lock();
    {
        let value = &mut pkt.att_cmd_mut().value;
        value.sno = request.sno;
        value.dst = request.src;
        value.src = address.to_le_bytes();
        value.val[0] = response.op | RESPONSE_MARKER;
        value.val[1..3].copy_from_slice(&request.val[1..3]);
        // Zero the whole parameter region first, then lay the payload over its
        // leading bytes, then stamp the indicator last so it always wins.
        value.val[3..13].fill(0);
        value.val[3..3 + payload_len].copy_from_slice(&response.payload[..payload_len]);
        value.val[PKT_VAL_MAC_APP_RESPONSE_TYPE] = response_indicator(op, &request.val[3..13]);
    }
    pkt.head_mut()._type |= MESH_TX_FLAG;

    Some(*pkt)
}

/// Envelope and queue one product reply with the request's retry budget.
///
/// The router calls this form when the request asked for retransmissions; the
/// reply inherits the same count.
pub fn enqueue_product_reply_with_retry(
    request: &PacketAttValue,
    retransmit: u8,
    response: &MeshResponse,
) -> bool {
    let Some(pkt) = build_product_reply(request, response) else {
        return false;
    };
    enqueue_mesh_tx(&pkt, 0, retransmit)
}

/// Stop a status read whose window has run past the radio's busy timeout.
///
/// The radio owns the supervision cadence and hands the current tick here; the
/// platform owns the busy timestamp and the response state.
pub fn on_status_timeout(now_tick: u32) {
    if SLAVE_READ_STATUS_BUSY.get() != 0
        && SLAVE_READ_STATUS_BUSY_TIMEOUT * CLOCK_SYS_CLOCK_1US * 1000
            < now_tick.wrapping_sub(DEVICE_STATUS_READ_BUSY_TIMESTAMP.get())
    {
        read_status_stop();
    }
}

/// Restore every response static to its power-on state.
///
/// Host tests share one process, so the status window, the countdown and the
/// sequence tracking would otherwise leak between tests. Gated on `target_os`,
/// not `test`, because the firmware crate compiles this crate as a dependency.
#[cfg(not(target_os = "none"))]
#[doc(hidden)]
#[cfg_attr(not(test), allow(dead_code))] // host-test seam: only host tests call it
pub fn reset_for_test() {
    SLAVE_READ_STATUS_BUSY.set(0);
    DEVICE_STATUS_READ_UNICAST_MODE.set(false);
    DEVICE_STATUS_TICK_COUNTER.set(0);
    NOTIFICATION_REQUEST_MASK_INDEX.set(0);
    DEVICE_STATUS_READ_BUSY_TIMESTAMP.set(0);
    BRIDGE_DATA_VALID.set(0);
    STATUS_MESSAGE_SEQUENCE_NUMBER.lock().fill(0);
    *AWAITED_BRIDGED_SEQUENCE.lock() = None;
    BRIDGED_WINDOW_ARMED.set(false);
    {
        let mut pkt = PKT_COMMAND.lock();
        pkt.head_mut()._type = 0;
        pkt.att_cmd_mut().value.val.fill(0);
    }
    PKT_RESPONSE.lock().att_cmd_mut().value.val.fill(0);
}

#[cfg(test)]
mod tests;
