//! Host observations emitted by the platform mesh.
//!
//! Two kinds of frame leave for the UART host from here:
//!
//! * `UartMsg::NodeStatus` — the host tooling watches node liveness and on/off
//!   state: byte 2 is the message tag and every 3 bytes after it are one
//!   `[node_id, online, on_off]` observation;
//! * `UartMsg::MeshMessage` — a raw accepted mesh frame, so the host sees the
//!   traffic this device relayed or consumed.
//!
//! Both wire layouts are contracts with the host daemon and do not change here.
//! Transport is not this module's business: frames go onto the radio's UART
//! transmit channel, which a task drains. Reporting is opt-in, so a device with
//! no host attached produces no frames.
//!
//! Raw-frame reporting used to live on the product contract
//! (`Product::on_mesh_observed`) because the UART bridge sat above the mesh.
//! The observation is a platform concern, not product policy, so it lives here
//! and the product never sees a raw packet.

use core::sync::atomic::{AtomicBool, Ordering};

use heapless::Deque;
use mesh_protocol::packet_types::{AppCmdValue, Packet};
use mesh_protocol::uart::{UartData, UartMsg, UART_DATA_LEN};
use tlsr8266_hal::common::sync::CriticalSectionMutex;

use crate::mesh::addressing;

/// Observations that fit in one frame: `floor((UART_DATA_LEN - 3) / 3)` = 13.
pub const ENTRIES_PER_FRAME: usize = 13;

/// Whether node observations are currently forwarded to the UART host.
static ENABLED: AtomicBool = AtomicBool::new(false);

/// Whether a host has spoken on UART yet.
///
/// The UART transport owns the transitions; the observation path only reads it,
/// so a headless light never pays for host relay.
static HOST_STARTED: AtomicBool = AtomicBool::new(false);

/// Byte offset of the UART message-type tag.
const MSG_TYPE_INDEX: usize = 2;
/// Byte offset where the relayed `AppCmdValue` starts.
const VALUE_INDEX: usize = 3;
/// `AppCmdValue` wire size, asserted below.
const APP_VALUE_LEN: usize = 20;
const _: () = assert!(core::mem::size_of::<AppCmdValue>() == APP_VALUE_LEN);

/// Offsets of the `AppCmdValue` fields inside a relayed UART frame.
const VALUE_SNO: usize = VALUE_INDEX;
const VALUE_SRC: usize = VALUE_INDEX + 3;
const VALUE_DST: usize = VALUE_INDEX + 5;
const VALUE_OP: usize = VALUE_INDEX + 7;
const VALUE_VENDOR: usize = VALUE_INDEX + 8;
const VALUE_PAR: usize = VALUE_INDEX + 10;

/// `dst`..`par` span of `AppCmdValue`, the echo fingerprint.
const FINGERPRINT_LEN: usize = APP_VALUE_LEN - 5;
/// A frame fingerprint: `dst(2) + op(1) + vendor_id(2) + par(10)`.
type Fingerprint = [u8; FINGERPRINT_LEN];

/// Fingerprints of the frames this device has already handled, so a mesh echo
/// of a frame the host already saw is not forwarded a second time.
static SENT_FINGERPRINTS: CriticalSectionMutex<Deque<Fingerprint, 12>> =
    CriticalSectionMutex::new(Deque::new());

/// Enable or disable node observation frames.
pub fn set_enabled(enabled: bool) {
    ENABLED.store(enabled, Ordering::Relaxed);
}

/// Whether node observation frames are currently enabled.
pub fn enabled() -> bool {
    ENABLED.load(Ordering::Relaxed)
}

/// Set whether the UART transport has a host attached.
pub fn set_host_started(started: bool) {
    HOST_STARTED.store(started, Ordering::Relaxed);
}

/// Whether the UART transport has a host attached.
pub fn host_started() -> bool {
    HOST_STARTED.load(Ordering::Relaxed)
}

/// Remember a fingerprint whose frame the host has already been told about.
///
/// The UART transport mirrors every fingerprint it records here, so a frame the
/// device itself sent is not relayed back to the host as an observation. The
/// table is a 12-entry FIFO: the oldest entry is dropped when it is full.
pub fn record_sent_fingerprint(fingerprint: &Fingerprint) {
    let mut sent = SENT_FINGERPRINTS.lock();
    if sent.is_full() {
        sent.pop_front();
    }

    let push_result = sent.push_back(*fingerprint);
    debug_assert!(push_result.is_ok());
    let _ = push_result;
}

/// The `dst`..`par` span of one `AppCmdValue`, built field by field.
///
/// This is the byte-identical span the pre-split UART bridge took with a raw
/// pointer view; copying the fields keeps it safe and free of alignment
/// concerns (`AppCmdValue` is `repr(C, packed)`).
fn fingerprint_of(value: &AppCmdValue) -> Fingerprint {
    let mut out = [0u8; FINGERPRINT_LEN];
    out[0..2].copy_from_slice(&value.dst.to_le_bytes());
    out[2] = value.op;
    out[3..5].copy_from_slice(&value.vendor_id.to_le_bytes());
    out[5..].copy_from_slice(&value.par);
    out
}

/// Whether this fingerprint was already recorded as handled.
fn already_sent(fingerprint: &Fingerprint) -> bool {
    SENT_FINGERPRINTS
        .lock()
        .iter()
        .any(|sent| sent == fingerprint)
}

/// Forward one accepted mesh frame to the host as a `UartMsg::MeshMessage`.
///
/// The host already knows what this device sent, so a unicast frame of ours is
/// skipped; a frame whose fingerprint was already recorded (a mesh echo of a
/// host command, or a repeat) is skipped too. Nothing is sent before a host has
/// spoken on UART. The wire bytes are the `AppCmdValue` at offset 3, exactly as
/// the pre-split bridge laid them out.
pub fn observe_frame(pkt: &Packet) {
    let value = &pkt.ll_app().value;
    let own = addressing::device_address();

    if !host_started() || (value.src == own && value.dst != own) {
        return;
    }

    let fingerprint = fingerprint_of(value);
    if already_sent(&fingerprint) {
        return;
    }

    let mut msg = UartData {
        len: UART_DATA_LEN as u32,
        data: [0; UART_DATA_LEN],
    };
    msg.data[MSG_TYPE_INDEX] = u8::from(UartMsg::MeshMessage);
    msg.data[VALUE_SNO..VALUE_SNO + 3].copy_from_slice(&value.sno);
    msg.data[VALUE_SRC..VALUE_SRC + 2].copy_from_slice(&value.src.to_le_bytes());
    msg.data[VALUE_DST..VALUE_DST + 2].copy_from_slice(&value.dst.to_le_bytes());
    msg.data[VALUE_OP] = value.op;
    msg.data[VALUE_VENDOR..VALUE_VENDOR + 2].copy_from_slice(&value.vendor_id.to_le_bytes());
    msg.data[VALUE_PAR..VALUE_PAR + 10].copy_from_slice(&value.par);

    let _ = tlsr8266_radio::queues::enqueue_uart_tx(&msg);
}

/// Restore this module's statics to their power-on values.
#[cfg(not(target_os = "none"))]
pub fn reset_for_test() {
    set_enabled(false);
    set_host_started(false);
    SENT_FINGERPRINTS.lock().clear();
}

/// Send node status changes as `UartMsg::NodeStatus` frames.
///
/// Each entry is `(node_id, online, on_off)`, `online` and `on_off` being
/// already-resolved 0/1 bytes. Up to [`ENTRIES_PER_FRAME`] entries travel per
/// frame; the rest are split into further frames in table order. Nothing is
/// sent when the list is empty or reporting is disabled, and a full UART queue
/// drops the frame (counted by the queue owner) rather than blocking.
pub fn send_node_changes(entries: &[(u8, u8, u8)]) {
    if entries.is_empty() || !enabled() {
        return;
    }

    for chunk in entries.chunks(ENTRIES_PER_FRAME) {
        let mut uart_msg = UartData {
            len: UART_DATA_LEN as u32,
            data: [0; UART_DATA_LEN],
        };
        uart_msg.data[2] = UartMsg::NodeStatus as u8;
        for (i, &(node_id, online, on_off)) in chunk.iter().enumerate() {
            uart_msg.data[3 + i * 3] = node_id;
            uart_msg.data[3 + i * 3 + 1] = online;
            uart_msg.data[3 + i * 3 + 2] = on_off;
        }
        let _ = tlsr8266_radio::queues::enqueue_uart_tx(&uart_msg);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use mesh_protocol::packet_types::{PacketL2capHead, PacketLlApp};
    use tlsr8266_radio::queues::UART_TX_CHANNEL;

    include!(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../../tests/fixtures/rust_parser.rs"
    ));

    /// The process-wide UART channel and this module's statics survive between
    /// tests.
    fn reset_uart() {
        tlsr8266_radio::queues::reset_for_test();
        reset_for_test();
        addressing::set_device_address(0);
    }

    /// A packet whose `AppCmdValue` carries every field distinctly.
    fn create_test_packet(
        sno: [u8; 3],
        src: u16,
        dst: u16,
        op: u8,
        vendor_id: u16,
        par: [u8; 10],
    ) -> Packet {
        Packet {
            ll_app: PacketLlApp {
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
                value: AppCmdValue {
                    sno,
                    src,
                    dst,
                    op,
                    vendor_id,
                    par,
                },
                rsv: [0; 10],
            },
        }
    }

    #[test]
    fn test_empty_list_sends_nothing() {
        reset_uart();
        set_enabled(true);

        send_node_changes(&[]);

        assert_eq!(UART_TX_CHANNEL.len(), 0);
    }

    #[test]
    fn test_disabled_sends_nothing() {
        reset_uart();
        set_enabled(false);

        send_node_changes(&[(0x20, 1, 1)]);

        assert_eq!(UART_TX_CHANNEL.len(), 0);
    }

    #[test]
    fn test_enabled_flag_round_trips() {
        reset_uart();

        assert!(!enabled());
        set_enabled(true);
        assert!(enabled());
        set_enabled(false);
        assert!(!enabled());
    }

    /// `data[2]` is the NodeStatus tag and the entries start at `data[3]` with
    /// three bytes each.
    #[test]
    fn test_frame_offsets() {
        reset_uart();
        set_enabled(true);

        send_node_changes(&[(0x10, 1, 1), (0x20, 1, 0), (0x30, 0, 1)]);

        assert_eq!(UART_TX_CHANNEL.len(), 1);
        let msg = UART_TX_CHANNEL.try_receive().expect("NodeStatus frame");
        assert_eq!(msg.len as usize, UART_DATA_LEN);
        assert_eq!(msg.data[2], UartMsg::NodeStatus as u8);
        assert_eq!(&msg.data[3..12], &[0x10, 1, 1, 0x20, 1, 0, 0x30, 0, 1]);
        assert_eq!(msg.data[0], 0, "bytes before the tag stay zero");
        assert_eq!(msg.data[12], 0, "bytes after the entries stay zero");
    }

    /// Fourteen entries need two frames: 13 then 1.
    #[test]
    fn test_chunks_over_thirteen_entries() {
        reset_uart();
        set_enabled(true);

        let entries: [(u8, u8, u8); 14] = core::array::from_fn(|i| (i as u8 + 1, 1, 0));
        send_node_changes(&entries);

        assert_eq!(UART_TX_CHANNEL.len(), 2);
        let first = UART_TX_CHANNEL.try_receive().expect("first frame");
        let second = UART_TX_CHANNEL.try_receive().expect("second frame");
        assert_eq!(first.data[3], 1);
        assert_eq!(first.data[3 + 12 * 3], 13);
        assert_eq!(second.data[3], 14);
        assert_eq!(second.data[3 + 3], 0, "second frame has one entry");
    }

    /// The frame geometry and the `par[0] != 0` on/off projection are pinned by
    /// the shared host fixture.
    #[test]
    fn test_frame_matches_the_uart_fixture() {
        let mut fixture = parse_fixture(include_str!(concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/../../../tests/fixtures/mesh_uart_compat.txt"
        )))
        .expect("mesh fixture must parse");

        assert_eq!(
            fixture.u8("uart.node_status_entry_len").unwrap(),
            3,
            "entry width"
        );
        assert_eq!(
            fixture.u8("uart.node_status_max_entries").unwrap() as usize,
            ENTRIES_PER_FRAME
        );
        assert_eq!(
            fixture.u8("uart.packet_length").unwrap() as usize,
            UART_DATA_LEN
        );

        let off = fixture.u8("uart.node_status.off_value").unwrap();
        let on = fixture.u8("uart.node_status.on_value").unwrap();
        let cases = [([0u8; 2], off), ([1, 0], on), ([0xff, 0], on)];

        reset_uart();
        set_enabled(true);
        let entries = [
            (0x20, 1, cases[0].1),
            (0x21, 1, cases[1].1),
            (0x22, 1, cases[2].1),
        ];
        send_node_changes(entries.as_slice());

        assert_eq!(UART_TX_CHANNEL.len(), 1);
        let msg = UART_TX_CHANNEL.try_receive().expect("NodeStatus frame");
        assert_eq!(msg.data[2], fixture.u8("uart.op.node_status").unwrap());
        assert_eq!(msg.len as u8, fixture.u8("uart.packet_length").unwrap());
        assert_eq!(&msg.data[3..12], &[0x20, 1, off, 0x21, 1, on, 0x22, 1, on]);

        let par_zero = cases[0].0;
        let par_on = cases[1].0;
        assert_eq!(u8::from(par_zero[0] != 0), off);
        assert_eq!(u8::from(par_on[0] != 0), on);
    }

    // --- raw mesh frame relay ----------------------------------------------

    /// Without a host, an accepted frame is not relayed.
    #[test]
    fn test_observe_frame_not_started() {
        reset_uart();

        let packet = create_test_packet([1, 2, 3], 0x1234, 0x5678, 0x01, 0xABCD, [0; 10]);

        observe_frame(&packet);

        assert_eq!(UART_TX_CHANNEL.len(), 0);
    }

    /// A unicast frame this device sent is not relayed back to its own host.
    #[test]
    fn test_observe_frame_from_our_device() {
        reset_uart();
        addressing::set_device_address(0x1234);
        set_host_started(true);

        let packet = create_test_packet([1, 2, 3], 0x1234, 0x5678, 0x01, 0xABCD, [0; 10]);

        observe_frame(&packet);

        assert_eq!(UART_TX_CHANNEL.len(), 0);
    }

    /// A frame whose `dst`..`par` span was already recorded is not relayed
    /// again (the host sent it, or the device already saw the echo).
    #[test]
    fn test_observe_frame_duplicate_message() {
        reset_uart();
        set_host_started(true);

        let packet = create_test_packet([1, 2, 3], 0x1234, 0x5678, 0x01, 0xABCD, [0; 10]);
        let mut expected = [0u8; FINGERPRINT_LEN];
        expected[0..2].copy_from_slice(&0x5678u16.to_le_bytes());
        expected[2] = 0x01;
        expected[3..5].copy_from_slice(&0xABCDu16.to_le_bytes());
        record_sent_fingerprint(&expected);

        observe_frame(&packet);

        assert_eq!(UART_TX_CHANNEL.len(), 0);
    }

    /// The fingerprint table is a 12-entry FIFO: the oldest entry leaves when
    /// a thirteenth is recorded.
    #[test]
    fn test_record_sent_fingerprint_evicts_the_oldest() {
        reset_uart();

        for i in 0..12u8 {
            record_sent_fingerprint(&[i; FINGERPRINT_LEN]);
        }
        record_sent_fingerprint(&[0xAA; FINGERPRINT_LEN]);

        let sent = SENT_FINGERPRINTS.lock();
        assert_eq!(sent.len(), 12);
        assert_eq!(sent.front(), Some(&[1u8; FINGERPRINT_LEN]));
        assert_eq!(sent.back(), Some(&[0xAA; FINGERPRINT_LEN]));
    }

    /// A new frame is relayed as a `MeshMessage` whose 20-byte `AppCmdValue`
    /// starts at offset 3.
    #[test]
    fn test_observe_frame_valid_message() {
        reset_uart();
        set_host_started(true);

        let packet = create_test_packet(
            [1, 2, 3],
            0x1234,
            0x5678,
            0x01,
            0xABCD,
            [0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0, 0, 0, 0, 0],
        );

        observe_frame(&packet);

        assert_eq!(UART_TX_CHANNEL.len(), 1);
        let sent = UART_TX_CHANNEL.try_receive().expect("MeshMessage frame");
        assert_eq!(sent.len as usize, UART_DATA_LEN);
        assert_eq!(sent.data[2], u8::from(UartMsg::MeshMessage));

        // sno (3), src (2), dst (2), op (1), vendor_id (2), par (10).
        assert_eq!(&sent.data[3..6], &[1, 2, 3]);
        assert_eq!(&sent.data[6..8], &0x1234u16.to_le_bytes());
        assert_eq!(&sent.data[8..10], &0x5678u16.to_le_bytes());
        assert_eq!(sent.data[10], 0x01);
        assert_eq!(&sent.data[11..13], &0xABCDu16.to_le_bytes());
        assert_eq!(
            &sent.data[13..23],
            &[0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0, 0, 0, 0, 0]
        );
        assert_eq!(sent.data[23], 0, "bytes after the value stay zero");
    }
}
