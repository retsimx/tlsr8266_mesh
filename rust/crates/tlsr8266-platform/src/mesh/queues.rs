//! The platform-owned mesh ingress and transmit queues.
//!
//! The RF IRQ and the GATT bridge submit validated frames here and the platform
//! runtime drains them; the mesh transmit task scans [`MESH_TX_QUEUE`] for the
//! earliest due packet. Moving the queues next to the policy that drains them
//! keeps the radio transport-only and leaves one eight-slot RX channel and one
//! eight-slot TX queue in the whole system.
//!
//! # Full-queue policy
//!
//! Every producer is a `try_` push: an interrupt must never block on a full
//! queue, so a rejected item is dropped and counted. The counters are polled by
//! the runtime, which logs the delta; this crate has no logging sink.

use core::sync::atomic::{AtomicU32, Ordering};

use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::channel::Channel;
use embassy_sync::signal::Signal;
use heapless::Vec;

use mesh_protocol::packet_types::Packet;
use mesh_protocol::platform::INTERNAL_PAR_RETRANSMIT_COUNT;
use tlsr8266_hal::common::sync::CriticalSectionMutex;
use tlsr8266_radio::coex::{FrameIngressTag, RadioFrame};

use crate::api::PlatformError;

/// Raw mutex backing the channel and the wake signal: masks interrupts for the
/// short, allocation-free critical sections inside `embassy-sync`.
type CsRawMutex = CriticalSectionRawMutex;

/// Number of frames the mesh RX channel can hold.
pub const MESH_RX_QUEUE_CAPACITY: usize = 8;
/// Number of packets the mesh TX queue can hold.
pub const MESH_TX_QUEUE_CAPACITY: usize = 8;

/// One queued mesh transmission.
///
/// `delay` is an absolute deadline in `clock_time64()` ticks, not a relative
/// offset: the TX task samples the clock once per scan and compares against it.
#[derive(Copy, Clone)]
pub struct SendPkt {
    pub delay: u64,
    pub pkt: Packet,
    pub send_count: u8,
}

/// Validated frames waiting for the mesh router.
pub(crate) static MESH_RX_CHANNEL: Channel<CsRawMutex, RadioFrame, MESH_RX_QUEUE_CAPACITY> =
    Channel::new();

/// Mesh packets waiting to be transmitted, scanned for the earliest due packet.
pub(crate) static MESH_TX_QUEUE: CriticalSectionMutex<Vec<SendPkt, MESH_TX_QUEUE_CAPACITY>> =
    CriticalSectionMutex::new(Vec::new());

/// Latched wake-up for the mesh TX task.
///
/// Signalled by [`enqueue_mesh_tx`] (and by the retransmit re-queue) so the TX
/// task rescans immediately instead of waiting for its deadline.
pub(crate) static MESH_TX_WAKE: Signal<CsRawMutex, ()> = Signal::new();

/// Mesh frames dropped because [`MESH_RX_CHANNEL`] was full.
static DROPPED_MESH_RX: AtomicU32 = AtomicU32::new(0);

/// Mesh packets dropped because [`MESH_TX_QUEUE`] was full.
static DROPPED_MESH_TX: AtomicU32 = AtomicU32::new(0);

/// Bump one drop counter by one.
///
/// `fetch_add` needs a 32-bit atomic read-modify-write, which the Cortex-M0 core
/// does not provide, so the update is a masked load-modify-store. Producers run
/// in both task and interrupt context. [`crate::uart::queues`] shares it: both
/// queues sit in this crate and drop for the same reason.
pub(crate) fn count_drop(counter: &AtomicU32) {
    critical_section::with(|_| {
        counter.store(
            counter.load(Ordering::Relaxed).wrapping_add(1),
            Ordering::Relaxed,
        );
    });
}

/// Submit one validated frame to the mesh router.
///
/// Returns `false` when the channel is full and the frame was dropped. Never
/// blocks and never holds the interrupt mask past the channel's own critical
/// section, so it is safe from an interrupt handler.
pub fn submit_frame(frame: RadioFrame) -> bool {
    if MESH_RX_CHANNEL.try_send(frame).is_ok() {
        true
    } else {
        count_drop(&DROPPED_MESH_RX);
        false
    }
}

/// Queue a mesh packet for transmission at `delay` (an absolute
/// `clock_time64()` tick) with `send_count` retransmissions remaining.
///
/// Returns `false` when the queue is full and the packet was dropped. On success
/// the TX task is woken; the wake is signalled after the queue guard is released
/// so no interrupt mask is held while touching the signal.
pub fn enqueue_mesh_tx(pkt: &Packet, delay: u64, send_count: u8) -> bool {
    let pushed = {
        let mut queue = MESH_TX_QUEUE.lock();
        queue
            .push(SendPkt {
                delay,
                pkt: *pkt,
                send_count,
            })
            .is_ok()
    };

    if pushed {
        MESH_TX_WAKE.signal(());
    } else {
        count_drop(&DROPPED_MESH_TX);
    }

    pushed
}

/// How many mesh frames have been dropped because the RX channel was full.
pub fn dropped_mesh_rx() -> u32 {
    DROPPED_MESH_RX.load(Ordering::Relaxed)
}

/// How many mesh packets have been dropped because the TX queue was full.
pub fn dropped_mesh_tx() -> u32 {
    DROPPED_MESH_TX.load(Ordering::Relaxed)
}

/// Capacity of the mesh RX channel, for the host test seam that sizes a batch.
///
/// The firmware never asks: its producers use the channel directly.
#[cfg(not(target_os = "none"))]
pub const fn rx_capacity() -> usize {
    MESH_RX_QUEUE_CAPACITY
}

/// Number of packets currently queued for transmission.
#[cfg(not(target_os = "none"))]
#[doc(hidden)]
pub fn tx_len_for_test() -> usize {
    MESH_TX_QUEUE.lock().len()
}

/// Clear both queues, the wake latch and the drop counters.
///
/// Host tests share one process, so the global queues would otherwise leak state
/// between tests. Gated on `target_os`, not `test`, because the firmware crate
/// compiles this crate as a dependency and its fixture needs the same reset.
#[cfg(not(target_os = "none"))]
#[doc(hidden)]
pub fn reset_for_test() {
    while MESH_RX_CHANNEL.try_receive().is_ok() {}
    MESH_TX_QUEUE.lock().clear();
    MESH_TX_WAKE.reset();
    DROPPED_MESH_RX.store(0, Ordering::Relaxed);
    DROPPED_MESH_TX.store(0, Ordering::Relaxed);
}

/// Queue one constructed packet for local delivery and/or transmission.
///
/// A packet this node matches itself is handed to the receive side as well, so a
/// locally generated command runs through the same decoder; the transmit half
/// is skipped only for a device-addressed packet, which has nowhere to go.
///
/// The result reports the queue that carries the frame off this node: the
/// transmit queue whenever the frame is transmitted, and the local receive queue
/// only for a device-addressed frame, which is delivered locally and never
/// transmitted.
///
/// `QueueFull` means nothing happened: the frame was neither queued for
/// transmission nor delivered locally. For a group or broadcast frame this node
/// matches, the transmit queue is tried first and the local copy is submitted
/// only once the frame is queued for transmission. A refused local copy of a
/// transmitted frame does not change the result; it is counted by
/// [`dropped_mesh_rx`].
pub fn queue_mesh_packet(pkt: &Packet) -> Result<(), PlatformError> {
    let send_count = pkt.mesh().internal_par1[INTERNAL_PAR_RETRANSMIT_COUNT];
    let (group_match, device_match) = crate::mesh::addressing::match_destination(pkt);

    // Locally constructed and already trusted: not a GATT bridge frame, so the
    // router must not run it through the SPP session/auth path.
    let frame = RadioFrame {
        tag: FrameIngressTag::RfValidatedAux,
        packet: *pkt,
    };

    if device_match {
        // Delivered locally and never transmitted: this queue carries it.
        return if submit_frame(frame) {
            Ok(())
        } else {
            Err(PlatformError::QueueFull)
        };
    }

    // Transmit first: a full TX queue must leave nothing behind, so the local
    // copy of a group or broadcast frame is submitted only after the frame is
    // queued. This function is sync and never yields, and the mesh TX task
    // runs on the one thread-mode executor, so the frame cannot be transmitted
    // (or heard echoed back) before the local copy is submitted. An interrupt
    // may still fill the RX channel in between; that is the counted refusal.
    if !enqueue_mesh_tx(pkt, 0, send_count) {
        return Err(PlatformError::QueueFull);
    }

    if group_match {
        // A refused local copy is counted by the RX drop counter and does not
        // change the result: the transmit queue still carries the frame.
        let _ = submit_frame(frame);
    }

    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use mesh_protocol::packet_types::{PacketAttCmd, PacketAttValue, PacketL2capHead};

    fn test_packet(src: u16, dst: u16, sno: u8) -> Packet {
        Packet {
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
                    src: src.to_le_bytes(),
                    dst: dst.to_le_bytes(),
                    val: [0; 23],
                },
            },
        }
    }

    fn test_frame(src: u16, dst: u16, sno: u8) -> RadioFrame {
        RadioFrame {
            tag: FrameIngressTag::RfValidatedAux,
            packet: test_packet(src, dst, sno),
        }
    }

    /// Reset the queues and the radio identity the delivery rule reads.
    fn reset_all() {
        reset_for_test();
        tlsr8266_radio::reset_radio_state_for_test();
    }

    #[test]
    fn test_submit_frame_round_trip() {
        reset_all();

        let frame = test_frame(0x10, 0x20, 7);
        assert!(submit_frame(frame));

        let received = MESH_RX_CHANNEL.try_receive().unwrap();
        assert!(matches!(received.tag, FrameIngressTag::RfValidatedAux));
        let sno = received.packet.ll_app().value.sno;
        let src = received.packet.ll_app().value.src;
        let dst = received.packet.ll_app().value.dst;
        assert_eq!(sno, [7, 0, 0]);
        assert_eq!(src, 0x10);
        assert_eq!(dst, 0x20);
    }

    #[test]
    fn test_submit_frame_full_drops_and_returns_false() {
        reset_all();

        let frame = test_frame(0x10, 0x20, 1);
        for _ in 0..rx_capacity() {
            assert!(submit_frame(frame));
        }
        assert!(!submit_frame(frame));
        assert_eq!(MESH_RX_CHANNEL.len(), MESH_RX_QUEUE_CAPACITY);
        assert_eq!(dropped_mesh_rx(), 1);
    }

    #[test]
    fn test_enqueue_mesh_tx_pushes_and_signals() {
        reset_all();

        let pkt = test_packet(0x10, 0x20, 3);
        assert!(enqueue_mesh_tx(&pkt, 1234, 2));
        assert!(MESH_TX_WAKE.signaled());

        let queued = MESH_TX_QUEUE.lock();
        assert_eq!(queued.len(), 1);
        assert_eq!(queued[0].delay, 1234);
        assert_eq!(queued[0].send_count, 2);
        let sno = queued[0].pkt.ll_app().value.sno;
        assert_eq!(sno, [3, 0, 0]);
    }

    #[test]
    fn test_enqueue_mesh_tx_full_drops_and_returns_false() {
        reset_all();

        let pkt = test_packet(0x10, 0x20, 1);
        for _ in 0..MESH_TX_QUEUE_CAPACITY {
            assert!(enqueue_mesh_tx(&pkt, 0, 0));
        }
        assert!(!enqueue_mesh_tx(&pkt, 0, 0));
        assert_eq!(tx_len_for_test(), MESH_TX_QUEUE_CAPACITY);
        assert_eq!(dropped_mesh_tx(), 1);
    }

    #[test]
    fn test_drop_counters_count_full_queue_rejections() {
        reset_all();

        let frame = test_frame(0x10, 0x20, 1);
        let pkt = test_packet(0x10, 0x20, 1);
        for _ in 0..rx_capacity() {
            assert!(submit_frame(frame));
        }
        for _ in 0..MESH_TX_QUEUE_CAPACITY {
            assert!(enqueue_mesh_tx(&pkt, 0, 0));
        }

        for _ in 0..5 {
            assert!(!submit_frame(frame));
            assert!(!enqueue_mesh_tx(&pkt, 0, 0));
        }

        assert_eq!(dropped_mesh_rx(), 5);
        assert_eq!(dropped_mesh_tx(), 5);
    }

    /// Each rejection bumps its counter by exactly one, and draining the queue
    /// lets the next push through without touching the counter.
    #[test]
    fn test_drop_counters_increment_monotonically_and_recover_after_drain() {
        reset_all();

        let frame = test_frame(0x10, 0x20, 1);
        let pkt = test_packet(0x10, 0x20, 1);
        for _ in 0..rx_capacity() {
            assert!(submit_frame(frame));
        }
        for _ in 0..MESH_TX_QUEUE_CAPACITY {
            assert!(enqueue_mesh_tx(&pkt, 0, 0));
        }

        for n in 1..=5 {
            assert!(!submit_frame(frame));
            assert_eq!(dropped_mesh_rx(), n);
            assert!(!enqueue_mesh_tx(&pkt, 0, 0));
            assert_eq!(dropped_mesh_tx(), n);
        }

        // One free slot is enough to prove recovery.
        assert!(MESH_RX_CHANNEL.try_receive().is_ok());
        MESH_TX_QUEUE.lock().clear();

        assert!(submit_frame(frame));
        assert_eq!(dropped_mesh_rx(), 5);
        assert!(enqueue_mesh_tx(&pkt, 0, 0));
        assert_eq!(dropped_mesh_tx(), 5);
    }

    #[test]
    fn test_reset_for_test_clears_every_queue_and_counter() {
        let frame = test_frame(0x10, 0x20, 1);
        let pkt = test_packet(0x10, 0x20, 1);
        let _ = submit_frame(frame);
        let _ = enqueue_mesh_tx(&pkt, 0, 0);
        for _ in 0..rx_capacity() {
            let _ = submit_frame(frame);
        }
        let _ = submit_frame(frame);
        assert!(dropped_mesh_rx() > 0);

        reset_for_test();

        assert_eq!(MESH_RX_CHANNEL.len(), 0);
        assert_eq!(tx_len_for_test(), 0);
        assert!(!MESH_TX_WAKE.signaled());
        assert_eq!(dropped_mesh_rx(), 0);
        assert_eq!(dropped_mesh_tx(), 0);
    }

    /// A device-addressed packet is delivered locally only.
    #[test]
    fn test_queue_mesh_packet_device_match_is_local_only() {
        reset_all();
        crate::mesh::addressing::set_device_address(0x1234);

        let pkt = test_packet(0x10, 0x1234, 1);
        assert_eq!(queue_mesh_packet(&pkt), Ok(()));

        assert_eq!(MESH_RX_CHANNEL.len(), 1);
        assert_eq!(tx_len_for_test(), 0);
    }

    /// A group-addressed packet is delivered locally and transmitted on.
    #[test]
    fn test_queue_mesh_packet_group_match_is_local_and_tx() {
        reset_all();

        // Broadcast matches every group and no single device.
        let pkt = test_packet(0x10, 0xffff, 1);
        assert_eq!(queue_mesh_packet(&pkt), Ok(()));

        assert_eq!(MESH_RX_CHANNEL.len(), 1);
        assert_eq!(tx_len_for_test(), 1);
    }

    /// A packet for another node is transmitted only.
    #[test]
    fn test_queue_mesh_packet_no_match_is_tx_only() {
        reset_all();
        crate::mesh::addressing::set_device_address(0x1234);

        let pkt = test_packet(0x10, 0x0100, 1);
        assert_eq!(queue_mesh_packet(&pkt), Ok(()));

        assert_eq!(MESH_RX_CHANNEL.len(), 0);
        assert_eq!(tx_len_for_test(), 1);
    }

    /// A full transmit queue is reported for every transmitted packet, including
    /// a group frame this node matches.
    #[test]
    fn test_queue_mesh_packet_reports_the_transmit_queue() {
        reset_all();
        crate::mesh::addressing::set_group_addresses([0x8001, 0, 0, 0, 0, 0, 0, 0]);

        let filler = test_packet(0x10, 0x0100, 1);
        for _ in 0..MESH_TX_QUEUE_CAPACITY {
            assert!(enqueue_mesh_tx(&filler, 0, 0));
        }

        let pkt = test_packet(0x10, 0x8001, 2);
        assert_eq!(queue_mesh_packet(&pkt), Err(PlatformError::QueueFull));
    }

    /// The destinations this node matches through the group table: a group it
    /// belongs to and the global broadcast.
    const MATCHED_GROUP_DSTS: [u16; 2] = [0x8001, 0xffff];

    /// Reset everything and join group `0x8001` as device `0x1234`.
    fn reset_as_group_member() {
        reset_all();
        crate::mesh::addressing::reset_for_test();
        crate::mesh::addressing::set_device_address(0x1234);
        crate::mesh::addressing::set_group_addresses([0x8001, 0, 0, 0, 0, 0, 0, 0]);
    }

    /// Regression: a matched group or broadcast packet refused by a full
    /// transmit queue returns `QueueFull` and delivers nothing locally, so the
    /// product never runs a command whose sender was told nothing was sent.
    #[test]
    fn test_queue_mesh_packet_group_tx_full_delivers_nothing_locally() {
        for dst in MATCHED_GROUP_DSTS {
            reset_as_group_member();
            let filler = test_packet(0x10, 0x0100, 1);
            for _ in 0..MESH_TX_QUEUE_CAPACITY {
                assert!(enqueue_mesh_tx(&filler, 0, 0));
            }

            let pkt = test_packet(0x10, dst, 2);
            assert_eq!(
                queue_mesh_packet(&pkt),
                Err(PlatformError::QueueFull),
                "dst {dst:#06x}"
            );
            assert_eq!(
                MESH_RX_CHANNEL.len(),
                0,
                "dst {dst:#06x}: no local copy after QueueFull"
            );
            assert_eq!(dropped_mesh_rx(), 0, "dst {dst:#06x}: no local copy tried");
            assert_eq!(tx_len_for_test(), MESH_TX_QUEUE_CAPACITY);
            assert_eq!(dropped_mesh_tx(), 1, "dst {dst:#06x}");
        }
    }

    /// A matched group or broadcast packet with transmit room is both
    /// transmitted and delivered locally, as the same frame.
    #[test]
    fn test_queue_mesh_packet_group_tx_room_transmits_and_delivers_locally() {
        for dst in MATCHED_GROUP_DSTS {
            reset_as_group_member();

            let pkt = test_packet(0x10, dst, 3);
            assert_eq!(queue_mesh_packet(&pkt), Ok(()), "dst {dst:#06x}");

            assert_eq!(tx_len_for_test(), 1, "dst {dst:#06x}: transmitted");
            let local = MESH_RX_CHANNEL
                .try_receive()
                .expect("the local copy was submitted");
            assert!(matches!(local.tag, FrameIngressTag::RfValidatedAux));
            let local_dst = local.packet.ll_app().value.dst;
            let local_sno = local.packet.ll_app().value.sno;
            assert_eq!(local_dst, dst);
            assert_eq!(local_sno, [3, 0, 0]);
            assert_eq!(MESH_RX_CHANNEL.len(), 0, "exactly one local copy");
        }
    }

    /// A matched group packet whose local copy the full receive queue refuses is
    /// still a success: it was transmitted, and the refusal is counted.
    #[test]
    fn test_queue_mesh_packet_group_rx_full_still_transmits() {
        for dst in MATCHED_GROUP_DSTS {
            reset_as_group_member();
            let frame = test_frame(0x10, 0x1234, 1);
            for _ in 0..rx_capacity() {
                assert!(submit_frame(frame));
            }

            let pkt = test_packet(0x10, dst, 2);
            assert_eq!(queue_mesh_packet(&pkt), Ok(()), "dst {dst:#06x}");
            assert_eq!(tx_len_for_test(), 1, "dst {dst:#06x}");
            assert_eq!(dropped_mesh_rx(), 1, "dst {dst:#06x}: refusal counted");
        }
    }

    /// A device-addressed packet that the local receive queue refuses is
    /// reported, because no transmit queue carries it.
    #[test]
    fn test_queue_mesh_packet_reports_the_local_receive_queue() {
        reset_all();
        crate::mesh::addressing::set_device_address(0x1234);

        let frame = test_frame(0x10, 0x1234, 1);
        for _ in 0..rx_capacity() {
            assert!(submit_frame(frame));
        }

        let pkt = test_packet(0x10, 0x1234, 2);
        assert_eq!(queue_mesh_packet(&pkt), Err(PlatformError::QueueFull));
        assert_eq!(tx_len_for_test(), 0, "a device frame is never transmitted");
    }
}
