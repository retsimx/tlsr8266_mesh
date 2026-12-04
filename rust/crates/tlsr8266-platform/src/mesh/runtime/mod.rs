//! Mesh receive/transmit task bodies.
//!
//! The platform owns the pacing of the mesh runtime; the radio owns the RF
//! timing. [`mesh_rx_loop`] drains the single validated-frame channel into
//! `crate::mesh::router::route` and [`mesh_tx_loop`] scans the transmit queue
//! for the earliest due packet, applies the report-only and encryption rules
//! and hands the bytes to the one RF primitive the radio exposes.
//!
//! Nothing here logs: queue overflow is counted by `crate::mesh::queues` and
//! the composition root turns the counter deltas into lines. Nothing here
//! allocates, and no second packet queue or window exists.

#[cfg(target_os = "none")]
use embassy_time::{Instant, WithTimeout};

#[cfg(not(target_os = "none"))]
use mesh_protocol::packet_types::Packet;
use tlsr8266_hal::mcu::clock::{clock_time64, CLOCK_SYS_CLOCK_1US};
use tlsr8266_hal::mcu::random::rand;
use tlsr8266_radio::RadioCoexistence;

use crate::api::Product;
use crate::coex::PlatformRadio;
use crate::mesh::observations;
use crate::mesh::queues::{self, SendPkt, MESH_TX_QUEUE, MESH_TX_WAKE};
use crate::mesh::router::{self, RouteContext};

/// Mesh transmit flag a sender sets so the packet leaves the RF FIFO: bit 7 of
/// the link-layer type byte, set when the payload is encrypted.
const MESH_ENCRYPTED_FLAG: u8 = 0x80;

/// Congestion window after a retransmission: the re-queue deadline is drawn
/// from `[0, 8000] µs` in 500 µs slots, exactly as the deployed sender did.
const CONGESTION_WINDOW_US: u32 = 8000;
const CONGESTION_SLOT_US: u32 = 500;
const CONGESTION_SLOTS: u16 = 16;

/// One mesh receive iteration: wait for a validated frame and route it.
///
/// The frame's ingress tag decides the router branch: an auxiliary RF frame
/// goes through the mesh decision tree, a GATT bridge frame through the
/// authenticated SPP path. Drop accounting stays in the queue owner.
pub async fn mesh_rx_iteration<P: Product>() {
    let frame = queues::MESH_RX_CHANNEL.receive().await;

    let context = RouteContext {
        connected: tlsr8266_radio::facade::is_ble_connected(),
        allow_aux_rx: <PlatformRadio<P> as RadioCoexistence>::allow_aux_rx(),
        link_interval_ms: tlsr8266_radio::facade::link_interval_ms(),
    };

    router::route::<P>(frame, context);
}

/// Mesh receive task body.
///
/// A host build runs one iteration so tests can drive it; the firmware crate
/// compiles this as a dependency, where `cfg(test)` is false, so the one-shot is
/// gated on the target OS instead.
#[coverage(off)]
pub async fn mesh_rx_loop<P: Product>() {
    #[cfg(target_os = "none")]
    loop {
        mesh_rx_iteration::<P>().await;
    }

    #[cfg(not(target_os = "none"))]
    mesh_rx_iteration::<P>().await;
}

/// Outcome of the send-buffer scan, computed inside the send critical section.
enum SendScan {
    /// Nothing is queued: park on the wake signal until a producer pushes.
    Empty,
    /// Packets are queued but none is due: park until the earliest due tick.
    Wait(u64),
    /// The first due packet, removed from the buffer.
    Ready(SendPkt),
}

/// One mesh transmit iteration: scan, transmit at most one packet, re-queue.
///
/// The scheduling scan is a three-state machine driven by one critical section:
/// - [`SendScan::Empty`]: nothing queued; the buffer check happens before
///   `clock_time64()`, so host tests never touch MMIO. Park on `MESH_TX_WAKE`
///   until `queues::enqueue_mesh_tx` pushes a packet.
/// - [`SendScan::Wait`]: packets are queued but none is due yet; park on
///   `MESH_TX_WAKE` with the earliest due tick as the deadline.
/// - [`SendScan::Ready`]: the first due packet was removed and is transmitted.
///
/// A packet addressed to this device by this device is report-only: it is
/// handed to the product observation sink and neither transmitted nor
/// re-queued, so the retransmission below can never loop it.
pub async fn mesh_tx_iteration<P: Product>() {
    let result = {
        // Reset before the scan: a push that lands after the scan leaves the
        // signal set, so the wake cannot be lost.
        MESH_TX_WAKE.reset();

        // Only the buffer scan runs with interrupts masked so the queue stays
        // consistent; the guard is dropped before any blocking work.
        let mut send_queue = MESH_TX_QUEUE.lock();

        if send_queue.is_empty() {
            SendScan::Empty
        } else {
            // Sample the clock exactly once for the whole scan.
            let now = clock_time64();

            match send_queue
                .iter()
                .enumerate()
                .find(|(_, elem)| now >= elem.delay)
            {
                Some((index, _)) => SendScan::Ready(send_queue.swap_remove(index)),
                None => match send_queue.iter().map(|elem| elem.delay).min() {
                    Some(earliest) => SendScan::Wait(earliest),
                    // Unreachable: `is_empty()` above gates this arm.
                    None => SendScan::Empty,
                },
            }
        }
    };

    let result = match result {
        SendScan::Empty => {
            MESH_TX_WAKE.wait().await;
            return;
        }
        SendScan::Wait(earliest) => {
            #[cfg(target_os = "none")]
            let _ = MESH_TX_WAKE
                .wait()
                .with_deadline(Instant::from_ticks(earliest))
                .await;

            // A host build has no time driver deadline: the wake signal from
            // `enqueue_mesh_tx` is the only exit.
            #[cfg(not(target_os = "none"))]
            {
                let _ = earliest;
                MESH_TX_WAKE.wait().await;
            }

            return;
        }
        SendScan::Ready(pkt) => pkt,
    };

    let address = crate::mesh::addressing::device_address();

    // Self-addressed packets are report-only: they exist so the host sees
    // locally generated commands, not so the radio repeats them.
    if result.pkt.ll_app().value.src == address && result.pkt.ll_app().value.dst == address {
        observations::observe_frame(&result.pkt);
        return;
    }

    let mut pkt = result.pkt;

    pkt.mesh_mut().src_tx = address;
    pkt.mesh_mut().handle1 = 0;

    if crate::mesh::security::security_enabled() {
        pkt.head_mut()._type |= MESH_ENCRYPTED_FLAG;
        crate::mesh::security::enc_packet_mesh(&mut pkt);
    }

    #[cfg(not(target_os = "none"))]
    LAST_TX_PACKET.lock().replace(pkt);

    tlsr8266_radio::rf::drv_8266::transmit_mesh_packet(
        &mut pkt,
        <PlatformRadio<P> as RadioCoexistence>::access_code(),
    )
    .await;

    if result.send_count != 0 {
        // Random delay to avoid congestion between 0us and 8ms
        let delay =
            CONGESTION_WINDOW_US - (u32::from(rand() % CONGESTION_SLOTS) * CONGESTION_SLOT_US);
        queues::enqueue_mesh_tx(
            &result.pkt,
            clock_time64() + u64::from(delay) * u64::from(CLOCK_SYS_CLOCK_1US),
            result.send_count - 1,
        );
    }
}

/// Mesh transmit task body.
///
/// A host build runs one iteration so tests can drive it; see [`mesh_rx_loop`]
/// for why the one-shot is gated on the target OS rather than on `cfg(test)`.
#[coverage(off)]
pub async fn mesh_tx_loop<P: Product>() {
    #[cfg(target_os = "none")]
    loop {
        mesh_tx_iteration::<P>().await;
    }

    #[cfg(not(target_os = "none"))]
    mesh_tx_iteration::<P>().await;
}

/// The packet handed to the RF primitive by the last transmission.
///
/// Host builds keep the copy because the packet lives on the task stack on
/// target and nothing outside the radio may observe it; tests assert the
/// encryption flag and the encrypted bytes through this sink.
#[cfg(not(target_os = "none"))]
static LAST_TX_PACKET: tlsr8266_hal::common::sync::CriticalSectionMutex<Option<Packet>> =
    tlsr8266_hal::common::sync::CriticalSectionMutex::new(None);

/// The packet handed to the RF primitive by the last transmission, if any.
#[cfg(not(target_os = "none"))]
#[doc(hidden)]
pub fn last_tx_packet_for_test() -> Option<Packet> {
    *LAST_TX_PACKET.lock()
}

#[cfg(test)]
mod tests;
