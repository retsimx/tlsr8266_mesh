//! The platform-owned UART transport.
//!
//! The TLSR8266 built-in UART carries a 44-byte framed bridge between the
//! firmware and the host tooling (`utilities/meshutils`). The transport lives in
//! this crate so the radio can stay transport-only and the bridge sits next to
//! the mesh runtime it feeds.
//!
//! Module map:
//!
//! - [`protocol`] — the pure, hardware-free frame codec: command decode, ACK
//!   construction, retry stamp and the echo-suppression fingerprints
//! - [`queues`] — the bounded transmit channel the transport drains
//! - [`transport`] — the peripheral guard, the interrupt body, the ACK/retry
//!   latch and the panic sink
//! - [`runtime`] — the two task bodies; `define_platform_tasks!` stamps their
//!   Embassy wrappers
//! - [`bridge`] — one validated frame → mesh send, status policy or product
//!   ingress
//!
//! Nothing here logs. Every counter exposed below is read by the firmware main
//! loop, which turns the deltas into one line each — the same split
//! [`crate::mesh::queues`] already uses.

use mesh_protocol::uart::UartData;

pub mod bridge;
pub mod protocol;
pub mod queues;
pub mod runtime;
pub mod transport;

pub use transport::{
    clear_error, dropped_rx, init, late_acks, send_sync_panic, take_rx_and_ack_tx_irq, tx_dropped,
    tx_retries,
};

/// Queue a UART frame for the transmit task.
///
/// Returns `Err(())` when the bounded queue is full: the frame is dropped and
/// counted by [`queues::dropped_tx`], exactly as every other producer on that
/// channel. The unit error is deliberate — the only thing a caller can do is
/// decide whether the frame was queued, and the signature is the one the
/// composition root already uses.
#[allow(clippy::result_unit_err)]
pub fn send_message(msg: &UartData) -> Result<(), ()> {
    if queues::enqueue_tx(msg) {
        Ok(())
    } else {
        Err(())
    }
}

/// Restore every UART static a host test can reach to its power-on value.
///
/// Gated on `target_os`, not `test`: the firmware crate compiles this crate as a
/// dependency and its tests need the same reset.
#[cfg(not(target_os = "none"))]
pub fn reset_for_test() {
    transport::reset_for_test();
    queues::reset_for_test();
}
