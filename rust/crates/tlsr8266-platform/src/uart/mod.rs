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
//! `crate::mesh::queues` already uses.

use mesh_protocol::uart::{is_product_opcode, UartData, UART_PAYLOAD_MAX_SIZE};

use crate::api::PlatformError;

pub mod bridge;
pub mod protocol;
pub mod queues;
#[doc(hidden)]
pub mod runtime;
pub mod transport;

pub use transport::{
    clear_error, dropped_rx, init, late_acks, send_sync_panic, take_rx_and_ack_tx_irq, tx_dropped,
    tx_retries,
};

/// Send one device-to-host product frame.
///
/// The product surface for UART. `op` must be in `0x80..=0xFE`
/// ([`is_product_opcode`]): the platform's host opcodes (`0x01..=0x07`) and the
/// `0xFF` ACK marker return [`PlatformError::ReservedOpcode`] and queue nothing,
/// so a product cannot impersonate the host side of the bridge. At most
/// [`UART_PAYLOAD_MAX_SIZE`] (39) payload bytes fit between the command byte and
/// the CRC; a longer payload returns [`PlatformError::TooLong`] instead of being
/// silently cut short.
///
/// The frame is `data[2] = op`, `data[3..3 + len] = payload`, zero elsewhere;
/// the transport stamps the counter and recomputes the CRC on TX. It joins the
/// shared 12-slot `queues::TX_CHANNEL`, so a full channel returns
/// [`PlatformError::QueueFull`] and the drop is counted by
/// [`queues::dropped_tx`].
///
/// Frames sent before the host's first frame wait in that channel: the UART
/// transmit task parks until the host attaches, so early product frames occupy
/// slots the platform's log and observation frames also need.
///
/// Callable from task and interrupt context: it validates, builds one frame and
/// performs one `try_` push, so it never blocks and never allocates.
///
/// # Contract
///
/// - **Owner**: platform port; the product sends its own device-to-host frames through it.
/// - **Context**: task, main task or interrupt.
/// - **Blocking**: never; one `try_send` into the channel.
/// - **Allocation**: no heap; `payload` is copied into one 44-byte frame in the shared 12-slot
///   UART TX channel; nothing is borrowed afterwards.
/// - **Errors**: `ReservedOpcode` (op outside `0x80..=0xFE`), `TooLong` (> 39 bytes), `QueueFull`
///   (channel full; counted by `queues::dropped_tx`).
/// - **Mutates**: the UART TX channel only; frames wait there until the host's first frame.
pub fn send_product(op: u8, payload: &[u8]) -> Result<(), PlatformError> {
    if !is_product_opcode(op) {
        return Err(PlatformError::ReservedOpcode);
    }

    if payload.len() > UART_PAYLOAD_MAX_SIZE {
        return Err(PlatformError::TooLong);
    }

    let frame = protocol::build_product_frame(op, payload);

    if queues::enqueue_tx(&frame) {
        Ok(())
    } else {
        Err(PlatformError::QueueFull)
    }
}

/// Queue a UART frame for the transmit task.
///
/// The platform-internal queue path: the log sink and the transport tests are
/// its callers, and [`send_product`] is the product surface that validates the
/// opcode and frames the payload. Returns `Err(())` when the bounded queue is
/// full: the frame is dropped and counted by [`queues::dropped_tx`], exactly as
/// every other producer on that channel. The unit error is deliberate — the only
/// thing a caller can do is decide whether the frame was queued, and the
/// signature is the one the composition root already uses.
#[allow(clippy::result_unit_err)]
pub(crate) fn send_message(msg: &UartData) -> Result<(), ()> {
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
#[doc(hidden)]
pub fn reset_for_test() {
    transport::reset_for_test();
    queues::reset_for_test();
}

#[cfg(test)]
#[coverage(off)]
mod tests;
