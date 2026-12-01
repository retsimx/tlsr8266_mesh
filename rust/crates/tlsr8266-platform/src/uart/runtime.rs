//! The two UART task bodies.
//!
//! [`uart_rx_loop`] drains the receive channel one frame at a time: validate,
//! route through [`crate::uart::bridge`] and acknowledge. [`uart_tx_loop`] parks
//! until a host has spoken, then stamps, transmits and retries one queued frame
//! per iteration.
//!
//! Nothing here logs: the transport counts and the composition root turns the
//! counter deltas into lines. Nothing here allocates, and the receive side keeps
//! exactly one frame in flight.

use mesh_protocol::uart::verify_crc;

use crate::api::Product;
use crate::uart::bridge;
use crate::uart::queues;
use crate::uart::transport;

/// One receive iteration: take a raw frame and route it.
///
/// The CRC check stays here, in task context, exactly as the pre-move receive
/// loop did it: an invalid frame is neither acknowledged nor allowed to start
/// the bridge. [`bridge::dispatch`] is therefore only ever handed a frame whose
/// CRC verified, and the interrupt still does nothing but move DMA bytes.
pub async fn uart_rx_iteration<P: Product>() {
    let frame = transport::wait_for_received_message().await;

    if !verify_crc(&frame) {
        return;
    }

    let dispatch = bridge::dispatch::<P>(&frame);

    // A product reply travels the queued (retried) path, the ACK below takes
    // the direct DMA path, so queueing first cannot delay the acknowledgement.
    if let Some(reply) = dispatch.reply {
        let _ = queues::enqueue_tx(&reply);
    }

    transport::ack_msg(&frame, &dispatch.sno).await;
}

/// One transmit iteration: stamp the next queued frame and send it.
///
/// The frame counter lives in the transport (it used to be a local of the send
/// loop) so it keeps advancing across iterations instead of restarting per frame.
pub async fn uart_tx_iteration() {
    let mut msg = transport::wait_for_outgoing_message().await;
    let ack_counter = transport::prepare_outgoing_message(&mut msg);
    transport::send_with_retry(&msg, ack_counter).await;
}

/// UART receive task body.
///
/// A host build runs one iteration so tests can drive it; the firmware crate
/// compiles this as a dependency, where `cfg(test)` is false, so the one-shot is
/// gated on the target OS instead.
#[coverage(off)]
pub async fn uart_rx_loop<P: Product>() {
    #[cfg(target_os = "none")]
    loop {
        uart_rx_iteration::<P>().await;
    }

    #[cfg(not(target_os = "none"))]
    uart_rx_iteration::<P>().await;
}

/// UART transmit task body.
///
/// Parks until a host actually speaks on UART, so boot banners queued into the
/// UART transmit channel cost nothing on a headless light. See [`uart_rx_loop`]
/// for why the one-shot is gated on the target OS rather than on `cfg(test)`.
#[coverage(off)]
pub async fn uart_tx_loop<P: Product>() {
    transport::UART_STARTED_SIGNAL.wait().await;

    #[cfg(target_os = "none")]
    loop {
        uart_tx_iteration().await;
    }

    #[cfg(not(target_os = "none"))]
    uart_tx_iteration().await;
}

#[cfg(test)]
#[coverage(off)]
mod tests;
