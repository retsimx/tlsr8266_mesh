//! Host frame routing: the one place a validated UART frame becomes platform
//! work.
//!
//! The receive loop hands every CRC-valid frame to [`dispatch`], which returns
//! the mesh sequence number the ACK must carry:
//!
//! - the first valid frame latches host-attached and enables the reporting the
//!   host expects (`0x03` re-runs the same policy on demand);
//! - `0x02` relays one 13-byte command into the mesh, echo-suppressed; the ACK
//!   carries `00 00 00` when the frame never reached the queue that carries it
//!   off this node (see [`crate::mesh::send`] for the rule);
//! - `0x80..=0xFE` is the product-local range and the **only** arm that reaches
//!   [`Product::on_uart`]; a reply comes back as a frame with the same opcode;
//! - every other opcode is acknowledged with a zero sequence number and ignored.
//!
//! The product never sees a platform opcode and the platform never interprets a
//! product payload, so neither side can bypass the other's policy. CRC checking
//! stays in the caller: an invalid frame is never dispatched, never ACKed and
//! never starts the bridge. An ACK-marked frame is the retry logic's business
//! and is returned untouched before any of the above runs.

use mesh_protocol::uart::{
    is_product_opcode, UartData, UartMsg, UART_CRC_OFFSET, UART_PAYLOAD_OFFSET,
};

use crate::api::{Product, UartRequest, UartResponse};
use crate::mesh::{node, observations, tx};
use crate::uart::protocol::{self, BridgeCommand, MSG_TYPE_INDEX};
use crate::uart::transport;

/// What one host frame asked for.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Dispatch {
    /// Mesh sequence number the ACK frame must carry; `[0; 3]` when there is
    /// none.
    pub sno: [u8; 3],
    /// Outbound frame a product asked for, if any.
    pub reply: Option<UartData>,
}

impl Dispatch {
    /// An acknowledgement with no mesh sequence number and no reply.
    const fn acked() -> Self {
        Self {
            sno: [0; 3],
            reply: None,
        }
    }
}

/// Route one CRC-validated host frame.
pub fn dispatch<P: Product>(frame: &UartData) -> Dispatch {
    // An ACK frame answers one of our own transmissions: the retry logic owns it
    // (`transport::ack_msg`), so it must never start the bridge, relay a command
    // or reach the product, whatever its command byte says.
    if frame.data[protocol::ACK_MARKER_INDEX] == u8::from(UartMsg::Ack) {
        return Dispatch::acked();
    }

    // The first valid frame starts the bridge: latch host-attached, wake the
    // parked send task and enable the reporting the host expects, before the
    // initial dump that enabling performs.
    if transport::mark_host_first_frame() {
        observations::set_host_started(true);
        transport::UART_STARTED_SIGNAL.signal(());
        enable_reporting();
    }

    match protocol::decode_command(frame) {
        Some(BridgeCommand::Send {
            dst,
            payload,
            retransmit,
            ack,
        }) => {
            // Record what we are about to relay before the mesh can echo it back
            // through `observations::observe_frame`.
            transport::record_sent_fingerprint(protocol::fingerprint(frame));
            let sno = tx::send_message(&payload, dst, retransmit, ack).unwrap_or([0; 3]);
            Dispatch { sno, reply: None }
        }
        Some(BridgeCommand::RefreshStatus) => {
            enable_reporting();
            Dispatch::acked()
        }
        None => product::<P>(frame),
    }
}

/// The host-attached / status-refresh policy: turn on both report paths.
///
/// The bridge runs it for the first valid frame, before that frame's own command,
/// so the application can enable reporting before the initial node dump enabling
/// performs; `0x03` asks for the same refresh explicitly.
fn enable_reporting() {
    observations::set_enabled(true);
    node::report_enable(true);
}

/// Offer a reserved-opcode frame to the product and frame any reply.
///
/// Only [`is_product_opcode`] reaches [`Product::on_uart`]: the platform opcodes
/// are consumed by [`dispatch`] above and the host-side outbound classes
/// (`0x04-0x07`) fall through here only to be acknowledged and ignored.
fn product<P: Product>(frame: &UartData) -> Dispatch {
    let op = frame.data[MSG_TYPE_INDEX];
    if !is_product_opcode(op) {
        return Dispatch::acked();
    }

    let mut response = UartResponse::new();
    P::on_uart(
        UartRequest {
            op,
            payload: &frame.data[UART_PAYLOAD_OFFSET..UART_CRC_OFFSET],
        },
        &mut response,
    );

    // The response buffer bounds the reply: a product that reports more bytes
    // than it filled cannot overrun the frame. The product "replied" iff it left
    // a non-zero length behind. The shared builder frames it so `send_product`
    // and this reply cannot drift apart; it also stamps the CRC, which the
    // transport recomputes on TX.
    let len = usize::from(response.len).min(response.payload.len());
    let reply = if len != 0 {
        Some(protocol::build_product_frame(op, &response.payload[..len]))
    } else {
        None
    };

    Dispatch { sno: [0; 3], reply }
}

#[cfg(test)]
#[coverage(off)]
mod tests;
