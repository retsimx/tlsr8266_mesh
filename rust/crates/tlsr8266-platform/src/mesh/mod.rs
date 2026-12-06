//! The proprietary mesh runtime: queues, codec, addressing, node liveness,
//! status, responses, routing, administration and the async tasks.
//!
//! `tlsr8266-radio` only validates RF/LL frames and moves bytes; every
//! address, sequence, relay, ACK, retry and status decision is made here.

use mesh_protocol::legacy::platform::is_reserved_mesh_op;

use crate::api::PlatformError;

pub mod addressing;
pub mod admin;
pub(crate) mod codec;
pub(crate) mod events;
pub(crate) mod legacy;
pub mod node;
pub(crate) mod observations;
pub mod pairing;
pub mod persistence;
pub(crate) mod queues;
pub mod repair;
pub(crate) mod response;
pub(crate) mod router;
#[doc(hidden)]
pub mod runtime;
pub mod security;
pub mod tx;

/// Most parameter bytes one product mesh command carries.
///
/// This is the ten-byte parameter block of the 13-byte RF command
/// (`val[3..13]`). It deliberately differs from the eight-byte
/// [`crate::api::MeshResponse`] cap: a product-originated command goes out on RF
/// only, where the frame carries all ten parameter bytes, while a reply may be
/// routed to a phone through the bridge notification, which keeps only eight.
pub const MESH_PRODUCT_PARAM_MAX: usize = 10;

/// Send one product mesh command.
///
/// `op` is the product opcode, `params` its zero-padded parameter block and
/// `dst` the mesh destination (device address, group address or `0xffff`).
/// `retransmit` and `ack` become the platform's retry and acknowledgement
/// policy for this frame.
///
/// The caller never stamps the envelope: the platform adds the `0xc0` command
/// marker, the configured vendor id, a fresh sequence number and the retry/ACK
/// policy when it envelopes the frame for transmission.
///
/// Returns the 3-byte sequence number stamped on the queued frame. `QueueFull`
/// means nothing was transmitted and nothing was delivered locally: the mesh
/// transmit queue was full whenever the frame is transmitted, or the local
/// receive queue was full for a device-addressed frame, which is delivered
/// locally and never transmitted.
///
/// # Self-delivery
///
/// A `dst` this node matches (its own address, a group it is in, or `0xffff`)
/// is also handed to this node's own [`crate::api::Product::on_mesh`] through
/// the router, exactly like a received frame. A product broadcasting to a group
/// it belongs to therefore receives its own command.
///
/// For a group or `0xffff`, the local copy is submitted only after the frame is
/// queued for transmission, so a send that returns `QueueFull` never reaches
/// `on_mesh`. A successful send's local copy can still be dropped if the local
/// receive queue is full; that drop is counted, not reported, and the send
/// stays `Ok` because the frame was transmitted.
///
/// # Contract
///
/// - **Owner**: platform port; the product calls it with its own opcodes.
/// - **Context**: task, main task or interrupt: one short critical section per queue push.
/// - **Blocking**: never; the frame is queued, not transmitted, before it returns.
/// - **Allocation**: no heap; `op` and `params` are copied into one packet in the 8-slot mesh TX
///   queue and/or the 8-slot local RX channel; nothing is borrowed afterwards.
/// - **Errors**: `ReservedOpcode` (`op > 0x3f` or reserved), `TooLong` (> 10 params), `QueueFull`;
///   on any error nothing was transmitted or delivered locally.
/// - **Mutates**: the mesh queues only; the platform stamps marker, vendor id, sequence, retry
///   and ACK policy.
pub fn send(
    op: u8,
    params: &[u8],
    dst: u16,
    retransmit: u8,
    ack: bool,
) -> Result<[u8; 3], PlatformError> {
    if op > 0x3f || is_reserved_mesh_op(op) {
        return Err(PlatformError::ReservedOpcode);
    }
    if params.len() > MESH_PRODUCT_PARAM_MAX {
        return Err(PlatformError::TooLong);
    }

    // The rest of the frame stays zero: the parameter block is zero padded and
    // the platform stamps the marker and the vendor id.
    let mut data = [0u8; 13];
    data[0] = op;
    data[3..3 + params.len()].copy_from_slice(params);
    tx::send_message(&data, dst, retransmit, ack)
}

#[cfg(test)]
mod tests;
