//! Hardware-free UART framing: command decode, ACK construction and the
//! echo-suppression fingerprint.
//!
//! Everything here is a pure function of a [`UartData`] frame, so the wire
//! contract is unit-testable on the host with no driver, no channel and no
//! mocked register. The transport owns the peripheral, the tasks and the bridge;
//! this file is the only part of the crate that knows the frame layout, and it
//! names no sibling module.
//!
//! ## Frame layout (shared with `utilities/meshutils`)
//!
//! ```text
//! 0        counter (ack counter, or retry counter on our own frames)
//! 1        0xff marks an ack frame; 0 otherwise
//! 2        command (`UartMsg`)
//! 3..5     bridge send (0x02): mesh destination, little-endian
//! 5..18    bridge send (0x02): 13-byte payload handed to the mesh
//! 18       bridge send (0x02): retransmission count
//! 19       bridge send (0x02): non-zero requests a mesh ack
//! 42..44   CRC-16-MODBUS trailer
//! ```
//!
//! The mesh sequence number of an ACK frame lives at [`SNO_RANGE`] (`2..5`), so
//! the host can match the ack to the `sno` the mesh actually assigned.

use core::ops::Range;

use mesh_protocol::uart::{
    compute_crc, UartData, UartMsg, UART_CRC_OFFSET, UART_DATA_LEN, UART_PAYLOAD_MAX_SIZE,
    UART_PAYLOAD_OFFSET,
};

/// Wire opcode of the mesh-bridge send command.
///
/// The shared wire enum keeps the legacy numeric name for host compatibility;
/// the platform names the byte, not the lamp-era variant.
const BRIDGE_SEND_OPCODE: u8 = 0x02;

/// Wire opcode of the full status refresh request.
const STATUS_REFRESH_OPCODE: u8 = 0x03;

/// Index of the frame's command byte (`UartMsg` opcode).
pub const MSG_TYPE_INDEX: usize = 2;

/// Index of the frame's ACK marker (`UartMsg::Ack` in a frame answering a host
/// counter).
pub const ACK_MARKER_INDEX: usize = 1;

/// Byte span of the 3-byte mesh sequence number in an ACK frame.
pub const SNO_RANGE: Range<usize> = 2..5;

/// Byte span the UART CRC-16 covers.
///
/// Production delegates the check to `mesh_protocol::uart::verify_crc`/
/// `compute_crc`; the frame-building tests still need the span itself, and
/// deriving it from the crate's trailer offset keeps the two from drifting
/// apart.
pub const CRC_RANGE: Range<usize> = 0..UART_CRC_OFFSET;

/// Bridge send command: mesh destination address.
pub const CTRL_DESTINATION_RANGE: Range<usize> = 3..5;
/// Bridge send command: payload handed to the mesh.
pub const CTRL_PAYLOAD_RANGE: Range<usize> = 5..18;
/// Bridge send command: `dst`..`par` span echoed back as the dedupe key.
pub const CTRL_FINGERPRINT_RANGE: Range<usize> = 3..18;
/// Bridge send command: retransmission count.
pub const CTRL_RETRANSMIT_INDEX: usize = 18;
/// Bridge send command: non-zero requests a mesh ack.
pub const CTRL_ACK_FLAG_INDEX: usize = 19;
/// Outgoing mesh frame: span recorded when this device queues a frame.
pub const OUTGOING_FINGERPRINT_RANGE: Range<usize> = 7..22;

/// Number of payload bytes a bridge send command carries.
const CTRL_PAYLOAD_LEN: usize = CTRL_PAYLOAD_RANGE.end - CTRL_PAYLOAD_RANGE.start;
/// Number of bytes in a dedupe fingerprint.
const CTRL_FINGERPRINT_LEN: usize = CTRL_FINGERPRINT_RANGE.end - CTRL_FINGERPRINT_RANGE.start;

/// `dst`..`par` view of a frame, used to suppress echoes of sends.
pub type Fingerprint = [u8; CTRL_FINGERPRINT_LEN];

/// One command the host can send, decoded out of a validated frame.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BridgeCommand {
    /// Build and transmit one mesh command.
    Send {
        dst: u16,
        payload: [u8; 13],
        retransmit: u8,
        ack: bool,
    },
    /// The host asked for a full status refresh.
    RefreshStatus,
}

/// Decodes the command carried by a CRC-validated frame.
///
/// Returns `None` for any opcode this bridge does not dispatch. An ack frame
/// (`data[1] == 0xff`) never reaches here: the bridge hands it to the retry
/// logic first, whatever its command byte says.
pub fn decode_command(frame: &UartData) -> Option<BridgeCommand> {
    match frame.data[MSG_TYPE_INDEX] {
        BRIDGE_SEND_OPCODE => {
            let mut dst = [0u8; 2];
            dst.copy_from_slice(&frame.data[CTRL_DESTINATION_RANGE]);

            let mut payload = [0u8; CTRL_PAYLOAD_LEN];
            payload.copy_from_slice(&frame.data[CTRL_PAYLOAD_RANGE]);

            Some(BridgeCommand::Send {
                dst: u16::from_le_bytes(dst),
                payload,
                retransmit: frame.data[CTRL_RETRANSMIT_INDEX],
                ack: frame.data[CTRL_ACK_FLAG_INDEX] != 0,
            })
        }
        STATUS_REFRESH_OPCODE => Some(BridgeCommand::RefreshStatus),
        _ => None,
    }
}

/// Builds the ack frame for `frame`, carrying the mesh sequence number the
/// command handler returned at [`SNO_RANGE`].
///
/// Mirrors the host's ack counter (`data[0]`), sets the ack marker
/// (`data[1] == 0xff`) and stamps a fresh CRC trailer. The `sno` is the mesh
/// sequence number the mesh assigned, or `[0, 0, 0]` when the frame never
/// reached a queue; the host can correlate a non-zero sequence with the mesh
/// traffic the command caused.
pub fn build_ack(frame: &UartData, sno: [u8; 3]) -> UartData {
    let mut ack = UartData {
        len: UART_DATA_LEN as u32,
        data: [0; UART_DATA_LEN],
    };

    // Ack the host's counter.
    ack.data[0] = frame.data[0];

    // Mark this frame as an ack.
    ack.data[1] = u8::from(UartMsg::Ack);

    // Set the mesh sequence number of the command we just queued.
    ack.data[SNO_RANGE].copy_from_slice(&sno);

    compute_crc(&mut ack);

    ack
}

/// Builds one device-to-host product frame carrying `op` and up to
/// [`UART_PAYLOAD_MAX_SIZE`] payload bytes.
///
/// The frame is `data[MSG_TYPE_INDEX] = op`, `payload` at
/// [`UART_PAYLOAD_OFFSET`] and zero everywhere else; bytes past the payload cap
/// are dropped, not truncated with a length that claims more than was copied.
/// The opcode is not validated here — the caller owns that policy.
///
/// The counter is stamped by the transport on TX and the CRC is recomputed
/// there anyway ([`crate::uart::transport::prepare_outgoing_message`]), but the
/// builder still computes it so a frame inspected before TX — the bridge's
/// product reply — is well formed. That keeps the reply byte-identical to the
/// frame the bridge used to build by hand.
pub(crate) fn build_product_frame(op: u8, payload: &[u8]) -> UartData {
    let mut frame = UartData {
        len: UART_DATA_LEN as u32,
        data: [0; UART_DATA_LEN],
    };

    frame.data[MSG_TYPE_INDEX] = op;

    let len = payload.len().min(UART_PAYLOAD_MAX_SIZE);
    frame.data[UART_PAYLOAD_OFFSET..UART_PAYLOAD_OFFSET + len].copy_from_slice(&payload[..len]);

    compute_crc(&mut frame);

    frame
}

/// Stamps the next retry counter into a copy of `frame` and recomputes the CRC.
///
/// The counter lives at `data[0]` and the CRC at `42..44`, both outside the
/// dedupe fingerprint span, so a retransmission never changes what the frame
/// looks like to the echo suppressor.
pub fn ack_retry_frame(frame: &UartData, ack_counter: u8) -> UartData {
    let mut retry = *frame;
    retry.data[0] = ack_counter;
    compute_crc(&mut retry);
    retry
}

/// `dst`..`par` view of a frame, as recorded when this device handles a bridge
/// send command.
pub fn fingerprint(frame: &UartData) -> Fingerprint {
    let mut out = [0u8; CTRL_FINGERPRINT_LEN];
    out.copy_from_slice(&frame.data[CTRL_FINGERPRINT_RANGE]);
    out
}

/// Span recorded when this device queues an outgoing frame for retry.
///
/// A separate view from [`fingerprint`]: an outgoing `MeshMessage` frame
/// carries the 21-byte `AppCmdValue` from offset 3, so this 15-byte window
/// starts one byte earlier and ends one byte earlier than the send-command
/// span. The value is kept exactly as the pre-split UART manager stamped it —
/// changing it would change which echoes are suppressed.
pub fn outgoing_fingerprint(frame: &UartData) -> Fingerprint {
    let mut out = [0u8; CTRL_FINGERPRINT_LEN];
    out.copy_from_slice(&frame.data[OUTGOING_FINGERPRINT_RANGE]);
    out
}

#[cfg(test)]
mod tests;
