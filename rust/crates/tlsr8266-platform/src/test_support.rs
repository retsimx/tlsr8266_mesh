//! Host-only test seams for the platform's crate-private modules.
//!
//! Host tests in the product crates (`rust/`, `fixture-product`) and the
//! integration tests under `tests/` see only the platform's public surface, but
//! they drive and observe platform state that is deliberately not public: the
//! mesh queues and their drop counters, the router/codec scratch state, the
//! observation switch, and the OTA engine and its transports.
//!
//! Every item here is a thin wrapper around a `pub(crate)` item, gated on
//! `target_os` (not `test`) because the product crates compile this crate as a
//! dependency and their own tests need the same seams. Nothing here is
//! documented API and nothing here lets a product change production behaviour:
//! the module is `#[doc(hidden)]` and does not exist in the firmware image.
//!
//! Accessors that belong to a module that is still public live on that module
//! instead — [`crate::mesh::node`] and [`crate::uart::queues`] — so this file
//! only wraps what the narrowing actually hid.

use mesh_protocol::packet_types::Packet;
use tlsr8266_radio::coex::{AttTxPacket, RadioFrame};
use tlsr8266_radio::{ConnectionPlan, RadioCoexistence};

use crate::api::Product;

pub use crate::mesh::legacy::{decode_admin, AdminCommand};
pub use crate::mesh::queues::SendPkt;

/// Submit one validated frame to the single platform mesh ingress queue.
///
/// Returns `false` when the queue was full and the frame was dropped (counted by
/// the queue owner), exactly like the production ingress path.
pub fn submit_frame_for_test(frame: RadioFrame) -> bool {
    crate::mesh::queues::submit_frame(frame)
}

/// Queue a mesh packet for transmission at `delay` (an absolute
/// `clock_time64()` tick) with `send_count` retransmissions remaining.
pub fn enqueue_mesh_tx_for_test(pkt: &Packet, delay: u64, send_count: u8) -> bool {
    crate::mesh::queues::enqueue_mesh_tx(pkt, delay, send_count)
}

/// Clear both mesh queues, the wake latch and their drop counters.
pub fn reset_mesh_queues_for_test() {
    crate::mesh::queues::reset_for_test()
}

/// Capacity of the mesh receive channel.
pub fn rx_capacity_for_test() -> usize {
    crate::mesh::queues::rx_capacity()
}

/// Capacity of the mesh transmit queue.
pub fn tx_capacity_for_test() -> usize {
    crate::mesh::queues::MESH_TX_QUEUE_CAPACITY
}

/// Number of packets currently queued for mesh transmission.
pub fn mesh_tx_len_for_test() -> usize {
    crate::mesh::queues::tx_len_for_test()
}

/// Pop the first queued mesh transmission, if any.
pub fn try_receive_mesh_tx_for_test() -> Option<SendPkt> {
    let mut queue = crate::mesh::queues::MESH_TX_QUEUE.lock();
    if queue.is_empty() {
        None
    } else {
        Some(queue.remove(0))
    }
}

/// Poll the status notification path the radio calls on every connection slot.
pub fn poll_status_notification_for_test<P: Product>() -> Option<AttTxPacket> {
    crate::mesh::response::poll_status_notification::<P>()
}

/// Restore the observation module's statics (switch, host latch, fingerprints).
pub fn reset_observations_for_test() {
    crate::mesh::observations::reset_for_test()
}

/// Enable or disable the UART host observation frames.
pub fn set_observations_enabled_for_test(enabled: bool) {
    crate::mesh::observations::set_enabled(enabled)
}

/// Reset every OTA engine scalar and drop the shared window claim.
pub fn ota_engine_reset_for_test() {
    crate::ota::engine::reset_for_test()
}

/// Feed one GATT OTA write to the engine, exactly as the GATT backend does.
pub fn ota_gatt_on_write_for_test<P: Product>(l2cap_len: u16, payload: &[u8]) {
    crate::ota::gatt::on_write::<P>(l2cap_len, payload)
}

/// Consume the queued OTA result notification, exactly as the GATT read does.
pub fn ota_gatt_on_read_for_test() {
    crate::ota::gatt::on_read()
}

/// Service one BLE connection slot for a GATT OTA transfer.
pub fn ota_poll_connection_slot_for_test<P: Product>(current_tick: u32) -> ConnectionPlan {
    crate::ota::poll_connection_slot::<P>(current_tick)
}

/// Set the radio's BLE link flag and mirror the production link-loss cleanup.
///
/// `set_ble_connected` is the whole of the production link state, so it is
/// always written. Dropping the link (`connected == false`) also runs the
/// platform's connection-reset hook — security state, node report flags, the
/// status window and any queued product notification — because a real
/// disconnect does that and a test starting from "no link" must not inherit the
/// previous test's session.
pub fn set_connected_for_test<P: Product>(connected: bool) {
    tlsr8266_radio::set_ble_connected(connected);
    if !connected {
        <crate::coex::PlatformRadio<P> as RadioCoexistence>::on_connection_reset();
    }
}

/// Pop one frame from the single platform mesh ingress queue, if any.
///
/// Both the RF path and the GATT bridge submit here; a product adapter owns no
/// queue of its own.
pub fn try_receive_mesh_frame_for_test() -> Option<RadioFrame> {
    crate::mesh::queues::MESH_RX_CHANNEL.try_receive().ok()
}
