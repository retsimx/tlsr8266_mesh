//! Static platform adapter for the radio coexistence contract.

use core::marker::PhantomData;

use mesh_protocol::packet_types::{AdvRspPrivate, Packet};
use tlsr8266_hal::common::sync::SimplifyLS;
use tlsr8266_radio::{AttTxPacket, ConnectionPlan, FrameAuth, RadioCoexistence, RadioFrame};

use crate::api::Product;

/// Zero-sized coexistence adapter. It carries no shadow queue or mutable state.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PlatformRadio<P: Product>(PhantomData<P>);

impl<P: Product> RadioCoexistence for PlatformRadio<P> {
    fn link_mac() -> [u8; 6] {
        crate::mesh::addressing::mac_id()
    }

    fn scan_response() -> AdvRspPrivate {
        crate::advertising::payloads().1
    }

    fn submit_aux_frame(frame: RadioFrame) {
        // The queue counts a full-queue drop itself and the runtime logs the
        // delta; the radio has nothing to do with the result.
        let _ = crate::mesh::queues::submit_frame(frame);
    }

    fn on_link_lost() {
        crate::ota::on_link_disconnected::<P>();
    }

    fn on_connection_slot(current_tick: u32) -> ConnectionPlan {
        crate::ota::poll_connection_slot::<P>(current_tick)
    }

    fn on_post_advertisement() {
        crate::mesh::node::send_online_status();
    }

    fn on_connection_init(interval_units: u16) {
        // Adaptive report cadence from the negotiated interval: (interval * 5) / 4.
        crate::mesh::response::DEVICE_STATUS_TICK_COUNTER
            .set(((interval_units as u32 * 5) >> 2) as u8);

        crate::mesh::security::on_connection_init();
        crate::mesh::node::report_enable(false);
        crate::mesh::node::clear_report_mask();
    }

    fn poll_deferred_att() -> Option<AttTxPacket> {
        let reply = crate::mesh::pairing::pair_proc().map(|packet| AttTxPacket { packet });
        // The reply is built; only now does the product hear what it did.
        crate::mesh::events::deliver::<P>();
        reply
    }

    fn poll_status_notification() -> Option<AttTxPacket> {
        crate::mesh::response::poll_status_notification::<P>()
    }

    fn on_bridge_tx(tick: u32) {
        crate::mesh::node::send_bridge_online_status();
        crate::mesh::response::service_bridge::<P>(tick);
    }

    fn service_status_timeout(tick: u32) {
        crate::mesh::response::on_status_timeout(tick);
    }

    fn on_bridge_slot(tick: u32) {
        crate::mesh::response::service_bridge::<P>(tick);
    }

    fn allow_aux_rx() -> bool {
        !crate::ota::is_gatt_ota_in_progress()
    }

    fn receive_window_override_us() -> Option<u32> {
        if crate::ota::is_gatt_ota_in_progress() {
            Some(10_000)
        } else {
            None
        }
    }

    #[inline(never)]
    fn handle_att(packet: &Packet) -> Option<Packet> {
        tlsr8266_radio::GattServer::<crate::gatt::PlatformGatt<P>>::new(
            crate::gatt::PlatformGatt::<P>::legacy_profile(),
        )
        .handle_packet(packet)
    }

    fn auth_aux_frame(packet: &mut Packet) -> FrameAuth {
        crate::mesh::security::auth_aux_frame(packet)
    }

    fn encrypt_tx_packet(packet: &mut Packet) {
        crate::mesh::security::encrypt_tx_packet(packet);
    }

    fn on_connection_reset() {
        crate::mesh::security::on_connection_reset();
        crate::mesh::node::report_enable(false);
        crate::mesh::response::read_status_stop();
        crate::mesh::response::clear_awaited_bridged_reply();
        // A product notification queued for the old central must never reach
        // the next one.
        crate::gatt::clear_pending_notifications();
    }

    fn access_code() -> u32 {
        crate::mesh::security::access_code()
    }

    fn reload_security() {
        crate::mesh::security::reload();
    }

    fn security_enabled() -> bool {
        crate::mesh::security::security_enabled()
    }

    fn session_authenticated() -> bool {
        crate::mesh::security::login_ok()
    }

    fn service_pairing() {
        crate::mesh::repair::mesh_pair_proc::<P>();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mesh::response::{
        BRIDGE_DATA_VALID, DEVICE_STATUS_READ_BUSY_TIMESTAMP, SLAVE_READ_STATUS_BUSY,
    };
    use crate::test_product::TestProduct;
    use mesh_protocol::platform::SLAVE_READ_STATUS_BUSY_TIMEOUT;
    use tlsr8266_hal::mcu::clock::CLOCK_SYS_CLOCK_1US;

    type Radio = PlatformRadio<TestProduct>;

    /// Reset the response statics and the queues the bridge path touches.
    fn reset() {
        crate::mesh::response::reset_for_test();
        crate::window::stop_status_window();
        crate::mesh::queues::reset_for_test();
        crate::mesh::node::reset_for_test();
    }

    #[test]
    fn service_status_timeout_clears_an_expired_status_wait() {
        reset();

        let now = 1_000_000u32;
        let timeout_ticks = SLAVE_READ_STATUS_BUSY_TIMEOUT * CLOCK_SYS_CLOCK_1US * 1000;
        SLAVE_READ_STATUS_BUSY.set(1);
        DEVICE_STATUS_READ_BUSY_TIMESTAMP.set(now.wrapping_sub(timeout_ticks + 1));

        <Radio as RadioCoexistence>::service_status_timeout(now);

        assert_eq!(
            SLAVE_READ_STATUS_BUSY.get(),
            0,
            "an expired status read must be torn down through the trait hook"
        );
    }

    #[test]
    fn on_bridge_tx_decrements_the_bridge_countdown() {
        reset();

        BRIDGE_DATA_VALID.set(2);

        <Radio as RadioCoexistence>::on_bridge_tx(0);

        assert_eq!(
            BRIDGE_DATA_VALID.get(),
            1,
            "the bridge hook must advance the platform countdown once"
        );
        assert_eq!(
            crate::mesh::queues::tx_len_for_test(),
            1,
            "the pending bridge command is queued on the countdown step"
        );
    }
}
