//! Static platform adapter for the radio coexistence contract.

use core::marker::PhantomData;

use mesh_protocol::packet_types::Packet;
use tlsr8266_hal::common::sync::SimplifyLS;
use tlsr8266_radio::{
    AdvertisementSlot, AttTxPacket, AuxiliaryRfPlan, ConnectionPlan, ConnectionSlot, FrameAuth,
    LinkAction, LinkEvent, LinkIdentity, ListenSlot, QueueFull, RadioAction, RadioCoexistence,
    RadioFrame, RxContext, StatusEnqueueOutcome,
};

use crate::api::Product;

/// Zero-sized coexistence adapter. It carries no shadow queue or mutable state.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PlatformRadio<P: Product>(PhantomData<P>);

impl<P: Product> PlatformRadio<P> {
    pub const fn new() -> Self {
        Self(PhantomData)
    }
}

impl<P: Product> Default for PlatformRadio<P> {
    fn default() -> Self {
        Self::new()
    }
}

impl<P: Product> RadioCoexistence for PlatformRadio<P> {
    fn link_identity() -> LinkIdentity {
        let (private, scan) = tlsr8266_radio::adv_private_data();
        let vendor_id = tlsr8266_radio::radio_config().vendor_id;
        let device_address = crate::mesh::addressing::device_address();

        let mut adv_payload = [0u8; 31];
        let manufacture_id = private.manufacture_id;
        let mesh_product_uuid = private.mesh_product_uuid;
        let mac_address = private.mac_address;
        adv_payload[0..2].copy_from_slice(&manufacture_id.to_le_bytes());
        adv_payload[2..4].copy_from_slice(&mesh_product_uuid.to_le_bytes());
        adv_payload[4..8].copy_from_slice(&mac_address.to_le_bytes());

        let mut scan_rsp_payload = [0u8; 31];
        let rsp_manufacture = scan.manufacture_id;
        let rsp_uuid = scan.mesh_product_uuid;
        let rsp_mac = scan.mac_address;
        let product_uuid = scan.product_uuid;
        let status = scan.status;
        let rsv = scan.rsv;
        scan_rsp_payload[0..2].copy_from_slice(&rsp_manufacture.to_le_bytes());
        scan_rsp_payload[2..4].copy_from_slice(&rsp_uuid.to_le_bytes());
        scan_rsp_payload[4..8].copy_from_slice(&rsp_mac.to_le_bytes());
        scan_rsp_payload[8..10].copy_from_slice(&product_uuid.to_le_bytes());
        scan_rsp_payload[10] = status;
        scan_rsp_payload[11..13].copy_from_slice(&device_address.to_le_bytes());
        scan_rsp_payload[13..29].copy_from_slice(&rsv);

        LinkIdentity {
            mac: crate::mesh::addressing::mac_id(),
            device_address,
            vendor_id,
            adv_payload,
            adv_len: 8,
            scan_rsp_payload,
            scan_rsp_len: 31,
        }
    }

    fn auxiliary_rf() -> AuxiliaryRfPlan {
        AuxiliaryRfPlan {
            access_code: 0,
            listen_channels: [0; 4],
        }
    }

    fn on_aux_receive(_frame: &RadioFrame, _context: RxContext) -> RadioAction {
        RadioAction::Ignore
    }

    fn submit_aux_frame(frame: RadioFrame) -> Result<(), QueueFull> {
        if crate::mesh::queues::submit_frame(frame) {
            Ok(())
        } else {
            Err(QueueFull {
                dropped_total: crate::mesh::queues::dropped_mesh_rx(),
            })
        }
    }

    fn on_link_event(event: LinkEvent) -> LinkAction {
        if event == LinkEvent::Disconnected {
            crate::ota::on_link_disconnected::<P>();
        }
        LinkAction::None
    }

    fn on_connection_slot(slot: ConnectionSlot) -> ConnectionPlan {
        crate::ota::poll_connection_slot::<P>(slot.current_tick)
    }

    fn on_aux_listen_slot(_slot: ListenSlot) -> RadioAction {
        RadioAction::Ignore
    }

    fn on_post_advertisement(_slot: AdvertisementSlot) -> RadioAction {
        crate::mesh::node::send_online_status();
        RadioAction::Ignore
    }

    fn on_connection_established(interval_units: u16) {
        // Adaptive report cadence: (interval * 5) / 4, as the radio computed.
        crate::mesh::response::DEVICE_STATUS_TICK_COUNTER
            .set(((interval_units as u32 * 5) >> 2) as u8);
    }

    fn on_bridge_tx(tick: u32) {
        crate::mesh::node::send_bridge_online_status();
        crate::mesh::response::service_bridge::<P>(tick);
    }

    fn service_status_timeout(tick: u32) {
        crate::mesh::response::on_status_timeout(tick);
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

    fn on_bulk_gatt_write(l2cap_len: u16, payload: &[u8]) {
        crate::ota::gatt::on_write::<P>(l2cap_len, payload);
    }

    fn on_bulk_gatt_read() {
        crate::ota::gatt::on_read();
    }

    #[inline(never)]
    fn handle_att(packet: &Packet) -> Option<Packet> {
        tlsr8266_radio::GattServer::<crate::gatt::PlatformGatt<P>>::new(
            crate::gatt::PlatformGatt::<P>::legacy_profile(),
        )
        .handle_packet(packet)
    }

    fn start_status_window() -> bool {
        crate::window::start_status_window()
    }

    fn stop_status_window() {
        crate::window::stop_status_window();
    }

    fn enqueue_status_response(source_addr: u8, packet: &Packet) -> StatusEnqueueOutcome {
        crate::window::enqueue_status_response(source_addr, packet)
    }

    fn peek_status_response() -> Option<Packet> {
        crate::window::peek_status_response()
    }

    fn advance_status_response() {
        crate::window::advance_status_response();
    }

    fn auth_aux_frame(packet: &mut Packet) -> FrameAuth {
        crate::mesh::security::auth_aux_frame(packet)
    }

    fn auth_gatt_frame(packet: &mut Packet) -> FrameAuth {
        crate::mesh::security::auth_gatt_frame(packet)
    }

    fn encrypt_tx_packet(packet: &mut Packet) {
        crate::mesh::security::encrypt_tx_packet(packet);
    }

    fn on_connection_init() {
        crate::mesh::security::on_connection_init();
        crate::mesh::node::report_enable(false);
        crate::mesh::node::clear_report_mask();
    }

    fn on_connection_reset() {
        crate::mesh::security::on_connection_reset();
        crate::mesh::node::report_enable(false);
        crate::mesh::response::read_status_stop();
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

    fn on_pair_write(payload: &[u8]) {
        crate::mesh::pairing::pair_write_payload(payload);
        crate::mesh::events::deliver::<P>();
    }

    fn on_pair_read() {
        crate::mesh::pairing::pair_read_arm();
    }

    fn service_pairing() {
        crate::mesh::repair::mesh_pair_proc::<P>();
    }
}
