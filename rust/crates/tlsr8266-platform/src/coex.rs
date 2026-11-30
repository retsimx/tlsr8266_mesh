//! Static platform adapter for the radio coexistence contract.

use core::marker::PhantomData;

use mesh_protocol::packet_types::Packet;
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
        LinkIdentity {
            mac: [0; 6],
            device_address: 0,
            vendor_id: 0,
            adv_payload: [0; 31],
            adv_len: 0,
            scan_rsp_payload: [0; 31],
            scan_rsp_len: 0,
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

    fn submit_aux_frame(_frame: RadioFrame) -> Result<(), QueueFull> {
        // F-5 is contract-only. Production ingress remains in MESH_RX_CHANNEL;
        // this placeholder neither creates nor updates any shadow queue.
        Ok(())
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
        RadioAction::Ignore
    }

    fn poll_deferred_att() -> Option<AttTxPacket> {
        let reply = crate::mesh::pairing::pair_proc().map(|packet| AttTxPacket { packet });
        // The reply is built; only now does the product hear what it did.
        crate::mesh::events::deliver::<P>();
        reply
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
    }

    fn on_connection_reset() {
        crate::mesh::security::on_connection_reset();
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
