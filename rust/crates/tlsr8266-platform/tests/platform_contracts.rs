//! Coverage for the platform contract types that nothing else exercised.
//!
//! `config.rs` and `coex.rs` were at 0% and 25% line coverage: the dummy-product
//! fixture asserted that the types exist and are zero-sized, but never called
//! them (epic #111 audit). A placeholder that no test ever runs is free to rot.

use mesh_protocol::packet_types::PacketL2capHead;
use tlsr8266_platform::api::{PlatformEvent, Product, RebootIndication};
use tlsr8266_platform::coex::PlatformRadio;
use tlsr8266_platform::config::FirmwareIdentity;
use tlsr8266_radio::{
    AttTxPacket, ConnectionPlan, ConnectionSlot, FrameIngressTag, LinkAction, LinkEvent,
    RadioAction, RadioCoexistence, RadioFrame,
};

/// Minimal product so `PlatformRadio<P>` can be named.
struct FixtureProduct;

impl Product for FixtureProduct {
    type GattId = core::convert::Infallible;

    const PROFILE: &'static [tlsr8266_platform::api::ProductAttribute<Self::GattId>] = &[];

    fn on_mesh(
        _request: tlsr8266_platform::api::MeshRequest<'_>,
        _response: &mut tlsr8266_platform::api::MeshResponse,
    ) -> tlsr8266_platform::api::ProductResult {
        tlsr8266_platform::api::ProductResult::Ignored
    }

    fn on_uart(
        _request: tlsr8266_platform::api::UartRequest<'_>,
        _response: &mut tlsr8266_platform::api::UartResponse,
    ) -> tlsr8266_platform::api::ProductResult {
        tlsr8266_platform::api::ProductResult::Ignored
    }

    fn on_gatt_read(
        id: Self::GattId,
        _request: tlsr8266_radio::GattReadRequest<'_>,
    ) -> tlsr8266_radio::GattReadOutcome {
        match id {}
    }

    fn on_gatt_write(
        id: Self::GattId,
        _request: tlsr8266_radio::GattWriteRequest<'_>,
    ) -> tlsr8266_radio::GattWriteOutcome {
        match id {}
    }

    fn on_status(
        _request: tlsr8266_platform::api::StatusRequest,
        _response: &mut tlsr8266_platform::api::StatusResponse,
    ) -> tlsr8266_platform::api::ProductResult {
        tlsr8266_platform::api::ProductResult::Ignored
    }

    fn on_event(_event: PlatformEvent) {}

    fn on_pre_reboot(_indication: RebootIndication) {}
}

fn packet() -> mesh_protocol::packet_types::Packet {
    mesh_protocol::packet_types::Packet {
        head: PacketL2capHead::default(),
    }
}

#[test]
fn configuration_types_round_trip_their_fields() {
    let identity = FirmwareIdentity::new(0x0211, 0, 3543);
    assert_eq!(
        identity.firmware_version.to_le_bytes(),
        [0xd7, 0x0d, 0x00, 0x00],
        "the mesh OTA start response stamps this little-endian"
    );
    assert_eq!(FirmwareIdentity::default().firmware_version, 0);

    // The product strings ride in the same `Copy` record.
    let composed = FirmwareIdentity {
        manufacturer: "Telink",
        model: "tLight",
        name: b"Telink tLight",
        capabilities: 0,
        ..identity
    };
    assert_eq!(composed.manufacturer, "Telink");
    assert_eq!(composed.model, "tLight");
    assert_eq!(composed.name, b"Telink tLight");
    assert_eq!(composed.vendor_id, 0x0211);
    assert_eq!(composed.firmware_version, 3543);
    assert_eq!(composed.capabilities, 0);
}

#[test]
fn coexistence_reports_the_platform_identity_and_accepts_frames() {
    // Production injects the board configuration before the radio starts; the
    // host fixture is installed through the same `set_radio_config` seam.
    tlsr8266_radio::reset_radio_state_for_test();

    // The radio reads the platform-owned identity: address, vendor id and the
    // exact advertisement payload shapes the first advertisement carries.
    let identity = PlatformRadio::<FixtureProduct>::link_identity();
    assert_eq!(identity.device_address, 0);
    assert_eq!(identity.vendor_id, 0x0211);
    assert_eq!(identity.adv_len, 8);
    assert_eq!(identity.scan_rsp_len, 31);

    let frame = RadioFrame {
        tag: FrameIngressTag::GattBridge,
        rf_validated: false,
        packet: packet(),
    };
    assert!(
        PlatformRadio::<FixtureProduct>::submit_aux_frame(frame).is_ok(),
        "a validated frame enters the one platform-owned mesh queue"
    );
    assert_eq!(
        PlatformRadio::<FixtureProduct>::on_link_event(LinkEvent::Disconnected),
        LinkAction::None
    );
    assert!(matches!(
        PlatformRadio::<FixtureProduct>::on_connection_slot(ConnectionSlot {
            connected_tick: 0,
            next_connect_tick: 0,
            interval_ticks: 0,
            tx_ready: false,
            current_tick: 0,
        }),
        ConnectionPlan::Continue
    ));
    assert!(matches!(
        PlatformRadio::<FixtureProduct>::on_post_advertisement(tlsr8266_radio::AdvertisementSlot {
            tick: 0,
            cycle: 0
        }),
        RadioAction::Ignore
    ));
    assert!(PlatformRadio::<FixtureProduct>::poll_deferred_att().is_none());
}

#[test]
fn att_placeholder_is_unused_but_constructible() {
    // `AttTxPacket` is the deferred-reply carrier; the placeholder never has one.
    let none: Option<AttTxPacket> = PlatformRadio::<FixtureProduct>::poll_deferred_att();
    assert!(none.is_none());
}
