//! Coverage for the platform contract types that nothing else exercised.
//!
//! `config.rs` and `coex.rs` were at 0% and 25% line coverage: the dummy-product
//! fixture asserted that the types exist and are zero-sized, but never called
//! them (epic #111 audit). A placeholder that no test ever runs is free to rot.

use mesh_protocol::packet_types::PacketL2capHead;
use tlsr8266_platform::api::{MeshRequest, MeshResponse, Product};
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

    fn on_mesh(_request: MeshRequest, _response: &mut MeshResponse) {}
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
        ..identity
    };
    assert_eq!(composed.manufacturer, "Telink");
    assert_eq!(composed.model, "tLight");
    assert_eq!(composed.name, b"Telink tLight");
    assert_eq!(composed.vendor_id, 0x0211);
    assert_eq!(composed.product_id, 0);
    assert_eq!(composed.firmware_version, 3543);
}

#[test]
fn mesh_defaults_round_trip_their_fields() {
    let mesh = tlsr8266_platform::config::MeshDefaults {
        name: "mesh",
        pwd: "pw",
        pwd_encode_sk: "0123456789ABCDEF",
        ltk: [0x5A; 16],
        out_of_mesh_name: "out_of_mesh",
        pair_valid_flag: 0xFA,
    };
    assert_eq!(mesh.name, "mesh");
    assert_eq!(mesh.pwd, "pw");
    assert_eq!(mesh.pwd_encode_sk, "0123456789ABCDEF");
    assert_eq!(mesh.ltk, [0x5A; 16]);
    assert_eq!(mesh.out_of_mesh_name, "out_of_mesh");
    assert_eq!(mesh.pair_valid_flag, 0xFA);
}

#[test]
fn coexistence_reports_the_platform_identity_and_accepts_frames() {
    // Production installs the product's identity and MAC before the radio starts;
    // the host fixture is installed through the same platform seam.
    tlsr8266_radio::reset_radio_state_for_test();
    tlsr8266_platform::mesh::admin::set_firmware_identity(FirmwareIdentity {
        vendor_id: 0x0211,
        product_id: 0x0002,
        ..FirmwareIdentity::default()
    });
    tlsr8266_platform::mesh::addressing::set_mac_id([0x11, 0x22, 0x33, 0x44, 0x55, 0x66]);
    tlsr8266_platform::mesh::addressing::set_device_address(0x001f);

    // The platform builds both payloads from the identity, the MAC and the live
    // device address: address, vendor id and the exact advertisement shapes.
    let identity = PlatformRadio::<FixtureProduct>::link_identity();
    assert_eq!(identity.device_address, 0x001f);
    assert_eq!(identity.vendor_id, 0x0211);
    assert_eq!(identity.adv_len, 8);
    assert_eq!(
        &identity.adv_payload[..8],
        &[0x11, 0x02, 0x11, 0x02, 0x11, 0x22, 0x33, 0x44],
        "the primary payload is the identity's manufacturer data"
    );
    assert_eq!(identity.scan_rsp_len, 31);
    assert_eq!(
        &identity.scan_rsp_payload[8..13],
        &[0x02, 0x00, 0x01, 0x1f, 0x00],
        "product uuid, status and live device address"
    );
    assert_eq!(
        &identity.scan_rsp_payload[13..29],
        &[0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15],
        "the reserved block is the fixed ascending sequence"
    );
    assert_eq!(
        &identity.scan_rsp_payload[29..],
        &[0, 0],
        "the tail of the 31-byte slot stays zero"
    );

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
