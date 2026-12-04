use std::sync::atomic::{AtomicU32, Ordering};

use mesh_protocol::packet_types::{Packet, PacketAttRawValue, PacketL2capHead};
use tlsr8266_platform::api::{
    MeshRequest, MeshResponse, PlatformEvent, Product, RebootIndication, UartRequest, UartResponse,
};
use tlsr8266_platform::coex::PlatformRadio;
use tlsr8266_platform::gatt::{Access, AttrBinding, PlatformGatt, PRODUCT_FIRST_HANDLE};
use tlsr8266_platform::runtime::PlatformTaskSet;
use tlsr8266_platform::test_support;
use tlsr8266_radio::{AttrPermissions, AttrRole, AttrUuid, CompiledAttr, FrameIngressTag};
use tlsr8266_radio::{
    GattBackend, GattReadKind, GattReadOutcome, GattReadRequest, GattServer, GattWriteKind,
    GattWriteOutcome, GattWriteRequest, RadioCoexistence, RadioFrame,
};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum DummySwitchGattId {
    OnOff,
}

struct DummySwitch;

static SWITCH_SERVICE_UUID: [u8; 2] = [0x15, 0x18]; // Automation IO, LSB first.
static SENSOR_SERVICE_UUID: [u8; 2] = [0x1a, 0x18]; // Environmental Sensing.

/// A real one-characteristic service, not an orphan value row: the platform
/// serves a product slice from handle 29, and the declaration's `value_handle`
/// is the absolute handle the central sees.
static DUMMY_SWITCH_PROFILE: [CompiledAttr<AttrBinding<DummySwitchGattId>>; 3] = [
    CompiledAttr {
        role: AttrRole::PrimaryService { end_handle: 31 },
        uuid: AttrUuid::Uuid16(0x2800),
        len: 2,
        max_len: 2,
        binding: AttrBinding::ConstValue(&SWITCH_SERVICE_UUID),
    },
    CompiledAttr {
        role: AttrRole::CharacteristicDecl {
            properties: 0x0a,
            value_handle: 31,
        },
        uuid: AttrUuid::Uuid16(0x2803),
        len: 1,
        max_len: 1,
        binding: AttrBinding::Static,
    },
    CompiledAttr {
        role: AttrRole::CharacteristicValue {
            permissions: AttrPermissions {
                read: true,
                write: true,
                write_without_rsp: false,
            },
        },
        uuid: AttrUuid::Uuid16(0x2a56),
        len: 1,
        max_len: 1,
        // Open in both directions: this product has always been login-free.
        binding: AttrBinding::Product {
            id: DummySwitchGattId::OnOff,
            read: Access::Open,
            write: Access::Open,
        },
    },
];

impl Product for DummySwitch {
    type GattId = DummySwitchGattId;
    const PROFILE: &'static [CompiledAttr<AttrBinding<Self::GattId>>] = &DUMMY_SWITCH_PROFILE;

    fn on_mesh(request: MeshRequest, response: &mut MeshResponse) {
        if &request.params[..6] == b"switch" {
            response.payload[0..6].copy_from_slice(b"switch");
            response.len = 6;
        }
    }

    fn on_gatt_read(
        id: Self::GattId,
        request: tlsr8266_radio::GattReadRequest<'_>,
    ) -> GattReadOutcome {
        assert_eq!(id, DummySwitchGattId::OnOff);
        if !request.out.is_empty() {
            request.out[0] = 1;
            GattReadOutcome::Value(1)
        } else {
            GattReadOutcome::Value(0)
        }
    }

    fn on_gatt_write(id: Self::GattId, _request: GattWriteRequest<'_>) -> GattWriteOutcome {
        assert_eq!(id, DummySwitchGattId::OnOff);
        GattWriteOutcome::Accepted
    }

    fn on_event(event: PlatformEvent) {
        if event == PlatformEvent::OtaStarted {
            SWITCH_OTA_STARTED.fetch_add(1, Ordering::Relaxed);
        }
    }

    fn on_pre_reboot(indication: RebootIndication) {
        if indication == RebootIndication::OtaSuccess {
            SWITCH_PRE_REBOOT_SUCCESS.fetch_add(1, Ordering::Relaxed);
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum DummySensorGattId {
    Temperature,
    Humidity,
}

struct DummySensor;

/// Two read-only characteristics in one service: handles 29-33.
static DUMMY_SENSOR_PROFILE: [CompiledAttr<AttrBinding<DummySensorGattId>>; 5] = [
    CompiledAttr {
        role: AttrRole::PrimaryService { end_handle: 33 },
        uuid: AttrUuid::Uuid16(0x2800),
        len: 2,
        max_len: 2,
        binding: AttrBinding::ConstValue(&SENSOR_SERVICE_UUID),
    },
    CompiledAttr {
        role: AttrRole::CharacteristicDecl {
            properties: 0x02,
            value_handle: 31,
        },
        uuid: AttrUuid::Uuid16(0x2803),
        len: 1,
        max_len: 1,
        binding: AttrBinding::Static,
    },
    CompiledAttr {
        role: AttrRole::CharacteristicValue {
            permissions: AttrPermissions {
                read: true,
                write: false,
                write_without_rsp: false,
            },
        },
        uuid: AttrUuid::Uuid16(0x2a6e),
        len: 2,
        max_len: 2,
        // A read-only row still carries an access declaration; the ATT
        // permission gate refuses the write before either access is consulted.
        binding: AttrBinding::Product {
            id: DummySensorGattId::Temperature,
            read: Access::Open,
            write: Access::Open,
        },
    },
    CompiledAttr {
        role: AttrRole::CharacteristicDecl {
            properties: 0x02,
            value_handle: 33,
        },
        uuid: AttrUuid::Uuid16(0x2803),
        len: 1,
        max_len: 1,
        binding: AttrBinding::Static,
    },
    CompiledAttr {
        role: AttrRole::CharacteristicValue {
            permissions: AttrPermissions {
                read: true,
                write: false,
                write_without_rsp: false,
            },
        },
        uuid: AttrUuid::Uuid16(0x2a6f),
        len: 1,
        max_len: 1,
        binding: AttrBinding::Product {
            id: DummySensorGattId::Humidity,
            read: Access::Open,
            write: Access::Open,
        },
    },
];

impl Product for DummySensor {
    type GattId = DummySensorGattId;
    const PROFILE: &'static [CompiledAttr<AttrBinding<Self::GattId>>] = &DUMMY_SENSOR_PROFILE;

    fn on_mesh(_request: MeshRequest, _response: &mut MeshResponse) {}

    fn on_uart(request: UartRequest<'_>, response: &mut UartResponse) {
        if request.payload.starts_with(b"sensor") {
            response.payload[0..6].copy_from_slice(b"sensor");
            response.len = 6;
        }
    }

    fn on_gatt_read(id: Self::GattId, request: GattReadRequest<'_>) -> GattReadOutcome {
        match id {
            DummySensorGattId::Temperature => {
                if request.out.len() >= 2 {
                    request.out[0..2].copy_from_slice(&21_i16.to_le_bytes());
                    GattReadOutcome::Value(2)
                } else {
                    GattReadOutcome::Value(0)
                }
            }
            DummySensorGattId::Humidity => {
                if !request.out.is_empty() {
                    request.out[0] = 45;
                    GattReadOutcome::Value(1)
                } else {
                    GattReadOutcome::Value(0)
                }
            }
        }
    }

    // `on_gatt_write` stays on the contract default (every write refused);
    // `independent_profiles_and_gatt_servers_coexist` asserts that path.

    fn on_event(event: PlatformEvent) {
        if event == PlatformEvent::OtaStarted {
            SENSOR_OTA_STARTED.fetch_add(1, Ordering::Relaxed);
        }
    }

    fn on_pre_reboot(indication: RebootIndication) {
        if indication == RebootIndication::OtaFailure {
            SENSOR_PRE_REBOOT_FAILURE.fetch_add(1, Ordering::Relaxed);
        }
    }
}

static SWITCH_PLATFORM_PROFILE: [CompiledAttr<AttrBinding<DummySwitchGattId>>; 1] =
    [CompiledAttr {
        role: AttrRole::Descriptor {
            permissions: AttrPermissions {
                read: true,
                write: false,
                write_without_rsp: false,
            },
        },
        uuid: AttrUuid::Uuid16(0x2902),
        len: 2,
        max_len: 2,
        binding: AttrBinding::Cccd,
    }];

static SENSOR_PLATFORM_PROFILE: [CompiledAttr<AttrBinding<DummySensorGattId>>; 1] =
    [CompiledAttr {
        role: AttrRole::Descriptor {
            permissions: AttrPermissions {
                read: true,
                write: false,
                write_without_rsp: false,
            },
        },
        uuid: AttrUuid::Uuid16(0x2902),
        len: 2,
        max_len: 2,
        binding: AttrBinding::Cccd,
    }];

use tlsr8266_platform::define_platform_tasks;

define_platform_tasks!(dummy_switch_tasks, DummySwitch);
define_platform_tasks!(dummy_sensor_tasks, DummySensor);

fn packet() -> Packet {
    Packet {
        head: PacketL2capHead::default(),
    }
}

/// One raw ATT request packet, the shape `GattServer::handle_packet` parses.
fn att_packet(opcode: u8, l2cap_len: u16, handle: u16, value: &[u8]) -> Packet {
    let mut raw = [0u8; 30];
    let copy_len = value.len().min(raw.len());
    raw[..copy_len].copy_from_slice(&value[..copy_len]);
    Packet {
        att_val: PacketAttRawValue {
            head: PacketL2capHead {
                dma_len: 0,
                _type: 2,
                rf_len: 0,
                l2cap_len,
                chan_id: 4,
            },
            opcode,
            handle: handle as u8,
            handle1: (handle >> 8) as u8,
            value: raw,
        },
    }
}

// --- UART bridge routing ----------------------------------------------------------

use mesh_protocol::uart::{compute_crc, UartData, UART_DATA_LEN, UART_PAYLOAD_OFFSET};

/// The declared `Product::on_uart` contract is live, not dormant: a reserved
/// opcode routed through `bridge::dispatch` reaches a real product and comes back
/// as a frame with the same opcode.
#[test]
fn reserved_uart_opcode_reaches_a_real_product_through_the_bridge() {
    tlsr8266_platform::uart::reset_for_test();

    let mut frame = UartData {
        len: UART_DATA_LEN as u32,
        data: [0; UART_DATA_LEN],
    };
    frame.data[2] = mesh_protocol::uart::PRODUCT_OPCODE_MIN;
    frame.data[UART_PAYLOAD_OFFSET..UART_PAYLOAD_OFFSET + 6].copy_from_slice(b"sensor");
    compute_crc(&mut frame);

    let dispatch = tlsr8266_platform::uart::bridge::dispatch::<DummySensor>(&frame);

    let reply = dispatch
        .reply
        .expect("DummySensor answers a product opcode");
    assert_eq!(reply.data[2], mesh_protocol::uart::PRODUCT_OPCODE_MIN);
    assert_eq!(
        &reply.data[UART_PAYLOAD_OFFSET..UART_PAYLOAD_OFFSET + 6],
        b"sensor"
    );
    assert_eq!(dispatch.sno, [0; 3]);
    assert!(
        tlsr8266_platform::uart::bridge::dispatch::<DummySwitch>(&frame)
            .reply
            .is_none(),
        "a product that only handles the request emits no frame"
    );
}

// --- product-owned mesh semantics -------------------------------------------------

use mesh_protocol::legacy::light::{
    LGT_CMD_LIGHT_ONOFF, LGT_CMD_SET_LIGHT, LIGHT_ADD_GRP_PARAM, LIGHT_DEL_GRP_PARAM,
};
use mesh_protocol::legacy::platform::{LGT_CMD_CONFIG_DEV_ADDR, LGT_CMD_LIGHT_CONFIG_GRP};
use tlsr8266_platform::test_support::{decode_admin, AdminCommand};

/// The platform codec owns the legacy administration set, with no product in
/// the picture: a group-config frame and a device-address frame decode to their
/// typed [`AdminCommand`].
#[test]
fn admin_codec_decodes_administration_payloads_without_a_product() {
    let mut add_group = [0u8; 16];
    add_group[0] = LIGHT_ADD_GRP_PARAM;
    add_group[1] = 0x34;
    add_group[2] = 0x12;
    assert_eq!(
        decode_admin(LGT_CMD_LIGHT_CONFIG_GRP, &add_group),
        Some(AdminCommand::AddGroup(0x1234)),
    );

    let mut remove_group = add_group;
    remove_group[0] = LIGHT_DEL_GRP_PARAM;
    assert_eq!(
        decode_admin(LGT_CMD_LIGHT_CONFIG_GRP, &remove_group),
        Some(AdminCommand::RemoveGroup(0x1234)),
    );

    // The MAC-match byte at `params[2]` is carried through untouched; the codec
    // does not interpret it.
    let mut assign = [0u8; 16];
    assign[0] = 0x78;
    assign[1] = 0x56;
    assign[2] = 0x01;
    assert_eq!(
        decode_admin(LGT_CMD_CONFIG_DEV_ADDR, &assign),
        Some(AdminCommand::AssignAddress {
            addr: 0x5678,
            params: assign,
        }),
    );
}

/// The codec never claims a lamp frame: both light opcodes decode to `None`, so
/// the composition root hands them to the product untouched.
#[test]
fn admin_codec_never_claims_a_lamp_frame() {
    let mut onoff = [0u8; 16];
    onoff[0] = 1;
    assert_eq!(
        decode_admin(LGT_CMD_LIGHT_ONOFF, &onoff),
        None,
        "an on/off frame is the lamp's, not the platform's",
    );

    let mut set_light = [0u8; 16];
    set_light[8] = 0x07;
    assert_eq!(
        decode_admin(LGT_CMD_SET_LIGHT, &set_light),
        None,
        "a set-light frame is the lamp's, not the platform's",
    );
}

/// A non-light product supplies its own mesh semantics with no platform edit:
/// [`DummySwitch`] answers only its own parameter block (it has neither lamp nor
/// group semantics, so the administration bytes build no reply) and still
/// answers `b"switch"`, while [`DummySensor`] refuses every mesh payload.
#[test]
fn non_light_products_own_their_mesh_semantics() {
    // The typed `MeshRequest` the router builds for the group-add frame decoded
    // above: the opcode plus its parameter block.
    let mut params = [0u8; 16];
    params[0] = LIGHT_ADD_GRP_PARAM;
    params[1] = 0x34;
    params[2] = 0x12;
    let request = MeshRequest {
        op: LGT_CMD_LIGHT_CONFIG_GRP,
        params,
    };

    let mut response = MeshResponse::new();
    DummySwitch::on_mesh(request, &mut response);
    assert_eq!(
        response.len, 0,
        "the switch owns neither lamp nor group frames"
    );

    DummySensor::on_mesh(request, &mut response);
    assert_eq!(response.len, 0, "the sensor refuses every mesh payload");

    let mut switch_params = [0u8; 16];
    switch_params[..6].copy_from_slice(b"switch");
    DummySwitch::on_mesh(
        MeshRequest {
            op: 0x30,
            params: switch_params,
        },
        &mut response,
    );
    assert_eq!(&response.payload[..response.len as usize], b"switch");
}

// --- GATT profiles ----------------------------------------------------------------

/// Both products serve their own service after the platform's 28 handles, with
/// independent backends.
#[test]
fn independent_profiles_and_gatt_servers_coexist() {
    let switch_profile = PlatformGatt::<DummySwitch>::legacy_profile();
    let sensor_profile = PlatformGatt::<DummySensor>::legacy_profile();

    assert_eq!(switch_profile.platform.len(), 28);
    assert_eq!(switch_profile.product.len(), 3);
    assert_eq!(sensor_profile.platform.len(), 28);
    assert_eq!(sensor_profile.product.len(), 5);

    let _switch_server = GattServer::<PlatformGatt<DummySwitch>>::new(switch_profile);
    let _sensor_server = GattServer::<PlatformGatt<DummySensor>>::new(sensor_profile);

    // Dispatch the binding the profile actually declares, so the access
    // declaration and the backend cannot drift in this test either.
    let switch_binding = switch_profile.get(31).expect("switch value row").binding;
    let mut switch_read = [0u8; 4];
    let switch_outcome = PlatformGatt::<DummySwitch>::read(
        switch_binding,
        GattReadRequest {
            handle: 31,
            kind: GattReadKind::Read,
            out: &mut switch_read,
        },
    );
    assert_eq!(switch_outcome, GattReadOutcome::Value(1));
    assert_eq!(switch_read[0], 1);

    let sensor_binding = sensor_profile.get(31).expect("temperature row").binding;
    let sensor_write = PlatformGatt::<DummySensor>::write(
        sensor_binding,
        GattWriteRequest {
            handle: 31,
            kind: GattWriteKind::Request,
            l2cap_len: 0,
            payload: &[],
        },
    );
    assert_eq!(
        sensor_write,
        GattWriteOutcome::Error(tlsr8266_radio::AttError::WriteNotPermitted),
    );
}

/// A product service is discoverable as a service, not as orphan rows: group
/// discovery, declaration discovery, a read and a write all cross the 28 -> 29
/// boundary through the deployed `legacy_profile()`.
#[test]
fn product_service_is_discoverable_after_the_platform_table() {
    let profile = PlatformGatt::<DummySwitch>::legacy_profile();
    let server = GattServer::<PlatformGatt<DummySwitch>>::new(profile);

    // Read By Group Type from handle 29: the product service, 29..=31.
    let groups = server
        .handle_packet(&att_packet(
            0x10,
            7,
            PRODUCT_FIRST_HANDLE,
            &[0xff, 0xff, 0x00, 0x28],
        ))
        .expect("group response");
    let rsp = groups.att_read_rsp();
    assert_eq!(rsp.opcode, 0x11);
    assert_eq!(rsp.value[0], 6, "start(2) + end(2) + uuid16(2)");
    assert_eq!(
        u16::from_le_bytes([rsp.value[1], rsp.value[2]]),
        PRODUCT_FIRST_HANDLE
    );
    assert_eq!(u16::from_le_bytes([rsp.value[3], rsp.value[4]]), 31);
    assert_eq!(
        u16::from_le_bytes([rsp.value[5], rsp.value[6]]),
        0x1815,
        "the switch service UUID"
    );

    // Read By Type for 0x2803 from handle 29: the declaration points at 31.
    let decls = server
        .handle_packet(&att_packet(
            0x08,
            7,
            PRODUCT_FIRST_HANDLE,
            &[0xff, 0xff, 0x03, 0x28],
        ))
        .expect("declaration response");
    let rsp = decls.att_read_rsp();
    assert_eq!(rsp.opcode, 0x09);
    assert_eq!(
        rsp.value[0], 7,
        "entry: handle(2) + props(1) + value(2) + uuid(2)"
    );
    assert_eq!(u16::from_le_bytes([rsp.value[1], rsp.value[2]]), 30);
    assert_eq!(rsp.value[3], 0x0a, "read and write with response");
    assert_eq!(u16::from_le_bytes([rsp.value[4], rsp.value[5]]), 31);
    assert_eq!(u16::from_le_bytes([rsp.value[6], rsp.value[7]]), 0x2a56);

    // A read of the value row reaches the product.
    let read = server
        .handle_packet(&att_packet(0x0a, 3, 31, &[]))
        .expect("value read");
    assert_eq!(read.att_read_rsp().opcode, 0x0b);
    assert_eq!(&read.att_read_rsp().value[..1], &[1]);

    // A write with response reaches the product and is acknowledged.
    let write = server
        .handle_packet(&att_packet(0x12, 4, 31, &[0x00]))
        .expect("value write ack");
    assert_eq!(write.att_write_rsp().opcode, 0x13);
}

/// The sensor's service spans two characteristics; discovery and reads show the
/// declaration/value pairs at the absolute handles the profile declares.
#[test]
fn sensor_service_discovery_covers_both_characteristics() {
    let profile = PlatformGatt::<DummySensor>::legacy_profile();
    let server = GattServer::<PlatformGatt<DummySensor>>::new(profile);

    let groups = server
        .handle_packet(&att_packet(
            0x10,
            7,
            PRODUCT_FIRST_HANDLE,
            &[0xff, 0xff, 0x00, 0x28],
        ))
        .expect("group response");
    let rsp = groups.att_read_rsp();
    assert_eq!(rsp.opcode, 0x11);
    assert_eq!(rsp.value[0], 6);
    assert_eq!(
        u16::from_le_bytes([rsp.value[1], rsp.value[2]]),
        PRODUCT_FIRST_HANDLE
    );
    assert_eq!(u16::from_le_bytes([rsp.value[3], rsp.value[4]]), 33);
    assert_eq!(u16::from_le_bytes([rsp.value[5], rsp.value[6]]), 0x181a);

    let temperature = server
        .handle_packet(&att_packet(0x0a, 3, 31, &[]))
        .expect("temperature read");
    assert_eq!(
        &temperature.att_read_rsp().value[..2],
        &21_i16.to_le_bytes()
    );

    let humidity = server
        .handle_packet(&att_packet(0x0a, 3, 33, &[]))
        .expect("humidity read");
    assert_eq!(&humidity.att_read_rsp().value[..1], &[45]);
}

/// The platform CCCD is one process-wide static (`gatt::base::store_cccd`), and
/// this file has two tests that write and read it back. Under a parallel run
/// their writes can interleave, so both take this lock — the same pattern as
/// `OTA_SERIAL` for the OTA globals below.
static CCCD_SERIAL: Mutex<()> = Mutex::new(());

/// `Cccd` stays legal in the **platform** slice, whatever the product's own
/// rows look like. A one-row platform slice puts the product at handle 2, not
/// 29, so this view is only used for handle 1; the product's absolute handles
/// are exercised through `legacy_profile()` above.
#[test]
fn cccd_in_a_platform_slice_is_still_legal() {
    let _serial = CCCD_SERIAL
        .lock()
        .unwrap_or_else(|error| error.into_inner());
    let profile = PlatformGatt::<DummySwitch>::profile_view(&SWITCH_PLATFORM_PROFILE);
    assert_eq!(profile.platform.len(), 1);
    assert_eq!(profile.product.len(), 3);
    assert_eq!(profile.total_handles(), 4);
    let cccd = profile.get(1).expect("handle 1").binding;
    assert!(
        matches!(cccd, AttrBinding::Cccd),
        "the platform slice keeps its CCCD binding"
    );

    // The sensor's own platform slice is the same proof for the other product.
    let sensor = PlatformGatt::<DummySensor>::profile_view(&SENSOR_PLATFORM_PROFILE);
    assert_eq!(sensor.platform.len(), 1);
    assert_eq!(sensor.product.len(), 5);
    assert!(matches!(
        sensor.get(1).expect("handle 1").binding,
        AttrBinding::Cccd
    ));

    let server = GattServer::<PlatformGatt<DummySwitch>>::new(profile);

    // The ATT server silently ignores a write to handle 1 (the deployed
    // table's historical handle-0 quirk), so the store goes through the backend
    // with the binding the platform slice declares, and the read goes through
    // the server.
    let written = PlatformGatt::<DummySwitch>::write(
        cccd,
        GattWriteRequest {
            handle: 1,
            kind: GattWriteKind::Request,
            l2cap_len: 5,
            payload: &[0x03, 0x00],
        },
    );
    assert_eq!(written, GattWriteOutcome::Accepted);

    let read = server
        .handle_packet(&att_packet(0x0a, 3, 1, &[]))
        .expect("cccd read");
    assert_eq!(read.att_read_rsp().opcode, 0x0b);
    assert_eq!(
        &read.att_read_rsp().value[..2],
        &[0x03, 0x00],
        "the written CCCD value must read back"
    );

    // A write without two value bytes is rejected rather than acknowledged.
    let short = PlatformGatt::<DummySwitch>::write(
        cccd,
        GattWriteRequest {
            handle: 1,
            kind: GattWriteKind::Request,
            l2cap_len: 4,
            payload: &[0x01],
        },
    );
    assert_eq!(
        short,
        GattWriteOutcome::Error(tlsr8266_radio::AttError::InvalidAttributeValueLength)
    );
}

#[test]
fn auxiliary_placeholder_has_no_shadow_queue() {
    // Two different products route through the one coexistence adapter: both
    // frames must land in the platform's single ingress queue, proving the
    // adapter owns no shadow queue.
    test_support::reset_mesh_queues_for_test();

    let frame = RadioFrame {
        tag: FrameIngressTag::GattBridge,
        packet: packet(),
    };

    PlatformRadio::<DummySwitch>::submit_aux_frame(frame);
    PlatformRadio::<DummySensor>::submit_aux_frame(frame);

    assert!(test_support::try_receive_mesh_frame_for_test().is_some());
    assert!(test_support::try_receive_mesh_frame_for_test().is_some());
    assert!(
        test_support::try_receive_mesh_frame_for_test().is_none(),
        "exactly the two submitted frames are queued"
    );
}

#[test]
fn cccd_write_is_stored_and_read_back() {
    let _serial = CCCD_SERIAL
        .lock()
        .unwrap_or_else(|error| error.into_inner());
    // A CCCD write must persist. Acknowledging it and reading back zeros leaves
    // every subscription silently dead (epic #111 audit, F-5/#116). This drives
    // the backend directly; `cccd_in_a_platform_slice_is_still_legal` drives the
    // same contract through the ATT server.
    let written = PlatformGatt::<DummySwitch>::write(
        AttrBinding::Cccd,
        GattWriteRequest {
            handle: 3,
            kind: GattWriteKind::Request,
            l2cap_len: 5,
            payload: &[0x01, 0x00],
        },
    );
    assert_eq!(written, GattWriteOutcome::Accepted);

    let mut out = [0u8; 2];
    let read = PlatformGatt::<DummySwitch>::read(
        AttrBinding::Cccd,
        GattReadRequest {
            handle: 3,
            kind: GattReadKind::Read,
            out: &mut out,
        },
    );
    assert_eq!(read, GattReadOutcome::Value(2));
    assert_eq!(out, [0x01, 0x00], "the written CCCD value must read back");

    // A write without two value bytes is rejected rather than acknowledged.
    let short = PlatformGatt::<DummySwitch>::write(
        AttrBinding::Cccd,
        GattWriteRequest {
            handle: 3,
            kind: GattWriteKind::Request,
            l2cap_len: 4,
            payload: &[0x01],
        },
    );
    assert_eq!(
        short,
        GattWriteOutcome::Error(tlsr8266_radio::AttError::InvalidAttributeValueLength)
    );
}

#[test]
fn task_macro_expands_concrete_wrappers_for_both_products() {
    let _ = core::any::type_name_of_val(&dummy_switch_tasks::mesh_rx);
    let _ = core::any::type_name_of_val(&dummy_switch_tasks::mesh_tx);
    let _ = core::any::type_name_of_val(&dummy_sensor_tasks::mesh_rx);
    let _ = core::any::type_name_of_val(&dummy_sensor_tasks::mesh_tx);
    let _ = core::any::type_name_of_val(&dummy_switch_tasks::uart_rx);
    let _ = core::any::type_name_of_val(&dummy_sensor_tasks::uart_tx);
}

/// The macro also emits the task-set impl the runtime spawns through, so a
/// product never writes the spawn plumbing itself.
#[test]
fn task_macro_implements_the_platform_task_set() {
    fn assert_task_set<P: PlatformTaskSet>() {}
    assert_task_set::<DummySwitch>();
    assert_task_set::<DummySensor>();
}

// --- non-light OTA lifecycle -------------------------------------------------------

use std::sync::Mutex;

use mesh_protocol::crc::crc16;
use mesh_protocol::platform::START_UP_FLAG;
use tlsr8266_hal::drivers::flash::fake_flash::FakeFlash;
use tlsr8266_hal::mcu::clock::fake_clock;
use tlsr8266_platform::test_support::{
    ota_engine_reset_for_test, ota_gatt_on_read_for_test, ota_gatt_on_write_for_test,
    ota_poll_connection_slot_for_test,
};

/// One GATT OTA frame: index, 16 payload bytes and the trailing CRC-16.
const GATT_FRAME_LEN: usize = 20;
/// L2CAP length the radio reports for a 20-byte ATT write.
const GATT_L2CAP_LEN: u16 = 23;
const STAGING: u32 = 0x40000;
const READY_FLAG_ADDR: u32 = 0x3f000;
const READY_FLAG: u8 = 0xa5;

static SWITCH_OTA_STARTED: AtomicU32 = AtomicU32::new(0);
static SWITCH_PRE_REBOOT_SUCCESS: AtomicU32 = AtomicU32::new(0);
static SENSOR_OTA_STARTED: AtomicU32 = AtomicU32::new(0);
static SENSOR_PRE_REBOOT_FAILURE: AtomicU32 = AtomicU32::new(0);

/// The OTA globals are process-wide, so the lifecycle tests must not interleave.
static OTA_SERIAL: Mutex<()> = Mutex::new(());

fn ota_reset() {
    FakeFlash::reset();
    fake_clock::reset();
    ota_engine_reset_for_test();
    tlsr8266_platform::set_paired_login_for_test(true);
    SWITCH_OTA_STARTED.store(0, Ordering::Relaxed);
    SWITCH_PRE_REBOOT_SUCCESS.store(0, Ordering::Relaxed);
    SENSOR_OTA_STARTED.store(0, Ordering::Relaxed);
    SENSOR_PRE_REBOOT_FAILURE.store(0, Ordering::Relaxed);
}

fn gatt_frame(index: u16, payload: &[u8; 16]) -> [u8; GATT_FRAME_LEN] {
    let mut frame = [0u8; GATT_FRAME_LEN];
    frame[0..2].copy_from_slice(&index.to_le_bytes());
    frame[2..18].copy_from_slice(payload);
    let crc = crc16(&frame[0..18]).to_le_bytes();
    frame[18..20].copy_from_slice(&crc);
    frame
}

fn final_frame(index: u16) -> [u8; 4] {
    let mut frame = [0u8; 4];
    frame[0..2].copy_from_slice(&index.to_le_bytes());
    let crc = crc16(&frame[0..2]).to_le_bytes();
    frame[2..4].copy_from_slice(&crc);
    frame
}

fn ready_flag() -> u8 {
    let mut value = [0u8; 1];
    FakeFlash::read_slice(READY_FLAG_ADDR, &mut value);
    value[0]
}

/// Drive the connection slot until the terminate countdown reboots.
fn poll_until_disconnect<P: Product>() {
    for slot in 0..6 {
        let plan = ota_poll_connection_slot_for_test::<P>(0);
        let disconnected = matches!(plan, tlsr8266_radio::ConnectionPlan::Disconnect);
        assert_eq!(
            disconnected,
            slot == 5,
            "the countdown reboots on the sixth slot"
        );
    }
}

/// A successful GATT transfer reaches the product as `OtaStarted` and
/// `OtaSuccess`, and arms the boot-time sentinel.
#[test]
fn gatt_ota_success_lifecycle_reaches_the_product() {
    let _serial = OTA_SERIAL.lock().unwrap_or_else(|error| error.into_inner());
    ota_reset();

    // Three 16-byte chunks carrying a real header: the boot-flag word sits at
    // header offset 8 (chunk 0's payload) and the image-size word at offset 0x18
    // (chunk 1's payload), advertising exactly 48 bytes.
    for index in 0..3u16 {
        let mut payload = [0x40 + index as u8; 16];
        if index == 0 {
            payload[8..12].copy_from_slice(&START_UP_FLAG.to_le_bytes());
        }
        if index == 1 {
            payload[8..12].copy_from_slice(&48u32.to_le_bytes());
        }
        ota_gatt_on_write_for_test::<DummySwitch>(GATT_L2CAP_LEN, &gatt_frame(index, &payload));
    }
    ota_gatt_on_write_for_test::<DummySwitch>(7, &final_frame(3));

    assert!(matches!(
        ota_poll_connection_slot_for_test::<DummySwitch>(0),
        tlsr8266_radio::ConnectionPlan::SkipToNextEvent
    ));
    assert_eq!(
        SWITCH_OTA_STARTED.load(Ordering::Relaxed),
        1,
        "the session start reaches the product exactly once"
    );

    // The initiator reads the result, then the terminate handshake runs.
    ota_gatt_on_read_for_test();
    poll_until_disconnect::<DummySwitch>();

    assert_eq!(SWITCH_PRE_REBOOT_SUCCESS.load(Ordering::Relaxed), 1);
    assert_eq!(
        ready_flag(),
        READY_FLAG,
        "the Ok finish arms the boot-time sentinel"
    );

    ota_reset();
    tlsr8266_platform::set_paired_login_for_test(false);
}

/// A corrupt GATT frame reaches the product as `OtaStarted` and `OtaFailure`,
/// and discards the staged image.
#[test]
fn gatt_ota_failure_lifecycle_reaches_the_product() {
    let _serial = OTA_SERIAL.lock().unwrap_or_else(|error| error.into_inner());
    ota_reset();

    let mut frame = gatt_frame(0, &[0x5a; 16]);
    frame[18] ^= 0xff;
    ota_gatt_on_write_for_test::<DummySensor>(GATT_L2CAP_LEN, &frame);

    assert!(matches!(
        ota_poll_connection_slot_for_test::<DummySensor>(0),
        tlsr8266_radio::ConnectionPlan::SkipToNextEvent
    ));
    assert_eq!(SENSOR_OTA_STARTED.load(Ordering::Relaxed), 1);

    ota_gatt_on_read_for_test();
    poll_until_disconnect::<DummySensor>();

    assert_eq!(SENSOR_PRE_REBOOT_FAILURE.load(Ordering::Relaxed), 1);
    let mut staged = [0u8; 4];
    FakeFlash::read_slice(STAGING, &mut staged);
    assert_eq!(
        staged, [0xff; 4],
        "a failed transfer discards the staged image"
    );

    ota_reset();
    tlsr8266_platform::set_paired_login_for_test(false);
}
