use std::sync::atomic::{AtomicU32, Ordering};

use mesh_protocol::packet_types::{Packet, PacketL2capHead};
use tlsr8266_platform::api::{
    MeshRequest, MeshResponse, Platform, PlatformEvent, Product, ProductResult, RebootIndication,
    StatusRequest, StatusResponse, UartRequest, UartResponse,
};
use tlsr8266_platform::coex::PlatformRadio;
use tlsr8266_platform::gatt::{AttrBinding, PlatformGatt};
use tlsr8266_platform::runtime::PlatformTaskSet;
use tlsr8266_radio::{AttrPermissions, AttrRole, AttrUuid, CompiledAttr, FrameIngressTag};
use tlsr8266_radio::{
    GattBackend, GattReadKind, GattReadOutcome, GattReadRequest, GattServer, GattWriteKind,
    GattWriteOutcome, GattWriteRequest, RadioCoexistence, RadioFrame,
};

static SWITCH_EVENT_COUNT: AtomicU32 = AtomicU32::new(0);
static SWITCH_REBOOT_COUNT: AtomicU32 = AtomicU32::new(0);
static SENSOR_EVENT_COUNT: AtomicU32 = AtomicU32::new(0);
static SENSOR_REBOOT_COUNT: AtomicU32 = AtomicU32::new(0);

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum DummySwitchGattId {
    OnOff,
}

struct DummySwitch;

static DUMMY_SWITCH_PROFILE: [CompiledAttr<AttrBinding<DummySwitchGattId>>; 1] = [CompiledAttr {
    role: AttrRole::CharacteristicValue {
        permissions: AttrPermissions {
            read: true,
            write: true,
            write_without_rsp: true,
        },
    },
    uuid: AttrUuid::Uuid16(0x2a56),
    len: 1,
    max_len: 1,
    binding: AttrBinding::Product(DummySwitchGattId::OnOff),
}];

impl Product for DummySwitch {
    type GattId = DummySwitchGattId;
    const PROFILE: &'static [CompiledAttr<AttrBinding<Self::GattId>>] = &DUMMY_SWITCH_PROFILE;

    fn on_mesh(request: MeshRequest<'_>, response: &mut MeshResponse) -> ProductResult {
        if request.payload == b"switch" {
            response.payload[0..6].copy_from_slice(b"switch");
            response.len = 6;
            ProductResult::Reply
        } else {
            ProductResult::Ignored
        }
    }

    fn on_uart(_request: UartRequest<'_>, response: &mut UartResponse) -> ProductResult {
        response.payload[0] = 1;
        response.len = 1;
        ProductResult::Handled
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

    fn on_status(request: StatusRequest, response: &mut StatusResponse) -> ProductResult {
        response.payload[0..4].copy_from_slice(&request.tick.to_le_bytes());
        response.len = 4;
        ProductResult::Handled
    }

    fn on_event(event: PlatformEvent) {
        match event {
            PlatformEvent::Connected | PlatformEvent::OtaStarted => {
                SWITCH_EVENT_COUNT.fetch_add(1, Ordering::Relaxed);
            }
            _ => {}
        }
        match event {
            PlatformEvent::OtaStarted => {
                SWITCH_OTA_STARTED.fetch_add(1, Ordering::Relaxed);
            }
            PlatformEvent::OtaCompleted => {
                SWITCH_OTA_COMPLETED.fetch_add(1, Ordering::Relaxed);
            }
            _ => {}
        }
    }

    fn on_pre_reboot(indication: RebootIndication) {
        SWITCH_REBOOT_COUNT.fetch_add(1, Ordering::Relaxed);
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

static DUMMY_SENSOR_PROFILE: [CompiledAttr<AttrBinding<DummySensorGattId>>; 2] = [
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
        binding: AttrBinding::Product(DummySensorGattId::Temperature),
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
        binding: AttrBinding::Product(DummySensorGattId::Humidity),
    },
];

impl Product for DummySensor {
    type GattId = DummySensorGattId;
    const PROFILE: &'static [CompiledAttr<AttrBinding<Self::GattId>>] = &DUMMY_SENSOR_PROFILE;

    fn on_mesh(_request: MeshRequest<'_>, _response: &mut MeshResponse) -> ProductResult {
        ProductResult::Unsupported
    }

    fn on_uart(request: UartRequest<'_>, response: &mut UartResponse) -> ProductResult {
        if request.payload.starts_with(b"sensor") {
            response.payload[0..6].copy_from_slice(b"sensor");
            response.len = 6;
            ProductResult::Reply
        } else {
            ProductResult::Ignored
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

    fn on_gatt_write(id: Self::GattId, _request: GattWriteRequest<'_>) -> GattWriteOutcome {
        match id {
            DummySensorGattId::Temperature | DummySensorGattId::Humidity => {
                GattWriteOutcome::Error(tlsr8266_radio::AttError::WriteNotPermitted)
            }
        }
    }

    fn on_status(request: StatusRequest, response: &mut StatusResponse) -> ProductResult {
        response.payload[0] = (request.tick & 0xff) as u8;
        response.len = 1;
        ProductResult::Handled
    }

    fn on_event(event: PlatformEvent) {
        match event {
            PlatformEvent::Connected | PlatformEvent::OtaFailed => {
                SENSOR_EVENT_COUNT.fetch_add(1, Ordering::Relaxed);
            }
            _ => {}
        }
        match event {
            PlatformEvent::OtaStarted => {
                SENSOR_OTA_STARTED.fetch_add(1, Ordering::Relaxed);
            }
            PlatformEvent::OtaFailed => {
                SENSOR_OTA_FAILED.fetch_add(1, Ordering::Relaxed);
            }
            _ => {}
        }
    }

    fn on_pre_reboot(indication: RebootIndication) {
        SENSOR_REBOOT_COUNT.fetch_add(1, Ordering::Relaxed);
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

#[test]
fn dummy_products_dispatch_and_coexist_without_hook_swapping() {
    let mut mesh_response = MeshResponse::new();
    let mesh_result =
        Platform::<DummySwitch>::on_mesh(MeshRequest::new(b"switch"), &mut mesh_response);
    assert_eq!(mesh_result, ProductResult::Reply);
    assert_eq!(
        &mesh_response.payload[..mesh_response.len as usize],
        b"switch"
    );

    let mut uart_response = UartResponse::new();
    let uart_result =
        Platform::<DummySensor>::on_uart(UartRequest::new(b"sensor"), &mut uart_response);
    assert_eq!(uart_result, ProductResult::Reply);
    assert_eq!(
        &uart_response.payload[..uart_response.len as usize],
        b"sensor"
    );

    let mut status_response = StatusResponse::new();
    assert_eq!(
        Platform::<DummySwitch>::on_status(StatusRequest::new(0x1234_5678), &mut status_response,),
        ProductResult::Handled,
    );
    assert_eq!(&status_response.payload[..4], &0x1234_5678u32.to_le_bytes());

    Platform::<DummySwitch>::on_event(PlatformEvent::Connected);
    Platform::<DummySensor>::on_event(PlatformEvent::OtaFailed);
    Platform::<DummySwitch>::on_pre_reboot(RebootIndication::OtaSuccess);
    Platform::<DummySensor>::on_pre_reboot(RebootIndication::OtaFailure);
    assert_eq!(SWITCH_EVENT_COUNT.load(Ordering::Relaxed), 1);
    assert_eq!(SENSOR_EVENT_COUNT.load(Ordering::Relaxed), 1);
    assert_eq!(SWITCH_REBOOT_COUNT.load(Ordering::Relaxed), 1);
    assert_eq!(SENSOR_REBOOT_COUNT.load(Ordering::Relaxed), 1);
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

use mesh_protocol::mesh_types::{
    LGT_CMD_CONFIG_DEV_ADDR, LGT_CMD_LIGHT_CONFIG_GRP, LGT_CMD_LIGHT_ONOFF, LGT_CMD_SET_LIGHT,
    LIGHT_ADD_GRP_PARAM, LIGHT_DEL_GRP_PARAM,
};
use tlsr8266_platform::mesh::legacy::{decode_admin, AdminCommand};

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
/// [`DummySwitch`] answers the canonical payload by its own rule (it has neither
/// lamp nor group semantics, so the administration bytes are `Ignored`) and
/// still `Reply`s with `b"switch"` to its own payload, while [`DummySensor`]
/// reports `Unsupported` for the same bytes.
#[test]
fn non_light_products_own_their_mesh_semantics() {
    // The canonical `[op, params…]` payload `app.rs` builds for the group-add
    // frame decoded above.
    let mut payload = [0u8; 17];
    payload[0] = LGT_CMD_LIGHT_CONFIG_GRP;
    payload[1] = LIGHT_ADD_GRP_PARAM;
    payload[2] = 0x34;
    payload[3] = 0x12;

    let mut response = MeshResponse::new();
    assert_eq!(
        Platform::<DummySwitch>::on_mesh(MeshRequest::new(&payload), &mut response),
        ProductResult::Ignored,
        "the switch owns neither lamp nor group frames",
    );
    assert_eq!(response.len, 0, "an ignored frame builds no reply");

    assert_eq!(
        Platform::<DummySensor>::on_mesh(MeshRequest::new(&payload), &mut response),
        ProductResult::Unsupported,
        "the sensor refuses every mesh payload",
    );

    assert_eq!(
        Platform::<DummySwitch>::on_mesh(MeshRequest::new(b"switch"), &mut response),
        ProductResult::Reply,
    );
    assert_eq!(&response.payload[..response.len as usize], b"switch");
}

#[test]
fn independent_profiles_and_gatt_servers_coexist() {
    let switch_profile = PlatformGatt::<DummySwitch>::profile_view(&SWITCH_PLATFORM_PROFILE);
    let sensor_profile = PlatformGatt::<DummySensor>::profile_view(&SENSOR_PLATFORM_PROFILE);

    assert_eq!(switch_profile.platform.len(), 1);
    assert_eq!(switch_profile.product.len(), 1);
    assert_eq!(sensor_profile.platform.len(), 1);
    assert_eq!(sensor_profile.product.len(), 2);

    let _switch_server = GattServer::<PlatformGatt<DummySwitch>>::new(switch_profile);
    let _sensor_server = GattServer::<PlatformGatt<DummySensor>>::new(sensor_profile);

    let mut switch_read = [0u8; 4];
    let switch_outcome = PlatformGatt::<DummySwitch>::read(
        AttrBinding::Product(DummySwitchGattId::OnOff),
        GattReadRequest {
            handle: 2,
            kind: GattReadKind::Read,
            out: &mut switch_read,
        },
    );
    assert_eq!(switch_outcome, GattReadOutcome::Value(1));
    assert_eq!(switch_read[0], 1);

    let sensor_write = PlatformGatt::<DummySensor>::write(
        AttrBinding::Product(DummySensorGattId::Temperature),
        GattWriteRequest {
            handle: 2,
            kind: GattWriteKind::Request,
            l2cap_len: 0,
            payload: &[],
        },
    );
    assert_eq!(
        sensor_write,
        GattWriteOutcome::Error(tlsr8266_radio::AttError::WriteNotPermitted),
    );

    let cccd = PlatformGatt::<DummySwitch>::read(
        AttrBinding::Cccd,
        GattReadRequest {
            handle: 1,
            kind: GattReadKind::Read,
            out: &mut switch_read,
        },
    );
    assert_eq!(cccd, GattReadOutcome::Value(2));
}

#[test]
fn auxiliary_placeholder_has_no_shadow_queue() {
    let frame = RadioFrame {
        tag: FrameIngressTag::GattBridge,
        rf_validated: false,
        packet: packet(),
    };

    assert!(PlatformRadio::<DummySwitch>::submit_aux_frame(frame).is_ok());
    assert!(PlatformRadio::<DummySensor>::submit_aux_frame(frame).is_ok());

    assert!(matches!(
        PlatformRadio::<DummySwitch>::on_aux_receive(
            &frame,
            tlsr8266_radio::RxContext {
                rssi: 1,
                channel: 39,
                rx_tick: 100,
            },
        ),
        tlsr8266_radio::RadioAction::Ignore,
    ));
}

#[test]
fn cccd_write_is_stored_and_read_back() {
    // A CCCD write must persist. Acknowledging it and reading back zeros leaves
    // every subscription silently dead (epic #111 audit, F-5/#116).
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
use mesh_protocol::mesh_types::START_UP_FLAG;
use tlsr8266_hal::drivers::flash::fake_flash::FakeFlash;
use tlsr8266_hal::mcu::clock::fake_clock;
use tlsr8266_platform::ota;

/// One GATT OTA frame: index, 16 payload bytes and the trailing CRC-16.
const GATT_FRAME_LEN: usize = 20;
/// L2CAP length the radio reports for a 20-byte ATT write.
const GATT_L2CAP_LEN: u16 = 23;
const STAGING: u32 = 0x40000;
const READY_FLAG_ADDR: u32 = 0x3f000;
const READY_FLAG: u8 = 0xa5;

static SWITCH_OTA_STARTED: AtomicU32 = AtomicU32::new(0);
static SWITCH_OTA_COMPLETED: AtomicU32 = AtomicU32::new(0);
static SWITCH_PRE_REBOOT_SUCCESS: AtomicU32 = AtomicU32::new(0);
static SENSOR_OTA_STARTED: AtomicU32 = AtomicU32::new(0);
static SENSOR_OTA_FAILED: AtomicU32 = AtomicU32::new(0);
static SENSOR_PRE_REBOOT_FAILURE: AtomicU32 = AtomicU32::new(0);

/// The OTA globals are process-wide, so the lifecycle tests must not interleave.
static OTA_SERIAL: Mutex<()> = Mutex::new(());

fn ota_reset() {
    FakeFlash::reset();
    fake_clock::reset();
    ota::engine::reset_for_test();
    tlsr8266_platform::set_paired_login(true);
    SWITCH_OTA_STARTED.store(0, Ordering::Relaxed);
    SWITCH_OTA_COMPLETED.store(0, Ordering::Relaxed);
    SWITCH_PRE_REBOOT_SUCCESS.store(0, Ordering::Relaxed);
    SENSOR_OTA_STARTED.store(0, Ordering::Relaxed);
    SENSOR_OTA_FAILED.store(0, Ordering::Relaxed);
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
        let plan = ota::poll_connection_slot::<P>(0);
        let disconnected = matches!(plan, tlsr8266_radio::ConnectionPlan::Disconnect);
        assert_eq!(
            disconnected,
            slot == 5,
            "the countdown reboots on the sixth slot"
        );
    }
}

/// A successful GATT transfer reaches the product as `OtaStarted`,
/// `OtaCompleted` and `OtaSuccess`, and arms the boot-time sentinel.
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
        ota::gatt::on_write::<DummySwitch>(GATT_L2CAP_LEN, &gatt_frame(index, &payload));
    }
    ota::gatt::on_write::<DummySwitch>(7, &final_frame(3));

    assert!(matches!(
        ota::poll_connection_slot::<DummySwitch>(0),
        tlsr8266_radio::ConnectionPlan::SkipToNextEvent
    ));
    assert_eq!(
        SWITCH_OTA_STARTED.load(Ordering::Relaxed),
        1,
        "the session start reaches the product exactly once"
    );

    // The initiator reads the result, then the terminate handshake runs.
    ota::gatt::on_read();
    poll_until_disconnect::<DummySwitch>();

    assert_eq!(SWITCH_OTA_COMPLETED.load(Ordering::Relaxed), 1);
    assert_eq!(SWITCH_PRE_REBOOT_SUCCESS.load(Ordering::Relaxed), 1);
    assert_eq!(
        ready_flag(),
        READY_FLAG,
        "the Ok finish arms the boot-time sentinel"
    );

    ota_reset();
    tlsr8266_platform::set_paired_login(false);
}

/// A corrupt GATT frame reaches the product as `OtaStarted`, `OtaFailed` and
/// `OtaFailure`, and discards the staged image.
#[test]
fn gatt_ota_failure_lifecycle_reaches_the_product() {
    let _serial = OTA_SERIAL.lock().unwrap_or_else(|error| error.into_inner());
    ota_reset();

    let mut frame = gatt_frame(0, &[0x5a; 16]);
    frame[18] ^= 0xff;
    ota::gatt::on_write::<DummySensor>(GATT_L2CAP_LEN, &frame);

    assert!(matches!(
        ota::poll_connection_slot::<DummySensor>(0),
        tlsr8266_radio::ConnectionPlan::SkipToNextEvent
    ));
    assert_eq!(SENSOR_OTA_STARTED.load(Ordering::Relaxed), 1);

    ota::gatt::on_read();
    poll_until_disconnect::<DummySensor>();

    assert_eq!(SENSOR_OTA_FAILED.load(Ordering::Relaxed), 1);
    assert_eq!(SENSOR_PRE_REBOOT_FAILURE.load(Ordering::Relaxed), 1);
    let mut staged = [0u8; 4];
    FakeFlash::read_slice(STAGING, &mut staged);
    assert_eq!(
        staged, [0xff; 4],
        "a failed transfer discards the staged image"
    );

    ota_reset();
    tlsr8266_platform::set_paired_login(false);
}
