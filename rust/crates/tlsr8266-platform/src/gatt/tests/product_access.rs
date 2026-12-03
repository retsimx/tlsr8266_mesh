//! The per-direction access gate: `LoginRequired` rows refused with ATT `0x08`
//! before the product is called, `Open` rows always callable, and the two
//! outcomes the product cannot produce itself (a deferred read, a refused write
//! command).

use super::product_service::{
    fixture_read, fixture_read_by_type128, fixture_server, reset_fixture_product, FIXTURE_READS,
    FIXTURE_SERVICE_UUID, FIXTURE_STATE_UUID, FIXTURE_WRITES, READ_ONLY, READ_WRITE,
};
use super::*;
use crate::api::{MeshRequest, MeshResponse, Product, ProductAttribute};
use crate::gatt::{Access, AttrBinding};
use core::sync::atomic::{AtomicU32, Ordering};
use tlsr8266_radio::{AttrPermissions, AttrRole, AttrUuid, GattReadOutcome, GattWriteOutcome};

fn assert_att_error_at_handle(
    response: Option<Packet>,
    request_opcode: u8,
    handle: u16,
    reason: u8,
) {
    let response = response.expect("expected an ATT error response");
    let rsp = response.att_err_rsp();
    assert_eq!(rsp.opcode, 0x01, "error response opcode");
    assert_eq!(rsp.err_opcode, request_opcode, "failed request opcode");
    let err_handle = rsp.err_handle;
    assert_eq!(err_handle, handle, "failed request handle");
    assert_eq!(rsp.err_reason, reason, "ATT error reason");
}

// --- the open product: one always-callable value at handle 31 ---------------

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum OpenGattId {
    Value,
}

struct OpenProduct;

static OPEN_READS: AtomicU32 = AtomicU32::new(0);
static OPEN_WRITES: AtomicU32 = AtomicU32::new(0);

static OPEN_PROFILE: [ProductAttribute<OpenGattId>; 3] = [
    ProductAttribute {
        role: AttrRole::PrimaryService { end_handle: 31 },
        uuid: AttrUuid::Uuid16(0x2800),
        len: 16,
        max_len: 16,
        binding: AttrBinding::ConstValue(&FIXTURE_SERVICE_UUID),
    },
    ProductAttribute {
        role: AttrRole::CharacteristicDecl {
            properties: 0x0a,
            value_handle: 31,
        },
        uuid: AttrUuid::Uuid16(0x2803),
        len: 1,
        max_len: 1,
        binding: AttrBinding::Static,
    },
    ProductAttribute {
        role: AttrRole::CharacteristicValue {
            permissions: READ_WRITE,
        },
        uuid: AttrUuid::Uuid16(0x2a57),
        len: 1,
        max_len: 1,
        binding: AttrBinding::Product {
            id: OpenGattId::Value,
            read: Access::Open,
            write: Access::Open,
        },
    },
];

impl Product for OpenProduct {
    type GattId = OpenGattId;
    const PROFILE: &'static [ProductAttribute<Self::GattId>] = &OPEN_PROFILE;

    fn on_mesh(_request: MeshRequest, _response: &mut MeshResponse) {}

    fn on_gatt_read(
        _id: Self::GattId,
        request: tlsr8266_radio::GattReadRequest<'_>,
    ) -> GattReadOutcome {
        OPEN_READS.fetch_add(1, Ordering::Relaxed);
        request.out[0] = 0x5a;
        GattReadOutcome::Value(1)
    }

    fn on_gatt_write(
        _id: Self::GattId,
        _request: tlsr8266_radio::GattWriteRequest<'_>,
    ) -> GattWriteOutcome {
        OPEN_WRITES.fetch_add(1, Ordering::Relaxed);
        GattWriteOutcome::Accepted
    }
}

fn open_server() -> GattServer<PlatformGatt<OpenProduct>> {
    GattServer::new(PlatformGatt::<OpenProduct>::legacy_profile())
}

#[test]
fn login_required_product_write_is_rejected_before_login() {
    let _serial = serial();
    reset_gatt();
    reset_fixture_product();
    OPEN_READS.store(0, Ordering::Relaxed);
    OPEN_WRITES.store(0, Ordering::Relaxed);
    crate::mesh::security::reset_security_state_for_test();

    // Unauthenticated: a LoginRequired write is refused with 0x08 and the
    // product is never called.
    assert_att_error_at_handle(
        fixture_server().handle_packet(&att_packet(0x12, 4, 31, &[0x01])),
        0x12,
        31,
        0x08,
    );
    assert_eq!(
        FIXTURE_WRITES.load(Ordering::Relaxed),
        0,
        "the product must not be called for a refused write"
    );

    // Unauthenticated: a LoginRequired read is refused the same way.
    assert_att_error_at_handle(
        fixture_server().handle_packet(&att_packet(0x0a, 3, 31, &[])),
        0x0a,
        31,
        0x08,
    );
    assert_eq!(
        FIXTURE_READS.load(Ordering::Relaxed),
        0,
        "the product must not be called for a refused read"
    );

    // An Open row is called in both states.
    let read = open_server()
        .handle_packet(&att_packet(0x0a, 3, 31, &[]))
        .expect("open read response");
    assert_eq!(read.att_read_rsp().opcode, 0x0b);
    assert_eq!(read.att_read_rsp().value[0], 0x5a);
    let ack = open_server()
        .handle_packet(&att_packet(0x12, 4, 31, &[0x01]))
        .expect("open write response");
    assert_eq!(ack.att_write_rsp().opcode, 0x13);
    assert_eq!(OPEN_READS.load(Ordering::Relaxed), 1);
    assert_eq!(OPEN_WRITES.load(Ordering::Relaxed), 1);

    // After login both LoginRequired directions reach the product.
    crate::mesh::security::set_paired_login(true);
    let ack = fixture_server()
        .handle_packet(&att_packet(0x12, 4, 31, &[0x01]))
        .expect("authenticated write response");
    assert_eq!(ack.att_write_rsp().opcode, 0x13);
    assert_eq!(fixture_read(31).as_deref(), Some(&[0x01][..]));
    assert_eq!(FIXTURE_WRITES.load(Ordering::Relaxed), 1);
    assert_eq!(FIXTURE_READS.load(Ordering::Relaxed), 1);

    let read = open_server()
        .handle_packet(&att_packet(0x0a, 3, 31, &[]))
        .expect("open read after login");
    assert_eq!(read.att_read_rsp().opcode, 0x0b);
    let ack = open_server()
        .handle_packet(&att_packet(0x12, 4, 31, &[0x01]))
        .expect("open write after login");
    assert_eq!(ack.att_write_rsp().opcode, 0x13);
    assert_eq!(OPEN_READS.load(Ordering::Relaxed), 2);
    assert_eq!(OPEN_WRITES.load(Ordering::Relaxed), 2);

    crate::mesh::security::reset_security_state_for_test();
    reset_gatt();
}

#[test]
fn login_required_read_by_type_is_skipped() {
    let _serial = serial();
    reset_gatt();
    reset_fixture_product();
    crate::mesh::security::reset_security_state_for_test();

    // Before login the gated row is skipped, so nothing matches and the server
    // answers Attribute Not Found for the requested start handle.
    assert_att_error_at_handle(
        fixture_read_by_type128(0x001d, 0xffff, &FIXTURE_STATE_UUID),
        0x08,
        0x001d,
        0x0a,
    );
    assert_eq!(
        FIXTURE_READS.load(Ordering::Relaxed),
        0,
        "Read By Type must not call the product before login"
    );

    crate::mesh::security::set_paired_login(true);
    let response = fixture_read_by_type128(0x001d, 0xffff, &FIXTURE_STATE_UUID)
        .expect("read by type response");
    let rsp = response.att_read_rsp();
    assert_eq!(rsp.opcode, 0x09);
    assert_eq!(rsp.value[0], 3, "entry: handle(2) + one value byte");
    assert_eq!(u16::from_le_bytes([rsp.value[1], rsp.value[2]]), 31);
    assert_eq!(rsp.value[3], 0, "the fixture state starts at zero");
    assert_eq!(FIXTURE_READS.load(Ordering::Relaxed), 1);

    crate::mesh::security::reset_security_state_for_test();
    reset_gatt();
}

// --- the write-command product: a refused command is silent -----------------

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum CommandGattId {
    Value,
}

struct CommandProduct;

static COMMAND_WRITES: AtomicU32 = AtomicU32::new(0);

/// One write-without-response row, gated in the write direction: a Write
/// Command reaches the access check, so the refusal has to be silent.
static COMMAND_PROFILE: [ProductAttribute<CommandGattId>; 3] = [
    ProductAttribute {
        role: AttrRole::PrimaryService { end_handle: 31 },
        uuid: AttrUuid::Uuid16(0x2800),
        len: 16,
        max_len: 16,
        binding: AttrBinding::ConstValue(&FIXTURE_SERVICE_UUID),
    },
    ProductAttribute {
        role: AttrRole::CharacteristicDecl {
            properties: 0x04, // WRITE_WITHOUT_RSP
            value_handle: 31,
        },
        uuid: AttrUuid::Uuid16(0x2803),
        len: 1,
        max_len: 1,
        binding: AttrBinding::Static,
    },
    ProductAttribute {
        role: AttrRole::CharacteristicValue {
            permissions: AttrPermissions {
                read: false,
                write: false,
                write_without_rsp: true,
            },
        },
        uuid: AttrUuid::Uuid16(0x2a59),
        len: 1,
        max_len: 1,
        binding: AttrBinding::Product {
            id: CommandGattId::Value,
            read: Access::LoginRequired,
            write: Access::LoginRequired,
        },
    },
];

impl Product for CommandProduct {
    type GattId = CommandGattId;
    const PROFILE: &'static [ProductAttribute<Self::GattId>] = &COMMAND_PROFILE;

    fn on_mesh(_request: MeshRequest, _response: &mut MeshResponse) {}

    fn on_gatt_write(
        _id: Self::GattId,
        _request: tlsr8266_radio::GattWriteRequest<'_>,
    ) -> GattWriteOutcome {
        COMMAND_WRITES.fetch_add(1, Ordering::Relaxed);
        GattWriteOutcome::Accepted
    }
}

#[test]
fn refused_write_command_is_silent_and_skips_the_product() {
    let _serial = serial();
    reset_gatt();
    COMMAND_WRITES.store(0, Ordering::Relaxed);
    crate::mesh::security::reset_security_state_for_test();

    let server: GattServer<PlatformGatt<CommandProduct>> =
        GattServer::new(PlatformGatt::<CommandProduct>::legacy_profile());

    // ATT forbids a response to a Write Command, so the 0x08 refusal produces
    // no packet at all — but the product still must not be called.
    assert!(
        server
            .handle_packet(&att_packet(0x52, 4, 31, &[0x01]))
            .is_none(),
        "a refused write command is silent on the wire"
    );
    assert_eq!(
        COMMAND_WRITES.load(Ordering::Relaxed),
        0,
        "the product must not be called before login"
    );

    // After login the same command still answers nothing, but now it lands.
    crate::mesh::security::set_paired_login(true);
    assert!(
        server
            .handle_packet(&att_packet(0x52, 4, 31, &[0x01]))
            .is_none(),
        "a write command never has a response"
    );
    assert_eq!(COMMAND_WRITES.load(Ordering::Relaxed), 1);

    crate::mesh::security::reset_security_state_for_test();
    reset_gatt();
}

// --- the deferred product: a read the product cannot complete ---------------

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum DeferredGattId {
    Value,
}

struct DeferredProduct;

static DEFERRED_PROFILE: [ProductAttribute<DeferredGattId>; 3] = [
    ProductAttribute {
        role: AttrRole::PrimaryService { end_handle: 31 },
        uuid: AttrUuid::Uuid16(0x2800),
        len: 16,
        max_len: 16,
        binding: AttrBinding::ConstValue(&FIXTURE_SERVICE_UUID),
    },
    ProductAttribute {
        role: AttrRole::CharacteristicDecl {
            properties: 0x02,
            value_handle: 31,
        },
        uuid: AttrUuid::Uuid16(0x2803),
        len: 1,
        max_len: 1,
        binding: AttrBinding::Static,
    },
    ProductAttribute {
        role: AttrRole::CharacteristicValue {
            permissions: READ_ONLY,
        },
        uuid: AttrUuid::Uuid16(0x2a58),
        len: 1,
        max_len: 1,
        binding: AttrBinding::Product {
            id: DeferredGattId::Value,
            read: Access::Open,
            write: Access::Open,
        },
    },
];

impl Product for DeferredProduct {
    type GattId = DeferredGattId;
    const PROFILE: &'static [ProductAttribute<Self::GattId>] = &DEFERRED_PROFILE;

    fn on_mesh(_request: MeshRequest, _response: &mut MeshResponse) {}

    fn on_gatt_read(
        _id: Self::GattId,
        _request: tlsr8266_radio::GattReadRequest<'_>,
    ) -> GattReadOutcome {
        GattReadOutcome::Deferred
    }
}

#[test]
fn product_deferred_read_is_not_permitted() {
    let _serial = serial();
    reset_gatt();

    // The row is Open, so the login gate is not what refuses it: a product
    // cannot complete a deferred read, so the platform answers 0x02.
    let server: GattServer<PlatformGatt<DeferredProduct>> =
        GattServer::new(PlatformGatt::<DeferredProduct>::legacy_profile());
    assert_att_error_at_handle(
        server.handle_packet(&att_packet(0x0a, 3, 31, &[])),
        0x0a,
        31,
        0x02,
    );
}
