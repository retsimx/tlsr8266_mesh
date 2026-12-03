//! The four-row fixture product service at handles 29–32: the profile the
//! validator runs against, its product double and full GATT discovery.
//!
//! The appended-product smoke test lives here too: it proves a product slice is
//! served after the platform table and reaches the product.

use super::*;
use crate::api::{MeshRequest, MeshResponse, Product, ProductAttribute};
use crate::gatt::{Access, AttrBinding, PRODUCT_FIRST_HANDLE};
use core::sync::atomic::{AtomicU32, Ordering};
use mesh_protocol::service::TELINK_SPP_UUID_SERVICE;
use tlsr8266_radio::{
    AttError, AttrPermissions, AttrRole, AttrUuid, GattReadOutcome, GattWriteOutcome,
};

// --- product slice: the fixture service at handles 29..=32 ------------------

/// Service UUID of the product fixture service, little-endian like
/// `mesh_protocol::service` (canonical `8f3e0001-5a1d-4c3b-9e2f-6b7a1c0d2e3f`).
pub(super) static FIXTURE_SERVICE_UUID: [u8; 16] = [
    0x3f, 0x2e, 0x0d, 0x1c, 0x7a, 0x6b, 0x2f, 0x9e, 0x3b, 0x4c, 0x1d, 0x5a, 0x01, 0x00, 0x3e, 0x8f,
];

/// State characteristic UUID (canonical `8f3e0002-5a1d-4c3b-9e2f-6b7a1c0d2e3f`).
pub(super) static FIXTURE_STATE_UUID: [u8; 16] = [
    0x3f, 0x2e, 0x0d, 0x1c, 0x7a, 0x6b, 0x2f, 0x9e, 0x3b, 0x4c, 0x1d, 0x5a, 0x02, 0x00, 0x3e, 0x8f,
];

pub(super) const READ_ONLY: AttrPermissions = AttrPermissions {
    read: true,
    write: false,
    write_without_rsp: false,
};

pub(super) const READ_WRITE: AttrPermissions = AttrPermissions {
    read: true,
    write: true,
    write_without_rsp: false,
};

// --- validator matrix -------------------------------------------------------

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum FixtureGattId {
    State,
    StateCccd,
}

/// The four-row product fixture: primary service 29, declaration 30, state value
/// 31 and its client-configuration descriptor 32.
pub(super) static FIXTURE_PROFILE: [ProductAttribute<FixtureGattId>; 4] = [
    ProductAttribute {
        role: AttrRole::PrimaryService { end_handle: 32 },
        uuid: AttrUuid::Uuid16(0x2800),
        len: 16,
        max_len: 16,
        binding: AttrBinding::ConstValue(&FIXTURE_SERVICE_UUID),
    },
    ProductAttribute {
        role: AttrRole::CharacteristicDecl {
            properties: 0x1a,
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
        uuid: AttrUuid::Uuid128(&FIXTURE_STATE_UUID),
        len: 1,
        max_len: 1,
        binding: AttrBinding::Product {
            id: FixtureGattId::State,
            read: Access::LoginRequired,
            write: Access::LoginRequired,
        },
    },
    ProductAttribute {
        role: AttrRole::Descriptor {
            permissions: READ_WRITE,
        },
        uuid: AttrUuid::Uuid16(0x2902),
        len: 2,
        max_len: 2,
        binding: AttrBinding::Product {
            id: FixtureGattId::StateCccd,
            read: Access::LoginRequired,
            write: Access::LoginRequired,
        },
    },
];

// --- the fixture product ----------------------------------------------------

static FIXTURE_STATE: AtomicU32 = AtomicU32::new(0);
static FIXTURE_CCCD: AtomicU32 = AtomicU32::new(0);
pub(super) static FIXTURE_READS: AtomicU32 = AtomicU32::new(0);
pub(super) static FIXTURE_WRITES: AtomicU32 = AtomicU32::new(0);

/// Restore the fixture product's state and counters.
pub(super) fn reset_fixture_product() {
    FIXTURE_STATE.store(0, Ordering::Relaxed);
    FIXTURE_CCCD.store(0, Ordering::Relaxed);
    FIXTURE_READS.store(0, Ordering::Relaxed);
    FIXTURE_WRITES.store(0, Ordering::Relaxed);
}

pub(super) struct FixtureProduct;

impl Product for FixtureProduct {
    type GattId = FixtureGattId;
    const PROFILE: &'static [ProductAttribute<Self::GattId>] = &FIXTURE_PROFILE;

    fn on_mesh(_request: MeshRequest, _response: &mut MeshResponse) {}

    fn on_gatt_read(
        id: Self::GattId,
        request: tlsr8266_radio::GattReadRequest<'_>,
    ) -> GattReadOutcome {
        FIXTURE_READS.fetch_add(1, Ordering::Relaxed);
        match id {
            FixtureGattId::State => {
                request.out[0] = FIXTURE_STATE.load(Ordering::Relaxed) as u8;
                GattReadOutcome::Value(1)
            }
            FixtureGattId::StateCccd => {
                request.out[..2]
                    .copy_from_slice(&(FIXTURE_CCCD.load(Ordering::Relaxed) as u16).to_le_bytes());
                GattReadOutcome::Value(2)
            }
        }
    }

    fn on_gatt_write(
        id: Self::GattId,
        request: tlsr8266_radio::GattWriteRequest<'_>,
    ) -> GattWriteOutcome {
        FIXTURE_WRITES.fetch_add(1, Ordering::Relaxed);
        match id {
            FixtureGattId::State => {
                if request.payload.len() != 1 {
                    return GattWriteOutcome::Error(AttError::InvalidAttributeValueLength);
                }
                FIXTURE_STATE.store(request.payload[0] as u32, Ordering::Relaxed);
                GattWriteOutcome::Accepted
            }
            FixtureGattId::StateCccd => {
                if request.payload.len() != 2 {
                    return GattWriteOutcome::Error(AttError::InvalidAttributeValueLength);
                }
                FIXTURE_CCCD.store(
                    u16::from_le_bytes([request.payload[0], request.payload[1]]) as u32,
                    Ordering::Relaxed,
                );
                GattWriteOutcome::Accepted
            }
        }
    }
}

pub(super) fn fixture_server() -> GattServer<PlatformGatt<FixtureProduct>> {
    GattServer::new(PlatformGatt::<FixtureProduct>::legacy_profile())
}

pub(super) fn fixture_read(handle: u16) -> Option<Vec<u8>> {
    let response = fixture_server().handle_packet(&att_packet(0x0a, 3, handle, &[]))?;
    let len = response.head().l2cap_len as usize - 1;
    let rsp = response.att_read_rsp();
    assert_eq!(rsp.opcode, 0x0b);
    Some(rsp.value[..len].to_vec())
}

pub(super) fn fixture_read_by_type128(start: u16, end: u16, uuid: &[u8; 16]) -> Option<Packet> {
    let mut value = [0u8; 18];
    value[0..2].copy_from_slice(&end.to_le_bytes());
    value[2..18].copy_from_slice(uuid);
    fixture_server().handle_packet(&att_packet(0x08, 21, start, &value))
}

/// One Read By Group Type page for primary services, from `start` to `0xffff`.
///
/// Returns `(start, end, uuid)` per returned service row.
fn read_service_page(start: u16) -> Vec<(u16, u16, Vec<u8>)> {
    let response = fixture_server()
        .handle_packet(&att_packet(0x10, 7, start, &[0xff, 0xff, 0x00, 0x28]))
        .expect("Read By Group Type response");
    let rsp = response.att_read_rsp();
    assert_eq!(rsp.opcode, 0x11);
    let payload_len = response.head().l2cap_len as usize - 1;
    let entry_len = rsp.value[0] as usize;
    let uuid_len = entry_len - 4;
    let mut entries = Vec::new();
    let mut offset = 1;
    while offset + entry_len <= payload_len {
        entries.push((
            u16::from_le_bytes([rsp.value[offset], rsp.value[offset + 1]]),
            u16::from_le_bytes([rsp.value[offset + 2], rsp.value[offset + 3]]),
            rsp.value[offset + 4..offset + 4 + uuid_len].to_vec(),
        ));
        offset += entry_len;
    }
    entries
}

/// One Find Information page: the format byte and `(handle, uuid)` pairs.
fn find_information_page(start: u16, end: u16) -> (u8, Vec<(u16, Vec<u8>)>) {
    let response = fixture_server()
        .handle_packet(&att_packet(0x04, 5, start, &end.to_le_bytes()))
        .expect("Find Information response");
    let rsp = response.att_read_rsp();
    assert_eq!(rsp.opcode, 0x05);
    let payload_len = response.head().l2cap_len as usize - 1;
    let format = rsp.value[0];
    let uuid_len = if format == 1 { 2 } else { 16 };
    let entry_len = 2 + uuid_len;
    let mut entries = Vec::new();
    let mut offset = 1;
    while offset + entry_len <= payload_len {
        entries.push((
            u16::from_le_bytes([rsp.value[offset], rsp.value[offset + 1]]),
            rsp.value[offset + 2..offset + 2 + uuid_len].to_vec(),
        ));
        offset += entry_len;
    }
    (format, entries)
}

// --- the appended open product: a valid three-row service at 29..=31 -------

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum AppendedGattId {
    Blink,
}

static APPENDED_WRITES: AtomicU32 = AtomicU32::new(0);

struct AppendedProduct;

static APPENDED_PROFILE: [ProductAttribute<AppendedGattId>; 3] = [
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
        uuid: AttrUuid::Uuid16(0x2a56),
        len: 1,
        max_len: 1,
        binding: AttrBinding::Product {
            id: AppendedGattId::Blink,
            read: Access::Open,
            write: Access::Open,
        },
    },
];

impl Product for AppendedProduct {
    type GattId = AppendedGattId;
    const PROFILE: &'static [ProductAttribute<Self::GattId>] = &APPENDED_PROFILE;

    fn on_mesh(_request: MeshRequest, _response: &mut MeshResponse) {}

    fn on_gatt_read(
        _id: Self::GattId,
        request: tlsr8266_radio::GattReadRequest<'_>,
    ) -> GattReadOutcome {
        request.out[0] = 0x42;
        GattReadOutcome::Value(1)
    }

    fn on_gatt_write(
        _id: Self::GattId,
        _request: tlsr8266_radio::GattWriteRequest<'_>,
    ) -> GattWriteOutcome {
        APPENDED_WRITES.fetch_add(1, Ordering::Relaxed);
        GattWriteOutcome::Accepted
    }
}

#[test]
fn product_slice_appends_handle_29_and_routes_to_the_product() {
    let _serial = serial();
    reset_gatt();
    APPENDED_WRITES.store(0, Ordering::Relaxed);

    let profile = PlatformGatt::<AppendedProduct>::legacy_profile();
    assert_eq!(PRODUCT_FIRST_HANDLE, 29, "the published first handle");
    assert_eq!(profile.platform.len(), 28);
    assert_eq!(profile.product.len(), 3);
    assert_eq!(profile.total_handles(), 31);
    assert!(matches!(
        profile.get(29).map(|attr| attr.role),
        Some(AttrRole::PrimaryService { end_handle: 31 })
    ));
    assert!(matches!(
        profile.get(31).map(|attr| attr.binding),
        Some(AttrBinding::Product {
            id: AppendedGattId::Blink,
            read: Access::Open,
            write: Access::Open,
        })
    ));

    let server = GattServer::<PlatformGatt<AppendedProduct>>::new(profile);
    let read = server
        .handle_packet(&att_packet(0x0a, 3, 31, &[]))
        .expect("product read response");
    assert_eq!(read.att_read_rsp().opcode, 0x0b);
    assert_eq!(read.att_read_rsp().value[0], 0x42);

    let write = server
        .handle_packet(&att_packet(0x12, 4, 31, &[0x01]))
        .expect("product write response");
    assert_eq!(write.att_write_rsp().opcode, 0x13);
    assert_eq!(APPENDED_WRITES.load(Ordering::Relaxed), 1);
}

#[test]
fn product_service_full_discovery() {
    let _serial = serial();
    reset_gatt();
    reset_fixture_product();
    crate::mesh::security::reset_security_state_for_test();

    // Read By Group Type over 0x0001..0xffff, paged at the previous end + 1:
    // a page cannot mix 2-byte and 16-byte service values.
    let page = read_service_page(0x0001);
    assert_eq!(
        page,
        vec![(1, 6, vec![0x00, 0x18]), (7, 9, vec![0x0a, 0x18])],
        "page 1 stops at the 16-byte SPP service value"
    );
    let page = read_service_page(page.last().unwrap().1 + 1);
    assert_eq!(
        page,
        vec![(16, 28, TELINK_SPP_UUID_SERVICE.to_vec())],
        "page 2 is the SPP service"
    );
    let page = read_service_page(page.last().unwrap().1 + 1);
    assert_eq!(
        page,
        vec![(29, 32, FIXTURE_SERVICE_UUID.to_vec())],
        "page 3 is the product service"
    );

    let product_page = fixture_server()
        .handle_packet(&att_packet(0x10, 7, 29, &[0xff, 0xff, 0x00, 0x28]))
        .expect("product group response");
    let l2cap_len = product_page.head().l2cap_len;
    assert_eq!(
        l2cap_len, 22,
        "opcode + entry-length byte + one 20-byte entry"
    );
    let rsp = product_page.att_read_rsp();
    assert_eq!(rsp.opcode, 0x11);
    assert_eq!(rsp.value[0], 20, "start(2) + end(2) + uuid128(16)");

    // Read By Type for 0x2803 from the product first handle returns handle 30.
    let declarations = fixture_server()
        .handle_packet(&att_packet(0x08, 7, 0x001d, &[0xff, 0xff, 0x03, 0x28]))
        .expect("declaration response");
    let rsp = declarations.att_read_rsp();
    assert_eq!(rsp.opcode, 0x09);
    assert_eq!(
        rsp.value[0], 21,
        "entry: handle(2) + props(1) + value(2) + uuid128(16)"
    );
    assert_eq!(u16::from_le_bytes([rsp.value[1], rsp.value[2]]), 30);
    assert_eq!(rsp.value[3], 0x1a, "read + write + notify");
    assert_eq!(u16::from_le_bytes([rsp.value[4], rsp.value[5]]), 31);
    assert_eq!(
        &rsp.value[6..22],
        &FIXTURE_STATE_UUID[..],
        "the declaration carries the value row's 128-bit UUID"
    );

    // Find Information, paged so each response carries one UUID format only.
    let (format, entries) = find_information_page(29, 32);
    assert_eq!(format, 1, "handles 29 and 30 carry 16-bit UUIDs");
    assert_eq!(
        entries,
        vec![(29, vec![0x00, 0x28]), (30, vec![0x03, 0x28])]
    );
    let (format, entries) = find_information_page(31, 32);
    assert_eq!(format, 2, "handle 31 carries a 128-bit UUID");
    assert_eq!(entries, vec![(31, FIXTURE_STATE_UUID.to_vec())]);
    let (format, entries) = find_information_page(32, 32);
    assert_eq!(format, 1, "handle 32 carries a 16-bit UUID");
    assert_eq!(entries, vec![(32, vec![0x02, 0x29])]);

    // Read and write across the 28 -> 29 boundary reach the product.
    crate::mesh::security::set_paired_login(true);

    assert_eq!(fixture_read(31).as_deref(), Some(&[0u8][..]));
    let ack = fixture_server()
        .handle_packet(&att_packet(0x12, 4, 31, &[0x01]))
        .expect("state write response");
    assert_eq!(ack.att_write_rsp().opcode, 0x13);
    assert_eq!(fixture_read(31).as_deref(), Some(&[0x01][..]));
    assert_eq!(FIXTURE_WRITES.load(Ordering::Relaxed), 1);
    assert_eq!(FIXTURE_READS.load(Ordering::Relaxed), 2);

    assert_eq!(fixture_read(32).as_deref(), Some(&[0x00, 0x00][..]));
    let ack = fixture_server()
        .handle_packet(&att_packet(0x12, 5, 32, &[0x04, 0x00]))
        .expect("cccd write response");
    assert_eq!(ack.att_write_rsp().opcode, 0x13);
    assert_eq!(fixture_read(32).as_deref(), Some(&[0x04, 0x00][..]));
    assert_eq!(FIXTURE_WRITES.load(Ordering::Relaxed), 2);

    crate::mesh::security::reset_security_state_for_test();
    reset_gatt();
}
