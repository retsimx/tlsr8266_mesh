//! Platform-owned GATT profile: bindings, the legacy 28-handle table and the
//! direct backend dispatch.
//!
//! The radio crate owns the generic attribute server (`GattServer<B>`,
//! `CompiledAttr`, discovery and response encoding); this module owns what the
//! deployed device actually serves. Each binding is matched directly here, so
//! the ATT path contains concrete calls only — no function pointer, no raw value
//! pointer, no runtime profile patching.

mod base;
mod legacy_telink;
#[cfg(test)]
mod tests;
mod validate;

use core::marker::PhantomData;

use crate::api::Product;
use crate::coex::PlatformRadio;
use legacy_telink::legacy_attrs;
use tlsr8266_radio::rf::drv_8266::rf_link_slave_data_write_payload;
use tlsr8266_radio::{
    AttError, CompiledAttr, GattBackend, GattReadOutcome, GattReadRequest, GattWriteOutcome,
    GattWriteRequest, ProfileView, RadioCoexistence,
};

pub use base::seed_identity;
#[cfg(not(target_os = "none"))]
pub use base::set_spp_command_for_test;

pub use crate::api::ProductAttribute;
pub use legacy_telink::{
    CHAR_PROP_NOTIFY, CHAR_PROP_READ, CHAR_PROP_WRITE, CHAR_PROP_WRITE_WITHOUT_RSP,
    GATT_UUID_CHARACTER, GATT_UUID_CLIENT_CHAR_CFG, GATT_UUID_PRIMARY_SERVICE,
};
pub use tlsr8266_radio::{AttrPermissions, AttrRole, AttrUuid, GattReadKind, GattWriteKind};
pub use validate::product_profile_is_valid;

/// The first handle a product's own attributes may use.
///
/// The platform table occupies handles 1..=28, so a product slice starts here;
/// the profile validator anchors every product handle on this value.
pub const PRODUCT_FIRST_HANDLE: u16 = 29;

/// Whether a central must be logged in to touch a product attribute.
///
/// Declared per direction on [`AttrBinding::Product`]. The product callback is
/// reached from the RF RX interrupt: no flash, no blocking, no logging.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Access {
    /// Any central in range may read or write the attribute.
    Open,
    /// Only a central with an authenticated mesh session may read or write it.
    /// This is the recommended default.
    ///
    /// A refusal is ATT `0x08` (Insufficient Authorization), not `0x05`
    /// (Insufficient Authentication) or `0x0f` (Insufficient Encryption): stock
    /// centrals read those as "raise link security and retry", which this link
    /// layer does not implement. `0x08` is passed to the application.
    #[default]
    LoginRequired,
}

/// Identity of a platform-owned GATT attribute.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PlatformAttrId {
    DeviceName,
    ManufacturerName,
    FirmwareVersion,
    ModelNumber,
    MeshStatus,
    SppCommand,
    Ota,
    Pair,
}

/// Binding carried by a compiled GATT attribute.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AttrBinding<Id: Copy + 'static> {
    /// A characteristic declaration: the server synthesises its value.
    Static,
    /// A fixed value in `.rodata`.
    ConstValue(&'static [u8]),
    /// The one mutable Client Characteristic Configuration descriptor.
    Cccd,
    /// A value the platform owns and reads or writes directly.
    Platform(PlatformAttrId),
    /// A product characteristic, dispatched to `P::on_gatt_*`.
    ///
    /// `read` and `write` declare, per direction, whether a central must be
    /// logged in. A refused access is answered with ATT `0x08` and the product
    /// is not called. The callback runs in the RF RX interrupt: no flash, no
    /// blocking, no logging.
    Product { id: Id, read: Access, write: Access },
}

/// Generic GATT backend that dispatches product bindings directly.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PlatformGatt<P: Product>(PhantomData<P>);

impl<P: Product> PlatformGatt<P> {
    /// The deployed 28-entry platform slice, built once per product id type.
    const LEGACY_ATTRS: [CompiledAttr<AttrBinding<P::GattId>>; 28] = legacy_attrs!();

    /// The same table as a `'static` slice.
    ///
    /// An array const whose value comes from a generic `const fn` is a
    /// temporary the compiler cannot promote, so the one promotion happens
    /// here, once per product id type.
    const LEGACY_ATTRS_REF: &'static [CompiledAttr<AttrBinding<P::GattId>>] = &Self::LEGACY_ATTRS;

    /// Asserts that `P::PROFILE` passes [`product_profile_is_valid`].
    ///
    /// Evaluated after monomorphisation, so it fails `cargo build`, `cargo test`
    /// and the firmware build — not `cargo check`, which collects no
    /// monomorphisations.
    const PRODUCT_PROFILE_OK: () = assert!(
        product_profile_is_valid(P::PROFILE),
        "invalid Product::PROFILE"
    );

    /// The composed profile: platform handles 1..=28, then the product slice.
    pub const fn legacy_profile() -> ProfileView<AttrBinding<P::GattId>> {
        // Reading the const is what forces the assert to be evaluated for `P`.
        let () = Self::PRODUCT_PROFILE_OK;
        ProfileView {
            platform: Self::LEGACY_ATTRS_REF,
            product: P::PROFILE,
        }
    }

    /// A profile over an arbitrary platform slice, for dummy products and tests.
    #[cfg(not(target_os = "none"))]
    #[doc(hidden)]
    pub const fn profile_view(
        platform_attrs: &'static [CompiledAttr<AttrBinding<P::GattId>>],
    ) -> ProfileView<AttrBinding<P::GattId>> {
        ProfileView {
            platform: platform_attrs,
            product: P::PROFILE,
        }
    }
}

/// Copy `value` into the caller's slot and report how many bytes were served.
fn copy_read_value(out: &mut [u8], value: &[u8]) -> GattReadOutcome {
    let len = value.len().min(out.len()).min(u8::MAX as usize);
    out[..len].copy_from_slice(&value[..len]);
    GattReadOutcome::Value(len as u8)
}

/// Whether the current central has an authenticated mesh session.
///
/// The one login predicate: the platform's own mesh-status write and a product's
/// [`Access::LoginRequired`] gate both call it, so the two cannot drift.
fn session_authenticated<P: Product>() -> bool {
    PlatformRadio::<P>::session_authenticated()
}

/// Whether the declared access admits the current session.
fn access_allowed<P: Product>(access: Access) -> bool {
    match access {
        Access::Open => true,
        Access::LoginRequired => session_authenticated::<P>(),
    }
}

/// Apply a mesh-status write: gated by the authenticated session, then either a
/// single enable flag or a selective node mask, exactly as the radio did.
fn mesh_status_write<P: Product>(l2cap_len: u16, payload: &[u8]) {
    if !session_authenticated::<P>() {
        return;
    }

    base::store_status(payload);

    if l2cap_len > 4 {
        let payload_len = (l2cap_len as usize - 3).min(payload.len());
        if payload_len > 0 {
            crate::mesh::node::report_enable_mask(&payload[..payload_len]);
        }
    } else if let Some(&enabled) = payload.first() {
        crate::mesh::node::report_enable(enabled != 0);
    }
}

impl<P: Product> GattBackend for PlatformGatt<P> {
    type Binding = AttrBinding<P::GattId>;

    fn read(binding: Self::Binding, request: GattReadRequest<'_>) -> GattReadOutcome {
        match binding {
            AttrBinding::Static => GattReadOutcome::Value(0),
            AttrBinding::ConstValue(value) => copy_read_value(request.out, value),
            AttrBinding::Cccd => GattReadOutcome::Value(base::read_cccd(request.out)),
            AttrBinding::Platform(id) => match id {
                PlatformAttrId::DeviceName => {
                    GattReadOutcome::Value(base::read_device_name(request.out))
                }
                PlatformAttrId::ManufacturerName => {
                    GattReadOutcome::Value(base::read_manufacturer_name(request.out))
                }
                PlatformAttrId::FirmwareVersion => {
                    GattReadOutcome::Value(base::read_firmware_version(request.out))
                }
                PlatformAttrId::ModelNumber => copy_read_value(request.out, base::MODEL_ID_VALUE),
                PlatformAttrId::MeshStatus => {
                    GattReadOutcome::Value(base::read_status(request.out))
                }
                PlatformAttrId::SppCommand => GattReadOutcome::Value(base::read_spp_command(
                    request.out,
                    request.kind == GattReadKind::Read,
                )),
                PlatformAttrId::Ota => {
                    let outcome = copy_read_value(request.out, &base::OTA_VALUE);
                    if request.kind == GattReadKind::Read {
                        // A read is the initiator asking for the terminate
                        // notifications; whether that means anything is the
                        // platform's decision.
                        crate::ota::gatt::on_read();
                    }
                    outcome
                }
                PlatformAttrId::Pair => match request.kind {
                    GattReadKind::Read => {
                        crate::mesh::pairing::pair_read_arm();
                        GattReadOutcome::Deferred
                    }
                    GattReadKind::ReadByType => copy_read_value(request.out, &base::PAIR_VALUE),
                },
            },
            AttrBinding::Product { id, read, .. } => {
                if !access_allowed::<P>(read) {
                    return GattReadOutcome::Error(AttError::InsufficientAuthorization);
                }
                match P::on_gatt_read(id, request) {
                    // Only the pair path can complete a deferred read; a
                    // product cannot, so refuse instead of leaving the central
                    // waiting for a response that never comes.
                    GattReadOutcome::Deferred => GattReadOutcome::Error(AttError::ReadNotPermitted),
                    outcome => outcome,
                }
            }
        }
    }

    fn write(binding: Self::Binding, request: GattWriteRequest<'_>) -> GattWriteOutcome {
        match binding {
            AttrBinding::Static | AttrBinding::ConstValue(_) => {
                GattWriteOutcome::Error(AttError::WriteNotPermitted)
            }
            AttrBinding::Cccd => {
                // The deployed backend rejected a CCCD write that did not carry
                // two value bytes; acknowledging it would leave the central
                // believing subscriptions were enabled.
                if request.l2cap_len < 3 || request.payload.len() < 2 {
                    return GattWriteOutcome::Error(AttError::InvalidAttributeValueLength);
                }
                base::store_cccd(&request.payload[..2]);
                GattWriteOutcome::Accepted
            }
            AttrBinding::Platform(id) => match id {
                PlatformAttrId::DeviceName
                | PlatformAttrId::ManufacturerName
                | PlatformAttrId::FirmwareVersion
                | PlatformAttrId::ModelNumber => {
                    GattWriteOutcome::Error(AttError::WriteNotPermitted)
                }
                PlatformAttrId::MeshStatus => {
                    mesh_status_write::<P>(request.l2cap_len, request.payload);
                    GattWriteOutcome::Accepted
                }
                PlatformAttrId::SppCommand => {
                    rf_link_slave_data_write_payload::<PlatformRadio<P>>(
                        match request.kind {
                            GattWriteKind::Request => 0x12,
                            GattWriteKind::Command => 0x52,
                        },
                        request.l2cap_len,
                        request.payload,
                    );
                    GattWriteOutcome::Accepted
                }
                PlatformAttrId::Ota => {
                    // Hand the ATT payload straight over: no 48-byte `Packet` is
                    // built on the ATT path, and no OTA policy lives here.
                    crate::ota::gatt::on_write::<P>(request.l2cap_len, request.payload);
                    GattWriteOutcome::Accepted
                }
                PlatformAttrId::Pair => {
                    crate::mesh::pairing::pair_write_payload(request.payload);
                    // The reply is built; only now does the product hear what
                    // the peer wrote.
                    crate::mesh::events::deliver::<P>();
                    GattWriteOutcome::Accepted
                }
            },
            AttrBinding::Product { id, write, .. } => {
                if !access_allowed::<P>(write) {
                    return GattWriteOutcome::Error(AttError::InsufficientAuthorization);
                }
                P::on_gatt_write(id, request)
            }
        }
    }
}
