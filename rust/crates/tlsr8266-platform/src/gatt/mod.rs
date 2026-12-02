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

use core::marker::PhantomData;

use crate::api::Product;
use crate::coex::PlatformRadio;
use legacy_telink::legacy_attrs;
use tlsr8266_radio::rf::drv_8266::rf_link_slave_data_write_payload;
use tlsr8266_radio::{
    AttError, CompiledAttr, GattBackend, GattReadKind, GattReadOutcome, GattReadRequest,
    GattWriteKind, GattWriteOutcome, GattWriteRequest, ProfileView, RadioCoexistence,
};

pub use base::seed_identity;
#[cfg(not(target_os = "none"))]
pub use base::set_spp_command_for_test;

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
    Product(Id),
}

/// Generic GATT backend that dispatches product bindings directly.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PlatformGatt<P: Product>(PhantomData<P>);

impl<P: Product> PlatformGatt<P> {
    pub const fn new() -> Self {
        Self(PhantomData)
    }

    /// The deployed 28-entry platform slice, built once per product id type.
    const LEGACY_ATTRS: [CompiledAttr<AttrBinding<P::GattId>>; 28] = legacy_attrs!();

    /// The same table as a `'static` slice.
    ///
    /// An array const whose value comes from a generic `const fn` is a
    /// temporary the compiler cannot promote, so the one promotion happens
    /// here, once per product id type.
    const LEGACY_ATTRS_REF: &'static [CompiledAttr<AttrBinding<P::GattId>>] = &Self::LEGACY_ATTRS;

    /// The composed profile: platform handles 1..=28, then the product slice.
    pub const fn legacy_profile() -> ProfileView<AttrBinding<P::GattId>> {
        ProfileView {
            platform: Self::LEGACY_ATTRS_REF,
            product: P::PROFILE,
        }
    }

    /// A profile over an arbitrary platform slice, for dummy products and tests.
    pub const fn profile_view(
        platform_attrs: &'static [CompiledAttr<AttrBinding<P::GattId>>],
    ) -> ProfileView<AttrBinding<P::GattId>> {
        ProfileView {
            platform: platform_attrs,
            product: P::PROFILE,
        }
    }
}

impl<P: Product> Default for PlatformGatt<P> {
    fn default() -> Self {
        Self::new()
    }
}

/// Copy `value` into the caller's slot and report how many bytes were served.
fn copy_read_value(out: &mut [u8], value: &[u8]) -> GattReadOutcome {
    let len = value.len().min(out.len()).min(u8::MAX as usize);
    out[..len].copy_from_slice(&value[..len]);
    GattReadOutcome::Value(len as u8)
}

fn write_ack(kind: GattWriteKind) -> GattWriteOutcome {
    match kind {
        GattWriteKind::Request => GattWriteOutcome::Accepted,
        GattWriteKind::Command => GattWriteOutcome::NoWriteResponse,
    }
}

/// Apply a mesh-status write: gated by the authenticated session, then either a
/// single enable flag or a selective node mask, exactly as the radio did.
fn mesh_status_write<P: Product>(l2cap_len: u16, payload: &[u8]) {
    if !PlatformRadio::<P>::session_authenticated() {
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
            AttrBinding::Product(id) => P::on_gatt_read(id, request),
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
                write_ack(request.kind)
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
                    write_ack(request.kind)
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
                    write_ack(request.kind)
                }
                PlatformAttrId::Ota => {
                    // Hand the ATT payload straight over: no 48-byte `Packet` is
                    // built on the ATT path, and no OTA policy lives here.
                    crate::ota::gatt::on_write::<P>(request.l2cap_len, request.payload);
                    write_ack(request.kind)
                }
                PlatformAttrId::Pair => {
                    crate::mesh::pairing::pair_write_payload(request.payload);
                    // The reply is built; only now does the product hear what
                    // the peer wrote.
                    crate::mesh::events::deliver::<P>();
                    write_ack(request.kind)
                }
            },
            AttrBinding::Product(id) => P::on_gatt_write(id, request),
        }
    }
}
