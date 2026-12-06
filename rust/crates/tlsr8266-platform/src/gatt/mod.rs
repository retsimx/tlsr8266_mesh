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

use mesh_protocol::packet_types::{
    Packet, PacketAttCmd, PacketAttRawValue, PacketAttValue, PacketL2capHead,
};
use tlsr8266_hal::common::sync::CriticalSectionMutex;

use crate::api::{PlatformError, Product};
use crate::coex::PlatformRadio;
use legacy_telink::legacy_attrs;
use tlsr8266_radio::{
    AttError, CompiledAttr, GattBackend, GattReadOutcome, GattReadRequest, GattWriteOutcome,
    GattWriteRequest, ProfileView, RadioCoexistence,
};

pub use base::seed_identity;
#[cfg(not(target_os = "none"))]
#[doc(hidden)]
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
///
/// # Contract
///
/// - **Owner**: platform; fixed by the 28-row platform table.
/// - **Context**: compile time; any context may read it.
/// - **Blocking**: n/a — a constant.
/// - **Allocation**: n/a — a constant.
/// - **Errors**: n/a — a constant; the profile validator anchors every product handle on it.
/// - **Mutates**: n/a — moving it is a platform-table change, not a product choice.
pub const PRODUCT_FIRST_HANDLE: u16 = 29;

/// Whether a central must be logged in to touch a product attribute.
///
/// Declared per direction on [`AttrBinding::Product`]. The product callback is
/// reached from the RF interrupt, after the receive window has closed: no
/// flash, no blocking, no logging.
///
/// # Contract
///
/// - **Owner**: platform defines it; the product picks one per direction on each
///   `AttrBinding::Product` row.
/// - **Context**: compile time in `Product::PROFILE`; checked per access in the RF interrupt
///   (receive window closed).
/// - **Blocking**: n/a — a value.
/// - **Allocation**: n/a — a value.
/// - **Errors**: `LoginRequired` without a logged-in session: ATT `0x08` to a Read or Write
///   Request, a Write Command is dropped, and a by-type lookup skips the row.
/// - **Mutates**: n/a — the product is not called for a refused access.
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
///
/// # Contract
///
/// - **Owner**: platform; a product row may use only `Static`, `ConstValue` and `Product { .. }`.
/// - **Context**: compile time in `Product::PROFILE`; matched in the RF interrupt (receive
///   window closed).
/// - **Blocking**: n/a — a value.
/// - **Allocation**: none; `ConstValue` borrows `'static` bytes; product values live in
///   product statics behind `on_gatt_*`.
/// - **Errors**: a product row bound to `Cccd` or `Platform` fails the build (validator rule 6).
/// - **Mutates**: n/a — the binding is immutable; the product's callbacks own its value bytes.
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
    /// is not called. The callback runs in the RF interrupt, after the receive
    /// window has closed: no flash, no blocking, no logging.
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

/// Build the handle-21 SPP bridge frame and submit it to the mesh ingress.
///
/// The wire layout is the deployed Telink SPP write: `chan_id 4`, the ATT write
/// opcode (`0x12` request / `0x52` command), handle 21, and the payload
/// zero-padded to the 30-byte value. Only an authenticated session may write;
/// the queue counts a full-queue drop itself.
fn submit_spp_write<P: Product>(request: GattWriteRequest<'_>) {
    if !session_authenticated::<P>() {
        return;
    }

    let l2cap_len = request.l2cap_len;
    let mut value = [0u8; 30];
    let copy_len = request.payload.len().min(value.len());
    value[..copy_len].copy_from_slice(&request.payload[..copy_len]);

    let packet = Packet {
        att_val: PacketAttRawValue {
            head: PacketL2capHead {
                dma_len: (l2cap_len as u32).saturating_add(6),
                _type: 0,
                rf_len: (l2cap_len as u8).saturating_add(4),
                l2cap_len,
                chan_id: 4,
            },
            opcode: match request.kind {
                GattWriteKind::Request => 0x12,
                GattWriteKind::Command => 0x52,
            },
            handle: 21,
            handle1: 0,
            value,
        },
    };

    let _ = crate::mesh::queues::submit_frame(tlsr8266_radio::RadioFrame {
        tag: tlsr8266_radio::FrameIngressTag::GattBridge,
        packet,
    });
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
                PlatformAttrId::ModelNumber => {
                    GattReadOutcome::Value(base::read_model_number(request.out))
                }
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
                    submit_spp_write::<P>(request);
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

// ---------------------------------------------------------------------------
// Product outbound notification port
// ---------------------------------------------------------------------------

/// Longest product notification value, in bytes.
///
/// The notification is one 20-byte ATT value slot: the radio's connection-event
/// drain builds a single 0x1d-class packet around it, so a wider value could not
/// be framed. There are no long (21..=512 byte) notifications.
const NOTIFICATION_VALUE_MAX: usize = 20;

/// How many product notifications the mailbox holds.
///
/// Two entries are enough for a product that publishes a value and its
/// consequence back to back, and small enough that a central that stops reading
/// costs the platform two 23-byte copies rather than an unbounded backlog.
const NOTIFICATION_CAPACITY: usize = 2;

/// One product notification the connection-event drain still owes the central.
///
/// `handle` is already resolved from the product profile, and `value[..len]` is
/// exactly the ATT value the central must receive. Nothing else is retained.
#[derive(Clone, Copy, PartialEq, Eq)]
struct PendingNotification {
    handle: u16,
    value: [u8; NOTIFICATION_VALUE_MAX],
    len: u8,
}

/// Product notifications queued by [`notify`] and not yet drained.
///
/// The oldest entry is drained first by [`take_pending_notification`]; the
/// connection-reset hook empties the mailbox so a queued notification never
/// reaches the next central.
static PENDING_NOTIFICATIONS: CriticalSectionMutex<
    heapless::Vec<PendingNotification, NOTIFICATION_CAPACITY>,
> = CriticalSectionMutex::new(heapless::Vec::new());

/// Queue one GATT handle-value notification for the connected central.
///
/// `id` names one of the product's own attributes; the handle is resolved from
/// `P::PROFILE` on every call, so the product never carries a handle number:
///
/// * the first [`AttrRole::CharacteristicValue`] row whose binding is
///   [`AttrBinding::Product`] with that id fixes the handle as
///   [`PRODUCT_FIRST_HANDLE`] plus the row's index;
/// * that handle must be named by an [`AttrRole::CharacteristicDecl`] row whose
///   properties carry [`CHAR_PROP_NOTIFY`]; otherwise the send is refused with
///   [`PlatformError::UnknownAttribute`]. Scanning stops at the first matching
///   value row, so a value row whose declaration lacks NOTIFY is refused rather
///   than skipped in favour of a later row for the same id.
///
/// The value is copied into the two-entry mailbox and drained by the
/// connection-event path in `crate::mesh::response::poll_status_notification`.
///
/// # Context and cost
///
/// Callable from task and interrupt context, including the RF interrupt
/// (receive window closed) inside [`Product::on_gatt_write`]. It takes one
/// short critical section around the mailbox push, never blocks, never
/// allocates, and retains nothing beyond the two mailbox entries. The ATT packet is built later, by
/// `take_pending_notification`, outside the lock.
///
/// # Encryption bound
///
/// Product notifications are unencrypted for handles below 274. The platform's
/// session-encryption gate applies only to the mesh-status notification for
/// handle `0x12` and compares the handle's low byte alone, so a product handle
/// whose low byte is `0x12` (handle `0x0112` = 274, i.e. a product slice of 246
/// or more rows) would be encrypted. No realistic product slice is that long,
/// so the platform gate is unchanged and the bound is stated here instead.
///
/// # Subscriptions
///
/// The platform does not check subscriptions. The product keeps its own CCCD (a
/// [`AttrRole::Descriptor`] row bound to [`AttrBinding::Product`]) and calls
/// this only when its notify bit (`0x0001`) is set.
///
/// # Contract
///
/// - **Owner**: platform port; the product notifies one of its own NOTIFY characteristics.
/// - **Context**: task, main task or interrupt (including `Product::on_gatt_write`).
/// - **Blocking**: never; one short critical section around the mailbox push.
/// - **Allocation**: no heap; `value` is copied into the 2-entry mailbox, which a link reset
///   empties; nothing is borrowed afterwards.
/// - **Errors**: `TooLong` (> 20 bytes), `NotConnected`, `UnknownAttribute` (no NOTIFY value row
///   for `id`), `QueueFull` (2 pending).
/// - **Mutates**: the mailbox only; the product keeps its own CCCD and checks it first; the
///   notification is not encrypted.
pub fn notify<P: Product>(id: P::GattId, value: &[u8]) -> Result<(), PlatformError> {
    if value.len() > NOTIFICATION_VALUE_MAX {
        return Err(PlatformError::TooLong);
    }
    if !tlsr8266_radio::is_ble_connected() {
        return Err(PlatformError::NotConnected);
    }
    let handle = resolve_notify_handle::<P>(id).ok_or(PlatformError::UnknownAttribute)?;

    let mut entry = PendingNotification {
        handle,
        value: [0; NOTIFICATION_VALUE_MAX],
        len: value.len() as u8,
    };
    entry.value[..value.len()].copy_from_slice(value);

    if PENDING_NOTIFICATIONS.lock().push(entry).is_err() {
        return Err(PlatformError::QueueFull);
    }
    Ok(())
}

/// Resolve the notify handle for one product attribute id.
///
/// The first matching value row decides; a value row without a NOTIFY
/// declaration, or no matching value row at all, is `None`.
fn resolve_notify_handle<P: Product>(id: P::GattId) -> Option<u16> {
    let profile = P::PROFILE;
    let mut handle = None;
    for (index, row) in profile.iter().enumerate() {
        if let AttrRole::CharacteristicValue { .. } = row.role {
            if let AttrBinding::Product { id: row_id, .. } = row.binding {
                if row_id == id {
                    handle = Some(PRODUCT_FIRST_HANDLE + index as u16);
                    break;
                }
            }
        }
    }
    let handle = handle?;

    for row in profile {
        if let AttrRole::CharacteristicDecl {
            properties,
            value_handle,
        } = row.role
        {
            if value_handle == handle {
                return (properties & CHAR_PROP_NOTIFY != 0).then_some(handle);
            }
        }
    }
    None
}

/// Take the oldest queued product notification as an ATT notification packet.
///
/// The connection-event drain calls this once per poll, after the status window
/// and before the node-status report. The mailbox lock is released before the
/// packet is built, so no interrupt mask outlives this call.
///
/// Packet layout (`n` = value length): `_type = 2`, `chan_id = 0x0004`,
/// `dma_len = 9 + n`, `rf_len = 7 + n`, `l2cap_len = 3 + n`, ATT opcode `0x1b`,
/// the handle little-endian, then the `n` value bytes. The bytes after the value
/// stay zero.
pub(crate) fn take_pending_notification() -> Option<Packet> {
    let entry = {
        let mut mailbox = PENDING_NOTIFICATIONS.lock();
        if mailbox.is_empty() {
            None
        } else {
            Some(mailbox.remove(0))
        }
    }?;

    let len = entry.len;
    let mut pkt = Packet {
        att_cmd: PacketAttCmd {
            head: PacketL2capHead {
                dma_len: 9 + u32::from(len),
                _type: 2,
                rf_len: 7 + len,
                l2cap_len: 3 + u16::from(len),
                chan_id: 0x0004,
            },
            opcode: 0x1b,
            handle: entry.handle as u8,
            handle1: (entry.handle >> 8) as u8,
            value: PacketAttValue::default(),
        },
    };
    // The raw value view is the same 30-byte span as `PacketAttCmd::value`; it
    // is the byte-oriented way to lay the ATT value down (as `send_online_status`
    // does), and the default value already zeroed every byte past the value.
    let n = usize::from(len);
    pkt.att_val_mut().value[..n].copy_from_slice(&entry.value[..n]);
    Some(pkt)
}

/// Drop every queued product notification.
///
/// Called on link reset, next to the status-window reset, so a notification
/// queued for the previous central is never delivered to the next one. Host
/// tests also use it to start from a known mailbox.
pub(crate) fn clear_pending_notifications() {
    PENDING_NOTIFICATIONS.lock().clear();
}
