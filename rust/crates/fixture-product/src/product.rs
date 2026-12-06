//! The fixture product: a two-command switch with a real GATT service.
//!
//! [`FixtureProduct`] is the whole product: one [`Product`] implementation and
//! nothing else. It owns a four-row product service at handles 29–32, no lamp
//! surface (no PWM, no transition, no hand-written advertisement payload) and no
//! command outside the tables below. Platform lifecycle events and the
//! pre-reboot hook keep their default empty bodies: a switch has no
//! acknowledgement to indicate, no lamp to restore and no indication LED to
//! drive.
//!
//! ## GATT service (handles 29–32)
//!
//! | Handle | Row | UUID | Binding |
//! |---|---|---|---|
//! | 29 | `PrimaryService { end_handle: 32 }` | `0x2800` | [`FIXTURE_SERVICE_UUID`] |
//! | 30 | `CharacteristicDecl { properties: 0x1a, value_handle: 31 }` | `0x2803` | `Static` |
//! | 31 | `CharacteristicValue { read, write, NOTIFY }` | [`FIXTURE_STATE_UUID`] | [`FixtureAttr::State`] |
//! | 32 | `Descriptor` | `0x2902` | [`FixtureAttr::StateCccd`] |
//!
//! The value row and the descriptor row both declare [`Access::LoginRequired`]
//! in both directions, so a central must be logged in; the platform answers ATT
//! `0x08` and never calls this product while the session is anonymous.
//!
//! ## Latch, then report
//!
//! A GATT write runs in the RF interrupt and [`on_mesh`] runs in the mesh
//! task, so neither may publish a node record. Both share one write path:
//! [`set_state`] stores the new state and sets a report flag, and nothing else.
//! The fixture main loop calls [`report_if_due`] after the platform's iteration,
//! and that is the one place that publishes. Two changes inside one 10 ms loop
//! therefore coalesce into a single report of the latest state, and a change
//! that races the flag clear is still published on the next loop because the
//! state is read after the flag is cleared.
//!
//! ## Outbound reports
//!
//! [`report`] is the fixture's one publication path, and it exercises all four
//! outbound directions a product has:
//!
//! | Direction | What it sends |
//! |---|---|
//! | node record | `update_local_status([state, 0])`, what the platform advertises and reports over BLE |
//! | mesh | [`OP_STATUS`] `0x3e` broadcast to `0xffff` |
//! | UART | [`OP_STATE_REPORT`] `0x81`, one byte of switch state, device to host |
//! | GATT | one notification of the state characteristic, only when the central subscribed |
//!
//! `0x3e` is a report, not a request: the fixture and its peers ignore it as an
//! incoming command, so the broadcast cannot toggle anything. Every port error
//! is ignored — a dropped state report is not fatal for a switch.
//!
//! ## Mesh command set
//!
//! The platform hands over the [`MeshRequest`] it already decoded: the 6-bit
//! operation byte plus the zero-padded parameter block. Two opcodes are ours:
//!
//! | Request | Reply |
//! |---|---|
//! | [`OP_QUERY`] `0x3c` | command [`OP_STATUS`], one byte [`PRESENT`] |
//! | [`OP_TOGGLE`] `0x3d` | command [`OP_STATUS`], one byte of switch state |
//!
//! Every other opcode leaves the response empty, so the platform sends nothing
//! and keeps ownership of it. A toggle also latches the new state through the
//! same [`set_state`] path a GATT write uses; the main loop publishes it through
//! [`tlsr8266_platform::mesh::node::update_local_status`], so the node record
//! this device advertises carries the real switch state.
//!
//! Both opcodes sit at the top of the 6-bit range: the lamp's plan sketch named
//! `0x40`/`0x41`, but `0x00..=0x3f` is the product command space (a command byte
//! with the `0xc0` marker set carries a three-byte opcode), minus the platform's
//! `RESERVED_MESH_OPS`. `0x3c`, `0x3d` and `0x3e` are free, so the fixture uses
//! the top of that range instead of a byte outside it. A reserved op is never
//! delivered to `on_mesh` and is refused as a reply.
//!
//! ## UART command set
//!
//! The bridge runs the platform opcodes itself and forwards only the reserved
//! `0x80..=0xFE` range here. Two opcodes are ours:
//!
//! | Direction | Opcode | Payload |
//! |---|---|---|
//! | host → device request | [`OP_READ_STATE`] `0x80` | empty; the reply is one byte: `1` when on, `0` when off |
//! | device → host report | [`OP_STATE_REPORT`] `0x81` | one byte of switch state, sent by [`report`] |
//!
//! Every other request opcode leaves the response empty (no reply). The platform
//! frames a reply with the request's own opcode, so the reply payload is the
//! state byte and nothing else.

use core::sync::atomic::{AtomicBool, AtomicU8, Ordering};

use tlsr8266_platform::api::{MeshRequest, MeshResponse, Product, UartRequest, UartResponse};
use tlsr8266_platform::gatt::{
    Access, AttrBinding, AttrPermissions, AttrRole, AttrUuid, ProductAttribute, CHAR_PROP_NOTIFY,
    CHAR_PROP_READ, CHAR_PROP_WRITE, GATT_UUID_CHARACTER, GATT_UUID_CLIENT_CHAR_CFG,
    GATT_UUID_PRIMARY_SERVICE,
};
use tlsr8266_platform::{
    AttError, GattReadOutcome, GattReadRequest, GattWriteOutcome, GattWriteRequest,
};

/// Query the switch: answered with [`PRESENT`], never applied.
pub const OP_QUERY: u8 = 0x3c;
/// Toggle the switch: the new state is the reply payload.
pub const OP_TOGGLE: u8 = 0x3d;
/// Status reply selector: the platform stamps the vendor frame around it.
pub const OP_STATUS: u8 = 0x3e;

/// Read the switch state over UART: replies one byte, `1` for on.
pub const OP_READ_STATE: u8 = 0x80;
/// Report the switch state over UART: one byte, device to host.
pub const OP_STATE_REPORT: u8 = 0x81;

/// The one-byte answer to [`OP_QUERY`]: "a switch is here".
pub const PRESENT: u8 = 0x01;

/// This product's own GATT attributes, addressed by row.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FixtureAttr {
    /// Handle 31: the switch state, one byte, `1` for on.
    State,
    /// Handle 32: the state characteristic's client configuration, two bytes.
    StateCccd,
}

/// The fixture service UUID in the LSB-first form the stack stores.
///
/// Canonical display order: `8f3e0001-5a1d-4c3b-9e2f-6b7a1c0d2e3f`.
static FIXTURE_SERVICE_UUID: [u8; 16] = [
    0x3f, 0x2e, 0x0d, 0x1c, 0x7a, 0x6b, 0x2f, 0x9e, 0x3b, 0x4c, 0x1d, 0x5a, 0x01, 0x00, 0x3e, 0x8f,
];

/// The state characteristic UUID, LSB-first.
///
/// Canonical display order: `8f3e0002-5a1d-4c3b-9e2f-6b7a1c0d2e3f`.
static FIXTURE_STATE_UUID: [u8; 16] = [
    0x3f, 0x2e, 0x0d, 0x1c, 0x7a, 0x6b, 0x2f, 0x9e, 0x3b, 0x4c, 0x1d, 0x5a, 0x02, 0x00, 0x3e, 0x8f,
];

/// The state characteristic is readable, writable with response and notifiable.
const STATE_PROPERTIES: u8 = CHAR_PROP_READ | CHAR_PROP_WRITE | CHAR_PROP_NOTIFY;

/// Read and write with response; the value carries no write-command property.
const STATE_PERMISSIONS: AttrPermissions = AttrPermissions {
    read: true,
    write: true,
    write_without_rsp: false,
};

/// A client configuration descriptor is read and written with response.
const CCCD_PERMISSIONS: AttrPermissions = AttrPermissions {
    read: true,
    write: true,
    write_without_rsp: false,
};

/// The product service, served from handle 29.
///
/// The profile validator checks the whole contract at build time: the service
/// opens the slice, its `end_handle` closes it, every declaration precedes its
/// value, the declaration's property bits match the value's permissions, the
/// `NOTIFY` property has this `0x2902` descriptor, and no row aliases platform
/// state.
static FIXTURE_PROFILE: [ProductAttribute<FixtureAttr>; 4] = [
    ProductAttribute {
        role: AttrRole::PrimaryService { end_handle: 32 },
        uuid: AttrUuid::Uuid16(GATT_UUID_PRIMARY_SERVICE),
        len: 16,
        max_len: 16,
        binding: AttrBinding::ConstValue(&FIXTURE_SERVICE_UUID),
    },
    ProductAttribute {
        role: AttrRole::CharacteristicDecl {
            properties: STATE_PROPERTIES,
            value_handle: 31,
        },
        uuid: AttrUuid::Uuid16(GATT_UUID_CHARACTER),
        len: 1,
        max_len: 1,
        binding: AttrBinding::Static,
    },
    ProductAttribute {
        role: AttrRole::CharacteristicValue {
            permissions: STATE_PERMISSIONS,
        },
        uuid: AttrUuid::Uuid128(&FIXTURE_STATE_UUID),
        len: 1,
        max_len: 1,
        binding: AttrBinding::Product {
            id: FixtureAttr::State,
            read: Access::LoginRequired,
            write: Access::LoginRequired,
        },
    },
    ProductAttribute {
        role: AttrRole::Descriptor {
            permissions: CCCD_PERMISSIONS,
        },
        uuid: AttrUuid::Uuid16(GATT_UUID_CLIENT_CHAR_CFG),
        len: 2,
        max_len: 2,
        binding: AttrBinding::Product {
            id: FixtureAttr::StateCccd,
            read: Access::LoginRequired,
            write: Access::LoginRequired,
        },
    },
];

/// The switch state. `AtomicBool` is load/store only — no read-modify-write,
/// which TC32 does not have.
static SWITCH_ON: AtomicBool = AtomicBool::new(false);

/// Set when the state changed and the advertised node record is stale.
///
/// Plain load/store, for the same reason as [`SWITCH_ON`].
static REPORT_DUE: AtomicBool = AtomicBool::new(false);

/// The fixture's own client configuration value, low byte.
static CCCD_LO: AtomicU8 = AtomicU8::new(0);
/// The fixture's own client configuration value, high byte.
static CCCD_HI: AtomicU8 = AtomicU8::new(0);

/// Whether the switch is currently on.
pub fn is_on() -> bool {
    SWITCH_ON.load(Ordering::Relaxed)
}

/// Latch a new switch state and mark the node record stale.
///
/// Two plain stores and no publication: this runs in the RF interrupt (GATT
/// write) and in the mesh task (the `0x3d` toggle), and the main loop owns
/// reporting.
fn set_state(on: bool) {
    SWITCH_ON.store(on, Ordering::Relaxed);
    REPORT_DUE.store(true, Ordering::Relaxed);
}

/// Whether the central subscribed to state notifications.
///
/// The platform does not check subscriptions, so this is the product's own
/// check: bit `0x0001` of the fixture's CCCD, read from its low byte. The high
/// byte is zero for every subscription value this descriptor serves.
fn cccd_notify_enabled() -> bool {
    CCCD_LO.load(Ordering::Relaxed) & 0x01 != 0
}

/// Publish the latched state: the node record first, then the announcement.
///
/// The one publication path. Only the main task calls it: from the loop, for
/// each latched change. The boot does not: `start` already wrote the node
/// record, so it calls [`announce`] alone.
fn publish(state: u8) {
    tlsr8266_platform::mesh::node::update_local_status([state, 0x00]);
    announce(state);
}

/// Announce the state to every outbound direction the fixture proves.
///
/// The node record is not touched here; [`publish`] writes it and then calls
/// this. The GATT notification goes out when the central subscribed, then the
/// UART `0x81` report and the mesh `0x3e` broadcast.
/// Every port error is ignored on purpose: a dropped state report is not fatal
/// for a switch, and the platform already counts each drop in the queue's
/// counter.
///
/// With no UART host attached the `0x81` frames wait in the shared 12-slot TX
/// channel until the host's first frame and, once it is full, further sends
/// return `QueueFull`. The fixture treats that like any other drop.
pub fn announce(state: u8) {
    if cccd_notify_enabled() {
        // Subscription is the product's own decision; the platform only queues.
        let _ = tlsr8266_platform::gatt::notify::<FixtureProduct>(FixtureAttr::State, &[state]);
    }
    let _ = tlsr8266_platform::uart::send_product(OP_STATE_REPORT, &[state]);
    let _ = tlsr8266_platform::mesh::send(OP_STATUS, &[state], 0xffff, 0, false);
}

/// Publish the current switch state to every outbound direction.
///
/// The loop's publication path: the node record and then the announcement.
pub fn report() {
    publish(u8::from(is_on()));
}

/// Publish the node record if a state change latched since the last report.
///
/// Load the flag, clear it, then read the state: a change that latches between
/// the two stores is still the value reported here, and one that latches after
/// the read leaves the flag set for the next loop.
pub fn report_if_due() {
    if !REPORT_DUE.load(Ordering::Relaxed) {
        return;
    }
    REPORT_DUE.store(false, Ordering::Relaxed);
    report();
}

/// The one product: a switch with its own four-row GATT service.
pub struct FixtureProduct;

impl Product for FixtureProduct {
    type GattId = FixtureAttr;

    const PROFILE: &'static [ProductAttribute<Self::GattId>] = &FIXTURE_PROFILE;

    fn on_mesh(request: MeshRequest, response: &mut MeshResponse) {
        match request.op {
            // A query is answered, not applied: the switch state does not move.
            OP_QUERY => {
                response.op = OP_STATUS;
                response.payload[0] = PRESENT;
                response.len = 1;
            }
            OP_TOGGLE => {
                let next = !is_on();
                set_state(next);

                response.op = OP_STATUS;
                response.payload[0] = u8::from(next);
                response.len = 1;
            }
            // Not ours: the platform (or another product) owns this opcode.
            _ => {}
        }
    }

    fn on_uart(request: UartRequest<'_>, response: &mut UartResponse) {
        if request.op == OP_READ_STATE {
            response.payload[0] = u8::from(is_on());
            response.len = 1;
        }
    }

    fn on_gatt_read(id: FixtureAttr, request: GattReadRequest<'_>) -> GattReadOutcome {
        match id {
            FixtureAttr::State => {
                if request.out.is_empty() {
                    return GattReadOutcome::Value(0);
                }
                request.out[0] = u8::from(is_on());
                GattReadOutcome::Value(1)
            }
            FixtureAttr::StateCccd => {
                if request.out.len() < 2 {
                    return GattReadOutcome::Value(0);
                }
                // The high byte is zero for every subscription value this
                // descriptor serves, so the two byte loads cannot tear in a way
                // that matters.
                request.out[0] = CCCD_LO.load(Ordering::Relaxed);
                request.out[1] = CCCD_HI.load(Ordering::Relaxed);
                GattReadOutcome::Value(2)
            }
        }
    }

    fn on_gatt_write(id: FixtureAttr, request: GattWriteRequest<'_>) -> GattWriteOutcome {
        match id {
            FixtureAttr::State => match request.payload {
                [0] => {
                    set_state(false);
                    GattWriteOutcome::Accepted
                }
                [1] => {
                    set_state(true);
                    GattWriteOutcome::Accepted
                }
                // One byte, but not a switch state.
                [_] => GattWriteOutcome::Error(AttError::WriteNotPermitted),
                // Empty or more than one byte: the value has a fixed width.
                _ => GattWriteOutcome::Error(AttError::InvalidAttributeValueLength),
            },
            FixtureAttr::StateCccd => match request.payload {
                [lo, hi] => {
                    CCCD_LO.store(*lo, Ordering::Relaxed);
                    CCCD_HI.store(*hi, Ordering::Relaxed);
                    GattWriteOutcome::Accepted
                }
                _ => GattWriteOutcome::Error(AttError::InvalidAttributeValueLength),
            },
        }
    }
}

#[cfg(test)]
mod tests;
