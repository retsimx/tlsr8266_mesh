//! Response-matrix tests for the platform-owned legacy GATT profile.
//!
//! Every assertion is derived from `tests/fixtures/gatt_compat.txt`: handle
//! values, group ends, property bytes, descriptor text and the `att.case.*`
//! behaviours (deferred pair read, consume-on-read, silent vs ATT error).
//!
//! Host tests share process-wide statics, so each test starts from a known reset
//! and they are serialised against each other. The reset, packet and assertion
//! helpers below are the single copy every sibling module reuses through
//! `use super::*`.

// Explicitly gated so the layering gate resolves each body as test-only code,
// exactly as it resolves this module from `gatt/mod.rs`.
#[cfg(test)]
mod legacy_dispatch;
#[cfg(test)]
mod legacy_matrix;
#[cfg(test)]
mod notify;
#[cfg(test)]
mod product_access;
#[cfg(test)]
mod product_service;
#[cfg(test)]
mod validator;

use std::sync::Mutex;

use mesh_protocol::packet_types::{Packet, PacketAttRawValue, PacketL2capHead};
use tlsr8266_radio::GattServer;

use super::{clear_pending_notifications, seed_identity, set_spp_command_for_test, PlatformGatt};
use crate::test_product::TestProduct;

static GATT_SERIAL: Mutex<()> = Mutex::new(());

fn serial() -> std::sync::MutexGuard<'static, ()> {
    GATT_SERIAL
        .lock()
        .unwrap_or_else(|error| error.into_inner())
}

/// The deployed product composition the response matrix is pinned against: the
/// device name, DIS manufacturer name, model number and build version the lamp
/// installs at boot.
fn canonical_identity() -> crate::config::FirmwareIdentity {
    crate::config::FirmwareIdentity {
        name: b"Telink tLight",
        manufacturer: "Telink",
        model: "tLight",
        firmware_version: 0,
        ..crate::config::FirmwareIdentity::default()
    }
}

/// Restore every GATT-owned global, then serve the power-on defaults.
fn reset_gatt() {
    super::base::reset_identity_for_test();
    seed_identity(&canonical_identity());
    // A notification queued by an earlier test must not reach the next one.
    clear_pending_notifications();
}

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

fn server() -> GattServer<PlatformGatt<TestProduct>> {
    GattServer::new(PlatformGatt::<TestProduct>::legacy_profile())
}

/// Read one handle and return the served value bytes.
fn read_handle(handle: u16) -> Option<Vec<u8>> {
    let response = server().handle_packet(&att_packet(0x0a, 3, handle, &[]))?;
    let len = response.head().l2cap_len as usize - 1;
    let rsp = response.att_read_rsp();
    assert_eq!(rsp.opcode, 0x0b);
    Some(rsp.value[..len].to_vec())
}

/// Read By Type for a 128-bit UUID starting at `start`; single-value response.
fn read_by_type128(start: u16, end: u16, uuid: &[u8; 16]) -> Option<Packet> {
    let mut value = [0u8; 18];
    value[0..2].copy_from_slice(&end.to_le_bytes());
    value[2..18].copy_from_slice(uuid);
    server().handle_packet(&att_packet(0x08, 21, start, &value))
}

fn assert_att_error(response: Option<Packet>, request_opcode: u8, reason: u8) {
    let response = response.expect("expected an ATT error response");
    let rsp = response.att_err_rsp();
    assert_eq!(rsp.opcode, 0x01, "error response opcode");
    assert_eq!(rsp.err_opcode, request_opcode, "failed request opcode");
    assert_eq!(rsp.err_reason, reason, "ATT error reason");
}
