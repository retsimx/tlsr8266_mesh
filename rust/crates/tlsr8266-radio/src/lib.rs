//! The TLSR8266 radio: BLE link layer, GATT server, AES pairing, RF driver and
//! mesh link layer.
//!
//! # Boundary
//!
//! This crate sits directly above the HAL in the `pac <- hal <- radio <-
//! firmware` DAG. It may name `core`, `critical-section`, its sibling protocol
//! crates and the HAL, and nothing else: **it must never name the application
//! layer** (`app`, `config`, `version`, `ota`, `uart`, `mesh`, `light`,
//! `diagnostics`, `logging`). Everything the firmware owes the radio arrives
//! through the [`RadioCoexistence`] hooks.
//!
//! Module map (normative, issue #72 / design 032 §3):
//!
//! - [`ble`] — link-layer connection, channel selection and flash configuration
//! - [`gatt`] — the generic attribute server, ATT codec and profile model
//! - [`mesh_ll`] — mesh frame processing and advertisements
//! - [`rf`] — the RF driver, its register tables and the register-level `rf_drv`
//!   helpers
//! - [`irq`] — the interrupt-facing state machines
//! - [`facade`] — the surface the firmware drives the radio through

#![feature(coverage_attribute)]
#![cfg_attr(target_os = "none", no_std)]
// The project mandates `Result<_, ()>` for fallible hardware/protocol calls
// (docs/checklists/firmware.md); a richer error type would invent information
// these call sites do not have.
#![allow(clippy::result_unit_err)]

pub mod ble {
    pub mod channel_selection;
    pub mod connection;
    pub mod flash_config;
}

pub mod gatt;

pub mod mesh_ll {
    pub mod adv;
    pub mod packet_processing;
}

pub mod rf {
    pub mod drv_8266;
    pub mod tables;
}

pub mod coex;
pub mod config;

pub use coex::{
    AttTxPacket, ConnectionPlan, FrameAuth, FrameIngressTag, RadioCoexistence, RadioFrame,
};

pub use gatt::{
    AttError, AttrPermissions, AttrRole, AttrUuid, CompiledAttr, GattBackend, GattReadKind,
    GattReadOutcome, GattReadRequest, GattServer, GattWriteKind, GattWriteOutcome,
    GattWriteRequest, ProfileView,
};

/// Host-only access to the radio's advertisement packet, for the host tests of
/// the crates above it.
///
/// The static is `pub(crate)`: the radio builds and transmits it, and no
/// production code outside this crate may read or write it. This accessor is
/// compiled for host builds only, so the target image keeps no such surface.
#[cfg(not(target_os = "none"))]
#[doc(hidden)]
pub use rf::drv_8266::pkt_adv_for_test;
/// Host-only access to the fake MMIO bank the radio runs against, for the
/// tests of the crates above it (they may not name the PAC themselves).
#[cfg(not(target_os = "none"))]
pub mod host_mmio {
    pub use tlsr8266_pac::fake_mmio::FakeMmio;
    pub use tlsr8266_pac::{FLD_RF_IRQ_MASK, REG_BASE_ADDR};
}

pub mod facade;
pub mod irq;
pub mod types;

/// The radio surface the firmware names: identity, pairing, link state and the
/// boot-time initialisation entry points.
pub use facade::*;
