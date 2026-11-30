//! Generic GATT model, wire codec and attribute server.
//!
//! This module is profile-agnostic: [`model`] owns the compiled attribute types
//! and the backend seam, [`codec`] parses ATT requests and encodes responses,
//! and [`server`] runs discovery, reads and writes over whatever profile it is
//! handed. The concrete 28-handle profile and every value binding belong to the
//! platform crate.

mod codec;
mod model;
mod server;

pub use codec::{AttRequest, AttResponse, GattOp};
pub use model::{
    AttError, AttrPermissions, AttrRole, AttrUuid, CompiledAttr, GattBackend, GattReadKind,
    GattReadOutcome, GattReadRequest, GattWriteKind, GattWriteOutcome, GattWriteRequest,
    ProfileView, ValueLength,
};
pub use server::GattServer;
