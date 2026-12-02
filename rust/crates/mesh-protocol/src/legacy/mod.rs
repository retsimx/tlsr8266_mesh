//! Deployed Telink wire opcodes, split by the layer that answers them.
//!
//! [`platform`] holds the opcodes the platform owns — pairing, administration,
//! OTA and link-level reports — and [`light`] holds the lamp's own control
//! commands and parameters. The split is physical: `tlsr8266-platform` may name
//! `legacy::platform` but never `legacy::light`.

pub mod light;
pub mod platform;
