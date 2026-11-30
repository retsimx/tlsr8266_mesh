//! Firmware configuration constants, split by the layer that owns them.
//!
//! `product` holds this lamp's identity and PWM wiring; `platform` holds mesh
//! identity, credentials and the flash map. Both are re-exported flat so every
//! existing `crate::config::X` path keeps resolving unchanged.

mod platform;
mod product;

pub use platform::*;
pub use product::*;
