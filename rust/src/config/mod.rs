//! Firmware configuration constants, split by the layer that owns them.
//!
//! `product` holds this lamp's identity and PWM wiring; `platform` holds mesh
//! identity and credentials. Both are re-exported flat so every existing
//! `crate::config::X` path keeps resolving unchanged. Flash addresses live in
//! `tlsr8266_platform::config::FLASH_MAP` instead, which is their one source.

mod platform;
mod product;

pub use platform::*;
pub use product::*;
