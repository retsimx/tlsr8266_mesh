//! # Non-shipping fixture product: a two-command switch
//!
//! This crate exists to prove that the platform is replaceable: it implements
//! the same [`tlsr8266_platform::api::Product`] trait as the lamp, expands the
//! platform's `entry!` macro for the three ABI symbols a final TC32 image needs
//! (`main_entrypoint`, `irq_handler` and `#[panic_handler]`), and links through
//! the same `llc`/`ld.lld`/`sdk/boot.link` pipeline without editing
//! `tlsr8266-platform` and without depending on `tlsr8266-radio` at all.
//!
//! It is deliberately *not* an appliance. There is no PWM, no lamp transition,
//! no hand-written advertisement payload (the platform builds the vendor
//! advertisement from the fixture's firmware identity) and no release wiring.
//! It does serve one real product surface: a four-row GATT service at handles
//! 29–32 (a switch-state characteristic and its client-configuration
//! descriptor), validated and gated by the platform like any other product
//! slice. Its only commands are a presence query and a toggle.
//!
//! Build it explicitly — it is not a default target:
//!
//! ```text
//! sdk/build_firmware.py --package fixture-product --image-name fixture_switch \
//!     --version-file rust/crates/fixture-product/src/version.rs
//! ```
#![feature(coverage_attribute)]
#![cfg_attr(not(test), no_std)]

mod app;
mod config;
mod product;
pub mod version;

use crate::product::FixtureProduct;

// The ABI entry points, the interrupt fan-out and the platform task wrappers
// are platform code: the expansion below stamps them for this product.
tlsr8266_platform::entry!(product = FixtureProduct, main = app::main_task);
