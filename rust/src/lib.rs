#![feature(coverage_attribute)]
#![cfg_attr(not(test), no_std)]

mod app;
mod config;
mod light;
mod product;
pub mod version;

use crate::product::LightProduct;

/// Bit-manipulation macros live in the PAC crate; re-exported here so existing
/// `use crate::{BIT, ...}` paths keep resolving.
pub use tlsr8266_pac::{BIT, BIT_MASK_LEN, BIT_RNG};

#[cfg(test)]
mod wire_contract_tests;

// The ABI entry points, the interrupt fan-out and the platform task wrappers
// are platform code: the expansion below stamps them for this product. The
// bodies live in `tlsr8266_platform`.
tlsr8266_platform::entry!(product = LightProduct, main = app::main_task);
