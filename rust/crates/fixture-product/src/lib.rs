//! # Non-shipping fixture product: a two-command switch
//!
//! This crate exists to prove that the platform is replaceable: it implements
//! the same [`tlsr8266_platform::api::Product`] trait as the lamp, owns the
//! three ABI obligations a final TC32 image needs (`main_entrypoint`,
//! `irq_handler` and `#[panic_handler]`), and links through the same
//! `llc`/`ld.lld`/`sdk/boot.link` pipeline without editing
//! `tlsr8266-platform` or `tlsr8266-radio`.
//!
//! It is deliberately *not* an appliance. There is no PWM, no lamp transition,
//! no vendor advertisement payload and no release wiring. It does serve one real
//! product surface: a four-row GATT service at handles 29–32 (a switch-state
//! characteristic and its client-configuration descriptor), validated and gated
//! by the platform like any other product slice. Its only commands are a
//! presence query and a toggle.
//!
//! Build it explicitly — it is not a default target:
//!
//! ```text
//! sdk/build_firmware.py --package fixture-product --image-name fixture_switch \
//!     --version-file rust/crates/fixture-product/src/version.rs
//! ```
#![feature(coverage_attribute)]
#![cfg_attr(not(test), no_std)]

#[cfg(target_os = "none")]
use core::panic::PanicInfo;

mod app;
mod config;
mod irq;
mod ota;
mod product;
pub mod version;

/// Panic handler: mark the reset, persist the message, reboot.
///
/// The language item has to live in the final artifact's crate, so it stays
/// here; the body and its ordering contract live in `tlsr8266_platform::panic`.
#[cfg(target_os = "none")]
#[panic_handler]
pub fn panic(info: &PanicInfo) -> ! {
    tlsr8266_platform::panic::panic_impl(info)
}

// no_mangle because this is referenced as an entrypoint from the assembler bootstrap
#[no_mangle]
#[coverage(off)]
pub extern "C" fn main_entrypoint() {
    tlsr8266_platform::runtime::boot(ota::FIXTURE_OTA_BOOT_CONFIG, app::spawn_main);
}
