#![feature(coverage_attribute)]
#![cfg_attr(not(test), no_std)]

#[cfg(target_os = "none")]
use core::panic::PanicInfo;

mod app;
mod config;
mod irq;
mod light;
mod ota;
mod product;
pub mod version;

/// Bit-manipulation macros live in the PAC crate; re-exported here so existing
/// `use crate::{BIT, ...}` paths keep resolving.
pub use tlsr8266_pac::{BIT, BIT_MASK_LEN, BIT_RNG};

#[cfg(test)]
mod wire_contract_tests;

/// Panic handler: mark the reset, persist the message, reboot.
///
/// The language item has to live in the final artifact's crate, so it stays
/// here; the body, its ordering contract and the sinks it drives live in
/// `tlsr8266_platform::panic`.
#[cfg(target_os = "none")]
#[panic_handler]
pub fn panic(info: &PanicInfo) -> ! {
    tlsr8266_platform::panic::panic_impl(info)
}

// no_mangle because this is referenced as an entrypoint from the assembler bootstrap
#[no_mangle]
#[coverage(off)]
pub extern "C" fn main_entrypoint() {
    tlsr8266_platform::runtime::boot(ota::LIGHT_OTA_BOOT_CONFIG, app::spawn_main);
}
