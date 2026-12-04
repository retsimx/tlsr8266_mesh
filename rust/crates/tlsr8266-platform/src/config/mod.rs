//! Minimal fixed-copy platform and product configuration.
//!
//! Three unrelated concerns live in one `config` surface and one module each:
//! the [`FLASH_MAP`] and the reset erase plan (`flash_map`), peripheral
//! ownership (`peripheral`), and the platform-stamped records (`identity`).
//! Everything is re-exported here, so `tlsr8266_platform::config::X` is the one
//! path every consumer uses and the split stays invisible to them.

mod flash_map;
mod identity;
mod peripheral;

pub use flash_map::{
    FlashMap, Region, RegionKind, ResetErasePlan, ResetPolicy, FLASH_END, FLASH_MAP, SECTOR_SIZE,
};
pub use identity::{FirmwareIdentity, MeshDefaults, PANIC_SECTOR, PANIC_VALID_FLAG};
pub use peripheral::{
    claims_are_valid, class_of, gpio_pin, PeripheralClaim, PeripheralClass, PeripheralId,
};
