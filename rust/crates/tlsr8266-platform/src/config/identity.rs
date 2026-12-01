//! The records the platform stamps for the host tools and the mesh: the firmware
//! identity, and the panic-record sector with its valid flag.
//!
//! Both are contracts with something outside the firmware — the GATT/OTA/mesh
//! answers for the identity, `probe-tlsr` and the panic report for the record —
//! so they sit together and are pinned to their historical values.

use super::flash_map::{RegionKind, FLASH_MAP};

/// Flash sector holding the persisted panic record.
///
/// A host-tool contract: `read`/`clear` and the panic report delivered over the
/// mesh all address this sector. It is defined from [`FLASH_MAP`] so the address
/// has exactly one source.
pub const PANIC_SECTOR: u32 = FLASH_MAP.region(RegionKind::Panic).start;

/// Valid-flag byte at offset 0 of [`PANIC_SECTOR`].
///
/// The flag is the record's only trust marker, so it is always programmed last:
/// an interrupted write then leaves the sector without a valid record.
pub const PANIC_VALID_FLAG: u8 = 0xDE;

// Pins: both values are contracts with the host tools, so neither may drift.
const _: () = assert!(PANIC_SECTOR == 0x7B000);
const _: () = assert!(PANIC_VALID_FLAG == 0xDE);

/// The firmware identity the platform stamps on the image.
///
/// It is platform-owned and composed once by the product from the build version
/// and the product's own strings. `firmware_version` is the word the retained
/// SRAM identification record and the mesh OTA start answer carry, and `name` is
/// the GATT device name; `manufacturer`, `model` and `capabilities` describe the
/// product in the same record.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct FirmwareIdentity {
    pub vendor_id: u16,
    pub product_id: u16,
    pub firmware_version: u32,
    pub manufacturer: &'static str,
    pub model: &'static str,
    pub name: &'static [u8],
    pub capabilities: u16,
}

impl FirmwareIdentity {
    /// The build-version triple with empty product strings.
    ///
    /// Callers that report the build version (OTA answers, tests) need no
    /// product strings; a product that installs an identity spells out every
    /// field with a struct literal so the served name cannot be left empty by
    /// accident.
    pub const fn new(vendor_id: u16, product_id: u16, firmware_version: u32) -> Self {
        Self {
            vendor_id,
            product_id,
            firmware_version,
            manufacturer: "",
            model: "",
            name: b"",
            capabilities: 0,
        }
    }
}

impl Default for FirmwareIdentity {
    fn default() -> Self {
        Self::new(0, 0, 0)
    }
}
