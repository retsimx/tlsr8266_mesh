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
/// SRAM identification record and the mesh OTA start answer carry, `name` is the
/// GATT device name, and `manufacturer`/`model` are the Device Information
/// strings (clamped to 16 and 12 bytes when served); `vendor_id` is the
/// manufacturer id in the advertisement and mesh frames, and `product_id` is the
/// scan-response product UUID.
///
/// # Contract
///
/// - **Owner**: the product composes it (usually a `const`); the platform installs and serves it.
/// - **Context**: compile time; passed once to `runtime::platform_init` in the main task.
/// - **Blocking**: n/a — a value.
/// - **Allocation**: no heap; a `Copy` value of `'static` strings, copied into platform statics.
/// - **Errors**: n/a — over-long strings are clamped when served, not refused.
/// - **Mutates**: n/a — there is no run-time setter; a new identity needs a new image.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct FirmwareIdentity {
    pub vendor_id: u16,
    pub product_id: u16,
    pub firmware_version: u32,
    pub manufacturer: &'static str,
    pub model: &'static str,
    pub name: &'static [u8],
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
        }
    }
}

impl Default for FirmwareIdentity {
    fn default() -> Self {
        Self::new(0, 0, 0)
    }
}

/// The default mesh credentials a product installs at boot.
///
/// The credentials belong to the platform, not to the radio: the pairing state
/// seeds its 16-byte buffers from them and the out-of-mesh record is rebuilt
/// from them. Every string is clamped to the 16-byte block on seeding; the LTK
/// is copied verbatim.
///
/// # Contract
///
/// - **Owner**: the product declares it; the platform owns the credential buffers seeded from it.
/// - **Context**: compile time; passed once to `runtime::platform_init` in the main task.
/// - **Blocking**: n/a — a value.
/// - **Allocation**: no heap; a `Copy` value, copied into platform statics (strings clamped to
///   16 bytes, the LTK verbatim).
/// - **Errors**: n/a — over-long strings are clamped silently.
/// - **Mutates**: n/a — later credential changes come from the pairing flow, not the product.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct MeshDefaults {
    /// Mesh network name seeded into the pairing config; clamped to 16 bytes.
    pub name: &'static str,
    /// Mesh network password seeded into the pairing config; clamped to 16 bytes.
    pub pwd: &'static str,
    /// Password-encoding session key; clamped to 16 bytes.
    pub pwd_encode_sk: &'static str,
    /// Mesh long-term key seeded into the pairing config.
    pub ltk: [u8; 16],
    /// Network name advertised while the device is out of a mesh.
    pub out_of_mesh_name: &'static str,
    /// Magic byte marking a valid pairing record in flash.
    pub pair_valid_flag: u8,
}
