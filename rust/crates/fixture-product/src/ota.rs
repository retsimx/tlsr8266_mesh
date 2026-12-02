//! Product-local OTA boot configuration.
//!
//! All OTA state, policy, staging, verification, recovery and the `.ram_code`
//! boot entry live in `tlsr8266_platform::ota`. This module only supplies the
//! by-value boot configuration the platform's entry point takes — proving the
//! boot configuration is a product input, not a platform constant.

pub use tlsr8266_platform::ota::flash_layout;

use tlsr8266_platform::config::{RegionKind, FLASH_MAP, SECTOR_SIZE};
use tlsr8266_platform::ota::OtaBootConfig;

/// Boot copy configuration, materialised as immediates before any erase.
///
/// Deliberately a `const`, never a `static`: a static would land in `.rodata`,
/// which the copy itself erases, so the config must reach `ota_boot_copy` by
/// value before sector zero is gone.
pub const FIXTURE_OTA_BOOT_CONFIG: OtaBootConfig = OtaBootConfig {
    ready_flag_addr: flash_layout::FLASH_ADR_OTA_READY_FLAG,
    ready_flag_value: flash_layout::FLASH_OTA_READY_FLAG,
    header_bin_size_offset: flash_layout::HEADER_BIN_SIZE_OFFSET,
    staging_addr: FLASH_MAP.region(RegionKind::OtaStaging).start,
    max_image_bytes: flash_layout::FW_SIZE_MAX_K * 1024,
    sector_size: SECTOR_SIZE,
};

// The by-value boot configuration must agree with the published flash layout
// contract, and the image ceiling is the 128 KiB application slot.
const _: () =
    assert!(FIXTURE_OTA_BOOT_CONFIG.ready_flag_addr == flash_layout::FLASH_ADR_OTA_READY_FLAG);
const _: () =
    assert!(FIXTURE_OTA_BOOT_CONFIG.ready_flag_value == flash_layout::FLASH_OTA_READY_FLAG);
const _: () = assert!(FIXTURE_OTA_BOOT_CONFIG.max_image_bytes == 131_072);
