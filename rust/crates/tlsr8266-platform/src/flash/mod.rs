//! Flash-side platform helpers that the one flash map drives.

pub mod product_store;

use tlsr8266_hal::drivers::flash::flash_erase_sector;

use crate::config::FLASH_MAP;

/// Erase every configuration sector an ordinary factory reset clears.
///
/// Drives [`crate::config::ResetErasePlan`]: every [`crate::config::ResetPolicy::Erase`]
/// sector in ascending address order, then the reset-count sector exactly once,
/// last, so a power loss partway through still leaves the sequence state that
/// points at the partly erased configuration. The MAC sector, the OTA ready
/// sentinel and the OTA staging area carry `Preserve`/`Special` policies and are
/// never touched here.
///
/// Erasing is a multi-step hardware sequence that must not be interrupted, so the
/// whole plan runs inside one critical section.
pub fn erase_config_sectors() {
    critical_section::with(|_| {
        for sector in FLASH_MAP.reset_erase_plan() {
            // A sector that fails to erase simply stays intact; the config
            // record it holds is then still found by the boot scan.
            let _ = flash_erase_sector(sector);
        }
    });
}

#[cfg(test)]
#[coverage(off)]
mod tests {
    use super::*;
    use tlsr8266_hal::drivers::flash::fake_flash::FakeFlash;

    /// The physical erase history is the pinned order, once per sector.
    #[test]
    fn erase_config_sectors_erases_the_pinned_sectors_once_each() {
        FakeFlash::reset();

        erase_config_sectors();

        let expected = [
            0x77000, 0x78000, 0x79000, 0x7B000, 0x7C000, 0x7D000, 0x7E000, 0x7F000, 0x7A000,
        ];
        assert_eq!(FakeFlash::erase_history(), expected);
        for addr in expected {
            assert_eq!(FakeFlash::erase_count(addr), 1);
        }

        FakeFlash::reset();
    }

    /// MAC, the ready sentinel and the staging area stay untouched.
    #[test]
    fn erase_config_sectors_preserves_mac_ready_flag_and_staging() {
        FakeFlash::reset();

        erase_config_sectors();

        assert_eq!(FakeFlash::erase_count(0x76000), 0, "the MAC sector");
        assert_eq!(FakeFlash::erase_count(0x3F000), 0, "the OTA ready sector");
        for sector in 0..32 {
            assert_eq!(
                FakeFlash::erase_count(0x40000 + sector * 0x1000),
                0,
                "the OTA staging area"
            );
        }

        FakeFlash::reset();
    }
}
