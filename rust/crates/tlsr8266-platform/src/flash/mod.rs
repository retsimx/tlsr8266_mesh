//! Flash-side platform helpers that the one flash map drives.

pub mod product_store;

use tlsr8266_hal::drivers::flash::flash_erase_sector;

use crate::config::FLASH_MAP;

/// Erase the 4 KiB flash sector at `addr`.
///
/// Every erase of the running platform goes through here. A sector erase keeps
/// interrupts masked until the flash part has finished: 19 to 28 ms measured on
/// the bench part, and a part's worst case is far longer. Inside a BLE
/// connection event the radio keeps acknowledging the central's packets in
/// hardware all that time, into a receive ring that only moves when the RF RX
/// interrupt runs, so every packet but the last would be acknowledged and then
/// overwritten. The receive window is therefore closed first, in the same
/// critical section as the erase: nothing is acknowledged while interrupts are
/// masked, and the central retransmits from the next connection event. Outside
/// a receive window the call changes nothing.
///
/// A short program does not need this. Sixteen bytes mask interrupts for about
/// 140 µs, which the ring's one packet of slack covers.
///
/// Platform-internal: `addr` is not bounds-checked, so a product never gets
/// this; it erases its own sector through [`product_store::erase`].
///
/// - **Context**: task or interrupt. **Blocking**: for the erase, interrupts masked.
/// - **Errors**: `Err(())` when the SPI bus stalled; the sector is then unchanged
///   or partly erased.
pub(crate) fn erase_sector(addr: u32) -> Result<(), ()> {
    critical_section::with(|_| {
        tlsr8266_radio::close_receive_window();
        flash_erase_sector(addr)
    })
}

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
            let _ = erase_sector(sector);
        }
    });
}

#[cfg(test)]
#[coverage(off)]
mod tests {
    use super::*;
    use tlsr8266_hal::drivers::flash::fake_flash::FakeFlash;

    /// How often the transceiver stop command was written since the last reset.
    fn transceiver_stops() -> usize {
        use tlsr8266_radio::host_mmio::{FakeMmio, REG_BASE_ADDR};

        /// Datasheet offset of `reg_rf_mode_control`; `0x80` is "stop".
        const REG_RF_MODE_CONTROL: u32 = 0xf00;

        FakeMmio::writes()
            .iter()
            .filter(|w| w.addr == (REG_RF_MODE_CONTROL | REG_BASE_ADDR) && w.value == 0x80)
            .count()
    }

    /// Regression (issue 126): an erase masks interrupts for tens of
    /// milliseconds. With a receive window open the radio would go on
    /// acknowledging packets it then overwrites, so the erase must close the
    /// window first.
    #[test]
    fn erase_sector_closes_an_open_receive_window_first() {
        use tlsr8266_radio::host_mmio::FakeMmio;

        const SECTOR: u32 = 0x78000;
        FakeFlash::reset();
        FakeFlash::write_slice(SECTOR, &[0u8; 4]);
        tlsr8266_radio::set_receive_window_open(true);
        FakeMmio::reset();

        assert!(erase_sector(SECTOR).is_ok());

        assert_eq!(transceiver_stops(), 1, "the transceiver is stopped");
        let mut erased = [0u8; 4];
        FakeFlash::read_slice(SECTOR, &mut erased);
        assert_eq!(erased, [0xff; 4], "and the sector is erased");

        tlsr8266_radio::set_receive_window_open(false);
    }

    /// Outside a receive window an erase leaves the radio alone: the mesh
    /// listening between connection events is not interrupted.
    #[test]
    fn erase_sector_leaves_the_radio_alone_outside_a_receive_window() {
        use tlsr8266_radio::host_mmio::FakeMmio;

        const SECTOR: u32 = 0x78000;
        FakeFlash::reset();
        tlsr8266_radio::set_receive_window_open(false);
        FakeMmio::reset();

        assert!(erase_sector(SECTOR).is_ok());

        assert_eq!(FakeFlash::erase_count(SECTOR), 1);
        assert_eq!(transceiver_stops(), 0, "the transceiver is not stopped");
    }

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
