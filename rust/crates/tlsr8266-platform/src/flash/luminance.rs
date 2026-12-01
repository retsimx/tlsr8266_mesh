//! The luminance sector store.
//!
//! Flash SPI is a radio/platform-reserved peripheral (see
//! [`crate::config::PeripheralId::FlashSpi`]), so a product reaches the bytes in
//! the map's luminance sector through this store instead of naming a `flash_*`
//! entry point. The platform owns the sector and its address; the product owns
//! the bytes in it — nothing here decodes or validates a record.
//!
//! Every call takes a byte offset *within* the sector, so the sector base has
//! exactly one source ([`crate::config::FLASH_MAP`]). The store does not bound
//! check and never wraps by itself: the product's write pointer decides when the
//! sector is full and calls [`erase`]. A chunked read may run past the sector's
//! last byte, which only ever reads the neighbouring sector; a write must not.

// The project mandates `Result<_, ()>` for fallible hardware calls
// (docs/checklists/firmware.md); the only failure here is a bus timeout, so a
// richer error type would invent information these call sites do not have.
#![allow(clippy::result_unit_err)]

use tlsr8266_hal::drivers::flash::{flash_erase_sector, flash_read_page, flash_write_page};

use crate::config::{RegionKind, FLASH_MAP};

/// First byte of the map's luminance sector.
pub const LUMINANCE_SECTOR: u32 = FLASH_MAP.region(RegionKind::Luminance).start;

/// Read `buf.len()` bytes at `offset` bytes into the luminance sector.
///
/// A dead bus leaves `buf` partially written; the caller decides whether the
/// prefix is usable.
pub fn read(offset: u32, buf: &mut [u8]) -> Result<(), ()> {
    flash_read_page(
        LUMINANCE_SECTOR + offset,
        buf.len() as u32,
        buf.as_mut_ptr(),
    )
}

/// Write `data` at `offset` bytes into the luminance sector.
pub fn write(offset: u32, data: &[u8]) -> Result<(), ()> {
    flash_write_page(LUMINANCE_SECTOR + offset, data.len() as u32, data.as_ptr())
}

/// Erase the luminance sector.
pub fn erase() -> Result<(), ()> {
    flash_erase_sector(LUMINANCE_SECTOR)
}

#[cfg(test)]
#[coverage(off)]
mod tests {
    use super::*;
    use crate::config::{RegionKind, FLASH_MAP, SECTOR_SIZE};
    use tlsr8266_hal::drivers::flash::fake_flash::FakeFlash;

    /// The store addresses the map's luminance sector, not a literal.
    #[test]
    fn the_store_targets_the_map_luminance_sector() {
        assert_eq!(
            LUMINANCE_SECTOR,
            FLASH_MAP.region(RegionKind::Luminance).start
        );
    }

    /// A byte offset is relative to the sector base: offset 0 lands on the
    /// sector's first byte, and the neighbouring sector stays untouched.
    #[test]
    fn write_and_read_are_relative_to_the_luminance_sector() {
        FakeFlash::reset();

        write(0, &[0x11, 0x22, 0x33]).expect("the fake device accepts the write");
        let mut read_back = [0u8; 3];
        read(0, &mut read_back).expect("the fake device accepts the read");
        assert_eq!(read_back, [0x11, 0x22, 0x33]);

        let mut at_base = [0u8; 3];
        FakeFlash::read_slice(LUMINANCE_SECTOR, &mut at_base);
        assert_eq!(at_base, [0x11, 0x22, 0x33], "offset 0 is the sector base");

        // The sector before the store and the sector after it are untouched.
        let mut before = [0xFFu8; 4];
        FakeFlash::read_slice(LUMINANCE_SECTOR - 4, &mut before);
        assert_eq!(before, [0xFF; 4]);
        let mut after = [0xFFu8; 4];
        FakeFlash::read_slice(LUMINANCE_SECTOR + SECTOR_SIZE, &mut after);
        assert_eq!(after, [0xFF; 4]);

        // A non-zero offset lands that many bytes into the sector.
        write(100, &[0xAB]).expect("the fake device accepts the write");
        let mut deep = [0u8; 1];
        FakeFlash::read_slice(LUMINANCE_SECTOR + 100, &mut deep);
        assert_eq!(deep, [0xAB]);

        FakeFlash::reset();
    }

    /// Erasing clears the whole sector and touches no other one.
    #[test]
    fn erase_clears_only_the_luminance_sector() {
        FakeFlash::reset();
        let sector = [0x5Au8; SECTOR_SIZE as usize];
        FakeFlash::write_slice(LUMINANCE_SECTOR, &sector);
        let neighbour = [0x5Au8; 8];
        FakeFlash::write_slice(LUMINANCE_SECTOR - 8, &neighbour);

        erase().expect("the fake device accepts the erase");

        let mut cleared = [0u8; SECTOR_SIZE as usize];
        FakeFlash::read_slice(LUMINANCE_SECTOR, &mut cleared);
        assert!(cleared.iter().all(|&byte| byte == 0xFF));
        assert_eq!(FakeFlash::erase_count(LUMINANCE_SECTOR), 1);

        let mut untouched = [0u8; 8];
        FakeFlash::read_slice(LUMINANCE_SECTOR - 8, &mut untouched);
        assert_eq!(untouched, [0x5A; 8]);

        FakeFlash::reset();
    }
}
