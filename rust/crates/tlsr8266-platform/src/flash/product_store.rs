//! The product-owned flash sector store.
//!
//! Flash SPI is a radio/platform-reserved peripheral (see
//! [`crate::config::PeripheralId::FlashSpi`]), so a product reaches the bytes in
//! the map's product sector through this store instead of naming a `flash_*`
//! entry point. The platform owns the sector and its address; the product owns
//! the bytes in it — nothing here decodes or validates a record.
//!
//! Every call takes a byte offset *within* the sector, so the sector base has
//! exactly one source ([`crate::config::FLASH_MAP`]). The store refuses any
//! access that would leave the sector: an out-of-sector read or write returns
//! `Err(())` without touching the flash, so neither a stray offset nor a chunk
//! read can reach a neighbouring region's bytes. The product's write pointer
//! still decides when the sector is full and calls [`erase`].
//!
//! # Contract
//!
//! - **Owner**: platform owns the sector (`RegionKind::Product`, `0x78000`, 4 KiB); the product
//!   owns its bytes and their format.
//! - **Context**: task or main task; not the product's interrupt callbacks (no flash there).
//! - **Blocking**: busy-waits on the flash SPI with interrupts masked; `erase` takes ~100 ms
//!   (the watchdog is cleared first).
//! - **Allocation**: none; reads into and writes from the caller's buffer, nothing retained.
//! - **Errors**: `Err(())` for an access past the sector (flash untouched) or a stalled bus (a
//!   read may leave `buf` partly written).
//! - **Mutates**: the product sector only; factory reset and kick-out erase it.

// The project mandates `Result<_, ()>` for fallible hardware calls
// (docs/checklists/firmware.md); the only runtime failure here is a bus timeout,
// so a richer error type would invent information these call sites do not have.
#![allow(clippy::result_unit_err)]

use tlsr8266_hal::drivers::flash::{flash_read_page, flash_write_page};

use super::erase_sector;

use crate::config::{RegionKind, FLASH_MAP, SECTOR_SIZE};

/// First byte of the map's product sector.
pub const PRODUCT_SECTOR: u32 = FLASH_MAP.region(RegionKind::Product).start;

/// Bytes in the map's product sector: the whole span the store may touch.
pub const PRODUCT_SECTOR_SIZE: u32 = {
    let region = FLASH_MAP.region(RegionKind::Product);
    region.end - region.start
};

// The map gives every region whole 4 KiB sectors; the store's one-sector
// contract depends on it, so a map change fails to compile here.
const _: () = assert!(PRODUCT_SECTOR_SIZE == SECTOR_SIZE);

/// Whether `[offset, offset + len)` lies inside the product sector.
///
/// Checked arithmetic keeps a `u32::MAX` offset (or a length that cannot even be
/// represented) from wrapping into an in-bounds address.
fn within_sector(offset: u32, len: usize) -> bool {
    let Ok(len) = u32::try_from(len) else {
        return false;
    };
    offset
        .checked_add(len)
        .is_some_and(|end| end <= PRODUCT_SECTOR_SIZE)
}

/// Read `buf.len()` bytes at `offset` bytes into the product sector.
///
/// A dead bus leaves `buf` partially written; the caller decides whether the
/// prefix is usable. A request that would leave the sector is refused and reads
/// nothing.
pub fn read(offset: u32, buf: &mut [u8]) -> Result<(), ()> {
    if !within_sector(offset, buf.len()) {
        return Err(());
    }
    // A zero-length request never needs the bus, and passing the sector's end
    // address to `flash_read_page` would name a byte the store does not own.
    if buf.is_empty() {
        return Ok(());
    }
    flash_read_page(PRODUCT_SECTOR + offset, buf.len() as u32, buf.as_mut_ptr())
}

/// Write `data` at `offset` bytes into the product sector.
///
/// A request that would leave the sector is refused and writes nothing.
pub fn write(offset: u32, data: &[u8]) -> Result<(), ()> {
    if !within_sector(offset, data.len()) {
        return Err(());
    }
    if data.is_empty() {
        return Ok(());
    }
    flash_write_page(PRODUCT_SECTOR + offset, data.len() as u32, data.as_ptr())
}

/// Erase the product sector.
pub fn erase() -> Result<(), ()> {
    erase_sector(PRODUCT_SECTOR)
}

#[cfg(test)]
#[coverage(off)]
mod tests {
    use super::*;
    use crate::config::{RegionKind, FLASH_MAP, SECTOR_SIZE};
    use tlsr8266_hal::drivers::flash::fake_flash::FakeFlash;

    /// The store addresses the map's product sector, not a literal.
    #[test]
    fn the_store_targets_the_map_product_sector() {
        assert_eq!(PRODUCT_SECTOR, FLASH_MAP.region(RegionKind::Product).start);
        assert_eq!(PRODUCT_SECTOR_SIZE, SECTOR_SIZE);
    }

    /// A byte offset is relative to the sector base: offset 0 lands on the
    /// sector's first byte, and the neighbouring sector stays untouched.
    #[test]
    fn write_and_read_are_relative_to_the_product_sector() {
        FakeFlash::reset();

        write(0, &[0x11, 0x22, 0x33]).expect("the fake device accepts the write");
        let mut read_back = [0u8; 3];
        read(0, &mut read_back).expect("the fake device accepts the read");
        assert_eq!(read_back, [0x11, 0x22, 0x33]);

        let mut at_base = [0u8; 3];
        FakeFlash::read_slice(PRODUCT_SECTOR, &mut at_base);
        assert_eq!(at_base, [0x11, 0x22, 0x33], "offset 0 is the sector base");

        // The sector before the store and the sector after it are untouched.
        let mut before = [0xFFu8; 4];
        FakeFlash::read_slice(PRODUCT_SECTOR - 4, &mut before);
        assert_eq!(before, [0xFF; 4]);
        let mut after = [0xFFu8; 4];
        FakeFlash::read_slice(PRODUCT_SECTOR + SECTOR_SIZE, &mut after);
        assert_eq!(after, [0xFF; 4]);

        // A non-zero offset lands that many bytes into the sector.
        write(100, &[0xAB]).expect("the fake device accepts the write");
        let mut deep = [0u8; 1];
        FakeFlash::read_slice(PRODUCT_SECTOR + 100, &mut deep);
        assert_eq!(deep, [0xAB]);

        FakeFlash::reset();
    }

    /// Erasing clears the whole sector and touches no other one.
    #[test]
    fn erase_clears_only_the_product_sector() {
        FakeFlash::reset();
        let sector = [0x5Au8; SECTOR_SIZE as usize];
        FakeFlash::write_slice(PRODUCT_SECTOR, &sector);
        let neighbour = [0x5Au8; 8];
        FakeFlash::write_slice(PRODUCT_SECTOR - 8, &neighbour);

        erase().expect("the fake device accepts the erase");

        let mut cleared = [0u8; SECTOR_SIZE as usize];
        FakeFlash::read_slice(PRODUCT_SECTOR, &mut cleared);
        assert!(cleared.iter().all(|&byte| byte == 0xFF));
        assert_eq!(FakeFlash::erase_count(PRODUCT_SECTOR), 1);

        let mut untouched = [0u8; 8];
        FakeFlash::read_slice(PRODUCT_SECTOR - 8, &mut untouched);
        assert_eq!(untouched, [0x5A; 8]);

        FakeFlash::reset();
    }

    /// A write that straddles the sector's last byte is refused, so the
    /// neighbouring region's bytes stay untouched.
    #[test]
    fn write_past_sector_is_refused() {
        FakeFlash::reset();
        let mut before = [0xFFu8; 1];
        FakeFlash::read_slice(PRODUCT_SECTOR + SECTOR_SIZE, &mut before);
        assert_eq!(before, [0xFF], "the next sector starts erased");

        assert_eq!(write(SECTOR_SIZE - 1, &[1, 2]), Err(()));

        let mut tail = [0xFFu8; 1];
        FakeFlash::read_slice(PRODUCT_SECTOR + SECTOR_SIZE - 1, &mut tail);
        assert_eq!(tail, [0xFF], "the refused write must not land");
        let mut after = [0xFFu8; 2];
        FakeFlash::read_slice(PRODUCT_SECTOR + SECTOR_SIZE, &mut after);
        assert_eq!(after, [0xFF; 2], "the next sector must stay unchanged");

        FakeFlash::reset();
    }

    /// The exact end of the sector is inside the store: `offset + len == 4096`
    /// is accepted, while one more byte is refused.
    #[test]
    fn the_sector_end_is_in_bounds() {
        FakeFlash::reset();

        write(SECTOR_SIZE - 2, &[0xA5, 0x5A]).expect("the last two bytes are in bounds");
        let mut tail = [0u8; 2];
        FakeFlash::read_slice(PRODUCT_SECTOR + SECTOR_SIZE - 2, &mut tail);
        assert_eq!(tail, [0xA5, 0x5A]);

        let mut read_back = [0u8; 2];
        read(SECTOR_SIZE - 2, &mut read_back).expect("the last two bytes are readable");
        assert_eq!(read_back, [0xA5, 0x5A]);

        assert_eq!(read(SECTOR_SIZE - 1, &mut read_back), Err(()));
        assert_eq!(write(SECTOR_SIZE, &[0x01]), Err(()));

        FakeFlash::reset();
    }

    /// A read that starts at the sector end, or anywhere with a length that
    /// overflows, is refused rather than truncated.
    #[test]
    fn read_past_sector_or_overflowing_is_refused() {
        FakeFlash::reset();
        let mut byte = [0xFFu8; 1];

        assert_eq!(read(SECTOR_SIZE, &mut byte), Err(()));
        assert_eq!(read(u32::MAX, &mut byte), Err(()));
        assert_eq!(read(0, &mut [0u8; SECTOR_SIZE as usize + 1]), Err(()));

        // A zero-length access is always in bounds, even at the sector end, and
        // must not reach the flash driver.
        let mut empty: [u8; 0] = [];
        assert_eq!(read(SECTOR_SIZE, &mut empty), Ok(()));
        assert_eq!(write(SECTOR_SIZE, &[]), Ok(()));

        FakeFlash::reset();
    }
}
