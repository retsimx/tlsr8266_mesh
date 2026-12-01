//! Retained device identification record.
//!
//! After the MAC is known the firmware publishes an 8-byte record in SRAM that
//! the host tooling reads back over SWire: the first four MAC bytes, the
//! little-endian build version, and a CRC-16 over those eight bytes. The three
//! words sit at fixed offsets from `__RAM_START_ADDR` (`0x808000`), in scratch
//! the linker script reserves and nothing else writes.
//!
//! The offsets and the CRC are a host-tool contract:
//! `tests/fixtures/ota_flash_adv_compat.txt` pins all three addresses and the
//! golden CRC (`0x7819`) for the canonical record, and the probe reads the same
//! words. They may not move.
//!
//! Writes go through the PAC accessors, which already carry the volatile
//! pointer write and its `SAFETY` rationale: on the host build the same call
//! lands in the fake MMIO bank, so unit tests observe the writes instead of
//! touching a raw address in the test process.

use mesh_protocol::crc::crc16;
use tlsr8266_pac::{write_reg16, write_reg32};

/// MAC word: the first four MAC bytes, little-endian.
pub const DEVICE_IDENT_MAC: u32 = 0x808004;
/// Build-version word, little-endian.
pub const DEVICE_IDENT_VERSION: u32 = 0x808008;
/// CRC-16 (MODBUS) over the eight identity bytes, little-endian.
pub const DEVICE_IDENT_CRC: u32 = 0x80800c;

/// Publish `identity` as the retained MAC/version/CRC record.
///
/// `identity` is the record as the host tools read it: bytes `0..4` are the MAC
/// word and bytes `4..8` the version word, both little-endian, and the CRC is
/// computed over exactly those eight bytes.
pub fn write_device_ident(identity: &[u8; 8]) {
    let mac = u32::from_le_bytes([identity[0], identity[1], identity[2], identity[3]]);
    let version = u32::from_le_bytes([identity[4], identity[5], identity[6], identity[7]]);

    write_reg32(DEVICE_IDENT_MAC, mac);
    write_reg32(DEVICE_IDENT_VERSION, version);
    write_reg16(DEVICE_IDENT_CRC, crc16(identity));
}

#[cfg(test)]
mod tests {
    use super::*;
    use tlsr8266_pac::fake_mmio::FakeMmio;

    /// The pinned fixture record: `sram.ident.golden_crc_input`, MAC
    /// `11 22 33 44` and version `78 56 34 12` (`sram.ident.mac_u32 = 44332211`,
    /// `sram.ident.version_u32 = 12345678`).
    const FIXTURE_IDENT: [u8; 8] = [0x11, 0x22, 0x33, 0x44, 0x78, 0x56, 0x34, 0x12];

    /// The fixture's golden CRC, recomputed from its MAC and version bytes.
    #[test]
    fn golden_fixture_crc_is_unchanged() {
        assert_eq!(crc16(&FIXTURE_IDENT), 0x7819);
    }

    /// All three words land at the pinned addresses with the pinned values.
    #[test]
    fn write_device_ident_writes_the_three_pinned_words() {
        FakeMmio::reset();

        write_device_ident(&FIXTURE_IDENT);

        assert_eq!(FakeMmio::reg32(DEVICE_IDENT_MAC), 0x4433_2211);
        assert_eq!(FakeMmio::reg32(DEVICE_IDENT_VERSION), 0x1234_5678);
        assert_eq!(FakeMmio::reg16(DEVICE_IDENT_CRC), 0x7819);
    }
}
