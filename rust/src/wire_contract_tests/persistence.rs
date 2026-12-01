//! SPI-level contract tests for the pairing-record writers.
//!
//! These drive the real flash driver through the PAC register fake, so they live
//! in the firmware crate (the platform may not name the PAC). They pin the
//! all-or-nothing commit of the pairing record: a payload block that fails to
//! program must withhold the header / flag block.

use core::cmp::min;
use core::sync::atomic::{AtomicU32, Ordering};
use tlsr8266_hal::drivers::flash::fake_flash::{FakeFlash, FakeFlashMode};
use tlsr8266_hal::mcu::crypto::{encode_password, fake_crypto};
use tlsr8266_pac::fake_mmio::FakeMmio;
use tlsr8266_platform::config::{RegionKind, FLASH_MAP};
use tlsr8266_platform::mesh::addressing::set_validation_pending;
use tlsr8266_platform::mesh::persistence::{pair_save_key, write_out_of_mesh_credentials};
use tlsr8266_platform::mesh::security::{pair_config_defaults, pair_config_encode_key};
use tlsr8266_platform::{
    reset_radio_state_for_test, set_mesh_pair_enabled, set_pair_credentials, PairStateData,
};
use tlsr8266_radio::{flash_config_index, radio_config, set_flash_config_index, RadioConfig};

/// Datasheet offsets of the two SPI registers the flash driver drives.
const REG_MASTER_SPI_DATA: u32 = 0x0c;
const REG_MASTER_SPI_CTRL: u32 = 0x0d;
/// Command bytes at the head of every page program: enable, then write.
const WRITE_ENABLE: u8 = 0x06;
const WRITE: u8 = 0x02;
/// Status-register read and the dummy byte that clocks it in.
const READ_STATUS: u8 = 0x05;

/// Address whose page program `fail_one_page_program` must fail. A `fn` hook
/// cannot capture state, so the address is published here.
static FAILED_WRITE_ADDR: AtomicU32 = AtomicU32::new(0);

/// Holds the SPI BUSY flag set once the write command and its 24-bit address
/// for [`FAILED_WRITE_ADDR`] are on the wire, so exactly one page program
/// fails and every other transaction completes.
fn fail_one_page_program(_poll: usize) -> u8 {
    let target = FAILED_WRITE_ADDR.load(Ordering::Relaxed);
    let bytes = data_register_writes();
    let fails = bytes
        .len()
        .checked_sub(5)
        .map(|start| &bytes[start..])
        .is_some_and(|tail| {
            tail[0] == WRITE_ENABLE
                && tail[1] == WRITE
                && u32::from_be_bytes([0, tail[2], tail[3], tail[4]]) == target
        });
    if fails {
        tlsr8266_pac::FLD_MASTER_SPI::BUSY.bits()
    } else {
        0
    }
}

/// Every byte clocked onto the SPI data register, oldest first.
fn data_register_writes() -> Vec<u8> {
    FakeMmio::writes()
        .into_iter()
        .filter(|write| write.addr == REG_MASTER_SPI_DATA | tlsr8266_pac::REG_BASE_ADDR)
        .map(|write| write.value as u8)
        .collect()
}

/// The five-byte head of a page program: write-enable, write, 24-bit address.
fn write_frame(addr: u32) -> [u8; 5] {
    [
        WRITE_ENABLE,
        WRITE,
        (addr >> 16) as u8,
        (addr >> 8) as u8,
        addr as u8,
    ]
}

/// Restore the default in-memory NOR device even when a test panics: the
/// mode is process-wide and the suite runs single-threaded.
struct RestoreInMemoryFlash;

impl Drop for RestoreInMemoryFlash {
    fn drop(&mut self) {
        FakeFlash::set_mode(FakeFlashMode::InMemory);
    }
}

/// The radio statics and the PAC/HAL host seams are process-wide, so every
/// test here starts from the factory configuration, a blank NOR device, an
/// idle register bank and the software AES path.
fn reset_host_fakes() {
    reset_radio_state_for_test();
    FakeMmio::reset();
    fake_crypto::reset();
    tlsr8266_hal::mcu::clock::fake_clock::reset();
    FakeFlash::reset();
}

/// The encoded password `write_out_of_mesh_credentials` derives from the
/// active configuration, computed with the same real AES path.
fn expected_encoded_password(cfg: &RadioConfig) -> [u8; 16] {
    let key = pair_config_encode_key();
    let mut password = [0u8; 16];
    let len = min(cfg.default_mesh_pwd.len(), password.len());
    password[..len].copy_from_slice(&cfg.default_mesh_pwd.as_bytes()[..len]);
    encode_password(&key, &password)
}

/// The map's pairing sector, the base of the wear-levelling slots.
fn pairing_sector() -> u32 {
    FLASH_MAP.region(RegionKind::Pairing).start
}

/// All four blocks land in the documented layout once every program
/// succeeds — the control for the fail-closed test below.
#[test]
fn write_out_of_mesh_credentials_writes_all_four_blocks() {
    reset_host_fakes();
    let cfg = radio_config();
    let slot = pairing_sector();

    let mut expected_name = [0u8; 16];
    let len = min(cfg.out_of_mesh_name.len(), expected_name.len());
    expected_name[..len].copy_from_slice(&cfg.out_of_mesh_name.as_bytes()[..len]);
    let mut expected_flags = [0u8; 16];
    expected_flags[0] = cfg.pair_valid_flag;
    expected_flags[15] = cfg.pair_valid_flag;

    assert!(
        write_out_of_mesh_credentials(),
        "a fully programmed record reports success"
    );

    let mut block = [0u8; 16];
    FakeFlash::read_slice(slot, &mut block);
    assert_eq!(block, expected_flags, "the flag block commits the record");
    FakeFlash::read_slice(slot + 16, &mut block);
    assert_eq!(block, expected_name, "network name block");
    FakeFlash::read_slice(slot + 32, &mut block);
    assert_eq!(
        block,
        expected_encoded_password(&cfg),
        "encoded password block"
    );
    FakeFlash::read_slice(slot + 48, &mut block);
    assert_eq!(block, pair_config_defaults().2, "mesh LTK block");
}

/// F10: a payload block that fails to program must withhold the flag block.
/// Discovery validates only that byte, so committing it over stale content
/// would publish a valid-looking record with the wrong credentials.
#[test]
fn write_out_of_mesh_credentials_withholds_the_flag_when_a_payload_write_fails() {
    reset_host_fakes();
    FakeFlash::set_mode(FakeFlashMode::SpiRegisters);
    let _restore = RestoreInMemoryFlash;

    let cfg = radio_config();
    let slot = pairing_sector();

    // The name block (+16) is the last payload block: let the LTK and the
    // password programs complete, then stall the bus on the name program.
    FAILED_WRITE_ADDR.store(slot + 16, Ordering::Relaxed);
    FakeMmio::on_read8(REG_MASTER_SPI_CTRL, fail_one_page_program);

    // Expected wire image: two complete page programs, then the third one
    // aborted at its address phase, and nothing after it. A fourth frame
    // for the flag block at `slot` would mean the record was committed.
    let mut expected = Vec::new();
    expected.extend(write_frame(slot + 48));
    expected.extend(pair_config_defaults().2);
    expected.extend([READ_STATUS, 0x00]);
    expected.extend(write_frame(slot + 32));
    expected.extend(expected_encoded_password(&cfg));
    expected.extend([READ_STATUS, 0x00]);
    expected.extend(write_frame(slot + 16));

    assert!(
        !write_out_of_mesh_credentials(),
        "a withheld flag block reports failure"
    );

    assert_eq!(
        data_register_writes(),
        expected,
        "a failed payload program must leave the flag block unwritten"
    );
}

/// Tech-debt #63: a payload block that fails to program must withhold the
/// header. Discovery validates only the flag byte, so committing it over
/// stale content would publish a valid-looking record with the wrong keys.
#[test]
fn test_pair_save_key_withholds_the_header_when_a_payload_write_fails() {
    // Arrange
    let test_nn = [0x11; 16];
    let test_pass = [0x22; 16];
    let test_ltk = [0x33; 16];

    reset_host_fakes();
    FakeFlash::set_mode(FakeFlashMode::SpiRegisters);
    let _restore = RestoreInMemoryFlash;
    set_flash_config_index(-1); // No configuration stored yet
    set_mesh_pair_enabled(true);
    set_validation_pending(true);
    set_pair_credentials(PairStateData {
        pair_nn: test_nn,
        pair_pass: test_pass,
        pair_ltk: test_ltk,
        ..blank_credentials()
    });

    // The password is stored encoded; computed before the SPI hook is armed.
    let encoded_pass = encode_password(&pair_config_encode_key(), &test_pass);

    // Slot 0 is the fresh record. The LTK is the last payload block: let the
    // name and the password programs complete, then stall the bus on the LTK.
    let slot = pairing_sector();
    FAILED_WRITE_ADDR.store(slot + 0x30, Ordering::Relaxed);
    FakeMmio::on_read8(REG_MASTER_SPI_CTRL, fail_one_page_program);

    // Expected wire image: two complete page programs, then the third one
    // aborted at its address phase, and nothing after it. A fourth frame for
    // the header at `slot` would mean the record was committed.
    let mut expected = Vec::new();
    expected.extend(write_frame(slot + 0x10));
    expected.extend(test_nn);
    expected.extend([READ_STATUS, 0x00]);
    expected.extend(write_frame(slot + 0x20));
    expected.extend(encoded_pass);
    expected.extend([READ_STATUS, 0x00]);
    expected.extend(write_frame(slot + 0x30));

    // Act
    pair_save_key();

    // Assert
    assert_eq!(
        data_register_writes(),
        expected,
        "a failed payload program must leave the header unprogrammed"
    );
    assert_eq!(flash_config_index(), Some(0), "record stays in slot 0");
}

/// An all-zero credential set, the base for the struct-update above.
fn blank_credentials() -> PairStateData {
    PairStateData {
        pair_ltk: [0; 16],
        pair_sk: [0; 16],
        pair_work: [0; 16],
        pair_nn: [0; 16],
        pair_pass: [0; 16],
        pair_ltk_mesh: [0; 16],
        pair_sk_copy: [0; 16],
        pair_rands: [0; 8],
        pair_randm: [0; 8],
    }
}
