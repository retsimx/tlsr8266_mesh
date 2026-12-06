//! The OTA subsystem: every piece of OTA state, policy and logic in the
//! platform.
//!
//! # Layout
//!
//! * `fsm` — pure chunk decision table (`u16` wrap and saturating size bound);
//! * `storage` — staging-area flash reads/writes, verification, the
//!   blank-scan that finds dirty staging sectors, and ready-flag arming;
//! * `engine` — the sole owner of runtime state, timeouts, the completion
//!   funnel and the connection-slot servicing;
//! * `gatt` and `mesh` — transport adapters that decode their own framing
//!   into an `OtaChunk` and call the engine;
//! * `boot` — the RAM-resident boot-time image copier.
//!
//! # Public surface
//!
//! Products name nothing here. The OTA boot configuration is not a product
//! input: [`crate::runtime::boot`] hands [`BOOT_CONFIG`] to the boot copier
//! itself. [`BOOT_CONFIG`] and its type [`OtaBootConfig`] are public items, but
//! nothing outside the platform names them; [`flash_layout`] stays public so the
//! host wire-contract tests can pin the ready-flag address and value against
//! the Python tools. Every other item here is crate-internal: the platform
//! drives the transports, the engine and the completion funnel itself, and
//! nothing lets a product start, finish or reboot an OTA transfer.
//!
//! # Transport neutrality
//!
//! Raw `mesh_protocol::packet_types::Packet` never crosses this module boundary:
//! the GATT adapter stages a typed `window::StagedOtaSlot` into the shared
//! packet window, and every transport hands the engine an owned-data-free
//! `OtaChunk`.
//!
//! # Legacy behaviour
//!
//! This is a port of the deployed firmware OTA implementation, and every
//! documented asymmetry is preserved deliberately: the cursor resets on a gap,
//! on index 0 over a non-empty cursor, on a bad final header, on a malformed
//! frame and on a bad CRC, but **not** on the size-bound overrun. A failed
//! flash verification also leaves the cursor alone, but it no longer ends the
//! session at once: the device retries the write against the same address, up
//! to three attempts in total, and only exhausting them finishes `Error`. See
//! `engine::process_chunk`.
//!
//! # Boot rule
//!
//! `check_ota_area_startup` consults the ready flag first. An armed flag, or
//! one that cannot be read, means a staged image may be waiting for the boot
//! copier, so nothing is erased. Only an unarmed flag runs the full blank-scan
//! of the staging area and erases the dirty sectors.

pub(crate) mod boot;
pub(crate) mod engine;
pub(crate) mod fsm;
pub(crate) mod gatt;
pub(crate) mod mesh;
pub(crate) mod storage;

pub use boot::{OtaBootConfig, BOOT_CONFIG};
pub use storage::flash_layout;

pub(crate) use boot::handle_ota_update;
pub(crate) use engine::{
    finish_and_reboot, is_gatt_ota_in_progress, on_1s_tick, on_link_disconnected,
};

use tlsr8266_radio::ConnectionPlan;

use crate::api::Product;

/// Boot-time recovery: erase staging sectors left dirty, unless an image is
/// pending copy-out.
///
/// The ready flag decides first. Armed means a complete staged image is waiting
/// for the boot copier, so nothing is scanned or erased; a flag that cannot be
/// read is treated the same, because erasing could destroy that image. Only an
/// unarmed flag runs the full blank-scan, which erases each sector that is not
/// entirely `0xFF` (and each one that cannot be read), one sector at a time.
///
/// Why unarmed boots scan: the boot copier disarms the sentinel with `0x00` and
/// reboots, so the next boot erases the copied image once; a reset mid-transfer
/// also leaves the flag unarmed with a half-written image behind.
pub(crate) fn check_ota_area_startup() {
    recover_staging(
        storage::is_ready_flag_armed(),
        storage::erase_dirty_staging_sectors,
    );
}

/// Decide whether the staging area may be cleaned and, if so, clean it.
///
/// Split from [`check_ota_area_startup`] so the flag-read-failure rule is
/// testable without a failing bus. Returns how many sectors `clean` erased.
fn recover_staging(armed: Result<bool, ()>, clean: impl FnOnce() -> u32) -> u32 {
    match armed {
        Ok(false) => clean(),
        Ok(true) | Err(()) => 0,
    }
}

/// Service one BLE connection slot for a GATT OTA transfer.
///
/// Returns `Continue` when no transfer is running, `SkipToNextEvent` while one
/// is (the radio must not run bridge/mesh work for this slot) and `Disconnect`
/// once the reboot was latched.
pub(crate) fn poll_connection_slot<P: Product>(current_tick: u32) -> ConnectionPlan {
    engine::poll_connection_slot::<P>(current_tick)
}

#[cfg(test)]
mod tests {
    use mesh_protocol::mesh_types::OtaState;
    use tlsr8266_hal::drivers::flash::fake_flash::FakeFlash;
    use tlsr8266_hal::mcu::clock::fake_clock;

    use super::{check_ota_area_startup, engine, gatt, mesh};
    use crate::config::FirmwareIdentity;
    use crate::test_product::TestProduct;

    include!(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../../tests/fixtures/rust_parser.rs"
    ));

    /// Staging base of the deployed layout.
    const STAGING: u32 = 0x40000;
    /// The golden 64-byte image both transports must reproduce.
    const IMAGE_BYTES: usize = 64;

    fn reset() {
        FakeFlash::reset();
        fake_clock::reset();
        engine::reset_for_test();
    }

    fn vectors() -> Parser {
        Parser::parse(include_str!(concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/../../../tests/wire_vectors.txt"
        )))
        .expect("wire vectors parse")
    }

    fn staged_image() -> [u8; IMAGE_BYTES] {
        let mut image = [0u8; IMAGE_BYTES];
        FakeFlash::read_slice(STAGING, &mut image);
        image
    }

    /// Staging sector size of the deployed layout.
    const SECTOR: u32 = 0x1000;
    /// Address of the ready-flag sentinel byte.
    const READY_FLAG: u32 = 0x3f000;

    fn arm_ready_flag_byte() {
        FakeFlash::write_slice(READY_FLAG, &[0xa5]);
    }

    /// A clean unarmed boot performs no erase at all.
    #[test]
    fn startup_on_a_clean_unarmed_area_erases_nothing() {
        FakeFlash::reset();

        check_ota_area_startup();

        assert!(FakeFlash::erase_history().is_empty());
    }

    /// A program beyond the first word is found and only its sector is erased.
    #[test]
    fn startup_erases_only_the_dirty_sector_when_unarmed() {
        FakeFlash::reset();
        FakeFlash::write_slice(STAGING + 5 * SECTOR + 4, &[0x00]);

        check_ota_area_startup();

        assert_eq!(FakeFlash::erase_history(), [STAGING + 5 * SECTOR]);
        let mut byte = [0u8; 1];
        FakeFlash::read_slice(STAGING + 5 * SECTOR + 4, &mut byte);
        assert_eq!(byte[0], 0xff);
    }

    /// An armed flag means an image is pending copy-out: nothing is touched.
    #[test]
    fn startup_with_the_ready_flag_armed_erases_nothing() {
        FakeFlash::reset();
        FakeFlash::write_slice(STAGING, &[0x00]);
        FakeFlash::write_slice(STAGING + 4, &[0x12]);
        arm_ready_flag_byte();

        check_ota_area_startup();

        assert!(FakeFlash::erase_history().is_empty());
        let mut byte = [0u8; 1];
        FakeFlash::read_slice(STAGING, &mut byte);
        assert_eq!(byte[0], 0x00, "the pending image must survive the boot");
    }

    /// A flag that cannot be read must not lead to an erase; an unarmed flag
    /// does; an armed one does not.
    #[test]
    fn recovery_decision_follows_the_flag_read() {
        assert_eq!(
            super::recover_staging(Err(()), || panic!("must not clean")),
            0
        );
        assert_eq!(
            super::recover_staging(Ok(true), || panic!("must not clean")),
            0
        );
        assert_eq!(super::recover_staging(Ok(false), || 7), 7);
    }

    /// After a completed boot copy the sentinel reads `0x00` and the old image
    /// is still in staging: the next boot erases exactly the sectors holding it.
    #[test]
    fn startup_after_a_boot_copy_erases_only_sectors_that_hold_data() {
        FakeFlash::reset();
        // A 6 KiB image spans staging sectors 0 and 1.
        FakeFlash::write_slice(STAGING, &[0x4b; 0x1800]);
        FakeFlash::write_slice(READY_FLAG, &[0x00]);

        check_ota_area_startup();

        assert_eq!(FakeFlash::erase_history(), [STAGING, STAGING + SECTOR]);
        assert_eq!(FakeFlash::erase_count(STAGING + 2 * SECTOR), 0);

        FakeFlash::reset();
        check_ota_area_startup();
        assert!(
            FakeFlash::erase_history().is_empty(),
            "the boot after the erase finds a clean area"
        );
    }

    /// The same golden image, staged through two transports with different
    /// chunk widths, must finish `Ok` with byte-identical flash contents.
    #[test]
    fn gatt_and_mesh_stage_the_same_golden_image() {
        let mut fixture = vectors();
        let expected = fixture.bytes("ota.blob").expect("golden blob");
        assert_eq!(expected.len(), IMAGE_BYTES);

        // GATT: four 16-byte chunks plus a final header at index 4.
        reset();
        crate::mesh::security::set_paired_login(true);
        for index in 0..4u16 {
            let frame = fixture
                .bytes(&format!("ota.ble.packet.{index}"))
                .expect("golden BLE packet");
            assert_eq!(frame.len(), 20);
            gatt::on_write::<TestProduct>(23, &frame);
        }
        let mut gatt_header = [0u8; 4];
        gatt_header[0..2].copy_from_slice(&4u16.to_le_bytes());
        let crc = mesh_protocol::crc::crc16(&gatt_header[0..2]).to_le_bytes();
        gatt_header[2..4].copy_from_slice(&crc);
        gatt::on_write::<TestProduct>(7, &gatt_header);
        gatt::drain_staged_slots::<TestProduct>();

        assert_eq!(engine::finish_status(), OtaState::Ok);
        let gatt_image = staged_image();
        crate::mesh::security::set_paired_login(false);

        // Mesh: the same blob as eight 8-byte chunks plus a header at index 8.
        reset();
        let identity = FirmwareIdentity::new(0x1234, 0x0001, 0x1122_3344);
        assert!(mesh::start_ota::<TestProduct>(identity, || true).1);
        for index in 0..8u16 {
            let block = fixture
                .bytes(&format!("ota.uart.packet.{index}"))
                .expect("golden mesh block");
            assert_eq!(block.len(), 10);
            assert_eq!(mesh::ota_data::<TestProduct>(&block, false), index);
        }
        let mut mesh_header = [0u8; 10];
        mesh_header[0..2].copy_from_slice(&8u16.to_le_bytes());
        assert_eq!(mesh::ota_data::<TestProduct>(&mesh_header, true), 8);

        assert_eq!(engine::finish_status(), OtaState::Ok);
        let mesh_image = staged_image();

        assert_eq!(gatt_image[..], expected[..]);
        assert_eq!(
            mesh_image, gatt_image,
            "both transports must stage byte-identical images"
        );
    }
}
