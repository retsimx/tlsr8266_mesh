//! Pairing-credential flash records.
//!
//! Credentials live in a dedicated 4 KB flash sector split into 64-byte slots:
//!
//! ```text
//! Offset  Size  Content
//! ------  ----  -------
//! 0x00    1     Valid flag (PAIR_CONFIG_VALID_FLAG)
//! 0x01    1     Address-validation-pending flag (mesh pairing only)
//! 0x0F    1     Encoded-password flag (PAIR_CONFIG_VALID_FLAG = encoded)
//! 0x10    16    Mesh network name
//! 0x20    16    Mesh network password (encoded)
//! 0x30    16    Long-term key (LTK)
//! ```
//!
//! Writes walk the slots sequentially for wear levelling and wrap back to slot 0
//! after a sector erase; see [`pair_flash_clean`] and [`pair_flash_config_init`].
//! The layout is a wire contract with devices already in the field, so it is
//! byte- and offset-identical to what the radio used to write.
//!
//! Locks are only ever held to copy a value in or out: flash I/O and AES
//! (`encode_password`, `decode_password`, the access-code derivation) always run
//! with no lock held.

use core::cmp::min;

use tlsr8266_hal::drivers::flash::{flash_read_page, flash_write_page};

use crate::flash::erase_sector;
use tlsr8266_hal::mcu::crypto::{decode_password, encode_password};
use tlsr8266_radio::{
    access_code, flash_config_index, publish_advertised_identity, set_flash_config_index,
    MAX_MESH_NAME_LEN,
};

use crate::advertising;
use crate::config::{RegionKind, FLASH_MAP};

use super::addressing::{set_validation_pending, validation_pending};
use super::pairing::{
    is_mesh_pair_enabled, pair_name_and_password, pair_record_credentials, store_loaded_credentials,
};
use super::security::{
    mesh_defaults, pair_config_defaults, pair_config_encode_key, set_current_access_code,
};

/// Flag byte that marks a record (and its encoded password) as valid.
pub const PAIR_CONFIG_VALID_FLAG: u8 = 0xFA;

/// Size of one wear-levelling slot.
const SLOT_SIZE: i32 = 0x40;
/// Last slot before the 4 KB sector end; the index wraps once it passes this.
const WRAP_THRESHOLD: i32 = 0xfc0;

const OFFSET_HEADER: u32 = 0x00;
const OFFSET_VALIDATION: u32 = 0x01;
const OFFSET_ENCODED_FLAG: u32 = 0x0F;
const OFFSET_NAME: u32 = 0x10;
const OFFSET_PASSWORD: u32 = 0x20;
const OFFSET_LTK: u32 = 0x30;

/// The map's pairing sector, the base of the wear-levelling slots.
fn pairing_sector() -> u32 {
    FLASH_MAP.region(RegionKind::Pairing).start
}

/// The wear-levelling index, with the radio's `-1` "no record" sentinel.
fn slot_index() -> i32 {
    flash_config_index().map_or(-1, |index| index as i32)
}

/// Write one block of the current pairing record.
///
/// Final address = the pairing sector base + slot index + `adr`.
///
/// Returns `Err(())` when the SPI bus stalled, so the caller can withhold the
/// header. No read-back verification exists: a lost program leaves the block
/// erased (0xFF) until the next save rewrites the whole record.
fn save_pair_info(adr: u32, data: &[u8]) -> Result<(), ()> {
    flash_write_page(
        (pairing_sector() as i32 + slot_index() + adr as i32) as u32,
        data.len() as u32,
        data.as_ptr(),
    )
}

/// Wrap the record slot back to the start of the sector once it passes the last
/// slot, carrying the live record across the erase.
fn pair_flash_clean() {
    const CONFIG_SIZE: usize = 64;
    let flash_adr_pairing = pairing_sector();

    // Wrap only when the index went past the last slot (index > 0xFC0).
    if slot_index() > WRAP_THRESHOLD {
        let mut config_backup = [0u8; CONFIG_SIZE];
        // The live record is in the previous slot: the index was just advanced
        // past it.
        let src_addr = (flash_adr_pairing as i32 + slot_index() - SLOT_SIZE) as u32;

        // A failed read must not be written back over the live slot, so the wrap
        // is skipped this time and retried on the next save.
        if flash_read_page(src_addr, CONFIG_SIZE as u32, config_backup.as_mut_ptr()).is_err() {
            return;
        }

        // Erase the sector and re-write the saved record at offset 0. A skipped
        // write after a landed erase leaves the sector blank, so discovery finds
        // no record and the device has to be re-paired.
        let _ = erase_sector(flash_adr_pairing);
        let _ = flash_write_page(
            flash_adr_pairing,
            CONFIG_SIZE as u32,
            config_backup.as_ptr(),
        );
        set_flash_config_index(0);
    }
}

/// Find the most recent valid slot and remember it as the record index.
///
/// Sets the index to the last valid slot offset, or `-1` when no record exists
/// (first boot, factory reset, or an unreadable first slot). May erase the
/// sector when the index is already past the wrap point.
#[inline(never)]
fn pair_flash_config_init() {
    let flash_adr_pairing = pairing_sector();
    let mut first_buffer = [0u8; 0x40];
    // An unreadable first slot is treated as "no configuration" (the same state
    // as first boot) rather than as a partial record.
    if flash_read_page(flash_adr_pairing, 0x40, first_buffer.as_mut_ptr()).is_err() {
        set_flash_config_index(-1);
        return;
    }

    if first_buffer[0] != PAIR_CONFIG_VALID_FLAG {
        // No configuration has ever been written
        set_flash_config_index(-1);
        return;
    }

    // Linear scan: the last record is the slot before the first one whose flag
    // byte is not valid.
    let mut last_valid_index = 0i32;
    let mut buffer = [0u8; 0x40];

    for offset in (0x40..=0xfc0).step_by(0x40) {
        // A dead bus ends the scan at the last slot that read cleanly.
        if flash_read_page(flash_adr_pairing + offset as u32, 0x40, buffer.as_mut_ptr()).is_err() {
            break;
        }

        if buffer[0] != PAIR_CONFIG_VALID_FLAG {
            break;
        }

        last_valid_index = offset;
    }

    set_flash_config_index(last_valid_index);
    pair_flash_clean(); // Check for sector wraparound condition
}

/// Start a new pairing record in the next wear-levelling slot.
///
/// Advances the index to a fresh 64-byte slot and lets [`pair_flash_clean`]
/// erase the sector when the index wraps. This is split from the block write so
/// programming the header can never rotate the slot as a side effect: a caller
/// starts a record explicitly, then writes blocks.
fn pair_flash_start_config() {
    // `-1` (no record yet) starts at slot 0, otherwise the next slot.
    let current_index = slot_index();
    if current_index < 0 {
        set_flash_config_index(0);
    } else {
        set_flash_config_index(current_index + SLOT_SIZE);
    }

    // `pair_flash_clean` may reset the index to 0 if this wrapped the sector.
    pair_flash_clean();
}

/// Write one block of the current pairing record. See [`save_pair_info`].
fn pair_flash_save_config(addr: u32, data: &[u8]) -> Result<(), ()> {
    save_pair_info(addr, data)
}

/// Save the current credentials (name, encoded password, LTK and the
/// validation flag) to a fresh flash slot, then republish the identity.
pub fn pair_save_key() {
    // Header: validation flags that mark the record as valid.
    let mut header = [0u8; 16];
    header[0] = PAIR_CONFIG_VALID_FLAG;
    header[15] = PAIR_CONFIG_VALID_FLAG;

    // The address-validation flag is stored only when mesh pairing is enabled.
    if is_mesh_pair_enabled() {
        header[1] = u8::from(validation_pending());
    }

    // Copy the credentials out: no lock may be held across the flash writes or
    // the password encoding below.
    let (name, password, ltk) = pair_record_credentials();

    // Start a new record before writing any block: the block writer does not
    // rotate the wear-levelling index.
    pair_flash_start_config();

    // The password is stored encoded.
    let pass = encode_password(&pair_config_encode_key(), &password);

    // Commit the three payload blocks first and the header last, and only when
    // all three payloads were programmed: discovery validates nothing but the
    // flag byte (`pair_flash_config_init`), so a withheld header leaves this
    // slot erased — the record is reported absent instead of valid-but-stale.
    let name_written = pair_flash_save_config(OFFSET_NAME, &name).is_ok();
    let pass_written = pair_flash_save_config(OFFSET_PASSWORD, &pass).is_ok();
    let ltk_written = pair_flash_save_config(OFFSET_LTK, &ltk).is_ok();
    if name_written && pass_written && ltk_written {
        let _ = pair_flash_save_config(OFFSET_HEADER, &header);
    }

    // Update the runtime access code and advertisement from the saved data.
    pair_update_key();
}

/// Re-write the out-of-mesh pairing credentials after a kick-out erased the
/// configuration sectors.
///
/// Four 16-byte blocks, in the slot layout above: flags at `+0`, network name at
/// `+16`, encoded password at `+32`, LTK at `+48`.
///
/// The commit is all-or-nothing: the flags block is programmed last and only
/// when all three payload blocks landed, so a partial write is never a record
/// that discovery accepts. The callers erase the pairing sector first, which is
/// what leaves a withheld flag readable as "no record".
///
/// Returns `true` when the record was committed, `false` when a payload write
/// failed and the flag block was withheld.
pub fn write_out_of_mesh_credentials() -> bool {
    let mesh = mesh_defaults();
    let mut flags: [u8; 16] = [0; 16];
    let mut name: [u8; 16] = [0; 16];
    let mut password: [u8; 16] = [0; 16];

    flags[0] = mesh.pair_valid_flag;
    flags[15] = mesh.pair_valid_flag;
    let len = min(mesh.out_of_mesh_name.len(), name.len());
    name[0..len].copy_from_slice(&mesh.out_of_mesh_name.as_bytes()[0..len]);
    let len = min(mesh.pwd.len(), password.len());
    password[0..len].copy_from_slice(&mesh.pwd.as_bytes()[0..len]);

    // Encode the password before storing it, with no lock held (AES masks
    // interrupts).
    let encoded_password = encode_password(&pair_config_encode_key(), &password);

    // Only write the rejoin flag when mesh pairing is enabled.
    if is_mesh_pair_enabled() {
        set_validation_pending(true);
        flags[1] = 1;
    }

    let (_, _, mut ltk) = pair_config_defaults();
    // Commit the three payload blocks first and the flag block last, and only
    // when all three payloads were programmed.
    let ltk_written = flash_write_page(pairing_sector() + 48, 16, ltk.as_mut_ptr()).is_ok();
    let pwd_written =
        flash_write_page(pairing_sector() + 32, 16, encoded_password.as_ptr()).is_ok();
    let name_written = flash_write_page(pairing_sector() + 16, 16, name.as_ptr()).is_ok();
    if ltk_written && pwd_written && name_written {
        let _ = flash_write_page(pairing_sector(), 16, flags.as_ptr());
        return true;
    }
    false
}

/// Record that the device address was validated: program the loaded record's
/// validation byte (byte 1 of its header) to zero.
///
/// Nothing is written when no configuration record is loaded: the storage
/// layer reports "no config" as `None`. The address validation is reported to
/// the peer over BLE, not by a return value; a failed byte program is retried
/// by the next validation cycle.
pub fn mark_device_address_validated() {
    if let Some(index) = flash_config_index() {
        let mut data: [u8; 1] = [0];
        let _ = flash_write_page(
            (pairing_sector() as i32 + index as i32 + 1) as u32,
            1,
            data.as_mut_ptr(),
        );
    }
}

/// Derive the access code from the current credentials and publish it, together
/// with the mesh name and manufacturer data, in the advertisement.
///
/// The access code is derived first because it decides the radio-level packet
/// filter; the name stops at the first NUL (or the full buffer) and is clamped to
/// `MAX_MESH_NAME_LEN`. The manufacturer bytes are the platform-built primary
/// payload, so they carry the installed identity and the loaded MAC.
pub fn pair_update_key() {
    // A copy: the AES behind `access_code` must not run with a lock held. Only
    // the name and password are copied, because this runs on the IRQ stack.
    let (name, password) = pair_name_and_password();

    set_current_access_code(access_code(&name, &password));

    let name_len = name
        .iter()
        .position(|&byte| byte == 0)
        .unwrap_or(name.len())
        .min(MAX_MESH_NAME_LEN);

    let (private, _scan) = advertising::payloads();
    publish_advertised_identity(&name[..name_len], &advertising::private_bytes(&private));
}

/// Read the active record into `name`, `pass` and `ltk`.
///
/// Stops at the first failed read and reports it; whatever was read before that
/// stays in the buffers, so a failure leaves a zeroed-plus-partial state rather
/// than credentials half-read from a dead bus mixed with stale ones.
#[inline(never)]
fn read_record(
    pairing_addr: u32,
    name: &mut [u8; 16],
    pass: &mut [u8; 16],
    ltk: &mut [u8; 16],
) -> Result<(), ()> {
    // Name: offset 0x10, MAX_MESH_NAME_LEN bytes (null-terminated or full).
    flash_read_page(
        pairing_addr + OFFSET_NAME,
        MAX_MESH_NAME_LEN as u32,
        name.as_mut_ptr(),
    )?;

    // Password: offset 0x20, may be encoded (flag at 0x0F).
    flash_read_page(pairing_addr + OFFSET_PASSWORD, 0x10, pass.as_mut_ptr())?;

    // Address-validation flag (offset 0x01), only when mesh pairing is enabled:
    // non-zero means the address is still pending validation.
    if is_mesh_pair_enabled() {
        let mut validation_flag = [0u8; 1];
        flash_read_page(
            pairing_addr + OFFSET_VALIDATION,
            1,
            validation_flag.as_mut_ptr(),
        )?;
        set_validation_pending(validation_flag[0] != 0);
    }

    // Encoded-password flag (offset 0x0F): decode in place when set.
    let mut config_flag = [0u8; 1];
    flash_read_page(
        pairing_addr + OFFSET_ENCODED_FLAG,
        1,
        config_flag.as_mut_ptr(),
    )?;
    if config_flag[0] == PAIR_CONFIG_VALID_FLAG {
        *pass = decode_password(&pair_config_encode_key(), pass);
    }

    // LTK: offset 0x30.
    flash_read_page(pairing_addr + OFFSET_LTK, 0x10, ltk.as_mut_ptr())?;
    Ok(())
}

/// Load the credentials from flash into the pairing state and republish the
/// identity.
///
/// With no record (first boot or after a factory reset) the configured defaults
/// are used instead. A failed flash read leaves the device unpaired-looking —
/// zeroed credentials plus whatever was read before the failure — and the access
/// code is not regenerated from that state.
pub fn pair_load_key() {
    // Locate the active slot first.
    pair_flash_config_init();

    let config_index = slot_index();

    // No valid record: first boot or factory reset.
    if config_index < 0 {
        let (name, pwd, ltk) = pair_config_defaults();
        store_loaded_credentials(&name, &pwd, &ltk);
        pair_update_key();
        return;
    }

    let pairing_addr = (pairing_sector() as i32 + config_index) as u32;

    // Read into locals (the flash I/O and the decode AES run with no lock held),
    // then commit once, whether or not every read succeeded.
    let mut name = [0u8; 16];
    let mut pass = [0u8; 16];
    let mut ltk = [0u8; 16];
    let read = read_record(pairing_addr, &mut name, &mut pass, &mut ltk);
    store_loaded_credentials(&name, &pass, &ltk);

    // Republish only after a complete read.
    if read.is_ok() {
        pair_update_key();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mesh::pairing::{
        pair_credentials_snapshot, set_mesh_pair_enabled, set_pair_credentials, PairStateData,
    };
    use crate::mesh::security::{current_access_code, set_pair_config_mesh_credentials};
    use crate::reset_radio_state_for_test;
    use core::ops::{Deref, DerefMut};
    use tlsr8266_hal::drivers::flash::fake_flash::FakeFlash;
    use tlsr8266_hal::mcu::analog::fake_analog::FakeAnalog;
    use tlsr8266_hal::mcu::clock::fake_clock;
    use tlsr8266_hal::mcu::crypto::aes_att_encryption;
    use tlsr8266_hal::mcu::crypto::fake_crypto;
    use tlsr8266_radio::pkt_adv_for_test;

    /// Reset every process-wide host fake and the radio state so a test never
    /// inherits another test's register bank, analog bank, clock, AES transport,
    /// NOR device, advertisement or pairing state (the suite runs
    /// `--test-threads=1`).
    fn reset_host_fakes() {
        FakeAnalog::reset();
        fake_clock::reset();
        fake_crypto::reset();
        FakeFlash::reset();
        reset_radio_state_for_test();
        // The advertisement packet is process-wide too: blank its AD payload.
        critical_section::with(|_| {
            let mut pkt = pkt_adv_for_test().lock();
            pkt.head_mut().dma_len = 0;
            pkt.head_mut().rf_len = 0;
            pkt.adv_ind_module_mut()
                .data
                .iter_mut()
                .for_each(|byte| *byte = 0);
        });
    }

    /// A lock-shaped view of the pairing credentials: a copy that is written
    /// back when it goes out of scope, so the tests read like the radio-side ones
    /// they were moved from.
    struct StateGuard(PairStateData);

    impl Deref for StateGuard {
        type Target = PairStateData;
        fn deref(&self) -> &PairStateData {
            &self.0
        }
    }

    impl DerefMut for StateGuard {
        fn deref_mut(&mut self) -> &mut PairStateData {
            &mut self.0
        }
    }

    impl Drop for StateGuard {
        fn drop(&mut self) {
            set_pair_credentials(pair_credentials_snapshot_copy(&self.0));
        }
    }

    fn pair_credentials_snapshot_copy(state: &PairStateData) -> PairStateData {
        PairStateData {
            pair_ltk: state.pair_ltk,
            pair_sk: state.pair_sk,
            pair_work: state.pair_work,
            pair_nn: state.pair_nn,
            pair_pass: state.pair_pass,
            pair_ltk_mesh: state.pair_ltk_mesh,
            pair_sk_copy: state.pair_sk_copy,
            pair_rands: state.pair_rands,
            pair_randm: state.pair_randm,
        }
    }

    fn pair_state_lock() -> StateGuard {
        StateGuard(pair_credentials_snapshot())
    }

    /// Which of the three seeded default-mesh buffers a [`ConfigGuard`] edits.
    #[derive(Clone, Copy)]
    enum ConfigField {
        Name,
        Pwd,
        Ltk,
    }

    /// A lock-shaped view of one default-mesh buffer, written back on drop.
    struct ConfigGuard(ConfigField, [u8; 16]);

    impl Deref for ConfigGuard {
        type Target = [u8; 16];
        fn deref(&self) -> &[u8; 16] {
            &self.1
        }
    }

    impl DerefMut for ConfigGuard {
        fn deref_mut(&mut self) -> &mut [u8; 16] {
            &mut self.1
        }
    }

    impl Drop for ConfigGuard {
        fn drop(&mut self) {
            let (mut name, mut pwd, mut ltk) = pair_config_defaults();
            match self.0 {
                ConfigField::Name => name = self.1,
                ConfigField::Pwd => pwd = self.1,
                ConfigField::Ltk => ltk = self.1,
            }
            set_pair_config_mesh_credentials(name, pwd, ltk);
        }
    }

    struct ConfigBuffer(ConfigField);

    impl ConfigBuffer {
        fn lock(&self) -> ConfigGuard {
            let (name, pwd, ltk) = pair_config_defaults();
            let value = match self.0 {
                ConfigField::Name => name,
                ConfigField::Pwd => pwd,
                ConfigField::Ltk => ltk,
            };
            ConfigGuard(self.0, value)
        }
    }

    const PAIR_CONFIG_MESH_NAME: ConfigBuffer = ConfigBuffer(ConfigField::Name);
    const PAIR_CONFIG_MESH_PWD: ConfigBuffer = ConfigBuffer(ConfigField::Pwd);
    const PAIR_CONFIG_MESH_LTK: ConfigBuffer = ConfigBuffer(ConfigField::Ltk);

    /// The 64-byte pairing configuration slot at wear-levelling `index`.
    fn pairing_slot(index: i32) -> [u8; 0x40] {
        let mut slot = [0u8; 0x40];
        FakeFlash::read_slice((pairing_sector() as i32 + index) as u32, &mut slot);
        slot
    }

    /// BLE AD type of the mesh-name field.
    const ADV_TYPE_MESH_NAME: u8 = 9;
    /// BLE AD type of the manufacturer-data field.
    const ADV_TYPE_MANUFACTURER: u8 = 0xFF;

    /// Payload of the first advertisement AD structure of type `adv_type`.
    fn adv_payload(adv_type: u8) -> Option<Vec<u8>> {
        let pkt = pkt_adv_for_test().lock();
        let data = &pkt.adv_ind_module().data;
        let mut index = 0usize;
        while index + 1 < data.len() {
            let len = data[index] as usize;
            if len == 0 {
                break; // zero-length field: end of the AD payload
            }
            // `len` counts the type byte plus the field payload.
            let end = index + 1 + len;
            if end > data.len() {
                break;
            }
            if data[index + 1] == adv_type {
                return Some(data[index + 2..end].to_vec());
            }
            index = end;
        }
        None
    }

    /// The 8 manufacturer-data bytes `pair_update_key` publishes, i.e. the wire
    /// image of the platform-built primary payload.
    fn adv_private_bytes() -> [u8; 8] {
        let (private, _scan) = crate::advertising::payloads();
        crate::advertising::private_bytes(&private)
    }

    /// Install a non-empty identity and MAC so the published manufacturer data
    /// is not all zeros.
    fn seed_advertised_identity() {
        crate::mesh::admin::set_firmware_identity(crate::config::FirmwareIdentity {
            vendor_id: 0x0211,
            product_id: 0x0002,
            firmware_version: 0,
            manufacturer: "Telink",
            model: "tLight",
            name: b"Telink tLight",
        });
        crate::mesh::addressing::set_mac_id([0x11, 0x22, 0x33, 0x44, 0x55, 0x66]);
    }

    /// The credentials currently in the pairing state, copied out.
    fn current_credentials() -> ([u8; 16], [u8; 16]) {
        let state = pair_state_lock();
        (state.pair_nn, state.pair_pass)
    }

    // Helper to set up global state for testing the pairing record writes
    fn setup_flash_config_state(initial_idx: i32) {
        set_flash_config_index(initial_idx);
    }

    #[test]
    fn test_pair_flash_start_config_advances_the_index() {
        // Arrange
        const SECTOR_SIZE: i32 = 0x40;
        reset_host_fakes();
        let initial_idx = 100; // Arbitrary initial index
        setup_flash_config_state(initial_idx);

        // Act
        pair_flash_start_config();

        // Assert
        // Starting a record advances the wear-levelling index by one slot (and
        // `pair_flash_clean` leaves it alone, being far from the wrap point)...
        assert_eq!(slot_index(), initial_idx + SECTOR_SIZE);

        // ...and the start itself programs nothing: the slot is still erased.
        assert_eq!(pairing_slot(initial_idx + SECTOR_SIZE), [0xFF; 0x40]);
    }

    #[test]
    fn test_pair_flash_start_config_uses_slot_zero_when_unset() {
        reset_host_fakes();
        setup_flash_config_state(-1); // No configuration stored yet

        pair_flash_start_config();

        assert_eq!(slot_index(), 0, "-1 starts at slot 0");
    }

    #[test]
    fn test_pair_flash_save_config_keeps_the_index() {
        // Arrange
        const OFFSET_NAME: u32 = 0x10; // Use a non-header offset
        reset_host_fakes();
        let initial_idx = 200; // Arbitrary initial index
        setup_flash_config_state(initial_idx);
        let test_addr = OFFSET_NAME;
        let test_data = [5, 6, 7, 8];

        // Act
        assert!(pair_flash_save_config(test_addr, &test_data).is_ok());

        // Assert
        // A block write neither rotates the slot nor rewrites the header...
        assert_eq!(slot_index(), initial_idx);

        // ...it only lands the bytes in the current slot.
        let slot = pairing_slot(initial_idx);
        assert_eq!(
            &slot[test_addr as usize..test_addr as usize + test_data.len()],
            &test_data
        );
    }

    #[test]
    fn test_pair_flash_save_config_data_passing() {
        // Arrange
        const OFFSET_PASSWORD: u32 = 0x20;
        reset_host_fakes();
        setup_flash_config_state(0); // Index doesn't matter here
        let test_addr = OFFSET_PASSWORD;
        let test_data = [0xA1, 0xB2, 0xC3, 0xD4, 0xE5, 0xF6];

        // Act
        assert!(pair_flash_save_config(test_addr, &test_data).is_ok());

        // Assert
        // The offset and the payload reach the NOR device unchanged.
        let slot = pairing_slot(0);
        assert_eq!(
            &slot[test_addr as usize..test_addr as usize + test_data.len()],
            &test_data
        );
    }

    // Helper to set up global state for testing pair_save_key
    fn setup_save_key_state(
        mesh_pair_enable: bool,
        device_addr_validation_pending: bool,
        nn: [u8; 16],
        pass: [u8; 16],
        ltk: [u8; 16],
    ) {
        set_mesh_pair_enabled(mesh_pair_enable);
        set_validation_pending(device_addr_validation_pending);
        let mut pair_state = pair_state_lock();
        pair_state.pair_nn = nn;
        pair_state.pair_pass = pass;
        pair_state.pair_ltk = ltk;
    }

    #[test]
    fn test_pair_save_key_mesh_enabled_mac_enabled() {
        // Arrange
        const OFFSET_HEADER: u32 = 0x00;
        const OFFSET_NAME: u32 = 0x10;
        const OFFSET_PASSWORD: u32 = 0x20;
        const OFFSET_LTK: u32 = 0x30;
        let test_nn = [0x11; 16];
        let test_pass = [0x22; 16];
        let test_ltk = [0x33; 16];

        reset_host_fakes();
        set_flash_config_index(-1); // No configuration stored yet
        setup_save_key_state(true, true, test_nn, test_pass, test_ltk);

        // The password is stored encoded; the real AES-CCM block cipher with the
        // configured key produces the bytes that must reach flash.
        let encoded_pass = aes_att_encryption(&pair_config_encode_key(), &test_pass);

        // Act
        pair_save_key();

        // Assert
        // The first save starts a fresh slot at offset 0 and writes the header,
        // name, encoded password and LTK into it.
        assert_eq!(slot_index(), 0);
        let slot = pairing_slot(0);

        let mut expected_header = [0u8; 16];
        expected_header[0] = PAIR_CONFIG_VALID_FLAG;
        expected_header[15] = PAIR_CONFIG_VALID_FLAG;
        expected_header[1] = 1; // MESH_PAIR_ENABLE=true, MESH_DEVICE_ADDRESS_VALIDATION_PENDING=true
        assert_eq!(&slot[OFFSET_HEADER as usize..][..16], &expected_header);
        assert_eq!(&slot[OFFSET_NAME as usize..][..16], &test_nn);
        assert_eq!(&slot[OFFSET_PASSWORD as usize..][..16], &encoded_pass);
        assert_eq!(&slot[OFFSET_LTK as usize..][..16], &test_ltk);

        // The save also refreshed the runtime keys: the access code is the real
        // derivation over the credentials just written.
        assert_eq!(current_access_code(), access_code(&test_nn, &test_pass));
    }

    #[test]
    fn test_pair_save_key_mesh_enabled_mac_disabled() {
        // Arrange
        const OFFSET_HEADER: u32 = 0x00;
        const OFFSET_NAME: u32 = 0x10;
        const OFFSET_PASSWORD: u32 = 0x20;
        const OFFSET_LTK: u32 = 0x30;
        let test_nn = [0xAA; 16];
        let test_pass = [0xBB; 16];
        let test_ltk = [0xCC; 16];

        reset_host_fakes();
        set_flash_config_index(-1); // No configuration stored yet
        setup_save_key_state(true, false, test_nn, test_pass, test_ltk);

        // Real AES with the configured encode key produces the stored bytes
        let encoded_pass = aes_att_encryption(&pair_config_encode_key(), &test_pass);

        // Act
        pair_save_key();

        // Assert
        assert_eq!(slot_index(), 0);
        let slot = pairing_slot(0);

        let mut expected_header = [0u8; 16];
        expected_header[0] = PAIR_CONFIG_VALID_FLAG;
        expected_header[15] = PAIR_CONFIG_VALID_FLAG;
        expected_header[1] = 0; // MESH_PAIR_ENABLE=true, MESH_DEVICE_ADDRESS_VALIDATION_PENDING=false
        assert_eq!(&slot[OFFSET_HEADER as usize..][..16], &expected_header);
        assert_eq!(&slot[OFFSET_NAME as usize..][..16], &test_nn);
        assert_eq!(&slot[OFFSET_PASSWORD as usize..][..16], &encoded_pass);
        assert_eq!(&slot[OFFSET_LTK as usize..][..16], &test_ltk);

        assert_eq!(current_access_code(), access_code(&test_nn, &test_pass));
    }

    #[test]
    fn test_pair_save_key_mesh_disabled() {
        // Arrange
        const OFFSET_HEADER: u32 = 0x00;
        const OFFSET_NAME: u32 = 0x10;
        const OFFSET_PASSWORD: u32 = 0x20;
        const OFFSET_LTK: u32 = 0x30;
        let test_nn = [0x1A; 16];
        let test_pass = [0x2B; 16];
        let test_ltk = [0x3C; 16];

        reset_host_fakes();
        set_flash_config_index(-1); // No configuration stored yet
        setup_save_key_state(false, true, test_nn, test_pass, test_ltk); // MESH_DEVICE_ADDRESS_VALIDATION_PENDING doesn't matter if mesh is disabled

        // Real AES with the configured encode key produces the stored bytes
        let encoded_pass = aes_att_encryption(&pair_config_encode_key(), &test_pass);

        // Act
        pair_save_key();

        // Assert
        assert_eq!(slot_index(), 0);
        let slot = pairing_slot(0);

        let mut expected_header = [0u8; 16];
        expected_header[0] = PAIR_CONFIG_VALID_FLAG;
        expected_header[15] = PAIR_CONFIG_VALID_FLAG;
        // expected_header[1] remains 0 as MESH_PAIR_ENABLE is false
        assert_eq!(&slot[OFFSET_HEADER as usize..][..16], &expected_header);
        assert_eq!(&slot[OFFSET_NAME as usize..][..16], &test_nn);
        assert_eq!(&slot[OFFSET_PASSWORD as usize..][..16], &encoded_pass);
        assert_eq!(&slot[OFFSET_LTK as usize..][..16], &test_ltk);

        assert_eq!(current_access_code(), access_code(&test_nn, &test_pass));
    }

    #[test]
    fn test_save_pair_info_writes_to_correct_address() {
        reset_host_fakes();
        // Setup test configuration index
        set_flash_config_index(0x80);

        // Call function with test data
        let test_data = [0x01, 0x02, 0x03, 0x04];
        let test_addr = 0x10u32;
        assert!(save_pair_info(test_addr, &test_data).is_ok());

        // Calculate expected address
        let expected_addr = (pairing_sector() as i32 + 0x80 + test_addr as i32) as u32;

        // Verify the bytes actually landed at the wear-levelled slot address
        let mut got = vec![0u8; test_data.len()];
        FakeFlash::read_slice(expected_addr, &mut got);
        assert_eq!(got, test_data);
    }

    #[test]
    fn test_save_pair_info_handles_different_offsets() {
        reset_host_fakes();
        // Test with different configuration indices
        set_flash_config_index(0x00);

        let test_data = [0xAA, 0xBB];
        assert!(save_pair_info(0x20, &test_data).is_ok());

        let expected_addr = (pairing_sector() as i32 + 0x20) as u32;
        let mut got = [0u8; 2];
        FakeFlash::read_slice(expected_addr, &mut got);
        assert_eq!(got, test_data);
    }

    #[test]
    fn test_pair_flash_clean_does_nothing_when_not_at_end() {
        // Setup configuration below wrap point
        set_flash_config_index(0x80);

        // Call function
        pair_flash_clean();

        // Verify index unchanged
        assert_eq!(slot_index(), 0x80);
    }

    #[test]
    fn test_pair_flash_config_init_returns_false_when_no_config() {
        reset_host_fakes();
        // Blank device: the first slot's validation byte reads 0xFF.

        // Call function
        pair_flash_config_init();

        // Verify result
        assert_eq!(slot_index(), -1);
    }

    #[test]
    fn test_pair_flash_config_init_finds_last_valid_config() {
        reset_host_fakes();
        // Valid configs at 0x00, 0x40, and 0x80, then blank at 0xC0.
        for offset in [0u32, 0x40, 0x80] {
            FakeFlash::write_slice(pairing_sector() + offset, &[PAIR_CONFIG_VALID_FLAG]);
        }

        // Call function
        pair_flash_config_init();

        // Verify result
        assert_eq!(slot_index(), 0x80, "Should find last valid config at 0x80");
    }

    #[test]
    fn test_pair_update_key_updates_advertisement() {
        reset_host_fakes();
        seed_advertised_identity();
        // Setup test pairing state
        let mut pair_state = pair_state_lock();
        pair_state.pair_nn = [0u8; MAX_MESH_NAME_LEN];
        pair_state.pair_nn[0..8].copy_from_slice(b"MeshName");
        pair_state.pair_pass = [0u8; 16];
        pair_state.pair_pass[0..8].copy_from_slice(b"Password");
        drop(pair_state);

        // Call function
        pair_update_key();

        // Both advertisement fields carry the current state.
        assert_eq!(
            adv_payload(ADV_TYPE_MESH_NAME).as_deref(),
            Some(&b"MeshName"[..]),
            "the mesh name must be published as the BLE local name"
        );
        assert_eq!(
            adv_payload(ADV_TYPE_MANUFACTURER).as_deref(),
            Some(&[0x11, 0x02, 0x11, 0x02, 0x11, 0x22, 0x33, 0x44][..]),
            "the manufacturer data must be the platform-built primary payload"
        );
        assert_eq!(
            adv_payload(ADV_TYPE_MANUFACTURER).as_deref(),
            Some(&adv_private_bytes()[..]),
            "the published bytes are exactly `advertising::payloads().0`"
        );

        // Verify PAIR_AC was derived from the state's credentials
        let (nn, pass) = current_credentials();
        assert_eq!(current_access_code(), access_code(&nn, &pass));
    }

    #[test]
    fn test_pair_update_key_handles_null_terminated_name() {
        reset_host_fakes();
        seed_advertised_identity();
        // Setup pairing state with null-terminated name
        let mut pair_state = pair_state_lock();
        pair_state.pair_nn = [0u8; MAX_MESH_NAME_LEN];
        pair_state.pair_nn[0..5].copy_from_slice(b"Test\0");
        pair_state.pair_pass = [0u8; 16];
        drop(pair_state);

        // Call function
        pair_update_key();

        // The published name stops at the null terminator.
        assert_eq!(
            adv_payload(ADV_TYPE_MESH_NAME).as_deref(),
            Some(&b"Test"[..]),
            "the name must be cut at the null terminator"
        );
        assert_eq!(
            adv_payload(ADV_TYPE_MANUFACTURER).as_deref(),
            Some(&[0x11, 0x02, 0x11, 0x02, 0x11, 0x22, 0x33, 0x44][..])
        );
    }

    #[test]
    fn test_pair_load_key_handles_no_config() {
        reset_host_fakes();
        // Setup: Initialize PAIR_CONFIG_* with default values
        PAIR_CONFIG_MESH_NAME.lock().fill(0);
        PAIR_CONFIG_MESH_NAME.lock()[0..11].copy_from_slice(b"out_of_mesh");

        PAIR_CONFIG_MESH_PWD.lock().fill(0);
        PAIR_CONFIG_MESH_PWD.lock()[0..3].copy_from_slice(b"123");

        let test_ltk = [
            0xc0, 0xc1, 0xc2, 0xc3, 0xc4, 0xc5, 0xc6, 0xc7, 0xd8, 0xd9, 0xda, 0xdb, 0xdc, 0xdd,
            0xde, 0xdf,
        ];
        *PAIR_CONFIG_MESH_LTK.lock() = test_ltk;

        // Blank flash: no valid configuration marker exists.
        set_current_access_code(0);

        // Call function - should load defaults and refresh the Rf identity
        pair_load_key();

        // Verify FLASH_CONFIGURATION_INDEX is -1
        assert_eq!(slot_index(), -1);

        // Verify PAIR_STATE was initialized with default credentials
        let pair_state = pair_state_lock();
        assert_eq!(&pair_state.pair_nn[0..11], b"out_of_mesh");
        assert_eq!(&pair_state.pair_pass[0..3], b"123");
        assert_eq!(pair_state.pair_ltk, test_ltk);
        drop(pair_state);

        // The tail of the load published the new identity: the access code is
        // the real derivation over the defaults just loaded, and the defaults
        // are what the advertisement carries.
        let (nn, pass) = current_credentials();
        assert_eq!(current_access_code(), access_code(&nn, &pass));
        assert_eq!(
            adv_payload(ADV_TYPE_MESH_NAME).as_deref(),
            Some(&b"out_of_mesh"[..])
        );
    }

    #[test]
    fn test_pair_load_key_loads_valid_config() {
        reset_host_fakes();
        // Setup: Initialize PAIR_CONFIG_* with defaults (should NOT be used)
        PAIR_CONFIG_MESH_NAME.lock().fill(0);
        PAIR_CONFIG_MESH_NAME.lock()[0..11].copy_from_slice(b"out_of_mesh");
        PAIR_CONFIG_MESH_PWD.lock().fill(0);
        PAIR_CONFIG_MESH_PWD.lock()[0..3].copy_from_slice(b"123");

        // Seed one valid slot at the start of the pairing sector: the real
        // `pair_flash_config_init` scan stops at the blank slot after it, so the
        // loader reads exactly this configuration.
        let slot = pairing_sector();
        FakeFlash::write_slice(slot, &[PAIR_CONFIG_VALID_FLAG]);
        let mut name = [0u8; 16];
        name[0..10].copy_from_slice(b"CustomMesh");
        FakeFlash::write_slice(slot + 0x10, &name);
        let mut password = [0u8; 16];
        password[0..8].copy_from_slice(b"Pass1234");
        FakeFlash::write_slice(slot + 0x20, &password);
        FakeFlash::write_slice(slot + 0x30, &[0xAA; 16]);
        // Validation flag clear, and the password is not encoded.
        FakeFlash::write_slice(slot + 0x01, &[0x00]);
        FakeFlash::write_slice(slot + 0x0F, &[0x00]);
        set_current_access_code(0);

        // Call function - should load from flash, not defaults
        pair_load_key();

        // The scan found slot 0.
        assert_eq!(slot_index(), 0);

        // Verify PAIR_STATE was loaded with custom config, NOT defaults
        let pair_state = pair_state_lock();
        assert_eq!(&pair_state.pair_nn[0..10], b"CustomMesh");
        assert_eq!(&pair_state.pair_pass[0..8], b"Pass1234");
        assert_eq!(pair_state.pair_ltk[0], 0xAA);

        // Verify it did NOT use the default credentials
        assert_ne!(&pair_state.pair_nn[0..11], b"out_of_mesh");
        drop(pair_state);

        // The tail of the load published the loaded identity.
        let (nn, pass) = current_credentials();
        assert_eq!(current_access_code(), access_code(&nn, &pass));
        assert_eq!(
            adv_payload(ADV_TYPE_MESH_NAME).as_deref(),
            Some(&b"CustomMesh"[..])
        );
    }

    /// Test that a single write/read cycle preserves pairing data correctly
    #[test]
    fn test_pairing_persistence_single_write_read() {
        reset_host_fakes();

        // Setup: No existing config (first boot)
        set_flash_config_index(-1);

        // Set up default credentials (normally set during init)
        *PAIR_CONFIG_MESH_NAME.lock() = *b"defaultmesh\0\0\0\0\0";
        *PAIR_CONFIG_MESH_PWD.lock() = *b"defaultpass\0\0\0\0\0";
        *PAIR_CONFIG_MESH_LTK.lock() = [0xCD; 16];
        set_current_access_code(0);

        // No encode/decode_password stubs: the real FIPS-197 AES runs, so the
        // save/load cycle proves the encoded password really round-trips.

        // Set test pairing data
        {
            let mut pair_state = pair_state_lock();
            pair_state
                .pair_nn
                .copy_from_slice(b"testmesh\0\0\0\0\0\0\0\0");
            pair_state
                .pair_pass
                .copy_from_slice(b"password123\0\0\0\0\0");
            pair_state.pair_ltk = [0xAB; 16];
        }

        // SAVE: Call pair_save_key
        pair_save_key();

        // Note: Flash erase is NOT called on first write since flash starts erased (all 0xFF)
        // Erase only happens when wrapping around at offset 0xFC0
        assert_eq!(FakeFlash::erase_count(pairing_sector()), 0);

        // Verify index was set to correct value
        // With original bug: -1 + 64 = 63
        // With fix: should be 0
        let save_index = slot_index();
        assert_eq!(save_index, 0, "First save should write to offset 0");

        // The header and name really landed in flash.
        let mut header = [0u8; 16];
        FakeFlash::read_slice(pairing_sector(), &mut header);
        assert_eq!(header[0], PAIR_CONFIG_VALID_FLAG);
        assert_eq!(header[15], PAIR_CONFIG_VALID_FLAG);
        let mut name = [0u8; 16];
        FakeFlash::read_slice(pairing_sector() + 0x10, &mut name);
        assert_eq!(&name[0..8], b"testmesh");

        // Clear pair state to verify load works
        {
            let mut pair_state = pair_state_lock();
            pair_state.pair_nn.fill(0);
            pair_state.pair_pass.fill(0);
            pair_state.pair_ltk.fill(0);
        }

        // Simulate reboot
        set_flash_config_index(-1);

        // LOAD: Call pair_load_key
        pair_load_key();

        // Verify loaded data matches
        let pair_state = pair_state_lock();
        assert_eq!(
            &pair_state.pair_nn[0..8],
            b"testmesh",
            "Mesh name should match"
        );
        assert_eq!(
            &pair_state.pair_pass[0..11],
            b"password123",
            "Password should match"
        );
        assert_eq!(pair_state.pair_ltk, [0xAB; 16], "LTK should match");

        // Verify the load found the config at the correct index
        let load_index = slot_index();
        assert_eq!(
            load_index, save_index,
            "Load should find config at same index where it was saved"
        );
        drop(pair_state);

        // The reload refreshed the RF identity from the round-tripped password.
        let (nn, pass) = current_credentials();
        assert_eq!(current_access_code(), access_code(&nn, &pass));
    }

    /// Test that no pairing data in flash loads defaults
    #[test]
    fn test_pairing_persistence_no_data_loads_defaults() {
        reset_host_fakes();

        set_flash_config_index(0); // Reset to initial state
        set_current_access_code(0);

        // Set defaults in PAIR_CONFIG_*
        *PAIR_CONFIG_MESH_NAME.lock() = *b"defaultmesh\0\0\0\0\0";
        *PAIR_CONFIG_MESH_PWD.lock() = *b"defaultpass\0\0\0\0\0";
        *PAIR_CONFIG_MESH_LTK.lock() = [0xCD; 16];

        // Load from empty flash (blank device)
        pair_load_key();

        // Verify defaults were loaded
        let pair_state = pair_state_lock();
        assert_eq!(&pair_state.pair_nn[0..11], b"defaultmesh");
        assert_eq!(&pair_state.pair_pass[0..11], b"defaultpass");
        assert_eq!(pair_state.pair_ltk, [0xCD; 16]);

        // Verify index is -1 (no config found)
        assert_eq!(slot_index(), -1);
    }

    /// Test multiple writes use wear-leveling (different offsets)
    #[test]
    fn test_pairing_persistence_wear_leveling() {
        reset_host_fakes();

        set_flash_config_index(-1);
        set_current_access_code(0);

        // No encode/decode_password stubs: the real FIPS-197 AES runs, so the
        // save/load cycle proves the encoded password really round-trips.

        // First write
        {
            let mut pair_state = pair_state_lock();
            pair_state
                .pair_nn
                .copy_from_slice(b"mesh1\0\0\0\0\0\0\0\0\0\0\0");
            pair_state
                .pair_pass
                .copy_from_slice(b"pass1\0\0\0\0\0\0\0\0\0\0\0");
            pair_state.pair_ltk = [0x01; 16];
        }
        pair_save_key();
        let index1 = slot_index();

        // Second write (should use next slot)
        {
            let mut pair_state = pair_state_lock();
            pair_state
                .pair_nn
                .copy_from_slice(b"mesh2\0\0\0\0\0\0\0\0\0\0\0");
            pair_state
                .pair_pass
                .copy_from_slice(b"pass2\0\0\0\0\0\0\0\0\0\0\0");
            pair_state.pair_ltk = [0x02; 16];
        }
        pair_save_key();
        let index2 = slot_index();

        // Third write
        {
            let mut pair_state = pair_state_lock();
            pair_state
                .pair_nn
                .copy_from_slice(b"mesh3\0\0\0\0\0\0\0\0\0\0\0");
            pair_state
                .pair_pass
                .copy_from_slice(b"pass3\0\0\0\0\0\0\0\0\0\0\0");
            pair_state.pair_ltk = [0x03; 16];
        }
        pair_save_key();
        let index3 = slot_index();

        // Verify wear-leveling: each write should use next 64-byte slot
        assert_eq!(index2, index1 + 64, "Second write should advance 64 bytes");
        assert_eq!(index3, index2 + 64, "Third write should advance 64 bytes");

        // All three slots hold a valid header and their own name.
        for (index, expected_name) in [
            (index1, &b"mesh1"[..]),
            (index2, &b"mesh2"[..]),
            (index3, &b"mesh3"[..]),
        ] {
            let mut header = [0u8; 1];
            FakeFlash::read_slice(pairing_sector() + index as u32, &mut header);
            assert_eq!(header[0], PAIR_CONFIG_VALID_FLAG);
            let mut name = [0u8; 5];
            FakeFlash::read_slice(pairing_sector() + index as u32 + 0x10, &mut name);
            assert_eq!(&name, expected_name);
        }

        // Simulate reboot and load
        set_flash_config_index(-1);
        pair_load_key();

        // Should load the last written config (mesh3)
        let pair_state = pair_state_lock();
        assert_eq!(&pair_state.pair_nn[0..5], b"mesh3");
        assert_eq!(&pair_state.pair_pass[0..5], b"pass3");
        assert_eq!(pair_state.pair_ltk, [0x03; 16]);

        // Load index should match last save index
        assert_eq!(slot_index(), index3);
    }

    /// Test sector boundary wraparound
    #[test]
    fn test_pairing_persistence_wraparound() {
        reset_host_fakes();

        // Start near end of sector
        set_flash_config_index(0xF80); // Second to last slot
        set_current_access_code(0);

        // No encode/decode_password stubs: the real FIPS-197 AES runs, so the
        // save/load cycle proves the encoded password really round-trips.

        // Write data
        {
            let mut pair_state = pair_state_lock();
            pair_state
                .pair_nn
                .copy_from_slice(b"boundary\0\0\0\0\0\0\0\0");
            pair_state
                .pair_pass
                .copy_from_slice(b"test\0\0\0\0\0\0\0\0\0\0\0\0");
            pair_state.pair_ltk = [0xBC; 16];
        }

        // First write goes to 0xFC0 (last slot)
        pair_save_key();
        assert_eq!(slot_index(), 0xFC0);

        // Next write should trigger wraparound
        pair_save_key();

        // After wraparound, index should be back at 0
        assert_eq!(slot_index(), 0, "Should wrap to offset 0");

        // Verify sector was erased during wraparound
        assert!(
            FakeFlash::erase_count(pairing_sector()) >= 1,
            "Sector should have been erased for wraparound"
        );

        // The wrapped slot at offset 0 holds the second save's header.
        let mut header = [0u8; 16];
        FakeFlash::read_slice(pairing_sector(), &mut header);
        assert_eq!(header[0], PAIR_CONFIG_VALID_FLAG);
    }
}
