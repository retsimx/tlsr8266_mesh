//! Mesh identity: device address, group table, MAC and their flash log.
//!
//! This module owns every addressing decision: which address a node carries,
//! which groups it answers to, which packet is addressed to it, and how the
//! tables survive a reboot.
//!
//! # The address/group log
//!
//! Device and group assignments share one append-only log at
//! [`FLASH_MAP`]'s device/group sector, scanned from the sector start until
//! the first `0xFFFF` (erase) marker:
//!
//! ```text
//! offset  size  content
//! ------  ----  -------
//! 0x00    16    group block written by a compaction (8 x le u16)
//! 0x10    2     device record written by a compaction
//! 0x12    2..   append log: one le u16 per assignment
//! ```
//!
//! A record with `record & !DEVICE_ADDR_MASK_DEFAULT == 0` is a device address
//! (the last one in the log wins), anything else is a group membership. A
//! `0x0000` record is a slot that was retired in place, and `0xFFFF` ends the
//! scan. Once either cursor passes `0xFFF`, [`compact_flash_storage`] erases
//! the sector and rewrites the live tables at the start, so a lost program can
//! at worst resurrect one stale record until the next compaction.
//!
//! The layout is a contract with devices already in the field: the arithmetic,
//! the offsets and the scan order are byte-identical to what the radio wrote
//! before this module existed.
//!
//! # State ownership
//!
//! The tables live here as the platform's own statics; `tlsr8266-radio` keeps no
//! copy. Its advertisement and pairing paths read the identity through the
//! `RadioCoexistence::link_mac()` and `RadioCoexistence::scan_response()` hooks.
//! The "device address awaits MAC
//! validation" flag also lives here: [`validation_pending`] and
//! [`set_validation_pending`] are the one copy, which the platform's pairing
//! persistence and repair code write.
//!
//! # Events
//!
//! [`add_device_address`] only updates the tables and the log. It returns
//! `Ok(())` and the router emits `PlatformEvent::AddressAssigned`; an addressing
//! function never pokes a product event hook itself.

use core::sync::atomic::{AtomicBool, AtomicU16, AtomicUsize, Ordering};

use mesh_protocol::legacy::platform::DEV_ADDR_PAR_WITH_MAC;
use mesh_protocol::packet_types::Packet;
use mesh_protocol::platform::{DEVICE_ADDR_MASK_DEFAULT, MAX_GROUP_COUNT};
use tlsr8266_hal::common::sync::{CriticalSectionMutex, SimplifyLS};
use tlsr8266_hal::drivers::flash::{flash_read_page, flash_write_page};

use crate::flash::erase_sector;
use tlsr8266_hal::mcu::random::rand;

use crate::config::{RegionKind, FLASH_MAP};

/// Highest log offset that can be appended to before compaction.
const MAX_FLASH_ADDR_OFFSET: usize = 0xFFF;
/// First byte of the map's device/group sector: the address log the scan reads
/// and a compaction rewrites.
const DEV_GROUP_SECTOR: u32 = FLASH_MAP.region(RegionKind::DeviceGroup).start;
/// First byte of the map's MAC sector.
const MAC_SECTOR: u32 = FLASH_MAP.region(RegionKind::Mac).start;
/// Size of the group block a compaction writes (8 group addresses).
const GROUP_ADDR_STORAGE_SIZE: u32 = 0x10;
/// Size of one log record: a little-endian 16-bit address.
const DEVICE_ADDR_SIZE: u32 = 2;
/// Offset of the first append record after a compaction (group block + device).
const INITIAL_ADDR_OFFSET: usize = 0x12;
/// One 4 KB flash sector; the scan never reads past it.
const MAX_SCAN_OFFSET: u16 = 0x1000;

/// [`remove_group`] argument that clears the whole group table.
pub const GROUP_DELETE_ALL: u16 = 0xFFFF;

/// The 16-bit mesh address this device answers to.
static DEVICE_ADDRESS: AtomicU16 = AtomicU16::new(0);

/// The group addresses this device belongs to (at most [`MAX_GROUP_COUNT`]).
static GROUP_ADDRESS: CriticalSectionMutex<[u16; MAX_GROUP_COUNT as usize]> =
    CriticalSectionMutex::new([0; MAX_GROUP_COUNT as usize]);

/// The 6-byte MAC address loaded from flash.
static MAC_ID: CriticalSectionMutex<[u8; 6]> = CriticalSectionMutex::new([0; 6]);

/// Where the next device record is appended.
static DEVICE_ADDRESS_NEXT_POSITION: AtomicU16 = AtomicU16::new(0);

/// Where the next group record (or device record written by an assignment) is
/// appended.
static GROUP_ADDRESS_NEXT_POSITION: AtomicU16 = AtomicU16::new(0);

/// Group slot the rotation policy evicts next; `0xFFFF_FFFF` means "not started
/// yet, begin at slot 0".
static OLDEST_GROUP_POSITION: AtomicUsize = AtomicUsize::new(0xFFFF_FFFF);

/// Is the device address still awaiting validation from the phone?
static MESH_DEVICE_ADDRESS_VALIDATION_PENDING: AtomicBool = AtomicBool::new(false);

/// Is the device address still awaiting validation from the phone?
pub fn validation_pending() -> bool {
    MESH_DEVICE_ADDRESS_VALIDATION_PENDING.load(Ordering::Relaxed)
}

/// Mark the device address as awaiting validation, or as validated.
pub fn set_validation_pending(pending: bool) {
    MESH_DEVICE_ADDRESS_VALIDATION_PENDING.store(pending, Ordering::Relaxed);
}

/// Consume the "device address awaits MAC validation" flag.
///
/// Returns the value the flag held and clears it, so exactly one caller acts on
/// a pending validation.
pub fn take_validation_pending() -> bool {
    critical_section::with(|_| {
        let pending = MESH_DEVICE_ADDRESS_VALIDATION_PENDING.get();
        MESH_DEVICE_ADDRESS_VALIDATION_PENDING.set(false);
        pending
    })
}

/// The device's 16-bit mesh address.
pub fn device_address() -> u16 {
    DEVICE_ADDRESS.load(Ordering::Relaxed)
}

/// Overwrite the RAM copy of the device address.
///
/// This does not touch the flash log; [`add_device_address`] is the
/// persist-and-validate entry point. It exists for the boot load and for tests
/// that place a device in a known state.
pub fn set_device_address(address: u16) {
    DEVICE_ADDRESS.store(address, Ordering::Relaxed);
}

/// The group table as a copy: callers never hold the lock.
pub fn group_addresses() -> [u16; MAX_GROUP_COUNT as usize] {
    *GROUP_ADDRESS.lock()
}

/// Overwrite the whole group table in RAM (the boot load and tests).
pub fn set_group_addresses(groups: [u16; MAX_GROUP_COUNT as usize]) {
    *GROUP_ADDRESS.lock() = groups;
}

/// The 6-byte MAC address this device advertises and matches against.
pub fn mac_id() -> [u8; 6] {
    *MAC_ID.lock()
}

/// Overwrite the MAC address in RAM.
///
/// The pairing persistence path owns the flash copy; this is the boot-time
/// install and the test hook.
pub fn set_mac_id(mac: [u8; 6]) {
    *MAC_ID.lock() = mac;
}

/// Is this packet addressed to us, and through which table?
///
/// Returns `(group_match, device_match)`. A destination in the group space
/// (`dst & !DEVICE_ADDR_MASK_DEFAULT != 0`) matches the group table or the
/// global broadcast `0xFFFF`; a destination in the device space matches address
/// `0` (broadcast) or this device's own address.
pub fn match_destination(pkt: &Packet) -> (bool, bool) {
    let destination = pkt.ll_app().value.dst;
    let mut group_match = false;
    let mut device_match = false;

    if destination & !DEVICE_ADDR_MASK_DEFAULT != 0 {
        for addr in *GROUP_ADDRESS.lock() {
            if addr == destination {
                group_match = true;
                break;
            }
        }

        if destination == 0xFFFF {
            group_match = true;
        }
    } else {
        let addr = destination & DEVICE_ADDR_MASK_DEFAULT;
        if addr == 0 || addr == device_address() {
            device_match = true;
        }
    }

    (group_match, device_match)
}

/// Does a device-address command carry the MAC address with it?
///
/// The flag sits at byte 2 of the parameter block.
pub fn dev_addr_with_mac_flag(params: &[u8]) -> bool {
    DEV_ADDR_PAR_WITH_MAC == params[2]
}

/// Copy the MAC address into a device-address response at offset 4.
pub fn dev_addr_with_mac_rsp(par_rsp: &mut [u8]) {
    par_rsp[4..10].copy_from_slice(&mac_id());
}

/// Answer the two device-address query modes.
///
/// `params[0..2] == 0xFFFF` asks whether validation is still pending (used by
/// the mesh pairing flow); any other payload is matched against the MAC address.
pub fn dev_addr_with_mac_match(params: &[u8]) -> bool {
    if params[0] == 0xff && params[1] == 0xff {
        validation_pending()
    } else {
        params[0..6] == mac_id()
    }
}

/// Compact the address/group log when either cursor is nearly exhausted.
///
/// Erases the sector and rewrites the live tables at the start: the 16-byte
/// group block, then the 2-byte device record, then the cursors point just past
/// them. A failed erase leaves stale records that the boot scan re-reads; a
/// write skipped after a landed erase leaves an `0xFFFF` hole that ends that
/// scan early, so the sector is only whole again after the next successful
/// compaction. The RAM tables stay authoritative throughout.
pub fn compact_flash_storage() {
    if MAX_FLASH_ADDR_OFFSET < GROUP_ADDRESS_NEXT_POSITION.load(Ordering::Relaxed) as usize
        || MAX_FLASH_ADDR_OFFSET < DEVICE_ADDRESS_NEXT_POSITION.load(Ordering::Relaxed) as usize
    {
        // Snapshot both tables so the flash write runs with no lock held.
        let live_groups = group_addresses();
        let current_device_address = device_address();
        let mut group_bytes = [0u8; GROUP_ADDR_STORAGE_SIZE as usize];
        for (slot, group) in group_bytes
            .as_chunks_mut::<2>()
            .0
            .iter_mut()
            .zip(live_groups.iter())
        {
            slot.copy_from_slice(&group.to_le_bytes());
        }
        let device_bytes = current_device_address.to_le_bytes();

        let _ = erase_sector(DEV_GROUP_SECTOR);
        let _ = flash_write_page(
            DEV_GROUP_SECTOR,
            GROUP_ADDR_STORAGE_SIZE,
            group_bytes.as_ptr(),
        );
        let _ = flash_write_page(
            DEV_GROUP_SECTOR + GROUP_ADDR_STORAGE_SIZE,
            DEVICE_ADDR_SIZE,
            device_bytes.as_ptr(),
        );

        DEVICE_ADDRESS_NEXT_POSITION.store(INITIAL_ADDR_OFFSET as u16, Ordering::Relaxed);
        GROUP_ADDRESS_NEXT_POSITION.store(INITIAL_ADDR_OFFSET as u16, Ordering::Relaxed);
    }
}

/// Validate and persist a newly assigned device address.
///
/// The address must be non-zero, must fit [`DEVICE_ADDR_MASK_DEFAULT`] and must
/// differ from the current one. The previous record is retired (zeroed in
/// place) and the new one is appended. No product event is raised here: the
/// router reports `PlatformEvent::AddressAssigned` once this returns `Ok(())`.
// The project convention for fallible firmware calls is `Result<_, ()>`: the
// only failure is "rejected address", so a bespoke error type would carry no
// information.
#[allow(clippy::result_unit_err)]
pub fn add_device_address(dev_id: u16) -> Result<(), ()> {
    // Device ID must be non-zero, conform to the address mask and differ from
    // the current address.
    if dev_id == 0 || dev_id & !DEVICE_ADDR_MASK_DEFAULT != 0 || device_address() == dev_id {
        return Err(());
    }

    compact_flash_storage();

    let flash_pos = GROUP_ADDRESS_NEXT_POSITION.load(Ordering::Relaxed);

    // If the log was previously used, retire the previous address in place.
    // The slot is retired in RAM regardless; a failed program leaves the old
    // address readable, which the scan treats as a stale record.
    if flash_pos != 0 && DEVICE_ADDRESS_NEXT_POSITION.load(Ordering::Relaxed) != 0 {
        let zero_data = 0u16.to_le_bytes();
        let _ = flash_write_page(
            DEV_GROUP_SECTOR - DEVICE_ADDR_SIZE
                + DEVICE_ADDRESS_NEXT_POSITION.load(Ordering::Relaxed) as u32,
            DEVICE_ADDR_SIZE,
            zero_data.as_ptr(),
        );
    }

    set_device_address(dev_id);
    let dev_bytes = dev_id.to_le_bytes();
    let _ = flash_write_page(
        flash_pos as u32 + DEV_GROUP_SECTOR,
        DEVICE_ADDR_SIZE,
        dev_bytes.as_ptr(),
    );

    let next_position = (flash_pos as usize + DEVICE_ADDR_SIZE as usize) as u16;
    GROUP_ADDRESS_NEXT_POSITION.store(next_position, Ordering::Relaxed);
    DEVICE_ADDRESS_NEXT_POSITION.store(next_position, Ordering::Relaxed);

    Ok(())
}

/// Remove one group, or every group when `group_id == GROUP_DELETE_ALL`.
///
/// Memory and flash are both updated: the matching table slot is zeroed and the
/// newest matching log record is retired. Bulk deletion stops after eight flash
/// writes to bound the wear of one command.
// The project convention for fallible firmware calls is `Result<_, ()>`: the
// only failure is "no such address in memory or flash", so a bespoke error type
// would carry no information.
#[allow(clippy::result_unit_err)]
pub fn remove_group(group_id: u16) -> Result<(), ()> {
    if GROUP_ADDRESS_NEXT_POSITION.load(Ordering::Relaxed) == 0 {
        return Err(());
    }

    let is_delete_all = group_id == GROUP_DELETE_ALL;

    let memory_cleared = if is_delete_all {
        clear_all_groups_from_memory()
    } else {
        clear_specific_group_from_memory(group_id)
    };

    let flash_cleared = delete_groups_from_flash(group_id, is_delete_all);

    if memory_cleared.is_ok() || flash_cleared.is_ok() {
        Ok(())
    } else {
        Err(())
    }
}

/// Add a group address with the oldest-member rotation policy.
///
/// The group must be in the group space (`>= 0x8000`) and must not be
/// [`GROUP_DELETE_ALL`]. A duplicate is rejected without a flash write. When the
/// table is full the oldest slot is evicted through [`remove_group`] first, so
/// the device can always join a new group.
// The project convention for fallible firmware calls is `Result<_, ()>`: the
// only failure is "invalid or duplicate group", so a bespoke error type would
// carry no information.
#[allow(clippy::result_unit_err)]
pub fn add_group(group_id: u16) -> Result<(), ()> {
    if group_id < 0x8000 || group_id == GROUP_DELETE_ALL {
        return Err(());
    }

    compact_flash_storage();

    if GROUP_ADDRESS_NEXT_POSITION.load(Ordering::Relaxed) == 0 {
        // First group: occupies slot 0 without a duplicate scan.
        GROUP_ADDRESS.lock()[0] = group_id;
    } else {
        let mut placed = false;
        for index in 0..MAX_GROUP_COUNT as usize {
            if group_id == GROUP_ADDRESS.lock()[index] {
                return Err(());
            }

            if GROUP_ADDRESS.lock()[index] == 0 {
                GROUP_ADDRESS.lock()[index] = group_id;
                placed = true;
                break;
            }
        }

        if !placed {
            // Table full: evict the oldest member. Copy the id out before
            // dropping the guard - `remove_group` re-locks `GROUP_ADDRESS`
            // through `clear_specific_group_from_memory`, so holding the guard
            // across the call would be a nested same-mutex lock.
            let mut oldest_index = OLDEST_GROUP_POSITION.load(Ordering::Relaxed);
            if oldest_index == 0xFFFF_FFFF {
                oldest_index = 0;
            }
            let oldest_group = GROUP_ADDRESS.lock()[oldest_index];
            let _ = remove_group(oldest_group);

            GROUP_ADDRESS.lock()[oldest_index] = group_id;
            OLDEST_GROUP_POSITION.store(
                (oldest_index + 1) % MAX_GROUP_COUNT as usize,
                Ordering::Relaxed,
            );
        }
    }

    // Append the group to the log at the current position. The RAM table is
    // authoritative; a lost program is repaired by the next compaction.
    let group_bytes = group_id.to_le_bytes();
    let _ = flash_write_page(
        GROUP_ADDRESS_NEXT_POSITION.load(Ordering::Relaxed) as u32 + DEV_GROUP_SECTOR,
        DEVICE_ADDR_SIZE,
        group_bytes.as_ptr(),
    );

    GROUP_ADDRESS_NEXT_POSITION.store(
        (GROUP_ADDRESS_NEXT_POSITION.load(Ordering::Relaxed) as usize + DEVICE_ADDR_SIZE as usize)
            as u16,
        Ordering::Relaxed,
    );

    Ok(())
}

/// Load the device address and group table from the flash log.
///
/// Sequential scan with position tracking: every record updates the cursors,
/// the last device address in the log wins, group records fill the table
/// circularly, and `0xFFFF` ends the scan. When the log holds no device
/// address, the lower two MAC bytes become the address (and `1` if those are
/// zero), so a factory-fresh device still has a usable unicast address.
pub fn retrieve_dev_grp_address() {
    // Identity first: the MAC lives in its own flash word. A missing or erased
    // word is replaced by two random halves; a failed program leaves the slot
    // erased, so the next boot takes the same branch.
    let mut mac_check = [0u32; 1];
    if flash_read_page(MAC_SECTOR, 4, mac_check.as_mut_ptr() as *mut u8).is_err()
        || mac_check[0] == u32::MAX
    {
        let mac: [u16; 2] = [rand(), rand()];
        let _ = flash_write_page(MAC_SECTOR, 4, mac.as_ptr() as *const u8);
    }
    let mut mac = [0u8; 6];
    let _ = flash_read_page(MAC_SECTOR, 6, mac.as_mut_ptr());
    set_mac_id(mac);

    let dev_mask = DEVICE_ADDR_MASK_DEFAULT;
    let mut device_addr_next_pos = DEVICE_ADDRESS_NEXT_POSITION.load(Ordering::Relaxed);
    let mut group_addr_next_pos = 0u16;
    let mut group_addr_index = 0u16;
    let mut flash_offset = DEV_GROUP_SECTOR;

    while group_addr_next_pos < MAX_SCAN_OFFSET {
        // Track the position before processing this record.
        DEVICE_ADDRESS_NEXT_POSITION.store(device_addr_next_pos, Ordering::Relaxed);
        GROUP_ADDRESS_NEXT_POSITION.store(group_addr_next_pos, Ordering::Relaxed);

        let mut addr_bytes = [0u8; 2];
        // A dead bus ends the scan: the addresses found so far are already
        // committed, and a partial read is never parsed as an address.
        if flash_read_page(flash_offset, DEVICE_ADDR_SIZE, addr_bytes.as_mut_ptr()).is_err() {
            break;
        }
        let record = u16::from_le_bytes(addr_bytes);

        group_addr_next_pos += DEVICE_ADDR_SIZE as u16;
        flash_offset += DEVICE_ADDR_SIZE;

        // `0xFFFF` is the erased state, so an unprogrammed region terminates
        // the log naturally.
        if record == 0xFFFF {
            break;
        }

        match record {
            // Retired slot: the device cursor stays where it was.
            0 => DEVICE_ADDRESS_NEXT_POSITION.store(device_addr_next_pos, Ordering::Relaxed),
            // Device address: the last one in the log takes precedence.
            addr if addr & !dev_mask == 0 => {
                DEVICE_ADDRESS.store(addr & dev_mask, Ordering::Relaxed);
                device_addr_next_pos = group_addr_next_pos;
                GROUP_ADDRESS_NEXT_POSITION.store(device_addr_next_pos, Ordering::Relaxed);
                DEVICE_ADDRESS_NEXT_POSITION.store(device_addr_next_pos, Ordering::Relaxed);
            }
            // Group membership: circular table, eight slots.
            addr => {
                let index = (group_addr_index & (u16::from(MAX_GROUP_COUNT) - 1)) as usize;
                GROUP_ADDRESS.lock()[index] = addr;
                group_addr_index += 1;
                GROUP_ADDRESS_NEXT_POSITION.store(group_addr_next_pos, Ordering::Relaxed);
            }
        }
    }

    // No device address in the log: derive one from the MAC prefix.
    if device_address() == 0 {
        let mac = mac_id();
        let default_addr = u16::from_le_bytes([mac[0], mac[1]]);
        set_device_address(if default_addr == 0 { 1 } else { default_addr });
    }
}

/// Zero the whole group table in RAM, reporting whether it held anything.
fn clear_all_groups_from_memory() -> Result<(), ()> {
    critical_section::with(|_| {
        let mut groups = GROUP_ADDRESS.lock();
        let had_groups = groups.iter().any(|&addr| addr != 0);

        groups.iter_mut().for_each(|addr| *addr = 0);

        if had_groups {
            Ok(())
        } else {
            Err(())
        }
    })
}

/// Zero the first group table slot holding `group_id`.
fn clear_specific_group_from_memory(group_id: u16) -> Result<(), ()> {
    critical_section::with(|_| {
        GROUP_ADDRESS
            .lock()
            .iter_mut()
            .find(|addr| **addr == group_id)
            .map(|addr| {
                *addr = 0;
                Ok(())
            })
            .unwrap_or(Err(()))
    })
}

/// Retire group records in the log, newest first.
fn delete_groups_from_flash(group_id: u16, delete_all: bool) -> Result<(), ()> {
    let initial_pos = GROUP_ADDRESS_NEXT_POSITION.load(Ordering::Relaxed);
    let mut found_any = false;
    let mut groups_deleted = 0;

    for pos in (0..initial_pos).step_by(DEVICE_ADDR_SIZE as usize).rev() {
        let flash_addr = DEV_GROUP_SECTOR + pos as u32;
        // A dead bus cannot be scanned, so the delete is reported as failed and
        // the caller retries rather than claiming success.
        let Ok(group_address) = read_group_address(flash_addr) else {
            return Err(());
        };

        if !is_group_address(group_address) {
            continue;
        }

        let should_delete = delete_all || group_address == group_id;
        if !should_delete {
            continue;
        }

        write_group_address(flash_addr, 0);
        found_any = true;
        groups_deleted += 1;

        if !delete_all {
            break; // Specific group removed - nothing else to do.
        }

        if groups_deleted > 7 {
            break; // Delete-all safeguard: at most eight writes per command.
        }
    }

    if found_any {
        Ok(())
    } else {
        Err(())
    }
}

/// Read one little-endian log record.
fn read_group_address(flash_addr: u32) -> Result<u16, ()> {
    let mut bytes = [0u8; 2];
    // `bytes` is a live 2-byte local and `flash_read_page` writes exactly
    // `len` = 2 bytes into it.
    flash_read_page(flash_addr, DEVICE_ADDR_SIZE, bytes.as_mut_ptr())?;
    Ok(u16::from_le_bytes(bytes))
}

/// Retire one log record by programming it to zero.
///
/// The in-RAM table is authoritative. A lost program leaves the slot's old
/// value behind: a lost delete resurrects that group on the next boot scan, and
/// a lost add leaves an `0xFFFF` hole that ends it.
fn write_group_address(flash_addr: u32, value: u16) {
    let bytes = value.to_le_bytes();
    // `bytes` is the 2-byte `to_le_bytes()` array and `DEVICE_ADDR_SIZE` is 2,
    // so the driver reads exactly that buffer.
    let _ = flash_write_page(flash_addr, DEVICE_ADDR_SIZE, bytes.as_ptr());
}

/// Is this record a group address (as opposed to a device address)?
fn is_group_address(address: u16) -> bool {
    address & !DEVICE_ADDR_MASK_DEFAULT != 0
}

/// Restore every static in this module to its power-on value and blank the fake
/// NOR device.
///
/// Process-wide state, so host tests need `--test-threads=1` like the rest of
/// the suite.
#[cfg(not(target_os = "none"))]
#[doc(hidden)]
pub fn reset_for_test() {
    set_device_address(0);
    set_group_addresses([0; MAX_GROUP_COUNT as usize]);
    set_mac_id([0; 6]);
    DEVICE_ADDRESS_NEXT_POSITION.store(0, Ordering::Relaxed);
    GROUP_ADDRESS_NEXT_POSITION.store(0, Ordering::Relaxed);
    OLDEST_GROUP_POSITION.store(0xFFFF_FFFF, Ordering::Relaxed);
    set_validation_pending(false);
    tlsr8266_hal::drivers::flash::fake_flash::FakeFlash::reset();
}

#[cfg(test)]
mod tests;
