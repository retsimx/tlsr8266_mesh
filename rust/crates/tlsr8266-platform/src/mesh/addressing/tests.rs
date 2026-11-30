//! Host tests for [`super`]: moved verbatim from `addressing/mod.rs`.

use super::*;
use mesh_protocol::packet_types::PacketL2capData;
use tlsr8266_hal::drivers::flash::fake_flash::{FakeFlash, SECTOR_SIZE_BYTES};

/// Flash sector base, taken from the live configuration so the tests track
/// the shipped layout.
fn flash_base() -> u32 {
    radio_config().flash_adr_dev_grp_adr
}

/// Blank every process-wide input this module reads or writes.
fn reset_state() {
    tlsr8266_radio::reset_radio_state_for_test();
    reset_for_test();
}

fn read_u16(addr: u32) -> [u8; 2] {
    let mut bytes = [0xFFu8; 2];
    FakeFlash::read_slice(addr, &mut bytes);
    bytes
}

/// A packet whose only meaningful field is the destination address.
fn packet_with_destination(dst: u16) -> Packet {
    let mut pkt = Packet {
        l2cap_data: PacketL2capData {
            l2cap_len: 0,
            chan_id: 0,
            opcode: 0,
            handle: 0,
            handle1: 0,
            value: [0; 30],
        },
    };
    pkt.ll_app_mut().value.dst = dst;
    pkt
}

#[test]
fn identity_accessors_round_trip() {
    reset_state();

    assert_eq!(device_address(), 0);
    assert_eq!(group_addresses(), [0; MAX_GROUP_COUNT as usize]);
    assert_eq!(mac_id(), [0; 6]);

    set_device_address(0x1234);
    set_group_addresses([0x8001, 0x8002, 0, 0, 0, 0, 0, 0]);
    FakeFlash::write_slice(
        radio_config().flash_adr_mac,
        &[0x11, 0x22, 0x33, 0x44, 0x55, 0x66],
    );
    set_mac_id([0x11, 0x22, 0x33, 0x44, 0x55, 0x66]);

    assert_eq!(device_address(), 0x1234);
    assert_eq!(group_addresses(), [0x8001, 0x8002, 0, 0, 0, 0, 0, 0]);
    assert_eq!(mac_id(), [0x11, 0x22, 0x33, 0x44, 0x55, 0x66]);
}

// --- Compaction ---

#[test]
fn compaction_is_a_no_op_while_both_cursors_have_room() {
    reset_state();
    GROUP_ADDRESS_NEXT_POSITION.store(100, Ordering::Relaxed);
    DEVICE_ADDRESS_NEXT_POSITION.store(200, Ordering::Relaxed);

    compact_flash_storage();

    assert_eq!(GROUP_ADDRESS_NEXT_POSITION.load(Ordering::Relaxed), 100);
    assert_eq!(DEVICE_ADDRESS_NEXT_POSITION.load(Ordering::Relaxed), 200);
    assert_eq!(FakeFlash::erase_count(flash_base()), 0);
    let mut sector = [0u8; SECTOR_SIZE_BYTES];
    FakeFlash::read_slice(flash_base(), &mut sector);
    assert_eq!(
        sector.iter().position(|&b| b != 0xFF),
        None,
        "the storage sector must stay blank"
    );
}

#[test]
fn compaction_erases_and_rewrites_the_live_tables() {
    reset_state();
    GROUP_ADDRESS_NEXT_POSITION.store((MAX_FLASH_ADDR_OFFSET + 1) as u16, Ordering::Relaxed);
    DEVICE_ADDRESS_NEXT_POSITION.store(100, Ordering::Relaxed);
    set_group_addresses([0x1234, 0x5678, 0, 0, 0, 0, 0, 0]);
    set_device_address(0xABCD);

    compact_flash_storage();

    assert_eq!(
        GROUP_ADDRESS_NEXT_POSITION.load(Ordering::Relaxed),
        INITIAL_ADDR_OFFSET as u16
    );
    assert_eq!(
        DEVICE_ADDRESS_NEXT_POSITION.load(Ordering::Relaxed),
        INITIAL_ADDR_OFFSET as u16
    );

    assert_eq!(FakeFlash::erase_count(flash_base()), 1);
    let mut groups = [0u8; 16];
    FakeFlash::read_slice(flash_base(), &mut groups);
    let mut expected_groups = [0u8; 16];
    expected_groups[0..2].copy_from_slice(&0x1234u16.to_le_bytes());
    expected_groups[2..4].copy_from_slice(&0x5678u16.to_le_bytes());
    assert_eq!(groups, expected_groups);
    assert_eq!(
        read_u16(flash_base() + GROUP_ADDR_STORAGE_SIZE),
        0xABCDu16.to_le_bytes()
    );
}

// --- Device address assignment ---

#[test]
fn add_device_address_stores_the_address_and_moves_both_cursors() {
    reset_state();

    assert_eq!(add_device_address(0x1234), Ok(()));

    assert_eq!(device_address(), 0x1234);
    assert_eq!(
        GROUP_ADDRESS_NEXT_POSITION.load(Ordering::Relaxed),
        DEVICE_ADDR_SIZE as u16
    );
    assert_eq!(
        DEVICE_ADDRESS_NEXT_POSITION.load(Ordering::Relaxed),
        DEVICE_ADDR_SIZE as u16
    );
    assert_eq!(read_u16(flash_base()), 0x1234u16.to_le_bytes());
}

#[test]
fn add_device_address_rejects_zero() {
    reset_state();

    assert_eq!(add_device_address(0), Err(()));
    assert_eq!(device_address(), 0);
}

#[test]
fn add_device_address_rejects_a_group_space_value() {
    reset_state();

    assert_eq!(add_device_address(0x8000), Err(()));
    assert_eq!(device_address(), 0);
}

#[test]
fn add_device_address_rejects_the_current_address() {
    reset_state();
    set_device_address(0x1234);

    assert_eq!(add_device_address(0x1234), Err(()));
    assert_eq!(device_address(), 0x1234);
}

#[test]
fn add_device_address_retires_the_previous_slot() {
    reset_state();
    set_device_address(0x1111);
    GROUP_ADDRESS_NEXT_POSITION.store(10, Ordering::Relaxed);
    DEVICE_ADDRESS_NEXT_POSITION.store(5, Ordering::Relaxed);

    assert_eq!(add_device_address(0x2222), Ok(()));

    assert_eq!(device_address(), 0x2222);
    assert_eq!(GROUP_ADDRESS_NEXT_POSITION.load(Ordering::Relaxed), 12);
    assert_eq!(DEVICE_ADDRESS_NEXT_POSITION.load(Ordering::Relaxed), 12);
    assert_eq!(
        read_u16(flash_base() - DEVICE_ADDR_SIZE + 5),
        [0x00, 0x00],
        "the previous slot must be cleared"
    );
    assert_eq!(
        read_u16(flash_base() + 10),
        0x2222u16.to_le_bytes(),
        "the new address must be appended at the cursor"
    );
}

// --- Group table ---

#[test]
fn remove_group_rejects_an_empty_log() {
    reset_state();

    assert_eq!(remove_group(0x1234), Err(()));
}

#[test]
fn remove_group_deletes_every_group_from_memory_and_flash() {
    reset_state();
    FakeFlash::write_slice(flash_base(), &0x8001u16.to_le_bytes());
    FakeFlash::write_slice(flash_base() + 2, &0x8002u16.to_le_bytes());
    FakeFlash::write_slice(flash_base() + 4, &0x8003u16.to_le_bytes());
    set_group_addresses([0x8001, 0x8002, 0x8003, 0, 0, 0, 0, 0]);
    GROUP_ADDRESS_NEXT_POSITION.store(6, Ordering::Relaxed);

    assert_eq!(remove_group(GROUP_DELETE_ALL), Ok(()));

    assert_eq!(group_addresses()[0..3], [0, 0, 0]);
    for slot in [0u32, 2, 4] {
        assert_eq!(
            read_u16(flash_base() + slot),
            [0x00, 0x00],
            "slot {} must be cleared",
            slot
        );
    }
}

#[test]
fn remove_group_deletes_one_specific_group() {
    reset_state();
    FakeFlash::write_slice(flash_base(), &0x8001u16.to_le_bytes());
    FakeFlash::write_slice(flash_base() + 2, &0x8002u16.to_le_bytes());
    FakeFlash::write_slice(flash_base() + 4, &0x8003u16.to_le_bytes());
    set_group_addresses([0x8001, 0x8002, 0x8003, 0, 0, 0, 0, 0]);
    GROUP_ADDRESS_NEXT_POSITION.store(6, Ordering::Relaxed);

    assert_eq!(remove_group(0x8002), Ok(()));

    assert_eq!(group_addresses()[1], 0);
    assert_eq!(read_u16(flash_base() + 2), [0x00, 0x00]);
    assert_eq!(read_u16(flash_base()), 0x8001u16.to_le_bytes());
    assert_eq!(read_u16(flash_base() + 4), 0x8003u16.to_le_bytes());
}

#[test]
fn add_group_stores_a_valid_group() {
    reset_state();

    assert_eq!(add_group(0x8001), Ok(()));

    assert_eq!(group_addresses()[0], 0x8001);
    assert_eq!(
        GROUP_ADDRESS_NEXT_POSITION.load(Ordering::Relaxed),
        DEVICE_ADDR_SIZE as u16
    );
    assert_eq!(read_u16(flash_base()), 0x8001u16.to_le_bytes());
}

#[test]
fn add_group_rejects_an_out_of_range_group() {
    reset_state();

    assert_eq!(add_group(0x7FFF), Err(()));
    assert_eq!(group_addresses()[0], 0);
}

#[test]
fn add_group_rejects_a_duplicate_without_writing() {
    reset_state();
    assert_eq!(add_group(0x8001), Ok(()));
    assert_eq!(read_u16(flash_base()), 0x8001u16.to_le_bytes());

    assert_eq!(add_group(0x8001), Err(()));

    assert_eq!(
        read_u16(flash_base() + DEVICE_ADDR_SIZE),
        [0xFF, 0xFF],
        "duplicate must not write a new slot"
    );
}

#[test]
fn add_group_rotates_the_oldest_group_out_when_full() {
    reset_state();
    let mut groups = [0u16; MAX_GROUP_COUNT as usize];
    for (index, slot) in groups.iter_mut().enumerate() {
        *slot = 0x8001 + index as u16;
    }
    set_group_addresses(groups);
    GROUP_ADDRESS_NEXT_POSITION.store(10, Ordering::Relaxed);

    assert_eq!(add_group(0x8010), Ok(()));

    assert_eq!(group_addresses()[0], 0x8010);
    assert_eq!(
        read_u16(flash_base() + 10),
        0x8010u16.to_le_bytes(),
        "the replacement is appended at the current cursor"
    );
}

#[test]
fn add_group_fills_the_first_empty_slot() {
    reset_state();
    set_group_addresses([0x8001, 0, 0x8002, 0, 0, 0, 0, 0]);
    GROUP_ADDRESS_NEXT_POSITION.store(4, Ordering::Relaxed);

    assert_eq!(add_group(0x8003), Ok(()));

    assert_eq!(group_addresses()[1], 0x8003);
    assert_eq!(read_u16(flash_base() + 4), 0x8003u16.to_le_bytes());
}

// --- Flash log retirement ---

#[test]
fn delete_groups_from_flash_reports_no_match() {
    reset_state();
    GROUP_ADDRESS_NEXT_POSITION.store(4, Ordering::Relaxed);
    FakeFlash::write_slice(flash_base(), &0x9000u16.to_le_bytes());
    FakeFlash::write_slice(flash_base() + 2, &0x9001u16.to_le_bytes());

    assert_eq!(delete_groups_from_flash(0x9555, false), Err(()));

    assert_eq!(read_u16(flash_base()), 0x9000u16.to_le_bytes());
    assert_eq!(read_u16(flash_base() + 2), 0x9001u16.to_le_bytes());
}

#[test]
fn delete_groups_from_flash_clears_a_specific_group() {
    reset_state();
    GROUP_ADDRESS_NEXT_POSITION.store(2, Ordering::Relaxed);
    let group_id = 0x9234u16;
    FakeFlash::write_slice(flash_base(), &group_id.to_le_bytes());

    assert_eq!(delete_groups_from_flash(group_id, false), Ok(()));

    assert_eq!(
        read_u16(flash_base()),
        [0x00, 0x00],
        "the matching group must be cleared"
    );
}

#[test]
fn delete_groups_from_flash_skips_device_addresses() {
    reset_state();
    GROUP_ADDRESS_NEXT_POSITION.store(4, Ordering::Relaxed);
    FakeFlash::write_slice(flash_base(), &0x1000u16.to_le_bytes());
    FakeFlash::write_slice(flash_base() + 2, &0x2000u16.to_le_bytes());

    assert_eq!(delete_groups_from_flash(0x8000, false), Err(()));

    assert_eq!(read_u16(flash_base()), 0x1000u16.to_le_bytes());
    assert_eq!(read_u16(flash_base() + 2), 0x2000u16.to_le_bytes());
}

#[test]
fn delete_groups_from_flash_stops_after_eight_deletions() {
    reset_state();
    // Nine entries: the loop deletes eight, then the guard breaks.
    GROUP_ADDRESS_NEXT_POSITION.store(18, Ordering::Relaxed);
    let entries: [u16; 9] = [
        0x9000, 0x9001, 0x9002, 0x9003, 0x9004, 0x9005, 0x9006, 0x9007, 0x9008,
    ];
    for (index, entry) in entries.iter().enumerate() {
        FakeFlash::write_slice(flash_base() + index as u32 * 2, &entry.to_le_bytes());
    }

    assert_eq!(delete_groups_from_flash(0, true), Ok(()));

    for slot in (2u32..=16).step_by(2) {
        assert_eq!(
            read_u16(flash_base() + slot),
            [0x00, 0x00],
            "slot {} must be cleared",
            slot
        );
    }
    assert_eq!(
        read_u16(flash_base()),
        0x9000u16.to_le_bytes(),
        "the ninth entry must survive the write limit"
    );
}

// --- Boot load ---

#[test]
fn boot_load_derives_the_default_address_from_the_mac() {
    reset_state();
    FakeFlash::write_slice(
        radio_config().flash_adr_mac,
        &[0x11, 0x22, 0x33, 0x44, 0x55, 0x66],
    );

    retrieve_dev_grp_address();

    assert_eq!(device_address(), 0x2211);
    assert_eq!(group_addresses(), [0; MAX_GROUP_COUNT as usize]);
    assert_eq!(GROUP_ADDRESS_NEXT_POSITION.load(Ordering::Relaxed), 0);
    assert_eq!(DEVICE_ADDRESS_NEXT_POSITION.load(Ordering::Relaxed), 0);
}

#[test]
fn boot_load_prefers_the_last_device_address_in_the_log() {
    reset_state();
    FakeFlash::write_slice(
        radio_config().flash_adr_mac,
        &[0x11, 0x22, 0x33, 0x44, 0x55, 0x66],
    );
    FakeFlash::write_slice(flash_base(), &0x1111u16.to_le_bytes());
    FakeFlash::write_slice(flash_base() + 2, &0x8007u16.to_le_bytes());
    FakeFlash::write_slice(flash_base() + 4, &0x2222u16.to_le_bytes());

    retrieve_dev_grp_address();

    assert_eq!(device_address(), 0x2222);
    assert_eq!(group_addresses()[0], 0x8007);
    assert_eq!(GROUP_ADDRESS_NEXT_POSITION.load(Ordering::Relaxed), 6);
    assert_eq!(DEVICE_ADDRESS_NEXT_POSITION.load(Ordering::Relaxed), 6);
}

#[test]
fn boot_load_wraps_the_group_table_after_eight_groups() {
    reset_state();
    FakeFlash::write_slice(
        radio_config().flash_adr_mac,
        &[0x11, 0x22, 0x33, 0x44, 0x55, 0x66],
    );
    for index in 0..9u32 {
        let group = 0x8000u16 + index as u16;
        FakeFlash::write_slice(flash_base() + index * 2, &group.to_le_bytes());
    }

    retrieve_dev_grp_address();

    assert_eq!(
        group_addresses(),
        [0x8008, 0x8001, 0x8002, 0x8003, 0x8004, 0x8005, 0x8006, 0x8007]
    );
    assert_eq!(GROUP_ADDRESS_NEXT_POSITION.load(Ordering::Relaxed), 18);
    assert_eq!(device_address(), 0x2211);
}

#[test]
fn boot_load_stops_at_the_erase_marker() {
    reset_state();
    FakeFlash::write_slice(
        radio_config().flash_adr_mac,
        &[0x11, 0x22, 0x33, 0x44, 0x55, 0x66],
    );
    FakeFlash::write_slice(flash_base(), &0x8001u16.to_le_bytes());
    FakeFlash::write_slice(flash_base() + 2, &0xFFFFu16.to_le_bytes());
    FakeFlash::write_slice(flash_base() + 4, &0x8002u16.to_le_bytes());

    retrieve_dev_grp_address();

    assert_eq!(group_addresses()[0], 0x8001);
    assert_eq!(group_addresses()[1], 0);
    assert_eq!(GROUP_ADDRESS_NEXT_POSITION.load(Ordering::Relaxed), 2);
}

#[test]
fn boot_load_maps_an_all_zero_mac_to_address_one() {
    reset_state();
    set_mac_id([0; 6]);

    retrieve_dev_grp_address();

    assert_eq!(device_address(), 1);
}

#[test]
fn boot_load_leaves_the_device_cursor_across_a_retired_slot() {
    reset_state();
    FakeFlash::write_slice(
        radio_config().flash_adr_mac,
        &[0x11, 0x22, 0x33, 0x44, 0x55, 0x66],
    );
    FakeFlash::write_slice(flash_base(), &0x0000u16.to_le_bytes());
    FakeFlash::write_slice(flash_base() + 2, &0x8001u16.to_le_bytes());

    retrieve_dev_grp_address();

    assert_eq!(group_addresses()[0], 0x8001);
    assert_eq!(
        GROUP_ADDRESS_NEXT_POSITION.load(Ordering::Relaxed),
        4,
        "the cursor points past the last record, not at the retired slot"
    );
    assert_eq!(
        DEVICE_ADDRESS_NEXT_POSITION.load(Ordering::Relaxed),
        0,
        "a retired slot must not move the device cursor"
    );
    assert_eq!(device_address(), 0x2211);
}

// --- Destination match ---

#[test]
fn match_destination_matches_a_group_member() {
    reset_state();
    set_group_addresses([0x8001, 0, 0, 0, 0, 0, 0, 0]);

    assert_eq!(
        match_destination(&packet_with_destination(0x8001)),
        (true, false)
    );
}

#[test]
fn match_destination_matches_the_global_broadcast() {
    reset_state();

    assert_eq!(
        match_destination(&packet_with_destination(0xFFFF)),
        (true, false)
    );
}

#[test]
fn match_destination_does_not_match_an_unlisted_group() {
    reset_state();
    set_group_addresses([0x8001, 0, 0, 0, 0, 0, 0, 0]);

    assert_eq!(
        match_destination(&packet_with_destination(0x8002)),
        (false, false)
    );
}

#[test]
fn match_destination_matches_the_own_device_address() {
    reset_state();
    set_device_address(0x1234);

    assert_eq!(
        match_destination(&packet_with_destination(0x1234)),
        (false, true)
    );
}

#[test]
fn match_destination_treats_device_space_zero_as_broadcast() {
    reset_state();
    set_device_address(0x1234);

    assert_eq!(
        match_destination(&packet_with_destination(0)),
        (false, true)
    );
}

#[test]
fn match_destination_rejects_another_device_address() {
    reset_state();
    set_device_address(0x1234);

    assert_eq!(
        match_destination(&packet_with_destination(0x4321)),
        (false, false)
    );
}

// --- Device-address query helpers ---

#[test]
fn dev_addr_with_mac_flag_reads_byte_two() {
    let with_mac = [0x00, 0x00, DEV_ADDR_PAR_WITH_MAC, 0x00];
    assert!(dev_addr_with_mac_flag(&with_mac));

    let without_mac = [0x00, 0x00, 0x00, 0x00];
    assert!(!dev_addr_with_mac_flag(&without_mac));

    let other_flag = [0x00, 0x00, 0xff, 0x00];
    assert!(!dev_addr_with_mac_flag(&other_flag));
}

#[test]
fn dev_addr_with_mac_rsp_writes_the_mac_at_offset_four() {
    reset_state();
    FakeFlash::write_slice(
        radio_config().flash_adr_mac,
        &[0x11, 0x22, 0x33, 0x44, 0x55, 0x66],
    );
    set_mac_id([0x11, 0x22, 0x33, 0x44, 0x55, 0x66]);
    let mut par_rsp = [0x99u8; 16];

    dev_addr_with_mac_rsp(&mut par_rsp);

    assert_eq!(&par_rsp[4..10], &[0x11, 0x22, 0x33, 0x44, 0x55, 0x66]);
    assert_eq!(par_rsp[0], 0x99);
    assert_eq!(par_rsp[3], 0x99);
    assert_eq!(par_rsp[10], 0x99);
    assert_eq!(par_rsp[15], 0x99);
}

#[test]
fn dev_addr_with_mac_match_answers_the_pending_query() {
    reset_state();
    let query = [0xff, 0xff, 0x00, 0x00, 0x00, 0x00];
    assert!(!dev_addr_with_mac_match(&query));

    set_validation_pending(true);
    assert!(validation_pending());
    assert!(dev_addr_with_mac_match(&query));

    set_validation_pending(false);
    assert!(!validation_pending());
    assert!(!dev_addr_with_mac_match(&query));
}

#[test]
fn dev_addr_with_mac_match_compares_the_mac() {
    reset_state();
    FakeFlash::write_slice(
        radio_config().flash_adr_mac,
        &[0x11, 0x22, 0x33, 0x44, 0x55, 0x66],
    );
    set_mac_id([0x11, 0x22, 0x33, 0x44, 0x55, 0x66]);

    assert!(dev_addr_with_mac_match(&[
        0x11, 0x22, 0x33, 0x44, 0x55, 0x66
    ]));
    assert!(!dev_addr_with_mac_match(&[
        0x11, 0x22, 0x33, 0x44, 0x55, 0x67
    ]));
}
