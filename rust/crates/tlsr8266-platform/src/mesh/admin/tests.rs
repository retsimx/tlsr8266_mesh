//! Host tests for [`super`]: moved verbatim from `admin/mod.rs`.

use super::*;
use crate::reset_radio_state_for_test;
use crate::test_product::{take_events, TestProduct};
use mesh_protocol::legacy::light::{
    LGT_CMD_LIGHT_GRP_RSP1, LGT_CMD_LIGHT_GRP_RSP2, LGT_CMD_LIGHT_GRP_RSP3,
};
use mesh_protocol::legacy::platform::{
    CMD_END_OTA, CMD_OTA_DATA, CMD_START_OTA, DEV_ADDR_PAR_WITH_MAC, GET_DEV_ADDR, GET_GROUP1,
    GET_GROUP2, GET_GROUP3, LGT_CMD_DEV_ADDR_RSP, LGT_CMD_END_OTA_RSP, LGT_CMD_OTA_DATA_RSP,
    LGT_CMD_START_OTA_RSP, LGT_CMD_USER_NOTIFY_RSP, LGT_PANIC_MSG, LGT_POWER_ON,
};
use mesh_protocol::platform::MAX_GROUP_COUNT;
use tlsr8266_hal::drivers::flash::fake_flash::FakeFlash;
use tlsr8266_hal::mcu::clock::fake_clock;
use tlsr8266_radio::host_mmio::{FakeMmio, REG_BASE_ADDR};

/// The map's MAC sector, which a kick-out preserves and `SetMac` rewrites.
const MAC_SECTOR: u32 = FLASH_MAP.region(RegionKind::Mac).start;
/// The map's reset-count sector, erased last by the shared plan.
const RESET_COUNT_SECTOR: u32 = FLASH_MAP.region(RegionKind::ResetCount).start;

/// PWDN control register: the reboot latch the reset path writes.
const REG_PWDN_CTRL: u32 = 0x6f;

fn reset() {
    fake_clock::reset();
    FakeMmio::reset();
    FakeFlash::reset();
    reset_radio_state_for_test();
    crate::mesh::queues::reset_for_test();
    crate::mesh::codec::reset_for_test();
    crate::mesh::node::reset_for_test();
    crate::mesh::addressing::reset_for_test();
    crate::mesh::response::reset_for_test();
    crate::ota::engine::reset_for_test();
    crate::window::stop_status_window();
    crate::mesh::events::clear_for_test();
    set_firmware_identity(FirmwareIdentity::default());
    let _ = take_events();
}

fn rebooted() -> bool {
    FakeMmio::writes()
        .iter()
        .any(|write| write.addr == REG_PWDN_CTRL | REG_BASE_ADDR)
}

fn flash_byte(addr: u32) -> u8 {
    let mut byte = [0u8; 1];
    FakeFlash::read_slice(addr, &mut byte);
    byte[0]
}

fn flash_block(addr: u32) -> [u8; 16] {
    let mut block = [0u8; 16];
    FakeFlash::read_slice(addr, &mut block);
    block
}

fn request_with_indicator(indicator: u8) -> PacketAttValue {
    PacketAttValue {
        sno: [0x01, 0x02, 0x03],
        src: [0x56, 0x78],
        dst: [0x1F, 0x00],
        val: {
            let mut val = [0u8; 23];
            val[15] = indicator;
            val
        },
    }
}

fn response_with_indicator(indicator: u8) -> PacketAttValue {
    PacketAttValue {
        sno: [0u8; 3],
        src: [0x03, 0x04],
        dst: [0x01, 0x02],
        val: {
            let mut val = [0x99u8; 23];
            val[15] = indicator;
            val
        },
    }
}

// --- numeric constants -------------------------------------------------

#[test]
fn numeric_constants_match_the_wire_protocol() {
    assert_eq!(CMD_POWER_ON, LGT_POWER_ON);
    assert_eq!(CMD_PANIC, LGT_PANIC_MSG);
    assert_eq!(IND_START_OTA, CMD_START_OTA);
    assert_eq!(IND_OTA_DATA, CMD_OTA_DATA);
    assert_eq!(IND_END_OTA, CMD_END_OTA);
    assert_eq!(RSP_START_OTA, LGT_CMD_START_OTA_RSP);
    assert_eq!(RSP_OTA_DATA, LGT_CMD_OTA_DATA_RSP);
    assert_eq!(RSP_END_OTA, LGT_CMD_END_OTA_RSP);
}

// --- groups ------------------------------------------------------------

#[test]
fn add_group_updates_the_table_and_reports_it() {
    reset();

    execute::<TestProduct>(AdminCommand::AddGroup(0x8001));

    assert_eq!(addressing::group_addresses()[0], 0x8001);
    assert_eq!(
        take_events().as_slice(),
        &[PlatformEvent::GroupChanged {
            added: true,
            group: 0x8001
        }]
    );
}

#[test]
fn remove_group_updates_the_table_and_reports_it() {
    reset();
    execute::<TestProduct>(AdminCommand::AddGroup(0x8001));
    let _ = take_events();

    execute::<TestProduct>(AdminCommand::RemoveGroup(0x8001));

    assert_eq!(addressing::group_addresses(), [0; MAX_GROUP_COUNT as usize]);
    assert_eq!(
        take_events().as_slice(),
        &[PlatformEvent::GroupChanged {
            added: false,
            group: 0x8001
        }]
    );
}

#[test]
fn a_rejected_group_change_raises_no_event() {
    reset();
    execute::<TestProduct>(AdminCommand::AddGroup(0x8001));
    let _ = take_events();

    execute::<TestProduct>(AdminCommand::AddGroup(0x8001));

    assert!(take_events().is_empty(), "a duplicate is not reported");
}

// --- device address ----------------------------------------------------

#[test]
fn assign_address_persists_rebuilds_the_table_and_reports_it() {
    reset();
    crate::mesh::pairing::set_mesh_pair_enabled(true);
    addressing::set_validation_pending(true);
    // Make the persisted record observable through the validation write.
    tlsr8266_radio::set_flash_config_index(0);
    FakeFlash::write_slice(0x77000, &[0xFA]);

    execute::<TestProduct>(AdminCommand::AssignAddress {
        addr: 0x2222,
        params: [0u8; 16],
    });

    assert_eq!(addressing::device_address(), 0x2222);
    assert!(!addressing::validation_pending(), "the flag is consumed");
    assert_eq!(node::MESH_NODE_ST.lock()[0].val.dev_adr, 0x22);
    assert_eq!(
        node::MESH_NODE_MAX.load(core::sync::atomic::Ordering::Relaxed),
        1
    );
    assert_eq!(flash_byte(0x77000 + 1), 0x00, "validation byte cleared");
    assert_eq!(
        take_events().as_slice(),
        &[PlatformEvent::AddressAssigned { addr: 0x2222 }]
    );
}

#[test]
fn assign_address_accepts_a_matching_mac_block() {
    reset();
    // The MAC byte at index 2 is also the "with MAC" flag on the wire, so a
    // matching block carries the flag value in that position.
    let mac = [0x11, 0x22, DEV_ADDR_PAR_WITH_MAC, 0x44, 0x55, 0x66];
    addressing::set_mac_id(mac);

    let mut params = [0u8; 16];
    params[0..6].copy_from_slice(&mac);
    params[2] = DEV_ADDR_PAR_WITH_MAC;

    execute::<TestProduct>(AdminCommand::AssignAddress {
        addr: 0x3333,
        params,
    });

    assert_eq!(addressing::device_address(), 0x3333);
    assert_eq!(
        take_events().as_slice(),
        &[PlatformEvent::AddressAssigned { addr: 0x3333 }]
    );
}

#[test]
fn assign_address_rejects_a_mismatched_mac_block() {
    reset();
    addressing::set_device_address(0x1111);
    addressing::set_mac_id([0x11, 0x22, 0x33, 0x44, 0x55, 0x66]);

    let mut params = [0u8; 16];
    params[0..6].copy_from_slice(&[0x11, 0x22, 0x33, 0x44, 0x55, 0x67]);
    params[2] = DEV_ADDR_PAR_WITH_MAC;

    execute::<TestProduct>(AdminCommand::AssignAddress {
        addr: 0x3333,
        params,
    });

    assert_eq!(addressing::device_address(), 0x1111);
    assert!(take_events().is_empty());
}

// --- MAC ---------------------------------------------------------------

#[test]
fn set_mac_erases_programs_publishes_and_reboots() {
    reset();
    let mac = [0x11, 0x66, 0x22, 0x33, 0x44, 0x55];

    execute::<TestProduct>(AdminCommand::SetMac(mac));

    assert_eq!(
        FakeFlash::erase_count(MAC_SECTOR),
        1,
        "the MAC sector is erased before programming"
    );
    let mut written = [0xFFu8; 7];
    FakeFlash::read_slice(MAC_SECTOR, &mut written);
    assert_eq!(&written[..6], &mac, "the six MAC bytes are programmed");
    assert_eq!(written[6], 0xFF, "only the six MAC bytes are written");
    assert_eq!(addressing::mac_id(), mac, "the platform MAC follows");
    assert!(rebooted(), "setting the MAC reboots the MCU");
}

// --- kick-out ----------------------------------------------------------

#[test]
fn erase_config_sectors_preserves_mac_and_erases_reset_last() {
    reset();

    crate::flash::erase_config_sectors();

    assert_eq!(
        FakeFlash::erase_history(),
        vec![0x77000, 0x78000, 0x79000, 0x7B000, 0x7C000, 0x7D000, 0x7E000, 0x7F000, 0x7A000],
        "every config sector once, MAC preserved, reset sector last"
    );
    assert_eq!(FakeFlash::erase_count(MAC_SECTOR), 0);
    assert_eq!(FakeFlash::erase_count(RESET_COUNT_SECTOR), 1);
}

#[test]
fn kick_out_unknown_reason_falls_back_to_out_of_mesh() {
    assert_eq!(KickoutReason::try_from(0), Ok(KickoutReason::OutOfMesh));
    assert_eq!(KickoutReason::try_from(1), Ok(KickoutReason::DefaultName));
    assert_eq!(KickoutReason::try_from(2), Ok(KickoutReason::ModeMax));
    assert_eq!(KickoutReason::try_from(3), Err(()));
}

#[test]
fn kick_out_out_of_mesh_erases_then_writes_credentials() {
    reset();
    let mesh = crate::mesh::security::mesh_defaults();
    let (_, _, ltk) = crate::mesh::security::pair_config_defaults();
    let mut expected_name = [0u8; 16];
    let name = mesh.out_of_mesh_name.as_bytes();
    expected_name[..name.len().min(16)].copy_from_slice(&name[..name.len().min(16)]);
    let mut password = [0u8; 16];
    let pwd = mesh.pwd.as_bytes();
    password[..pwd.len().min(16)].copy_from_slice(&pwd[..pwd.len().min(16)]);
    let expected_password = tlsr8266_hal::mcu::crypto::encode_password(
        &crate::mesh::security::pair_config_encode_key(),
        &password,
    );

    crate::mesh::pairing::set_mesh_pair_enabled(true);
    addressing::set_validation_pending(false);
    FakeFlash::write_slice(0x77000, &[0x00; 64]);

    execute::<TestProduct>(AdminCommand::KickOut(0));

    assert_eq!(FakeFlash::erase_count(0x77000), 1);
    let mut expected_flags = [0u8; 16];
    expected_flags[0] = mesh.pair_valid_flag;
    expected_flags[15] = mesh.pair_valid_flag;
    expected_flags[1] = 1;
    assert_eq!(flash_block(0x77000), expected_flags);
    assert_eq!(flash_block(0x77010), expected_name);
    assert_eq!(flash_block(0x77020), expected_password);
    assert_eq!(flash_block(0x77030), ltk);
    assert!(addressing::validation_pending(), "rejoin flag written");
    assert!(rebooted());
    assert_eq!(
        take_events().as_slice(),
        &[PlatformEvent::Pairing(PairingEvent::FactoryResult(
            FactoryResult::KickedOut {
                out_of_mesh_written: true
            }
        ))]
    );
}

#[test]
fn kick_out_default_name_only_erases() {
    reset();
    FakeFlash::write_slice(0x77000, &[0xAA; 64]);

    execute::<TestProduct>(AdminCommand::KickOut(1));

    assert_eq!(FakeFlash::erase_count(0x77000), 1);
    assert_eq!(
        flash_block(0x77000),
        [0xFF; 16],
        "no credentials are written for a plain erase"
    );
    assert!(rebooted());
    assert_eq!(
        take_events().as_slice(),
        &[PlatformEvent::Pairing(PairingEvent::FactoryResult(
            FactoryResult::KickedOut {
                out_of_mesh_written: false
            }
        ))]
    );
}

// --- mesh pair ---------------------------------------------------------

#[test]
fn mesh_pair_feeds_the_pairing_state_machine() {
    reset();
    crate::mesh::repair::reset_repair_state_for_test();

    execute::<TestProduct>(AdminCommand::MeshPair([
        0x00, 0x0A, 0x0B, 0, 0, 0, 0, 0, 0, 0,
    ]));

    let name = crate::mesh::repair::pair_fsm_view().new_mesh_name;
    assert_eq!(name[0], 0x0A);
    assert_eq!(name[1], 0x0B);
}

// --- administration query responses ------------------------------------

#[test]
fn respond_builds_a_group_answer_with_the_deployed_prologue() {
    reset();
    addressing::set_device_address(0x1234);
    let mut groups = [0u16; MAX_GROUP_COUNT as usize];
    groups[0] = 0x11;
    groups[1] = 0x22;
    groups[2] = 0x33;
    addressing::set_group_addresses(groups);

    let req = request_with_indicator(GET_GROUP1);
    let mut rsp = response_with_indicator(GET_GROUP1);

    assert!(respond_to_request::<TestProduct>(&req, &mut rsp).is_ok());

    assert_eq!(rsp.val[0], LGT_CMD_LIGHT_GRP_RSP1 | RESPONSE_MARKER);
    assert_eq!(rsp.dst, req.src);
    assert_eq!(rsp.src, [0x34, 0x12]);
    assert_eq!(rsp.val[1..3], radio_config().vendor_id.to_le_bytes());
    assert_eq!(&rsp.val[3..6], &[0x11, 0x22, 0x33]);
}

#[test]
fn respond_builds_group2_group3_and_device_answers() {
    reset();
    addressing::set_device_address(0x1234);
    let mac = [0x11, 0x22, 0x33, 0x44, 0x55, 0x66];
    addressing::set_mac_id(mac);
    let mut groups = [0u16; MAX_GROUP_COUNT as usize];
    groups[0] = 0xAABB;
    groups[4] = 0x1122;
    addressing::set_group_addresses(groups);

    let req = request_with_indicator(GET_GROUP2);
    let mut rsp = response_with_indicator(GET_GROUP2);
    assert!(respond_to_request::<TestProduct>(&req, &mut rsp).is_ok());
    assert_eq!(rsp.val[0], LGT_CMD_LIGHT_GRP_RSP2 | RESPONSE_MARKER);
    assert_eq!(&rsp.val[3..5], &[0xBB, 0xAA]);

    let req = request_with_indicator(GET_GROUP3);
    let mut rsp = response_with_indicator(GET_GROUP3);
    assert!(respond_to_request::<TestProduct>(&req, &mut rsp).is_ok());
    assert_eq!(rsp.val[0], LGT_CMD_LIGHT_GRP_RSP3 | RESPONSE_MARKER);
    assert_eq!(&rsp.val[3..5], &[0x22, 0x11]);

    let req = request_with_indicator(GET_DEV_ADDR);
    let mut rsp = response_with_indicator(GET_DEV_ADDR);
    assert!(respond_to_request::<TestProduct>(&req, &mut rsp).is_ok());
    assert_eq!(rsp.val[0], LGT_CMD_DEV_ADDR_RSP | RESPONSE_MARKER);
    assert_eq!(&rsp.val[4..10], &mac);
}

#[test]
fn respond_answers_user_notify() {
    reset();
    addressing::set_device_address(0xABCD);

    let req = request_with_indicator(mesh_protocol::legacy::platform::GET_USER_NOTIFY);
    let mut rsp = response_with_indicator(mesh_protocol::legacy::platform::GET_USER_NOTIFY);

    assert!(respond_to_request::<TestProduct>(&req, &mut rsp).is_ok());

    assert_eq!(rsp.val[0], LGT_CMD_USER_NOTIFY_RSP | RESPONSE_MARKER);
    assert_eq!(&rsp.val[3..5], &[0xCD, 0xAB]);
    for i in 0..8 {
        assert_eq!(rsp.val[5 + i], i as u8);
    }
}

// --- OTA responses -----------------------------------------------------

fn ota_identity(version: u32) -> FirmwareIdentity {
    FirmwareIdentity::new(radio_config().vendor_id, 0, version)
}

#[test]
fn respond_starts_a_mesh_ota_and_reports_the_identity() {
    reset();
    addressing::set_device_address(0x1234);
    let version = 0x1122_3344;
    set_firmware_identity(ota_identity(version));

    let req = request_with_indicator(CMD_START_OTA);
    let mut rsp = response_with_indicator(CMD_START_OTA);

    assert!(respond_to_request::<TestProduct>(&req, &mut rsp).is_ok());

    assert_eq!(rsp.val[0], LGT_CMD_START_OTA_RSP | RESPONSE_MARKER);
    assert_eq!(rsp.dst, req.src);
    assert_eq!(rsp.src, [0x34, 0x12]);
    assert_eq!(rsp.val[1..3], radio_config().vendor_id.to_le_bytes());
    assert_eq!(&rsp.val[3..7], &version.to_le_bytes());
    assert!(
        crate::ota::engine::is_mesh_ota_blocked(),
        "the platform claims the mesh OTA session"
    );
}

#[test]
fn respond_carries_the_ota_data_index() {
    reset();
    addressing::set_device_address(0x5678);
    set_firmware_identity(ota_identity(1));
    let (_, started) = ota::mesh::start_ota::<TestProduct>(firmware_identity(), || true);
    assert!(started);

    let mut req = request_with_indicator(CMD_OTA_DATA);
    req.src = [0xAA, 0xBB];
    req.val[3] = 0x34;
    req.val[4] = 0x12;
    req.val[5] = 0xA5;
    let mut rsp = response_with_indicator(CMD_OTA_DATA);

    assert!(respond_to_request::<TestProduct>(&req, &mut rsp).is_ok());
    assert_eq!(rsp.val[0], LGT_CMD_OTA_DATA_RSP | RESPONSE_MARKER);
    assert_eq!(&rsp.val[1..3], &[0x34, 0x12]);
    assert!(crate::ota::engine::is_mesh_ota_blocked());
}

#[test]
fn respond_carries_the_ota_end_index() {
    reset();
    addressing::set_device_address(0x5678);
    set_firmware_identity(ota_identity(1));
    let (_, started) = ota::mesh::start_ota::<TestProduct>(firmware_identity(), || true);
    assert!(started);

    let mut req = request_with_indicator(CMD_END_OTA);
    req.src = [0xCC, 0xDD];
    req.val[3] = 0xCD;
    req.val[4] = 0xAB;
    let mut rsp = response_with_indicator(CMD_END_OTA);

    assert!(respond_to_request::<TestProduct>(&req, &mut rsp).is_ok());
    assert_eq!(rsp.val[0], LGT_CMD_END_OTA_RSP | RESPONSE_MARKER);
    assert_eq!(&rsp.val[1..3], &[0xCD, 0xAB]);
}

#[test]
fn respond_refuses_an_unknown_opcode_without_touching_the_response() {
    reset();
    let req = request_with_indicator(0xFF);
    let mut rsp = response_with_indicator(0xFF);
    let before = (rsp.sno, rsp.src, rsp.dst, rsp.val);

    assert!(respond_to_request::<TestProduct>(&req, &mut rsp).is_err());

    assert_eq!((rsp.sno, rsp.src, rsp.dst, rsp.val), before);
}

// --- boot and panic frames ---------------------------------------------

fn queued_packet() -> (u16, u8, u8, [u8; 23]) {
    let queue = crate::mesh::queues::MESH_TX_QUEUE.lock();
    assert_eq!(queue.len(), 1);
    let sent = &queue[0];
    let dst = sent.pkt.mesh().dst_adr;
    let retransmit =
        sent.pkt.mesh().internal_par1[mesh_protocol::platform::INTERNAL_PAR_RETRANSMIT_COUNT];
    let ack = sent.pkt.mesh().internal_par1[mesh_protocol::platform::INTERNAL_PAR_SEND_ACK];
    (dst, retransmit, ack, sent.pkt.att_cmd().value.val)
}

#[test]
fn send_power_on_queues_the_boot_broadcast() {
    reset();

    send_power_on();

    let (dst, retransmit, ack, val) = queued_packet();
    assert_eq!(dst, 0xFFFF);
    assert_eq!(retransmit, 3);
    assert_eq!(ack, 0);
    assert_eq!(val[0], LGT_POWER_ON | RESPONSE_MARKER);
}

#[test]
fn panic_chunk_and_end_build_the_same_frames() {
    reset();
    send_panic_chunk(&[1, 2, 3]);

    let (dst, retransmit, ack, val) = queued_packet();
    assert_eq!(dst, 0xFFFF);
    assert_eq!(retransmit, 3);
    assert_eq!(ack, 0);
    assert_eq!(val[0], LGT_PANIC_MSG | RESPONSE_MARKER);
    assert_eq!(&val[3..6], &[1, 2, 3]);

    crate::mesh::queues::reset_for_test();
    send_panic_end();
    let (_, _, _, val) = queued_packet();
    assert_eq!(val[0], LGT_PANIC_MSG | RESPONSE_MARKER);
    assert_eq!(&val[3..13], &[0; 10]);
}
