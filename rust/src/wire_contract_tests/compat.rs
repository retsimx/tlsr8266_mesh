//! F-3 compatibility fixtures for firmware-owned flash, advertising and SRAM contracts.

mod compat_fixture {
    include!(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../tests/fixtures/rust_parser.rs"
    ));
}

use crate::product::LightProduct;
use compat_fixture::Parser;
use mesh_protocol::crc::crc16;
use tlsr8266_hal::drivers::flash::fake_flash::FakeFlash;
use tlsr8266_platform::advertising::{payloads, private_bytes, scan_response_bytes};
use tlsr8266_platform::gatt::PlatformGatt;
use tlsr8266_platform::mesh::addressing::{device_address, mac_id, set_device_address, set_mac_id};
use tlsr8266_platform::mesh::admin::{firmware_identity, set_firmware_identity};
use tlsr8266_radio::{AttrRole, AttrUuid};

#[test]
fn gatt_fixture_rows_match_the_compiled_profile() {
    // The fixture is the *declared* wire contract for the 28 deployed handles,
    // yet nothing compared it to the compiled profile: editing a production
    // UUID, length or value, or editing a fixture row, left every suite green
    // (epic #111 audit, F-3 / #114). This pins the fields that have one
    // unambiguous meaning per row against the composed platform profile.
    let source = include_str!("../../../tests/fixtures/gatt_compat.txt");
    let mut p = Parser::parse(source).unwrap();
    let profile = PlatformGatt::<LightProduct>::legacy_profile();
    assert!(
        profile.product.is_empty(),
        "the current product appends no characteristic"
    );

    for handle in 1..=28u8 {
        let prefix = format!("gatt.row.{handle:02}");
        let uuid = p.bytes(&format!("{prefix}.uuid")).unwrap();
        let default_len = p.u8(&format!("{prefix}.default_len")).unwrap();
        let max_len = p.u8(&format!("{prefix}.max_len")).unwrap();
        let span = p.u8(&format!("{prefix}.span")).unwrap();

        let attr = profile
            .get(handle as u16)
            .unwrap_or_else(|| panic!("handle {handle} is missing from the compiled profile"));

        let expected_uuid = match attr.uuid {
            AttrUuid::Uuid16(value) => value.to_le_bytes().to_vec(),
            AttrUuid::Uuid128(bytes) => bytes.to_vec(),
        };
        assert_eq!(
            uuid, expected_uuid,
            "handle {handle}: fixture uuid drifted from the compiled profile"
        );
        assert_eq!(
            default_len, attr.len,
            "handle {handle}: fixture default_len drifted from the compiled profile"
        );
        assert_eq!(
            max_len, attr.max_len,
            "handle {handle}: fixture max_len drifted from the compiled profile"
        );

        // `span` has no single meaning in this fixture (rows 01/07 hold the
        // service end handle, row 16 holds the handle count), and the runtime
        // profile stores no span at all, so only its presence is asserted here.
        let is_service = matches!(attr.role, AttrRole::PrimaryService { .. });
        assert_eq!(
            span != 0,
            is_service,
            "handle {handle}: a service declaration and only a service declaration takes a span"
        );
    }

    // Foreign-characteristic check for a supplied part of the contract.
    assert_eq!(p.u8("gatt.att.mtu").unwrap(), 23);

    // The deployed services end where the fixture says they do, so a discovery
    // response's group rows stay pinned.
    let group_end = |handle: u16| match profile.get(handle).map(|attr| attr.role) {
        Some(AttrRole::PrimaryService { end_handle }) => end_handle,
        other => panic!("handle {handle} is not a service declaration: {other:?}"),
    };
    assert_eq!(group_end(1), 6, "GAP service ends at handle 6");
    assert_eq!(
        group_end(7),
        9,
        "Device Information service ends at handle 9"
    );
    assert_eq!(group_end(16), 28, "Telink SPP service ends at handle 28");
}

#[test]
fn gatt_table_metadata_and_rows_match_fixture() {
    let source = include_str!("../../../tests/fixtures/gatt_compat.txt");
    let mut p = Parser::parse(source).unwrap();

    assert_eq!(p.u8("gatt.table.count").unwrap(), 29);
    assert_eq!(p.u8("gatt.table.max_valid_handle").unwrap(), 28);
    assert_eq!(p.u8("gatt.att.mtu").unwrap(), 23);

    let mut span_sum = 0u32;
    for handle in 0..=28u8 {
        let prefix = format!("gatt.row.{handle:02}");
        let span = p.u8(&format!("{prefix}.span")).unwrap();
        let uuid_len = p.u8(&format!("{prefix}.uuid_len")).unwrap();
        let uuid = p.bytes(&format!("{prefix}.uuid")).unwrap();
        let default_len = p.u8(&format!("{prefix}.default_len")).unwrap();
        let max_len = p.u8(&format!("{prefix}.max_len")).unwrap();
        let behavior = p.str(&format!("{prefix}.behavior")).unwrap();

        if handle == 0 {
            assert_eq!(span, 28);
            assert_eq!(uuid_len, 0);
            assert!(uuid.is_empty());
            assert_eq!(behavior, "sentinel");
        } else {
            assert!(uuid_len == 2 || uuid_len == 16);
            assert_eq!(uuid.len(), uuid_len as usize);
            assert!(!behavior.is_empty());
        }

        if handle == 9 {
            assert_eq!(
                p.str(&format!("{prefix}.value")).unwrap(),
                "build_version_u32_le"
            );
        } else {
            let value = p.bytes(&format!("{prefix}.value")).unwrap();
            assert_eq!(value.len(), default_len as usize);
        }

        assert!(max_len >= default_len);
        span_sum += span as u32;
    }

    assert_eq!(span_sum, 28 + 6 + 9 + 13);
}

#[test]
fn ota_flash_regions_advertising_and_sram_match_fixture() {
    let source = include_str!("../../../tests/fixtures/ota_flash_adv_compat.txt");
    let mut p = Parser::parse(source).unwrap();

    let sector_size = p.u32("flash.sector_size").unwrap();
    let total_size = p.u32("flash.total_size").unwrap();
    let region_count = p.u8("flash.region_count").unwrap();
    let reset_last = p.u32("flash.reset_erase_last_addr").unwrap();
    assert_eq!(sector_size, 0x1000);
    assert_eq!(total_size, 0x80000);
    assert_eq!(region_count, 14);
    assert_eq!(reset_last, 0x7a000);

    let mut cursor = 0u32;
    let mut total_sectors = 0u32;
    let mut special_regions: Vec<(String, u32)> = Vec::new();
    for index in 0..14u8 {
        let prefix = format!("flash.region.{index:02}");
        let name = p.str(&format!("{prefix}.name")).unwrap().to_owned();
        let start = p.u32(&format!("{prefix}.start")).unwrap();
        let end = p.u32(&format!("{prefix}.end")).unwrap();
        let sectors = p.u32(&format!("{prefix}.sectors")).unwrap();
        let owner = p.str(&format!("{prefix}.owner")).unwrap().to_owned();
        let policy = p.str(&format!("{prefix}.reset_policy")).unwrap().to_owned();

        assert_eq!(start, cursor, "FlashMap gap or overlap at region {name}");
        assert_eq!(start % sector_size, 0);
        assert_eq!(end % sector_size, 0);
        assert_eq!((end - start) / sector_size, sectors);
        assert_eq!((end - start), sectors * sector_size);
        assert!(!owner.is_empty());
        assert!(!policy.is_empty());
        cursor = end;
        total_sectors += sectors;

        if policy == "special" {
            special_regions.push((name, start));
        }
    }
    assert_eq!(cursor, total_size);
    assert_eq!(total_sectors, total_size / sector_size);

    // `special` means ordinary factory reset does not erase the sector. Exactly
    // two regions are special — the OTA staging area and the reset-count
    // sector — so a third region marked `special` (a sector whose erase someone
    // wanted to skip) fails this contract instead of passing silently, and the
    // reset-count region's start is the pinned erase-last address. The
    // behaviour key still says the sector is erased last, exactly once.
    assert_eq!(
        special_regions,
        vec![
            ("ota_staging".to_owned(), 0x40000),
            ("reset_count".to_owned(), reset_last),
        ]
    );
    assert!(p.bool("factory_reset.reset_count_erased_last").unwrap());

    assert_eq!(p.u32("ota.flash_adr_ota_ready_flag").unwrap(), 0x3f000);
    assert_eq!(p.u8("ota.flash_ota_ready_flag").unwrap(), 0xa5);
    assert_eq!(p.u32("ota.flash_adr_light_new_fw").unwrap(), 0x40000);
    assert_eq!(p.u8("ota.timeout_default_s").unwrap(), 30);
    assert_eq!(p.u8("ota.timeout_post_finish_s").unwrap(), 4);
    assert_eq!(p.u8("ota.packet_window.staging_slots").unwrap(), 16);
    assert_eq!(p.u8("ota.packet_window.packet_size").unwrap(), 48);
    assert_eq!(p.u16("ota.packet_window.window_bytes").unwrap(), 768);

    let mac = p.bytes("advertising.canonical.mac").unwrap();
    let mac_prefix = p.bytes("advertising.canonical.mac_prefix").unwrap();
    let dev_addr = p.bytes("advertising.canonical.dev_addr").unwrap();
    let build_version = p.bytes("advertising.canonical.build_version").unwrap();
    assert_eq!(mac, [0x11, 0x22, 0x33, 0x44, 0x55, 0x66]);
    assert_eq!(mac_prefix, [0x11, 0x22, 0x33, 0x44]);
    assert_eq!(dev_addr, [0x1f, 0x00]);
    assert_eq!(build_version, [0x78, 0x56, 0x34, 0x12]);

    // The advertisement and scan response are built by the platform from the
    // installed identity, the loaded MAC and the live device address. Seeding
    // the shipped lamp identity means this pins exactly what the image
    // advertises: the fixture bytes below are the lamp's wire contract.
    assert_eq!(
        crate::app::FIRMWARE_IDENTITY.vendor_id,
        0x0211,
        "the lamp's manufacturer id is the fixture's"
    );
    assert_eq!(
        crate::app::FIRMWARE_IDENTITY.product_id,
        0x0002,
        "the lamp's scan-response product uuid is the fixture's 00 02"
    );

    let previous_identity = firmware_identity();
    let previous_mac = mac_id();
    let previous_address = device_address();
    let lamp_mac = [0x11, 0x22, 0x33, 0x44, 0x55, 0x66];
    set_firmware_identity(crate::app::FIRMWARE_IDENTITY);
    set_mac_id(lamp_mac);
    set_device_address(0x001f);

    let (private, scan_rsp) = payloads();
    assert_eq!(
        private_bytes(&private).as_slice(),
        p.bytes("advertising.private.bytes").unwrap().as_slice()
    );
    assert_eq!(
        scan_response_bytes(&scan_rsp).as_slice(),
        p.bytes("advertising.scan_rsp.private_bytes")
            .unwrap()
            .as_slice()
    );

    set_firmware_identity(previous_identity);
    set_mac_id(previous_mac);
    set_device_address(previous_address);

    assert_eq!(
        p.bytes("advertising.init_flags").unwrap(),
        [0x02, 0x01, 0x05]
    );
    assert_eq!(
        p.bytes("advertising.out_of_mesh.primary_tlv")
            .unwrap()
            .len(),
        26
    );
    assert_eq!(
        p.bytes("advertising.in_mesh.primary_tlv").unwrap().len(),
        23
    );

    assert_eq!(p.u32("sram.ident.mac_addr").unwrap(), 0x808004);
    assert_eq!(p.u32("sram.ident.version_addr").unwrap(), 0x808008);
    assert_eq!(p.u32("sram.ident.crc_addr").unwrap(), 0x80800c);
    let golden = p.bytes("sram.ident.golden_crc_input").unwrap();
    assert_eq!(crc16(&golden), p.u16("sram.ident.golden_crc").unwrap());
}

#[test]
fn factory_reset_erases_exact_sectors_with_reset_count_last() {
    FakeFlash::reset();
    tlsr8266_platform::flash::erase_config_sectors();

    let expected = [
        0x77000, 0x78000, 0x79000, 0x7b000, 0x7c000, 0x7d000, 0x7e000, 0x7f000, 0x7a000,
    ];
    assert_eq!(FakeFlash::erase_history(), expected);

    for addr in expected {
        assert_eq!(FakeFlash::erase_count(addr), 1);
    }
    assert_eq!(FakeFlash::erase_count(0x76000), 0);
    assert_eq!(FakeFlash::erase_count(0x40000), 0);

    let reset_last = *FakeFlash::erase_history().last().unwrap();
    assert_eq!(reset_last, 0x7a000);
}

#[test]
fn domain_fixtures_have_closed_world_key_counts_and_no_implementation_symbols() {
    const FILES: [&str; 3] = [
        include_str!("../../../tests/fixtures/gatt_compat.txt"),
        include_str!("../../../tests/fixtures/mesh_uart_compat.txt"),
        include_str!("../../../tests/fixtures/ota_flash_adv_compat.txt"),
    ];
    const COUNTS: [usize; 3] = [269, 107, 161];

    for (source, expected_count) in FILES.iter().zip(COUNTS.iter()) {
        let p = Parser::parse(source).unwrap();
        // The pinned key count *is* the closed-world guard: adding or removing a
        // fixture key changes it and fails here, forcing whoever did it to look.
        // An earlier revision also called `p.consume_all()` and asserted
        // `p.unconsumed_keys().is_empty()`, which could never fail — it marked
        // every key consumed first, and it parsed its own fresh `Parser` so it
        // had no relationship to what the real tests read.
        assert_eq!(p.key_count(), *expected_count);

        for forbidden in [
            "rf_link_",
            "crate::",
            "PacketAtt",
            "MeshNodeSt",
            "C-table",
            "callback",
        ] {
            assert!(
                !source.contains(forbidden),
                "fixture leaked implementation symbol `{forbidden}`"
            );
        }
    }
}
