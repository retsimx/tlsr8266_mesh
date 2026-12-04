//! The platform's own BLE advertising payloads.
//!
//! Both private payloads — the 8-byte manufacturer data in the advertisement and
//! the 29-byte scan response — are built here from the installed
//! [`FirmwareIdentity`], the loaded MAC and the live device address. Nothing in
//! this module is product-specific: a product supplies values, never bytes.
//!
//! The module is deliberately small. [`payloads`] computes the two wire structs,
//! the serialisers lay them out byte for byte, and [`publish`] installs the
//! manufacturer data in the radio's advertisement. The mesh name in the
//! advertisement is owned by the pairing state and is not touched here.
//!
//! [`FirmwareIdentity`]: crate::config::FirmwareIdentity

use mesh_protocol::packet_types::{AdvPrivate, AdvRspPrivate};

use crate::mesh::{addressing, admin};

/// Build both private advertising payloads from the installed identity, the
/// loaded MAC and the current device address.
///
/// `mac_address` is the low four MAC bytes as one little-endian word, which is
/// the wire field the advertisement carries. Before the MAC is loaded it is
/// zero; nothing is transmitted before interrupts are enabled.
pub fn payloads() -> (AdvPrivate, AdvRspPrivate) {
    let identity = admin::firmware_identity();
    let mac = addressing::mac_id();
    let mac_address = u32::from_le_bytes([mac[0], mac[1], mac[2], mac[3]]);

    let private = AdvPrivate {
        manufacture_id: identity.vendor_id,
        mesh_product_uuid: identity.vendor_id,
        mac_address,
    };
    let scan = AdvRspPrivate {
        manufacture_id: identity.vendor_id,
        mesh_product_uuid: identity.vendor_id,
        mac_address,
        product_uuid: identity.product_id,
        status: 0x01,
        device_address: addressing::device_address(),
        rsv: [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15],
    };
    (private, scan)
}

/// Lay the private advertisement payload out as its 8 wire bytes.
///
/// A manual little-endian field copy: no pointer cast and no `unsafe`, so the
/// packed struct never needs a byte view.
pub fn private_bytes(adv: &AdvPrivate) -> [u8; 8] {
    let manufacture_id = adv.manufacture_id.to_le_bytes();
    let mesh_product_uuid = adv.mesh_product_uuid.to_le_bytes();
    let mac_address = adv.mac_address.to_le_bytes();
    [
        manufacture_id[0],
        manufacture_id[1],
        mesh_product_uuid[0],
        mesh_product_uuid[1],
        mac_address[0],
        mac_address[1],
        mac_address[2],
        mac_address[3],
    ]
}

/// Lay the scan-response payload out as its 29 wire bytes.
///
/// Same manual field copy as [`private_bytes`]: the status byte sits between two
/// little-endian words, so the layout is written out explicitly.
pub fn scan_response_bytes(rsp: &AdvRspPrivate) -> [u8; 29] {
    let manufacture_id = rsp.manufacture_id.to_le_bytes();
    let mesh_product_uuid = rsp.mesh_product_uuid.to_le_bytes();
    let mac_address = rsp.mac_address.to_le_bytes();
    let product_uuid = rsp.product_uuid.to_le_bytes();
    let device_address = rsp.device_address.to_le_bytes();

    let mut out = [0u8; 29];
    out[0..2].copy_from_slice(&manufacture_id);
    out[2..4].copy_from_slice(&mesh_product_uuid);
    out[4..8].copy_from_slice(&mac_address);
    out[8..10].copy_from_slice(&product_uuid);
    out[10] = rsp.status;
    out[11..13].copy_from_slice(&device_address);
    out[13..29].copy_from_slice(&rsp.rsv);
    out
}

/// Install the current manufacturer data in the radio's advertisement.
///
/// Only the manufacturer bytes are published: the mesh name belongs to the
/// pairing state, which republishes it on every key update.
pub fn publish() {
    let (private, _) = payloads();
    tlsr8266_radio::publish_manufacturer_data(&private_bytes(&private));
}

#[cfg(test)]
#[coverage(off)]
mod tests {
    use super::*;

    use std::sync::Mutex;

    use crate::config::FirmwareIdentity;

    /// The platform statics are process-wide; serialise the tests that seed
    /// them.
    static ADVERTISING_SERIAL: Mutex<()> = Mutex::new(());

    fn serial() -> std::sync::MutexGuard<'static, ()> {
        ADVERTISING_SERIAL
            .lock()
            .unwrap_or_else(|error| error.into_inner())
    }

    const LAMP_MAC: [u8; 6] = [0x11, 0x22, 0x33, 0x44, 0x55, 0x66];

    /// The MAC the second product's regression test loads.
    const SECOND_IDENTITY_TEST_MAC: [u8; 6] = [0xB1, 0xB2, 0xB3, 0xB4, 0xB5, 0xB6];

    /// The lamp product's identity: vendor `0x0211`, product `0x0002`.
    const LAMP_IDENTITY: FirmwareIdentity = FirmwareIdentity {
        vendor_id: 0x0211,
        product_id: 0x0002,
        firmware_version: 0,
        manufacturer: "Telink",
        model: "tLight",
        name: b"Telink tLight",
    };

    /// The second product's identity: vendor `0x02A5`, product `0x0001`.
    const SECOND_IDENTITY: FirmwareIdentity = FirmwareIdentity {
        vendor_id: 0x02A5,
        product_id: 0x0001,
        firmware_version: 0,
        manufacturer: "Fixture Devices",
        model: "FS-1",
        name: b"Fixture Switch",
    };

    /// Prior process-wide state, restored when the guard drops.
    struct Seeded {
        identity: FirmwareIdentity,
        mac: [u8; 6],
        address: u16,
    }

    /// Seed the identity, MAC and device address for one test, restoring the
    /// previous values on drop.
    fn seed(identity: FirmwareIdentity, mac: [u8; 6], address: u16) -> Seeded {
        let previous = Seeded {
            identity: admin::firmware_identity(),
            mac: addressing::mac_id(),
            address: addressing::device_address(),
        };
        admin::set_firmware_identity(identity);
        addressing::set_mac_id(mac);
        addressing::set_device_address(address);
        previous
    }

    impl Drop for Seeded {
        fn drop(&mut self) {
            admin::set_firmware_identity(self.identity);
            addressing::set_mac_id(self.mac);
            addressing::set_device_address(self.address);
        }
    }

    #[test]
    fn lamp_payloads_match_the_unchanged_wire_bytes() {
        let _serial = serial();
        let _seeded = seed(LAMP_IDENTITY, LAMP_MAC, 0x001f);

        let (private, scan) = payloads();

        assert_eq!(
            private_bytes(&private),
            [0x11, 0x02, 0x11, 0x02, 0x11, 0x22, 0x33, 0x44],
            "manufacturer data: vendor id twice, then the MAC prefix"
        );

        let mut expected = [0u8; 29];
        expected[0..2].copy_from_slice(&[0x11, 0x02]);
        expected[2..4].copy_from_slice(&[0x11, 0x02]);
        expected[4..8].copy_from_slice(&[0x11, 0x22, 0x33, 0x44]);
        expected[8..10].copy_from_slice(&[0x02, 0x00]);
        expected[10] = 0x01;
        expected[11..13].copy_from_slice(&[0x1f, 0x00]);
        for (i, byte) in expected[13..].iter_mut().enumerate() {
            *byte = i as u8;
        }
        assert_eq!(
            scan_response_bytes(&scan),
            expected,
            "scan response: product uuid 00 02, live address, reserved 0x00..=0x0f"
        );

        assert_eq!(
            scan_response_bytes(&scan)[13..],
            [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15],
            "the reserved block is the fixed ascending sequence"
        );
    }

    #[test]
    fn second_product_payloads_carry_its_own_vendor_and_product() {
        let _serial = serial();
        let _seeded = seed(
            SECOND_IDENTITY,
            [0xA1, 0xA2, 0xA3, 0xA4, 0xA5, 0xA6],
            0x0042,
        );

        let (private, scan) = payloads();

        assert_eq!(
            private_bytes(&private),
            [0xA5, 0x02, 0xA5, 0x02, 0xA1, 0xA2, 0xA3, 0xA4],
            "the vendor id is the product's own; the MAC prefix is not zero"
        );
        assert_eq!(
            scan_response_bytes(&scan)[8..10],
            [0x01, 0x00],
            "the product UUID is the product's own"
        );
        assert_eq!(scan_response_bytes(&scan)[11..13], [0x42, 0x00]);
    }

    #[test]
    fn scan_response_follows_the_live_device_address() {
        let _serial = serial();
        let _seeded = seed(LAMP_IDENTITY, LAMP_MAC, 0x001f);

        let (_, scan) = payloads();
        assert_eq!(scan_response_bytes(&scan)[11..13], [0x1f, 0x00]);

        addressing::set_device_address(0x5678);
        let (_, scan) = payloads();
        assert_eq!(
            scan_response_bytes(&scan)[11..13],
            [0x78, 0x56],
            "the address is read per payload build, not cached"
        );
        assert_eq!(
            scan_response_bytes(&scan)[8..10],
            [0x02, 0x00],
            "only the address moves"
        );
    }

    /// Regression: on the pre-platform code the second product advertised MAC 0
    /// and product UUID `0x1234` because it never installed the radio statics.
    #[test]
    fn fixture_identity_advertises_its_mac_and_product_id() {
        let _serial = serial();
        let _seeded = seed(SECOND_IDENTITY, SECOND_IDENTITY_TEST_MAC, 0x0010);

        let (private, scan) = payloads();
        let manufacturer = private_bytes(&private);

        assert_eq!(
            &manufacturer[4..8],
            &SECOND_IDENTITY_TEST_MAC[..4],
            "the manufacturer data carries the loaded MAC prefix"
        );
        assert_ne!(
            manufacturer,
            [0xA5, 0x02, 0xA5, 0x02, 0, 0, 0, 0],
            "the MAC must not be left at zero"
        );
        assert_eq!(
            scan_response_bytes(&scan)[8..10],
            [0x01, 0x00],
            "the scan response product uuid is the fixture's own"
        );
        assert_ne!(
            scan_response_bytes(&scan)[8..10],
            [0x34, 0x12],
            "the radio's old fixed product uuid must not come back"
        );
    }

    #[test]
    fn publish_installs_the_manufacturer_bytes_in_the_advertisement() {
        let _serial = serial();
        let _seeded = seed(LAMP_IDENTITY, LAMP_MAC, 0x001f);

        // Blank the process-wide advertisement packet so the assertion sees only
        // what `publish` writes.
        {
            let mut pkt = tlsr8266_radio::rf::drv_8266::PKT_ADV.lock();
            pkt.head_mut().dma_len = 0;
            pkt.head_mut().rf_len = 0;
            pkt.adv_ind_module_mut().data.fill(0);
        }

        publish();

        {
            let pkt = tlsr8266_radio::rf::drv_8266::PKT_ADV.lock();
            let data = &pkt.adv_ind_module().data;
            assert_eq!(data[0], 9, "AD length: type byte plus 8 data bytes");
            assert_eq!(data[1], 0xFF, "manufacturer-specific data type");
            assert_eq!(
                &data[2..10],
                &[0x11, 0x02, 0x11, 0x02, 0x11, 0x22, 0x33, 0x44],
                "the installed advertisement carries the serialised primary payload"
            );
        }

        // Leave the process-wide packet blank for the next test.
        let mut pkt = tlsr8266_radio::rf::drv_8266::PKT_ADV.lock();
        pkt.head_mut().dma_len = 0;
        pkt.head_mut().rf_len = 0;
        pkt.adv_ind_module_mut().data.fill(0);
    }
}
