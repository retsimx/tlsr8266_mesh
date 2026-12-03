#![feature(coverage_attribute)]
#![cfg_attr(target_os = "none", no_std)]

pub mod api;
pub mod coex;
pub mod config;
pub mod diagnostics;
pub mod factory_reset;
pub mod flash;
pub mod gatt;
pub mod log;
pub mod mesh;
pub mod ota;
#[cfg(any(target_os = "none", test))]
pub mod panic;
pub mod runtime;
pub mod tasks;
pub mod uart;
pub mod window;

#[cfg(test)]
mod test_product;

pub use tlsr8266_radio::{
    AttError, CompiledAttr, GattBackend, GattReadOutcome, GattReadRequest, GattServer,
    GattWriteOutcome, GattWriteRequest, ProfileView,
};

pub use mesh::pairing::{
    apply_new_mesh_credentials, is_mesh_pair_enabled, pair_credentials_snapshot,
    set_mesh_pair_enabled, PairStateData,
};
#[cfg(not(target_os = "none"))]
pub use mesh::pairing::{reset_pairing_state_for_test, set_pair_credentials};
pub use mesh::security::{
    current_access_code, is_paired_login, is_security_enabled, pair_setting_flag,
    set_pair_setting_flag, set_paired_login, set_security_enabled,
    switch_to_default_mesh_credentials, PairAuthState,
};
#[cfg(not(target_os = "none"))]
pub use mesh::security::{reset_security_state_for_test, set_pair_config_mesh_credentials};

/// Install the firmware identity and `radio` configuration and seed the buffers
/// the platform owns from them.
///
/// The radio owns its configuration; the platform owns the credential and GATT
/// identity buffers. The GATT identity (device name, firmware revision and the
/// mesh network name it serves as the manufacturer value) is seeded from
/// `identity` plus `radio`, the default mesh credentials from `radio`, and the
/// identity is remembered for the mesh OTA start answer. Call it before the
/// radio starts advertising.
pub fn install_config(
    identity: crate::config::FirmwareIdentity,
    radio: tlsr8266_radio::RadioConfig,
) {
    tlsr8266_radio::set_radio_config(radio);
    gatt::seed_identity(&identity, &radio);
    mesh::security::seed_pair_config(&radio);
    mesh::admin::set_firmware_identity(identity);
}

/// Publish the retained MAC/version/CRC identification record.
///
/// The platform owns the record's contents: the MAC the addressing module loaded
/// from the identity sector and the build version of the installed
/// [`crate::config::FirmwareIdentity`]. Call it once after the MAC is retrieved,
/// before the radio starts advertising. The offset and CRC contract lives in
/// [`tlsr8266_hal::mcu::ident`].
pub fn publish_device_ident() {
    let mac = mesh::addressing::mac_id();
    let mut ident = [0u8; 8];
    ident[..4].copy_from_slice(&mac[..4]);
    ident[4..].copy_from_slice(
        &mesh::admin::firmware_identity()
            .firmware_version
            .to_le_bytes(),
    );
    tlsr8266_hal::mcu::ident::write_device_ident(&ident);
}

/// Restore every radio and platform static a host test can reach to its
/// power-on value, and re-seed the default credentials from the factory
/// configuration.
#[cfg(not(target_os = "none"))]
pub fn reset_radio_state_for_test() {
    tlsr8266_radio::reset_radio_state_for_test();
    mesh::pairing::reset_pairing_state_for_test();
    mesh::repair::reset_repair_state_for_test();
    mesh::security::reset_security_state_for_test();
    let radio = tlsr8266_radio::radio_config();
    gatt::seed_identity(&mesh::admin::firmware_identity(), &radio);
    mesh::security::seed_pair_config(&radio);
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mesh::security::pair_config_defaults;

    /// The configuration seeds the default-credential buffers the platform
    /// owns: zero padded, clamped to the 16-byte block, the LTK verbatim. The
    /// same call installs the firmware identity the OTA answer reports.
    #[test]
    fn install_config_seeds_all_four_pair_credential_buffers_and_the_identity() {
        let mut cfg = tlsr8266_radio::radio_config();
        cfg.default_mesh_name = "mesh";
        cfg.default_mesh_pwd = "pw";
        cfg.default_mesh_pwd_encode_sk = "0123456789ABCDEFGHIJ";
        cfg.default_mesh_ltk = [0x5A; 16];
        let identity = crate::config::FirmwareIdentity::new(0x0211, 0, 3543);
        install_config(identity, cfg);

        let (name, pwd, ltk) = pair_config_defaults();
        let sk = mesh::security::pair_config_encode_key();
        let installed = mesh::admin::firmware_identity();
        reset_radio_state_for_test();

        let mut expected_name = [0u8; 16];
        expected_name[..4].copy_from_slice(b"mesh");
        let mut expected_pwd = [0u8; 16];
        expected_pwd[..2].copy_from_slice(b"pw");

        assert_eq!(name, expected_name, "mesh name must be zero padded");
        assert_eq!(pwd, expected_pwd, "mesh password must be zero padded");
        assert_eq!(
            sk, *b"0123456789ABCDEF",
            "pwd encode sk must be clamped to the block"
        );
        assert_eq!(ltk, [0x5A; 16], "mesh ltk must be copied verbatim");
        assert_eq!(
            installed, identity,
            "install_config remembers the identity for the OTA answer"
        );
    }

    /// The retained record carries the loaded MAC, the installed build version
    /// and the CRC over exactly those eight bytes.
    #[test]
    fn publish_device_ident_stamps_the_mac_and_the_installed_version() {
        use tlsr8266_radio::host_mmio::FakeMmio;

        FakeMmio::reset();
        mesh::addressing::reset_for_test();
        mesh::admin::set_firmware_identity(crate::config::FirmwareIdentity::new(
            0x0211,
            0,
            0x1234_5678,
        ));
        mesh::addressing::set_mac_id([0x11, 0x22, 0x33, 0x44, 0x55, 0x66]);

        publish_device_ident();

        assert_eq!(
            FakeMmio::reg32(tlsr8266_hal::mcu::ident::DEVICE_IDENT_MAC),
            0x4433_2211,
            "the MAC word is the first four MAC bytes, little-endian"
        );
        assert_eq!(
            FakeMmio::reg32(tlsr8266_hal::mcu::ident::DEVICE_IDENT_VERSION),
            0x1234_5678,
            "the version word is the installed firmware version"
        );
        assert_eq!(
            FakeMmio::reg16(tlsr8266_hal::mcu::ident::DEVICE_IDENT_CRC),
            0x7819,
            "the CRC covers the eight identity bytes (the pinned golden record)"
        );

        mesh::admin::set_firmware_identity(crate::config::FirmwareIdentity::default());
    }
}
