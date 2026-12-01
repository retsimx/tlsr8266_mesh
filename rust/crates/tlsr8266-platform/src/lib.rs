#![feature(coverage_attribute)]
#![cfg_attr(target_os = "none", no_std)]

pub mod api;
pub mod coex;
pub mod config;
pub mod gatt;
pub mod mesh;
pub mod ota;
pub mod tasks;
pub mod uart;
pub mod window;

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

/// Install `cfg` as the active radio configuration and seed the GATT identity
/// buffers (device name, manufacturer name, firmware version) and the default
/// mesh credentials from it.
///
/// The radio owns the configuration; the platform owns the credential buffers
/// it seeds, so the firmware installs a configuration through this function.
/// Call it before the radio starts advertising.
pub fn set_radio_config(cfg: tlsr8266_radio::RadioConfig) {
    tlsr8266_radio::set_radio_config(cfg);
    gatt::seed_identity(&cfg);
    mesh::security::seed_pair_config(&cfg);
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
    let cfg = tlsr8266_radio::radio_config();
    gatt::seed_identity(&cfg);
    mesh::security::seed_pair_config(&cfg);
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mesh::security::pair_config_defaults;

    /// The configuration seeds the default-credential buffers the platform
    /// owns: zero padded, clamped to the 16-byte block, the LTK verbatim.
    #[test]
    fn set_radio_config_seeds_all_four_pair_credential_buffers() {
        let mut cfg = tlsr8266_radio::radio_config();
        cfg.default_mesh_name = "mesh";
        cfg.default_mesh_pwd = "pw";
        cfg.default_mesh_pwd_encode_sk = "0123456789ABCDEFGHIJ";
        cfg.default_mesh_ltk = [0x5A; 16];
        set_radio_config(cfg);

        let (name, pwd, ltk) = pair_config_defaults();
        let sk = mesh::security::pair_config_encode_key();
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
    }
}
