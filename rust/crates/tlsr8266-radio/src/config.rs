//! Board and product configuration consumed by the BLE application layer.
//!
//! `RadioConfig` is the single configuration seam the SDK uses. It removes the
//! upward dependency on the crate-root configuration and version modules, which
//! is what lets the radio layer be extracted into its own crate (C-10).
//!
//! It carries the radio's own view: the vendor id written into the advertising
//! payloads and the default mesh credentials. The build version and every flash
//! address belong to the platform, which composes the firmware identity and
//! reads the sectors from its flash map.
//!
//! Production builds the struct once in `app.rs` from the crate-root `config`
//! module and installs it with `tlsr8266_platform::install_config` before the
//! radio is started. There is no factory default in the shipped firmware: the
//! slot's compile-time initialiser carries no identity at all, so a build that
//! forgot to inject cannot quietly advertise someone else's mesh. Host tests
//! install the explicit fixture below through the same `set_radio_config` seam.

use tlsr8266_hal::common::sync::CriticalSectionMutex;

use crate::rf::drv_8266::apply_vendor_id;

/// Board and product configuration read by the BLE application layer.
///
/// String fields are copied into fixed-size pairing/vendor buffers by
/// [`set_radio_config`], which zero-pads and clamps them, so no field may be
/// assumed to fit without clamping.
#[derive(Copy, Clone)]
pub struct RadioConfig {
    /// Vendor id written into both private advertising payloads.
    pub vendor_id: u16,
    /// Mesh network name seeded into the pairing config; clamped to 16 bytes.
    pub default_mesh_name: &'static str,
    /// Mesh network password seeded into the pairing config; clamped to 16 bytes.
    pub default_mesh_pwd: &'static str,
    /// Password-encoding session key; clamped to 16 bytes.
    pub default_mesh_pwd_encode_sk: &'static str,
    /// Mesh long-term key seeded into the pairing config.
    pub default_mesh_ltk: [u8; 16],
    /// Network name advertised while the device is out of a mesh.
    pub out_of_mesh_name: &'static str,
    /// Magic byte marking a valid pairing record in flash.
    pub pair_valid_flag: u8,
}

/// The configuration slot's compile-time initialiser: no identity at all.
///
/// Only [`set_radio_config`] ever installs a real configuration, and production
/// does so in `main_task` through `tlsr8266_platform::install_config` before the
/// radio starts. Host tests inject [`TEST_CONFIG`] the same way.
const UNCONFIGURED: RadioConfig = RadioConfig {
    vendor_id: 0,
    default_mesh_name: "",
    default_mesh_pwd: "",
    default_mesh_pwd_encode_sk: "",
    default_mesh_ltk: [0; 16],
    out_of_mesh_name: "",
    pair_valid_flag: 0,
};

/// The factory configuration host tests install through [`set_radio_config`].
///
/// Gated on `not(target_os = "none")` rather than `cfg(test)`: the platform and
/// product host tests reach it through
/// `tlsr8266_radio::reset_radio_state_for_test`, and they link the radio crate
/// as a plain dependency (no `cfg(test)`).
#[cfg(not(target_os = "none"))]
pub(crate) const TEST_CONFIG: RadioConfig = RadioConfig {
    vendor_id: 0x0211,
    default_mesh_name: "out_of_mesh",
    default_mesh_pwd: "123",
    default_mesh_pwd_encode_sk: "0123456789ABCDEF",
    default_mesh_ltk: [
        0xc0, 0xc1, 0xc2, 0xc3, 0xc4, 0xc5, 0xc6, 0xc7, 0xd8, 0xd9, 0xda, 0xdb, 0xdc, 0xdd, 0xde,
        0xdf,
    ],
    out_of_mesh_name: "out_of_mesh",
    pair_valid_flag: 0xFA,
};

static RADIO_CONFIG: CriticalSectionMutex<RadioConfig> = CriticalSectionMutex::new(UNCONFIGURED);

/// Copy the active configuration out of the lock and release it immediately.
///
/// `RadioConfig` is `Copy`, so callers get a self-contained snapshot; no
/// interrupt-masking lock is ever held across I/O.
pub fn radio_config() -> RadioConfig {
    *RADIO_CONFIG.lock()
}

/// Install `cfg` as the active configuration.
///
/// Also pushes the vendor id into both private advertising payloads. Call this
/// before the radio starts advertising. The firmware installs a configuration
/// through `tlsr8266_platform::install_config`, which also seeds the GATT
/// identity buffers and the default mesh credentials the platform owns.
pub fn set_radio_config(cfg: RadioConfig) {
    *RADIO_CONFIG.lock() = cfg;
    apply_vendor_id(cfg.vendor_id);
}

#[cfg(test)]
mod tests {
    use super::*;

    use crate::rf::drv_8266::{ADV_PRI_DATA, ADV_RSP_PRI_DATA};

    /// Install the explicit host-test fixture and leave it active.
    fn install_test_config() {
        set_radio_config(TEST_CONFIG);
    }

    #[test]
    fn installed_test_config_matches_the_factory_values() {
        install_test_config();
        let cfg = radio_config();

        assert_eq!(cfg.vendor_id, 0x0211);
        assert_eq!(cfg.default_mesh_name, "out_of_mesh");
        assert_eq!(cfg.default_mesh_pwd, "123");
        assert_eq!(cfg.default_mesh_pwd_encode_sk, "0123456789ABCDEF");
        assert_eq!(
            cfg.default_mesh_ltk,
            [
                0xc0, 0xc1, 0xc2, 0xc3, 0xc4, 0xc5, 0xc6, 0xc7, 0xd8, 0xd9, 0xda, 0xdb, 0xdc, 0xdd,
                0xde, 0xdf,
            ]
        );
        assert_eq!(cfg.out_of_mesh_name, "out_of_mesh");
        assert_eq!(cfg.pair_valid_flag, 0xFA);
    }

    /// The module-level initialiser must not carry a shippable identity:
    /// nothing installs it in production, so it is the one value a build that
    /// forgot to inject would expose.
    #[test]
    fn the_unconfigured_slot_carries_no_identity() {
        assert_eq!(UNCONFIGURED.vendor_id, 0);
        assert!(UNCONFIGURED.default_mesh_name.is_empty());
        assert!(UNCONFIGURED.default_mesh_pwd.is_empty());
        assert!(UNCONFIGURED.default_mesh_pwd_encode_sk.is_empty());
        assert_eq!(UNCONFIGURED.default_mesh_ltk, [0; 16]);
        assert!(UNCONFIGURED.out_of_mesh_name.is_empty());
        assert_eq!(UNCONFIGURED.pair_valid_flag, 0);
    }

    #[test]
    fn injected_config_round_trips() {
        install_test_config();
        let mut cfg = radio_config();
        cfg.out_of_mesh_name = "other_mesh";
        set_radio_config(cfg);

        let read_back = radio_config();
        install_test_config();

        assert_eq!(read_back.out_of_mesh_name, "other_mesh");
    }

    #[test]
    fn set_radio_config_propagates_vendor_id_to_both_advertising_payloads() {
        install_test_config();
        let mut cfg = radio_config();
        cfg.vendor_id = 0xABCD;
        set_radio_config(cfg);

        let (pri_id, pri_uuid) = {
            let adv = ADV_PRI_DATA.lock();
            (adv.manufacture_id, adv.mesh_product_uuid)
        };
        let (rsp_id, rsp_uuid) = {
            let adv = ADV_RSP_PRI_DATA.lock();
            (adv.manufacture_id, adv.mesh_product_uuid)
        };
        install_test_config();

        assert_eq!(pri_id, 0xABCD, "ADV_PRI_DATA must carry the vendor id");
        assert_eq!(
            pri_uuid, 0xABCD,
            "ADV_PRI_DATA uuid must follow the vendor id"
        );
        assert_eq!(rsp_id, 0xABCD, "ADV_RSP_PRI_DATA must carry the vendor id");
        assert_eq!(
            rsp_uuid, 0xABCD,
            "ADV_RSP_PRI_DATA uuid must follow the vendor id"
        );

        // Re-installing the fixture must put the factory vendor id back.
        let factory_vendor_id = radio_config().vendor_id;
        let pri_id = ADV_PRI_DATA.lock().manufacture_id;
        let rsp_id = ADV_RSP_PRI_DATA.lock().manufacture_id;
        assert_eq!(factory_vendor_id, 0x0211);
        assert_eq!(pri_id, 0x0211);
        assert_eq!(rsp_id, 0x0211);
    }
}
