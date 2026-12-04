//! Board and product configuration consumed by the radio layer.
//!
//! `RadioConfig` is the single configuration seam the radio exposes, and it
//! carries exactly one field: the vendor id the radio stamps on the frames and
//! advertisements it builds. Everything else a product configures — its
//! identity strings and the default mesh credentials — belongs to the platform,
//! which seeds its own buffers from its own values.
//!
//! Production installs the struct once through
//! `tlsr8266_platform::install_config`, which feeds the vendor id from the
//! product's firmware identity before the radio is started. There is no
//! factory default in the shipped firmware: the slot's compile-time initialiser
//! carries no vendor id at all, so a build that forgot to inject cannot quietly
//! advertise someone else's product. Host tests install the explicit fixture
//! below through the same `set_radio_config` seam.

use tlsr8266_hal::common::sync::CriticalSectionMutex;

/// Board and product configuration read by the radio layer.
///
/// One value, no strings and no credentials: the only thing the radio needs
/// from the product is the vendor id it writes into the frames it builds.
#[derive(Copy, Clone)]
pub struct RadioConfig {
    /// Vendor id written into mesh frames and the private advertising payloads.
    pub vendor_id: u16,
}

/// The configuration slot's compile-time initialiser: no vendor id at all.
///
/// Only [`set_radio_config`] ever installs a real configuration, and production
/// does so in `main_task` through `tlsr8266_platform::install_config` before the
/// radio starts. Host tests inject [`TEST_CONFIG`] the same way.
const UNCONFIGURED: RadioConfig = RadioConfig { vendor_id: 0 };

/// The factory configuration host tests install through [`set_radio_config`].
///
/// Gated on `not(target_os = "none")` rather than `cfg(test)`: the platform and
/// product host tests reach it through
/// `tlsr8266_radio::reset_radio_state_for_test`, and they link the radio crate
/// as a plain dependency (no `cfg(test)`).
#[cfg(not(target_os = "none"))]
pub(crate) const TEST_CONFIG: RadioConfig = RadioConfig { vendor_id: 0x0211 };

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
/// Call this before the radio starts advertising. The firmware installs a
/// configuration through `tlsr8266_platform::install_config`, which also seeds
/// the GATT identity buffers and the default mesh credentials the platform
/// owns.
pub fn set_radio_config(cfg: RadioConfig) {
    *RADIO_CONFIG.lock() = cfg;
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Install the explicit host-test fixture and leave it active.
    fn install_test_config() {
        set_radio_config(TEST_CONFIG);
    }

    #[test]
    fn installed_test_config_matches_the_factory_values() {
        install_test_config();
        let cfg = radio_config();

        assert_eq!(cfg.vendor_id, 0x0211);
    }

    /// The module-level initialiser must not carry a shippable identity:
    /// nothing installs it in production, so it is the one value a build that
    /// forgot to inject would expose.
    #[test]
    fn the_unconfigured_slot_carries_no_identity() {
        assert_eq!(UNCONFIGURED.vendor_id, 0);
    }

    #[test]
    fn injected_config_round_trips() {
        install_test_config();
        let mut cfg = radio_config();
        cfg.vendor_id = 0xABCD;
        set_radio_config(cfg);

        let read_back = radio_config();
        install_test_config();

        assert_eq!(read_back.vendor_id, 0xABCD);
    }
}
