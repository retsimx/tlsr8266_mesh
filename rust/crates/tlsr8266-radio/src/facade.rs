//! The radio surface: the identity, pairing, link-state and boot-time entry
//! points the platform drives the radio through.
//!
//! This module (re-exported at the crate root) is the boundary the layers above
//! may name. The radio's mutable state — `CURRENT_RF_STATE`, `PKT_ADV`,
//! `LIGHT_RX_BUFFER_WRITE_POINTER`, the advertising flags and the BLE connection
//! ticks — is `pub(crate)`, visible to the radio crate and rejected by rustc
//! everywhere else, so a module outside the crate cannot read or write it. Host
//! tests reach the one static they need through `pkt_adv_for_test`, which is
//! compiled only for non-target builds. The crate is the fence; nothing can
//! widen it back by accident.

// The read path and the write path are both public: the firmware reads the
// active profile (`radio_config()` returns a copy) and installs a new one
// through `set_radio_config`. The profile is one field — the vendor id — which
// `tlsr8266_platform::install_config` derives from the product's installed
// `FirmwareIdentity`; the product's `MeshDefaults` never reach the radio.
pub use crate::config::radio_config;
pub use crate::config::{set_radio_config, RadioConfig};

use crate::ble::connection::{
    BLE_PERIPHERAL_CONNECTION_ACTIVE, BLE_PERIPHERAL_FIRST_CONNECTION_TIMESTAMP,
    SLAVE_LINK_INTERVAL,
};
pub use crate::ble::flash_config::access_code;
use crate::coex::RadioCoexistence;
use crate::mesh_ll::adv::{set_advertisement_manufacturer_data, set_advertisement_mesh_name};
use crate::mesh_ll::packet_processing::{is_add_packet_buf_ready, rf_link_add_tx_packet};
use crate::rf::drv_8266::{FLASH_CONFIGURATION_INDEX, PKT_TERMINATE};
use tlsr8266_hal::common::sync::SimplifyLS;
use tlsr8266_hal::mcu::clock::{clock_time_exceed, CLOCK_SYS_CLOCK_1US};

/// Types the facade signatures carry, re-exported so callers need no deeper
/// import path.
pub use mesh_protocol::packet_types::{AdvPrivate, AdvRspPrivate};

// Same-purpose free functions already exist in the submodules; re-exporting
// them keeps one implementation while the facade supplies the name.
//
// The remaining aliases are named by the C-10 facade contract (design 031
// §3.4), so they stay as zero-code `pub use` aliases. The firmware reaches most
// of the radio through them; the remaining direct `app.rs` / `mesh/` call sites
// name the concrete module because that is where the function is defined.
pub use crate::rf::drv_8266::rf_clear_rx_irq;
pub use crate::rf::drv_8266::MAX_MESH_NAME_LEN;

//------------------------------------------------------------------------------
// Identity
//------------------------------------------------------------------------------

/// Flash slot of the active pairing record, or `None` when none exists.
///
/// The storage layer keeps the "no record" case as the `-1` sentinel; the
/// facade turns it into `None` so callers never arithmetic on a sentinel.
pub fn flash_config_index() -> Option<u32> {
    let index = FLASH_CONFIGURATION_INDEX.get();
    if index < 0 {
        None
    } else {
        Some(index as u32)
    }
}

//------------------------------------------------------------------------------
// Advertised identity
//------------------------------------------------------------------------------

/// Install the 8 manufacturer-data bytes the advertisement carries.
///
/// The bytes are the serialised private advertisement payload; the platform
/// builds them from the installed identity and the MAC. The mesh name is
/// owned by pairing, so this never touches it.
pub fn publish_manufacturer_data(manufacturer: &[u8; 8]) {
    set_advertisement_manufacturer_data(manufacturer);
}

/// Publish the mesh name and the private manufacturer data in the
/// advertisement.
///
/// The name is written first, then the supplied manufacturer bytes.
pub fn publish_advertised_identity(name: &[u8], manufacturer: &[u8; 8]) {
    set_advertisement_mesh_name(name);
    set_advertisement_manufacturer_data(manufacturer);
}

//------------------------------------------------------------------------------
// Link / mesh
//------------------------------------------------------------------------------

/// Whether a BLE central is currently connected.
pub fn is_ble_connected() -> bool {
    BLE_PERIPHERAL_CONNECTION_ACTIVE.get()
}

/// The mesh listen interval in system-clock ticks.
///
/// The connected-bridge online-status cadence is derived from it: the platform
/// owns the cadence, the radio owns the measured interval.
pub fn mesh_listen_interval_us() -> u32 {
    crate::irq::mesh::MESH_LISTEN_INTERVAL_US.get()
}

/// Inject the mesh listen interval, in system-clock ticks, for host tests.
///
/// Production sets it once from `rf_link_slave_init`'s interval argument; the
/// platform's cadence tests need to reproduce that value.
#[cfg(not(target_os = "none"))]
pub fn set_mesh_listen_interval_us(ticks: u32) {
    crate::irq::mesh::MESH_LISTEN_INTERVAL_US.set(ticks);
}

/// The current BLE link interval in whole milliseconds.
///
/// The bridge command frame carries this field (`val[16]`), and the platform
/// router owns the frame: the radio exposes the timing it measures without
/// letting the platform read the link-layer static.
pub fn link_interval_ms() -> u8 {
    (SLAVE_LINK_INTERVAL.get() / (CLOCK_SYS_CLOCK_1US * 1000)) as u8
}

/// Enforce the "log in within `auth_time_s` of the first connection" rule.
///
/// Clears the first-connection timestamp once the window has expired while
/// security is on and the host has not logged in; the connection itself is kept.
pub fn check_auth_timeout<C: RadioCoexistence>(auth_time_s: u32) {
    if C::security_enabled()
        && !C::session_authenticated()
        && BLE_PERIPHERAL_FIRST_CONNECTION_TIMESTAMP.get() != 0
        && clock_time_exceed(
            BLE_PERIPHERAL_FIRST_CONNECTION_TIMESTAMP.get(),
            auth_time_s * 1000 * 1000,
        )
    {
        BLE_PERIPHERAL_FIRST_CONNECTION_TIMESTAMP.set(0);
    }
}

/// Queue the connection-termination packet.
///
/// `true` only when the packet was actually queued, so a full buffer neither
/// arms a countdown nor reboots.
pub fn try_send_terminate_packet<C: RadioCoexistence>() -> bool {
    if !is_add_packet_buf_ready() {
        return false;
    }
    let _ = rf_link_add_tx_packet::<C>(&PKT_TERMINATE);
    true
}

//------------------------------------------------------------------------------
// Test-only state access
//
// Production never writes these outside the crate; host tests do. They are gated
// on `cfg(not(target_os = "none"))`, not `cfg(test)`, so the firmware's own test
// fixture can drive them while the target build keeps no write surface for state
// the radio owns.
//------------------------------------------------------------------------------

/// Restore every radio static the facade exposes to its power-on value.
///
/// The platform owns the GATT identity buffers now; its reset re-seeds them
/// from the factory configuration after this one runs, because a test that
/// injects a name or version and forgets to restore it would otherwise leak
/// into every later test in the run.
#[cfg(not(target_os = "none"))]
pub fn reset_radio_state_for_test() {
    set_radio_config(crate::config::TEST_CONFIG);
    FLASH_CONFIGURATION_INDEX.set(0);
    BLE_PERIPHERAL_CONNECTION_ACTIVE.set(false);
    BLE_PERIPHERAL_FIRST_CONNECTION_TIMESTAMP.set(0);
    #[cfg(test)]
    {
        // The platform owns the real security state; radio tests drive the
        // stand-in held by the test coexistence stub.
        use core::sync::atomic::Ordering::Relaxed;
        crate::coex::STUB_ACCESS_CODE.store(0, Relaxed);
        crate::coex::STUB_LOGGED_IN.store(false, Relaxed);
        crate::coex::STUB_SECURITY_ON.store(false, Relaxed);
        crate::coex::STUB_PAIRING_UNSETTLED.store(false, Relaxed);
    }
}

/// Move the pairing-record slot index (`-1` means no record). The platform's
/// persistence module drives the wear-levelling index.
pub fn set_flash_config_index(index: i32) {
    FLASH_CONFIGURATION_INDEX.set(index);
}

#[cfg(not(target_os = "none"))]
pub fn set_ble_connected(connected: bool) {
    BLE_PERIPHERAL_CONNECTION_ACTIVE.set(connected);
}

#[cfg(not(target_os = "none"))]
pub fn set_first_connection_timestamp(timestamp: u32) {
    BLE_PERIPHERAL_FIRST_CONNECTION_TIMESTAMP.set(timestamp);
}

/// The tick at which the current BLE connection was first seen, or `0` when the
/// auth window has already been closed. Host tests assert the timeout rule
/// through this read rather than the static.
#[cfg(not(target_os = "none"))]
pub fn first_connection_timestamp() -> u32 {
    BLE_PERIPHERAL_FIRST_CONNECTION_TIMESTAMP.get()
}

#[cfg(test)]
#[coverage(off)]
mod tests {
    use super::*;

    /// The storage layer keeps "no pairing record" as `-1`; the facade owns the
    /// mapping to `None`, so it needs a test of its own.
    #[test]
    fn flash_config_index_maps_the_negative_sentinel_to_none() {
        set_flash_config_index(-1);
        assert_eq!(flash_config_index(), None, "-1 means no record");

        set_flash_config_index(0);
        assert_eq!(flash_config_index(), Some(0), "slot 0 is a real record");

        set_flash_config_index(10);
        assert_eq!(flash_config_index(), Some(10));

        set_flash_config_index(0);
    }

    /// The auth window closes only for an encrypted link that never logged in.
    #[test]
    fn check_auth_timeout_closes_the_window_only_for_an_unauthenticated_secure_link() {
        use crate::coex::{TestRadioCoexistence as Seam, STUB_LOGGED_IN, STUB_SECURITY_ON};
        use core::sync::atomic::Ordering::Relaxed;

        let expired = |logged_in: bool, secure: bool| {
            Seam::reset();
            STUB_SECURITY_ON.store(secure, Relaxed);
            STUB_LOGGED_IN.store(logged_in, Relaxed);
            // A first-connection stamp far in the past: any window has expired.
            tlsr8266_hal::mcu::clock::fake_clock::set_ticks(0x4000_0000);
            set_first_connection_timestamp(1);
            check_auth_timeout::<Seam>(1);
            let closed = first_connection_timestamp() == 0;
            STUB_SECURITY_ON.store(false, Relaxed);
            STUB_LOGGED_IN.store(false, Relaxed);
            set_first_connection_timestamp(0);
            closed
        };

        assert!(expired(false, true), "secure and not logged in: closed");
        assert!(!expired(true, true), "a logged-in peer keeps its window");
        assert!(!expired(false, false), "security off: nothing to enforce");
    }
}
