//! The radio surface: everything the firmware drives the radio through.
//!
//! `app.rs` and `mesh/` name the radio only through this module (re-exported at
//! the crate root). The radio statics themselves are `pub(crate)`: visible to
//! the rest of the radio crate and rejected by rustc everywhere else, so a
//! module outside the crate that names one of them —
//! `tlsr8266_radio::rf::drv_8266::DEVICE_ADDRESS`, say — fails to compile instead of
//! merely failing review. The crate is the fence; nothing can widen it back by
//! accident.

// The read path and the write path are both public: the firmware reads the
// active profile (`app::RADIO_CONFIG` is a copy of it) and installs a new one
// through `set_radio_config`.
pub use crate::config::radio_config;
pub use crate::config::{set_radio_config, RadioConfig};

use crate::ble::connection::{
    BLE_PERIPHERAL_CONNECTION_ACTIVE, BLE_PERIPHERAL_FIRST_CONNECTION_TIMESTAMP,
};
pub use crate::ble::flash_config::access_code;
use crate::ble::status::{
    rf_link_slave_read_status_abort, rf_link_slave_read_status_stop, SLAVE_READ_STATUS_BUSY,
};
use crate::coex::RadioCoexistence;
use crate::mesh_ll::adv::{set_advertisement_manufacturer_data, set_advertisement_mesh_name};
use crate::mesh_ll::packet_processing::{is_add_packet_buf_ready, rf_link_add_tx_packet};
use crate::rf::drv_8266::{
    ADV_PRI_DATA, ADV_RSP_PRI_DATA, DEVICE_ADDRESS, FLASH_CONFIGURATION_INDEX, GROUP_ADDRESS,
    MAC_ID, MESH_DEVICE_ADDRESS_VALIDATION_PENDING, PKT_TERMINATE,
};
use crate::types::MAX_GROUP_COUNT;
use tlsr8266_hal::common::sync::SimplifyLS;
use tlsr8266_hal::mcu::clock::clock_time_exceed;

/// Types the facade signatures carry, re-exported so callers need no deeper
/// import path.
pub use mesh_protocol::packet_types::{AdvPrivate, AdvRspPrivate};

// Same-purpose free functions already exist in the submodules; re-exporting
// them keeps one implementation while the facade supplies the name.
//
// All nine are named by the C-10 facade contract (design 031 §3.4), so they stay
// as zero-code `pub use` aliases. The firmware reaches most of the radio through
// them; the remaining direct `app.rs` / `mesh/` call sites name the concrete
// module because that is where the function is defined.
pub use crate::irq::mesh::configure_rf_for_mesh_listening as rf_switch_to_listen_channel;
pub use crate::mesh_ll::node_status::mesh_node_table_init;
pub use crate::mesh_ll::node_status::mesh_report_status_enable as report_mesh_status;
pub use crate::queues::set_uart_status_reporting_enabled;
pub use crate::rf::drv_8266::rf_clear_rx_irq;
pub use crate::rf::drv_8266::rf_set_ble_access_code as rf_set_access_code;
pub use crate::rf::drv_8266::MAX_MESH_NAME_LEN;

//------------------------------------------------------------------------------
// Identity
//------------------------------------------------------------------------------

/// The device's 16-bit mesh address.
pub fn device_address() -> u16 {
    DEVICE_ADDRESS.get()
}

/// The 6-byte MAC address loaded from flash.
pub fn mac_id() -> [u8; 6] {
    *MAC_ID.lock()
}

/// The group addresses this device answers to.
pub fn group_addresses() -> [u16; MAX_GROUP_COUNT as usize] {
    *GROUP_ADDRESS.lock()
}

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

/// Whether a device-address configuration is still awaiting MAC validation.
///
/// Non-consuming: the mesh pairing effect reads the flag without clearing it,
/// because the clear belongs to the validation-completed path.
pub fn dev_addr_validation_pending() -> bool {
    MESH_DEVICE_ADDRESS_VALIDATION_PENDING.get()
}

/// Consume the "device address awaits MAC validation" flag.
///
/// Returns the value the flag held and clears it, so exactly one caller acts on
/// a pending validation. The read-and-clear is one critical section because
/// `thumbv6m` has no atomic swap.
pub fn take_dev_addr_validation_pending() -> bool {
    critical_section::with(|_| {
        let pending = MESH_DEVICE_ADDRESS_VALIDATION_PENDING.get();
        MESH_DEVICE_ADDRESS_VALIDATION_PENDING.set(false);
        pending
    })
}

/// Install both private advertising payloads and the manufacturer bytes the
/// advertisement filter matches on.
///
/// The order is fixed: the primary payload is stored, then the manufacturer
/// bytes the ceiling packet carries, then the scan-response payload.
pub fn set_adv_private_data(pri: AdvPrivate, pri_bytes: &[u8; 8], rsp: AdvRspPrivate) {
    *ADV_PRI_DATA.lock() = pri;
    crate::mesh_ll::adv::set_advertisement_manufacturer_data(pri_bytes);
    *ADV_RSP_PRI_DATA.lock() = rsp;
}

//------------------------------------------------------------------------------
// Advertised identity
//------------------------------------------------------------------------------

/// Publish the mesh name and the private manufacturer data in the
/// advertisement.
///
/// The name is written first, then the manufacturer bytes taken from the live
/// private advertising data.
pub fn publish_advertised_identity(name: &[u8]) {
    set_advertisement_mesh_name(name);
    let adv_data = *ADV_PRI_DATA.lock();
    // SAFETY: (4) audited packed-wire view. `AdvPrivate` is `repr(C, packed)` with
    // only primitive integer types (u16, u16, u32), so reinterpreting it as a byte
    // slice is valid: the struct has a fixed size, and all bit patterns are valid.
    // This is necessary because `AdvPrivate` cannot implement `Pod` due to its
    // packed representation.
    let adv_data_bytes = unsafe {
        core::slice::from_raw_parts(
            &adv_data as *const AdvPrivate as *const u8,
            core::mem::size_of::<AdvPrivate>(),
        )
    };
    set_advertisement_manufacturer_data(adv_data_bytes);
}

//------------------------------------------------------------------------------
// Link / mesh
//------------------------------------------------------------------------------

/// Whether a BLE central is currently connected.
pub fn is_ble_connected() -> bool {
    BLE_PERIPHERAL_CONNECTION_ACTIVE.get()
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

/// Radio-only abort for OTA begin. It does not stop the platform status window;
/// `begin_ota` holds the platform transition lock and performs the lifecycle
/// change itself.
pub fn abort_slave_read_status_if_busy() {
    if SLAVE_READ_STATUS_BUSY.get() != 0 {
        rf_link_slave_read_status_abort();
    }
}

/// Abort an in-flight status read and stop the platform status window.
/// Use this for normal disconnection and timeout cleanup, not OTA begin.
pub fn stop_slave_read_status_if_busy<C: RadioCoexistence>() {
    if SLAVE_READ_STATUS_BUSY.get() != 0 {
        rf_link_slave_read_status_stop::<C>();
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
/// The config-driven GATT profile is process-wide too, so it is re-seeded from
/// the factory config here: a test that injects a name or version and forgets
/// to restore it would otherwise leak into every later test in the run.
#[cfg(not(target_os = "none"))]
pub fn reset_radio_state_for_test() {
    set_radio_config(crate::config::DEFAULT);
    crate::gatt::service_table::init_gatt_profile(&crate::config::DEFAULT);
    DEVICE_ADDRESS.set(0);
    *MAC_ID.lock() = [0; 6];
    *GROUP_ADDRESS.lock() = [0; MAX_GROUP_COUNT as usize];
    FLASH_CONFIGURATION_INDEX.set(0);
    MESH_DEVICE_ADDRESS_VALIDATION_PENDING.set(false);
    BLE_PERIPHERAL_CONNECTION_ACTIVE.set(false);
    BLE_PERIPHERAL_FIRST_CONNECTION_TIMESTAMP.set(0);
    SLAVE_READ_STATUS_BUSY.set(0);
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

#[cfg(not(target_os = "none"))]
pub fn set_device_address(address: u16) {
    DEVICE_ADDRESS.set(address);
}

#[cfg(not(target_os = "none"))]
pub fn set_mac_id(mac: [u8; 6]) {
    *MAC_ID.lock() = mac;
}

#[cfg(not(target_os = "none"))]
pub fn set_group_addresses(groups: [u16; MAX_GROUP_COUNT as usize]) {
    *GROUP_ADDRESS.lock() = groups;
}

/// Move the pairing-record slot index (`-1` means no record). The platform's
/// persistence module drives the wear-levelling index.
pub fn set_flash_config_index(index: i32) {
    FLASH_CONFIGURATION_INDEX.set(index);
}

/// Set the "device address awaits MAC validation" flag. The platform's
/// persistence module drives it.
pub fn set_dev_addr_validation_pending(pending: bool) {
    MESH_DEVICE_ADDRESS_VALIDATION_PENDING.set(pending);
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

#[cfg(not(target_os = "none"))]
pub fn set_slave_read_status_busy(busy: u8) {
    SLAVE_READ_STATUS_BUSY.set(busy);
}

/// Read both private advertising payloads, for tests that assert what the
/// vendoring step wrote.
#[cfg(not(target_os = "none"))]
pub fn adv_private_data() -> (AdvPrivate, AdvRspPrivate) {
    (*ADV_PRI_DATA.lock(), *ADV_RSP_PRI_DATA.lock())
}

#[cfg(test)]
#[coverage(off)]
mod tests {
    use super::*;
    use crate::ble::connection::SLAVE_DATA_VALID;
    use crate::ble::status::DEVICE_STATUS_READ_UNICAST_MODE;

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

    #[test]
    fn abort_slave_read_status_if_busy_is_radio_only() {
        set_slave_read_status_busy(1);
        SLAVE_DATA_VALID.set(1);
        DEVICE_STATUS_READ_UNICAST_MODE.set(true);
        crate::coex::TestRadioCoexistence::set_write_pointer(3);
        crate::coex::TestRadioCoexistence::set_read_pointer(2);

        abort_slave_read_status_if_busy();

        assert_eq!(SLAVE_READ_STATUS_BUSY.get(), 0);
        assert_eq!(SLAVE_DATA_VALID.get(), 0);
        assert!(!DEVICE_STATUS_READ_UNICAST_MODE.get());
        assert_eq!(
            (
                crate::coex::TestRadioCoexistence::write_pointer(),
                crate::coex::TestRadioCoexistence::read_pointer()
            ),
            (3, 2),
            "OTA abort must not stop the platform status window"
        );

        set_slave_read_status_busy(0);
        SLAVE_DATA_VALID.set(0);
        DEVICE_STATUS_READ_UNICAST_MODE.set(false);
        crate::coex::TestRadioCoexistence::set_write_pointer(0);
        crate::coex::TestRadioCoexistence::set_read_pointer(0);
    }

    /// The busy branch of `stop_slave_read_status_if_busy` moved into this
    /// module with the refactor, so both branches are covered here.
    ///
    /// The abort is observed through the state the real
    /// `rf_link_slave_read_status_stop` clears, rather than through a mock of
    /// the callee: a busy link loses its busy/unicast/pending-data state and
    /// its buffer pointers, an idle link keeps all of them.
    #[test]
    fn stop_slave_read_status_if_busy_aborts_only_a_busy_read() {
        set_slave_read_status_busy(1);
        SLAVE_DATA_VALID.set(1);
        DEVICE_STATUS_READ_UNICAST_MODE.set(true);
        crate::coex::TestRadioCoexistence::set_write_pointer(3);
        crate::coex::TestRadioCoexistence::set_read_pointer(2);

        stop_slave_read_status_if_busy::<crate::coex::TestRadioCoexistence>();

        assert_eq!(SLAVE_READ_STATUS_BUSY.get(), 0, "the busy flag is cleared");
        assert_eq!(SLAVE_DATA_VALID.get(), 0, "pending status data is dropped");
        assert!(
            !DEVICE_STATUS_READ_UNICAST_MODE.get(),
            "the unicast window is closed"
        );
        assert_eq!(
            (
                crate::coex::TestRadioCoexistence::write_pointer(),
                crate::coex::TestRadioCoexistence::read_pointer()
            ),
            (0, 0),
            "the status response buffer is reinitialised"
        );

        // An idle link must not be re-initialised: keep non-default state and
        // prove the second call leaves it alone.
        set_slave_read_status_busy(0);
        SLAVE_DATA_VALID.set(3);
        DEVICE_STATUS_READ_UNICAST_MODE.set(true);
        crate::coex::TestRadioCoexistence::set_write_pointer(5);

        stop_slave_read_status_if_busy::<crate::coex::TestRadioCoexistence>();

        assert_eq!(SLAVE_DATA_VALID.get(), 3, "idle link keeps pending data");
        assert!(
            DEVICE_STATUS_READ_UNICAST_MODE.get(),
            "idle link keeps its unicast window"
        );
        assert_eq!(
            crate::coex::TestRadioCoexistence::write_pointer(),
            5,
            "idle link keeps its buffer position"
        );

        set_slave_read_status_busy(0);
        SLAVE_DATA_VALID.set(0);
        DEVICE_STATUS_READ_UNICAST_MODE.set(false);
        crate::coex::TestRadioCoexistence::set_write_pointer(0);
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
