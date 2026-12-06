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
    BLE_PERIPHERAL_LINK_STATE, SLAVE_LINK_INTERVAL,
};
pub use crate::ble::flash_config::access_code;
use crate::coex::RadioCoexistence;
use crate::irq::connection::BLE_TERMINATE_ARMED_TICK;
use crate::mesh_ll::adv::{set_advertisement_manufacturer_data, set_advertisement_mesh_name};
use crate::mesh_ll::packet_processing::{is_add_packet_buf_ready, rf_link_add_tx_packet};
use crate::rf::drv_8266::{
    rf_stop_trx, CURRENT_RF_STATE, FLASH_CONFIGURATION_INDEX, PKT_TERMINATE,
};
use crate::types::{BlePeripheralLinkState, RfOperationState};
#[cfg(test)]
use core::sync::atomic::AtomicU8;
use tlsr8266_hal::common::sync::SimplifyLS;
use tlsr8266_hal::mcu::clock::{clock_time, CLOCK_SYS_CLOCK_1US};
use tlsr8266_pac::{read_reg_system_tick, read_reg_system_tick_irq, write_reg_dma3_mode};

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

/// The tick at which the current BLE connection was established, or `0` when
/// no connect has been recorded (no link, or already consumed by a
/// termination).
pub fn link_connect_tick() -> u32 {
    BLE_PERIPHERAL_FIRST_CONNECTION_TIMESTAMP.get()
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

/// Close the receive window of the current connection event.
///
/// For work that is about to keep interrupts masked for longer than the
/// receive ring can cover (a flash sector erase), or that acts on the radio
/// itself (the credential switch after a re-pair). In a connection
/// event the radio acknowledges every good packet in hardware, but DMA2 has
/// one address register and it is moved to the next ring slot only when the RF
/// RX interrupt runs. With interrupts masked, each further packet overwrites
/// the one before it, although the central saw both acknowledged and will not
/// retransmit either. With the window closed nothing more is acknowledged, so
/// the central retransmits from the next connection event. A packet that had
/// already completed stays intact in the ring and is handled normally.
///
/// Stops the transceiver exactly as the connected-state handler does when the
/// window times out; that handler still runs at its scheduled tick, dispatches
/// what the ring holds and plans the next event. Outside a receive window this
/// does nothing, so the mesh listening between connection events is never
/// interrupted. The caller takes its own critical section around this call and
/// the masked work, so the window cannot open again in between.
///
/// The ATT server needs no such call: the radio runs it only after the window
/// is closed (`irq::packet_handling`).
pub fn close_receive_window() {
    critical_section::with(|_| {
        if BLE_PERIPHERAL_LINK_STATE.get() == BlePeripheralLinkState::Receiving {
            write_reg_dma3_mode(0);
            rf_stop_trx();
        }
    });
}

/// How long before a receive window opens it already counts as open.
///
/// Long interrupt-masked work that starts this close to the window would still
/// be running when the window's system tick is due, and would delay it.
const RECEIVE_WINDOW_GUARD_US: u32 = 1000;

/// Whether the receive window of a BLE connection event is open, or opens
/// within the next millisecond.
///
/// While it is open the radio is receiving and acknowledging the central's
/// packets in hardware, and the receive ring only moves when the RF RX
/// interrupt runs: anything that keeps interrupts masked for more than about
/// 300 µs (a long critical section, a long interrupt handler) can cost the
/// central a packet it saw acknowledged. Code with such work to do checks this
/// first and waits; the window closes within a few milliseconds.
pub fn receive_window_open() -> bool {
    if BLE_PERIPHERAL_LINK_STATE.get() == BlePeripheralLinkState::Receiving {
        return true;
    }

    // RF state `Receiving` means the next system tick opens the window. A tick
    // that is already overdue gives a negative distance and counts as well.
    let opens_next = *CURRENT_RF_STATE.lock() == RfOperationState::Receiving;
    let until_tick = read_reg_system_tick_irq().wrapping_sub(read_reg_system_tick()) as i32;
    opens_next && until_tick < (RECEIVE_WINDOW_GUARD_US * CLOCK_SYS_CLOCK_1US) as i32
}

/// The current BLE link interval in whole milliseconds.
///
/// The bridge command frame carries this field (`val[16]`), and the platform
/// router owns the frame: the radio exposes the timing it measures without
/// letting the platform read the link-layer static.
pub fn link_interval_ms() -> u8 {
    (SLAVE_LINK_INTERVAL.get() / (CLOCK_SYS_CLOCK_1US * 1000)) as u8
}

/// `cs_depth()` captured immediately before `terminate_link` enqueues
/// `LL_TERMINATE_IND`. Host builds only: it lets the facade test prove the
/// check-and-enqueue runs with interrupts masked.
#[cfg(test)]
pub(crate) static TERMINATE_ENQUEUE_CS_DEPTH: AtomicU8 = AtomicU8::new(0);

/// `cs_depth()` captured at the post-termination deadline arm inside
/// `terminate_link`. Host builds only.
#[cfg(test)]
pub(crate) static TERMINATE_ARM_CS_DEPTH: AtomicU8 = AtomicU8::new(0);

/// Terminate the connected central, then treat the link as lost after a local
/// one-second grace even if the central keeps transmitting.
///
/// Queues `LL_TERMINATE_IND` through [`try_send_terminate_packet`]; only when
/// that returns `true` does it clear the connect tick (so the platform's login
/// rule fires once) and arm the post-termination deadline. Returns `false`,
/// changing nothing, when the TX FIFO has no room — the caller retries on its
/// next pass — and also when no central is connected: the check and the enqueue
/// share one critical section, so the link cannot be cleared between them.
///
/// The check-and-enqueue runs inside one `critical_section::with`: the RF and
/// SYSTEM_TIMER interrupts also enqueue TX packets, and `rf_link_add_tx_packet`
/// read-modify-writes the DMA write pointer. The section copies one 48-byte
/// packet, encrypts nothing (the LL control PDU is not channel 4 / `0x1b`), and
/// touches no flash.
pub fn terminate_link<C: RadioCoexistence>() -> bool {
    critical_section::with(|_| {
        if !BLE_PERIPHERAL_CONNECTION_ACTIVE.get() {
            return false;
        }

        #[cfg(test)]
        TERMINATE_ENQUEUE_CS_DEPTH.set(tlsr8266_hal::common::sync::cs_depth());

        if !try_send_terminate_packet::<C>() {
            return false;
        }

        BLE_PERIPHERAL_FIRST_CONNECTION_TIMESTAMP.set(0);

        // `0` is the deadline's "disarmed" sentinel, so an arm at tick 0 stores
        // 1 to stay armed. That one tick then reads as a long elapsed time
        // (`now.wrapping_sub(1)` is near `u32::MAX`), so at that instant the
        // link is dropped on the next supervision check instead of after the
        // full grace — the safe direction.
        BLE_TERMINATE_ARMED_TICK.set(clock_time().max(1));

        #[cfg(test)]
        TERMINATE_ARM_CS_DEPTH.set(tlsr8266_hal::common::sync::cs_depth());

        true
    })
}

/// Queue the connection-termination packet.
///
/// `true` only when the packet was actually queued, so a full buffer neither
/// arms the post-termination deadline nor reboots.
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
    BLE_TERMINATE_ARMED_TICK.set(0);
    #[cfg(test)]
    {
        // The platform owns the real security state; radio tests drive the
        // stand-in held by the test coexistence stub.
        use core::sync::atomic::Ordering::Relaxed;
        crate::coex::STUB_ACCESS_CODE.store(0, Relaxed);
        crate::coex::STUB_LOGGED_IN.store(false, Relaxed);
        crate::coex::STUB_SECURITY_ON.store(false, Relaxed);
        crate::coex::STUB_PAIRING_UNSETTLED.store(false, Relaxed);
        TERMINATE_ENQUEUE_CS_DEPTH.set(0);
        TERMINATE_ARM_CS_DEPTH.set(0);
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

/// Put the link in, or take it out of, its connection-event receive window.
///
/// Taking it out also leaves no window scheduled, so
/// [`receive_window_open`] reports `false`.
#[cfg(not(target_os = "none"))]
pub fn set_receive_window_open(open: bool) {
    BLE_PERIPHERAL_LINK_STATE.set(if open {
        BlePeripheralLinkState::Receiving
    } else {
        BlePeripheralLinkState::Disconnected
    });
    if !open {
        *CURRENT_RF_STATE.lock() = RfOperationState::Idle;
    }
}

/// Inject the connect tick for host tests and the firmware's own test reset.
#[cfg(not(target_os = "none"))]
pub fn set_link_connect_tick(tick: u32) {
    BLE_PERIPHERAL_FIRST_CONNECTION_TIMESTAMP.set(tick);
}

#[cfg(test)]
#[coverage(off)]
mod tests {
    use super::*;
    use tlsr8266_hal::mcu::clock::fake_clock;
    use tlsr8266_pac::fake_mmio::FakeMmio;
    use tlsr8266_pac::REG_BASE_ADDR;

    /// Datasheet offsets of the DMA TX ring registers the enqueue drives.
    const REG_DMA_TX_RPTR: u32 = 0x52a;
    const REG_DMA_TX_WPTR: u32 = 0x52b;
    const REG_DMA_TX_FIFO: u32 = 0x52c;

    /// Number of `write_reg_dma_tx_fifo` registrations: the direct evidence
    /// that `rf_link_add_tx_packet` queued a packet for the DMA engine.
    fn dma_tx_fifo_writes() -> usize {
        FakeMmio::writes()
            .iter()
            .filter(|w| w.addr == (REG_DMA_TX_FIFO | REG_BASE_ADDR))
            .count()
    }

    /// Start from a connected link whose connect tick is `tick`, with every
    /// process-wide fake and stub reset (the suite runs `--test-threads=1`).
    fn reset_terminate_state(tick: u32) {
        FakeMmio::reset();
        fake_clock::reset();
        crate::coex::TestRadioCoexistence::reset();
        set_ble_connected(true);
        set_link_connect_tick(tick);
        BLE_TERMINATE_ARMED_TICK.set(0);
        TERMINATE_ENQUEUE_CS_DEPTH.set(0);
        TERMINATE_ARM_CS_DEPTH.set(0);
    }

    /// Datasheet offsets of the registers that stop the transceiver.
    const REG_DMA3_MODE: u32 = 0x50f;
    const REG_RF_MODE_CONTROL: u32 = 0xf00;

    /// Values written to `offset` since the last reset, oldest first.
    fn writes_to(offset: u32) -> Vec<u32> {
        FakeMmio::writes()
            .iter()
            .filter(|w| w.addr == (offset | REG_BASE_ADDR))
            .map(|w| w.value)
            .collect()
    }

    /// Inside a receive window the transceiver is stopped the way the
    /// connected-state handler stops it: DMA3 mode cleared, then the stop
    /// command.
    #[test]
    fn close_receive_window_stops_the_transceiver_inside_a_window() {
        FakeMmio::reset();
        set_receive_window_open(true);

        close_receive_window();

        assert_eq!(writes_to(REG_DMA3_MODE), [0]);
        assert_eq!(writes_to(REG_RF_MODE_CONTROL), [0x80]);

        set_receive_window_open(false);
    }

    #[test]
    fn receive_window_open_follows_the_link_state() {
        reset_radio_state_for_test();
        set_receive_window_open(false);
        for state in [
            BlePeripheralLinkState::Disconnected,
            BlePeripheralLinkState::Advertising,
            BlePeripheralLinkState::Mesh,
            BlePeripheralLinkState::Connected,
        ] {
            BLE_PERIPHERAL_LINK_STATE.set(state);
            assert!(!receive_window_open(), "{state:?}");
        }
        BLE_PERIPHERAL_LINK_STATE.set(BlePeripheralLinkState::Receiving);
        assert!(receive_window_open());
        set_receive_window_open(false);
    }

    /// Long masked work that starts just before a window opens would delay the
    /// tick that opens it, so the last millisecond before that tick counts as
    /// open too. Other RF states never schedule a window.
    #[test]
    fn receive_window_counts_as_open_one_millisecond_before_its_tick() {
        use tlsr8266_pac::fake_mmio::FakeMmio;

        const REG_SYSTEM_TICK: u32 = 0x740;
        const REG_SYSTEM_TICK_IRQ: u32 = 0x744;
        let ms = CLOCK_SYS_CLOCK_1US * 1000;

        reset_radio_state_for_test();
        set_receive_window_open(false);
        BLE_PERIPHERAL_LINK_STATE.set(BlePeripheralLinkState::Connected);
        *CURRENT_RF_STATE.lock() = RfOperationState::Receiving;
        FakeMmio::set_reg32(REG_SYSTEM_TICK, 100 * ms);

        FakeMmio::set_reg32(REG_SYSTEM_TICK_IRQ, 140 * ms);
        assert!(!receive_window_open(), "the next window is 40 ms away");

        FakeMmio::set_reg32(REG_SYSTEM_TICK_IRQ, 100 * ms + ms / 2);
        assert!(receive_window_open(), "it opens in half a millisecond");

        FakeMmio::set_reg32(REG_SYSTEM_TICK_IRQ, 100 * ms - ms / 4);
        assert!(receive_window_open(), "its tick is already overdue");

        for state in [
            RfOperationState::Idle,
            RfOperationState::Advertising,
            RfOperationState::Connected,
            RfOperationState::MeshListening,
        ] {
            *CURRENT_RF_STATE.lock() = state;
            assert!(!receive_window_open(), "{state:?} schedules no window");
        }

        FakeMmio::reset();
        set_receive_window_open(false);
    }

    /// Outside a receive window nothing is written: the radio is advertising,
    /// listening for mesh frames or already stopped, and must stay that way.
    #[test]
    fn close_receive_window_touches_nothing_outside_a_window() {
        for state in [
            BlePeripheralLinkState::Disconnected,
            BlePeripheralLinkState::Advertising,
            BlePeripheralLinkState::Mesh,
            BlePeripheralLinkState::Connected,
        ] {
            FakeMmio::reset();
            BLE_PERIPHERAL_LINK_STATE.set(state);

            close_receive_window();

            assert!(FakeMmio::writes().is_empty(), "{state:?}");
        }

        set_receive_window_open(false);
    }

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

    /// A successful termination queues one packet, consumes the connect tick
    /// and arms the local deadline, all inside the facade's critical section.
    #[test]
    fn terminate_link_queues_one_terminate_packet_and_arms_the_deadline() {
        use crate::coex::TestRadioCoexistence as Seam;

        reset_terminate_state(0x1234_5678);
        let now = 0x2000_0000u32;
        fake_clock::set_ticks(u64::from(now));
        FakeMmio::set_reg8(REG_DMA_TX_RPTR, 0);
        FakeMmio::set_reg8(REG_DMA_TX_WPTR, 0);
        FakeMmio::clear_writes();

        assert!(
            terminate_link::<Seam>(),
            "the empty ring has room for the terminate packet"
        );

        // The empty-buffer path writes the DMA empty marker before the packet
        // (`test_rf_link_add_tx_packet_empty_buffer_init` pins that), so two
        // registrations are exactly one terminate packet.
        assert_eq!(
            dma_tx_fifo_writes(),
            2,
            "the empty-buffer marker plus the one terminate packet must be queued"
        );
        assert_eq!(
            link_connect_tick(),
            0,
            "the connect tick is consumed so the platform rule fires once"
        );
        assert_eq!(
            BLE_TERMINATE_ARMED_TICK.get(),
            now,
            "the local deadline is armed at the current tick"
        );
        assert_ne!(
            TERMINATE_ENQUEUE_CS_DEPTH.get(),
            0,
            "the readiness check and enqueue run with interrupts masked"
        );
        assert_ne!(
            TERMINATE_ARM_CS_DEPTH.get(),
            0,
            "the deadline arm runs with interrupts masked"
        );

        set_ble_connected(false);
        BLE_TERMINATE_ARMED_TICK.set(0);
        Seam::reset();
    }

    /// A full TX ring defers the termination: nothing is queued, the connect
    /// tick survives so the caller retries, and no deadline is armed.
    #[test]
    fn terminate_link_defers_on_a_full_ring_without_touching_state() {
        use crate::coex::TestRadioCoexistence as Seam;

        reset_terminate_state(0x1234_5678);
        fake_clock::set_ticks(0x2000_0000);
        // Three queued slots: `is_add_packet_buf_ready` reports not-ready.
        FakeMmio::set_reg8(REG_DMA_TX_RPTR, 0);
        FakeMmio::set_reg8(REG_DMA_TX_WPTR, 3);
        FakeMmio::clear_writes();

        assert!(
            !terminate_link::<Seam>(),
            "a full ring must not accept the terminate packet"
        );
        assert_eq!(
            dma_tx_fifo_writes(),
            0,
            "nothing may be registered with the DMA engine"
        );
        assert_eq!(
            link_connect_tick(),
            0x1234_5678,
            "the connect tick is consumed only on success"
        );
        assert_eq!(
            BLE_TERMINATE_ARMED_TICK.get(),
            0,
            "no deadline is armed without a queued packet"
        );

        set_ble_connected(false);
        Seam::reset();
    }

    /// With no central connected, the guard inside the critical section runs
    /// before the enqueue: nothing is queued even though the connect tick is
    /// still recorded and the ring has room, and no deadline is armed for a
    /// link that is already gone.
    #[test]
    fn terminate_link_does_nothing_without_a_connected_central() {
        use crate::coex::TestRadioCoexistence as Seam;

        reset_terminate_state(0x1234_5678);
        set_ble_connected(false);
        fake_clock::set_ticks(0x2000_0000);
        // An empty ring would accept the packet if the guard were missing.
        FakeMmio::set_reg8(REG_DMA_TX_RPTR, 0);
        FakeMmio::set_reg8(REG_DMA_TX_WPTR, 0);
        FakeMmio::clear_writes();

        assert!(
            !terminate_link::<Seam>(),
            "a disconnected link must not accept the terminate packet"
        );
        assert_eq!(
            dma_tx_fifo_writes(),
            0,
            "nothing may be registered with the DMA engine"
        );
        assert_eq!(
            link_connect_tick(),
            0x1234_5678,
            "the connect tick is consumed only for a connected link"
        );
        assert_eq!(
            BLE_TERMINATE_ARMED_TICK.get(),
            0,
            "no deadline is armed without a connected link"
        );

        set_ble_connected(false);
        set_link_connect_tick(0);
        BLE_TERMINATE_ARMED_TICK.set(0);
        Seam::reset();
    }
}
