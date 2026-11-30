//! # Mesh listen timing
//!
//! This module owns the RF-side mesh listen schedule: it configures the
//! transceiver for the mesh channels and re-arms the listen tick. Node status,
//! liveness, status broadcasting and the bridge countdown live in
//! `tlsr8266-platform::mesh`; the radio only offers the slot through the
//! coexistence hooks.

use core::sync::atomic::AtomicU32;

use crate::ble::connection::BLE_PERIPHERAL_LINK_STATE;
use crate::ble::flash_config::SYS_CHN_LISTEN;
use crate::coex::RadioCoexistence;
use crate::irq::advertisement::{MESH_DEVICE_ONLINE_STATUS, MESH_LISTEN_CYCLE_COUNT};
use crate::rf::drv_8266::*;
use crate::rf::drv_8266::{BLE_ADVERTISING_ENABLED, CURRENT_RF_STATE};
use crate::types::{
    RfOperationState, ADV_INTERVAL2LISTEN_INTERVAL, ONLINE_STATUS_INTERVAL2LISTEN_INTERVAL,
};
use tlsr8266_hal::common::sync::SimplifyLS;
use tlsr8266_hal::mcu::clock::CLOCK_SYS_CLOCK_1US;
use tlsr8266_pac::*;

/// Mesh listen interval in system-clock microseconds.
pub(crate) static MESH_LISTEN_INTERVAL_US: AtomicU32 = AtomicU32::new(100_000);

/// Configures the RF transceiver to listen for mesh network packets.
///
/// This function sets up the radio to receive packets on the mesh listening channels.
/// It configures the BLE access code, CRC, and channel for mesh communication.
/// The device will listen on one of the predefined mesh channels in a round-robin fashion.
///
/// ## Mesh Network Context:
/// - Uses special mesh access codes for packet filtering
/// - Cycles through predefined listening channels to discover mesh traffic
/// - Sets the device into a listening state (BLE_PERIPHERAL_LINK_STATE = 4)
///
/// ## RF Configuration:
/// - **Access Code**: Uses pairing access code for mesh packet identification
/// - **CRC**: Uses advertisement CRC for mesh compatibility
/// - **Channel**: Rotates through SYS_CHN_LISTEN channels for mesh discovery
pub fn configure_rf_for_mesh_listening<C: RadioCoexistence>() {
    // Stop any ongoing transmission or reception
    rf_stop_trx();

    // Set the BLE access code to the pairing access code
    // This allows the device to receive mesh pairing and discovery packets
    rf_set_ble_access_code(C::access_code());

    // Configure CRC for advertisement-style packets
    // Mesh packets use the same CRC format as BLE advertisements
    rf_set_ble_crc_adv();

    // Select the mesh listening channel in round-robin fashion
    // This cycles through predefined channels to discover mesh network activity
    rf_set_ble_channel(
        SYS_CHN_LISTEN[MESH_LISTEN_CYCLE_COUNT.get() as usize % SYS_CHN_LISTEN.len()],
    );

    // Enable receive mode to start listening for packets
    rf_set_rxmode();

    // Set the link state to indicate we're in mesh listening mode
    // State 4 = mesh listening state
    BLE_PERIPHERAL_LINK_STATE.set(crate::types::BlePeripheralLinkState::Mesh);
}

/// Handles the mesh listening state interrupt.
///
/// This function is called when the device is in listening mode, waiting to discover
/// mesh network activity or receive connection requests. It manages the transition
/// between listening, advertising, and online status reporting.
///
/// ## State Machine:
/// - **Listen**: Device scans for mesh traffic on predefined channels
/// - **Advertise**: Device broadcasts its availability for connections
/// - **Online Status**: Device reports its status to the mesh network
///
/// ## Timing Strategy:
/// - Uses intervals to balance power consumption and network responsiveness
/// - Randomizes advertisement timing to reduce collisions
/// - Prioritizes advertising when the flag is set
///
/// ## Mesh Discovery:
/// - Processes bridge commands that may have been received
/// - Rotates through listening channels for comprehensive coverage
/// - Handles periodic online status broadcasts
pub fn handle_mesh_listening_state<C: RadioCoexistence>() {
    // Set the link state to listening mode (state 4)
    BLE_PERIPHERAL_LINK_STATE.set(crate::types::BlePeripheralLinkState::Mesh);

    // Stop any ongoing radio operations
    rf_stop_trx();

    // Process any pending bridge commands that may have been received
    // This handles mesh network control messages
    C::on_bridge_slot(read_reg_system_tick());

    // Configure the radio to listen for mesh packets
    configure_rf_for_mesh_listening::<C>();

    // Schedule the next listening interval
    write_reg_system_tick_irq(read_reg_system_tick() + MESH_LISTEN_INTERVAL_US.get());

    // If advertising is requested, switch to advertisement mode immediately
    if BLE_ADVERTISING_ENABLED.get() {
        // Set a shorter interval for advertisement timing (7ms)
        write_reg_system_tick_irq(CLOCK_SYS_CLOCK_1US * 7000 + read_reg_system_tick());
        *CURRENT_RF_STATE.lock() = RfOperationState::Advertising;
        return;
    }

    // Handle periodic advertising and online status reporting
    if !MESH_DEVICE_ONLINE_STATUS.get() {
        // Increment the listen counter for interval calculations
        MESH_LISTEN_CYCLE_COUNT.inc();

        // Determine if we should advertise based on the listen interval ratio
        // This creates a pattern where advertising happens periodically during listening
        BLE_ADVERTISING_ENABLED
            .set(MESH_LISTEN_CYCLE_COUNT.get() % ADV_INTERVAL2LISTEN_INTERVAL as u32 != 0);

        // Determine if we should send online status based on the interval ratio
        // This ensures the device periodically reports its presence to the mesh
        MESH_DEVICE_ONLINE_STATUS.set(
            MESH_LISTEN_CYCLE_COUNT.get() % ONLINE_STATUS_INTERVAL2LISTEN_INTERVAL as u32 != 0,
        );

        // If advertising is now scheduled, add randomization to prevent collisions
        if BLE_ADVERTISING_ENABLED.get() {
            // Use XOR with random number to create pseudo-random timing offset
            // The 0x7fff mask limits the randomization to prevent excessive delays
            write_reg_system_tick_irq(
                ((read_reg_system_tick() ^ read_reg_rnd_number() as u32) & 0x7fff)
                    * CLOCK_SYS_CLOCK_1US
                    + read_reg_system_tick_irq(),
            );
            *CURRENT_RF_STATE.lock() = RfOperationState::Advertising;
            return;
        }

        // If no online status is scheduled, continue listening
        if !MESH_DEVICE_ONLINE_STATUS.get() {
            return;
        }
    }

    // Default transition to advertisement state for online status or regular advertising
    *CURRENT_RF_STATE.lock() = RfOperationState::Advertising;
}

#[cfg(test)]
#[coverage(off)]
mod tests {
    use super::*;
    use crate::ble::flash_config::SYS_CHN_LISTEN;
    use crate::coex::STUB_ACCESS_CODE;
    use crate::types::{
        BlePeripheralLinkState, RfOperationState, ADV_INTERVAL2LISTEN_INTERVAL,
        ONLINE_STATUS_INTERVAL2LISTEN_INTERVAL,
    };
    use tlsr8266_hal::mcu::clock::CLOCK_SYS_CLOCK_1US;

    use tlsr8266_pac::fake_mmio::FakeMmio;
    use tlsr8266_pac::{
        write_reg_rnd_number, write_reg_system_tick, write_reg_system_tick_irq, REG_BASE_ADDR,
    };

    /// Datasheet offsets of the registers this module drives.
    const REG_RF_ACCESS_CODE: u32 = 0x408;
    const REG_RF_CHANNEL: u32 = 0x40d;
    const REG_RF_RX_MODE: u32 = 0x428;
    const REG_RF_CRC: u32 = 0x44c;
    const REG_RF_MODE_CONTROL: u32 = 0xf00;
    const REG_SYSTEM_TICK_IRQ: u32 = 0x744;

    /// Values written to `offset` since the last clear, oldest first.
    fn writes_to(offset: u32) -> Vec<u32> {
        let addr = offset | REG_BASE_ADDR;
        FakeMmio::writes()
            .into_iter()
            .filter(|w| w.addr == addr)
            .map(|w| w.value)
            .collect()
    }

    /// Number of writes of exactly `value` to `offset`.
    fn count_writes(offset: u32, value: u32) -> usize {
        writes_to(offset)
            .into_iter()
            .filter(|written| *written == value)
            .count()
    }

    /// Seed the free-running tick, the compare register and the random register
    /// the way the radio hardware would present them, then drop the seeding
    /// entries from the write log so the assertions only see writes made by the
    /// code under test.
    fn seed_registers(tick: u32, tick_irq: u32, rnd: u16) {
        write_reg_system_tick(tick);
        write_reg_system_tick_irq(tick_irq);
        write_reg_rnd_number(rnd);
        FakeMmio::clear_writes();
    }

    /// The platform bridge-countdown hook ran exactly once.
    fn assert_bridge_command_handled_once() {
        assert_eq!(
            crate::coex::TestRadioCoexistence::bridge_slots(),
            1,
            "the radio must hand exactly one bridge slot to the platform"
        );
    }

    /// Assert the RF setup `configure_rf_for_mesh_listening` performs.
    ///
    /// `stop_calls` is the number of `rf_stop_trx` runs the caller expects: the
    /// listening-state handler stops the radio itself before configuring it.
    fn assert_mesh_listen_rf_setup(stop_calls: usize, access_code: u32) {
        assert_eq!(
            count_writes(REG_RF_MODE_CONTROL, 0x80),
            stop_calls,
            "rf_stop_trx should run {stop_calls} time(s)"
        );
        assert_eq!(
            count_writes(REG_RF_ACCESS_CODE, access_code.swap_bytes()),
            1,
            "the pairing access code should reach the radio once, byte-swapped"
        );
        assert_eq!(
            writes_to(REG_RF_CRC),
            [0x555555],
            "the advertisement CRC should be written once"
        );
        assert_eq!(
            writes_to(REG_RF_CHANNEL).len(),
            1,
            "one listen channel should be selected per configure"
        );
        assert_eq!(
            count_writes(
                REG_RF_RX_MODE,
                (FLD_RF_RX_MODE::LOW_PASS_FILTER | FLD_RF_RX_MODE::EN).bits() as u32
            ),
            1,
            "the receiver should be enabled once"
        );
    }

    /// Helper function to reset global state to known values for test isolation.
    /// This ensures each test starts with a clean state.
    fn reset_global_state() {
        // The suite runs `--test-threads=1`, so the register bank and the
        // analog bank are process-wide singletons shared with every other test.
        FakeMmio::reset();
        tlsr8266_hal::mcu::analog::fake_analog::FakeAnalog::reset();
        tlsr8266_hal::mcu::clock::fake_clock::reset();

        BLE_ADVERTISING_ENABLED.set(false);
        BLE_PERIPHERAL_LINK_STATE.set(BlePeripheralLinkState::Disconnected);
        MESH_DEVICE_ONLINE_STATUS.set(false);
        MESH_LISTEN_CYCLE_COUNT.set(0);
        MESH_LISTEN_INTERVAL_US.set(100000); // 100ms default
        crate::coex::TestRadioCoexistence::reset();
        STUB_ACCESS_CODE.set(0x12345678);
        *CURRENT_RF_STATE.lock() = RfOperationState::MeshListening;
    }

    // ================================================================================
    // Tests for configure_rf_for_mesh_listening function
    // ================================================================================

    /// Tests RF configuration for mesh listening.
    ///
    /// Verifies that the RF transceiver is properly configured:
    /// - RF operations are stopped
    /// - Access code is set to pairing access code
    /// - CRC is configured for advertisements
    /// - Channel is set based on listen cycle count
    /// - Receive mode is enabled
    /// - Link state is set to mesh mode
    #[test]
    fn test_configure_rf_for_mesh_listening() {
        // Reset state for clean test
        reset_global_state();

        // Setup: Set specific pairing access code and listen cycle count
        STUB_ACCESS_CODE.set(0x12345678);
        MESH_LISTEN_CYCLE_COUNT.set(1); // Should select SYS_CHN_LISTEN[1]

        // Execute function
        configure_rf_for_mesh_listening::<crate::coex::TestRadioCoexistence>();

        // Verify the RF hardware was configured in the documented order: the
        // radio stopped, the access code/CRC applied, the round-robin channel
        // selected, then the receiver enabled.
        assert_mesh_listen_rf_setup(1, 0x12345678);
        assert_eq!(
            writes_to(REG_RF_CHANNEL),
            [SYS_CHN_LISTEN[1] as u32],
            "cycle count 1 should select SYS_CHN_LISTEN[1]"
        );

        // Verify link state was set to mesh mode
        assert_eq!(
            BLE_PERIPHERAL_LINK_STATE.get(),
            BlePeripheralLinkState::Mesh,
            "Link state should be set to mesh mode"
        );
    }

    /// Tests RF channel cycling for mesh listening.
    ///
    /// Verifies that the mesh listening channel cycles through all available channels:
    /// - Channel selection is based on cycle count modulo array length
    /// - All channels in SYS_CHN_LISTEN are used in rotation
    #[test]
    fn test_configure_rf_for_mesh_listening_channel_cycling() {
        // Reset state for clean test
        reset_global_state();

        // Test each channel in the cycle
        for i in 0..SYS_CHN_LISTEN.len() * 2 {
            // Test two full cycles
            MESH_LISTEN_CYCLE_COUNT.set(i as u32);
            let expected_channel = SYS_CHN_LISTEN[i % SYS_CHN_LISTEN.len()];

            configure_rf_for_mesh_listening::<crate::coex::TestRadioCoexistence>();

            assert_eq!(
                FakeMmio::reg8(REG_RF_CHANNEL | REG_BASE_ADDR),
                expected_channel,
                "cycle count {i} should select channel {expected_channel}"
            );
        }

        // Verify that the channel register was written 8 times total
        // (4 channels * 2 cycles)
        assert_eq!(
            writes_to(REG_RF_CHANNEL).len(),
            8,
            "every configure should select one channel"
        );
    }

    // ================================================================================
    // Tests for handle_mesh_listening_state function
    // ================================================================================

    /// Tests mesh listening state with immediate advertising request.
    ///
    /// Verifies that when advertising is enabled:
    /// - Link state is set to mesh mode
    /// - RF operations are stopped
    /// - Bridge commands are processed
    /// - RF is configured for mesh listening
    /// - Listen interval is scheduled
    /// - Advertising takes priority with 7ms timing
    /// - State transitions to advertisement
    #[test]
    fn test_handle_mesh_listening_state_immediate_advertising() {
        // Reset state for clean test
        reset_global_state();

        // Setup: Advertising enabled, entered at tick 10000
        seed_registers(10000, 100000, 0);
        BLE_ADVERTISING_ENABLED.set(true);
        MESH_LISTEN_INTERVAL_US.set(50000); // 50ms

        // Execute function
        handle_mesh_listening_state::<crate::coex::TestRadioCoexistence>();

        // Verify initial setup was done
        assert_eq!(
            BLE_PERIPHERAL_LINK_STATE.get(),
            BlePeripheralLinkState::Mesh,
            "Link state should be set to mesh mode"
        );
        assert_bridge_command_handled_once();

        // Verify RF was configured for mesh listening; the handler stops the
        // radio itself before configuring it, so rf_stop_trx runs twice.
        assert_mesh_listen_rf_setup(2, 0x12345678);

        // Verify the listen interval was scheduled and then superseded by the
        // 7ms advertising deadline.
        let expected_adv_time = CLOCK_SYS_CLOCK_1US * 7000 + 10000;
        assert_eq!(
            writes_to(REG_SYSTEM_TICK_IRQ),
            [10000 + 50000, expected_adv_time],
            "listen interval then advertising deadline"
        );

        // Verify state transitioned to advertisement
        assert_eq!(
            *CURRENT_RF_STATE.lock(),
            RfOperationState::Advertising,
            "State should transition to advertisement"
        );
    }

    /// Tests mesh listening state with periodic advertising cycle.
    ///
    /// Verifies the periodic advertising logic:
    /// - Listen cycle count is incremented
    /// - Advertising is enabled based on interval ratio
    /// - Online status is enabled based on interval ratio
    /// - Random timing is applied to prevent collisions
    /// - State transitions to advertisement when scheduled
    #[test]
    fn test_handle_mesh_listening_state_periodic_advertising() {
        // Reset state for clean test
        reset_global_state();

        // Setup: No immediate advertising, but conditions for periodic advertising
        seed_registers(20000, 100000, 0x1234);
        BLE_ADVERTISING_ENABLED.set(false);
        MESH_DEVICE_ONLINE_STATUS.set(false);
        MESH_LISTEN_CYCLE_COUNT.set(ADV_INTERVAL2LISTEN_INTERVAL as u32 - 1); // Should trigger advertising

        // Execute function
        handle_mesh_listening_state::<crate::coex::TestRadioCoexistence>();

        // Verify the bridge-command handler ran for this path
        assert_bridge_command_handled_once();

        // Verify RF setup still happened for this path
        assert_mesh_listen_rf_setup(2, 0x12345678);

        // Verify listen cycle count was incremented
        assert_eq!(
            MESH_LISTEN_CYCLE_COUNT.get(),
            ADV_INTERVAL2LISTEN_INTERVAL as u32,
            "Listen cycle count should be incremented"
        );

        // Verify advertising was enabled (cycle count % ADV_INTERVAL2LISTEN_INTERVAL != 0)
        assert!(
            !BLE_ADVERTISING_ENABLED.get(), // Should be false when count % interval == 0
            "Advertising state should be determined by interval ratio"
        );

        // In this case, advertising should not be enabled, so state should transition to Adv for online status
        assert_eq!(
            *CURRENT_RF_STATE.lock(),
            RfOperationState::Advertising,
            "State should transition to advertisement for online status"
        );
    }

    /// Tests mesh listening state when continuing to listen.
    ///
    /// Verifies the case where the device continues listening:
    /// - No advertising is scheduled
    /// - No online status is needed
    /// - State remains in listen mode
    /// - Function returns early without state change
    #[test]
    fn test_handle_mesh_listening_state_continue_listening() {
        // Reset state for clean test
        reset_global_state();

        // Setup: Conditions for continuing to listen
        seed_registers(30000, 50000, 0x1234);
        BLE_ADVERTISING_ENABLED.set(false);
        MESH_DEVICE_ONLINE_STATUS.set(false);
        MESH_LISTEN_CYCLE_COUNT.set(1); // Will not trigger advertising or online status

        // Execute function
        handle_mesh_listening_state::<crate::coex::TestRadioCoexistence>();

        // Verify the bridge-command handler ran for this path
        assert_bridge_command_handled_once();

        // Verify RF setup ran for this path
        assert_mesh_listen_rf_setup(2, 0x12345678);

        // Verify listen cycle count was incremented
        assert_eq!(
            MESH_LISTEN_CYCLE_COUNT.get(),
            2,
            "Listen cycle count should be incremented"
        );

        // Verify advertising and online status determination
        let should_advertise = 2 % ADV_INTERVAL2LISTEN_INTERVAL as u32 != 0;
        let should_online_status = 2 % ONLINE_STATUS_INTERVAL2LISTEN_INTERVAL as u32 != 0;

        assert_eq!(
            BLE_ADVERTISING_ENABLED.get(),
            should_advertise,
            "Advertising state should match interval calculation"
        );
        assert_eq!(
            MESH_DEVICE_ONLINE_STATUS.get(),
            should_online_status,
            "Online status should match interval calculation"
        );

        // If neither advertising nor online status is enabled, state should remain Listen
        if !should_advertise && !should_online_status {
            assert_eq!(
                *CURRENT_RF_STATE.lock(),
                RfOperationState::MeshListening,
                "State should remain Listen when no action is needed"
            );
        } else {
            assert_eq!(
                *CURRENT_RF_STATE.lock(),
                RfOperationState::Advertising,
                "State should transition to Adv when action is needed"
            );
        }
    }

    /// Tests mesh listening state timing calculations.
    ///
    /// Verifies correct timing calculations for various scenarios:
    /// - Listen interval scheduling
    /// - Advertisement timing (7ms)
    /// - Random offset calculations for collision avoidance
    #[test]
    fn test_handle_mesh_listening_state_timing_calculations() {
        // Reset state for clean test
        reset_global_state();

        // Setup: Custom listen interval, entered at tick 15000
        seed_registers(15000, 60000, 0x5678);
        MESH_LISTEN_INTERVAL_US.set(75000); // 75ms
        BLE_ADVERTISING_ENABLED.set(false);
        MESH_DEVICE_ONLINE_STATUS.set(false);
        MESH_LISTEN_CYCLE_COUNT.set(ADV_INTERVAL2LISTEN_INTERVAL as u32); // Will trigger advertising

        // Execute function
        handle_mesh_listening_state::<crate::coex::TestRadioCoexistence>();

        // Verify the bridge-command handler ran for this path
        assert_bridge_command_handled_once();

        // The listen interval is scheduled first, so by the time the random
        // offset is applied the compare register already holds that deadline.
        let listen_deadline = 15000 + 75000;
        let random_offset = ((15000 ^ 0x5678) & 0x7fff) * CLOCK_SYS_CLOCK_1US;
        let expected_random_time = random_offset + listen_deadline;

        assert!(
            BLE_ADVERTISING_ENABLED.get(),
            "cycle count {ADV_INTERVAL2LISTEN_INTERVAL} should schedule advertising"
        );
        // Random offset calculation: ((tick ^ rnd) & 0x7fff) * CLOCK_SYS_CLOCK_1US + tick_irq
        assert_eq!(
            writes_to(REG_SYSTEM_TICK_IRQ),
            [listen_deadline, expected_random_time],
            "listen interval then randomised advertising deadline"
        );
    }

    /// Tests the "continue listening" logic when no action is needed.
    ///
    /// Verifies that when neither advertising nor online status is scheduled:
    /// - The function returns early (continues listening)
    /// - The state remains as Listen
    /// - The cycle count is still incremented
    /// - No state transitions occur
    #[test]
    fn test_handle_mesh_listening_state_continue_listening_no_action_needed() {
        // Reset state for clean test
        reset_global_state();

        // Setup: Conditions where no action is needed
        // Use cycle count that won't trigger advertising or online status
        // ADV_INTERVAL2LISTEN_INTERVAL = 4, ONLINE_STATUS_INTERVAL2LISTEN_INTERVAL = 8
        // So cycle count 7 will not trigger either (7 % 4 != 0, 7 % 8 != 0)
        seed_registers(40000, 70000, 0x9abc);
        MESH_LISTEN_CYCLE_COUNT.set(7);
        BLE_ADVERTISING_ENABLED.set(false);
        MESH_DEVICE_ONLINE_STATUS.set(false);

        // Execute function
        handle_mesh_listening_state::<crate::coex::TestRadioCoexistence>();

        // Verify the bridge-command handler ran for this path
        assert_bridge_command_handled_once();

        // Verify listen cycle count was incremented
        assert_eq!(
            MESH_LISTEN_CYCLE_COUNT.get(),
            8,
            "Listen cycle count should be incremented from 7 to 8"
        );

        // Verify that after incrementing, neither advertising nor online status is enabled
        // 8 % 4 = 0, so advertising should be false
        // 8 % 8 = 0, so online status should be false
        assert!(
            !BLE_ADVERTISING_ENABLED.get(),
            "Advertising should not be enabled when cycle count % 4 == 0"
        );
        assert!(
            !MESH_DEVICE_ONLINE_STATUS.get(),
            "Online status should not be enabled when cycle count % 8 == 0"
        );

        // Most importantly: state should remain Listen (no transition to Adv)
        // This verifies the early return logic at line 226
        assert_eq!(
            *CURRENT_RF_STATE.lock(),
            RfOperationState::MeshListening,
            "State should remain Listen when no action is needed (early return at line 226)"
        );

        // Verify that RF operations were called for setup, even when continuing to listen
        // rf_stop_trx is called twice: once in handle_mesh_listening_state and once in configure_rf_for_mesh_listening
        assert_mesh_listen_rf_setup(2, 0x12345678);
    }

    /// Tests the flow when online status is already scheduled (line 203 if statement is false).
    ///
    /// Verifies that when MESH_DEVICE_ONLINE_STATUS is already true:
    /// - The if statement at line 203 is skipped entirely
    /// - No cycle count increment occurs
    /// - No advertising/online status calculations are performed
    /// - The function goes directly to the default transition to advertisement state
    /// - State transitions to RfOperationState::Advertising
    #[test]
    fn test_handle_mesh_listening_state_online_status_already_scheduled() {
        // Reset state for clean test
        reset_global_state();

        // Setup: Online status is already scheduled (this is the key difference)
        // This will cause the if statement at line 203 to be false
        seed_registers(45000, 80000, 0xdef0);
        MESH_DEVICE_ONLINE_STATUS.set(true);
        BLE_ADVERTISING_ENABLED.set(false);
        MESH_LISTEN_CYCLE_COUNT.set(5); // Arbitrary value

        // Execute function
        handle_mesh_listening_state::<crate::coex::TestRadioCoexistence>();

        // Verify the bridge-command handler ran for this path
        assert_bridge_command_handled_once();

        // Verify that the cycle count was NOT incremented since the if statement was skipped
        assert_eq!(
            MESH_LISTEN_CYCLE_COUNT.get(),
            5,
            "Listen cycle count should NOT be incremented when online status is already scheduled"
        );

        // Verify that advertising and online status flags were NOT modified
        // They should remain as they were set before the function call
        assert!(
            !BLE_ADVERTISING_ENABLED.get(),
            "Advertising flag should remain unchanged when online status is already scheduled"
        );
        assert!(
            MESH_DEVICE_ONLINE_STATUS.get(),
            "Online status flag should remain unchanged when already scheduled"
        );

        // Most importantly: state should transition to Adv (default path)
        // This verifies that the function skipped the if statement and went to line 230
        assert_eq!(
            *CURRENT_RF_STATE.lock(),
            RfOperationState::Advertising,
            "State should transition to Adv when online status is already scheduled (default path)"
        );

        // Verify that RF operations were still called for setup
        assert_mesh_listen_rf_setup(2, 0x12345678);

        // Verify that the listen interval was scheduled and nothing else
        // (this always happens, and the online-status branch was skipped)
        assert_eq!(
            writes_to(REG_SYSTEM_TICK_IRQ),
            [45000 + 100000], // 100000 is default from reset_global_state
            "only the listen interval should be armed"
        );
    }
}
