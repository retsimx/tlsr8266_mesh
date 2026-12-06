//! Host tests for the re-pair hardware side.
//!
//! These drive the real platform code against the host fakes: flash, the clock,
//! AES and the radio's MMIO bank. The pure protocol tests live with the state
//! machine in [`super::fsm`].

use super::*;
use crate::api::PlatformEvent;
use crate::mesh::addressing::{set_device_address, set_validation_pending, validation_pending};
use crate::mesh::persistence::PAIR_CONFIG_VALID_FLAG;
use crate::mesh::queues;
use crate::mesh::security::{set_current_access_code, set_paired_login};
use crate::test_product::{take_events, TestProduct};
use crate::uart::queues::TX_CHANNEL;
use crate::{
    current_access_code, is_mesh_pair_enabled, pair_credentials_snapshot,
    reset_radio_state_for_test, set_mesh_pair_enabled, set_pair_config_mesh_credentials,
    set_pair_credentials,
};
use core::sync::atomic::Ordering;
use mesh_protocol::platform::{INTERNAL_PAR_RETRANSMIT_COUNT, INTERNAL_PAR_SEND_ACK};
use mesh_protocol::uart::UartMsg;
use tlsr8266_hal::common::sync::CriticalSectionMutexGuard;
use tlsr8266_hal::drivers::flash::fake_flash::FakeFlash;
use tlsr8266_hal::mcu::clock::{fake_clock, CLOCK_SYS_CLOCK_1US};
use tlsr8266_radio::host_mmio::{FakeMmio, FLD_RF_IRQ_MASK, REG_BASE_ADDR};
use tlsr8266_radio::{access_code, flash_config_index, set_ble_connected, set_flash_config_index};

/// Flash base of the pairing sector in the factory radio configuration.
const PAIRING_BASE: u32 = 0x77000;

/// `reg_system_tick`: the free-running tick `clock_time()` reads.
const REG_SYSTEM_TICK: u32 = 0x740;

/// Ticks in one broadcast interval, at the HAL's 32 ticks/us.
const INTERVAL_TICKS: u32 = MESH_PAIR_CMD_INTERVAL * 1000 * CLOCK_SYS_CLOCK_1US;

/// The HAL host seams are process-wide singletons, so every test that
/// observes them starts from a known-empty bank and tick count.
fn reset_fakes() {
    FakeMmio::reset();
    fake_clock::reset();
    FakeFlash::reset();
}

/// Restore the pairing machine, the radio queues, every radio/platform static and
/// the recorded product events between host tests.
fn reset_for_test() {
    reset_radio_state_for_test();
    queues::reset_for_test();
    let _ = take_events();
}

/// The pairing events the product received since the last call.
fn take_pairing_events() -> Vec<PairingEvent, 16> {
    let mut out = Vec::new();
    for event in take_events() {
        if let PlatformEvent::Pairing(event) = event {
            let _ = out.push(event);
        }
    }
    out
}

/// Borrow the pairing state for one field access.
///
/// Every use is a single statement (`pair().field = value;` or an
/// assertion), so the temporary guard is always released before the next
/// call that locks [`MESH_PAIR`].
fn pair() -> CriticalSectionMutexGuard<'static, MeshPairFsm> {
    MESH_PAIR.lock()
}

/// Arm the machine the way `mesh_pair_init` does, with a broadcast due.
fn arm_pairing() {
    mesh_pair_init();
    fake_clock::set_ticks(1_000);
    pair().mesh_pair_time = 1_000;
}

/// `reg_dma_tx_rptr` / `reg_dma_tx_wptr`: the DMA TX ring pointers that
/// `is_add_packet_buf_ready` and `rf_link_add_tx_packet` read.
const REG_DMA_TX_RPTR: u32 = 0x52a;
const REG_DMA_TX_WPTR: u32 = 0x52b;
/// `reg_dma_tx_fifo`: the DMA TX queue registration write.
const REG_DMA_TX_FIFO: u32 = 0x52c;

/// Leave `used` slots occupied in the DMA TX ring, then forget the writes
/// that seeding produced.
fn seed_tx_ring(used: u8) {
    FakeMmio::set_reg8(REG_DMA_TX_RPTR, 0);
    FakeMmio::set_reg8(REG_DMA_TX_WPTR, used);
    FakeMmio::clear_writes();
}

/// How many writes the bank recorded at `addr`.
fn writes_at(addr: u32) -> usize {
    FakeMmio::writes()
        .iter()
        .filter(|write| write.addr == addr | REG_BASE_ADDR)
        .count()
}

/// A product whose event handler proves the credential-switch event runs with
/// no critical section and no pairing lock held, and with the radio already
/// re-tuned.
///
/// `save_and_apply` used to wrap the flash write, the radio re-tune, the
/// product callback and the 1 ms settle delay in one `critical_section::with`.
/// The host build can see that window: `tlsr8266_hal::common::sync::cs_depth`
/// reads the HAL's one depth counter. The probe records the depth it observed,
/// so a guard held across the event fails the test mechanically instead of
/// merely being documented. The host `CriticalSectionMutex::lock` aborts on a
/// re-entrant acquisition, so an inherited pairing guard fails here too.
struct ProbeProduct;

mod unlocked_event {
    use super::*;
    use core::sync::atomic::{AtomicU32, AtomicU8};

    pub static CALLS: AtomicU32 = AtomicU32::new(0);
    pub static PROVISIONED: AtomicU32 = AtomicU32::new(0);
    /// Access-code (`0x408`) writes already in the MMIO log when the event ran.
    pub static ACCESS_CODE_WRITES: AtomicU32 = AtomicU32::new(0);
    /// Stale-RX (`0xf20`) writes already in the MMIO log when the event ran.
    pub static RX_CLEAR_WRITES: AtomicU32 = AtomicU32::new(0);
    /// `cs_depth()` captured by the test just before it drives the effect.
    pub static BASE_DEPTH: AtomicU8 = AtomicU8::new(0);
    /// `cs_depth()` observed from inside the event handler.
    pub static CALLBACK_DEPTH: AtomicU8 = AtomicU8::new(0);

    pub fn record(event: PlatformEvent) {
        let depth = tlsr8266_hal::common::sync::cs_depth();
        CALLBACK_DEPTH.store(depth, Ordering::Relaxed);
        // Compared against the captured baseline, not a literal `0`: a test that
        // panicked inside a `critical_section::with` earlier in this process
        // would leak a level, and only the delta is meaningful.
        assert_eq!(
            depth,
            BASE_DEPTH.load(Ordering::Relaxed),
            "the credentials event must run outside any critical section"
        );

        CALLS.fetch_add(1, Ordering::Relaxed);
        if event
            == PlatformEvent::Pairing(PairingEvent::CredentialsChanged(
                CredentialChange::Provisioned,
            ))
        {
            PROVISIONED.fetch_add(1, Ordering::Relaxed);
        }
        // Statement order, observed from the inside: the radio has already been
        // retuned, and the stale-RX clear has not happened yet.
        ACCESS_CODE_WRITES.store(writes_at(0x408) as u32, Ordering::Relaxed);
        RX_CLEAR_WRITES.store(writes_at(0xf20) as u32, Ordering::Relaxed);

        // Every lock in the switch path must be free here.
        drop(MESH_PAIR.lock());
        let _ = pair_credentials_snapshot(); // PAIR_STATE
    }

    /// Zero the counters. Call after `reset_for_test`.
    pub fn install() {
        CALLS.store(0, Ordering::Relaxed);
        PROVISIONED.store(0, Ordering::Relaxed);
        ACCESS_CODE_WRITES.store(0, Ordering::Relaxed);
        RX_CLEAR_WRITES.store(0, Ordering::Relaxed);
        BASE_DEPTH.store(0, Ordering::Relaxed);
        CALLBACK_DEPTH.store(0, Ordering::Relaxed);
    }
}

impl Product for ProbeProduct {
    type GattId = ();

    const PROFILE: &'static [crate::api::ProductAttribute<Self::GattId>] = &[];

    fn on_mesh(_request: crate::api::MeshRequest, _response: &mut crate::api::MeshResponse) {}

    fn on_event(event: PlatformEvent) {
        unlocked_event::record(event);
    }
}

/// A product that snapshots the node table from inside the credential event.
///
/// The table seen here is the table the product will act on, so a rebuild that
/// happened after delivery (or not at all) is visible mechanically.
struct NodeTableProbeProduct;

mod node_table_probe {
    use super::*;
    use core::sync::atomic::{AtomicBool, AtomicU8};

    /// Set when the `Provisioned` event reached the product.
    pub static PROVISIONED: AtomicBool = AtomicBool::new(false);
    /// `MESH_NODE_MAX` observed at delivery time.
    pub static MAX: AtomicU8 = AtomicU8::new(u8::MAX);
    /// Self slot observed at delivery time.
    pub static SELF_ADDR: AtomicU8 = AtomicU8::new(0);
    pub static SELF_PAR0: AtomicU8 = AtomicU8::new(0);
    pub static SELF_PAR1: AtomicU8 = AtomicU8::new(0);

    pub fn record(event: PlatformEvent) {
        if event
            != PlatformEvent::Pairing(PairingEvent::CredentialsChanged(
                CredentialChange::Provisioned,
            ))
        {
            return;
        }
        PROVISIONED.store(true, Ordering::Relaxed);
        MAX.store(
            crate::mesh::node::MESH_NODE_MAX.load(Ordering::Relaxed),
            Ordering::Relaxed,
        );
        let st = crate::mesh::node::MESH_NODE_ST.lock();
        SELF_ADDR.store(st[0].val.dev_adr, Ordering::Relaxed);
        SELF_PAR0.store(st[0].val.par[0], Ordering::Relaxed);
        SELF_PAR1.store(st[0].val.par[1], Ordering::Relaxed);
    }

    /// Forget the previous delivery.
    pub fn reset() {
        PROVISIONED.store(false, Ordering::Relaxed);
        MAX.store(u8::MAX, Ordering::Relaxed);
        SELF_ADDR.store(0, Ordering::Relaxed);
        SELF_PAR0.store(0, Ordering::Relaxed);
        SELF_PAR1.store(0, Ordering::Relaxed);
    }
}

impl Product for NodeTableProbeProduct {
    type GattId = ();

    const PROFILE: &'static [crate::api::ProductAttribute<Self::GattId>] = &[];

    fn on_mesh(_request: crate::api::MeshRequest, _response: &mut crate::api::MeshResponse) {}

    fn on_event(event: PlatformEvent) {
        node_table_probe::record(event);
    }
}

// --- mesh_pair_init Tests ---

/// Tests mesh_pair_init sets proper values
#[test]
fn test_mesh_pair_init() {
    // Setup
    reset_for_test();
    set_mesh_pair_enabled(false);

    // Execute
    mesh_pair_init();

    // Verify
    assert!(is_mesh_pair_enabled());
    assert_eq!(pair().mesh_pair_cmd_interval, MESH_PAIR_CMD_INTERVAL);
    assert_eq!(pair().mesh_pair_timeout, MESH_PAIR_TIMEOUT);
}

/// `mesh_pair_init` takes the credentials the broadcast machine will send
/// from the SDK's pairing state, and the flag it gates on.
#[test]
fn test_mesh_pair_init_seeds_credentials_and_flag() {
    // Setup
    reset_for_test();
    let mut credentials = pair_credentials_snapshot();
    credentials.pair_nn = [1; 16];
    credentials.pair_pass = [2; 16];
    credentials.pair_ltk_mesh = [3; 16];
    set_pair_credentials(credentials);
    set_pair_setting_flag(PairSetState::PairSetMeshTxStart);

    // Execute
    mesh_pair_init();

    // Verify
    assert_eq!(pair().pair_setting_flag(), PairSetState::PairSetMeshTxStart);
    assert_eq!(pair().mesh_name, [1; 16]);
    assert_eq!(pair().mesh_pwd, [2; 16]);
    assert_eq!(pair().mesh_ltk, [3; 16]);
}

// --- mesh_pair_proc_effect Tests ---

/// The immediate-effect command: credentials are persisted, the radio is
/// re-tuned to the new access code and the node table is cleared.
#[test]
fn test_mesh_pair_proc_effect_with_effect_new_mesh() {
    // Setup
    reset_for_test();
    set_validation_pending(false);
    set_mesh_pair_enabled(false);
    set_current_access_code(0x12345678);
    set_ble_connected(true);
    set_paired_login(true);
    set_device_address(0x0001);
    pair().effect_new_mesh = 1;

    reset_fakes();
    seed_tx_ring(0);
    FakeMmio::set_reg16(0xf20, 0);

    // Execute
    mesh_pair_proc_effect::<TestProduct>();

    // Verify: the credentials were written through the real save path at
    // the next 64-byte slot, and the switch cleared the pending RX interrupt.
    assert_eq!(pair().effect_new_mesh, 0);
    assert_eq!(pair().effect_new_mesh_delay_time, 0);
    assert_eq!(
        flash_config_index(),
        Some(0x40),
        "the real save path advances the wear-levelling slot"
    );
    let mut header = [0u8; 16];
    FakeFlash::read_slice(PAIRING_BASE + 0x40, &mut header);
    assert_eq!(header[0], PAIR_CONFIG_VALID_FLAG);
    assert_eq!(header[15], PAIR_CONFIG_VALID_FLAG);
    assert_eq!(
        FakeFlash::erase_count(PAIRING_BASE),
        0,
        "a slot inside the sector is written without erasing"
    );
    assert_eq!(
        take_pairing_events().as_slice(),
        &[PairingEvent::CredentialsChanged(
            CredentialChange::Provisioned
        )],
        "the mesh switch must clear the online status through the product event"
    );
    assert_eq!(
        FakeMmio::reg16(0xf20),
        FLD_RF_IRQ_MASK::IRQ_RX.bits(),
        "the pending RX interrupt must be acknowledged during the mesh switch"
    );
}

/// The radio register writes of a credential switch, in the order they were
/// made: `S` a transceiver stop (`reg_rf_mode_control` = `0x80`), `A` the
/// access code, `C` the RX interrupt clear.
fn credential_switch_radio_writes() -> Vec<char, 16> {
    let mut out = Vec::new();
    for write in FakeMmio::writes() {
        let kind = match write.addr & !REG_BASE_ADDR {
            0xf00 if write.value == 0x80 => 'S',
            0x408 => 'A',
            0xf20 => 'C',
            _ => continue,
        };
        let _ = out.push(kind);
    }
    out
}

/// Set up the immediate-effect command of a logged-in, connected node.
fn arm_immediate_credential_switch() {
    reset_for_test();
    set_validation_pending(false);
    set_mesh_pair_enabled(false);
    set_current_access_code(0x12345678);
    set_ble_connected(true);
    set_paired_login(true);
    set_device_address(0x0001);
    pair().effect_new_mesh = 1;

    reset_fakes();
    seed_tx_ring(0);
    FakeMmio::set_reg16(0xf20, 0);
}

/// Regression (issue 126): the credential switch runs in the main loop with
/// the provisioning phone still connected. Inside a connection event its RX
/// interrupt clear discarded a packet the radio was about to acknowledge, and
/// its access-code write took the radio off the connection mid-event. Both
/// writes must stop the transceiver first, so that nothing is acknowledged and
/// the central retransmits.
#[test]
fn test_credential_switch_closes_an_open_receive_window_before_each_radio_write() {
    arm_immediate_credential_switch();
    tlsr8266_radio::set_receive_window_open(true);
    FakeMmio::clear_writes();

    mesh_pair_proc_effect::<TestProduct>();

    assert_eq!(
        credential_switch_radio_writes().as_slice(),
        &['S', 'A', 'S', 'C'],
        "stop, access code, stop, RX interrupt clear"
    );
    assert_eq!(pair().effect_new_mesh, 0, "the switch itself completed");

    tlsr8266_radio::set_receive_window_open(false);
    let _ = take_pairing_events();
}

/// Outside a receive window the switch leaves the transceiver alone: the mesh
/// listening between connection events is not interrupted.
#[test]
fn test_credential_switch_leaves_the_transceiver_alone_outside_a_receive_window() {
    arm_immediate_credential_switch();
    tlsr8266_radio::set_receive_window_open(false);
    FakeMmio::clear_writes();

    mesh_pair_proc_effect::<TestProduct>();

    assert_eq!(
        credential_switch_radio_writes().as_slice(),
        &['A', 'C'],
        "access code, then the RX interrupt clear, and no stop"
    );

    let _ = take_pairing_events();
}

/// The delayed-effect window expired while the device is still inside a
/// default-mesh window: the persisted key is re-read instead.
#[test]
fn test_mesh_pair_proc_effect_with_delay_exceeded() {
    // Setup
    reset_for_test();
    set_validation_pending(false);
    set_mesh_pair_enabled(false);
    set_current_access_code(0x12345678);
    set_ble_connected(true);
    set_paired_login(true);
    set_device_address(0x0001);

    // The blank pairing sector means `pair_load_key` falls back to the
    // configured default credentials; seed distinct ones so the reload is
    // observable rather than looking like untouched state.
    set_pair_config_mesh_credentials([0xA1; 16], [0xA2; 16], [0xA3; 16]);

    pair().effect_new_mesh = 0;
    pair().effect_new_mesh_delay_time = 1000;
    pair().mesh_pair_cmd_interval = 500;

    reset_fakes();
    // The 500 ms interval (16_000_000 ticks) has elapsed since the delay ref.
    fake_clock::set_ticks(1000 + 500 * 1000 * 32 + 1);
    seed_tx_ring(0);
    FakeMmio::set_reg16(0xf20, 0);

    // Execute
    mesh_pair_proc_effect::<TestProduct>();

    // Verify
    assert_eq!(pair().effect_new_mesh_delay_time, 0);
    assert_eq!(
        FakeMmio::reg16(0xf20),
        FLD_RF_IRQ_MASK::IRQ_RX.bits(),
        "the pending RX interrupt must be acknowledged during the mesh switch"
    );
    assert_eq!(
        flash_config_index(),
        Some(0x40),
        "the expired window persists the buffered credentials"
    );
}

/// Tests mesh_pair_proc_effect with no effect needed
#[test]
fn test_mesh_pair_proc_effect_no_effect() {
    // Setup
    reset_for_test();
    pair().effect_new_mesh = 0;
    pair().effect_new_mesh_delay_time = 1000;
    pair().mesh_pair_cmd_interval = 500;

    reset_fakes();
    // Park the clock at the delay reference: nothing has elapsed yet.
    fake_clock::set_ticks(1000);

    // Execute
    mesh_pair_proc_effect::<TestProduct>();

    // Verify - nothing should change
    assert_eq!(pair().effect_new_mesh_delay_time, 1000);
}

// --- mesh_device_address_validation_completed Tests ---

/// Tests mesh_device_address_validation_completed with mesh pair enabled
#[test]
fn test_mesh_device_address_validation_completed_pair_enabled() {
    // Setup
    reset_fakes();
    reset_for_test();
    set_validation_pending(true);
    set_mesh_pair_enabled(true);
    set_flash_config_index(10);

    // Execute
    mesh_device_address_validation_completed();

    // Verify: the validation flag byte in the stored header is cleared.
    assert!(!validation_pending());
    let addr = (PAIRING_BASE as i32 + 10 + 1) as u32;
    let mut cleared = [0xFFu8; 1];
    FakeFlash::read_slice(addr, &mut cleared);
    assert_eq!(
        cleared[0], 0x00,
        "byte [1] of the config header must be programmed to zero"
    );
}

/// Tests mesh_device_address_validation_completed without mesh pair
#[test]
fn test_mesh_device_address_validation_completed_pair_disabled() {
    // Setup
    reset_for_test();
    set_validation_pending(true);
    set_mesh_pair_enabled(false);

    // Execute
    mesh_device_address_validation_completed();

    // Verify
    assert!(!validation_pending());
}

// --- mesh_pair_cb Tests ---

/// Tests mesh_pair_cb with MeshPairName1
#[test]
fn test_mesh_pair_cb_name1() {
    // Setup
    reset_for_test();
    let params: Vec<u8, 10> = Vec::from_slice(&[0, 1, 2, 3, 4, 5, 6, 7, 8, 9]).unwrap();
    fake_clock::set_ticks(1000);

    // Execute
    mesh_pair_cb(&params);

    // Verify
    assert_eq!(pair().mesh_pair_start_time, 1001);
    assert_eq!(&pair().new_mesh_name[0..8], &[1, 2, 3, 4, 5, 6, 7, 8]);
    assert!(
        take_pairing_events().is_empty(),
        "a received chunk must not touch flash, the radio or the product"
    );
}

/// Tests mesh_pair_cb with MeshPairName2
#[test]
fn test_mesh_pair_cb_name2() {
    // Setup
    reset_for_test();
    let params: Vec<u8, 10> = Vec::from_slice(&[1, 11, 12, 13, 14, 15, 16, 17, 18]).unwrap();

    // Execute
    mesh_pair_cb(&params);

    // Verify
    assert_eq!(
        &pair().new_mesh_name[8..16],
        &[11, 12, 13, 14, 15, 16, 17, 18]
    );
}

/// Tests mesh_pair_cb with MeshPairPwd1
#[test]
fn test_mesh_pair_cb_pwd1() {
    // Setup
    reset_for_test();
    let params: Vec<u8, 10> = Vec::from_slice(&[2, 21, 22, 23, 24, 25, 26, 27, 28]).unwrap();

    // Execute
    mesh_pair_cb(&params);

    // Verify
    assert_eq!(
        &pair().new_mesh_pwd[0..8],
        &[21, 22, 23, 24, 25, 26, 27, 28]
    );
}

/// Tests mesh_pair_cb with MeshPairPwd2
#[test]
fn test_mesh_pair_cb_pwd2() {
    // Setup
    reset_for_test();
    let params: Vec<u8, 10> = Vec::from_slice(&[3, 31, 32, 33, 34, 35, 36, 37, 38]).unwrap();

    // Execute
    mesh_pair_cb(&params);

    // Verify
    assert_eq!(
        &pair().new_mesh_pwd[8..16],
        &[31, 32, 33, 34, 35, 36, 37, 38]
    );
}

/// Tests mesh_pair_cb with MeshPairLtk1
#[test]
fn test_mesh_pair_cb_ltk1() {
    // Setup
    reset_for_test();
    let params: Vec<u8, 10> = Vec::from_slice(&[4, 41, 42, 43, 44, 45, 46, 47, 48]).unwrap();

    // Execute
    mesh_pair_cb(&params);

    // Verify
    assert_eq!(
        &pair().new_mesh_ltk[0..8],
        &[41, 42, 43, 44, 45, 46, 47, 48]
    );
}

/// Tests mesh_pair_cb with MeshPairLtk2
#[test]
fn test_mesh_pair_cb_ltk2() {
    // Setup
    reset_for_test();
    let params: Vec<u8, 10> = Vec::from_slice(&[5, 51, 52, 53, 54, 55, 56, 57, 58]).unwrap();

    // Execute
    mesh_pair_cb(&params);

    // Verify
    assert_eq!(
        &pair().new_mesh_ltk[8..16],
        &[51, 52, 53, 54, 55, 56, 57, 58]
    );
}

/// Tests mesh_pair_cb with MeshPairEffectDelay
#[test]
fn test_mesh_pair_cb_effect_delay() {
    // Setup
    reset_for_test();
    pair().default_mesh_time_ref = 500;
    pair().mesh_pair_cmd_interval = 250;
    let params: Vec<u8, 10> = Vec::from_slice(&[6, 0, 0, 0, 0, 0, 0, 0, 0]).unwrap();
    fake_clock::set_ticks(2000);

    // Execute
    mesh_pair_cb(&params);

    // Verify
    assert_eq!(pair().effect_new_mesh_delay_time, 2001);
    assert_eq!(pair().default_mesh_time, 500); // 250 * 2
}

/// Tests mesh_pair_cb with MeshPairEffect
#[test]
fn test_mesh_pair_cb_effect() {
    // Setup
    reset_for_test();
    let params: Vec<u8, 10> = Vec::from_slice(&[7, 0, 0, 0, 0, 0, 0, 0, 0]).unwrap();

    // Execute
    mesh_pair_cb(&params);

    // Verify
    assert_eq!(pair().effect_new_mesh, 1);
}

/// Tests mesh_pair_cb with MeshPairDefaultMesh
#[test]
fn test_mesh_pair_cb_default_mesh() {
    // Setup
    reset_for_test();
    let params: Vec<u8, 10> = Vec::from_slice(&[8, 5, 0, 0, 0, 0, 0, 0, 0]).unwrap();
    fake_clock::set_ticks(3000);

    // Execute
    mesh_pair_cb(&params);

    // Verify
    assert_eq!(pair().default_mesh_effect_delay_ref, 3001);
    assert_eq!(pair().default_mesh_time, 5000); // 5 * 1000
}

/// Tests mesh_pair_cb with invalid command
#[test]
fn test_mesh_pair_cb_invalid_command() {
    // Setup
    reset_for_test();
    pair().default_mesh_time_ref = 100;
    let params: Vec<u8, 10> = Vec::from_slice(&[99, 0, 0, 0, 0, 0, 0, 0, 0]).unwrap();
    fake_clock::set_ticks(4000);

    // Execute - should return early without panic
    mesh_pair_cb(&params);

    // Verify - no credential state should change, but the command still
    // keeps the default-mesh window alive (it always did).
    assert_eq!(pair().mesh_pair_start_time, 0);
    assert_eq!(pair().default_mesh_time_ref, 4001);
    assert_eq!(pair().new_mesh_name, [0; 16]);
}

/// Tests mesh_pair_cb updates default_mesh_time_ref when it's set
#[test]
fn test_mesh_pair_cb_updates_default_mesh_time_ref() {
    // Setup
    reset_for_test();
    pair().default_mesh_time_ref = 100;
    let params: Vec<u8, 10> = Vec::from_slice(&[1, 1, 2, 3, 4, 5, 6, 7, 8]).unwrap();
    fake_clock::set_ticks(5000);

    // Execute
    mesh_pair_cb(&params);

    // Verify
    assert_eq!(pair().default_mesh_time_ref, 5001);
}

// --- mesh_cmd_notify Tests ---

/// Tests mesh_cmd_notify when BLE is not connected
#[test]
fn test_mesh_cmd_notify_ble_not_connected() {
    // Setup
    reset_for_test();
    set_ble_connected(false);
    set_paired_login(true);
    set_device_address(0x1234);

    let params: Vec<u8, 10> = Vec::from_slice(&[1, 2, 3]).unwrap();

    // Execute
    let result = mesh_cmd_notify::<TestProduct>(0x10, &params, 0x1234);

    // Verify
    assert_eq!(result, -1);
}

/// Tests mesh_cmd_notify when pair login is not ok
#[test]
fn test_mesh_cmd_notify_pair_login_not_ok() {
    // Setup
    reset_for_test();
    set_ble_connected(true);
    set_paired_login(false);
    set_device_address(0x1234);

    let params: Vec<u8, 10> = Vec::from_slice(&[1, 2, 3]).unwrap();

    // Execute
    let result = mesh_cmd_notify::<TestProduct>(0x10, &params, 0x1234);

    // Verify
    assert_eq!(result, -1);
}

/// `Vec<u8, 10>` makes the `p.len() > 10` guard unreachable, so a full
/// ten-byte parameter block is still accepted and queued.
#[test]
fn test_mesh_cmd_notify_params_too_long() {
    // Setup
    reset_for_test();
    set_ble_connected(true);
    set_paired_login(true);
    set_device_address(0x1234);

    let params: Vec<u8, 10> = Vec::from_slice(&[1, 2, 3, 4, 5, 6, 7, 8, 9, 10]).unwrap();

    reset_fakes();
    seed_tx_ring(0);

    // Execute
    let result = mesh_cmd_notify::<TestProduct>(0x10, &params, 0x1234);

    // With Vec<u8, 10>, the length can never exceed 10, so the early return
    // is unreachable and the notification is queued instead.
    assert_eq!(result, 0);
    assert_eq!(writes_at(REG_DMA_TX_FIFO), 2, "empty marker plus packet");
}

/// Tests mesh_cmd_notify with successful notification
#[test]
fn test_mesh_cmd_notify_success() {
    // Setup
    reset_for_test();
    set_ble_connected(true);
    set_paired_login(true);
    set_device_address(0x1234);

    let params: Vec<u8, 10> = Vec::from_slice(&[1, 2, 3]).unwrap();

    reset_fakes();
    seed_tx_ring(0);

    // Execute
    let result = mesh_cmd_notify::<TestProduct>(0x10, &params, 0x1234);

    // Verify: the notification reached the DMA TX queue.
    assert_eq!(result, 0);
    assert_eq!(writes_at(REG_DMA_TX_FIFO), 2, "empty marker plus packet");
}

/// Tests mesh_cmd_notify when the DMA ring has no free slot.
#[test]
fn test_mesh_cmd_notify_buffer_not_ready() {
    // Setup
    reset_for_test();
    set_ble_connected(true);
    set_paired_login(true);
    set_device_address(0x1234);

    let params: Vec<u8, 10> = Vec::from_slice(&[1, 2, 3]).unwrap();

    reset_fakes();
    // Three slots in use: `is_add_packet_buf_ready` reports false.
    seed_tx_ring(3);

    // Execute
    let result = mesh_cmd_notify::<TestProduct>(0x10, &params, 0x1234);

    // Verify
    assert_eq!(result, -1);
    assert_eq!(writes_at(REG_DMA_TX_FIFO), 0, "nothing may be queued");
}

// --- mesh_pair_complete_notify Tests ---

/// Tests mesh_pair_complete_notify
#[test]
fn test_mesh_pair_complete_notify() {
    // Setup
    reset_for_test();
    set_ble_connected(true);
    set_paired_login(true);
    set_device_address(0x5678);

    reset_fakes();
    seed_tx_ring(0);

    // Execute
    let result = mesh_pair_complete_notify::<TestProduct>();

    // Verify: the completion notification reached the DMA TX queue.
    assert_eq!(result, 0);
    assert_eq!(writes_at(REG_DMA_TX_FIFO), 2, "empty marker plus packet");
}

// --- safe_effect_new_mesh_finish Tests ---

/// Tests safe_effect_new_mesh_finish clears state
#[test]
fn test_safe_effect_new_mesh_finish() {
    // Setup
    reset_for_test();
    pair().new_mesh_name = [1; 16];
    pair().new_mesh_pwd = [2; 16];
    pair().new_mesh_ltk = [3; 16];
    pair().mesh_pair_start_time = 1000;
    set_pair_setting_flag(PairSetState::PairSetting);

    // Execute
    safe_effect_new_mesh_finish();

    // Verify
    assert_eq!(pair().new_mesh_name, [0; 16]);
    assert_eq!(pair().new_mesh_pwd, [0; 16]);
    assert_eq!(pair().new_mesh_ltk, [0; 16]);
    assert_eq!(pair().mesh_pair_start_time, 0);
    assert_eq!(pair_setting_flag(), PairSetState::PairSetted);
}

// --- save / reload path Tests ---

/// Device back in its default-mesh window: the pairing sector is left alone
/// and the persisted key is re-read instead.
#[test]
fn test_save_effect_new_mesh_default_mesh_active() {
    // Setup
    reset_for_test();
    set_validation_pending(false);
    set_ble_connected(true);
    set_paired_login(true);
    set_device_address(0x0001);
    // Distinct configured defaults, so the real `pair_load_key` fallback is
    // observable rather than looking like untouched state.
    set_pair_config_mesh_credentials([0xB1; 16], [0xB2; 16], [0xB3; 16]);
    pair().default_mesh_time_ref = 1000; // Set to non-zero
                                         // The delayed-effect window has expired, so the save is due.
    pair().effect_new_mesh_delay_time = 1000;
    pair().mesh_pair_cmd_interval = 500;
    // A stale table with a published on/off byte, and a host listening for the
    // self observation the reload republishes.
    crate::mesh::node::reset_for_test();
    crate::mesh::node::MESH_NODE_ST.lock()[0].val.par = [1, 0xff];
    crate::mesh::observations::set_enabled(true);
    crate::uart::queues::reset_for_test();
    reset_fakes();
    fake_clock::set_ticks(1000 + INTERVAL_TICKS as u64 + 1);
    seed_tx_ring(0);

    // Execute
    mesh_pair_proc_effect::<TestProduct>();

    // Verify: no slot was consumed in the pairing sector, the saved key was
    // reloaded and the node table was rebuilt around this device.
    assert_eq!(pair().default_mesh_time_ref, 0);
    assert_eq!(pair().mesh_pair_start_time, 0);
    assert_eq!(
        flash_config_index(),
        None,
        "a blank pairing sector has no configuration record"
    );
    assert_eq!(
        FakeFlash::erase_count(PAIRING_BASE),
        0,
        "no erase may happen inside a default-mesh window"
    );
    assert_eq!(
        pair_credentials_snapshot().pair_nn,
        [0xB1; 16],
        "the persisted key is re-read"
    );
    assert_eq!(
        take_pairing_events().as_slice(),
        &[PairingEvent::CredentialsChanged(CredentialChange::Reloaded)],
        "the product is told the table is already rebuilt"
    );

    // The same rebuild republished self to the host: exactly one frame carrying
    // self's address and the on/off byte from the preserved `par[0]`.
    assert_eq!(TX_CHANNEL.len(), 1, "exactly one self NodeStatus frame");
    let msg = TX_CHANNEL.try_receive().expect("one self NodeStatus frame");
    assert_eq!(msg.data[2], u8::from(UartMsg::NodeStatus));
    assert_eq!(&msg.data[3..6], &[0x01, 1, 1]);
    assert_eq!(msg.data[6], 0, "exactly one observation entry");
}

/// Device address validation still pending: the pairing sector is left alone.
#[test]
fn test_save_effect_new_mesh_validation_pending() {
    // Setup
    reset_for_test();
    set_validation_pending(true);
    set_ble_connected(true);
    set_paired_login(true);
    set_device_address(0x0001);
    set_pair_config_mesh_credentials([0xC1; 16], [0xC2; 16], [0xC3; 16]);
    pair().default_mesh_time_ref = 0;
    pair().effect_new_mesh_delay_time = 1000;
    pair().mesh_pair_cmd_interval = 500;
    reset_fakes();
    fake_clock::set_ticks(1000 + INTERVAL_TICKS as u64 + 1);
    seed_tx_ring(0);

    // Execute
    mesh_pair_proc_effect::<TestProduct>();

    // Verify: the persisted key is re-read and nothing is written.
    assert_eq!(
        flash_config_index(),
        None,
        "a pending address validation must not write the pairing sector"
    );
    assert_eq!(pair_credentials_snapshot().pair_nn, [0xC1; 16]);
}

/// Nothing in the way: the collected credentials are written and used.
#[test]
fn test_save_effect_new_mesh_normal_save() {
    // Setup
    reset_for_test();
    set_validation_pending(false);
    set_ble_connected(true);
    set_paired_login(true);
    set_device_address(0x0001);
    set_current_access_code(0xABCDEF12);

    pair().default_mesh_time_ref = 0;
    pair().effect_new_mesh = 0;
    pair().effect_new_mesh_delay_time = 1000;
    pair().mesh_pair_cmd_interval = 500;
    pair().new_mesh_name = [1; 16];
    pair().new_mesh_pwd = [2; 16];
    pair().new_mesh_ltk = [3; 16];

    reset_fakes();
    fake_clock::set_ticks(1000 + INTERVAL_TICKS as u64 + 1);
    seed_tx_ring(0);
    FakeMmio::set_reg16(0xf20, 0);

    // Execute
    mesh_pair_proc_effect::<TestProduct>();

    // Verify: the new credentials landed in the next pairing slot and the
    // radio was re-tuned to the recomputed access code.
    assert_eq!(pair().mesh_pair_start_time, 0);
    assert_eq!(
        flash_config_index(),
        Some(0x40),
        "the real save path advances the wear-levelling slot"
    );
    let mut slot = [0u8; 16];
    FakeFlash::read_slice(PAIRING_BASE + 0x50, &mut slot);
    assert_eq!(slot, [1; 16], "the mesh name is persisted");
    assert_eq!(
        take_pairing_events().as_slice(),
        &[PairingEvent::CredentialsChanged(
            CredentialChange::Provisioned
        )],
        "the switch clears the online status through the product event"
    );
    let credentials = pair_credentials_snapshot();
    assert_eq!(
        credentials.pair_ltk, [3; 16],
        "use_pair_ltk == false writes the received LTK"
    );
    assert_eq!(credentials.pair_nn, [1; 16]);
    assert_eq!(credentials.pair_pass, [2; 16]);
    assert_eq!(
        current_access_code(),
        access_code(&[1; 16], &[2; 16]),
        "the access code is recomputed from the credentials just saved"
    );
    assert_eq!(
        FakeMmio::reg16(0xf20),
        FLD_RF_IRQ_MASK::IRQ_RX.bits(),
        "the pending RX interrupt must be acknowledged during the mesh switch"
    );
}

/// The platform rebuilds and republishes the node table before the product sees
/// `CredentialsChanged(Provisioned)`.
///
/// The probe snapshot is taken inside the event handler, so the assertions pin
/// the order the contract requires: the old network's remotes are gone and the
/// self record still carries the parameters the lamp last published.
#[test]
fn provisioned_rebuilds_node_table_before_event() {
    // Setup: the deterministic normal-save arm.
    reset_for_test();
    node_table_probe::reset();
    set_validation_pending(false);
    set_ble_connected(true);
    set_paired_login(true);
    set_device_address(0x0002);
    set_current_access_code(0xABCDEF12);

    pair().default_mesh_time_ref = 0;
    pair().effect_new_mesh = 0;
    pair().effect_new_mesh_delay_time = 1000;
    pair().mesh_pair_cmd_interval = 500;
    pair().new_mesh_name = [1; 16];
    pair().new_mesh_pwd = [2; 16];
    pair().new_mesh_ltk = [3; 16];

    reset_fakes();
    fake_clock::set_ticks(1000 + INTERVAL_TICKS as u64 + 1);
    seed_tx_ring(0);
    FakeMmio::set_reg16(0xf20, 0);

    // A stale table: self with a published on/off byte plus one remote.
    crate::mesh::node::reset_for_test();
    {
        let mut st = crate::mesh::node::MESH_NODE_ST.lock();
        st[0].val.dev_adr = 0x02;
        st[0].val.par = [1, 0xff];
        st[1].val.dev_adr = 0x33;
    }
    crate::mesh::node::MESH_NODE_MAX.store(2, Ordering::Relaxed);

    // Execute
    mesh_pair_proc_effect::<NodeTableProbeProduct>();

    // Verify: the event reached the probe, and at that moment the table held
    // only self with its parameters unchanged.
    assert!(
        node_table_probe::PROVISIONED.load(Ordering::Relaxed),
        "the product must see the Provisioned event"
    );
    assert_eq!(
        node_table_probe::MAX.load(Ordering::Relaxed),
        1,
        "the rebuild happened before the event"
    );
    assert_eq!(node_table_probe::SELF_ADDR.load(Ordering::Relaxed), 0x02);
    assert_eq!(
        (
            node_table_probe::SELF_PAR0.load(Ordering::Relaxed),
            node_table_probe::SELF_PAR1.load(Ordering::Relaxed),
        ),
        (1, 0xff),
        "the published parameters survive the rebuild"
    );
}

/// The pairing effect fires the application callback with no pairing lock
/// and no critical section held, and still saves the credentials and
/// re-tunes the radio.
///
/// The stale-RX clear and the access-code write are each their own short
/// critical section; the flash write, the callback and the 1 ms settle
/// delay between them run unlocked. The probe installed as the product event handler
/// asserts that the HAL's critical-section depth it inherits equals the
/// baseline captured just before the effect was driven (so the callback adds
/// no level), and takes every pairing-path mutex from inside the callback,
/// which the host build only allows when no guard was inherited. The
/// assertions below pin the effects on either side of it (persisted
/// credentials, access-code register, stale-RX acknowledgement).
#[test]
fn test_save_effect_new_mesh_callback_runs_without_locks() {
    // Setup: the deterministic normal-save arm, with the probe hook.
    reset_for_test();
    set_validation_pending(false);
    set_ble_connected(true);
    set_paired_login(true);
    set_device_address(0x0001);
    set_current_access_code(0xABCDEF12);
    unlocked_event::install();

    pair().default_mesh_time_ref = 0;
    pair().effect_new_mesh = 0;
    pair().effect_new_mesh_delay_time = 1000;
    pair().mesh_pair_cmd_interval = 500;
    pair().new_mesh_name = [1; 16];
    pair().new_mesh_pwd = [2; 16];
    pair().new_mesh_ltk = [3; 16];

    reset_fakes();
    fake_clock::set_ticks(1000 + INTERVAL_TICKS as u64 + 1);
    seed_tx_ring(0);
    FakeMmio::set_reg16(0xf20, 0);

    // Execute
    let base_depth = tlsr8266_hal::common::sync::cs_depth();
    unlocked_event::BASE_DEPTH.store(base_depth, Ordering::Relaxed);
    mesh_pair_proc_effect::<ProbeProduct>();

    // Verify: the callback ran exactly once, received the mesh-info event,
    // and inherited neither a pairing lock nor a critical section. The
    // counters prove the probe was actually reached.
    assert_eq!(
        unlocked_event::CALLBACK_DEPTH.load(Ordering::Relaxed),
        base_depth,
        "the callback must observe the baseline critical-section depth"
    );
    assert_eq!(
        unlocked_event::CALLS.load(Ordering::Relaxed),
        1,
        "the mesh-info callback must run exactly once"
    );
    assert_eq!(
        unlocked_event::PROVISIONED.load(Ordering::Relaxed),
        1,
        "the callback receives the credentials-provisioned event"
    );
    // Statement order, from the callback's own viewpoint: the access code
    // was already installed, the stale-RX clear had not run yet.
    assert_eq!(
        unlocked_event::ACCESS_CODE_WRITES.load(Ordering::Relaxed),
        1,
        "the radio is retuned before the application is told"
    );
    assert_eq!(
        unlocked_event::RX_CLEAR_WRITES.load(Ordering::Relaxed),
        0,
        "the stale-RX clear still follows the callback and its settle window"
    );

    // The credentials were still persisted: the real save path advanced the
    // wear-levelling slot and wrote the network name.
    assert_eq!(
        flash_config_index(),
        Some(0x40),
        "the save path still advances the wear-levelling slot"
    );
    let mut slot = [0u8; 16];
    FakeFlash::read_slice(PAIRING_BASE + 0x50, &mut slot);
    assert_eq!(slot, [1; 16], "the mesh name is persisted");

    // The radio was re-tuned: `rf_set_ble_access_code` byte-swaps the new
    // access code into `reg_rf_access_code` (0x408), exactly once.
    assert_eq!(
        writes_at(0x408),
        1,
        "the access code register is written once, inside its own critical section"
    );
    assert_eq!(
        FakeMmio::reg32(0x408),
        access_code(&[1; 16], &[2; 16]).swap_bytes(),
        "the register holds the newly recomputed access code"
    );

    // The stale-RX clear also happened, and only after the settle window.
    assert_eq!(
        writes_at(0xf20),
        1,
        "the pending RX interrupt is acknowledged once"
    );
    assert_eq!(
        FakeMmio::reg16(0xf20),
        FLD_RF_IRQ_MASK::IRQ_RX.bits(),
        "the pending RX interrupt is acknowledged during the mesh switch"
    );
}

/// The receive-only immediate-effect command saves the mesh LTK the device
/// already holds, not the one it just buffered.
#[test]
fn test_save_effect_new_mesh_uses_the_mesh_ltk_for_the_immediate_effect() {
    // Setup
    reset_for_test();
    set_validation_pending(false);
    set_ble_connected(true);
    set_paired_login(true);
    set_device_address(0x0001);
    set_current_access_code(0xABCDEF12);
    let mut credentials = pair_credentials_snapshot();
    credentials.pair_ltk_mesh = [9; 16];
    set_pair_credentials(credentials);

    pair().default_mesh_time_ref = 0;
    pair().effect_new_mesh = 1;
    pair().new_mesh_ltk = [3; 16];

    reset_fakes();
    seed_tx_ring(0);

    // Execute
    mesh_pair_proc_effect::<TestProduct>();

    // Verify
    assert_eq!(pair_credentials_snapshot().pair_ltk, [9; 16]);
    // The persisted LTK slot is the fourth block of the written record.
    let mut ltk = [0u8; 16];
    FakeFlash::read_slice(PAIRING_BASE + 0x70, &mut ltk);
    assert_eq!(ltk, [9; 16], "the saved LTK is the held mesh LTK");
}

// --- switch_to_default_mesh Tests ---

/// Tests switch_to_default_mesh: the window bookkeeping is the mesh layer's
/// and the access code / LTK are recomputed from the configured defaults.
#[test]
fn test_switch_to_default_mesh() {
    // Setup
    reset_for_test();
    let test_name = [1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16];
    let test_pwd = [
        17, 18, 19, 20, 21, 22, 23, 24, 25, 26, 27, 28, 29, 30, 31, 32,
    ];
    let test_ltk = [
        33, 34, 35, 36, 37, 38, 39, 40, 41, 42, 43, 44, 45, 46, 47, 48,
    ];

    set_pair_config_mesh_credentials(test_name, test_pwd, test_ltk);
    // A sentinel, so "the code was recomputed" cannot be confused with
    // "the code was left alone".
    set_current_access_code(0x1111_1111);

    fake_clock::set_ticks(5000);

    // Execute
    switch_to_default_mesh(10);

    // Verify
    assert_eq!(pair().default_mesh_time_ref, 5001);
    assert_eq!(pair().default_mesh_time, 10000);
    assert_eq!(
        current_access_code(),
        access_code(&test_name, &test_pwd),
        "the access code is recomputed from the configured defaults"
    );
    assert_eq!(pair_credentials_snapshot().pair_ltk, test_ltk);
}

// --- mesh_pair_proc Tests ---

/// Tests mesh_pair_proc with timeout: the persisted key is re-read and the
/// application is told through the event hook.
#[test]
fn test_mesh_pair_proc_timeout() {
    // Setup
    reset_for_test();
    set_pair_config_mesh_credentials([0xD1; 16], [0xD2; 16], [0xD3; 16]);
    pair().mesh_pair_start_time = 1000;
    pair().mesh_pair_timeout = 10;
    set_pair_setting_flag(PairSetState::PairSetting);

    reset_fakes();
    // 10 s (320_000_000 ticks) have elapsed since the pairing window opened.
    fake_clock::set_ticks(1000 + 10 * 1000 * 1000 * 32 + 1);

    // Execute
    mesh_pair_proc::<TestProduct>();

    // Verify
    assert_eq!(pair_setting_flag(), PairSetState::PairSetted);
    assert_eq!(
        pair_credentials_snapshot().pair_nn,
        [0xD1; 16],
        "the timeout re-reads the persisted key"
    );
    assert_eq!(
        take_pairing_events().as_slice(),
        &[PairingEvent::StateChanged(PairingPhase::TimedOut)],
        "the timeout reaches the product as one typed event"
    );
}

/// Tests mesh_pair_proc default mesh effect delay
#[test]
fn test_mesh_pair_proc_default_mesh_effect_delay() {
    // Setup
    reset_for_test();
    set_pair_config_mesh_credentials([0xE1; 16], [0xE2; 16], [0xE3; 16]);
    pair().default_mesh_effect_delay_ref = 1000;
    pair().default_mesh_time = 0;
    pair().mesh_pair_start_time = 0;
    pair().default_mesh_time_ref = 0; // Ensure we don't skip the condition

    reset_fakes();
    // The pairing command interval (500 ms = 16_000_000 ticks) has elapsed.
    fake_clock::set_ticks(1000 + MESH_PAIR_CMD_INTERVAL as u64 * 1000 * 32 + 1);

    // Execute
    mesh_pair_proc::<TestProduct>();

    // Verify
    assert_eq!(pair().default_mesh_effect_delay_ref, 0);
    assert_eq!(pair().default_mesh_time_ref, 0);
    assert_eq!(
        pair_credentials_snapshot().pair_nn,
        [0xE1; 16],
        "the reload re-reads the persisted key"
    );
}

/// Tests mesh_pair_proc default mesh effect delay with switch
#[test]
fn test_mesh_pair_proc_default_mesh_effect_delay_with_switch() {
    // Setup
    reset_for_test();
    let name = [0xF1; 16];
    let pwd = [0xF2; 16];
    set_pair_config_mesh_credentials(name, pwd, [0xF3; 16]);
    set_current_access_code(0x1111_1111);
    pair().default_mesh_effect_delay_ref = 1000;
    pair().default_mesh_time = 5000;
    pair().mesh_pair_start_time = 0;

    reset_fakes();
    // The first read drives the interval predicate (must be past 500 ms); the
    // next two stamp the switch reference (once inside the switch, once in
    // the refresh that follows it).
    FakeMmio::on_read32(
        REG_SYSTEM_TICK,
        |call_idx| {
            if call_idx == 0 {
                u32::MAX
            } else {
                2000
            }
        },
    );

    // Execute
    mesh_pair_proc::<TestProduct>();

    // Verify
    assert_eq!(pair().default_mesh_effect_delay_ref, 0);
    assert_eq!(pair().default_mesh_time_ref, 2001);
    assert_eq!(
        current_access_code(),
        access_code(&name, &pwd),
        "the switch recomputes the access code from the configured defaults"
    );
}

/// Tests mesh_pair_proc default mesh timeout
#[test]
fn test_mesh_pair_proc_default_mesh_timeout() {
    // Setup
    reset_for_test();
    set_pair_config_mesh_credentials([0x11; 16], [0x12; 16], [0x13; 16]);
    pair().default_mesh_effect_delay_ref = 0;
    pair().default_mesh_time_ref = 1000;
    pair().default_mesh_time = 5000;
    pair().mesh_pair_start_time = 0;

    reset_fakes();
    // 5 s (160_000_000 ticks) have elapsed since the default-mesh reference.
    fake_clock::set_ticks(1000 + 5000 * 1000 * 32 + 1);

    // Execute
    mesh_pair_proc::<TestProduct>();

    // Verify
    assert_eq!(pair().default_mesh_time_ref, 0);
    assert_eq!(
        pair_credentials_snapshot().pair_nn,
        [0x11; 16],
        "the timeout re-reads the persisted key"
    );
}

/// Tests mesh_pair_proc default mesh timeout with 255s delay
#[test]
fn test_mesh_pair_proc_default_mesh_timeout_255s() {
    // Setup
    reset_for_test();
    pair().default_mesh_effect_delay_ref = 0;
    pair().default_mesh_time_ref = 1000;
    pair().default_mesh_time = 255000;
    pair().mesh_pair_start_time = 0;

    reset_fakes();
    // `255 s` exceeds the documented `CLOCK_MAX_US`, so the tick span wraps
    // through 32 bits; the real predicate compares against the wrapped value.
    let now = 1000u32.wrapping_add((255_000u32 * 1000).wrapping_mul(32));
    fake_clock::set_ticks(now.wrapping_add(1) as u64);

    // Execute
    mesh_pair_proc::<TestProduct>();

    // Verify - should reset ref time, not clear it. The reference is
    // refreshed to the tick this step observed, because the clock is now an
    // argument of the state machine rather than a read inside it.
    assert_eq!(pair().default_mesh_time_ref, now.wrapping_add(1) | 1);
}

/// Tests mesh_pair_proc state machine - Name1
#[test]
fn test_mesh_pair_proc_state_name1() {
    // Setup
    reset_for_test();
    arm_pairing();
    pair().mesh_pair_state = MeshPairState::MeshPairName1;

    set_pair_setting_flag(PairSetState::PairSetMeshTxStart);
    let mut credentials = pair_credentials_snapshot();
    credentials.pair_nn = [1; 16];
    set_pair_credentials(credentials);

    reset_fakes();
    fake_clock::set_ticks(1_000 + INTERVAL_TICKS as u64 + 1);

    // Execute
    mesh_pair_proc::<TestProduct>();

    // Verify - should advance to Name2 and broadcast this chunk.
    assert_eq!(pair().mesh_pair_state, MeshPairState::MeshPairName2);
    assert_eq!(queues::MESH_RX_CHANNEL.len(), 1, "the broadcast is queued");
}

/// Tests mesh_pair_proc state machine - transitions through all states
#[test]
fn test_mesh_pair_proc_state_transitions() {
    // Setup
    reset_for_test();
    arm_pairing();

    set_pair_setting_flag(PairSetState::PairSetMeshTxStart);
    let mut credentials = pair_credentials_snapshot();
    credentials.pair_nn = [1; 16];
    credentials.pair_pass = [2; 16];
    credentials.pair_ltk_mesh = [3; 16];
    set_pair_credentials(credentials);

    reset_fakes();

    // Every step needs its own due tick: the machine stamps `mesh_pair_time`
    // with the tick it was handed, so a frozen clock would park the next one.
    let mut now = 1_000 + INTERVAL_TICKS as u64 + 1;

    // Test Name1 -> Name2
    fake_clock::set_ticks(now);
    pair().mesh_pair_state = MeshPairState::MeshPairName1;
    mesh_pair_proc::<TestProduct>();
    assert_eq!(pair().mesh_pair_state, MeshPairState::MeshPairName2);

    // Test Name2 -> Pwd1
    now += INTERVAL_TICKS as u64 + 1;
    fake_clock::set_ticks(now);
    pair().mesh_pair_state = MeshPairState::MeshPairName2;
    mesh_pair_proc::<TestProduct>();
    assert_eq!(pair().mesh_pair_state, MeshPairState::MeshPairPwd1);

    // Test Pwd1 -> Pwd2
    now += INTERVAL_TICKS as u64 + 1;
    fake_clock::set_ticks(now);
    pair().mesh_pair_state = MeshPairState::MeshPairPwd1;
    mesh_pair_proc::<TestProduct>();
    assert_eq!(pair().mesh_pair_state, MeshPairState::MeshPairPwd2);

    // Test Pwd2 -> Ltk1
    now += INTERVAL_TICKS as u64 + 1;
    fake_clock::set_ticks(now);
    pair().mesh_pair_state = MeshPairState::MeshPairPwd2;
    mesh_pair_proc::<TestProduct>();
    assert_eq!(pair().mesh_pair_state, MeshPairState::MeshPairLtk1);

    // Test Ltk1 -> Ltk2
    now += INTERVAL_TICKS as u64 + 1;
    fake_clock::set_ticks(now);
    pair().mesh_pair_state = MeshPairState::MeshPairLtk1;
    mesh_pair_proc::<TestProduct>();
    assert_eq!(pair().mesh_pair_state, MeshPairState::MeshPairLtk2);

    // Test Ltk2 -> Name1 and state change to TxDone
    now += INTERVAL_TICKS as u64 + 1;
    fake_clock::set_ticks(now);
    pair().mesh_pair_state = MeshPairState::MeshPairLtk2;
    mesh_pair_proc::<TestProduct>();
    assert_eq!(pair().mesh_pair_state, MeshPairState::MeshPairName1);
    assert_eq!(pair_setting_flag(), PairSetState::PairSetMeshTxDone);

    // Six intervals elapsed, so six broadcast chunks were queued.
    assert_eq!(
        queues::MESH_RX_CHANNEL.len(),
        6,
        "every step broadcasts one chunk"
    );
}

/// The broadcast carries the bytes the state machine built, not the buffer
/// the packet was queued in.
#[test]
fn test_mesh_pair_proc_broadcast_uses_the_machine_payload() {
    // Setup
    reset_for_test();
    arm_pairing();
    pair().mesh_pair_state = MeshPairState::MeshPairName1;
    set_pair_setting_flag(PairSetState::PairSetMeshTxStart);
    let mut credentials = pair_credentials_snapshot();
    credentials.pair_nn = [
        0x41, 0x42, 0x43, 0x44, 0x45, 0x46, 0x47, 0x48, 0x49, 0x4a, 0x4b, 0x4c, 0x4d, 0x4e, 0x4f,
        0x50,
    ];
    set_pair_credentials(credentials);

    reset_fakes();
    fake_clock::set_ticks(1_000 + INTERVAL_TICKS as u64 + 1);

    // Execute
    mesh_pair_proc::<TestProduct>();

    // Verify: the broadcast went to 0xFFFF with no retransmit and no ack,
    // and it carries the pairing command's first chunk.
    let frame = queues::MESH_RX_CHANNEL
        .try_receive()
        .expect("the broadcast is queued for the receive side");
    let pkt = frame.packet;
    let mesh = pkt.mesh();
    assert_eq!(mesh.dst_adr, 0xFFFF);
    assert_eq!(mesh.internal_par1[INTERNAL_PAR_RETRANSMIT_COUNT], 0);
    assert_eq!(mesh.internal_par1[INTERNAL_PAR_SEND_ACK], 0);
    let val = &pkt.att_write().value.val;
    assert_eq!(val[0] & 0x3f, fsm::OP_MESH_PAIR);
    assert_eq!(val[3], MeshPairState::MeshPairName1 as u8);
    assert_eq!(
        &val[4..12],
        &[0x41, 0x42, 0x43, 0x44, 0x45, 0x46, 0x47, 0x48]
    );
}

/// Tests mesh_pair_proc PairSetMeshTxDone state
#[test]
fn test_mesh_pair_proc_tx_done_state() {
    // Setup
    reset_for_test();
    arm_pairing();

    set_pair_setting_flag(PairSetState::PairSetMeshTxDone);

    reset_fakes();
    fake_clock::set_ticks(1_000 + INTERVAL_TICKS as u64 + 1);

    // Execute
    mesh_pair_proc::<TestProduct>();

    // Verify - should advance to RxDone state
    assert_eq!(pair_setting_flag(), PairSetState::PairSetMeshRxDone);
}

/// Tests mesh_pair_proc PairSetMeshRxDone state
#[test]
fn test_mesh_pair_proc_rx_done_state() {
    // Setup
    reset_for_test();
    arm_pairing();
    pair().mesh_pair_timeout = 60; // Timeout in seconds - won't overflow when multiplied
    pair().mesh_pair_start_time = 5000;

    set_pair_setting_flag(PairSetState::PairSetMeshRxDone);

    reset_fakes();
    // Inside the 60 s pairing window, and past the 500 ms broadcast interval.
    fake_clock::set_ticks(1_000_000_000);

    // Execute
    mesh_pair_proc::<TestProduct>();

    // Verify - should reset state and clear start time
    assert_eq!(pair().mesh_pair_state, MeshPairState::MeshPairName1);
    // mesh_pair_start_time should be cleared when transitioning from PairSetMeshRxDone
    assert_eq!(pair().mesh_pair_start_time, 0);
    assert_eq!(pair_setting_flag(), PairSetState::PairSetted);
}

/// The radio's typed pairing service runs the machine: an expired window is
/// settled and the product hears it as one typed event (no function-pointer
/// hook is involved).
#[test]
fn service_pairing_reports_a_timed_out_window_to_the_product() {
    use tlsr8266_radio::RadioCoexistence;

    reset_for_test();
    set_pair_setting_flag(PairSetState::PairSetting);
    expire_pairing_window_for_test();
    reset_fakes();
    fake_clock::set_ticks(10 * 1000 * 1000 * 32);

    PlatformRadio::<TestProduct>::service_pairing();

    assert_eq!(pair_setting_flag(), PairSetState::PairSetted);
    assert_eq!(
        take_pairing_events().as_slice(),
        &[PairingEvent::StateChanged(PairingPhase::TimedOut)]
    );
}
