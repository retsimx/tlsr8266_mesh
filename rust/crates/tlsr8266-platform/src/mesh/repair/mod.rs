//! Re-pairing a live mesh: the hardware side of the pairing state machine.
//!
//! [`fsm`] owns the protocol (every transition, timer and payload byte) and
//! names no hardware. This module samples the clock, executes the actions the
//! machine returns (flash, radio, mesh queues) and reports what happened to the
//! product as [`PairingEvent`]s. It also owns the credential accumulation fed by
//! received re-pair commands and the device-address validation record.
//!
//! # Locking contract
//!
//! Every phase takes its own short [`MESH_PAIR`] lock and drops it before any
//! flash access, AES, sleep, radio write or product callback. The credential
//! state lives in the pairing module; this module only copies it out.
//!
//! # Shared state with the radio's advertising layer
//!
//! The device address, the "address validation pending" flag and the
//! wear-levelling index of the loaded configuration record stay **owned by the
//! radio** (`mesh_ll::adv`). The advertising layer reads and changes them at
//! IRQ time (a configured address is advertised at once and raises its own
//! event), so moving the storage would only add a lock between the advertising
//! PDU builder and its own inputs. The platform owns the *policy and the flash
//! records* instead, and reaches the radio state exclusively through the radio's
//! facade accessors, one call per read or write and never with a platform lock
//! held. Single ownership is therefore split by role: radio = advertised
//! identity, platform = persisted record.

pub mod fsm;

#[cfg(test)]
mod tests;

use heapless::Vec;
use mesh_protocol::legacy::platform::CMD_NOTIFY_MESH_PAIR_END;
use mesh_protocol::packet_types::{Packet, PacketAttCmd, PacketAttValue, PacketL2capHead};
use tlsr8266_hal::common::sync::CriticalSectionMutex;
use tlsr8266_hal::mcu::clock::{clock_time, sleep_us};
use tlsr8266_radio::mesh_ll::packet_processing::{is_add_packet_buf_ready, rf_link_add_tx_packet};
use tlsr8266_radio::rf::drv_8266::{rf_clear_rx_irq, rf_set_ble_access_code};
use tlsr8266_radio::{is_ble_connected, radio_config};

use crate::api::{CredentialChange, PairingEvent, PairingPhase, Product};
use crate::coex::PlatformRadio;
use crate::mesh::addressing::{device_address, take_validation_pending, validation_pending};
use crate::mesh::events;
use crate::mesh::pairing::{
    apply_new_mesh_credentials, is_mesh_pair_enabled, pair_credentials_snapshot,
    set_mesh_pair_enabled,
};
use crate::mesh::persistence::{mark_device_address_validated, pair_load_key, pair_save_key};
use crate::mesh::security::{
    current_access_code, is_paired_login, pair_setting_flag, set_pair_setting_flag,
    switch_to_default_mesh_credentials,
};
use crate::mesh::tx::{queue_mesh_packet, slave_tx_command};

pub use fsm::{
    MeshPairAction, MeshPairFsm, MeshPairState, PairSetState, MESH_PAIR_CMD_INTERVAL,
    MESH_PAIR_TIMEOUT,
};

/// Wire opcode of the mesh command-notify frame (`0x0a`) the device sends over
/// BLE to tell the connected tool a re-pair step finished.
pub const OP_MESH_CMD_NOTIFY: u8 = 0x0a;

/// Longest parameter block a command-notify frame carries.
const NOTIFY_PARAM_MAX: usize = 10;

/// Sole owner of the mesh pairing state.
pub static MESH_PAIR: CriticalSectionMutex<MeshPairFsm> =
    CriticalSectionMutex::new(MeshPairFsm::new());

/// Restore the machine to its power-on state (host tests).
#[cfg(not(target_os = "none"))]
#[doc(hidden)]
pub fn reset_repair_state_for_test() {
    *MESH_PAIR.lock() = MeshPairFsm::new();
}

/// The pairing-machine fields the firmware crate's tests assert on.
///
/// The fields themselves stay crate-private so they never become a writable
/// public surface; this snapshot is the one read window the composition-root
/// tests need.
#[cfg(not(target_os = "none"))]
#[derive(Default)]
pub struct PairFsmView {
    pub new_mesh_name: [u8; 16],
    pub effect_new_mesh: u8,
    pub mesh_pair_cmd_interval: u32,
    pub mesh_pair_timeout: u32,
}

/// Snapshot the pairing machine's state for host tests.
#[cfg(not(target_os = "none"))]
pub fn pair_fsm_view() -> PairFsmView {
    let pair = MESH_PAIR.lock();
    PairFsmView {
        new_mesh_name: pair.new_mesh_name,
        effect_new_mesh: pair.effect_new_mesh,
        mesh_pair_cmd_interval: pair.mesh_pair_cmd_interval,
        mesh_pair_timeout: pair.mesh_pair_timeout,
    }
}

/// Open a pairing window that expired long before any tick the host clock
/// reaches, so the next `mesh_pair_proc` takes the timeout path (host tests).
#[cfg(not(target_os = "none"))]
#[doc(hidden)]
pub fn expire_pairing_window_for_test() {
    let mut pair = MESH_PAIR.lock();
    pair.mesh_pair_start_time = 1;
    pair.mesh_pair_timeout = 1;
}

/// Arm the immediate-effect path for host tests.
#[cfg(not(target_os = "none"))]
pub fn set_pair_effect_new_mesh(value: u8) {
    MESH_PAIR.lock().effect_new_mesh = value;
}

/// Enable the re-pairing state machine and arm its command interval and timeout.
pub fn mesh_pair_init() {
    set_mesh_pair_enabled(true);

    // The broadcast machine transmits the credentials of whichever network the
    // device currently holds, so it keeps its own copy; `mesh_pair_proc`
    // refreshes it while a broadcast sequence is running.
    let credentials = pair_credentials_snapshot();
    let (name, pwd, ltk) = (
        credentials.pair_nn,
        credentials.pair_pass,
        credentials.pair_ltk_mesh,
    );

    // Sample the pairing flag before taking the FSM's mutex: one critical-section
    // lock must never be taken while another is held.
    let flag = pair_setting_flag();

    let mut pair = MESH_PAIR.lock();
    pair.mesh_pair_cmd_interval = MESH_PAIR_CMD_INTERVAL;
    pair.mesh_pair_timeout = MESH_PAIR_TIMEOUT;
    pair.set_credentials(&name, &pwd, &ltk);
    pair.sync_flag(flag);
}

/// Apply a pending switch to the new mesh, if one is due.
///
/// The due check and the payload are the state machine's; the flash save that
/// follows takes its own locks and copies the credentials out of the action,
/// so no pairing guard is alive while the sector is erased or written.
pub fn mesh_pair_proc_effect<P: Product>() {
    let action = {
        let pair = MESH_PAIR.lock();
        pair.effect_action(clock_time(), validation_pending())
    };

    let Some(action) = action else {
        return;
    };

    match action {
        MeshPairAction::ReloadSavedKey => reload_saved_key::<P>(),
        MeshPairAction::SaveAndApply {
            name,
            pwd,
            ltk,
            use_pair_ltk,
        } => save_and_apply::<P>(name, pwd, ltk, use_pair_ltk),
        // The remaining arms belong to the timer and broadcast phases.
        MeshPairAction::None
        | MeshPairAction::SwitchToDefaultMesh { .. }
        | MeshPairAction::Broadcast(_)
        | MeshPairAction::TimedOut => {}
    }

    let mut pair = MESH_PAIR.lock();
    pair.effect_new_mesh = 0;
    pair.effect_new_mesh_delay_time = 0;
}

/// Marks device address configuration as successfully validated.
///
/// Called when the address-configuration command is processed and the device
/// address is accepted. Consumes the validation flag, allowing mesh credentials
/// to be saved.
pub fn mesh_device_address_validation_completed() {
    take_validation_pending(); // validation completed successfully
    if is_mesh_pair_enabled() {
        // The record write itself is the persistence module's.
        mark_device_address_validated();
    }
}

/// Feed one received mesh pairing command into the pairing state machine.
pub fn mesh_pair_cb(params: &Vec<u8, 10>) {
    let mut chunk = [0u8; 8];
    chunk.copy_from_slice(&params[1..9]);
    let now = clock_time();
    let cmd = MeshPairState::try_from(params[0]);

    // Receiving a chunk never acts: the credentials are persisted only once the
    // delayed-effect window armed by `MeshPairEffectDelay` expires, in
    // `mesh_pair_proc_effect`. That window is what gives the tool time to call
    // the switch off, so this keeps the pre-split timing exactly — and it is why
    // the accumulators' `MeshPairAction` return value is dropped here.
    let mut pair = MESH_PAIR.lock();

    // A command from the network keeps the default-mesh window alive even
    // when it is not one this firmware understands, exactly as before the
    // split: the refresh is not part of the command dispatch.
    if pair.default_mesh_time_ref != 0 {
        pair.default_mesh_time_ref = now | 1;
    }

    match cmd {
        Ok(state @ (MeshPairState::MeshPairName1 | MeshPairState::MeshPairName2)) => {
            pair.accumulate_name(state, &chunk, now);
        }
        Ok(state @ (MeshPairState::MeshPairPwd1 | MeshPairState::MeshPairPwd2)) => {
            pair.accumulate_pwd(state, &chunk);
        }
        Ok(state @ (MeshPairState::MeshPairLtk1 | MeshPairState::MeshPairLtk2)) => {
            pair.accumulate_ltk(state, &chunk);
        }
        Ok(MeshPairState::MeshPairEffectDelay) => {
            pair.accumulate_effect_delay(now);
        }
        Ok(MeshPairState::MeshPairEffect) => {
            pair.accumulate_effect();
        }
        Ok(MeshPairState::MeshPairDefaultMesh) => {
            pair.accumulate_default_mesh(chunk[0], now);
        }
        Err(()) => {}
    }
}

/// Notify the connected tool with a command-notify frame carrying `p`.
///
/// Returns `0` when the frame was queued and `-1` when there is no logged-in
/// BLE peer, the parameters are too long, or the TX buffer is full.
fn mesh_cmd_notify<P: Product>(op: u8, p: &Vec<u8, 10>, dev_adr: u16) -> i32 {
    let mut err = -1;
    if is_ble_connected() && is_paired_login() {
        if p.len() > NOTIFY_PARAM_MAX {
            //max length of par is 10
            return -1;
        }

        let vendor_id = radio_config().vendor_id;
        let mut pkt_notify = PacketAttCmd {
            head: PacketL2capHead {
                dma_len: 0x1d,   // dma_len
                _type: 0x02,     // type
                rf_len: 0x1b,    // rf_len
                l2cap_len: 0x17, // u16
                chan_id: 0x04,   // chanid
            },
            opcode: 0x1b, // notify
            handle: 0x12,
            handle1: 0x00, // status handler
            value: PacketAttValue {
                sno: [op | 0xc0, (vendor_id & 0xff) as u8, (vendor_id >> 8) as u8],
                src: [(dev_adr & 0xFF) as u8, (dev_adr >> 8) as u8],
                dst: [0; 2],
                val: [0; 23],
            },
        };

        pkt_notify.value.val[3..3 + p.len()].copy_from_slice(&p[0..p.len()]);

        if is_add_packet_buf_ready()
            && rf_link_add_tx_packet::<PlatformRadio<P>>(&Packet {
                att_cmd: pkt_notify,
            })
            .is_ok()
        {
            err = 0;
        }
    }

    err
}

fn mesh_pair_complete_notify<P: Product>() -> i32 {
    let par = [CMD_NOTIFY_MESH_PAIR_END];
    // One byte always fits; the `Err` arm is defence in depth, not a routine
    // branch, and reports the same failure `mesh_cmd_notify` uses.
    match Vec::from_slice(&par) {
        Ok(msg) => mesh_cmd_notify::<P>(OP_MESH_CMD_NOTIFY, &msg, device_address()),
        Err(_) => -1,
    }
}

/// Clear the pending credentials and mark pairing as settled.
fn safe_effect_new_mesh_finish() {
    {
        let mut pair = MESH_PAIR.lock();
        pair.new_mesh_name = [0; 16];
        pair.new_mesh_pwd = [0; 16];
        pair.new_mesh_ltk = [0; 16];
        pair.mesh_pair_start_time = 0;
    }
    set_pair_setting_flag(PairSetState::PairSetted);
}

/// Drop the pending credentials and fall back to the persisted key.
///
/// This is the "we are still inside a default-mesh window (or the device
/// address has not been validated yet), so do not overwrite the pairing sector"
/// arm: it re-reads the saved key and re-initialises and republishes the node
/// table before telling the product. The product only indicates the change.
fn reload_saved_key<P: Product>() {
    mesh_pair_complete_notify::<P>();
    sleep_us(1000);
    /* Switch to normal mesh */
    pair_load_key(); // flash read: MESH_PAIR is not held
    MESH_PAIR.lock().default_mesh_time_ref = 0;

    crate::mesh::node::init_table();
    crate::mesh::node::republish_self();
    events::emit::<P>(PairingEvent::CredentialsChanged(CredentialChange::Reloaded));
    safe_effect_new_mesh_finish();
}

/// Run one radio register write of the credential switch, with the receive
/// window of a BLE connection event closed first.
///
/// The switch runs in the main loop, usually with the provisioning phone still
/// connected, so it can fall into a connection event. There the radio is
/// acknowledging the central's packets in hardware. Clearing the RX interrupt
/// then would discard a packet that completed a moment earlier and is about to
/// be acknowledged, and the central never sends it again; a new access code
/// would take the radio off the connection in the middle of the event. With the
/// window closed first, in the same critical section, the transceiver is
/// stopped: nothing more is acknowledged, a packet whose interrupt is cleared
/// has not been acknowledged either, and the central retransmits from the next
/// connection event. Outside a receive window nothing is closed. The same
/// pattern as [`crate::flash::erase_sector`].
fn with_receive_window_closed(radio_write: impl FnOnce()) {
    critical_section::with(|_| {
        tlsr8266_radio::close_receive_window();
        radio_write();
    });
}

/// Persist the credentials collected by the pairing state machine and use them.
///
/// Every value the flash path needs arrives in the action, so no pairing guard
/// is alive when `pair_save_key` erases and writes the pairing sector.
/// `apply_new_mesh_credentials` writes the credential state, and `use_pair_ltk`
/// keeps the immediate-effect command's semantics (the mesh LTK already held by
/// the device is what gets saved, not the buffered one). This function keeps
/// only the bookkeeping: the completion notification, the flash save, the radio
/// re-tuning and the product event.
///
/// Locking contract: nothing here runs under a held lock. The blocking flash
/// write, the product event and the 1 ms settle delay are all unlocked; only
/// the two single-register RF writes take a critical section of their own
/// ([`with_receive_window_closed`]). The statement order is load-bearing — the
/// new access code is installed before the event, and the stale-RX clear still
/// follows the 1 ms settle window.
fn save_and_apply<P: Product>(name: [u8; 16], pwd: [u8; 16], ltk: [u8; 16], use_pair_ltk: bool) {
    apply_new_mesh_credentials(&name, &pwd, &ltk, use_pair_ltk);

    mesh_pair_complete_notify::<P>();

    // make sure not receive legacy mesh data from now on
    pair_save_key(); // flash write, unlocked

    // use new access code at once.
    with_receive_window_closed(|| rf_set_ble_access_code(current_access_code()));

    // The old network's nodes are gone: rebuild and republish the table, then
    // let the product indicate the switch. Everything here runs unlocked.
    crate::mesh::node::init_table();
    crate::mesh::node::republish_self();
    events::emit::<P>(PairingEvent::CredentialsChanged(
        CredentialChange::Provisioned,
    ));

    sleep_us(1000); // unlocked settle window for the new access code

    with_receive_window_closed(rf_clear_rx_irq); // clear current rx in buffer

    safe_effect_new_mesh_finish();
}

/// Point the radio at the configured default mesh and arm its timeout.
///
/// The window bookkeeping is the machine's; the credentials (access code and
/// LTK, and deliberately not the name or password) are the pairing module's, so
/// the switch itself is delegated.
fn switch_to_default_mesh(delay_s: u8) {
    {
        let mut pair = MESH_PAIR.lock();
        pair.default_mesh_time_ref = clock_time() | 1;
        pair.default_mesh_time = delay_s as u32 * 1000;
    }

    /* Only change AC and LTK */
    switch_to_default_mesh_credentials();
}

/// Execute one timer-phase [`MeshPairAction`].
///
/// All three arms are deliberately here rather than inside the state machine:
/// they read or write flash, the radio state and the product, and every one of
/// them runs with the pairing guard already dropped.
fn apply_timer_action<P: Product>(action: MeshPairAction) {
    match action {
        MeshPairAction::None => {}
        MeshPairAction::ReloadSavedKey => pair_load_key(),
        MeshPairAction::SwitchToDefaultMesh { delay_s } => {
            switch_to_default_mesh(delay_s);
            // Keep the pre-split behaviour: the reference is refreshed once more
            // after the access code has been recomputed.
            MESH_PAIR.lock().default_mesh_time_ref = clock_time() | 1;
        }
        MeshPairAction::TimedOut => {
            //mesh pair time out
            pair_load_key();
            set_pair_setting_flag(PairSetState::PairSetted);
            events::emit::<P>(PairingEvent::StateChanged(PairingPhase::TimedOut));
        }
        // The effect and broadcast phases execute their own arms.
        MeshPairAction::SaveAndApply { .. } | MeshPairAction::Broadcast(_) => {}
    }
}

/// Periodic pairing state-machine service, called from the radio's slave loop
/// through `RadioCoexistence::service_pairing`.
///
/// `#[inline(never)]` keeps the symbol in the linked ELF so
/// `sdk/stack_analysis.py` can attribute the frame to the slave loop's call
/// chain.
///
/// Each phase takes its own short [`MESH_PAIR`] lock. The flash reads and writes
/// (`pair_load_key`, `pair_save_key`), the broadcast itself and the product
/// events all run with the guard dropped.
#[inline(never)]
pub fn mesh_pair_proc<P: Product>() {
    // Phase 1: the default-mesh window.
    let now = clock_time();
    let action = MESH_PAIR.lock().timer_step(now);
    apply_timer_action::<P>(action);

    // Phase 2: has the pairing window expired?
    let timed_out = MESH_PAIR.lock().timed_out(clock_time());
    if timed_out {
        apply_timer_action::<P>(MeshPairAction::TimedOut);
        return;
    }

    // Phase 3: advance the re-pair broadcast machine.
    let flag = pair_setting_flag();
    if flag as u8 >= PairSetState::PairSetMeshTxStart as u8 {
        // The pairing credentials are rewritten at runtime — a client sets the
        // new network name, password and LTK immediately before arming the
        // broadcast — so the copy taken at boot is refreshed here, outside the
        // pairing lock, and only while a broadcast sequence is live.
        let credentials = pair_credentials_snapshot();
        let (name, pwd, ltk) = (
            credentials.pair_nn,
            credentials.pair_pass,
            credentials.pair_ltk_mesh,
        );
        MESH_PAIR.lock().set_credentials(&name, &pwd, &ltk);
    }

    let now = clock_time();
    let (action, flag_after) = {
        let mut pair = MESH_PAIR.lock();
        pair.sync_flag(flag);
        let action = pair.interval_tick(now);
        (action, pair.pair_setting_flag())
    };
    // The state machine owns the flag's transitions; publish them only when one
    // happened, so a concurrent write is never overwritten with a stale copy.
    if flag_after != flag {
        set_pair_setting_flag(flag_after);
    }

    let Some(MeshPairAction::Broadcast(op_para)) = action else {
        return;
    };

    // The pairing broadcast carries the first 13 bytes of the command block.
    let mut command = [0u8; 13];
    command.copy_from_slice(&op_para[..13]);
    let pkt = slave_tx_command(&command, 0xFFFF, 0, false);
    // The pairing broadcast is best effort: a full TX queue drops it silently.
    let _ = queue_mesh_packet(&pkt);
}
