//! Pure radio coexistence contract types.
//!
//! This module provides fixed-stack, Copy value types and a static ZST trait
//! for auxiliary RF and BLE link scheduling. It does not own or create a queue.

use mesh_protocol::packet_types::Packet;

/// BLE link identity and advertisement payloads used by coexistence implementations.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct LinkIdentity {
    pub mac: [u8; 6],
    pub device_address: u16,
    pub vendor_id: u16,
    pub adv_payload: [u8; 31],
    pub adv_len: u8,
    pub scan_rsp_payload: [u8; 31],
    pub scan_rsp_len: u8,
}

/// Fixed auxiliary RF parameters.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct AuxiliaryRfPlan {
    pub access_code: u32,
    pub listen_channels: [u8; 4],
}

/// Source or ingress route for an auxiliary RF frame.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FrameIngressTag {
    RfValidatedAux,
    GattBridge,
}

/// A Copy auxiliary RF frame carrying an explicit ingress tag.
#[derive(Clone, Copy)]
pub struct RadioFrame {
    pub tag: FrameIngressTag,
    pub rf_validated: bool,
    pub packet: Packet,
}

/// Counts frames dropped after an auxiliary submission queue was full.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct QueueFull {
    pub dropped_total: u32,
}

/// Receive context captured alongside an auxiliary RF frame.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct RxContext {
    pub rssi: u8,
    pub channel: u8,
    pub rx_tick: u32,
}

/// Action to take after an auxiliary receive or listen event.
#[derive(Clone, Copy)]
pub enum RadioAction {
    Ignore,
    Continue,
    Transmit(Packet),
    ScheduleListen { delay_us: u32 },
}

/// Outcome of adding a packet to the shared status response window.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum StatusEnqueueOutcome {
    Added,
    Duplicate,
    Rejected,
}

/// Link-layer lifecycle event.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LinkEvent {
    Connected,
    Disconnected,
    Reset,
    AuthWindowExpired,
}

/// Action to take after a link-layer lifecycle event.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LinkAction {
    None,
    ResumeAdvertising,
    Disconnect,
}

/// Timing context for one connection slot.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ConnectionSlot {
    pub connected_tick: u32,
    pub next_connect_tick: u32,
    pub interval_ticks: u32,
    pub tx_ready: bool,
    /// The current system tick, sampled once by the radio.
    ///
    /// The coexistence implementation needs an elapsed-time reference for its
    /// own supervision countdown, so the radio hands the tick over instead of
    /// letting the implementation read a register.
    pub current_tick: u32,
}

/// Action to take for a connection slot.
#[derive(Clone, Copy)]
pub enum ConnectionPlan {
    Continue,
    Transmit(Packet),
    Disconnect,
    Reschedule {
        delay_us: u32,
    },
    /// The implementation serviced this slot itself.
    ///
    /// The radio must reschedule the next connection event and return without
    /// running bridge or mesh work for this slot.
    SkipToNextEvent,
}

/// Timing context for one auxiliary listen slot.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ListenSlot {
    pub tick: u32,
    pub cycle: u32,
}

/// Timing context for one advertisement slot.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct AdvertisementSlot {
    pub tick: u32,
    pub cycle: u32,
}

/// One deferred ATT packet selected for transmission.
#[derive(Clone, Copy)]
pub struct AttTxPacket {
    pub packet: Packet,
}

/// Verdict on one received frame that needs authentication.
///
/// The radio asks the coexistence implementation and acts on the verdict
/// alone; it never sees keys, IVs or the MIC.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FrameAuth {
    /// The frame is authentic (or needs no authentication) and, when it was
    /// encrypted, has been decrypted in place.
    Accepted,
    /// The frame failed authentication and must be dropped.
    Rejected,
    /// The implementation cannot judge the frame yet. The radio drops it
    /// without treating it as an attack and without touching link state.
    Deferred,
}

/// Static radio coexistence contract implemented by ZST radio adapters.
pub trait RadioCoexistence: 'static {
    fn link_identity() -> LinkIdentity;

    fn auxiliary_rf() -> AuxiliaryRfPlan;

    fn on_aux_receive(frame: &RadioFrame, context: RxContext) -> RadioAction;

    fn submit_aux_frame(frame: RadioFrame) -> Result<(), QueueFull>;

    fn on_link_event(event: LinkEvent) -> LinkAction;

    fn on_connection_slot(slot: ConnectionSlot) -> ConnectionPlan;

    fn on_aux_listen_slot(slot: ListenSlot) -> RadioAction;

    fn on_post_advertisement(slot: AdvertisementSlot) -> RadioAction;

    /// The next ATT packet the platform owes the peer, if any (the deferred
    /// reply to a pair read). The radio queues it for transmission as is.
    fn poll_deferred_att() -> Option<AttTxPacket>;

    /// The next status packet the platform owes the connected central, if any.
    ///
    /// The platform owns the status window and the BLE node-status report; it
    /// implements this hook and the radio only transports the returned packet.
    /// The default body keeps every test double unchanged.
    fn poll_status_notification() -> Option<AttTxPacket> {
        None
    }

    /// The radio reached a bridge-command slot.
    ///
    /// The platform owns the bridge countdown; the radio only supplies the tick
    /// at which the bridged command arrived. The default body keeps every test
    /// double unchanged.
    fn on_bridge_slot(_tick: u32) {}

    /// Whether auxiliary RF reception may run right now.
    ///
    /// The policy lives in the platform; the radio only asks whether it may
    /// service an auxiliary frame at this point.
    fn allow_aux_rx() -> bool;

    /// Optional override for the BLE receive window, in microseconds.
    ///
    /// The policy lives in the platform; the radio only asks how long to keep
    /// the receiver open, and `None` means "use the normal window".
    fn receive_window_override_us() -> Option<u32>;

    /// A bulk GATT write arrived on the writable attribute.
    ///
    /// The policy lives in the platform; the radio only hands over the ATT
    /// payload.
    fn on_bulk_gatt_write(l2cap_len: u16, payload: &[u8]);

    /// A bulk GATT read was issued for the readable attribute.
    ///
    /// The policy lives in the platform; the radio only reports that the read
    /// happened.
    fn on_bulk_gatt_read();

    /// Dispatch one received ATT frame through the platform-owned composed
    /// profile.
    ///
    /// The radio sees only the encoded response; every value binding and the
    /// profile itself belong to the platform. Implementations must mark this
    /// function `#[inline(never)]` so the ATT stack frame stays isolated from
    /// the non-ATT RF branch.
    fn handle_att(packet: &Packet) -> Option<Packet>;

    /// The radio established a BLE connection with `interval_units` (1.25 ms
    /// units). The platform updates its reporting cadence and clears its node
    /// report mask. The default body keeps every test double unchanged.
    fn on_connection_established(_interval_units: u16) {}

    /// The radio reached a connected bridge transmit slot.
    ///
    /// The platform owns the online-status cadence and the bridge command
    /// countdown; the radio only supplies the command timestamp it stored.
    fn on_bridge_tx(_tick: u32) {}

    /// Periodic status-read supervision.
    ///
    /// The platform owns the busy timestamp, so the radio hands it the current
    /// tick and never reads platform state. The default body is a no-op.
    fn service_status_timeout(_tick: u32) {}

    fn start_status_window() -> bool;

    fn stop_status_window();

    fn enqueue_status_response(source_addr: u8, packet: &Packet) -> StatusEnqueueOutcome;

    fn peek_status_response() -> Option<Packet>;

    fn advance_status_response();

    /// Authenticate (and decrypt in place) a mesh frame received on the
    /// auxiliary RF path.
    fn auth_aux_frame(packet: &mut Packet) -> FrameAuth;

    /// Authenticate (and decrypt in place) a GATT bridge write.
    ///
    /// Unlike [`Self::auth_aux_frame`], a link with security disabled has no
    /// session key, so the implementation rejects instead of passing the frame
    /// through; the radio only asks when security is enabled.
    fn auth_gatt_frame(packet: &mut Packet) -> FrameAuth;

    /// Encrypt a packet the radio is about to put in the TX FIFO.
    ///
    /// Packets that are not session-encrypted ATT notifications, and every
    /// packet while security is disabled, are left untouched.
    fn encrypt_tx_packet(packet: &mut Packet);

    /// A new BLE connection was established: reset the per-connection pairing
    /// state and re-seed the session IVs.
    fn on_connection_init();

    /// The BLE connection ended: clear the login state and, when a pairing
    /// attempt was left half-done, restore the stored credentials.
    fn on_connection_reset();

    /// The access code the radio programs for mesh listening and bridging.
    fn access_code() -> u32;

    /// Re-read the stored credentials and recompute the access code.
    fn reload_security();

    /// Whether mesh traffic is encrypted.
    fn security_enabled() -> bool;

    /// Whether the connected peer has completed the pairing login and may
    /// issue commands.
    fn session_authenticated() -> bool;

    /// The peer wrote the pairing attribute. The radio hands over the ATT
    /// payload untouched; the protocol belongs to the platform.
    fn on_pair_write(payload: &[u8]);

    /// The peer read the pairing attribute. The reply is deferred: the radio
    /// collects it later through [`Self::poll_deferred_att`].
    fn on_pair_read();

    /// Periodic pairing service, called from the BLE slave loop: the platform
    /// advances its re-pair state machine and applies any due effect.
    fn service_pairing();
}

#[cfg(test)]
mod test_window {
    use super::*;
    use crate::types::{StatusRecord, MESH_NODE_MAX_NUM};
    use core::sync::atomic::{AtomicBool, AtomicU8, AtomicUsize};
    use mesh_protocol::packet_types::{PacketAttData, PacketL2capHead};
    use tlsr8266_hal::common::sync::CriticalSectionMutex;

    static TEST_STATUS_ACTIVE: AtomicBool = AtomicBool::new(false);
    static TEST_STATUS_READ: AtomicUsize = AtomicUsize::new(0);
    static TEST_STATUS_WRITE: AtomicUsize = AtomicUsize::new(0);
    static TEST_STATUS_RECORD_INDEX: AtomicUsize = AtomicUsize::new(0);
    /// The plan `on_connection_slot` reports, encoded as 0 = Continue,
    /// 1 = `SkipToNextEvent`, 2 = `Disconnect`, 3 = `Reschedule`.
    static TEST_CONNECTION_PLAN: AtomicU8 = AtomicU8::new(0);
    /// Number of `LinkEvent::Disconnected` notifications the radio delivered.
    static TEST_LINK_DISCONNECTS: AtomicUsize = AtomicUsize::new(0);
    /// What `allow_aux_rx` reports; defaults to "allowed".
    static TEST_ALLOW_AUX_RX: AtomicBool = AtomicBool::new(true);
    /// Whether `submit_aux_frame` reports a full ingress queue.
    static TEST_SUBMIT_FULL: AtomicBool = AtomicBool::new(false);
    /// Number of frames accepted by `submit_aux_frame`.
    static TEST_SUBMITTED: AtomicUsize = AtomicUsize::new(0);
    /// The last frame `submit_aux_frame` accepted.
    static TEST_LAST_SUBMIT: CriticalSectionMutex<Option<RadioFrame>> =
        CriticalSectionMutex::new(None);
    /// Number of connected bridge slots handed to this stub.
    static TEST_BRIDGE_SLOTS: AtomicUsize = AtomicUsize::new(0);
    /// Connection interval units reported by `on_connection_established`.
    static TEST_CONNECTION_INTERVAL: AtomicUsize = AtomicUsize::new(0);
    /// Number of periodic status-read supervision calls.
    static TEST_STATUS_TIMEOUTS: AtomicUsize = AtomicUsize::new(0);
    /// What `receive_window_override_us` reports; `0` means "no override".
    static TEST_RECEIVE_WINDOW_OVERRIDE_US: AtomicUsize = AtomicUsize::new(0);
    /// Verdicts the stub reports for `auth_aux_frame` / `auth_gatt_frame`,
    /// encoded 0 = Accepted, 1 = Rejected, 2 = Deferred.
    static TEST_AUTH_AUX: AtomicU8 = AtomicU8::new(0);
    static TEST_AUTH_GATT: AtomicU8 = AtomicU8::new(0);
    /// Per-method call counters, indexed by [`TestSecurityCall`].
    static TEST_SECURITY_CALLS: [AtomicUsize; 7] = [
        AtomicUsize::new(0),
        AtomicUsize::new(0),
        AtomicUsize::new(0),
        AtomicUsize::new(0),
        AtomicUsize::new(0),
        AtomicUsize::new(0),
        AtomicUsize::new(0),
    ];

    // The platform owns the real security state. These stand in for it so the
    // radio's own logic (access code filtering, login gating, the half-done
    // pairing reload) can be driven without the platform.

    /// Access code the stub reports.
    pub(crate) static STUB_ACCESS_CODE: core::sync::atomic::AtomicU32 =
        core::sync::atomic::AtomicU32::new(0);
    /// Whether the stub reports a logged-in peer.
    pub(crate) static STUB_LOGGED_IN: AtomicBool = AtomicBool::new(false);
    /// Whether the stub reports encrypted mesh traffic.
    pub(crate) static STUB_SECURITY_ON: AtomicBool = AtomicBool::new(false);
    /// A pairing attempt was left half-done: the next connection reset reloads
    /// the stored credentials, then clears this.
    pub(crate) static STUB_PAIRING_UNSETTLED: AtomicBool = AtomicBool::new(false);
    /// The packet `poll_deferred_att` hands out once.
    static TEST_DEFERRED_ATT: CriticalSectionMutex<Option<Packet>> =
        CriticalSectionMutex::new(None);
    static TEST_STATUS_PACKETS: CriticalSectionMutex<[Packet; 16]> = CriticalSectionMutex::new(
        [Packet {
            att_data: PacketAttData {
                head: PacketL2capHead {
                    dma_len: 0,
                    _type: 0,
                    rf_len: 0,
                    l2cap_len: 0,
                    chan_id: 0,
                },
                att: 0,
                hl: 0,
                hh: 0,
                dat: [0; 23],
            },
        }; 16],
    );
    static TEST_STATUS_RECORDS: CriticalSectionMutex<[StatusRecord; MESH_NODE_MAX_NUM]> =
        CriticalSectionMutex::new(
            [StatusRecord {
                adr: [0],
                alarm_id: 0,
            }; MESH_NODE_MAX_NUM],
        );

    /// The security-facing coexistence methods the stub counts.
    #[derive(Clone, Copy)]
    pub(crate) enum TestSecurityCall {
        AuthAux = 0,
        AuthGatt = 1,
        Encrypt = 2,
        ConnectionInit = 3,
        ConnectionReset = 4,
        Reload = 5,
        ServicePairing = 6,
    }

    fn record_test_security_call(call: TestSecurityCall) {
        TEST_SECURITY_CALLS[call as usize].fetch_add(1, core::sync::atomic::Ordering::Relaxed);
    }

    fn frame_auth_from_test(code: u8) -> FrameAuth {
        match code {
            1 => FrameAuth::Rejected,
            2 => FrameAuth::Deferred,
            _ => FrameAuth::Accepted,
        }
    }

    fn frame_auth_to_test(auth: FrameAuth) -> u8 {
        match auth {
            FrameAuth::Accepted => 0,
            FrameAuth::Rejected => 1,
            FrameAuth::Deferred => 2,
        }
    }

    pub(crate) struct TestRadioCoexistence;

    impl TestRadioCoexistence {
        /// Queue the packet the next `poll_deferred_att` returns.
        pub(crate) fn set_deferred_att_for_test(packet: Option<Packet>) {
            *TEST_DEFERRED_ATT.lock() = packet;
        }

        /// Restore every test hook to its default.
        pub(crate) fn reset() {
            TEST_STATUS_ACTIVE.store(false, core::sync::atomic::Ordering::Relaxed);
            TEST_STATUS_READ.store(0, core::sync::atomic::Ordering::Relaxed);
            TEST_STATUS_WRITE.store(0, core::sync::atomic::Ordering::Relaxed);
            TEST_STATUS_RECORD_INDEX.store(0, core::sync::atomic::Ordering::Relaxed);
            TEST_CONNECTION_PLAN.store(0, core::sync::atomic::Ordering::Relaxed);
            TEST_LINK_DISCONNECTS.store(0, core::sync::atomic::Ordering::Relaxed);
            TEST_ALLOW_AUX_RX.store(true, core::sync::atomic::Ordering::Relaxed);
            TEST_SUBMIT_FULL.store(false, core::sync::atomic::Ordering::Relaxed);
            TEST_SUBMITTED.store(0, core::sync::atomic::Ordering::Relaxed);
            *TEST_LAST_SUBMIT.lock() = None;
            TEST_BRIDGE_SLOTS.store(0, core::sync::atomic::Ordering::Relaxed);
            TEST_CONNECTION_INTERVAL.store(0, core::sync::atomic::Ordering::Relaxed);
            TEST_STATUS_TIMEOUTS.store(0, core::sync::atomic::Ordering::Relaxed);
            TEST_RECEIVE_WINDOW_OVERRIDE_US.store(0, core::sync::atomic::Ordering::Relaxed);
            TEST_AUTH_AUX.store(0, core::sync::atomic::Ordering::Relaxed);
            TEST_AUTH_GATT.store(0, core::sync::atomic::Ordering::Relaxed);
            for calls in &TEST_SECURITY_CALLS {
                calls.store(0, core::sync::atomic::Ordering::Relaxed);
            }
            STUB_ACCESS_CODE.store(0, core::sync::atomic::Ordering::Relaxed);
            STUB_LOGGED_IN.store(false, core::sync::atomic::Ordering::Relaxed);
            STUB_SECURITY_ON.store(false, core::sync::atomic::Ordering::Relaxed);
            STUB_PAIRING_UNSETTLED.store(false, core::sync::atomic::Ordering::Relaxed);
            *TEST_DEFERRED_ATT.lock() = None;
            TEST_STATUS_PACKETS.lock().fill(Packet {
                att_data: PacketAttData::default(),
            });
            TEST_STATUS_RECORDS.lock().fill(StatusRecord {
                adr: [0],
                alarm_id: 0,
            });
        }

        /// Read pointers and record indices were asserted by the node-status
        /// writer's tests; the platform owns that policy now, so only the two
        /// setters the remaining radio tests drive are kept.
        pub(crate) fn set_read_pointer(index: usize) {
            TEST_STATUS_READ.store(index, core::sync::atomic::Ordering::Relaxed);
        }

        pub(crate) fn set_write_pointer(index: usize) {
            TEST_STATUS_WRITE.store(index, core::sync::atomic::Ordering::Relaxed);
        }

        /// How many link-layer disconnects the radio reported.
        pub(crate) fn link_disconnects() -> usize {
            TEST_LINK_DISCONNECTS.load(core::sync::atomic::Ordering::Relaxed)
        }

        /// Allow (or suspend) auxiliary RF reception.
        pub(crate) fn set_allow_aux_rx_for_test(allowed: bool) {
            TEST_ALLOW_AUX_RX.store(allowed, core::sync::atomic::Ordering::Relaxed);
        }

        /// Program the receive-window override the next slot reports, in µs;
        /// `0` restores "no override".
        pub(crate) fn set_receive_window_override_for_test(us: u32) {
            TEST_RECEIVE_WINDOW_OVERRIDE_US
                .store(us as usize, core::sync::atomic::Ordering::Relaxed);
        }

        /// Program the verdict `auth_aux_frame` reports.
        pub(crate) fn set_auth_aux_for_test(auth: FrameAuth) {
            TEST_AUTH_AUX.store(
                frame_auth_to_test(auth),
                core::sync::atomic::Ordering::Relaxed,
            );
        }

        /// How many times the radio called the given security method.
        pub(crate) fn security_calls(call: TestSecurityCall) -> usize {
            TEST_SECURITY_CALLS[call as usize].load(core::sync::atomic::Ordering::Relaxed)
        }

        /// Program the plan the next `on_connection_slot` reports.
        pub(crate) fn set_connection_plan_for_test(plan: ConnectionPlan) {
            let encoded = match plan {
                ConnectionPlan::Continue => 0,
                ConnectionPlan::SkipToNextEvent => 1,
                ConnectionPlan::Disconnect => 2,
                ConnectionPlan::Transmit(_) | ConnectionPlan::Reschedule { .. } => 3,
            };
            TEST_CONNECTION_PLAN.store(encoded, core::sync::atomic::Ordering::Relaxed);
        }

        /// Report a full ingress queue from the next `submit_aux_frame` call.
        pub(crate) fn set_submit_full_for_test(full: bool) {
            TEST_SUBMIT_FULL.store(full, core::sync::atomic::Ordering::Relaxed);
        }

        /// How many frames `submit_aux_frame` accepted.
        pub(crate) fn submitted_count() -> usize {
            TEST_SUBMITTED.load(core::sync::atomic::Ordering::Relaxed)
        }

        /// The last frame `submit_aux_frame` accepted.
        pub(crate) fn last_submitted() -> Option<RadioFrame> {
            *TEST_LAST_SUBMIT.lock()
        }

        /// How many connected bridge slots the radio handed over.
        pub(crate) fn bridge_slots() -> usize {
            TEST_BRIDGE_SLOTS.load(core::sync::atomic::Ordering::Relaxed)
        }
    }

    impl RadioCoexistence for TestRadioCoexistence {
        fn link_identity() -> LinkIdentity {
            LinkIdentity {
                mac: [0x11, 0x22, 0x33, 0x44, 0x55, 0x66],
                device_address: 0x2211,
                vendor_id: 0x0211,
                adv_payload: [0; 31],
                adv_len: 0,
                scan_rsp_payload: {
                    let mut payload = [0u8; 31];
                    payload[0..2].copy_from_slice(&0x0211u16.to_le_bytes());
                    payload[2..4].copy_from_slice(&0x0211u16.to_le_bytes());
                    payload[4..8].copy_from_slice(&0x44332211u32.to_le_bytes());
                    payload[8..10].copy_from_slice(&0x1234u16.to_le_bytes());
                    payload[10] = 0x01;
                    payload[11..13].copy_from_slice(&0x2211u16.to_le_bytes());
                    payload
                },
                scan_rsp_len: 31,
            }
        }

        fn auxiliary_rf() -> AuxiliaryRfPlan {
            AuxiliaryRfPlan {
                access_code: 0,
                listen_channels: [37, 38, 39, 40],
            }
        }

        fn on_aux_receive(_frame: &RadioFrame, _context: RxContext) -> RadioAction {
            RadioAction::Continue
        }

        fn submit_aux_frame(frame: RadioFrame) -> Result<(), QueueFull> {
            if TEST_SUBMIT_FULL.load(core::sync::atomic::Ordering::Relaxed) {
                return Err(QueueFull { dropped_total: 1 });
            }
            *TEST_LAST_SUBMIT.lock() = Some(frame);
            TEST_SUBMITTED.fetch_add(1, core::sync::atomic::Ordering::Relaxed);
            Ok(())
        }

        fn on_link_event(event: LinkEvent) -> LinkAction {
            if event == LinkEvent::Disconnected {
                TEST_LINK_DISCONNECTS.fetch_add(1, core::sync::atomic::Ordering::Relaxed);
            }
            LinkAction::None
        }

        fn on_connection_slot(_slot: ConnectionSlot) -> ConnectionPlan {
            match TEST_CONNECTION_PLAN.load(core::sync::atomic::Ordering::Relaxed) {
                1 => ConnectionPlan::SkipToNextEvent,
                2 => ConnectionPlan::Disconnect,
                _ => ConnectionPlan::Continue,
            }
        }

        fn on_aux_listen_slot(_slot: ListenSlot) -> RadioAction {
            RadioAction::Ignore
        }

        fn on_post_advertisement(_slot: AdvertisementSlot) -> RadioAction {
            RadioAction::Continue
        }

        fn on_connection_established(interval_units: u16) {
            TEST_CONNECTION_INTERVAL.store(
                interval_units as usize,
                core::sync::atomic::Ordering::Relaxed,
            );
        }

        fn on_bridge_slot(_tick: u32) {
            TEST_BRIDGE_SLOTS.fetch_add(1, core::sync::atomic::Ordering::Relaxed);
        }

        fn on_bridge_tx(_tick: u32) {
            TEST_BRIDGE_SLOTS.fetch_add(1, core::sync::atomic::Ordering::Relaxed);
        }

        fn service_status_timeout(_tick: u32) {
            TEST_STATUS_TIMEOUTS.fetch_add(1, core::sync::atomic::Ordering::Relaxed);
        }

        fn poll_deferred_att() -> Option<AttTxPacket> {
            TEST_DEFERRED_ATT
                .lock()
                .take()
                .map(|packet| AttTxPacket { packet })
        }

        fn allow_aux_rx() -> bool {
            TEST_ALLOW_AUX_RX.load(core::sync::atomic::Ordering::Relaxed)
        }

        fn receive_window_override_us() -> Option<u32> {
            match TEST_RECEIVE_WINDOW_OVERRIDE_US.load(core::sync::atomic::Ordering::Relaxed) {
                0 => None,
                us => Some(us as u32),
            }
        }

        fn on_bulk_gatt_write(_l2cap_len: u16, _payload: &[u8]) {}

        fn on_bulk_gatt_read() {}

        fn handle_att(_packet: &Packet) -> Option<Packet> {
            // Radio unit tests exercise coexistence and codec mechanics, not
            // the platform profile: the radio owns no profile to dispatch.
            None
        }

        fn start_status_window() -> bool {
            TEST_STATUS_ACTIVE.store(true, core::sync::atomic::Ordering::Relaxed);
            TEST_STATUS_READ.store(0, core::sync::atomic::Ordering::Relaxed);
            TEST_STATUS_WRITE.store(0, core::sync::atomic::Ordering::Relaxed);
            TEST_STATUS_RECORD_INDEX.store(0, core::sync::atomic::Ordering::Relaxed);
            TEST_STATUS_PACKETS.lock().fill(Packet {
                att_data: PacketAttData::default(),
            });
            TEST_STATUS_RECORDS.lock().fill(StatusRecord {
                adr: [0],
                alarm_id: 0,
            });
            true
        }

        fn stop_status_window() {
            TEST_STATUS_ACTIVE.store(false, core::sync::atomic::Ordering::Relaxed);
            TEST_STATUS_READ.store(0, core::sync::atomic::Ordering::Relaxed);
            TEST_STATUS_WRITE.store(0, core::sync::atomic::Ordering::Relaxed);
            TEST_STATUS_RECORD_INDEX.store(0, core::sync::atomic::Ordering::Relaxed);
            TEST_STATUS_RECORDS.lock().fill(StatusRecord {
                adr: [0],
                alarm_id: 0,
            });
        }

        fn enqueue_status_response(source_addr: u8, packet: &Packet) -> StatusEnqueueOutcome {
            if !TEST_STATUS_ACTIVE.load(core::sync::atomic::Ordering::Relaxed) {
                return StatusEnqueueOutcome::Rejected;
            }

            let record_index = TEST_STATUS_RECORD_INDEX.load(core::sync::atomic::Ordering::Relaxed);
            if record_index != 0
                && TEST_STATUS_RECORDS
                    .lock()
                    .iter()
                    .take(record_index)
                    .any(|record| record.adr[0] == source_addr)
            {
                return StatusEnqueueOutcome::Duplicate;
            }

            let read = TEST_STATUS_READ.load(core::sync::atomic::Ordering::Relaxed);
            let write = TEST_STATUS_WRITE.load(core::sync::atomic::Ordering::Relaxed);
            if (write + 1) % 16 == read || record_index >= MESH_NODE_MAX_NUM {
                return StatusEnqueueOutcome::Rejected;
            }

            TEST_STATUS_RECORDS.lock()[record_index].adr[0] = source_addr;
            TEST_STATUS_RECORD_INDEX.store(record_index + 1, core::sync::atomic::Ordering::Relaxed);
            TEST_STATUS_PACKETS.lock()[write] = *packet;
            TEST_STATUS_WRITE.store((write + 1) % 16, core::sync::atomic::Ordering::Relaxed);
            StatusEnqueueOutcome::Added
        }

        fn peek_status_response() -> Option<Packet> {
            let read = TEST_STATUS_READ.load(core::sync::atomic::Ordering::Relaxed);
            let write = TEST_STATUS_WRITE.load(core::sync::atomic::Ordering::Relaxed);
            if read == write {
                None
            } else {
                Some(TEST_STATUS_PACKETS.lock()[read])
            }
        }

        fn advance_status_response() {
            let read = TEST_STATUS_READ.load(core::sync::atomic::Ordering::Relaxed);
            let write = TEST_STATUS_WRITE.load(core::sync::atomic::Ordering::Relaxed);
            if read != write {
                TEST_STATUS_READ.store((read + 1) % 16, core::sync::atomic::Ordering::Relaxed);
            }
        }

        fn auth_aux_frame(_packet: &mut Packet) -> FrameAuth {
            record_test_security_call(TestSecurityCall::AuthAux);
            frame_auth_from_test(TEST_AUTH_AUX.load(core::sync::atomic::Ordering::Relaxed))
        }

        fn auth_gatt_frame(_packet: &mut Packet) -> FrameAuth {
            record_test_security_call(TestSecurityCall::AuthGatt);
            frame_auth_from_test(TEST_AUTH_GATT.load(core::sync::atomic::Ordering::Relaxed))
        }

        fn encrypt_tx_packet(_packet: &mut Packet) {
            record_test_security_call(TestSecurityCall::Encrypt);
        }

        fn on_connection_init() {
            record_test_security_call(TestSecurityCall::ConnectionInit);
        }

        fn on_connection_reset() {
            record_test_security_call(TestSecurityCall::ConnectionReset);
            // The stand-in for the real reset: clear the login and, when a
            // pairing attempt was left half-done, restore the stored keys.
            STUB_LOGGED_IN.store(false, core::sync::atomic::Ordering::Relaxed);
            if STUB_PAIRING_UNSETTLED.swap(false, core::sync::atomic::Ordering::Relaxed) {
                record_test_security_call(TestSecurityCall::Reload);
            }
        }

        fn access_code() -> u32 {
            STUB_ACCESS_CODE.load(core::sync::atomic::Ordering::Relaxed)
        }

        fn reload_security() {
            record_test_security_call(TestSecurityCall::Reload);
        }

        fn security_enabled() -> bool {
            STUB_SECURITY_ON.load(core::sync::atomic::Ordering::Relaxed)
        }

        fn session_authenticated() -> bool {
            STUB_LOGGED_IN.load(core::sync::atomic::Ordering::Relaxed)
        }

        fn on_pair_write(_payload: &[u8]) {}

        fn on_pair_read() {}

        fn service_pairing() {
            record_test_security_call(TestSecurityCall::ServicePairing);
        }
    }
}

#[cfg(test)]
pub(crate) use test_window::{
    TestRadioCoexistence, TestSecurityCall, STUB_ACCESS_CODE, STUB_LOGGED_IN,
    STUB_PAIRING_UNSETTLED, STUB_SECURITY_ON,
};

#[cfg(test)]
mod tests {
    use super::*;
    use mesh_protocol::packet_types::PacketL2capHead;

    fn assert_copy<T: Copy>() {}

    fn packet() -> Packet {
        Packet {
            head: PacketL2capHead::default(),
        }
    }

    #[test]
    fn types_construct_and_remain_copy() {
        let identity = LinkIdentity {
            mac: [1, 2, 3, 4, 5, 6],
            device_address: 0x1234,
            vendor_id: 0x5678,
            adv_payload: [7; 31],
            adv_len: 31,
            scan_rsp_payload: [8; 31],
            scan_rsp_len: 31,
        };
        let identity_copy = identity;
        assert_eq!(identity_copy.mac, identity.mac);

        let auxiliary_rf = AuxiliaryRfPlan {
            access_code: 0x1234_5678,
            listen_channels: [37, 38, 39, 40],
        };
        assert_eq!(auxiliary_rf.listen_channels, [37, 38, 39, 40]);

        let frame = RadioFrame {
            tag: FrameIngressTag::RfValidatedAux,
            rf_validated: true,
            packet: packet(),
        };
        let frame_copy = frame;
        assert!(matches!(frame_copy.tag, FrameIngressTag::RfValidatedAux));
        assert!(frame_copy.rf_validated);

        assert_copy::<LinkIdentity>();
        assert_copy::<AuxiliaryRfPlan>();
        assert_copy::<FrameIngressTag>();
        assert_copy::<RadioFrame>();
    }

    #[test]
    fn bounded_context_types_construct_and_remain_copy() {
        let queue_full = QueueFull { dropped_total: 3 };
        let rx_context = RxContext {
            rssi: 194,
            channel: 39,
            rx_tick: 1234,
        };
        let connection_slot = ConnectionSlot {
            connected_tick: 100,
            next_connect_tick: 148,
            interval_ticks: 48,
            tx_ready: true,
            current_tick: 120,
        };
        let listen_slot = ListenSlot {
            tick: 200,
            cycle: 2,
        };
        let advertisement_slot = AdvertisementSlot {
            tick: 300,
            cycle: 3,
        };

        assert_copy::<QueueFull>();
        assert_copy::<RxContext>();
        assert_copy::<ConnectionSlot>();
        assert_copy::<ListenSlot>();
        assert_copy::<AdvertisementSlot>();
        assert_eq!(queue_full.dropped_total, 3);
        assert_eq!(rx_context.channel, 39);
        assert!(connection_slot.tx_ready);
        assert_eq!(connection_slot.current_tick, 120);
        assert_eq!(listen_slot.cycle, 2);
        assert_eq!(advertisement_slot.cycle, 3);
    }

    #[test]
    fn actions_plans_and_att_remain_copy() {
        assert_copy::<RadioAction>();
        assert_copy::<StatusEnqueueOutcome>();
        assert_copy::<LinkEvent>();
        assert_copy::<LinkAction>();
        assert_copy::<ConnectionPlan>();
        assert_copy::<AttTxPacket>();

        let actions = [
            RadioAction::Ignore,
            RadioAction::Continue,
            RadioAction::Transmit(packet()),
            RadioAction::ScheduleListen { delay_us: 250 },
        ];
        assert!(matches!(actions[2], RadioAction::Transmit(_)));

        let plans = [
            ConnectionPlan::Continue,
            ConnectionPlan::Transmit(packet()),
            ConnectionPlan::Disconnect,
            ConnectionPlan::Reschedule { delay_us: 500 },
            ConnectionPlan::SkipToNextEvent,
        ];
        assert!(matches!(plans[2], ConnectionPlan::Disconnect));
        assert!(matches!(plans[4], ConnectionPlan::SkipToNextEvent));

        let att = AttTxPacket { packet: packet() };
        let att_copy = att;
        assert!(matches!(att_copy.packet.head(), _));
    }

    struct CompatRadio;

    impl RadioCoexistence for CompatRadio {
        fn link_identity() -> LinkIdentity {
            LinkIdentity {
                mac: [0; 6],
                device_address: 0,
                vendor_id: 0,
                adv_payload: [0; 31],
                adv_len: 0,
                scan_rsp_payload: [0; 31],
                scan_rsp_len: 0,
            }
        }

        fn auxiliary_rf() -> AuxiliaryRfPlan {
            AuxiliaryRfPlan {
                access_code: 0,
                listen_channels: [37, 38, 39, 0],
            }
        }

        fn on_aux_receive(_frame: &RadioFrame, _context: RxContext) -> RadioAction {
            RadioAction::Continue
        }

        fn submit_aux_frame(_frame: RadioFrame) -> Result<(), QueueFull> {
            Ok(())
        }

        fn on_link_event(event: LinkEvent) -> LinkAction {
            match event {
                LinkEvent::Disconnected => LinkAction::ResumeAdvertising,
                _ => LinkAction::None,
            }
        }

        fn on_connection_slot(_slot: ConnectionSlot) -> ConnectionPlan {
            ConnectionPlan::Continue
        }

        fn on_aux_listen_slot(_slot: ListenSlot) -> RadioAction {
            RadioAction::Ignore
        }

        fn on_post_advertisement(_slot: AdvertisementSlot) -> RadioAction {
            RadioAction::Continue
        }

        fn poll_deferred_att() -> Option<AttTxPacket> {
            None
        }

        fn allow_aux_rx() -> bool {
            true
        }

        fn receive_window_override_us() -> Option<u32> {
            None
        }

        fn on_bulk_gatt_write(_l2cap_len: u16, _payload: &[u8]) {}

        fn on_bulk_gatt_read() {}

        fn handle_att(_packet: &Packet) -> Option<Packet> {
            None
        }

        fn start_status_window() -> bool {
            false
        }

        fn stop_status_window() {}

        fn enqueue_status_response(_source_addr: u8, _packet: &Packet) -> StatusEnqueueOutcome {
            StatusEnqueueOutcome::Rejected
        }

        fn peek_status_response() -> Option<Packet> {
            None
        }

        fn advance_status_response() {}

        fn auth_aux_frame(_packet: &mut Packet) -> FrameAuth {
            FrameAuth::Accepted
        }

        fn auth_gatt_frame(_packet: &mut Packet) -> FrameAuth {
            FrameAuth::Rejected
        }

        fn encrypt_tx_packet(_packet: &mut Packet) {}

        fn on_connection_init() {}

        fn on_connection_reset() {}

        fn access_code() -> u32 {
            0
        }

        fn reload_security() {}

        fn security_enabled() -> bool {
            false
        }

        fn session_authenticated() -> bool {
            true
        }

        fn on_pair_write(_payload: &[u8]) {}

        fn on_pair_read() {}

        fn service_pairing() {}
    }

    #[test]
    fn frame_auth_is_copy_and_distinguishes_verdicts() {
        assert_copy::<FrameAuth>();
        assert_ne!(FrameAuth::Accepted, FrameAuth::Rejected);
        assert_ne!(FrameAuth::Rejected, FrameAuth::Deferred);
    }

    #[test]
    fn zst_trait_implementation_is_compatible() {
        let identity = CompatRadio::link_identity();
        assert_eq!(identity.device_address, 0);

        let frame = RadioFrame {
            tag: FrameIngressTag::GattBridge,
            rf_validated: false,
            packet: packet(),
        };
        let context = RxContext {
            rssi: 200,
            channel: 37,
            rx_tick: 999,
        };
        assert!(matches!(
            CompatRadio::on_aux_receive(&frame, context),
            RadioAction::Continue
        ));
        assert!(CompatRadio::submit_aux_frame(frame).is_ok());
        assert_eq!(
            CompatRadio::on_link_event(LinkEvent::Disconnected),
            LinkAction::ResumeAdvertising
        );
        assert!(matches!(
            CompatRadio::on_connection_slot(ConnectionSlot {
                connected_tick: 1,
                next_connect_tick: 2,
                interval_ticks: 1,
                tx_ready: false,
                current_tick: 2,
            }),
            ConnectionPlan::Continue
        ));
        assert!(matches!(
            CompatRadio::on_aux_listen_slot(ListenSlot { tick: 1, cycle: 1 }),
            RadioAction::Ignore
        ));
        assert!(matches!(
            CompatRadio::on_post_advertisement(AdvertisementSlot { tick: 1, cycle: 1 }),
            RadioAction::Continue
        ));
        assert!(CompatRadio::poll_deferred_att().is_none());
        assert!(
            CompatRadio::allow_aux_rx(),
            "the compatibility adapter keeps auxiliary RX enabled"
        );
        assert_eq!(
            CompatRadio::receive_window_override_us(),
            None,
            "the compatibility adapter keeps the normal receive window"
        );
        CompatRadio::on_bulk_gatt_write(7, &[0; 7]);
        CompatRadio::on_bulk_gatt_read();

        let mut frame_packet = packet();
        assert_eq!(
            CompatRadio::auth_aux_frame(&mut frame_packet),
            FrameAuth::Accepted
        );
        assert_eq!(
            CompatRadio::auth_gatt_frame(&mut frame_packet),
            FrameAuth::Rejected
        );
        CompatRadio::encrypt_tx_packet(&mut frame_packet);
        CompatRadio::on_connection_init();
        CompatRadio::on_connection_reset();
        CompatRadio::reload_security();
        CompatRadio::on_pair_write(&[0; 4]);
        CompatRadio::on_pair_read();
        assert_eq!(CompatRadio::access_code(), 0);
        assert!(!CompatRadio::security_enabled());
        assert!(CompatRadio::session_authenticated());
    }
}
