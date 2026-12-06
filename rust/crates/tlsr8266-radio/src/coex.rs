//! Pure radio coexistence contract types.
//!
//! This module provides fixed-stack, Copy value types and a static ZST trait
//! for auxiliary RF and BLE link scheduling. It does not own or create a queue.
//!
//! The status window, the GATT bulk-transfer paths and the pairing attribute
//! handlers are not here: the platform calls its own `window`, `ota::gatt` and
//! `mesh::pairing` modules directly, so the radio carries no forwarding copies
//! of them.

use mesh_protocol::packet_types::{AdvRspPrivate, Packet};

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
    pub packet: Packet,
}

/// Action to take for a connection slot.
#[derive(Clone, Copy)]
pub enum ConnectionPlan {
    Continue,
    Disconnect,
    /// The implementation serviced this slot itself.
    ///
    /// The radio must reschedule the next connection event and return without
    /// running bridge or mesh work for this slot.
    SkipToNextEvent,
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
    /// The low six MAC bytes the link-layer filters on.
    fn link_mac() -> [u8; 6];

    /// The private scan-response payload the peer sees.
    fn scan_response() -> AdvRspPrivate;

    /// Hand one auxiliary RF frame to the platform's single mesh ingress.
    ///
    /// The platform owns the queue and counts a full-queue drop itself, so the
    /// radio has nothing to report back.
    fn submit_aux_frame(frame: RadioFrame);

    /// The BLE link was lost (the supervision timeout expired).
    ///
    /// The platform decides whether that fails an in-flight OTA transfer.
    fn on_link_lost();

    /// The radio reached a connection slot. The current system tick is sampled
    /// once by the radio; the platform owns the elapsed-time decision.
    fn on_connection_slot(current_tick: u32) -> ConnectionPlan;

    /// An advertisement sequence completed.
    fn on_post_advertisement();

    /// The radio established a BLE connection with `interval_units` (1.25 ms
    /// units). The platform updates its reporting cadence, resets the
    /// per-connection pairing state and re-seeds the session IVs.
    fn on_connection_init(interval_units: u16);

    /// The next ATT packet the platform owes the peer, if any (the deferred
    /// reply to a pair read). The radio queues it for transmission as is.
    fn poll_deferred_att() -> Option<AttTxPacket>;

    /// The next status packet the platform owes the connected central, if any.
    ///
    /// The platform owns the status window and the BLE node-status report; it
    /// implements this hook and the radio only transports the returned packet.
    fn poll_status_notification() -> Option<AttTxPacket>;

    /// The radio reached a bridge-command slot.
    ///
    /// The platform owns the bridge countdown; the radio only supplies the tick
    /// at which the bridged command arrived.
    fn on_bridge_slot(tick: u32);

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

    /// Dispatch one received ATT frame through the platform-owned composed
    /// profile.
    ///
    /// The radio sees only the encoded response; every value binding and the
    /// profile itself belong to the platform. Implementations must mark this
    /// function `#[inline(never)]` so the ATT stack frame stays isolated from
    /// the non-ATT RF branch.
    ///
    /// The radio calls this in interrupt context and never while a receive
    /// window is open: the PDUs of a connection event are held in the receive
    /// ring and handed over, in arrival order, after the window has closed and
    /// before [`RadioCoexistence::on_connection_slot`]. The implementation's
    /// run time therefore never costs the central an acknowledged packet.
    fn handle_att(packet: &Packet) -> Option<Packet>;

    /// The radio reached a connected bridge transmit slot.
    ///
    /// The platform owns the online-status cadence and the bridge command
    /// countdown; the radio only supplies the command timestamp it stored.
    fn on_bridge_tx(tick: u32);

    /// Periodic status-read supervision.
    ///
    /// The platform owns the busy timestamp, so the radio hands it the current
    /// tick and never reads platform state.
    fn service_status_timeout(tick: u32);

    /// Authenticate (and decrypt in place) a mesh frame received on the
    /// auxiliary RF path.
    fn auth_aux_frame(packet: &mut Packet) -> FrameAuth;

    /// Encrypt a packet the radio is about to put in the TX FIFO.
    ///
    /// Packets that are not session-encrypted ATT notifications, and every
    /// packet while security is disabled, are left untouched.
    fn encrypt_tx_packet(packet: &mut Packet);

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

    /// Periodic pairing service, called from the BLE slave loop: the platform
    /// advances its re-pair state machine and applies any due effect.
    fn service_pairing();
}

#[cfg(test)]
mod test_window {
    use super::*;
    use core::sync::atomic::{AtomicBool, AtomicU8, AtomicUsize};
    use tlsr8266_hal::common::sync::CriticalSectionMutex;

    /// The plan `on_connection_slot` reports, encoded as 0 = Continue,
    /// 1 = `SkipToNextEvent`, 2 = `Disconnect`.
    static TEST_CONNECTION_PLAN: AtomicU8 = AtomicU8::new(0);
    /// Number of `on_link_lost` notifications the radio delivered.
    static TEST_LINK_DISCONNECTS: AtomicUsize = AtomicUsize::new(0);
    /// What `allow_aux_rx` reports; defaults to "allowed".
    static TEST_ALLOW_AUX_RX: AtomicBool = AtomicBool::new(true);
    /// Number of frames accepted by `submit_aux_frame`.
    static TEST_SUBMITTED: AtomicUsize = AtomicUsize::new(0);
    /// Number of connected bridge slots handed to this stub.
    static TEST_BRIDGE_SLOTS: AtomicUsize = AtomicUsize::new(0);
    /// Connection interval units reported by `on_connection_init`.
    static TEST_CONNECTION_INTERVAL: AtomicUsize = AtomicUsize::new(0);
    /// Number of periodic status-read supervision calls.
    static TEST_STATUS_TIMEOUTS: AtomicUsize = AtomicUsize::new(0);
    /// What `receive_window_override_us` reports; `0` means "no override".
    static TEST_RECEIVE_WINDOW_OVERRIDE_US: AtomicUsize = AtomicUsize::new(0);
    /// Verdict `auth_aux_frame` reports, encoded 0 = Accepted, 1 = Rejected,
    /// 2 = Deferred.
    static TEST_AUTH_AUX: AtomicU8 = AtomicU8::new(0);
    /// Per-method call counters, indexed by [`TestSecurityCall`].
    static TEST_SECURITY_CALLS: [AtomicUsize; 6] = [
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
    /// First ATT value byte of every PDU `handle_att` was given, in call order.
    static TEST_ATT_LOG: std::sync::Mutex<std::vec::Vec<u8>> =
        std::sync::Mutex::new(std::vec::Vec::new());

    /// The security-facing coexistence methods the stub counts.
    #[derive(Clone, Copy)]
    pub(crate) enum TestSecurityCall {
        AuthAux = 0,
        Encrypt = 1,
        ConnectionInit = 2,
        ConnectionReset = 3,
        Reload = 4,
        ServicePairing = 5,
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
            TEST_CONNECTION_PLAN.store(0, core::sync::atomic::Ordering::Relaxed);
            TEST_LINK_DISCONNECTS.store(0, core::sync::atomic::Ordering::Relaxed);
            TEST_ALLOW_AUX_RX.store(true, core::sync::atomic::Ordering::Relaxed);
            TEST_SUBMITTED.store(0, core::sync::atomic::Ordering::Relaxed);
            TEST_BRIDGE_SLOTS.store(0, core::sync::atomic::Ordering::Relaxed);
            TEST_CONNECTION_INTERVAL.store(0, core::sync::atomic::Ordering::Relaxed);
            TEST_STATUS_TIMEOUTS.store(0, core::sync::atomic::Ordering::Relaxed);
            TEST_RECEIVE_WINDOW_OVERRIDE_US.store(0, core::sync::atomic::Ordering::Relaxed);
            TEST_AUTH_AUX.store(0, core::sync::atomic::Ordering::Relaxed);
            for calls in &TEST_SECURITY_CALLS {
                calls.store(0, core::sync::atomic::Ordering::Relaxed);
            }
            STUB_ACCESS_CODE.store(0, core::sync::atomic::Ordering::Relaxed);
            STUB_LOGGED_IN.store(false, core::sync::atomic::Ordering::Relaxed);
            STUB_SECURITY_ON.store(false, core::sync::atomic::Ordering::Relaxed);
            STUB_PAIRING_UNSETTLED.store(false, core::sync::atomic::Ordering::Relaxed);
            *TEST_DEFERRED_ATT.lock() = None;
            TEST_ATT_LOG
                .lock()
                .unwrap_or_else(|poisoned| poisoned.into_inner())
                .clear();
        }

        /// First ATT value byte of every PDU the radio handed to `handle_att`,
        /// in call order.
        pub(crate) fn att_dispatches() -> std::vec::Vec<u8> {
            TEST_ATT_LOG
                .lock()
                .unwrap_or_else(|poisoned| poisoned.into_inner())
                .clone()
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
            };
            TEST_CONNECTION_PLAN.store(encoded, core::sync::atomic::Ordering::Relaxed);
        }

        /// The connection interval units the last `on_connection_init` carried.
        pub(crate) fn connection_interval() -> usize {
            TEST_CONNECTION_INTERVAL.load(core::sync::atomic::Ordering::Relaxed)
        }

        /// How many frames `submit_aux_frame` accepted.
        pub(crate) fn submitted_count() -> usize {
            TEST_SUBMITTED.load(core::sync::atomic::Ordering::Relaxed)
        }

        /// How many connected bridge slots the radio handed over.
        pub(crate) fn bridge_slots() -> usize {
            TEST_BRIDGE_SLOTS.load(core::sync::atomic::Ordering::Relaxed)
        }
    }

    impl RadioCoexistence for TestRadioCoexistence {
        fn link_mac() -> [u8; 6] {
            [0x11, 0x22, 0x33, 0x44, 0x55, 0x66]
        }

        fn scan_response() -> AdvRspPrivate {
            AdvRspPrivate {
                manufacture_id: 0x0211,
                mesh_product_uuid: 0x0211,
                mac_address: 0x44332211,
                product_uuid: 0x1234,
                status: 0x01,
                device_address: 0x2211,
                rsv: [0; 16],
            }
        }

        fn submit_aux_frame(_frame: RadioFrame) {
            TEST_SUBMITTED.fetch_add(1, core::sync::atomic::Ordering::Relaxed);
        }

        fn on_link_lost() {
            TEST_LINK_DISCONNECTS.fetch_add(1, core::sync::atomic::Ordering::Relaxed);
        }

        fn on_connection_slot(_current_tick: u32) -> ConnectionPlan {
            match TEST_CONNECTION_PLAN.load(core::sync::atomic::Ordering::Relaxed) {
                1 => ConnectionPlan::SkipToNextEvent,
                2 => ConnectionPlan::Disconnect,
                _ => ConnectionPlan::Continue,
            }
        }

        fn on_post_advertisement() {}

        fn on_connection_init(interval_units: u16) {
            record_test_security_call(TestSecurityCall::ConnectionInit);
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

        fn poll_status_notification() -> Option<AttTxPacket> {
            // The radio unit tests own no status window or product notification.
            None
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

        fn handle_att(packet: &Packet) -> Option<Packet> {
            // Radio unit tests exercise coexistence and codec mechanics, not
            // the platform profile: the radio owns no profile to dispatch. The
            // call itself is recorded, so a test can pin when and in which
            // order the radio runs the ATT server.
            TEST_ATT_LOG
                .lock()
                .unwrap_or_else(|poisoned| poisoned.into_inner())
                .push(packet.att_val().value[0]);
            None
        }

        fn auth_aux_frame(_packet: &mut Packet) -> FrameAuth {
            record_test_security_call(TestSecurityCall::AuthAux);
            frame_auth_from_test(TEST_AUTH_AUX.load(core::sync::atomic::Ordering::Relaxed))
        }

        fn encrypt_tx_packet(_packet: &mut Packet) {
            record_test_security_call(TestSecurityCall::Encrypt);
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
        let frame = RadioFrame {
            tag: FrameIngressTag::RfValidatedAux,
            packet: packet(),
        };
        let frame_copy = frame;
        assert!(matches!(frame_copy.tag, FrameIngressTag::RfValidatedAux));

        assert_copy::<FrameIngressTag>();
        assert_copy::<RadioFrame>();
    }

    #[test]
    fn plans_and_att_remain_copy() {
        assert_copy::<ConnectionPlan>();
        assert_copy::<AttTxPacket>();

        let plans = [
            ConnectionPlan::Continue,
            ConnectionPlan::Disconnect,
            ConnectionPlan::SkipToNextEvent,
        ];
        assert!(matches!(plans[1], ConnectionPlan::Disconnect));
        assert!(matches!(plans[2], ConnectionPlan::SkipToNextEvent));

        let att = AttTxPacket { packet: packet() };
        let att_copy = att;
        assert!(matches!(att_copy.packet.head(), _));
    }

    struct CompatRadio;

    impl RadioCoexistence for CompatRadio {
        fn link_mac() -> [u8; 6] {
            [0; 6]
        }

        fn scan_response() -> AdvRspPrivate {
            AdvRspPrivate::default()
        }

        fn submit_aux_frame(_frame: RadioFrame) {}

        fn on_link_lost() {}

        fn on_connection_slot(_current_tick: u32) -> ConnectionPlan {
            ConnectionPlan::Continue
        }

        fn on_post_advertisement() {}

        fn poll_deferred_att() -> Option<AttTxPacket> {
            None
        }

        fn poll_status_notification() -> Option<AttTxPacket> {
            None
        }

        fn on_bridge_slot(_tick: u32) {}

        fn on_bridge_tx(_tick: u32) {}

        fn service_status_timeout(_tick: u32) {}

        fn allow_aux_rx() -> bool {
            true
        }

        fn receive_window_override_us() -> Option<u32> {
            None
        }

        fn handle_att(_packet: &Packet) -> Option<Packet> {
            None
        }

        fn auth_aux_frame(_packet: &mut Packet) -> FrameAuth {
            FrameAuth::Accepted
        }

        fn encrypt_tx_packet(_packet: &mut Packet) {}

        fn on_connection_init(_interval_units: u16) {}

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
        let mac = CompatRadio::link_mac();
        assert_eq!(mac, [0; 6]);
        let scan = CompatRadio::scan_response();
        let scan_device_address = scan.device_address;
        assert_eq!(scan_device_address, 0);

        let frame = RadioFrame {
            tag: FrameIngressTag::GattBridge,
            packet: packet(),
        };
        CompatRadio::submit_aux_frame(frame);
        CompatRadio::on_link_lost();
        assert!(matches!(
            CompatRadio::on_connection_slot(2),
            ConnectionPlan::Continue
        ));
        CompatRadio::on_post_advertisement();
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

        let mut frame_packet = packet();
        assert_eq!(
            CompatRadio::auth_aux_frame(&mut frame_packet),
            FrameAuth::Accepted
        );
        CompatRadio::encrypt_tx_packet(&mut frame_packet);
        CompatRadio::on_connection_init(6);
        CompatRadio::on_connection_reset();
        CompatRadio::reload_security();
        assert_eq!(CompatRadio::access_code(), 0);
        assert!(!CompatRadio::security_enabled());
        assert!(CompatRadio::session_authenticated());
    }
}
