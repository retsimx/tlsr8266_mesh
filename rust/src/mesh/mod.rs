//! The mesh subsystem: packets in, packets out.
//!
//! The dependency direction is strictly downward. This directory owns the mesh
//! transport (the send/receive tasks, the retransmission queue and the relay
//! path). It may reach `tlsr8266_hal`, `mesh_protocol`, `crate::config`,
//! `crate::logging` and the `tlsr8266_radio` glue it drives; it never names
//! `app`, `irq`, `light`, `uart`, `ota`, `factory_reset`, `diagnostics` or the
//! PAC register crate (`sdk/check_layering.py` enforces it).
//!
//! Re-pairing (the state machine, the credential effect actions and the
//! device-address record) moved to `tlsr8266_platform::mesh::repair` in F-8
//! (#119); this subsystem keeps only routing, relay and status, which F-11 moves
//! next. The platform reports credential and pairing changes to the product as
//! typed events, so the light event and status-publish hooks are gone.
//!
//! One thing the subsystem cannot do itself belongs to its consumer: relay a
//! received packet to the UART bridge. It arrives through [`MeshEventHooks`],
//! registered once by `app::main_task`, and the call goes through a named
//! `#[inline(never)]` dispatcher so `sdk/stack_analysis.py` can resolve the edge
//! in the linked ELF.

use core::ptr::addr_of;
use core::sync::atomic::{AtomicU32, Ordering};

#[cfg(not(test))]
use embassy_time::{Duration, Instant, Timer, WithTimeout};
use heapless::Vec;

use crate::product::LightPlatformRadio;
use crate::{uprintln, BIT};
use mesh_protocol::packet_types::Packet;
use tlsr8266_hal::common::sync::CriticalSectionMutex;
use tlsr8266_hal::mcu::clock::{clock_time, clock_time64, CLOCK_SYS_CLOCK_1US};
use tlsr8266_platform::mesh::security::enc_packet_mesh;
use tlsr8266_platform::mesh::tx::queue_mesh_packet;
#[cfg(test)]
use tlsr8266_platform::reset_radio_state_for_test;
use tlsr8266_platform::{current_access_code, is_security_enabled, set_security_enabled};
use tlsr8266_radio::ble::flash_config::SYS_CHN_LISTEN;
use tlsr8266_radio::device_address;
use tlsr8266_radio::mesh_ll::packet_processing::rf_link_rc_data;
use tlsr8266_radio::queues::{self, SendPkt, MESH_RX_CHANNEL, MESH_TX_QUEUE, MESH_TX_WAKE};
use tlsr8266_radio::rf::drv_8266::{
    is_gatt_spp_write_packet, rf_link_slave_data_write_task, rf_set_ble_access_code,
    rf_set_ble_channel, rf_set_ble_crc_adv, rf_set_rxmode, rf_set_tx_rx_off, rf_start_srx2tx,
};

/// The application edge the mesh subsystem must not compile in: `on_uart_mesh_rx`
/// relays one received packet to the UART bridge.
///
/// The light event and the status publication the re-pair code used to need are
/// gone: the platform reports pairing and credential changes to the product as
/// typed events, so no function pointer carries them.
#[derive(Copy, Clone)]
pub struct MeshEventHooks {
    pub on_uart_mesh_rx: fn(&Packet),
}

/// Registered once by the composition root before any mesh traffic exists.
static MESH_EVENT_HOOKS: CriticalSectionMutex<Option<MeshEventHooks>> =
    CriticalSectionMutex::new(None);

/// Install the application hooks. Called by `app::main_task` before
/// `rf_drv_init(true)`, so the slots are never observed empty in production.
pub fn set_mesh_event_hooks(hooks: MeshEventHooks) {
    *MESH_EVENT_HOOKS.lock() = Some(hooks);
}

/// Hand one received mesh packet to the UART bridge.
///
/// `#[inline(never)]`: the `INDIRECT_EDGES` key `dispatch_uart_mesh_rx` resolves
/// to `uart_mesh_rx_hook`, which is the same hook the SDK's bridge calls.
#[inline(never)]
fn dispatch_uart_mesh_rx(pkt: &Packet) {
    let hooks = *MESH_EVENT_HOOKS.lock();
    if let Some(hooks) = hooks {
        (hooks.on_uart_mesh_rx)(pkt);
    }
}

/// Last `MESH_RX_CHANNEL` drop count turned into a log line.
///
/// Shared by the receive and send tasks, so it is module state rather than a
/// task local: an idle node whose receive task overflows the channel must
/// report the drop even when the send task never runs.
static LAST_REPORTED_RX_DROPS: AtomicU32 = AtomicU32::new(0);

/// Recording hook the host tests install in place of the composition root's.
///
/// The UART relay edge is a function pointer registered by `app::main_task`, so
/// a test observes it exactly the way production does: it registers a function
/// that counts and records. The counters live here rather than in `mod tests`
/// because [`reset_for_test`] has to clear them.
#[cfg(test)]
mod test_hooks {
    use super::{MeshEventHooks, Packet};
    use core::sync::atomic::{AtomicU32, Ordering};

    pub static RELAYED_PACKETS: AtomicU32 = AtomicU32::new(0);
    pub static RELAYED_SRC: AtomicU32 = AtomicU32::new(0);
    pub static RELAYED_DST: AtomicU32 = AtomicU32::new(0);

    fn record_uart_mesh_rx(pkt: &Packet) {
        RELAYED_PACKETS.store(
            RELAYED_PACKETS.load(Ordering::Relaxed) + 1,
            Ordering::Relaxed,
        );
        RELAYED_SRC.store(pkt.ll_app().value.src as u32, Ordering::Relaxed);
        RELAYED_DST.store(pkt.ll_app().value.dst as u32, Ordering::Relaxed);
    }

    /// The hook set a test starts from.
    pub fn hooks() -> MeshEventHooks {
        MeshEventHooks {
            on_uart_mesh_rx: record_uart_mesh_rx,
        }
    }

    /// Forget every call the previous test made.
    pub fn reset() {
        RELAYED_PACKETS.store(0, Ordering::Relaxed);
        RELAYED_SRC.store(0, Ordering::Relaxed);
        RELAYED_DST.store(0, Ordering::Relaxed);
    }
}

/// Restore the module-level pairing state and queues between host tests.
///
/// Host tests share one process, so a test that leaves `MESH_PAIR`, the mesh
/// queues, the radio statics or a recorded hook call behind would leak into the
/// next one. The radio state is reset through the facade, and the recording
/// hooks are reinstalled because production leaves the slot empty until
/// `app::main_task` fills it.
#[cfg(test)]
pub fn reset_for_test() {
    queues::reset_for_test();
    reset_radio_state_for_test();
    test_hooks::reset();
    set_mesh_event_hooks(test_hooks::hooks());
    critical_section::with(|_| LAST_REPORTED_RX_DROPS.store(0, Ordering::Relaxed));
}

/// Build one mesh command frame (`cmd[3]+para[10]` addressed to `para`).
///
/// The builder moved to the platform with the re-pair broadcast that shares it;
/// the firmware keeps the name its senders and tests use.
pub use tlsr8266_platform::mesh::tx::slave_tx_command as light_slave_tx_command;

/// Send a message to the mesh and return the sequence number it was given.
///
/// `data`: 13 bytes of data usually in form `[op, vendor_id_hi, vendor_id_lo, params...]`
/// `destination`: the address of the destination
/// `retransmit_count`: how many times the packet should be rebroadcast at each node
/// `send_ack`: whether the destination device should send an ack after handling it
pub fn send_mesh_message(
    data: &Vec<u8, 13>,
    destination: u16,
    retransmit_count: u8,
    send_ack: bool,
) -> [u8; 3] {
    let pkt = light_slave_tx_command(data, destination, retransmit_count, send_ack);
    queue_mesh_packet(&pkt);

    pkt.mesh().sno
}

/// Enable or disable mesh payload encryption.
pub fn mesh_security_enable(enable: bool) {
    set_security_enabled(enable);
}

/// Surface mesh TX queue overflow, one log line per change.
///
/// The SDK cannot log — it must not reach the application's UART sink — so it
/// only counts drops. Turning a counter delta into a line here keeps a
/// sustained overload visible from RTT and the UART host without a write per
/// iteration. The "last reported" mark is owned by the sender task.
fn report_tx_queue_drops(dropped_mesh_tx_seen: &mut u32) {
    let tx = queues::dropped_mesh_tx();
    if tx != *dropped_mesh_tx_seen {
        uprintln!(
            "mesh queue full: tx +{} (total {})",
            tx.wrapping_sub(*dropped_mesh_tx_seen),
            tx
        );
        *dropped_mesh_tx_seen = tx;
    }
}

/// Surface mesh RX queue overflow, one log line per change.
///
/// Both mesh tasks call this, so the "last reported" mark is module state
/// ([`LAST_REPORTED_RX_DROPS`]) rather than a task local. TC32 has no 32-bit
/// atomic read-modify-write, so the compare and the store share one
/// `critical_section::with`, the same idiom `queues::count_drop` uses: a task
/// that claims a delta advances the mark in the same section, so the other
/// task cannot log the same delta again. The line is written after the section
/// so the mask is never held across formatting or a queue push.
fn report_rx_queue_drops() {
    let rx = queues::dropped_mesh_rx();
    let delta = critical_section::with(|_| {
        let last = LAST_REPORTED_RX_DROPS.load(Ordering::Relaxed);
        if rx == last {
            None
        } else {
            LAST_REPORTED_RX_DROPS.store(rx, Ordering::Relaxed);
            Some(rx.wrapping_sub(last))
        }
    });

    if let Some(delta) = delta {
        uprintln!("mesh queue full: rx +{} (total {})", delta, rx);
    }
}

/// Outcome of the send-buffer scan, computed inside the send critical section.
enum SendScan {
    /// Nothing is queued: park on the wake signal until a producer pushes.
    Empty,
    /// Packets are queued but none is due: park until the earliest due tick.
    Wait(u64),
    /// The first due packet, removed from the buffer.
    Ready(SendPkt),
}

/// Process a single iteration of the mesh message sending task.
///
/// The scheduling scan is a three-state machine driven by one critical
/// section:
/// - [`SendScan::Empty`]: nothing queued; the buffer check happens before
///   `clock_time64()`, so host tests never touch MMIO. Park on
///   [`MESH_TX_WAKE`] until [`queues::enqueue_mesh_tx`] pushes a packet.
/// - [`SendScan::Wait`]: packets are queued but none is due yet; park on
///   [`MESH_TX_WAKE`] with a deadline of the earliest due tick.
/// - [`SendScan::Ready`]: the first due packet was removed and is
///   transmitted inline below.
///
/// A packet addressed to this device by this device is *report-only*: it is
/// handed straight to the UART bridge and neither transmitted nor
/// re-queued. Because that check runs here — in task context, after the pop
/// — the retransmit re-queue below can never loop a self-addressed packet.
///
/// The parked arms `return`, so the outer `loop` in [`mesh_packet_sender`]
/// re-enters and rescans instead of looping internally.
async fn mesh_packet_send_iteration(dropped_mesh_tx_seen: &mut u32) {
    report_tx_queue_drops(dropped_mesh_tx_seen);
    report_rx_queue_drops();

    let result = {
        // Reset before the scan: a push that lands after the scan leaves
        // the signal set, so the wake cannot be lost.
        MESH_TX_WAKE.reset();

        // Only the buffer scan runs with interrupts masked. `clock_time64`
        // nests one more critical section, exactly as before this queue
        // moved to module scope.
        let mut send_queue = MESH_TX_QUEUE.lock();

        if send_queue.is_empty() {
            SendScan::Empty
        } else {
            // Sample the clock exactly once for the whole scan.
            let now = clock_time64();

            match send_queue
                .iter()
                .enumerate()
                .find(|(_, elem)| now >= elem.delay)
            {
                Some((index, _)) => SendScan::Ready(send_queue.swap_remove(index)),
                None => match send_queue.iter().map(|e| e.delay).min() {
                    Some(earliest) => SendScan::Wait(earliest),
                    // Unreachable: `is_empty()` above gates this arm.
                    None => SendScan::Empty,
                },
            }
        }
    };

    let result = match result {
        SendScan::Empty => {
            MESH_TX_WAKE.wait().await;
            return;
        }
        SendScan::Wait(earliest) => {
            #[cfg(not(test))]
            let _ = MESH_TX_WAKE
                .wait()
                .with_deadline(Instant::from_ticks(earliest))
                .await;

            #[cfg(test)]
            {
                // Host tests have no time driver deadline; the wake signal
                // from `enqueue_mesh_tx` is the only exit.
                let _ = earliest;
                MESH_TX_WAKE.wait().await;
            }

            return;
        }
        SendScan::Ready(pkt) => pkt,
    };

    // Self-addressed packets are report-only: they exist so the host sees
    // locally generated commands, not so the radio repeats them.
    if result.pkt.ll_app().value.src == device_address()
        && result.pkt.ll_app().value.dst == device_address()
    {
        dispatch_uart_mesh_rx(&result.pkt);
        return;
    }

    let mut pkt = result.pkt;

    pkt.mesh_mut().src_tx = device_address();
    pkt.mesh_mut().handle1 = 0;

    // Encrypt the packet if required
    if is_security_enabled() {
        pkt.head_mut()._type |= BIT!(7);
        enc_packet_mesh(&mut pkt);
    }

    // Pick a random start channel
    let start_chan_idx = tlsr8266_hal::mcu::random::rand() as usize;

    // Send the packet on each channel
    for channel_index in start_chan_idx..start_chan_idx + SYS_CHN_LISTEN.len() {
        // This block needs to operate in a critical section
        critical_section::with(|_| {
            // Configure the BLE mode
            rf_set_tx_rx_off();
            rf_set_ble_access_code(current_access_code());
            rf_set_ble_crc_adv();

            rf_set_ble_channel(SYS_CHN_LISTEN[channel_index % SYS_CHN_LISTEN.len()]);
            rf_start_srx2tx(
                addr_of!(pkt) as u32,
                clock_time() + CLOCK_SYS_CLOCK_1US * 30,
            );
        });

        // Let the transmission on this channel finish before hopping.
        // Host tests have no time driver, so they skip the spacing delay.
        #[cfg(not(test))]
        Timer::after(Duration::from_micros(600)).await;
    }

    rf_set_rxmode();

    if result.send_count != 0 {
        // Random delay to avoid congestion between 0us and 8ms
        let delay = 8000 - ((tlsr8266_hal::mcu::random::rand() % 16) * 500);

        queues::enqueue_mesh_tx(
            &result.pkt,
            clock_time64() + (delay as u64 * CLOCK_SYS_CLOCK_1US as u64),
            result.send_count - 1,
        );
    }
}

/// Mesh transmit task: owns [`MESH_TX_QUEUE`] and the TX drop-log bookkeeping.
#[coverage(off)]
#[embassy_executor::task]
pub async fn mesh_packet_sender() {
    let mut dropped_mesh_tx_seen: u32 = 0;

    #[cfg(not(test))]
    loop {
        mesh_packet_send_iteration(&mut dropped_mesh_tx_seen).await;
    }

    #[cfg(test)]
    {
        // In test builds, just run one iteration to allow testing
        mesh_packet_send_iteration(&mut dropped_mesh_tx_seen).await;
    }
}

/// Shape-classify one `MESH_RX_CHANNEL` packet in task context.
fn is_gatt_spp_rx_packet(packet: &Packet) -> bool {
    is_gatt_spp_write_packet(packet)
}

/// Process a single iteration of the mesh message receiving task.
///
/// RX queue overflow is reported here as well as in the send iteration: an idle
/// node may overflow [`MESH_RX_CHANNEL`] without ever running the send task.
async fn mesh_packet_rcv_iteration() {
    report_rx_queue_drops();

    let mut result = MESH_RX_CHANNEL.receive().await;

    if is_gatt_spp_rx_packet(&result) {
        rf_link_slave_data_write_task::<LightPlatformRadio>(&mut result);
    } else {
        rf_link_rc_data::<LightPlatformRadio>(&mut result);
    }
}

/// Mesh receive task: hands [`MESH_RX_CHANNEL`] packets to the mesh decoder.
#[coverage(off)]
#[embassy_executor::task]
pub async fn mesh_packet_rcv() {
    #[cfg(not(test))]
    loop {
        mesh_packet_rcv_iteration().await;
    }

    #[cfg(test)]
    {
        // In test builds, just run one iteration to allow testing
        mesh_packet_rcv_iteration().await;
    }
}

#[cfg(test)]
#[coverage(off)]
mod tests {
    use super::*;
    use crate::config::VENDOR_ID;
    use crate::light::transitions::LIGHT_CMD_CHANNEL;
    use core::sync::atomic::Ordering;
    use heapless::Vec;
    use mesh_protocol::mesh_types::*;
    use mesh_protocol::packet_types::{PacketAttCmd, PacketAttValue, PacketL2capHead};
    use tlsr8266_hal::drivers::flash::fake_flash::FakeFlash;
    use tlsr8266_hal::mcu::clock::fake_clock;
    use tlsr8266_pac::fake_mmio::FakeMmio;
    use tlsr8266_platform::set_security_enabled;
    use tlsr8266_radio::callbacks::{set_ble_app_hooks, BleAppHooks};
    use tlsr8266_radio::mesh_ll::node_status::mesh_construct_packet;
    use tlsr8266_radio::types::*;
    use tlsr8266_radio::{set_device_address, set_group_addresses};

    include!(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../tests/fixtures/rust_parser.rs"
    ));

    /// `reg_rnd_number`: the hardware entropy source `rand()` XORs in.
    const REG_RND_NUMBER: u32 = 0x448;
    /// `reg_rf_channel`: written once per `rf_set_ble_channel` hop.
    const REG_RF_CHANNEL: u32 = 0x40d;

    /// The HAL host seams are process-wide singletons, so every test that
    /// observes them starts from a known-empty bank and tick count.
    fn reset_fakes() {
        FakeMmio::reset();
        fake_clock::reset();
        FakeFlash::reset();
    }

    /// Helper function to create a test packet with mesh data
    fn create_test_packet(src: u16, dst: u16, sno: [u8; 3]) -> Packet {
        Packet {
            att_cmd: PacketAttCmd {
                head: PacketL2capHead {
                    dma_len: 0,
                    _type: 0,
                    rf_len: 0,
                    l2cap_len: 0,
                    chan_id: 0,
                },
                opcode: 0,
                handle: 0,
                handle1: 0,
                value: PacketAttValue {
                    sno,
                    src: src.to_le_bytes(),
                    dst: dst.to_le_bytes(),
                    val: [0; 23],
                },
            },
        }
    }

    /// How many writes the bank recorded at `addr`.
    fn writes_at(addr: u32) -> usize {
        FakeMmio::writes()
            .iter()
            .filter(|write| write.addr == addr | tlsr8266_pac::REG_BASE_ADDR)
            .count()
    }

    /// The hook set the SDK's `on_uart_mesh_rx` dispatcher records into.
    ///
    /// The packet decoder's relay path is an indirect call registered by the
    /// composition root, so a test observes it exactly the way production does.
    mod relay {
        use super::Packet;
        use core::sync::atomic::{AtomicU32, Ordering};

        pub static PACKETS: AtomicU32 = AtomicU32::new(0);

        fn record(_pkt: &Packet) {
            PACKETS.fetch_add(1, Ordering::Relaxed);
        }

        pub fn hooks() -> super::BleAppHooks {
            super::BleAppHooks {
                on_light_data: noop_light,
                on_light_response: |_, _| Err(()),
                on_uart_mesh_rx: record,
            }
        }

        fn noop_light(_pkt: &Packet) {}

        /// Zero the counter and install the recording hooks.
        pub fn install() {
            PACKETS.store(0, Ordering::Relaxed);
            super::set_ble_app_hooks(hooks());
        }

        pub fn count() -> u32 {
            PACKETS.load(Ordering::Relaxed)
        }
    }

    // --- send_mesh_message Tests ---

    /// A group address this node belongs to: the packet is delivered locally
    /// *and* re-transmitted, and the returned sequence number is the one
    /// `light_slave_tx_command` stamped into the constructed packet.
    #[test]
    fn compatibility_fixture_pins_ingress_routing_and_opcode_matrix() {
        let source = include_str!("../../../tests/fixtures/mesh_uart_compat.txt");
        let mut p = Parser::parse(source).unwrap();

        assert_eq!(p.str("mesh.spp_handle_21.ingress").unwrap(), "mesh_routing");
        assert_eq!(p.str("mesh.uart_02.ingress").unwrap(), "mesh_routing");
        assert_eq!(
            p.str("mesh.route.foreign_unicast").unwrap(),
            "queue_tx_only"
        );
        assert_eq!(
            p.str("mesh.route.self_unicast").unwrap(),
            "local_delivery_only"
        );
        assert_eq!(
            p.str("mesh.route.matching_group_or_broadcast").unwrap(),
            "local_delivery_and_queue_tx"
        );

        let payload = Vec::<u8, 13>::from_slice(&[
            LGT_CMD_LIGHT_ONOFF,
            0,
            0,
            LIGHT_ON_PARAM,
            0,
            0,
            0,
            0,
            0,
            0,
            0,
            0,
            0,
        ])
        .unwrap();

        reset_for_test();
        set_device_address(0x1234);
        fake_clock::set_ticks(0x5000);
        let _ = send_mesh_message(&payload, 0x5678, 1, false);
        assert_eq!(MESH_RX_CHANNEL.len(), 0);
        assert_eq!(MESH_TX_QUEUE.lock().len(), 1);

        reset_for_test();
        set_device_address(0x1234);
        fake_clock::set_ticks(0x5000);
        let _ = send_mesh_message(&payload, 0x1234, 0, false);
        assert_eq!(MESH_RX_CHANNEL.len(), 1);
        assert_eq!(MESH_TX_QUEUE.lock().len(), 0);

        reset_for_test();
        set_device_address(0x1234);
        let mut groups = [0u16; MAX_GROUP_COUNT as usize];
        groups[0] = 0x8001;
        set_group_addresses(groups);
        fake_clock::set_ticks(0x5000);
        let _ = send_mesh_message(&payload, 0x8001, 1, false);
        assert_eq!(MESH_RX_CHANNEL.len(), 1);
        assert_eq!(MESH_TX_QUEUE.lock().len(), 1);

        use mesh_protocol::mesh_types as m;
        let matrix = [
            ("mesh.opcode.product.light_onoff", m::LGT_CMD_LIGHT_ONOFF),
            ("mesh.opcode.product.set_light", m::LGT_CMD_SET_LIGHT),
            (
                "mesh.opcode.product.light_read_status",
                m::LGT_CMD_LIGHT_READ_STATUS,
            ),
            ("mesh.opcode.product.light_status", m::LGT_CMD_LIGHT_STATUS),
            ("mesh.opcode.admin.notify_mesh", m::LGT_CMD_NOTIFY_MESH),
            ("mesh.opcode.admin.mesh_pair", m::LGT_CMD_MESH_PAIR),
            (
                "mesh.opcode.admin.mesh_cmd_notify",
                m::LGT_CMD_MESH_CMD_NOTIFY,
            ),
            ("mesh.opcode.admin.grp_rsp1", m::LGT_CMD_LIGHT_GRP_RSP1),
            ("mesh.opcode.admin.grp_rsp2", m::LGT_CMD_LIGHT_GRP_RSP2),
            ("mesh.opcode.admin.grp_rsp3", m::LGT_CMD_LIGHT_GRP_RSP3),
            ("mesh.opcode.admin.config_grp", m::LGT_CMD_LIGHT_CONFIG_GRP),
            ("mesh.opcode.admin.grp_req", m::LGT_CMD_LIGHT_GRP_REQ),
            (
                "mesh.opcode.admin.config_dev_addr",
                m::LGT_CMD_CONFIG_DEV_ADDR,
            ),
            ("mesh.opcode.admin.dev_addr_rsp", m::LGT_CMD_DEV_ADDR_RSP),
            ("mesh.opcode.admin.kick_out", m::LGT_CMD_KICK_OUT),
            ("mesh.opcode.admin.ota_start_req", m::LGT_CMD_START_OTA_REQ),
            ("mesh.opcode.admin.ota_start_rsp", m::LGT_CMD_START_OTA_RSP),
            ("mesh.opcode.admin.ota_data_req", m::LGT_CMD_OTA_DATA_REQ),
            ("mesh.opcode.admin.ota_data_rsp", m::LGT_CMD_OTA_DATA_RSP),
            ("mesh.opcode.admin.ota_end_req", m::LGT_CMD_END_OTA_REQ),
            ("mesh.opcode.admin.ota_end_rsp", m::LGT_CMD_END_OTA_RSP),
            (
                "mesh.opcode.admin.user_notify_req",
                m::LGT_CMD_USER_NOTIFY_REQ,
            ),
            (
                "mesh.opcode.admin.user_notify_rsp",
                m::LGT_CMD_USER_NOTIFY_RSP,
            ),
            ("mesh.opcode.admin.set_mac_addr", m::LGT_CMD_SET_MAC_ADDR),
            ("mesh.opcode.admin.power_on", m::LGT_POWER_ON),
            ("mesh.opcode.admin.panic_msg", m::LGT_PANIC_MSG),
            ("mesh.opcode.admin.light_ack", m::LGT_CMD_LIGHT_ACK),
            ("mesh.opcode.admin.set_mesh_info", m::LGT_CMD_SET_MESH_INFO),
            ("mesh.opcode.admin.set_dev_addr", m::LGT_CMD_SET_DEV_ADDR),
            ("mesh.opcode.admin.del_pair", m::LGT_CMD_DEL_PAIR),
            (
                "mesh.opcode.admin.mesh_pair_timeout",
                m::LGT_CMD_MESH_PAIR_TIMEOUT,
            ),
        ];
        for (key, actual) in matrix {
            assert_eq!(p.u8(key).unwrap(), actual, "opcode mismatch for {key}");
        }
    }

    #[test]
    fn test_send_mesh_message_group_match() {
        // Setup
        reset_for_test();
        set_device_address(0x1234);
        let mut groups = [0u16; MAX_GROUP_COUNT as usize];
        groups[0] = 0x8001;
        set_group_addresses(groups);
        // `light_slave_tx_command` seeds the sequence number with
        // `clock_time() + device_address()`: 0x5000 + 0x1234.
        fake_clock::set_ticks(0x5000);

        let test_data: Vec<u8, 13> =
            Vec::from_slice(&[1, 2, 3, 4, 5, 0, 0, 0, 0, 0, 0, 0, 0]).unwrap();

        // Execute
        let result = send_mesh_message(&test_data, 0x8001, 3, true);

        // Verify: the sequence number comes from the real packet, and a group
        // address is both handed to the receive side and re-transmitted.
        assert_eq!(result, [0x34, 0x62, 0x00]);
        let local = MESH_RX_CHANNEL
            .try_receive()
            .expect("a group-addressed packet is delivered locally");
        let local_dst = local.ll_app().value.dst;
        assert_eq!(local_dst, 0x8001);
        let tx = MESH_TX_QUEUE.lock();
        assert_eq!(tx.len(), 1, "a group address is re-transmitted");
        assert_eq!(tx[0].send_count, 3);
        let tx_dst = tx[0].pkt.ll_app().value.dst;
        assert_eq!(tx_dst, 0x8001);
    }

    /// This node's own unicast address: delivered locally, never re-transmitted.
    #[test]
    fn test_send_mesh_message_device_match() {
        // Setup
        reset_for_test();
        set_device_address(0x0001);
        fake_clock::set_ticks(0x5000);

        let test_data: Vec<u8, 13> =
            Vec::from_slice(&[1, 2, 3, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]).unwrap();

        // Execute
        let result = send_mesh_message(&test_data, 0x0001, 0, false);

        // Verify - device match means no retransmission
        assert_eq!(result, [0x01, 0x50, 0x00]);
        let local = MESH_RX_CHANNEL
            .try_receive()
            .expect("a self-addressed packet is delivered locally");
        let local_dst = local.ll_app().value.dst;
        assert_eq!(local_dst, 0x0001);
        assert_eq!(
            MESH_TX_QUEUE.lock().len(),
            0,
            "a device-addressed packet has nowhere to be re-transmitted"
        );
    }

    /// Neither this device nor a member group: the packet only goes to the wire.
    #[test]
    fn test_send_mesh_message_no_match() {
        // Setup
        reset_for_test();
        set_device_address(0x0001);
        fake_clock::set_ticks(0x5000);

        let test_data: Vec<u8, 13> =
            Vec::from_slice(&[1, 2, 3, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]).unwrap();

        // Execute
        let result = send_mesh_message(&test_data, 0x0003, 2, false);

        // Verify: no local delivery, one queued transmission.
        assert_eq!(result, [0x01, 0x50, 0x00]);
        assert_eq!(MESH_RX_CHANNEL.len(), 0);
        let tx = MESH_TX_QUEUE.lock();
        assert_eq!(tx.len(), 1);
        let tx_dst = tx[0].pkt.ll_app().value.dst;
        assert_eq!(tx_dst, 0x0003);
        assert_eq!(tx[0].send_count, 2);
    }

    // --- light_slave_tx_command Tests ---

    /// Integration test: verifies the full path from a UART LightCtrl payload, through
    /// `mesh_construct_packet` and `parse_ble_packet_op_params`, to
    /// `app::rf_link_data_callback` dispatching the light-on command.
    ///
    /// Guards against a regression where `mesh_construct_packet` was changed from a raw flat
    /// memory copy to explicit struct field assignments. `MeshPkt` is `repr(C, align(4))`, which
    /// inserts 1 byte of padding between `op` (offset 20) and `vendor_id` (offset 22). With
    /// struct field assignments, `vendor_id_lo` lands at offset 22 (the struct field) instead of
    /// offset 21 (what the `val[]` overlay reads). `parse_ble_packet_op_params` reads via `val[]`
    /// and sees `val[1] = padding = 0x00`, computing `vendor_id = 0x1100 ≠ VENDOR_ID`, causing
    /// `rf_link_data_callback` to silently discard the command on every node in the mesh.
    ///
    /// The fix is in construction: `mesh_construct_packet` uses a raw flat byte copy from
    /// `&pkt.op`, placing `vendor_id_lo` at offset 21 (padding slot) and `vendor_id_hi` at
    /// offset 22 — exactly where `val[1]` and `val[2]` read from.
    #[test]
    fn test_uart_light_ctrl_to_light_on_integration() {
        use tlsr8266_radio::mesh_ll::packet_processing::parse_ble_packet_op_params;

        crate::light::reset_for_test();
        set_device_address(0x1234);

        // Set the tick, which light_slave_tx_command uses to seed the mesh sequence number.
        fake_clock::set_ticks(0x5000_u64);

        // Step 1: Construct the 13-byte payload that the UART bridge extracts from a
        //         LightCtrl message's payload range. Layout: [op, vid_lo*, vid_hi*, par0..par9]
        //         (* vid bytes are overwritten by light_slave_tx_command with VENDOR_ID)
        let uart_payload: [u8; 13] = [
            LGT_CMD_LIGHT_ONOFF, // op = 0x10 (will become 0xd0 after |= 0xc0)
            0x00,                // vendor_id_lo placeholder — overwritten to VENDOR_ID lo
            0x00,                // vendor_id_hi placeholder — overwritten to VENDOR_ID hi
            LIGHT_ON_PARAM,      // par[0] = 0x01 (ON)
            0,
            0,
            0,
            0,
            0,
            0,
            0,
            0,
            0,
        ];
        let destination: u16 = 0x1234; // Same as the stamped device address — targeting this device

        // Step 2: Build the packet as send_mesh_message does:
        //         light_slave_tx_command sets op |= 0xc0, fills VENDOR_ID bytes,
        //         then calls mesh_construct_packet which does a raw flat copy from &pkt.op.
        let payload_vec = Vec::<u8, 13>::from_slice(&uart_payload).unwrap();
        let packet = light_slave_tx_command(&payload_vec, destination, 0, false);

        // Step 3: Verify the wire-format bytes via the val[] overlay — the same view that
        //         parse_ble_packet_op_params uses. The raw copy writes:
        //           byte 20 (val[0]) = op | 0xc0
        //           byte 21 (val[1]) = VENDOR_ID & 0xFF = 0x11  ← vendor_id_lo in padding slot
        //           byte 22 (val[2]) = VENDOR_ID >> 8   = 0x02  ← vendor_id_hi
        //           byte 23 (val[3]) = LIGHT_ON_PARAM           ← par[0]
        //         If construction used struct fields instead, val[1] would be 0x00 (padding)
        //         and the vendor_id check in rf_link_data_callback would compute 0x1100 ≠ VENDOR_ID.
        let val = &packet.att_write().value.val;
        assert_eq!(val[0] & 0x3f, LGT_CMD_LIGHT_ONOFF, "val[0] must hold op");
        assert_eq!(
            val[1],
            (VENDOR_ID & 0xFF) as u8,
            "val[1] must hold vendor_id_lo (not padding)"
        );
        assert_eq!(
            val[2],
            (VENDOR_ID >> 8) as u8,
            "val[2] must hold vendor_id_hi"
        );
        assert_eq!(val[3], LIGHT_ON_PARAM, "val[3] must hold par[0]");

        // Step 4: Run the REAL parse_ble_packet_op_params (not mocked) end-to-end.
        let (success, op_cmd, op_len, params, _) = parse_ble_packet_op_params(&packet, true);
        assert!(success, "parse_ble_packet_op_params should succeed");
        assert_eq!(op_len, LightOpType::OpType3 as u8, "op_len must be 3");
        let parsed_vendor_id = (op_cmd[2] as u16) << 8 | op_cmd[1] as u16;
        assert_eq!(
            parsed_vendor_id, VENDOR_ID,
            "vendor_id reconstructed from op_cmd[1..3] must equal VENDOR_ID \
             (regression: struct field assignment leaves val[1]=padding=0x00 → vendor_id=0x1100)"
        );
        assert_eq!(
            op_cmd[0] & 0x3f,
            LGT_CMD_LIGHT_ONOFF,
            "op must be LGT_CMD_LIGHT_ONOFF"
        );
        assert_eq!(
            params[0], LIGHT_ON_PARAM,
            "params[0] must be LIGHT_ON_PARAM"
        );

        // Step 5: Run the REAL rf_link_data_callback (not mocked).
        //         With the bug: vendor_id check fails → early return → light never turns on.
        //         With the fix: vendor_id passes → LGT_CMD_LIGHT_ONOFF dispatched correctly.
        crate::app::rf_link_data_callback(&packet);

        let msg = LIGHT_CMD_CHANNEL
            .try_receive()
            .expect("LGT_CMD_LIGHT_ONOFF must be queued for the light task");
        assert_eq!(
            msg.cmd, LGT_CMD_LIGHT_ONOFF,
            "the parsed command must reach the light task"
        );
        assert_eq!(
            msg.params[0], LIGHT_ON_PARAM,
            "the UART payload must be passed through unchanged"
        );
    }

    // --- mesh_event_hooks Tests ---

    /// Before the composition root registers the hook the UART relay edge is a
    /// no-op rather than a call through a dangling pointer. (The light-event and
    /// status edges this test also covered were replaced by typed platform
    /// events, which have no registration step.)
    #[test]
    fn test_event_hooks_are_inert_before_registration() {
        reset_for_test();
        *MESH_EVENT_HOOKS.lock() = None;

        dispatch_uart_mesh_rx(&create_test_packet(1, 2, [3, 3, 3]));

        assert_eq!(test_hooks::RELAYED_PACKETS.load(Ordering::Relaxed), 0);

        // And the recorded hook starts counting again once reinstalled.
        set_mesh_event_hooks(test_hooks::hooks());
        dispatch_uart_mesh_rx(&create_test_packet(1, 2, [3, 3, 3]));
        assert_eq!(test_hooks::RELAYED_PACKETS.load(Ordering::Relaxed), 1);
    }

    /// The wire opcodes the platform writes as its own constants (it may not name
    /// the product's command table) are the ones the protocol crate defines.
    #[test]
    fn test_platform_repair_opcodes_match_the_protocol_crate() {
        use tlsr8266_platform::mesh::repair::{fsm::OP_MESH_PAIR, OP_MESH_CMD_NOTIFY};

        assert_eq!(OP_MESH_PAIR, LGT_CMD_MESH_PAIR);
        assert_eq!(OP_MESH_CMD_NOTIFY, LGT_CMD_MESH_CMD_NOTIFY);
    }

    // --- mesh_security_enable Tests ---

    /// Tests mesh_security_enable with true
    #[test]
    fn test_mesh_security_enable_true() {
        // Setup
        reset_for_test();
        set_security_enabled(false);

        // Execute
        mesh_security_enable(true);

        // Verify
        assert!(is_security_enabled());
    }

    /// Tests mesh_security_enable with false
    #[test]
    fn test_mesh_security_enable_false() {
        // Setup
        reset_for_test();
        set_security_enabled(true);

        // Execute
        mesh_security_enable(false);

        // Verify
        assert!(!is_security_enabled());
    }

    // --- queues::enqueue_mesh_tx Tests ---

    /// A self-addressed packet is report-only: the TX task pops it, hands it to
    /// the UART bridge and never transmits or re-queues it.
    #[test]
    fn test_send_mesh_msg_iteration_self_addressed_is_report_only() {
        use futures::executor::block_on;

        // Setup
        reset_for_test();
        set_device_address(0x1234);
        set_security_enabled(false);
        let mut dropped_tx_seen = 0;
        let test_pkt = create_test_packet(0x1234, 0x1234, [1, 2, 3]);

        reset_fakes();

        // Execute
        assert!(queues::enqueue_mesh_tx(&test_pkt, 0, 0));
        block_on(mesh_packet_send_iteration(&mut dropped_tx_seen));

        // Verify - reported over the relay hook, popped, and the radio was never
        // touched: a report-only packet writes no RF register.
        assert_eq!(test_hooks::RELAYED_PACKETS.load(Ordering::Relaxed), 1);
        assert_eq!(test_hooks::RELAYED_SRC.load(Ordering::Relaxed), 0x1234);
        assert_eq!(test_hooks::RELAYED_DST.load(Ordering::Relaxed), 0x1234);
        assert_eq!(MESH_TX_QUEUE.lock().len(), 0);
        assert_eq!(
            writes_at(REG_RF_CHANNEL),
            0,
            "a self-addressed packet must not reach the transmitter"
        );
    }

    /// Tests queues::enqueue_mesh_tx normal add
    #[test]
    fn test_enqueue_mesh_tx_normal() {
        // Setup
        reset_for_test();
        set_device_address(0x1234);
        let test_pkt = create_test_packet(0x5678, 0xABCD, [1, 2, 3]);

        // Execute
        assert!(queues::enqueue_mesh_tx(&test_pkt, 1000, 3));

        // Verify
        let send_queue = MESH_TX_QUEUE.lock();
        assert_eq!(send_queue.len(), 1);
        assert_eq!(send_queue[0].delay, 1000);
        assert_eq!(send_queue[0].send_count, 3);
    }

    /// Tests queues::enqueue_mesh_tx buffer full
    #[test]
    fn test_enqueue_mesh_tx_buffer_full() {
        // Setup
        reset_for_test();
        set_device_address(0x1234);
        let test_pkt = create_test_packet(0x5678, 0xABCD, [1, 2, 3]);

        // Fill the buffer (capacity is 8)
        for i in 0..8 {
            let pkt = create_test_packet(i as u16, 0xFFFF, [i as u8, 0, 0]);
            assert!(queues::enqueue_mesh_tx(&pkt, i as u64, 0));
        }

        // Execute - try to add one more
        assert!(!queues::enqueue_mesh_tx(&test_pkt, 1000, 3));

        // Verify - buffer should still be at max capacity
        assert_eq!(MESH_TX_QUEUE.lock().len(), 8);
    }

    // --- queues::enqueue_mesh_rx Tests ---

    /// Tests queues::enqueue_mesh_rx normal add
    #[test]
    fn test_enqueue_mesh_rx_normal() {
        // Setup
        reset_for_test();
        let test_pkt = create_test_packet(0x1234, 0x5678, [1, 2, 3]);

        // Execute
        assert!(queues::enqueue_mesh_rx(&test_pkt));

        // Verify
        assert_eq!(MESH_RX_CHANNEL.len(), 1);
    }

    /// Tests queues::enqueue_mesh_rx buffer full
    #[test]
    fn test_enqueue_mesh_rx_buffer_full() {
        // Setup
        reset_for_test();

        // Fill the buffer (capacity is 8)
        for i in 0..8 {
            let pkt = create_test_packet(i as u16, 0xFFFF, [i as u8, 0, 0]);
            assert!(queues::enqueue_mesh_rx(&pkt));
        }

        // Execute - try to add one more
        let test_pkt = create_test_packet(0x9999, 0x8888, [9, 9, 9]);
        assert!(!queues::enqueue_mesh_rx(&test_pkt));

        // Verify - buffer should still be at max capacity
        assert_eq!(MESH_RX_CHANNEL.len(), 8);
    }

    /// Tests send_mesh_msg_iteration parks on the wake and wakes on a push
    #[test]
    fn test_send_mesh_msg_iteration_no_packets() {
        use core::future::Future;
        use core::task::{Context, Poll};
        use futures::task::noop_waker;

        // Setup
        reset_for_test();
        let mut dropped_tx_seen = 0;

        // The TX queue is empty, so the scan takes the `SendScan::Empty` arm
        // (the `min()` `None` arm) and the iteration parks on the wake.
        assert!(MESH_TX_QUEUE.lock().is_empty());
        let future = mesh_packet_send_iteration(&mut dropped_tx_seen);
        futures::pin_mut!(future);

        let waker = noop_waker();
        let mut cx = Context::from_waker(&waker);

        assert!(matches!(future.as_mut().poll(&mut cx), Poll::Pending));

        // Enqueue a ready packet; `enqueue_mesh_tx` signals the wake
        let test_pkt = create_test_packet(0x1234, 0x5678, [1, 2, 3]);
        assert!(queues::enqueue_mesh_tx(&test_pkt, 0, 0));
        assert_eq!(MESH_TX_QUEUE.lock().len(), 1);

        // The wake signal releases the parked iteration without sending; the
        // outer task loop re-enters and picks the packet up.
        assert!(matches!(future.as_mut().poll(&mut cx), Poll::Ready(())));

        // Verify - the packet is still queued for the next iteration
        assert_eq!(MESH_TX_QUEUE.lock().len(), 1);
    }

    /// Tests send_mesh_msg_iteration with ready packet
    #[test]
    fn test_send_mesh_msg_iteration_with_ready_packet() {
        use futures::executor::block_on;

        // Setup
        reset_for_test();
        let mut dropped_tx_seen = 0;
        let test_pkt = create_test_packet(0x1234, 0x5678, [1, 2, 3]);

        // Ensure security is disabled to avoid encryption overflow
        set_security_enabled(false);

        // Add a packet that's ready to send (delay is in the past)
        assert!(queues::enqueue_mesh_tx(&test_pkt, 0, 0)); // delay=0 means ready to send immediately

        assert_eq!(MESH_TX_QUEUE.lock().len(), 1);

        // `rand()` is the real `clock_time() as u16 ^ reg_rnd_number`, so seed
        // both halves: 1000 ^ 0x5555 keeps the channel selection and congestion
        // delay identical.
        reset_fakes();
        fake_clock::set_ticks(1000);
        FakeMmio::set_reg16(REG_RND_NUMBER, 0x5555);

        // Execute
        block_on(mesh_packet_send_iteration(&mut dropped_tx_seen));

        // Verify - the packet was transmitted on every listen channel and
        // removed from the buffer.
        assert_eq!(MESH_TX_QUEUE.lock().len(), 0);
        assert_eq!(
            writes_at(REG_RF_CHANNEL),
            SYS_CHN_LISTEN.len(),
            "one channel hop per listen channel"
        );
    }

    /// The congestion backoff re-queue must keep the pre-migration 0..8 ms
    /// spread: `8000 - (rand() % 16) * 500` microseconds past `clock_time64()`.
    ///
    /// `rand()` used to be spelled `system_tick as u16 ^ rnd_number`; this pins
    /// both the value and the single draw it takes per retransmission.
    #[test]
    fn test_send_mesh_msg_iteration_requeues_with_congestion_delay() {
        use futures::executor::block_on;

        // Setup
        reset_for_test();
        let mut dropped_tx_seen = 0;
        let test_pkt = create_test_packet(0x1234, 0x5678, [1, 2, 3]);

        set_security_enabled(false);

        // One retransmission left, due immediately.
        assert!(queues::enqueue_mesh_tx(&test_pkt, 0, 1));

        // 0x03E8 ^ 0x5555 = 0x56BD; 0x56BD % 16 == 13 -> 8000 - 13 * 500 = 1500 us.
        // `rand()` is the real `clock_time() as u16 ^ reg_rnd_number`.
        reset_fakes();
        fake_clock::set_ticks(1000);
        FakeMmio::set_reg16(REG_RND_NUMBER, 0x5555);

        // Execute
        block_on(mesh_packet_send_iteration(&mut dropped_tx_seen));

        // Verify: transmitted once, then re-queued one step before the last send.
        assert_eq!(
            writes_at(REG_RF_CHANNEL),
            SYS_CHN_LISTEN.len(),
            "one channel hop per listen channel"
        );
        let send_queue = MESH_TX_QUEUE.lock();
        assert_eq!(send_queue.len(), 1, "the retransmission is re-queued");
        assert_eq!(send_queue[0].send_count, 0);
        assert_eq!(
            send_queue[0].delay,
            1000 + 1500 * CLOCK_SYS_CLOCK_1US as u64,
            "the congestion delay must stay 8000 - (rand % 16) * 500 us past the clock"
        );
        drop(send_queue);
    }

    /// Tests send_mesh_msg_iteration parks on the earliest queued deadline and
    /// wakes when a new packet is pushed.
    ///
    /// This is the `SendScan::Wait(earliest)` arm: the buffer is non-empty but
    /// nothing is due yet, so the only exit is the wake signal. Every mesh
    /// retransmission takes this path.
    #[test]
    fn test_send_mesh_msg_iteration_parks_until_earliest_deadline() {
        use core::future::Future;
        use core::task::{Context, Poll};
        use futures::task::noop_waker;

        // Setup
        reset_for_test();
        let mut dropped_tx_seen = 0;

        // The scan samples the clock once (after the empty check).
        reset_fakes();

        // Deadline far in the future: the buffer is not empty, but no packet is
        // due, so the scan must take `SendScan::Wait(earliest)`, not `Empty`.
        let far_pkt = create_test_packet(0x1234, 0x5678, [1, 2, 3]);
        assert!(queues::enqueue_mesh_tx(&far_pkt, u64::MAX / 2, 0));
        assert_eq!(MESH_TX_QUEUE.lock().len(), 1);

        let future = mesh_packet_send_iteration(&mut dropped_tx_seen);
        futures::pin_mut!(future);

        let waker = noop_waker();
        let mut cx = Context::from_waker(&waker);

        // First poll: parked on the deadline wait.
        assert!(matches!(future.as_mut().poll(&mut cx), Poll::Pending));

        // The not-yet-due packet must NOT have been consumed by the scan.
        assert_eq!(MESH_TX_QUEUE.lock().len(), 1);

        // A due packet signals the wake, which releases the parked wait.
        let ready_pkt = create_test_packet(0x9abc, 0xdef0, [4, 5, 6]);
        assert!(queues::enqueue_mesh_tx(&ready_pkt, 0, 0));
        assert_eq!(MESH_TX_QUEUE.lock().len(), 2);

        // Second poll: the wake completes the iteration without sending; the
        // outer task loop re-enters and rescans.
        assert!(matches!(future.as_mut().poll(&mut cx), Poll::Ready(())));

        // Nothing was consumed by this iteration.
        assert_eq!(MESH_TX_QUEUE.lock().len(), 2);
    }

    // --- rcv_mesh_msg_iteration Tests ---

    /// A packet the decoder accepts: a real 13-byte mesh command with the
    /// documented `l2cap_len` and a distinct sequence number.
    fn decodable_packet(sno: u32) -> Packet {
        let mut payload = [0u8; 13];
        payload[0] = LGT_CMD_LIGHT_ONOFF | 0xc0;
        payload[3] = LIGHT_ON_PARAM;
        mesh_construct_packet(sno, 0xFFFF, &payload, 0, false)
    }

    /// The decoder caches opcode+sequence pairs, so a suite that reuses a
    /// sequence number silently drops the second packet as a duplicate.
    fn forget_decoded_packets() {
        tlsr8266_radio::mesh_ll::node_status::RC_PKT_BUF
            .lock()
            .clear();
    }

    /// Tests rcv_mesh_msg_iteration parks on receive and wakes on a push
    #[test]
    fn test_rcv_mesh_msg_iteration_no_packets() {
        use core::future::Future;
        use core::task::{Context, Poll};
        use futures::task::noop_waker;

        // Setup
        reset_for_test();
        forget_decoded_packets();
        relay::install();

        // The RX channel is empty by default, so the iteration parks on receive()
        let future = mesh_packet_rcv_iteration();
        futures::pin_mut!(future);

        let waker = noop_waker();
        let mut cx = Context::from_waker(&waker);

        assert!(matches!(future.as_mut().poll(&mut cx), Poll::Pending));

        // Enqueue a packet; Channel::try_send wakes the parked receiver
        let test_pkt = decodable_packet(0x11_2233);
        assert!(queues::enqueue_mesh_rx(&test_pkt));
        assert_eq!(MESH_RX_CHANNEL.len(), 1);

        assert!(matches!(future.as_mut().poll(&mut cx), Poll::Ready(())));

        // Verify - the packet was received and handed to the decoder, which
        // relays every accepted command to the UART bridge.
        assert_eq!(MESH_RX_CHANNEL.len(), 0);
        assert_eq!(relay::count(), 1);
    }

    /// Tests rcv_mesh_msg_iteration with packet to receive
    #[test]
    fn test_rcv_mesh_msg_iteration_with_packet() {
        use futures::executor::block_on;

        // Setup
        reset_for_test();
        forget_decoded_packets();
        relay::install();
        let test_pkt = decodable_packet(0x44_5566);

        // Add a packet to receive
        assert!(queues::enqueue_mesh_rx(&test_pkt));
        assert_eq!(MESH_RX_CHANNEL.len(), 1);

        // Execute
        block_on(mesh_packet_rcv_iteration());

        // Verify - packet was processed, removed from the buffer, and relayed.
        assert_eq!(MESH_RX_CHANNEL.len(), 0);
        assert_eq!(relay::count(), 1);
    }

    #[test]
    fn test_gatt_spp_shape_classifier_and_task_route() {
        use futures::executor::block_on;
        use mesh_protocol::packet_types::PacketAttWrite;

        reset_for_test();
        relay::install();

        let mut gatt_write = Packet {
            att_write: PacketAttWrite {
                head: PacketL2capHead {
                    dma_len: 0,
                    _type: 2,
                    rf_len: 0x11,
                    l2cap_len: 0x11,
                    chan_id: 4,
                },
                opcode: 0x12,
                handle: 21,
                handle1: 0,
                value: PacketAttValue::default(),
            },
        };

        assert!(is_gatt_spp_rx_packet(&gatt_write));
        gatt_write.att_write_mut().opcode = 0x52;
        assert!(is_gatt_spp_rx_packet(&gatt_write));
        gatt_write.att_write_mut().handle = 22;
        assert!(!is_gatt_spp_rx_packet(&gatt_write));
        gatt_write.att_write_mut().handle = 21;
        gatt_write.att_write_mut().head.chan_id = 0xff03;
        assert!(!is_gatt_spp_rx_packet(&gatt_write));

        // Restore a valid handle-21 Write Request, queue it, and run the receive task.
        gatt_write.att_write_mut().head.chan_id = 4;
        gatt_write.att_write_mut().opcode = 0x12;
        assert!(queues::enqueue_mesh_rx(&gatt_write));
        block_on(mesh_packet_rcv_iteration());

        assert_eq!(MESH_RX_CHANNEL.len(), 0);
        assert_eq!(relay::count(), 0, "GATT SPP must not enter rf_link_rc_data");

        let ordinary = decodable_packet(0x77_8899);
        assert!(!is_gatt_spp_rx_packet(&ordinary));
    }

    /// Whether any frame queued on the UART log transport contains `needle`.
    ///
    /// Test builds route `uprintln!` through the default log sinks into
    /// [`queues::UART_TX_CHANNEL`], so a test reads the line where the host
    /// would. The channel is drained: the caller owns the log for its test.
    fn uart_log_contains(needle: &str) -> bool {
        let needle = needle.as_bytes();
        let mut found = false;
        while let Ok(frame) = queues::UART_TX_CHANNEL.try_receive() {
            let payload = &frame.data[mesh_protocol::uart::UART_PAYLOAD_OFFSET..];
            if payload.windows(needle.len()).any(|window| window == needle) {
                found = true;
            }
        }
        found
    }

    /// An idle node that overflows [`MESH_RX_CHANNEL`] must report the drop
    /// from the receive task alone.
    ///
    /// `report_queue_drops` used to run only inside the send iteration, so a
    /// node with no TX traffic never logged RX overflow. The send task is never
    /// polled here: the line must come from `mesh_packet_rcv_iteration`.
    #[test]
    fn test_rcv_mesh_msg_iteration_reports_rx_drops_without_tx() {
        use futures::executor::block_on;

        // Setup
        reset_for_test();
        forget_decoded_packets();
        relay::install();

        // Fill the channel, then overflow it once so the SDK counts one RX drop.
        for sno in 0..queues::MESH_RX_QUEUE_CAPACITY as u32 {
            assert!(queues::enqueue_mesh_rx(&decodable_packet(0x11_0000 + sno)));
        }
        assert!(!queues::enqueue_mesh_rx(&decodable_packet(0x11_ffff)));
        assert_eq!(queues::dropped_mesh_rx(), 1);

        // Execute: only the receive task runs.
        block_on(mesh_packet_rcv_iteration());

        // Verify: the queued packet was still decoded, and the overflow was
        // logged over the UART sink with no TX activity.
        assert_eq!(relay::count(), 1);
        assert!(
            uart_log_contains("mesh queue full: rx +1 (total 1)"),
            "the receive task must report RX queue overflow without TX activity"
        );
    }
}
