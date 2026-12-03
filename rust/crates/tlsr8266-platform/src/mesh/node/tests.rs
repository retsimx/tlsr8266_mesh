//! Host tests for [`super`]: moved verbatim from `node/mod.rs`.

use super::*;
use crate::uart::queues::TX_CHANNEL;
use mesh_protocol::uart::{UartMsg, UART_DATA_LEN};
use tlsr8266_hal::mcu::clock::fake_clock;
use tlsr8266_radio::host_mmio::FakeMmio;

include!(concat!(
    env!("CARGO_MANIFEST_DIR"),
    "/../../../tests/fixtures/rust_parser.rs"
));

/// Process-wide state: the PAC/HAL fakes, the table, the queues and the
/// platform addressing tables all survive between tests, so every test seeds
/// them from scratch (the suite runs `--test-threads=1`).
fn reset_node_state() {
    FakeMmio::reset();
    tlsr8266_hal::mcu::analog::fake_analog::FakeAnalog::reset();
    fake_clock::reset();
    tlsr8266_hal::mcu::crypto::fake_crypto::reset();

    // `Instant::now()` reads the fake tick register and the sweep timestamp
    // is forced to zero, so the clock must be past one sweep interval for
    // `sweep` to do any work.
    fake_clock::set_ticks(10 * 32_000_000);

    queues::reset_for_test();
    crate::uart::queues::reset_for_test();
    crate::mesh::addressing::reset_for_test();
    crate::mesh::addressing::set_device_address(0x10);
    observations::set_enabled(false);

    reset_for_test();
    DEVICE_NODE_SN.set(100);
    MESH_NODE_MAX.set(10);
    MESH_NODE_REPORT_ENABLE.set(true);

    {
        let mut st = MESH_NODE_ST.lock();
        for (index, node) in st.iter_mut().enumerate() {
            *node = EMPTY_NODE;
            if index == 0 {
                // Self is registered and online after `init_table`.
                node.val.dev_adr = 0x10;
                node.miss = 1;
            }
        }
    }
}

fn node(dev_adr: u8, sn: u8, par: [u8; MESH_NODE_ST_PAR_LEN]) -> MeshNodeStValT {
    MeshNodeStValT { dev_adr, sn, par }
}

fn uart_frames() -> usize {
    TX_CHANNEL.len()
}

fn drain_uart() {
    while TX_CHANNEL.try_receive().is_ok() {}
}

/// The single `NodeStatus` entry the UART TX channel holds for self.
///
/// The frame layout is `[tag at 2, node_id, online, on_off]`; one entry means
/// the bytes after it stay zero, which also pins the batch size.
fn self_observation() -> (u8, u8, u8) {
    let msg = TX_CHANNEL.try_receive().expect("one self NodeStatus frame");
    assert_eq!(
        msg.data[2],
        u8::from(UartMsg::NodeStatus),
        "the frame carries the NodeStatus tag"
    );
    assert_eq!(msg.data[6], 0, "exactly one observation entry");
    (msg.data[3], msg.data[4], msg.data[5])
}

/// Seed one remote at `index` with `miss` as its sweep age.
fn seed_remote(index: usize, miss: u8, entry: MeshNodeStValT) {
    let mut st = MESH_NODE_ST.lock();
    st[index] = MeshNodeStT { miss, val: entry };
}

fn node_at(index: usize) -> MeshNodeStT {
    MESH_NODE_ST.lock()[index]
}

// --- update_remote -----------------------------------------------------

#[test]
fn test_update_remote_empty_packet_is_processed() {
    reset_node_state();

    assert_eq!(update_remote(&[]), 1);
}

#[test]
fn test_update_remote_ignores_own_address() {
    reset_node_state();

    assert_eq!(update_remote(&[node(0x10, 50, [1, 2])]), 1);

    let st = MESH_NODE_ST.lock();
    assert_eq!(st[1].val.dev_adr, 0, "own address must not be a remote");
    drop(st);
    assert_eq!(uart_frames(), 0);
}

#[test]
fn test_update_remote_adds_a_new_node_and_flags_it() {
    reset_node_state();

    update_remote(&[node(0x20, 50, [1, 2])]);

    let added = node_at(10);
    assert_eq!(added.val.dev_adr, 0x20);
    assert_eq!(added.val.sn, 50);
    assert_eq!(added.val.par, [1, 2]);
    assert_eq!(added.miss, 1, "a new observation starts online");
    assert_eq!(MESH_NODE_MAX.get(), 11);
    assert_ne!(
        report_mask_for_test()[0] & (1 << 10),
        0,
        "the new node is flagged for reporting"
    );
}

#[test]
fn test_update_remote_accepts_a_newer_sequence_number() {
    reset_node_state();

    update_remote(&[node(0x20, 50, [1, 2])]);
    seed_remote(
        10,
        20,
        node(0x20, 50, [1, 2]), // stale age on the same record
    );

    update_remote(&[node(0x20, 51, [5, 6])]);

    let updated = node_at(10);
    assert_eq!(updated.val.sn, 51);
    assert_eq!(updated.val.par, [5, 6]);
    assert_eq!(updated.miss, 1, "an accepted observation resets the age");
}

#[test]
fn test_update_remote_ignores_an_older_sequence_number() {
    reset_node_state();

    update_remote(&[node(0x20, 51, [1, 2])]);
    update_remote(&[node(0x20, 50, [5, 6])]);

    let unchanged = node_at(10);
    assert_eq!(unchanged.val.sn, 51);
    assert_eq!(unchanged.val.par, [1, 2]);
}

/// A full table rejects a new address without overwriting any slot.
#[test]
fn test_update_remote_table_full_rejects_a_new_address() {
    reset_node_state();
    crate::mesh::addressing::set_device_address(0x01);

    {
        let mut st = MESH_NODE_ST.lock();
        for i in 0..MESH_NODE_MAX_NUM {
            st[i] = MeshNodeStT {
                miss: 1,
                val: node(if i == 0 { 0x01 } else { (i + 10) as u8 }, 5, [0x11, 0x22]),
            };
        }
    }
    MESH_NODE_MAX.set(MESH_NODE_MAX_NUM as u8);

    update_remote(&[node(0xFE, 6, [0x33, 0x44])]);

    assert_eq!(MESH_NODE_MAX.get(), MESH_NODE_MAX_NUM as u8);
    let st = MESH_NODE_ST.lock();
    assert_eq!(st[63].val.dev_adr, 73, "the last slot must stay untouched");
    assert_eq!(st[63].val.sn, 5);
    assert!(
        st.iter().all(|n| n.val.dev_adr != 0xFE),
        "rejected address must not appear anywhere"
    );
}

/// A repeated sequence number must not reset the age of an online node:
/// neighbours relay a dead node's frozen record forever.
#[test]
fn test_update_remote_stale_relay_keeps_age() {
    reset_node_state();
    seed_remote(1, 5, node(0x55, 7, [1, 0]));
    MESH_NODE_MAX.set(2);

    update_remote(&[node(0x55, 7, [1, 0])]);

    assert_eq!(node_at(1).miss, 5, "a stale relay must not refresh the age");
}

#[test]
fn test_update_remote_stale_relay_does_not_revive_a_dead_node() {
    reset_node_state();
    seed_remote(1, 0, node(0x55, 7, [1, 0]));
    MESH_NODE_MAX.set(2);

    update_remote(&[node(0x55, 7, [1, 0])]);

    assert_eq!(
        node_at(1).miss,
        0,
        "a stale relay must not revive a dead node"
    );
    assert_eq!(uart_frames(), 0);
}

#[test]
fn test_update_remote_fresh_sequence_revives_a_dead_node() {
    reset_node_state();
    seed_remote(1, 0, node(0x55, 7, [1, 0]));
    MESH_NODE_MAX.set(2);
    observations::set_enabled(true);

    update_remote(&[node(0x55, 8, [1, 0])]);

    assert_eq!(node_at(1).miss, 1, "a forward step revives the node");
    assert_eq!(uart_frames(), 1);
}

/// A large (>65) jump on a still-fresh node waits for the escape gate at
/// half the derived deadline.
#[test]
fn test_update_remote_large_sequence_jump_waits_for_the_escape_gate() {
    reset_node_state();
    crate::mesh::addressing::set_device_address(0x01);
    MESH_NODE_MAX.set(64);

    seed_remote(1, 1, node(0x40, 10, [1, 0]));

    update_remote(&[node(0x40, 110, [9, 9])]);
    {
        let fresh = node_at(1);
        assert_eq!(fresh.val.sn, 10, "large jump on a fresh node is ignored");
        assert_eq!(fresh.miss, 1);
    }

    seed_remote(1, 14, node(0x40, 10, [1, 0])); // past the gate (13 sweeps)
    update_remote(&[node(0x40, 110, [9, 9])]);

    let accepted = node_at(1);
    assert_eq!(accepted.val.sn, 110, "jump accepted after the gate");
    assert_eq!(accepted.val.par, [9, 9]);
    assert_eq!(accepted.miss, 1);
}

// --- update_remote -> UART observations --------------------------------

#[test]
fn test_update_remote_new_node_sends_uart() {
    reset_node_state();
    observations::set_enabled(true);

    update_remote(&[node(0x20, 5, [0xAB, 0xCD])]);

    assert_eq!(uart_frames(), 1);
}

#[test]
fn test_update_remote_parameter_change_sends_uart() {
    reset_node_state();
    seed_remote(1, 1, node(0x20, 5, [0x01, 0x02]));
    MESH_NODE_MAX.set(2);
    observations::set_enabled(true);

    update_remote(&[node(0x20, 6, [0xAA, 0xBB])]);

    assert_eq!(uart_frames(), 1);
}

#[test]
fn test_update_remote_sequence_only_change_sends_nothing() {
    reset_node_state();
    seed_remote(1, 1, node(0x20, 5, [0xAB, 0xCD]));
    MESH_NODE_MAX.set(2);
    observations::set_enabled(true);

    update_remote(&[node(0x20, 6, [0xAB, 0xCD])]);

    assert_eq!(uart_frames(), 0, "unchanged parameters are not reported");
}

#[test]
fn test_update_remote_disabled_reporting_sends_nothing() {
    reset_node_state();
    observations::set_enabled(false);

    update_remote(&[node(0x20, 5, [0x01, 0x02])]);

    assert_eq!(uart_frames(), 0);
}

// --- keep_alive --------------------------------------------------------

#[test]
fn test_keep_alive_increments_the_sequence_number() {
    reset_node_state();
    seed_remote(0, 9, node(0x10, 100, [0, 0]));
    MESH_NODE_MAX.set(1);

    keep_alive();

    assert_eq!(DEVICE_NODE_SN.get(), 101);
    let self_node = node_at(0);
    assert_eq!(self_node.val.sn, 101);
    assert_eq!(self_node.miss, 1, "self is reset online");
}

#[test]
fn test_keep_alive_skips_the_reserved_zero() {
    reset_node_state();
    DEVICE_NODE_SN.set(255);

    keep_alive();

    assert_eq!(DEVICE_NODE_SN.get(), 1);
    assert_eq!(node_at(0).val.sn, 1);
}

#[test]
fn test_keep_alive_advances_on_every_call() {
    reset_node_state();

    keep_alive();
    keep_alive();
    keep_alive();

    assert_eq!(DEVICE_NODE_SN.get(), 103);
    assert_eq!(node_at(0).val.sn, 103);
    assert_eq!(node_at(0).miss, 1);
}

#[test]
fn test_keep_alive_resets_a_stale_age() {
    reset_node_state();
    seed_remote(0, 200, node(0x10, 100, [0, 0]));
    MESH_NODE_MAX.set(1);

    keep_alive();

    assert_eq!(node_at(0).miss, 1);
}

#[test]
fn test_keep_alive_preserves_address_and_parameters() {
    reset_node_state();
    seed_remote(0, 200, node(0x42, 100, [0xAA, 0xBB]));
    MESH_NODE_MAX.set(1);

    keep_alive();

    let self_node = node_at(0);
    assert_eq!(self_node.val.dev_adr, 0x42);
    assert_eq!(self_node.val.par, [0xAA, 0xBB]);
    assert_eq!(self_node.val.sn, 101);
    assert_eq!(self_node.miss, 1);
}

// --- pack_advertisement ------------------------------------------------

/// The 4-byte record layout `[dev_adr, sn, par0, par1]` is unchanged, self
/// first, offline remotes skipped and their slot left empty.
#[test]
fn test_pack_advertisement_wire_layout_unchanged() {
    reset_node_state();
    crate::mesh::addressing::set_device_address(0x01);
    {
        let mut st = MESH_NODE_ST.lock();
        st[0] = MeshNodeStT {
            miss: 1,
            val: node(0x01, 42, [0xAA, 0xBB]),
        };
        st[1] = MeshNodeStT {
            miss: 1,
            val: node(0x0A, 1, [0x80, 0x00]),
        };
        st[2] = MeshNodeStT {
            miss: 1,
            val: node(0x0B, 2, [0x11, 0x22]),
        };
        st[3] = MeshNodeStT {
            miss: 0,
            val: node(0x0C, 3, [0x33, 0x44]),
        };
    }
    MESH_NODE_MAX.set(4);
    ADV_CURSOR.store(1, Ordering::Relaxed);

    let mut buf = [0u8; MESH_STATUS_VALUE_LEN];
    let written = pack_advertisement(&mut buf);

    assert_eq!(
        written, 3,
        "self + two online remotes; the offline one is skipped"
    );
    assert_eq!(&buf[0..4], &[0x01, 42, 0xAA, 0xBB]);
    assert_eq!(&buf[4..8], &[0x0A, 1, 0x80, 0x00]);
    assert_eq!(&buf[8..12], &[0x0B, 2, 0x11, 0x22]);
    assert_eq!(&buf[12..16], &[0, 0, 0, 0], "offline slot stays empty");
}

// --- send_online_status ------------------------------------------------

#[test]
fn test_send_online_status_rate_limited_inside_the_interval() {
    reset_node_state();

    // Tick 0 with a zeroed timestamp is inside the interval: nothing queues.
    fake_clock::set_ticks(0);
    send_online_status();
    assert_eq!(queues::tx_len_for_test(), 0);

    // Past the interval one packet queues, and an immediate repeat is
    // refused again.
    fake_clock::set_ticks(u32::MAX as u64);
    send_online_status();
    assert_eq!(queues::tx_len_for_test(), 1);

    send_online_status();
    assert_eq!(
        queues::tx_len_for_test(),
        1,
        "a second request inside the interval must not queue"
    );
}

/// The connected-bridge slot runs every slot, but the online status is only
/// broadcast once per listen-interval multiple, as the deployed bridge did.
/// Two slots more than the plain 200 ms limit but less than the bridge
/// cadence apart may queue at most one status.
#[test]
fn test_send_bridge_online_status_is_gated_to_the_listen_interval() {
    reset_node_state();
    // The production boot calls `rf_link_slave_init(40_000)`, which stores
    // the interval in system-clock ticks.
    tlsr8266_radio::set_mesh_listen_interval_us(40_000 * CLOCK_SYS_CLOCK_1US);

    let bridge_interval = u64::from(tlsr8266_radio::mesh_listen_interval_us())
        * u64::from(ONLINE_STATUS_INTERVAL2LISTEN_INTERVAL)
        - u64::from(ONLINE_STATUS_COMP * CLOCK_SYS_CLOCK_1US * 1000);
    let plain_limit =
        u64::from(SEND_MESH_STATUS_INTERVAL_MS) * 1000 * u64::from(CLOCK_SYS_CLOCK_1US);
    assert!(
        bridge_interval > plain_limit,
        "the bridge cadence must be looser than the plain send limit"
    );

    // The first slot is due for both gates.
    let first = bridge_interval + 1;
    fake_clock::set_ticks(first);
    send_bridge_online_status();
    assert_eq!(queues::tx_len_for_test(), 1, "the first due slot sends");

    // This slot is past the plain 200 ms limit yet inside the bridge window,
    // so only the bridge gate can suppress it.
    fake_clock::set_ticks(first + plain_limit + 100);
    send_bridge_online_status();
    assert_eq!(
        queues::tx_len_for_test(),
        1,
        "two adjacent slots must not send two online status frames"
    );

    // Once a full bridge interval has elapsed the next slot sends again.
    fake_clock::set_ticks(first + bridge_interval + 200);
    send_bridge_online_status();
    assert_eq!(
        queues::tx_len_for_test(),
        2,
        "the cadence resumes after a full interval"
    );

    // Restore the radio default so the static does not leak across tests.
    tlsr8266_radio::set_mesh_listen_interval_us(100_000);
}

/// The real sweep + advertisement sequence: an expired remote is aged out,
/// and the built advertisement lands on the platform TX queue with the
/// historical header, self record and signature.
#[test]
fn test_send_online_status_builds_the_advertisement() {
    reset_node_state();

    fake_clock::set_ticks(0);
    send_online_status(); // normalise the rate-limit timestamp
    drain_uart();
    fake_clock::set_ticks(u32::MAX as u64);

    {
        let mut st = MESH_NODE_ST.lock();
        st[0].val.sn = DEVICE_NODE_SN.get();
        st[1] = MeshNodeStT {
            miss: 1,
            val: node(0x20, 7, [0x11, 0x22]),
        };
    }
    MESH_NODE_MAX.set(2);
    let deadline = mesh_status_offline_sweeps(MESH_NODE_MAX.get() as u32);
    seed_remote(1, deadline, node(0x20, 7, [0x11, 0x22]));
    *LAST_SWEEP.lock() = Instant::from_ticks(0);
    let self_sn = DEVICE_NODE_SN.get();

    send_online_status();

    assert_eq!(node_at(1).miss, 0, "sweep ages the expired remote offline");

    let queue = queues::MESH_TX_QUEUE.lock();
    assert_eq!(queue.len(), 1);
    let adv = queue[0].pkt;
    let head = adv.head();
    let dma_len = head.dma_len;
    let pkt_type = head._type;
    let rf_len = head.rf_len;
    let l2cap_len = head.l2cap_len;
    let chan_id = head.chan_id;
    assert_eq!(
        (dma_len, pkt_type, rf_len, l2cap_len, chan_id),
        (0x27, 2, 0x25, 0x21, 0xffff),
        "advertisement header"
    );

    let value = adv.att_write().value;
    assert_eq!(value.sno[0], 0x10, "self address");
    assert_eq!(value.sno[1], self_sn, "self sn as last advertised");
    assert_eq!(value.sno[2], 0, "self par[0]");
    assert_eq!(value.src[0], 0, "self par[1]");
    // The offline remote is skipped, leaving its slot (bytes 4..8) empty.
    assert_eq!(
        [value.src[1], value.dst[0], value.dst[1], value.val[0]],
        [0, 0, 0, 0],
        "offline remote must not be advertised"
    );
    assert_eq!(
        &value.val[MESH_STATUS_VALUE_LEN - 7..MESH_STATUS_VALUE_LEN - 7 + 4],
        &[0xa5; 4],
        "trailer signature"
    );
    drop(queue);

    assert_eq!(
        DEVICE_NODE_SN.get(),
        self_sn.wrapping_add(1),
        "keep_alive advanced the local sequence number inside the advertisement"
    );
}

// --- sweep -------------------------------------------------------------

#[test]
fn test_sweep_ages_without_reporting_a_live_node() {
    reset_node_state();
    seed_remote(1, 1, node(0x20, 5, [0x01, 0x02]));
    MESH_NODE_MAX.set(2);
    observations::set_enabled(true);

    sweep();

    assert_eq!(uart_frames(), 0);
    assert_eq!(node_at(1).miss, 2, "age increments exactly once per sweep");
}

#[test]
fn test_sweep_rate_limited_inside_the_interval() {
    reset_node_state();
    seed_remote(1, 1, node(0x20, 5, [0x01, 0x02]));
    MESH_NODE_MAX.set(2);

    sweep();
    sweep(); // same tick: gated by LAST_SWEEP

    assert_eq!(
        node_at(1).miss,
        2,
        "the second sweep inside the interval is a no-op"
    );
}

#[test]
fn test_sweep_reports_a_timed_out_node_offline() {
    reset_node_state();
    let deadline = mesh_status_offline_sweeps(2);
    seed_remote(1, deadline, node(0x20, 5, [0x01, 0x02]));
    MESH_NODE_MAX.set(2);
    observations::set_enabled(true);

    sweep();

    assert_eq!(node_at(1).miss, 0);
    assert_eq!(uart_frames(), 1);

    let msg = TX_CHANNEL.try_receive().expect("offline observation");
    assert_eq!(&msg.data[3..6], &[0x20, 0, 1], "offline with par[0] set");
}

/// One sweep short of the deadline stays online; at the deadline the node
/// goes offline on the next sweep, and only that node. Self is never swept.
#[test]
fn test_sweep_deadline_boundary() {
    reset_node_state();
    let deadline = mesh_status_offline_sweeps(3);
    seed_remote(1, deadline - 1, node(0x20, 1, [1, 0]));
    seed_remote(2, deadline, node(0x21, 1, [1, 0]));
    MESH_NODE_MAX.set(3);
    observations::set_enabled(true);

    sweep();

    assert_eq!(
        node_at(1).miss,
        deadline,
        "one short of the deadline stays online"
    );
    assert_eq!(node_at(2).miss, 0, "at the deadline goes offline");
    assert_eq!(node_at(0).miss, 1, "self is never swept");
    assert_eq!(uart_frames(), 1);
}

/// More than 13 nodes expiring in one sweep all produce offline events.
#[test]
fn test_sweep_emits_every_timeout_over_one_batch() {
    reset_node_state();
    crate::mesh::addressing::set_device_address(0x01);

    let n = 15usize;
    let deadline = mesh_status_offline_sweeps((n + 1) as u32);
    {
        let mut st = MESH_NODE_ST.lock();
        st[0] = MeshNodeStT {
            miss: 1,
            val: node(0x01, 1, [1, 0]),
        };
        for i in 1..=n {
            st[i] = MeshNodeStT {
                miss: deadline,
                val: node((0x40 + i) as u8, 1, [1, 0]),
            };
        }
    }
    MESH_NODE_MAX.set((n + 1) as u8);
    MESH_NODE_MASK.lock().fill(0);
    observations::set_enabled(true);

    sweep();

    assert_eq!(uart_frames(), 2, "15 entries need two UART frames");

    let st = MESH_NODE_ST.lock();
    for i in 1..=n {
        assert_eq!(st[i].miss, 0, "node {i} must be marked offline");
    }
    let set_bits: u32 = MESH_NODE_MASK.lock().iter().map(|w| w.count_ones()).sum();
    assert_eq!(set_bits, n as u32, "one report bit per timed-out node");
}

/// A full table timing out at once emits `ceil(63/13) = 5` frames, zeroes
/// every age and sets one report bit per node.
#[test]
fn test_sweep_full_table_all_timeout() {
    reset_node_state();
    crate::mesh::addressing::set_device_address(0x01);

    let remotes = MESH_NODE_MAX_NUM - 1;
    let deadline = mesh_status_offline_sweeps(MESH_NODE_MAX_NUM as u32);
    {
        let mut st = MESH_NODE_ST.lock();
        st[0] = MeshNodeStT {
            miss: 1,
            val: node(0x01, 1, [1, 0]),
        };
        for i in 1..=remotes {
            st[i] = MeshNodeStT {
                miss: deadline,
                val: node((0x10 + i) as u8, 1, [1, 0]),
            };
        }
    }
    MESH_NODE_MAX.set(MESH_NODE_MAX_NUM as u8);
    MESH_NODE_MASK.lock().fill(0);
    observations::set_enabled(true);

    sweep();

    assert_eq!(uart_frames(), 5, "63 entries: 13*4 + 11");

    let st = MESH_NODE_ST.lock();
    for i in 1..=remotes {
        assert_eq!(st[i].miss, 0, "node {i} must go offline exactly once");
    }
    let set_bits: u32 = MESH_NODE_MASK.lock().iter().map(|w| w.count_ones()).sum();
    assert_eq!(set_bits, remotes as u32);
}

/// At 64 nodes the derived deadline is 26 sweeps (13 s): a node aged ten
/// sweeps stays online.
#[test]
fn test_sweep_five_second_gap_stays_online() {
    reset_node_state();
    crate::mesh::addressing::set_device_address(0x01);
    seed_remote(1, 11, node(0x40, 1, [1, 0]));
    MESH_NODE_MAX.set(64);
    MESH_NODE_MASK.lock().fill(0);
    observations::set_enabled(true);

    let deadline = mesh_status_offline_sweeps(64);
    sweep();

    let miss = node_at(1).miss;
    assert!(deadline > miss, "a 5 s gap is inside the 13 s deadline");
    assert_ne!(miss, 0);
    assert_eq!(uart_frames(), 0);
}

/// Past the deadline the node goes offline once; a fresh sequence number
/// revives it and it does not immediately re-timeout.
#[test]
fn test_sweep_offline_then_revive() {
    reset_node_state();
    crate::mesh::addressing::set_device_address(0x01);
    let deadline = mesh_status_offline_sweeps(64);
    seed_remote(1, deadline + 1, node(0x40, 5, [1, 0]));
    MESH_NODE_MAX.set(64);
    MESH_NODE_MASK.lock().fill(0);
    observations::set_enabled(true);

    sweep();
    assert_eq!(node_at(1).miss, 0);
    assert_eq!(uart_frames(), 1);

    update_remote(&[node(0x40, 6, [1, 0])]);
    assert_eq!(node_at(1).miss, 1, "a revived node restarts its age");

    MESH_NODE_MASK.lock().fill(0);
    *LAST_SWEEP.lock() = Instant::from_ticks(0);
    sweep();
    assert_eq!(
        node_at(1).miss,
        2,
        "a revived node stays online until the deadline"
    );
}

// --- report_enable -----------------------------------------------------

#[test]
fn test_report_enable_sets_and_clears_the_flag() {
    reset_node_state();

    report_enable(true);
    assert!(MESH_NODE_REPORT_ENABLE.get());

    report_enable(false);
    assert!(!MESH_NODE_REPORT_ENABLE.get());
}

/// Bulk enable marks every complete 32-bit word, skipping node 0.
#[test]
fn test_report_enable_multiple_words() {
    reset_node_state();
    MESH_NODE_MAX.set(64);
    MESH_NODE_MASK.lock().fill(0);

    report_enable(true);

    for (index, word) in report_mask_for_test().iter().enumerate() {
        assert_eq!(*word, 0xfffffffe, "word {index}");
    }

    report_enable(false);
    assert!(!MESH_NODE_REPORT_ENABLE.get());
    for word in report_mask_for_test() {
        assert_eq!(word, 0xfffffffe, "disabling leaves the mask untouched");
    }
}

#[test]
fn test_report_enable_sends_the_initial_dump() {
    reset_node_state();
    {
        let mut st = MESH_NODE_ST.lock();
        st[0] = MeshNodeStT {
            miss: 1,
            val: node(0x10, 1, [1, 0xFF]),
        };
        st[1] = MeshNodeStT {
            miss: 1,
            val: node(0x20, 2, [0, 0xFF]),
        };
        st[2] = MeshNodeStT {
            miss: 0,
            val: node(0x30, 3, [1, 0xFF]),
        };
    }
    MESH_NODE_MAX.set(3);
    observations::set_enabled(true);

    report_enable(true);

    assert_eq!(uart_frames(), 1);
    let msg = TX_CHANNEL.try_receive().expect("dump frame");
    assert_eq!(
        &msg.data[3..12],
        &[0x10, 1, 1, 0x20, 1, 0, 0x30, 0, 1],
        "online and on/off per known node"
    );
}

/// The dump covers every known node when more than one 13-entry batch is
/// needed, in table order.
#[test]
fn test_report_enable_initial_dump_batches_over_thirteen() {
    reset_node_state();
    crate::mesh::addressing::set_device_address(0x01);

    let total = 20usize;
    {
        let mut st = MESH_NODE_ST.lock();
        for i in 0..total {
            st[i] = MeshNodeStT {
                miss: 1,
                val: node((0xA0 + i) as u8, 1, [1, 0]),
            };
        }
    }
    MESH_NODE_MAX.set(total as u8);
    observations::set_enabled(true);

    let expected = |first_id: u8, count: usize| {
        let mut data = [0u8; UART_DATA_LEN];
        data[2] = mesh_protocol::uart::UartMsg::NodeStatus as u8;
        for i in 0..count {
            data[3 + i * 3] = first_id + i as u8;
            data[3 + i * 3 + 1] = 1;
            data[3 + i * 3 + 2] = 1;
        }
        data
    };

    report_enable(true);

    let first = TX_CHANNEL.try_receive().expect("first batch");
    let second = TX_CHANNEL.try_receive().expect("second batch");
    assert_eq!(first.data, expected(0xA0, 13));
    assert_eq!(second.data, expected(0xAD, 7));
}

// --- report_enable_mask ------------------------------------------------

#[test]
fn test_report_enable_mask_sets_the_flag_only() {
    reset_node_state();

    report_enable_mask(&[1]);
    assert!(MESH_NODE_REPORT_ENABLE.get());

    report_enable_mask(&[0]);
    assert!(!MESH_NODE_REPORT_ENABLE.get());
}

#[test]
fn test_report_enable_mask_marks_selected_addresses() {
    reset_node_state();
    MESH_NODE_MAX.set(5);
    {
        let mut st = MESH_NODE_ST.lock();
        st[1].val.dev_adr = 0x10;
        st[2].val.dev_adr = 0x20;
        st[3].val.dev_adr = 0x30;
        st[4].val.dev_adr = 0x40;
    }
    MESH_NODE_MASK.lock().fill(0);

    report_enable_mask(&[1, 0x20, 0x40]);

    assert!(MESH_NODE_REPORT_ENABLE.get());
    let word0 = report_mask_for_test()[0];
    assert_eq!(word0 & (1 << 2), 1 << 2, "index 2 (addr 0x20)");
    assert_eq!(word0 & (1 << 4), 1 << 4, "index 4 (addr 0x40)");
    assert_eq!(word0 & (1 << 1), 0, "index 1 is not selected");
    assert_eq!(word0 & (1 << 3), 0, "index 3 is not selected");
}

#[test]
fn test_report_enable_mask_without_matches_sets_nothing() {
    reset_node_state();
    MESH_NODE_MAX.set(3);
    {
        let mut st = MESH_NODE_ST.lock();
        st[1].val.dev_adr = 0x10;
        st[2].val.dev_adr = 0x20;
    }
    MESH_NODE_MASK.lock().fill(0);

    report_enable_mask(&[1, 0x99, 0xAA]);

    assert!(MESH_NODE_REPORT_ENABLE.get());
    assert_eq!(report_mask_for_test()[0], 0);
}

#[test]
fn test_report_enable_mask_with_an_empty_table_sets_nothing() {
    reset_node_state();
    MESH_NODE_MAX.set(0);
    MESH_NODE_MASK.lock().fill(0);

    report_enable_mask(&[1, 0x10, 0x20]);

    assert!(MESH_NODE_REPORT_ENABLE.get());
    assert_eq!(report_mask_for_test()[0], 0);
}

#[test]
fn test_report_enable_mask_ignores_addresses_when_disabled() {
    reset_node_state();
    MESH_NODE_MAX.set(3);
    {
        let mut st = MESH_NODE_ST.lock();
        st[1].val.dev_adr = 0x10;
        st[2].val.dev_adr = 0x20;
    }
    MESH_NODE_MASK.lock().fill(0);

    report_enable_mask(&[0, 0x10, 0x20]);

    assert!(!MESH_NODE_REPORT_ENABLE.get());
    assert_eq!(report_mask_for_test()[0], 0);
}

#[test]
fn test_report_enable_mask_sets_bits_across_words() {
    reset_node_state();
    MESH_NODE_MAX.set(40);
    {
        let mut st = MESH_NODE_ST.lock();
        st[10].val.dev_adr = 0x10;
        st[35].val.dev_adr = 0x35;
    }
    MESH_NODE_MASK.lock().fill(0);

    report_enable_mask(&[1, 0x10, 0x35]);

    let mask = report_mask_for_test();
    assert_eq!(mask[0] & (1 << 10), 1 << 10, "index 10 is in word 0");
    assert_eq!(mask[1] & (1 << 3), 1 << 3, "index 35 is in word 1");
}

// --- report_status -----------------------------------------------------

fn setup_mesh_node(index: usize, dev_adr: u8, sn: u8, miss: u8, par: [u8; 2]) {
    MESH_NODE_MASK.lock()[index >> 5] |= 1 << (index & 0x1f);
    seed_remote(index, miss, node(dev_adr, sn, par));
}

#[test]
fn test_report_status_disabled_returns_zero_and_leaves_the_buffer() {
    reset_node_state();
    MESH_NODE_REPORT_ENABLE.set(false);
    setup_mesh_node(0, 0x01, 0x10, 1, [0xAA, 0xBB]);
    setup_mesh_node(1, 0x02, 0x20, 1, [0xCC, 0xDD]);

    let mut params = [0xFF; 20];

    assert_eq!(report_status(&mut params, 2), 0);
    assert_eq!(params, [0xFF; 20]);
}

#[test]
fn test_report_status_clears_the_buffer_when_nothing_is_pending() {
    reset_node_state();
    MESH_NODE_REPORT_ENABLE.set(true);

    let mut params = [0xFF; 20];

    assert_eq!(report_status(&mut params, 5), 0);
    assert_eq!(&params[..MESH_NODE_ST_VAL_LEN * 5], &[0u8; 20][..]);
}

#[test]
fn test_report_status_copies_an_online_node() {
    reset_node_state();
    MESH_NODE_REPORT_ENABLE.set(true);
    setup_mesh_node(0, 0x01, 0x10, 1, [0xAA, 0xBB]);

    let mut params = [0xFF; 20];
    assert_eq!(report_status(&mut params, 5), 1);

    assert_eq!(&params[0..4], &[0x01, 0x10, 0xAA, 0xBB]);
    assert_eq!(
        report_mask_for_test()[0] & 1,
        0,
        "the reported node is no longer pending"
    );
}

/// An offline node is reported with `sn` forced to 0.
#[test]
fn test_report_status_forces_sn_zero_for_an_offline_node() {
    reset_node_state();
    MESH_NODE_REPORT_ENABLE.set(true);
    setup_mesh_node(2, 0x03, 0x30, 0, [0xCC, 0xDD]);

    let mut params = [0xFF; 20];
    assert_eq!(report_status(&mut params, 5), 1);

    assert_eq!(&params[0..4], &[0x03, 0x00, 0xCC, 0xDD]);
    assert_eq!(report_mask_for_test()[0] & (1 << 2), 0);
}

#[test]
fn test_report_status_multiple_nodes_in_index_order() {
    reset_node_state();
    MESH_NODE_REPORT_ENABLE.set(true);
    setup_mesh_node(0, 0x01, 0x10, 1, [0xAA, 0xBB]);
    setup_mesh_node(1, 0x02, 0x20, 1, [0xCC, 0xDD]);
    setup_mesh_node(3, 0x04, 0x40, 0, [0xEE, 0xFF]);

    let mut params = [0x00; 20];
    assert_eq!(report_status(&mut params, 5), 3);

    assert_eq!(&params[0..4], &[0x01, 0x10, 0xAA, 0xBB]);
    assert_eq!(&params[4..8], &[0x02, 0x20, 0xCC, 0xDD]);
    assert_eq!(&params[8..12], &[0x04, 0x00, 0xEE, 0xFF]);
    assert_eq!(report_mask_for_test()[0] & 0b1011, 0);
}

#[test]
fn test_report_status_respects_the_length_limit() {
    reset_node_state();
    MESH_NODE_REPORT_ENABLE.set(true);
    setup_mesh_node(0, 0x01, 0x10, 1, [0xAA, 0xBB]);
    setup_mesh_node(1, 0x02, 0x20, 1, [0xCC, 0xDD]);
    setup_mesh_node(2, 0x03, 0x30, 1, [0xEE, 0xFF]);

    let mut params = [0x00; 8];
    assert_eq!(report_status(&mut params, 2), 2);

    assert_eq!(params[0], 0x01);
    assert_eq!(params[4], 0x02);
    let mask = report_mask_for_test()[0];
    assert_eq!(mask & (1 << 2), 1 << 2, "the third node stays pending");
    assert_eq!(mask & 0b11, 0, "the first two are cleared");
}

// --- update_local_status -----------------------------------------------

#[test]
fn test_update_local_status_stores_the_parameters() {
    reset_node_state();
    observations::set_enabled(true);

    update_local_status([0x01, 0x02]);

    let self_node = node_at(0);
    assert_eq!(self_node.val.par, [0x01, 0x02]);
    assert_eq!(self_node.miss, 1);
    assert_eq!(
        DEVICE_NODE_SN.get(),
        100,
        "the sequence number is untouched"
    );
    assert_eq!(report_mask_for_test()[0] & 1, 1, "self is flagged");
    assert_eq!(uart_frames(), 1);

    let msg = TX_CHANNEL.try_receive().expect("self observation");
    assert_eq!(&msg.data[3..6], &[0x10, 1, 1]);
}

#[test]
fn test_update_local_status_disabled_sends_nothing() {
    reset_node_state();
    observations::set_enabled(false);

    update_local_status([0x00, 0x00]);

    assert_eq!(uart_frames(), 0);
    assert_eq!(node_at(0).val.par, [0, 0]);
}

// --- init_table --------------------------------------------------------

#[test]
fn test_init_table_clears_the_table_and_registers_self() {
    reset_node_state();
    crate::mesh::addressing::set_device_address(0x1234);
    DEVICE_NODE_SN.set(0x56);
    MESH_NODE_MAX.set(3);
    {
        let mut st = MESH_NODE_ST.lock();
        for (index, slot) in st.iter_mut().enumerate().take(3) {
            *slot = MeshNodeStT {
                miss: 100 + index as u8,
                val: node(0x20 + index as u8, 0x30 + index as u8, [0xAA; 2]),
            };
        }
    }

    init_table();

    let st = MESH_NODE_ST.lock();
    for i in 1..st.len() {
        assert_eq!(st[i].miss, 0, "node {i} is offline after init");
        assert_eq!(st[i].val.dev_adr, 0, "node {i} address is cleared");
        assert_eq!(st[i].val.sn, 0, "node {i} sequence is cleared");
        assert_eq!(st[i].val.par, [0; MESH_NODE_ST_PAR_LEN], "node {i} par");
    }
    let self_node = st[0];
    assert_eq!(self_node.val.dev_adr, 0x34, "lower byte of the address");
    assert_eq!(self_node.val.sn, 0x56);
    assert_eq!(self_node.miss, 1, "self starts online");
    assert_eq!(
        self_node.val.par, [0xAA; 2],
        "the published parameters survive the rebuild"
    );
    drop(st);

    assert_eq!(MESH_NODE_MAX.get(), 1);
}

/// A rebuild on its own keeps the last published parameters and republishes
/// nothing: the boot-time `init_table` call must not emit a host frame.
#[test]
fn init_table_keeps_self_par() {
    reset_node_state();
    observations::set_enabled(true);
    seed_remote(0, 1, node(0x10, 7, [1, 0xff]));
    MESH_NODE_MAX.set(4);

    init_table();

    let self_node = node_at(0);
    assert_eq!(self_node.val.par, [1, 0xff]);
    assert_eq!(self_node.val.dev_adr, 0x10);
    assert_eq!(self_node.miss, 1);
    assert_eq!(uart_frames(), 0, "a rebuild alone publishes nothing");
    assert_eq!(MESH_NODE_MAX.get(), 1, "only self is known again");
}

/// The platform's rebuild paths republish self before the product event, and a
/// boot-time rebuild does not: exactly one self `NodeStatus` frame carrying the
/// last published on/off byte, plus the self report bit.
#[test]
fn rebuild_republishes_self() {
    use crate::test_product::TestProduct;
    use tlsr8266_hal::drivers::flash::fake_flash::FakeFlash;

    reset_node_state();
    observations::set_enabled(true);

    // Boot: rebuilding the table is not a status change.
    init_table();
    assert_eq!(uart_frames(), 0, "a boot-time rebuild publishes nothing");

    // AddressAssigned: the admin path rebuilds and republishes before the event.
    {
        FakeFlash::reset();
        MESH_NODE_ST.lock()[0].val.par = [1, 0xff];
        drain_uart();
        MESH_NODE_MASK.lock().fill(0);

        crate::mesh::admin::execute::<TestProduct>(
            crate::mesh::legacy::AdminCommand::AssignAddress {
                addr: 0x1234,
                params: [0; 16],
            },
        );

        assert_eq!(MESH_NODE_MASK.lock()[0] & 1, 1, "self is flagged");
        assert_eq!(self_observation(), (0x34, 1, 1), "on survives the rebuild");
    }

    // Provisioned and Reloaded: the repair paths run the same rebuild and
    // republish (pinned at their call sites by the repair and pairing tests).
    for (par, on_off) in [([0u8, 0xff], 0u8), ([0xAA, 0x01], 1u8)] {
        MESH_NODE_ST.lock()[0].val.par = par;
        drain_uart();
        MESH_NODE_MASK.lock().fill(0);

        init_table();
        republish_self();

        assert_eq!(MESH_NODE_MASK.lock()[0] & 1, 1, "self is flagged");
        assert_eq!(self_observation(), (0x34, 1, on_off));
    }
}

// --- update -> report pipelines ----------------------------------------

#[test]
fn test_status_pipeline_update_then_report() {
    reset_node_state();
    crate::mesh::addressing::set_device_address(0x1F);
    MESH_NODE_MAX.set(1);
    MESH_NODE_REPORT_ENABLE.set(true);
    {
        let mut st = MESH_NODE_ST.lock();
        st.fill(EMPTY_NODE);
        st[0] = MeshNodeStT {
            miss: 1,
            val: node(0x1F, 0, [0, 0]),
        };
    }
    MESH_NODE_MASK.lock().fill(0);

    update_remote(&[node(10, 1, [0x80, 0x00]), node(20, 5, [0xFF, 0x01])]);

    assert_eq!(MESH_NODE_MAX.get(), 3, "own + two remote");
    {
        let st = MESH_NODE_ST.lock();
        assert_eq!(st[1].val.dev_adr, 10);
        assert_eq!(st[1].val.sn, 1);
        assert_eq!(st[1].val.par, [0x80, 0x00]);
        assert_eq!(st[2].val.dev_adr, 20);
        assert_eq!(st[2].val.sn, 5);
    }
    let mask = report_mask_for_test()[0];
    assert_ne!(mask & (1 << 1), 0);
    assert_ne!(mask & (1 << 2), 0);

    let mut report = [0u8; 20];
    assert_eq!(report_status(&mut report, 5), 2);

    assert_eq!(&report[0..4], &[10, 1, 0x80, 0x00]);
    assert_eq!(&report[4..8], &[20, 5, 0xFF, 0x01]);

    let mask = report_mask_for_test()[0];
    assert_eq!(mask & (1 << 1), 0, "bit 1 cleared after the report");
    assert_eq!(mask & (1 << 2), 0, "bit 2 cleared after the report");
}

/// Observe, time out, then report: the report surfaces the node offline.
#[test]
fn test_status_pipeline_update_timeout_then_report_offline() {
    reset_node_state();
    crate::mesh::addressing::set_device_address(0x01);
    MESH_NODE_MAX.set(1);
    MESH_NODE_REPORT_ENABLE.set(true);
    MESH_NODE_MASK.lock().fill(0);

    update_remote(&[node(0x40, 1, [0x80, 0x00]), node(0x50, 2, [0x00, 0x00])]);
    assert_eq!(MESH_NODE_MAX.get(), 3);

    // Age both to exactly the deadline (M=3 -> 6 sweeps).
    let deadline = mesh_status_offline_sweeps(3);
    seed_remote(1, deadline, node(0x40, 1, [0x80, 0x00]));
    seed_remote(2, deadline, node(0x50, 2, [0x00, 0x00]));
    observations::set_enabled(true);
    sweep();

    let mut report = [0u8; 16];
    assert_eq!(report_status(&mut report, 4), 2);
    assert_eq!(report[0], 0x40);
    assert_eq!(report[1], 0, "an offline node reports sn 0");
    assert_eq!(report[4], 0x50);
    assert_eq!(report[5], 0, "an offline node reports sn 0");
}

// --- wire geometry -----------------------------------------------------

/// The node table geometry is pinned by the shared host fixture, and the
/// deadline model's records-per-packet equals the wire capacity minus the
/// self slot.
#[test]
fn test_node_status_geometry_matches_the_fixture() {
    let mut fixture = parse_fixture(include_str!(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../../tests/fixtures/mesh_uart_compat.txt"
    )))
    .expect("mesh fixture must parse");

    assert_eq!(
        MESH_NODE_ST_VAL_LEN as u8,
        fixture.u8("mesh.status.node_val_len").unwrap()
    );
    assert_eq!(
        MESH_NODE_ST_PAR_LEN as u8,
        fixture.u8("mesh.status.node_par_len").unwrap()
    );
    assert_eq!(
        MESH_STATUS_VALUE_LEN as u8,
        fixture.u8("mesh.status.value_len").unwrap()
    );
    assert_eq!(
        MESH_NODE_MAX_NUM as u8,
        fixture.u8("mesh.status.node_max_num").unwrap()
    );
    assert_eq!(
        MESH_STATUS_RECORDS_PER_PACKET as usize,
        MESH_STATUS_VALUE_LEN / MESH_NODE_ST_VAL_LEN - 1,
        "records per packet match the wire region minus the self slot"
    );
    assert_eq!(
        fixture.u8("mesh.status.records_per_packet").unwrap() as u32,
        MESH_STATUS_RECORDS_PER_PACKET
    );
}
