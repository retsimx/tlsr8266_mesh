//! The mesh node table: liveness, status advertisement and node reports.
//!
//! Every node this device knows about lives in `MESH_NODE_ST` with index 0
//! reserved for this device. A remote is *online* while its sweep counter
//! (`miss`) is non-zero: each accepted observation resets it to 1 and [`sweep`]
//! ages it once per `MESH_STATUS_SWEEP_MS` until the derived deadline passes and
//! the node is marked offline again.
//!
//! The two status parameter bytes ([`MESH_NODE_ST_PAR_LEN`]) are the node's
//! advertised mesh status record. The platform carries them verbatim between the
//! node table, the BLE node report and the host observation frames; the product
//! decides what they mean and publishes its own pair through
//! [`update_local_status`].
//!
//! # Wire contracts
//!
//! * A status advertisement carries up to six 4-byte records in a 24-byte value
//!   region, self always first, with four `0xa5` bytes as the trailer signature.
//! * A BLE node report copies the same 4-byte record and forces `sn` to 0 for an
//!   offline node.
//! * UART node observations are built by
//!   `observations::send_node_changes` in 13-entry batches.

use core::cmp::min;
use core::sync::atomic::{AtomicBool, AtomicU32, AtomicU8, AtomicUsize, Ordering};

use embassy_time::{Duration, Instant};
use mesh_protocol::mesh_types::{
    is_online, mesh_status_offline_sweeps, MeshNodeStT, MeshNodeStValT,
};
use mesh_protocol::packet_types::{Packet, PacketAttValue, PacketAttWrite, PacketL2capHead};
use mesh_protocol::platform::{
    MESH_NODE_MASK_LEN, MESH_NODE_MAX_NUM, MESH_NODE_ST_PAR_LEN, MESH_NODE_ST_VAL_LEN,
    MESH_STATUS_RECORDS_PER_PACKET, MESH_STATUS_SWEEP_MS, MESH_STATUS_VALUE_LEN,
    ONLINE_STATUS_COMP, SEND_MESH_STATUS_INTERVAL_MS,
};
use tlsr8266_hal::common::sync::{CriticalSectionMutex, SimplifyLS};
use tlsr8266_hal::mcu::clock::{clock_time, clock_time_exceed, CLOCK_SYS_CLOCK_1US};
use tlsr8266_radio::types::ONLINE_STATUS_INTERVAL2LISTEN_INTERVAL;

use crate::mesh::addressing::device_address;
use crate::mesh::observations;
use crate::mesh::queues;

/// One table slot with no address: offline and never observed.
const EMPTY_NODE: MeshNodeStT = MeshNodeStT {
    miss: 0,
    val: MeshNodeStValT {
        dev_adr: 0,
        sn: 0,
        par: [0; MESH_NODE_ST_PAR_LEN],
    },
};

/// Mesh node status table. Index 0 is this device; remotes occupy `1..MESH_NODE_MAX`.
pub(crate) static MESH_NODE_ST: CriticalSectionMutex<[MeshNodeStT; MESH_NODE_MAX_NUM]> =
    CriticalSectionMutex::new([EMPTY_NODE; MESH_NODE_MAX_NUM]);

/// Bit per table index: set means "changed, report it on the next opportunity".
pub(crate) static MESH_NODE_MASK: CriticalSectionMutex<[u32; MESH_NODE_MASK_LEN]> =
    CriticalSectionMutex::new([0; MESH_NODE_MASK_LEN]);

/// Current table length: 1 when only this device is known.
pub(crate) static MESH_NODE_MAX: AtomicU8 = AtomicU8::new(0);

/// Whether node status changes are reported at all.
pub(crate) static MESH_NODE_REPORT_ENABLE: AtomicBool = AtomicBool::new(false);

/// Monotonic sequence number of this device's own status record; 0 is reserved.
static DEVICE_NODE_SN: AtomicU8 = AtomicU8::new(1);

/// Advertisement round-robin cursor: index (1..MESH_NODE_MAX) of the next remote
/// to advertise. Persists across packets so every remote is eventually covered.
static ADV_CURSOR: AtomicUsize = AtomicUsize::new(1);

/// Timestamp of the last [`sweep`], gating sweeps to `MESH_STATUS_SWEEP_MS`.
///
/// Module scope (rather than a function-local static) so tests can reset it. The
/// first sweep happens once the interval has elapsed since boot, matching the
/// historical rate limit.
static LAST_SWEEP: CriticalSectionMutex<Instant> =
    CriticalSectionMutex::new(Instant::from_ticks(0));

/// Sequence number stamped into each status advertisement.
static ADV_ST_SN: AtomicU32 = AtomicU32::new(0);

/// Tick of the last [`send_online_status`], for the transmission rate limit.
static LAST_STATUS_TIME: AtomicU32 = AtomicU32::new(0);

/// Tick of the last online status sent from a connected-bridge slot.
///
/// The bridge runs on every slot, but the deployed cadence broadcast only once
/// per listen interval multiple; this mark makes the platform slot gate match
/// it.
static TICK_BRIDGE_REPORT: AtomicU32 = AtomicU32::new(0);

/// A status value region holds `MESH_STATUS_VALUE_LEN / MESH_NODE_ST_VAL_LEN`
/// records; the first is always this device, so the rest are the remotes
/// advertised per packet. Drift fails the build here.
const _: () = assert!(
    MESH_STATUS_RECORDS_PER_PACKET as usize == MESH_STATUS_VALUE_LEN / MESH_NODE_ST_VAL_LEN - 1
);

/// Borrowed view over the locked node table (index 0 is this device).
///
/// The active length is passed per call rather than stored so the lock guard
/// remains the single source of truth for the table contents.
struct NodeTable<'a> {
    nodes: &'a mut [MeshNodeStT],
}

impl<'a> NodeTable<'a> {
    fn new(nodes: &'a mut [MeshNodeStT]) -> Self {
        Self { nodes }
    }

    /// Index of the remote node with `addr`, searching the active range `1..max`.
    fn position(&self, max: usize, addr: u8) -> Option<usize> {
        self.nodes[1..max]
            .iter()
            .position(|node| node.val.dev_adr == addr)
            .map(|offset| offset + 1)
    }

    /// Store a freshly-heard remote record at `index`, marked online (`miss=1`).
    fn store(&mut self, index: usize, entry: &MeshNodeStValT, miss: u8) {
        self.nodes[index] = MeshNodeStT { miss, val: *entry };
    }
}

/// Mark a node's status as changed so it is included in the next report.
fn mark_status_changed(index: usize) {
    MESH_NODE_MASK.lock()[index >> 5] |= 1 << (index & 0x1f);
}

/// Wire bytes of one status value, in the historical `[dev_adr, sn, par..]` order.
///
/// The record is a packed all-byte struct, so this is the same byte image a
/// `bytes_of` view would produce, without an unaligned-reference view.
fn node_val_bytes(value: &MeshNodeStValT) -> [u8; MESH_NODE_ST_VAL_LEN] {
    let mut bytes = [0u8; MESH_NODE_ST_VAL_LEN];
    bytes[0] = value.dev_adr;
    bytes[1] = value.sn;
    bytes[2..].copy_from_slice(&value.par);
    bytes
}

/// Apply one advertisement's worth of remote status records.
///
/// Records are terminated by a zero address (trailing padding). A known node is
/// only updated by a genuinely newer sequence number: refreshing on a repeated
/// sequence number would let neighbours re-broadcast a dead node's frozen state
/// forever and keep it online. A live node increments its sequence number on
/// every advertisement, so an advancing number is the liveness signal.
///
/// An implausible jump (`> 65`) is trusted only once the node has been quiet for
/// half the derived deadline: a sequence-sanity and resurrection hysteresis
/// gate, not the offline detector. A node that was offline is always revived by
/// a forward step.
///
/// A new address takes the next slot and is rejected (never overwritten) when the
/// table is full. Every change sets the report bit and emits one UART
/// observation; the table lock is dropped before the UART frames are queued.
pub fn update_remote(pkt: &[MeshNodeStValT]) -> u32 {
    let escape_sweeps = (mesh_status_offline_sweeps(MESH_NODE_MAX.get() as u32) / 2).max(1);

    // A packet carries at most six records, so six observation entries is the
    // worst case and the stack buffer stays tiny.
    let mut changed: heapless::Vec<(u8, u8, u8), 6> = heapless::Vec::new();

    {
        let mut st = MESH_NODE_ST.lock();
        let mut table = NodeTable::new(&mut st[..]);

        for entry in pkt.iter().take_while(|entry| entry.dev_adr != 0) {
            // Our own status lives at index 0 and is never a remote record.
            if entry.dev_adr == device_address() as u8 {
                continue;
            }

            let max = MESH_NODE_MAX.get() as usize;
            if max == 0 {
                continue;
            }

            match table.position(max, entry.dev_adr) {
                Some(index) => {
                    let node = &mut table.nodes[index];
                    let sn_difference = entry.sn.wrapping_sub(node.val.sn);
                    let par_match = entry.par == node.val.par;
                    let was_offline = !is_online(node);

                    if sn_difference > 0
                        && (sn_difference <= 65 || was_offline || node.miss > escape_sweeps)
                    {
                        node.val = *entry;

                        // Report on a parameter change, or on revival.
                        if !par_match || was_offline {
                            mark_status_changed(index);
                            let _ = changed.push((entry.dev_adr, 1, u8::from(entry.par[0] != 0)));
                        }

                        // Any accepted observation marks the node online and
                        // resets its age.
                        node.miss = 1;
                    }
                }
                None => {
                    if max >= MESH_NODE_MAX_NUM {
                        break; // table full: reject without overwriting any slot
                    }
                    table.store(max, entry, 1);
                    MESH_NODE_MAX.inc();
                    mark_status_changed(max);
                    let _ = changed.push((entry.dev_adr, 1, u8::from(entry.par[0] != 0)));
                }
            }
        }
    }

    observations::send_node_changes(changed.as_slice());
    1 // Packet processed.
}

/// Age every online remote by one sweep and mark the expired ones offline.
///
/// Rate-limited to one run per `MESH_STATUS_SWEEP_MS`; the shared timestamp is
/// read and updated under a short lock, never held across the table work.
///
/// Offline events leave in 13-entry batches (one UART frame each) and the scan
/// resumes from a cursor, so the table is visited once per sweep instead of
/// being rescanned per batch: one sweep cannot drop events when many nodes
/// expire together, and no 64-entry buffer lands on this path. The table lock is
/// dropped before every send.
pub fn sweep() {
    let now = Instant::now();
    if now.saturating_duration_since(*LAST_SWEEP.lock())
        < Duration::from_millis(u64::from(MESH_STATUS_SWEEP_MS))
    {
        return;
    }
    *LAST_SWEEP.lock() = now;

    // Deadline in sweeps for the current table size. Each run below ages every
    // online remote by exactly one sweep.
    let offline_sweeps = mesh_status_offline_sweeps(MESH_NODE_MAX.get() as u32);

    const BATCH: usize = 13;
    let mut cursor = 1usize;
    loop {
        let mut batch: heapless::Vec<(u8, u8, u8), BATCH> = heapless::Vec::new();
        let mut exhausted = true;
        {
            let max = MESH_NODE_MAX.get() as usize;
            if cursor < max {
                let mut st = MESH_NODE_ST.lock();
                let table = NodeTable::new(&mut st[..]);

                // Snapshot the resume point: the loop range is evaluated once,
                // so advancing `cursor` on a full batch only affects the next
                // outer pass, never the range being iterated.
                let start = cursor;
                for (offset, node) in table.nodes[start..max].iter_mut().enumerate() {
                    let index = start + offset;
                    if !is_online(node) {
                        continue;
                    }

                    // Age one sweep. An online `miss` stays <= offline_sweeps
                    // before it is reset, so it can never wrap here.
                    node.miss = node.miss.saturating_add(1);
                    if node.miss > offline_sweeps {
                        node.miss = 0;
                        mark_status_changed(index);
                        let _ = batch.push((node.val.dev_adr, 0, u8::from(node.val.par[0] != 0)));
                        if batch.is_full() {
                            cursor = index + 1;
                            exhausted = false;
                            break;
                        }
                    }
                }
            }
        }

        if batch.is_empty() {
            return;
        }
        observations::send_node_changes(batch.as_slice());
        if exhausted {
            return;
        }
    }
}

/// Refresh this device's own record: advance the sequence number, stay online.
///
/// Sequence number 0 is reserved, so a wrap skips it. Self is never swept
/// (`sweep` starts at index 1), so `miss = 1` is the only online marker it needs.
fn keep_alive() {
    DEVICE_NODE_SN.inc();
    if DEVICE_NODE_SN.get() == 0 {
        DEVICE_NODE_SN.set(1);
    }

    let mut st = MESH_NODE_ST.lock();
    let table = NodeTable::new(&mut st[..]);
    let local = &mut table.nodes[0];
    local.val.sn = DEVICE_NODE_SN.get();
    local.miss = 1;
}

/// Fill `p_data` with one advertisement's records and return how many were written.
///
/// This device's record is always first, copied before [`keep_alive`] refreshes
/// it (the historical order). Remotes are taken from a rotating window so every
/// online node is eventually advertised; offline nodes are skipped.
fn pack_advertisement(p_data: &mut [u8]) -> u32 {
    p_data.fill(0);
    let capacity = p_data.len() / MESH_NODE_ST_VAL_LEN;

    // Our own record always goes first (pre-refresh, as before).
    {
        let st = MESH_NODE_ST.lock();
        p_data[..MESH_NODE_ST_VAL_LEN].copy_from_slice(&node_val_bytes(&st[0].val));
    }

    // Refresh local status so the record we advertise is current.
    keep_alive();

    let mut st = MESH_NODE_ST.lock();
    let table = NodeTable::new(&mut st[..]);
    let max = MESH_NODE_MAX.get() as usize;
    let slots = min(capacity, max);

    let mut written = 1usize;
    if slots > 1 && max > 1 {
        // Rotate the remote range so each packet covers a different window;
        // `chain` keeps this a single finite iterator, no index loop.
        let remotes = &table.nodes[1..max];
        let cursor = ADV_CURSOR.load(Ordering::Relaxed).clamp(1, remotes.len());
        let start = cursor - 1;
        let (before, from_cursor) = remotes.split_at(start);

        let mut scanned = 0usize;
        for node in from_cursor.iter().chain(before.iter()) {
            if written >= slots {
                break;
            }
            scanned += 1;
            if !is_online(node) {
                continue; // skip offline nodes
            }
            let dst = written * MESH_NODE_ST_VAL_LEN;
            p_data[dst..dst + MESH_NODE_ST_VAL_LEN].copy_from_slice(&node_val_bytes(&node.val));
            written += 1;
        }

        // Resume after the last candidate inspected so coverage advances.
        ADV_CURSOR.store((start + scanned) % remotes.len() + 1, Ordering::Relaxed);
    }

    written as u32
}

/// Broadcast this device's view of the mesh status, at most once per interval.
///
/// The packet is the historical advertisement: `chan_id = 0xffff`, type 2, a
/// 24-byte status region, a 3-byte advertisement sequence number stamped over
/// `opcode`/`handle`/`handle1`, and a four-byte `0xa5` trailer signature. The
/// status region is written through the packet's raw 30-byte value view, which
/// is the same byte span the receiver decodes.
pub fn send_online_status() {
    // Rate limiting: only send status at the configured interval.
    if !clock_time_exceed(LAST_STATUS_TIME.get(), 1000 * SEND_MESH_STATUS_INTERVAL_MS) {
        return;
    }

    LAST_STATUS_TIME.set(clock_time());

    let mut status_pkt = Packet {
        att_write: PacketAttWrite {
            head: PacketL2capHead {
                dma_len: 0x27,
                _type: 2,
                rf_len: 0x25,
                l2cap_len: 0x21,
                chan_id: 0xffff,
            },
            opcode: 0,
            handle: 0,
            handle1: 0,
            value: PacketAttValue::default(),
        },
    };

    // Apply the liveness sweep, then pack the status region. The raw value view
    // is the exact 30-byte span the advertisement carries, so the byte offsets
    // below are the wire offsets.
    let raw = status_pkt.att_val_mut();
    sweep();
    let _ = pack_advertisement(&mut raw.value[..MESH_STATUS_VALUE_LEN]);

    // Stamp the advertisement sequence number over the three leading header
    // bytes (little-endian).
    let adv_st_sn = ADV_ST_SN.load(Ordering::Relaxed).wrapping_add(1);
    ADV_ST_SN.store(adv_st_sn, Ordering::Relaxed);
    let sn_bytes = adv_st_sn.to_le_bytes();
    raw.opcode = sn_bytes[0];
    raw.handle = sn_bytes[1];
    raw.handle1 = sn_bytes[2];

    // Trailer signature, four bytes directly after the status region.
    raw.value[MESH_STATUS_VALUE_LEN..MESH_STATUS_VALUE_LEN + 4].fill(0xa5);

    queues::enqueue_mesh_tx(&status_pkt, 0, 0);
}

/// Send the online status from a connected-bridge slot.
///
/// The bridge services every slot, but the deployed cadence broadcast on only
/// one slot per `MESH_LISTEN_INTERVAL_US * ONLINE_STATUS_INTERVAL2LISTEN_INTERVAL`
/// ticks less the `ONLINE_STATUS_COMP` compensation. Reusing the plain 200 ms
/// limit here would broadcast about every 200 ms instead of every ~317 ms,
/// roughly 1.6x the airtime while a central is connected.
pub fn send_bridge_online_status() {
    let tick = clock_time();
    let broadcast_interval = (tlsr8266_radio::mesh_listen_interval_us()
        * u32::from(ONLINE_STATUS_INTERVAL2LISTEN_INTERVAL))
    .saturating_sub(ONLINE_STATUS_COMP * CLOCK_SYS_CLOCK_1US * 1000);

    if broadcast_interval < tick.saturating_sub(TICK_BRIDGE_REPORT.load(Ordering::Relaxed)) {
        TICK_BRIDGE_REPORT.store(tick, Ordering::Relaxed);
        send_online_status();
    }
}

/// Clear the pending-report mask without touching the report enable flag.
pub fn clear_report_mask() {
    MESH_NODE_MASK.lock().fill(0);
}

/// Enable or disable node reports, bulk-marking every known node when enabled.
///
/// Disabling only clears the enable flag; the mask is left as it is, matching
/// the historical behaviour. Enabling dumps every known node to the UART host in
/// 13-entry batches so the host can immediately resynchronise.
pub fn report_enable(enable: bool) {
    {
        let mut mesh_node_mask = MESH_NODE_MASK.lock();
        if enable {
            // Set all complete 32-bit words to enable reporting (skip node 0 in
            // each word).
            if MESH_NODE_MAX.get() >> 5 != 0 {
                mesh_node_mask.iter_mut().for_each(|v| *v = 0xfffffffe);
            }

            // Handle a partial word at the end with the exact bit count.
            if MESH_NODE_MAX.get() & 0x1f != 0 {
                let bit_count = MESH_NODE_MAX.get() & 0x1f;
                mesh_node_mask[MESH_NODE_MAX.get() as usize >> 5] = (1 << bit_count) - 1;
            }
        }
    }

    MESH_NODE_REPORT_ENABLE.set(enable);

    // Send an initial dump of all known nodes when enabling UART status
    // reporting. Emit in 13-entry batches, advancing a cursor, so this
    // IRQ-reachable path never needs a 64-entry stack buffer; the table lock is
    // dropped before each send.
    if enable {
        const BATCH: usize = 13;
        let mut start = 0usize;
        loop {
            let mut batch: heapless::Vec<(u8, u8, u8), BATCH> = heapless::Vec::new();
            let mut next = start;
            {
                let mesh_node_st = MESH_NODE_ST.lock();
                let max = MESH_NODE_MAX.get() as usize;
                for (offset, node) in mesh_node_st[start..max].iter().enumerate() {
                    next = start + offset + 1;
                    if node.val.dev_adr == 0 {
                        continue;
                    }
                    let online = u8::from(is_online(node));
                    let on_off = u8::from(node.val.par[0] != 0);
                    let _ = batch.push((node.val.dev_adr, online, on_off));
                    if batch.is_full() {
                        break;
                    }
                }
            }
            if batch.is_empty() {
                break;
            }
            let full = batch.is_full();
            observations::send_node_changes(batch.as_slice());
            if !full {
                break;
            }
            start = next;
        }
    }
}

/// Enable reporting for a selected address list.
///
/// `data[0]` is the global enable flag and `data[1..]` are device addresses to
/// mark. Addresses are ignored while reporting is disabled or when the table is
/// empty, matching the historical contract.
pub fn report_enable_mask(data: &[u8]) {
    let mut mesh_node_mask = MESH_NODE_MASK.lock();
    let mut mesh_node_st = MESH_NODE_ST.lock();

    // Set the global reporting enable state from the first byte.
    MESH_NODE_REPORT_ENABLE.set(data[0] != 0);

    // Process the selective address list if reporting is enabled.
    if MESH_NODE_REPORT_ENABLE.get() && data.len() > 1 {
        for &addr in &data[1..] {
            if MESH_NODE_MAX.get() != 0 {
                mesh_node_st.iter_mut().enumerate().for_each(|(i, v)| {
                    if addr == v.val.dev_adr {
                        mesh_node_mask[i >> 5] |= 1 << (i & 0x1f);
                    }
                });
            }
        }
    }
}

/// Copy up to `len` changed node records into `params` and clear their bits.
///
/// Returns how many records were written. A disabled report writes nothing (and
/// leaves `params` untouched); an enabled one zeroes the first
/// `len * MESH_NODE_ST_VAL_LEN` bytes and fills the leading slots. `sn` is
/// forced to 0 for an offline node. Records left over stay pending for the next
/// call.
pub fn report_status(params: &mut [u8], len: usize) -> usize {
    if !MESH_NODE_REPORT_ENABLE.get() {
        return 0;
    }

    params[..MESH_NODE_ST_VAL_LEN * len].fill(0);

    let mut mask = MESH_NODE_MASK.lock();
    let nodes = MESH_NODE_ST.lock();

    let mut written = 0;
    for (idx, node) in nodes.iter().enumerate() {
        if written == len {
            break;
        }
        let word = idx >> 5;
        let bit = 1u32 << (idx & 0x1f);
        if mask[word] & bit == 0 {
            continue;
        }
        mask[word] &= !bit;

        let slot = &mut params[written * MESH_NODE_ST_VAL_LEN..][..MESH_NODE_ST_VAL_LEN];
        slot.copy_from_slice(&node_val_bytes(&node.val));
        if !is_online(node) {
            slot[1] = 0;
        }
        written += 1;
    }
    written
}

/// Rebuild the node table for a freshly resolved device address.
///
/// Every slot is cleared and index 0 registered as this device, online, with the
/// current sequence number. The status parameters the product last published
/// are carried across the rebuild, so a node keeps advertising its on/off state
/// instead of a zeroed one. `MESH_NODE_MAX` collapses to 1: only self is known.
pub fn init_table() {
    let mut mesh_node_st = MESH_NODE_ST.lock();

    let self_par = mesh_node_st[0].val.par;
    mesh_node_st.fill(EMPTY_NODE);

    mesh_node_st[0].val.dev_adr = device_address() as u8;
    mesh_node_st[0].val.sn = DEVICE_NODE_SN.get();
    mesh_node_st[0].val.par = self_par;
    // Self starts online (miss >= 1) and is never swept (sweep starts at index 1).
    mesh_node_st[0].miss = 1;
    MESH_NODE_MAX.set(1);
}

/// Republish this device's status after a table rebuild.
///
/// Equivalent to [`update_local_status`] with the parameters the table already
/// holds: the self record is marked online, its change bit is set and one UART
/// self observation is emitted. The platform calls it after rebuilding the table
/// for a new identity, so the host learns self is still alive without the
/// product reading or republishing anything.
pub fn republish_self() {
    let par = {
        let st = MESH_NODE_ST.lock();
        st[0].val.par
    };
    update_local_status(par);
}

/// Replace this device's advertised status parameters.
///
/// The two bytes are the node's advertised mesh status record. The platform
/// carries them verbatim to the BLE node report and the host observation frames;
/// the UART host is shown `par[0] != 0` as the node's on/off bit
/// (`UartMsg::NodeStatus`). The local record is marked online, its change bit is
/// set, and — when host observations are enabled — one UART observation is
/// emitted so the host sees the device's own state change.
///
/// # Contract
///
/// - **Owner**: platform port; the product publishes its two status bytes through it.
/// - **Context**: task, main task or interrupt (critical-section locks only); `runtime::start`
///   also calls it with the initial status.
/// - **Blocking**: never.
/// - **Allocation**: no heap; `par` is copied into the node table's self record; at most one
///   UART observation frame is queued.
/// - **Errors**: none returned: the UART observation is skipped while host observations are off
///   and dropped (counted) when the 12-slot UART TX channel is full.
/// - **Mutates**: the self record (`par`, online) and its report-mask bit; the RF status
///   advertisement carries the bytes from the next status broadcast.
pub fn update_local_status(par: [u8; MESH_NODE_ST_PAR_LEN]) {
    let val;
    {
        let mut mesh_node_st = MESH_NODE_ST.lock();

        mesh_node_st[0].val.par = par;
        mesh_node_st[0].miss = 1;

        // Mark this device for status change reporting (bit 0 = this device).
        MESH_NODE_MASK.lock()[0] |= 1;

        val = mesh_node_st[0].val;
    }

    // Send UART status for our own device (after releasing the table lock).
    observations::send_node_changes(&[(val.dev_adr, 1, u8::from(val.par[0] != 0))]);
}

/// Restore the node table, report mask, rate limits and report flags to their
/// power-on state.
///
/// Host tests only: the process-wide table outlives every test, so a node left
/// behind by an earlier test must be cleared first.
#[cfg(not(target_os = "none"))]
#[doc(hidden)]
pub fn reset_for_test() {
    MESH_NODE_ST.lock().fill(EMPTY_NODE);
    MESH_NODE_MASK.lock().fill(0);
    MESH_NODE_MAX.set(0);
    MESH_NODE_REPORT_ENABLE.set(false);
    DEVICE_NODE_SN.set(1);
    ADV_CURSOR.store(1, Ordering::Relaxed);
    ADV_ST_SN.store(0, Ordering::Relaxed);
    LAST_STATUS_TIME.store(0, Ordering::Relaxed);
    TICK_BRIDGE_REPORT.store(0, Ordering::Relaxed);
    *LAST_SWEEP.lock() = Instant::from_ticks(0);
}

/// Snapshot the selective-report bitmask.
#[cfg(not(target_os = "none"))]
#[doc(hidden)]
pub fn report_mask_for_test() -> [u32; MESH_NODE_MASK_LEN] {
    *MESH_NODE_MASK.lock()
}

/// This device's advertised status parameters (table index 0).
#[cfg(not(target_os = "none"))]
#[doc(hidden)]
pub fn local_par_for_test() -> [u8; MESH_NODE_ST_PAR_LEN] {
    MESH_NODE_ST.lock()[0].val.par
}

/// Overwrite this device's advertised status parameters (table index 0).
#[cfg(not(target_os = "none"))]
#[doc(hidden)]
pub fn set_local_par_for_test(par: [u8; MESH_NODE_ST_PAR_LEN]) {
    MESH_NODE_ST.lock()[0].val.par = par;
}

/// This device's liveness counter (table index 0).
#[cfg(not(target_os = "none"))]
#[doc(hidden)]
pub fn local_miss_for_test() -> u8 {
    MESH_NODE_ST.lock()[0].miss
}

/// Overwrite this device's mesh address (table index 0).
///
/// The table stores the one-byte wire address, so the setter takes it directly
/// rather than truncating a wider value.
#[cfg(not(target_os = "none"))]
#[doc(hidden)]
pub fn set_local_dev_adr_for_test(dev_adr: u8) {
    MESH_NODE_ST.lock()[0].val.dev_adr = dev_adr;
}

#[cfg(test)]
mod tests;
