//! Mesh node status records, the pairing state machine's states and the packed
//! wire layouts shared by both ends.
//!
//! The byte layouts and discriminants here describe a *record* rather than a
//! command: the status advertisement record, the pairing state the firmware
//! reports back, and the OTA completion state. The envelope values they are
//! built from live in [`crate::platform`]; the deployed Telink opcodes live in
//! [`crate::legacy`].

use bytemuck::{Pod, Zeroable};

use crate::platform::{
    MESH_NODE_MAX_NUM, MESH_NODE_ST_PAR_LEN, MESH_STATUS_RECORDS_PER_PACKET, MESH_STATUS_SWEEP_MS,
    MESH_STATUS_TIMEOUT_SAFETY_FACTOR, MESH_STATUS_TX_CADENCE_MS, ONLINE_STATUS_TIMEOUT,
};

#[derive(Clone, Copy, Debug)]
#[repr(C, packed)]
pub struct MeshNodeStValT {
    pub dev_adr: u8,
    // don't change include type
    pub sn: u8,
    // don't change include type
    pub par: [u8; MESH_NODE_ST_PAR_LEN], //lumen-rsv,
}

// SAFETY: This struct is safe to use with bytemuck because:
// 1. It's #[repr(C, packed)] so it has a stable memory layout
// 2. All fields are u8 which are safe to transmute
// 3. The struct size is fixed and known at compile time
unsafe impl Pod for MeshNodeStValT {}
// SAFETY: (4) audited packed-wire view: all-zero bytes are a valid `MeshNodeStValT`
// (`dev_adr` and `sn` are `u8`, `par` is `[u8; MESH_NODE_ST_PAR_LEN]`), which is all
// `Zeroable` requires.
unsafe impl Zeroable for MeshNodeStValT {}

#[derive(Clone, Copy)]
#[repr(C, packed)]
pub struct MeshNodeStT {
    /// Sweep-age counter: `0` = offline/never seen, `>= 1` = online with age
    /// `miss - 1` status sweeps since the last observation. All-zero init in
    /// `.bss` therefore means offline without an explicit runtime fill.
    pub miss: u8,
    // don't change include type
    pub val: MeshNodeStValT,
}

/// A node is online iff it has a non-zero sweep-age counter (`miss`).
pub fn is_online(node: &MeshNodeStT) -> bool {
    node.miss != 0
}

/// Represents the current state of the BLE pairing process
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum PairState {
    Idle = 0x00,                  // Initial/idle state
    AwaitingRandom = 0x02,        // Waiting for random challenge
    ReceivingMeshName = 0x05,     // Receiving mesh name
    ReceivingMeshPassword = 0x06, // Receiving mesh password
    ReceivingMeshLtk = 0x07,      // Receiving long-term key
    RequestingLtk = 0x09,         // Requesting LTK
    ResetMesh = 0x0A,             // Reset mesh configuration
    DeletePairing = 0x0B,         // Deleting pairing
    RandomConfirmation = 0x0C,    // Random value confirmation
    SessionKeyExchange = 0x0D,    // Session key exchange
    Init = 0x0E,                  // Initialization state
    Completed = 0x0F,             // Pairing process completed
}

impl From<u8> for PairState {
    fn from(value: u8) -> Self {
        match value {
            0x00 => Self::Idle,
            0x02 => Self::AwaitingRandom,
            0x05 => Self::ReceivingMeshName,
            0x06 => Self::ReceivingMeshPassword,
            0x07 => Self::ReceivingMeshLtk,
            0x09 => Self::RequestingLtk,
            0x0A => Self::ResetMesh,
            0x0B => Self::DeletePairing,
            0x0C => Self::RandomConfirmation,
            0x0D => Self::SessionKeyExchange,
            0x0E => Self::Init,
            0x0F => Self::Completed,
            _ => Self::Idle, // Default to Idle for unrecognized states
        }
    }
}

/// Cadence-derived offline deadline in ms for a mesh of `node_count` known
/// nodes (self included), clamped to [`ONLINE_STATUS_TIMEOUT`].
///
/// Every remote record is exposed once per round-robin coverage sweep:
/// `ceil((node_count - 1) / MESH_STATUS_RECORDS_PER_PACKET)` packets at
/// `MESH_STATUS_TX_CADENCE_MS`. A fixed 3 s deadline is crossed by this sweep
/// for relayed nodes at larger `node_count`, so the deadline scales with it.
pub fn mesh_status_timeout_ms(node_count: u32) -> u32 {
    // L1: callers pass MESH_NODE_MAX, bounded by MESH_NODE_MAX_NUM (64). At that
    // bound the product stays far inside u32 (remotes=63, sweeps=13,
    // coverage=3250 ms, scaled deadline=13000), so no wrapping can occur.
    debug_assert!(
        node_count <= MESH_NODE_MAX_NUM as u32,
        "mesh_status_timeout_ms assumes at most MESH_NODE_MAX_NUM nodes"
    );
    let remotes = node_count.saturating_sub(1);
    let sweeps = remotes.div_ceil(MESH_STATUS_RECORDS_PER_PACKET);
    let coverage_ms = sweeps * MESH_STATUS_TX_CADENCE_MS;
    (coverage_ms * MESH_STATUS_TIMEOUT_SAFETY_FACTOR).max(ONLINE_STATUS_TIMEOUT)
}

/// Offline deadline expressed in [`MESH_STATUS_SWEEP_MS`] sweeps for a mesh of
/// `node_count` nodes, clamped to `1..=254`.
///
/// Derived from [`mesh_status_timeout_ms`] so the two cannot disagree. The cap
/// keeps an online `miss` (which starts at 1 and increments once per sweep)
/// from wrapping before it is reset to 0 on timeout.
pub fn mesh_status_offline_sweeps(node_count: u32) -> u8 {
    let sweeps = mesh_status_timeout_ms(node_count).div_ceil(MESH_STATUS_SWEEP_MS);
    sweeps.clamp(1, 254) as u8
}

#[inline(always)]
pub fn is_unicast_addr(p_addr: &[u8]) -> bool {
    p_addr[1] & 0x80 == 0
}

/// OTA transfer completion state, shared by both ends of the wire.
#[repr(C)]
#[derive(Debug, PartialEq, Eq, Clone, Copy)]
pub enum OtaState {
    Continue = 0,
    // must zero
    Ok = 1,
    Error = 2,
    MasterOtaRebootOnly = 3,
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The completion states cross the wire as these exact discriminants.
    #[test]
    fn ota_state_discriminants_are_pinned() {
        assert_eq!(OtaState::Continue as u8, 0);
        assert_eq!(OtaState::Ok as u8, 1);
        assert_eq!(OtaState::Error as u8, 2);
        assert_eq!(OtaState::MasterOtaRebootOnly as u8, 3);
    }

    /// Tests the is_unicast_addr function.
    ///
    /// This test verifies that is_unicast_addr correctly identifies
    /// unicast vs group BLE addresses based on the MSB of the second byte.
    ///
    /// # Algorithm
    ///
    /// 1. Test unicast addresses (MSB of second byte = 0)
    /// 2. Test group addresses (MSB of second byte = 1)
    /// 3. Test edge cases
    ///
    /// # Notes
    ///
    /// * BLE unicast addresses have the MSB of the second byte clear
    /// * Group addresses have the MSB of the second byte set
    #[test]
    fn test_is_unicast_addr() {
        // Test unicast addresses (second byte MSB = 0)
        assert!(is_unicast_addr(&[0x01, 0x02, 0x03, 0x04, 0x05, 0x06]));
        assert!(is_unicast_addr(&[0xFF, 0x7F, 0x03, 0x04, 0x05, 0x06])); // 0x7F = 01111111
        assert!(is_unicast_addr(&[0x00, 0x00, 0x03, 0x04, 0x05, 0x06]));

        // Test group addresses (second byte MSB = 1)
        assert!(!is_unicast_addr(&[0x01, 0x82, 0x03, 0x04, 0x05, 0x06])); // 0x82 = 10000010
        assert!(!is_unicast_addr(&[0xFF, 0xFF, 0x03, 0x04, 0x05, 0x06])); // 0xFF = 11111111
        assert!(!is_unicast_addr(&[0x00, 0x80, 0x03, 0x04, 0x05, 0x06])); // 0x80 = 10000000

        // Test edge cases
        assert!(is_unicast_addr(&[0x00, 0x7F, 0x00, 0x00, 0x00, 0x00])); // Maximum unicast
        assert!(!is_unicast_addr(&[0x00, 0x80, 0x00, 0x00, 0x00, 0x00])); // Minimum group
    }

    /// Tests the cadence-derived offline deadline, including the documented
    /// examples M=40 -> 8 s and M=64 -> 13 s and the small-mesh floor.
    #[test]
    fn test_mesh_status_timeout_ms_floor_and_scaling() {
        // Small meshes stay on the historical floor.
        assert_eq!(mesh_status_timeout_ms(0), ONLINE_STATUS_TIMEOUT);
        assert_eq!(mesh_status_timeout_ms(1), ONLINE_STATUS_TIMEOUT);
        assert_eq!(mesh_status_timeout_ms(5), ONLINE_STATUS_TIMEOUT);
        // 5 remotes = one full sweep, whose x4 margin is still under the floor.
        assert_eq!(mesh_status_timeout_ms(6), ONLINE_STATUS_TIMEOUT);
        // M=40: ceil(39/5)=8 sweeps -> 8*250*4 = 8000.
        assert_eq!(mesh_status_timeout_ms(40), 8000);
        // M=41: ceil(40/5)=8 sweeps -> 8000.
        assert_eq!(mesh_status_timeout_ms(41), 8000);
        // M=42: ceil(41/5)=9 sweeps -> 9000.
        assert_eq!(mesh_status_timeout_ms(42), 9000);
        // M=64: ceil(63/5)=13 sweeps -> 13000.
        assert_eq!(mesh_status_timeout_ms(64), 13000);
    }

    /// L1: `MESH_NODE_MAX_NUM` is the documented bound the deadline math relies
    /// on; at that bound the sweep product is far inside u32 and yields 13 s.
    #[test]
    fn test_mesh_status_timeout_ms_max_mesh_bound() {
        assert_eq!(MESH_NODE_MAX_NUM, 64, "deadline math assumes <= 64 nodes");
        assert_eq!(mesh_status_timeout_ms(MESH_NODE_MAX_NUM as u32), 13000);
    }

    /// The sweep deadline is the ms deadline rounded up to whole sweeps, so the
    /// two derivations cannot drift apart.
    #[test]
    fn test_mesh_status_offline_sweeps_scaling() {
        assert_eq!(MESH_STATUS_SWEEP_MS, 500);
        // Floor deadline 3000 ms -> 6 sweeps.
        assert_eq!(mesh_status_offline_sweeps(0), 6);
        assert_eq!(mesh_status_offline_sweeps(1), 6);
        assert_eq!(mesh_status_offline_sweeps(6), 6);
        // M=40/41: 8000 ms -> 16 sweeps.
        assert_eq!(mesh_status_offline_sweeps(40), 16);
        assert_eq!(mesh_status_offline_sweeps(41), 16);
        // M=42: 9000 ms -> 18 sweeps.
        assert_eq!(mesh_status_offline_sweeps(42), 18);
        // M=64: 13000 ms -> 26 sweeps.
        assert_eq!(mesh_status_offline_sweeps(64), 26);
        // The cap exists so an online miss (1..=deadline) never wraps to 0.
        assert!(mesh_status_offline_sweeps(MESH_NODE_MAX_NUM as u32) <= 254);
    }
}
