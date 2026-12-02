//! Product-neutral mesh envelope facts the platform composes.
//!
//! These are the platform's contract with the rest of the world — the status
//! record geometry, the advertisement cadence and timeout budget, the address
//! masks and the pairing opcodes — as opposed to the deployed Telink opcodes in
//! [`crate::legacy`]. [`crate::mesh_types`] keeps the packed structs and the
//! pure layout functions that derive from these values.

pub const MESH_NODE_ST_VAL_LEN: usize = 4;
// MIN: 4,   MAX: 10
pub const MESH_NODE_ST_PAR_LEN: usize = MESH_NODE_ST_VAL_LEN - 2;

/// Size of the status value region in one status advertisement packet.
///
/// `mesh_node_adv_status` fills `MESH_STATUS_VALUE_LEN` bytes and
/// `rf_link_rc_data` decodes exactly the same span, so this is the single
/// source of truth for the per-packet record capacity.
pub const MESH_STATUS_VALUE_LEN: usize = 24;

/// Configured status advertisement interval in ms.
///
/// The nominal period between status broadcasts. The liveness deadline derives
/// from [`MESH_STATUS_TX_CADENCE_MS`] instead, because the measured mean is
/// longer than this configured value.
pub const SEND_MESH_STATUS_INTERVAL_MS: u32 = 200;

/// Effective measured status advertisement period in ms.
///
/// The configured interval is `SEND_MESH_STATUS_INTERVAL_MS` (200 ms) but the
/// measured mean is ~226 ms and the worst case ~277 ms, so the deadline derives
/// from this conservative round-up rather than the optimistic nominal value.
pub const MESH_STATUS_TX_CADENCE_MS: u32 = 250;

/// Loss/jitter safety margin applied to the coverage period.
///
/// This is deliberately *not* a hop-count multiplier: a relayed record is
/// refreshed once per coverage sweep, so the margin absorbs packet loss and
/// jitter (one successful window plus three missed windows).
pub const MESH_STATUS_TIMEOUT_SAFETY_FACTOR: u32 = 4;

/// Remote node records carried per status advertisement packet.
///
/// A status value region holds `MESH_STATUS_VALUE_LEN / MESH_NODE_ST_VAL_LEN`
/// records and the first is always this device, leaving 5 remote records. The
/// `const _` assertion in `mesh_management` fails the build if this drifts from
/// the wire capacity used by `mesh_node_adv_status`/`rf_link_rc_data`.
pub const MESH_STATUS_RECORDS_PER_PACKET: u32 = 5;

/// Status sweep cadence in ms: `mesh_node_flush_status` runs at most this often.
///
/// Each run advances every online remote's `miss` counter by one, so a node's
/// age in sweeps is `miss - 1` and the offline deadline in sweeps is the
/// deadline in ms divided by this cadence.
pub const MESH_STATUS_SWEEP_MS: u32 = 500;

pub const ONLINE_STATUS_TIMEOUT: u32 = 3000;

/// Compensation, in ms, trimmed from the connected-bridge status cadence.
///
/// The bridge path broadcasts once per listen-interval sweep minus this margin,
/// which reproduces the deployed ~317 ms cadence rather than the configured
/// [`SEND_MESH_STATUS_INTERVAL_MS`].
pub const ONLINE_STATUS_COMP: u32 = 3;

/// Status-read busy timeout in system ticks.
pub const SLAVE_READ_STATUS_BUSY_TIMEOUT: u32 = 25000;

pub const MAX_GROUP_COUNT: u8 = 8;

pub const DEVICE_ADDR_MASK_DEFAULT: u16 = 0x7FFF;

pub const MESH_NODE_MAX_NUM: usize = 64;
pub const MESH_NODE_MASK_LEN: usize = (MESH_NODE_MAX_NUM + 31) >> 5;

/// Boot flag word written into the new-firmware header.
pub const START_UP_FLAG: u32 = 0x544c4e4b;

// Pairing Opcodes - Used in pair_write to identify the command type
pub const PAIR_OP_EXCHANGE_RANDOM: u8 = 0x01; // Exchange random challenge
pub const PAIR_OP_SET_MESH_NAME: u8 = 0x04; // Set mesh network name
pub const PAIR_OP_SET_MESH_PASSWORD: u8 = 0x05; // Set mesh network password
pub const PAIR_OP_SET_MESH_LTK: u8 = 0x06; // Set long-term key
pub const PAIR_OP_GET_MESH_LTK: u8 = 0x08; // Request long-term key
pub const PAIR_OP_RESET_MESH: u8 = 0x0A; // Reset mesh configuration
pub const PAIR_OP_VERIFY_CREDENTIALS: u8 = 0x0C; // Verify credentials
pub const PAIR_OP_DELETE_PAIRING: u8 = 0x0E; // Delete pairing information

#[cfg(test)]
mod tests {
    use super::*;

    /// The three facts F-14 (#125) moved out of `tlsr8266-radio::types` keep
    /// their values: the platform's status rate limit, bridge compensation and
    /// status-read timeout depend on them exactly as the deployed firmware did.
    #[test]
    fn test_moved_status_constants_keep_their_values() {
        assert_eq!(SEND_MESH_STATUS_INTERVAL_MS, 200);
        assert_eq!(ONLINE_STATUS_COMP, 3);
        assert_eq!(SLAVE_READ_STATUS_BUSY_TIMEOUT, 25000);
    }
}
