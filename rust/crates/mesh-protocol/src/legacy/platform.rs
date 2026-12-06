//! Deployed Telink opcodes the platform answers.
//!
//! Pairing, administration, the OTA handshake and link-level reports share the
//! `11xxxxxxzzzzzzzzzzzzzzzz` command space with the lamp's own opcodes, but
//! their effects belong to the platform. The lamp-only opcodes live in
//! [`crate::legacy::light`].

// --- Pairing --------------------------------------------------------------

//app use
pub const PAR_READ_MESH_PAIR_CONFIRM: u8 = 0x0a;

//internal use
pub const LGT_CMD_MESH_PAIR: u8 = 0x09;
pub const LGT_CMD_MESH_CMD_NOTIFY: u8 = 0x0a;
pub const CMD_NOTIFY_MESH_PAIR_END: u8 = 0x00;

pub const LGT_CMD_SET_MESH_INFO: u8 = 0xc5;
pub const LGT_CMD_DEL_PAIR: u8 = 0xc7;
pub const LGT_CMD_MESH_PAIR_TIMEOUT: u8 = 0xcf;

// --- Administration -------------------------------------------------------

pub const LGT_CMD_LIGHT_CONFIG_GRP: u8 = 0x17;
//add or del group
pub const LGT_CMD_CONFIG_DEV_ADDR: u8 = 0x20;
//add device address
pub const DEV_ADDR_PAR_WITH_MAC: u8 = 0x01;
pub const LGT_CMD_SET_DEV_ADDR: u8 = 0xc6;
pub const LGT_CMD_DEV_ADDR_RSP: u8 = 0x21;
//rsp
pub const LGT_CMD_KICK_OUT: u8 = 0x23;

pub const LGT_CMD_USER_NOTIFY_REQ: u8 = 0x2a;
pub const LGT_CMD_USER_NOTIFY_RSP: u8 = 0x2b;

pub const LGT_CMD_SET_MAC_ADDR: u8 = 0x31;

pub const GET_STATUS: u8 = 0;
pub const GET_GROUP1: u8 = 1;
// return 8 GROUP_ADDRESS(low 1byte)
pub const GET_GROUP2: u8 = 2;
// return front 4 GROUP_ADDRESS
pub const GET_GROUP3: u8 = 3;
// return behind 4 GROUP_ADDRESS
pub const GET_DEV_ADDR: u8 = 4;
// return device address
pub const GET_USER_NOTIFY: u8 = 7;
// return user notify info

// --- OTA ------------------------------------------------------------------

pub const CMD_START_OTA: u8 = 8;
pub const CMD_OTA_DATA: u8 = 9;
pub const CMD_END_OTA: u8 = 10;

/// Default mesh-OTA supervision timeout, in seconds.
pub const RF_SLAVE_OTA_TIMEOUT_DEFAULT_SECONDS: u16 = 30;

// OTA opcodes; `LGT_CMD_*` shares the `11xxxxxxzzzzzzzzzzzzzzzz` command space
// with the light commands. The `_REQ`/`_RSP` pairs are contiguous by design.
pub const LGT_CMD_START_OTA_REQ: u8 = 0x24;
pub const LGT_CMD_START_OTA_RSP: u8 = 0x25;
pub const LGT_CMD_OTA_DATA_REQ: u8 = 0x26;
pub const LGT_CMD_OTA_DATA_RSP: u8 = 0x27;
pub const LGT_CMD_END_OTA_REQ: u8 = 0x28;
pub const LGT_CMD_END_OTA_RSP: u8 = 0x29;

// The OTA response opcodes are also exported under their `OTA_CMD_*` names.
// They are kept as aliases of the `LGT_CMD_*` values rather than duplicated
// literals so there is still exactly one wire contract.
pub const OTA_CMD_START_RSP: u8 = LGT_CMD_START_OTA_RSP;
pub const OTA_CMD_DATA_RSP: u8 = LGT_CMD_OTA_DATA_RSP;
pub const OTA_CMD_END_RSP: u8 = LGT_CMD_END_OTA_RSP;

// --- Link-level reports ---------------------------------------------------

// op cmd 11xxxxxxzzzzzzzzzzzzzzzz z's=VENDOR_ID  xxxxxx=LGT_CMD_
pub const LGT_CMD_NOTIFY_MESH: u8 = 0x02;
pub const LGT_POWER_ON: u8 = 0x32;
pub const LGT_PANIC_MSG: u8 = 0x34;

// --- Reserved namespace ---------------------------------------------------

/// Mesh operations the platform owns. `Product::on_mesh` never receives one,
/// and `mesh::send` (#148) refuses one.
///
/// # Contract
///
/// - **Owner**: platform (a wire contract published by `mesh-protocol`); products read it.
/// - **Context**: compile time; any context may read it.
/// - **Blocking**: n/a — const data.
/// - **Allocation**: none; a const array.
/// - **Errors**: n/a — `mesh::send` refuses these ops and a `MeshResponse` using one sends
///   nothing.
/// - **Mutates**: n/a — changing it moves the product/platform opcode boundary.
pub const RESERVED_MESH_OPS: [u8; 24] = [
    0x00, // malformed bridge command area (the bridge maps a non-3-byte form to op 0)
    // and the re-pair confirm broadcast (`repair/fsm.rs` `PairSetMeshTxDone`
    // sends op 0, self-delivered; the router's reserved-op gate stops it, so
    // `on_mesh` never sees it)
    0x02, // mesh notify
    0x09, // mesh re-pair
    0x0a, // mesh command notify
    0x14, 0x15, 0x16, // group query responses 1..3
    0x17, // group add/remove
    0x1d, // group query
    0x20, // device address assign
    0x21, // device address response
    0x23, // kick-out
    0x24, 0x25, 0x26, 0x27, 0x28, 0x29, // mesh OTA start/data/end request and response
    0x2a, 0x2b, // user-notify request and response
    0x31, // set MAC
    0x32, // power-on report
    0x34, // panic report
    0x35, // acknowledgement
];

/// Whether `op` belongs to the platform rather than the product.
///
/// `slice::contains` is not `const`-callable, so the scan is a plain loop over
/// [`RESERVED_MESH_OPS`].
///
/// # Contract
///
/// - **Owner**: platform (`mesh-protocol`); the router, `mesh::send` and the reply builder use
///   it, and a product may.
/// - **Context**: compile time (`const fn`) or any run-time context.
/// - **Blocking**: never; a bounded scan of 24 entries.
/// - **Allocation**: none.
/// - **Errors**: n/a — returns a `bool`.
/// - **Mutates**: nothing.
pub const fn is_reserved_mesh_op(op: u8) -> bool {
    let mut index = 0;
    while index < RESERVED_MESH_OPS.len() {
        if RESERVED_MESH_OPS[index] == op {
            return true;
        }
        index += 1;
    }
    false
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::platform::START_UP_FLAG;

    /// The boot flag and supervision timeout are shared with the host tooling
    /// and the new-firmware header, so their values are part of the contract.
    #[test]
    fn ota_wire_constants_are_pinned() {
        assert_eq!(START_UP_FLAG, 0x544c4e4b);
        assert_eq!(RF_SLAVE_OTA_TIMEOUT_DEFAULT_SECONDS, 30);
    }

    /// Six contiguous opcodes: start, data and end each with a request and a
    /// response.
    #[test]
    fn ota_opcodes_are_pinned() {
        assert_eq!(LGT_CMD_START_OTA_REQ, 0x24);
        assert_eq!(LGT_CMD_START_OTA_RSP, 0x25);
        assert_eq!(LGT_CMD_OTA_DATA_REQ, 0x26);
        assert_eq!(LGT_CMD_OTA_DATA_RSP, 0x27);
        assert_eq!(LGT_CMD_END_OTA_REQ, 0x28);
        assert_eq!(LGT_CMD_END_OTA_RSP, 0x29);
    }

    /// The `OTA_CMD_*` aliases must track their `LGT_CMD_*` originals, and both
    /// must pin the same wire values.
    #[test]
    fn ota_response_aliases_match_legacy_opcodes() {
        assert_eq!(OTA_CMD_START_RSP, LGT_CMD_START_OTA_RSP);
        assert_eq!(OTA_CMD_DATA_RSP, LGT_CMD_OTA_DATA_RSP);
        assert_eq!(OTA_CMD_END_RSP, LGT_CMD_END_OTA_RSP);
        assert_eq!(OTA_CMD_START_RSP, 0x25);
        assert_eq!(OTA_CMD_DATA_RSP, 0x27);
        assert_eq!(OTA_CMD_END_RSP, 0x29);
    }
}
