//! The legacy mesh administration codec.
//!
//! The mesh wire protocol predates the platform split, so administration
//! commands arrive in the same command frame as a product's own opcodes. This
//! module decodes the administration set into a typed [`AdminCommand`] and
//! answers the legacy query opcodes, so the composition root keeps one decision
//! point and a product never sees an administrative payload.
//!
//! Nothing here has an effect: no flash, no mesh node table, no radio and no
//! indication. Executing a decoded command stays with the caller, which owns
//! the node table and the pairing state.

mod response;
#[cfg(test)]
mod tests;

pub use response::build_admin_response;

/// The legacy opcode table.
///
/// `sdk/check_layering.py` keeps concrete product/opcode identifiers out of
/// this crate, so the wire values are repeated here instead of naming the
/// `mesh_protocol::mesh_types` constants. The unit tests pin every one of them
/// back to that module, so a protocol change fails the build rather than
/// drifting silently.
const CMD_MESH_PAIR: u8 = 0x09;
const CMD_CONFIG_GROUP: u8 = 0x17;
const CMD_CONFIG_DEV_ADDR: u8 = 0x20;
const CMD_KICK_OUT: u8 = 0x23;
const CMD_SET_MAC_ADDR: u8 = 0x31;

const PARAM_GROUP_ADD: u8 = 0x01;
const PARAM_GROUP_DEL: u8 = 0x00;

const RSP_GROUP1: u8 = 0x14;
const RSP_GROUP2: u8 = 0x15;
const RSP_GROUP3: u8 = 0x16;
const RSP_DEV_ADDR: u8 = 0x21;
const RSP_USER_NOTIFY: u8 = 0x2b;

/// One decoded legacy administration command.
///
/// The variants carry the wire parameters only; the caller performs the effect.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AdminCommand {
    AddGroup(u16),
    RemoveGroup(u16),
    AssignAddress { addr: u16, params: [u8; 16] },
    SetMac([u8; 6]),
    KickOut(u8),
    MeshPair([u8; 10]),
}

/// Decode one legacy administration opcode and its parameters.
///
/// Returns `None` for every opcode this module does not own, including the
/// product light opcodes and the OTA opcodes, so the caller can hand anything
/// else to the product layer untouched. An unknown group sub-parameter is
/// rejected rather than guessed at.
pub fn decode_admin(op: u8, params: &[u8; 16]) -> Option<AdminCommand> {
    match op {
        CMD_CONFIG_GROUP => match params[0] {
            PARAM_GROUP_ADD => Some(AdminCommand::AddGroup(u16::from_le_bytes([
                params[1], params[2],
            ]))),
            PARAM_GROUP_DEL => Some(AdminCommand::RemoveGroup(u16::from_le_bytes([
                params[1], params[2],
            ]))),
            _ => None,
        },
        CMD_CONFIG_DEV_ADDR => Some(AdminCommand::AssignAddress {
            addr: u16::from_le_bytes([params[0], params[1]]),
            params: *params,
        }),
        CMD_SET_MAC_ADDR => {
            let mut mac = [0u8; 6];
            mac.copy_from_slice(&params[0..6]);
            Some(AdminCommand::SetMac(mac))
        }
        CMD_KICK_OUT => Some(AdminCommand::KickOut(params[0])),
        CMD_MESH_PAIR => {
            let mut pair_params = [0u8; 10];
            pair_params.copy_from_slice(&params[0..10]);
            Some(AdminCommand::MeshPair(pair_params))
        }
        _ => None,
    }
}
