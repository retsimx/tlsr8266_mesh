//! The legacy mesh administration query responses.

use mesh_protocol::legacy::platform::{
    GET_DEV_ADDR, GET_GROUP1, GET_GROUP2, GET_GROUP3, GET_USER_NOTIFY,
};
use mesh_protocol::packet_types::PacketAttValue;
use mesh_protocol::platform::MAX_GROUP_COUNT;

use super::{RSP_DEV_ADDR, RSP_GROUP1, RSP_GROUP2, RSP_GROUP3, RSP_USER_NOTIFY};

/// Build the answer to one of the five legacy administration queries.
///
/// The four query opcodes plus the user-notify query are the mesh protocol's
/// own, so the whole answer is built here from arguments. The response/request
/// prologue is the caller's historical one: destination is the requester,
/// source is this node little-endian, the vendor id sits at `val[1..3]` and
/// `val[3..13]` starts zeroed.
///
/// The vendor id is a parameter for the same reason as the rest: this runs in
/// IRQ state, so the codec must not take a lock or read the radio/config
/// globals. The caller passes the value it already owns.
///
/// Returns `Err(())` **before touching `rsp`** for any other opcode: the status
/// query belongs to the product and the OTA opcodes belong to the OTA seam, and
/// both must still be able to build their answers unchanged.
// The project convention for fallible protocol calls is `Result<_, ()>`: the
// only failure is "this is not an administration query", so a bespoke error
// type would carry no information.
#[allow(clippy::result_unit_err)]
pub fn build_admin_response(
    rsp: &mut PacketAttValue,
    src: &PacketAttValue,
    dev_addr: u16,
    groups: &[u16; MAX_GROUP_COUNT as usize],
    mac_id: [u8; 6],
    vendor_id: u16,
) -> Result<(), ()> {
    if !matches!(
        rsp.val[15],
        GET_GROUP1 | GET_GROUP2 | GET_GROUP3 | GET_DEV_ADDR | GET_USER_NOTIFY
    ) {
        return Err(());
    }

    rsp.dst = src.src;
    rsp.src[0] = (dev_addr & 0xff) as u8;
    rsp.src[1] = ((dev_addr >> 8) & 0xff) as u8;

    rsp.val[3..10 + 3].fill(0);

    rsp.val[1] = (vendor_id & 0xFF) as u8;
    rsp.val[2] = ((vendor_id >> 8) & 0xff) as u8;

    let mut idx = 0;
    match rsp.val[15] {
        GET_GROUP1 => {
            rsp.val[0] = RSP_GROUP1 | 0xc0;
            for i in 0..MAX_GROUP_COUNT as usize {
                rsp.val[i + 3] = 0xFF;
                if groups[i] != 0 {
                    rsp.val[idx + 3] = groups[i] as u8;
                    idx += 1;
                }
            }
        }
        GET_GROUP2 => {
            rsp.val[0] = RSP_GROUP2 | 0xc0;
            for i in 0..MAX_GROUP_COUNT as usize {
                rsp.val[i + 3] = 0xFF;
                if groups[i / 2] != 0 {
                    rsp.val[idx + 3] = if (i % 2) != 0 {
                        (groups[i / 2] >> 8) as u8
                    } else {
                        groups[i / 2] as u8
                    };
                    idx += 1;
                }
            }
        }
        GET_GROUP3 => {
            rsp.val[0] = RSP_GROUP3 | 0xc0;
            for i in 0..MAX_GROUP_COUNT as usize {
                rsp.val[i + 3] = 0xFF;
                if groups[4 + i / 2] != 0 {
                    rsp.val[idx + 3] = if (i % 2) != 0 {
                        (groups[4 + i / 2] >> 8) as u8
                    } else {
                        groups[4 + i / 2] as u8
                    };
                    idx += 1;
                }
            }
        }
        GET_DEV_ADDR => {
            rsp.val[0] = RSP_DEV_ADDR | 0xc0;
            rsp.val[4..10].copy_from_slice(&mac_id);
            return Ok(());
        }
        GET_USER_NOTIFY => {
            /*user can get parameters from APP.
            params[0] is relay times.
            params[1 -- 9] is parameters from APP if haved been set by user.

            dst_unicast == 1 means destination address is unicast address.
            */
            rsp.val[0] = RSP_USER_NOTIFY | 0xc0;
            for i in 0..8 {
                rsp.val[5 + i] = i as u8;
            }
            rsp.val[3] = (dev_addr & 0xFF) as u8;
            rsp.val[4] = ((dev_addr >> 8) & 0xff) as u8;
        }
        _ => {}
    }

    Ok(())
}
