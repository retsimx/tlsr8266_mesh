use super::*;
use mesh_protocol::legacy::light::{
    LGT_CMD_LIGHT_GRP_RSP1, LGT_CMD_LIGHT_GRP_RSP2, LGT_CMD_LIGHT_GRP_RSP3, LGT_CMD_LIGHT_ONOFF,
    LGT_CMD_SET_LIGHT, LIGHT_ADD_GRP_PARAM, LIGHT_DEL_GRP_PARAM,
};
use mesh_protocol::legacy::platform::{
    CMD_END_OTA, CMD_OTA_DATA, CMD_START_OTA, GET_DEV_ADDR, GET_GROUP1, GET_GROUP2, GET_GROUP3,
    GET_USER_NOTIFY, LGT_CMD_CONFIG_DEV_ADDR, LGT_CMD_DEV_ADDR_RSP, LGT_CMD_END_OTA_REQ,
    LGT_CMD_KICK_OUT, LGT_CMD_LIGHT_CONFIG_GRP, LGT_CMD_MESH_PAIR, LGT_CMD_OTA_DATA_REQ,
    LGT_CMD_SET_MAC_ADDR, LGT_CMD_START_OTA_REQ, LGT_CMD_USER_NOTIFY_RSP,
};
use mesh_protocol::packet_types::PacketAttValue;
use mesh_protocol::platform::MAX_GROUP_COUNT;

/// A vendor id that is not this project's default, so a builder that ignored
/// the argument and read a compile-time constant would fail the pin below.
const TEST_VENDOR_ID: u16 = 0xBEEF;

/// The four response fields, so a "nothing changed" check does not need
/// `PacketAttValue` to implement `PartialEq`/`Debug`.
type ResponseSnapshot = ([u8; 3], [u8; 2], [u8; 2], [u8; 23]);

fn snapshot(response: &PacketAttValue) -> ResponseSnapshot {
    (response.sno, response.src, response.dst, response.val)
}

/// Every query answer carries the caller's vendor id verbatim at `val[1..3]`.
fn assert_vendor_id(response: &PacketAttValue) {
    assert_eq!(
        response.val[1..3],
        [0xEF, 0xBE],
        "vendor id sits at val[1..3], little-endian"
    );
}

/// A request/response pair with the field values the response builder reads.
fn packet_pair(opcode: u8) -> (PacketAttValue, PacketAttValue) {
    let request = PacketAttValue {
        sno: [0x01, 0x02, 0x03],
        src: [0x56, 0x78],
        dst: [0x1F, 0x00],
        val: [0; 23],
    };
    let mut response = PacketAttValue {
        sno: [0; 3],
        src: [0x03, 0x04],
        dst: [0x01, 0x02],
        val: [0; 23],
    };
    response.val[15] = opcode;
    (request, response)
}

const NO_GROUPS: [u16; MAX_GROUP_COUNT as usize] = [0; MAX_GROUP_COUNT as usize];

// --- opcode table ---

/// Every production value is the protocol's value: this is what makes the
/// repeated literals safe.
#[test]
fn opcode_table_matches_the_protocol_contract() {
    assert_eq!(CMD_MESH_PAIR, LGT_CMD_MESH_PAIR);
    assert_eq!(CMD_CONFIG_GROUP, LGT_CMD_LIGHT_CONFIG_GRP);
    assert_eq!(CMD_CONFIG_DEV_ADDR, LGT_CMD_CONFIG_DEV_ADDR);
    assert_eq!(CMD_KICK_OUT, LGT_CMD_KICK_OUT);
    assert_eq!(CMD_SET_MAC_ADDR, LGT_CMD_SET_MAC_ADDR);
    assert_eq!(PARAM_GROUP_ADD, LIGHT_ADD_GRP_PARAM);
    assert_eq!(PARAM_GROUP_DEL, LIGHT_DEL_GRP_PARAM);
    assert_eq!(RSP_GROUP1, LGT_CMD_LIGHT_GRP_RSP1);
    assert_eq!(RSP_GROUP2, LGT_CMD_LIGHT_GRP_RSP2);
    assert_eq!(RSP_GROUP3, LGT_CMD_LIGHT_GRP_RSP3);
    assert_eq!(RSP_DEV_ADDR, LGT_CMD_DEV_ADDR_RSP);
    assert_eq!(RSP_USER_NOTIFY, LGT_CMD_USER_NOTIFY_RSP);
}

// --- decode_admin ---

#[test]
fn test_decode_admin_adds_and_removes_a_group() {
    let mut params = [0u8; 16];
    params[0] = LIGHT_ADD_GRP_PARAM;
    params[1] = 0x34;
    params[2] = 0x12;

    assert_eq!(
        decode_admin(LGT_CMD_LIGHT_CONFIG_GRP, &params),
        Some(AdminCommand::AddGroup(0x1234)),
        "the group id is little-endian"
    );

    params[0] = LIGHT_DEL_GRP_PARAM;
    assert_eq!(
        decode_admin(LGT_CMD_LIGHT_CONFIG_GRP, &params),
        Some(AdminCommand::RemoveGroup(0x1234))
    );
}

#[test]
fn test_decode_admin_rejects_an_unknown_group_parameter() {
    let mut params = [0u8; 16];
    params[0] = 0x7f;
    params[1] = 0x34;
    params[2] = 0x12;

    assert_eq!(
        decode_admin(LGT_CMD_LIGHT_CONFIG_GRP, &params),
        None,
        "an unknown group action is ignored, not guessed"
    );
}

#[test]
fn test_decode_admin_assigns_a_device_address() {
    let params = [0x78, 0x56, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0];

    assert_eq!(
        decode_admin(LGT_CMD_CONFIG_DEV_ADDR, &params),
        Some(AdminCommand::AssignAddress {
            addr: 0x5678,
            params,
        }),
        "the device address is little-endian and the caller re-checks the block"
    );
}

#[test]
fn test_decode_admin_sets_the_mac() {
    let params = [
        0x11, 0x66, 0x22, 0x33, 0x44, 0x55, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    ];

    assert_eq!(
        decode_admin(LGT_CMD_SET_MAC_ADDR, &params),
        Some(AdminCommand::SetMac([0x11, 0x66, 0x22, 0x33, 0x44, 0x55]))
    );
}

#[test]
fn test_decode_admin_passes_the_kick_out_reason_through() {
    // Every wire reason is passed through unchanged: the policy lives with
    // the caller, not here.
    for reason in 0u8..3 {
        assert_eq!(
            decode_admin(LGT_CMD_KICK_OUT, &[reason; 16]),
            Some(AdminCommand::KickOut(reason))
        );
    }
}

#[test]
fn test_decode_admin_decodes_mesh_pair() {
    let params = [
        0x01, 0x0A, 0x02, 0x0B, 0x03, 0x0C, 0x04, 0x0D, 0x05, 0x0E, 0, 0, 0, 0, 0, 0,
    ];

    assert_eq!(
        decode_admin(LGT_CMD_MESH_PAIR, &params),
        Some(AdminCommand::MeshPair([
            0x01, 0x0A, 0x02, 0x0B, 0x03, 0x0C, 0x04, 0x0D, 0x05, 0x0E
        ])),
        "the pair block is the first ten parameters"
    );
}

#[test]
fn test_decode_admin_rejects_light_and_ota_opcodes() {
    // The product light opcodes and the OTA request opcodes belong to other
    // layers; none of them may decode as an administration command.
    for op in [
        LGT_CMD_LIGHT_ONOFF,
        LGT_CMD_SET_LIGHT,
        LGT_CMD_START_OTA_REQ,
        LGT_CMD_OTA_DATA_REQ,
        LGT_CMD_END_OTA_REQ,
    ] {
        assert_eq!(decode_admin(op, &[0x01; 16]), None, "opcode {op:#04x}");
    }
}

/// The OTA response-type codes are a different space from a request opcode,
/// but two of them are numerically indistinguishable: `CMD_OTA_DATA` is 9,
/// which is the pairing opcode, so the pairing command must win. Production
/// never feeds a response type to this decoder.
#[test]
fn test_decode_admin_prefers_mesh_pair_over_the_ota_data_response_type() {
    assert_eq!(CMD_START_OTA, 8);
    assert_eq!(CMD_END_OTA, 10);
    assert_eq!(CMD_OTA_DATA, LGT_CMD_MESH_PAIR);
    assert_eq!(
        decode_admin(CMD_START_OTA, &[0; 16]),
        None,
        "no administration command uses 8"
    );
    assert_eq!(
        decode_admin(CMD_END_OTA, &[0; 16]),
        None,
        "no administration command uses 10"
    );
    assert!(
        matches!(
            decode_admin(CMD_OTA_DATA, &[0; 16]),
            Some(AdminCommand::MeshPair(_))
        ),
        "9 is the pairing opcode in the request space"
    );
}

#[test]
fn test_decode_admin_rejects_an_unknown_opcode() {
    assert_eq!(decode_admin(0xFF, &[0; 16]), None);
}

// --- build_admin_response ---

#[test]
fn test_build_admin_response_prologue() {
    let (request, mut response) = packet_pair(GET_DEV_ADDR);
    let mac_id = [0x11, 0x22, 0x33, 0x44, 0x55, 0x66];

    let result = build_admin_response(
        &mut response,
        &request,
        0x1234,
        &NO_GROUPS,
        mac_id,
        TEST_VENDOR_ID,
    );

    assert!(result.is_ok(), "GET_DEV_ADDR is an administration query");
    assert_eq!(response.dst, request.src, "destination is the requester");
    assert_eq!(response.src, [0x34, 0x12], "source is this node, LE");
    assert_vendor_id(&response);
    assert_eq!(response.val[3], 0, "val[3] stays zeroed by the prologue");
    assert_eq!(
        &response.val[10..13],
        &[0, 0, 0],
        "the prologue leaves the trailing parameters zeroed"
    );
}

#[test]
fn test_build_admin_response_get_group1() {
    let (request, mut response) = packet_pair(GET_GROUP1);
    let mut groups = NO_GROUPS;
    groups[0] = 0x11;
    groups[1] = 0x22;
    groups[2] = 0x33;

    let result = build_admin_response(
        &mut response,
        &request,
        0x1234,
        &groups,
        [0; 6],
        TEST_VENDOR_ID,
    );

    assert!(result.is_ok());
    assert_eq!(response.val[0], LGT_CMD_LIGHT_GRP_RSP1 | 0xc0);
    assert_vendor_id(&response);
    assert_eq!(response.val[3], 0x11, "first group address");
    assert_eq!(response.val[4], 0x22, "second group address");
    assert_eq!(response.val[5], 0x33, "third group address");
    // The remaining slots keep the "no such group" marker.
    assert_eq!(&response.val[6..11], &[0xFF; 5]);
}

#[test]
fn test_build_admin_response_get_group2() {
    let (request, mut response) = packet_pair(GET_GROUP2);
    let mut groups = NO_GROUPS;
    groups[0] = 0xAABB;
    groups[1] = 0xCCDD;

    let result = build_admin_response(
        &mut response,
        &request,
        0x1234,
        &groups,
        [0; 6],
        TEST_VENDOR_ID,
    );

    assert!(result.is_ok());
    assert_eq!(response.val[0], LGT_CMD_LIGHT_GRP_RSP2 | 0xc0);
    assert_vendor_id(&response);
    assert_eq!(response.val[3], 0xBB, "first group low byte");
    assert_eq!(response.val[4], 0xAA, "first group high byte");
    assert_eq!(response.val[5], 0xDD, "second group low byte");
    assert_eq!(response.val[6], 0xCC, "second group high byte");
}

#[test]
fn test_build_admin_response_get_group3() {
    let (request, mut response) = packet_pair(GET_GROUP3);
    let mut groups = NO_GROUPS;
    groups[4] = 0x1122;
    groups[5] = 0x3344;

    let result = build_admin_response(
        &mut response,
        &request,
        0x1234,
        &groups,
        [0; 6],
        TEST_VENDOR_ID,
    );

    assert!(result.is_ok());
    assert_eq!(response.val[0], LGT_CMD_LIGHT_GRP_RSP3 | 0xc0);
    assert_vendor_id(&response);
    assert_eq!(response.val[3], 0x22, "fifth group low byte");
    assert_eq!(response.val[4], 0x11, "fifth group high byte");
    assert_eq!(response.val[5], 0x44, "sixth group low byte");
    assert_eq!(response.val[6], 0x33, "sixth group high byte");
}

#[test]
fn test_build_admin_response_get_dev_addr() {
    let (request, mut response) = packet_pair(GET_DEV_ADDR);
    let mac_id = [0x11, 0x22, 0x33, 0x44, 0x55, 0x66];

    let result = build_admin_response(
        &mut response,
        &request,
        0x1234,
        &NO_GROUPS,
        mac_id,
        TEST_VENDOR_ID,
    );

    assert!(result.is_ok());
    assert_eq!(response.val[0], LGT_CMD_DEV_ADDR_RSP | 0xc0);
    assert_vendor_id(&response);
    assert_eq!(
        &response.val[4..10],
        &mac_id,
        "the device MAC lands at val[4..10]"
    );
    assert_eq!(&response.val[3..4], &[0], "val[3] stays zeroed");
}

#[test]
fn test_build_admin_response_get_user_notify() {
    let (request, mut response) = packet_pair(GET_USER_NOTIFY);

    let result = build_admin_response(
        &mut response,
        &request,
        0xABCD,
        &NO_GROUPS,
        [0; 6],
        TEST_VENDOR_ID,
    );

    assert!(result.is_ok());
    assert_eq!(response.val[0], LGT_CMD_USER_NOTIFY_RSP | 0xc0);
    assert_vendor_id(&response);
    assert_eq!(response.val[3], 0xCD, "device address low byte");
    assert_eq!(response.val[4], 0xAB, "device address high byte");
    for i in 0..8 {
        assert_eq!(response.val[5 + i], i as u8, "user parameters are 0..8");
    }
}

#[test]
fn test_build_admin_response_rejects_unknown_opcode_without_mutating() {
    let (request, mut response) = packet_pair(0xFF);
    let before = snapshot(&response);

    let result = build_admin_response(
        &mut response,
        &request,
        0x1234,
        &NO_GROUPS,
        [0x11; 6],
        TEST_VENDOR_ID,
    );

    assert!(result.is_err(), "an unknown opcode is not a query");
    assert_eq!(
        snapshot(&response),
        before,
        "the response must be untouched when the opcode is rejected"
    );
}

#[test]
fn test_build_admin_response_leaves_status_and_ota_opcodes_alone() {
    use mesh_protocol::legacy::platform::GET_STATUS;
    // The status query belongs to the product and the three OTA opcodes to
    // the OTA seam: the builder must refuse them without touching the
    // response, or their arms cannot run.
    for opcode in [GET_STATUS, CMD_START_OTA, CMD_OTA_DATA, CMD_END_OTA] {
        let (request, mut response) = packet_pair(opcode);
        let before = snapshot(&response);
        assert!(
            build_admin_response(
                &mut response,
                &request,
                0x1234,
                &NO_GROUPS,
                [0; 6],
                TEST_VENDOR_ID
            )
            .is_err(),
            "opcode {opcode:#04x} must not be built here"
        );
        assert_eq!(
            snapshot(&response),
            before,
            "opcode {opcode:#04x} must not mutate"
        );
    }
}
