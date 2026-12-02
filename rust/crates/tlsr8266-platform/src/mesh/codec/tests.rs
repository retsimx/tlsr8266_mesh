//! Host tests for [`super`]: moved verbatim from `codec/mod.rs`.

use super::*;
use mesh_protocol::packet_types::{PacketAttCmd, PacketAttValue};

fn create_test_packet(opcode: u8, sno: [u8; 3], src: u16, dst: u16) -> Packet {
    Packet {
        mesh: MeshPkt {
            head: PacketL2capHead {
                dma_len: 0x1B,
                _type: 2,
                rf_len: 0x19,
                // 10-byte header + 1 command byte + 10 parameter bytes.
                l2cap_len: 0x15,
                chan_id: 4,
            },
            src_tx: 0,
            handle1: 0,
            sno,
            src_adr: src,
            dst_adr: dst,
            op: opcode,
            vendor_id: 0,
            par: [0; 10],
            internal_par1: [0; 5],
            ttl: 0,
            internal_par2: [0; 4],
            no_use: [0; 4],
        },
    }
}

fn reset_codec_state() {
    reset_for_test();
    tlsr8266_radio::reset_radio_state_for_test();
}

/// Every repeated wire value still equals the protocol constant it copies.
#[test]
fn test_legacy_constants_are_pinned_to_the_wire_protocol() {
    use mesh_protocol::legacy::light as wire_light;
    use mesh_protocol::legacy::platform as wire;

    assert_eq!(legacy::CMD_MESH_PAIR, wire::LGT_CMD_MESH_PAIR);
    assert_eq!(legacy::CMD_CONFIG_GROUP, wire::LGT_CMD_LIGHT_CONFIG_GRP);
    assert_eq!(legacy::CMD_CONFIG_DEV_ADDR, wire::LGT_CMD_CONFIG_DEV_ADDR);
    assert_eq!(legacy::CMD_KICK_OUT, wire::LGT_CMD_KICK_OUT);
    assert_eq!(legacy::CMD_SET_MAC_ADDR, wire::LGT_CMD_SET_MAC_ADDR);

    assert_eq!(legacy::CMD_START_OTA_REQ, wire::LGT_CMD_START_OTA_REQ);
    assert_eq!(legacy::RSP_START_OTA, wire::LGT_CMD_START_OTA_RSP);
    assert_eq!(legacy::CMD_OTA_DATA_REQ, wire::LGT_CMD_OTA_DATA_REQ);
    assert_eq!(legacy::RSP_OTA_DATA, wire::LGT_CMD_OTA_DATA_RSP);
    assert_eq!(legacy::CMD_END_OTA_REQ, wire::LGT_CMD_END_OTA_REQ);
    assert_eq!(legacy::RSP_END_OTA, wire::LGT_CMD_END_OTA_RSP);

    assert_eq!(
        legacy::CMD_READ_STATUS,
        wire_light::LGT_CMD_LIGHT_READ_STATUS
    );
    assert_eq!(legacy::RSP_STATUS, wire_light::LGT_CMD_LIGHT_STATUS);
    assert_eq!(legacy::CMD_GROUP_REQ, wire_light::LGT_CMD_LIGHT_GRP_REQ);
    assert_eq!(legacy::CMD_USER_NOTIFY_REQ, wire::LGT_CMD_USER_NOTIFY_REQ);
    assert_eq!(legacy::RSP_USER_NOTIFY, wire::LGT_CMD_USER_NOTIFY_RSP);

    assert_eq!(legacy::RSP_GROUP1, wire_light::LGT_CMD_LIGHT_GRP_RSP1);
    assert_eq!(legacy::RSP_GROUP2, wire_light::LGT_CMD_LIGHT_GRP_RSP2);
    assert_eq!(legacy::RSP_GROUP3, wire_light::LGT_CMD_LIGHT_GRP_RSP3);
    assert_eq!(legacy::RSP_DEV_ADDR, wire::LGT_CMD_DEV_ADDR_RSP);

    assert_eq!(legacy::CMD_ACK, wire_light::LGT_CMD_LIGHT_ACK);
    assert_eq!(legacy::CMD_POWER_ON, wire::LGT_POWER_ON);
    assert_eq!(legacy::CMD_PANIC, wire::LGT_PANIC_MSG);

    assert_eq!(legacy::IND_STATUS, wire::GET_STATUS);
    assert_eq!(legacy::IND_GROUP1, wire::GET_GROUP1);
    assert_eq!(legacy::IND_GROUP2, wire::GET_GROUP2);
    assert_eq!(legacy::IND_GROUP3, wire::GET_GROUP3);
    assert_eq!(legacy::IND_DEV_ADDR, wire::GET_DEV_ADDR);
    assert_eq!(legacy::IND_USER_NOTIFY, wire::GET_USER_NOTIFY);
    assert_eq!(legacy::IND_START_OTA, wire::CMD_START_OTA);
    assert_eq!(legacy::IND_OTA_DATA, wire::CMD_OTA_DATA);
    assert_eq!(legacy::IND_END_OTA, wire::CMD_END_OTA);
}

// --- frame parsing -----------------------------------------------------

/// Single-byte command: 20-byte L2CAP length leaves 9 parameter bytes.
#[test]
fn test_parse_frame_single_byte_op() {
    let packet = Packet {
        att_cmd: PacketAttCmd {
            head: PacketL2capHead {
                dma_len: 0x1A,
                _type: 2,
                rf_len: 0x18,
                l2cap_len: 0x14,
                chan_id: 4,
            },
            opcode: 0x12,
            handle: 0,
            handle1: 0,
            value: PacketAttValue {
                sno: [0x01, 0x02, 0x03],
                src: [0x34, 0x12],
                dst: [0x78, 0x56],
                val: {
                    let mut val = [0u8; 23];
                    val[0] = 0x30;
                    val[1] = 0x34;
                    val[2] = 0x12;
                    for (i, v) in val[3..12].iter_mut().enumerate() {
                        *v = (i + 3) as u8;
                    }
                    val
                },
            },
        },
    };

    let parsed = parse_frame(&packet).expect("single-byte command should parse");

    assert_eq!(parsed.op, 0x30);
    assert_eq!(parsed.op_codes[0], 0x30);
    assert_eq!(parsed.params_len, 9);
    // A 1-byte command's parameters start at val[1].
    assert_eq!(parsed.params[..3], [0x34, 0x12, 3]);
}

/// The 2-byte command form is not part of the protocol.
#[test]
fn test_parse_frame_two_byte_op_rejected() {
    let mut packet = create_test_packet(0x30, [0x01, 0x02, 0x03], 0x1234, 0x5678);
    packet.att_cmd_mut().value.val[0] = 0x80;
    packet.att_cmd_mut().value.val[1] = 0x45;

    assert!(parse_frame(&packet).is_none());
}

/// Three-byte command: `0xc0 | op` plus vendor bytes, then parameters.
#[test]
fn test_parse_frame_three_byte_op() {
    let packet = Packet {
        att_cmd: PacketAttCmd {
            head: PacketL2capHead {
                dma_len: 0x1C,
                _type: 2,
                rf_len: 0x1A,
                l2cap_len: 0x16,
                chan_id: 4,
            },
            opcode: 0x12,
            handle: 0,
            handle1: 0,
            value: PacketAttValue {
                sno: [0x01, 0x02, 0x03],
                src: [0x34, 0x12],
                dst: [0x78, 0x56],
                val: {
                    let mut val = [0u8; 23];
                    val[0] = 0xc0;
                    val[1] = 0x45;
                    val[2] = 0x67;
                    for (i, v) in val[3..12].iter_mut().enumerate() {
                        *v = (i + 3) as u8;
                    }
                    val
                },
            },
        },
    };

    let parsed = parse_frame(&packet).expect("three-byte command should parse");

    assert_eq!(parsed.op_codes, [0xc0, 0x45, 0x67]);
    assert_eq!(parsed.op, 0xc0 & 0x3f);
    assert_eq!(parsed.params_len, 9);
}

/// Command value 6 widens the parameter budget by five bytes.
#[test]
fn test_parse_frame_special_op6() {
    let mut packet = create_test_packet(0x06, [0x01, 0x02, 0x03], 0x1234, 0x5678);
    packet.att_cmd_mut().value.val[0] = 0x06 | 0xc0;
    packet.att_cmd_mut().head.l2cap_len = 30;

    let parsed = parse_frame(&packet).expect("special command 6 should parse");

    assert_eq!(parsed.op, 0x06);
    assert_eq!(parsed.params_len, 12);
}

/// The auxiliary RF layout subtracts the second 10-byte mesh header, so a
/// real `l2cap_len = 0x21` frame yields its ten parameter bytes.
#[test]
fn test_parse_aux_frame_uses_the_rf_mesh_length_layout() {
    let mut packet = create_test_packet(0x30, [0x01, 0x02, 0x03], 0x1234, 0x5678);
    packet.att_cmd_mut().head.l2cap_len = 0x21;
    packet.att_cmd_mut().value.val[0] = 0x30 | 0xc0;
    packet.att_cmd_mut().value.val[1] = 0x34;
    packet.att_cmd_mut().value.val[2] = 0x12;
    for (i, byte) in packet.att_cmd_mut().value.val[3..13].iter_mut().enumerate() {
        *byte = i as u8;
    }

    let parsed = parse_aux_frame(&packet).expect("aux frame should parse");

    assert_eq!(parsed.op, 0x30);
    assert_eq!(parsed.params_len, 10);
    assert_eq!(&parsed.params[..10], &[0, 1, 2, 3, 4, 5, 6, 7, 8, 9]);
    assert!(
        parse_frame(&packet).is_none(),
        "the SPP layout must not read an RF mesh frame"
    );
}

/// A length field past the layout limit, or below its own header, is
/// rejected instead of copied.
#[test]
fn test_parse_frame_overflow_and_short_length_rejected() {
    let mut packet = create_test_packet(0x30, [0x01, 0x02, 0x03], 0x1234, 0x5678);
    packet.att_cmd_mut().head.l2cap_len = 100;
    assert!(parse_frame(&packet).is_none());

    packet.att_cmd_mut().head.l2cap_len = 4;
    assert!(parse_frame(&packet).is_none());
}

/// Internal parameters travel with the parsed view.
#[test]
fn test_parse_frame_reads_internal_parameters() {
    let mut packet = create_test_packet(0x30, [0x01, 0x02, 0x03], 0x1234, 0x5678);
    packet.mesh_mut().internal_par1[INTERNAL_PAR_RETRANSMIT_COUNT] = 4;
    packet.mesh_mut().internal_par1[INTERNAL_PAR_SEND_ACK] = 1;

    let parsed = parse_frame(&packet).expect("frame should parse");

    assert_eq!(parsed.retransmit, 4);
    assert!(parsed.send_ack);
}

// --- duplicate detection ----------------------------------------------

#[test]
fn test_is_exist_in_rc_pkt_buf_empty_buffer() {
    reset_codec_state();
    let packet = create_test_packet(0x10, [0x01, 0x02, 0x03], 0x1234, 0x5678);

    assert!(!is_exist_in_rc_pkt_buf(0x10, &packet));
}

#[test]
fn test_is_exist_in_rc_pkt_buf_matching_packet() {
    reset_codec_state();
    let packet = create_test_packet(0x10, [0x01, 0x02, 0x03], 0x1234, 0x5678);
    rc_pkt_buf_push(0x10, &packet);

    assert!(is_exist_in_rc_pkt_buf(0x10, &packet));
}

#[test]
fn test_is_exist_in_rc_pkt_buf_different_opcode() {
    reset_codec_state();
    let packet = create_test_packet(0x10, [0x01, 0x02, 0x03], 0x1234, 0x5678);
    rc_pkt_buf_push(0x11, &packet);

    assert!(!is_exist_in_rc_pkt_buf(0x10, &packet));
}

#[test]
fn test_is_exist_in_rc_pkt_buf_different_sno() {
    reset_codec_state();
    let seen = create_test_packet(0x10, [0x01, 0x02, 0x03], 0x1234, 0x5678);
    let other = create_test_packet(0x10, [0x04, 0x05, 0x06], 0x1234, 0x5678);
    rc_pkt_buf_push(0x10, &seen);

    assert!(!is_exist_in_rc_pkt_buf(0x10, &other));
}

#[test]
fn test_rc_pkt_buf_push_empty_buffer() {
    reset_codec_state();
    let packet = create_test_packet(0x10, [0x01, 0x02, 0x03], 0x1234, 0x5678);

    rc_pkt_buf_push(0x10, &packet);

    let buf = RC_PKT_BUF.lock();
    assert_eq!(buf.len(), 1);
    let entry = buf.iter().next().unwrap();
    assert_eq!(entry.op, 0x10);
    assert_eq!(entry.sno, [0x01, 0x02, 0x03]);
    assert!(!entry.notify_ok_flag);
}

/// The buffer keeps its newest twenty entries and pushes at the front.
#[test]
fn test_rc_pkt_buf_push_fifo_replacement() {
    reset_codec_state();

    for i in 0..RC_PKT_BUF_CAPACITY {
        let packet = create_test_packet(0x10, [i as u8, 0, 0], 0x1234, 0x5678);
        rc_pkt_buf_push(0x10, &packet);
    }
    {
        let buf = RC_PKT_BUF.lock();
        assert_eq!(buf.len(), RC_PKT_BUF_CAPACITY);
        assert_eq!(buf.iter().next().unwrap().sno[0], 19);
    }

    let newest = create_test_packet(0x1b, [99, 0, 0], 0x1234, 0x5678);
    rc_pkt_buf_push(0x1b, &newest);

    let buf = RC_PKT_BUF.lock();
    assert_eq!(buf.len(), RC_PKT_BUF_CAPACITY);
    let entry = buf.iter().next().unwrap();
    assert_eq!(entry.sno[0], 99);
    assert_eq!(entry.op, 0x1b);
}

#[test]
fn test_req_cmd_is_notify_ok_pending() {
    reset_codec_state();
    let packet = create_test_packet(0x1a, [0x01, 0x02, 0x03], 0x1234, 0x5678);
    rc_pkt_buf_push(0x1a, &packet);

    assert!(!req_cmd_is_notify_ok(0x1a, &packet));
}

#[test]
fn test_req_cmd_is_notify_ok_completed() {
    reset_codec_state();
    let packet = create_test_packet(0x1a, [0x01, 0x02, 0x03], 0x1234, 0x5678);
    rc_pkt_buf_push(0x1a, &packet);
    req_cmd_set_notify_ok_flag(0x1a, &packet);

    assert!(req_cmd_is_notify_ok(0x1a, &packet));
}

#[test]
fn test_req_cmd_set_notify_ok_flag() {
    reset_codec_state();
    let packet = create_test_packet(0x1a, [0x01, 0x02, 0x03], 0x1234, 0x5678);
    rc_pkt_buf_push(0x1a, &packet);

    req_cmd_set_notify_ok_flag(0x1a, &packet);

    let buf = RC_PKT_BUF.lock();
    assert!(buf.iter().next().unwrap().notify_ok_flag);
}

// --- opcode classification --------------------------------------------

#[test]
fn test_rf_link_is_notify_rsp_valid_responses() {
    for op in [
        legacy::RSP_GROUP1,
        legacy::RSP_GROUP2,
        legacy::RSP_GROUP3,
        legacy::RSP_STATUS,
        legacy::RSP_DEV_ADDR,
        legacy::RSP_USER_NOTIFY,
        legacy::RSP_START_OTA,
        legacy::RSP_OTA_DATA,
    ] {
        assert!(rf_link_is_notify_rsp(op), "op {op:#04x} is a response");
    }
}

#[test]
fn test_rf_link_is_notify_rsp_non_responses() {
    for op in [
        legacy::CMD_MESH_PAIR,
        legacy::CMD_READ_STATUS,
        legacy::CMD_CONFIG_DEV_ADDR,
        legacy::CMD_START_OTA_REQ,
        0xff,
    ] {
        assert!(!rf_link_is_notify_rsp(op), "op {op:#04x} is a request");
    }
}

#[test]
fn test_rf_link_is_notify_req_classifies_every_request() {
    for op in [
        legacy::CMD_READ_STATUS,
        legacy::CMD_GROUP_REQ,
        legacy::CMD_CONFIG_DEV_ADDR,
        legacy::CMD_CONFIG_GROUP,
        legacy::CMD_USER_NOTIFY_REQ,
        legacy::CMD_START_OTA_REQ,
        legacy::CMD_OTA_DATA_REQ,
        legacy::CMD_END_OTA_REQ,
    ] {
        assert!(rf_link_is_notify_req(op), "op {op:#04x} is a request");
    }
}

#[test]
fn test_rf_link_is_notify_req_rejects_other_opcodes() {
    for op in [legacy::CMD_MESH_PAIR, 0x10, legacy::CMD_ACK, 0xff] {
        assert!(!rf_link_is_notify_req(op), "op {op:#04x} is not a request");
    }
}

/// Administration, OTA, acknowledgement, boot reports and notify framing are
/// platform policy; unknown vendor opcodes belong to the product.
#[test]
fn test_classify_platform_product_and_invalid() {
    for op in [
        legacy::CMD_MESH_PAIR,
        legacy::CMD_CONFIG_GROUP,
        legacy::CMD_CONFIG_DEV_ADDR,
        legacy::CMD_KICK_OUT,
        legacy::CMD_SET_MAC_ADDR,
        legacy::CMD_START_OTA_REQ,
        legacy::CMD_OTA_DATA_REQ,
        legacy::CMD_END_OTA_REQ,
        legacy::CMD_READ_STATUS,
        legacy::CMD_GROUP_REQ,
        legacy::CMD_USER_NOTIFY_REQ,
        legacy::RSP_STATUS,
        legacy::RSP_GROUP1,
        legacy::RSP_GROUP2,
        legacy::RSP_GROUP3,
        legacy::RSP_DEV_ADDR,
        legacy::RSP_USER_NOTIFY,
        legacy::RSP_START_OTA,
        legacy::RSP_OTA_DATA,
        legacy::RSP_END_OTA,
        legacy::CMD_ACK,
        legacy::CMD_POWER_ON,
        legacy::CMD_PANIC,
    ] {
        assert_eq!(classify(op), FrameClass::Platform, "op {op:#04x}");
    }

    assert_eq!(classify(0x10), FrameClass::Product);
    assert_eq!(classify(0x30), FrameClass::Product);
    assert_eq!(classify(0x00), FrameClass::Product);

    assert_eq!(classify(0x40), FrameClass::Invalid);
    assert_eq!(classify(0xff), FrameClass::Invalid);
}

// --- response mapping -------------------------------------------------

#[test]
fn test_response_type_maps_requests_to_their_reply_opcode() {
    assert_eq!(
        response_type(legacy::CMD_READ_STATUS, &[]),
        legacy::RSP_STATUS
    );
    assert_eq!(
        response_type(legacy::CMD_CONFIG_GROUP, &[]),
        legacy::RSP_GROUP1
    );
    assert_eq!(
        response_type(legacy::CMD_CONFIG_DEV_ADDR, &[]),
        legacy::RSP_DEV_ADDR
    );
    assert_eq!(
        response_type(legacy::CMD_USER_NOTIFY_REQ, &[]),
        legacy::RSP_USER_NOTIFY
    );
    assert_eq!(
        response_type(legacy::CMD_START_OTA_REQ, &[]),
        legacy::RSP_START_OTA
    );
    assert_eq!(
        response_type(legacy::CMD_OTA_DATA_REQ, &[]),
        legacy::RSP_OTA_DATA
    );
    assert_eq!(
        response_type(legacy::CMD_END_OTA_REQ, &[]),
        legacy::RSP_END_OTA
    );
}

/// The group request selects its reply from `params[1]`; anything else falls
/// back to the first group response.
#[test]
fn test_response_type_group_sub_selection() {
    let body = [0u8, 0u8];
    assert_eq!(
        response_type(legacy::CMD_GROUP_REQ, &[0x00, legacy::IND_GROUP1]),
        legacy::RSP_GROUP1
    );
    assert_eq!(
        response_type(legacy::CMD_GROUP_REQ, &[0x00, legacy::IND_GROUP2]),
        legacy::RSP_GROUP2
    );
    assert_eq!(
        response_type(legacy::CMD_GROUP_REQ, &[0x00, legacy::IND_GROUP3]),
        legacy::RSP_GROUP3
    );
    assert_eq!(
        response_type(legacy::CMD_GROUP_REQ, &[0x00, 4]),
        legacy::RSP_GROUP1
    );
    assert_eq!(
        response_type(legacy::CMD_GROUP_REQ, &body),
        legacy::RSP_GROUP1
    );
}

#[test]
fn test_response_type_legacy_literals_and_default() {
    assert_eq!(response_type(0, &[]), 1);
    assert_eq!(response_type(7, &[]), 8);
    assert_eq!(response_type(0x02, &[]), 0xff);
    assert_eq!(response_type(0x03, &[]), 0xff);
    assert_eq!(response_type(0x10, &[]), 0xff);
}

/// `val[15]` carries the indicator, not the reply opcode.
#[test]
fn test_response_indicator_matches_the_notify_response_field() {
    assert_eq!(
        response_indicator(legacy::CMD_READ_STATUS, &[]),
        legacy::IND_STATUS
    );
    assert_eq!(
        response_indicator(legacy::CMD_CONFIG_GROUP, &[]),
        legacy::IND_GROUP1
    );
    assert_eq!(
        response_indicator(legacy::CMD_CONFIG_DEV_ADDR, &[]),
        legacy::IND_DEV_ADDR
    );
    assert_eq!(
        response_indicator(legacy::CMD_USER_NOTIFY_REQ, &[]),
        legacy::IND_USER_NOTIFY
    );
    assert_eq!(
        response_indicator(legacy::CMD_START_OTA_REQ, &[]),
        legacy::IND_START_OTA
    );
    assert_eq!(
        response_indicator(legacy::CMD_OTA_DATA_REQ, &[]),
        legacy::IND_OTA_DATA
    );
    assert_eq!(
        response_indicator(legacy::CMD_END_OTA_REQ, &[]),
        legacy::IND_END_OTA
    );
    assert_eq!(
        response_indicator(legacy::CMD_GROUP_REQ, &[0, legacy::IND_GROUP2]),
        legacy::IND_GROUP2
    );
    assert_eq!(
        response_indicator(legacy::CMD_GROUP_REQ, &[0, legacy::IND_STATUS]),
        legacy::IND_STATUS
    );
    assert_eq!(response_indicator(0x10, &[]), legacy::IND_STATUS);
}

// --- packet construction ----------------------------------------------

/// Copies the packed header fields into locals for comparison.
fn header_fields(mesh: &MeshPkt) -> (u32, u8, u8, u16, u16) {
    let head = mesh.head;
    (
        head.dma_len,
        head._type,
        head.rf_len,
        head.l2cap_len,
        head.chan_id,
    )
}

#[test]
fn test_construct_packet_minimal() {
    reset_codec_state();

    let sno = 0x123456;
    let dst = 0x42;
    let cmd_op_para = [0xAA, 0x12, 0x34];
    let packet = construct_packet(sno, dst, &cmd_op_para, 3, true);

    let mesh = packet.mesh();
    assert_eq!(header_fields(mesh), (0x27, 2, 0x25, 0x21, 0xff03));
    let device_address = crate::mesh::addressing::device_address();
    assert_eq!(mesh.src_tx, device_address);
    assert_eq!(mesh.src_adr, device_address);
    assert_eq!(mesh.dst_adr, dst);
    assert_eq!(mesh.sno, [0x56, 0x34, 0x12]);

    // The wire overlay is a flat copy: val[i] == cmd_op_para[i].
    let val = &packet.att_write().value.val;
    assert_eq!(val[0], cmd_op_para[0]);
    assert_eq!(val[1], cmd_op_para[1]);
    assert_eq!(val[2], cmd_op_para[2]);

    assert_eq!(mesh.internal_par1[INTERNAL_PAR_RETRANSMIT_COUNT], 3);
    assert_eq!(mesh.internal_par1[INTERNAL_PAR_SEND_ACK], 1);
}

#[test]
fn test_construct_packet_maximum() {
    reset_codec_state();

    let cmd_op_para = [
        0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08, 0x09, 0x0A, 0x0B, 0x0C, 0x0D,
    ];
    let packet = construct_packet(0xFFFFFF, 0xFEDC, &cmd_op_para, 7, false);

    let mesh = packet.mesh();
    assert_eq!(mesh.sno, [0xFF, 0xFF, 0xFF]);

    let val = &packet.att_write().value.val;
    for (i, expected) in cmd_op_para.iter().enumerate() {
        assert_eq!(val[i], *expected, "val[{i}]");
    }

    assert_eq!(mesh.internal_par1[INTERNAL_PAR_RETRANSMIT_COUNT], 7);
    assert_eq!(mesh.internal_par1[INTERNAL_PAR_SEND_ACK], 0);
}

/// Every allowed command length copies through to `val[]` unchanged.
#[test]
fn test_construct_packet_variable_lengths() {
    reset_codec_state();

    for length in 3..=13usize {
        let mut cmd_op_para = [0u8; 13];
        for (i, byte) in cmd_op_para.iter_mut().enumerate() {
            *byte = (i + 1) as u8;
        }
        let cmd = &cmd_op_para[..length];

        let packet = construct_packet(
            0x1000 + length as u32,
            0x10 + length as u16,
            cmd,
            length as u8,
            length % 2 == 0,
        );

        let val = &packet.att_write().value.val;
        for (i, expected) in cmd.iter().enumerate() {
            assert_eq!(val[i], *expected, "len {length}, val[{i}]");
        }
        let mesh = packet.mesh();
        assert_eq!(
            mesh.internal_par1[INTERNAL_PAR_RETRANSMIT_COUNT],
            length as u8
        );
        assert_eq!(
            mesh.internal_par1[INTERNAL_PAR_SEND_ACK],
            u8::from(length % 2 == 0)
        );
    }
}

#[test]
fn test_construct_packet_sequence_number_encoding() {
    reset_codec_state();

    let cmd_op_para = [0x10, 0x20, 0x30];
    let test_cases = [
        (0x00000000, [0x00, 0x00, 0x00]),
        (0x00000001, [0x01, 0x00, 0x00]),
        (0x00000100, [0x00, 0x01, 0x00]),
        (0x00010000, [0x00, 0x00, 0x01]),
        (0x12345678, [0x78, 0x56, 0x34]),
        (0xABCDEF12, [0x12, 0xEF, 0xCD]),
        (0xFFFFFFFF, [0xFF, 0xFF, 0xFF]),
    ];

    for (input_sno, expected) in test_cases {
        let packet = construct_packet(input_sno, 0x42, &cmd_op_para, 1, false);
        assert_eq!(packet.mesh().sno, expected, "sno {input_sno:#010x}");
    }
}

#[test]
fn test_construct_packet_address_assignment() {
    reset_codec_state();

    let cmd_op_para = [0x11, 0x22, 0x33];
    for device_addr in [0x01, 0x42, 0xAB, 0xFE] {
        crate::mesh::addressing::set_device_address(device_addr);

        let packet = construct_packet(0x123, 0x99, &cmd_op_para, 2, true);
        let mesh = packet.mesh();
        let src_tx = mesh.src_tx;
        let src_adr = mesh.src_adr;
        let dst_adr = mesh.dst_adr;
        assert_eq!(src_tx, device_addr);
        assert_eq!(src_adr, device_addr);
        assert_eq!(dst_adr, 0x99);
    }
}

#[test]
fn test_construct_packet_internal_parameters() {
    reset_codec_state();

    let cmd_op_para = [0xA1, 0xB2, 0xC3];
    for (retransmit, send_ack, expected_ack) in [
        (0u8, false, 0u8),
        (1, true, 1),
        (5, false, 0),
        (255, true, 1),
    ] {
        let packet = construct_packet(0x100, 0x50, &cmd_op_para, retransmit, send_ack);
        let mesh = packet.mesh();
        assert_eq!(
            mesh.internal_par1[INTERNAL_PAR_RETRANSMIT_COUNT],
            retransmit
        );
        assert_eq!(mesh.internal_par1[INTERNAL_PAR_SEND_ACK], expected_ack);
    }
}

#[test]
#[should_panic(expected = "Command parameters too short")]
fn test_construct_packet_panic_too_short() {
    reset_codec_state();
    construct_packet(0x123, 0x42, &[0x01, 0x02], 1, false);
}

#[test]
#[should_panic(expected = "Command parameters too short")]
fn test_construct_packet_panic_empty() {
    reset_codec_state();
    construct_packet(0x123, 0x42, &[], 1, false);
}

#[test]
#[should_panic(expected = "Command parameters too long")]
fn test_construct_packet_panic_too_long() {
    reset_codec_state();
    construct_packet(0x123, 0x42, &[0u8; 14], 1, false);
}
