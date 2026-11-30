//! ATT wire codec: the typed request parser and the response encoders.
//!
//! The parser matches the complete opcode byte and validates the L2CAP length
//! before reading any field, so a truncated frame is silently dropped rather
//! than read out of bounds.

use mesh_protocol::packet_types::{
    Packet, PacketAttMtu, PacketAttReadRsp, PacketAttWriteRsp, PacketL2capHead,
};

use crate::gatt::model::{AttError, GattWriteKind};
use crate::rf::drv_8266::PKT_ERR_RSP;

/// Legacy numeric opcode names kept for compatibility with existing host fixtures.
/// New packet dispatch is typed and matches the complete opcode byte directly.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[repr(u8)]
pub enum GattOp {
    AttOpErrorRsp = 0x01,
    AttOpExchangeMtuReq = 0x02,
    AttOpExchangeMtuRsp = 0x03,
    AttOpFindInfoReq = 0x04,
    AttOpFindInfoRsp = 0x05,
    AttOpFindByTypeValueReq = 0x06,
    AttOpFindByTypeValueRsp = 0x07,
    AttOpReadByTypeReq = 0x08,
    AttOpReadByTypeRsp = 0x09,
    AttOpReadReq = 0x0a,
    AttOpReadRsp = 0x0b,
    AttOpReadBlobReq = 0x0c,
    AttOpReadBlobRsp = 0x0d,
    AttOpReadMultiReq = 0x0e,
    AttOpReadMultiRsp = 0x0f,
    AttOpReadByGroupTypeReq = 0x10,
    AttOpReadByGroupTypeRsp = 0x11,
    AttOpWriteReq = 0x12,
    AttOpWriteRsp = 0x13,
    AttOpPrepareWriteReq = 0x16,
    AttOpPrepareWriteRsp = 0x17,
    AttOpExecuteWriteReq = 0x18,
    AttOpExecuteWriteRsp = 0x19,
    AttOpHandleValueNoti = 0x1b,
    AttOpHandleValueInd = 0x1d,
    AttOpHandleValueCfm = 0x1e,
    AttOpWriteCmd = 0x52,
}

impl TryFrom<u8> for GattOp {
    type Error = ();

    fn try_from(value: u8) -> Result<Self, Self::Error> {
        match value {
            0x01 => Ok(Self::AttOpErrorRsp),
            0x02 => Ok(Self::AttOpExchangeMtuReq),
            0x03 => Ok(Self::AttOpExchangeMtuRsp),
            0x04 => Ok(Self::AttOpFindInfoReq),
            0x05 => Ok(Self::AttOpFindInfoRsp),
            0x06 => Ok(Self::AttOpFindByTypeValueReq),
            0x07 => Ok(Self::AttOpFindByTypeValueRsp),
            0x08 => Ok(Self::AttOpReadByTypeReq),
            0x09 => Ok(Self::AttOpReadByTypeRsp),
            0x0a => Ok(Self::AttOpReadReq),
            0x0b => Ok(Self::AttOpReadRsp),
            0x0c => Ok(Self::AttOpReadBlobReq),
            0x0d => Ok(Self::AttOpReadBlobRsp),
            0x0e => Ok(Self::AttOpReadMultiReq),
            0x0f => Ok(Self::AttOpReadMultiRsp),
            0x10 => Ok(Self::AttOpReadByGroupTypeReq),
            0x11 => Ok(Self::AttOpReadByGroupTypeRsp),
            0x12 => Ok(Self::AttOpWriteReq),
            0x13 => Ok(Self::AttOpWriteRsp),
            0x16 => Ok(Self::AttOpPrepareWriteReq),
            0x17 => Ok(Self::AttOpPrepareWriteRsp),
            0x18 => Ok(Self::AttOpExecuteWriteReq),
            0x19 => Ok(Self::AttOpExecuteWriteRsp),
            0x1b => Ok(Self::AttOpHandleValueNoti),
            0x1d => Ok(Self::AttOpHandleValueInd),
            0x1e => Ok(Self::AttOpHandleValueCfm),
            0x52 => Ok(Self::AttOpWriteCmd),
            _ => Err(()),
        }
    }
}

#[derive(Clone, Copy, PartialEq, Eq)]
pub enum AttRequest<'a> {
    ExchangeMtu,
    FindInfo {
        start: u16,
        end: u16,
    },
    FindByTypeValue {
        start: u16,
        end: u16,
        uuid: [u8; 2],
        target_value: u16,
    },
    ReadByType {
        start: u16,
        end: u16,
        uuid: &'a [u8],
        uuid128: bool,
    },
    Read {
        handle: u16,
    },
    ReadByGroupType {
        start: u16,
        end: u16,
        uuid: [u8; 2],
    },
    Write {
        handle: u16,
        kind: GattWriteKind,
        l2cap_len: u16,
        payload: &'a [u8],
    },
}

impl<'a> AttRequest<'a> {
    pub fn parse(packet: &'a Packet) -> Option<Self> {
        if packet.head().chan_id != 4 {
            return None;
        }

        let att = packet.att_val();
        let l2cap_len = packet.head().l2cap_len;

        match att.opcode {
            0x02 if l2cap_len >= 3 => Some(Self::ExchangeMtu),
            0x04 if l2cap_len >= 5 => {
                let start = u16::from_le_bytes([att.handle, att.handle1]);
                let end = u16::from_le_bytes([att.value[0], att.value[1]]);
                if start == 0 || start > end {
                    return Some(Self::FindInfo { start, end });
                }
                Some(Self::FindInfo { start, end })
            }
            0x06 if l2cap_len >= 9 => {
                let start = u16::from_le_bytes([att.handle, att.handle1]);
                let end = u16::from_le_bytes([att.value[0], att.value[1]]);
                let uuid = [att.value[2], att.value[3]];
                let target_value = u16::from_le_bytes([att.value[4], att.value[5]]);
                Some(Self::FindByTypeValue {
                    start,
                    end,
                    uuid,
                    target_value,
                })
            }
            0x08 if l2cap_len >= 7 => {
                let start = u16::from_le_bytes([att.handle, att.handle1]);
                let end = u16::from_le_bytes([att.value[0], att.value[1]]);
                let uuid128 = l2cap_len >= 21;
                let uuid_len = if uuid128 { 16 } else { 2 };
                let uuid = att.value.get(2..2 + uuid_len)?;
                Some(Self::ReadByType {
                    start,
                    end,
                    uuid,
                    uuid128,
                })
            }
            0x0a if l2cap_len >= 3 => {
                let handle = u16::from_le_bytes([att.handle, att.handle1]);
                if handle == 0 {
                    return None;
                }
                Some(Self::Read { handle })
            }
            0x10 if l2cap_len >= 7 => {
                let start = u16::from_le_bytes([att.handle, att.handle1]);
                let end = u16::from_le_bytes([att.value[0], att.value[1]]);
                let uuid = [att.value[2], att.value[3]];
                Some(Self::ReadByGroupType { start, end, uuid })
            }
            0x12 | 0x52 => {
                let handle = u16::from_le_bytes([att.handle, att.handle1]);
                let kind = if att.opcode == 0x12 {
                    GattWriteKind::Request
                } else {
                    GattWriteKind::Command
                };
                if l2cap_len < 3 {
                    return None;
                }
                let payload_len = (l2cap_len as usize).saturating_sub(3).min(att.value.len());
                let payload = att.value.get(..payload_len)?;
                Some(Self::Write {
                    handle,
                    kind,
                    l2cap_len,
                    payload,
                })
            }
            _ => None,
        }
    }
}

#[derive(Clone, Copy, PartialEq, Eq)]
pub enum AttResponse {
    Silent,
    Deferred,
    ExchangeMtu,
    FindInfo {
        payload: [u8; 22],
        payload_len: u8,
    },
    FindByTypeValue {
        payload: [u8; 22],
        payload_len: u8,
    },
    ReadByType {
        payload: [u8; 22],
        payload_len: u8,
    },
    Read {
        payload: [u8; 22],
        payload_len: u8,
    },
    ReadByGroupType {
        payload: [u8; 22],
        payload_len: u8,
    },
    Write,
    Error {
        request_opcode: u8,
        handle: u16,
        error: AttError,
    },
}

fn response_template() -> Packet {
    Packet {
        att_read_rsp: PacketAttReadRsp {
            head: PacketL2capHead {
                dma_len: 0,
                _type: 0,
                rf_len: 0,
                l2cap_len: 0,
                chan_id: 0,
            },
            opcode: 0,
            value: [0; 22],
        },
    }
}

fn encode_discovery_response(opcode: u8, payload: &[u8]) -> Option<Packet> {
    if payload.len() > 22 {
        return None;
    }
    let mut response = response_template();
    let payload_len = payload.len();
    response.att_read_rsp_mut().value[..payload_len].copy_from_slice(payload);
    let l2cap_len = (payload_len as u16).saturating_add(1);
    {
        let head = response.head_mut();
        head.dma_len = l2cap_len as u32 + 6;
        head._type = 2;
        head.rf_len = (l2cap_len as u8).saturating_add(4);
        head.l2cap_len = l2cap_len;
        head.chan_id = 4;
    }
    response.att_read_rsp_mut().opcode = opcode;
    Some(response)
}

pub(super) fn encode_att_response(response: AttResponse) -> Option<Packet> {
    match response {
        AttResponse::Silent | AttResponse::Deferred => None,
        AttResponse::ExchangeMtu => Some(Packet {
            att_mtu: PacketAttMtu {
                head: PacketL2capHead {
                    dma_len: 0x09,
                    _type: 2,
                    rf_len: 0x07,
                    l2cap_len: 0x03,
                    chan_id: 4,
                },
                opcode: 0x03,
                mtu: [0x17, 0x00],
            },
        }),
        AttResponse::FindInfo {
            payload,
            payload_len,
        } => encode_discovery_response(0x05, &payload[..payload_len as usize]),
        AttResponse::FindByTypeValue {
            payload,
            payload_len,
        } => encode_discovery_response(0x07, &payload[..payload_len as usize]),
        AttResponse::ReadByType {
            payload,
            payload_len,
        } => encode_discovery_response(0x09, &payload[..payload_len as usize]),
        AttResponse::Read {
            payload,
            payload_len,
        } => encode_discovery_response(0x0b, &payload[..payload_len as usize]),
        AttResponse::ReadByGroupType {
            payload,
            payload_len,
        } => encode_discovery_response(0x11, &payload[..payload_len as usize]),
        AttResponse::Write => Some(Packet {
            att_write_rsp: PacketAttWriteRsp {
                head: PacketL2capHead {
                    dma_len: 0x07,
                    _type: 2,
                    rf_len: 0x05,
                    l2cap_len: 0x01,
                    chan_id: 4,
                },
                opcode: 0x13,
            },
        }),
        AttResponse::Error {
            request_opcode,
            handle,
            error,
        } => {
            let mut packet = PKT_ERR_RSP;
            packet.att_err_rsp_mut().err_opcode = request_opcode;
            packet.att_err_rsp_mut().err_handle = handle;
            packet.att_err_rsp_mut().err_reason = error as u8;
            Some(packet)
        }
    }
}

#[cfg(test)]
#[coverage(off)]
mod tests {
    use super::*;
    use mesh_protocol::packet_types::PacketAttRawValue;

    fn att_packet(opcode: u8, l2cap_len: u16, handle: u16, value: &[u8]) -> Packet {
        let mut raw = [0u8; 30];
        let copy_len = value.len().min(raw.len());
        raw[..copy_len].copy_from_slice(&value[..copy_len]);
        Packet {
            att_val: PacketAttRawValue {
                head: PacketL2capHead {
                    dma_len: 0,
                    _type: 2,
                    rf_len: 0,
                    l2cap_len,
                    chan_id: 4,
                },
                opcode,
                handle: handle as u8,
                handle1: (handle >> 8) as u8,
                value: raw,
            },
        }
    }

    fn payload22(bytes: &[u8]) -> [u8; 22] {
        let mut out = [0u8; 22];
        out[..bytes.len()].copy_from_slice(bytes);
        out
    }

    #[test]
    fn table_driven_typed_parser_supported_operations() {
        let packets = [
            att_packet(0x02, 3, 0, &[]),
            att_packet(0x04, 5, 1, &[29, 0]),
            att_packet(0x06, 9, 1, &[29, 0, 0, 0x28, 0, 0x18]),
            att_packet(0x08, 7, 1, &[28, 0, 0x03, 0x28]),
            att_packet(0x0a, 3, 3, &[]),
            att_packet(0x10, 7, 1, &[28, 0, 0, 0x28]),
            att_packet(0x12, 5, 19, &[0x01, 0x00]),
            att_packet(0x52, 5, 19, &[0x01, 0x00]),
        ];
        for packet in &packets {
            assert!(AttRequest::parse(packet).is_some());
        }
    }

    #[test]
    fn typed_parser_extracts_every_field() {
        let mtu = att_packet(0x02, 3, 0, &[]);
        assert!(matches!(
            AttRequest::parse(&mtu),
            Some(AttRequest::ExchangeMtu)
        ));

        let info = att_packet(0x04, 5, 2, &[9, 0]);
        assert!(matches!(
            AttRequest::parse(&info),
            Some(AttRequest::FindInfo { start: 2, end: 9 })
        ));

        let find = att_packet(0x06, 9, 1, &[9, 0, 0x00, 0x28, 0x0a, 0x18]);
        assert!(matches!(
            AttRequest::parse(&find),
            Some(AttRequest::FindByTypeValue {
                start: 1,
                end: 9,
                uuid: [0x00, 0x28],
                target_value: 0x180a,
            })
        ));

        let by_type = att_packet(0x08, 7, 1, &[9, 0, 0x00, 0x28]);
        assert!(matches!(
            AttRequest::parse(&by_type),
            Some(AttRequest::ReadByType {
                start: 1,
                end: 9,
                uuid: &[0x00, 0x28],
                uuid128: false,
            })
        ));

        let read = att_packet(0x0a, 3, 3, &[]);
        assert!(matches!(
            AttRequest::parse(&read),
            Some(AttRequest::Read { handle: 3 })
        ));

        let group = att_packet(0x10, 7, 1, &[9, 0, 0x00, 0x28]);
        assert!(matches!(
            AttRequest::parse(&group),
            Some(AttRequest::ReadByGroupType {
                start: 1,
                end: 9,
                uuid: [0x00, 0x28],
            })
        ));

        let write_packet = att_packet(0x12, 5, 19, &[0x01, 0x00]);
        let write = AttRequest::parse(&write_packet).unwrap();
        assert!(matches!(
            write,
            AttRequest::Write {
                handle: 19,
                kind: GattWriteKind::Request,
                l2cap_len: 5,
                payload: &[0x01, 0x00],
            }
        ));

        let command_packet = att_packet(0x52, 5, 19, &[0x01, 0x00]);
        let command = AttRequest::parse(&command_packet).unwrap();
        assert!(matches!(
            command,
            AttRequest::Write {
                handle: 19,
                kind: GattWriteKind::Command,
                ..
            }
        ));
    }

    #[test]
    fn typed_parser_accepts_only_a_16_byte_uuid_for_128_bit_reads() {
        let mut value = [0u8; 20];
        value[0..2].copy_from_slice(&1u16.to_le_bytes());
        value[2..18].copy_from_slice(&[0xAB; 16]);

        let packet = att_packet(0x08, 21, 1, &value);
        let request = AttRequest::parse(&packet).unwrap();
        assert!(matches!(
            request,
            AttRequest::ReadByType {
                uuid128: true,
                uuid,
                ..
            } if uuid == [0xAB; 16]
        ));
    }

    #[test]
    fn invalid_channel_and_malformed_requests_are_silent() {
        let mut packet = att_packet(0x02, 3, 0, &[]);
        packet.head_mut().chan_id = 5;
        assert!(AttRequest::parse(&packet).is_none());

        assert!(AttRequest::parse(&att_packet(0x04, 1, 1, &[])).is_none());
        assert!(AttRequest::parse(&att_packet(0xff, 3, 0, &[])).is_none());
        assert!(
            AttRequest::parse(&att_packet(0x0a, 3, 0, &[])).is_none(),
            "handle 0 is never a read target"
        );
        assert!(
            AttRequest::parse(&att_packet(0x12, 2, 19, &[])).is_none(),
            "a truncated write carries no payload"
        );
    }

    #[test]
    fn exchange_mtu_response_is_the_deployed_frame() {
        let packet = encode_att_response(AttResponse::ExchangeMtu).unwrap();
        let opcode = packet.att_mtu().opcode;
        let mtu = packet.att_mtu().mtu;
        assert_eq!(opcode, 0x03);
        assert_eq!(mtu, [0x17, 0x00]);
        let head = packet.head();
        let l2cap_len = head.l2cap_len;
        let chan_id = head.chan_id;
        assert_eq!(l2cap_len, 3);
        assert_eq!(chan_id, 4);
    }

    #[test]
    fn silent_and_deferred_responses_encode_nothing() {
        assert!(encode_att_response(AttResponse::Silent).is_none());
        assert!(encode_att_response(AttResponse::Deferred).is_none());
    }

    #[test]
    fn discovery_response_encodings_carry_payload_and_header() {
        let payload = payload22(&[1, 2, 3]);
        let cases = [
            (
                AttResponse::FindInfo {
                    payload,
                    payload_len: 3,
                },
                0x05,
            ),
            (
                AttResponse::FindByTypeValue {
                    payload,
                    payload_len: 3,
                },
                0x07,
            ),
            (
                AttResponse::ReadByType {
                    payload,
                    payload_len: 3,
                },
                0x09,
            ),
            (
                AttResponse::Read {
                    payload,
                    payload_len: 3,
                },
                0x0b,
            ),
            (
                AttResponse::ReadByGroupType {
                    payload,
                    payload_len: 3,
                },
                0x11,
            ),
        ];

        for (response, opcode) in cases {
            let packet = encode_att_response(response).expect("discovery response");
            let rsp = packet.att_read_rsp();
            let rsp_opcode = rsp.opcode;
            assert_eq!(rsp_opcode, opcode);
            assert_eq!(&rsp.value[..3], &[1, 2, 3]);
            assert_eq!(&rsp.value[3..], &[0u8; 19]);

            let head = packet.head();
            let l2cap_len = head.l2cap_len;
            let dma_len = head.dma_len;
            let rf_len = head.rf_len;
            let packet_type = head._type;
            let chan_id = head.chan_id;
            assert_eq!(l2cap_len, 4, "opcode plus three value bytes");
            assert_eq!(dma_len, 10);
            assert_eq!(rf_len, 8);
            assert_eq!(packet_type, 2);
            assert_eq!(chan_id, 4);
        }
    }

    #[test]
    fn discovery_payload_over_the_value_slot_is_rejected() {
        assert!(encode_discovery_response(0x0b, &[0xAA; 23]).is_none());
    }

    #[test]
    fn write_response_is_the_deployed_frame() {
        let packet = encode_att_response(AttResponse::Write).unwrap();
        let opcode = packet.att_write_rsp().opcode;
        assert_eq!(opcode, 0x13);
        let head = packet.head();
        let l2cap_len = head.l2cap_len;
        let chan_id = head.chan_id;
        assert_eq!(l2cap_len, 1);
        assert_eq!(chan_id, 4);
    }

    #[test]
    fn error_response_carries_request_opcode_handle_and_reason() {
        for error in [
            AttError::AttributeNotFound,
            AttError::ReadNotPermitted,
            AttError::WriteNotPermitted,
            AttError::InvalidAttributeValueLength,
        ] {
            let packet = encode_att_response(AttResponse::Error {
                request_opcode: 0x0a,
                handle: 7,
                error,
            })
            .unwrap();
            let rsp = packet.att_err_rsp();
            let opcode = rsp.opcode;
            let err_opcode = rsp.err_opcode;
            let err_handle = rsp.err_handle;
            let err_reason = rsp.err_reason;
            assert_eq!(opcode, 0x01);
            assert_eq!(err_opcode, 0x0a);
            assert_eq!(err_handle, 7);
            assert_eq!(err_reason, error as u8);
        }
    }

    #[test]
    fn gatt_op_numeric_names_match_the_wire_opcodes() {
        assert_eq!(GattOp::try_from(0x02), Ok(GattOp::AttOpExchangeMtuReq));
        assert_eq!(GattOp::try_from(0x10), Ok(GattOp::AttOpReadByGroupTypeReq));
        assert_eq!(GattOp::try_from(0x52), Ok(GattOp::AttOpWriteCmd));
        assert!(GattOp::try_from(0x00).is_err());
        assert!(GattOp::try_from(0xff).is_err());
    }
}
