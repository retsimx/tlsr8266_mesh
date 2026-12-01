use super::*;
use core::convert::TryInto;
use mesh_protocol::crc::crc16;
use mesh_protocol::uart::verify_crc;

/// A frame with a valid CRC and the given command byte.
fn frame(cmd: u8) -> UartData {
    let mut msg = UartData {
        len: UART_DATA_LEN as u32,
        data: [0; UART_DATA_LEN],
    };

    for (idx, byte) in msg.data.iter_mut().take(CRC_RANGE.end).enumerate() {
        *byte = idx as u8;
    }
    msg.data[MSG_TYPE_INDEX] = cmd;
    compute_crc(&mut msg);
    msg
}

/// A bridge send frame with every field distinct from the defaults, so an
/// off-by-one in any of the decode offsets shows up as a wrong value.
fn light_ctrl_frame() -> UartData {
    let mut msg = UartData {
        len: UART_DATA_LEN as u32,
        data: [0; UART_DATA_LEN],
    };

    msg.data[0] = 0x21;
    msg.data[MSG_TYPE_INDEX] = u8::from(UartMsg::LightCtrl);
    msg.data[CTRL_DESTINATION_RANGE].copy_from_slice(&u16::to_le_bytes(0x1234));
    for (idx, byte) in msg.data[CTRL_PAYLOAD_RANGE].iter_mut().enumerate() {
        *byte = (idx as u8) + 1;
    }
    msg.data[CTRL_RETRANSMIT_INDEX] = 2;
    msg.data[CTRL_ACK_FLAG_INDEX] = 1;
    compute_crc(&mut msg);
    msg
}

fn empty_frame() -> UartData {
    UartData {
        len: UART_DATA_LEN as u32,
        data: [0; UART_DATA_LEN],
    }
}

/// Every opcode this crate names decodes back to the same byte. The variants are
/// the shared wire enum's legacy names, and the platform pins the bytes it
/// dispatches against them.
#[test]
fn test_uart_msg_try_from() {
    let cases = [
        UartMsg::LightCtrl,
        UartMsg::LightStatus,
        UartMsg::MeshMessage,
        UartMsg::PanicMessage,
        UartMsg::PrintMessage,
        UartMsg::Ack,
    ];

    for variant in cases.iter() {
        let byte = u8::from(*variant);
        assert_eq!(UartMsg::try_from(byte), Ok(*variant));
    }

    assert!(UartMsg::try_from(0x11).is_err());
}

/// Every bridge send field is decoded from its own offset.
#[test]
fn test_decode_command_light_ctrl_extracts_every_field() {
    let msg = light_ctrl_frame();

    let decoded = decode_command(&msg);

    assert_eq!(
        decoded,
        Some(BridgeCommand::Send {
            dst: 0x1234,
            payload: [1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13],
            retransmit: 2,
            ack: true,
        })
    );
}

/// A status-refresh request decodes to the refresh command, and a zeroed ack
/// flag decodes to `ack: false`.
#[test]
fn test_decode_command_light_status_and_ack_flag() {
    let status = frame(u8::from(UartMsg::LightStatus));
    assert_eq!(decode_command(&status), Some(BridgeCommand::RefreshStatus));

    let mut no_ack = light_ctrl_frame();
    no_ack.data[CTRL_ACK_FLAG_INDEX] = 0;
    let Some(BridgeCommand::Send { ack, .. }) = decode_command(&no_ack) else {
        panic!("a bridge send frame must decode");
    };
    assert!(!ack);
}

/// Unknown opcodes and an all-zero (short/empty) frame are rejected rather
/// than dispatched: `decode_command` is total and never panics on a frame
/// that passed the CRC check but carries no command we understand.
#[test]
fn test_decode_command_rejects_unknown_and_empty_frames() {
    assert_eq!(decode_command(&empty_frame()), None);

    let mut unknown = empty_frame();
    unknown.data[MSG_TYPE_INDEX] = 0x11;
    assert_eq!(decode_command(&unknown), None);

    // An ack frame from the host leaves the command byte clear.
    let ack = frame(u8::from(UartMsg::Ack));
    assert_eq!(decode_command(&ack), None);
}

/// The ACK frame carries the mesh sequence number at `SNO_RANGE`, not zeros.
#[test]
fn test_build_ack_writes_sno_at_sno_range() {
    let msg = light_ctrl_frame();
    let sno = [0xAA, 0xBB, 0xCC];

    let ack = build_ack(&msg, sno);

    assert_eq!(ack.data[SNO_RANGE], sno);
    assert_eq!(ack.data[SNO_RANGE.start], 0xAA);
    assert_eq!(ack.data[SNO_RANGE.end - 1], 0xCC);
    assert!(verify_crc(&ack), "the ack must carry a valid CRC");
}

/// The ACK frame mirrors the host's counter, carries the ack marker and the
/// standard frame length.
#[test]
fn test_build_ack_mirrors_counter_and_ack_marker() {
    let msg = light_ctrl_frame();

    let ack = build_ack(&msg, [1, 2, 3]);

    assert_eq!(ack.data[0], msg.data[0]);
    assert_eq!(ack.data[1], u8::from(UartMsg::Ack));
    assert_eq!(ack.len, UART_DATA_LEN as u32);
    assert_eq!(ack.data[SNO_RANGE], [1, 2, 3]);
}

/// The send-command fingerprint is exactly the `dst`..`par` span, so the echo
/// suppressor compares the same bytes the mesh packet carries.
#[test]
fn test_fingerprint_is_the_destination_to_par_span() {
    let msg = light_ctrl_frame();
    let expected: [u8; 15] = msg.data[CTRL_FINGERPRINT_RANGE].try_into().unwrap();

    assert_eq!(fingerprint(&msg), expected);
    assert_eq!(&fingerprint(&msg)[0..2], &u16::to_le_bytes(0x1234));
}

/// A retransmission only rewrites the counter and the CRC, so the dedupe
/// fingerprint of the outgoing frame is stable across retries.
#[test]
fn test_outgoing_fingerprint_is_stable_across_retries() {
    let mut msg = frame(0x04);
    let before = outgoing_fingerprint(&msg);
    let expected: [u8; 15] = msg.data[OUTGOING_FINGERPRINT_RANGE].try_into().unwrap();
    assert_eq!(before, expected);

    let retry = ack_retry_frame(&msg, 9);

    assert_eq!(outgoing_fingerprint(&retry), before);
    assert_eq!(retry.data[0], 9);

    // The counter is the only stamped difference besides the CRC trailer.
    msg.data[0] = 9;
    compute_crc(&mut msg);
    assert_eq!(retry.data, msg.data);
}

/// The retry builder stamps the counter and refreshes the CRC trailer.
#[test]
fn test_ack_retry_frame_stamps_counter_and_crc() {
    let msg = frame(0x04);

    let retry = ack_retry_frame(&msg, 7);

    assert_eq!(retry.data[0], 7);
    assert!(verify_crc(&retry));
    assert_eq!(
        retry.data[1..UART_CRC_OFFSET],
        msg.data[1..UART_CRC_OFFSET],
        "only the counter may change outside the trailer"
    );
}

/// Tests the compute_crc function.
///
/// This test verifies that compute_crc correctly calculates and sets the
/// CRC in the specified message.
///
/// # Algorithm
///
/// 1. Create a test message with known data
/// 2. Call compute_crc on the message
/// 3. Manually compute the expected CRC
/// 4. Verify the CRC in the message matches the expected value
#[test]
fn test_compute_crc() {
    let mut msg = empty_frame();

    for (i, byte) in msg.data.iter_mut().enumerate().take(42) {
        *byte = i as u8;
    }

    compute_crc(&mut msg);

    let expected_crc = crc16(&msg.data[0..42]);
    let expected_crc_low = (expected_crc & 0xff) as u8;
    let expected_crc_high = ((expected_crc >> 8) & 0xff) as u8;

    assert_eq!(msg.data[42], expected_crc_low);
    assert_eq!(msg.data[43], expected_crc_high);
}
