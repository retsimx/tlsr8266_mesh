//! Host tests for [`send_product`]: the opcode gate, the payload cap, the frame
//! the product port builds, and the shared transmit channel it fills.
//!
//! Every test resets the UART statics first: the channel and the drop counter are
//! process globals, and `rust/run_tests.sh` runs the suite with one thread, so a
//! reset is the whole isolation story the existing queue tests use.

use mesh_protocol::uart::{
    verify_crc, UART_CRC_OFFSET, UART_DATA_LEN, UART_PAYLOAD_MAX_SIZE, UART_PAYLOAD_OFFSET,
};

use crate::api::PlatformError;
use crate::uart::{queues, reset_for_test, send_product};

/// Frame the port queued, if any.
fn next_frame() -> mesh_protocol::uart::UartData {
    queues::TX_CHANNEL
        .try_receive()
        .expect("the port queued a frame")
}

/// Rejects the opcodes outside the product range, including the platform's own.
#[test]
fn test_send_product_rejects_reserved_opcodes() {
    reset_for_test();

    for op in [0x7f, 0xff, 0x02] {
        assert_eq!(
            send_product(op, &[]),
            Err(PlatformError::ReservedOpcode),
            "opcode {op:#04x} is not a product opcode"
        );
    }

    assert_eq!(queues::TX_CHANNEL.len(), 0, "a refused send queues nothing");
    assert_eq!(queues::dropped_tx(), 0, "a refusal is not a drop");
}

/// One byte over the payload cap is refused, not truncated.
#[test]
fn test_send_product_rejects_a_too_long_payload() {
    reset_for_test();

    assert_eq!(
        send_product(0x81, &[0u8; UART_PAYLOAD_MAX_SIZE + 1]),
        Err(PlatformError::TooLong)
    );
    assert_eq!(queues::TX_CHANNEL.len(), 0, "a refused send queues nothing");
}

/// The queued frame carries the opcode and payload where the wire layout says,
/// zero elsewhere in the payload region, and a valid CRC.
#[test]
fn test_send_product_frames_the_payload() {
    reset_for_test();

    let payload = [0x11, 0x22, 0x33, 0x44];
    assert_eq!(send_product(0x81, &payload), Ok(()));

    let frame = next_frame();
    assert_eq!(frame.len, UART_DATA_LEN as u32);
    assert_eq!(frame.data[2], 0x81);
    assert_eq!(
        &frame.data[UART_PAYLOAD_OFFSET..UART_PAYLOAD_OFFSET + payload.len()],
        &payload
    );
    assert!(
        frame.data[UART_PAYLOAD_OFFSET + payload.len()..UART_CRC_OFFSET]
            .iter()
            .all(|&byte| byte == 0),
        "only the payload bytes are copied"
    );
    assert!(verify_crc(&frame), "the frame must carry a valid CRC");
}

/// The cap itself is accepted and copied in full.
#[test]
fn test_send_product_accepts_a_full_payload() {
    reset_for_test();

    let mut payload = [0u8; UART_PAYLOAD_MAX_SIZE];
    for (index, byte) in payload.iter_mut().enumerate() {
        *byte = index as u8 + 1;
    }

    assert_eq!(send_product(0xfe, &payload), Ok(()));

    let frame = next_frame();
    assert_eq!(frame.data[2], 0xfe);
    assert_eq!(
        &frame.data[UART_PAYLOAD_OFFSET..UART_CRC_OFFSET],
        &payload[..]
    );
    assert!(verify_crc(&frame));
}

/// The port uses the shared channel: the 13th send reports the full channel and
/// bumps the same drop counter every other producer uses.
#[test]
fn test_send_product_reports_a_full_channel() {
    reset_for_test();

    for _ in 0..queues::TX_CAPACITY {
        assert_eq!(send_product(0x81, &[0x01]), Ok(()));
    }

    assert_eq!(
        send_product(0x81, &[0x01]),
        Err(PlatformError::QueueFull),
        "the thirteenth send must not be accepted"
    );
    assert_eq!(queues::TX_CHANNEL.len(), queues::TX_CAPACITY);
    assert_eq!(queues::dropped_tx(), 1);
}
