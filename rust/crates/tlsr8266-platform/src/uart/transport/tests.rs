//! Host tests for [`super`]: the peripheral, the interrupt body and the
//! ACK/retry path, moved from `rust/src/uart/mod.rs`.
//!
//! The moved assertions are unchanged except where the crate boundary moved the
//! behaviour: the drop *log* line became a drop *count* (the firmware reports the
//! delta), and the send task's frame counter became module state so the loop
//! could be split into iterations.

use super::*;
use core::future::Future;
use core::pin::pin;
use core::sync::atomic::AtomicUsize;
use core::task::{Context, Poll, Waker};

use mesh_protocol::crc::crc16;
use mesh_protocol::uart::{verify_crc, UART_CRC_OFFSET, UART_PAYLOAD_OFFSET};
use tlsr8266_hal::mcu::clock::fake_clock;
use tlsr8266_radio::host_mmio::{FakeMmio, REG_BASE_ADDR};

use crate::uart::protocol::{
    build_ack, fingerprint, outgoing_fingerprint, CRC_RANGE, CTRL_ACK_FLAG_INDEX,
    CTRL_DESTINATION_RANGE, CTRL_FINGERPRINT_RANGE, CTRL_PAYLOAD_RANGE, CTRL_RETRANSMIT_INDEX,
    MSG_TYPE_INDEX, OUTGOING_FINGERPRINT_RANGE, SNO_RANGE,
};
use crate::uart::queues::{TX_CAPACITY, TX_CHANNEL};

include!(concat!(
    env!("CARGO_MANIFEST_DIR"),
    "/../../../tests/fixtures/rust_parser.rs"
));

/// Wire byte of the mesh-bridge send opcode.
///
/// The shared `UartMsg` enum keeps the legacy variant name; the platform names
/// the byte, which is also what the purity gate allows here.
const BRIDGE_SEND: u8 = 0x02;

/// `reg_dma_rx_rdy0`: DMA/UART interrupt flags, write-1-to-clear.
const REG_DMA_RX_RDY0: u32 = 0x526;

/// `reg_dma_tx_rdy0`: write to trigger the DMA1 transfer.
const REG_DMA_TX_RDY0: u32 = 0x524;

/// Number of DMA1 transmit triggers, i.e. `start_tx_unchecked` arms.
fn dma1_arms() -> usize {
    FakeMmio::writes()
        .into_iter()
        .filter(|w| w.addr == REG_DMA_TX_RDY0 | REG_BASE_ADDR)
        .count()
}

/// DMA1 arm count observed by the ack injector when it latched the ack.
static INJECTED_AT_ARMS: AtomicUsize = AtomicUsize::new(0);

fn reset_fakes() {
    FakeMmio::reset();
    fake_clock::reset();
}

/// The aggregate reset: the transport statics plus the shared transmit channel.
///
/// Tests must not call the transport's own `reset_for_test` — a frame left on
/// `TX_CHANNEL` by one test would then leak into the next.
fn reset() {
    reset_fakes();
    crate::uart::reset_for_test();
}

/// Builds a `UartData` frame with a valid CRC, matching the pattern used by
/// the `take_rx_and_ack_tx_irq` tests below.
fn frame_with_valid_crc() -> UartData {
    let mut msg = empty_frame();

    for (idx, byte) in msg.data.iter_mut().take(CRC_RANGE.end).enumerate() {
        *byte = idx as u8;
    }

    compute_crc(&mut msg);
    msg
}

/// A bridge send frame with a valid CRC and every field distinct, so a decode
/// that reads the wrong offset cannot pass.
fn bridge_send_frame() -> UartData {
    let mut msg = empty_frame();
    msg.data[MSG_TYPE_INDEX] = BRIDGE_SEND;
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

/// Poll one future with a no-op waker; only used where completion is guaranteed
/// (the channel already holds the frame, or the wait takes its timeout branch).
fn block_on<F: Future>(future: F) -> F::Output {
    let mut future = pin!(future);
    let mut context = Context::from_waker(Waker::noop());
    loop {
        if let Poll::Ready(value) = future.as_mut().poll(&mut context) {
            return value;
        }
    }
}

#[test]
fn compatibility_fixture_pins_light_ctrl_status_and_node_status_layout() {
    let source = include_str!(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../../tests/fixtures/mesh_uart_compat.txt"
    ));
    let mut p = Parser::parse(source).unwrap();

    assert_eq!(p.u8("uart.packet_length").unwrap(), UART_DATA_LEN as u8);
    assert_eq!(
        p.u8("uart.payload_offset").unwrap(),
        UART_PAYLOAD_OFFSET as u8
    );
    assert_eq!(p.u8("uart.crc_offset").unwrap(), UART_CRC_OFFSET as u8);
    assert_eq!(p.u8("uart.op.light_ctrl").unwrap(), BRIDGE_SEND);
    assert_eq!(p.u8("uart.op.light_status").unwrap(), 0x03);
    assert_eq!(p.u8("uart.op.node_status").unwrap(), 0x07);
    assert_eq!(
        p.u8("uart.op.product_min").unwrap(),
        mesh_protocol::uart::PRODUCT_OPCODE_MIN
    );
    assert_eq!(
        p.u8("uart.op.product_max").unwrap(),
        mesh_protocol::uart::PRODUCT_OPCODE_MAX
    );
    assert!(
        mesh_protocol::uart::is_product_opcode(p.u8("uart.op.product_min").unwrap()),
        "the fixture's first product opcode must be in the reserved range"
    );
    assert!(
        mesh_protocol::uart::is_product_opcode(p.u8("uart.op.product_max").unwrap()),
        "the fixture's last product opcode must be in the reserved range"
    );
    assert!(
        !mesh_protocol::uart::is_product_opcode(p.u8("uart.op.ack").unwrap()),
        "the ACK marker is not a product opcode"
    );

    assert_eq!(
        p.u8("uart.light_ctrl.dst_start").unwrap(),
        CTRL_DESTINATION_RANGE.start as u8
    );
    assert_eq!(
        p.u8("uart.light_ctrl.dst_end").unwrap(),
        CTRL_DESTINATION_RANGE.end as u8
    );
    assert_eq!(
        p.u8("uart.light_ctrl.payload_start").unwrap(),
        CTRL_PAYLOAD_RANGE.start as u8
    );
    assert_eq!(
        p.u8("uart.light_ctrl.payload_end").unwrap(),
        CTRL_PAYLOAD_RANGE.end as u8
    );
    assert_eq!(
        p.u8("uart.light_ctrl.retransmit_offset").unwrap(),
        CTRL_RETRANSMIT_INDEX as u8
    );
    assert_eq!(
        p.u8("uart.light_ctrl.ack_offset").unwrap(),
        CTRL_ACK_FLAG_INDEX as u8
    );
    assert_eq!(
        p.u8("uart.light_ctrl.fingerprint_start").unwrap(),
        CTRL_FINGERPRINT_RANGE.start as u8
    );
    assert_eq!(
        p.u8("uart.light_ctrl.fingerprint_end").unwrap(),
        CTRL_FINGERPRINT_RANGE.end as u8
    );
    assert_eq!(
        p.u8("uart.light_ctrl.ack_sno_start").unwrap(),
        SNO_RANGE.start as u8
    );
    assert_eq!(
        p.u8("uart.light_ctrl.ack_sno_end").unwrap(),
        SNO_RANGE.end as u8
    );

    let frame = bridge_send_frame();
    assert_eq!(
        fingerprint(&frame).len(),
        p.u8("uart.light_ctrl.fingerprint_len").unwrap() as usize
    );
    let sno = [0xaa, 0xbb, 0xcc];
    let ack = build_ack(&frame, sno);
    assert_eq!(ack.data[1], p.u8("uart.op.ack").unwrap());
    assert_eq!(ack.data[SNO_RANGE], sno);

    assert!(p.bool("uart.light_status.platform_enable").unwrap());
    assert!(p.bool("uart.light_status.zero_sno_ack").unwrap());
    assert!(p.bool("uart.light_status.enable_mesh_reporting").unwrap());
    assert!(p.bool("uart.light_status.enable_uart_reporting").unwrap());
    assert_eq!(p.u8("uart.node_status_entry_len").unwrap(), 3);
    assert_eq!(p.u8("uart.node_status_max_entries").unwrap(), 13);
    assert!(p.bool("uart.node_status.on_off_from_par0").unwrap());
}

#[test]
fn test_wait_for_received_message_returns_message() {
    reset();
    let mut msg = UartData {
        len: 1,
        data: [0; UART_DATA_LEN],
    };
    msg.data[0] = 0xAA;
    let expected_len = msg.len;
    let expected_data = msg.data;
    UART_RX_CHANNEL.try_send(msg).unwrap();

    let result = block_on(wait_for_received_message());

    assert_eq!(result.len, expected_len);
    assert_eq!(result.data, expected_data);
}

#[test]
fn test_wait_for_outgoing_message_returns_message() {
    reset();
    let mut msg = UartData {
        len: 2,
        data: [0; UART_DATA_LEN],
    };
    msg.data[0] = 0xAB;
    msg.data[1] = 0xCD;
    let expected_len = msg.len;
    let expected_data = msg.data;
    TX_CHANNEL.try_send(msg).unwrap();

    let result = block_on(wait_for_outgoing_message());

    assert_eq!(result.len, expected_len);
    assert_eq!(result.data, expected_data);
}

#[test]
fn test_wait_for_outgoing_message_waits_until_message_available() {
    reset();
    let future = wait_for_outgoing_message();
    let mut future = pin!(future);

    let mut cx = Context::from_waker(Waker::noop());

    assert!(matches!(future.as_mut().poll(&mut cx), Poll::Pending));

    let mut msg = UartData {
        len: UART_DATA_LEN as u32,
        data: [0; UART_DATA_LEN],
    };
    msg.data[0] = 0xEF;
    TX_CHANNEL.try_send(msg).unwrap();

    let poll_result = future.as_mut().poll(&mut cx);
    assert!(
        matches!(poll_result, Poll::Ready(_)),
        "future should be ready after message enqueued"
    );
    let Poll::Ready(result) = poll_result else {
        unreachable!()
    };
    assert_eq!(result.data[0], 0xEF);
}

#[test]
fn test_prepare_outgoing_message_updates_counter_crc_and_fingerprint() {
    reset();

    let mut msg = empty_frame();

    for (idx, byte) in msg.data[OUTGOING_FINGERPRINT_RANGE].iter_mut().enumerate() {
        *byte = (idx as u8) ^ 0xAA;
    }
    let ack_counter = prepare_outgoing_message(&mut msg);

    assert_eq!(ack_counter, 1);
    assert_eq!(msg.data[0], 1);

    let expected_crc = crc16(&msg.data[CRC_RANGE]);
    assert_eq!(msg.data[42], (expected_crc & 0xff) as u8);
    assert_eq!(msg.data[43], ((expected_crc >> 8) & 0xff) as u8);

    let expected_fingerprint = outgoing_fingerprint(&msg);
    let sent = UART_SENT_DEDUP.lock();
    assert_eq!(sent.len(), 1);
    assert_eq!(sent.front().unwrap(), &expected_fingerprint);
    drop(sent);

    assert_eq!(
        prepare_outgoing_message(&mut msg),
        2,
        "the counter advances once per outgoing frame"
    );
}

/// An ack that landed before the wait ends the frame on the first attempt:
/// no retransmit, no drop, and the in-flight flag is cleared again.
#[test]
fn test_send_with_retry_exits_when_ack_already_received() {
    reset();
    reset_fakes();
    UART_LAST_ACK.store(5, Ordering::Relaxed);

    let msg = empty_frame();

    block_on(send_with_retry(&msg, 5));

    assert_eq!(dma1_arms(), 1, "DMA1 must be triggered once");
    assert_eq!(
        UART_TX_RETRIES.load(Ordering::Relaxed),
        0,
        "a first-attempt ack must not count a retransmit"
    );
    assert_eq!(UART_TX_DROPPED.load(Ordering::Relaxed), 0);
    assert!(
        !UART_AWAITING_ACK.load(Ordering::Relaxed),
        "the in-flight flag must be cleared once the frame is acked"
    );
}

/// The retry loop re-arms DMA1 when the ack for its counter has not
/// arrived, and exits once it has.
///
/// The ack is delivered from a helper thread the moment the retransmission
/// is visible in the register write log. That is the same point a stub used
/// to inject it at (the second `write_reg_dma1_addr`), but observed through
/// the real PAC path: the accessor is a real write, so the delivery has to
/// come from outside the synchronous retry loop.
#[test]
fn test_send_with_retry_retransmits_until_ack_is_received() {
    reset();
    reset_fakes();
    UART_LAST_ACK.store(0, Ordering::Relaxed);
    INJECTED_AT_ARMS.store(0, Ordering::SeqCst);

    let injector = std::thread::spawn(|| {
        // The loop arms DMA1 within microseconds, so this normally returns
        // immediately. The bound exists so that a regression fails the
        // assertion below instead of leaving the retry loop spinning.
        for _ in 0..100_000 {
            if dma1_arms() >= 2 {
                break;
            }
            std::thread::yield_now();
        }
        // Latch the matching ack unconditionally, so the loop can always
        // finish even when it never retransmitted.
        INJECTED_AT_ARMS.store(dma1_arms(), Ordering::SeqCst);
        UART_LAST_ACK.store(1, Ordering::Relaxed);
    });

    let msg = empty_frame();

    // The first wait finds no ack (host mode: `try_take` -> Err) and
    // retransmits; the injected ack ends the loop.
    block_on(send_with_retry(&msg, 1));
    injector.join().expect("ack injector must not panic");

    assert!(
        INJECTED_AT_ARMS.load(Ordering::SeqCst) >= 2,
        "DMA1 must be re-armed when the ack for the sent counter is missing"
    );
}

/// A host that never acks costs exactly [`MAX_TX_ATTEMPTS`] transmits, then
/// the frame is dropped and the function returns so the send task can move
/// on to the next queued frame.
///
/// The host `wait_ack_or_timeout` takes the timeout branch immediately
/// (there is no time driver), so an unbounded retry loop would hang here.
#[test]
fn test_send_with_retry_drops_after_max_attempts() {
    reset();
    reset_fakes();
    UART_LAST_ACK.store(0, Ordering::Relaxed);

    let msg = empty_frame();

    block_on(send_with_retry(&msg, 1));

    assert_eq!(
        dma1_arms(),
        MAX_TX_ATTEMPTS as usize,
        "one transmit plus one per retransmit, then stop"
    );
    assert_eq!(
        UART_TX_RETRIES.load(Ordering::Relaxed),
        u32::from(MAX_TX_ATTEMPTS - 1),
        "retries count retransmits only"
    );
    assert_eq!(
        UART_TX_DROPPED.load(Ordering::Relaxed),
        1,
        "an exhausted frame is counted once"
    );
    assert!(
        !UART_AWAITING_ACK.load(Ordering::Relaxed),
        "a dropped frame must not leave the in-flight flag set"
    );
    assert_eq!(
        TX_CHANNEL.len(),
        0,
        "the transport must not queue a report of its own drop"
    );
}

/// A host that never acks must not amplify its own drop reports: the reported
/// frame is itself a frame on `TX_CHANNEL`, so it travels back through
/// `send_with_retry` and would be dropped and counted again, forever.
///
/// Two consecutive exhausted frames therefore count one drop episode.
#[test]
fn test_send_with_retry_counts_one_drop_per_unresponsive_episode() {
    reset();
    reset_fakes();
    UART_LAST_ACK.store(0, Ordering::Relaxed);

    let msg = empty_frame();

    block_on(send_with_retry(&msg, 1));
    block_on(send_with_retry(&msg, 2));

    assert_eq!(
        UART_TX_DROPPED.load(Ordering::Relaxed),
        1,
        "the second drop in the same unresponsive episode must not count again"
    );
    assert_eq!(TX_CHANNEL.len(), 0);
}

/// A matching ack proves the host is listening again, so the guard is
/// cleared and the next unresponsive episode counts its own drop.
#[test]
fn test_send_with_retry_matching_ack_rearms_drop_log() {
    reset();
    reset_fakes();
    UART_LAST_ACK.store(0, Ordering::Relaxed);

    let msg = empty_frame();

    block_on(send_with_retry(&msg, 1));
    assert_eq!(
        UART_TX_DROPPED.load(Ordering::Relaxed),
        1,
        "the first unresponsive episode counts one drop"
    );

    // Fast path: the ack for this counter is already latched.
    UART_LAST_ACK.store(2, Ordering::Relaxed);
    block_on(send_with_retry(&msg, 2));
    assert!(
        !UART_DROP_LOG_PENDING.load(Ordering::Relaxed),
        "a matching ack must re-arm the drop count"
    );

    // A fresh episode after the ack counts again.
    UART_LAST_ACK.store(0, Ordering::Relaxed);
    block_on(send_with_retry(&msg, 3));
    assert_eq!(
        UART_TX_DROPPED.load(Ordering::Relaxed),
        2,
        "a new episode after an ack counts again"
    );
}

/// `reset_for_test()` clears the drop guard, so one test's unresponsive
/// episode cannot silence the next test's drop count.
#[test]
fn test_reset_for_test_clears_drop_log_guard() {
    reset();
    UART_DROP_LOG_PENDING.store(true, Ordering::Relaxed);

    reset();

    assert!(
        !UART_DROP_LOG_PENDING.load(Ordering::Relaxed),
        "reset_for_test must clear the drop-log guard"
    );
}

/// An ack with no frame in flight is unsolicited: it is counted as late and
/// still latches `UART_LAST_ACK` for the fast path.
#[test]
fn test_ack_msg_counts_unsolicited_ack_as_late() {
    reset();

    let mut ack = empty_frame();
    ack.data[0] = 3;
    ack.data[1] = u8::from(UartMsg::Ack);

    block_on(ack_msg(&ack, &[0, 0, 0]));

    assert_eq!(UART_LATE_ACKS.load(Ordering::Relaxed), 1);
    assert_eq!(UART_LAST_ACK.load(Ordering::Relaxed), 3);
    assert_eq!(UART_ACK_SIGNAL.try_take(), Some(3));
}

/// An ack for a counter other than the frame in flight is stale: it is
/// counted as late even while a frame is awaiting its own ack.
#[test]
fn test_ack_msg_counts_stale_ack_as_late() {
    reset();
    UART_PENDING_COUNTER.store(7, Ordering::Relaxed);
    UART_AWAITING_ACK.store(true, Ordering::Relaxed);

    let mut ack = empty_frame();
    ack.data[0] = 6;
    ack.data[1] = u8::from(UartMsg::Ack);

    block_on(ack_msg(&ack, &[0, 0, 0]));

    assert_eq!(UART_LATE_ACKS.load(Ordering::Relaxed), 1);
    assert!(
        UART_AWAITING_ACK.load(Ordering::Relaxed),
        "ack_msg must not clear the in-flight flag; the retry loop owns it"
    );
}

/// An ack for the frame in flight is not late.
#[test]
fn test_ack_msg_matching_ack_is_not_late() {
    reset();
    UART_PENDING_COUNTER.store(7, Ordering::Relaxed);
    UART_AWAITING_ACK.store(true, Ordering::Relaxed);

    let mut ack = empty_frame();
    ack.data[0] = 7;
    ack.data[1] = u8::from(UartMsg::Ack);

    block_on(ack_msg(&ack, &[0, 0, 0]));

    assert_eq!(UART_LATE_ACKS.load(Ordering::Relaxed), 0);
    assert_eq!(UART_ACK_SIGNAL.try_take(), Some(7));
}

/// Tests that an incoming ack frame wakes a waiter parked on
/// `UART_ACK_SIGNAL`.
///
/// # Algorithm
///
/// 1. Reset the module state and pin `UART_ACK_SIGNAL.wait()`
/// 2. Poll once with a noop waker: must be `Pending`
/// 3. Feed an ack frame (`data[1] == 0xff`) through `ack_msg`
/// 4. Poll again: must be `Ready` with the acked counter
#[test]
fn test_ack_signal_wakes_waiter_after_ack_msg() {
    reset();
    let future = UART_ACK_SIGNAL.wait();
    let mut future = pin!(future);

    let mut cx = Context::from_waker(Waker::noop());

    assert!(
        matches!(future.as_mut().poll(&mut cx), Poll::Pending),
        "ack_signal should start unsignalled"
    );

    let expected = 3u8;
    let mut ack = empty_frame();
    ack.data[0] = expected;
    ack.data[1] = u8::from(UartMsg::Ack);

    block_on(ack_msg(&ack, &[0, 0, 0]));

    let poll_result = future.as_mut().poll(&mut cx);
    assert!(
        matches!(poll_result, Poll::Ready(_)),
        "future should be ready after the ack frame is handled"
    );
    let Poll::Ready(result) = poll_result else {
        unreachable!()
    };
    assert_eq!(result, expected);
    assert_eq!(UART_LAST_ACK.load(Ordering::Relaxed), expected);
}

#[test]
fn test_record_sent_fingerprint_evicts_oldest_when_full() {
    reset();

    {
        let mut sent = UART_SENT_DEDUP.lock();
        for value in 0..12u8 {
            sent.push_back([value; 15]).unwrap();
        }
    }

    let new_fingerprint = [0xAA; 15];

    record_sent_fingerprint(new_fingerprint);

    let sent = UART_SENT_DEDUP.lock();
    assert_eq!(sent.len(), 12);
    assert_eq!(sent.front().unwrap(), &[1u8; 15]);
    assert_eq!(sent.back().unwrap(), &new_fingerprint);
}

/// Tests the send_message function when the channel has space.
///
/// This test verifies that send_message correctly adds a message to the send queue
/// when there's space available.
///
/// # Algorithm
///
/// 1. Reset the module state with an empty send channel
/// 2. Create a test message
/// 3. Call send_message with the test message
/// 4. Verify the function returns Ok(()) (message accepted)
#[test]
fn test_send_message_with_space() {
    reset();

    let msg = empty_frame();

    let result = crate::uart::send_message(&msg);

    assert!(result.is_ok());
    assert_eq!(TX_CHANNEL.len(), 1);
}

/// Tests the send_message function when the channel is full.
///
/// This test verifies that send_message correctly rejects messages
/// when the send channel is full.
///
/// # Algorithm
///
/// 1. Reset the module state
/// 2. Fill the send channel to capacity
/// 3. Try to send one more message
/// 4. Verify the function returns Err(()) (message rejected)
#[test]
fn test_send_message_when_full() {
    reset();

    let msg = empty_frame();

    for _ in 0..TX_CAPACITY {
        let result = crate::uart::send_message(&msg);
        assert!(result.is_ok());
    }

    let result = crate::uart::send_message(&msg);

    assert!(result.is_err());
    assert_eq!(TX_CHANNEL.len(), TX_CAPACITY);
    assert_eq!(
        crate::uart::queues::dropped_tx(),
        1,
        "a rejected frame is counted by the queue"
    );
}

/// Tests that a fresh module state has not signalled the started signal.
#[test]
fn test_started_signal_not_signaled_before_first_frame() {
    reset();

    assert!(!UART_STARTED_SIGNAL.signaled());
}

/// The first valid frame latches host-attached, and only the first: the bridge
/// runs its start-up policy exactly once.
///
/// `mark_host_first_frame` replaced a `portable-atomic` test-and-set with a
/// masked critical section, so this is the test that keeps "exactly once" true.
#[test]
fn test_mark_host_first_frame_latches_once() {
    reset();

    assert!(
        mark_host_first_frame(),
        "the first valid frame must report that it started the bridge"
    );
    assert!(
        UART_SENDER_STARTED.load(Ordering::Relaxed),
        "the latch must stay set once a host has spoken"
    );
    assert!(
        !mark_host_first_frame(),
        "a later frame must not start the bridge again"
    );
}

/// Tests that `reset_for_test()` restores every observable module static.
#[test]
fn test_reset_for_test_restores_defaults() {
    reset();

    // Dirty every static a test can reach.
    UART_SENT_DEDUP.lock().push_back([1u8; 15]).unwrap();
    UART_SENDER_STARTED.store(true, Ordering::Relaxed);
    UART_LAST_ACK.store(7, Ordering::Relaxed);
    UART_RX_DROPPED.store(3, Ordering::Relaxed);
    UART_TX_RETRIES.store(2, Ordering::Relaxed);
    UART_TX_DROPPED.store(1, Ordering::Relaxed);
    UART_LATE_ACKS.store(4, Ordering::Relaxed);
    UART_PENDING_COUNTER.store(9, Ordering::Relaxed);
    UART_AWAITING_ACK.store(true, Ordering::Relaxed);
    UART_DROP_LOG_PENDING.store(true, Ordering::Relaxed);
    UART_ACK_COUNTER.store(5, Ordering::Relaxed);
    UART_STARTED_SIGNAL.signal(());
    UART_ACK_SIGNAL.signal(1);
    UART_TX_DONE.signal(());
    UART_RX_CHANNEL.try_send(empty_frame()).unwrap();
    crate::uart::send_message(&empty_frame()).unwrap();

    reset();

    assert!(!UART_SENDER_STARTED.load(Ordering::Relaxed));
    assert!(!UART_STARTED_SIGNAL.signaled());
    assert_eq!(UART_LAST_ACK.load(Ordering::Relaxed), 0);
    assert_eq!(UART_RX_DROPPED.load(Ordering::Relaxed), 0);
    assert_eq!(UART_TX_RETRIES.load(Ordering::Relaxed), 0);
    assert_eq!(UART_TX_DROPPED.load(Ordering::Relaxed), 0);
    assert_eq!(UART_LATE_ACKS.load(Ordering::Relaxed), 0);
    assert_eq!(UART_PENDING_COUNTER.load(Ordering::Relaxed), 0);
    assert!(!UART_AWAITING_ACK.load(Ordering::Relaxed));
    assert!(!UART_DROP_LOG_PENDING.load(Ordering::Relaxed));
    assert_eq!(UART_ACK_COUNTER.load(Ordering::Relaxed), 0);
    assert!(UART_ACK_SIGNAL.try_take().is_none());
    assert!(UART_TX_DONE.try_take().is_none());
    assert_eq!(UART_RX_CHANNEL.len(), 0);
    assert!(UART_SENT_DEDUP.lock().is_empty());
    assert_eq!(TX_CHANNEL.len(), 0);
    assert!(!UART_HW.lock().is_tx_busy());
}

/// The idle `uart_send_async` path arms DMA1 exactly once and returns.
#[test]
fn test_uart_send_async_starts_when_idle() {
    reset();
    reset_fakes();

    let msg = empty_frame();

    block_on(uart_send_async(&msg));

    assert_eq!(dma1_arms(), 1, "DMA1 must be triggered once");
    assert!(UART_HW.lock().is_tx_busy());
}

/// A TX that never completes must not livelock the sender: after the
/// deadline `uart_send_async` force-starts DMA1 and returns.
///
/// The host `wait_tx_done` takes the timeout branch immediately (there is
/// no time driver), so this test would hang forever if the loop could spin.
#[test]
fn test_uart_send_async_timeout_force_starts_dma1() {
    reset();
    reset_fakes();

    // Pretend the previous transfer is still in flight and its TX-complete
    // interrupt never arrives.
    UART_HW.lock().start_tx_unchecked(&empty_frame());
    assert!(UART_HW.lock().is_tx_busy());

    let msg = empty_frame();

    block_on(uart_send_async(&msg));

    // One arm for the stuck transfer, one forced arm by the timeout branch.
    assert_eq!(
        dma1_arms(),
        2,
        "DMA1 must be triggered once per retransmission"
    );
    assert!(UART_HW.lock().is_tx_busy());
}

/// A TX-complete interrupt clears the busy flag and wakes an async sender.
#[test]
fn test_take_rx_and_ack_tx_irq_tx_complete_clears_busy_and_signals_tx_done() {
    reset();
    reset_fakes();
    // `take_rx_and_ack_tx_irq` reads the DMA/UART flag register through the
    // real `get_and_clear_irq_source`, which writes the value back to clear
    // it.
    FakeMmio::set_reg8(REG_DMA_RX_RDY0, UartIrqMask::Tx as u8);

    UART_HW.lock().start_tx_unchecked(&empty_frame());
    assert!(UART_HW.lock().is_tx_busy());

    take_rx_and_ack_tx_irq();

    assert!(!UART_HW.lock().is_tx_busy());
    assert!(UART_TX_DONE.try_take().is_some());
    assert_eq!(
        FakeMmio::writes()
            .into_iter()
            .filter(|w| w.addr == REG_DMA_RX_RDY0 | REG_BASE_ADDR
                && w.value == u32::from(UartIrqMask::Tx as u8))
            .count(),
        1,
        "the TX flag must be cleared exactly once"
    );
}

/// An RX-complete interrupt queues the **raw** frame: no CRC check, no
/// bridge start-up and no command dispatch happen on the interrupt stack.
///
/// # Algorithm
///
/// 1. Reset; put a frame with a deliberately invalid CRC in the DMA buffer
/// 2. Raise the RX flag and call `take_rx_and_ack_tx_irq`
/// 3. The frame is in `UART_RX_CHANNEL` byte for byte and the bridge is still
///    unstarted
#[test]
fn test_take_rx_and_ack_tx_irq_pushes_raw_frame_without_crc_or_dispatch() {
    reset();
    reset_fakes();
    let mut frame = frame_with_valid_crc();
    frame.data[42] ^= 0xff;
    UART_HW.lock().rx_data_buf = frame;

    // `take_rx_and_ack_tx_irq` reads the DMA/UART flag register through the
    // real `get_and_clear_irq_source`, which writes the value back to clear
    // it.
    FakeMmio::set_reg8(REG_DMA_RX_RDY0, UartIrqMask::Rx as u8);

    take_rx_and_ack_tx_irq();

    let received = UART_RX_CHANNEL.try_receive().unwrap();
    assert_eq!(received.data, frame.data);
    assert!(!UART_SENDER_STARTED.load(Ordering::Relaxed));
    assert!(!UART_STARTED_SIGNAL.signaled());
    assert_eq!(
        FakeMmio::writes()
            .into_iter()
            .filter(|w| w.addr == REG_DMA_RX_RDY0 | REG_BASE_ADDR
                && w.value == u32::from(UartIrqMask::Rx as u8))
            .count(),
        1,
        "the RX flag must be cleared exactly once"
    );
}

/// A full RX channel costs a counter bump in the ISR, not a log line.
///
/// # Algorithm
///
/// 1. Reset; fill `UART_RX_CHANNEL` to its 12-slot capacity
/// 2. Raise the RX flag with a frame in the DMA buffer and call the ISR body
/// 3. `dropped_rx()` is 1, the channel still holds 12 frames, and
///    `TX_CHANNEL` is untouched: the drop report belongs to the firmware main
///    loop, so no sink is reachable from the IRQ
#[test]
fn test_take_rx_and_ack_tx_irq_counts_drop_when_channel_full() {
    reset();
    reset_fakes();
    let frame = frame_with_valid_crc();
    for _ in 0..12 {
        UART_RX_CHANNEL.try_send(frame).unwrap();
    }
    UART_HW.lock().rx_data_buf = frame;

    FakeMmio::set_reg8(REG_DMA_RX_RDY0, UartIrqMask::Rx as u8);

    take_rx_and_ack_tx_irq();

    assert_eq!(dropped_rx(), 1);
    assert_eq!(UART_RX_CHANNEL.len(), 12);
    assert_eq!(
        TX_CHANNEL.len(),
        0,
        "the ISR must not log; the drop report belongs to the firmware main loop"
    );
}

/// The RX drop counter rises by exactly one per rejected frame and stops
/// moving once the channel has room again.
///
/// [`test_take_rx_and_ack_tx_irq_counts_drop_when_channel_full`] pins a
/// single rejection; this test pins the counter's shape across repeated
/// rejections and the recovery after a drain.
///
/// # Algorithm
///
/// 1. Reset, fill `UART_RX_CHANNEL` to its 12-slot capacity
/// 2. Raise the RX flag with a frame in the DMA buffer and call the ISR body
///    five times, asserting `dropped_rx()` equals the call ordinal after
///    every call
/// 3. Drain one slot, assert the next `try_send` succeeds and the counter is
///    unchanged
#[test]
fn test_uart_rx_channel_drop_counter_monotonic_and_recovers_after_drain() {
    reset();
    reset_fakes();
    let frame = frame_with_valid_crc();
    for _ in 0..12 {
        UART_RX_CHANNEL.try_send(frame).unwrap();
    }
    UART_HW.lock().rx_data_buf = frame;

    for n in 1..=5 {
        // The flag is write-1-to-clear, so it must be raised every round.
        FakeMmio::set_reg8(REG_DMA_RX_RDY0, UartIrqMask::Rx as u8);
        take_rx_and_ack_tx_irq();
        assert_eq!(dropped_rx(), n);
    }

    assert!(UART_RX_CHANNEL.try_receive().is_ok());
    assert!(UART_RX_CHANNEL.try_send(frame).is_ok());
    assert_eq!(dropped_rx(), 5);
}

/// The panic sink arms DMA1 synchronously and does not touch the queue.
#[test]
fn test_send_sync_panic_starts_dma1() {
    reset();
    reset_fakes();

    let msg = empty_frame();

    send_sync_panic(&msg);

    assert_eq!(dma1_arms(), 1, "DMA1 must be triggered once");
    assert!(UART_HW.lock().is_tx_busy());
    assert_eq!(TX_CHANNEL.len(), 0);
}

/// The ACK frame built for a command carries the sequence number the dispatch
/// assigned at `SNO_RANGE` (`2..5`), with a valid CRC.
#[test]
fn test_ack_frame_carries_the_dispatch_sno_at_sno_range() {
    reset();

    let msg = bridge_send_frame();
    let sno = [4, 5, 6];

    let ack = build_ack(&msg, sno);

    assert_eq!(ack.data[SNO_RANGE], sno);
    assert_eq!(ack.data[2], 4);
    assert_eq!(ack.data[4], 6);
    assert_eq!(ack.data[1], u8::from(UartMsg::Ack));
    assert!(verify_crc(&ack), "the ack must carry a valid CRC");
}
