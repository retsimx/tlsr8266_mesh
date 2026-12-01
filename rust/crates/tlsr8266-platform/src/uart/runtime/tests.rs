//! Host tests for [`super`]: one receive and one transmit iteration, driven
//! directly.

use super::*;
use core::future::Future;
use core::pin::pin;
use core::task::{Context, Poll, Waker};

use mesh_protocol::uart::{
    compute_crc, verify_crc, UartData, UartMsg, UART_DATA_LEN, UART_PAYLOAD_OFFSET,
};
use tlsr8266_hal::mcu::clock::fake_clock;
use tlsr8266_radio::host_mmio::{FakeMmio, REG_BASE_ADDR};
use tlsr8266_radio::{GattReadOutcome, GattReadRequest, GattWriteOutcome, GattWriteRequest};

use crate::api::{
    MeshRequest, MeshResponse, PlatformEvent, ProductAttribute, ProductResult, RebootIndication,
    StatusRequest, StatusResponse, UartRequest, UartResponse,
};
use crate::mesh::{addressing, node, observations};
use crate::ota::test_product::TestProduct;
use crate::uart::protocol::MSG_TYPE_INDEX;

/// `reg_dma_tx_rdy0`: write to trigger the DMA1 transfer.
const REG_DMA_TX_RDY0: u32 = 0x524;

/// Wire byte of the status-refresh opcode.
const STATUS_REFRESH: u8 = UartMsg::LightStatus as u8;

/// First opcode of the product-local range.
const PRODUCT_OP: u8 = 0x80;

/// The three bytes [`ReplyProduct`] answers with.
const REPLY_BYTES: [u8; 3] = [0xB0, 0xB1, 0xB2];

/// A product that answers every UART request, so the reply path is exercised.
struct ReplyProduct;

impl Product for ReplyProduct {
    type GattId = ();

    const PROFILE: &'static [ProductAttribute<Self::GattId>] = &[];

    fn on_mesh(_request: MeshRequest<'_>, _response: &mut MeshResponse) -> ProductResult {
        ProductResult::Ignored
    }

    fn on_uart(_request: UartRequest<'_>, response: &mut UartResponse) -> ProductResult {
        response.payload[..REPLY_BYTES.len()].copy_from_slice(&REPLY_BYTES);
        response.len = REPLY_BYTES.len() as u8;
        ProductResult::Reply
    }

    fn on_gatt_read(_id: Self::GattId, _request: GattReadRequest<'_>) -> GattReadOutcome {
        GattReadOutcome::Value(0)
    }

    fn on_gatt_write(_id: Self::GattId, _request: GattWriteRequest<'_>) -> GattWriteOutcome {
        GattWriteOutcome::Accepted
    }

    fn on_status(_request: StatusRequest, _response: &mut StatusResponse) -> ProductResult {
        ProductResult::Ignored
    }

    fn on_event(_event: PlatformEvent) {}

    fn on_pre_reboot(_indication: RebootIndication) {}
}

/// Number of DMA1 transmit triggers, i.e. `start_tx_unchecked` arms.
fn dma1_arms() -> usize {
    FakeMmio::writes()
        .into_iter()
        .filter(|w| w.addr == REG_DMA_TX_RDY0 | REG_BASE_ADDR)
        .count()
}

fn reset() {
    FakeMmio::reset();
    fake_clock::reset();
    crate::uart::reset_for_test();
    crate::mesh::queues::reset_for_test();
    addressing::set_device_address(0);
    node::reset_for_test();
}

fn empty_frame() -> UartData {
    UartData {
        len: UART_DATA_LEN as u32,
        data: [0; UART_DATA_LEN],
    }
}

/// Poll one future with a no-op waker; only used where completion is guaranteed
/// (the channel already holds the frame).
fn block_on<F: Future>(future: F) -> F::Output {
    let mut future = pin!(future);
    let mut context = Context::from_waker(Waker::noop());
    loop {
        if let Poll::Ready(value) = future.as_mut().poll(&mut context) {
            return value;
        }
    }
}

/// An invalid-CRC frame is neither ACKed nor allowed to start the bridge.
#[test]
fn test_invalid_crc_frame_is_not_acked_and_does_not_start_the_bridge() {
    reset();

    let mut frame = empty_frame();
    for (index, byte) in frame.data.iter_mut().take(42).enumerate() {
        *byte = index as u8;
    }
    compute_crc(&mut frame);
    frame.data[42] ^= 0xff;
    transport::UART_RX_CHANNEL.try_send(frame).unwrap();

    block_on(uart_rx_iteration::<TestProduct>());

    assert_eq!(dma1_arms(), 0, "an invalid frame is never acknowledged");
    assert!(
        !observations::host_started(),
        "an invalid frame must not attach the host"
    );
    assert!(!transport::UART_STARTED_SIGNAL.signaled());
    assert_eq!(queues::TX_CHANNEL.len(), 0);
}

/// A valid frame attaches the host, runs the frame's policy and is ACKed on the
/// direct DMA path.
#[test]
fn test_valid_frame_attaches_the_host_and_is_acknowledged() {
    reset();

    let mut frame = empty_frame();
    frame.data[MSG_TYPE_INDEX] = STATUS_REFRESH;
    compute_crc(&mut frame);
    transport::UART_RX_CHANNEL.try_send(frame).unwrap();

    block_on(uart_rx_iteration::<TestProduct>());

    assert!(
        observations::host_started(),
        "the first frame attaches the host"
    );
    assert!(observations::enabled(), "the refresh enables reporting");
    assert_eq!(dma1_arms(), 1, "the ACK is armed on DMA1 exactly once");
    assert!(transport::UART_STARTED_SIGNAL.signaled());
}

/// One transmit iteration drains one queued frame, stamps it and transmits it.
///
/// A host build has no time driver, so the ACK wait takes its timeout branch at
/// once and the frame costs exactly [`transport::MAX_TX_ATTEMPTS`] transmits
/// before it is counted as dropped — the same shape the transport test pins.
#[test]
fn test_tx_iteration_drains_one_queued_frame() {
    reset();
    queues::enqueue_tx(&empty_frame());
    assert_eq!(queues::TX_CHANNEL.len(), 1);

    block_on(uart_tx_iteration());

    assert_eq!(
        queues::TX_CHANNEL.len(),
        0,
        "one iteration drains one frame"
    );
    assert_eq!(
        dma1_arms(),
        transport::MAX_TX_ATTEMPTS as usize,
        "the unfetched ACK expires after the full attempt budget"
    );
    assert_eq!(transport::tx_dropped(), 1, "the episode is counted once");

    // The stamp is transport state now: the iteration consumed counter 1, so the
    // next outgoing frame must take 2.
    let mut probe = empty_frame();
    assert_eq!(
        transport::prepare_outgoing_message(&mut probe),
        2,
        "the iteration advanced the outgoing frame counter"
    );
}

/// A product reply is queued for the sender with the request's opcode and the
/// response bytes, and does not displace the request's own ACK: the reply takes
/// the queued path, the ACK the direct DMA path.
#[test]
fn test_product_reply_is_queued_and_the_request_is_still_acknowledged() {
    reset();

    let mut frame = empty_frame();
    frame.data[MSG_TYPE_INDEX] = PRODUCT_OP;
    compute_crc(&mut frame);
    transport::UART_RX_CHANNEL.try_send(frame).unwrap();

    block_on(uart_rx_iteration::<ReplyProduct>());

    assert_eq!(
        queues::TX_CHANNEL.len(),
        1,
        "the reply is queued for the sender task"
    );
    let reply = queues::TX_CHANNEL.try_receive().expect("one reply frame");
    assert_eq!(reply.len, UART_DATA_LEN as u32);
    assert_eq!(
        reply.data[MSG_TYPE_INDEX], PRODUCT_OP,
        "the reply carries the request's opcode"
    );
    assert_eq!(
        &reply.data[UART_PAYLOAD_OFFSET..UART_PAYLOAD_OFFSET + REPLY_BYTES.len()],
        &REPLY_BYTES
    );
    assert!(
        verify_crc(&reply),
        "the queued reply must carry a valid CRC"
    );
    assert_eq!(dma1_arms(), 1, "the ACK is armed on DMA1 exactly once");
}
