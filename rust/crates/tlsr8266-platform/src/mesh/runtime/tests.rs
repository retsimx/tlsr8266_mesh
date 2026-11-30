//! Host tests for [`super`]: moved verbatim from `runtime/mod.rs`.

use super::*;
use core::future::Future;
use core::pin::pin;
use core::sync::atomic::{AtomicU32, Ordering};
use core::task::{Context, Poll, Waker};

use mesh_protocol::packet_types::{PacketAttCmd, PacketAttValue, PacketAttWrite, PacketL2capHead};
use tlsr8266_hal::drivers::flash::fake_flash::FakeFlash;
use tlsr8266_hal::mcu::clock::fake_clock;
use tlsr8266_radio::host_mmio::FakeMmio;
use tlsr8266_radio::{FrameIngressTag, RadioFrame};

use crate::api::{
    MeshRequest, MeshResponse, PlatformEvent, ProductAttribute, ProductResult, RebootIndication,
    StatusRequest, StatusResponse, UartRequest, UartResponse,
};
use crate::mesh::addressing;

/// The node this device is in these tests.
const DEVICE: u16 = 0x1234;
/// `reg_rnd_number`: the hardware entropy source `rand()` XORs in.
const REG_RND_NUMBER: u32 = 0x448;
/// `reg_rf_channel`: written once per `set_ble_channel` hop.
const REG_RF_CHANNEL: u32 = 0x40d;
/// Vendor mesh channel id carried by bridged commands.
const MESH_VENDOR_CHANNEL: u16 = 0xff03;

static MESH_CALLS: AtomicU32 = AtomicU32::new(0);

struct TestProduct;

impl Product for TestProduct {
    type GattId = ();

    const PROFILE: &'static [ProductAttribute<Self::GattId>] = &[];

    fn on_mesh(_request: MeshRequest<'_>, _response: &mut MeshResponse) -> ProductResult {
        MESH_CALLS.fetch_add(1, Ordering::Relaxed);
        ProductResult::Ignored
    }

    fn on_uart(_request: UartRequest<'_>, _response: &mut UartResponse) -> ProductResult {
        ProductResult::Ignored
    }

    fn on_gatt_read(
        _id: Self::GattId,
        _request: tlsr8266_radio::GattReadRequest<'_>,
    ) -> tlsr8266_radio::GattReadOutcome {
        tlsr8266_radio::GattReadOutcome::Value(0)
    }

    fn on_gatt_write(
        _id: Self::GattId,
        _request: tlsr8266_radio::GattWriteRequest<'_>,
    ) -> tlsr8266_radio::GattWriteOutcome {
        tlsr8266_radio::GattWriteOutcome::Accepted
    }

    fn on_status(_request: StatusRequest, _response: &mut StatusResponse) -> ProductResult {
        ProductResult::Ignored
    }

    fn on_event(_event: PlatformEvent) {}

    fn on_pre_reboot(_indication: RebootIndication) {}
}

/// Every process-wide input the runtime reads or writes starts clean.
fn reset() {
    fake_clock::reset();
    FakeMmio::reset();
    FakeFlash::reset();
    tlsr8266_radio::reset_radio_state_for_test();
    queues::reset_for_test();
    crate::mesh::codec::reset_for_test();
    crate::mesh::node::reset_for_test();
    crate::mesh::response::reset_for_test();
    crate::window::stop_status_window();
    crate::mesh::security::reset_security_state_for_test();
    crate::mesh::router::reset_for_test();
    crate::mesh::observations::reset_for_test();
    tlsr8266_radio::queues::reset_for_test();
    addressing::reset_for_test();
    addressing::set_device_address(DEVICE);
    MESH_CALLS.store(0, Ordering::Relaxed);
    // A host is attached, so the report-only paths emit their observation.
    crate::mesh::observations::set_host_started(true);
    LAST_TX_PACKET.lock().take();
}

/// Number of writes the MMIO bank recorded at `offset`.
fn writes_at(offset: u32) -> usize {
    FakeMmio::writes()
        .iter()
        .filter(|write| write.addr == offset | tlsr8266_radio::host_mmio::REG_BASE_ADDR)
        .count()
}

/// A plain mesh packet addressed from `src` to `dst`.
fn packet(src: u16, dst: u16, sno: [u8; 3]) -> Packet {
    Packet {
        att_cmd: PacketAttCmd {
            head: PacketL2capHead::default(),
            opcode: 0,
            handle: 0,
            handle1: 0,
            value: PacketAttValue {
                sno,
                src: src.to_le_bytes(),
                dst: dst.to_le_bytes(),
                val: [0; 23],
            },
        },
    }
}

/// A mesh command frame the router accepts on the auxiliary path.
fn command_frame(src: u16, dst: u16, op: u8, sno: [u8; 3]) -> Packet {
    let vendor = tlsr8266_radio::radio_config().vendor_id.to_le_bytes();
    let mut packet = Packet {
        att_write: PacketAttWrite {
            head: PacketL2capHead {
                dma_len: 0x27,
                _type: 2,
                rf_len: 0x25,
                l2cap_len: 0x21,
                chan_id: MESH_VENDOR_CHANNEL,
            },
            opcode: 0x12,
            handle: 21,
            ..Default::default()
        },
    };
    {
        let value = &mut packet.att_write_mut().value;
        value.sno = sno;
        value.src = src.to_le_bytes();
        value.dst = dst.to_le_bytes();
        value.val[0] = op | 0xc0;
        value.val[1] = vendor[0];
        value.val[2] = vendor[1];
    }
    packet
}

/// Poll one future with a no-op waker; only used where completion is
/// guaranteed (the queue or channel already holds the item being awaited).
fn block_on<F: Future>(future: F) -> F::Output {
    let mut future = pin!(future);
    let mut context = Context::from_waker(Waker::noop());
    loop {
        if let Poll::Ready(value) = future.as_mut().poll(&mut context) {
            return value;
        }
    }
}

/// Poll once and report whether the future is still parked.
fn pending<F: Future<Output = ()>>(mut future: core::pin::Pin<&mut F>) -> bool {
    let mut context = Context::from_waker(Waker::noop());
    matches!(future.as_mut().poll(&mut context), Poll::Pending)
}

#[test]
fn tx_empty_scan_parks_on_the_wake_signal() {
    reset();

    let mut iteration = pin!(mesh_tx_iteration::<TestProduct>());
    assert!(pending(iteration.as_mut()), "an empty queue parks");

    assert!(queues::enqueue_mesh_tx(
        &packet(0x10, 0x20, [1, 0, 0]),
        0,
        0
    ));
    assert!(!pending(iteration.as_mut()), "the push releases the wake");
    assert_eq!(
        queues::tx_len_for_test(),
        1,
        "the woken iteration only restarts the scan"
    );
}

#[test]
fn tx_wait_scan_parks_on_the_earliest_deadline() {
    reset();

    let far = packet(0x10, 0x20, [1, 0, 0]);
    assert!(queues::enqueue_mesh_tx(&far, u64::MAX / 2, 0));

    let mut iteration = pin!(mesh_tx_iteration::<TestProduct>());
    assert!(pending(iteration.as_mut()), "a future deadline parks");
    assert_eq!(queues::tx_len_for_test(), 1, "nothing was consumed");

    let ready = packet(0x30, 0x40, [2, 0, 0]);
    assert!(queues::enqueue_mesh_tx(&ready, 0, 0));
    assert!(!pending(iteration.as_mut()), "the wake releases the wait");
    assert_eq!(queues::tx_len_for_test(), 2, "the rescan is the next pass");
}

#[test]
fn tx_ready_packet_transmits_on_every_listen_channel() {
    reset();

    assert!(queues::enqueue_mesh_tx(
        &packet(0x10, 0x20, [1, 0, 0]),
        0,
        0
    ));
    block_on(mesh_tx_iteration::<TestProduct>());

    assert_eq!(queues::tx_len_for_test(), 0, "the packet was popped");
    assert_eq!(
        writes_at(REG_RF_CHANNEL),
        tlsr8266_radio::ble::flash_config::SYS_CHN_LISTEN.len(),
        "one channel hop per listen channel"
    );
}

#[test]
fn tx_self_addressed_packet_is_report_only() {
    reset();

    let report = packet(DEVICE, DEVICE, [1, 2, 3]);
    assert!(queues::enqueue_mesh_tx(&report, 0, 0));

    block_on(mesh_tx_iteration::<TestProduct>());

    let observed = tlsr8266_radio::queues::UART_TX_CHANNEL
        .try_receive()
        .expect("the host saw the report-only packet");
    assert_eq!(&observed.data[6..8], &DEVICE.to_le_bytes());
    assert_eq!(&observed.data[8..10], &DEVICE.to_le_bytes());
    assert_eq!(
        tlsr8266_radio::queues::UART_TX_CHANNEL.len(),
        0,
        "the host saw it once"
    );
    assert_eq!(queues::tx_len_for_test(), 0, "report-only is not re-queued");
    assert_eq!(writes_at(REG_RF_CHANNEL), 0, "report-only never transmits");
}

#[test]
fn tx_retransmission_requeues_with_the_congestion_delay() {
    reset();

    assert!(queues::enqueue_mesh_tx(
        &packet(0x10, 0x20, [1, 0, 0]),
        0,
        1
    ));

    // 0x03E8 ^ 0x5555 = 0x56BD; 0x56BD % 16 == 13 -> 8000 - 13 * 500 = 1500 us.
    fake_clock::set_ticks(1000);
    FakeMmio::set_reg16(REG_RND_NUMBER, 0x5555);

    block_on(mesh_tx_iteration::<TestProduct>());

    assert_eq!(
        writes_at(REG_RF_CHANNEL),
        tlsr8266_radio::ble::flash_config::SYS_CHN_LISTEN.len()
    );
    let queued = queues::MESH_TX_QUEUE.lock();
    assert_eq!(queued.len(), 1, "the retransmission is re-queued");
    assert_eq!(queued[0].send_count, 0);
    assert_eq!(
        queued[0].delay,
        1000 + 1500 * u64::from(tlsr8266_hal::mcu::clock::CLOCK_SYS_CLOCK_1US),
        "congestion delay must stay 8000 - (rand % 16) * 500 us past the clock"
    );
}

#[test]
fn tx_security_sets_the_encrypted_flag_and_encrypts() {
    reset();
    crate::mesh::security::set_security_enabled(true);

    let clear = command_frame(0x10, 0x20, 0x30, [1, 2, 3]);
    let plaintext = clear.att_cmd().value.val;
    assert!(queues::enqueue_mesh_tx(&clear, 0, 0));

    block_on(mesh_tx_iteration::<TestProduct>());

    let sent = last_tx_packet_for_test().expect("a transmitted packet");
    assert_ne!(
        sent.head()._type & MESH_ENCRYPTED_FLAG,
        0,
        "bit 7 marks an encrypted frame"
    );
    assert_ne!(
        sent.att_cmd().value.val,
        plaintext,
        "the payload must be encrypted in place"
    );
    assert_eq!(sent.mesh().src_tx, DEVICE, "the source is restamped");
}

#[test]
fn rx_iteration_routes_a_submitted_frame() {
    reset();

    let frame = RadioFrame {
        tag: FrameIngressTag::RfValidatedAux,
        rf_validated: true,
        packet: command_frame(0x20, DEVICE, 0x30, [4, 5, 6]),
    };
    assert!(queues::submit_frame(frame));

    block_on(mesh_rx_iteration::<TestProduct>());

    assert_eq!(queues::MESH_RX_CHANNEL.len(), 0, "the frame was consumed");
    assert_eq!(MESH_CALLS.load(Ordering::Relaxed), 1, "local delivery");
    let observed = tlsr8266_radio::queues::UART_TX_CHANNEL
        .try_receive()
        .expect("the host saw the routed frame");
    assert_eq!(&observed.data[6..8], &0x20u16.to_le_bytes());
    assert_eq!(&observed.data[8..10], &DEVICE.to_le_bytes());
    assert_eq!(
        tlsr8266_radio::queues::UART_TX_CHANNEL.len(),
        0,
        "the host saw it once"
    );
}
