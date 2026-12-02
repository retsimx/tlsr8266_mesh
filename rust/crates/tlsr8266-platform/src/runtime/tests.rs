//! Host tests for [`super`]: the panic-report task and the drop reporters.

use super::*;
use core::future::Future;
use core::pin::pin;
use core::task::{Context, Poll, Waker};

use mesh_protocol::legacy::platform::LGT_PANIC_MSG;
use mesh_protocol::uart::{UartData, UartMsg, UART_DATA_LEN};
use tlsr8266_hal::drivers::flash::fake_flash::FakeFlash;
use tlsr8266_hal::mcu::clock::fake_clock;

use crate::config::{PANIC_SECTOR, PANIC_VALID_FLAG};
use crate::runtime::drops::DropDelta;

use super::drops;

/// Poll one future with a no-op waker; only used where completion is
/// guaranteed (the panic record is in flash, or the queue already holds the
/// item being awaited).
fn block_on<F: Future>(future: F) -> F::Output {
    let mut future = pin!(future);
    let mut context = Context::from_waker(Waker::noop());
    loop {
        if let Poll::Ready(value) = future.as_mut().poll(&mut context) {
            return value;
        }
    }
}

/// Frames the logging sink queued on the platform transport, in order.
fn log_frames() -> std::vec::Vec<UartData> {
    let mut frames = std::vec::Vec::new();
    while let Ok(frame) = crate::uart::queues::TX_CHANNEL.try_receive() {
        frames.push(frame);
    }
    frames
}

/// One `PrintMessage` frame carrying `bytes`.
fn expected_print(bytes: &[u8]) -> UartData {
    let mut message = UartData {
        len: UART_DATA_LEN as u32,
        data: [0; UART_DATA_LEN],
    };
    message.data[2] = UartMsg::PrintMessage as u8;
    message.data[3..3 + bytes.len()].copy_from_slice(bytes);
    message
}

/// Seed the panic-info sector with the layout `write_panic_bytes` produces:
/// valid flag at `+0`, `len` at `+1`, `body` at `+3`.
fn seed_panic_info(body: &[u8], len: u16) {
    FakeFlash::write_slice(PANIC_SECTOR, &[PANIC_VALID_FLAG]);
    FakeFlash::write_slice(PANIC_SECTOR + 1, &len.to_le_bytes());
    FakeFlash::write_slice(PANIC_SECTOR + 3, body);
}

// --- panic report ---------------------------------------------------------

#[test]
fn report_panic_info_leaves_a_blank_sector_alone() {
    crate::uart::reset_for_test();
    crate::mesh::queues::reset_for_test();
    // A blank sector reads 0xFF, which is not a valid panic flag.
    FakeFlash::reset();

    block_on(report_panic_info());

    // Nothing was reported, so the sector must not be cleared.
    assert_eq!(FakeFlash::erase_count(PANIC_SECTOR), 0);
}

#[test]
fn report_panic_info_sends_ten_byte_chunks_then_the_terminator() {
    crate::uart::reset_for_test();
    crate::mesh::queues::reset_for_test();
    FakeFlash::reset();

    let test_message = b"Test panic message";
    seed_panic_info(test_message, test_message.len() as u16);

    block_on(report_panic_info());

    // Three messages are queued for the mesh (two data chunks and one empty
    // terminator), each carrying one 10-byte panic fragment.
    let queued = crate::mesh::queues::MESH_TX_QUEUE.lock();
    assert_eq!(queued.len(), 3, "two data chunks plus the terminator");
    let first = &queued[0].pkt.att_write().value.val;
    assert_eq!(first[0] & 0x3f, LGT_PANIC_MSG);
    assert_eq!(&first[3..13], &test_message[..10]);
    let second = &queued[1].pkt.att_write().value.val;
    assert_eq!(
        &second[3..3 + (test_message.len() - 10)],
        &test_message[10..]
    );
    let terminator = &queued[2].pkt.att_write().value.val;
    assert_eq!(terminator[0] & 0x3f, LGT_PANIC_MSG);
    assert_eq!(&terminator[3..13], &[0u8; 10]);
    drop(queued);

    // The report ends by erasing the sector, so the flag is back to blank.
    assert_eq!(FakeFlash::erase_count(PANIC_SECTOR), 1);
    let mut flag = [0u8; 1];
    FakeFlash::read_slice(PANIC_SECTOR, &mut flag);
    assert_eq!(flag[0], 0xFF, "the panic sector is cleared after reporting");
}

// --- drop deltas ----------------------------------------------------------

#[test]
fn drop_delta_logs_one_line_per_change() {
    crate::uart::reset_for_test();
    let delta = DropDelta::new();

    delta.report("probe: ", 1, true);
    assert_eq!(
        log_frames(),
        std::vec![expected_print(b"probe: +1 (total 1)\n")]
    );

    // Unchanged counter: no second line.
    delta.report("probe: ", 1, true);
    assert!(
        log_frames().is_empty(),
        "an unchanged counter must stay silent"
    );

    // A real delta prints the difference, not the total.
    delta.report("probe: ", 4, true);
    assert_eq!(
        log_frames(),
        std::vec![expected_print(b"probe: +3 (total 4)\n")]
    );
}

#[test]
fn drop_delta_keeps_a_suppressed_delta_for_the_next_pass() {
    crate::uart::reset_for_test();
    let delta = DropDelta::new();

    // No headroom: nothing is printed and the mark must not advance.
    delta.report("probe: ", 2, false);
    assert!(log_frames().is_empty(), "a saturated queue gets no line");

    // The delta is still owed, so it lands on the first pass with headroom.
    delta.report("probe: ", 2, true);
    assert_eq!(
        log_frames(),
        std::vec![expected_print(b"probe: +2 (total 2)\n")]
    );
}

// --- OTA flash-verify counters ----------------------------------------------

/// Run the OTA engine through two dropped programs and a verified third try, so
/// the engine's own counters move for real (verify failures 2, write retries 2).
fn drive_two_failed_ota_writes() {
    use crate::ota::engine::{process_chunk, ChunkOutcome, OtaChunk, OtaTransport};
    use crate::ota::test_product::TestProduct;

    FakeFlash::drop_next_writes(2);
    let outcome = process_chunk::<TestProduct>(
        OtaTransport::Gatt,
        OtaChunk {
            index: 0,
            payload: &[0xA5; 16],
            final_chunk: false,
        },
    );
    assert!(
        matches!(outcome, ChunkOutcome::Continue),
        "the third attempt verifies, so the session carries on"
    );
}

/// Clean slate for the OTA counter tests: every global they read or write.
fn reset_ota_counter_fixture() {
    crate::uart::reset_for_test();
    crate::mesh::queues::reset_for_test();
    drops::reset_for_test();
    crate::ota::engine::reset_for_test();
    FakeFlash::reset();
    fake_clock::reset();
}

#[test]
fn ota_counter_moves_log_one_line_per_counter_in_order() {
    reset_ota_counter_fixture();
    drive_two_failed_ota_writes();

    drops::report();

    assert_eq!(
        log_frames(),
        std::vec![
            expected_print(b"ota verify fail: +2 (total 2)\n"),
            expected_print(b"ota write retry: +2 (total 2)\n"),
        ],
        "one line per counter, verify failures first, after the drop lines"
    );

    reset_ota_counter_fixture();
}

#[test]
fn ota_counters_stay_silent_when_nothing_moved() {
    reset_ota_counter_fixture();
    drive_two_failed_ota_writes();
    drops::report();
    let _ = log_frames();

    // Same totals as the pass above: nothing is owed, so nothing is printed.
    drops::report();
    assert!(
        log_frames().is_empty(),
        "an unchanged OTA counter must stay silent"
    );

    reset_ota_counter_fixture();
    drops::report();
    assert!(
        log_frames().is_empty(),
        "counters that never moved produce no line"
    );

    reset_ota_counter_fixture();
}

#[test]
fn drops_reset_for_test_clears_the_ota_marks() {
    reset_ota_counter_fixture();
    drive_two_failed_ota_writes();
    drops::report();
    let _ = log_frames();

    // Clear only the marks: the counters still read 2, so a cleared mark means
    // the same delta is owed again. A stale mark would leave this silent.
    drops::reset_for_test();
    drops::report();
    assert_eq!(
        log_frames(),
        std::vec![
            expected_print(b"ota verify fail: +2 (total 2)\n"),
            expected_print(b"ota write retry: +2 (total 2)\n"),
        ],
        "reset_for_test must clear both OTA marks"
    );

    reset_ota_counter_fixture();
}

// --- platform init --------------------------------------------------------

/// The platform, not the product, claims the reserved peripherals.
///
/// TMR0 is the time base for the embassy driver, the 64-bit clock and the OTA
/// supervision tick, and the USB DP pull-up is a PMS concern: both are brought
/// up by [`platform_init`], which is why no product subsystem names their HAL
/// calls.
#[test]
fn platform_init_claims_tmr0_and_the_usb_pull_up() {
    use tlsr8266_hal::mcu::analog::fake_analog::FakeAnalog;
    use tlsr8266_radio::host_mmio::FakeMmio;

    /// `reg_tmr_ctrl8` (0x620) and its TMR0 enable bit.
    const REG_TMR_CTRL8: u32 = 0x620;
    const TMR0_EN: u8 = 0b0000_0001;
    /// `reg_irq_mask` (0x640) and its TMR0 enable bit.
    const REG_IRQ_MASK: u32 = 0x640;
    const IRQ_TMR0_EN: u32 = 0b0000_0001;
    /// `reg_tmr0_capt`: the TMR0 period.
    const REG_TMR0_CAPT: u32 = 0x624;

    FakeMmio::reset();
    FakeAnalog::reset();
    crate::uart::reset_for_test();
    // Bit 4 set means "pull-up disabled", so enabling it is a visible clear.
    FakeAnalog::set(0x00, 0xff);

    platform_init();

    assert_eq!(
        FakeAnalog::get(0x00),
        0xef,
        "the platform must enable the USB DP pull-up"
    );
    assert_eq!(
        FakeMmio::reg32(REG_IRQ_MASK) & IRQ_TMR0_EN,
        IRQ_TMR0_EN,
        "the platform must unmask the TMR0 interrupt"
    );
    assert_eq!(
        FakeMmio::reg32(REG_TMR0_CAPT),
        CLOCK_SYS_CLOCK_1S,
        "the platform must program TMR0's one-second period"
    );
    assert_eq!(
        FakeMmio::reg8(REG_TMR_CTRL8) & TMR0_EN,
        TMR0_EN,
        "the platform must leave TMR0 running"
    );
}

// --- main loop iteration --------------------------------------------------

#[test]
fn main_loop_iteration_bumps_the_heartbeat_once() {
    crate::uart::reset_for_test();
    drops::reset_for_test();

    let before = HEARTBEAT.load(Ordering::Relaxed);
    main_loop_iteration();
    assert_eq!(
        HEARTBEAT.load(Ordering::Relaxed),
        before.wrapping_add(1),
        "one main-loop pass is one heartbeat"
    );
    assert!(
        log_frames().is_empty(),
        "no counter moved, so no drop line may be logged"
    );
}

/// The main-loop pass owns the factory-reset timing window: a boot that advanced
/// the sequence to step 4 arms a 3 s minimum, and the first pass after it has
/// elapsed writes the step's timing bit.
///
/// Moved here with the policy: the product's loop no longer calls
/// `check_timing_step`, so this is where the wiring is proven.
#[test]
fn main_loop_iteration_services_the_factory_reset_timing_window() {
    use crate::config::{RegionKind, FLASH_MAP};
    use crate::ota::test_product::TestProduct;

    const RESET_COUNT_SECTOR: u32 = FLASH_MAP.region(RegionKind::ResetCount).start;
    /// Slots 0-1 blank, slot 2 holding step 3, the rest erased.
    const STEP3_OFFSET: u32 = 2;

    crate::uart::reset_for_test();
    drops::reset_for_test();
    crate::factory_reset::reset_for_test();
    crate::mesh::events::clear_for_test();
    FakeFlash::reset();
    fake_clock::reset();

    FakeFlash::write_slice(RESET_COUNT_SECTOR + STEP3_OFFSET, &[0xF8]);

    // The boot path advances step 3 to step 4 and arms step 4's 3 s minimum.
    crate::factory_reset::handle_boot_sequence::<TestProduct>();
    let mut value = [0u8; 1];
    FakeFlash::read_slice(RESET_COUNT_SECTOR + STEP3_OFFSET, &mut value);
    assert_eq!(value[0], 0xF0, "the boot advanced the sequence to step 4");

    // Nothing is programmed while the minimum window is still pending.
    main_loop_iteration();
    FakeFlash::read_slice(RESET_COUNT_SECTOR + STEP3_OFFSET, &mut value);
    assert_eq!(value[0], 0xF0, "the pending window writes nothing");

    // The minimum window has elapsed: the timing bit lands in flash.
    fake_clock::set_ticks(u32::MAX as u64);
    main_loop_iteration();
    FakeFlash::read_slice(RESET_COUNT_SECTOR + STEP3_OFFSET, &mut value);
    assert_eq!(
        value[0], 0xD0,
        "the main-loop pass must service the factory-reset timing window"
    );

    crate::factory_reset::reset_for_test();
    // The tick was parked at the top of the range: leave the process-wide fake
    // clock clean or the next test's `clock_time() + address` overflows.
    fake_clock::reset();
}
