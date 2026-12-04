//! Host tests for [`super`]: the panic-report task and the drop reporters.

use super::*;
use core::future::Future;
use core::pin::pin;
use core::task::{Context, Poll, Waker};

use mesh_protocol::legacy::platform::LGT_PANIC_MSG;
use mesh_protocol::uart::{UartData, UartMsg, UART_DATA_LEN};
use tlsr8266_hal::drivers::flash::fake_flash::{FakeFlash, FakeFlashMode};
use tlsr8266_hal::mcu::clock::fake_clock;
use tlsr8266_hal::mcu::irq_i::read_irq_sources;
use tlsr8266_radio::host_mmio::{FakeMmio, REG_BASE_ADDR};

use crate::config::{FirmwareIdentity, RegionKind, FLASH_MAP, PANIC_SECTOR, PANIC_VALID_FLAG};
use crate::diagnostics::{
    BootResetReason, CRUMB_MAIN_LOOP, CRUMB_PANIC, PANIC_LOG_BODY_MAX, PANIC_READ_MAX,
};
use crate::runtime::drops::DropDelta;
use crate::test_product::{
    irq_write_mark, take_events, take_irq_calls, take_irq_sources, TestProduct,
};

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
    use crate::test_product::TestProduct;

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

    platform_init(FirmwareIdentity::default(), test_mesh_defaults());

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

/// The platform's IRQ init leaves the shared GPIO source masked.
///
/// GPIO is product-owned, so a product enables it (`irq_enable_gpio`) only after
/// its pin is configured. A boot that unmasked it would deliver pin interrupts
/// before any product handler exists.
#[test]
fn platform_init_leaves_gpio_masked() {
    use tlsr8266_hal::mcu::analog::fake_analog::FakeAnalog;

    /// `reg_irq_mask` and the shared GPIO interrupt bit.
    const REG_IRQ_MASK: u32 = 0x640;
    const IRQ_GPIO_EN: u32 = 1 << 18;

    FakeMmio::reset();
    FakeAnalog::reset();
    FakeFlash::reset();
    fake_clock::reset();
    crate::uart::reset_for_test();
    crate::reset_radio_state_for_test();

    platform_init(FirmwareIdentity::default(), test_mesh_defaults());

    assert_eq!(
        FakeMmio::reg32(REG_IRQ_MASK) & IRQ_GPIO_EN,
        0,
        "platform_init must not unmask the product-owned GPIO source"
    );

    // The test drives process-wide globals; leave them at their power-on values.
    crate::uart::reset_for_test();
    crate::reset_radio_state_for_test();
    FakeMmio::reset();
    FakeAnalog::reset();
}

// --- main loop iteration --------------------------------------------------

#[test]
fn main_loop_iteration_bumps_the_heartbeat_once() {
    reset_main_loop_fixture();

    let before = HEARTBEAT.load(Ordering::Relaxed);
    main_loop_iteration::<TestProduct>();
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
    const RESET_COUNT_SECTOR: u32 = FLASH_MAP.region(RegionKind::ResetCount).start;
    /// Slots 0-1 blank, slot 2 holding step 3, the rest erased.
    const STEP3_OFFSET: u32 = 2;

    reset_main_loop_fixture();

    FakeFlash::write_slice(RESET_COUNT_SECTOR + STEP3_OFFSET, &[0xF8]);

    // The boot path advances step 3 to step 4 and arms step 4's 3 s minimum.
    crate::factory_reset::handle_boot_sequence::<TestProduct>();
    let mut value = [0u8; 1];
    FakeFlash::read_slice(RESET_COUNT_SECTOR + STEP3_OFFSET, &mut value);
    assert_eq!(value[0], 0xF0, "the boot advanced the sequence to step 4");

    // Nothing is programmed while the minimum window is still pending.
    main_loop_iteration::<TestProduct>();
    FakeFlash::read_slice(RESET_COUNT_SECTOR + STEP3_OFFSET, &mut value);
    assert_eq!(value[0], 0xF0, "the pending window writes nothing");

    // The minimum window has elapsed: the timing bit lands in flash.
    fake_clock::set_ticks(u32::MAX as u64);
    main_loop_iteration::<TestProduct>();
    FakeFlash::read_slice(RESET_COUNT_SECTOR + STEP3_OFFSET, &mut value);
    assert_eq!(
        value[0], 0xD0,
        "the main-loop pass must service the factory-reset timing window"
    );

    reset_main_loop_fixture();
    // The tick was parked at the top of the range: leave the process-wide fake
    // clock clean or the next test's `clock_time() + address` overflows.
    fake_clock::reset();
}

// --- login window ---------------------------------------------------------

/// `reg_dma_tx_rptr` / `reg_dma_tx_wptr`: the DMA TX ring pointers that
/// `is_add_packet_buf_ready` and `rf_link_add_tx_packet` read.
const REG_DMA_TX_RPTR: u32 = 0x52a;
const REG_DMA_TX_WPTR: u32 = 0x52b;
/// `reg_dma_tx_fifo`: the DMA TX queue registration write.
const REG_DMA_TX_FIFO: u32 = 0x52c;

/// How many writes the bank recorded at `offset`.
fn fifo_writes_at(offset: u32) -> usize {
    FakeMmio::writes()
        .iter()
        .filter(|write| write.addr == offset | REG_BASE_ADDR)
        .count()
}

/// Leave `used` slots occupied in the DMA TX ring.
///
/// One queued slot is enough room for the terminate packet and skips the
/// empty-buffer marker `rf_link_add_tx_packet` writes when the ring has nothing
/// in it, so one registration is exactly one packet.
fn seed_tx_ring(used: u8) {
    FakeMmio::set_reg8(REG_DMA_TX_RPTR, 0);
    FakeMmio::set_reg8(REG_DMA_TX_WPTR, used);
    FakeMmio::clear_writes();
}

/// Set the login-window inputs, run one main-loop pass at `now_ticks`, and
/// return the DMA TX FIFO registrations that pass produced.
///
/// `rf_link_slave_proc` also runs in the pass, so callers compare this delta and
/// never an absolute total.
fn login_window_pass(security: bool, logged_in: bool, connected: bool, now_ticks: u64) -> usize {
    crate::test_support::set_connected_for_test::<TestProduct>(connected);
    crate::mesh::security::set_paired_login(logged_in);
    crate::mesh::security::set_security_enabled(security);

    fake_clock::set_ticks(now_ticks);
    FakeMmio::clear_writes();
    main_loop_iteration::<TestProduct>();

    fifo_writes_at(REG_DMA_TX_FIFO)
}

/// Reset every process-wide singleton the login-window test touches: the shared
/// main-loop fixture plus the security, link and ring state it drives directly.
fn reset_login_window_fixture() {
    reset_main_loop_fixture();
    crate::mesh::security::set_security_enabled(false);
    crate::mesh::security::set_paired_login(false);
    crate::test_support::set_connected_for_test::<TestProduct>(false);
    tlsr8266_radio::set_link_connect_tick(0);
    fake_clock::reset();
    seed_tx_ring(0);
}

/// The login window is enforced by the main-loop slice, not by a product.
///
/// Every case runs through [`main_loop_iteration::<TestProduct>`], so the
/// predicate order, the placement after `rf_link_slave_proc` and the "fires
/// once" consequence of consuming the connect tick are all proven through the
/// real slice.
#[test]
fn auth_window_rule() {
    /// The window in microseconds, and the margin either side of it the design
    /// names (59.9 s and 60.1 s).
    const AUTH_WINDOW_US: u64 = AUTH_WINDOW_S as u64 * 1_000_000;
    const MARGIN_US: u64 = 100_000;
    /// Ticks in one microsecond on the host's 32 MHz system clock.
    const TICKS_PER_US: u64 = tlsr8266_hal::mcu::clock::CLOCK_SYS_CLOCK_1US as u64;
    /// The connect tick: far enough below the 32-bit wrap that the 60 s window
    /// cannot wrap during the test.
    const CONNECT_TICK: u32 = 1_000_000;
    /// A ring with one queued slot: room for the packet, no empty marker.
    const ONE_QUEUED_SLOT: u8 = 1;
    /// `is_add_packet_buf_ready` is false at three used slots.
    const FULL_TX_RING: u8 = 3;

    assert_eq!(AUTH_WINDOW_S, 60, "the documented login window is 60 s");

    let ticks_at = |us: u64| CONNECT_TICK as u64 + us * TICKS_PER_US;
    let inside = ticks_at(AUTH_WINDOW_US - MARGIN_US);
    let outside = ticks_at(AUTH_WINDOW_US + MARGIN_US);

    reset_login_window_fixture();

    // 1. Security on, not logged in, connected at T: silent inside the window,
    //    one termination just after it.
    tlsr8266_radio::set_link_connect_tick(CONNECT_TICK);
    seed_tx_ring(ONE_QUEUED_SLOT);
    assert_eq!(
        login_window_pass(true, false, true, inside),
        0,
        "a link still inside the window must not be terminated"
    );
    seed_tx_ring(ONE_QUEUED_SLOT);
    assert_eq!(
        login_window_pass(true, false, true, outside),
        1,
        "an unauthenticated link past the window must queue LL_TERMINATE_IND"
    );
    assert_eq!(
        tlsr8266_radio::link_connect_tick(),
        0,
        "the termination consumes the connect tick so the rule fires once"
    );

    // 2. Logged in at T + 10 s and still logged in at T + 70 s: none.
    tlsr8266_radio::set_link_connect_tick(CONNECT_TICK);
    seed_tx_ring(ONE_QUEUED_SLOT);
    assert_eq!(
        login_window_pass(true, true, true, ticks_at(10_000_000)),
        0,
        "a logged-in link must never be terminated"
    );
    seed_tx_ring(ONE_QUEUED_SLOT);
    assert_eq!(
        login_window_pass(true, true, true, ticks_at(70_000_000)),
        0,
        "a logged-in link past the window is unaffected"
    );

    // 3. The same link loses its login after the window: one termination on the
    //    next pass.
    seed_tx_ring(ONE_QUEUED_SLOT);
    assert_eq!(
        login_window_pass(true, false, true, ticks_at(70_000_000)),
        1,
        "a login revoked after the window is terminated on the next pass"
    );

    // 4. Security off at T + 70 s: the rule does not run.
    tlsr8266_radio::set_link_connect_tick(CONNECT_TICK);
    seed_tx_ring(ONE_QUEUED_SLOT);
    assert_eq!(
        login_window_pass(false, false, true, ticks_at(70_000_000)),
        0,
        "the rule is gated on security being enabled"
    );

    // 5. No link, and separately no recorded connect tick: none.
    tlsr8266_radio::set_link_connect_tick(CONNECT_TICK);
    seed_tx_ring(ONE_QUEUED_SLOT);
    assert_eq!(
        login_window_pass(true, false, false, ticks_at(70_000_000)),
        0,
        "with no connection there is no link to terminate"
    );
    assert_eq!(
        tlsr8266_radio::link_connect_tick(),
        CONNECT_TICK,
        "dropping the connection must not fabricate a connect tick"
    );
    tlsr8266_radio::set_link_connect_tick(0);
    seed_tx_ring(ONE_QUEUED_SLOT);
    assert_eq!(
        login_window_pass(true, false, true, ticks_at(70_000_000)),
        0,
        "with no connect tick the window never opened"
    );

    // 6. After the termination pass the tick is 0 and a further pass queues
    //    nothing: the rule fires once.
    tlsr8266_radio::set_link_connect_tick(CONNECT_TICK);
    seed_tx_ring(ONE_QUEUED_SLOT);
    assert_eq!(
        login_window_pass(true, false, true, outside),
        1,
        "the window fires on an unauthenticated link"
    );
    assert_eq!(
        tlsr8266_radio::link_connect_tick(),
        0,
        "the termination consumes the connect tick"
    );
    seed_tx_ring(ONE_QUEUED_SLOT);
    assert_eq!(
        login_window_pass(true, false, true, ticks_at(AUTH_WINDOW_US + 2 * MARGIN_US)),
        0,
        "a further pass with no connect tick must queue nothing"
    );

    // 7. A full TX ring defers: nothing queued, the connect tick survives, and
    //    the next pass after the ring drains queues one terminate.
    tlsr8266_radio::set_link_connect_tick(CONNECT_TICK);
    seed_tx_ring(FULL_TX_RING);
    assert_eq!(
        login_window_pass(true, false, true, outside),
        0,
        "a full TX FIFO must defer the termination to a later pass"
    );
    assert_eq!(
        tlsr8266_radio::link_connect_tick(),
        CONNECT_TICK,
        "a deferred termination keeps the connect tick so the pass retries"
    );

    // The ring drains. Starting from empty, `rf_link_add_tx_packet` writes the
    // DMA empty marker before the packet (the radio facade test pins that), so
    // two registrations are exactly one terminate packet.
    seed_tx_ring(0);
    assert_eq!(
        login_window_pass(true, false, true, ticks_at(AUTH_WINDOW_US + 2 * MARGIN_US)),
        2,
        "the drained ring queues exactly one terminate packet: empty marker plus packet"
    );
    assert_eq!(
        tlsr8266_radio::link_connect_tick(),
        0,
        "the retried termination consumes the connect tick"
    );

    // The suite runs `--test-threads=1`: leave every static this test touched at
    // its power-on value, including the radio's post-termination deadline armed
    // by the termination passes above.
    crate::mesh::security::set_security_enabled(false);
    crate::mesh::security::set_paired_login(false);
    crate::test_support::set_connected_for_test::<TestProduct>(false);
    tlsr8266_radio::set_link_connect_tick(0);
    crate::reset_radio_state_for_test();
    fake_clock::reset();
    FakeMmio::reset();
}

// --- shared fixtures ------------------------------------------------------

/// The host-test mesh defaults `platform_init` installs.
fn test_mesh_defaults() -> crate::config::MeshDefaults {
    crate::mesh::security::TEST_MESH_DEFAULTS
}

/// Reset every process-wide singleton the boot-step and main-loop tests touch.
fn reset_platform_fixture() {
    use tlsr8266_hal::mcu::analog::fake_analog::FakeAnalog;

    FakeMmio::reset();
    FakeAnalog::reset();
    FakeFlash::reset();
    fake_clock::reset();
    crate::uart::reset_for_test();
    crate::mesh::queues::reset_for_test();
    crate::mesh::events::clear_for_test();
    crate::factory_reset::reset_for_test();
    crate::ota::engine::reset_for_test();
    crate::reset_radio_state_for_test();
    crate::mesh::addressing::reset_for_test();
    crate::test_product::reset();
    drops::reset_for_test();
    reset_step_log();

    // The advertisement packet is process-wide and not part of any reset
    // helper. Give it the invariant empty shape (`rf_len == BLE_HEADER_LEN`)
    // that `set_advertisement_manufacturer_data` expects, or a packet left by
    // an earlier test makes `advertising::publish` walk a bogus field list.
    {
        let mut pkt = tlsr8266_radio::pkt_adv_for_test().lock();
        pkt.head_mut().dma_len = 8;
        pkt.head_mut().rf_len = 6;
        pkt.adv_ind_module_mut().data.fill(0);
    }
}

/// The main-loop tests drive the whole platform slice, so they need every
/// singleton the boot fixture resets.
fn reset_main_loop_fixture() {
    reset_platform_fixture();
}

// --- product interrupt dispatch -------------------------------------------

/// `reg_irq_src`, `reg_irq_mask`, `reg_tmr_sta` and the UART DMA status.
const REG_IRQ_SRC: u32 = 0x648;
const REG_IRQ_MASK: u32 = 0x640;
const REG_TMR_STA: u32 = 0x623;
const REG_DMA_RX_RDY0: u32 = 0x526;

const IRQ_TMR0: u32 = 1 << 0;
const IRQ_TMR1: u32 = 1 << 1;
const IRQ_ZB_RT: u32 = 1 << 13;
const IRQ_GPIO: u32 = 1 << 18;
const IRQ_SYSTEM_TIMER: u32 = 1 << 20;

/// `FLD_TMR_STA::TMR1`: the TMR1 acknowledgement bit.
const TMR_STA_TMR1: u8 = 1 << 1;

fn reset_irq_fixture() {
    FakeMmio::reset();
    crate::test_product::reset();
}

/// The product-owned sources are acknowledged by the platform and reported once;
/// no platform or radio source reaches the product.
#[test]
fn product_irq_reaches_only_product_sources() {
    // (a) TMR1 pending: one call carrying TMR1, and the timer status was
    // acknowledged before the product ran.
    reset_irq_fixture();
    FakeMmio::set_reg32(REG_IRQ_SRC, IRQ_TMR1);
    FakeMmio::set_reg32(REG_IRQ_MASK, IRQ_TMR1);
    FakeMmio::clear_writes();

    service_product_irq::<TestProduct>(&read_irq_sources());

    assert_eq!(take_irq_calls(), 1, "(a) TMR1 must reach the product once");
    let sources = take_irq_sources();
    assert_eq!(sources.len(), 1, "(a) one combined pending set");
    assert!(sources[0].is_tmr1(), "(a) TMR1 must be reported");
    assert!(!sources[0].is_gpio(), "(a) GPIO must not be reported");
    let ack = FakeMmio::writes()
        .iter()
        .position(|write| {
            write.addr == REG_TMR_STA | REG_BASE_ADDR && write.value == u32::from(TMR_STA_TMR1)
        })
        .expect("(a) the TMR1 status must be acknowledged");
    assert!(
        (ack as u32) < irq_write_mark(),
        "(a) the platform must acknowledge TMR1 before calling the product"
    );

    // (b) GPIO pending: one call carrying GPIO, and the GPIO source
    // acknowledged through the write-one-to-clear register.
    reset_irq_fixture();
    FakeMmio::set_reg32(REG_IRQ_SRC, IRQ_GPIO);
    FakeMmio::set_reg32(REG_IRQ_MASK, IRQ_GPIO);
    FakeMmio::clear_writes();

    service_product_irq::<TestProduct>(&read_irq_sources());

    assert_eq!(take_irq_calls(), 1, "(b) GPIO must reach the product once");
    let sources = take_irq_sources();
    assert_eq!(sources.len(), 1, "(b) one combined pending set");
    assert!(sources[0].is_gpio(), "(b) GPIO must be reported");
    assert!(!sources[0].is_tmr1(), "(b) TMR1 must not be reported");
    assert!(
        FakeMmio::writes()
            .iter()
            .any(|write| write.addr == REG_IRQ_SRC | REG_BASE_ADDR && write.value == IRQ_GPIO),
        "(b) the GPIO source must be acknowledged in reg_irq_src"
    );

    // (c) Radio, platform and UART sources pending: the product is silent and
    // nothing product-owned is acknowledged.
    reset_irq_fixture();
    let platform_and_radio = IRQ_TMR0 | IRQ_ZB_RT | IRQ_SYSTEM_TIMER;
    FakeMmio::set_reg32(REG_IRQ_SRC, platform_and_radio);
    FakeMmio::set_reg32(REG_IRQ_MASK, platform_and_radio);
    FakeMmio::set_reg8(REG_DMA_RX_RDY0, 0x03);
    FakeMmio::clear_writes();

    service_product_irq::<TestProduct>(&read_irq_sources());

    assert_eq!(
        take_irq_calls(),
        0,
        "(c) no platform or radio source may reach the product"
    );
    assert!(
        take_irq_sources().is_empty(),
        "(c) the product heard nothing"
    );
    assert!(
        FakeMmio::writes().is_empty(),
        "(c) no product acknowledgement may be written"
    );

    // (d) GPIO latched but still masked: not pending, not acknowledged.
    reset_irq_fixture();
    FakeMmio::set_reg32(REG_IRQ_SRC, IRQ_GPIO);
    FakeMmio::set_reg32(REG_IRQ_MASK, IRQ_TMR1);
    FakeMmio::clear_writes();

    service_product_irq::<TestProduct>(&read_irq_sources());

    assert_eq!(take_irq_calls(), 0, "(d) a masked source is not pending");
    assert!(
        !FakeMmio::writes()
            .iter()
            .any(|write| write.addr == REG_IRQ_SRC | REG_BASE_ADDR && write.value == IRQ_GPIO),
        "(d) a masked GPIO source must not be acknowledged"
    );
}

// --- boot step order ------------------------------------------------------

/// `start_platform` runs the frozen order, including the three load-bearing
/// relative orders.
#[test]
fn start_runs_the_boot_steps_in_order() {
    const EXPECTED: [&str; 14] = [
        "rf_drv_init",
        "check_ota_area_startup",
        "pairing_enable",
        "power_level",
        "mesh_pair_init",
        "retrieve_dev_grp_address",
        "init_table",
        "publish_device_ident",
        "rf_link_slave_init",
        "factory_reset_boot_sequence",
        "advertising_publish",
        "update_local_status",
        "set_security_enabled",
        "record_init_done",
    ];

    reset_platform_fixture();

    start_platform::<TestProduct>(RfPower::Power8dBm, [1, 0xff]);

    let steps = take_step_log();
    assert_eq!(
        steps.as_slice(),
        &EXPECTED,
        "the boot steps must run in the platform order"
    );

    let pos = |name: &str| {
        steps
            .iter()
            .position(|step| *step == name)
            .unwrap_or_else(|| panic!("{name} was not recorded"))
    };
    assert!(
        pos("init_table") < pos("update_local_status"),
        "the node table must exist before the status publish"
    );
    assert!(
        pos("update_local_status") < pos("set_security_enabled"),
        "the status publish must precede the security switch"
    );
    assert!(
        pos("set_security_enabled") < pos("record_init_done"),
        "the init-done breadcrumb must be the last boot step"
    );

    reset_platform_fixture();
}

// --- boot completion ------------------------------------------------------

/// `enable_and_report` closes the boot with its three effects: global
/// interrupts on, the main-loop breadcrumb recorded, and one power-on frame
/// queued for the mesh.
///
/// The issue's premise that this function "keeps its existing host test" was
/// wrong — no such test ever existed; the three calls were only covered
/// indirectly. This is that test.
#[test]
fn enable_and_report_enables_interrupts_records_the_loop_and_reports() {
    use mesh_protocol::legacy::platform::LGT_POWER_ON;
    use tlsr8266_hal::mcu::analog::fake_analog::FakeAnalog;
    use tlsr8266_hal::pm::REGA_BREADCRUMB;

    /// `reg_irq_en`: the global interrupt enable register.
    const REG_IRQ_EN: u32 = 0x643;

    reset_platform_fixture();

    enable_and_report();

    assert_eq!(
        FakeMmio::reg8(REG_IRQ_EN),
        1,
        "interrupts must be enabled before the main loop runs"
    );
    assert_eq!(
        FakeAnalog::get(REGA_BREADCRUMB),
        CRUMB_MAIN_LOOP,
        "the breadcrumb must mark the main loop as reached"
    );
    assert_eq!(
        crate::mesh::queues::tx_len_for_test(),
        1,
        "exactly one power-on frame is queued"
    );
    let queue = crate::mesh::queues::MESH_TX_QUEUE.lock();
    assert_eq!(
        queue[0].pkt.mesh().dst_adr,
        0xFFFF,
        "the frame is broadcast"
    );
    assert_eq!(
        queue[0].pkt.att_cmd().value.val[0] & 0x3f,
        LGT_POWER_ON,
        "the queued frame carries the power-on opcode"
    );
    drop(queue);

    reset_platform_fixture();
}

// --- factory-reset boot sequence -----------------------------------------

/// A boot that finds the factory-reset flag runs the sequence end to end: the
/// configuration is erased, the product hears the result and the reboot is
/// latched.
///
/// Moved from the lamp's `test_user_init_factory_reset_erases_blinks_and_reboots`
/// (F-21): the five-step power-cycle policy is platform code and runs inside
/// [`start_platform`], so the assertion no longer needs the lamp's boot task.
#[test]
fn start_platform_runs_the_factory_reset_sequence() {
    use crate::api::{FactoryResult, PairingEvent, PlatformEvent};

    const RESET_COUNT_SECTOR: u32 = FLASH_MAP.region(RegionKind::ResetCount).start;
    const PAIRING_SECTOR: u32 = FLASH_MAP.region(RegionKind::Pairing).start;
    /// `reg_irq_en`: the global interrupt enable register.
    const REG_IRQ_EN: u32 = 0x643;

    reset_platform_fixture();
    // The previous five power cycles left the flag in the first slot.
    FakeFlash::write_slice(RESET_COUNT_SECTOR, &[0x80]);

    start_platform::<TestProduct>(RfPower::Power8dBm, [0, 0]);

    // The reset path disables interrupts before touching flash.
    assert!(
        FakeMmio::writes()
            .iter()
            .any(|write| write.addr == REG_IRQ_EN | REG_BASE_ADDR && write.value == 0),
        "the reset path must disable global interrupts"
    );
    // Every configuration sector is erased, the reset counter last.
    assert_eq!(
        FakeFlash::erase_count(PAIRING_SECTOR),
        1,
        "the factory reset must erase the pairing sector"
    );
    assert_eq!(
        FakeFlash::erase_count(RESET_COUNT_SECTOR),
        1,
        "the reset counter sector is erased too"
    );
    let mut flag = [0u8; 1];
    FakeFlash::read_slice(RESET_COUNT_SECTOR, &mut flag);
    assert_eq!(flag[0], 0xFF, "the reset sector is left blank");
    // The product owns the indication: the lamp blinks here, the fixture does
    // nothing, but both hear the result.
    assert!(
        take_events().contains(&PlatformEvent::Pairing(PairingEvent::FactoryResult(
            FactoryResult::FactoryReset
        ))),
        "the product must hear FactoryResult(FactoryReset)"
    );
    assert_reboot_latched();

    reset_platform_fixture();
}

// --- over-mesh re-pair commit ---------------------------------------------

/// One platform main-loop pass commits a credential switch whose 500 ms window
/// has elapsed.
///
/// Before F-21 this step lived only in the lamp's loop, so a product that called
/// just the platform slice never persisted an over-mesh re-pair.
#[test]
fn main_loop_commits_a_due_repair() {
    use crate::api::{CredentialChange, PairingEvent, PlatformEvent};
    use crate::mesh::persistence::PAIR_CONFIG_VALID_FLAG;

    /// Flash base of the pairing sector in the factory radio configuration.
    const PAIRING_BASE: u32 = 0x77000;
    /// Ticks in one broadcast interval, at the HAL's 32 ticks/us.
    const INTERVAL_TICKS: u32 = 500 * 1000 * 32;
    /// `reg_dma_tx_rptr` / `reg_dma_tx_wptr`: the DMA TX ring pointers.
    const REG_DMA_TX_RPTR: u32 = 0x52a;
    const REG_DMA_TX_WPTR: u32 = 0x52b;

    reset_platform_fixture();
    crate::mesh::addressing::set_validation_pending(false);
    crate::mesh::security::set_current_access_code(0xABCDEF12);
    crate::mesh::addressing::set_device_address(0x0001);
    crate::mesh::security::set_paired_login(true);
    tlsr8266_radio::set_ble_connected(true);

    // The machine's interval, then the delayed-effect command armed at tick
    // 1000.
    crate::mesh::repair::mesh_pair_init();
    {
        let mut pair = crate::mesh::repair::MESH_PAIR.lock();
        pair.effect_new_mesh = 0;
        pair.accumulate_effect_delay(1_000);
        pair.new_mesh_name = [1; 16];
        pair.new_mesh_pwd = [2; 16];
        pair.new_mesh_ltk = [3; 16];
    }

    FakeMmio::set_reg8(REG_DMA_TX_RPTR, 0);
    FakeMmio::set_reg8(REG_DMA_TX_WPTR, 0);
    FakeMmio::set_reg16(0xf20, 0);
    FakeMmio::clear_writes();

    // The 500 ms window has elapsed. The reference is `now | 1`, so two ticks
    // past the interval bound are needed to be strictly greater than it.
    fake_clock::set_ticks(1_000 + INTERVAL_TICKS as u64 + 2);

    main_loop_iteration::<TestProduct>();

    assert_eq!(
        tlsr8266_radio::flash_config_index(),
        Some(0x40),
        "the platform slice must commit a due re-pair"
    );
    let mut header = [0u8; 16];
    FakeFlash::read_slice(PAIRING_BASE + 0x40, &mut header);
    assert_eq!(
        header[0], PAIR_CONFIG_VALID_FLAG,
        "the persisted pairing header must be written"
    );
    let mut slot = [0u8; 16];
    FakeFlash::read_slice(PAIRING_BASE + 0x50, &mut slot);
    assert_eq!(slot, [1; 16], "the new mesh name must be persisted");

    let events = take_events();
    assert!(
        events.contains(&PlatformEvent::Pairing(PairingEvent::CredentialsChanged(
            CredentialChange::Provisioned
        ))),
        "the product must hear CredentialsChanged(Provisioned)"
    );

    reset_platform_fixture();
}

// --- boot reset-reason report --------------------------------------------
//
// Moved verbatim from `rust/src/app.rs` (F-21): the boot report is platform
// code. The strings are host-tool contracts, so they are unchanged; only the
// fake-MMIO import moved to the radio's re-export and the PAC bit became the
// literal it pins.

/// Payload bytes per UART packet (`UART_PAYLOAD_MAX_SIZE` in
/// `mesh_protocol::uart`).
const PAYLOAD_CHUNK: usize = 39;

/// Asserts the logging sink queued exactly `text`, chunked the way
/// `UartStream::send` packets it.
fn assert_uart_print(text: &[u8]) {
    let frames = log_frames();
    let expected: std::vec::Vec<UartData> =
        text.chunks(PAYLOAD_CHUNK).map(expected_print).collect();
    assert_eq!(
        frames.len(),
        expected.len(),
        "one frame per {PAYLOAD_CHUNK}-byte chunk"
    );
    for (got, want) in frames.iter().zip(expected.iter()) {
        assert_eq!(got, want);
    }
}

/// Clears the platform UART transport and the HAL host seams.
fn reset_log_capture() {
    use tlsr8266_hal::mcu::analog::fake_analog::FakeAnalog;

    crate::uart::reset_for_test();
    crate::mesh::queues::reset_for_test();
    reset_drop_deltas_for_test();
    FakeMmio::reset();
    FakeAnalog::reset();
    FakeFlash::reset();
}

/// Restores the host default (the in-memory NOR device) even if the owning
/// test panics.
struct RestoreInMemory;

impl Drop for RestoreInMemory {
    fn drop(&mut self) {
        FakeFlash::set_mode(FakeFlashMode::InMemory);
    }
}

#[test]
fn test_log_boot_reset_reason_panic_unreadable() {
    reset_log_capture();
    FakeFlash::set_mode(FakeFlashMode::SpiRegisters);
    let _restore = RestoreInMemory;

    // `reg_master_spi_ctrl`: the BUSY flag never clears.
    const MASTER_SPI_BUSY: u8 = 0x10;
    FakeMmio::on_read8(0x0d, |_| MASTER_SPI_BUSY);

    log_boot_reset_reason(BootResetReason::Panic {
        breadcrumb: CRUMB_PANIC,
    });

    assert_uart_print(b"[PANIC] sentinel=0xe1 breadcrumb=255 msg=<unreadable>\n");
}

/// A clean previous boot prints nothing at all.
#[test]
fn test_log_boot_reset_reason_clean() {
    reset_log_capture();

    log_boot_reset_reason(BootResetReason::Clean);

    assert!(log_frames().is_empty(), "no line may be logged");
}

#[test]
fn test_log_boot_reset_reason_wd_reset() {
    reset_log_capture();

    log_boot_reset_reason(BootResetReason::Watchdog {
        breadcrumb: CRUMB_MAIN_LOOP,
    });

    assert_uart_print(b"[WD_RESET] sentinel=0xa5 breadcrumb=3\n");
}

#[test]
fn test_log_boot_reset_reason_panic_message() {
    reset_log_capture();

    let body = b"panic body";
    seed_panic_info(body, body.len() as u16);

    log_boot_reset_reason(BootResetReason::Panic {
        breadcrumb: CRUMB_PANIC,
    });

    assert_uart_print(b"[PANIC] sentinel=0xe1 breadcrumb=255 msg=panic body\n");
    // `report_panic_info()` owns erasing the sector, not the boot report.
    assert_eq!(
        FakeFlash::erase_count(PANIC_SECTOR),
        0,
        "the boot report must leave the panic sector intact"
    );
}

/// A panic body longer than the stream budget is clipped and marked, and the
/// whole line still fits the 128-byte `UartStream` used by `uprintln!`.
#[test]
fn test_log_boot_reset_reason_panic_message_truncated() {
    reset_log_capture();

    let body = [b'x'; 200];
    seed_panic_info(&body, body.len() as u16);

    // `std::vec::Vec` explicitly: `heapless::Vec` is the crate-wide import.
    let mut expected = std::vec::Vec::new();
    expected.extend_from_slice(b"[PANIC] sentinel=0xe1 breadcrumb=255 msg=");
    expected.extend_from_slice(&body[..PANIC_LOG_BODY_MAX]);
    expected.extend_from_slice(b"...\n");

    // Worst case: crumb 255 and a full-length body. The stream is 128 bytes,
    // and the fixed prefix alone spans more than one 39-byte payload, so the
    // clipped line is packetised, never truncated by the stream itself.
    assert_eq!(expected.len(), 117);
    assert!(expected.len() <= 128);
    assert_eq!(&expected[expected.len() - 4..], b"...\n");
    assert_eq!(expected.len().div_ceil(PAYLOAD_CHUNK), 3);

    log_boot_reset_reason(BootResetReason::Panic {
        breadcrumb: CRUMB_PANIC,
    });

    assert_uart_print(&expected);
}

/// A message longer than the flash read window is marked with `...` even
/// when the bytes that *were* read decode to exactly the 72-byte budget, so
/// a cut can never look complete.
#[test]
fn test_log_boot_reset_reason_panic_message_marks_short_body_cut_by_read() {
    reset_log_capture();

    // 72 printable bytes followed by a byte that is invalid UTF-8, then more
    // data beyond the read window: the decoded prefix is exactly the budget.
    let mut body = [b'a'; 200];
    body[PANIC_LOG_BODY_MAX] = 0xFF;
    seed_panic_info(&body, body.len() as u16);

    let mut expected = std::vec::Vec::new();
    expected.extend_from_slice(b"[PANIC] sentinel=0xe1 breadcrumb=255 msg=");
    expected.extend_from_slice(&body[..PANIC_LOG_BODY_MAX]);
    expected.extend_from_slice(b"...\n");

    assert_eq!(expected.len(), 117);

    log_boot_reset_reason(BootResetReason::Panic {
        breadcrumb: CRUMB_PANIC,
    });

    assert_uart_print(&expected);
}

/// A message that fits the flash read window exactly but not the 72-byte
/// stream budget is still marked, i.e. the clip alone can require `...`.
#[test]
fn test_log_boot_reset_reason_panic_message_marks_body_clipped_within_read() {
    reset_log_capture();

    let body = [b'w'; PANIC_READ_MAX];
    seed_panic_info(&body, body.len() as u16);

    let mut expected = std::vec::Vec::new();
    expected.extend_from_slice(b"[PANIC] sentinel=0xe1 breadcrumb=255 msg=");
    expected.extend_from_slice(&body[..PANIC_LOG_BODY_MAX]);
    expected.extend_from_slice(b"...\n");

    assert_eq!(expected.len(), 117);

    log_boot_reset_reason(BootResetReason::Panic {
        breadcrumb: CRUMB_PANIC,
    });

    assert_uart_print(&expected);
}

/// AC4: an invalid panic flag means the sector is not trusted at all, so the
/// boot report stays silent.
#[test]
fn test_log_boot_reset_reason_panic_invalid_flag() {
    reset_log_capture();

    FakeFlash::write_slice(PANIC_SECTOR, &[PANIC_VALID_FLAG ^ 0xFF]);

    log_boot_reset_reason(BootResetReason::Panic {
        breadcrumb: CRUMB_MAIN_LOOP,
    });

    // No line at all: the invalid flag short-circuits before the length read.
    assert!(log_frames().is_empty(), "no line may be logged");
}

/// AC4: a length beyond the 256-byte sector record is rejected before any
/// body bytes are read, and nothing is logged.
#[test]
fn test_log_boot_reset_reason_panic_length_over_limit() {
    reset_log_capture();

    let len: u16 = 257;
    seed_panic_info(&[b'x'; 8], len);

    log_boot_reset_reason(BootResetReason::Panic {
        breadcrumb: CRUMB_MAIN_LOOP,
    });

    assert!(log_frames().is_empty(), "no line may be logged");
}

/// AC4: the bounded read can end inside a multi-byte character. The partial
/// code point is dropped (`from_utf8` error clamp), never replaced and never
/// logged raw, and the clipped line is marked with `...`.
#[test]
fn test_log_boot_reset_reason_panic_truncated_utf8() {
    reset_log_capture();

    // 75 ASCII bytes, then the two bytes of `é` straddling the 76-byte read
    // bound, then more data that is never read.
    let mut body = [b'a'; 200];
    body[PANIC_READ_MAX - 1] = 0xC3;
    body[PANIC_READ_MAX] = 0xA9;
    let len = body.len() as u16;

    // The clamp decodes 75 ASCII bytes, then `clip_to_uart_budget` keeps the
    // 72 the stream budget allows and the ellipsis marks the cut.
    let mut expected = std::vec::Vec::new();
    expected.extend_from_slice(b"[PANIC] sentinel=0xe1 breadcrumb=255 msg=");
    expected.extend_from_slice(&body[..PANIC_LOG_BODY_MAX]);
    expected.extend_from_slice(b"...\n");

    assert_eq!(body[PANIC_READ_MAX - 1], 0xC3);
    assert_eq!(expected.len(), 117);

    seed_panic_info(&body, len);

    log_boot_reset_reason(BootResetReason::Panic {
        breadcrumb: CRUMB_PANIC,
    });

    // Byte-exact: no replacement character (0xEF 0xBF 0xBD) and no stray
    // lead byte (0xC3) can appear in the logged line.
    assert_uart_print(&expected);
    assert!(!expected.windows(3).any(|w| w == [0xEF, 0xBF, 0xBD]));
    assert!(!expected.contains(&0xC3));
    assert_eq!(&expected[expected.len() - 5..], b"a...\n");
}

// --- TMR0 interrupt service ----------------------------------------------
//
// Moved from `rust/src/irq.rs` (F-21): `service_tmr0` is platform code. The
// dispatch is called directly instead of through the product fan-out, and the
// PAC names became the literal bits they pin.

/// `reg_pwdn_ctrl`: the MCU reset latch the platform reboot path writes.
const REG_PWDN_CTRL: u32 = 0x6f;
/// `FldPwdnCtrl::Reboot`: the bit that triggers the reset.
const PWDN_CTRL_REBOOT: u32 = 0x20;
/// The map's OTA staging sector: where a staged image is written.
const STAGING_SECTOR: u32 = FLASH_MAP.region(RegionKind::OtaStaging).start;
/// The map's ready-flag sentinel address.
const READY_FLAG_SECTOR: u32 = FLASH_MAP.region(RegionKind::OtaReady).start;
/// The value that arms the boot-time copy.
const FLASH_OTA_READY_FLAG: u8 = crate::ota::flash_layout::FLASH_OTA_READY_FLAG;

/// Timeout used by the OTA countdown tests; any non-zero value that cannot be
/// decremented to zero in a single interrupt works.
const TEST_OTA_TIMEOUT_SECONDS: u16 = 7;

/// The values written to the register at `offset`, oldest first.
fn writes_to(offset: u32) -> std::vec::Vec<u32> {
    FakeMmio::writes()
        .into_iter()
        .filter(|write| write.addr == (offset | REG_BASE_ADDR))
        .map(|write| write.value)
        .collect()
}

/// Restores every process-wide singleton between TMR0 tests.
fn reset_tmr0_fixture() {
    use tlsr8266_hal::mcu::analog::fake_analog::FakeAnalog;

    FakeMmio::reset();
    FakeAnalog::reset();
    fake_clock::reset();
    FakeFlash::reset();
    crate::ota::engine::reset_for_test();
    crate::reset_radio_state_for_test();
    crate::uart::reset_for_test();
    crate::mesh::queues::reset_for_test();
    crate::test_product::reset();
}

/// The reboot latch fired exactly once: the observable of the platform's
/// `finish_and_reboot`.
fn assert_reboot_latched() {
    assert_eq!(
        writes_to(REG_PWDN_CTRL),
        std::vec![PWDN_CTRL_REBOOT],
        "the finish path must latch exactly one MCU reset"
    );
}

/// The reboot latch never fired.
fn assert_no_reboot() {
    assert!(
        writes_to(REG_PWDN_CTRL).is_empty(),
        "no finish path may latch a reboot here"
    );
}

/// Tests that a `TMR0` interrupt flushes the embassy time driver exactly once.
#[test]
fn test_tmr0_irq_flushes_embassy_timers() {
    reset_tmr0_fixture();
    FakeMmio::set_reg32(REG_IRQ_SRC, IRQ_TMR0);
    FakeMmio::set_reg8(REG_TMR_STA, 0);

    fake_clock::set_ticks(1000);
    FakeMmio::clear_writes();

    service_tmr0::<TestProduct>();

    // The real embassy hook re-arms TMR0 for the next deadline: the tick is
    // cleared and the capture is programmed with the one-second cap.
    let writes = FakeMmio::writes();
    assert!(
        writes
            .iter()
            .any(|write| write.addr == 0x630 | REG_BASE_ADDR),
        "on_timer0_interrupt must clear the TMR0 tick"
    );
    assert!(
        writes
            .iter()
            .any(|write| write.addr == 0x624 | REG_BASE_ADDR && write.value == CLOCK_SYS_CLOCK_1S),
        "on_timer0_interrupt must re-arm TMR0 with the one-second cap"
    );
    assert_eq!(
        FakeMmio::reg8(REG_TMR_STA),
        1,
        "the TMR0 status bit must be acknowledged"
    );
}

/// Tests that the OTA tick is restamped while no mesh OTA is running.
#[test]
fn test_tmr0_irq_restamps_ota_tick_when_no_mesh_ota() {
    use crate::ota::engine;

    reset_tmr0_fixture();
    engine::set_timeout_for_test(TEST_OTA_TIMEOUT_SECONDS);
    FakeMmio::set_reg32(REG_IRQ_SRC, IRQ_TMR0);
    FakeMmio::set_reg8(REG_TMR_STA, 0);

    fake_clock::set_ticks(50_000);

    service_tmr0::<TestProduct>();

    assert_eq!(
        engine::last_ota_timeout_tick_for_test(),
        50_000,
        "OTA tick should track the latest interrupt while no transfer runs"
    );
    assert_eq!(
        engine::timeout_seconds_for_test(),
        TEST_OTA_TIMEOUT_SECONDS,
        "an idle tick must not decrement the timeout"
    );
    assert_eq!(
        FakeMmio::reg8(REG_TMR_STA),
        1,
        "the TMR0 status bit must be acknowledged"
    );
}

/// Tests that the OTA countdown stays idle until a full second has elapsed.
#[test]
fn test_tmr0_irq_ota_elapsed_under_one_second_does_not_decrement() {
    use crate::ota::engine;

    reset_tmr0_fixture();
    engine::set_mesh_ota_blocked_for_test(true);
    engine::set_timeout_for_test(TEST_OTA_TIMEOUT_SECONDS);
    engine::set_last_ota_timeout_tick_for_test(1_000);
    FakeMmio::set_reg32(REG_IRQ_SRC, IRQ_TMR0);
    FakeMmio::set_reg8(REG_TMR_STA, 0);

    fake_clock::set_ticks(1_000 + CLOCK_SYS_CLOCK_1S as u64 - 1);

    service_tmr0::<TestProduct>();

    assert_eq!(
        engine::last_ota_timeout_tick_for_test(),
        1_000,
        "OTA tick should not move before one second of clock ticks elapses"
    );
    assert_eq!(
        engine::timeout_seconds_for_test(),
        TEST_OTA_TIMEOUT_SECONDS,
        "OTA timeout must not decrement before one second elapses"
    );
    assert_eq!(
        FakeMmio::reg8(REG_TMR_STA),
        1,
        "the TMR0 status bit must be acknowledged"
    );
}

/// Tests that one second of elapsed clock ticks decrements the OTA timeout once.
#[test]
fn test_tmr0_irq_ota_elapsed_one_second_decrements_once() {
    use crate::ota::engine;

    reset_tmr0_fixture();
    engine::set_mesh_ota_blocked_for_test(true);
    engine::set_timeout_for_test(TEST_OTA_TIMEOUT_SECONDS);
    engine::set_last_ota_timeout_tick_for_test(1_000);
    FakeMmio::set_reg32(REG_IRQ_SRC, IRQ_TMR0);
    FakeMmio::set_reg8(REG_TMR_STA, 0);

    let now = 1_000 + CLOCK_SYS_CLOCK_1S as u64;
    fake_clock::set_ticks(now);

    service_tmr0::<TestProduct>();

    assert_eq!(
        engine::last_ota_timeout_tick_for_test(),
        now,
        "OTA tick should be restamped when the timeout decrements"
    );
    assert_eq!(
        engine::timeout_seconds_for_test(),
        TEST_OTA_TIMEOUT_SECONDS - 1,
        "exactly one second should be consumed by one interrupt"
    );
    assert_eq!(
        FakeMmio::reg8(REG_TMR_STA),
        1,
        "the TMR0 status bit must be acknowledged"
    );
    assert_no_reboot();
}

/// Tests that the OTA timeout drives the *real* completion funnel with the
/// finish state the platform copied out of its own lock.
#[test]
fn test_tmr0_irq_ota_timeout_finishes_ok_and_reboots() {
    use crate::api::RebootIndication;
    use crate::ota::engine;
    use mesh_protocol::mesh_types::OtaState;
    use mesh_protocol::platform::START_UP_FLAG;

    reset_tmr0_fixture();
    engine::set_mesh_ota_blocked_for_test(true);
    engine::set_timeout_for_test(1);
    engine::set_last_ota_timeout_tick_for_test(1_000);
    engine::set_finished_flag_for_test(OtaState::Ok);
    // A staged image whose firmware flag `arm_ready_flag` accepts.
    FakeFlash::write_slice(STAGING_SECTOR + 8, &START_UP_FLAG.to_le_bytes());
    FakeMmio::set_reg32(REG_IRQ_SRC, IRQ_TMR0);
    FakeMmio::set_reg8(REG_TMR_STA, 0);

    fake_clock::set_ticks(1_000 + CLOCK_SYS_CLOCK_1S as u64);

    service_tmr0::<TestProduct>();

    let mut ready = [0u8; 1];
    FakeFlash::read_slice(READY_FLAG_SECTOR, &mut ready);
    assert_eq!(
        ready[0], FLASH_OTA_READY_FLAG,
        "the Ok finish must arm the boot-time OTA ready sentinel"
    );
    assert_eq!(
        FakeFlash::erase_count(STAGING_SECTOR),
        0,
        "the Ok finish must not erase the staging area"
    );
    // The product-neutral replacement for the lamp's blink assertion: the
    // product hears the success indication exactly once.
    assert_eq!(
        crate::test_product::take_reboots().as_slice(),
        &[RebootIndication::OtaSuccess],
        "the success indication is delivered to the product"
    );
    assert_reboot_latched();
}

/// A mesh supervision timeout that reaches zero without a decision must
/// follow the deployed finish funnel exactly: no erase, no product indication,
/// and the reset latch.
#[test]
fn test_tmr0_irq_ota_timeout_without_a_decision_reboots_without_erasing() {
    use crate::ota::engine;

    reset_tmr0_fixture();
    engine::set_mesh_ota_blocked_for_test(true);
    engine::set_timeout_for_test(1);
    engine::set_last_ota_timeout_tick_for_test(1_000);
    FakeFlash::write_slice(STAGING_SECTOR, &[0x11, 0x22]);
    FakeMmio::set_reg32(REG_IRQ_SRC, IRQ_TMR0);
    FakeMmio::set_reg8(REG_TMR_STA, 0);

    // The boot sentinel starts unarmed (erased to 0xff).
    let mut ready_before = [0u8; 1];
    FakeFlash::read_slice(READY_FLAG_SECTOR, &mut ready_before);

    fake_clock::set_ticks(1_000 + CLOCK_SYS_CLOCK_1S as u64);

    service_tmr0::<TestProduct>();

    assert_eq!(
        FakeFlash::erase_count(STAGING_SECTOR),
        0,
        "a no-decision timeout must not erase the staging area"
    );
    // The staged bytes survive: the area is left dirty on purpose.
    let mut staged = [0u8; 2];
    FakeFlash::read_slice(STAGING_SECTOR, &mut staged);
    assert_eq!(
        staged,
        [0x11, 0x22],
        "the no-decision timeout leaves the dirty staging area for the next boot to clean"
    );
    assert!(
        crate::test_product::take_reboots().is_empty(),
        "a no-decision timeout must not run a product indication"
    );
    let mut ready_after = [0u8; 1];
    FakeFlash::read_slice(READY_FLAG_SECTOR, &mut ready_after);
    assert_eq!(
        ready_after, ready_before,
        "a no-decision timeout must not touch the boot sentinel"
    );
    assert_ne!(
        ready_after[0], FLASH_OTA_READY_FLAG,
        "a no-decision timeout must not claim a staged image"
    );
    assert_reboot_latched();
}
