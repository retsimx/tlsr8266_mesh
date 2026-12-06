#![coverage(off)]

use embassy_executor::Spawner;
use embassy_time::{Duration, Timer};

use crate::config::*;
use crate::light::effects::led_indicate_step;
use crate::light::LightFlashStore;
use crate::product::LightProduct;
use crate::version::BUILD_VERSION;
use tlsr8266_hal::mcu::clock::is_16mhz_xtal;
use tlsr8266_platform::runtime::{
    main_loop_iteration, platform_init, spawn_boot_task, start, RfPower,
};
use tlsr8266_platform::uprintln;

/// The firmware identity the platform stamps on this image.
///
/// The composition root is the one place the build version and the product's own
/// strings meet. `name` is the GATT device name the platform serves, `manufacturer`
/// and `model` are the Device Information strings, `product_id` is the scan
/// response's product UUID, and the record is published in SRAM after the MAC is
/// retrieved.
pub(crate) const FIRMWARE_IDENTITY: tlsr8266_platform::config::FirmwareIdentity =
    tlsr8266_platform::config::FirmwareIdentity {
        vendor_id: VENDOR_ID,
        product_id: 0x0002,
        firmware_version: BUILD_VERSION,
        manufacturer: MANUFACTURER,
        model: MODEL,
        name: DEVICE_NAME,
    };

/// The default mesh credentials this product installs at boot.
///
/// `sdk/` may not name `crate::config` or `crate::version` (design 031 / C-9), so
/// this composition root is the single place the two meet: `main_task` installs
/// the identity and the credentials before the radio starts, and the default is
/// only the host-test fallback. The radio owns nothing but the vendor id; the
/// platform seeds its pairing buffers from these values.
pub(crate) const MESH_DEFAULTS: tlsr8266_platform::config::MeshDefaults =
    tlsr8266_platform::config::MeshDefaults {
        name: MESH_NAME,
        pwd: MESH_PWD,
        pwd_encode_sk: MESH_PWD_ENCODE_SK,
        ltk: MESH_LTK,
        out_of_mesh_name: OUT_OF_MESH,
        pair_valid_flag: PAIR_VALID_FLAG,
    };

/// The main-loop cadence this product chose: 10 ms.
///
/// The platform's slice must run at least that often (it drives the 500 ms
/// re-pair cadence and the 3 s factory-reset window), and the lamp's transition
/// smoothing assumes the same step rate.
pub(crate) const LOOP_INTERVAL_US: u64 = 10_000;

/// The application's single root task.
///
/// `runtime::boot` in `main_entrypoint` has already run the OTA recovery before
/// any clock or IRQ exists, then this task calls the platform's boot in order:
/// [`platform_init`] brings the peripherals and the UART transport up and words
/// the reset reason plus the identity install, [`start`] runs the ordered
/// radio/mesh steps, the platform task set and the interrupt enable, and the
/// loop below runs one platform slice plus the lamp's own work per tick.
#[embassy_executor::task]
pub async fn main_task(spawner: Spawner) {
    // Clock, DMA, GPIO, IRQ, the platform-owned UART transport, the retained
    // state read and the boot reset-reason line, then the identity install. The
    // banner wording stays here: the platform reports values, the product
    // decides what a host reads.
    platform_init(FIRMWARE_IDENTITY, MESH_DEFAULTS);

    uprintln!(
        "Booting FW version {}, xtal: {}MHz",
        BUILD_VERSION,
        if is_16mhz_xtal() { 16 } else { 12 }
    );

    // The lamp's own hardware: TMR1, the two PWM channels, their output pins and
    // the saved colour and on/off state. The write pointer lives here from now
    // on.
    let mut flash_store = crate::light::light_hw_init();

    // Every order-sensitive radio and mesh step, the platform task set, and the
    // interrupt enable that starts the main loop. The lamp reports its on/off
    // state through the platform's status publish.
    start::<LightProduct>(&spawner, RfPower::Power8dBm, crate::light::status_par());

    // The MAC is loaded now, so print it before any host-facing task runs.
    print_mac();

    // Start the light command consumer.
    spawn_boot_task(&spawner, "light_manager", light_manager());

    loop {
        Timer::after(Duration::from_micros(LOOP_INTERVAL_US)).await;

        main_loop(&mut flash_store);
    }
}

/// Print the MAC the platform loaded from flash, in reversed byte order.
fn print_mac() {
    let mac = tlsr8266_platform::mesh::addressing::mac_id();
    uprintln!(
        "MAC Address: {:02X}:{:02X}:{:02X}:{:02X}:{:02X}:{:02X}",
        mac[5],
        mac[4],
        mac[3],
        mac[2],
        mac[1],
        mac[0]
    );
}

/// One main-loop tick: the platform slice, then this product's own work.
///
/// `main_loop_iteration` bumps the heartbeat, feeds the watchdog, reports the
/// platform drop deltas, clears a latched UART error and services the
/// factory-reset window and a due over-mesh re-pair switch; everything after it
/// is the lamp. `main_task` calls this once per `LOOP_INTERVAL_US`.
fn main_loop(flash_store: &mut LightFlashStore) {
    main_loop_iteration::<LightProduct>();

    flash_store.check_light_state_save();

    led_indicate_step();
}

/// Task wrapper for the light command queue consumer.
///
/// `light_manager_task` is a plain `async fn` so the queue owner stays testable
/// without an executor; this shim gives it a task slot.
#[embassy_executor::task]
async fn light_manager() {
    crate::light::light_manager_task().await;
}

#[cfg(test)]
#[coverage(off)]
mod tests {
    use super::*;
    use crate::light::effects::{
        pending_event, reset_for_test as reset_led_controller, LED_EVENT_FLASH_1HZ_4S,
        LED_EVENT_FLASH_2HZ_2S,
    };
    use crate::light::status_probe;
    use crate::light::transitions::begin_transition;
    use mesh_protocol::packet_types::{Packet, PacketL2capHead};
    use mesh_protocol::uart::{UartData, UartMsg, UART_DATA_LEN};
    use tlsr8266_hal::drivers::flash::fake_flash::FakeFlash;
    use tlsr8266_hal::mcu::analog::fake_analog::FakeAnalog;
    use tlsr8266_hal::mcu::clock::fake_clock;
    use tlsr8266_hal::mcu::crypto::fake_crypto;
    use tlsr8266_hal::mcu::irq_i::read_irq_sources;
    use tlsr8266_pac::fake_mmio::FakeMmio;
    use tlsr8266_pac::FLD_IRQ;
    use tlsr8266_platform::api::{
        AdminAction, CredentialChange, PairingEvent, PairingPhase, PlatformEvent, Product,
    };
    use tlsr8266_platform::flash::product_store::PRODUCT_SECTOR;
    use tlsr8266_platform::mesh::addressing::set_device_address;
    use tlsr8266_platform::test_support::{
        enqueue_mesh_tx_for_test, reset_mesh_queues_for_test, rx_capacity_for_test,
        submit_frame_for_test, tx_capacity_for_test,
    };
    use tlsr8266_platform::uart::queues as uart_queues;
    use tlsr8266_platform::uart::queues::{try_receive_for_test, tx_len_for_test};
    use tlsr8266_platform::uart::reset_for_test;
    use tlsr8266_platform::{
        pair_setting_flag, set_pair_setting_flag, set_paired_login_for_test, set_security_enabled,
        PairAuthState,
    };
    use tlsr8266_radio::set_link_connect_tick;

    /// Deliver one platform pairing event through the product seam.
    fn deliver_pairing_event(event: PairingEvent) {
        LightProduct::on_event(PlatformEvent::Pairing(event));
    }

    /// Credential provisioning is indicated by the product; the platform has
    /// already rebuilt the node table and republished self.
    fn assert_provisioning_indicated(act: impl FnOnce()) {
        reset_led_controller();
        status_probe::reset();
        set_device_address(0x0034);
        tlsr8266_platform::mesh::node::reset_for_test();
        tlsr8266_platform::mesh::node::init_table();

        act();

        assert_eq!(pending_event(), LED_EVENT_FLASH_1HZ_4S);
        assert_eq!(
            status_probe::calls(),
            0,
            "the product no longer republishes; the platform does"
        );
    }

    /// `reg_irq_src` and `reg_irq_mask`: the pending and enabled source sets.
    const REG_IRQ_SRC: u32 = 0x648;
    const REG_IRQ_MASK: u32 = 0x640;
    /// `reg_pwm_cmp` for channel G: the lamp's cool-white duty register.
    const PWM_G_CMP: u32 = 0x794;

    /// The HAL host seams are process-wide singletons, so every test that
    /// observes them starts from a known-empty bank, analog plane and clock.
    fn reset_fakes() {
        FakeMmio::reset();
        FakeAnalog::reset();
        fake_clock::reset();
        fake_crypto::reset();
        FakeFlash::reset();
    }

    /// Frames the logging sink queued on the platform transport, in order.
    ///
    /// Logging names `tlsr8266_platform::uart` directly now, so a line lands on
    /// the 12-slot transmit channel instead of a registered adapter. The tests
    /// drain the channel; every line they drive is short enough to fit.
    fn log_frames() -> std::vec::Vec<UartData> {
        let mut frames = std::vec::Vec::new();
        while let Some(frame) = try_receive_for_test() {
            frames.push(frame);
        }
        frames
    }

    // --- Helper Functions ---

    /// Resets global state for testing, including the drop-report marks.
    ///
    /// The platform's drop marks are process-wide, so a test that drives
    /// `main_loop` must start from a zero mark or it inherits the previous
    /// test's delta and logs a line it did not create.
    fn reset_test_globals() {
        set_security_enabled(false);
        set_paired_login_for_test(false);
        set_link_connect_tick(0);
        tlsr8266_platform::runtime::reset_drop_deltas_for_test();
    }

    /// Creates a test Packet with default values
    fn create_test_packet() -> Packet {
        Packet {
            head: PacketL2capHead::default(),
        }
    }

    /// Clears the platform UART transport and the HAL host seams.
    ///
    /// Logging queues straight onto the transport, so resetting it is what
    /// empties the captured frames and the drop counters; the marks are cleared
    /// too, or the first `main_loop` tick would report an earlier test's drops.
    fn reset_log_capture() {
        reset_for_test();
        tlsr8266_platform::runtime::reset_drop_deltas_for_test();
        FakeMmio::reset();
        FakeAnalog::reset();
        FakeFlash::reset();
    }

    /// A mesh queue overflow is logged once per claimed delta, and the mark
    /// advances so a second pass over the same counter stays silent (design D8).
    #[test]
    fn test_report_mesh_queue_drops_logs_each_delta_once() {
        reset_log_capture();
        reset_mesh_queues_for_test();
        reset_test_globals();

        let packet = create_test_packet();
        let frame = tlsr8266_radio::RadioFrame {
            tag: tlsr8266_radio::FrameIngressTag::RfValidatedAux,
            packet,
        };
        for _ in 0..rx_capacity_for_test() {
            assert!(submit_frame_for_test(frame));
        }
        assert!(!submit_frame_for_test(frame), "the RX queue is full");
        for _ in 0..tx_capacity_for_test() {
            assert!(enqueue_mesh_tx_for_test(&packet, 0, 0));
        }
        assert!(
            !enqueue_mesh_tx_for_test(&packet, 0, 0),
            "the TX queue is full"
        );

        // The main loop is the one production caller: this also proves the
        // wiring, not just the helper.
        main_loop(&mut LightFlashStore::default());

        let frames = log_frames();
        assert_eq!(frames.len(), 2, "one line per queue");
        assert_eq!(
            frames[0],
            expected_print(b"mesh queue full: tx +1 (total 1)\n")
        );
        assert_eq!(
            frames[1],
            expected_print(b"mesh queue full: rx +1 (total 1)\n")
        );

        main_loop_iteration::<LightProduct>();
        assert!(
            log_frames().is_empty(),
            "unchanged counters must not log again"
        );

        assert!(
            !submit_frame_for_test(frame),
            "still full, so one more drop"
        );
        main_loop_iteration::<LightProduct>();

        let frames = log_frames();
        assert_eq!(frames.len(), 1, "the new delta is logged");
        assert_eq!(
            frames[0],
            expected_print(b"mesh queue full: rx +1 (total 2)\n")
        );

        // Leave the process-wide queues and marks clean for the next test.
        reset_mesh_queues_for_test();
        reset_test_globals();
    }

    /// The UART transmit-queue overflow line waits for the backlog to drain.
    ///
    /// The counter can be ahead of the shown value while the queue is saturated:
    /// the line is itself a frame on that queue, so writing it then would drop
    /// the report, bump the counter and report again. The mark advances only when
    /// a line is actually written, so the pending delta lands on a later pass.
    #[test]
    fn test_report_uart_tx_queue_drops_waits_for_headroom() {
        reset_log_capture();
        // The platform slice reports every counter, so start from empty queues
        // and zero marks: a leftover mesh drop would be a second frame here.
        reset_mesh_queues_for_test();
        reset_test_globals();

        let msg = UartData {
            len: UART_DATA_LEN as u32,
            data: [0; UART_DATA_LEN],
        };
        for _ in 0..uart_queues::TX_CAPACITY {
            assert!(uart_queues::enqueue_tx(&msg));
        }
        assert!(!uart_queues::enqueue_tx(&msg), "the TX channel is full");
        assert_eq!(uart_queues::dropped_tx(), 1);

        main_loop_iteration::<LightProduct>();
        assert_eq!(
            tx_len_for_test(),
            uart_queues::TX_CAPACITY,
            "no report is written into a saturated queue"
        );

        // Drain to exactly halfway: `len > capacity / 2` is false, so the
        // suppressed delta is delivered now.
        for _ in 0..uart_queues::TX_CAPACITY / 2 {
            assert!(try_receive_for_test().is_some());
        }
        main_loop_iteration::<LightProduct>();

        let frames = log_frames();
        assert_eq!(
            frames.last(),
            Some(&expected_print(b"uart queue full: tx +1 (total 1)\n")),
            "the pending delta is reported once there is headroom"
        );

        main_loop_iteration::<LightProduct>();
        assert!(
            try_receive_for_test().is_none(),
            "an unchanged counter must not log again"
        );

        // Leave the process-wide queue and marks clean for the next test.
        reset_for_test();
        reset_test_globals();
    }

    /// `try_send_terminate_packet` must report `false` without a free packet slot
    /// and `true` once `PKT_TERMINATE` is queued.
    ///
    /// The radio facade still owns this queueing primitive; the platform's
    /// completion handshake (`tlsr8266_platform::ota::engine::tests::
    /// terminate_countdown_arms_at_six_and_reboots`) is its only production
    /// caller, and it arms its countdown from this return value.
    #[test]
    fn test_try_send_terminate_packet_reports_whether_the_packet_was_queued() {
        // Datasheet offsets of the DMA TX queue registers.
        const REG_DMA_TX_RPTR: u32 = 0x52a;
        const REG_DMA_TX_WPTR: u32 = 0x52b;

        // Buffer near capacity: (5 - 2) & 7 == 3, so `is_add_packet_buf_ready`
        // is false and nothing may be queued.
        FakeMmio::reset();
        FakeMmio::set_reg8(REG_DMA_TX_WPTR, 5);
        FakeMmio::set_reg8(REG_DMA_TX_RPTR, 2);
        assert!(
            !tlsr8266_radio::try_send_terminate_packet::<
                tlsr8266_platform::coex::PlatformRadio<LightProduct>,
            >(),
            "a full packet buffer must not report a queued terminate packet"
        );

        // Plenty of room: (2 - 0) & 7 == 2, so the packet is queued.
        FakeMmio::reset();
        FakeMmio::set_reg8(REG_DMA_TX_WPTR, 2);
        FakeMmio::set_reg8(REG_DMA_TX_RPTR, 0);
        assert!(
            tlsr8266_radio::try_send_terminate_packet::<
                tlsr8266_platform::coex::PlatformRadio<LightProduct>,
            >(),
            "a free packet buffer must report the queued terminate packet"
        );
    }

    // --- Tests for rf_link_response_callback ---

    #[test]
    fn test_pairing_event_credentials_provisioned() {
        assert_provisioning_indicated(|| {
            deliver_pairing_event(PairingEvent::CredentialsChanged(
                CredentialChange::Provisioned,
            ))
        });
    }

    #[test]
    fn test_pairing_event_credentials_reloaded_indicates_nothing() {
        reset_led_controller();
        status_probe::reset();

        deliver_pairing_event(PairingEvent::CredentialsChanged(CredentialChange::Reloaded));

        assert_eq!(
            status_probe::calls(),
            0,
            "the platform republishes; the product does not"
        );
        assert_eq!(pending_event(), 0, "a reload is not indicated");
    }

    #[test]
    fn test_pairing_event_pairing_deleted() {
        // Clear LED event before test
        reset_led_controller();

        // Execute
        deliver_pairing_event(PairingEvent::AdminAction(AdminAction::PairingDeleted));

        // Verify
        assert_eq!(pending_event(), LED_EVENT_FLASH_1HZ_4S);

        // Cleanup
        reset_led_controller();
    }

    #[test]
    fn test_pairing_event_pairing_timed_out() {
        // Clear LED event before test
        reset_led_controller();

        // Execute
        deliver_pairing_event(PairingEvent::StateChanged(PairingPhase::TimedOut));

        // Verify
        assert_eq!(pending_event(), LED_EVENT_FLASH_2HZ_2S);

        // Cleanup
        reset_led_controller();
    }

    // --- Tests for main_loop ---

    /// One `main_loop` tick drives each stage, observed through what the stages
    /// actually change: the luminance save (the light tick), the platform's
    /// pairing service reached through the radio's typed coexistence call, and
    /// the LED controller (the blink stage).
    #[test]
    fn test_main_loop_structure() {
        reset_test_globals();
        crate::light::reset_for_test();
        tlsr8266_platform::factory_reset::reset_for_test();
        reset_fakes();

        // Seed a pending luminance save: a colour transition stamps
        // `last_transition_time`.
        fake_clock::set_ticks(1000);
        begin_transition(500, 300, 800);
        fake_clock::set_ticks(1000 + 5000 * 1000 * 32 + 1);

        // An expired pairing window the radio's pairing service must settle.
        set_pair_setting_flag(PairAuthState::PairSetting);
        tlsr8266_platform::mesh::repair::expire_pairing_window_for_test();

        // A pending blink the LED stage must consume.
        crate::light::effects::config_led_event(LED_EVENT_FLASH_1HZ_4S);
        assert_eq!(pending_event(), LED_EVENT_FLASH_1HZ_4S);

        // Execute main_loop
        let mut flash_store = LightFlashStore::default();
        main_loop(&mut flash_store);

        // The light tick saved the luminance entry.
        let mut saved = [0u8; 7];
        FakeFlash::read_slice(PRODUCT_SECTOR, &mut saved);
        assert_eq!(saved[0], 0xA5, "the tick's save path ran");
        // The radio service reached the platform's pairing service: the expired
        // window was settled.
        assert_eq!(
            pair_setting_flag(),
            PairAuthState::PairSetted,
            "rf_link_slave_proc must service pairing through the coexistence call"
        );
        // The LED stage consumed the pending event.
        assert_eq!(
            pending_event(),
            0,
            "led_indicate_step must start the pending blink"
        );
        reset_led_controller();
    }

    // --- Tests for LightProduct::on_irq ---

    /// Every PWM compare write to channel G, the cool-white duty.
    fn pwm_duty_writes() -> usize {
        FakeMmio::writes()
            .into_iter()
            .filter(|write| write.addr == (PWM_G_CMP | tlsr8266_pac::REG_BASE_ADDR))
            .count()
    }

    /// `LightProduct::on_irq` steps the lamp engine for a TMR1 source and does
    /// nothing for a source set without one.
    ///
    /// The platform acknowledges the pending source before the call and never
    /// reports a platform or radio bit, so this is the product half of the TMR1
    /// arm the hand-written fan-out used to hold.
    #[test]
    fn test_on_irq_steps_the_light_engine_only_for_tmr1() {
        // TMR1 pending and unmasked: one transition step, one duty write.
        reset_test_globals();
        reset_fakes();
        tlsr8266_radio::set_receive_window_open(false);
        crate::light::reset_for_test();
        FakeMmio::set_reg32(REG_IRQ_SRC, FLD_IRQ::TMR1_EN.bits());
        FakeMmio::set_reg32(REG_IRQ_MASK, FLD_IRQ::TMR1_EN.bits());
        let sources = read_irq_sources().product();
        assert!(sources.is_tmr1(), "the TMR1 source must be pending");
        FakeMmio::clear_writes();

        LightProduct::on_irq(sources);

        assert_eq!(
            pwm_duty_writes(),
            1,
            "a TMR1 source must step the light transition engine exactly once"
        );

        // GPIO alone: still a product source, but not the lamp's timer. The
        // engine is stopped so a step would be invisible, not merely different.
        crate::light::reset_for_test();
        FakeMmio::set_reg32(REG_IRQ_SRC, FLD_IRQ::GPIO_EN.bits());
        FakeMmio::set_reg32(REG_IRQ_MASK, FLD_IRQ::GPIO_EN.bits());
        let sources = read_irq_sources().product();
        assert!(!sources.is_tmr1(), "GPIO alone is not the lamp's timer");
        FakeMmio::clear_writes();

        LightProduct::on_irq(sources);

        assert_eq!(
            pwm_duty_writes(),
            0,
            "a source set without TMR1 must not step the light engine"
        );
    }

    /// Regression (issue 126): a transition step takes up to 0.6 ms in the
    /// interrupt handler, and TMR1 keeps firing for the whole fade. While a BLE
    /// receive window is open that delayed the RF RX interrupt past the point
    /// where the radio overwrites a packet it has acknowledged, so the lamp
    /// must skip the step and step the fade at the next TMR1 tick after the
    /// window has closed.
    #[test]
    fn test_on_irq_skips_the_step_while_a_ble_receive_window_is_open() {
        reset_test_globals();
        reset_fakes();
        crate::light::reset_for_test();
        FakeMmio::set_reg32(REG_IRQ_SRC, FLD_IRQ::TMR1_EN.bits());
        FakeMmio::set_reg32(REG_IRQ_MASK, FLD_IRQ::TMR1_EN.bits());
        let sources = read_irq_sources().product();
        FakeMmio::clear_writes();

        tlsr8266_radio::set_receive_window_open(true);
        LightProduct::on_irq(sources);
        assert_eq!(
            pwm_duty_writes(),
            0,
            "no transition step while the receive window is open"
        );

        tlsr8266_radio::set_receive_window_open(false);
        LightProduct::on_irq(sources);
        assert_eq!(
            pwm_duty_writes(),
            1,
            "the next TMR1 interrupt after the window steps the fade"
        );
    }

    // --- Test helpers ---

    fn expected_print(bytes: &[u8]) -> UartData {
        let mut message = UartData {
            len: UART_DATA_LEN as u32,
            data: [0; UART_DATA_LEN],
        };

        message.data[2] = UartMsg::PrintMessage as u8;
        message.data[3..3 + bytes.len()].copy_from_slice(bytes);

        message
    }
}
