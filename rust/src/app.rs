#![coverage(off)]
use core::mem::size_of;

use embassy_executor::Spawner;

#[cfg(not(test))]
use embassy_time::{Duration, Timer};

use crate::config::*;
use crate::light::effects::{adv_private_to_bytes, build_vendor_adv_data, led_indicate_step};
use crate::light::{device_status_update, LightFlashStore, PMW_MAX_TICK};
use crate::product::{LightPlatform, LightPlatformGatt, LightPlatformRadio, LightProduct};
use crate::version::BUILD_VERSION;
use mesh_protocol::packet_types::Packet;
use tlsr8266_hal::drivers::pwm::{pwm_set_duty, pwm_start};
use tlsr8266_hal::mcu::clock::{is_16mhz_xtal, CLOCK_SYS_CLOCK_1S, CLOCK_SYS_CLOCK_1US};
use tlsr8266_hal::mcu::gpio::{gpio_set_func, AS_GPIO};
use tlsr8266_platform::diagnostics::{
    read_panic_preview, record_breadcrumb, BootResetReason, CRUMB_INIT_DONE,
};
use tlsr8266_platform::mesh::repair::{mesh_pair_init, mesh_pair_proc_effect};
use tlsr8266_platform::uprintln;
use tlsr8266_radio::ble::connection::{
    light_check_tick_per_us, rf_link_slave_pairing_enable, rf_link_slave_proc,
};
use tlsr8266_radio::mesh_ll::adv::RfPower;
use tlsr8266_radio::rf::drv_8266::{rf_drv_init, rf_link_slave_init, rf_set_power_level_index};
use tlsr8266_radio::types::*;
use tlsr8266_radio::{check_auth_timeout, radio_config, set_adv_private_data};

// One shared packet window owns BLE status and OTA staging. Keep the platform
// window depth and the 48-byte Packet layout in sync at compile time.
mesh_protocol::const_assert!(tlsr8266_platform::window::PACKET_WINDOW_SLOTS == 16);
mesh_protocol::const_assert!(size_of::<[Packet; 16]>() == 768);

/// The firmware identity the platform stamps on this image.
///
/// The composition root is the one place the build version and the product's own
/// strings meet. `name` is the GATT device name the platform serves, and the
/// record is published in SRAM after the MAC is retrieved.
pub(crate) const FIRMWARE_IDENTITY: tlsr8266_platform::config::FirmwareIdentity =
    tlsr8266_platform::config::FirmwareIdentity {
        vendor_id: VENDOR_ID,
        product_id: 0,
        firmware_version: BUILD_VERSION,
        manufacturer: MANUFACTURER,
        model: MODEL,
        name: DEVICE_NAME,
        capabilities: CAPABILITIES,
    };

/// The board configuration the radio layer runs with.
///
/// `sdk/` may not name `crate::config` or `crate::version` (design 031 / C-9), so
/// this composition root is the single place the two meet: `main_task` installs
/// the identity and configuration before the radio starts, and the default is
/// only the host-test fallback.
pub(crate) const RADIO_CONFIG: tlsr8266_radio::RadioConfig = tlsr8266_radio::RadioConfig {
    vendor_id: crate::config::VENDOR_ID,
    default_mesh_name: crate::config::MESH_NAME,
    default_mesh_pwd: crate::config::MESH_PWD,
    default_mesh_pwd_encode_sk: crate::config::MESH_PWD_ENCODE_SK,
    default_mesh_ltk: crate::config::MESH_LTK,
    out_of_mesh_name: crate::config::OUT_OF_MESH,
    pair_valid_flag: crate::config::PAIR_VALID_FLAG,
};

/// The application's single root task.
///
/// Boot order is normative (design 018 §5) and is a composition of platform
/// steps: `runtime::boot` in `main_entrypoint` has already run the OTA recovery
/// before any clock or IRQ exists, then this task brings the peripherals up
/// through `runtime::platform_init`, words and prints the reset reason, installs
/// the remaining cross-layer hook **before** `rf_drv_init` populates the
/// radio, and only then starts the platform task set and enters the main loop.
#[embassy_executor::task]
pub async fn main_task(spawner: Spawner) {
    // Minimal compile-time product composition reference. Live callback
    // dispatch uses the existing application ownership below; composing the real
    // 28-handle GATT profile here proves the platform/product split links.
    let _light_platform = LightPlatform::new();
    let _light_gatt = LightPlatformGatt::legacy_profile();
    let _light_rf_plan = <LightPlatformRadio as tlsr8266_radio::RadioCoexistence>::auxiliary_rf();

    // Clock, DMA, GPIO, IRQ and the platform-owned UART transport, then the
    // retained-state read. The banner wording stays here: the platform reports
    // values, the product decides what a host reads.
    let reason = tlsr8266_platform::runtime::platform_init();
    log_boot_reset_reason(reason);

    uprintln!(
        "Booting FW version {}, xtal: {}MHz",
        BUILD_VERSION,
        if is_16mhz_xtal() { 16 } else { 12 }
    );

    // The light subsystem owns the lamp but not the mesh node table: publish its
    // on/off state through the platform's status hook instead of letting `light`
    // depend on the mesh runtime. Registered here, before any mesh traffic exists.
    crate::light::set_status_update_hook(tlsr8266_platform::mesh::node::update_local_status);

    // Install the board configuration and the firmware identity before the
    // radio starts: the first advertisement must already carry the vendor id,
    // and the platform seeds the pairing and GATT identity buffers from them.
    tlsr8266_platform::install_config(FIRMWARE_IDENTITY, RADIO_CONFIG);

    rf_drv_init(
        true,
        tlsr8266_platform::config::FLASH_MAP
            .region(tlsr8266_platform::config::RegionKind::Mac)
            .start,
    );

    // Run our initialisation; the lamp's write pointer lives here from now on
    let mut flash_store = user_init();
    record_breadcrumb(CRUMB_INIT_DONE);

    // Start the mesh packet sender / receive handler, both UART tasks and the
    // panic report. Every boot spawn reports a spawn-graph wiring bug and
    // reboots instead of unwrapping into the panic handler.
    tlsr8266_platform::runtime::spawn_platform_tasks::<LightProduct>(&spawner);

    // Start the light command consumer
    tlsr8266_platform::runtime::spawn_boot_task(&spawner, "light_manager", light_manager());

    // Ready to go, enable interrupts and announce the boot.
    tlsr8266_platform::runtime::enable_and_report();

    loop {
        main_loop(&mut flash_store).await;
    }
}

/// The executor's initial closure: spawn the one root task.
///
/// `runtime::boot` takes a plain `fn(&Spawner)` so it never has to know a
/// product's task type, and this is where the task macro's constructor is
/// consumed.
pub fn spawn_main(spawner: &Spawner) {
    tlsr8266_platform::runtime::spawn_boot_task(spawner, "main_task", main_task(*spawner));
}

/// Marker appended to a panic body that was clipped to fit the UART stream.
const PANIC_LOG_TRUNCATED: &str = "...";

/// Prints why the previous boot ended.
///
/// `#[inline(never)]`: the panic preview buffer and the formatting would
/// otherwise be carried in `main_task`'s future for the whole of boot.
#[inline(never)]
fn log_boot_reset_reason(reason: BootResetReason) {
    match reason {
        // No retained sentinel: the previous boot ended normally.
        BootResetReason::Clean => {}
        BootResetReason::Watchdog { breadcrumb } => {
            uprintln!("[WD_RESET] sentinel=0xa5 breadcrumb={}", breadcrumb);
        }
        BootResetReason::Panic { breadcrumb } => {
            // A record that is not trusted at all is reported as nothing rather
            // than as an empty message; a flash read failure is reported as an
            // explicit unreadable marker instead of a partial body.
            let preview = match read_panic_preview() {
                Ok(Some(preview)) => preview,
                Ok(None) => return,
                Err(()) => {
                    uprintln!(
                        "[PANIC] sentinel=0xe1 breadcrumb={} msg=<unreadable>",
                        breadcrumb
                    );
                    return;
                }
            };

            let body = core::str::from_utf8(&preview.buf[..preview.len]).unwrap_or("");
            let ellipsis = if preview.truncated {
                PANIC_LOG_TRUNCATED
            } else {
                ""
            };

            uprintln!(
                "[PANIC] sentinel=0xe1 breadcrumb={} msg={}{}",
                breadcrumb,
                body,
                ellipsis
            );
        }
    }
}

pub fn light_hw_timer_config() {
    // Enable timer1 interrupts for controlling light transitions. TMR1 is the
    // one timer this product owns; TMR0 is the platform's time base and is
    // configured by `runtime::platform_init`.
    tlsr8266_hal::mcu::irq_i::irq_enable_tmr1();
    tlsr8266_hal::mcu::timer::tmr1_configure(CLOCK_SYS_CLOCK_1S / 120); // ~ 120hz
}

fn light_init_default() {
    light_check_tick_per_us(CLOCK_SYS_CLOCK_1US);

    rf_link_slave_pairing_enable(true);
    rf_set_power_level_index(RfPower::Power8dBm as u32);

    light_hw_timer_config();

    mesh_pair_init();
}

/// Initialise the lamp and hand the caller the persisted-brightness store that
/// the main loop owns from here on.
pub fn user_init() -> LightFlashStore {
    // Recover a staging area left dirty by a reset mid-transfer, before any
    // OTA machinery can run.
    tlsr8266_platform::ota::check_ota_area_startup();

    light_init_default();

    pwm_set_duty(PWMID_G, PMW_MAX_TICK, 0);
    pwm_set_duty(PWMID_B, PMW_MAX_TICK, PMW_MAX_TICK);

    pwm_start(PWMID_G);
    pwm_start(PWMID_B);

    gpio_set_func(PWM_G as u32, !AS_GPIO);
    gpio_set_func(PWM_B as u32, !AS_GPIO);

    //retrieve lumen value
    let flash_store = LightFlashStore::retrieve_from_flash();

    // The platform owns identity: load the MAC/address/group log, seed the
    // node table and publish the retained MAC/version/CRC record before the
    // radio reads its identity snapshot.
    tlsr8266_platform::mesh::addressing::retrieve_dev_grp_address();
    tlsr8266_platform::mesh::node::init_table();
    tlsr8266_platform::publish_device_ident();

    rf_link_slave_init::<LightPlatformRadio>(40000);

    // Print MAC address now that it has been loaded from flash (reversed byte order)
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

    // The platform owns the whole five-step power-cycle policy: on a completed
    // sequence this erases the configuration, tells the product (which blinks)
    // and reboots, so it does not return on target.
    tlsr8266_platform::factory_reset::handle_boot_sequence::<LightProduct>();

    // Brand the device: the light subsystem builds the two private advertisement
    // payloads from the loaded MAC, the configured vendor id and the device
    // address, and the radio facade installs them together with the manufacturer
    // bytes the advertisement filter matches on.
    let (pri, rsp) = build_vendor_adv_data(
        tlsr8266_platform::mesh::addressing::mac_id(),
        radio_config().vendor_id,
        tlsr8266_platform::mesh::addressing::device_address(),
    );
    set_adv_private_data(pri, &adv_private_to_bytes(&pri), rsp);

    device_status_update();
    tlsr8266_platform::set_security_enabled(true);

    flash_store
}

fn light_auth_check() {
    // The auth-window policy lives on the radio facade: with security on and no
    // login, the first-connection timestamp is cleared once `AUTH_TIME` has
    // elapsed. The connection itself is kept.
    check_auth_timeout::<LightPlatformRadio>(AUTH_TIME);
}

/// One main-loop tick's worth of light work.
///
/// Takes the flash store by `&mut`: handing it over by mutable reference, rather
/// than sharing a `Clone`, is the whole point of the ownership split between
/// `main_task` and the loop body. Tests drive the real function and assert its
/// observable effects (`clock_time_exceed`, `flash_write_page`).
fn light_user_func(flash_store: &mut LightFlashStore) {
    flash_store.check_light_state_save();

    light_auth_check();
    mesh_pair_proc_effect::<LightProduct>();
}

/// One main-loop tick: the platform slice, then this product's own work.
///
/// `main_loop_iteration` bumps the heartbeat, feeds the watchdog, reports the
/// platform drop deltas and clears a latched UART error; everything after it is
/// the lamp. It only runs once per `LOOP_INTERVAL_US`.
pub async fn main_loop(flash_store: &mut LightFlashStore) {
    #[cfg(not(test))]
    Timer::after(Duration::from_micros(LOOP_INTERVAL_US)).await;

    tlsr8266_platform::runtime::main_loop_iteration();

    light_user_func(flash_store);
    rf_link_slave_proc::<LightPlatformRadio>();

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
    use core::sync::atomic::Ordering;

    use super::*;
    use crate::light::effects::{
        pending_event, reset_for_test as reset_led_controller, LED_EVENT_FLASH_1HZ_4S,
        LED_EVENT_FLASH_2HZ_2S,
    };
    use crate::light::status_probe;
    use crate::light::transitions::begin_transition;
    use futures::executor::block_on;
    use mesh_protocol::packet_types::PacketL2capHead;
    use mesh_protocol::uart::{UartData, UartMsg, UART_DATA_LEN};
    use tlsr8266_hal::drivers::flash::fake_flash::{FakeFlash, FakeFlashMode};
    use tlsr8266_hal::mcu::analog::fake_analog::FakeAnalog;
    use tlsr8266_hal::mcu::clock::fake_clock;
    use tlsr8266_hal::mcu::crypto::fake_crypto;
    use tlsr8266_pac::fake_mmio::FakeMmio;
    use tlsr8266_pac::{FLD_IRQ, FLD_MASTER_SPI, FLD_TMR};
    use tlsr8266_platform::config::{RegionKind, FLASH_MAP};
    use tlsr8266_platform::diagnostics::{
        CRUMB_MAIN_LOOP, CRUMB_PANIC, PANIC_LOG_BODY_MAX, PANIC_READ_MAX,
    };
    use tlsr8266_platform::flash::luminance::LUMINANCE_SECTOR;
    // The pairing types are only named by the event-path tests below: the
    // composition root no longer owns that handler.
    use tlsr8266_hal::common::sync::SimplifyLS;
    use tlsr8266_platform::api::{
        AdminAction, CredentialChange, PairingEvent, PairingPhase, PlatformEvent,
    };
    use tlsr8266_platform::mesh::addressing::{set_device_address, set_mac_id};
    use tlsr8266_platform::mesh::node::MESH_NODE_MAX;
    use tlsr8266_platform::mesh::queues as mesh_queues;
    use tlsr8266_platform::uart::queues as uart_queues;
    use tlsr8266_platform::uart::queues::TX_CHANNEL;
    use tlsr8266_platform::uart::reset_for_test;
    use tlsr8266_platform::{
        is_mesh_pair_enabled, is_security_enabled, pair_setting_flag, set_pair_setting_flag,
        set_paired_login, set_security_enabled, PairAuthState,
    };
    use tlsr8266_radio::rf::drv_8266::BLE_PERIPHERAL_ADVERTISING_ENABLED;
    use tlsr8266_radio::rf::drv_8266::{BLE_SCAN_RESPONSE_INTERVAL_US, PKT_ADV};
    use tlsr8266_radio::{
        adv_private_data, first_connection_timestamp, flash_config_index,
        set_first_connection_timestamp,
    };

    // The map's sectors, so no test pins a flash address of its own.
    const MAC_SECTOR: u32 = FLASH_MAP.region(RegionKind::Mac).start;
    const PAIRING_SECTOR: u32 = FLASH_MAP.region(RegionKind::Pairing).start;
    const RESET_COUNT_SECTOR: u32 = FLASH_MAP.region(RegionKind::ResetCount).start;
    const STAGING_SECTOR: u32 = FLASH_MAP.region(RegionKind::OtaStaging).start;
    // The panic record's sector and flag.
    const PANIC_SECTOR: u32 = FLASH_MAP.region(RegionKind::Panic).start;
    const PANIC_VALID_FLAG: u8 = tlsr8266_platform::config::PANIC_VALID_FLAG;

    /// Deliver one platform pairing event through the product seam.
    fn deliver_pairing_event(event: PairingEvent) {
        LightPlatform::on_event(PlatformEvent::Pairing(event));
    }

    /// Credential provisioning rebuilds the node table, republishes status and
    /// flashes the indicator.
    fn assert_node_table_and_status_rebuilt(act: impl FnOnce()) {
        reset_led_controller();
        status_probe::reset();
        set_device_address(0x0034);
        tlsr8266_platform::mesh::node::reset_for_test();
        tlsr8266_platform::mesh::node::init_table();

        act();

        assert_eq!(pending_event(), LED_EVENT_FLASH_1HZ_4S);
        assert_eq!(status_probe::calls(), 1);
        assert_eq!(MESH_NODE_MAX.get(), 1, "the node table holds self again");
    }

    /// `reg_irq_en`: the global interrupt enable register.
    const REG_IRQ_EN: u32 = 0x643;
    /// `reg_pwdn_ctrl`: written by `mcu_trigger_reboot`.
    const REG_PWDN_CTRL: u32 = 0x6f;
    /// `reg_gpio_gpio_func` plus the port C register offset (`(pin >> 8) << 3`).
    const REG_GPIO_PC_FUNC: u32 = 0x586 + 0x10;

    /// The HAL host seams are process-wide singletons, so every test that
    /// observes them starts from a known-empty bank, analog plane and clock.
    fn reset_fakes() {
        FakeMmio::reset();
        FakeAnalog::reset();
        fake_clock::reset();
        fake_crypto::reset();
        FakeFlash::reset();
    }

    /// Read one byte of the fake NOR array.
    fn flash_byte(addr: u32) -> u8 {
        let mut got = [0u8; 1];
        FakeFlash::read_slice(addr, &mut got);
        got[0]
    }

    /// Frames the logging sink queued on the platform transport, in order.
    ///
    /// Logging names `tlsr8266_platform::uart` directly now, so a line lands on
    /// the 12-slot transmit channel instead of a registered adapter. The tests
    /// drain the channel; every line they drive is short enough to fit.
    fn log_frames() -> std::vec::Vec<UartData> {
        let mut frames = std::vec::Vec::new();
        while let Ok(frame) = TX_CHANNEL.try_receive() {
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
        set_paired_login(false);
        set_first_connection_timestamp(0);
        tlsr8266_platform::runtime::reset_drop_deltas_for_test();
    }

    /// Creates a test Packet with default values
    fn create_test_packet() -> Packet {
        Packet {
            head: PacketL2capHead::default(),
        }
    }

    /// A mesh queue overflow is logged once per claimed delta, and the mark
    /// advances so a second pass over the same counter stays silent (design D8).
    #[test]
    fn test_report_mesh_queue_drops_logs_each_delta_once() {
        reset_log_capture();
        mesh_queues::reset_for_test();
        reset_test_globals();

        let packet = create_test_packet();
        let frame = tlsr8266_radio::RadioFrame {
            tag: tlsr8266_radio::FrameIngressTag::RfValidatedAux,
            rf_validated: true,
            packet,
        };
        for _ in 0..mesh_queues::rx_capacity() {
            assert!(mesh_queues::submit_frame(frame));
        }
        assert!(!mesh_queues::submit_frame(frame), "the RX queue is full");
        for _ in 0..mesh_queues::MESH_TX_QUEUE_CAPACITY {
            assert!(mesh_queues::enqueue_mesh_tx(&packet, 0, 0));
        }
        assert!(
            !mesh_queues::enqueue_mesh_tx(&packet, 0, 0),
            "the TX queue is full"
        );

        // The main loop is the one production caller: this also proves the
        // wiring, not just the helper.
        block_on(main_loop(&mut LightFlashStore::default()));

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

        tlsr8266_platform::runtime::main_loop_iteration();
        assert!(
            log_frames().is_empty(),
            "unchanged counters must not log again"
        );

        assert!(
            !mesh_queues::submit_frame(frame),
            "still full, so one more drop"
        );
        tlsr8266_platform::runtime::main_loop_iteration();

        let frames = log_frames();
        assert_eq!(frames.len(), 1, "the new delta is logged");
        assert_eq!(
            frames[0],
            expected_print(b"mesh queue full: rx +1 (total 2)\n")
        );

        // Leave the process-wide queues and marks clean for the next test.
        mesh_queues::reset_for_test();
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
        mesh_queues::reset_for_test();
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

        tlsr8266_platform::runtime::main_loop_iteration();
        assert_eq!(
            TX_CHANNEL.len(),
            uart_queues::TX_CAPACITY,
            "no report is written into a saturated queue"
        );

        // Drain to exactly halfway: `len > capacity / 2` is false, so the
        // suppressed delta is delivered now.
        for _ in 0..uart_queues::TX_CAPACITY / 2 {
            assert!(TX_CHANNEL.try_receive().is_ok());
        }
        tlsr8266_platform::runtime::main_loop_iteration();

        let frames = log_frames();
        assert_eq!(
            frames.last(),
            Some(&expected_print(b"uart queue full: tx +1 (total 1)\n")),
            "the pending delta is reported once there is headroom"
        );

        tlsr8266_platform::runtime::main_loop_iteration();
        assert!(
            TX_CHANNEL.try_receive().is_err(),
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
            !tlsr8266_radio::try_send_terminate_packet::<LightPlatformRadio>(),
            "a full packet buffer must not report a queued terminate packet"
        );

        // Plenty of room: (2 - 0) & 7 == 2, so the packet is queued.
        FakeMmio::reset();
        FakeMmio::set_reg8(REG_DMA_TX_WPTR, 2);
        FakeMmio::set_reg8(REG_DMA_TX_RPTR, 0);
        assert!(
            tlsr8266_radio::try_send_terminate_packet::<LightPlatformRadio>(),
            "a free packet buffer must report the queued terminate packet"
        );
    }

    // --- Tests for light_hw_timer_config ---

    #[test]
    fn test_light_hw_timer_config_enables_tmr1_only() {
        // TMR1 is the product's timer, so this call enables it, programs its
        // capture and leaves it running. TMR0 is the platform's time base and
        // belongs to `runtime::platform_init`, so nothing here may touch it.

        // Seed an unrelated irq-mask bit and TMR0 as already enabled, so the
        // read-modify-writes are proved to preserve other bits.
        FakeMmio::reset();
        FakeMmio::set_reg32(0x640, FLD_IRQ::SYSTEM_TIMER.bits());
        FakeMmio::set_reg8(0x620, FLD_TMR::TMR0_EN.bits() as u8);

        // Execute
        light_hw_timer_config();

        // Verify the product's timer interrupt is enabled and the seeded bits
        // survive, and that the reserved timer's mask bit was not claimed.
        let irq_mask = FakeMmio::reg32(0x640);
        assert!(
            irq_mask & FLD_IRQ::TMR1_EN.bits() != 0,
            "TMR1 interrupt must be enabled"
        );
        assert_eq!(
            irq_mask & FLD_IRQ::TMR0_EN.bits(),
            0,
            "TMR0 is the platform's; the product must not enable its interrupt"
        );
        assert!(
            irq_mask & FLD_IRQ::SYSTEM_TIMER.bits() != 0,
            "pre-existing irq mask bits must be preserved"
        );

        // Verify the TMR1 capture (~120 Hz) and its tick reset
        assert_eq!(FakeMmio::reg32(0x628), CLOCK_SYS_CLOCK_1S / 120);
        assert_eq!(FakeMmio::reg32(0x630), 0);
        assert_eq!(
            FakeMmio::reg32(0x624),
            0,
            "TMR0's capture belongs to the platform runtime"
        );

        // Verify the reserved timer's enable bit was left alone: `tmr1_start`
        // owns TMR1's enable, so configuration must not touch TMR0's.
        assert!(
            FakeMmio::reg8(0x620) & FLD_TMR::TMR0_EN.bits() as u8 != 0,
            "TMR0 enable must not be cleared"
        );
    }

    // --- Tests for light_auth_check ---

    #[test]
    fn test_light_auth_check_clears_timestamp_on_timeout() {
        // This test verifies authentication timeout when security is enabled

        // Setup: Reset global state first
        reset_test_globals();

        // Setup: Security enabled, not logged in, and timeout exceeded
        set_security_enabled(true);
        set_paired_login(false);
        set_first_connection_timestamp(1000000);

        // The authentication window is 60 s: park the tick past it.
        reset_fakes();
        fake_clock::set_ticks(1_000_000 + AUTH_TIME as u64 * 1000 * 1000 * 32 + 1);

        // Execute
        light_auth_check();

        // Verify: Timestamp should be cleared
        assert_eq!(
            first_connection_timestamp(),
            0,
            "Timestamp should be cleared after timeout"
        );
    }

    #[test]
    fn test_light_auth_check_no_action_when_logged_in() {
        // This test verifies no action when already logged in

        // Setup: Reset global state first
        reset_test_globals();

        // Setup: Security enabled and logged in
        set_security_enabled(true);
        set_paired_login(true);
        set_first_connection_timestamp(1000000);

        // Execute
        light_auth_check();

        // Verify: Function should not crash (logged in means condition check short-circuits)
        // Since the host is already logged in, the whole condition is false and
        // the function returns early.
        assert_eq!(
            first_connection_timestamp(),
            1000000,
            "Timestamp should remain unchanged"
        );
    }

    #[test]
    fn test_light_auth_check_no_action_when_security_disabled() {
        // This test verifies no action when security is disabled

        // Setup: Reset global state first
        reset_test_globals();

        // Setup: Security disabled
        set_security_enabled(false);
        set_paired_login(false);
        set_first_connection_timestamp(1000000);

        // Execute
        light_auth_check();

        // Verify: Timestamp should remain unchanged
        assert_eq!(first_connection_timestamp(), 1000000);
    }

    // --- Tests for rf_link_response_callback ---

    #[test]
    fn test_pairing_event_credentials_provisioned() {
        assert_node_table_and_status_rebuilt(|| {
            deliver_pairing_event(PairingEvent::CredentialsChanged(
                CredentialChange::Provisioned,
            ))
        });
    }

    #[test]
    fn test_pairing_event_credentials_reloaded_republishes_status_only() {
        reset_led_controller();
        status_probe::reset();

        deliver_pairing_event(PairingEvent::CredentialsChanged(CredentialChange::Reloaded));

        assert_eq!(status_probe::calls(), 1);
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

    // --- Tests for light_init_default ---

    #[test]
    fn test_light_init_default() {
        // Setup: the HAL host seams are process-wide singletons.
        reset_fakes();
        // Seed the USB analog register with bit 4 set, so the platform's
        // pull-up step is observable as a clear.
        FakeAnalog::set(0x00, 0xff);
        // The real boot calls `runtime::platform_init` before `user_init`; it
        // owns the USB DP pull-up and TMR0, so run it for the assertions below.
        tlsr8266_platform::runtime::platform_init();
        // A sentinel interval proves the real calibration ran.
        BLE_SCAN_RESPONSE_INTERVAL_US.store(0x1234, Ordering::Relaxed);

        // Execute
        light_init_default();

        // Verify: the scan-response interval was calibrated for a 32-tick/us clock.
        assert_eq!(
            BLE_SCAN_RESPONSE_INTERVAL_US.load(Ordering::Relaxed),
            0x92,
            "light_check_tick_per_us must calibrate the scan-response interval"
        );
        // Advertising/pairing was enabled.
        assert!(
            BLE_PERIPHERAL_ADVERTISING_ENABLED.load(Ordering::Relaxed),
            "rf_link_slave_pairing_enable(true) must enable advertising"
        );
        // The RF power table row for `RfPower::Power8dBm` (index 0) reached the
        // analog plane: a=0x25, b=0x7c, c=0x67, d=0x67.
        assert_eq!(FakeAnalog::get(tlsr8266_pac::REGA_RF_PA_GAIN), 0x25);
        assert_eq!(FakeAnalog::get(tlsr8266_pac::REGA_RF_PA_BIAS), 0x7c);
        assert_eq!(FakeAnalog::get(tlsr8266_pac::REGA_RF_OUTPUT_MATCH), 0x67);
        assert_eq!(FakeAnalog::get(tlsr8266_pac::REGA_RF_OUTPUT_POWER), 0x67);
        // The platform's USB DP pull-up step cleared bit 4 on the analog plane.
        assert_eq!(
            FakeAnalog::get(0x00),
            0xef,
            "the platform's USB DP pull-up must clear bit 4 of the USB analog register"
        );
        // Both timers configured: TMR1 by the product, TMR0 by the platform.
        assert_eq!(FakeMmio::reg32(0x628), CLOCK_SYS_CLOCK_1S / 120);
        assert_eq!(FakeMmio::reg32(0x624), CLOCK_SYS_CLOCK_1S);
        assert!(
            FakeMmio::reg8(0x620) & FLD_TMR::TMR0_EN.bits() as u8 != 0,
            "TMR0 must be left running"
        );
        // Re-pairing armed with the machine's interval and timeout.
        assert!(is_mesh_pair_enabled());
        let view = tlsr8266_platform::mesh::repair::pair_fsm_view();
        let (interval, timeout) = (view.mesh_pair_cmd_interval, view.mesh_pair_timeout);
        assert_eq!(
            interval,
            tlsr8266_platform::mesh::repair::MESH_PAIR_CMD_INTERVAL
        );
        assert_eq!(timeout, tlsr8266_platform::mesh::repair::MESH_PAIR_TIMEOUT);
    }

    // --- Tests for user_init ---

    /// Run `user_init` and return the store it hands the main loop.
    ///
    /// Every step runs for real against the HAL fakes, so the assertions live in
    /// the tests rather than in a mock call log.
    fn run_user_init() -> LightFlashStore {
        user_init()
    }

    #[test]
    fn test_user_init() {
        // Reset the process-wide host seams and the reset subsystem.
        reset_fakes();
        tlsr8266_platform::factory_reset::reset_for_test();
        status_probe::reset();
        // Seed the USB analog register (bit 4 = pull-up disabled), so the
        // platform's `usb_dp_pullup_en` step is observable as a clear.
        FakeAnalog::set(0x00, 0xff);
        // The real boot runs `runtime::platform_init` before `user_init`; it owns
        // the USB DP pull-up, TMR0 and the GPIO init that rewrites the port
        // register, so it runs before the register is seeded below.
        tlsr8266_platform::runtime::platform_init();
        // The boot installs the identity and radio configuration before the
        // radio starts; `user_init` then publishes the identity record.
        tlsr8266_platform::install_config(FIRMWARE_IDENTITY, RADIO_CONFIG);
        // Seed the port C GPIO-function register after the boot's GPIO init, so
        // the product's `gpio_set_func` calls are observable.
        FakeMmio::set_reg8(REG_GPIO_PC_FUNC, 0xff);
        // The advertisement payload is built from these two, so seed both. The
        // MAC lives in flash: `rf_link_slave_init` loads it from there (and would
        // overwrite an in-RAM seed), so the NOR image is what matters.
        let mac = [0x11, 0x22, 0x33, 0x44, 0x55, 0x66];
        FakeFlash::write_slice(MAC_SECTOR, &mac);
        set_mac_id(mac);
        set_device_address(0x1234);

        // A fresh lamp state: the on/off restore starts a transition, and a
        // stale one from an earlier test would underflow embassy's `Instant`.
        crate::light::reset_for_test();

        let _flash_store = run_user_init();

        // 1. `check_ota_area_startup`: the blank staging area is already valid.
        assert_eq!(
            FakeFlash::erase_count(STAGING_SECTOR),
            0,
            "a blank OTA staging area is valid and must not be erased"
        );
        // 2. `light_init_default`.
        assert_eq!(
            BLE_SCAN_RESPONSE_INTERVAL_US.load(Ordering::Relaxed),
            0x92,
            "light_check_tick_per_us calibrated the scan-response interval"
        );
        assert!(BLE_PERIPHERAL_ADVERTISING_ENABLED.load(Ordering::Relaxed));
        // `rf_set_power_level_index(Power8dBm)` reached the analog plane.
        assert_eq!(FakeAnalog::get(tlsr8266_pac::REGA_RF_PA_GAIN), 0x25);
        assert_eq!(
            FakeAnalog::get(0x00),
            0xef,
            "the boot leaves the platform's USB DP pull-up enabled"
        );
        assert_eq!(
            FakeMmio::reg32(0x628),
            CLOCK_SYS_CLOCK_1S / 120,
            "light_hw_timer_config programmed TMR1's capture"
        );
        assert!(is_mesh_pair_enabled(), "mesh_pair_init armed re-pairing");
        assert_eq!(
            FakeMmio::reg8(REG_GPIO_PC_FUNC),
            0xfa,
            "user_init must select the peripheral function for PB0 and PB2"
        );
        // The PWM setup reached the real driver: both cycle registers hold the
        // max tick, with G's compare at 0 and B's compare at max (inverted).
        let max_tick = u32::from(PMW_MAX_TICK);
        assert_eq!(
            FakeMmio::reg32(0x794),
            max_tick << 16,
            "channel G must be configured with max tick and compare 0"
        );
        assert_eq!(
            FakeMmio::reg32(0x798),
            max_tick | (max_tick << 16),
            "channel B must be configured with max tick and compare max"
        );
        assert_eq!(
            FakeMmio::reg8(0x780),
            0b11,
            "both PWM channels must be enabled"
        );
        // The blank flash has no saved luminance entry, so the retrieve path ran
        // and the zeroed analog bank records the lamp as on: restoring that state
        // starts the colour timer.
        assert!(
            FakeMmio::reg8(0x620) & FLD_TMR::TMR1_EN.bits() as u8 != 0,
            "restoring the lamp on must start the colour timer"
        );
        // `rf_link_slave_init` reloads the key, which recomputes and installs the
        // access code.
        assert!(
            FakeMmio::writes()
                .iter()
                .any(|write| write.addr == 0x408 | tlsr8266_pac::REG_BASE_ADDR),
            "rf_link_slave_init must install the mesh access code"
        );
        // The platform published the retained MAC/version/CRC record from the
        // loaded MAC and the installed identity.
        assert_eq!(
            FakeMmio::reg32(0x808004),
            u32::from_le_bytes([mac[0], mac[1], mac[2], mac[3]]),
            "the identification record carries the first four MAC bytes"
        );
        assert_eq!(
            FakeMmio::reg32(0x808008),
            BUILD_VERSION,
            "the identification record carries the build version"
        );
        let mut ident = [0u8; 8];
        ident[..4].copy_from_slice(&mac[..4]);
        ident[4..].copy_from_slice(&BUILD_VERSION.to_le_bytes());
        assert_eq!(
            FakeMmio::reg16(0x80800c),
            mesh_protocol::crc::crc16(&ident),
            "the identification record's CRC covers the eight identity bytes"
        );
        // The boot path consulted the reset policy: step 1 is now programmed.
        assert_eq!(
            flash_byte(RESET_COUNT_SECTOR),
            0xFE,
            "a blank sector must start the sequence at step 1"
        );
        // The light subsystem built both payloads from the loaded MAC and this
        // node's address, and the facade installed them together with the
        // primary payload's manufacturer bytes.
        let (pri, rsp) = adv_private_data();
        // The manufacturer block the radio facade installs is present in the
        // advertisement's AD payload.
        let adv_bytes = adv_private_to_bytes(&pri);
        {
            let pkt = PKT_ADV.lock();
            assert!(
                pkt.adv_ind_module()
                    .data
                    .windows(adv_bytes.len())
                    .any(|window| window == adv_bytes),
                "the manufacturer data must be installed into the advertisement"
            );
        }
        let (pri_manufacture, pri_uuid, pri_mac) =
            (pri.manufacture_id, pri.mesh_product_uuid, pri.mac_address);
        let (rsp_uuid, rsp_status, rsp_addr, rsp_rsv) =
            (rsp.product_uuid, rsp.status, rsp.device_address, rsp.rsv);
        assert_eq!(pri_manufacture, VENDOR_ID, "manufacturer id");
        assert_eq!(pri_uuid, VENDOR_ID, "mesh product uuid");
        assert_eq!(
            pri_mac,
            u32::from_le_bytes([mac[0], mac[1], mac[2], mac[3]]),
            "the primary payload carries the first four MAC bytes"
        );
        assert_eq!(rsp_uuid, 0x02, "product uuid 0x02 = CCT light");
        assert_eq!(rsp_status, 0x01, "status 0x01 = advertising");
        assert_eq!(
            rsp_addr,
            tlsr8266_platform::mesh::addressing::device_address(),
            "the scan response carries this node's address"
        );
        for (i, &byte) in rsp_rsv.iter().enumerate() {
            assert_eq!(byte, i as u8, "rsv[{i}] must be {i}");
        }
        // Once from the on/off restore, once at the end of user_init.
        assert_eq!(
            status_probe::calls(),
            2,
            "device_status_update runs from the restore and at the end of init"
        );
        assert!(is_security_enabled(), "user_init enables mesh encryption");

        // A normal boot must not have erased anything or rebooted.
        assert!(
            !FakeMmio::writes()
                .iter()
                .any(|write| write.addr == REG_PWDN_CTRL | tlsr8266_pac::REG_BASE_ADDR),
            "a normal boot must not reboot the MCU"
        );
    }

    /// A boot that finds the factory-reset flag erases the configuration,
    /// blinks the OTA LED and reboots.
    ///
    /// The platform owns the sequence now, so this product test asserts the
    /// observable boot behaviour end to end: the mask, the erase, the product's
    /// own 6x1 Hz indication and the reboot latch.
    #[test]
    fn test_user_init_factory_reset_erases_blinks_and_reboots() {
        reset_fakes();
        tlsr8266_platform::factory_reset::reset_for_test();
        // The previous five power cycles left the flag in the first slot.
        FakeFlash::write_slice(RESET_COUNT_SECTOR, &[0x80]);
        crate::light::reset_for_test();

        run_user_init();

        // The reset path disables interrupts before touching flash.
        assert!(
            FakeMmio::writes().iter().any(|write| write.addr
                == REG_IRQ_EN | tlsr8266_pac::REG_BASE_ADDR
                && write.value == 0),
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
        assert_eq!(
            flash_byte(RESET_COUNT_SECTOR),
            0xFF,
            "the reset sector is left blank"
        );
        // The success indicator blinks six times at 1 Hz, then the MCU reboots.
        assert_eq!(
            fake_clock::sleeps(),
            vec![1000 * 1000u32; 6],
            "the success indicator must blink six times at 1 Hz"
        );
        assert!(
            FakeMmio::writes()
                .iter()
                .any(|write| write.addr == REG_PWDN_CTRL | tlsr8266_pac::REG_BASE_ADDR),
            "the reset path must trigger the MCU reboot"
        );
    }

    // --- Tests for light_user_func ---

    #[test]
    fn test_light_user_func_structure() {
        // `check_light_state_save` is an inherent method on the flash store, so
        // this test drives the real function and asserts its observable effects:
        // the 5 s save timer is polled, the save reaches flash, and the timer is
        // cleared so a second tick does not save again.
        reset_test_globals();
        crate::light::reset_for_test();
        reset_fakes();

        // The factory-reset timing check is the platform's now:
        // `tlsr8266_platform::runtime::main_loop_iteration` services it and
        // `main_loop_iteration_services_the_factory_reset_timing_window` pins
        // that. This tick is the lamp's own work only.

        // Seed a pending luminance save: a colour transition stamps
        // `last_transition_time`.
        fake_clock::set_ticks(1000);
        begin_transition(500, 300, 800);

        // The colour command started a transition, so TMR1 must be running.
        assert!(
            FakeMmio::reg8(0x620) & FLD_TMR::TMR1_EN.bits() as u8 != 0,
            "begin_transition must start TMR1"
        );
        assert_eq!(
            FakeMmio::reg32(0x634),
            0,
            "begin_transition resets the tick"
        );

        // 5 s (160_000_000 ticks) have elapsed since that transition.
        fake_clock::set_ticks(1000 + 5000 * 1000 * 32 + 1);
        // Arm the pairing state machine's immediate-effect path, so the real
        // `mesh_pair_proc_effect` has flash state to change.
        tlsr8266_platform::mesh::repair::set_pair_effect_new_mesh(1);

        // Execute - light_user_func calls:
        // 1. flash_store.check_light_state_save();
        // 2. light_auth_check(); (which checks global state)
        // 3. mesh_pair_proc_effect();
        let mut flash_store = LightFlashStore::default();
        light_user_func(&mut flash_store);

        // Verify the save path ran, and the other two steps of the tick ran.
        let mut saved = [0u8; 7];
        FakeFlash::read_slice(LUMINANCE_SECTOR, &mut saved);
        assert_eq!(saved[0], 0xA5, "the saved luminance entry is valid");
        assert_eq!(
            u16::from_le_bytes([saved[1], saved[2]]),
            MAX_LUM_BRIGHTNESS_VALUE,
            "the entry records the core's current brightness"
        );
        assert_eq!(
            u16::from_le_bytes([saved[3], saved[4]]),
            MAX_LUM_BRIGHTNESS_VALUE,
            "the entry records the transition's current CW"
        );
        assert_eq!(
            u16::from_le_bytes([saved[5], saved[6]]),
            0,
            "the entry records the transition's current WW"
        );
        assert_eq!(
            flash_config_index(),
            Some(0x40),
            "the tick ran mesh_pair_proc_effect, which persisted the credentials"
        );
        assert_eq!(
            tlsr8266_platform::mesh::repair::pair_fsm_view().effect_new_mesh,
            0,
            "the effect flag was consumed by the tick"
        );

        // A second tick must not save again: `check_light_state_save` cleared the
        // timer, so it never even asks whether 5 s elapsed. The clock still reads
        // well past the window, so a second write could only come from a timer
        // that was not cleared.
        light_user_func(&mut flash_store);
        let mut after = [0u8; 14];
        FakeFlash::read_slice(LUMINANCE_SECTOR, &mut after);
        assert_eq!(&after[..7], &saved, "the first entry is unchanged");
        assert_eq!(&after[7..], &[0xFF; 7], "no second entry was programmed");
        assert_eq!(
            flash_config_index(),
            Some(0x40),
            "the second tick must not save the pairing record again"
        );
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
        block_on(main_loop(&mut flash_store));

        // The light tick saved the luminance entry.
        let mut saved = [0u8; 7];
        FakeFlash::read_slice(LUMINANCE_SECTOR, &mut saved);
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

    // --- Boot report and panic-info delivery helpers ---

    /// Payload bytes per UART packet (`UART_PAYLOAD_MAX_SIZE` in
    /// `mesh_protocol::uart`).
    const PAYLOAD_CHUNK: usize = 39;

    fn expected_print(bytes: &[u8]) -> UartData {
        let mut message = UartData {
            len: UART_DATA_LEN as u32,
            data: [0; UART_DATA_LEN],
        };

        message.data[2] = UartMsg::PrintMessage as u8;
        message.data[3..3 + bytes.len()].copy_from_slice(bytes);

        message
    }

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

    /// Seed the panic-info sector with the layout `write_panic_bytes` produces:
    /// valid flag at `+0`, `len` at `+1`, `body` at `+3`.
    fn seed_panic_info(body: &[u8], len: u16) {
        FakeFlash::write_slice(PANIC_SECTOR, &[PANIC_VALID_FLAG]);
        FakeFlash::write_slice(PANIC_SECTOR + 1, &len.to_le_bytes());
        FakeFlash::write_slice(PANIC_SECTOR + 3, body);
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
        FakeMmio::on_read8(0x0d, |_| FLD_MASTER_SPI::BUSY.bits());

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
}
