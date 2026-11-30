#![coverage(off)]
use core::mem::size_of;
use core::sync::atomic::{AtomicU32, Ordering};

use embassy_executor::{SpawnError, SpawnToken, Spawner};

#[cfg(not(test))]
use embassy_time::{Duration, Timer};

use crate::config::*;
use crate::diagnostics::{
    boot_init, clear_panic_report, read_panic_preview, read_panic_report, record_breadcrumb,
    BootResetReason, CRUMB_INIT_DONE, CRUMB_MAIN_LOOP,
};
use crate::factory_reset::{self, ResetAction};
use crate::light::effects::{adv_private_to_bytes, build_vendor_adv_data, led_indicate_step};
use crate::light::{device_status_update, LightFlashStore, PMW_MAX_TICK};
use crate::product::{LightPlatform, LightPlatformGatt, LightPlatformRadio, LightProduct};
use crate::uart::{self, uart_receiver, uart_sender, UartCommand, UartTxOps};
use crate::uprintln;
use crate::version::BUILD_VERSION;
use mesh_protocol::packet_types::Packet;
use mesh_protocol::uart::UartData;
use tlsr8266_hal::drivers::pwm::{pwm_set_duty, pwm_start};
use tlsr8266_hal::mcu::clock::{
    clock_init, is_16mhz_xtal, CLOCK_SYS_CLOCK_1S, CLOCK_SYS_CLOCK_1US,
};
use tlsr8266_hal::mcu::dma::dma_init;
use tlsr8266_hal::mcu::gpio::{gpio_init, gpio_set_func, AS_GPIO};
use tlsr8266_hal::mcu::irq_i::{irq_disable, irq_enable, irq_init};
use tlsr8266_hal::mcu::watchdog::wd_clear;
use tlsr8266_hal::pm::{light_sw_reboot, usb_dp_pullup_en};
use tlsr8266_platform::mesh::admin::complete_factory_reset;
use tlsr8266_platform::mesh::repair::{mesh_pair_init, mesh_pair_proc_effect};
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

/// The board configuration the radio layer runs with.
///
/// `sdk/` may not name `crate::config` or `crate::version` (design 031 / C-9), so
/// this composition root is the single place the two meet: `main_task` installs
/// the struct before the radio starts, and the default is only the host-test
/// fallback.
pub(crate) const RADIO_CONFIG: tlsr8266_radio::RadioConfig = tlsr8266_radio::RadioConfig {
    vendor_id: crate::config::VENDOR_ID,
    build_version: crate::version::BUILD_VERSION,
    device_name: crate::config::DEVICE_NAME,
    default_mesh_name: crate::config::MESH_NAME,
    default_mesh_pwd: crate::config::MESH_PWD,
    default_mesh_pwd_encode_sk: crate::config::MESH_PWD_ENCODE_SK,
    default_mesh_ltk: crate::config::MESH_LTK,
    out_of_mesh_name: crate::config::OUT_OF_MESH,
    pair_valid_flag: crate::config::PAIR_VALID_FLAG,
    flash_adr_mac: crate::config::FLASH_ADR_MAC,
    flash_adr_pairing: crate::config::FLASH_ADR_PAIRING,
    flash_adr_dev_grp_adr: crate::config::FLASH_ADR_DEV_GRP_ADR,
};

/// The application's single root task.
///
/// Boot order is normative (design 018 §5): OTA recovery runs in
/// `main_entrypoint` before any clock or IRQ exists, then this task brings the
/// peripherals up, registers every SDK seam **before** `rf_drv_init(true)`
/// populates the radio, and only then spawns the per-owner tasks and enters the
/// main loop.
#[embassy_executor::task]
pub async fn main_task(spawner: Spawner) {
    // Minimal compile-time product composition reference. Live callback
    // dispatch uses the existing application ownership below; composing the real
    // 28-handle GATT profile here proves the platform/product split links.
    let _light_platform = LightPlatform::new();
    let _light_gatt = LightPlatformGatt::legacy_profile();
    let _light_rf_plan = <LightPlatformRadio as tlsr8266_radio::RadioCoexistence>::auxiliary_rf();

    // Initialise various subsystems needed by uart
    clock_init();
    dma_init();
    gpio_init();
    irq_init();

    // Get uart ready to go early
    uart::init();

    // Wire the transport's outbound edges to the SDK queue and the command
    // handler before any traffic (or log line) can occur. `uart` sits below the
    // SDK, so these adapters — not a compiled-in import — are the only edge from
    // a frame to a queue slot or a mesh send.
    uart::set_tx_ops(UartTxOps {
        enqueue_tx: enqueue_uart_tx_hook,
        dropped_tx: dropped_uart_tx_hook,
    });
    uart::set_command_handler(uart_command_hook);

    // Point the log sink at the UART transport before the first line. `logging`
    // sits below `uart`, so this adapter — not a compiled-in import — is the only
    // edge from a log line to the wire.
    crate::logging::set_log_sinks(crate::logging::LogSinks {
        async_tx: log_async_tx_hook,
    });

    // Report why the previous boot ended and mark this one as running
    let reason = boot_init();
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

    // Install the board configuration before the radio starts: the first
    // advertisement must already carry the vendor id, and the platform seeds the
    // pairing and GATT identity buffers from the same config.
    tlsr8266_platform::set_radio_config(RADIO_CONFIG);

    rf_drv_init(true);

    // Run our initialisation; the lamp's write pointer lives here from now on
    let mut flash_store = user_init();
    record_breadcrumb(CRUMB_INIT_DONE);

    // Start the mesh packet sender / receive handler. Every boot spawn goes
    // through `spawn_boot_task`, which reports a spawn-graph wiring bug and
    // reboots instead of unwrapping into the panic handler.
    spawn_boot_task(
        spawner,
        "mesh_tx",
        crate::product::light_platform_tasks::mesh_tx(),
    );
    spawn_boot_task(
        spawner,
        "mesh_rx",
        crate::product::light_platform_tasks::mesh_rx(),
    );

    // Start the UART tasks. `uart_sender` parks on `started_signal` until the
    // first valid host frame arrives, so a headless light never retries DMA TX
    // for the boot banners.
    spawn_boot_task(spawner, "uart_receiver", uart_receiver());
    spawn_boot_task(
        spawner,
        "uart_sender",
        uart_sender(&tlsr8266_radio::queues::UART_TX_CHANNEL),
    );

    // Start the light command consumer
    spawn_boot_task(spawner, "light_manager", light_manager());

    // Start the panic checker to see if there is information we need to send
    spawn_boot_task(spawner, "panic_check", panic_check());

    // Ready to go, enable interrupts and run the main loop
    irq_enable();
    record_breadcrumb(CRUMB_MAIN_LOOP);

    // Send a message to the network saying that we just booted up.
    tlsr8266_platform::mesh::admin::send_power_on();

    loop {
        // Prove to a host that the loop is still turning (`fetch_add` does
        // not exist on thumbv6m)
        let next = crate::HEARTBEAT.load(Ordering::Relaxed).wrapping_add(1);
        crate::HEARTBEAT.store(next, Ordering::Relaxed);

        // Clear the watchdog timer
        wd_clear();

        // Run the main loop - this only runs once per LOOP_INTERVAL_US
        main_loop(&mut flash_store).await;

        // Clear any uart errors if they've occurred
        uart::clear_error();
    }
}

/// Spawns one task in the boot spawn graph.
///
/// A `#[embassy_executor::task]` constructor returns `Err` only when its static
/// slot is already taken — a wiring bug in `main_task`, not a runtime
/// condition. Name the failed spawn on the log channel and reboot, rather than
/// unwrapping into the panic handler.
fn spawn_boot_task<S>(spawner: Spawner, name: &str, task: Result<SpawnToken<S>, SpawnError>) {
    match task {
        Ok(token) => spawner.spawn(token),
        Err(_) => boot_spawn_abort(name),
    }
}

/// Reports a failed boot spawn and reboots. Never returns.
#[cold]
#[inline(never)]
fn boot_spawn_abort(name: &str) -> ! {
    uprintln!("[BOOT] spawn failed: {}; rebooting", name);
    light_sw_reboot();
    // On target `light_sw_reboot` never returns. Off target it does, so park
    // here rather than resuming boot with a task missing.
    loop {
        core::hint::spin_loop();
    }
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

/// `logging::LogSinks::async_tx`: queue one log frame on the UART transport.
///
/// `#[inline(never)]` and no closure on purpose: `sdk/stack_analysis.py`'s
/// indirect-edge table binds `dispatch_log_async` to this symbol, and a closure
/// would mangle to `main_task::{{closure}}` and be rejected.
#[inline(never)]
fn log_async_tx_hook(msg: &UartData) -> bool {
    crate::uart::send_message(msg).is_ok()
}

/// `uart::UartTxOps::enqueue_tx`: one queue slot on the SDK's UART TX channel.
///
/// `#[inline(never)]` and no closure: `sdk/stack_analysis.py`'s indirect-edge
/// table binds `uart_tx_ops_push` to this symbol.
#[inline(never)]
fn enqueue_uart_tx_hook(msg: &UartData) -> bool {
    tlsr8266_radio::queues::enqueue_uart_tx(msg)
}

/// `uart::UartTxOps::dropped_tx`: how many frames the queue has dropped.
///
/// `#[inline(never)]`: the `INDIRECT_EDGES` key for `uart_tx_ops_dropped`.
#[inline(never)]
fn dropped_uart_tx_hook() -> u32 {
    tlsr8266_radio::queues::dropped_uart_tx()
}

/// `uart::set_command_handler`: execute one host command and return the mesh
/// sequence number its UART ACK frame must carry.
///
/// Every arm returns `[0; 3]` except a light command, whose ACK carries the
/// real mesh `sno` so the host can correlate the ack with the traffic it
/// caused. `HostAttached` enables status reporting *before* the initial node
/// dump that enabling performs, or that first dump is filtered out.
///
/// `#[inline(never)]` and no closure on purpose: `sdk/stack_analysis.py`'s
/// indirect-edge table binds `dispatch_uart_cmd` to this symbol.
#[inline(never)]
fn uart_command_hook(cmd: UartCommand) -> [u8; 3] {
    match cmd {
        UartCommand::LightCtrl {
            dst,
            payload,
            retransmit,
            ack,
        } => tlsr8266_platform::mesh::tx::send_message(&payload, dst, retransmit, ack),
        UartCommand::EnableStatusReporting | UartCommand::HostAttached => {
            tlsr8266_platform::mesh::observations::set_enabled(true);
            tlsr8266_platform::mesh::node::report_enable(true);
            [0; 3]
        }
    }
}

pub fn light_hw_timer_config() {
    // Enable timer1 interrupts for controlling light transitions
    tlsr8266_hal::mcu::irq_i::irq_enable_tmr1();
    tlsr8266_hal::mcu::timer::tmr1_configure(CLOCK_SYS_CLOCK_1S / 120); // ~ 120hz

    // enable timer0 interrupt for tracking clock_time overflow
    tlsr8266_hal::mcu::irq_i::irq_enable_tmr0();
    tlsr8266_hal::mcu::timer::tmr0_configure_and_enable(CLOCK_SYS_CLOCK_1S);
}

fn light_init_default() {
    light_check_tick_per_us(CLOCK_SYS_CLOCK_1US);

    rf_link_slave_pairing_enable(true);
    rf_set_power_level_index(RfPower::Power8dBm as u32);

    usb_dp_pullup_en(true);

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

    // The platform owns identity: load the MAC/address/group log and seed the
    // node table before the radio reads its identity snapshot.
    tlsr8266_platform::mesh::addressing::retrieve_dev_grp_address();
    tlsr8266_platform::mesh::node::init_table();
    tlsr8266_platform::mesh::admin::set_firmware_identity(
        tlsr8266_platform::config::FirmwareIdentity::new(VENDOR_ID, 0, BUILD_VERSION),
    );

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

    match factory_reset::handle_boot_sequence() {
        ResetAction::FactoryResetAndReboot => {
            irq_disable();
            factory_reset::erase_config_sectors();
            // The product indicates the result from its event handler.
            complete_factory_reset::<LightProduct>();
            light_sw_reboot();
        }
        ResetAction::None => {}
    }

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
    let _ = factory_reset::check_timing_step();
    mesh_pair_proc_effect::<LightProduct>();
}

/// Last mesh RX drop count turned into a log line.
///
/// The platform counts drops but must not log (design D8), so the marks live
/// here. Both mesh tasks used to report the RX delta, so the compare-and-store
/// runs inside one critical section: whichever observer claims a delta
/// advances the mark in the same section, and the other cannot log it again.
static LAST_REPORTED_RX_DROPS: AtomicU32 = AtomicU32::new(0);

/// Last mesh TX drop count turned into a log line.
static LAST_REPORTED_TX_DROPS: AtomicU32 = AtomicU32::new(0);

/// Surface mesh TX queue overflow, one log line per change.
///
/// The platform only counts drops; turning a counter delta into a line here
/// keeps a sustained overload visible from RTT and the UART host without a
/// write per queue push.
fn report_tx_queue_drops() {
    let tx = tlsr8266_platform::mesh::queues::dropped_mesh_tx();
    let delta = critical_section::with(|_| {
        let last = LAST_REPORTED_TX_DROPS.load(Ordering::Relaxed);
        if tx == last {
            None
        } else {
            LAST_REPORTED_TX_DROPS.store(tx, Ordering::Relaxed);
            Some(tx.wrapping_sub(last))
        }
    });

    if let Some(delta) = delta {
        uprintln!("mesh queue full: tx +{} (total {})", delta, tx);
    }
}

/// Surface mesh RX queue overflow, one log line per change.
///
/// TC32 has no 32-bit atomic read-modify-write, so the compare and the store
/// share one `critical_section::with`; the line is written after the section so
/// the mask is never held across formatting or a UART queue push.
fn report_rx_queue_drops() {
    let rx = tlsr8266_platform::mesh::queues::dropped_mesh_rx();
    let delta = critical_section::with(|_| {
        let last = LAST_REPORTED_RX_DROPS.load(Ordering::Relaxed);
        if rx == last {
            None
        } else {
            LAST_REPORTED_RX_DROPS.store(rx, Ordering::Relaxed);
            Some(rx.wrapping_sub(last))
        }
    });

    if let Some(delta) = delta {
        uprintln!("mesh queue full: rx +{} (total {})", delta, rx);
    }
}

/// Log any mesh queue-full drops the tasks counted since the last tick.
fn report_mesh_queue_drops() {
    report_tx_queue_drops();
    report_rx_queue_drops();
}

pub async fn main_loop(flash_store: &mut LightFlashStore) {
    #[cfg(not(test))]
    Timer::after(Duration::from_micros(LOOP_INTERVAL_US)).await;

    report_mesh_queue_drops();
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

/// Task wrapper for the one-shot panic-info report.
#[embassy_executor::task]
async fn panic_check() {
    report_panic_info().await;
}

/// Sends any stored panic message to the mesh, then clears the sector.
///
/// Chunked into 10-byte `LGT_PANIC_MSG` payloads with a 100 ms gap so the radio
/// keeps up, an empty `LGT_PANIC_MSG` terminates the report, and only then is
/// the sector erased. A plain `async fn` so the chunking stays testable without
/// an executor, exactly as `light_manager` above does.
async fn report_panic_info() {
    let mut buf = [0u8; 256];

    // Nothing to report when the flag is blank; an unreadable bus (`Err`) is
    // left alone so the record is retried after the next reset rather than
    // reported from a partial buffer.
    let Ok(Some(len)) = read_panic_report(&mut buf) else {
        return;
    };

    // There is panic info, send it in to the mesh.
    for chunk in buf[..len].chunks(10) {
        // Wait a moment to send the next message
        #[cfg(not(test))]
        embassy_time::Timer::after(embassy_time::Duration::from_millis(100)).await;

        // The platform builds and queues the frame; the panic path only reads
        // the sector and paces the chunks.
        tlsr8266_platform::mesh::admin::send_panic_chunk(chunk);
    }

    // Wait a moment to send the next message
    #[cfg(not(test))]
    embassy_time::Timer::after(embassy_time::Duration::from_millis(100)).await;

    // Send an empty panic message to indicate the end of the message.
    tlsr8266_platform::mesh::admin::send_panic_end();

    // Finally clear the panic info
    clear_panic_report();
}

#[cfg(test)]
#[coverage(off)]
mod tests {
    use super::*;
    use crate::diagnostics::{CRUMB_PANIC, PANIC_LOG_BODY_MAX, PANIC_READ_MAX};
    use crate::light::effects::{
        pending_event, reset_for_test as reset_led_controller, LED_EVENT_FLASH_1HZ_4S,
        LED_EVENT_FLASH_2HZ_2S,
    };
    use crate::light::status_probe;
    use crate::light::transitions::{begin_transition, is_light_off, LIGHT_CMD_CHANNEL};
    use crate::uart::reset_for_test;
    use futures::executor::block_on;
    use mesh_protocol::mesh_types::{LGT_CMD_LIGHT_ONOFF, LGT_PANIC_MSG, LIGHT_ON_PARAM};
    use mesh_protocol::packet_types::PacketL2capHead;
    use mesh_protocol::uart::{UartData, UartMsg, UART_DATA_LEN};
    use tlsr8266_hal::drivers::flash::fake_flash::{FakeFlash, FakeFlashMode};
    use tlsr8266_hal::mcu::analog::fake_analog::FakeAnalog;
    use tlsr8266_hal::mcu::clock::fake_clock;
    use tlsr8266_hal::mcu::crypto::fake_crypto;
    use tlsr8266_pac::fake_mmio::FakeMmio;
    use tlsr8266_pac::{FLD_IRQ, FLD_MASTER_SPI, FLD_TMR};
    // The pairing types are only named by the event-path tests below: the
    // composition root no longer owns that handler.
    use tlsr8266_hal::common::sync::SimplifyLS;
    use tlsr8266_platform::api::{
        AdminAction, CredentialChange, PairingEvent, PairingPhase, PlatformEvent,
    };
    use tlsr8266_platform::mesh::addressing::{set_device_address, set_mac_id};
    use tlsr8266_platform::mesh::node::{MESH_NODE_MAX, MESH_NODE_REPORT_ENABLE};
    use tlsr8266_platform::mesh::queues as mesh_queues;
    use tlsr8266_platform::{
        is_mesh_pair_enabled, is_security_enabled, pair_setting_flag, set_pair_setting_flag,
        set_paired_login, set_security_enabled, PairAuthState,
    };
    use tlsr8266_radio::queues::UART_TX_CHANNEL;
    use tlsr8266_radio::rf::drv_8266::BLE_PERIPHERAL_ADVERTISING_ENABLED;
    use tlsr8266_radio::rf::drv_8266::{BLE_SCAN_RESPONSE_INTERVAL_US, PKT_ADV};
    use tlsr8266_radio::{
        adv_private_data, first_connection_timestamp, flash_config_index,
        set_first_connection_timestamp,
    };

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

    /// How many lamp transitions the fake device saw started.
    ///
    /// `tmr1_start` zeroes the 32-bit TMR1 tick counter (0x634) once per
    /// `begin_transition_inner` / `light_onoff_inner`, so the count of those
    /// writes is the count of lamp transitions.
    fn transition_starts() -> usize {
        FakeMmio::writes()
            .into_iter()
            .filter(|write| {
                write.addr == (0x634 | tlsr8266_pac::REG_BASE_ADDR)
                    && write.width == 4
                    && write.value == 0
            })
            .count()
    }

    /// Frames the async log sink recorded, in order.
    static LOG_FRAMES: std::sync::Mutex<std::vec::Vec<UartData>> =
        std::sync::Mutex::new(std::vec::Vec::new());

    fn record_log_frame(frame: &UartData) -> bool {
        LOG_FRAMES.lock().unwrap().push(*frame);
        true
    }

    /// Install the recording log sinks and drop every frame captured so far.
    fn install_log_recorder() {
        LOG_FRAMES.lock().unwrap().clear();
        crate::logging::set_log_sinks(crate::logging::LogSinks {
            async_tx: record_log_frame,
        });
    }

    // --- Helper Functions ---

    /// Resets global state for testing, including the drop-report marks.
    ///
    /// `LAST_REPORTED_RX/TX_DROPS` are process-wide, so a test that drives
    /// `main_loop` must start from a zero mark or it inherits the previous
    /// test's delta and logs a line it did not create.
    fn reset_test_globals() {
        set_security_enabled(false);
        set_paired_login(false);
        set_first_connection_timestamp(0);
        LAST_REPORTED_RX_DROPS.store(0, Ordering::Relaxed);
        LAST_REPORTED_TX_DROPS.store(0, Ordering::Relaxed);
    }

    /// Creates a test Packet with default values
    fn create_test_packet() -> Packet {
        Packet {
            head: PacketL2capHead::default(),
        }
    }

    /// `main_task` is the composition root for the SDK callback seams, but it
    /// cannot be executed on the host: `rf_drv_init` and `user_init` both touch
    /// hardware registers, and the slots they fill are private statics owned by
    /// `sdk::app_att_light` and `sdk::rf_drv`.
    ///
    /// What can be pinned here is the structural invariant that makes the wiring
    /// safe: every registration lives in `main_task`'s body and precedes
    /// `rf_drv_init(true)`, so an accidental reorder or deletion fails this test.
    /// That the slots are populated afterwards is proven on target by the HIL
    /// acceptance run (boot, pairing LED flash, OTA).
    #[test]
    fn test_uart_command_hook_light_ctrl_returns_the_mesh_sno() {
        reset_for_test();
        mesh_queues::reset_for_test();
        tlsr8266_platform::mesh::observations::set_enabled(false);
        set_device_address(0x1234);
        fake_clock::set_ticks(0x5000);

        let sno = uart_command_hook(UartCommand::LightCtrl {
            dst: 0x1234,
            payload: [7; 13],
            retransmit: 3,
            ack: true,
        });

        // The platform builder owns the sequence number; the hook returns it so
        // the host can correlate the ACK with the command it asked for.
        assert_eq!(sno, [0x34, 0x62, 0x00]);
        let local = mesh_queues::MESH_RX_CHANNEL
            .try_receive()
            .expect("a device-addressed command is delivered locally");
        assert!(matches!(
            local.tag,
            tlsr8266_radio::FrameIngressTag::RfValidatedAux
        ));
        let local_dst = local.packet.ll_app().value.dst;
        let local_sno = local.packet.ll_app().value.sno;
        assert_eq!(local_dst, 0x1234);
        assert_eq!(local_sno, [0x34, 0x62, 0x00]);
        assert_eq!(
            sno, local_sno,
            "the ACK carries the queued command's sequence number"
        );
        assert_eq!(
            mesh_queues::tx_len_for_test(),
            0,
            "a device-addressed command has nowhere to be re-transmitted"
        );
        assert!(
            !tlsr8266_platform::mesh::observations::enabled(),
            "a light command must not touch status reporting"
        );
        assert_eq!(
            UART_TX_CHANNEL.len(),
            0,
            "a light command must not emit a status frame"
        );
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

        {
            let frames = LOG_FRAMES.lock().unwrap();
            assert_eq!(frames.len(), 2, "one line per queue");
            assert_eq!(
                frames[0],
                expected_print(b"mesh queue full: tx +1 (total 1)\n")
            );
            assert_eq!(
                frames[1],
                expected_print(b"mesh queue full: rx +1 (total 1)\n")
            );
        }

        report_mesh_queue_drops();
        assert_eq!(
            LOG_FRAMES.lock().unwrap().len(),
            2,
            "unchanged counters must not log again"
        );

        assert!(
            !mesh_queues::submit_frame(frame),
            "still full, so one more drop"
        );
        report_mesh_queue_drops();

        let frames = LOG_FRAMES.lock().unwrap();
        assert_eq!(frames.len(), 3, "the new delta is logged");
        assert_eq!(
            frames[2],
            expected_print(b"mesh queue full: rx +1 (total 2)\n")
        );
        drop(frames);

        // Leave the process-wide queues and marks clean for the next test.
        mesh_queues::reset_for_test();
        reset_test_globals();
    }

    /// The `HostAttached` arm enables status reporting *before* the node dump
    /// that enabling performs, or the first dump is filtered out.
    #[test]
    fn test_uart_command_hook_host_attached_enables_reporting_before_the_dump() {
        reset_for_test();
        mesh_queues::reset_for_test();
        set_device_address(0x0034);
        tlsr8266_platform::mesh::node::reset_for_test();
        tlsr8266_platform::mesh::node::init_table();
        tlsr8266_platform::mesh::observations::set_enabled(false);
        MESH_NODE_REPORT_ENABLE.store(false, Ordering::Relaxed);

        assert_eq!(uart_command_hook(UartCommand::HostAttached), [0; 3]);

        assert!(tlsr8266_platform::mesh::observations::enabled());
        assert!(
            MESH_NODE_REPORT_ENABLE.load(Ordering::Relaxed),
            "the platform's mesh reporting is enabled too"
        );
        // The initial dump only reaches the host because the flag was set first.
        let frame = UART_TX_CHANNEL
            .try_receive()
            .expect("the node dump must reach the host");
        assert_eq!(frame.data[2], UartMsg::NodeStatus as u8);
        assert_eq!(frame.data[3], 0x34, "the dump reports this node");
        assert_eq!(frame.data[4], 1, "this node is online");
    }

    /// The status-refresh arm re-runs the dump and acknowledges with zeros.
    #[test]
    fn test_uart_command_hook_enable_status_reporting_reruns_the_dump() {
        reset_for_test();
        mesh_queues::reset_for_test();
        set_device_address(0x0034);
        tlsr8266_platform::mesh::node::reset_for_test();
        tlsr8266_platform::mesh::node::init_table();
        tlsr8266_platform::mesh::observations::set_enabled(false);
        MESH_NODE_REPORT_ENABLE.store(false, Ordering::Relaxed);

        assert_eq!(
            uart_command_hook(UartCommand::EnableStatusReporting),
            [0; 3]
        );

        assert!(tlsr8266_platform::mesh::observations::enabled());
        assert!(
            MESH_NODE_REPORT_ENABLE.load(Ordering::Relaxed),
            "the platform call ran and enabled mesh reporting"
        );
    }

    /// A UART `LightCtrl` frame is a mesh command, never a local lamp command:
    /// the platform mesh bridge sends it and the lamp command channel stays
    /// empty, so host traffic can never become an in-process lamp transition.
    #[test]
    fn test_uart_light_ctrl_bridges_to_the_mesh_and_never_queues_a_lamp_command() {
        reset_for_test();
        mesh_queues::reset_for_test();
        crate::light::reset_for_test();
        set_device_address(0x1234);
        fake_clock::set_ticks(0x5000);
        FakeMmio::clear_writes();

        // Byte 0 is the operation and bytes 3..13 are its parameters; bytes 1-2
        // are overwritten with the vendor id on the way out. This payload would
        // decode as a lamp on/off frame if it reached the product, but the
        // bridge treats it as an opaque mesh command.
        let mut payload = [0_u8; 13];
        payload[0] = LGT_CMD_LIGHT_ONOFF;
        payload[3] = LIGHT_ON_PARAM;

        let sno = uart_command_hook(UartCommand::LightCtrl {
            dst: 0x1234,
            payload,
            retransmit: 3,
            ack: true,
        });

        // The platform builder owns the sequence number and the hook returns it
        // so the host can correlate the ACK with the command it asked for.
        assert_eq!(sno, [0x34, 0x62, 0x00]);
        let local = mesh_queues::MESH_RX_CHANNEL
            .try_receive()
            .expect("a device-addressed bridge frame is delivered locally");
        let local_dst = local.packet.ll_app().value.dst;
        assert_eq!(
            local_dst, 0x1234,
            "the bridge frame keeps the host's destination"
        );
        let local_op = local.packet.ll_app().value.op & 0x3f;
        let local_param = local.packet.ll_app().value.par[0];
        assert_eq!(
            local_op, LGT_CMD_LIGHT_ONOFF,
            "the bridge keeps the host's operation byte"
        );
        assert_eq!(
            local_param, LIGHT_ON_PARAM,
            "the bridge keeps the host's parameter bytes, uninterpreted"
        );
        assert!(
            LIGHT_CMD_CHANNEL.is_empty(),
            "a UART bridge frame must never become a local lamp command"
        );
        assert_eq!(
            transition_starts(),
            0,
            "the bridge drives no lamp transition"
        );
        assert!(is_light_off(), "the lamp keeps its state");
    }

    /// The UART command handler must reach the platform mesh bridge and nothing
    /// else: its body may not name a product UART ingress, and `main_task` must
    /// install exactly this handler. A product that wants a UART opcode needs a
    /// platform-owned command, not a call from the bridge.
    #[test]
    fn test_uart_command_handler_never_reaches_the_product_uart_ingress() {
        let src = include_str!("app.rs");

        let hook_start = src
            .find("fn uart_command_hook(cmd: UartCommand) -> [u8; 3] {")
            .expect("app.rs must define the UART command handler");
        // Search only the handler body: later tests in this file contain the
        // needles as string literals.
        let hook_tail = &src[hook_start..];
        let hook_body = &hook_tail[..hook_tail
            .find("\n}\n")
            .expect("uart_command_hook must be a well-formed body")];

        for needle in ["on_uart(", "LightPlatform::on_uart"] {
            assert!(
                !hook_body.contains(needle),
                "the UART bridge must not call a product's `{needle}`: a host \
                 frame becomes a mesh command, never a product command"
            );
        }
        assert!(
            hook_body.contains("tlsr8266_platform::mesh::tx::send_message("),
            "the light-control arm must hand the frame to the platform mesh bridge"
        );

        // The handler `main_task` installs is this function, not a product seam.
        let head = &src[..hook_start];
        assert!(
            head.contains("uart::set_command_handler(uart_command_hook)"),
            "main_task must install this handler as the transport's command edge"
        );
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
    fn test_light_hw_timer_config_enables_timers() {
        // This test verifies that light_hw_timer_config enables the TMR0/TMR1
        // interrupts, programs both capture values and leaves TMR0 running.

        // Seed an unrelated irq-mask bit and TMR1 as already enabled, so the
        // assertions below prove the read-modify-writes preserve other bits.
        FakeMmio::reset();
        FakeMmio::set_reg32(0x640, FLD_IRQ::SYSTEM_TIMER.bits());
        FakeMmio::set_reg8(0x620, FLD_TMR::TMR1_EN.bits() as u8);

        // Execute
        light_hw_timer_config();

        // Verify both timer interrupts are enabled and the seeded bit survives
        let irq_mask = FakeMmio::reg32(0x640);
        assert!(
            irq_mask & FLD_IRQ::TMR1_EN.bits() != 0,
            "TMR1 interrupt must be enabled"
        );
        assert!(
            irq_mask & FLD_IRQ::TMR0_EN.bits() != 0,
            "TMR0 interrupt must be enabled"
        );
        assert!(
            irq_mask & FLD_IRQ::SYSTEM_TIMER.bits() != 0,
            "pre-existing irq mask bits must be preserved"
        );

        // Verify TMR1 capture (~120 Hz) and TMR0 tick/capture
        assert_eq!(FakeMmio::reg32(0x628), CLOCK_SYS_CLOCK_1S / 120);
        assert_eq!(FakeMmio::reg32(0x630), 0);
        assert_eq!(FakeMmio::reg32(0x624), CLOCK_SYS_CLOCK_1S);

        // Verify TMR0 is enabled and TMR1's enable bit was left alone
        assert!(
            FakeMmio::reg8(0x620) & FLD_TMR::TMR0_EN.bits() as u8 != 0,
            "TMR0 must be left running"
        );
        assert!(
            FakeMmio::reg8(0x620) & FLD_TMR::TMR1_EN.bits() as u8 != 0,
            "TMR1 enable must not be cleared"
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
        // Seed the USB analog register with bit 4 set, so enabling the DP
        // pull-up is observable as a clear.
        FakeAnalog::set(0x00, 0xff);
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
        // USB DP pull-up enabled.
        assert_eq!(
            FakeAnalog::get(0x00),
            0xef,
            "enabling the USB DP pull-up must clear bit 4 of the USB analog register"
        );
        // Both timers configured: TMR1 capture ~120 Hz, TMR0 tick.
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
        crate::factory_reset::reset_for_test();
        status_probe::reset();
        // Seed the USB analog register (bit 4 = pull-up disabled) and the port C
        // GPIO-function register, so the real `usb_dp_pullup_en` and
        // `gpio_set_func` calls below are observable.
        FakeAnalog::set(0x00, 0xff);
        FakeMmio::set_reg8(REG_GPIO_PC_FUNC, 0xff);
        // The advertisement payload is built from these two, so seed both. The
        // MAC lives in flash: `rf_link_slave_init` loads it from there (and would
        // overwrite an in-RAM seed), so the NOR image is what matters.
        let mac = [0x11, 0x22, 0x33, 0x44, 0x55, 0x66];
        FakeFlash::write_slice(FLASH_ADR_MAC, &mac);
        set_mac_id(mac);
        set_device_address(0x1234);

        // A fresh lamp state: the on/off restore starts a transition, and a
        // stale one from an earlier test would underflow embassy's `Instant`.
        crate::light::reset_for_test();

        let _flash_store = run_user_init();

        // 1. `check_ota_area_startup`: the blank staging area is already valid.
        assert_eq!(
            FakeFlash::erase_count(FLASH_ADR_LIGHT_NEW_FW),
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
            "user_init must enable the USB DP pull-up"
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
        // The boot path consulted the reset policy: step 1 is now programmed.
        assert_eq!(
            flash_byte(FLASH_ADR_RESET_CNT),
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
    /// blinks the OTA LED and reboots — the `FactoryResetAndReboot` arm.
    #[test]
    fn test_user_init_factory_reset_erases_blinks_and_reboots() {
        reset_fakes();
        crate::factory_reset::reset_for_test();
        // The previous five power cycles left the flag in the first slot.
        FakeFlash::write_slice(FLASH_ADR_RESET_CNT, &[0x80]);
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
            FakeFlash::erase_count(FLASH_ADR_PAIRING),
            1,
            "the factory reset must erase the pairing sector"
        );
        assert_eq!(
            FakeFlash::erase_count(FLASH_ADR_RESET_CNT),
            1,
            "the reset counter sector is erased too"
        );
        assert_eq!(
            flash_byte(FLASH_ADR_RESET_CNT),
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
        crate::factory_reset::reset_for_test();
        reset_fakes();

        // Put the factory-reset sequence in the middle of its five-step run: the
        // only state in which `check_timing_step` has an observable effect. Step
        // 3 is on the card (0xF8), so the public boot path advances it to step 4
        // (0xF0) and arms step 4's 3 s minimum window
        // (`POWER_CYCLE_TIMING[3].0`). Step 1 is not used instead because steps
        // 1-3 have no timing bit and so no write to observe.
        FakeFlash::write_slice(FLASH_ADR_RESET_CNT + 2, &[0xF8]);
        assert_eq!(
            crate::factory_reset::handle_boot_sequence(),
            crate::factory_reset::ResetAction::None
        );
        assert_eq!(
            flash_byte(FLASH_ADR_RESET_CNT + 2),
            0xF0,
            "the boot must advance the sequence to step 4"
        );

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
        // 3. factory_reset::check_timing_step(); — the seeded sequence above
        //    makes it write the step-4 timing bit, asserted below;
        // 4. mesh_pair_proc_effect();
        let mut flash_store = LightFlashStore::default();
        light_user_func(&mut flash_store);

        // The tick polled `factory_reset::check_timing_step`, whose 3 s minimum
        // window has elapsed: the step-4 timing bit lands in flash (0xF0 ->
        // 0xD0). Deleting step 3 of `light_user_func` leaves the byte at 0xF0.
        assert_eq!(
            flash_byte(FLASH_ADR_RESET_CNT + 2),
            0xD0,
            "the tick must run factory_reset::check_timing_step"
        );

        // Verify the save path ran, and the other three steps of the tick ran.
        let mut saved = [0u8; 7];
        FakeFlash::read_slice(0, &mut saved);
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
        FakeFlash::read_slice(0, &mut after);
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
        crate::factory_reset::reset_for_test();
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
        FakeFlash::read_slice(0, &mut saved);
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

    /// Asserts the async log sink received exactly `text`, chunked the way
    /// `UartStream::send` packets it.
    fn assert_uart_print(text: &[u8]) {
        let frames = LOG_FRAMES.lock().unwrap();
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

    /// Clears the module statics and the HAL host seams, then installs the
    /// recording log sinks so a log line is captured instead of reaching the
    /// real 12-slot UART channel.
    fn reset_log_capture() {
        reset_for_test();
        FakeMmio::reset();
        FakeAnalog::reset();
        FakeFlash::reset();
        install_log_recorder();
    }

    /// Seed the panic-info sector with the layout `write_panic_bytes` produces:
    /// valid flag at `+0`, `len` at `+1`, `body` at `+3`.
    fn seed_panic_info(body: &[u8], len: u16) {
        FakeFlash::write_slice(FLASH_ADR_PANIC_INFO, &[PANIC_VALID_FLAG]);
        FakeFlash::write_slice(FLASH_ADR_PANIC_INFO + 1, &len.to_le_bytes());
        FakeFlash::write_slice(FLASH_ADR_PANIC_INFO + 3, body);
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

        assert!(
            LOG_FRAMES.lock().unwrap().is_empty(),
            "no line may be logged"
        );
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
            FakeFlash::erase_count(FLASH_ADR_PANIC_INFO),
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

        FakeFlash::write_slice(FLASH_ADR_PANIC_INFO, &[PANIC_VALID_FLAG ^ 0xFF]);

        log_boot_reset_reason(BootResetReason::Panic {
            breadcrumb: CRUMB_MAIN_LOOP,
        });

        // No line at all: the invalid flag short-circuits before the length read.
        assert!(
            LOG_FRAMES.lock().unwrap().is_empty(),
            "no line may be logged"
        );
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

        assert!(
            LOG_FRAMES.lock().unwrap().is_empty(),
            "no line may be logged"
        );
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

    #[test]
    fn test_report_panic_info_no_valid_flag() {
        reset_for_test();
        // A blank sector reads 0xFF, which is not a valid panic flag.
        FakeFlash::reset();

        // Run the report (should return early)
        block_on(report_panic_info());

        // Nothing was reported, so the sector must not be cleared.
        assert_eq!(FakeFlash::erase_count(FLASH_ADR_PANIC_INFO), 0);
    }

    #[test]
    fn test_report_panic_info_with_valid_data() {
        reset_for_test();

        let test_message = b"Test panic message";
        let message_len = test_message.len() as u16;
        seed_panic_info(test_message, message_len);

        block_on(report_panic_info());

        // Three messages are queued for the mesh (two data chunks and one empty
        // terminator), each carrying one 10-byte panic fragment.
        let queued = mesh_queues::MESH_TX_QUEUE.lock();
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
        assert_eq!(FakeFlash::erase_count(FLASH_ADR_PANIC_INFO), 1);
        let mut flag = [0u8; 1];
        FakeFlash::read_slice(FLASH_ADR_PANIC_INFO, &mut flag);
        assert_eq!(flag[0], 0xFF, "the panic sector is cleared after reporting");
    }
}
