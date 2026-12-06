//! Platform runtime: the executor, the heartbeat, the boot sequence and the
//! main-loop slice.
//!
//! The product binary owns the ABI names — `main_entrypoint`, `irq_handler` and
//! `#[panic_handler]` — but every body they reach lives here, and [`crate::entry!`]
//! emits the names themselves. This module holds the pieces that exist exactly
//! once per image: the executor cell, the `HEARTBEAT` counter the SWire probe
//! resolves by name, and the boot sequence, split into the steps a product's
//! composition root calls in the normative order:
//!
//! 1. [`boot`] — the OTA boot copy, `cpu_wakeup_init`, executor construction;
//! 2. [`platform_init`] — clock, DMA, GPIO and IRQ init, the UART transport, the
//!    retained-state read and the boot reset-reason line;
//! 3. [`start`] — [`start_platform`]'s ordered radio/mesh boot steps, the
//!    platform task set, then [`enable_and_report`];
//! 4. [`main_loop_iteration`] — heartbeat, watchdog, drop report, UART errors,
//!    the factory-reset timing window, a due over-mesh re-pair switch, the radio
//!    slave service and the login-window check.
//!
//! The reserved interrupt sources are serviced here too, so the product's
//! `irq_handler` is a fan-out that only decides *which* source fired:
//! [`service_tmr0`] acknowledges the tick, delivers the embassy timers and
//! drives the OTA supervision countdown, and [`service_product_irq`] forwards
//! the product-owned sources (TMR1 and GPIO) to `P::on_irq` after the platform
//! acknowledged them.

mod drops;

use core::sync::atomic::{AtomicU32, Ordering};

pub use embassy_executor::Spawner;
use embassy_executor::{SpawnError, SpawnToken};
use mesh_protocol::platform::MESH_NODE_ST_PAR_LEN;
use static_cell::StaticCell;
use tlsr8266_hal::mcu::clock::{clock_init, clock_time_exceed, CLOCK_SYS_CLOCK_1S};
use tlsr8266_hal::mcu::dma::dma_init;
use tlsr8266_hal::mcu::gpio::gpio_init;
use tlsr8266_hal::mcu::irq_i::{irq_ack_gpio, irq_enable, irq_enable_tmr0, irq_init, IrqSources};
use tlsr8266_hal::mcu::timer::{tmr0_ack_irq, tmr0_configure_and_enable, tmr1_ack_irq};
use tlsr8266_hal::mcu::watchdog::wd_clear;
use tlsr8266_hal::pm::{cpu_wakeup_init, mcu_sw_reboot, usb_dp_pullup_en};
use tlsr8266_hal::runtime::{executor::Executor, time_driver};
use tlsr8266_radio::ble::connection::{rf_link_slave_pairing_enable, rf_link_slave_proc};
use tlsr8266_radio::rf::drv_8266::{rf_drv_init, rf_link_slave_init, rf_set_power_level_index};
use tlsr8266_radio::RadioCoexistence;

use crate::api::Product;
use crate::coex::PlatformRadio;
use crate::config::{FirmwareIdentity, MeshDefaults, RegionKind, FLASH_MAP};
use crate::diagnostics::{
    boot_init, clear_panic_report, read_panic_preview, read_panic_report, record_breadcrumb,
    BootResetReason, CRUMB_INIT_DONE, CRUMB_MAIN_LOOP,
};
use crate::mesh::security::AUTH_WINDOW_S;
use crate::ota::{handle_ota_update, BOOT_CONFIG};

/// The product's only radio choice, re-exported so a product crate never names
/// `tlsr8266-radio` for it.
pub use tlsr8266_radio::mesh_ll::adv::RfPower;

/// The image's single executor.
///
/// `StaticCell` rather than `static mut`: the cell keeps the `&'static mut`
/// handoff to [`Executor::run`] sound without a production `unsafe` site.
static EXECUTOR: StaticCell<Executor> = StaticCell::new();

/// Bumped once per main-loop pass so a host can tell "alive" from "hung".
///
/// Host-tool contract: `probe-tlsr rtt` resolves this exact symbol from the ELF
/// and reads it over SWire, and `sdk/build_firmware.py` keeps it in
/// `OPT_PRESERVE_ROOTS`, so neither the name nor the 4-byte width may change.
#[no_mangle]
pub static HEARTBEAT: AtomicU32 = AtomicU32::new(0);

/// Reset the platform drop-report marks to zero.
///
/// The marks are process-wide, so a host test that drives the main loop must
/// start from a known value or it inherits the previous test's delta and logs a
/// line it did not create. Host-only: the firmware never resets them.
#[cfg(not(target_os = "none"))]
#[doc(hidden)]
pub fn reset_drop_deltas_for_test() {
    drops::reset_for_test();
}

/// Run the boot-time steps that must happen before the executor exists, then
/// run the executor forever.
///
/// Order is normative: the staged-image copy first (it erases the sectors the
/// running image occupies, so it cannot run once anything else has started),
/// then the CPU wake-up table, then the executor. The configuration is
/// [`BOOT_CONFIG`], a platform constant; it is not a product input. Non-generic
/// on purpose: the product supplies its root-task spawn as a plain `fn` pointer,
/// so no monomorphised executor is ever constructed.
#[coverage(off)]
pub fn boot(spawn_main: fn(&Spawner)) -> ! {
    handle_ota_update(BOOT_CONFIG);

    cpu_wakeup_init();

    let executor = EXECUTOR.init(Executor::new());
    executor.run(|spawner| spawn_main(&spawner))
}

/// Bring the peripherals and the platform UART transport up, print the boot
/// reset-reason line and install the firmware identity and mesh defaults.
///
/// Runs before any task exists, so the reset line is the first thing the host
/// sees and the identity is in force before the radio starts.
///
/// # Contract
///
/// - **Owner**: platform; the product's main task calls it once, first.
/// - **Context**: the main task, before `start`; global interrupts are still disabled.
/// - **Blocking**: no await; peripheral init and the boot-record flash read busy-wait briefly.
/// - **Allocation**: no heap; `identity` and `mesh` are copied into platform statics.
/// - **Errors**: none returned; an unreadable panic record is logged as `<unreadable>`.
/// - **Mutates**: clock, DMA, GPIO, IRQ mask, TMR0, USB DP pull-up, the UART transport and the
///   identity/credential buffers — all platform-owned.
pub fn platform_init(identity: FirmwareIdentity, mesh: MeshDefaults) {
    clock_init();
    dma_init();
    gpio_init();
    irq_init();

    // The platform-reserved peripherals are brought up here, once, so no product
    // claims them: TMR0 is the time base for the embassy driver, the 64-bit
    // clock overflow and the OTA supervision tick, and the USB DP pull-up is a
    // PMS concern the product never owns.
    usb_dp_pullup_en(true);
    irq_enable_tmr0();
    tmr0_configure_and_enable(CLOCK_SYS_CLOCK_1S);

    // The transport comes up before the first log line, so the boot banner
    // reaches a host that is already attached.
    crate::uart::init();

    let reason = boot_init();
    log_boot_reset_reason(reason);

    // The board configuration and firmware identity must be installed before the
    // radio starts: the first advertisement already carries the vendor id, and
    // the platform seeds its pairing and GATT identity buffers from them.
    crate::install_config(identity, mesh);
}

/// Marker appended to a panic body that was clipped to fit the UART stream.
const PANIC_LOG_TRUNCATED: &str = "...";

/// Prints why the previous boot ended.
///
/// This is the `[WD_RESET]` / `[PANIC]` line `probe-tlsr rtt` and the HIL boot
/// stage wait for, so the wording and the byte layout are a host-tool contract.
///
/// `#[inline(never)]`: the panic preview buffer and the formatting would
/// otherwise be carried in the product's `main_task` future for the whole of
/// boot.
#[inline(never)]
fn log_boot_reset_reason(reason: BootResetReason) {
    match reason {
        // No retained sentinel: the previous boot ended normally.
        BootResetReason::Clean => {}
        BootResetReason::Watchdog { breadcrumb } => {
            crate::uprintln!("[WD_RESET] sentinel=0xa5 breadcrumb={}", breadcrumb);
        }
        BootResetReason::Panic { breadcrumb } => {
            // A record that is not trusted at all is reported as nothing rather
            // than as an empty message; a flash read failure is reported as an
            // explicit unreadable marker instead of a partial body.
            let preview = match read_panic_preview() {
                Ok(Some(preview)) => preview,
                Ok(None) => return,
                Err(()) => {
                    crate::uprintln!(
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

            crate::uprintln!(
                "[PANIC] sentinel=0xe1 breadcrumb={} msg={}{}",
                breadcrumb,
                body,
                ellipsis
            );
        }
    }
}

/// The ordered radio and mesh boot steps every product must run.
///
/// Thirteen steps, in this order: `rf_drv_init`, `check_ota_area_startup`,
/// `pairing_enable`, `power_level`, `mesh_pair_init`, `retrieve_dev_grp_address`,
/// `init_table`, `publish_device_ident`, `rf_link_slave_init`,
/// `factory_reset_boot_sequence`, `advertising_publish`, `update_local_status`
/// and `set_security_enabled`; then the `CRUMB_INIT_DONE` breadcrumb is recorded
/// (`record_init_done`, the fourteenth name in the host step log).
///
/// Product-neutral by construction: everything here is platform code over the
/// platform's own constants, and the product's identity was installed by
/// [`platform_init`]. The order is the deployed one; several pairs are
/// load-bearing (the radio driver before the OTA area check, the node table
/// before the retained identity record, the boot sequence before the
/// advertisement, security last), so a product cannot reorder them.
///
/// `#[cfg(test)]`: each step's name is pushed into [`STEP_LOG`] immediately
/// before the call, which makes the sequence observable on the host. The log
/// compiles out of firmware entirely.
pub(crate) fn start_platform<P: Product>(power: RfPower, status: [u8; MESH_NODE_ST_PAR_LEN]) {
    #[cfg(test)]
    fn step(name: &'static str) {
        let _ = STEP_LOG.lock().push(name);
    }
    #[cfg(not(test))]
    fn step(_name: &'static str) {}

    step("rf_drv_init");
    rf_drv_init(true, FLASH_MAP.region(RegionKind::Mac).start);

    step("check_ota_area_startup");
    crate::ota::check_ota_area_startup();

    step("pairing_enable");
    rf_link_slave_pairing_enable(true);

    step("power_level");
    rf_set_power_level_index(power as u32);

    step("mesh_pair_init");
    crate::mesh::repair::mesh_pair_init();

    step("retrieve_dev_grp_address");
    crate::mesh::addressing::retrieve_dev_grp_address();

    step("init_table");
    crate::mesh::node::init_table();

    step("publish_device_ident");
    crate::publish_device_ident();

    step("rf_link_slave_init");
    rf_link_slave_init::<PlatformRadio<P>>(40_000);

    step("factory_reset_boot_sequence");
    crate::factory_reset::handle_boot_sequence::<P>();

    step("advertising_publish");
    crate::advertising::publish();

    step("update_local_status");
    crate::mesh::node::update_local_status(status);

    step("set_security_enabled");
    crate::set_security_enabled(true);

    step("record_init_done");
    record_breadcrumb(CRUMB_INIT_DONE);
}

/// The boot-step names, in the order [`start_platform`] pushed them.
///
/// `cfg(test)` only: the firmware compiler never sees the static or the pushes.
#[cfg(test)]
static STEP_LOG: tlsr8266_hal::common::sync::CriticalSectionMutex<heapless::Vec<&'static str, 16>> =
    tlsr8266_hal::common::sync::CriticalSectionMutex::new(heapless::Vec::new());

/// Drain the recorded boot-step names, oldest first.
#[cfg(test)]
pub(crate) fn take_step_log() -> heapless::Vec<&'static str, 16> {
    core::mem::take(&mut *STEP_LOG.lock())
}

/// Clear the recorded boot-step names.
#[cfg(test)]
pub(crate) fn reset_step_log() {
    STEP_LOG.lock().clear();
}

/// Bring the radio, mesh and advertisement up in the fixed platform order, spawn
/// the platform task set and enable interrupts.
///
/// Every order-sensitive platform and radio step runs here, so a product cannot
/// skip one (in particular the boot sequence and the security switch). `power`
/// is the product's only radio choice; `status` is the two status bytes the
/// product reports to the mesh.
///
/// It runs three phases in order: the thirteen ordered radio and mesh boot
/// steps of `start_platform` (plus the init-done breadcrumb), then
/// [`spawn_platform_tasks`] (`mesh_tx`, `mesh_rx`, `uart_rx`, `uart_tx`, then
/// the one-shot panic report), then [`enable_and_report`] (enable interrupts,
/// record the main-loop breadcrumb, send the power-on report to the mesh).
///
/// # Contract
///
/// - **Owner**: platform; the product's main task calls it once, after `platform_init` and its
///   own hardware init and state restore.
/// - **Context**: the main task; interrupts are globally enabled by its last step.
/// - **Blocking**: no await; flash and radio init busy-wait, and a factory-reset boot erases,
///   indicates and reboots inside it (never returns).
/// - **Allocation**: no heap; spawns the four platform task wrappers and the panic report into
///   their static Embassy pools; `status` is copied.
/// - **Errors**: none returned; a failed spawn is logged and the device reboots.
/// - **Mutates**: radio, mesh, advertising, security and the node table (`status` becomes the
///   self record); the product must not repeat any of these steps.
pub fn start<P: Product + PlatformTaskSet>(
    spawner: &Spawner,
    power: RfPower,
    status: [u8; MESH_NODE_ST_PAR_LEN],
) {
    start_platform::<P>(power, status);
    spawn_platform_tasks::<P>(spawner);
    enable_and_report();
}

/// Enable interrupts, record that the main loop was reached and announce the
/// boot to the mesh.
pub fn enable_and_report() {
    irq_enable();
    record_breadcrumb(CRUMB_MAIN_LOOP);
    crate::mesh::admin::send_power_on();
}

/// Spawns one task in a boot spawn graph.
///
/// A `#[embassy_executor::task]` constructor returns `Err` only when its static
/// slot is already taken — a wiring bug in the composition root, not a runtime
/// condition. Name the failed spawn on the log channel and reboot, rather than
/// unwrapping into the panic handler.
///
/// # Contract
///
/// - **Owner**: platform; `entry!`, the platform runtime and a product's main task use it for
///   boot-time spawns.
/// - **Context**: the main task or the executor's start-up closure, during boot.
/// - **Blocking**: never; the spawn only queues the task.
/// - **Allocation**: no heap; the task lives in its wrapper's static Embassy pool.
/// - **Errors**: an `Err` token (pool slot already taken: a wiring bug) logs
///   `[BOOT] spawn failed: <name>; rebooting` and reboots; it does not return then.
/// - **Mutates**: the executor's run queue.
pub fn spawn_boot_task<S>(spawner: &Spawner, name: &str, task: Result<SpawnToken<S>, SpawnError>) {
    match task {
        Ok(token) => spawner.spawn(token),
        Err(_) => boot_spawn_abort(name),
    }
}

/// Reports a failed boot spawn and reboots. Never returns.
#[cold]
#[inline(never)]
fn boot_spawn_abort(name: &str) -> ! {
    crate::uprintln!("[BOOT] spawn failed: {}; rebooting", name);
    mcu_sw_reboot();
    // On target `mcu_sw_reboot` never returns. Off target it does, so park here
    // rather than resuming boot with a task missing.
    loop {
        core::hint::spin_loop();
    }
}

/// The product's stamped boot task set.
///
/// Embassy allocates one static task pool per `#[embassy_executor::task]`
/// wrapper, and `define_platform_tasks!` stamps those wrappers for a concrete
/// product, so the platform cannot construct them itself. The macro implements
/// this trait next to the wrappers; the spawn order, the failure policy and the
/// panic-report task stay in [`spawn_platform_tasks`].
pub trait PlatformTaskSet {
    fn spawn_mesh_tx(spawner: &Spawner);
    fn spawn_mesh_rx(spawner: &Spawner);
    fn spawn_uart_rx(spawner: &Spawner);
    fn spawn_uart_tx(spawner: &Spawner);
}

/// Start the platform's task set for `P`, in the order the runtime has always
/// used.
///
/// The panic report is last: it is a one-shot that only reads the flash record
/// after the transport and the mesh queue exist.
pub fn spawn_platform_tasks<P: PlatformTaskSet>(spawner: &Spawner) {
    P::spawn_mesh_tx(spawner);
    P::spawn_mesh_rx(spawner);
    P::spawn_uart_rx(spawner);
    P::spawn_uart_tx(spawner);
    spawn_boot_task(spawner, "panic_check", panic_check());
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
/// an executor, exactly as the platform's other task bodies are.
async fn report_panic_info() {
    let mut buf = [0u8; 256];

    // Nothing to report when the flag is blank; an unreadable bus (`Err`) is
    // left alone so the record is retried after the next reset rather than
    // reported from a partial buffer.
    let Ok(Some(len)) = read_panic_report(&mut buf) else {
        return;
    };

    for chunk in buf[..len].chunks(10) {
        // Wait a moment before the next message.
        #[cfg(target_os = "none")]
        embassy_time::Timer::after(embassy_time::Duration::from_millis(100)).await;

        // The platform builds and queues the frame; this task only reads the
        // sector and paces the chunks.
        crate::mesh::admin::send_panic_chunk(chunk);
    }

    #[cfg(target_os = "none")]
    embassy_time::Timer::after(embassy_time::Duration::from_millis(100)).await;

    // An empty panic message marks the end of the report.
    crate::mesh::admin::send_panic_end();

    clear_panic_report();
}

/// Drop a BLE link that has not logged in within [`AUTH_WINDOW_S`].
///
/// Same coexistence predicates as the GATT access check and the SPP gate:
/// security on, no session login, a connected central, a recorded connect tick,
/// and the window elapsed. `terminate_link` queues `LL_TERMINATE_IND` and arms
/// the radio's 1 s local deadline, so the link goes away even if the central
/// keeps transmitting. Its boolean result is deliberately ignored: a full TX
/// FIFO changes nothing, and the next pass retries.
fn enforce_login_window<P: Product>() {
    // Read the connect tick once: the supervision interrupt can clear it
    // between predicates, and a second read of `0` would compare as an
    // already-elapsed window and queue a terminate on a link that is gone.
    let tick = tlsr8266_radio::link_connect_tick();

    if <PlatformRadio<P> as RadioCoexistence>::security_enabled()
        && !<PlatformRadio<P> as RadioCoexistence>::session_authenticated()
        && tlsr8266_radio::is_ble_connected()
        && tick != 0
        && clock_time_exceed(tick, AUTH_WINDOW_S * 1_000_000)
    {
        tlsr8266_radio::terminate_link::<PlatformRadio<P>>();
    }
}

/// One platform slice of the product's main loop.
///
/// **Cadence: call this at least every 10 ms.** Plain `fn`, not `async fn`: the
/// slice awaits nothing, so a future author cannot quietly introduce a
/// suspension point into a loop that runs next to the interrupt fan-out. The
/// heartbeat is a load and a store, never `fetch_add`: TC32 has no 32-bit atomic
/// read-modify-write. Drop counters are reported through the platform's one
/// drop-delta helper (`drops::DropDelta`), and a UART error is cleared so a
/// single failed transfer cannot latch forever.
///
/// Four steps are timing-dependent and are why the cadence is fixed:
///
/// * [`rf_link_slave_proc`] drives the re-pair broadcast, one chunk every
///   500 ms;
/// * [`enforce_login_window`] drops a link that has not logged in within
///   [`AUTH_WINDOW_S`] seconds of connecting;
/// * [`crate::mesh::repair::mesh_pair_proc_effect`] commits a due credential
///   switch once its 500 ms window has elapsed;
/// * the factory-reset sequence validates 3 s minimum power-on times.
///
/// The product keeps the loop cadence and its own work.
///
/// # Contract
///
/// - **Owner**: platform; the product's main loop calls it.
/// - **Context**: the product's main task only, at least every 10 ms.
/// - **Blocking**: never awaits; a due credential switch or factory-reset step busy-waits on
///   flash.
/// - **Allocation**: none.
/// - **Errors**: none returned; drop counters and UART errors are logged and cleared here.
/// - **Mutates**: `HEARTBEAT`, the watchdog, UART error state, re-pair and factory-reset state,
///   and the BLE link (an unauthenticated link past 60 s is terminated).
pub fn main_loop_iteration<P: Product>() {
    let next = HEARTBEAT.load(Ordering::Relaxed).wrapping_add(1);
    HEARTBEAT.store(next, Ordering::Relaxed);

    // Clear the watchdog timer.
    wd_clear();

    drops::report();

    // Clear any uart errors if they've occurred.
    crate::uart::clear_error();

    // The five-step power-cycle sequence arms its timing window at boot and
    // services it here, so a sequence is validated (or aborted) while the device
    // stays powered on.
    crate::factory_reset::check_timing_step();

    // Apply a credential switch whose delayed-effect window has expired. This
    // used to live in the lamp's loop only, so a product that called just the
    // platform slice never committed an over-mesh re-pair.
    crate::mesh::repair::mesh_pair_proc_effect::<P>();

    // Service the BLE slave link, which drives the pairing broadcast machine and
    // its 500 ms chunk cadence.
    rf_link_slave_proc::<PlatformRadio<P>>();

    // Drop a BLE link that has not logged in inside the auth window.
    enforce_login_window::<P>();
}

/// Whether a BLE receive window is open, or opens within the next millisecond.
///
/// While the window is open the radio acknowledges the central's packets in
/// hardware and its receive ring is one packet deep until the RF RX interrupt
/// runs: interrupts masked for more than about 300 µs then cost the central
/// packets it saw acknowledged. A product starts work that masks them for
/// longer (a long critical section, a long [`Product::on_irq`]) only while this
/// is `false`; the lamp's TMR1 handler skips a step, its command task waits.
///
/// # Contract
///
/// - **Owner**: platform; reads the radio's link state.
/// - **Context**: any, task or interrupt.
/// - **Blocking**: never.
/// - **Allocation**: none.
/// - **Errors**: none.
/// - **Mutates**: nothing.
pub fn ble_receive_window_open() -> bool {
    tlsr8266_radio::receive_window_open()
}

/// Service one `TMR0` interrupt: acknowledge the tick, deliver the expired
/// embassy timers and re-arm `TMR0`, then run the mesh OTA supervision
/// countdown to its completion funnel.
///
/// `TMR0` fires whenever the earliest embassy deadline or the one-second
/// clock-overflow cap is reached, so the OTA countdown is gated on elapsed time
/// inside `crate::ota::on_1s_tick` instead of on the interrupt rate.
///
/// `#[inline(always)]` because it is a grouping of calls, not a frame: the
/// interrupt fan-out that calls it already carries the one shared ISR frame and
/// must not pay a second one per source.
#[inline(always)]
pub fn service_tmr0<P: Product>() {
    tmr0_ack_irq();

    // Deliver expired embassy timers and re-arm TMR0 for the next deadline.
    time_driver::on_timer0_interrupt();

    // Mesh OTA supervision countdown (also extends the 64-bit clock). The
    // platform owns the countdown and the completion funnel.
    if let Some(state) = crate::ota::on_1s_tick::<P>() {
        crate::ota::finish_and_reboot::<P>(state);
    }
}

/// Forward the product-owned interrupt sources to the product.
///
/// The pending set is already masked to TMR1 and GPIO by [`IrqSources::product`].
/// Nothing is pending outside that set, so a platform or radio source never
/// reaches the product. Each pending product source is acknowledged first (the
/// same acknowledge-then-handle order the TMR1 arm has always used), then
/// `P::on_irq` runs exactly once with the combined set.
///
/// `#[inline(always)]`: like [`service_tmr0`], the ISR fan-out already carries
/// the frame and must not pay another one for a grouping of calls.
#[inline(always)]
pub fn service_product_irq<P: Product>(sources: &IrqSources) {
    let product = sources.product();
    if !product.any() {
        return;
    }

    if product.is_tmr1() {
        tmr1_ack_irq();
    }
    if product.is_gpio() {
        irq_ack_gpio();
    }

    P::on_irq(product);
}

/// Open the ISR timing window, when the RTT instrumentation is compiled in.
///
/// The `cfg` lives inside the platform so the [`crate::entry!`] expansion never tests a
/// product feature: a product with no `rtt` feature cannot trip
/// `unexpected_cfgs`.
#[inline(always)]
pub fn isr_timing_start() -> u32 {
    #[cfg(all(target_os = "none", feature = "rtt"))]
    {
        tlsr8266_hal::runtime::executor::note_isr_start()
    }
    #[cfg(not(all(target_os = "none", feature = "rtt")))]
    {
        0
    }
}

/// Close the ISR timing window opened by [`isr_timing_start`].
#[inline(always)]
pub fn isr_timing_end(start: u32) {
    #[cfg(all(target_os = "none", feature = "rtt"))]
    {
        tlsr8266_hal::runtime::executor::note_isr_ticks(start);
    }
    #[cfg(not(all(target_os = "none", feature = "rtt")))]
    {
        let _ = start;
    }
}

#[cfg(test)]
mod tests;
