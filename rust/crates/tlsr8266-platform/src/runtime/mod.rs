//! Platform runtime: the executor, the heartbeat and the boot sequence.
//!
//! The product binary owns three ABI obligations — `main_entrypoint`,
//! `irq_handler` and `#[panic_handler]` — and every body they reach lives here.
//! This module holds the pieces that exist exactly once per image: the executor
//! cell, the `HEARTBEAT` counter the SWire probe resolves by name, and the boot
//! sequence, split into the steps a product's composition root calls in the
//! normative order so that order stays readable in the product while every body
//! is platform code:
//!
//! 1. [`boot`] — the OTA boot copy, `cpu_wakeup_init`, executor construction;
//! 2. [`platform_init`] — clock, DMA, GPIO and IRQ init, the UART transport, the
//!    retained-state read; returns the reset reason so the *product* keeps the
//!    boot-banner wording;
//! 3. [`spawn_platform_tasks`] — mesh tx/rx, UART rx/tx and the panic report;
//! 4. [`enable_and_report`] — interrupts, the main-loop breadcrumb, power-on;
//! 5. [`main_loop_iteration`] — heartbeat, watchdog, drop report, UART errors
//!    and the factory-reset timing window.
//!
//! The reserved interrupt sources are serviced here too, so the product's
//! `irq_handler` is a fan-out that only decides *which* source fired:
//! [`service_tmr0`] acknowledges the tick, delivers the embassy timers and
//! drives the OTA supervision countdown, while the BLE system-timer state
//! machine is the radio link layer's `handle_ble_system_timer_irq` dispatched
//! through a product-side out-of-line shim (see `rust/src/irq.rs`). TMR1 and
//! the RF helper stay with the product/hardware layers that own them.
//!
//! Nothing here logs a boot banner: the steps are values and plain calls, and
//! the product supplies the hooks it owns (the boot task set, the main-loop
//! body and the lamp's TMR1 step).

mod drops;

use core::sync::atomic::{AtomicU32, Ordering};

pub use embassy_executor::Spawner;
use embassy_executor::{SpawnError, SpawnToken};
use static_cell::StaticCell;
use tlsr8266_hal::mcu::clock::{clock_init, CLOCK_SYS_CLOCK_1S};
use tlsr8266_hal::mcu::dma::dma_init;
use tlsr8266_hal::mcu::gpio::gpio_init;
use tlsr8266_hal::mcu::irq_i::{irq_enable, irq_enable_tmr0, irq_init};
use tlsr8266_hal::mcu::timer::{tmr0_ack_irq, tmr0_configure_and_enable};
use tlsr8266_hal::mcu::watchdog::wd_clear;
use tlsr8266_hal::pm::{cpu_wakeup_init, mcu_sw_reboot, usb_dp_pullup_en};
use tlsr8266_hal::runtime::{executor::Executor, time_driver};

use crate::api::Product;
use crate::diagnostics::{
    boot_init, clear_panic_report, read_panic_report, record_breadcrumb, BootResetReason,
    CRUMB_MAIN_LOOP,
};
use crate::ota::{handle_ota_update, OtaBootConfig};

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
pub fn reset_drop_deltas_for_test() {
    drops::reset_for_test();
}

/// Run the boot-time steps that must happen before the executor exists, then
/// run the executor forever.
///
/// Order is normative: the staged-image copy first (it erases the sectors the
/// running image occupies, so it cannot run once anything else has started),
/// then the CPU wake-up table, then the executor. Non-generic on purpose: the
/// product supplies its root-task spawn as a plain `fn` pointer, so no
/// monomorphised executor is ever constructed.
#[coverage(off)]
pub fn boot(ota_boot: OtaBootConfig, spawn_main: fn(&Spawner)) -> ! {
    handle_ota_update(ota_boot);

    cpu_wakeup_init();

    let executor = EXECUTOR.init(Executor::new());
    executor.run(|spawner| spawn_main(&spawner))
}

/// Bring the peripherals and the platform UART transport up, then read the
/// retained reset state.
///
/// Returns the reason the previous boot ended so the product can word its own
/// banner: [`BootResetReason`] carries values, never log lines.
pub fn platform_init() -> BootResetReason {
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

    boot_init()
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

/// One platform slice of the product's main loop.
///
/// Plain `fn`, not `async fn`: the slice awaits nothing, so a future author
/// cannot quietly introduce a suspension point into a loop that runs next to the
/// interrupt fan-out. The heartbeat is a load and a store, never `fetch_add`:
/// TC32 has no 32-bit atomic read-modify-write. Drop counters are reported
/// through the platform's one drop-delta helper (`drops::DropDelta`), and a UART
/// error is cleared so a single failed transfer cannot latch forever. The
/// factory-reset timing window is serviced here because only the platform owns
/// the sequence. The product keeps the loop cadence and its own work.
pub fn main_loop_iteration() {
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
}

/// Service one `TMR0` interrupt: acknowledge the tick, deliver the expired
/// embassy timers and re-arm `TMR0`, then run the mesh OTA supervision
/// countdown to its completion funnel.
///
/// `TMR0` fires whenever the earliest embassy deadline or the one-second
/// clock-overflow cap is reached, so the OTA countdown is gated on elapsed time
/// inside [`crate::ota::on_1s_tick`] instead of on the interrupt rate.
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

#[cfg(test)]
mod tests;
