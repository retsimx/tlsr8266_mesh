//! The product entry-point macro.
//!
//! A product's crate root is one [`entry!`](crate::entry!) invocation: the panic handler, the
//! reset-vector entry, the interrupt fan-out, the out-of-line system-timer shim
//! and the concrete Embassy task wrappers are all platform code, expanded where
//! the product's concrete type is known. The product supplies only its type and
//! its root task.
//!
//! # Symbol-name constraints
//!
//! Three names in the expansion are hardware/host-tool contracts, not style
//! choices:
//!
//! * `irq_handler` is called by the TC32 reset vector (`bl irq_handler`).
//! * `tlsr8266_handle_system_interrupts` is in `OPT_PRESERVE_ROOTS`, so `opt`
//!   keeps the fan-out, and in the stack gate's strict indirect allowlist, so
//!   the IRQ-root analysis can walk it.
//! * the out-of-line `handle_system_timer_irq` shim is what keeps the BLE state
//!   machine's frame on the only branch that uses it; the stack gate looks for
//!   that exact symbol.
//!
//! The `cfg(feature = ...)` for the ISR timing window lives inside
//! [`crate::runtime::isr_timing_start`]/[`crate::runtime::isr_timing_end`], never
//! in this expansion: a product with no `rtt` feature must not trip
//! `unexpected_cfgs`.
//!
//! No `#[coverage(off)]` is emitted either: it would require
//! `#![feature(coverage_attribute)]` in every product crate.

/// Emit a product's ABI entry points, interrupt fan-out and task wrappers.
///
/// `product` is the product ZST implementing [`crate::api::Product`]; `main` is
/// the product's `#[embassy_executor::task]` root task, which takes a
/// [`crate::runtime::Spawner`].
///
/// # Contract
///
/// - **Owner**: platform; a product crate root invokes it exactly once.
/// - **Context**: compile time; the expansion runs at reset, in every interrupt and as the
///   platform Embassy tasks.
/// - **Blocking**: n/a — a macro; the emitted ISR bodies never await.
/// - **Allocation**: no heap; four platform task wrappers with static Embassy pools.
/// - **Errors**: compile errors for a second invocation or a non-`Product` type; a failed
///   `main` spawn logs and reboots.
/// - **Mutates**: defines `main_entrypoint`, `irq_handler`, the IRQ fan-out, the panic handler
///   and the task module in the product crate.
#[macro_export]
macro_rules! entry {
    (product = $product:ty, main = $main:path) => {
        #[cfg(target_os = "none")]
        #[panic_handler]
        fn __tlsr8266_panic(info: &::core::panic::PanicInfo) -> ! {
            $crate::panic::panic_impl(info)
        }

        /// Spawn the product's root task from the executor's initial closure.
        fn __tlsr8266_spawn_main(spawner: &$crate::__entry::Spawner) {
            $crate::__entry::spawn_boot_task(spawner, "main_task", $main(*spawner));
        }

        /// The reset vector's entry point: run the boot copy, then the executor.
        #[no_mangle]
        pub extern "C" fn main_entrypoint() {
            $crate::__entry::boot(__tlsr8266_spawn_main);
        }

        /// The hardware interrupt entry point, called by the reset vector.
        #[no_mangle]
        #[link_section = ".ram_code"]
        pub extern "C" fn irq_handler() {
            let start = $crate::__entry::isr_timing_start();
            $crate::__entry::handle_rf_irq::<$crate::__entry::PlatformRadio<$product>>();
            __tlsr8266_fan_out();
            $crate::__entry::isr_timing_end(start);
        }

        /// Fan the lower-priority system and application sources out to their
        /// owners. One out-of-line frame is shared by every branch.
        #[export_name = "tlsr8266_handle_system_interrupts"]
        #[inline(never)]
        fn __tlsr8266_fan_out() {
            let sources = $crate::__entry::read_irq_sources();

            if sources.is_system_timer() {
                handle_system_timer_irq();
            }

            if sources.is_tmr0() {
                $crate::__entry::service_tmr0::<$product>();
            }

            $crate::__entry::service_product_irq::<$product>(&sources);

            $crate::__entry::take_rx_and_ack_tx_irq();
        }

        /// Delegate one `SYSTEM_TIMER` interrupt to the BLE state machine.
        ///
        /// Out of line on purpose: the stack gate attributes the state machine's
        /// frame to this branch alone. The exact symbol name matters to the
        /// gate's surviving-symbol rule.
        #[inline(never)]
        fn handle_system_timer_irq() {
            $crate::__entry::handle_ble_system_timer_irq::<
                $crate::__entry::PlatformRadio<$product>,
            >();
        }

        $crate::define_platform_tasks!(__tlsr8266_platform_tasks, $product);
    };
}

/// The flat re-export surface [`entry!`](crate::entry!) expands through.
///
/// A product names nothing but the platform crate, so every item the expansion
/// reaches is re-exported here. Nothing else belongs in this module: it exists
/// because a `macro_rules!` expansion cannot spell a private path, not as an
/// abstraction. It lives beside the macro that consumes it and is re-exported
/// as `tlsr8266_platform::__entry`.
#[doc(hidden)]
pub mod __entry {
    pub use crate::coex::PlatformRadio;
    pub use crate::runtime::{
        boot, isr_timing_end, isr_timing_start, service_product_irq, service_tmr0, spawn_boot_task,
        Spawner,
    };
    pub use crate::uart::take_rx_and_ack_tx_irq;
    pub use tlsr8266_hal::mcu::irq_i::read_irq_sources;
    pub use tlsr8266_radio::irq::{handle_ble_system_timer_irq, handle_rf_irq};
}
