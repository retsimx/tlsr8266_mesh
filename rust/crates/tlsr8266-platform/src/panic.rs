//! The panic handler body.
//!
//! The `#[panic_handler]` language item stays in the product crate — it is an
//! ABI obligation of the final artifact — and delegates here in one call. The
//! body lives next to the diagnostics and log sinks it drives so the ordering
//! contract is readable in one place.
//!
//! The ordering is the contract:
//!
//! 1. Mark the retained sentinel and breadcrumb **before any formatting**.
//!    Formatting the panic info into the 256-byte stream is work that can itself
//!    fail, and a double panic must not cost the next boot its breadcrumb.
//! 2. Format the info into a [`UartStream`].
//! 3. Send it on the blocking sink (never the async transmit channel). That
//!    call performs the one RTT mirror, so nothing here mirrors again.
//! 4. Persist the message in the panic sector; the valid flag is written last.
//! 5. Reboot.
//!
//! Step 5 goes through [`tlsr8266_hal::pm::mcu_sw_reboot`], which is exactly the
//! body of `tlsr8266_hal::pm::light_sw_reboot` (mask interrupts, keep a pending
//! panic sentinel, publish the retained state, fire the hardware reset).
//! `light_sw_reboot` is a thin alias, and the platform crate may not spell a
//! `light*` identifier (`sdk/check_layering.py`'s platform-purity rule), so the
//! product-neutral entry point is the one named here.
//!
//! One `critical_section::with` deliberately spans steps 2-4 — including the
//! blocking UART send and the flash erase/write of the panic record. That is
//! safe because the device is already dead: there is no state left to protect
//! and no other thread that could make progress, and the message must leave
//! before the reboot or the next boot has nothing to report. The section is the
//! contract, not an oversight: the async transmit channel cannot be used from a
//! panic, and a preemption between the erase and the flag write would corrupt
//! the record.

use core::panic::PanicInfo;

use crate::diagnostics::{record_panic_sentinel, write_panic_bytes};
use crate::log::UartStream;

/// Mark the reset, persist the message, reboot. Never returns.
pub fn panic_impl(info: &PanicInfo<'_>) -> ! {
    critical_section::with(|_| {
        // Mark the panic before anything that can itself fail.
        record_panic_sentinel();

        let mut stream = UartStream::<256>::new();

        let _ = core::fmt::Write::write_fmt(&mut stream, format_args!("{}", info));

        // The sink is named directly (not the async transmit channel) so the
        // panic path keeps a direct call edge to the transport. One RTT mirror
        // happens inside `send_blocking_with`; do not mirror again.
        stream.send_blocking_with(true, crate::uart::send_sync_panic);
        write_panic_bytes(stream.as_bytes());

        tlsr8266_hal::pm::mcu_sw_reboot();
    });

    #[allow(clippy::empty_loop)]
    loop {}
}
