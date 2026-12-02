//! Interrupt composition root for the fixture image.
//!
//! It is a **fan-out**, not an implementation: it reads the pending source
//! register and calls the owner of each source. The fixture programs no
//! product timer (it claims TMR1 but never enables its interrupt), so there is
//! no TMR1 branch; everything else is the platform's and the radio's.
//!
//! ## Where the bodies live
//!
//! - RF (TX/RX complete): `tlsr8266_radio::irq::handle_rf_irq`.
//! - `SYSTEM_TIMER` (BLE state machine):
//!   `tlsr8266_radio::irq::handle_ble_system_timer_irq`, through the
//!   out-of-line shim below (see its doc for why it stays).
//! - `TMR0` (embassy time base, clock overflow, OTA supervision):
//!   `tlsr8266_platform::runtime::service_tmr0`.
//! - UART: `tlsr8266_platform::uart::take_rx_and_ack_tx_irq`.
//!
//! ## Why this lives in the product
//!
//! `irq_handler` is an ABI obligation of the final artifact: the TC32 reset
//! vector's `bl irq_handler` and the stack gate's IRQ-root analysis both resolve
//! it by name from this crate, so it cannot move into a library. The
//! `tlsr8266_handle_system_interrupts` symbol is preserved by name for the same
//! reason.

use tlsr8266_hal::mcu::irq_i::read_irq_sources;

use crate::product::{FixturePlatformRadio, FixtureProduct};

/// Main interrupt handler for the fixture image.
///
/// Executed directly by the hardware interrupt controller.
// no_mangle because this is referenced as an entrypoint from the assembler bootstrap
#[no_mangle]
#[link_section = ".ram_code"]
pub extern "C" fn irq_handler() {
    // Handle RF (Radio Frequency) interrupts first (highest priority)
    tlsr8266_radio::irq::handle_rf_irq::<FixturePlatformRadio>();

    // Process lower-priority interrupts
    handle_system_interrupts();
}

/// Fan out the lower-priority system and application interrupts.
///
/// Every branch is a call: the service bodies live in the platform/HAL that
/// owns the source. Marked `#[inline(never)]` so the preempting IRQ's frame is
/// one frame for every branch rather than one per source.
#[export_name = "tlsr8266_handle_system_interrupts"]
#[inline(never)]
fn handle_system_interrupts() {
    let irq_source = read_irq_sources();

    // Handle system timer interrupt (BLE state machine)
    if irq_source.is_system_timer() {
        handle_system_timer_irq();
    }

    // Handle Timer 0: embassy timer alarms, clock overflow detection and the
    // OTA supervision countdown.
    if irq_source.is_tmr0() {
        tlsr8266_platform::runtime::service_tmr0::<FixtureProduct>();
    }

    // Handle UART interrupts for external communication
    tlsr8266_platform::uart::take_rx_and_ack_tx_irq();
}

/// Delegates one `SYSTEM_TIMER` interrupt to the BLE state machine.
///
/// Out of line for the same two reasons the lamp's composition root keeps its
/// shim: the connection state machine's frame lands on the only branch that
/// uses it, and this short product-local symbol keeps the stack gate's IRQ call
/// edge measurable.
#[inline(never)]
fn handle_system_timer_irq() {
    tlsr8266_radio::irq::handle_ble_system_timer_irq::<FixturePlatformRadio>();
}
