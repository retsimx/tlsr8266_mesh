//! The UART transmit channel.
//!
//! UART framing is transport, not mesh policy: the host bridge keeps its bounded
//! TX queue here until the UART transport move (#123). The mesh ingress and
//! transmit queues live in `tlsr8266-platform`, next to the policy that drains
//! them.
//!
//! # Full-queue policy
//!
//! A producer is a `try_` push: an interrupt must never block on a full queue,
//! so a full queue drops the newest frame and bumps a counter. The application
//! polls [`dropped_uart_tx`] and logs the delta.

use core::sync::atomic::{AtomicU32, Ordering};

use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::channel::Channel;

use mesh_protocol::uart::UartData;

/// Raw mutex backing the channel: masks interrupts for the short,
/// allocation-free critical sections inside `embassy-sync`.
type CsRawMutex = CriticalSectionRawMutex;

/// Number of UART frames the TX channel can hold.
pub const UART_TX_QUEUE_CAPACITY: usize = 12;

/// UART frames waiting for the UART sender task.
pub static UART_TX_CHANNEL: Channel<CsRawMutex, UartData, UART_TX_QUEUE_CAPACITY> = Channel::new();

/// UART frames dropped because [`UART_TX_CHANNEL`] was full.
static DROPPED_UART_TX: AtomicU32 = AtomicU32::new(0);

/// Bump the UART drop counter by one.
///
/// `fetch_add` requires 32-bit atomic read-modify-write, which `thumbv6m`
/// (Cortex-M0) does not provide, so the update is masked. Producers run in both
/// task and interrupt context.
pub(crate) fn count_drop(counter: &AtomicU32) {
    critical_section::with(|_| {
        counter.store(
            counter.load(Ordering::Relaxed).wrapping_add(1),
            Ordering::Relaxed,
        );
    });
}

/// Queue a UART frame for the sender task.
///
/// Returns `false` when the channel is full and the frame was dropped.
pub fn enqueue_uart_tx(msg: &UartData) -> bool {
    if UART_TX_CHANNEL.try_send(*msg).is_ok() {
        true
    } else {
        count_drop(&DROPPED_UART_TX);
        false
    }
}

/// How many UART frames have been dropped because the channel was full.
pub fn dropped_uart_tx() -> u32 {
    DROPPED_UART_TX.load(Ordering::Relaxed)
}

/// Clear the UART queue and its drop counter.
///
/// Host tests run in one process, so global queues would otherwise leak state
/// from one test into the next. Gated on `target_os`, not `test`: the firmware
/// crate compiles this crate as a dependency and its fixture needs the same
/// reset.
#[cfg(not(target_os = "none"))]
pub fn reset_for_test() {
    while UART_TX_CHANNEL.try_receive().is_ok() {}
    DROPPED_UART_TX.store(0, Ordering::Relaxed);
}

#[cfg(test)]
#[coverage(off)]
mod tests {
    use super::*;
    use mesh_protocol::uart::UART_DATA_LEN;

    fn test_uart_msg(tag: u8) -> UartData {
        let mut msg = UartData {
            len: UART_DATA_LEN as u32,
            data: [0; UART_DATA_LEN],
        };
        msg.data[2] = tag;
        msg
    }

    #[test]
    fn test_enqueue_uart_tx_round_trip_and_full() {
        reset_for_test();

        let msg = test_uart_msg(0x07);
        for _ in 0..UART_TX_QUEUE_CAPACITY {
            assert!(enqueue_uart_tx(&msg));
        }
        assert!(!enqueue_uart_tx(&msg));

        let received = UART_TX_CHANNEL.try_receive().unwrap();
        assert_eq!(received.data[2], 0x07);
    }

    #[test]
    fn test_drop_counter_counts_full_queue_rejections() {
        reset_for_test();

        let msg = test_uart_msg(0x05);
        for _ in 0..UART_TX_QUEUE_CAPACITY {
            assert!(enqueue_uart_tx(&msg));
        }
        for n in 1..=5 {
            assert!(!enqueue_uart_tx(&msg));
            assert_eq!(dropped_uart_tx(), n);
        }

        assert!(UART_TX_CHANNEL.try_receive().is_ok());
        assert!(enqueue_uart_tx(&msg));
        assert_eq!(dropped_uart_tx(), 5);
    }

    #[test]
    fn test_reset_for_test_clears_queue_and_counter() {
        let msg = test_uart_msg(0x03);
        let _ = enqueue_uart_tx(&msg);
        for _ in 0..UART_TX_QUEUE_CAPACITY {
            let _ = enqueue_uart_tx(&msg);
        }
        assert!(dropped_uart_tx() > 0);

        reset_for_test();

        assert_eq!(UART_TX_CHANNEL.len(), 0);
        assert_eq!(dropped_uart_tx(), 0);
    }
}
