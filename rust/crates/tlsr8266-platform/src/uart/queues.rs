//! The host bridge's bounded UART transmit channel.
//!
//! The queue is transport, not mesh policy: it now lives next to the task that
//! drains it. The mesh ingress and transmit queues live in `crate::mesh::queues`,
//! next to the policy that drains them, and the radio no longer owns a queue it
//! never reads.
//!
//! # Full-queue policy
//!
//! Every producer is a `try_` push: an interrupt must never block on a full
//! queue, so a full queue drops the newest frame and bumps a counter. The
//! composition root polls [`dropped_tx`] and logs the delta once the backlog has
//! drained, so the report itself cannot keep the queue saturated.

use core::sync::atomic::{AtomicU32, Ordering};

use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::channel::Channel;

use mesh_protocol::uart::UartData;

use crate::mesh::queues::count_drop;

/// Raw mutex backing the channel: masks interrupts for the short,
/// allocation-free critical sections inside `embassy-sync`.
type CsRawMutex = CriticalSectionRawMutex;

/// Number of UART frames the TX channel can hold.
pub const TX_CAPACITY: usize = 12;

/// UART frames waiting for the UART sender task.
pub(crate) static TX_CHANNEL: Channel<CsRawMutex, UartData, TX_CAPACITY> = Channel::new();

/// UART frames dropped because [`TX_CHANNEL`] was full.
static DROPPED_TX: AtomicU32 = AtomicU32::new(0);

/// Queue a UART frame for the sender task.
///
/// Returns `false` when the channel is full and the frame was dropped.
pub fn enqueue_tx(msg: &UartData) -> bool {
    if TX_CHANNEL.try_send(*msg).is_ok() {
        true
    } else {
        count_drop(&DROPPED_TX);
        false
    }
}

/// How many UART frames have been dropped because the channel was full.
///
/// Read by the firmware main loop, which turns the delta into one log line once
/// the backlog has drained past the halfway mark — a log frame pushed into the
/// queue that overflowed would otherwise drop its own report and storm.
pub fn dropped_tx() -> u32 {
    DROPPED_TX.load(Ordering::Relaxed)
}

/// Clear the UART queue and its drop counter.
///
/// Host tests run in one process, so global queues would otherwise leak state
/// from one test into the next. Gated on `target_os`, not `test`: the firmware
/// crate compiles this crate as a dependency and its fixture needs the same
/// reset.
#[cfg(not(target_os = "none"))]
#[doc(hidden)]
pub fn reset_for_test() {
    while TX_CHANNEL.try_receive().is_ok() {}
    DROPPED_TX.store(0, Ordering::Relaxed);
}

/// Pop the next queued UART frame, if any.
#[cfg(not(target_os = "none"))]
#[doc(hidden)]
pub fn try_receive_for_test() -> Option<UartData> {
    TX_CHANNEL.try_receive().ok()
}

/// Number of UART frames currently waiting in the transmit channel.
#[cfg(not(target_os = "none"))]
#[doc(hidden)]
pub fn tx_len_for_test() -> usize {
    TX_CHANNEL.len()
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
    fn test_enqueue_tx_round_trip_and_full() {
        reset_for_test();

        let msg = test_uart_msg(0x07);
        for _ in 0..TX_CAPACITY {
            assert!(enqueue_tx(&msg));
        }
        assert!(!enqueue_tx(&msg));

        let received = TX_CHANNEL.try_receive().unwrap();
        assert_eq!(received.data[2], 0x07);
    }

    #[test]
    fn test_drop_counter_counts_full_queue_rejections() {
        reset_for_test();

        let msg = test_uart_msg(0x05);
        for _ in 0..TX_CAPACITY {
            assert!(enqueue_tx(&msg));
        }
        for n in 1..=5 {
            assert!(!enqueue_tx(&msg));
            assert_eq!(dropped_tx(), n);
        }

        assert!(TX_CHANNEL.try_receive().is_ok());
        assert!(enqueue_tx(&msg));
        assert_eq!(dropped_tx(), 5);
    }

    #[test]
    fn test_reset_for_test_clears_queue_and_counter() {
        let msg = test_uart_msg(0x03);
        let _ = enqueue_tx(&msg);
        for _ in 0..TX_CAPACITY {
            let _ = enqueue_tx(&msg);
        }
        assert!(dropped_tx() > 0);

        reset_for_test();

        assert_eq!(TX_CHANNEL.len(), 0);
        assert_eq!(dropped_tx(), 0);
    }
}
