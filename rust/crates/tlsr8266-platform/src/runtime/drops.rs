//! Drop-counter reporting: one mark per platform counter, one line per delta.
//!
//! The platform counts drops but never logs them (design D8); the runtime turns
//! each counter delta into a line here. TC32 has no 32-bit atomic
//! read-modify-write, so the compare and the store share one
//! `critical_section::with`, and the line is written after the section so the
//! mask is never held across formatting or a UART queue push.
//!
//! The two OTA flash-verify counters (verify failures and write retries) are
//! not drops, but they use the same delta mechanism so a flaky flash shows up
//! on RTT without a new reporter. They are logged from the main loop only: the
//! engine moves them from the connection-slot interrupt and must never print.

use core::sync::atomic::{AtomicU32, Ordering};

/// A counter's "already reported" mark.
///
/// One instance per platform counter, so a delta is claimed and logged exactly
/// once even when two observers look at the same counter — whichever observer
/// claims the delta advances the mark in the same critical section.
pub struct DropDelta {
    mark: AtomicU32,
}

impl DropDelta {
    pub const fn new() -> Self {
        Self {
            mark: AtomicU32::new(0),
        }
    }

    /// Claim the delta since the last line and log it.
    ///
    /// `label` is the line prefix; the worded tail is always
    /// `+{delta} (total {total})`, exactly as the pre-move reporters printed it.
    ///
    /// `ready` is the caller's budget guard. When it is false the mark is **not**
    /// advanced, so a suppressed delta is delivered on a later pass instead of
    /// being lost.
    pub fn report(&self, label: &str, total: u32, ready: bool) {
        if !ready {
            return;
        }

        let delta = critical_section::with(|_| {
            let last = self.mark.load(Ordering::Relaxed);
            if total == last {
                return None;
            }
            self.mark.store(total, Ordering::Relaxed);
            Some(total.wrapping_sub(last))
        });

        if let Some(delta) = delta {
            crate::uprintln!("{}+{} (total {})", label, delta, total);
        }
    }
}

impl Default for DropDelta {
    fn default() -> Self {
        Self::new()
    }
}

/// Mesh transmit queue overflow.
static MESH_TX_DROPS: DropDelta = DropDelta::new();
/// Mesh receive queue overflow.
static MESH_RX_DROPS: DropDelta = DropDelta::new();
/// UART transmit retry episodes (`uart::tx_dropped`).
static UART_TX_DROPS: DropDelta = DropDelta::new();
/// UART receive-queue overflow.
static UART_RX_DROPS: DropDelta = DropDelta::new();
/// UART transmit-queue overflow (`uart::queues::dropped_tx`).
static UART_TX_QUEUE_DROPS: DropDelta = DropDelta::new();
/// OTA chunk programs whose read-back did not match (`ota::engine`).
static OTA_VERIFY_FAILURES: DropDelta = DropDelta::new();
/// OTA same-address rewrites after a failed verify (`ota::engine`).
static OTA_WRITE_RETRIES: DropDelta = DropDelta::new();

/// Log every platform drop counter that moved since the last pass.
///
/// Order is the order the pre-move composition root used, because the lines are
/// a contract with the host tools and with HIL output. New lines go last so the
/// existing order never shifts.
pub fn report() {
    MESH_TX_DROPS.report(
        "mesh queue full: tx ",
        crate::mesh::queues::dropped_mesh_tx(),
        true,
    );
    MESH_RX_DROPS.report(
        "mesh queue full: rx ",
        crate::mesh::queues::dropped_mesh_rx(),
        true,
    );
    UART_TX_DROPS.report("uart tx drop: ", crate::uart::tx_dropped(), true);

    // Headroom guard: the report itself is a frame on the queue that overflowed,
    // so writing into a saturated queue would drop the report, bump the counter
    // and report again — a storm that keeps the queue full. Wait until the
    // backlog has drained past the halfway mark; the mark above is only advanced
    // when the line is actually written.
    UART_TX_QUEUE_DROPS.report(
        "uart queue full: tx ",
        crate::uart::queues::dropped_tx(),
        crate::uart::queues::TX_CHANNEL.len() <= crate::uart::queues::TX_CAPACITY / 2,
    );

    UART_RX_DROPS.report("uart rx queue full: ", crate::uart::dropped_rx(), true);

    OTA_VERIFY_FAILURES.report(
        "ota verify fail: ",
        crate::ota::engine::verify_failure_count(),
        true,
    );
    OTA_WRITE_RETRIES.report(
        "ota write retry: ",
        crate::ota::engine::write_retry_count(),
        true,
    );
}

/// Clears every mark. Host tests only: the marks are process-wide.
#[cfg(not(target_os = "none"))]
#[doc(hidden)]
pub fn reset_for_test() {
    for mark in [
        &MESH_TX_DROPS,
        &MESH_RX_DROPS,
        &UART_TX_DROPS,
        &UART_RX_DROPS,
        &UART_TX_QUEUE_DROPS,
        &OTA_VERIFY_FAILURES,
        &OTA_WRITE_RETRIES,
    ] {
        mark.mark.store(0, Ordering::Relaxed);
    }
}
