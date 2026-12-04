//! The UART peripheral, its interrupt body and the ACK/retry transport.
//!
//! Everything that touches the UART hardware lives here: the one `UART_HW`
//! guard over [`UartDriver`], the two latches the interrupt sets and task
//! context awaits, the bounded receive channel and the counters the composition
//! root polls.
//!
//! ## This module only counts
//!
//! The platform crate has no log sink — `uprintln!` belongs to the firmware, and
//! reaching for it here would invert the layering this move exists to fix. So the
//! transport counts ([`dropped_rx`], [`tx_retries`], [`tx_dropped`],
//! [`late_acks`] and [`crate::uart::queues::dropped_tx`]) and the firmware main
//! loop turns the deltas into one line each, exactly as it already does for the
//! mesh queues. The drop-log latch survives as [`UART_DROP_LOG_PENDING`] because
//! the count it gates is what the firmware reports: an unresponsive host must not
//! make that counter run away.
//!
//! ## Key responsibilities
//!
//! - `UART_HW`: the one owner of the UART peripheral registers
//! - [`take_rx_and_ack_tx_irq`]: the interrupt body, which only moves DMA bytes
//!   and bumps a counter — never validates, logs or touches the mesh
//! - [`uart_send_async`] / [`send_sync_panic`]: the async and panic-path sinks
//! - [`send_with_retry`]: [`MAX_TX_ATTEMPTS`] attempts per frame and one drop
//!   count per unresponsive episode

use core::sync::atomic::{AtomicBool, AtomicU32, AtomicU8, Ordering};

use embassy_sync::channel::Channel;
use embassy_sync::mutex::Mutex;
use embassy_sync::signal::Signal;
use embassy_time::Instant;
#[cfg(target_os = "none")]
use embassy_time::{Duration, WithTimeout};
use heapless::Deque;

#[cfg(test)]
use mesh_protocol::uart::{compute_crc, UART_DATA_LEN};
use mesh_protocol::uart::{UartData, UartMsg};
use tlsr8266_hal::common::sync::CriticalSectionMutex;
use tlsr8266_hal::drivers::uart::{UartDriver, UartIrqMask};

use crate::uart::protocol::{ack_retry_frame, build_ack, outgoing_fingerprint, Fingerprint};
use crate::uart::queues::TX_CHANNEL;

/// Raw mutex backing the UART signals and the receive channel: masks interrupts
/// for the (short, allocation-free) critical sections inside `embassy-sync`.
type CsRawMutex = embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;

/// The UART peripheral, owned by this module.
///
/// Every register access goes through this one guard. It is only ever held for
/// a handful of register reads/writes — never across an `.await`, a blocking
/// flash call or another `CriticalSectionMutex`.
pub(crate) static UART_HW: CriticalSectionMutex<UartDriver> =
    CriticalSectionMutex::new(UartDriver::default_const());

/// Serialises the two async transmitters (the receive task's ACKs and the send
/// task).
///
/// The synchronous panic sink bypasses it on purpose: a panic must not park on
/// an async mutex.
static UART_TX_LOCK: Mutex<CsRawMutex, ()> = Mutex::new(());

/// Latched TX-complete notification, signalled by [`take_rx_and_ack_tx_irq`].
static UART_TX_DONE: Signal<CsRawMutex, ()> = Signal::new();

/// Raw frames straight out of the DMA buffer, waiting for the receive task,
/// which validates them in task context.
pub(crate) static UART_RX_CHANNEL: Channel<CsRawMutex, UartData, 12> = Channel::new();

/// Frames dropped because [`UART_RX_CHANNEL`] was full.
///
/// Bumped from interrupt context by [`take_rx_and_ack_tx_irq`]; the firmware
/// main loop turns the delta into a log line.
static UART_RX_DROPPED: AtomicU32 = AtomicU32::new(0);

/// Fingerprints of the frames this device has already handled, so a mesh echo
/// of our own command is not forwarded to the host twice.
///
/// `pub(crate)` so the bridge tests can assert that `0x02` records the send
/// fingerprint before the mesh can echo it; nothing outside this crate reads it.
pub(crate) static UART_SENT_DEDUP: CriticalSectionMutex<Deque<Fingerprint, 12>> =
    CriticalSectionMutex::new(Deque::new());

/// Whether a host has spoken on UART yet. The sender task stays parked until
/// the first valid frame arrives, so boot banners on a headless light cost
/// nothing.
static UART_SENDER_STARTED: AtomicBool = AtomicBool::new(false);

/// Wakes the parked send task on the first valid frame.
pub(crate) static UART_STARTED_SIGNAL: Signal<CsRawMutex, ()> = Signal::new();

/// Latched ack counter from the host, awaited by the retry loop.
static UART_ACK_SIGNAL: Signal<CsRawMutex, u8> = Signal::new();

/// Most recent ack counter received from the host.
static UART_LAST_ACK: AtomicU8 = AtomicU8::new(0);

/// Total transmit attempts per frame: one initial transmit plus up to two
/// retransmits.
///
/// A host that never ACKs must not wedge the send task.
pub const MAX_TX_ATTEMPTS: u8 = 3;

/// Retransmits only: `0` when the first attempt is ACKed, `2` when all three
/// attempts expire.
static UART_TX_RETRIES: AtomicU32 = AtomicU32::new(0);

/// Drop episodes: one per frame that exhausted [`MAX_TX_ATTEMPTS`] while the
/// host was unresponsive.
///
/// Latched by [`UART_DROP_LOG_PENDING`], so a host that never ACKs cannot make
/// this counter — which is what the firmware reports — run away.
static UART_TX_DROPPED: AtomicU32 = AtomicU32::new(0);

/// ACKs that arrived while no frame was awaiting one, or that carried a
/// counter other than the frame in flight.
static UART_LATE_ACKS: AtomicU32 = AtomicU32::new(0);

/// Counter of the frame currently awaiting an ACK.
static UART_PENDING_COUNTER: AtomicU8 = AtomicU8::new(0);

/// Whether a frame is currently awaiting an ACK.
static UART_AWAITING_ACK: AtomicBool = AtomicBool::new(false);

/// Set while a drop is outstanding. A host that never acks must not turn each
/// dropped frame into another drop counted (and therefore reported) again.
static UART_DROP_LOG_PENDING: AtomicBool = AtomicBool::new(false);

/// Counter stamped into the next outgoing frame.
///
/// This used to be a local of the sender task's loop. Splitting the loop into
/// [`crate::uart::runtime::uart_tx_iteration`] steps moved it to module state;
/// exactly one send task ever touches it, and [`reset_for_test`] clears it.
static UART_ACK_COUNTER: AtomicU8 = AtomicU8::new(0);

/// Configure the UART peripheral (GPIO, DMA buffers, 115200 baud).
pub fn init() {
    UART_HW.lock().init();
}

/// Clear any latched UART error flags.
///
/// The driver's status read-modify-write is an associated function, so the
/// guard is bound explicitly to keep it alive across the call: every
/// `UART_STATUS` access goes through the one `UART_HW` owner.
pub fn clear_error() {
    let _hw = UART_HW.lock();
    UartDriver::clear_error();
}

/// Service a UART DMA interrupt.
///
/// Reads and clears the DMA RX/TX flags and copies any received frame out
/// under a short `UART_HW` critical section, **drops the guard**, then
/// signals [`UART_TX_DONE`] on TX complete and queues the raw frame for the
/// receive task — counting a drop if that channel is full.
///
/// No validation, logging or status reporting happens here: CRC checks, the
/// bridge start-up and drop accounting all run in task context.
#[inline(always)]
pub fn take_rx_and_ack_tx_irq() {
    let (rx_frame, tx_done) = {
        let mut hw = UART_HW.lock();
        let irq_s = UartDriver::get_and_clear_irq_source();

        let rx_frame = if irq_s & UartIrqMask::Rx as u8 != 0 {
            Some(hw.rx_data_buf)
        } else {
            None
        };

        if irq_s & UartIrqMask::Tx as u8 != 0 {
            hw.clear_tx_busy_flag();
        }

        (rx_frame, irq_s & UartIrqMask::Tx as u8 != 0)
    };

    if tx_done {
        UART_TX_DONE.signal(());
    }

    if let Some(frame) = rx_frame {
        queue_rx_frame(frame);
    }
}

/// Queue one raw RX frame and count a drop when the channel is full.
///
/// `#[inline(never)]` on purpose: [`take_rx_and_ack_tx_irq`] is
/// `#[inline(always)]`, so anything inlined here is charged to
/// `handle_system_interrupts` — the frame the IRQ stack gate measures, and that
/// frame is on the deepest (timer) chain, which never runs the UART branch.
/// Keeping the channel internals out of line puts their ~100 B on the UART branch
/// only. Measured: IRQ max 1340 B, margin 452 B — unchanged from the pre-move
/// build (`61fb663`), so the symbol move cost the IRQ frame nothing.
#[inline(never)]
fn queue_rx_frame(frame: UartData) {
    if UART_RX_CHANNEL.try_send(frame).is_err() {
        count_rx_drop();
    }
}

/// Bumps [`UART_RX_DROPPED`] from interrupt context.
///
/// `fetch_add` needs a 32-bit atomic read-modify-write, which `thumbv6m`
/// (Cortex-M0) cannot do in hardware, so the load/modify/store runs masked.
/// [`crate::uart::queues`] does the same thing for the transmit channel.
fn count_rx_drop() {
    critical_section::with(|_| {
        UART_RX_DROPPED.store(
            UART_RX_DROPPED.load(Ordering::Relaxed).wrapping_add(1),
            Ordering::Relaxed,
        );
    });
}

/// Bumps one of the TX observability counters from task context.
///
/// Same TC32-safe idiom as [`count_rx_drop`]: `thumbv6m` has no 32-bit atomic
/// read-modify-write, so the load/modify/store runs inside a short masked
/// critical section instead of `fetch_add`.
fn count_tx_event(counter: &AtomicU32) {
    critical_section::with(|_| {
        counter.store(
            counter.load(Ordering::Relaxed).wrapping_add(1),
            Ordering::Relaxed,
        );
    });
}

/// Send a frame on the async path, waiting for the previous transfer to finish.
///
/// Holds [`UART_TX_LOCK`] for the whole call and `UART_HW` only for the
/// single non-`await` arm block. On the 100 ms deadline the transfer is
/// force-started and the function returns, so a lost TX-complete interrupt
/// degrades to one late frame instead of livelocking the sender.
pub async fn uart_send_async(msg: &UartData) {
    let _tx = UART_TX_LOCK.lock().await;

    #[cfg(target_os = "none")]
    let deadline = Instant::now() + Duration::from_millis(100);
    // A host build has no time driver; the wait below takes its timeout branch
    // immediately instead of parking.
    #[cfg(not(target_os = "none"))]
    let deadline = Instant::MAX;

    loop {
        let started = {
            let mut hw = UART_HW.lock();
            if !hw.is_tx_busy() {
                // Arm the wake-up before transmitting so a TX-complete that
                // lands between the arm and the wait is still observed (the
                // signal latches).
                UART_TX_DONE.reset();
                hw.start_tx_unchecked(msg);
                true
            } else {
                false
            }
        };
        if started {
            return;
        }

        if wait_tx_done(deadline).await.is_err() {
            // 100 ms with no TX-complete: force-start DMA1 cleanly under the
            // critical section and return. Never livelock.
            let mut hw = UART_HW.lock();
            UART_TX_DONE.reset();
            hw.start_tx_unchecked(msg);
            return;
        }
    }
}

/// Blocking UART write for the panic path.
///
/// Delegates to [`UartDriver::send_panic`], the driver's DMA1-safe panic sink:
/// it never waits on a previous transfer, clears a stuck DMA1 channel before
/// arming the frame, and waits out the shift time without parking.
///
/// Must not touch the async queue or [`UART_TX_LOCK`]: a panic while sending
/// would re-enter `panic_fmt` through `try_send`, a call-graph cycle the static
/// stack gate rejects.
///
/// # Safety
///
/// Acquires `UART_HW` for the duration of the write, so it must never be
/// called from a context that already holds that guard. `lock` has no
/// production re-entrancy check and `panic = "abort"` never drops the outer
/// guard, so a re-entrant call would hand `UartDriver::send_panic` a second
/// `&mut UartDriver` aliasing the first (see `sdk::common::sync` assumption 3).
pub fn send_sync_panic(msg: &UartData) {
    UART_HW.lock().send_panic(msg);
}

/// Waits for the next UART ack counter, giving up at `deadline`.
///
/// Free function on purpose: the target/host timeout split lives in one place.
#[cfg(target_os = "none")]
async fn wait_ack_or_timeout(deadline: Instant) -> Result<u8, ()> {
    UART_ACK_SIGNAL
        .wait()
        .with_deadline(deadline)
        .await
        .map_err(|_| ())
}

/// A host build has no time driver, so a missing ack is simply "not ready yet".
#[cfg(not(target_os = "none"))]
fn wait_ack_or_timeout() -> Result<u8, ()> {
    UART_ACK_SIGNAL.try_take().ok_or(())
}

/// Waits for the TX-complete signal, giving up at `deadline`.
#[cfg(target_os = "none")]
async fn wait_tx_done(deadline: Instant) -> Result<(), ()> {
    UART_TX_DONE
        .wait()
        .with_deadline(deadline)
        .await
        .map_err(|_| ())
}

/// A host build has no time driver: a missing signal means "not done yet", so
/// the caller takes its timeout branch immediately instead of parking.
#[cfg(not(target_os = "none"))]
async fn wait_tx_done(_deadline: Instant) -> Result<(), ()> {
    UART_TX_DONE.try_take().ok_or(())
}

/// Answer one frame: latch a host ack, or send the ACK the host is waiting for.
///
/// Callers pass the sequence number the dispatch assigned, so the acknowledgement
/// of a bridge send carries the mesh's own sequence number.
pub(crate) async fn ack_msg(msg: &UartData, sno: &[u8; 3]) {
    // If data[1] is 0xff, it means this message is an ack from the client
    if msg.data[1] == u8::from(UartMsg::Ack) {
        // Late when nothing is waiting for an ack, or when the ack answers a
        // frame other than the one in flight. `send_with_retry` owns clearing
        // `UART_AWAITING_ACK`; this path only counts.
        if !UART_AWAITING_ACK.load(Ordering::Relaxed)
            || msg.data[0] != UART_PENDING_COUNTER.load(Ordering::Relaxed)
        {
            count_tx_event(&UART_LATE_ACKS);
        }
        UART_LAST_ACK.store(msg.data[0], Ordering::Relaxed);
        UART_ACK_SIGNAL.signal(msg.data[0]);
        return;
    }

    let result = build_ack(msg, *sno);

    // Send the ack
    uart_send_async(&result).await;
}

/// Atomically set `flag` and report whether this call changed it.
///
/// `AtomicBool::swap` is a read-modify-write, which `thumbv6m` cannot do in
/// hardware, and `portable-atomic` is not a dependency of this crate, so the
/// load/store runs inside a short masked critical section — the same idiom as
/// [`count_rx_drop`]. Returns `true` exactly when this call observed the flag
/// clear, which is what "log this once per episode" needs.
fn latch_flag(flag: &AtomicBool) -> bool {
    critical_section::with(|_| {
        let was = flag.load(Ordering::Relaxed);
        flag.store(true, Ordering::Relaxed);
        !was
    })
}

/// Latch that a host has spoken on UART, exactly once.
///
/// Returns `true` exactly when this call observed the first frame, so the bridge
/// runs its host-attached policy once.
pub(crate) fn mark_host_first_frame() -> bool {
    latch_flag(&UART_SENDER_STARTED)
}

/// Wait for the next raw frame the interrupt queued.
pub(crate) async fn wait_for_received_message() -> UartData {
    UART_RX_CHANNEL.receive().await
}

/// Wait for the next frame a producer queued on [`TX_CHANNEL`].
pub(crate) async fn wait_for_outgoing_message() -> UartData {
    TX_CHANNEL.receive().await
}

/// Record a fingerprint whose frame the host has already been told about.
pub(crate) fn record_sent_fingerprint(fingerprint: Fingerprint) {
    {
        let mut sent = UART_SENT_DEDUP.lock();
        if sent.is_full() {
            sent.pop_front();
        }

        let push_result = sent.push_back(fingerprint);
        debug_assert!(push_result.is_ok());
        let _ = push_result;
    }

    // Mirror into the platform's observation table: the platform owns the "do
    // not relay this echo to the host" decision, and the transport keeps the
    // same history only for its own retry bookkeeping. The guards must never
    // nest, so the UART guard is dropped first.
    crate::mesh::observations::record_sent_fingerprint(&fingerprint);
}

/// Stamp the next counter into an outgoing frame and return it.
///
/// The counter advances once per outgoing frame (wrapping), which is what the
/// host mirrors in its ACK. [`send_with_retry`] publishes the returned value
/// before each transmit so a fast ACK matches it.
pub(crate) fn prepare_outgoing_message(msg: &mut UartData) -> u8 {
    record_sent_fingerprint(outgoing_fingerprint(msg));

    let ack_counter = UART_ACK_COUNTER.load(Ordering::Relaxed).wrapping_add(1);
    UART_ACK_COUNTER.store(ack_counter, Ordering::Relaxed);
    *msg = ack_retry_frame(msg, ack_counter);
    ack_counter
}

/// Transmit one frame and wait for its ack, at most [`MAX_TX_ATTEMPTS`] times.
///
/// The frame identity is published before each transmit so an ack that lands
/// before the wait is matched, not counted as late. A host that never acks
/// costs at most three attempts, after which the frame is counted in
/// [`UART_TX_DROPPED`] and abandoned — the send task then advances to the next
/// queued frame instead of wedging on this one.
///
/// The drop is counted once per unresponsive episode, not once per frame. The
/// counter is what the firmware reports, and a report is itself a frame on
/// [`TX_CHANNEL`], so it travels back through this same function: a host that
/// never acks would drop and report the report, forever.
/// [`UART_DROP_LOG_PENDING`] suppresses repeats until a matching ack proves the
/// host is listening again.
pub(crate) async fn send_with_retry(msg: &UartData, ack_counter: u8) {
    let mut attempt: u8 = 1;

    loop {
        // Publish the frame identity *before* transmitting: a fast ack that
        // arrives between the send and the wait must match this counter rather
        // than look late. `ack_msg` reads both, so the order is load-bearing.
        UART_PENDING_COUNTER.store(ack_counter, Ordering::Relaxed);
        UART_AWAITING_ACK.store(true, Ordering::Relaxed);

        // Arm the wake-up before transmitting so an ack that lands between
        // the send and the wait is still observed (the value is latched).
        UART_ACK_SIGNAL.reset();
        uart_send_async(msg).await;

        if UART_LAST_ACK.load(Ordering::Relaxed) == ack_counter {
            UART_AWAITING_ACK.store(false, Ordering::Relaxed);
            UART_DROP_LOG_PENDING.store(false, Ordering::Relaxed);
            return;
        }

        // One deadline for the whole wait: stale acks must not extend it.
        #[cfg(target_os = "none")]
        let deadline = Instant::now() + Duration::from_millis(100);

        loop {
            #[cfg(target_os = "none")]
            {
                match wait_ack_or_timeout(deadline).await {
                    Ok(ack) if ack == ack_counter => {
                        UART_AWAITING_ACK.store(false, Ordering::Relaxed);
                        UART_DROP_LOG_PENDING.store(false, Ordering::Relaxed);
                        return;
                    }
                    Ok(_) => continue,
                    Err(()) => break,
                }
            }
            #[cfg(not(target_os = "none"))]
            {
                match wait_ack_or_timeout() {
                    Ok(ack) if ack == ack_counter => {
                        UART_AWAITING_ACK.store(false, Ordering::Relaxed);
                        UART_DROP_LOG_PENDING.store(false, Ordering::Relaxed);
                        return;
                    }
                    Ok(_) => continue,
                    Err(()) => break,
                }
            }
        }

        // 100 ms with no matching ack.
        if attempt >= MAX_TX_ATTEMPTS {
            UART_AWAITING_ACK.store(false, Ordering::Relaxed);
            if latch_flag(&UART_DROP_LOG_PENDING) {
                count_tx_event(&UART_TX_DROPPED);
            }
            return;
        }

        count_tx_event(&UART_TX_RETRIES);
        attempt += 1;
    }
}

/// How many raw frames the interrupt dropped because the receive channel was
/// full.
pub fn dropped_rx() -> u32 {
    UART_RX_DROPPED.load(Ordering::Relaxed)
}

/// How many retransmits the sender counted (a first-attempt ack adds none).
pub fn tx_retries() -> u32 {
    UART_TX_RETRIES.load(Ordering::Relaxed)
}

/// How many drop episodes the sender counted.
pub fn tx_dropped() -> u32 {
    UART_TX_DROPPED.load(Ordering::Relaxed)
}

/// How many acks arrived late or unsolicited.
pub fn late_acks() -> u32 {
    UART_LATE_ACKS.load(Ordering::Relaxed)
}

/// Reset every piece of module state a host test can observe.
///
/// Host tests share one process, so the peripheral copy, the latches and the
/// counters must start clean between tests. `UART_TX_LOCK` needs no reset — it
/// is only held inside an `.await`-free critical window and is always released
/// by dropping a guard. Gated on `target_os`, not `test`: the firmware crate
/// compiles this crate as a dependency and its tests need the same reset.
#[cfg(not(target_os = "none"))]
#[doc(hidden)]
pub fn reset_for_test() {
    *UART_HW.lock() = UartDriver::default_const();
    UART_SENT_DEDUP.lock().clear();
    UART_SENDER_STARTED.store(false, Ordering::Relaxed);
    crate::mesh::observations::reset_for_test();
    UART_LAST_ACK.store(0, Ordering::Relaxed);
    UART_RX_DROPPED.store(0, Ordering::Relaxed);
    UART_TX_RETRIES.store(0, Ordering::Relaxed);
    UART_TX_DROPPED.store(0, Ordering::Relaxed);
    UART_LATE_ACKS.store(0, Ordering::Relaxed);
    UART_PENDING_COUNTER.store(0, Ordering::Relaxed);
    UART_AWAITING_ACK.store(false, Ordering::Relaxed);
    UART_DROP_LOG_PENDING.store(false, Ordering::Relaxed);
    UART_ACK_COUNTER.store(0, Ordering::Relaxed);
    UART_STARTED_SIGNAL.reset();
    UART_ACK_SIGNAL.reset();
    UART_TX_DONE.reset();
    while UART_RX_CHANNEL.try_receive().is_ok() {}
}

#[cfg(test)]
#[coverage(off)]
mod tests;
