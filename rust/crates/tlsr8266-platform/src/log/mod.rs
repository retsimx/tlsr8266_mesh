//! # UART Log Sink
//!
//! The `uprintln!` logging sink for the TLSR8266 mesh lighting firmware.
//!
//! ## Where the bytes go
//!
//! Formatting a log line is reached from the panic handler, so this module sits
//! next to the transport it writes through: the async sink queues each chunk
//! with [`crate::uart::send_message`], and the panic path writes the DMA buffer
//! directly through [`crate::uart::send_sync_panic`], which the crate's panic
//! handler (`crate::panic`) passes to `send_blocking_with` as its explicit sink.
//! Naming only `crate::` siblings — never `tlsr8266_pac` or `tlsr8266_radio` —
//! keeps this module below the transport in the layering graph. There is no
//! registration seam: a queued frame that cannot fit the transmit channel is
//! dropped and counted there.
//!
//! ## Key Responsibilities:
//! - `UartStream<const N: usize>`: a fixed-capacity byte sink implementing
//!   `core::fmt::Write`
//! - Chunked framing into 44-byte built-in-UART packets (`build_uart_frame`)
//! - The async (`send_async`) and direct panic-path (`send_blocking_with`) send
//!   sinks, each with one RTT mirror
//! - `uprintln!`, `print_to_uart` and `get_uart_stream`

use core::cmp::min;
use core::fmt::{self, Write};
use core::slice;

use mesh_protocol::uart::{
    UartData, UartMsg, UART_DATA_LEN, UART_PAYLOAD_MAX_SIZE, UART_PAYLOAD_OFFSET,
};

// Define a function to get a new UartStream rather than using a static mutable
#[inline]
pub fn get_uart_stream() -> UartStream<128> {
    UartStream::new()
}

// Helper function to print and send data to the uart
#[inline]
pub fn print_to_uart<F>(f: F)
where
    F: FnOnce(&mut UartStream<128>) -> fmt::Result,
{
    critical_section::with(|_| {
        let mut stream = get_uart_stream();
        let _ = f(&mut stream);
        stream.send_async(false);
    });
}

/// Format one line and queue it to the UART host (and RTT with `rtt`).
///
/// # Contract
///
/// - **Owner**: platform log sink; any crate may call it.
/// - **Context**: task or main task; product interrupt callbacks must not log.
/// - **Blocking**: never waits for the UART; formats and queues with interrupts masked.
/// - **Allocation**: a 128-byte stack buffer, copied into 39-byte frames on the shared 12-slot
///   UART TX channel (and the RTT ring with `rtt`).
/// - **Errors**: none returned: text past 128 bytes is lost and a full channel drops frames
///   (counted).
/// - **Mutates**: the UART TX channel only.
#[macro_export]
macro_rules! uprintln {
    ( $($arg:tt)* ) => {
        {
            use core::fmt::Write;
            use $crate::log::print_to_uart;

            print_to_uart(|stream| {
                core::writeln!(stream, $($arg)*)
            });
        }
    };
}

/// A byte stream to the host (e.g., host's stdout or stderr).
///
/// The fields are private: `length` is the invariant `as_bytes` relies on, and
/// only [`UartStream::write_all`] may advance it.
#[derive(Clone, Copy)]
pub struct UartStream<const N: usize> {
    length: usize,
    out_buffer: [u8; N],
}

/// Builds one chunked UART frame from the head of `buffer`.
///
/// Deliberately uses raw pointer copies: a bounds check here would put
/// `panic_fmt` on the panic handler's call graph (the same reason `as_bytes`
/// uses `from_raw_parts`), and the static stack gate rejects the resulting
/// cycle. `copy_from_slice` is not usable for the same reason: its length
/// mismatch check carries a panic edge.
#[inline]
fn build_uart_frame(buffer: &[u8], is_panic: bool) -> UartData {
    // Use the correct payload size to avoid overwriting CRC
    let len = min(UART_PAYLOAD_MAX_SIZE, buffer.len());

    let mut msg = UartData {
        len: UART_DATA_LEN as u32,
        data: [0; UART_DATA_LEN],
    };

    msg.data[2] = if is_panic {
        UartMsg::PanicMessage
    } else {
        UartMsg::PrintMessage
    } as u8;

    // SAFETY: (5) panic/RTT call graph. `len <= UART_PAYLOAD_MAX_SIZE` so
    // `3..3 + len` is inside the 44-byte `data` array, and `len <= buffer.len()`
    // so the source range is in bounds. `copy_nonoverlapping` cannot panic.
    unsafe {
        core::ptr::copy_nonoverlapping(
            buffer.as_ptr(),
            msg.data.as_mut_ptr().add(UART_PAYLOAD_OFFSET),
            len,
        );
    }

    msg
}

impl<const N: usize> UartStream<N> {
    pub const fn new() -> UartStream<N> {
        UartStream::<N> {
            length: 0,
            out_buffer: [0; N],
        }
    }

    /// Appends `buffer` to the stream.
    ///
    /// Returns `Err(())` when the bytes would not fit. Deliberately avoids slice
    /// indexing and `copy_from_slice`: their bounds/length checks put
    /// `slice_end_index_len_fail` / `panic_fmt` on the panic handler's call graph,
    /// which the static stack gate rejects.
    #[allow(clippy::result_unit_err)]
    pub fn write_all(&mut self, buffer: &[u8]) -> Result<(), ()> {
        let remaining = self.out_buffer.len().saturating_sub(self.length);
        if buffer.len() > remaining {
            return Err(());
        }
        // SAFETY: (5) panic/RTT call graph. `self.length <= out_buffer.len()`
        // (invariant maintained by this function) and `buffer.len() <= remaining`,
        // so both ranges are in bounds.
        unsafe {
            core::ptr::copy_nonoverlapping(
                buffer.as_ptr(),
                self.out_buffer.as_mut_ptr().add(self.length),
                buffer.len(),
            );
        }
        self.length += buffer.len();
        Ok(())
    }

    /// The bytes written so far.
    ///
    /// Uses `from_raw_parts` (as the send sinks already do) because an upstream
    /// bounds check would put `slice_end_index_len_fail` on the panic handler's
    /// call graph, which the static stack gate rejects.
    pub fn as_bytes(&self) -> &[u8] {
        // SAFETY: (5) panic/RTT call graph. `self.length` only advances in `write_all`
        // after the fit check, so `length <= N`; a checked `&out_buffer[..length]`
        // would put `slice_end_index_len_fail` on the panic handler's call graph, which
        // the static stack gate rejects.
        unsafe { slice::from_raw_parts(self.out_buffer.as_ptr(), self.length) }
    }

    /// Queues the stream on the platform UART transmit channel, one chunk at a
    /// time.
    ///
    /// Every log line is mirrored into the SWire ring exactly once, up front.
    /// A chunk the bounded channel cannot take is dropped and counted by the
    /// transport, exactly like every other producer; logging has no fallback
    /// path and must never be called from the panic handler.
    pub fn send_async(&self, is_panic: bool) {
        let mut buffer = self.as_bytes();

        #[cfg(feature = "rtt")]
        crate::diagnostics::rtt::rtt_write_bytes(buffer);

        while !buffer.is_empty() {
            let len = min(UART_PAYLOAD_MAX_SIZE, buffer.len());

            let _ = crate::uart::send_message(&build_uart_frame(buffer, is_panic));

            // SAFETY: (5) panic/RTT call graph. `len == min(UART_PAYLOAD_MAX_SIZE,
            // buffer.len())`, so `add(len)` stays inside `buffer` and the remaining length
            // is in bounds; checked slicing would add a panic edge the stack gate rejects.
            buffer = unsafe { slice::from_raw_parts(buffer.as_ptr().add(len), buffer.len() - len) };
        }
    }

    /// Hands the stream to `sink` directly, one chunk at a time, after one RTT
    /// mirror.
    ///
    /// This is the panic handler's path: `crate::panic` passes
    /// `crate::uart::send_sync_panic` by name, so the call is a direct edge on
    /// the panic call graph (the static stack gate and
    /// `sdk/stack_analysis.py` both rely on it) rather than the async
    /// transmit channel. `sink` is called on a monomorphised generic, so
    /// nothing is lost to a dynamic dispatch.
    ///
    /// The mirror happens exactly once, here: the caller must not mirror the
    /// same bytes again.
    // Only the target panic handler and the unit tests drive this (the host
    // library build has no panic handler), so it is gated the same way the
    // `diagnostics` panic-record writers are.
    #[cfg(any(target_os = "none", test))]
    pub fn send_blocking_with<F: Fn(&UartData)>(&self, is_panic: bool, sink: F) {
        let mut buffer = self.as_bytes();

        // Panic text is mirrored too, so it is readable in the ring before the
        // panic sector is written and the device reboots.
        #[cfg(feature = "rtt")]
        crate::diagnostics::rtt::rtt_write_bytes(buffer);

        while !buffer.is_empty() {
            let len = min(UART_PAYLOAD_MAX_SIZE, buffer.len());

            sink(&build_uart_frame(buffer, is_panic));

            // SAFETY: (5) panic/RTT call graph. As in `send_async`: `len` is
            // `min(UART_PAYLOAD_MAX_SIZE, buffer.len())`, so the advanced pointer and the
            // remaining length both stay inside the same slice.
            buffer = unsafe { slice::from_raw_parts(buffer.as_ptr().add(len), buffer.len() - len) };
        }
    }
}

impl<const N: usize> Default for UartStream<N> {
    fn default() -> Self {
        Self::new()
    }
}

impl<const N: usize> Write for UartStream<N> {
    fn write_str(&mut self, s: &str) -> fmt::Result {
        self.write_all(s.as_bytes()).map_err(|_| fmt::Error)
    }
}

#[cfg(test)]
#[coverage(off)]
mod tests {
    use super::*;
    use crate::uart::queues::TX_CHANNEL;
    use crate::uart::reset_for_test;
    use core::sync::atomic::{AtomicU32, Ordering};
    use std::sync::{Mutex as StdMutex, MutexGuard};

    /// The 44-byte frame `build_uart_frame` must produce for `payload`.
    ///
    /// Built independently of `build_uart_frame` so the assertions pin the wire
    /// layout (command byte at 2, payload from 3, declared length) rather than
    /// restating the production code.
    fn expected_frame(payload: &[u8], cmd: UartMsg) -> UartData {
        let mut data = [0u8; UART_DATA_LEN];
        data[2] = cmd as u8;
        data[3..3 + payload.len()].copy_from_slice(payload);

        UartData {
            len: UART_DATA_LEN as u32,
            data,
        }
    }

    /// Frames handed to the direct sink (`send_blocking_with`'s argument).
    static RECORDED_DIRECT: StdMutex<Vec<UartData>> = StdMutex::new(Vec::new());

    fn record_direct(msg: &UartData) {
        recorded(&RECORDED_DIRECT).push(*msg);
    }

    fn recorded(sink: &'static StdMutex<Vec<UartData>>) -> MutexGuard<'static, Vec<UartData>> {
        sink.lock().unwrap_or_else(|e| e.into_inner())
    }

    fn direct_frames() -> Vec<UartData> {
        recorded(&RECORDED_DIRECT).clone()
    }

    /// Calls made to the direct sink in the `send_blocking_with` test.
    static DIRECT_SINK_CALLS: AtomicU32 = AtomicU32::new(0);

    fn counting_sink(_msg: &UartData) {
        DIRECT_SINK_CALLS.fetch_add(1, Ordering::Relaxed);
    }

    /// A single-chunk line must reach the sink exactly once, framed as a print
    /// message, and must never reach the async transmit channel.
    #[test]
    fn test_send_blocking_with_single_chunk_frame() {
        reset_for_test();
        recorded(&RECORDED_DIRECT).clear();

        let mut stream = UartStream::<128>::new();
        let test_data = b"Hello UART";
        assert_eq!(stream.write_all(test_data), Ok(()));

        // The direct sink is the panic path's; is_panic = false frames a print.
        stream.send_blocking_with(false, record_direct);

        assert_eq!(
            direct_frames(),
            vec![expected_frame(test_data, UartMsg::PrintMessage)],
            "the exact frame must reach the sink, exactly once"
        );
        assert!(
            TX_CHANNEL.try_receive().is_err(),
            "a direct send must never reach the async sink"
        );
    }

    #[test]
    fn test_send_blocking_with_panic_mode() {
        reset_for_test();
        recorded(&RECORDED_DIRECT).clear();

        let mut stream = UartStream::<128>::new();
        let test_data = b"Panic message!";
        assert_eq!(stream.write_all(test_data), Ok(()));

        // is_panic = true flags the frame as a panic message.
        stream.send_blocking_with(true, record_direct);

        assert_eq!(
            direct_frames(),
            vec![expected_frame(test_data, UartMsg::PanicMessage)],
            "the exact frame must reach the sink, exactly once"
        );
        assert!(TX_CHANNEL.try_receive().is_err());
    }

    #[test]
    fn test_default_stream_is_empty() {
        assert_eq!(UartStream::<128>::default().as_bytes(), b"");
    }

    #[test]
    fn test_uart_stream_send_async_routes_through_queue() {
        reset_for_test();

        let mut stream = UartStream::<128>::new();
        let test_data = b"Hello async";
        assert_eq!(stream.write_all(test_data), Ok(()));

        // The async sink names the platform transport directly; the driver is
        // never touched from this module.
        stream.send_async(false);

        let queued = TX_CHANNEL.try_receive().expect("one frame queued");
        assert_eq!(queued, expected_frame(test_data, UartMsg::PrintMessage));
        assert!(
            TX_CHANNEL.try_receive().is_err(),
            "one chunk means exactly one frame"
        );
    }

    /// `send_blocking_with` must hand every chunk to the sink it was given and
    /// mirror the whole line into the ring exactly once: it never queues on the
    /// async transport, so a 100-byte line produces three direct calls, not six.
    #[test]
    fn test_send_blocking_with_hands_each_chunk_to_the_given_sink_once() {
        reset_for_test();
        recorded(&RECORDED_DIRECT).clear();
        DIRECT_SINK_CALLS.store(0, Ordering::Relaxed);

        let mut stream = UartStream::<128>::new();
        // 44-byte payload chunks: 44 + 44 + 12.
        let test_data = [b'x'; 100];
        assert_eq!(stream.write_all(&test_data), Ok(()));

        stream.send_blocking_with(true, counting_sink);

        assert_eq!(
            DIRECT_SINK_CALLS.load(Ordering::Relaxed),
            3,
            "one call per chunk, and the mirror path adds none"
        );
        assert!(
            direct_frames().is_empty() && TX_CHANNEL.try_receive().is_err(),
            "a direct send must not reach the recording or the async transport"
        );
    }

    #[test]
    fn test_write_all_overflow_rejected() {
        let mut stream = UartStream::<4>::new();
        stream.write_all(b"abc").unwrap();
        let length_before = stream.length;

        // 2 more bytes would need 5 of 4 slots: rejected, not truncated.
        assert_eq!(stream.write_all(b"de"), Err(()));

        // Nothing was appended: length and the already-written bytes are intact.
        assert_eq!(stream.length, length_before);
        assert_eq!(stream.as_bytes(), b"abc");
        assert_eq!(&stream.out_buffer[..], &[b'a', b'b', b'c', 0]);
    }

    #[test]
    fn test_write_all_exact_capacity() {
        let mut stream = UartStream::<4>::new();
        let test_data = b"abcd";

        assert_eq!(stream.write_all(test_data), Ok(()));

        assert_eq!(stream.length, 4);
        assert_eq!(stream.as_bytes(), test_data);
    }
}
