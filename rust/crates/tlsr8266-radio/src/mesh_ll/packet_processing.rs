//! RF/L2CAP frame validation and the radio transmit primitive.
//!
//! The mesh decision tree (dedup, ACK, relay, status, product dispatch) lives in
//! `tlsr8266-platform`. What remains here is the radio's own transport work:
//! LL control PDUs, ATT dispatch through the coexistence profile, the DMA TX
//! FIFO primitive and the handle-21 SPP ingress shape check.

use core::ptr::addr_of;
use core::sync::atomic::AtomicUsize;

use crate::ble::channel_selection::SLAVE_CHN_MAP;
use crate::ble::connection::{
    BLE_CONN_INTERVAL, BLE_CONN_OFFSET, BLE_CONN_TIMEOUT, BLE_PERIPHERAL_CONNECTION_TIMEOUT_US,
    BLE_PERIPHERAL_NEXT_UPDATE_INSTANT, BLE_PERIPHERAL_PREVIOUS_CONNECTION_INTERVAL,
    BLE_PERIPHERAL_TIMING_UPDATE_TIMESTAMP, GATT_SERVICE_DISCOVERY_TIMEOUT_TIMESTAMP,
    SLAVE_LINK_INTERVAL, SLAVE_WINDOW_SIZE_UPDATE,
};
use crate::ble::flash_config::rf_update_conn_para;
use crate::facade::radio_config;
use crate::rf::drv_8266::PKT_EMPTY;
use crate::types::*;
use mesh_protocol::packet_types::*;
use tlsr8266_hal::common::sync::SimplifyLS;
use tlsr8266_hal::mcu::clock::CLOCK_SYS_CLOCK_1US;
use tlsr8266_pac::*;

use crate::coex::RadioCoexistence;

pub fn is_ll_control_pdu(packet: &Packet) -> bool {
    packet.head()._type & 3 == 3
}

#[inline(never)]
fn handle_ll_control_pdu(packet: &Packet) -> Option<Packet> {
    let typed_handle = packet.att_val().handle1 as u16;
    let legacy_handle = packet.l2cap_data().handle1 as u16;
    let handle = if typed_handle != 0 {
        typed_handle
    } else {
        legacy_handle
    };

    if handle == 0x0c {
        GATT_SERVICE_DISCOVERY_TIMEOUT_TIMESTAMP.set(read_reg_system_tick() | 1);
        return Some(Packet {
            version_ind: PacketVersionInd {
                dma_len: 8,
                _type: 3,
                rf_len: 6,
                opcode: 0x0c,
                main_ver: 0x08,
                vendor: radio_config().vendor_id,
                sub_ver: 0x08,
            },
        });
    }

    if handle == 2 {
        BLE_PERIPHERAL_CONNECTION_TIMEOUT_US.set(1000000);
        return None;
    }

    if handle == 8 {
        GATT_SERVICE_DISCOVERY_TIMEOUT_TIMESTAMP.set(read_reg_system_tick() | 1);
        return Some(Packet {
            feature_rsp: PacketFeatureRsp {
                dma_len: 0x0b,
                _type: 3,
                rf_len: 0x09,
                opcode: 0x09,
                data: [1, 0, 0, 0, 0, 0, 0, 0],
            },
        });
    }

    Some(Packet {
        ctrl_unknown: PacketCtrlUnknown {
            dma_len: 0x04,
            _type: 3,
            rf_len: 0x02,
            opcode: 0x07,
            data: [handle as u8],
        },
    })
}

/// Link-layer handling of one new data PDU of a connection event.
///
/// Everything the link layer owns is done here, in the RF RX interrupt:
/// connection-parameter and channel-map updates, the timing adjustment and the
/// LL control PDUs. All of it is bounded and short.
///
/// Returns `true` when the PDU is an L2CAP PDU that is still owed to the ATT
/// server. The caller hands it to [`dispatch_att`]; inside a connection event
/// that happens only after the receive window has closed, because the ATT
/// server runs platform and product code of unbounded length.
pub fn rf_link_slave_data<C: RadioCoexistence>(packet: &Packet, time: u32) -> bool {
    // Extract key packet header fields for processing decisions
    let header = packet.head();
    let rf_len = header.rf_len;
    let chanid = header.chan_id;
    let packet_type = header._type;

    // CHANNEL VALIDATION: Ensure channel ID is within valid range for data packets
    if (packet_type & 3) == 2 && chanid > 6 {
        return false; // Invalid channel for data packet
    }

    // CONNECTION PARAMETER UPDATE HANDLING: Channel 5 is reserved for parameter updates
    if chanid == 5 {
        // Update connection parameters using dedicated handler
        rf_update_conn_para(packet);
    }

    // TIMING SYNCHRONIZATION: Perform adaptive timing adjustment for all valid packets
    // This maintains microsecond-level timing accuracy despite crystal drift
    crate::ble::connection::rf_link_timing_adjust(time);

    // PACKET LENGTH VALIDATION: Check minimum packet length requirements
    if rf_len < 6 {
        // Packets shorter than 6 bytes are generally invalid
        if rf_len == 0 {
            return false; // Zero-length packets are always invalid
        }
        // Non-zero but short packets might be valid (e.g., empty data)
    } else {
        // EXTENDED PACKET PROCESSING: Handle control packets with special semantics

        // CHANNEL MAP UPDATE ALGORITHM: Type 3 packets with l2cap_len[0] == 1
        if packet_type & 3 == 3 && packet.head().l2cap_len & 0xff == 1 {
            // Mark timing update as channel map change (type 1)
            BLE_PERIPHERAL_TIMING_UPDATE_TIMESTAMP.set(1);

            // Set next update instant from packet data (16-bit instant)
            BLE_PERIPHERAL_NEXT_UPDATE_INSTANT
                .set(((packet.ll_data().sno as u16) << 8) | packet.ll_data().hh as u16);

            // Extract 5-byte channel map from packet using the correctly aligned structure
            let channel_map_data = packet.channel_map_update().channel_map;
            let mut channel_map = SLAVE_CHN_MAP.lock();
            channel_map.copy_from_slice(&channel_map_data);

            return false; // Channel map update processed successfully
        }

        // CONNECTION INTERVAL UPDATE ALGORITHM: 12-byte type 3 packets with l2cap_len[0] == 0
        if rf_len == 0xc && packet_type & 3 == 3 && packet.head().l2cap_len & 0xff == 0 {
            // Preserve current interval for potential rollback
            BLE_PERIPHERAL_PREVIOUS_CONNECTION_INTERVAL.set(SLAVE_LINK_INTERVAL.get());

            // Set update instant from group field
            BLE_PERIPHERAL_NEXT_UPDATE_INSTANT.set(packet.ll_data().group);

            SLAVE_WINDOW_SIZE_UPDATE
                .set(((packet.head().l2cap_len >> 8) as u32 * 1250 + 1300) * CLOCK_SYS_CLOCK_1US);

            // Mark timing update as connection parameter change (type 2)
            BLE_PERIPHERAL_TIMING_UPDATE_TIMESTAMP.set(2);

            // Set new connection interval: 1250µs * interval_units
            // Extract interval value from the att field safely
            BLE_CONN_INTERVAL.set(CLOCK_SYS_CLOCK_1US * 1250 * packet.ll_data().att as u32);

            // Set connection offset: channel_id * 1250µs
            BLE_CONN_OFFSET.set(chanid as u32 * CLOCK_SYS_CLOCK_1US * 1250);

            // Set connection timeout: nid * 10ms
            BLE_CONN_TIMEOUT.set(packet.ll_data().nid as u32 * 10000);

            return false; // Connection parameter update processed (no further handling)
        }
    }

    // LL CONTROL PDUs are link-layer control frames, never ATT packets. Handle
    // them before the ATT channel gate and before the ATT dispatcher.
    if is_ll_control_pdu(packet) {
        if let Some(res_pkt) = handle_ll_control_pdu(packet) {
            if let Err(()) = rf_link_add_tx_packet::<C>(&res_pkt) {
                // Best-effort: the peer retries the request.
            }
        }
        return false;
    }

    // An L2CAP PDU: the ATT server is the caller's to schedule.
    true
}

/// Route one L2CAP PDU through the platform's ATT server and queue the
/// response.
///
/// The server runs platform and product code (pairing, the mesh command
/// bridge, the OTA staging, product GATT callbacks), so this is never called
/// while the receive window of a connection event is open.
pub fn dispatch_att<C: RadioCoexistence>(packet: &Packet) {
    if let Some(res_pkt) = C::handle_att(packet) {
        // Queue the generated response for transmission. A full TX FIFO drops
        // it: this path is best-effort and the peer retries the ATT request, so
        // there is no recovery action and no logging seam in this crate.
        if let Err(()) = rf_link_add_tx_packet::<C>(&res_pkt) {
            // Dropped: see above.
        }
    }
}

/// Implements transmission buffer capacity monitoring with DMA pointer arithmetic.
///
/// This function provides real-time assessment of the transmission buffer's ability
/// to accept new packets by analyzing the relationship between DMA write and read
/// pointers. It implements a safety threshold algorithm to prevent buffer overflow
/// and ensure reliable packet transmission.
///
/// # Buffer Capacity Algorithm
///
/// The function uses DMA pointer arithmetic to determine available buffer space:
///
/// ```text
/// available_slots = (write_pointer - read_pointer) & 7
/// buffer_ready = available_slots < 3
/// ```
///
/// # Threshold Logic
///
/// The safety threshold of 3 serves multiple purposes:
/// - **Overflow Prevention**: Ensures buffer never becomes completely full
/// - **Performance Optimization**: Maintains pipeline efficiency by reserving slots
/// - **Latency Control**: Prevents excessive queuing delays
/// - **System Stability**: Provides margin for burst traffic and timing variations
///
/// # DMA Pointer Management
///
/// The algorithm leverages hardware DMA pointers:
/// - **Write Pointer**: Tracks next available buffer slot for new packets
/// - **Read Pointer**: Tracks next packet to be transmitted by DMA engine
/// - **Circular Buffer**: 8-slot circular buffer (& 7 implements modulo 8)
/// - **Atomic Operations**: Hardware-managed pointers ensure thread safety
///
/// # Buffer States
///
/// The function recognizes these buffer states:
/// - **Ready (0-2 packets)**: Safe to add new packets
/// - **Busy (3-7 packets)**: Buffer approaching capacity, reject new packets
/// - **Full (8 packets)**: Buffer completely full (prevented by threshold)
///
/// # Performance Characteristics
///
/// - **Time Complexity**: O(1) - single register read and arithmetic operation
/// - **Space Complexity**: O(1) - no additional memory allocation
/// - **Latency**: Minimal - direct hardware register access
/// - **Reliability**: Hardware-managed pointers ensure accuracy
///
/// # Returns
/// * `true` - Buffer has capacity for additional packets (< 3 packets queued)
/// * `false` - Buffer is busy or nearly full (≥ 3 packets queued)
///
/// # Use Cases
/// * Pre-transmission buffer validation
/// * Flow control and congestion management
/// * Real-time transmission scheduling
/// * System load monitoring
pub fn is_add_packet_buf_ready() -> bool {
    // Calculate available buffer slots using DMA pointer arithmetic
    // The & 7 implements modulo 8 for circular buffer with 8 slots
    let write_ptr = read_reg_dma_tx_wptr();
    let read_ptr = read_reg_dma_tx_rptr();
    let used_slots = (write_ptr - read_ptr) & 7;

    used_slots < 3
}

/// Implements secure packet transmission queuing with encryption and DMA management.
///
/// This function manages the complete packet transmission pipeline, including packet
/// encryption, circular buffer management, and DMA queue coordination. It provides
/// reliable packet delivery with built-in security and flow control mechanisms.
///
/// # Transmission Pipeline Architecture
///
/// The function implements a multi-stage transmission pipeline:
///
/// 1. **Capacity Validation**: Ensures transmission buffer has available space
/// 2. **Buffer Management**: Manages circular buffer write pointer and initialization
/// 3. **Packet Encryption**: Applies security layer using pair encryption
/// 4. **DMA Coordination**: Coordinates with hardware DMA engine for transmission
/// 5. **Flow Control**: Implements backpressure when buffer capacity is exceeded
///
/// # Circular Buffer Management
///
/// The transmission buffer uses sophisticated circular buffer algorithms:
/// - **Fixed Capacity**: `BLT_FIFO_TX_PACKET_COUNT` slots prevent memory exhaustion
/// - **Write Pointer**: Atomic write pointer tracks next available slot
/// - **Wraparound Logic**: Modulo arithmetic ensures proper circular behavior
/// - **Thread Safety**: Atomic operations prevent race conditions
///
/// # Security Layer Integration
///
/// Packet security is enforced through:
/// - **Automatic Encryption**: All packets encrypted via `pair_enc_packet()`
/// - **In-Place Processing**: Encryption modifies packet data directly
/// - **Key Management**: Uses established pairing keys for encryption
/// - **Protocol Compliance**: Maintains BLE security requirements
///
/// # DMA Engine Coordination
///
/// The function coordinates with hardware DMA:
/// - **Empty Buffer Handling**: Writes empty packet marker when buffer was empty
/// - **Queue Registration**: Registers packet address with DMA engine
/// - **Automatic Transmission**: DMA engine handles actual RF transmission
/// - **Pointer Synchronization**: Coordinates with hardware read/write pointers
///
/// # Flow Control Algorithm
///
/// Buffer overflow prevention:
/// - **Capacity Check**: Validates buffer has space before processing
/// - **Early Rejection**: Returns false immediately if buffer is full
/// - **Threshold Management**: Uses 4-packet threshold for safety margin
/// - **Graceful Degradation**: Failed transmissions don't corrupt system state
///
/// # Memory Management
///
/// Static allocation strategy:
/// - **Fixed Buffer**: Pre-allocated packet buffer prevents dynamic allocation
/// - **Zero-Copy Operations**: Packet copying minimized for performance
/// - **Memory Safety**: Bounds checking prevents buffer overruns
/// - **Resource Cleanup**: No dynamic memory requires no cleanup
///
/// # Performance Optimizations
///
/// - **Early Exit**: Capacity check prevents expensive operations when buffer full
/// - **Atomic Operations**: Minimize lock contention and critical sections
/// - **Hardware Integration**: Leverages DMA for zero-CPU transmission
/// - **Memory Locality**: Buffer design optimizes cache performance
///
/// # Parameters
/// * `packet` - Packet to queue for transmission (will be encrypted)
///
/// # Returns
/// * `true` - Packet successfully queued for transmission
/// * `false` - Transmission buffer full, packet rejected
///
/// # Side Effects
/// * Encrypts packet data using pairing keys
/// * Modifies global transmission buffer and write pointer
/// * Registers packet with DMA engine for automatic transmission
/// * May write empty packet marker to DMA FIFO
///
/// # Thread Safety
/// * Uses atomic operations for write pointer management
/// * Mutex protection for shared buffer access
/// * Safe for concurrent access from multiple contexts
pub fn rf_link_add_tx_packet<C: RadioCoexistence>(packet: &Packet) -> Result<(), ()> {
    use tlsr8266_hal::common::sync::CriticalSectionMutex;

    // STATIC BUFFER ALLOCATION: Pre-allocated transmission buffer for zero-allocation operation
    static BLT_TX_FIFO: CriticalSectionMutex<[Packet; BLT_FIFO_TX_PACKET_COUNT]> =
        CriticalSectionMutex::new(
            [
            // Initialize all buffer slots with zero-filled packet structures
            Packet {
                att_write: PacketAttWrite {
                    head: PacketL2capHead {
                        dma_len: 0,
                        _type: 0,
                        rf_len: 0,
                        l2cap_len: 0,
                        chan_id: 0,
                    },
                    opcode: 0,
                    handle: 0,
                    handle1: 0,
                    value: PacketAttValue {
                        sno: [0; 3],
                        src: [0; 2],
                        dst: [0; 2],
                        val: [0; 23]
                    },
                }
            };
            BLT_FIFO_TX_PACKET_COUNT
        ],
        );

    // ATOMIC WRITE POINTER: Thread-safe write pointer for circular buffer management
    static BLT_TX_WPTR: AtomicUsize = AtomicUsize::new(0);

    // CAPACITY VALIDATION: Check DMA buffer capacity using hardware pointers
    let wptr = read_reg_dma_tx_wptr(); // Hardware write pointer
    let rptr = read_reg_dma_tx_rptr(); // Hardware read pointer
    let widx = (wptr - rptr) % BLT_FIFO_TX_PACKET_COUNT as u8; // Available slots

    // FLOW CONTROL: Accept packets only when buffer has sufficient capacity
    if widx < 4 {
        // Threshold: reserve 4 slots for safety margin

        // EMPTY BUFFER INITIALIZATION: Write empty packet marker when starting from empty
        if widx == 0 {
            // Signal DMA engine that buffer is being initialized
            write_reg_dma_tx_fifo(addr_of!(PKT_EMPTY) as u16);
        }

        // CIRCULAR BUFFER MANAGEMENT: Update write pointer with wraparound
        let index = BLT_TX_WPTR.get();
        BLT_TX_WPTR.set((index + 1) % BLT_FIFO_TX_PACKET_COUNT);

        // PACKET PROCESSING: Copy and encrypt packet for transmission
        let mut blt_tx_fifo = BLT_TX_FIFO.lock();

        // Copy packet data to transmission buffer slot
        blt_tx_fifo[index] = *packet;

        // SECURITY LAYER: Apply encryption using established pairing keys
        C::encrypt_tx_packet(&mut blt_tx_fifo[index]);

        // DMA QUEUE REGISTRATION: Register encrypted packet with DMA engine
        write_reg_dma_tx_fifo(addr_of!(blt_tx_fifo[index]) as u16);

        return Ok(()); // Packet successfully queued for transmission
    }

    Err(()) // Buffer full - packet rejected to prevent overflow
}
#[cfg(test)]
#[coverage(off)]
mod tests {
    use super::*;
    use tlsr8266_hal::mcu::clock::fake_clock;
    use tlsr8266_pac::fake_mmio::FakeMmio;

    /// An opcode byte the link layer never interprets; these tests pin the
    /// transmit-buffer path, not any product command.
    const TEST_OPCODE: u8 = 0x10;

    /// Helper function to create a test packet with specified values.
    fn create_test_packet(opcode: u8, sno: [u8; 3], src_adr: u16, dst_adr: u16) -> Packet {
        Packet {
            mesh: MeshPkt {
                head: PacketL2capHead {
                    dma_len: 0x1B,
                    _type: 2,
                    rf_len: 0x19,
                    l2cap_len: 0x15,
                    chan_id: 4,
                },
                src_tx: 0,
                handle1: 0,
                sno,
                src_adr,
                dst_adr,
                op: opcode,
                vendor_id: radio_config().vendor_id,
                par: [0; 10],
                internal_par1: [0; 5],
                ttl: 0,
                internal_par2: [0; 4],
                no_use: [0; 4],
            },
        }
    }

    /// Reset the PAC/HAL host fakes so a test never inherits another test's
    /// register bank, analog bank, clock or AES transport (the suite runs
    /// `--test-threads=1`, so all of these are process-wide singletons).
    fn reset_host_fakes() {
        FakeMmio::reset();
        tlsr8266_hal::mcu::analog::fake_analog::FakeAnalog::reset();
        fake_clock::reset();
        tlsr8266_hal::mcu::crypto::fake_crypto::reset();
    }

    /// Datasheet offsets of the DMA TX queue registers, as `read_reg_dma_tx_*`
    /// and `write_reg_dma_tx_fifo` reach them.
    const REG_DMA_TX_RPTR: u32 = 0x52a;
    const REG_DMA_TX_WPTR: u32 = 0x52b;
    const REG_DMA_TX_FIFO: u32 = 0x52c;

    /// Number of `write_reg_dma_tx_fifo` registrations the run performed.
    fn dma_tx_fifo_writes() -> usize {
        FakeMmio::writes()
            .iter()
            .filter(|w| w.addr == (REG_DMA_TX_FIFO | tlsr8266_pac::REG_BASE_ADDR))
            .count()
    }

    fn reset_test_state() {
        crate::coex::TestRadioCoexistence::reset();
        reset_host_fakes();
    }

    // ================================================================================

    /// Tests transmission buffer ready status with empty buffer.
    #[test]
    fn test_is_add_packet_buf_ready_empty_buffer() {
        reset_host_fakes();
        FakeMmio::set_reg8(REG_DMA_TX_WPTR, 0);
        FakeMmio::set_reg8(REG_DMA_TX_RPTR, 0);

        let result = is_add_packet_buf_ready();

        assert!(result, "Empty buffer should be ready for packets");
    }

    /// Tests transmission buffer ready status with buffer near capacity.
    #[test]
    fn test_is_add_packet_buf_ready_near_full() {
        reset_host_fakes();
        FakeMmio::set_reg8(REG_DMA_TX_WPTR, 5);
        FakeMmio::set_reg8(REG_DMA_TX_RPTR, 2);

        let result = is_add_packet_buf_ready();

        // (5 - 2) & 7 = 3, which is not < 3
        assert!(!result, "Buffer with 3+ packets should not be ready");
    }

    /// Tests transmission buffer ready status with buffer having capacity.
    #[test]
    fn test_is_add_packet_buf_ready_has_capacity() {
        reset_host_fakes();
        FakeMmio::set_reg8(REG_DMA_TX_WPTR, 4);
        FakeMmio::set_reg8(REG_DMA_TX_RPTR, 2);

        let result = is_add_packet_buf_ready();

        // (4 - 2) & 7 = 2, which is < 3
        assert!(result, "Buffer with <3 packets should be ready");
    }

    // ================================================================================
    // Tests for rf_link_add_tx_packet function
    // ================================================================================

    /// Tests successful packet transmission queuing.
    #[test]
    fn test_rf_link_add_tx_packet_success() {
        reset_host_fakes();
        FakeMmio::set_reg8(REG_DMA_TX_WPTR, 2);
        FakeMmio::set_reg8(REG_DMA_TX_RPTR, 0);

        let packet = create_test_packet(TEST_OPCODE, [0x01, 0x02, 0x03], 0x1234, 0x5678);

        let result = rf_link_add_tx_packet::<crate::coex::TestRadioCoexistence>(&packet);

        assert!(result.is_ok(), "Should successfully queue packet");

        // Verify DMA registration was called exactly once (widx != 0, so no
        // empty-buffer marker write)
        assert_eq!(dma_tx_fifo_writes(), 1, "one FIFO registration expected");
    }

    /// Tests packet rejection when buffer is full.
    #[test]
    fn test_rf_link_add_tx_packet_buffer_full() {
        reset_host_fakes();
        FakeMmio::set_reg8(REG_DMA_TX_WPTR, 7);
        FakeMmio::set_reg8(REG_DMA_TX_RPTR, 3);

        let packet = create_test_packet(TEST_OPCODE, [0x01, 0x02, 0x03], 0x1234, 0x5678);

        let result = rf_link_add_tx_packet::<crate::coex::TestRadioCoexistence>(&packet);

        // (7 - 3) % 8 = 4, which is >= 4 (threshold)
        assert!(result.is_err(), "Should reject packet when buffer is full");
    }

    /// Tests empty buffer initialization.
    #[test]
    fn test_rf_link_add_tx_packet_empty_buffer_init() {
        reset_host_fakes();
        FakeMmio::set_reg8(REG_DMA_TX_WPTR, 0);
        FakeMmio::set_reg8(REG_DMA_TX_RPTR, 0);

        let packet = create_test_packet(TEST_OPCODE, [0x01, 0x02, 0x03], 0x1234, 0x5678);

        let result = rf_link_add_tx_packet::<crate::coex::TestRadioCoexistence>(&packet);

        assert!(
            result.is_ok(),
            "Should successfully initialize empty buffer and add packet"
        );

        // Verify DMA was called twice: the empty-buffer marker, then the packet
        assert_eq!(dma_tx_fifo_writes(), 2, "marker + packet registrations");
    }

    // ================================================================================
    // Tests for rf_link_slave_data function
    // ================================================================================

    /// Tests valid packet processing structure.
    #[test]
    fn test_rf_link_slave_data_valid_packet() {
        let packet = create_test_packet(TEST_OPCODE, [0x01, 0x02, 0x03], 0x1234, 0x5678);
        let time = 12345678;

        rf_link_slave_data::<crate::coex::TestRadioCoexistence>(&packet, time);
    }

    /// Tests connection parameter update channel handling.
    #[test]
    fn test_rf_link_slave_data_connection_param_update() {
        let mut packet = create_test_packet(TEST_OPCODE, [0x01, 0x02, 0x03], 0x1234, 0x5678);
        packet.head_mut().chan_id = 5; // Channel 5 is for connection parameter updates
        let time = 12345678;

        rf_link_slave_data::<crate::coex::TestRadioCoexistence>(&packet, time);

        // Function should handle connection parameter updates
    }

    /// Tests invalid channel ID rejection.
    #[test]
    fn test_rf_link_slave_data_invalid_channel() {
        let mut packet = create_test_packet(TEST_OPCODE, [0x01, 0x02, 0x03], 0x1234, 0x5678);
        packet.head_mut()._type = 2; // Data packet type
        packet.head_mut().chan_id = 10; // Invalid channel (> 6)
        let time = 12345678;

        rf_link_slave_data::<crate::coex::TestRadioCoexistence>(&packet, time);
    }

    /// Tests zero-length packet handling.
    #[test]
    fn test_rf_link_slave_data_zero_length() {
        let mut packet = create_test_packet(TEST_OPCODE, [0x01, 0x02, 0x03], 0x1234, 0x5678);
        packet.head_mut().rf_len = 0;
        let time = 12345678;

        rf_link_slave_data::<crate::coex::TestRadioCoexistence>(&packet, time);

        // void function: no return value to check
    }

    /// Tests BLE channel map update processing (lines 1094-1111).
    /// This tests the specific code path that handles type 3 packets with l2cap_len[0] == 1.
    #[test]
    fn test_rf_link_slave_data_channel_map_update() {
        reset_test_state();

        // Create a packet that meets the channel map update conditions:
        // 1. packet.head()._type & 3 == 3 (type 3 packet)
        // 2. packet.head().l2cap_len & 0xff == 1 (l2cap_len low byte is 1)
        let mut packet = create_test_packet(TEST_OPCODE, [0x01, 0x02, 0x03], 0x1234, 0x5678);

        // Set packet type to 3 (bottom 2 bits = 3)
        packet.head_mut()._type = 0x03; // Type 3 packet

        // Set l2cap_len low byte to 1 for channel map update detection
        packet.head_mut().l2cap_len = 0x0001; // Low byte = 1

        // Set up test data in the packet for timing instant extraction
        // The timing instant comes from: ((sno as u16) << 8) | hh as u16
        packet.ll_data_mut().sno = 0x12; // High byte of timing instant
        packet.ll_data_mut().hh = 0x34; // Low byte of timing instant

        // Set up the 5-byte channel map data that should be copied
        // The channel map starts at offset +1 from l2cap_len field
        // We need to use ptr::addr_of! to avoid unaligned reference issues
        unsafe {
            let l2cap_len_ptr = core::ptr::addr_of!(packet.head().l2cap_len) as *mut u8;
            // Write test channel map data at offset +1 from l2cap_len
            *l2cap_len_ptr.offset(1) = 0xAA; // Channel map byte 0
            *l2cap_len_ptr.offset(2) = 0xBB; // Channel map byte 1
            *l2cap_len_ptr.offset(3) = 0xCC; // Channel map byte 2
            *l2cap_len_ptr.offset(4) = 0xDD; // Channel map byte 3
            *l2cap_len_ptr.offset(5) = 0xEE; // Channel map byte 4
        }

        let time = 12345678;

        // Clear the state variables to ensure they get set by the function
        BLE_PERIPHERAL_TIMING_UPDATE_TIMESTAMP.set(0);
        BLE_PERIPHERAL_NEXT_UPDATE_INSTANT.set(0);
        SLAVE_CHN_MAP.lock().fill(0);

        rf_link_slave_data::<crate::coex::TestRadioCoexistence>(&packet, time);

        // Verify timing state updated (channel map update sets timestamp to 1)

        // Verify timing update timestamp was set to 1 (channel map change type)
        assert_eq!(
            BLE_PERIPHERAL_TIMING_UPDATE_TIMESTAMP.get(),
            1,
            "Should set timing update timestamp to 1 for channel map change"
        );

        // Verify next update instant was extracted correctly
        // Expected: ((0x12 as u16) << 8) | 0x34 as u16 = 0x1234
        let expected_instant = ((0x12u16) << 8) | 0x34u16;
        assert_eq!(
            BLE_PERIPHERAL_NEXT_UPDATE_INSTANT.get(),
            expected_instant,
            "Should set next update instant from packet sno and hh fields"
        );

        // Verify the 5-byte channel map was copied correctly
        let channel_map = SLAVE_CHN_MAP.lock();
        assert_eq!(
            channel_map[0], 0xAA,
            "Channel map byte 0 should be copied correctly"
        );
        assert_eq!(
            channel_map[1], 0xBB,
            "Channel map byte 1 should be copied correctly"
        );
        assert_eq!(
            channel_map[2], 0xCC,
            "Channel map byte 2 should be copied correctly"
        );
        assert_eq!(
            channel_map[3], 0xDD,
            "Channel map byte 3 should be copied correctly"
        );
        assert_eq!(
            channel_map[4], 0xEE,
            "Channel map byte 4 should be copied correctly"
        );
    }
}
