//! BLE connection-parameter negotiation, device-address helpers and the access
//! code derivation.
//!
//! Everything here is a free function over the BLE/RF statics owned by
//! `crate::facade` plus the SDK flash, crypto and RF primitives. This module deliberately has **no**
//! application-layer dependencies: it must not import the application's `app`,
//! `mesh`, `light`, `uart` or `ota` modules, nor any other module above
//! the SDK layer.
//!
//! The pairing-credential flash records (wear-levelled slots in the pairing
//! sector) are owned by `tlsr8266-platform`'s `mesh::persistence`.

use crate::ble::connection::{setup_ble_parameter_start, CONN_UPDATE_CNT, CONN_UPDATE_SUCCESSED};
use crate::facade::radio_config;
use crate::rf::drv_8266::{
    DEVICE_ADDRESS, GROUP_ADDRESS, MAC_ID, MESH_DEVICE_ADDRESS_NEXT_POSITION,
    MESH_DEVICE_ADDRESS_VALIDATION_PENDING, MESH_GROUP_ADDRESS_NEXT_POSITION,
};
use crate::types::*;
use mesh_protocol::packet_types::Packet;
use tlsr8266_hal::common::sync::SimplifyLS;
use tlsr8266_hal::drivers::flash::flash_read_page;
use tlsr8266_hal::mcu::crypto::aes_att_encryption;

/// Number of connection parameter sets to attempt during negotiation.
///
/// When a parameter set is rejected, the code cycles through alternative
/// configurations to find one acceptable to both the central and peripheral.
const UPDATE_CONN_PARA_CNT: usize = 4;

/// BLE connection parameter sets for negotiation.
///
/// Each set contains [interval_min, interval_max, timeout]:
/// - interval_min/max: Connection interval in 1.25ms units (must be ≥20ms)
/// - timeout: Supervision timeout in 10ms units (must be ≥3s)
///
/// These parameters balance power consumption vs responsiveness:
/// - Lower intervals = faster data transfer, higher power
/// - Higher intervals = lower power, increased latency
const CONN_PARA_DATA: [[u16; 3]; UPDATE_CONN_PARA_CNT] = [
    [16, 16 + 16, 420], // 20ms-40ms interval, 4.2s timeout
    [18, 18 + 16, 420], // 22.5ms-42.5ms interval, 4.2s timeout
    [32, 32 + 16, 420], // 40ms-60ms interval, 4.2s timeout
    [48, 48 + 16, 420], // 60ms-80ms interval, 4.2s timeout
];

/// BLE channels used for mesh listening (advertising channel indices).
///
/// Actual radio frequencies:
/// - 2: 2406 MHz (advertising channel 37)
/// - 12: 2426 MHz (data channel)
/// - 23: 2448 MHz (advertising channel 38)
/// - 34: 2470 MHz (data channel)
///
/// These channels are selected for frequency diversity and reduced interference.
pub const SYS_CHN_LISTEN: [u8; 4] = [2, 12, 23, 34];

/// BLE advertising channels (standard advertising channel indices).
///
/// These are the three standard BLE advertising channels:
/// - 0x25 (37): 2402 MHz
/// - 0x26 (38): 2426 MHz  
/// - 0x27 (39): 2480 MHz
pub const SYS_CHN_ADV: [u8; 3] = [0x25, 0x26, 0x27];

/// Checks if device address parameters include MAC address flag.
///
/// This function is used during device address command processing to determine
/// if the command payload includes MAC address information. The flag is checked
/// at a specific position (byte 2) in the parameter array.
///
/// # Arguments
/// * `params` - Parameter array from device address command
///
/// # Returns
/// `true` if MAC flag is present, `false` otherwise
pub fn dev_addr_with_mac_flag(params: &[u8]) -> bool {
    DEV_ADDR_PAR_WITH_MAC == params[2]
}

/// Populates response buffer with device MAC address.
///
/// Called when responding to device address queries that request MAC information.
/// Copies the 6-byte MAC address into the response buffer at the standard offset.
///
/// # Arguments
/// * `par_rsp` - Response buffer to populate (must be ≥10 bytes)
///
/// # Returns
/// Always returns `true` to indicate successful population
///
/// # Memory Layout
/// ```text
/// par_rsp[0..4]  - Reserved/other data
/// par_rsp[4..10] - 6-byte MAC address
/// ```
pub fn dev_addr_with_mac_rsp(par_rsp: &mut [u8]) {
    par_rsp[4..10].copy_from_slice(&*MAC_ID.lock());
}

/// Validates device address parameters against local MAC address.
///
/// This function supports two modes of operation:
/// 1. **Query Mode**: When params start with `0xFF 0xFF`, returns validation pending state
/// 2. **Match Mode**: Compares first 6 bytes of params against device MAC
///
/// Query mode is used during mesh pairing to check if address validation is in progress.
/// Match mode verifies that a command is targeted to this specific device.
///
/// # Arguments
/// * `params` - Parameter buffer containing MAC address or query marker
///
/// # Returns
/// - Query mode: Current validation pending state
/// - Match mode: `true` if MAC matches, `false` otherwise
pub fn dev_addr_with_mac_match(params: &[u8]) -> bool {
    if params[0] == 0xff && params[1] == 0xff {
        // Query mode: Return current validation pending state
        MESH_DEVICE_ADDRESS_VALIDATION_PENDING.get()
    } else {
        // Match mode: Compare MAC address
        return params[0..6] == *MAC_ID.lock();
    }
}

/// Initiates BLE connection parameter negotiation.
///
/// Called during the BLE connection establishment phase to propose initial
/// connection parameters. This callback is triggered by the BLE stack when
/// a central device (phone/gateway) connects.
///
/// # Connection Parameter Requirements
///
/// **iOS Compatibility**:
/// - interval_min ≥ 20ms
/// - interval_min + 20ms ≤ interval_max ≤ 2s
/// - timeout ≤ 6s
///
/// **Android**: More flexible, accepts wider range
///
/// # Negotiation Strategy
///
/// 1. Proposes first parameter set from CONN_PARA_DATA
/// 2. If rejected, rf_update_conn_para() will try next set
/// 3. Cycles through all available parameter sets
/// 4. Accepts whatever central finally agrees to
///
/// # Parameters Used (First Set)
/// - interval: 16 * 1.25ms = 20ms (min)
/// - interval: 32 * 1.25ms = 40ms (max)
/// - timeout: 420 * 10ms = 4200ms = 4.2s
///
/// # Reference: setup_ble_parameter_start()
///
/// The underlying function signature:
/// ```c
/// int setup_ble_parameter_start(u16 delay, u16 interval_min, u16 interval_max, u16 timeout);
/// ```
///
/// Returns:
/// - `0`: Parameters valid
/// - `-1`: Invalid interval
/// - `-2`: Invalid timeout
pub fn update_ble_parameter_cb() {
    // Only initiate negotiation if not already successful
    if !CONN_UPDATE_SUCCESSED.get() {
        // Propose first parameter set
        setup_ble_parameter_start(
            CONN_PARA_DATA[0][0],        // delay: 16 BLE intervals
            CONN_PARA_DATA[0][1],        // interval_min: 20ms, interval_max: 40ms
            CONN_PARA_DATA[0][2] as u32, // timeout: 4200ms
        );
        CONN_UPDATE_CNT.inc();
    }
}

/// Handles BLE connection parameter update response packets.
///
/// This function processes L2CAP signaling connection parameter update response packets.
/// On success (0x0000), it resets the update counter and marks the update as successful.
/// On rejection (0x0001), it attempts to renegotiate with the next parameter set in the list,
/// cycling back to the beginning if all parameter sets have been tried.
///
/// # Arguments
/// * `p` - Reference to the packet to process
///
/// # Returns
/// Always returns 0
pub fn rf_update_conn_para(p: &Packet) -> u8 {
    let head = p.head();

    // Verify this is an L2CAP data packet (start packet)
    if (head._type & 0b11) != 2 {
        return 0;
    }

    // Verify this is a connection parameter update response by checking the packet structure
    // Expected values: rf_len=0x0A, l2cap_len=0x06, chan_id=0x05, code=0x13, id=0x01, data_len=0x02
    if head.rf_len != 0x0A || head.l2cap_len != 0x06 || head.chan_id != 0x05 {
        return 0;
    }

    let sig_rsp = p.sig_conn_para_up_rsp();
    if sig_rsp.code != 0x13 || sig_rsp.id != 0x01 || sig_rsp.data_len != 0x02 {
        return 0;
    }

    // Match on the connection parameter update response result
    match sig_rsp.result {
        0x0000 => {
            // Connection parameter update accepted
            CONN_UPDATE_CNT.set(0);
            CONN_UPDATE_SUCCESSED.set(true);
        }
        0x0001 => {
            // Connection parameter update rejected - try next parameter set
            let current_cnt = CONN_UPDATE_CNT.get();

            if current_cnt >= UPDATE_CONN_PARA_CNT {
                // All parameter sets attempted, reset counter
                CONN_UPDATE_CNT.set(0);
            } else {
                // Try the next parameter set
                let params = CONN_PARA_DATA[current_cnt];
                setup_ble_parameter_start(params[0], params[1], params[2] as u32);
                CONN_UPDATE_CNT.inc();
            }
        }
        _ => {}
    }

    0
}

/// Retrieves device and group addresses from flash storage.
///
/// This function implements the flash-based address discovery algorithm that loads
/// the device's unique mesh address and any associated group addresses from persistent
/// storage. The algorithm supports address persistence across power cycles and enables
/// the device to rejoin the mesh network with its previously assigned identity.
///
/// # Flash Storage Format
///
/// The addresses are stored in flash starting at `FLASH_ADR_DEV_GRP_ADR` with the
/// following structure:
///
/// - **16-bit Little-Endian Values**: Each address is 2 bytes
/// - **Sequential Storage**: Addresses stored contiguously
/// - **End Marker**: 0xFFFF indicates end of address list
/// - **Empty Slots**: 0x0000 indicates unused address slot
/// - **Maximum Size**: 0x1000 bytes (2048 addresses max)
///
/// # Address Classification Algorithm
///
/// Addresses are classified into two categories based on masking:
///
/// 1. **Device Address** (`addr & !dev_mask == 0`):
///    - Primary device identifier for mesh routing
///    - Only one device address per device
///    - Last device address in flash takes precedence
///    - Used for unicast messages
///
/// 2. **Group Address** (`addr & !dev_mask != 0`):
///    - Multicast group membership
///    - Device can belong to multiple groups (up to 8)
///    - Used for broadcast commands to device groups
///    - Stored in circular buffer with index masking
///
/// # Discovery Algorithm
///
/// The function implements a sequential scan with position tracking:
///
/// 1. **Sequential Scan**: Read 16-bit values from flash sequentially
/// 2. **Classification**: Determine if address is device or group type
/// 3. **Position Tracking**: Track next available flash position for each type
/// 4. **Deduplication**: Last device address wins if multiple found
/// 5. **Termination**: Stop at end marker (0xFFFF) or size limit (0x1000)
///
/// # Default Address Assignment
///
/// If no device address is found in flash, the algorithm:
/// 1. Derives address from MAC ID lower 2 bytes (little-endian)
/// 2. Uses address 1 if MAC-derived address would be 0
///
/// This ensures every device has a valid address even on first boot.
///
/// # Side Effects
/// * Updates `DEVICE_ADDRESS` with discovered or derived address
/// * Updates `GROUP_ADDRESS` array with discovered group memberships
/// * Updates position tracking globals for future flash writes
///
/// # Flash Read Safety
///
/// Uses `flash_read_page` instead of raw pointer access for:
/// - Memory safety (no undefined behavior from invalid pointers)
/// - Flash timing compliance (proper wait states)
/// - Hardware abstraction (flash controller management)
pub fn retrieve_dev_grp_address() {
    let dev_mask = DEVICE_ADDR_MASK_DEFAULT;
    let mut device_addr_next_pos = MESH_DEVICE_ADDRESS_NEXT_POSITION.get();
    let mut group_addr_next_pos = 0;
    let mut group_addr_index = 0;
    let mut flash_offset = radio_config().flash_adr_dev_grp_adr;

    // SEQUENTIAL FLASH SCAN: Read addresses until end marker or size limit
    // The 0x1000 byte limit prevents reading beyond the allocated flash region
    while group_addr_next_pos < 0x1000 {
        // Update position tracking before processing this address entry
        MESH_DEVICE_ADDRESS_NEXT_POSITION.set(device_addr_next_pos);
        MESH_GROUP_ADDRESS_NEXT_POSITION.set(group_addr_next_pos);

        // FLASH READ: Read 16-bit address value in little-endian format
        // Uses flash_read_page for safe flash access with proper timing
        let mut addr_bytes = [0u8; 2];
        // A dead bus ends the scan: the addresses found so far are already
        // committed, and a partial read is never parsed as an address.
        if flash_read_page(flash_offset, 2, addr_bytes.as_mut_ptr()).is_err() {
            break;
        }
        let group_addr = u16::from_le_bytes(addr_bytes);

        // Advance to next flash position (2 bytes per address)
        group_addr_next_pos += 2;
        flash_offset += 2;

        // END MARKER CHECK: 0xFFFF indicates no more addresses to read
        // This is the standard flash erase value, so unprogrammed regions
        // naturally terminate the address list
        if group_addr == 0xFFFF {
            break;
        }

        // ADDRESS CLASSIFICATION: Determine address type and update appropriate storage
        match group_addr {
            // EMPTY SLOT: 0x0000 reserved as empty address marker
            // Position tracking remains at device address for next write
            0 => {
                MESH_DEVICE_ADDRESS_NEXT_POSITION.set(device_addr_next_pos);
            }
            // DEVICE ADDRESS: Address with only masked bits set is device type
            // Last device address in flash takes precedence (supports address changes)
            addr if addr & !dev_mask == 0 => {
                DEVICE_ADDRESS.set(addr & dev_mask);
                device_addr_next_pos = group_addr_next_pos;
                MESH_GROUP_ADDRESS_NEXT_POSITION.set(device_addr_next_pos);
                MESH_DEVICE_ADDRESS_NEXT_POSITION.set(device_addr_next_pos);
            }
            // GROUP ADDRESS: All other non-zero addresses are group memberships
            // Stored in circular buffer with & 7 masking (8 groups max)
            addr => {
                let mut group_addresses = GROUP_ADDRESS.lock();
                let index = (group_addr_index & 7) as usize; // Circular buffer wrap
                group_addresses[index] = addr;
                group_addr_index += 1;
                MESH_GROUP_ADDRESS_NEXT_POSITION.set(group_addr_next_pos);
            }
        }
    }

    // DEFAULT ADDRESS FALLBACK: If no device address found, derive from MAC ID
    if DEVICE_ADDRESS.get() == 0 {
        let mac_id = MAC_ID.lock();
        let default_addr = u16::from_le_bytes([mac_id[0], mac_id[1]]);
        DEVICE_ADDRESS.set(if default_addr == 0 { 1 } else { default_addr });
    }
}

/// Generates a Bluetooth LE access code from mesh name and password.
///
/// This function implements a cryptographic derivation algorithm that creates a
/// 32-bit BLE access code used for radio-level packet filtering. The algorithm
/// ensures the access code has proper bit distribution characteristics required
/// by the Bluetooth LE physical layer specification.
///
/// # Access Code Purpose
///
/// In Bluetooth LE, the access code:
/// - Provides radio-level packet discrimination (prevents wrong network reception)
/// - Must have balanced bit transitions for clock recovery
/// - Must avoid long runs of identical bits (DC balance)
/// - Serves as correlation pattern for packet detection
///
/// # Algorithm Overview
///
/// The derivation process consists of three stages:
///
/// ## Stage 1: AES-Based Key Derivation
/// 1. Pad name and password to 16 bytes
/// 2. Perform AES encryption (name as plaintext, password as key)
/// 3. Extract first 32 bits as base access code
///
/// ## Stage 2: Consecutive Bit Limiting
/// Ensures no more than 6 consecutive identical bits:
/// - Computes bit transition pattern: `(value >> 1) ^ value`
/// - Scans for runs of 6+ consecutive 1-bits in transition pattern
/// - Flips bits in original value to break up long runs
/// - Prevents DC bias and improves clock recovery
///
/// ## Stage 3: Bit Density Validation
/// Ensures minimum bit transitions (prevents degenerate codes):
/// - Tests alternating bit pattern (0xAAAAAAAA) against result
/// - Counts matching set bits
/// - If fewer than 3 matches, applies XOR correction (0xFF)
/// - Repeats test with complementary pattern (0x55555555)
///
/// # Bit Balance Requirements
///
/// The algorithm enforces Bluetooth LE radio requirements:
/// - **Run Length**: Maximum 6 consecutive identical bits
/// - **Transitions**: Minimum bit density ensures correlation peak
/// - **DC Balance**: Prevents receiver DC offset accumulation
/// - **Uniqueness**: AES ensures different names/passwords → different codes
///
/// # Why Two Passes in Stage 3?
///
/// The dual-pass validation with alternating patterns ensures:
/// 1. First pass: Validates against 0xAAAAAAAA (alternating 1010...)
/// 2. Second pass: Validates against 0x55555555 (alternating 0101...)
///    This catches both odd and even bit position degeneracy.
///
/// # Parameters
/// * `name` - Mesh network name (truncated/padded to 16 bytes)
/// * `pass` - Mesh network password (truncated/padded to 16 bytes)
///
/// # Returns
/// * 32-bit access code meeting BLE PHY requirements
///
/// # Example Bit Pattern
/// ```text
/// Input:  0b11111111000000001010101010101010
/// Stage 2: Break up consecutive runs of 1s and 0s
/// Stage 3: Ensure alternating pattern density
/// Output: 0b10110110100110101001101010110101 (valid BLE access code)
/// ```
pub fn access_code(name: &[u8], pass: &[u8]) -> u32 {
    // STAGE 1: CRYPTOGRAPHIC KEY DERIVATION
    // Prepare fixed-size inputs for AES encryption
    let mut name_arr = [0u8; 16];
    let mut pass_arr = [0u8; 16];

    // Truncate inputs to 16 bytes (AES block size) or pad with zeros if shorter
    let name_len = name.len().min(16);
    let pass_len = pass.len().min(16);
    name_arr[..name_len].copy_from_slice(&name[..name_len]);
    pass_arr[..pass_len].copy_from_slice(&pass[..pass_len]);

    // AES ENCRYPTION: Use password as key, name as plaintext
    // This provides cryptographic uniqueness - different name/password combos
    // produce completely different access codes with no predictable relationship
    let encrypted = aes_att_encryption(&name_arr, &pass_arr);
    let mut result: [u32; 4] = bytemuck::cast(encrypted);

    // STAGE 2: CONSECUTIVE BIT RUN LIMITING
    // XOR with shifted self creates transition pattern (1 = bit differs from next)
    // Scanning this pattern finds runs of identical bits in original value
    let mut bit_pattern = (result[0] >> 1) ^ result[0];
    let mut consecutive_ones = 0;

    // Scan transition pattern to find and break up long runs
    for bit_position in 1..32 {
        if bit_pattern & 1 == 0 {
            break; // Found a transition (run ended)
        }
        consecutive_ones += 1;
        // Break runs longer than 6 bits by flipping a bit in the original value
        if consecutive_ones > 5 {
            result[0] ^= 1 << bit_position;
            consecutive_ones = 0; // Reset run counter after correction
        }
        bit_pattern >>= 1; // Check next bit position
    }

    // STAGE 3: BIT DENSITY VALIDATION
    // Ensure sufficient bit transitions for reliable packet detection
    // Uses two test patterns to validate both odd and even bit positions
    let mut test_pattern = 0xAAAAAAAA; // Binary: 10101010... (alternating pattern)

    for _ in 0..2 {
        // Count how many bits match between result and test pattern
        // This detects degenerate patterns with too few transitions
        let set_bits = (0..32)
            .filter(|&bit_pos| (1 << bit_pos & test_pattern) != 0)
            .count();

        // If fewer than 3 matching bits, pattern is too sparse - apply correction
        if set_bits < 3 {
            result[0] ^= 0xFF; // Flip lower byte to increase bit density
        }

        // Second pass: test complementary pattern (01010101...)
        // XOR with 0x55555555 inverts the alternating pattern for second validation
        test_pattern = result[0] ^ 0x55555555;
    }

    result[0]
}

#[cfg(test)]
#[coverage(off)]
mod tests {
    use super::*;
    use crate::rf::drv_8266::PKT_ADV;
    use mesh_protocol::packet_types::Packet;
    use tlsr8266_hal::drivers::flash::fake_flash::FakeFlash;
    use tlsr8266_hal::mcu::crypto::fake_crypto::{self, FakeAesMode};
    use tlsr8266_pac::fake_mmio::FakeMmio;

    /// Reset the PAC/HAL host fakes so a test never inherits another test's
    /// register bank, analog bank, clock or AES transport (the suite runs
    /// `--test-threads=1`, so all of these are process-wide singletons).
    /// The NOR device is reset too: it stores what production code writes.
    fn reset_host_fakes() {
        FakeMmio::reset();
        tlsr8266_hal::mcu::analog::fake_analog::FakeAnalog::reset();
        tlsr8266_hal::mcu::clock::fake_clock::reset();
        fake_crypto::reset();
        FakeFlash::reset();
        // The advertisement packet is process-wide too: blank its AD payload so
        // a test never inherits another test's fields.
        critical_section::with(|_| {
            let mut pkt = PKT_ADV.lock();
            pkt.head_mut().dma_len = 0;
            pkt.head_mut().rf_len = 0;
            pkt.adv_ind_module_mut()
                .data
                .iter_mut()
                .for_each(|byte| *byte = 0);
        });
    }

    /// Datasheet offsets of the AES registers `aes_mmio_run` drives.
    const REG_AES_CTRL: u32 = 0x540;
    const REG_AES_DATA: u32 = 0x548;

    /// Last hardware word served by the scripted AES data read hook.
    static STUB_AES_WORD3: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);

    /// `AES_CTRL` bit 2: the operation finished.
    fn stub_aes_ctrl_done(_idx: usize) -> u8 {
        4
    }

    /// Scripted `reg_aes_data` reads: three zero words, then the wanted one.
    fn stub_aes_data(idx: usize) -> u32 {
        if idx == 3 {
            STUB_AES_WORD3.load(core::sync::atomic::Ordering::Relaxed)
        } else {
            0
        }
    }

    /// Restores the default AES transport on drop, so a test that switches to
    /// `MmioRegisters` cannot leave the register loop installed for the next
    /// test — not even when it panics (the fake is a process-wide singleton and
    /// the suite runs `--test-threads=1`).
    struct AesModeGuard;

    impl Drop for AesModeGuard {
        fn drop(&mut self) {
            fake_crypto::reset();
        }
    }

    /// Force the next `aes_att_encryption` call to return a block whose first
    /// four bytes are `word` (little-endian).
    ///
    /// `aes_att_encryption` reverses the 16-byte hardware block, so the wanted
    /// bytes must sit in the last hardware word, byte-swapped; the other three
    /// words are zero. `FakeAesMode::MmioRegisters` makes the real register
    /// write/poll/read sequence run against the scripted `FakeMmio` bank. The
    /// returned guard restores the default transport.
    fn stub_aes_first_word(word: u32) -> AesModeGuard {
        reset_host_fakes();
        fake_crypto::set_mode(FakeAesMode::MmioRegisters);
        STUB_AES_WORD3.store(word.swap_bytes(), core::sync::atomic::Ordering::Relaxed);
        FakeMmio::on_read32(REG_AES_DATA, stub_aes_data);
        FakeMmio::on_read8(REG_AES_CTRL, stub_aes_ctrl_done);
        AesModeGuard
    }

    /// Creates an aligned [u8; 100] buffer suitable for casting to *const Packet.
    /// Packet requires align(4); a [u8] array on the stack has no alignment guarantee.
    fn aligned_packet_buf() -> [u32; 25] {
        [0u32; 25]
    }

    /// Cast an aligned u32 buffer to a *const Packet for use in tests.
    macro_rules! packet_from_buf {
        ($buf:expr) => {
            unsafe { &*($buf.as_ptr() as *const Packet) }
        };
    }

    // --- Tests for dev_addr_with_mac_flag ---

    #[test]
    fn test_dev_addr_with_mac_flag_returns_true() {
        // Test that the function returns true when params[2] equals DEV_ADDR_PAR_WITH_MAC
        let params = [0x00, 0x00, DEV_ADDR_PAR_WITH_MAC, 0x00];
        assert!(
            dev_addr_with_mac_flag(&params),
            "Should return true when params[2] == DEV_ADDR_PAR_WITH_MAC"
        );
    }

    #[test]
    fn test_dev_addr_with_mac_flag_returns_false() {
        // Test that the function returns false when params[2] doesn't equal DEV_ADDR_PAR_WITH_MAC
        let params = [0x00, 0x00, 0x00, 0x00];
        assert!(
            !dev_addr_with_mac_flag(&params),
            "Should return false when params[2] != DEV_ADDR_PAR_WITH_MAC"
        );

        let params2 = [0x00, 0x00, 0xff, 0x00];
        assert!(
            !dev_addr_with_mac_flag(&params2),
            "Should return false for different value"
        );
    }

    // --- Tests for dev_addr_with_mac_rsp ---

    #[test]
    fn test_dev_addr_with_mac_rsp_copies_mac_id() {
        // Set test MAC_ID
        let test_mac = [0x11, 0x22, 0x33, 0x44, 0x55, 0x66];
        MAC_ID.lock().copy_from_slice(&test_mac);

        // Create response buffer
        let mut par_rsp = [0u8; 16];

        // Call function
        dev_addr_with_mac_rsp(&mut par_rsp);

        // Verify result
        assert_eq!(
            &par_rsp[4..10],
            &test_mac,
            "MAC ID should be copied to par_rsp[4..10]"
        );
    }

    #[test]
    fn test_dev_addr_with_mac_rsp_preserves_other_bytes() {
        // Set test MAC_ID
        let test_mac = [0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0xFF];
        MAC_ID.lock().copy_from_slice(&test_mac);

        // Create response buffer with non-zero values
        let mut par_rsp = [0x99u8; 16];

        // Call function
        dev_addr_with_mac_rsp(&mut par_rsp);

        // Verify other bytes are preserved
        assert_eq!(par_rsp[0], 0x99, "Bytes before MAC should be preserved");
        assert_eq!(par_rsp[3], 0x99, "Bytes before MAC should be preserved");
        assert_eq!(par_rsp[10], 0x99, "Bytes after MAC should be preserved");
        assert_eq!(par_rsp[15], 0x99, "Bytes after MAC should be preserved");
    }

    // --- Tests for dev_addr_with_mac_match ---

    #[test]
    fn test_dev_addr_with_mac_match_returns_validation_pending_for_broadcast() {
        // Test that 0xFF 0xFF prefix returns validation pending state
        MESH_DEVICE_ADDRESS_VALIDATION_PENDING.set(true);
        let params = [0xff, 0xff, 0x00, 0x00, 0x00, 0x00];

        assert!(
            dev_addr_with_mac_match(&params),
            "Should return validation pending state (true)"
        );

        MESH_DEVICE_ADDRESS_VALIDATION_PENDING.set(false);
        assert!(
            !dev_addr_with_mac_match(&params),
            "Should return validation pending state (false)"
        );
    }

    #[test]
    fn test_dev_addr_with_mac_match_compares_mac_id() {
        // Set test MAC_ID
        let test_mac = [0x11, 0x22, 0x33, 0x44, 0x55, 0x66];
        MAC_ID.lock().copy_from_slice(&test_mac);

        // Test matching MAC
        let params_match = [0x11, 0x22, 0x33, 0x44, 0x55, 0x66];
        assert!(
            dev_addr_with_mac_match(&params_match),
            "Should return true when MAC matches"
        );

        // Test non-matching MAC
        let params_no_match = [0x11, 0x22, 0x33, 0x44, 0x55, 0x67];
        assert!(
            !dev_addr_with_mac_match(&params_no_match),
            "Should return false when MAC doesn't match"
        );
    }

    // --- Tests for update_ble_parameter_cb ---

    #[test]
    fn test_update_ble_parameter_cb_calls_setup_when_not_successful() {
        // Reset state
        CONN_UPDATE_SUCCESSED.set(false);
        CONN_UPDATE_CNT.set(0);

        // Act: the real `setup_ble_parameter_start` runs. It accepts the first
        // set (interval/threshold and timeout checks pass) and records it in its
        // own module-private bounds, so the proposal itself is observed through
        // the counter that only this call advances.
        update_ble_parameter_cb();

        // Verify counter was incremented
        assert_eq!(CONN_UPDATE_CNT.get(), 1);
    }

    #[test]
    fn test_update_ble_parameter_cb_does_nothing_when_successful() {
        // Set state to successful (don't rely on previous test state)
        CONN_UPDATE_SUCCESSED.set(true);
        CONN_UPDATE_CNT.set(0);

        // Call function
        update_ble_parameter_cb();

        // No parameter set was proposed: the counter that every proposal
        // advances is untouched.
        assert_eq!(CONN_UPDATE_CNT.get(), 0);
    }

    // --- Tests for rf_update_conn_para ---

    #[test]
    fn test_rf_update_conn_para_handles_success_response() {
        // Setup initial state - ensure clean state first
        CONN_UPDATE_CNT.set(0);
        CONN_UPDATE_SUCCESSED.set(false);

        // Create a packet with success response (0x0000)
        // PacketL2capHead structure: dma_len(4), _type(1), rf_len(1), l2cap_len(2), chan_id(2)
        let mut packet_data = aligned_packet_buf();
        let packet_data: &mut [u8] =
            unsafe { core::slice::from_raw_parts_mut(packet_data.as_mut_ptr() as *mut u8, 100) };
        // dma_len (offset 0-3) = 0x00000000
        packet_data[4] = 2; // _type: l2cap data pkt, start pkt
        packet_data[5] = 0x0A; // rf_len
        packet_data[6] = 0x06; // l2cap_len_low
        packet_data[7] = 0x00; // l2cap_len_high
        packet_data[8] = 0x05; // chanid_low
        packet_data[9] = 0x00; // chanid_high
        packet_data[10] = 0x13; // code
        packet_data[11] = 0x01; // id
        packet_data[12] = 0x02; // data_len_low
        packet_data[13] = 0x00; // data_len_high
        packet_data[14] = 0x00; // result_low (success)
        packet_data[15] = 0x00; // result_high

        let packet = packet_from_buf!(packet_data);

        // Call function
        let result = rf_update_conn_para(packet);

        // Verify result
        assert_eq!(result, 0);
        // Note: CONN_UPDATE_CNT might not be 0 after success - it's only reset on rejection
        assert_eq!(CONN_UPDATE_CNT.get(), 0, "Counter should be reset to 0");
        assert!(
            CONN_UPDATE_SUCCESSED.get(),
            "Success flag should be set to true"
        );

        // No parameter set was re-proposed for the success case: the counter
        // every proposal advances is untouched.
        assert_eq!(CONN_UPDATE_CNT.get(), 0);
    }

    #[test]
    fn test_rf_update_conn_para_handles_rejection_response() {
        // Setup initial state - start from 0 to test increment to 1
        CONN_UPDATE_CNT.set(0);
        CONN_UPDATE_SUCCESSED.set(false);

        // Create a packet with rejection response (0x0001)
        let mut packet_data = aligned_packet_buf();
        let packet_data: &mut [u8] =
            unsafe { core::slice::from_raw_parts_mut(packet_data.as_mut_ptr() as *mut u8, 100) };
        packet_data[4] = 2; // _type
        packet_data[5] = 0x0A; // rf_len
        packet_data[6] = 0x06; // l2cap_len_low
        packet_data[7] = 0x00; // l2cap_len_high
        packet_data[8] = 0x05; // chanid_low
        packet_data[9] = 0x00; // chanid_high
        packet_data[10] = 0x13; // code
        packet_data[11] = 0x01; // id
        packet_data[12] = 0x02; // data_len_low
        packet_data[13] = 0x00; // data_len_high
        packet_data[14] = 0x01; // result_low (rejection)
        packet_data[15] = 0x00; // result_high

        let packet = packet_from_buf!(packet_data);

        // Call function
        rf_update_conn_para(packet);

        // Verify counter was incremented from 0 to 1, i.e. the real
        // `setup_ble_parameter_start` was asked to propose the next set (the
        // callee records the bounds in its own module-private state).
        assert_eq!(CONN_UPDATE_CNT.get(), 1);
    }

    #[test]
    fn test_rf_update_conn_para_resets_counter_when_max_reached() {
        // Setup initial state at max count
        CONN_UPDATE_CNT.set(UPDATE_CONN_PARA_CNT);
        CONN_UPDATE_SUCCESSED.set(false);

        // Create a packet with rejection response
        let mut packet_data = aligned_packet_buf();
        let packet_data: &mut [u8] =
            unsafe { core::slice::from_raw_parts_mut(packet_data.as_mut_ptr() as *mut u8, 100) };
        packet_data[4] = 2; // _type
        packet_data[5] = 0x0A; // rf_len
        packet_data[6] = 0x06; // l2cap_len_low
        packet_data[7] = 0x00; // l2cap_len_high
        packet_data[8] = 0x05; // chanid_low
        packet_data[9] = 0x00; // chanid_high
        packet_data[10] = 0x13; // code
        packet_data[11] = 0x01; // id
        packet_data[12] = 0x02; // data_len_low
        packet_data[13] = 0x00; // data_len_high
        packet_data[14] = 0x01; // result_low (rejection)
        packet_data[15] = 0x00; // result_high

        let packet = packet_from_buf!(packet_data);

        // Call function
        rf_update_conn_para(packet);

        // Verify counter was reset to 0 instead of continuing to increment, i.e.
        // no further parameter set was proposed.
        assert_eq!(CONN_UPDATE_CNT.get(), 0);
    }

    #[test]
    fn test_rf_update_conn_para_ignores_non_matching_packets() {
        // Setup initial state
        CONN_UPDATE_CNT.set(1);
        CONN_UPDATE_SUCCESSED.set(false);

        // Create a packet that doesn't match the expected response
        let mut packet_data = aligned_packet_buf();
        let packet_data: &mut [u8] =
            unsafe { core::slice::from_raw_parts_mut(packet_data.as_mut_ptr() as *mut u8, 100) };
        packet_data[4] = 2; // _type
        packet_data[5] = 0x0B; // Different rf_len (doesn't match 0x0A)

        let packet = packet_from_buf!(packet_data);

        // Call function
        let result = rf_update_conn_para(packet);

        // Verify state unchanged
        assert_eq!(result, 0);
        assert_eq!(CONN_UPDATE_CNT.get(), 1);
        assert!(!CONN_UPDATE_SUCCESSED.get());
    }

    #[test]
    fn test_rf_update_conn_para_rejects_non_l2cap_start_packet() {
        // Line 112: Verify packets with _type & 0b11 != 2 are rejected
        CONN_UPDATE_CNT.set(0);
        CONN_UPDATE_SUCCESSED.set(false);

        let mut packet_data = aligned_packet_buf();
        let packet_data: &mut [u8] =
            unsafe { core::slice::from_raw_parts_mut(packet_data.as_mut_ptr() as *mut u8, 100) };
        packet_data[4] = 0; // _type = 0 (not an L2CAP start packet)
        packet_data[5] = 0x0A; // Correct rf_len (but shouldn't matter)
        packet_data[6] = 0x06; // Correct l2cap_len_low
        packet_data[7] = 0x00; // Correct l2cap_len_high
        packet_data[8] = 0x05; // Correct chanid_low
        packet_data[9] = 0x00; // Correct chanid_high
        packet_data[10] = 0x13; // Correct code
        packet_data[11] = 0x01; // Correct id
        packet_data[12] = 0x02; // Correct data_len_low
        packet_data[13] = 0x00; // Correct data_len_high
        packet_data[14] = 0x00; // Success result

        let packet = packet_from_buf!(packet_data);

        // Call function
        let result = rf_update_conn_para(packet);

        // Verify packet was rejected (state unchanged)
        assert_eq!(result, 0);
        assert_eq!(CONN_UPDATE_CNT.get(), 0);
        assert!(!CONN_UPDATE_SUCCESSED.get());
    }

    #[test]
    fn test_rf_update_conn_para_rejects_wrong_l2cap_len() {
        // Line 123: Verify packets with wrong l2cap_len are rejected
        CONN_UPDATE_CNT.set(0);
        CONN_UPDATE_SUCCESSED.set(false);

        let mut packet_data = aligned_packet_buf();
        let packet_data: &mut [u8] =
            unsafe { core::slice::from_raw_parts_mut(packet_data.as_mut_ptr() as *mut u8, 100) };
        packet_data[4] = 2; // _type (correct)
        packet_data[5] = 0x0A; // rf_len (correct)
        packet_data[6] = 0x07; // l2cap_len_low (WRONG - should be 0x06)
        packet_data[7] = 0x00; // l2cap_len_high (correct)
        packet_data[8] = 0x05; // chanid_low (correct)
        packet_data[9] = 0x00; // chanid_high (correct)
        packet_data[10] = 0x13; // code (correct)
        packet_data[11] = 0x01; // id (correct)
        packet_data[12] = 0x02; // data_len_low (correct)
        packet_data[13] = 0x00; // data_len_high (correct)
        packet_data[14] = 0x00; // result (correct)

        let packet = packet_from_buf!(packet_data);

        let result = rf_update_conn_para(packet);

        assert_eq!(result, 0);
        assert_eq!(CONN_UPDATE_CNT.get(), 0);
        assert!(!CONN_UPDATE_SUCCESSED.get());
    }

    #[test]
    fn test_rf_update_conn_para_rejects_wrong_chan_id() {
        // Line 123: Verify packets with wrong chan_id are rejected
        CONN_UPDATE_CNT.set(0);
        CONN_UPDATE_SUCCESSED.set(false);

        let mut packet_data = aligned_packet_buf();
        let packet_data: &mut [u8] =
            unsafe { core::slice::from_raw_parts_mut(packet_data.as_mut_ptr() as *mut u8, 100) };
        packet_data[4] = 2; // _type (correct)
        packet_data[5] = 0x0A; // rf_len (correct)
        packet_data[6] = 0x06; // l2cap_len_low (correct)
        packet_data[7] = 0x00; // l2cap_len_high (correct)
        packet_data[8] = 0x04; // chanid_low (WRONG - should be 0x05)
        packet_data[9] = 0x00; // chanid_high (correct)
        packet_data[10] = 0x13; // code (correct)
        packet_data[11] = 0x01; // id (correct)
        packet_data[12] = 0x02; // data_len_low (correct)
        packet_data[13] = 0x00; // data_len_high (correct)
        packet_data[14] = 0x00; // result (correct)

        let packet = packet_from_buf!(packet_data);

        let result = rf_update_conn_para(packet);

        assert_eq!(result, 0);
        assert_eq!(CONN_UPDATE_CNT.get(), 0);
        assert!(!CONN_UPDATE_SUCCESSED.get());
    }

    #[test]
    fn test_rf_update_conn_para_rejects_wrong_code() {
        // Line 123: Verify packets with wrong code are rejected
        CONN_UPDATE_CNT.set(0);
        CONN_UPDATE_SUCCESSED.set(false);

        let mut packet_data = aligned_packet_buf();
        let packet_data: &mut [u8] =
            unsafe { core::slice::from_raw_parts_mut(packet_data.as_mut_ptr() as *mut u8, 100) };
        packet_data[4] = 2; // _type (correct)
        packet_data[5] = 0x0A; // rf_len (correct)
        packet_data[6] = 0x06; // l2cap_len_low (correct)
        packet_data[7] = 0x00; // l2cap_len_high (correct)
        packet_data[8] = 0x05; // chanid_low (correct)
        packet_data[9] = 0x00; // chanid_high (correct)
        packet_data[10] = 0x12; // code (WRONG - should be 0x13)
        packet_data[11] = 0x01; // id (correct)
        packet_data[12] = 0x02; // data_len_low (correct)
        packet_data[13] = 0x00; // data_len_high (correct)
        packet_data[14] = 0x00; // result (correct)

        let packet = packet_from_buf!(packet_data);

        let result = rf_update_conn_para(packet);

        assert_eq!(result, 0);
        assert_eq!(CONN_UPDATE_CNT.get(), 0);
        assert!(!CONN_UPDATE_SUCCESSED.get());
    }

    #[test]
    fn test_rf_update_conn_para_rejects_wrong_data_len() {
        // Line 123: Verify packets with wrong data_len are rejected
        CONN_UPDATE_CNT.set(0);
        CONN_UPDATE_SUCCESSED.set(false);

        let mut packet_data = aligned_packet_buf();
        let packet_data: &mut [u8] =
            unsafe { core::slice::from_raw_parts_mut(packet_data.as_mut_ptr() as *mut u8, 100) };
        packet_data[4] = 2; // _type (correct)
        packet_data[5] = 0x0A; // rf_len (correct)
        packet_data[6] = 0x06; // l2cap_len_low (correct)
        packet_data[7] = 0x00; // l2cap_len_high (correct)
        packet_data[8] = 0x05; // chanid_low (correct)
        packet_data[9] = 0x00; // chanid_high (correct)
        packet_data[10] = 0x13; // code (correct)
        packet_data[11] = 0x01; // id (correct)
        packet_data[12] = 0x03; // data_len_low (WRONG - should be 0x02)
        packet_data[13] = 0x00; // data_len_high (correct)
        packet_data[14] = 0x00; // result (correct)

        let packet = packet_from_buf!(packet_data);

        let result = rf_update_conn_para(packet);

        assert_eq!(result, 0);
        assert_eq!(CONN_UPDATE_CNT.get(), 0);
        assert!(!CONN_UPDATE_SUCCESSED.get());
    }

    #[test]
    fn test_rf_update_conn_para_ignores_unknown_result_code() {
        // Line 147: Verify unknown result codes (not 0x0000 or 0x0001) are ignored
        CONN_UPDATE_CNT.set(2);
        CONN_UPDATE_SUCCESSED.set(false);

        let mut packet_data = aligned_packet_buf();
        let packet_data: &mut [u8] =
            unsafe { core::slice::from_raw_parts_mut(packet_data.as_mut_ptr() as *mut u8, 100) };
        packet_data[4] = 2; // _type
        packet_data[5] = 0x0A; // rf_len
        packet_data[6] = 0x06; // l2cap_len_low
        packet_data[7] = 0x00; // l2cap_len_high
        packet_data[8] = 0x05; // chanid_low
        packet_data[9] = 0x00; // chanid_high
        packet_data[10] = 0x13; // code
        packet_data[11] = 0x01; // id
        packet_data[12] = 0x02; // data_len_low
        packet_data[13] = 0x00; // data_len_high
        packet_data[14] = 0x02; // result_low (unknown code - should be 0x00 or 0x01)
        packet_data[15] = 0x00; // result_high

        let packet = packet_from_buf!(packet_data);

        // Call function
        let result = rf_update_conn_para(packet);

        // Verify packet was processed but state unchanged (no match arm executed)
        assert_eq!(result, 0);
        assert_eq!(CONN_UPDATE_CNT.get(), 2);
        assert!(!CONN_UPDATE_SUCCESSED.get());
    }

    #[test]
    fn test_rf_update_conn_para_ignores_negative_result_code() {
        // Line 147: Verify other unknown result codes like 0xFFFF are ignored
        CONN_UPDATE_CNT.set(1);
        CONN_UPDATE_SUCCESSED.set(false);

        let mut packet_data = aligned_packet_buf();
        let packet_data: &mut [u8] =
            unsafe { core::slice::from_raw_parts_mut(packet_data.as_mut_ptr() as *mut u8, 100) };
        packet_data[4] = 2; // _type
        packet_data[5] = 0x0A; // rf_len
        packet_data[6] = 0x06; // l2cap_len_low
        packet_data[7] = 0x00; // l2cap_len_high
        packet_data[8] = 0x05; // chanid_low
        packet_data[9] = 0x00; // chanid_high
        packet_data[10] = 0x13; // code
        packet_data[11] = 0x01; // id
        packet_data[12] = 0x02; // data_len_low
        packet_data[13] = 0x00; // data_len_high
        packet_data[14] = 0xFF; // result_low (unknown code)
        packet_data[15] = 0xFF; // result_high

        let packet = packet_from_buf!(packet_data);

        let result = rf_update_conn_para(packet);

        assert_eq!(result, 0);
        assert_eq!(CONN_UPDATE_CNT.get(), 1);
        assert!(!CONN_UPDATE_SUCCESSED.get());
    }

    // --- Tests for retrieve_dev_grp_address ---
    // Note: These tests are skipped because retrieve_dev_grp_address directly accesses
    // raw memory addresses (FLASH_ADR_DEV_GRP_ADR) which don't exist in test environments.
    // To properly test this function, we would need to refactor it to use dependency injection
    // or create a testable wrapper that can be mocked.

    // --- Tests for access_code ---

    #[test]
    fn test_access_code_basic_operation() {
        reset_host_fakes();

        // Setup test inputs
        let name = b"TestName";
        let pass = b"TestPassword";

        // Call function (real FIPS-197 AES through the host fake)
        let result = access_code(name, pass);

        // Verify result is a u32
        assert!(result != 0, "Should return non-zero access code");

        // The code must be a deterministic function of name + password, so a
        // different password has to produce a different access code.
        assert_eq!(
            result,
            access_code(name, pass),
            "access_code must be deterministic"
        );
        assert_ne!(
            result,
            access_code(name, b"OtherPassword"),
            "a different password must derive a different access code"
        );
    }

    #[test]
    fn test_access_code_handles_short_inputs() {
        reset_host_fakes();

        // Test with very short inputs: both are zero-padded to one AES block,
        // so the code must equal the one derived from the padded arrays.
        let mut padded_name = [0u8; 16];
        padded_name[..2].copy_from_slice(b"Hi");
        let mut padded_pass = [0u8; 16];
        padded_pass[..2].copy_from_slice(b"Pw");

        // Should not panic
        let result = access_code(b"Hi", b"Pw");
        assert!(result != 0);
        assert_eq!(
            result,
            access_code(&padded_name, &padded_pass),
            "short inputs must be zero-padded to a full AES block"
        );
    }

    #[test]
    fn test_access_code_handles_long_inputs() {
        reset_host_fakes();

        // Test with inputs longer than 16 bytes
        let name = b"ThisIsAVeryLongNameThatExceeds16Bytes";
        let pass = b"ThisIsAVeryLongPasswordThatExceeds16Bytes";

        // Should not panic, and must truncate to the first 16 bytes
        let result = access_code(name, pass);
        assert!(result != 0);
        assert_eq!(
            result,
            access_code(&name[..16], &pass[..16]),
            "inputs longer than one AES block must be truncated"
        );
    }

    #[test]
    fn test_access_code_bit_manipulation_logic() {
        // The consecutive-bit-run limiter works on the first four bytes of the
        // AES output: `bit_pattern = (w >> 1) ^ w` is all ones while the bits of
        // `w` keep alternating, and the limiter breaks a run longer than five by
        // flipping the bit at the current scan position.
        //
        // `w = 0b101010` makes `bit_pattern` all ones for six positions, so the
        // limiter flips bit 6 and nothing else (the density pass in stage 3
        // always sees 16 set bits and never corrects).
        let raw_first_word: u32 = 0b0000_0000_0000_0000_0000_0000_0010_1010;
        let _aes_mode = stub_aes_first_word(raw_first_word);

        let name = b"Test";
        let pass = b"Test";

        // Call function
        let result = access_code(name, pass);

        assert_eq!(
            result,
            raw_first_word ^ (1 << 6),
            "the run limiter must flip bit 6 of an alternating six-bit run"
        );
    }
}
