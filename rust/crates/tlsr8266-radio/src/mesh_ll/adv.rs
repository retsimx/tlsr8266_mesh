//! BLE advertisement payload field helpers.
//!
//! Only the pure advertisement-packet field writers live here. Device address,
//! group membership, their flash log and the light-event hook belong to
//! `tlsr8266-platform`; the radio keeps the BLE encoding it alone owns.

use crate::rf::drv_8266::{PKT_ADV, SET_UUID_FLAG};
use tlsr8266_hal::common::sync::SimplifyLS;

/// Radio frequency power levels available for the BLE radio
/// Values are in dBm (decibels relative to 1 milliwatt)
///
/// # Contract
///
/// - **Owner**: radio crate; re-exported as `tlsr8266_platform::runtime::RfPower`; the product
///   picks one level.
/// - **Context**: the main task: passed to `runtime::start`, which applies it once at boot.
/// - **Blocking**: n/a — a value.
/// - **Allocation**: n/a — a value.
/// - **Errors**: n/a — every variant is a valid level index.
/// - **Mutates**: n/a — `start` writes the RF power level from it.
pub enum RfPower {
    /// 8 dBm power level (highest power)
    Power8dBm = 0,
    /// 4 dBm power level
    Power4dBm = 1,
    /// 0 dBm power level (1 milliwatt)
    Power0dBm = 2,
    /// -4 dBm power level
    PowerNeg4dBm = 3,
    /// -10 dBm power level
    PowerNeg10dBm = 4,
    /// -14 dBm power level
    PowerNeg14dBm = 5,
    /// -20 dBm power level
    PowerNeg20dBm = 6,
    /// -24 dBm power level
    PowerNeg24dBm = 8,
    /// -28 dBm power level
    PowerNeg28dBm = 9,
    /// -30 dBm power level
    PowerNeg30dBm = 10,
    /// -37 dBm power level (lowest power)
    PowerNeg37dBm = 11,
    /// Radio completely powered off
    PowerOff = 16,
}

/// Constants for BLE advertisement packet structure
const ADV_TYPE_MESH_NAME: u8 = 9; // BLE advertisement type for mesh name
const ADV_TYPE_MANUFACTURER: u8 = 0xff; // BLE advertisement type for manufacturer data
const BLE_HEADER_LEN: u8 = 6; // BLE packet header length
const DMA_HEADER_EXTRA: u32 = 8; // Additional DMA buffer length beyond RF packet
const MAX_ADV_DATA_LEN: u8 = 0x25; // Maximum advertisement data length (37 bytes)

/// Helper structure to track advertisement data field location
#[derive(Debug)]
struct AdvFieldLocation {
    type_offset: usize,     // Offset to the length field
    adv_type_offset: usize, // Offset to the type field
    data_offset: usize,     // Offset to the data field
}

/// Helper function to check if advertisement data is empty
fn is_adv_data_empty(pkt: &mesh_protocol::packet_types::Packet) -> bool {
    pkt.head().rf_len as i8 - (BLE_HEADER_LEN as i8) < 1
}

/// Iterator that yields advertisement data fields as (offset, length, type)
fn adv_fields_iter(data: &[u8], max_len: usize) -> impl Iterator<Item = (usize, u8, u8)> + '_ {
    (0..max_len).scan(0, move |offset, _| {
        if *offset >= max_len {
            return None;
        }

        let field_len = data.get(*offset).copied().unwrap_or(0);
        if field_len == 0 {
            return None; // Malformed data
        }

        let field_type = data.get(*offset + 1).copied().unwrap_or(0);
        let current_offset = *offset;

        *offset += field_len as usize + 1; // Move to next field
        Some((current_offset, field_len, field_type))
    })
}

/// Helper function to find or allocate space for an advertisement field type
fn find_or_allocate_adv_field(
    pkt: &mut mesh_protocol::packet_types::Packet,
    field_type: u8,
) -> AdvFieldLocation {
    if is_adv_data_empty(pkt) {
        return AdvFieldLocation {
            type_offset: 0,
            adv_type_offset: 1,
            data_offset: 2,
        };
    }

    let adv_data_len = (pkt.head().rf_len as i8 - BLE_HEADER_LEN as i8) as usize;
    let data = &pkt.adv_ind_module().data;

    // Use iterator to find existing field
    adv_fields_iter(data, adv_data_len)
        .find(|(_, _, type_val)| *type_val == field_type)
        .map(|(offset, _, _)| AdvFieldLocation {
            type_offset: offset,
            adv_type_offset: offset + 1,
            data_offset: offset + 2,
        })
        .unwrap_or_else(|| {
            // Field not found, calculate end position
            let type_offset = adv_fields_iter(data, adv_data_len)
                .last()
                .map(|(offset, len, _)| offset + len as usize + 1)
                .unwrap_or(0);

            AdvFieldLocation {
                type_offset,
                adv_type_offset: type_offset + 1,
                data_offset: type_offset + 2,
            }
        })
}

/// Helper function to update packet length fields
fn update_packet_lengths(pkt: &mut mesh_protocol::packet_types::Packet, total_data_len: usize) {
    pkt.head_mut().rf_len = (total_data_len + BLE_HEADER_LEN as usize) as u8;
    pkt.head_mut().dma_len = (total_data_len + DMA_HEADER_EXTRA as usize) as u32;
}

/// Helper function to compact advertisement data by removing invalid manufacturer data
/// Returns the new end position for the compacted data
fn compact_adv_data_removing_invalid_manufacturer(
    pkt: &mut mesh_protocol::packet_types::Packet,
) -> usize {
    if is_adv_data_empty(pkt) {
        return 0;
    }

    let adv_data_len = (pkt.head().rf_len as i8 - BLE_HEADER_LEN as i8) as usize;

    // Process fields in-place using functional iterator patterns
    let data_clone = pkt.adv_ind_module().data;
    let mut write_pos = 0;

    // Use iterator to process non-manufacturer fields
    for (read_offset, field_len, _field_type) in adv_fields_iter(&data_clone, adv_data_len)
        .filter(|(_, _, field_type)| *field_type != ADV_TYPE_MANUFACTURER)
    {
        let field_size = field_len as usize + 1;

        // Copy field to compacted position
        pkt.adv_ind_module_mut().data[write_pos..write_pos + field_size]
            .copy_from_slice(&data_clone[read_offset..read_offset + field_size]);

        write_pos += field_size;
    }

    write_pos
}

/// Sets the mesh network name in BLE advertisement packets
///
/// This function manages the Complete Local Name field (BLE type 0x09) in advertisement
/// packets. It will either update an existing mesh name field or create a new one if
/// none exists, preserving other advertisement data.
///
/// # Arguments
/// * `name` - The mesh network name as a byte slice (typically UTF-8 encoded)
///
/// # Behavior
/// - Finds existing mesh name field or allocates space for a new one
/// - Updates packet length fields automatically
/// - Preserves other advertisement data structures
pub fn set_advertisement_mesh_name(name: &[u8]) {
    let mut pkt_adv = PKT_ADV.lock();

    // Find or allocate space for mesh name field
    let location = find_or_allocate_adv_field(&mut pkt_adv, ADV_TYPE_MESH_NAME);

    // Copy mesh name data to advertisement packet
    pkt_adv.adv_ind_module_mut().data[location.data_offset..location.data_offset + name.len()]
        .copy_from_slice(name);

    // Set length and type fields
    pkt_adv.adv_ind_module_mut().data[location.type_offset] = name.len() as u8 + 1;
    pkt_adv.adv_ind_module_mut().data[location.adv_type_offset] = ADV_TYPE_MESH_NAME;

    // Update packet length fields
    let total_data_len = location.type_offset + name.len() + 2;
    update_packet_lengths(&mut pkt_adv, total_data_len);
}

/// Sets manufacturer-specific data in BLE advertisement packets
///
/// This function manages the Manufacturer Specific Data field (BLE type 0xFF) in
/// advertisement packets. It removes any existing manufacturer data and replaces
/// it with the provided data, preserving all other advertisement fields.
///
/// # Arguments
/// * `data` - The manufacturer-specific payload data (without length/type headers)
///
/// # Behavior
/// - Removes any existing manufacturer data fields
/// - Compacts remaining advertisement data
/// - Appends new manufacturer data with proper BLE formatting
/// - Updates packet length fields automatically
///
/// # BLE Format
/// The data is formatted as: `[Length][Type=0xFF][Data...]`
pub fn set_advertisement_manufacturer_data(data: &[u8]) {
    let mut pkt_adv = PKT_ADV.lock();

    // Compact existing data by removing invalid manufacturer data
    let compacted_len = compact_adv_data_removing_invalid_manufacturer(&mut pkt_adv);

    // Calculate offsets to match original algorithm exactly
    let type_offset = compacted_len;
    let adv_type_offset = compacted_len + 1;
    let data_offset = compacted_len + 2;

    // Copy manufacturer data to advertisement packet
    pkt_adv.adv_ind_module_mut().data[data_offset..data_offset + data.len()].copy_from_slice(data);

    // Set length and type fields
    pkt_adv.adv_ind_module_mut().data[type_offset] = data.len() as u8 + 1;
    pkt_adv.adv_ind_module_mut().data[adv_type_offset] = ADV_TYPE_MANUFACTURER;

    // Update packet length to match original calculation exactly
    // Original: total_len = data.len() + 2 + dest_offset, where dest_offset = data_offset
    let total_len = data.len() + 2 + data_offset;
    pkt_adv.head_mut().dma_len = total_len as u32 + DMA_HEADER_EXTRA;
    pkt_adv.head_mut().rf_len = total_len as u8 + BLE_HEADER_LEN;
}

/// Sets UUID data in BLE advertisement packets at a fixed position
///
/// This function inserts UUID data at byte position 3 in the advertisement packet,
/// which is a protocol-specific requirement for this mesh implementation. It handles
/// both first-time insertion (shifting existing data) and replacement of existing UUID data.
///
/// # Arguments
/// * `uuid_data` - The UUID payload data to insert
///
/// # Behavior
/// - First time: Inserts at position 3, shifts existing data rightward
/// - Subsequent calls: Replaces existing UUID data in-place
/// - Validates that insertion won't exceed maximum advertisement length
/// - Updates packet length fields for first insertion only
///
/// # Protocol Note
/// The fixed position 3 is required by the mesh networking protocol specification.
pub fn set_advertisement_uuid(uuid_data: &[u8]) {
    let mut pkt_adv = PKT_ADV.lock();
    let rf_len = pkt_adv.head().rf_len as usize;

    // Early return pattern with guard clause
    let would_exceed_max = uuid_data.len() as i8 > MAX_ADV_DATA_LEN as i8 - (rf_len as i8);
    if would_exceed_max {
        return;
    }

    const UUID_INSERT_POSITION: usize = 3;
    let mut temp_buffer = [0u8; 31];

    match SET_UUID_FLAG.get() {
        false => {
            // First time: insert and shift existing data
            let existing_payload_len = rf_len.saturating_sub(9);

            // Functional approach to data manipulation
            let (save_range, insert_range, restore_range) = {
                let save_start = UUID_INSERT_POSITION;
                let save_end = save_start + existing_payload_len;
                let insert_start = UUID_INSERT_POSITION;
                let insert_end = insert_start + uuid_data.len();
                let restore_start = insert_end;
                let restore_end = restore_start + existing_payload_len;

                (
                    save_start..save_end,
                    insert_start..insert_end,
                    restore_start..restore_end,
                )
            };

            // Save existing data that will be shifted
            temp_buffer[0..existing_payload_len]
                .copy_from_slice(&pkt_adv.adv_ind_module().data[save_range]);

            // Insert new UUID data and restore shifted data
            pkt_adv.adv_ind_module_mut().data[insert_range].copy_from_slice(uuid_data);
            pkt_adv.adv_ind_module_mut().data[restore_range]
                .copy_from_slice(&temp_buffer[0..existing_payload_len]);

            SET_UUID_FLAG.set(true);

            // Update packet lengths
            let length_increase = uuid_data.len();
            pkt_adv.head_mut().rf_len += length_increase as u8;
            pkt_adv.head_mut().dma_len += length_increase as u32;
        }
        true => {
            // Replace existing UUID data in place
            let replace_range = UUID_INSERT_POSITION..UUID_INSERT_POSITION + uuid_data.len();
            pkt_adv.adv_ind_module_mut().data[replace_range].copy_from_slice(uuid_data);
        }
    }
}

#[cfg(test)]
#[coverage(off)]
mod tests {
    use super::*;

    /// Helper function to reset global state for clean test environment
    fn reset_test_state() {
        SET_UUID_FLAG.set(false);

        // Reset PKT_ADV to a clean state
        critical_section::with(|_| {
            let mut pkt = PKT_ADV.lock();
            pkt.head_mut().dma_len = DMA_HEADER_EXTRA;
            pkt.head_mut().rf_len = BLE_HEADER_LEN;
            pkt.adv_ind_module_mut()
                .data
                .iter_mut()
                .for_each(|b| *b = 0);
        });
    }

    /// Helper function to create a test advertisement packet with specific data
    fn create_test_adv_packet(initial_data: &[u8]) {
        critical_section::with(|_| {
            let mut pkt = PKT_ADV.lock();
            pkt.head_mut().rf_len = BLE_HEADER_LEN + initial_data.len() as u8;
            pkt.head_mut().dma_len = DMA_HEADER_EXTRA + initial_data.len() as u32;
            pkt.adv_ind_module_mut().data[0..initial_data.len()].copy_from_slice(initial_data);
        });
    }

    /// Tests that `adv_fields_iter` stops iterating when a zero-length field is encountered.
    #[test]
    fn test_adv_fields_iter_early_termination_on_zero_length() {
        let data = [0u8; 5];
        let mut iter = adv_fields_iter(&data, data.len());
        assert!(iter.next().is_none());
    }

    /// Tests the RfPower enum values
    ///
    /// Verifies that RF power levels have the expected numeric values
    /// for proper hardware configuration.
    #[test]
    fn test_rf_power_enum_values() {
        assert_eq!(RfPower::Power8dBm as u8, 0);
        assert_eq!(RfPower::Power4dBm as u8, 1);
        assert_eq!(RfPower::Power0dBm as u8, 2);
        assert_eq!(RfPower::PowerNeg4dBm as u8, 3);
        assert_eq!(RfPower::PowerNeg10dBm as u8, 4);
        assert_eq!(RfPower::PowerNeg14dBm as u8, 5);
        assert_eq!(RfPower::PowerNeg20dBm as u8, 6);
        assert_eq!(RfPower::PowerNeg24dBm as u8, 8);
        assert_eq!(RfPower::PowerNeg28dBm as u8, 9);
        assert_eq!(RfPower::PowerNeg30dBm as u8, 10);
        assert_eq!(RfPower::PowerNeg37dBm as u8, 11);
        assert_eq!(RfPower::PowerOff as u8, 16);
    }

    /// Tests set_advertisement_mesh_name with empty advertisement data
    ///
    /// Verifies that the function correctly initializes a new Complete Local Name
    /// field when the advertisement data section is empty.
    #[test]
    fn test_set_adv_mesh_name_empty_data() {
        reset_test_state();

        let mesh_name = b"TestMesh";
        set_advertisement_mesh_name(mesh_name);

        critical_section::with(|_| {
            let pkt = PKT_ADV.lock();

            // Check packet length is updated correctly
            let rf_len = pkt.head().rf_len;
            let dma_len = pkt.head().dma_len;
            assert_eq!(rf_len, BLE_HEADER_LEN + mesh_name.len() as u8 + 2);
            assert_eq!(dma_len, DMA_HEADER_EXTRA + mesh_name.len() as u32 + 2);

            // Check AD structure format
            assert_eq!(pkt.adv_ind_module().data[0], mesh_name.len() as u8 + 1); // Length
            assert_eq!(pkt.adv_ind_module().data[1], ADV_TYPE_MESH_NAME); // Type

            // Check mesh name data
            assert_eq!(
                &pkt.adv_ind_module().data[2..2 + mesh_name.len()],
                mesh_name
            );
        });
    }

    /// Tests set_advertisement_mesh_name with existing mesh name
    ///
    /// Verifies that the function correctly replaces an existing Complete Local Name
    /// field with new data.
    #[test]
    fn test_set_adv_mesh_name_replace_existing() {
        reset_test_state();

        // Set up initial advertisement data with existing mesh name
        let initial_data = [0x05, ADV_TYPE_MESH_NAME, b'O', b'l', b'd', b'1'];
        create_test_adv_packet(&initial_data);

        let new_mesh_name = b"NewMesh";
        set_advertisement_mesh_name(new_mesh_name);

        critical_section::with(|_| {
            let pkt = PKT_ADV.lock();

            // Check packet length is updated correctly
            assert_eq!(
                pkt.head().rf_len,
                BLE_HEADER_LEN + new_mesh_name.len() as u8 + 2
            );

            // Check AD structure format
            assert_eq!(pkt.adv_ind_module().data[0], new_mesh_name.len() as u8 + 1); // Length
            assert_eq!(pkt.adv_ind_module().data[1], ADV_TYPE_MESH_NAME); // Type

            // Check new mesh name data
            assert_eq!(
                &pkt.adv_ind_module().data[2..2 + new_mesh_name.len()],
                new_mesh_name
            );
        });
    }

    /// Tests set_advertisement_mesh_name with existing non-mesh data
    ///
    /// Verifies that the function correctly appends a Complete Local Name field
    /// when other advertisement data exists but no mesh name is present.
    #[test]
    fn test_set_adv_mesh_name_with_other_data() {
        reset_test_state();

        // Set up initial advertisement data with manufacturer data
        let initial_data = [0x05, ADV_TYPE_MANUFACTURER, 0x01, 0x02, 0x03, 0x04];
        create_test_adv_packet(&initial_data);

        let mesh_name = b"Test";
        set_advertisement_mesh_name(mesh_name);

        critical_section::with(|_| {
            let pkt = PKT_ADV.lock();

            // Check that original data is preserved
            assert_eq!(pkt.adv_ind_module().data[0], 0x05);
            assert_eq!(pkt.adv_ind_module().data[1], ADV_TYPE_MANUFACTURER);

            // Check new mesh name is appended
            let mesh_start = 6; // After the initial data
            assert_eq!(
                pkt.adv_ind_module().data[mesh_start],
                mesh_name.len() as u8 + 1
            );
            assert_eq!(
                pkt.adv_ind_module().data[mesh_start + 1],
                ADV_TYPE_MESH_NAME
            );
            assert_eq!(
                &pkt.adv_ind_module().data[mesh_start + 2..mesh_start + 2 + mesh_name.len()],
                mesh_name
            );
        });
    }

    /// Tests set_advertisement_manufacturer_data with empty advertisement data
    ///
    /// Verifies that the function correctly initializes manufacturer-specific data
    /// when the advertisement data section is empty.
    #[test]
    fn test_set_adv_manufacturer_data_empty() {
        reset_test_state();

        let private_data = [0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08];
        set_advertisement_manufacturer_data(&private_data);

        critical_section::with(|_| {
            let pkt = PKT_ADV.lock();

            // Check packet length is updated correctly
            let rf_len = pkt.head().rf_len;
            let dma_len = pkt.head().dma_len;
            assert_eq!(rf_len, BLE_HEADER_LEN + private_data.len() as u8 + 4); // +2 for header + 2 for dest_offset
            assert_eq!(dma_len, DMA_HEADER_EXTRA + private_data.len() as u32 + 4); // +2 for header + 2 for dest_offset

            // Check AD structure format
            assert_eq!(pkt.adv_ind_module().data[0], private_data.len() as u8 + 1); // Length
            assert_eq!(pkt.adv_ind_module().data[1], ADV_TYPE_MANUFACTURER); // Type

            // Check private data
            assert_eq!(
                &pkt.adv_ind_module().data[2..2 + private_data.len()],
                &private_data
            );
        });
    }

    /// Tests set_advertisement_manufacturer_data with existing manufacturer data
    ///
    /// Verifies that the function correctly replaces existing manufacturer data
    /// with the expected length (10 bytes total including type).
    #[test]
    fn test_set_adv_manufacturer_data_replace_existing() {
        reset_test_state();

        // Set up existing manufacturer data with correct length (9 data + 1 type = 10 total)
        let initial_data = [
            0x09,
            ADV_TYPE_MANUFACTURER,
            0xAA,
            0xBB,
            0xCC,
            0xDD,
            0xEE,
            0xFF,
            0x11,
            0x22,
        ];
        create_test_adv_packet(&initial_data);

        let new_private_data = [0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08, 0x09];
        set_advertisement_manufacturer_data(&new_private_data);

        critical_section::with(|_| {
            let pkt = PKT_ADV.lock();

            // Check AD structure format
            assert_eq!(
                pkt.adv_ind_module().data[0],
                new_private_data.len() as u8 + 1
            ); // Length
            assert_eq!(pkt.adv_ind_module().data[1], ADV_TYPE_MANUFACTURER); // Type

            // Check new private data
            assert_eq!(
                &pkt.adv_ind_module().data[2..2 + new_private_data.len()],
                &new_private_data
            );
        });
    }

    /// Tests set_advertisement_manufacturer_data preserving other data
    ///
    /// Verifies that the function preserves other advertisement data structures
    /// while updating only the manufacturer-specific data.
    #[test]
    fn test_set_adv_manufacturer_data_preserve_other() {
        reset_test_state();

        // Set up data with mesh name and wrong-length manufacturer data
        let initial_data = [
            0x05,
            ADV_TYPE_MESH_NAME,
            b'T',
            b'e',
            b's',
            b't', // Mesh name
            0x03,
            ADV_TYPE_MANUFACTURER,
            0xAA,
            0xBB, // Short manufacturer data (will be filtered out)
        ];
        create_test_adv_packet(&initial_data);

        let private_data = [0x01, 0x02, 0x03, 0x04];
        set_advertisement_manufacturer_data(&private_data);

        critical_section::with(|_| {
            let pkt = PKT_ADV.lock();

            // Check that mesh name is preserved
            assert_eq!(pkt.adv_ind_module().data[0], 0x05);
            assert_eq!(pkt.adv_ind_module().data[1], ADV_TYPE_MESH_NAME);
            assert_eq!(&pkt.adv_ind_module().data[2..6], b"Test");

            // Check new manufacturer data is appended
            assert_eq!(pkt.adv_ind_module().data[6], private_data.len() as u8 + 1);
            assert_eq!(pkt.adv_ind_module().data[7], ADV_TYPE_MANUFACTURER);
            assert_eq!(
                &pkt.adv_ind_module().data[8..8 + private_data.len()],
                &private_data
            );
        });
    }

    /// Tests set_advertisement_uuid first time setting
    ///
    /// Verifies that UUID data is correctly inserted at position 3 and existing
    /// payload is shifted when UUID is set for the first time.
    #[test]
    fn test_set_adv_uuid_data_first_time() {
        reset_test_state();

        // Set up existing advertisement data
        let initial_data = [0x05, ADV_TYPE_MESH_NAME, b'T', b'e', b's', b't'];
        create_test_adv_packet(&initial_data);

        let uuid_data = [0x01, 0x02, 0x03, 0x04];
        set_advertisement_uuid(&uuid_data);

        critical_section::with(|_| {
            let pkt = PKT_ADV.lock();

            // Check UUID flag is set
            assert!(SET_UUID_FLAG.get());

            // Check packet length is updated
            assert_eq!(
                pkt.head().rf_len,
                BLE_HEADER_LEN + initial_data.len() as u8 + uuid_data.len() as u8
            );

            // Check that first 3 bytes are preserved
            assert_eq!(&pkt.adv_ind_module().data[0..3], &initial_data[0..3]);

            // Check UUID data is inserted at position 3
            assert_eq!(
                &pkt.adv_ind_module().data[3..3 + uuid_data.len()],
                &uuid_data
            );

            // Check that remaining data is shifted
            let remaining_start = 3 + uuid_data.len();
            assert_eq!(
                &pkt.adv_ind_module().data[remaining_start..remaining_start + 3],
                &initial_data[3..6]
            );
        });
    }

    /// Tests set_advertisement_uuid replacing existing UUID
    ///
    /// Verifies that existing UUID data is correctly replaced when UUID flag
    /// is already set.
    #[test]
    fn test_set_adv_uuid_data_replace_existing() {
        reset_test_state();
        SET_UUID_FLAG.set(true);

        // Set up data with existing UUID section
        let initial_data = [0x05, 0x09, 0x06, 0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0xFF]; // UUID at position 3-8
        create_test_adv_packet(&initial_data);

        let new_uuid_data = [0x11, 0x22, 0x33, 0x44, 0x55, 0x66];
        set_advertisement_uuid(&new_uuid_data);

        critical_section::with(|_| {
            let pkt = PKT_ADV.lock();

            // Check that first 3 bytes are preserved
            assert_eq!(&pkt.adv_ind_module().data[0..3], &initial_data[0..3]);

            // Check new UUID data replaces old
            assert_eq!(
                &pkt.adv_ind_module().data[3..3 + new_uuid_data.len()],
                &new_uuid_data
            );
        });
    }

    /// Tests set_advertisement_uuid exceeding maximum length
    ///
    /// Verifies that the function correctly handles cases where adding UUID data
    /// would exceed the maximum advertisement data length.
    #[test]
    fn test_set_adv_uuid_data_max_length_exceeded() {
        reset_test_state();

        // Create data that would exceed max length when UUID is added
        let large_data = [0x42; 28]; // Close to max length (31 - 3 = 28 to leave room for UUID header)
        create_test_adv_packet(&large_data);

        let uuid_data = [0x01, 0x02, 0x03, 0x04, 0x05];
        set_advertisement_uuid(&uuid_data);

        critical_section::with(|_| {
            let pkt = PKT_ADV.lock();

            // UUID flag should not be set
            assert!(!SET_UUID_FLAG.get());

            // Data should remain unchanged
            assert_eq!(pkt.head().rf_len, BLE_HEADER_LEN + large_data.len() as u8);
            assert_eq!(&pkt.adv_ind_module().data[0..large_data.len()], &large_data);
        });
    }
}
