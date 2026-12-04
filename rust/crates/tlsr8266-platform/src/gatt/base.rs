//! Platform-owned value storage for the legacy GATT profile.
//!
//! The deployed profile serves the product's device name, manufacturer name,
//! model number, one build-version word, one CCCD and the mesh-status / SPP /
//! OTA / pair values. They live here, in the platform, because none of them is
//! a radio concern: the radio only moves bytes over the air, while the platform
//! decides what those bytes are.
//!
//! Every string is stored zero padded together with its served length, so the
//! bytes and the length can never disagree. Each lock is held for exactly one
//! copy, so no interrupt-masking lock outlives a call.

use core::sync::atomic::{AtomicU8, Ordering};

use tlsr8266_hal::common::sync::CriticalSectionMutex;

use crate::config::FirmwareIdentity;

/// Maximum device-name value: the ReadByType response value slot starts at
/// offset 3 of a 22-byte array, so 19 bytes is the largest that always fits.
pub(super) const DEV_NAME_MAX: usize = 19;
/// Maximum manufacturer-name value (the deployed DIS `max_len`).
pub(super) const MANU_NAME_MAX: usize = 16;
/// Firmware-revision value: the little-endian build-version word.
pub(super) const FW_REVISION_MAX: usize = 4;
/// Maximum model-number value (GATT handle 13, the deployed `max_len`).
pub(super) const MODEL_MAX: usize = 12;
/// OTA attribute value: the legacy "continue" filler.
pub(super) const OTA_VALUE: [u8; 16] = [0xe0; 16];
/// Pair attribute value: the legacy "continue" filler.
pub(super) const PAIR_VALUE: [u8; 16] = [0xe0; 16];

const DEV_NAME_DEFAULT: [u8; DEV_NAME_MAX] = *b"Telink tLight\0\0\0\0\0\0";
const DEV_NAME_DEFAULT_LEN: u8 = 13;
const CCCD_DEFAULT: [u8; 2] = [0x01, 0x00];

/// Device-name value (GATT handle 3).
static DEV_NAME_BUF: CriticalSectionMutex<[u8; DEV_NAME_MAX]> =
    CriticalSectionMutex::new(DEV_NAME_DEFAULT);
static DEV_NAME_LEN: AtomicU8 = AtomicU8::new(DEV_NAME_DEFAULT_LEN);

/// Manufacturer-name value (GATT handle 11), the product's DIS string.
static MANU_NAME_BUF: CriticalSectionMutex<[u8; MANU_NAME_MAX]> =
    CriticalSectionMutex::new([0; MANU_NAME_MAX]);
static MANU_NAME_LEN: AtomicU8 = AtomicU8::new(0);

/// Model-number value (GATT handle 13), the product's DIS string.
static MODEL_BUF: CriticalSectionMutex<[u8; MODEL_MAX]> = CriticalSectionMutex::new([0; MODEL_MAX]);
static MODEL_LEN: AtomicU8 = AtomicU8::new(0);

/// Firmware-revision value (GATT handle 9), the build-version word.
static FW_REVISION_BUF: CriticalSectionMutex<[u8; FW_REVISION_MAX]> =
    CriticalSectionMutex::new([0; FW_REVISION_MAX]);

/// The one deployed CCCD (GATT handle 19), seeded enabled as the fixture says.
static CCCD_VALUE: CriticalSectionMutex<[u8; 2]> = CriticalSectionMutex::new(CCCD_DEFAULT);

/// Mesh-status value (GATT handle 18): the first byte is the reported status.
static STATUS_BUF: CriticalSectionMutex<[u8; 4]> = CriticalSectionMutex::new([0; 4]);

/// Client → server SPP value (GATT handle 21), consumed by an ordinary read.
static SPP_COMMAND_BUF: CriticalSectionMutex<[u8; 16]> = CriticalSectionMutex::new([0; 16]);

/// Copy `value` into the caller's slot and report how many bytes were served.
fn copy(out: &mut [u8], value: &[u8]) -> u8 {
    let len = value.len().min(out.len()).min(u8::MAX as usize);
    out[..len].copy_from_slice(&value[..len]);
    len as u8
}

pub(super) fn read_device_name(out: &mut [u8]) -> u8 {
    let len = DEV_NAME_LEN.load(Ordering::Relaxed) as usize;
    copy(out, &DEV_NAME_BUF.lock()[..len.min(DEV_NAME_MAX)])
}

pub(super) fn read_manufacturer_name(out: &mut [u8]) -> u8 {
    let len = MANU_NAME_LEN.load(Ordering::Relaxed) as usize;
    copy(out, &MANU_NAME_BUF.lock()[..len.min(MANU_NAME_MAX)])
}

pub(super) fn read_firmware_version(out: &mut [u8]) -> u8 {
    copy(out, &FW_REVISION_BUF.lock()[..])
}

pub(super) fn read_model_number(out: &mut [u8]) -> u8 {
    let len = MODEL_LEN.load(Ordering::Relaxed) as usize;
    copy(out, &MODEL_BUF.lock()[..len.min(MODEL_MAX)])
}

pub(super) fn read_cccd(out: &mut [u8]) -> u8 {
    copy(out, &CCCD_VALUE.lock()[..])
}

pub(super) fn store_cccd(payload: &[u8]) {
    CCCD_VALUE.lock().copy_from_slice(&payload[..2]);
}

pub(super) fn read_status(out: &mut [u8]) -> u8 {
    copy(out, &STATUS_BUF.lock()[..1])
}

pub(super) fn store_status(payload: &[u8]) {
    let len = payload.len().min(4);
    if len > 0 {
        STATUS_BUF.lock()[..len].copy_from_slice(&payload[..len]);
    }
}

/// Serve the client → server SPP value; `consume` zeroes it after copying.
pub(super) fn read_spp_command(out: &mut [u8], consume: bool) -> u8 {
    let mut value = SPP_COMMAND_BUF.lock();
    let len = copy(out, &value[..]);
    if consume {
        value.fill(0);
    }
    len
}

/// Copy the identity-driven GATT values into their SRAM buffers.
///
/// The device name, manufacturer name, model number and firmware version all
/// come from the installed [`FirmwareIdentity`], clamped to their 19-, 16-, 12-
/// and 4-byte slots. No other attribute is populated: the DIS Hardware
/// Revision and the GAP appearance keep their deployed profile constants.
///
/// Strings are zero padded, so the served length and the buffer contents can
/// never disagree. Each lock is held for exactly one copy, so no
/// interrupt-masking lock outlives this call.
pub fn seed_identity(identity: &FirmwareIdentity) {
    let device_name = &identity.name[..identity.name.len().min(DEV_NAME_MAX)];
    {
        let mut buf = DEV_NAME_BUF.lock();
        buf.fill(0);
        buf[..device_name.len()].copy_from_slice(device_name);
    }
    DEV_NAME_LEN.store(device_name.len() as u8, Ordering::Relaxed);

    let manufacturer = identity.manufacturer.as_bytes();
    let manufacturer = &manufacturer[..manufacturer.len().min(MANU_NAME_MAX)];
    {
        let mut buf = MANU_NAME_BUF.lock();
        buf.fill(0);
        buf[..manufacturer.len()].copy_from_slice(manufacturer);
    }
    MANU_NAME_LEN.store(manufacturer.len() as u8, Ordering::Relaxed);

    let model = identity.model.as_bytes();
    let model = &model[..model.len().min(MODEL_MAX)];
    {
        let mut buf = MODEL_BUF.lock();
        buf.fill(0);
        buf[..model.len()].copy_from_slice(model);
    }
    MODEL_LEN.store(model.len() as u8, Ordering::Relaxed);

    FW_REVISION_BUF
        .lock()
        .copy_from_slice(&identity.firmware_version.to_le_bytes());
}

/// Restore every value in this module to its power-on value.
///
/// Host tests run in one process, so the globals would otherwise leak state
/// from one test into the next. There is no production cost.
#[cfg(test)]
pub(crate) fn reset_identity_for_test() {
    DEV_NAME_BUF.lock().copy_from_slice(&DEV_NAME_DEFAULT);
    DEV_NAME_LEN.store(DEV_NAME_DEFAULT_LEN, Ordering::Relaxed);
    MANU_NAME_BUF.lock().fill(0);
    MANU_NAME_LEN.store(0, Ordering::Relaxed);
    MODEL_BUF.lock().fill(0);
    MODEL_LEN.store(0, Ordering::Relaxed);
    FW_REVISION_BUF.lock().fill(0);
    CCCD_VALUE.lock().copy_from_slice(&CCCD_DEFAULT);
    STATUS_BUF.lock().fill(0);
    SPP_COMMAND_BUF.lock().fill(0);
}

/// Seed the SPP command value so a host test can prove consume-on-read.
#[cfg(not(target_os = "none"))]
#[doc(hidden)]
pub fn set_spp_command_for_test(bytes: &[u8]) {
    let mut buf = SPP_COMMAND_BUF.lock();
    let len = bytes.len().min(buf.len());
    buf[..len].copy_from_slice(&bytes[..len]);
}
