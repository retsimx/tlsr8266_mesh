//! Platform-owned value storage for the legacy GATT profile.
//!
//! The deployed profile serves the product's device name, the mesh network name
//! (the manufacturer-name characteristic), one build-version word, one CCCD and
//! the mesh-status / SPP / OTA / pair values. They live here, in the platform,
//! because none of them is a radio concern: the radio only moves bytes over the
//! air, while the platform decides what those bytes are.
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
/// Maximum manufacturer-name value (the mesh network name is 16 bytes).
pub(super) const MANU_NAME_MAX: usize = 16;
/// Firmware-revision value: the little-endian build-version word.
pub(super) const FW_REVISION_MAX: usize = 4;
/// Model-number value (GATT handle 13). Static, so a `const`.
pub(super) const MODEL_ID_VALUE: &[u8] = b"model id 123";
/// OTA attribute value: the legacy "continue" filler.
pub(super) const OTA_VALUE: [u8; 16] = [0xe0; 16];
/// Pair attribute value: the legacy "continue" filler.
pub(super) const PAIR_VALUE: [u8; 16] = [0xe0; 16];

const DEV_NAME_DEFAULT: [u8; DEV_NAME_MAX] = *b"Telink tLight\0\0\0\0\0\0";
const DEV_NAME_DEFAULT_LEN: u8 = 13;
const MANU_NAME_DEFAULT: [u8; MANU_NAME_MAX] = *b"out_of_mesh\0\0\0\0\0";
const MANU_NAME_DEFAULT_LEN: u8 = 11;
const CCCD_DEFAULT: [u8; 2] = [0x01, 0x00];

/// Device-name value (GATT handle 3).
static DEV_NAME_BUF: CriticalSectionMutex<[u8; DEV_NAME_MAX]> =
    CriticalSectionMutex::new(DEV_NAME_DEFAULT);
static DEV_NAME_LEN: AtomicU8 = AtomicU8::new(DEV_NAME_DEFAULT_LEN);

/// Manufacturer-name value (GATT handle 11), i.e. the mesh network name.
static MANU_NAME_BUF: CriticalSectionMutex<[u8; MANU_NAME_MAX]> =
    CriticalSectionMutex::new(MANU_NAME_DEFAULT);
static MANU_NAME_LEN: AtomicU8 = AtomicU8::new(MANU_NAME_DEFAULT_LEN);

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
/// The device name and the firmware version come from the installed
/// [`FirmwareIdentity`], clamped to their 19- and 4-byte slots. The
/// manufacturer-name value (GATT handle 11) is the mesh network name in the
/// deployed profile, so it keeps coming from the radio configuration with its
/// 16-byte clamp; the model-number value (handle 13) is a static profile
/// constant. No other attribute is populated, and the served bytes are
/// unchanged from the pre-platform profile.
///
/// Strings are zero padded, so the served length and the buffer contents can
/// never disagree. Each lock is held for exactly one copy, so no
/// interrupt-masking lock outlives this call.
pub fn seed_identity(identity: &FirmwareIdentity, cfg: &tlsr8266_radio::RadioConfig) {
    let device_name = &identity.name[..identity.name.len().min(DEV_NAME_MAX)];
    {
        let mut buf = DEV_NAME_BUF.lock();
        buf.fill(0);
        buf[..device_name.len()].copy_from_slice(device_name);
    }
    DEV_NAME_LEN.store(device_name.len() as u8, Ordering::Relaxed);

    let mesh_name_bytes = cfg.default_mesh_name.as_bytes();
    let mesh_name = &mesh_name_bytes[..mesh_name_bytes.len().min(MANU_NAME_MAX)];
    {
        let mut buf = MANU_NAME_BUF.lock();
        buf.fill(0);
        buf[..mesh_name.len()].copy_from_slice(mesh_name);
    }
    MANU_NAME_LEN.store(mesh_name.len() as u8, Ordering::Relaxed);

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
    MANU_NAME_BUF.lock().copy_from_slice(&MANU_NAME_DEFAULT);
    MANU_NAME_LEN.store(MANU_NAME_DEFAULT_LEN, Ordering::Relaxed);
    FW_REVISION_BUF.lock().fill(0);
    CCCD_VALUE.lock().copy_from_slice(&CCCD_DEFAULT);
    STATUS_BUF.lock().fill(0);
    SPP_COMMAND_BUF.lock().fill(0);
}

/// Seed the SPP command value so a host test can prove consume-on-read.
#[cfg(not(target_os = "none"))]
pub fn set_spp_command_for_test(bytes: &[u8]) {
    let mut buf = SPP_COMMAND_BUF.lock();
    let len = bytes.len().min(buf.len());
    buf[..len].copy_from_slice(&bytes[..len]);
}
