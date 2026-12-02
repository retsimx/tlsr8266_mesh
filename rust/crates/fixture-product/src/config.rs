//! This fixture product's identity, mesh credentials and hardware claims.
//!
//! Every value here is the fixture's own: the manufacturer, model and device
//! name are visibly not the lamp's, so an image of this product is
//! identifiable on the wire and in a flash dump. The mesh credentials are
//! likewise this product's, not the deployed lamp's.
//!
//! Flash addresses are not configuration: `tlsr8266_platform::config::FLASH_MAP`
//! is their one source.

use tlsr8266_platform::config::{claims_are_valid, PeripheralClaim, PeripheralId};

/// The GATT device name the platform serves for this product.
pub const DEVICE_NAME: &[u8] = b"Fixture Switch";

/// The product's manufacturer and model, carried in the firmware identity.
pub const MANUFACTURER: &str = "Fixture Devices";
pub const MODEL: &str = "FS-1";

/// Capability flags carried in the firmware identity.
///
/// The deployed protocol negotiates no capability bits, so the word is zero
/// rather than guessed.
pub const CAPABILITIES: u16 = 0;

/// Vendor id stamped on this product's frames: distinct from the lamp's 0x0211.
pub const VENDOR_ID: u16 = 0x02A5;

/// The product id inside this vendor's namespace.
pub const PRODUCT_ID: u16 = 1;

// --- Mesh credentials -----------------------------------------------------

/// 0~MAX_MESH_NAME_LEN bytes.
pub const MESH_NAME: &str = "fixture_mesh";
/// Max 16 bytes.
pub const MESH_PWD: &str = "fx";
/// Max 16 bytes.
pub const MESH_PWD_ENCODE_SK: &str = "FIXTURE_SK_16BYT";
/// Max 16 bytes, random data from master.
pub const MESH_LTK: [u8; 16] = [
    0x1a, 0x2b, 0x3c, 0x4d, 0x5e, 0x6f, 0x70, 0x81, 0x92, 0xa3, 0xb4, 0xc5, 0xd6, 0xe7, 0xf8, 0x09,
];

/// The out-of-mesh network name a freshly erased device advertises.
pub const OUT_OF_MESH: &str = "fixture_mesh";

/// The pairing-valid sentinel is a wire contract shared with the master, so it
/// keeps the deployed value rather than becoming product identity.
pub const PAIR_VALID_FLAG: u8 = 0xFA;

// --- Main loop ------------------------------------------------------------

/// This product's own main-loop cadence: 10 ms.
///
/// The lamp's cadence lives in the radio crate; a product that owns no
/// transitions decides its own.
pub const LOOP_INTERVAL_US: u64 = 10_000;

// --- Hardware claims ------------------------------------------------------

/// The hardware this product drives, proved at compile time.
///
/// TMR1 is the one peripheral the platform leaves to a product (TMR0 is the
/// platform time base, the UART and flash SPI are platform-reserved). The
/// switch owns the timer but programs no transition tick: a two-command switch
/// has nothing to step at 120 Hz, so the claim documents the reservation
/// without an interrupt source.
pub const PERIPHERAL_CLAIMS: &[PeripheralClaim] = &[PeripheralClaim {
    id: PeripheralId::Tmr1,
    note: "product-owned timer; the switch programs no transition tick",
}];

// The claim proof: every unit above is product-available and none is repeated.
// A reserved claim (TMR0, UART, flash SPI, ...) or a duplicate fails the build
// here rather than at runtime.
const _: () = assert!(claims_are_valid(PERIPHERAL_CLAIMS));

// --- Platform installs ----------------------------------------------------

/// The firmware identity the platform stamps on this image.
pub const FIRMWARE_IDENTITY: tlsr8266_platform::config::FirmwareIdentity =
    tlsr8266_platform::config::FirmwareIdentity {
        vendor_id: VENDOR_ID,
        product_id: PRODUCT_ID,
        firmware_version: crate::version::BUILD_VERSION,
        manufacturer: MANUFACTURER,
        model: MODEL,
        name: DEVICE_NAME,
        capabilities: CAPABILITIES,
    };

/// The board configuration the radio layer runs with.
pub const RADIO_CONFIG: tlsr8266_radio::RadioConfig = tlsr8266_radio::RadioConfig {
    vendor_id: VENDOR_ID,
    default_mesh_name: MESH_NAME,
    default_mesh_pwd: MESH_PWD,
    default_mesh_pwd_encode_sk: MESH_PWD_ENCODE_SK,
    default_mesh_ltk: MESH_LTK,
    out_of_mesh_name: OUT_OF_MESH,
    pair_valid_flag: PAIR_VALID_FLAG,
};
