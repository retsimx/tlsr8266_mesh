//! This fixture product's identity, mesh credentials and hardware claims.
//!
//! Every value here is the fixture's own: the manufacturer, model and device
//! name are visibly not the lamp's, so an image of this product is
//! identifiable on the wire and in a flash dump. The manufacturer id, product
//! id and MAC the platform advertises all come from these values, and the mesh
//! credentials are likewise this product's, not the deployed lamp's.
//!
//! Flash addresses are not configuration: `tlsr8266_platform::config::FLASH_MAP`
//! is their one source.

use tlsr8266_platform::config::{claims_are_valid, PeripheralClaim, PeripheralId};

/// The GATT device name the platform serves for this product.
pub const DEVICE_NAME: &[u8] = b"Fixture Switch";

/// The product's manufacturer and model, carried in the firmware identity.
///
/// Both strings reach the wire: the Device Information service serves them
/// directly, handle 11 (0x2A29) returning [`MANUFACTURER`] and handle 13
/// (0x2A24) returning [`MODEL`], each clamped to its characteristic's maximum
/// length (16 and 12 bytes).
pub const MANUFACTURER: &str = "Fixture Devices";
pub const MODEL: &str = "FS-1";

// The model characteristic clamps at 12 bytes, so a longer string would be
// served truncated instead of failing at review time.
const _: () = assert!(MODEL.len() <= 12);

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
/// Each product declares its cadence next to its boot code; the platform slice
/// only requires that it is called at least every 10 ms.
pub const LOOP_INTERVAL_US: u64 = 10_000;

// --- Hardware claims ------------------------------------------------------

/// The hardware this product drives, proved at compile time.
///
/// TMR1 is the one peripheral the platform leaves to a product (TMR0 is the
/// platform time base, the UART and flash SPI are platform-reserved), and the
/// platform's boot IRQ mask enables only the RF real-time source, so TMR1 stays
/// masked until a product unmasks it. The switch claims the timer but enables no
/// interrupt and programs no transition tick: a two-command switch has nothing
/// to step at 120 Hz, so the claim documents the reservation only.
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
    };

/// The default mesh credentials the platform seeds its pairing buffers from.
pub const MESH_DEFAULTS: tlsr8266_platform::config::MeshDefaults =
    tlsr8266_platform::config::MeshDefaults {
        name: MESH_NAME,
        pwd: MESH_PWD,
        pwd_encode_sk: MESH_PWD_ENCODE_SK,
        ltk: MESH_LTK,
        out_of_mesh_name: OUT_OF_MESH,
        pair_valid_flag: PAIR_VALID_FLAG,
    };
