//! The deployed 28-handle Telink GATT profile, byte for byte.
//!
//! Rows 1–6 are the GAP service, 7–15 the Device Information service and 16–28
//! the Telink SPP service. Handle numbers, UUIDs, properties, lengths and
//! maximum lengths are the values `tests/fixtures/gatt_compat.txt` pins; the
//! fixture is a contract, so this table must change with it, never before it.
//!
//! Bindings are typed: declarations and fixed values are `Static` /
//! `ConstValue`, while every value the platform owns (identity, status, CCCD,
//! SPP, OTA, pair) is a `Platform` id the backend matches directly.

use tlsr8266_radio::AttrPermissions;

use mesh_protocol::service::{
    TELINK_SPP_DATA_CLIENT2SERVER, TELINK_SPP_DATA_OTA, TELINK_SPP_DATA_PAIR,
    TELINK_SPP_DATA_SERVER2CLIENT, TELINK_SPP_UUID_SERVICE,
};

// Characteristic properties (the deployed table declares only these).
/// Characteristic property: readable (`0x02`). First of the `CHAR_PROP_*` group.
///
/// # Contract
///
/// - **Owner**: platform; the `CHAR_PROP_*` group is every property bit the validator accepts.
/// - **Context**: compile time; any context may read them.
/// - **Blocking**: n/a — constants.
/// - **Allocation**: n/a — constants.
/// - **Errors**: n/a — a bit outside the group in a product declaration fails the build
///   (validator rule 4).
/// - **Mutates**: n/a — constants.
pub const CHAR_PROP_READ: u8 = 0x02;
pub const CHAR_PROP_WRITE_WITHOUT_RSP: u8 = 0x04;
pub const CHAR_PROP_WRITE: u8 = 0x08;
pub const CHAR_PROP_NOTIFY: u8 = 0x10;

// Attribute UUIDs used by the deployed table.
/// Primary Service declaration type (`0x2800`). First of the `GATT_UUID_*` group.
///
/// # Contract
///
/// - **Owner**: platform; the `GATT_UUID_*` group is the 16-bit attribute types a product row
///   uses (service, declaration, CCCD).
/// - **Context**: compile time; any context may read them.
/// - **Blocking**: n/a — constants.
/// - **Allocation**: n/a — constants.
/// - **Errors**: n/a — a product row with the wrong type UUID fails the build (validator
///   rules 5 and 6).
/// - **Mutates**: n/a — constants.
pub const GATT_UUID_PRIMARY_SERVICE: u16 = 0x2800;
pub const GATT_UUID_CHARACTER: u16 = 0x2803;
pub(super) const GATT_UUID_CHAR_USER_DESC: u16 = 0x2901;
pub const GATT_UUID_CLIENT_CHAR_CFG: u16 = 0x2902;
pub(super) const GATT_UUID_DEVICE_NAME: u16 = 0x2a00;
pub(super) const GATT_UUID_APPEARANCE: u16 = 0x2a01;
pub(super) const CHARACTERISTIC_UUID_FW_REVISION_STRING: u16 = 0x2a26;
pub(super) const CHARACTERISTIC_UUID_MANU_NAME_STRING: u16 = 0x2a29;
pub(super) const CHARACTERISTIC_UUID_MODEL_NUM_STRING: u16 = 0x2a24;
pub(super) const CHARACTERISTIC_UUID_HW_REVISION_STRING: u16 = 0x2a27;

pub(super) const GAP_SERVICE_VALUE: [u8; 2] = [0x00, 0x18];
pub(super) const DEV_INFO_SERVICE_VALUE: [u8; 2] = [0x0a, 0x18];
pub(super) const APPEARANCE_VALUE: [u8; 2] = [0x00, 0x00];
pub(super) const HW_REVISION_VALUE: [u8; 4] = [0x22, 0x22, 0x22, 0x22];

pub(super) static TELINK_SPP_SERVICE_UUID: [u8; 16] = TELINK_SPP_UUID_SERVICE;
pub(super) static TELINK_SPP_DATA_SERVER2CLIENT_UUID: [u8; 16] = TELINK_SPP_DATA_SERVER2CLIENT;
pub(super) static TELINK_SPP_DATA_CLIENT2SERVER_UUID: [u8; 16] = TELINK_SPP_DATA_CLIENT2SERVER;
pub(super) static TELINK_SPP_DATA_OTA_UUID: [u8; 16] = TELINK_SPP_DATA_OTA;
pub(super) static TELINK_SPP_DATA_PAIR_UUID: [u8; 16] = TELINK_SPP_DATA_PAIR;

/// Status characteristic: readable, writable with response, notifiable.
pub(super) const STATUS_PROPERTIES: u8 = CHAR_PROP_READ | CHAR_PROP_WRITE | CHAR_PROP_NOTIFY;
/// Client → server SPP: either write kind reaches the bridge.
pub(super) const CLIENT2SERVER_PROPERTIES: u8 =
    CHAR_PROP_READ | CHAR_PROP_WRITE | CHAR_PROP_WRITE_WITHOUT_RSP;
/// OTA: the phone writes without a response.
pub(super) const OTA_PROPERTIES: u8 = CHAR_PROP_READ | CHAR_PROP_WRITE_WITHOUT_RSP;
/// Pair: readable, writable with response.
pub(super) const PAIR_PROPERTIES: u8 = CHAR_PROP_READ | CHAR_PROP_WRITE;

pub(super) const READ_ONLY: AttrPermissions = AttrPermissions {
    read: true,
    write: false,
    write_without_rsp: false,
};

pub(super) const READ_WRITE: AttrPermissions = AttrPermissions {
    read: true,
    write: true,
    write_without_rsp: false,
};

pub(super) const READ_WRITE_WITHOUT_RSP: AttrPermissions = AttrPermissions {
    read: true,
    write: true,
    write_without_rsp: true,
};

pub(super) const READ_WRITE_COMMAND: AttrPermissions = AttrPermissions {
    read: true,
    write: false,
    write_without_rsp: true,
};

/// The deployed 28-entry platform slice for one product id type.
///
/// This has to be a macro that expands to struct literals. The table is generic
/// over the product id type, and a generic `const fn` that returns the array
/// cannot be referenced as a `'static` slice from an associated const: the
/// compiler cannot prove the generic product id has no interior mutability, so
/// `&Self::LEGACY_ATTRS` is rejected with `E0492`. A literal array promotes.
///
/// Every path is absolute so the expansion does not depend on what the call
/// site has imported.
macro_rules! legacy_attrs {
    () => {
        [
            // 1: GAP service, handles 1..=6.
            ::tlsr8266_radio::CompiledAttr {
                role: ::tlsr8266_radio::AttrRole::PrimaryService { end_handle: 6 },
                uuid: ::tlsr8266_radio::AttrUuid::Uuid16(
                    $crate::gatt::legacy_telink::GATT_UUID_PRIMARY_SERVICE,
                ),
                len: 2,
                max_len: 2,
                binding: $crate::gatt::AttrBinding::ConstValue(
                    &$crate::gatt::legacy_telink::GAP_SERVICE_VALUE,
                ),
            },
            // 2: Device Name declaration.
            ::tlsr8266_radio::CompiledAttr {
                role: ::tlsr8266_radio::AttrRole::CharacteristicDecl {
                    properties: $crate::gatt::legacy_telink::CHAR_PROP_READ,
                    value_handle: 3,
                },
                uuid: ::tlsr8266_radio::AttrUuid::Uuid16(
                    $crate::gatt::legacy_telink::GATT_UUID_CHARACTER,
                ),
                len: 1,
                max_len: 1,
                binding: $crate::gatt::AttrBinding::Static,
            },
            // 3: Device Name.
            ::tlsr8266_radio::CompiledAttr {
                role: ::tlsr8266_radio::AttrRole::CharacteristicValue {
                    permissions: $crate::gatt::legacy_telink::READ_ONLY,
                },
                uuid: ::tlsr8266_radio::AttrUuid::Uuid16(
                    $crate::gatt::legacy_telink::GATT_UUID_DEVICE_NAME,
                ),
                len: 13,
                max_len: 19,
                binding: $crate::gatt::AttrBinding::Platform(
                    $crate::gatt::PlatformAttrId::DeviceName,
                ),
            },
            // 4: Device Name user description.
            ::tlsr8266_radio::CompiledAttr {
                role: ::tlsr8266_radio::AttrRole::Descriptor {
                    permissions: $crate::gatt::legacy_telink::READ_ONLY,
                },
                uuid: ::tlsr8266_radio::AttrUuid::Uuid16(
                    $crate::gatt::legacy_telink::GATT_UUID_CHAR_USER_DESC,
                ),
                len: 7,
                max_len: 7,
                binding: $crate::gatt::AttrBinding::ConstValue(b"DevName"),
            },
            // 5: Appearance declaration.
            ::tlsr8266_radio::CompiledAttr {
                role: ::tlsr8266_radio::AttrRole::CharacteristicDecl {
                    properties: $crate::gatt::legacy_telink::CHAR_PROP_READ,
                    value_handle: 6,
                },
                uuid: ::tlsr8266_radio::AttrUuid::Uuid16(
                    $crate::gatt::legacy_telink::GATT_UUID_CHARACTER,
                ),
                len: 1,
                max_len: 1,
                binding: $crate::gatt::AttrBinding::Static,
            },
            // 6: Appearance.
            ::tlsr8266_radio::CompiledAttr {
                role: ::tlsr8266_radio::AttrRole::CharacteristicValue {
                    permissions: $crate::gatt::legacy_telink::READ_ONLY,
                },
                uuid: ::tlsr8266_radio::AttrUuid::Uuid16(
                    $crate::gatt::legacy_telink::GATT_UUID_APPEARANCE,
                ),
                len: 2,
                max_len: 2,
                binding: $crate::gatt::AttrBinding::ConstValue(
                    &$crate::gatt::legacy_telink::APPEARANCE_VALUE,
                ),
            },
            // 7: Device Information service, handles 7..=9.
            ::tlsr8266_radio::CompiledAttr {
                role: ::tlsr8266_radio::AttrRole::PrimaryService { end_handle: 9 },
                uuid: ::tlsr8266_radio::AttrUuid::Uuid16(
                    $crate::gatt::legacy_telink::GATT_UUID_PRIMARY_SERVICE,
                ),
                len: 2,
                max_len: 2,
                binding: $crate::gatt::AttrBinding::ConstValue(
                    &$crate::gatt::legacy_telink::DEV_INFO_SERVICE_VALUE,
                ),
            },
            // 8: Firmware Revision declaration.
            ::tlsr8266_radio::CompiledAttr {
                role: ::tlsr8266_radio::AttrRole::CharacteristicDecl {
                    properties: $crate::gatt::legacy_telink::CHAR_PROP_READ,
                    value_handle: 9,
                },
                uuid: ::tlsr8266_radio::AttrUuid::Uuid16(
                    $crate::gatt::legacy_telink::GATT_UUID_CHARACTER,
                ),
                len: 1,
                max_len: 1,
                binding: $crate::gatt::AttrBinding::Static,
            },
            // 9: Firmware Revision.
            ::tlsr8266_radio::CompiledAttr {
                role: ::tlsr8266_radio::AttrRole::CharacteristicValue {
                    permissions: $crate::gatt::legacy_telink::READ_ONLY,
                },
                uuid: ::tlsr8266_radio::AttrUuid::Uuid16(
                    $crate::gatt::legacy_telink::CHARACTERISTIC_UUID_FW_REVISION_STRING,
                ),
                len: 4,
                max_len: 4,
                binding: $crate::gatt::AttrBinding::Platform(
                    $crate::gatt::PlatformAttrId::FirmwareVersion,
                ),
            },
            // 10: Manufacturer Name declaration.
            ::tlsr8266_radio::CompiledAttr {
                role: ::tlsr8266_radio::AttrRole::CharacteristicDecl {
                    properties: $crate::gatt::legacy_telink::CHAR_PROP_READ,
                    value_handle: 11,
                },
                uuid: ::tlsr8266_radio::AttrUuid::Uuid16(
                    $crate::gatt::legacy_telink::GATT_UUID_CHARACTER,
                ),
                len: 1,
                max_len: 1,
                binding: $crate::gatt::AttrBinding::Static,
            },
            // 11: Manufacturer Name.
            ::tlsr8266_radio::CompiledAttr {
                role: ::tlsr8266_radio::AttrRole::CharacteristicValue {
                    permissions: $crate::gatt::legacy_telink::READ_ONLY,
                },
                uuid: ::tlsr8266_radio::AttrUuid::Uuid16(
                    $crate::gatt::legacy_telink::CHARACTERISTIC_UUID_MANU_NAME_STRING,
                ),
                len: 6,
                max_len: 16,
                binding: $crate::gatt::AttrBinding::Platform(
                    $crate::gatt::PlatformAttrId::ManufacturerName,
                ),
            },
            // 12: Model Number declaration.
            ::tlsr8266_radio::CompiledAttr {
                role: ::tlsr8266_radio::AttrRole::CharacteristicDecl {
                    properties: $crate::gatt::legacy_telink::CHAR_PROP_READ,
                    value_handle: 13,
                },
                uuid: ::tlsr8266_radio::AttrUuid::Uuid16(
                    $crate::gatt::legacy_telink::GATT_UUID_CHARACTER,
                ),
                len: 1,
                max_len: 1,
                binding: $crate::gatt::AttrBinding::Static,
            },
            // 13: Model Number.
            ::tlsr8266_radio::CompiledAttr {
                role: ::tlsr8266_radio::AttrRole::CharacteristicValue {
                    permissions: $crate::gatt::legacy_telink::READ_ONLY,
                },
                uuid: ::tlsr8266_radio::AttrUuid::Uuid16(
                    $crate::gatt::legacy_telink::CHARACTERISTIC_UUID_MODEL_NUM_STRING,
                ),
                len: 6,
                max_len: 12,
                binding: $crate::gatt::AttrBinding::Platform(
                    $crate::gatt::PlatformAttrId::ModelNumber,
                ),
            },
            // 14: Hardware Revision declaration.
            ::tlsr8266_radio::CompiledAttr {
                role: ::tlsr8266_radio::AttrRole::CharacteristicDecl {
                    properties: $crate::gatt::legacy_telink::CHAR_PROP_READ,
                    value_handle: 15,
                },
                uuid: ::tlsr8266_radio::AttrUuid::Uuid16(
                    $crate::gatt::legacy_telink::GATT_UUID_CHARACTER,
                ),
                len: 1,
                max_len: 1,
                binding: $crate::gatt::AttrBinding::Static,
            },
            // 15: Hardware Revision.
            ::tlsr8266_radio::CompiledAttr {
                role: ::tlsr8266_radio::AttrRole::CharacteristicValue {
                    permissions: $crate::gatt::legacy_telink::READ_ONLY,
                },
                uuid: ::tlsr8266_radio::AttrUuid::Uuid16(
                    $crate::gatt::legacy_telink::CHARACTERISTIC_UUID_HW_REVISION_STRING,
                ),
                len: 4,
                max_len: 4,
                binding: $crate::gatt::AttrBinding::ConstValue(
                    &$crate::gatt::legacy_telink::HW_REVISION_VALUE,
                ),
            },
            // 16: Telink SPP service, handles 16..=28.
            ::tlsr8266_radio::CompiledAttr {
                role: ::tlsr8266_radio::AttrRole::PrimaryService { end_handle: 28 },
                uuid: ::tlsr8266_radio::AttrUuid::Uuid16(
                    $crate::gatt::legacy_telink::GATT_UUID_PRIMARY_SERVICE,
                ),
                len: 16,
                max_len: 16,
                binding: $crate::gatt::AttrBinding::ConstValue(
                    &$crate::gatt::legacy_telink::TELINK_SPP_SERVICE_UUID,
                ),
            },
            // 17: Mesh Status declaration.
            ::tlsr8266_radio::CompiledAttr {
                role: ::tlsr8266_radio::AttrRole::CharacteristicDecl {
                    properties: $crate::gatt::legacy_telink::STATUS_PROPERTIES,
                    value_handle: 18,
                },
                uuid: ::tlsr8266_radio::AttrUuid::Uuid16(
                    $crate::gatt::legacy_telink::GATT_UUID_CHARACTER,
                ),
                len: 1,
                max_len: 1,
                binding: $crate::gatt::AttrBinding::Static,
            },
            // 18: Mesh Status.
            ::tlsr8266_radio::CompiledAttr {
                role: ::tlsr8266_radio::AttrRole::CharacteristicValue {
                    permissions: $crate::gatt::legacy_telink::READ_WRITE,
                },
                uuid: ::tlsr8266_radio::AttrUuid::Uuid128(
                    &$crate::gatt::legacy_telink::TELINK_SPP_DATA_SERVER2CLIENT_UUID,
                ),
                len: 1,
                max_len: 1,
                binding: $crate::gatt::AttrBinding::Platform(
                    $crate::gatt::PlatformAttrId::MeshStatus,
                ),
            },
            // 19: Mesh Status CCCD.
            ::tlsr8266_radio::CompiledAttr {
                role: ::tlsr8266_radio::AttrRole::Descriptor {
                    permissions: $crate::gatt::legacy_telink::READ_WRITE,
                },
                uuid: ::tlsr8266_radio::AttrUuid::Uuid16(
                    $crate::gatt::legacy_telink::GATT_UUID_CLIENT_CHAR_CFG,
                ),
                len: 2,
                max_len: 2,
                binding: $crate::gatt::AttrBinding::Cccd,
            },
            // 20: SPP Command declaration.
            ::tlsr8266_radio::CompiledAttr {
                role: ::tlsr8266_radio::AttrRole::CharacteristicDecl {
                    properties: $crate::gatt::legacy_telink::CLIENT2SERVER_PROPERTIES,
                    value_handle: 21,
                },
                uuid: ::tlsr8266_radio::AttrUuid::Uuid16(
                    $crate::gatt::legacy_telink::GATT_UUID_CHARACTER,
                ),
                len: 1,
                max_len: 1,
                binding: $crate::gatt::AttrBinding::Static,
            },
            // 21: SPP Command (client → server).
            ::tlsr8266_radio::CompiledAttr {
                role: ::tlsr8266_radio::AttrRole::CharacteristicValue {
                    permissions: $crate::gatt::legacy_telink::READ_WRITE_WITHOUT_RSP,
                },
                uuid: ::tlsr8266_radio::AttrUuid::Uuid128(
                    &$crate::gatt::legacy_telink::TELINK_SPP_DATA_CLIENT2SERVER_UUID,
                ),
                len: 16,
                max_len: 16,
                binding: $crate::gatt::AttrBinding::Platform(
                    $crate::gatt::PlatformAttrId::SppCommand,
                ),
            },
            // 22: SPP Command user description.
            ::tlsr8266_radio::CompiledAttr {
                role: ::tlsr8266_radio::AttrRole::Descriptor {
                    permissions: $crate::gatt::legacy_telink::READ_ONLY,
                },
                uuid: ::tlsr8266_radio::AttrUuid::Uuid16(
                    $crate::gatt::legacy_telink::GATT_UUID_CHAR_USER_DESC,
                ),
                len: 7,
                max_len: 7,
                binding: $crate::gatt::AttrBinding::ConstValue(b"Command"),
            },
            // 23: OTA declaration.
            ::tlsr8266_radio::CompiledAttr {
                role: ::tlsr8266_radio::AttrRole::CharacteristicDecl {
                    properties: $crate::gatt::legacy_telink::OTA_PROPERTIES,
                    value_handle: 24,
                },
                uuid: ::tlsr8266_radio::AttrUuid::Uuid16(
                    $crate::gatt::legacy_telink::GATT_UUID_CHARACTER,
                ),
                len: 1,
                max_len: 1,
                binding: $crate::gatt::AttrBinding::Static,
            },
            // 24: OTA.
            ::tlsr8266_radio::CompiledAttr {
                role: ::tlsr8266_radio::AttrRole::CharacteristicValue {
                    permissions: $crate::gatt::legacy_telink::READ_WRITE_COMMAND,
                },
                uuid: ::tlsr8266_radio::AttrUuid::Uuid128(
                    &$crate::gatt::legacy_telink::TELINK_SPP_DATA_OTA_UUID,
                ),
                len: 16,
                max_len: 16,
                binding: $crate::gatt::AttrBinding::Platform($crate::gatt::PlatformAttrId::Ota),
            },
            // 25: OTA user description.
            ::tlsr8266_radio::CompiledAttr {
                role: ::tlsr8266_radio::AttrRole::Descriptor {
                    permissions: $crate::gatt::legacy_telink::READ_ONLY,
                },
                uuid: ::tlsr8266_radio::AttrUuid::Uuid16(
                    $crate::gatt::legacy_telink::GATT_UUID_CHAR_USER_DESC,
                ),
                len: 3,
                max_len: 3,
                binding: $crate::gatt::AttrBinding::ConstValue(b"OTA"),
            },
            // 26: Pair declaration.
            ::tlsr8266_radio::CompiledAttr {
                role: ::tlsr8266_radio::AttrRole::CharacteristicDecl {
                    properties: $crate::gatt::legacy_telink::PAIR_PROPERTIES,
                    value_handle: 27,
                },
                uuid: ::tlsr8266_radio::AttrUuid::Uuid16(
                    $crate::gatt::legacy_telink::GATT_UUID_CHARACTER,
                ),
                len: 1,
                max_len: 1,
                binding: $crate::gatt::AttrBinding::Static,
            },
            // 27: Pair.
            ::tlsr8266_radio::CompiledAttr {
                role: ::tlsr8266_radio::AttrRole::CharacteristicValue {
                    permissions: $crate::gatt::legacy_telink::READ_WRITE,
                },
                uuid: ::tlsr8266_radio::AttrUuid::Uuid128(
                    &$crate::gatt::legacy_telink::TELINK_SPP_DATA_PAIR_UUID,
                ),
                len: 16,
                max_len: 16,
                binding: $crate::gatt::AttrBinding::Platform($crate::gatt::PlatformAttrId::Pair),
            },
            // 28: Pair user description.
            ::tlsr8266_radio::CompiledAttr {
                role: ::tlsr8266_radio::AttrRole::Descriptor {
                    permissions: $crate::gatt::legacy_telink::READ_ONLY,
                },
                uuid: ::tlsr8266_radio::AttrUuid::Uuid16(
                    $crate::gatt::legacy_telink::GATT_UUID_CHAR_USER_DESC,
                ),
                len: 4,
                max_len: 4,
                binding: $crate::gatt::AttrBinding::ConstValue(b"Pair"),
            },
        ]
    };
}

pub(super) use legacy_attrs;
