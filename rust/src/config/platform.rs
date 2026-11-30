//! Platform-layer configuration: mesh identity, credentials and the flash map.
//!
//! Owned by the platform layer. Every product built on this firmware shares
//! these values; no lamp-specific constant belongs here.

// General stuff

// 0~MAX_MESH_NAME_LEN bytes  (strlen(ADV_DATA) + strlen(MESH_NAME) + sizeof(LlAdvPrivateT))<=31
pub const MESH_NAME: &str = "out_of_mesh";
// max 16 bytes
pub const MESH_PWD: &str = "123";
// max 16 bytes
pub const MESH_PWD_ENCODE_SK: &str = "0123456789ABCDEF";
// max 16 bytes, random data from master
pub const MESH_LTK: [u8; 16] = [
    0xc0, 0xc1, 0xc2, 0xc3, 0xc4, 0xc5, 0xc6, 0xc7, 0xd8, 0xd9, 0xda, 0xdb, 0xdc, 0xdd, 0xde, 0xdf,
];

pub const OUT_OF_MESH: &str = "out_of_mesh";

pub const VENDOR_ID: u16 = 0x0211;

pub const PAIR_VALID_FLAG: u8 = 0xFA;
pub const PANIC_VALID_FLAG: u8 = 0xDE;

pub const FLASH_SECTOR_SIZE: u16 = 4096;

// 512K flash
pub const FLASH_ADR_MAC: u32 = 0x76000;
pub const FLASH_ADR_PAIRING: u32 = 0x77000;
pub const FLASH_ADR_DEV_GRP_ADR: u32 = 0x79000;
pub const FLASH_ADR_RESET_CNT: u32 = 0x7A000;
pub const FLASH_ADR_PANIC_INFO: u32 = 0x7B000;
pub const FLASH_ADR_LIGHT_NEW_FW: u32 = 0x40000;
