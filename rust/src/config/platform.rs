//! This product's own defaults: mesh identity and credentials.
//!
//! These are the lamp product's own values, not defaults every product shares.
//! The composition root installs them at boot; another product supplies its own
//! through its own composition root. Flash addresses are not configuration:
//! `tlsr8266_platform::config::FLASH_MAP` is their one source.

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
