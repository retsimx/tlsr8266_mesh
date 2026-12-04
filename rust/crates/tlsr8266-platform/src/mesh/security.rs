//! Session security for the mesh: the credential and login state, packet
//! encryption and decryption, and the session IVs.
//!
//! This module is the single owner of the security statics: the default mesh
//! credentials (`PAIR_CONFIG_*`), the login and encryption flags, the pairing
//! FSM flag and the access code. The radio never sees a key, an IV, a MIC or
//! one of these flags. It asks the
//! [`RadioCoexistence`](tlsr8266_radio::RadioCoexistence) methods implemented
//! by [`PlatformRadio`](crate::coex::PlatformRadio), and those land here.
//!
//! Locks are held only to read or update a value: the session key, the mesh
//! LTK and the IVs are copied out first, so AES never runs inside an
//! interrupt-masking critical section.

use core::cmp::min;
use core::ptr::{addr_of, addr_of_mut, slice_from_raw_parts_mut};
use core::slice;
use core::sync::atomic::{AtomicBool, AtomicU32};

use mesh_protocol::packet_types::{
    AppCmdValue, Packet, PacketAttValue, PacketAttWrite, PacketLlApp,
};
use tlsr8266_hal::common::sync::{CriticalSectionMutex, SimplifyLS};
use tlsr8266_hal::mcu::clock::clock_time;
use tlsr8266_hal::mcu::crypto::{aes_att_decryption_packet, aes_att_encryption_packet};
use tlsr8266_radio::FrameAuth;

use crate::config::MeshDefaults;
use crate::mesh::addressing::mac_id;

use super::pairing::{mesh_ltk as pair_mesh_ltk, session_key as pair_session_key};

/// State of the mesh pairing FSM. The re-pair state machine compares the
/// discriminants by value.
#[derive(PartialEq, Clone, Copy, Debug)]
pub enum PairAuthState {
    PairSetted = 0,
    PairSetting = 1,
    PairSetMeshTxStart = 2,
    PairSetMeshTxDone = 3, // send notify req, get mesh nodes' ac
    PairSetMeshRxDone = 4, // received all mesh nodes' ac, send cmd to switch to new mesh
}

/// Mesh network name used for pairing and access control.
/// 16-byte string identifier that devices must match to join the mesh network.
pub(crate) static PAIR_CONFIG_MESH_NAME: CriticalSectionMutex<[u8; 16]> =
    CriticalSectionMutex::new([0; 16]);

/// Mesh network password used for authentication during pairing.
pub(crate) static PAIR_CONFIG_MESH_PWD: CriticalSectionMutex<[u8; 16]> =
    CriticalSectionMutex::new([0; 16]);

/// Long-Term Key (LTK) for mesh network encryption.
pub(crate) static PAIR_CONFIG_MESH_LTK: CriticalSectionMutex<[u8; 16]> =
    CriticalSectionMutex::new([0; 16]);

/// Key the stored mesh password is encoded with.
pub(crate) static PAIR_CONFIG_PWD_ENCODE_SK: CriticalSectionMutex<[u8; 16]> =
    CriticalSectionMutex::new([0; 16]);

/// Current state of the mesh pairing process.
pub(crate) static PAIR_SETTING_FLAG: CriticalSectionMutex<PairAuthState> =
    CriticalSectionMutex::new(PairAuthState::PairSetted);

/// Set when the host has completed the pairing login.
pub(crate) static PAIR_LOGIN_OK: AtomicBool = AtomicBool::new(false);

/// Global security enable flag: when true, packets are encrypted.
pub(crate) static SECURITY_ENABLE: AtomicBool = AtomicBool::new(false);

/// How long a newly connected central has to log in before the platform drops
/// the link, in seconds. Enforced on every main-loop pass.
///
/// The rule is "not logged in at the check, measured from connect": a central
/// that never logs in is terminated 60 s after connecting, and a live link whose
/// login is revoked after 60 s is terminated on the next pass. Logged-in links
/// are unaffected.
///
/// The reference is the radio's connect tick on the 32 MHz system clock, which
/// wraps every ~134.2 s. A never-logged-in link is terminated at 60 s as
/// specified; a login revoked more than ~134 s after connect can be detected up
/// to ~60 s late (until the wrapped difference passes 60 s again). Accepted;
/// carrying a 64-bit deadline here would cost a critical section on the hot
/// path for no security gain.
pub const AUTH_WINDOW_S: u32 = 60;

/// Access code derived from the mesh name and password; the radio filters mesh
/// traffic on it.
pub(crate) static PAIR_AC: AtomicU32 = AtomicU32::new(0);

/// The mesh credential defaults installed by the composition root.
///
/// Starts as all-empty/no-flag: nothing installs a shippable credential in
/// production except `install_config`, and host tests re-seed the explicit
/// fixture through [`install_mesh_defaults`].
static INSTALLED_MESH_DEFAULTS: CriticalSectionMutex<MeshDefaults> =
    CriticalSectionMutex::new(MeshDefaults {
        name: "",
        pwd: "",
        pwd_encode_sk: "",
        ltk: [0; 16],
        out_of_mesh_name: "",
        pair_valid_flag: 0,
    });

/// The mesh defaults host tests install through [`install_mesh_defaults`].
///
/// Gated on `not(target_os = "none")` rather than `cfg(test)`: the product and
/// platform host tests reach it through
/// `tlsr8266_platform::reset_radio_state_for_test`, and they link the platform
/// as a plain dependency (no `cfg(test)`).
#[cfg(not(target_os = "none"))]
pub(crate) const TEST_MESH_DEFAULTS: MeshDefaults = MeshDefaults {
    name: "out_of_mesh",
    pwd: "123",
    pwd_encode_sk: "0123456789ABCDEF",
    ltk: [
        0xc0, 0xc1, 0xc2, 0xc3, 0xc4, 0xc5, 0xc6, 0xc7, 0xd8, 0xd9, 0xda, 0xdb, 0xdc, 0xdd, 0xde,
        0xdf,
    ],
    out_of_mesh_name: "out_of_mesh",
    pair_valid_flag: 0xFA,
};

/// Install `mesh` as the platform's default mesh credentials and seed the
/// pairing buffers from it.
///
/// The installed copy is what the out-of-mesh record rebuild and the tests read
/// back; the seeded buffers are what the pairing state actually uses.
pub fn install_mesh_defaults(mesh: MeshDefaults) {
    *INSTALLED_MESH_DEFAULTS.lock() = mesh;
    seed_pair_config(&mesh);
}

/// The installed default mesh credentials, copied out.
pub fn mesh_defaults() -> MeshDefaults {
    *INSTALLED_MESH_DEFAULTS.lock()
}

/// Seed the default-credential buffers from the installed [`MeshDefaults`].
///
/// Each 16-byte buffer is rebuilt from zero, so a short configured value leaves
/// trailing NULs and a value longer than the buffer is clamped with `min`,
/// never overflowing it.
pub fn seed_pair_config(mesh: &MeshDefaults) {
    let mut encode_sk = [0u8; 16];
    let len = min(mesh.pwd_encode_sk.len(), encode_sk.len());
    encode_sk[..len].copy_from_slice(&mesh.pwd_encode_sk.as_bytes()[..len]);
    *PAIR_CONFIG_PWD_ENCODE_SK.lock() = encode_sk;

    let mut mesh_name = [0u8; 16];
    let len = min(mesh.name.len(), mesh_name.len());
    mesh_name[..len].copy_from_slice(&mesh.name.as_bytes()[..len]);
    *PAIR_CONFIG_MESH_NAME.lock() = mesh_name;

    let mut mesh_pwd = [0u8; 16];
    let len = min(mesh.pwd.len(), mesh_pwd.len());
    mesh_pwd[..len].copy_from_slice(&mesh.pwd.as_bytes()[..len]);
    *PAIR_CONFIG_MESH_PWD.lock() = mesh_pwd;

    *PAIR_CONFIG_MESH_LTK.lock() = mesh.ltk;
}

/// The configured default mesh credentials: name, password and LTK, copied out.
pub fn pair_config_defaults() -> ([u8; 16], [u8; 16], [u8; 16]) {
    (
        *PAIR_CONFIG_MESH_NAME.lock(),
        *PAIR_CONFIG_MESH_PWD.lock(),
        *PAIR_CONFIG_MESH_LTK.lock(),
    )
}

/// The key the stored password is encoded with.
pub fn pair_config_encode_key() -> [u8; 16] {
    *PAIR_CONFIG_PWD_ENCODE_SK.lock()
}

/// Whether the connected host has completed the pairing login.
pub fn is_paired_login() -> bool {
    PAIR_LOGIN_OK.get()
}

/// Set or clear the pairing login.
pub(crate) fn set_paired_login(paired: bool) {
    PAIR_LOGIN_OK.set(paired);
}

/// Whether mesh packet encryption is enabled.
pub fn is_security_enabled() -> bool {
    SECURITY_ENABLE.get()
}

/// Enable or disable mesh packet encryption.
pub fn set_security_enabled(enabled: bool) {
    SECURITY_ENABLE.set(enabled)
}

/// Current mesh pairing FSM state.
pub fn pair_setting_flag() -> PairAuthState {
    *PAIR_SETTING_FLAG.lock()
}

/// Move the mesh pairing FSM to `flag`.
pub fn set_pair_setting_flag(flag: PairAuthState) {
    *PAIR_SETTING_FLAG.lock() = flag;
}

/// Access code the radio currently filters on.
pub fn current_access_code() -> u32 {
    PAIR_AC.get()
}

/// Publish the access code the radio filters on.
pub fn set_current_access_code(code: u32) {
    PAIR_AC.set(code);
}

/// Point the pairing state at the configured default mesh: access code and LTK
/// only, leaving the network name and password untouched.
pub fn switch_to_default_mesh_credentials() {
    // Copy the credentials out first: `access_code` runs AES, which masks
    // interrupts, so no credential lock may still be held here.
    let (name, pwd, ltk) = pair_config_defaults();

    set_current_access_code(tlsr8266_radio::access_code(&name, &pwd));
    super::pairing::set_mesh_ltk(&ltk);
}

/// Replace the seeded default-mesh credential buffers with raw bytes.
#[cfg(not(target_os = "none"))]
pub fn set_pair_config_mesh_credentials(name: [u8; 16], pwd: [u8; 16], ltk: [u8; 16]) {
    *PAIR_CONFIG_MESH_NAME.lock() = name;
    *PAIR_CONFIG_MESH_PWD.lock() = pwd;
    *PAIR_CONFIG_MESH_LTK.lock() = ltk;
}

/// Restore the login, encryption, FSM and access-code statics to power-on.
///
/// The default-credential buffers are not touched: they are seeded from the
/// installed [`MeshDefaults`], and `reset_radio_state_for_test` re-seeds them.
#[cfg(not(target_os = "none"))]
#[doc(hidden)]
pub fn reset_security_state_for_test() {
    PAIR_LOGIN_OK.set(false);
    PAIR_AC.set(0);
    *PAIR_SETTING_FLAG.lock() = PairAuthState::PairSetted;
    SECURITY_ENABLE.set(false);
}

// Packet field constants
const MESH_BROADCAST_CHANNEL: u16 = 0xFFFF; // Channel ID for broadcast packets
const PACKET_TYPE_ENCRYPTED: u8 = 0x80; // Flag indicating packet is encrypted

/// Initialization Vector for Master (IVM) used in mesh encryption.
/// 8-byte nonce used with AES encryption for securing mesh communications from master.
pub(crate) static PAIR_IVM: CriticalSectionMutex<[u8; 8]> =
    CriticalSectionMutex::new([0, 0, 0, 0, 1, 0, 0, 0]);

/// Initialization Vector for Slave (IVS) used in mesh encryption.
/// 8-byte nonce used with AES encryption for securing mesh communications from slave.
pub(crate) static PAIR_IVS: CriticalSectionMutex<[u8; 8]> = CriticalSectionMutex::new([0; 8]);

/// Decrypt an incoming BLE packet using the current pairing session key
///
/// This function is called for encrypted packets when security is enabled.
/// It extracts initialization vectors and source information from the packet,
/// then uses the current pairing session key (pair_sk) to decrypt the payload.
///
/// @param ps The packet to decrypt
/// @return true if decryption was successful, false otherwise
fn dec_packet(ps: &mut Packet) -> Result<(), ()> {
    // Early return if security is not enabled
    if !is_security_enabled() {
        return Err(());
    }

    // Extract sequence number from packet as part of IV. The IV is updated
    // under its lock and copied out, so AES runs with no lock held.
    let pair_ivm = {
        let mut ivm = PAIR_IVM.lock();
        ivm[5..5 + 3].copy_from_slice(&ps.att_write().value.sno);
        *ivm
    };

    // Extract source address from packet
    let src = ps.att_write().value.src;

    // Calculate data length from packet header
    let l2len = ps.head().l2cap_len as usize;

    // Bound the peer-controlled `l2cap_len` locally, from the wire layout, so
    // the in-place slice below cannot leave `PacketAttWrite`:
    // `DST_OFFSET` (18) is where the encrypted payload starts, and
    // `MAX_ENC_PAYLOAD` (25) is every byte from there to the end of the packet
    // struct. `l2cap_len` itself counts the 8-byte L2CAP header plus the
    // encrypted payload, so the accepted range is 9..=33.
    const DST_OFFSET: usize =
        core::mem::offset_of!(PacketAttWrite, value) + core::mem::offset_of!(PacketAttValue, dst);
    const MAX_ENC_PAYLOAD: usize = core::mem::size_of::<PacketAttWrite>() - DST_OFFSET;
    const MIN_L2CAP_LEN: usize = 9;
    const MAX_L2CAP_LEN: usize = 8 + MAX_ENC_PAYLOAD;
    if !(MIN_L2CAP_LEN..=MAX_L2CAP_LEN).contains(&l2len) {
        return Err(());
    }

    // Create a slice pointing to the payload data that needs decryption
    let data_ptr = addr_of_mut!(ps.att_write_mut().value.dst) as *mut u8;
    let data_len = l2len - 8;

    // Get current session key for decryption (a copy: no lock across AES)
    let pair_sk = pair_session_key();

    // Perform decryption using AES-CCM.
    //
    // SAFETY: `data_ptr` is `PacketAttValue::dst` in the caller's `&mut Packet`
    // (packet offset 18) and `data_len = l2cap_len - 8`. The local check above
    // requires `9 <= l2cap_len <= 8 + MAX_ENC_PAYLOAD`, so `1 <= data_len <= 25`
    // and `[18, 18 + data_len)` ends at most at 43, inside the 48-byte `Packet`
    // union (25 bytes remain from `dst` to the end of `PacketAttValue`). The
    // range is disjoint from the `pair_ivm` and `src` buffers and from the
    // session key, and the slice is consumed only by the in-place AES-CCM call,
    // so no other view of those bytes is live across it.
    let result = unsafe {
        // Create data slice and decrypt in-place
        let data = slice_from_raw_parts_mut(data_ptr, data_len);
        aes_att_decryption_packet(
            &pair_sk,   // Session key
            &pair_ivm,  // IV modifier
            &src,       // Expected MIC (Message Integrity Check)
            &mut *data, // Data to decrypt (in place)
        )
    };
    if result.is_ok() {
        Ok(())
    } else {
        Err(())
    }
}

/// Encrypt an outgoing BLE packet using the current pairing session key
///
/// This function is called for packets that need to be encrypted when security is enabled.
/// It uses a timestamp as a sequence number to prevent replay attacks and updates the
/// initialization vector. The packet is then encrypted with the current session key.
///
/// @param ps The packet to encrypt
fn enc_packet(ps: &mut Packet) {
    // Constants for encryption conditions and offsets
    const ENCRYPTION_CHANNEL: u16 = 4;
    const ENCRYPTION_OPCODE: u8 = 0x1b;
    const ENCRYPTION_HANDLE: u8 = 0x12;
    const SNO_LENGTH: usize = 3;
    const IV_SEQ_OFFSET: usize = 3;
    const IV_SRC_OFFSET: usize = 6;
    const L2CAP_HEADER_LEN: u16 = 10;

    // Check if encryption is needed and packet meets encryption criteria
    if !is_security_enabled()
        || ps.head().chan_id != ENCRYPTION_CHANNEL
        || ps.ll_app().opcode != ENCRYPTION_OPCODE
        || ps.ll_app().handle != ENCRYPTION_HANDLE
    {
        return;
    }

    // Create a sequence number from system tick to prevent replay attacks
    let tick = clock_time();

    // Set sequence number in packet
    let sno = &mut ps.ll_app_mut().value.sno;
    sno[0] = tick as u8;
    sno[1] = (tick >> 8) as u8;
    sno[2] = (tick >> 16) as u8;

    // Update initialization vector with sequence number and source address
    let mut pair_ivs = PAIR_IVS.lock();
    pair_ivs[IV_SEQ_OFFSET..IV_SEQ_OFFSET + SNO_LENGTH].copy_from_slice(sno);

    // Extract source address (little-endian representation)
    let src = ps.ll_app().value.src;
    pair_ivs[IV_SRC_OFFSET] = src as u8; // Low byte
    pair_ivs[IV_SRC_OFFSET + 1] = (src >> 8) as u8; // High byte

    // Run AES on copies of the IV and the session key so no lock is held
    // across it.
    let iv = *pair_ivs;
    drop(pair_ivs);
    let session_key = pair_session_key();

    // Calculate data length from L2CAP header length.
    //
    // `l2cap_len` is peer-controlled, so subtract checked (a low byte below 10
    // would otherwise underflow) and clamp to the bytes that actually follow
    // `value.op`: `OP_OFFSET` (20) is where the ciphertext starts and
    // `MAX_ENC_DATA_LEN` (23) is every byte from there to the end of
    // `PacketLlApp`. No `rf_len` check: these ATT packets carry `rf_len == 0`
    // until the link layer fills it in.
    const OP_OFFSET: usize =
        core::mem::offset_of!(PacketLlApp, value) + core::mem::offset_of!(AppCmdValue, op);
    const MAX_ENC_DATA_LEN: usize = core::mem::size_of::<PacketLlApp>() - OP_OFFSET;
    let Some(data_len) =
        ((ps.head().l2cap_len & 0xff) as usize).checked_sub(L2CAP_HEADER_LEN as usize)
    else {
        return;
    };
    if data_len > MAX_ENC_DATA_LEN {
        return;
    }

    // Create destination and payload slices for encryption.
    //
    let dst_slice =
        // SAFETY: `ps.ll_app().value.dst` is the 2-byte `AppCmdValue::dst` field at
        // packet offset 18, so `[18, 20)` lies inside the 48-byte `Packet` union and
        // is exactly `size_of::<u16>()`. The slice is the MIC output of the AES-CCM
        // call and never overlaps `data_slice`, which starts at `value.op` (packet
        // offset 20).
        unsafe { slice::from_raw_parts_mut(addr_of!(ps.ll_app().value.dst) as *mut u8, 2) };

    let data_slice =
        // SAFETY: `addr_of_mut!(ps.ll_app_mut().value.op)` is `AppCmdValue::op` at
        // packet offset 20 and `data_len = (l2cap_len & 0xff) - 10`, clamped above
        // to `<= MAX_ENC_DATA_LEN` (23), so `[20, 20 + data_len)` ends at most at
        // 43, inside the 48-byte `Packet` union (`AppCmdValue` ends at 33 and
        // `PacketLlApp::rsv` follows). The range is disjoint from `dst_slice` at
        // [18, 20) and is written in place by AES-CCM with no other live view of
        // those bytes.
        unsafe { slice::from_raw_parts_mut(addr_of_mut!(ps.ll_app_mut().value.op), data_len) };

    // Perform encryption using AES-CCM
    aes_att_encryption_packet(
        &session_key, // Session key
        &iv,          // IV modifier
        dst_slice,    // Output buffer for the calculated MIC
        data_slice,   // Data to encrypt (in place)
    );
}

/// Decrypt a mesh network packet using the long-term key (LTK)
///
/// This function handles decryption of mesh packets, which use a different
/// encryption scheme than regular BLE packets. Mesh packets are encrypted with
/// the long-term key rather than the session key used for direct connections.
///
/// @param ps The mesh packet to decrypt
/// @return true if decryption was successful, false otherwise
fn dec_packet_mesh(ps: &mut Packet) -> Result<(), ()> {
    // Early return if security is disabled - we treat packets as already decrypted
    if !is_security_enabled() {
        return Ok(());
    }

    // Validate this packet has the encryption flag set
    if ps.head()._type & PACKET_TYPE_ENCRYPTED == 0 {
        return Err(());
    }

    // Check if packet length is within valid range for decryption. `rf_len` is
    // peer-controlled, so the subtraction is checked: a short frame must be
    // rejected rather than underflow.
    let rf_len = ps.head().rf_len;
    let Some(payload_len) = (rf_len as usize).checked_sub(0x12) else {
        return Err(());
    };
    if payload_len > 0x13 {
        return Err(());
    }

    // Get the long-term key for mesh decryption
    let ltk = pair_mesh_ltk();

    // Decrypt the packet based on its type (broadcast vs directed)
    let is_broadcast = ps.head().chan_id == MESH_BROADCAST_CHANNEL;

    let result = if is_broadcast {
        // Broadcast packet structure:
        // - IV: first 8 bytes starting from rf_len
        // - Expected MIC: 2 bytes from internal_par2[1]
        // - Data: 0x1c bytes starting from sno field
        aes_att_decryption_packet(
            &ltk, // Long-term key
            // SAFETY: the broadcast IV is the 8 raw wire bytes starting at
            // `rf_len` (packet offset 5), i.e. `[5, 13)`: `rf_len`, `l2cap_len`,
            // `chan_id`, `src_tx` and `handle1` are read as one byte block because
            // that is how the wire format defines the nonce. `[u8; 8]` needs only
            // alignment 1, the range is inside the 48-byte `Packet`, and it is
            // read-only for the duration of the call.
            unsafe { &*(addr_of!(ps.head().rf_len) as *const [u8; 8]) }, // IV
            // SAFETY: the expected MIC is `internal_par2[1]` at packet offset 41;
            // the 2-byte `[41, 43)` range is inside the 48-byte `Packet`, is only
            // read here, and does not overlap the IV `[5, 13)` or the data block
            // `[13, 41)`.
            unsafe { slice::from_raw_parts(addr_of!(ps.mesh().internal_par2[1]), 2) }, // Expected MIC
            // SAFETY: the data block is the fixed 0x1c-byte mesh body starting at
            // `sno` (packet offset 13), i.e. `[13, 41)`. That is inside the
            // 48-byte `Packet` and ends exactly where the MIC starts, so the
            // in-place AES-CCM write cannot touch the IV or the MIC buffer.
            unsafe { slice::from_raw_parts_mut(addr_of_mut!(ps.mesh_mut().sno) as *mut u8, 0x1c) }, // Data
        )
    } else {
        // Direct mesh packet structure:
        // - IV: 8 bytes starting from handle1 field
        // - Expected MIC: 4 bytes at position sno + (rf_len - 0xb)
        // - Data: payload from op field with length (rf_len - 0x12)
        aes_att_decryption_packet(
            &ltk, // Long-term key
            // SAFETY: the direct-mesh IV is the 8 raw wire bytes starting at
            // `handle1` (packet offset 12), i.e. `[12, 20)`, covering `handle1`,
            // `sno`, `src_adr` and `dst_adr` as the wire nonce. `[u8; 8]` needs
            // only alignment 1, the range is inside the 48-byte `Packet`, and it
            // is read-only for the call.
            unsafe { &*(addr_of!(ps.mesh().handle1) as *const [u8; 8]) }, // IV
            // SAFETY: the expected MIC is 4 bytes at `sno + (rf_len - 0xb)`,
            // i.e. packet offset `rf_len + 2`. Above, `rf_len - 0x12` is computed
            // with `checked_sub` and rejected when it exceeds 0x13, so
            // `0x12 <= rf_len <= 0x25` and `[rf_len + 2, rf_len + 6)` ends at most
            // at 43, inside the 48-byte `Packet`. Provenance is preserved by
            // `addr_of!().cast::<u8>().add(n)` and `rf_len - 0xb <= 0x1a`, so the
            // result stays inside the 48-byte `Packet`. The range is only read and
            // does not overlap the IV or the data block.
            unsafe {
                slice::from_raw_parts(
                    addr_of!(ps.mesh().sno)
                        .cast::<u8>()
                        .add(rf_len as usize - 0xb),
                    4,
                )
            }, // Expected MIC
            // SAFETY: the payload is `payload_len = rf_len - 0x12 <= 0x13` bytes
            // (checked above) starting at `op` (packet offset 20), i.e.
            // `[20, rf_len + 2)`. With `rf_len <= 0x25` that ends at most at 39,
            // inside the 48-byte `Packet`, and it ends exactly where the MIC range
            // starts, so the in-place AES-CCM write does not disturb the IV or the
            // MIC.
            unsafe { slice::from_raw_parts_mut(addr_of_mut!(ps.mesh_mut().op), payload_len) }, // Data
        )
    };
    if result.is_ok() {
        Ok(())
    } else {
        Err(())
    }
}

/// This function handles encryption of mesh packets before transmission.
/// Similar to decryption, it uses the long-term key rather than the session key.
///
/// @param ps The mesh packet to encrypt
/// @return true if encryption was successful, false otherwise
pub fn enc_packet_mesh(ps: &mut Packet) {
    // Only proceed with encryption if security is enabled
    if is_security_enabled() {
        // Get access to the long-term key used for mesh encryption
        let pair_ltk = pair_mesh_ltk();

        // Determine encryption method based on packet type (broadcast vs direct)
        let is_broadcast = ps.head().chan_id == MESH_BROADCAST_CHANNEL;

        if is_broadcast {
            // Broadcast packet encryption
            // - Use IV from packet header's rf_len field (8 bytes)
            // SAFETY: same 8-byte wire nonce as the decrypt path: the raw block
            // starting at `rf_len` (packet offset 5), `[5, 13)`, read-only, inside
            // the 48-byte `Packet`; `[u8; 8]` needs only alignment 1.
            let iv = unsafe { &*(addr_of!(ps.head().rf_len) as *const [u8; 8]) };

            // - Use destination address from internal_par2[1] as the MIC output buffer (2 bytes)
            // SAFETY: `internal_par2[1]` is packet offset 41; the 2-byte MIC
            // output `[41, 43)` is inside `Packet`, is written only by AES-CCM,
            // and does not overlap the IV `[5, 13)` or the payload `[13, 41)`.
            let dst = unsafe {
                slice::from_raw_parts_mut(addr_of_mut!(ps.mesh_mut().internal_par2[1]), 2)
            };

            // - Encrypt payload starting from sno field (fixed size 0x1c bytes)
            // SAFETY: `sno` is packet offset 13 and the encrypted body is a fixed
            // 0x1c bytes, `[13, 41)`, inside `Packet`; it ends where the MIC
            // starts, so the in-place write leaves the IV and MIC intact.
            let payload = unsafe {
                slice::from_raw_parts_mut(addr_of_mut!(ps.mesh_mut().sno) as *mut u8, 0x1c)
            };

            // Perform encryption using AES-CCM
            aes_att_encryption_packet(&pair_ltk, iv, dst, payload); // dst is the mic_output buffer
        } else {
            // Direct mesh packet encryption
            // - Use IV from packet's handle1 field (8 bytes)
            // SAFETY: the 8-byte wire nonce starts at `handle1` (packet offset
            // 12), `[12, 20)`, read-only and inside the 48-byte `Packet`;
            // alignment 1 suffices for `[u8; 8]`.
            let iv = unsafe { &*(addr_of!(ps.mesh().handle1) as *const [u8; 8]) };

            // - Bound the peer-controlled `rf_len` before any pointer arithmetic:
            // the direct payload is `rf_len - 0x12` bytes and the MIC starts at
            // `rf_len + 2`, so a short frame must be dropped (checked subtraction)
            // and a long one is rejected past the 0x13-byte payload ceiling.
            let Some(payload_len) = (ps.head().rf_len as usize).checked_sub(0x12) else {
                return;
            };
            if payload_len > 0x13 {
                return;
            }

            // - Use destination address from position calculated based on rf_len as the MIC output buffer (4 bytes)
            // SAFETY: pointer arithmetic only, no dereference: `sno` is packet
            // offset 13 and the local bound above guarantees `rf_len <= 0x25`, so
            // `rf_len - 0xb <= 0x1a` and the result is at most offset 39 inside
            // the 48-byte `Packet` (never past one-past-the-end). Provenance is
            // preserved by `addr_of_mut!().cast::<u8>().add(n)`, which also keeps
            // the mutable borrow that the later write requires.
            let dst_ptr = unsafe {
                addr_of_mut!(ps.mesh_mut().sno)
                    .cast::<u8>()
                    .add(ps.head().rf_len as usize - 0xb)
            };
            // SAFETY: the 4-byte MIC output starts at `rf_len + 2` and the
            // payload below ends there, so `[rf_len + 2, rf_len + 6)` is inside the
            // 48-byte `Packet` for every `rf_len <= 0x25` (enforced above) and
            // never overlaps the IV `[12, 20)` or the payload `[20, rf_len + 2)`.
            let dst = unsafe { slice::from_raw_parts_mut(dst_ptr, 4) };

            // - Encrypt payload starting from op field with length based on rf_len
            let payload =
                // SAFETY: `op` is packet offset 20 and `payload_len = rf_len - 0x12`
                // is `<= 0x13` (enforced above), so the payload is
                // `[20, rf_len + 2)` and stays inside the 48-byte `Packet`, flush
                // against the MIC buffer.
                unsafe { slice::from_raw_parts_mut(addr_of_mut!(ps.mesh_mut().op), payload_len) };

            // Perform encryption using AES-CCM
            aes_att_encryption_packet(&pair_ltk, iv, dst, payload); // dst is the mic_output buffer
        }
    }
}

/// Authenticate a mesh frame received on the auxiliary RF path.
///
/// With security disabled the frame is already plaintext and is accepted.
pub fn auth_aux_frame(ps: &mut Packet) -> FrameAuth {
    if dec_packet_mesh(ps).is_ok() {
        FrameAuth::Accepted
    } else {
        FrameAuth::Rejected
    }
}

/// Authenticate a GATT bridge write with the BLE session key.
pub fn auth_gatt_frame(ps: &mut Packet) -> FrameAuth {
    if dec_packet(ps).is_ok() {
        FrameAuth::Accepted
    } else {
        FrameAuth::Rejected
    }
}

/// Encrypt a packet the radio is about to transmit.
pub fn encrypt_tx_packet(ps: &mut Packet) {
    enc_packet(ps);
}

/// Seed both session IVs from the first four bytes of the device MAC.
fn seed_session_ivs(mac: [u8; 6]) {
    const MAC_ID_SIZE: usize = 4; // Using first 4 bytes of MAC address for IVs
    PAIR_IVM.lock()[0..MAC_ID_SIZE].copy_from_slice(&mac[0..MAC_ID_SIZE]);
    PAIR_IVS.lock()[0..MAC_ID_SIZE].copy_from_slice(&mac[0..MAC_ID_SIZE]);
}

/// A new BLE connection was established: reset the pairing protocol state and
/// seed the session IVs with the device MAC.
pub fn on_connection_init() {
    super::pairing::reset_connection_state();
    seed_session_ivs(mac_id());
}

/// The BLE connection ended: clear the login, and when pairing was left
/// half-done reload the stored credentials and settle the pairing flag.
pub fn on_connection_reset() {
    PAIR_LOGIN_OK.set(false);
    if pair_setting_flag() != PairAuthState::PairSetted {
        // Reload with no lock held: it reads and writes flash.
        crate::mesh::persistence::pair_load_key();
        set_pair_setting_flag(PairAuthState::PairSetted);
    }
}

/// The access code the radio filters mesh traffic on.
pub fn access_code() -> u32 {
    PAIR_AC.get()
}

/// Re-read the stored credentials and recompute the access code.
pub fn reload() {
    crate::mesh::persistence::pair_load_key();
}

/// Whether mesh traffic is encrypted.
pub fn security_enabled() -> bool {
    is_security_enabled()
}

/// Whether the connected peer has completed the pairing login.
pub fn login_ok() -> bool {
    PAIR_LOGIN_OK.get()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mesh::addressing::set_mac_id;
    use crate::mesh::pairing::{pair_credentials_snapshot, set_pair_credentials};
    use crate::reset_radio_state_for_test;
    use mesh_protocol::packet_types::{MeshPkt, PacketL2capData, PacketL2capHead, PacketLlApp};
    use tlsr8266_hal::mcu::analog::fake_analog::FakeAnalog;
    use tlsr8266_hal::mcu::clock::fake_clock;
    use tlsr8266_hal::mcu::crypto::MicMismatch;

    /// Reset the PAC/HAL host fakes and the radio's pairing state so a test
    /// never inherits another test's register bank, clock, AES transport or
    /// keys (the suite runs `--test-threads=1`, so all of these are
    /// process-wide singletons).
    fn reset_host_fakes() {
        FakeAnalog::reset();
        fake_clock::reset();
        tlsr8266_hal::mcu::crypto::fake_crypto::reset();
        reset_radio_state_for_test();
    }

    /// Install `key` as the BLE session key.
    fn set_session_key(key: [u8; 16]) {
        let mut credentials = pair_credentials_snapshot();
        credentials.pair_sk = key;
        set_pair_credentials(credentials);
    }

    /// Install `key` as the mesh long-term key.
    fn set_mesh_ltk(key: [u8; 16]) {
        let mut credentials = pair_credentials_snapshot();
        credentials.pair_ltk = key;
        set_pair_credentials(credentials);
    }

    /// Session key installed by `setup_pair_state`.
    const TEST_SESSION_SK: [u8; 16] = [0xBB; 16];

    /// The 48-byte wire image of a `Packet`, for before/after comparisons that
    /// do not depend on which union field the code under test wrote.
    fn packet_bytes(packet: &Packet) -> Vec<u8> {
        // SAFETY: `Packet` is a `#[repr(C, align(4))]` union of wire-format
        // structs; reading it as a byte slice of its own size is the same view
        // the RF driver takes, and the reference is live for the whole call.
        unsafe {
            core::slice::from_raw_parts(
                core::ptr::addr_of!(*packet) as *const u8,
                core::mem::size_of::<Packet>(),
            )
            .to_vec()
        }
    }

    /// Offset of `field` inside `packet`, used to pin the wire layout that the
    /// AES calls index into.
    fn field_offset<T>(packet: &Packet, field: *const T) -> usize {
        field as usize - core::ptr::addr_of!(*packet) as usize
    }

    /// Encrypt the ATT payload of `packet` in place and store the resulting MIC
    /// in `src`, exactly as `pair_enc_packet` would, so `pair_dec_packet`
    /// authenticates it with the real AES-CCM implementation.
    fn seal_pair_packet(packet: &mut Packet) {
        // `pair_dec_packet` copies the sequence number into IVM[5..8] first.
        let mut ivm = [0xAAu8; 8];
        ivm[5..8].copy_from_slice(&packet.att_write().value.sno);

        let data_len = packet.head().l2cap_len as usize - 8;
        let mut mic = [0u8; 2];

        // SAFETY: `dst` starts the encrypted payload and `data_len` is the same
        // `l2cap_len - 8` slice `pair_dec_packet` builds, so the range stays
        // inside the caller's `Packet`; it is written only by AES-CCM.
        unsafe {
            let data = core::slice::from_raw_parts_mut(
                core::ptr::addr_of_mut!(packet.att_write_mut().value.dst) as *mut u8,
                data_len,
            );
            aes_att_encryption_packet(&TEST_SESSION_SK, &ivm, &mut mic, data);
        }
        packet.att_write_mut().value.src = mic;
    }

    /// Decrypt the LL-app payload of `packet` in place with `key`/`ivm` and
    /// report whether the MIC in `value.dst` authenticates.
    fn unseal_ll_packet(
        packet: &mut Packet,
        key: &[u8; 16],
        ivm: &[u8; 8],
    ) -> Result<(), MicMismatch> {
        let data_len = ((packet.head().l2cap_len & 0xff) - 10) as usize;
        let mic = packet.ll_app().value.dst.to_le_bytes();

        // SAFETY: `op` starts the ciphertext and `data_len = l2cap_len - 10` is
        // the length `pair_enc_packet` used, so the range stays inside `Packet`.
        unsafe {
            let data = core::slice::from_raw_parts_mut(
                core::ptr::addr_of_mut!(packet.ll_app_mut().value.op),
                data_len,
            );
            aes_att_decryption_packet(key, ivm, &mic, data)
        }
    }

    // Helper function to create a test packet with ATT write structure
    fn create_test_packet() -> Packet {
        let mut packet = Packet {
            l2cap_data: PacketL2capData {
                l2cap_len: 0,
                chan_id: 0,
                opcode: 0,
                handle: 0,
                handle1: 0,
                value: [0; 30],
            },
        };

        // Set up the L2CAP header
        packet.head_mut().l2cap_len = 16;

        // Set up the write value structure with test data
        packet.att_write_mut().value.sno = [0x01, 0x02, 0x03]; // Sequence number
        packet.att_write_mut().value.src = [0x34, 0x12]; // Source address

        packet
    }

    // Helper to set up global state for testing
    fn setup_pair_state() {
        // Set up security enable flag
        set_security_enabled(true);

        // Initialize pair initialization vector
        PAIR_IVM.lock().fill(0xAA); // Fill with recognizable pattern

        // Initialize session key
        set_session_key(TEST_SESSION_SK);
    }

    #[test]
    fn test_pair_dec_packet_security_disabled() {
        // Arrange
        reset_host_fakes();
        set_security_enabled(false);
        let mut packet = create_test_packet();
        let before = packet_bytes(&packet);

        // Act
        let result = dec_packet(&mut packet);

        // Assert
        assert!(result.is_err());
        assert_eq!(
            packet_bytes(&packet),
            before,
            "no crypto may run while security is disabled"
        );
    }

    #[test]
    fn test_pair_dec_packet_security_enabled_success() {
        // Arrange
        reset_host_fakes();
        setup_pair_state();
        let mut packet = create_test_packet();
        // Seal the payload with the session key and the IV pair_dec_packet builds,
        // so the real AES-CCM authentication can succeed.
        seal_pair_packet(&mut packet);

        // Act
        let result = dec_packet(&mut packet);

        // Assert
        assert!(result.is_ok());

        // Verify the IV was updated with sequence number
        let pair_ivm = PAIR_IVM.lock();
        assert_eq!(pair_ivm[5], 0x01);
        assert_eq!(pair_ivm[6], 0x02);
        assert_eq!(pair_ivm[7], 0x03);
    }

    #[test]
    fn test_pair_dec_packet_security_enabled_failure() {
        // Arrange
        reset_host_fakes();
        setup_pair_state();
        let mut packet = create_test_packet();
        seal_pair_packet(&mut packet);
        // A sealed packet with one MIC byte flipped can never authenticate:
        // the compared tag byte differs from the expected byte by construction.
        packet.att_write_mut().value.src[0] ^= 0xff;

        // Act
        let result = dec_packet(&mut packet);

        // Assert
        assert!(result.is_err());
    }

    #[test]
    fn test_pair_dec_packet_l2cap_len_bounds() {
        // `l2cap_len` is peer-controlled and `data_len = l2cap_len - 8`, so the
        // function must reject lengths that underflow it or make the in-place
        // slice leave `PacketAttWrite` (accepted range 9..=33).
        for l2cap_len in [0u16, 8, 34, 255] {
            reset_host_fakes();
            setup_pair_state();
            let mut packet = create_test_packet();
            packet.head_mut().l2cap_len = l2cap_len;
            let before = packet_bytes(&packet);

            assert_eq!(
                dec_packet(&mut packet),
                Err(()),
                "l2cap_len {l2cap_len} must be rejected"
            );
            assert_eq!(
                packet_bytes(&packet),
                before,
                "l2cap_len {l2cap_len}: a rejected packet must not be decrypted"
            );
        }

        // Both boundaries are legitimate: seal them so the real AES-CCM
        // authentication succeeds on the smallest and largest payload.
        for l2cap_len in [9u16, 33] {
            reset_host_fakes();
            setup_pair_state();
            let mut packet = create_test_packet();
            packet.head_mut().l2cap_len = l2cap_len;
            seal_pair_packet(&mut packet);

            assert!(
                dec_packet(&mut packet).is_ok(),
                "l2cap_len {l2cap_len} must be accepted"
            );
        }
    }

    #[test]
    fn test_pair_dec_packet_iv_updates() {
        // Arrange
        reset_host_fakes();
        setup_pair_state();
        let mut packet = create_test_packet();
        packet.att_write_mut().value.sno = [0xF1, 0xF2, 0xF3]; // Different sequence number
        seal_pair_packet(&mut packet);

        // Act
        let result = dec_packet(&mut packet);

        // Assert
        assert!(result.is_ok());

        // Verify IV was updated with new sequence number
        let pair_ivm = PAIR_IVM.lock();
        assert_eq!(pair_ivm[5], 0xF1);
        assert_eq!(pair_ivm[6], 0xF2);
        assert_eq!(pair_ivm[7], 0xF3);
    }

    #[test]
    fn test_pair_dec_packet_parameter_passing() {
        // Arrange
        reset_host_fakes();
        setup_pair_state();
        let mut packet = create_test_packet();

        // The arguments `pair_dec_packet` passes to AES are pinned by sealing the
        // packet with exactly the session key and the IVM the function builds
        // (`PAIR_IVM` with the sequence number copied into [5..8]) and by putting
        // the MIC where it reads it (`value.src`). Any other key, IV or MIC
        // position fails authentication below.
        seal_pair_packet(&mut packet);

        // Act
        let result = dec_packet(&mut packet);

        // Assert
        assert!(result.is_ok());
    }

    // Helper function to create a test packet with LL app structure suitable for encryption
    fn create_test_ll_packet() -> Packet {
        let mut packet = Packet {
            ll_app: PacketLlApp {
                head: PacketL2capHead {
                    dma_len: 0,
                    _type: 0,
                    rf_len: 0,
                    l2cap_len: 20,
                    chan_id: 4,
                },
                opcode: 0x1b,
                handle: 0x12,
                handle1: 0,
                value: Default::default(),
                rsv: [0; 10],
            },
        };

        // Set up source as a u16 value (little endian in memory)
        packet.ll_app_mut().value.src = 0x1234;

        packet
    }

    #[test]
    fn test_pair_enc_packet_security_disabled() {
        // Arrange
        reset_host_fakes();
        set_security_enabled(false);
        let mut packet = create_test_ll_packet();
        let before = packet_bytes(&packet);

        // Act
        enc_packet(&mut packet);

        // Assert
        assert_eq!(
            packet_bytes(&packet),
            before,
            "no crypto may run while security is disabled"
        );
    }

    #[test]
    fn test_pair_enc_packet_security_enabled() {
        // Arrange
        reset_host_fakes();
        setup_pair_state();
        let mut packet = create_test_ll_packet();

        // Seed the system-tick register instead of mocking the accessor: off
        // target, `read_reg_system_tick` reads the FakeMmio bank, so the
        // sequence number is derived from this value.
        let test_tick: u32 = 0x123456;
        fake_clock::set_ticks(u64::from(test_tick));

        // Act
        enc_packet(&mut packet);

        // Assert
        // Verify sequence number was set from system tick
        assert_eq!(packet.ll_app().value.sno[0], (test_tick & 0xFF) as u8); // 0x56
        assert_eq!(
            packet.ll_app().value.sno[1],
            ((test_tick >> 8) & 0xFF) as u8
        ); // 0x34
        assert_eq!(
            packet.ll_app().value.sno[2],
            ((test_tick >> 16) & 0xFF) as u8
        ); // 0x12

        // The packet was encrypted with the session key and the IV the function
        // published in PAIR_IVS: decrypting it must authenticate.
        let ivm = *PAIR_IVS.lock();
        assert!(
            unseal_ll_packet(&mut packet, &TEST_SESSION_SK, &ivm).is_ok(),
            "the packet must decrypt with the session key and the published IV"
        );
    }

    #[test]
    fn test_pair_enc_packet_iv_updates() {
        // Arrange
        reset_host_fakes();
        setup_pair_state();
        let mut packet = create_test_ll_packet();

        // Seed the system-tick register; the IV must carry this value.
        let test_tick: u32 = 0xABCDEF;
        fake_clock::set_ticks(u64::from(test_tick));

        // Fill PAIR_IVS with recognizable pattern for testing
        PAIR_IVS.lock().fill(0xAA);

        // Act
        enc_packet(&mut packet);

        // Assert
        // Verify IV was updated with sequence number
        let pair_ivs = *PAIR_IVS.lock();
        assert_eq!(pair_ivs[3], (test_tick & 0xFF) as u8); // 0xEF
        assert_eq!(pair_ivs[4], ((test_tick >> 8) & 0xFF) as u8); // 0xCD
        assert_eq!(pair_ivs[5], ((test_tick >> 16) & 0xFF) as u8); // 0xAB

        // Verify IV was updated with source address
        assert_eq!(pair_ivs[6], 0x34); // Low byte of 0x1234
        assert_eq!(pair_ivs[7], 0x12); // High byte of 0x1234

        // The IV that was published is the one the payload was encrypted with
        assert!(
            unseal_ll_packet(&mut packet, &TEST_SESSION_SK, &pair_ivs).is_ok(),
            "the payload must decrypt with the IV the function published"
        );
    }

    #[test]
    fn test_pair_enc_packet_parameter_passing() {
        // Arrange
        reset_host_fakes();
        setup_pair_state();
        let mut packet = create_test_ll_packet();

        // Seed the system-tick register; the IV must carry this value.
        let test_tick: u32 = 0x123456;
        fake_clock::set_ticks(u64::from(test_tick));

        // Set recognizable session key pattern
        const PARAM_SK: [u8; 16] = [0xCC; 16];
        set_session_key(PARAM_SK);

        // Act
        enc_packet(&mut packet);

        // Assert
        // The IV carries the tick and the packet source address
        let ivm = *PAIR_IVS.lock();
        assert_eq!(ivm[3], 0x56); // Low byte of tick
        assert_eq!(ivm[4], 0x34); // Middle byte of tick
        assert_eq!(ivm[5], 0x12); // High byte of tick
        assert_eq!(ivm[6], 0x34); // Low byte of source
        assert_eq!(ivm[7], 0x12); // High byte of source

        // The MIC went to the 2-byte `value.dst` field and the payload length is
        // `l2cap_len - 10`: decrypting with that exact key, IV and MIC succeeds.
        assert!(
            unseal_ll_packet(&mut packet, &PARAM_SK, &ivm).is_ok(),
            "the packet must decrypt with the session key the state holds"
        );
    }

    #[test]
    fn test_pair_enc_packet_wrong_channel() {
        // Arrange
        reset_host_fakes();
        setup_pair_state();
        let mut packet = create_test_ll_packet();
        packet.head_mut().chan_id = 5; // Different channel than required (4)
        let before = packet_bytes(&packet);

        // Act
        enc_packet(&mut packet);

        // Assert
        assert_eq!(
            packet_bytes(&packet),
            before,
            "a packet that fails the encryption gate must not be touched"
        );
    }

    #[test]
    fn test_pair_enc_packet_wrong_opcode() {
        // Arrange
        reset_host_fakes();
        setup_pair_state();
        let mut packet = create_test_ll_packet();
        packet.ll_app_mut().opcode = 0x1c; // Different opcode than required (0x1b)
        let before = packet_bytes(&packet);

        // Act
        enc_packet(&mut packet);

        // Assert
        assert_eq!(
            packet_bytes(&packet),
            before,
            "a packet that fails the encryption gate must not be touched"
        );
    }

    #[test]
    fn test_pair_enc_packet_wrong_handle() {
        // Arrange
        reset_host_fakes();
        setup_pair_state();
        let mut packet = create_test_ll_packet();
        packet.ll_app_mut().handle = 0x13; // Different handle than required (0x12)
        let before = packet_bytes(&packet);

        // Act
        enc_packet(&mut packet);

        // Assert
        assert_eq!(
            packet_bytes(&packet),
            before,
            "a packet that fails the encryption gate must not be touched"
        );
    }

    #[test]
    fn test_pair_enc_packet_l2cap_len_bounds() {
        // The low byte of `l2cap_len` drives `data_len = (l2cap_len & 0xff) - 10`:
        // below 10 it would underflow, above 33 it would leave `PacketLlApp`.
        // Both must return before the AES call instead of panicking, leaving the
        // MIC and payload bytes untouched (`rf_len` is 0 here, as it is on the
        // real ATT path before the link layer fills it in).
        for l2cap_len in [9u16, 0, 34] {
            reset_host_fakes();
            setup_pair_state();
            fake_clock::set_ticks(0x123456u64);
            let mut packet = create_test_ll_packet();
            packet.head_mut().l2cap_len = l2cap_len;
            let before = packet_bytes(&packet);

            enc_packet(&mut packet);

            let after = packet_bytes(&packet);
            assert_eq!(
                &after[18..],
                &before[18..],
                "l2cap_len {l2cap_len}: the MIC and payload must not be written"
            );
        }

        // The legitimate length still encrypts: 20 -> data_len 10.
        reset_host_fakes();
        setup_pair_state();
        fake_clock::set_ticks(0x123456u64);
        let mut packet = create_test_ll_packet(); // l2cap_len == 20
        let before = packet_bytes(&packet);

        enc_packet(&mut packet);

        let after = packet_bytes(&packet);
        assert_ne!(
            &after[20..30],
            &before[20..30],
            "l2cap_len 20 must still encrypt its 10-byte payload"
        );
    }

    // Helper function to create a test mesh packet
    fn create_test_mesh_packet(is_broadcast: bool) -> Packet {
        Packet {
            mesh: MeshPkt {
                head: PacketL2capHead {
                    dma_len: 0,
                    _type: PACKET_TYPE_ENCRYPTED, // Set encrypted flag
                    rf_len: 30,
                    l2cap_len: 20,
                    chan_id: if is_broadcast {
                        MESH_BROADCAST_CHANNEL
                    } else {
                        0x0001
                    },
                },
                src_tx: 0,
                handle1: 0,
                sno: [0; 3],
                src_adr: 0,
                op: 0,
                vendor_id: 0,
                par: [0; 10],
                internal_par1: [0; 5],
                ttl: 0,
                internal_par2: [0; 4],
                dst_adr: 0,
                no_use: [0; 4],
            },
        }
    }

    #[test]
    fn test_pair_dec_packet_mesh_security_disabled() {
        // Arrange
        reset_host_fakes();
        set_security_enabled(false);
        let mut packet = create_test_mesh_packet(false);
        let before = packet_bytes(&packet);

        // Act
        let result = dec_packet_mesh(&mut packet);

        // Assert
        assert!(result.is_ok()); // Should return true when security is disabled
        assert_eq!(
            packet_bytes(&packet),
            before,
            "no crypto may run while security is disabled"
        );
    }

    #[test]
    fn test_pair_dec_packet_mesh_no_encryption_flag() {
        // Arrange
        reset_host_fakes();
        set_security_enabled(true);
        let mut packet = create_test_mesh_packet(false);
        packet.head_mut()._type = 0; // Clear encryption flag
        let before = packet_bytes(&packet);

        // Act
        let result = dec_packet_mesh(&mut packet);

        // Assert
        assert!(result.is_err()); // Should return false when encryption flag is not set
        assert_eq!(
            packet_bytes(&packet),
            before,
            "a packet without the encryption flag must not be decrypted"
        );
    }

    #[test]
    fn test_pair_dec_packet_mesh_invalid_length() {
        // Arrange
        reset_host_fakes();
        set_security_enabled(true);
        let mut packet = create_test_mesh_packet(false);
        packet.head_mut().rf_len = 0x26; // This makes rf_len - 0x12 > 0x13
        let before = packet_bytes(&packet);

        // Act
        let result = dec_packet_mesh(&mut packet);

        // Assert
        assert!(result.is_err()); // Should return false for invalid length
        assert_eq!(
            packet_bytes(&packet),
            before,
            "an over-long packet must not be decrypted"
        );
    }

    #[test]
    fn test_pair_dec_packet_mesh_direct_rf_len_bounds() {
        // Same bound on the decrypt side: a short frame must be rejected by the
        // checked subtraction instead of underflowing, an over-long one by the
        // 0x13 ceiling that protects the `rf_len - 0xb` MIC pointer.
        for rf_len in [0x11u8, 0x26] {
            reset_host_fakes();
            set_security_enabled(true);
            let mut packet = create_test_mesh_packet(false);
            packet.head_mut().rf_len = rf_len;
            let before = packet_bytes(&packet);

            assert_eq!(
                dec_packet_mesh(&mut packet),
                Err(()),
                "rf_len {rf_len:#04x} must be rejected"
            );
            assert_eq!(
                packet_bytes(&packet),
                before,
                "rf_len {rf_len:#04x}: a rejected frame must not be decrypted"
            );
        }
    }

    #[test]
    fn test_pair_dec_packet_mesh_broadcast_success() {
        // Arrange
        reset_host_fakes();
        set_security_enabled(true);
        let mut packet = create_test_mesh_packet(true); // Create broadcast packet

        // Set up pairing state with LTK
        set_mesh_ltk([0xDD; 16]); // Recognizable pattern

        // Encrypt with that LTK: the LTK, the 8-byte wire IV at `rf_len` and the
        // 0x1c-byte body from `sno` are all pinned by the round trip, because
        // decryption only authenticates if every one of them matches.
        enc_packet_mesh(&mut packet);

        // Act
        let result = dec_packet_mesh(&mut packet);

        // Assert
        assert!(result.is_ok());
    }

    #[test]
    fn test_pair_dec_packet_mesh_broadcast_failure() {
        // Arrange
        reset_host_fakes();
        set_security_enabled(true);
        let mut packet = create_test_mesh_packet(true); // Create broadcast packet

        // Set up pairing state with LTK
        set_mesh_ltk([0xDD; 16]);

        // Seal the packet, then break the MIC: one flipped MIC byte can never
        // match the computed tag byte.
        enc_packet_mesh(&mut packet);
        packet.mesh_mut().internal_par2[1] ^= 0xff;

        // Act
        let result = dec_packet_mesh(&mut packet);

        // Assert
        assert!(result.is_err());
    }

    #[test]
    fn test_pair_dec_packet_mesh_broadcast_mic_offset() {
        // Verify that broadcast decryption reads the MIC from internal_par2[1] (absolute offset 41).
        // MeshPkt is repr(C, align(4)): vendor_id is u16 so there is 1 byte of alignment padding
        // at offset 21. This makes internal_par2 land at offset 40, and internal_par2[1] at
        // offset 41. The 0x1c-byte data region covers sno(13)..internal_par2[0](40) inclusive.
        reset_host_fakes();
        set_security_enabled(true);
        let mut packet = create_test_mesh_packet(true); // broadcast
        set_mesh_ltk([0xDD; 16]);

        // Pin the offsets the AES call indexes into.
        assert_eq!(
            field_offset(&packet, core::ptr::addr_of!(packet.mesh().sno)),
            13,
            "the encrypted body must start at sno (offset 13)"
        );
        assert_eq!(
            field_offset(&packet, core::ptr::addr_of!(packet.mesh().internal_par2)),
            40,
            "internal_par2 must sit at offset 40"
        );

        enc_packet_mesh(&mut packet);

        // Corrupting the byte at offset 41 must break authentication, which is
        // what proves that offset is where the MIC is read from.
        let mic_byte = packet.mesh().internal_par2[1];
        packet.mesh_mut().internal_par2[1] ^= 0xff;
        assert!(
            dec_packet_mesh(&mut packet).is_err(),
            "a flipped MIC byte at offset 41 must fail authentication"
        );

        // Restore the MIC and re-seal, so the same packet authenticates.
        packet.mesh_mut().internal_par2[1] = mic_byte;
        enc_packet_mesh(&mut packet);
        assert!(dec_packet_mesh(&mut packet).is_ok());
    }

    /// Integration test: verifies that pair_enc/dec_packet_mesh passes the correct byte
    /// contents to AES when the MeshPkt struct fields are set. This catches regressions
    /// if the struct layout is changed (e.g. padding removed, fields reordered) because
    /// the data slice would no longer contain the expected bytes at the expected positions.
    ///
    /// Broadcast payload layout (0x1c = 28 bytes from sno@13 to internal_par2[0]@40 inclusive):
    ///   data[0..3]   = sno              (offsets 13-15)
    ///   data[3..5]   = src_adr          (offsets 16-17, little-endian)
    ///   data[5..7]   = dst_adr          (offsets 18-19, little-endian)
    ///   data[7]      = op               (offset 20)
    ///   data[8]      = PADDING          (offset 21 — u16 alignment padding, value is undefined)
    ///   data[9]      = vendor_id lo     (offset 22, little-endian lo byte)
    ///   data[10]     = vendor_id hi     (offset 23, little-endian hi byte)
    ///   data[11..21] = par[0..10]       (offsets 24-33)
    ///   data[21..26] = internal_par1    (offsets 34-38)
    ///   data[26]     = ttl              (offset 39)
    ///   data[27]     = internal_par2[0] (offset 40)
    ///   MIC written to internal_par2[1..3] (offsets 41-42)
    ///
    /// REGRESSION SIGNAL: vendor_id is at data[9..11], NOT data[8..10]. If MeshPkt.vendor_id
    /// is changed to [u8; 2] (removing the padding), vendor_id lo shifts to data[8] and the
    /// assertion `data[9] == vendor_id_lo` fails with the wrong byte value. Additionally, the
    /// data length would shrink to 0x1b, catching both issues simultaneously.
    #[test]
    fn test_pair_enc_packet_mesh_broadcast_struct_layout_integration() {
        // The broadcast AES call indexes into the `MeshPkt` wire layout, so the
        // offsets below are the contract this test pins. Previously they were
        // asserted indirectly, through the byte slice handed to a mocked AES;
        // they are asserted directly here, which is stronger, and the encrypted
        // region is then checked against them.
        //
        // Broadcast payload layout (0x1c = 28 bytes from sno@13 to
        // internal_par2[0]@40 inclusive):
        //   data[0..3]   = sno              (offsets 13-15)
        //   data[3..5]   = src_adr          (offsets 16-17, little-endian)
        //   data[5..7]   = dst_adr          (offsets 18-19, little-endian)
        //   data[7]      = op               (offset 20)
        //   data[8]      = PADDING          (offset 21 — u16 alignment padding)
        //   data[9..11]  = vendor_id        (offsets 22-23, little-endian)
        //   data[11..21] = par[0..10]       (offsets 24-33)
        //   data[21..26] = internal_par1    (offsets 34-38)
        //   data[26]     = ttl              (offset 39)
        //   data[27]     = internal_par2[0] (offset 40)
        //   MIC written to internal_par2[1..3] (offsets 41-42)
        //
        // REGRESSION SIGNAL: vendor_id is at offset 22, NOT 21. If `MeshPkt.vendor_id`
        // is changed to `[u8; 2]` (removing the padding), the offset assertion fails.
        reset_host_fakes();
        set_security_enabled(true);
        set_mesh_ltk([0x00; 16]);

        let mut packet = Packet {
            mesh: MeshPkt {
                head: PacketL2capHead {
                    dma_len: 0,
                    _type: PACKET_TYPE_ENCRYPTED,
                    rf_len: 30,
                    l2cap_len: 20,
                    chan_id: MESH_BROADCAST_CHANNEL,
                },
                src_tx: 0,
                handle1: 0,
                sno: [0x01, 0x02, 0x03],
                src_adr: 0x0504, // little-endian: [0x04, 0x05]
                dst_adr: 0x0706, // little-endian: [0x06, 0x07]
                op: 0x08,
                vendor_id: 0x2211, // lo=0x11 at offset 22, hi=0x22 at offset 23
                par: [0x33, 0x44, 0x55, 0x66, 0x77, 0x88, 0x99, 0xAA, 0xBB, 0xCC],
                internal_par1: [0x15, 0x16, 0x17, 0x18, 0x19],
                ttl: 0x1A,
                internal_par2: [0x1B, 0x00, 0x00, 0x00], // [0] in data, [1..3] overwritten by MIC
                no_use: [0; 4],
            },
        };

        // Pin every offset the AES call slices.
        assert_eq!(
            field_offset(&packet, core::ptr::addr_of!(packet.mesh().sno)),
            13,
            "the encrypted body starts at sno (offset 13)"
        );
        assert_eq!(
            field_offset(&packet, core::ptr::addr_of!(packet.mesh().src_adr)),
            16,
            "src_adr sits at offset 16"
        );
        assert_eq!(
            field_offset(&packet, core::ptr::addr_of!(packet.mesh().dst_adr)),
            18,
            "dst_adr sits at offset 18"
        );
        assert_eq!(
            field_offset(&packet, core::ptr::addr_of!(packet.mesh().op)),
            20,
            "op sits at offset 20"
        );
        assert_eq!(
            field_offset(&packet, core::ptr::addr_of!(packet.mesh().vendor_id)),
            22,
            "vendor_id sits at offset 22, after the u16 alignment padding at 21"
        );
        assert_eq!(
            field_offset(&packet, core::ptr::addr_of!(packet.mesh().par)),
            24,
            "par sits at offset 24"
        );
        assert_eq!(
            field_offset(&packet, core::ptr::addr_of!(packet.mesh().internal_par1)),
            34,
            "internal_par1 sits at offset 34"
        );
        assert_eq!(
            field_offset(&packet, core::ptr::addr_of!(packet.mesh().ttl)),
            39,
            "ttl sits at offset 39"
        );
        assert_eq!(
            field_offset(&packet, core::ptr::addr_of!(packet.mesh().internal_par2)),
            40,
            "internal_par2 sits at offset 40"
        );

        let before = packet_bytes(&packet);

        enc_packet_mesh(&mut packet);

        let after = packet_bytes(&packet);

        // Exactly [13, 41) is encrypted (0x1c bytes, sno through
        // internal_par2[0]) and exactly [41, 43) holds the MIC; everything else
        // is untouched.
        for offset in 0..13 {
            assert_eq!(
                after[offset], before[offset],
                "byte {offset} is outside the encrypted region"
            );
        }
        for offset in 43..after.len() {
            assert_eq!(
                after[offset], before[offset],
                "byte {offset} is outside the encrypted region and the MIC"
            );
        }
        assert_ne!(
            &after[13..41],
            &before[13..41],
            "the 0x1c-byte broadcast body must be encrypted in place"
        );

        // The MIC and body are consistent with the LTK and wire IV.
        assert!(
            dec_packet_mesh(&mut packet).is_ok(),
            "the encrypted broadcast packet must authenticate"
        );
    }

    #[test]
    fn test_pair_dec_packet_mesh_direct_success() {
        // Arrange
        reset_host_fakes();
        set_security_enabled(true);
        let mut packet = create_test_mesh_packet(false); // Create direct packet
        packet.head_mut().rf_len = 0x20; // Set suitable RF length for testing

        // Set up pairing state with LTK
        set_mesh_ltk([0xEE; 16]);

        // Encrypt with that LTK: the key, the 8-byte IV at `handle1` and the
        // `rf_len - 0x12` byte payload are all pinned by the round trip.
        enc_packet_mesh(&mut packet);

        // Act
        let result = dec_packet_mesh(&mut packet);

        // Assert
        assert!(result.is_ok());
    }

    #[test]
    fn test_pair_dec_packet_mesh_direct_failure() {
        // Arrange
        reset_host_fakes();
        set_security_enabled(true);
        let mut packet = create_test_mesh_packet(false); // Create direct packet

        // Set up pairing state with LTK
        set_mesh_ltk([0xEE; 16]);

        // Seal the packet, then break one MIC byte: the direct MIC is the 4-byte
        // field at offset `rf_len + 2`.
        enc_packet_mesh(&mut packet);
        let rf_len = packet.head().rf_len as usize;
        let base = core::ptr::addr_of!(packet) as *mut u8;
        // SAFETY: `rf_len + 2` is the first MIC byte the decrypt path reads, and
        // `rf_len <= 0x25` keeps it inside the 48-byte `Packet`.
        unsafe {
            *base.add(rf_len + 2) ^= 0xff;
        }

        // Act
        let result = dec_packet_mesh(&mut packet);

        // Assert
        assert!(result.is_err());
    }

    #[test]
    fn test_pair_enc_packet_mesh_security_disabled() {
        // Arrange
        reset_host_fakes();
        set_security_enabled(false);
        let mut packet = create_test_mesh_packet(false);
        let before = packet_bytes(&packet);

        // Act
        enc_packet_mesh(&mut packet);

        // Assert
        assert_eq!(
            packet_bytes(&packet),
            before,
            "no crypto may run while security is disabled"
        );
    }

    #[test]
    fn test_pair_enc_packet_mesh_broadcast() {
        // Arrange
        reset_host_fakes();
        set_security_enabled(true);
        let mut packet = create_test_mesh_packet(true); // Create broadcast packet

        // Set up pairing state with LTK
        set_mesh_ltk([0xDD; 16]); // Recognizable pattern

        let before = packet_bytes(&packet);

        // Act
        enc_packet_mesh(&mut packet);

        // Assert
        assert_ne!(
            &packet_bytes(&packet)[13..41],
            &before[13..41],
            "the broadcast body must be encrypted"
        );
    }

    #[test]
    fn test_pair_enc_packet_mesh_broadcast_parameter_passing() {
        // Arrange
        reset_host_fakes();
        set_security_enabled(true);
        let mut packet = create_test_mesh_packet(true); // Create broadcast packet

        // Set up pairing state with LTK
        set_mesh_ltk([0xDD; 16]); // Recognizable pattern

        // Act
        enc_packet_mesh(&mut packet);

        // Assert
        // The LTK, the 8-byte IV at `rf_len`, the 2-byte MIC at
        // `internal_par2[1]` and the 0x1c-byte body are all pinned by the round
        // trip: a different key, IV, MIC length or body length fails to
        // authenticate.
        assert!(
            dec_packet_mesh(&mut packet).is_ok(),
            "the broadcast packet must decrypt with the LTK the state holds"
        );
    }

    #[test]
    fn test_pair_enc_packet_mesh_direct() {
        // Arrange
        reset_host_fakes();
        set_security_enabled(true);
        let mut packet = create_test_mesh_packet(false); // Create direct packet
        packet.head_mut().rf_len = 0x20; // Set specific RF length for testing

        // Set up pairing state with LTK
        set_mesh_ltk([0xEE; 16]); // Different recognizable pattern

        let before = packet_bytes(&packet);

        // Act
        enc_packet_mesh(&mut packet);

        // Assert
        // The direct payload is `rf_len - 0x12` bytes from `op` (offset 20).
        assert_ne!(
            &packet_bytes(&packet)[20..20 + (0x20 - 0x12)],
            &before[20..20 + (0x20 - 0x12)],
            "the direct payload must be encrypted"
        );
    }

    #[test]
    fn test_pair_enc_packet_mesh_direct_parameter_passing() {
        // Arrange
        reset_host_fakes();
        set_security_enabled(true);
        let mut packet = create_test_mesh_packet(false); // Create direct packet
        packet.head_mut().rf_len = 0x22; // Set specific RF length for testing

        // Set up pairing state with LTK
        set_mesh_ltk([0xEE; 16]); // Different recognizable pattern

        // Act
        enc_packet_mesh(&mut packet);

        // Assert
        // The LTK, the 8-byte IV at `handle1`, the 4-byte MIC at `rf_len + 2` and
        // the `rf_len - 0x12` byte payload are all pinned by the round trip.
        assert!(
            dec_packet_mesh(&mut packet).is_ok(),
            "the direct packet must decrypt with the LTK the state holds"
        );
    }

    #[test]
    fn test_pair_enc_packet_mesh_direct_rf_len_bounds() {
        // Direct branch only: `payload_len = rf_len - 0x12` and the MIC pointer
        // sits at `sno + (rf_len - 0xb)`, so a short or over-long `rf_len` must
        // return before any pointer arithmetic or AES call.
        for rf_len in [0x11u8, 0x26] {
            reset_host_fakes();
            set_security_enabled(true);
            set_mesh_ltk([0xEE; 16]);
            let mut packet = create_test_mesh_packet(false);
            packet.head_mut().rf_len = rf_len;
            let before = packet_bytes(&packet);

            enc_packet_mesh(&mut packet);

            assert_eq!(
                packet_bytes(&packet),
                before,
                "rf_len {rf_len:#04x}: an out-of-range direct frame must not be encrypted"
            );
        }

        // 0x1e is a legitimate direct frame (payload_len 0x0c) and still encrypts.
        reset_host_fakes();
        set_security_enabled(true);
        set_mesh_ltk([0xEE; 16]);
        let mut packet = create_test_mesh_packet(false); // rf_len == 0x1e
        let before = packet_bytes(&packet);

        enc_packet_mesh(&mut packet);

        let after = packet_bytes(&packet);
        assert_ne!(
            &after[20..20 + (0x1e - 0x12)],
            &before[20..20 + (0x1e - 0x12)],
            "a 0x1e direct frame must still be encrypted"
        );
    }

    #[test]
    fn test_pair_enc_packet_mesh_varying_rf_lengths() {
        // Test with different RF lengths to verify calculation of payload size.
        //
        // The payload length is observable through the encrypted region's
        // boundaries: `rf_len - 0x12` bytes from `op` (offset 20) are encrypted
        // and the 4-byte MIC lands at `rf_len + 2`. Everything else — including
        // the bytes between the payload end and the MIC — must be untouched.
        let test_cases = [(0x15u8, 0x03usize), (0x18, 0x06), (0x1F, 0x0D)];

        for (rf_len, expected_size) in test_cases {
            reset_host_fakes();
            set_security_enabled(true);
            set_mesh_ltk([0xEE; 16]);

            let mut packet = create_test_mesh_packet(false); // Create direct packet
            packet.head_mut().rf_len = rf_len; // Set specific RF length for testing

            let before = packet_bytes(&packet);

            enc_packet_mesh(&mut packet);

            let after = packet_bytes(&packet);
            let payload_start = 20usize;
            let payload_end = payload_start + expected_size;
            let mic_start = rf_len as usize + 2;
            let mic_end = mic_start + 4;

            for offset in 0..after.len() {
                if (payload_start..payload_end).contains(&offset)
                    || (mic_start..mic_end).contains(&offset)
                {
                    continue;
                }
                assert_eq!(
                    after[offset], before[offset],
                    "rf_len {rf_len:#04x}: byte {offset} is outside the payload and MIC"
                );
            }

            assert!(
                dec_packet_mesh(&mut packet).is_ok(),
                "rf_len {rf_len:#04x}: the encrypted packet must authenticate"
            );
        }
    }

    #[test]
    fn seed_session_ivs_copies_the_first_four_mac_bytes_only() {
        PAIR_IVM.lock().fill(0xFF);
        PAIR_IVS.lock().fill(0xFF);

        seed_session_ivs([0x11, 0x22, 0x33, 0x44, 0x55, 0x66]);

        assert_eq!(
            *PAIR_IVM.lock(),
            [0x11, 0x22, 0x33, 0x44, 0xFF, 0xFF, 0xFF, 0xFF]
        );
        assert_eq!(
            *PAIR_IVS.lock(),
            [0x11, 0x22, 0x33, 0x44, 0xFF, 0xFF, 0xFF, 0xFF]
        );
    }

    #[test]
    fn on_connection_init_seeds_the_ivs_from_the_radio_mac() {
        reset_host_fakes();
        set_mac_id([0xA1, 0xA2, 0xA3, 0xA4, 0xA5, 0xA6]);
        PAIR_IVM.lock().fill(0);
        PAIR_IVS.lock().fill(0);

        on_connection_init();

        assert_eq!(PAIR_IVM.lock()[0..4], [0xA1, 0xA2, 0xA3, 0xA4]);
        assert_eq!(PAIR_IVS.lock()[0..4], [0xA1, 0xA2, 0xA3, 0xA4]);
    }

    #[test]
    fn on_connection_reset_clears_the_login_and_settles_the_pairing_flag() {
        reset_host_fakes();
        set_paired_login(true);
        set_pair_setting_flag(PairAuthState::PairSetted);

        on_connection_reset();

        assert!(!login_ok());
        assert_eq!(pair_setting_flag(), PairAuthState::PairSetted);
    }

    #[test]
    fn auth_aux_frame_accepts_plaintext_when_security_is_disabled() {
        reset_host_fakes();
        set_security_enabled(false);
        let mut packet = create_test_mesh_packet(false);
        let before = packet_bytes(&packet);

        assert_eq!(auth_aux_frame(&mut packet), FrameAuth::Accepted);
        assert_eq!(packet_bytes(&packet), before);
    }

    #[test]
    fn auth_aux_frame_rejects_a_frame_without_the_encryption_flag() {
        reset_host_fakes();
        set_security_enabled(true);
        let mut packet = create_test_mesh_packet(false);
        packet.head_mut()._type &= !PACKET_TYPE_ENCRYPTED;

        assert_eq!(auth_aux_frame(&mut packet), FrameAuth::Rejected);
    }

    #[test]
    fn auth_gatt_frame_rejects_when_security_is_disabled() {
        reset_host_fakes();
        set_security_enabled(false);
        let mut packet = create_test_packet();

        assert_eq!(auth_gatt_frame(&mut packet), FrameAuth::Rejected);
    }

    #[test]
    fn auth_gatt_frame_accepts_a_sealed_packet_and_rejects_a_tampered_one() {
        reset_host_fakes();
        setup_pair_state();
        let mut packet = create_test_packet();
        seal_pair_packet(&mut packet);
        let mut tampered = packet;
        tampered.att_write_mut().value.src[0] ^= 0xFF;

        assert_eq!(auth_gatt_frame(&mut packet), FrameAuth::Accepted);
        assert_eq!(auth_gatt_frame(&mut tampered), FrameAuth::Rejected);
    }

    #[test]
    fn encrypt_tx_packet_leaves_the_packet_alone_when_security_is_disabled() {
        reset_host_fakes();
        set_security_enabled(false);
        let mut packet = create_test_ll_packet();
        let before = packet_bytes(&packet);

        encrypt_tx_packet(&mut packet);

        assert_eq!(packet_bytes(&packet), before);
    }
}
