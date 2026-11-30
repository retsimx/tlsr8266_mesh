//! Legacy mesh administration effects and response assembly.
//!
//! The wire protocol predates the platform split: administration commands and
//! the OTA handshake arrive in the same command frame as a product opcode. The
//! codec in [`crate::mesh::legacy`] decodes the commands; this module owns what
//! they *do*.
//!
//! # Effects
//!
//! Group and device addresses are persisted through
//! [`crate::mesh::addressing`], the node table is rebuilt here, and the product
//! learns about a successful change through one typed
//! [`PlatformEvent`]. The MAC update and both kick-out variants end in a reboot,
//! so their flash work is ordered exactly as the firmware did it and the last
//! step is the product-neutral [`mcu_sw_reboot`]. A pairing chunk is handed to
//! the re-pair state machine.
//!
//! # Responses
//!
//! [`respond_to_request`] answers the five administration queries through
//! [`crate::mesh::legacy::build_admin_response`] and the three mesh OTA opcodes
//! through [`crate::ota::mesh`]. Both paths reproduce the deployed prologue
//! byte for byte: destination is the requester, source is this node
//! little-endian, the vendor id sits at `val[1..3]` and `val[3..13]` starts
//! zeroed. Anything else is refused before the response is touched.
//!
//! # Firmware identity
//!
//! The platform does not compile in a build version. The composition root
//! installs the firmware identity at boot with [`set_firmware_identity`]; the
//! OTA start answer carries [`firmware_identity`]'s version word and the
//! configured vendor id.
//!
//! # Kick-out reset policy
//!
//! [`erase_config_sectors`] preserves the MAC sector (`0x76000`) and erases the
//! reset-count sector (`0x7A000`) last, so a power loss partway through a reset
//! still leaves the sequence state that points at the erased configuration. The
//! active reset slot is always inside the `0x7A000` sector, which is why erasing
//! that sector last is identical to the firmware's "skip the active slot, erase
//! it at the end" order.

use heapless::Vec;
use mesh_protocol::packet_types::PacketAttValue;
use tlsr8266_hal::common::sync::CriticalSectionMutex;
use tlsr8266_hal::drivers::flash::{flash_erase_sector, flash_write_page};
use tlsr8266_hal::pm::mcu_sw_reboot;
use tlsr8266_radio::radio_config;

use crate::api::{FactoryResult, PairingEvent, PlatformEvent, Product};
use crate::config::FirmwareIdentity;
use crate::mesh::events;
use crate::mesh::legacy::{self, AdminCommand};
use crate::mesh::persistence::write_out_of_mesh_credentials;
use crate::mesh::{addressing, node, repair, response, tx};
use crate::ota;

/// Flash sector holding the MAC address; preserved by a kick-out.
const FLASH_ADR_MAC: u32 = 0x76000;
/// End of the configuration area in 512 KiB flash.
const FLASH_ADR_PAR_MAX: u32 = 0x80000;
/// The reset-count sector, erased last so the reset state survives a power loss.
const FLASH_ADR_RESET_CNT: u32 = 0x7A000;
/// Size of one erasable flash sector.
const SECTOR_SIZE: u32 = 0x1000;

/// Numeric legacy `LGT_POWER_ON`; pinned by the tests.
const CMD_POWER_ON: u8 = 0x32;
/// Numeric legacy `LGT_PANIC_MSG`; pinned by the tests.
const CMD_PANIC: u8 = 0x34;

/// The reply-type marker the protocol sets on the first command byte.
const RESPONSE_MARKER: u8 = 0xc0;

/// The three OTA response-type indicators carried in `val[15]`; pinned by the
/// tests.
const IND_START_OTA: u8 = 8;
const IND_OTA_DATA: u8 = 9;
const IND_END_OTA: u8 = 10;

/// The three OTA reply opcodes; pinned by the tests.
const RSP_START_OTA: u8 = 0x25;
const RSP_OTA_DATA: u8 = 0x27;
const RSP_END_OTA: u8 = 0x29;

/// Payload bytes one mesh panic frame carries after its three-byte header.
const PANIC_CHUNK_MAX: usize = 10;

/// The firmware identity installed by the composition root at boot.
static FIRMWARE_IDENTITY: CriticalSectionMutex<FirmwareIdentity> =
    CriticalSectionMutex::new(FirmwareIdentity::new(0, 0, 0));

/// Install the firmware identity the mesh OTA start answer reports.
///
/// The composition root calls this once at boot, before any mesh OTA request
/// can arrive.
pub fn set_firmware_identity(identity: FirmwareIdentity) {
    *FIRMWARE_IDENTITY.lock() = identity;
}

/// The installed firmware identity; zeros when nothing was installed.
pub fn firmware_identity() -> FirmwareIdentity {
    *FIRMWARE_IDENTITY.lock()
}

/// Why the device is being removed from its mesh.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum KickoutReason {
    /// Device is being removed from its current mesh network.
    OutOfMesh = 0,
    /// Device has a default name that needs to be changed.
    DefaultName = 1,
    /// Maximum mode value (used for bounds checking).
    ModeMax = 2,
}

impl TryFrom<u32> for KickoutReason {
    type Error = ();

    /// Convert the wire value from the kick-out command; unknown values fail.
    fn try_from(value: u32) -> Result<Self, Self::Error> {
        match value {
            x if x == KickoutReason::OutOfMesh as u32 => Ok(KickoutReason::OutOfMesh),
            x if x == KickoutReason::DefaultName as u32 => Ok(KickoutReason::DefaultName),
            x if x == KickoutReason::ModeMax as u32 => Ok(KickoutReason::ModeMax),
            _ => Err(()),
        }
    }
}

/// What a kick-out needs after the configuration was erased.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum KickoutAction {
    /// Erase and reboot; nothing needs re-writing.
    ErasePairingAndReboot,
    /// Erase first, then re-write the out-of-mesh pairing credentials, then
    /// reboot.
    WriteOutOfMeshCredentialsAndReboot,
}

/// Decide what a kick-out reason needs. Pure: the caller erases and reboots.
pub fn plan_kick_out(reason: KickoutReason) -> KickoutAction {
    match reason {
        KickoutReason::OutOfMesh => KickoutAction::WriteOutOfMeshCredentialsAndReboot,
        KickoutReason::DefaultName | KickoutReason::ModeMax => KickoutAction::ErasePairingAndReboot,
    }
}

/// Erase every configuration sector, preserving the MAC sector.
///
/// The reset-count sector is erased **last**: if power is lost partway through
/// the reset, the sequence byte that points at the partly erased configuration
/// survives. The active reset slot is always inside the `0x7A000` sector, so
/// erasing that sector last is identical to the firmware's skip-and-erase-last
/// order, without a second erase of the same sector.
pub fn erase_config_sectors() {
    // Erasing is a multi-step hardware sequence that must not be interrupted.
    critical_section::with(|_| {
        // Every sector above the MAC sector except the reset-count sector.
        for sector in (FLASH_ADR_MAC + SECTOR_SIZE..FLASH_ADR_PAR_MAX).step_by(SECTOR_SIZE as usize)
        {
            if sector != FLASH_ADR_RESET_CNT {
                // A sector that fails to erase simply stays intact; the config
                // record it holds is then still found by the boot scan.
                let _ = flash_erase_sector(sector);
            }
        }

        // A failed erase of the reset-count sector is not fatal: the sequence
        // restarts from whatever the sector still holds on the next boot.
        let _ = flash_erase_sector(FLASH_ADR_RESET_CNT);
    });
}

/// Execute one decoded legacy administration command.
///
/// Effects are ordered the way the deployed firmware ran them; a successful
/// change is reported to the product through exactly one typed event. A failed
/// table update raises no event and touches nothing else.
pub fn execute<P: Product>(command: AdminCommand) {
    match command {
        AdminCommand::AddGroup(group) => {
            if addressing::add_group(group).is_ok() {
                P::on_event(PlatformEvent::GroupChanged { added: true, group });
            }
        }
        AdminCommand::RemoveGroup(group) => {
            if addressing::remove_group(group).is_ok() {
                P::on_event(PlatformEvent::GroupChanged {
                    added: false,
                    group,
                });
            }
        }
        AdminCommand::AssignAddress { addr, params } => {
            if (!addressing::dev_addr_with_mac_flag(&params)
                || addressing::dev_addr_with_mac_match(&params))
                && addressing::add_device_address(addr).is_ok()
            {
                node::init_table();
                repair::mesh_device_address_validation_completed();
                P::on_event(PlatformEvent::AddressAssigned { addr });
            }
        }
        AdminCommand::SetMac(mac) => {
            // The reboot below happens either way, so a failed program is not
            // observable in this path; the MAC is regenerated on the next boot
            // when flash still reads erased.
            let _ = flash_erase_sector(FLASH_ADR_MAC);
            let _ = flash_write_page(FLASH_ADR_MAC, mac.len() as u32, mac.as_ptr());
            // Publish the new identity to the platform tables before the reset,
            // so the next boot-time load and host tests observe the same MAC.
            addressing::set_mac_id(mac);
            mcu_sw_reboot();
        }
        AdminCommand::KickOut(kick_out_param) => {
            // Unknown reasons fall back to a full out-of-mesh kick-out.
            let reason =
                KickoutReason::try_from(kick_out_param as u32).unwrap_or(KickoutReason::OutOfMesh);
            let action = plan_kick_out(reason);

            // The deployed firmware masked interrupts for the whole kick-out:
            // no RF or timer IRQ may run the BLE state machine or the platform
            // mesh code against a half-erased configuration while the out-of-mesh
            // credentials are written. The reboot never restores the mask.
            critical_section::with(|_| {
                // The erase must come first: the out-of-mesh credentials are
                // written into the sector it clears.
                erase_config_sectors();
                complete_kick_out::<P>(matches!(
                    action,
                    KickoutAction::WriteOutOfMeshCredentialsAndReboot
                ));
                mcu_sw_reboot();
            });
        }
        AdminCommand::MeshPair(pair_params) => {
            // The parameter array always fits; a failure would only mean the
            // pairing broadcast is skipped.
            if let Ok(params) = Vec::from_slice(&pair_params) {
                repair::mesh_pair_cb(&params)
            }
        }
    }
}

/// Finish a kick-out after the configuration sectors were erased.
///
/// When `write_out_of_mesh` is set the out-of-mesh credentials are written into
/// the freshly erased pairing sector; otherwise the sector stays erased. The
/// product is then told how it went (and indicates it) through
/// [`FactoryResult::KickedOut`]. The caller reboots afterwards.
///
/// Order is fixed: erase (caller), credential write, indication, reboot
/// (caller). No lock is held across the flash writes or the indication.
pub fn complete_kick_out<P: Product>(write_out_of_mesh: bool) {
    let out_of_mesh_written = write_out_of_mesh && write_out_of_mesh_credentials();
    events::emit::<P>(PairingEvent::FactoryResult(FactoryResult::KickedOut {
        out_of_mesh_written,
    }));
}

/// Report a completed factory reset (the sectors were erased) to the product,
/// which indicates it. The caller reboots afterwards.
pub fn complete_factory_reset<P: Product>() {
    events::emit::<P>(PairingEvent::FactoryResult(FactoryResult::FactoryReset));
}

/// Build the answer to one administration query or mesh OTA command.
///
/// Returns `Err(())` **before touching `rsp`** for every other opcode, so the
/// product's status answer and any other owner still see the response
/// untouched. The order matches the deployed callback: the administration
/// queries first, then the shared OTA prologue.
// The project convention for fallible protocol calls is `Result<_, ()>`: the
// only failure is "not a platform response", so a bespoke error type would
// carry no information.
#[allow(clippy::result_unit_err)]
pub fn respond_to_request<P: Product>(
    req: &PacketAttValue,
    rsp: &mut PacketAttValue,
) -> Result<(), ()> {
    // The administration queries build their own prologue and refuse every
    // other opcode before mutating the response.
    if legacy::build_admin_response(
        rsp,
        req,
        addressing::device_address(),
        &addressing::group_addresses(),
        addressing::mac_id(),
        radio_config().vendor_id,
    )
    .is_ok()
    {
        return Ok(());
    }

    // Everything else is the OTA seam: the historical prologue, then the three
    // opcodes. A mismatch is refused before the prologue, exactly as before.
    if !matches!(rsp.val[15], IND_START_OTA | IND_OTA_DATA | IND_END_OTA) {
        return Err(());
    }

    let address = addressing::device_address();
    rsp.dst = req.src;
    rsp.src[0] = (address & 0xff) as u8;
    rsp.src[1] = ((address >> 8) & 0xff) as u8;

    // The parameter block is read from the request before the response's own
    // parameter area is cleared.
    let params = &req.val[3..13];
    rsp.val[3..10 + 3].fill(0);

    let vendor_id = radio_config().vendor_id;
    rsp.val[1] = (vendor_id & 0xFF) as u8;
    rsp.val[2] = ((vendor_id >> 8) & 0xff) as u8;

    // The identity is installed by the composition root at boot; the vendor is
    // the configured one, matching `FirmwareIdentity::new(VENDOR_ID, 0, BUILD_VERSION)`.
    let identity = FirmwareIdentity::new(vendor_id, 0, firmware_identity().firmware_version);

    match rsp.val[15] {
        IND_START_OTA => {
            rsp.val[0] = RSP_START_OTA | RESPONSE_MARKER;

            let (version, _started) = ota::mesh::start_ota::<P>(identity, || {
                response::abort_read_status_if_busy();
                true
            });

            rsp.val[3..7].copy_from_slice(&version);
        }
        IND_OTA_DATA => {
            rsp.val[0] = RSP_OTA_DATA | RESPONSE_MARKER;

            let index = ota::mesh::ota_data::<P>(params, false);

            rsp.val[1] = index as u8;
            rsp.val[2] = (index >> 8) as u8;
        }
        IND_END_OTA => {
            rsp.val[0] = RSP_END_OTA | RESPONSE_MARKER;

            let index = ota::mesh::ota_data::<P>(params, true);

            rsp.val[1] = index as u8;
            rsp.val[2] = (index >> 8) as u8;
        }
        _ => return Err(()),
    }

    Ok(())
}

/// Broadcast the boot notification to the mesh.
///
/// A 13-byte frame carrying the legacy power-on opcode, sent to the broadcast
/// address with three retransmissions and no acknowledgement, exactly as the
/// boot path did.
pub fn send_power_on() {
    let mut data = [0u8; 13];
    data[0] = CMD_POWER_ON;
    send_command(&data, 0xFFFF, 3, false);
}

/// Queue one 10-byte panic-report chunk.
///
/// The caller keeps reading the panic sector and pacing the chunks; this only
/// builds the frame. A chunk longer than the frame's payload area is clamped.
pub fn send_panic_chunk(chunk: &[u8]) {
    let mut data = [0u8; 13];
    data[0] = CMD_PANIC;

    let len = chunk.len().min(PANIC_CHUNK_MAX);
    data[3..3 + len].copy_from_slice(&chunk[..len]);

    send_command(&data, 0xFFFF, 3, false);
}

/// Queue the empty panic frame that terminates a panic report.
pub fn send_panic_end() {
    let mut data = [0u8; 13];
    data[0] = CMD_PANIC;
    send_command(&data, 0xFFFF, 3, false);
}

/// Build and queue one 13-byte command frame.
///
/// A 13-byte array always fits the builder's buffer; the `Err` arm is defence
/// in depth, not a routine branch, and skips the frame silently.
fn send_command(data: &[u8; 13], dst: u16, retransmit: u8, send_ack: bool) {
    let _ = tx::send_message(data, dst, retransmit, send_ack);
}

#[cfg(test)]
mod tests;
