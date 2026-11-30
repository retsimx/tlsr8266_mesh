//! The light subsystem: lamp state, PWM, persistence, LED indication and the
//! mesh command path.
//!
//! The dependency direction is strictly downward. This directory owns every
//! light-domain decision and may reach only `tlsr8266_hal`, `mesh_protocol`,
//! `crate::config` and the crates the lamp maths already needs (`fixed`,
//! `embassy_sync`, `embassy_time`, `const_format`). It never
//! names the SDK, the OTA subsystem, the UART bridge, the mesh manager, the
//! reset subsystem, diagnostics, logging or the PAC register crate, and every
//! line of it is plain safe code (`sdk/check_layering.py` enforces all of it).
//!
//! The one thing the subsystem cannot do itself is publish its on/off state into
//! the mesh node table: that routine (`ll_device_status_update`) belongs to the
//! SDK, which sits *above* this module. Instead of depending upward, the
//! composition root registers it once at boot through
//! [`set_status_update_hook`], so every report is an indirect call through a
//! pointer this module owns.

pub mod effects;
pub mod transitions;

use mesh_protocol::mesh_types::{
    GET_STATUS, LGT_CMD_LIGHT_ONOFF, LGT_CMD_LIGHT_STATUS, LGT_CMD_SET_LIGHT, LIGHT_OFF_PARAM,
    LIGHT_ON_PARAM, MESH_NODE_ST_PAR_LEN,
};
use mesh_protocol::packet_types::PacketAttValue;
use tlsr8266_hal::common::sync::CriticalSectionMutex;

use crate::config::VENDOR_ID;
use transitions::{get_current_light_state, is_light_off, LIGHT_CMD_CHANNEL, LIGHT_HW};

// The rest of the lamp API is reachable through `light::transitions`; only what
// the layers above actually name is flattened here.
#[cfg(test)]
pub use transitions::reset_for_test;
pub use transitions::{transition_step, LightFlashStore};
// `wire_contract_tests` size-asserts the persisted record through this path.
#[cfg(test)]
pub(crate) use transitions::LuminanceRecord;

// must be 255
pub const PMW_MAX_TICK_BASE: u16 = 255;

// 209: freq = 600.4Hz
// 125: freq = 1003.9Hz
// 41: freq = 3060.7Hz
// More detail about why this should be above 3kHz can be found in this document:
// https://bio-licht.org/02_resources/info_ieee-pem_2014-09_led-flickering.pdf
pub const PMW_MAX_TICK_MULTI: u16 = 41;

// must less or equal than (255*256)
pub const PMW_MAX_TICK: u16 = PMW_MAX_TICK_BASE * PMW_MAX_TICK_MULTI;

/// The mesh node table update the light subsystem cannot perform itself.
type StatusUpdateHook = Option<fn(&[u8])>;

/// Registered once by the composition root before any mesh traffic exists, so
/// the slot is never observed empty in production.
static STATUS_UPDATE_HOOK: CriticalSectionMutex<StatusUpdateHook> = CriticalSectionMutex::new(None);

/// Install the routine that publishes a light status buffer to the mesh.
pub fn set_status_update_hook(cb: fn(&[u8])) {
    *STATUS_UPDATE_HOOK.lock() = Some(cb);
}

/// Hand a status buffer to the registered publisher, if any.
///
/// `#[inline(never)]` on purpose: the call is indirect, so the whole point of
/// having a symbol here is that `sdk/stack_analysis.py` can attribute the
/// publisher's frame to this dispatcher (see its `INDIRECT_EDGES`). The hook is
/// copied out of the mutex first: the critical section must not cover the
/// publisher, which touches mesh state and the UART bridge.
#[inline(never)]
fn notify_status_update(data: &[u8]) {
    let hook = *STATUS_UPDATE_HOOK.lock();
    if let Some(cb) = hook {
        cb(data);
    }
}

#[cfg(test)]
pub(crate) fn clear_status_update_hook() {
    *STATUS_UPDATE_HOOK.lock() = None;
}

/// Report the current on/off state to the mesh status buffer.
pub fn device_status_update() {
    // Snapshot the on/off state under the lock; the mesh notification below
    // must not run inside the critical section.
    let on = if is_light_off() { 0 } else { 1 };

    // packet
    let mut st_val_par: [u8; MESH_NODE_ST_PAR_LEN] = [0xff; MESH_NODE_ST_PAR_LEN];

    st_val_par[0] = on;
    st_val_par[1] = 0xff;

    notify_status_update(&st_val_par);
}

/// Queue one decoded frame for [`light_manager_task`].
///
/// Dropped when the queue is full: an IRQ-side caller must never block, and a
/// lost frame is the pre-existing back-pressure policy.
pub fn send_light_commands(batch: LightCommandBatch) {
    let _ = LIGHT_CMD_CHANNEL.try_send(batch);
}

/// The one owner of the light command queue.
///
/// Runs in thread mode: the mesh ingress only enqueues, and every lamp effect
/// (the [`LIGHT_HW`] transition, the PWM writes and the status report) happens
/// here, outside the interrupt that received the frame.
#[coverage(off)]
pub async fn light_manager_task() {
    loop {
        let batch = LIGHT_CMD_CHANNEL.receive().await;
        apply(batch);
    }
}

/// One typed lamp operation.
///
/// The enum names only what the lamp can do. Administrative operations (group
/// tables, device addresses, the MAC, kick-out, pairing), OTA, acknowledgements,
/// power-on and panic handling are deliberately absent: they belong to the
/// platform, never to the lamp.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum LightCommand {
    OnOff(bool),
    /// Mask bit 0: brightness, `params[0..2]`.
    SetLevel(u16),
    /// Mask bit 1: colour temperature, `params[2..4]`; `cw = MAX - v`, `ww = v`.
    SetTemperature(u16),
    /// Mask bit 2: independent channels, `params[2..6]`.
    SetChannels {
        cw: u16,
        ww: u16,
    },
}

/// The commands one frame carries: one slot per `SET_LIGHT` mask bit.
///
/// The wire lets a single frame set several bits, and its meaning is "all of
/// this at once", so the frame decodes to a fixed batch that is applied under
/// one lock instead of to independent transitions.
pub type LightCommandBatch = [Option<LightCommand>; 3];

/// Read the on/off wire byte.
///
/// `LIGHT_ON_PARAM` is on, `LIGHT_OFF_PARAM` is off and every other value falls
/// through to on, which is how the lamp has always read this byte.
fn on_off_param(on: u8) -> bool {
    match on {
        LIGHT_ON_PARAM => true,
        LIGHT_OFF_PARAM => false,
        _ => true,
    }
}

/// Decode a lamp opcode into the commands it carries.
///
/// `None` means "not a lamp opcode": group, address, MAC, kick-out, pairing,
/// OTA, ACK and anything unknown belong to somebody else. Nothing here inspects
/// an administrative parameter, which is what keeps this decoder from growing a
/// second job.
///
/// `Some(batch)` means "this is a lamp frame", even when every slot is `None`.
/// A `LGT_CMD_SET_LIGHT` frame with mask `params[8] == 0` sets no new value but
/// has always re-applied the current level in one transition, so it must stay
/// distinguishable from an opcode this module does not own.
pub fn decode_light_command(op: u8, params: &[u8; 16]) -> Option<LightCommandBatch> {
    let mut batch: LightCommandBatch = [None; 3];

    match op {
        LGT_CMD_LIGHT_ONOFF => batch[0] = Some(LightCommand::OnOff(on_off_param(params[0]))),
        LGT_CMD_SET_LIGHT => {
            if params[8] & 0x1 != 0 {
                // Brightness
                batch[0] = Some(LightCommand::SetLevel(u16::from_le_bytes([
                    params[0], params[1],
                ])));
            }

            if params[8] & 0x2 != 0 {
                // Temperature
                batch[1] = Some(LightCommand::SetTemperature(u16::from_le_bytes([
                    params[2], params[3],
                ])));
            }

            if params[8] & 0x4 != 0 {
                // Temperature (independent CW/WW)
                batch[2] = Some(LightCommand::SetChannels {
                    cw: u16::from_le_bytes([params[2], params[3]]),
                    ww: u16::from_le_bytes([params[4], params[5]]),
                });
            }
        }
        _ => return None,
    }

    Some(batch)
}

/// Apply one decoded batch to the lamp.
///
/// [`LIGHT_HW`] is taken exactly once for the whole batch, so a combined-mask
/// frame is one transition and one persistence decision. An `OnOff` in the
/// batch publishes the new state once, after the guard is dropped: the
/// publisher touches the mesh node table and the UART bridge, and the critical
/// section must not cover either.
///
/// A batch with no on/off command re-applies the level, even when every slot is
/// `None`: that is what a `SET_LIGHT` frame without a mask bit has always done.
///
/// This is the task-side application entry point: [`light_manager_task`] calls
/// it for each queued batch, and nothing applies a batch from an interrupt.
pub fn apply(batch: LightCommandBatch) {
    let reports = batch
        .iter()
        .flatten()
        .any(|command| matches!(command, LightCommand::OnOff(_)));

    LIGHT_HW.lock().apply_batch(&batch);

    if reports {
        device_status_update();
    }
}

/// Build the `GET_STATUS` answer.
///
/// The lamp's own status payload is product-owned, so the whole answer is built
/// here from arguments instead of reaching into the SDK's globals. The
/// response/request prologue is the caller's historical one: destination is the
/// requester, source is this node, the vendor id sits at `val[1..3]` and
/// `val[3..13]` starts zeroed.
///
/// Returns `Err(())` **before touching `rsp`** for every other opcode: the
/// administration queries belong to `tlsr8266_platform::mesh::legacy` and the
/// OTA opcodes belong to the OTA seam, and both must still be able to build
/// their answers unchanged.
pub fn build_light_status_response(
    rsp: &mut PacketAttValue,
    src: &PacketAttValue,
    dev_addr: u16,
) -> Result<(), ()> {
    if rsp.val[15] != GET_STATUS {
        return Err(());
    }

    rsp.dst = src.src;
    rsp.src[0] = (dev_addr & 0xff) as u8;
    rsp.src[1] = ((dev_addr >> 8) & 0xff) as u8;

    rsp.val[3..10 + 3].fill(0);

    rsp.val[1] = (VENDOR_ID & 0xFF) as u8;
    rsp.val[2] = ((VENDOR_ID >> 8) & 0xff) as u8;

    rsp.val[0] = LGT_CMD_LIGHT_STATUS | 0xc0;

    let state = get_current_light_state();
    rsp.val[3] = (state.cw.to_num::<u16>() & 0xff) as u8;
    rsp.val[4] = ((state.cw.to_num::<u16>() >> 8) & 0xff) as u8;
    rsp.val[5] = (state.ww.to_num::<u16>() & 0xff) as u8;
    rsp.val[6] = ((state.ww.to_num::<u16>() >> 8) & 0xff) as u8;
    rsp.val[7] = (state.brightness.to_num::<u16>() & 0xff) as u8;
    rsp.val[8] = ((state.brightness.to_num::<u16>() >> 8) & 0xff) as u8;

    Ok(())
}

#[cfg(test)]
pub(crate) mod status_probe {
    //! Host-test observer for [`super::set_status_update_hook`].
    //!
    //! The production hook is a plain `fn` pointer, so a test installs this
    //! recorder and reads back the last status buffer it was handed plus how many
    //! times it ran. The state is process-wide, so every test resets it first.

    use core::sync::atomic::{AtomicU32, Ordering};

    /// Last two status bytes packed as `byte0 << 8 | byte1`; `u32::MAX` = never.
    static LAST: AtomicU32 = AtomicU32::new(u32::MAX);
    static CALLS: AtomicU32 = AtomicU32::new(0);

    fn hook(data: &[u8]) {
        let byte0 = data.first().copied().unwrap_or(0xff) as u32;
        let byte1 = data.get(1).copied().unwrap_or(0xff) as u32;
        LAST.store(byte0 << 8 | byte1, Ordering::SeqCst);
        CALLS.fetch_add(1, Ordering::SeqCst);
    }

    /// Clear the recorder and install it as the status hook.
    pub(crate) fn reset() {
        LAST.store(u32::MAX, Ordering::SeqCst);
        CALLS.store(0, Ordering::SeqCst);
        super::set_status_update_hook(hook);
    }

    pub(crate) fn calls() -> u32 {
        CALLS.load(Ordering::SeqCst)
    }

    pub(crate) fn last() -> Option<[u8; 2]> {
        match LAST.load(Ordering::SeqCst) {
            u32::MAX => None,
            packed => Some([(packed >> 8) as u8, packed as u8]),
        }
    }
}

#[cfg(test)]
#[coverage(off)]
mod tests {
    use super::*;
    use crate::config::MAX_LUM_BRIGHTNESS_VALUE;
    use tlsr8266_hal::mcu::clock::fake_clock;
    use tlsr8266_pac::fake_mmio::FakeMmio;
    use transitions::{begin_transition, light_onoff_hw};

    /// The four response fields, so a "nothing changed" check does not need
    /// `PacketAttValue` to implement `PartialEq`/`Debug`.
    type ResponseSnapshot = ([u8; 3], [u8; 2], [u8; 2], [u8; 23]);

    fn snapshot(response: &PacketAttValue) -> ResponseSnapshot {
        (response.sno, response.src, response.dst, response.val)
    }

    /// A request/response pair with the field values the response builder reads.
    fn packet_pair(opcode: u8) -> (PacketAttValue, PacketAttValue) {
        let request = PacketAttValue {
            sno: [0x01, 0x02, 0x03],
            src: [0x56, 0x78],
            dst: [0x1F, 0x00],
            val: [0; 23],
        };
        let mut response = PacketAttValue {
            sno: [0; 3],
            src: [0x03, 0x04],
            dst: [0x01, 0x02],
            val: [0; 23],
        };
        response.val[15] = opcode;
        (request, response)
    }

    // --- device_status_update ---

    #[test]
    fn test_device_status_update_reports_on() {
        reset_for_test();
        // Drive the lamp on through the real transition start, then report.
        light_onoff_hw(true);
        status_probe::reset();

        device_status_update();

        assert_eq!(status_probe::calls(), 1, "one status report per update");
        assert_eq!(
            status_probe::last(),
            Some([1, 0xff]),
            "a lit lamp reports on"
        );
    }

    #[test]
    fn test_device_status_update_reports_off() {
        reset_for_test();
        // The default core is already off (brightness_tr targets 0).
        status_probe::reset();

        device_status_update();

        assert_eq!(status_probe::calls(), 1, "one status report per update");
        assert_eq!(
            status_probe::last(),
            Some([0, 0xff]),
            "a dark lamp reports off"
        );
    }

    #[test]
    fn test_device_status_update_without_hook_is_a_no_op() {
        reset_for_test();
        status_probe::reset();
        clear_status_update_hook();

        // No publisher registered: the report must be dropped, not panic.
        device_status_update();

        assert_eq!(status_probe::calls(), 0, "no hook, no publish");
        assert_eq!(status_probe::last(), None);
    }

    // --- build_light_status_response ---

    #[test]
    fn test_build_light_status_response_get_status() {
        reset_for_test();
        begin_transition(8767, 24000, 16384);
        let (request, mut response) = packet_pair(GET_STATUS);

        let result = build_light_status_response(&mut response, &request, 0x1234);

        assert!(result.is_ok(), "GET_STATUS is the light opcode");
        assert_eq!(response.dst, request.src, "destination is the requester");
        assert_eq!(response.src, [0x34, 0x12], "source is this node, LE");
        assert_eq!(
            response.val[1..3],
            VENDOR_ID.to_le_bytes(),
            "vendor id sits at val[1..3]"
        );
        assert_eq!(response.val[0], LGT_CMD_LIGHT_STATUS | 0xc0);
        assert_eq!(&response.val[3..5], &8767u16.to_le_bytes(), "cw");
        assert_eq!(&response.val[5..7], &24000u16.to_le_bytes(), "ww");
        assert_eq!(&response.val[7..9], &16384u16.to_le_bytes(), "brightness");
        assert_eq!(
            &response.val[9..13],
            &[0, 0, 0, 0],
            "the prologue leaves the trailing parameters zeroed"
        );
    }

    #[test]
    fn test_build_light_status_response_rejects_unknown_opcode_without_mutating() {
        let (request, mut response) = packet_pair(0xFF);
        let before = snapshot(&response);

        let result = build_light_status_response(&mut response, &request, 0x1234);

        assert!(result.is_err(), "an unknown opcode is not a light opcode");
        assert_eq!(
            snapshot(&response),
            before,
            "the response must be untouched when the opcode is rejected"
        );
    }

    /// The four administration queries now belong to
    /// `tlsr8266_platform::mesh::legacy`; the light builder must refuse them
    /// without touching the response so the platform can answer instead.
    #[test]
    fn test_build_light_status_response_leaves_administration_opcodes_alone() {
        use mesh_protocol::mesh_types::{
            GET_DEV_ADDR, GET_GROUP1, GET_GROUP2, GET_GROUP3, GET_USER_NOTIFY,
        };

        for opcode in [
            GET_GROUP1,
            GET_GROUP2,
            GET_GROUP3,
            GET_DEV_ADDR,
            GET_USER_NOTIFY,
        ] {
            let (request, mut response) = packet_pair(opcode);
            let before = snapshot(&response);
            assert!(
                build_light_status_response(&mut response, &request, 0x1234).is_err(),
                "administration opcode {opcode:#04x} must not be built here"
            );
            assert_eq!(
                snapshot(&response),
                before,
                "administration opcode {opcode:#04x} must not mutate"
            );
        }
    }

    #[test]
    fn test_build_light_status_response_leaves_ota_opcodes_alone() {
        use mesh_protocol::mesh_types::{CMD_END_OTA, CMD_OTA_DATA, CMD_START_OTA};
        // The three OTA opcodes belong to the caller: the builder must refuse
        // them without touching the response, or the caller's arm cannot run.
        for opcode in [CMD_START_OTA, CMD_OTA_DATA, CMD_END_OTA] {
            let (request, mut response) = packet_pair(opcode);
            let before = snapshot(&response);
            assert!(
                build_light_status_response(&mut response, &request, 0x1234).is_err(),
                "OTA opcode {opcode:#04x} must not be built here"
            );
            assert_eq!(
                snapshot(&response),
                before,
                "OTA opcode {opcode:#04x} must not mutate"
            );
        }
    }

    // --- LightCommand / decode_light_command / apply ---

    /// The lamp's observable state: the transition targets (or the settled
    /// values) plus the pending on/off state.
    fn lamp_state() -> (u16, u16, u16, bool) {
        let state = get_current_light_state();
        (
            state.cw.to_num::<u16>(),
            state.ww.to_num::<u16>(),
            state.brightness.to_num::<u16>(),
            is_light_off(),
        )
    }

    /// A parameter block with only the on/off byte set.
    fn on_off_params(on: u8) -> [u8; 16] {
        let mut params = [0u8; 16];
        params[0] = on;
        params
    }

    /// How many transitions the fake device saw started.
    ///
    /// `tmr1_start` zeroes the 32-bit TMR1 tick counter (0x634) once per
    /// `begin_transition_inner` / `light_onoff_inner`, so the count of those
    /// writes is the count of lamp transitions.
    fn transition_starts() -> usize {
        FakeMmio::writes()
            .into_iter()
            .filter(|write| {
                write.addr == (0x634 | tlsr8266_pac::REG_BASE_ADDR)
                    && write.width == 4
                    && write.value == 0
            })
            .count()
    }

    #[test]
    fn test_decode_light_command_onoff() {
        // The on/off byte is read exactly as before: `LIGHT_ON_PARAM` is on,
        // `LIGHT_OFF_PARAM` is off, and every other value falls through to on.
        for (byte, expected) in [
            (LIGHT_ON_PARAM, Some(LightCommand::OnOff(true))),
            (LIGHT_OFF_PARAM, Some(LightCommand::OnOff(false))),
            (0x99, Some(LightCommand::OnOff(true))),
        ] {
            assert_eq!(
                decode_light_command(LGT_CMD_LIGHT_ONOFF, &on_off_params(byte)),
                Some([expected, None, None]),
                "on/off byte {byte:#04x}"
            );
        }
    }

    #[test]
    fn test_decode_light_command_set_level() {
        let params = [
            0x34, 0x12, // brightness = 0x1234
            0, 0, 0, 0, 0, 0,   //
            0x1, // brightness flag
            0, 0, 0, 0, 0, 0, 0,
        ];

        assert_eq!(
            decode_light_command(LGT_CMD_SET_LIGHT, &params),
            Some([Some(LightCommand::SetLevel(0x1234)), None, None]),
            "mask bit 0 is the little-endian brightness at params[0..2]"
        );
    }

    #[test]
    fn test_decode_light_command_set_temperature() {
        let params = [
            0, 0, // brightness
            0x78, 0x56, // temperature = 0x5678
            0, 0, // ww
            0, 0,   //
            0x2, // temperature flag
            0, 0, 0, 0, 0, 0, 0,
        ];

        assert_eq!(
            decode_light_command(LGT_CMD_SET_LIGHT, &params),
            Some([None, Some(LightCommand::SetTemperature(0x5678)), None]),
            "mask bit 1 is the little-endian temperature at params[2..4]"
        );
    }

    #[test]
    fn test_decode_light_command_set_channels() {
        let params = [
            0, 0, // brightness
            0x34, 0x12, // cw = 0x1234
            0x78, 0x56, // ww = 0x5678
            0, 0,   //
            0x4, // independent CW/WW flag
            0, 0, 0, 0, 0, 0, 0,
        ];

        assert_eq!(
            decode_light_command(LGT_CMD_SET_LIGHT, &params),
            Some([
                None,
                None,
                Some(LightCommand::SetChannels {
                    cw: 0x1234,
                    ww: 0x5678
                })
            ]),
            "mask bit 2 is the independent little-endian CW/WW pair"
        );
    }

    #[test]
    fn test_decode_light_command_combined_mask() {
        let params = [
            0x34, 0x12, // brightness = 0x1234
            0x78, 0x56, // temperature (and independent cw) = 0x5678
            0x34, 0x12, // independent ww = 0x1234
            0, 0,   //
            0x7, // every mask bit
            0, 0, 0, 0, 0, 0, 0,
        ];

        assert_eq!(
            decode_light_command(LGT_CMD_SET_LIGHT, &params),
            Some([
                Some(LightCommand::SetLevel(0x1234)),
                Some(LightCommand::SetTemperature(0x5678)),
                Some(LightCommand::SetChannels {
                    cw: 0x5678,
                    ww: 0x1234
                }),
            ]),
            "a combined-mask frame fills one slot per set bit"
        );
    }

    /// A `SET_LIGHT` frame with no mask bit is still a lamp frame. `None` means
    /// "not a lamp opcode"; conflating the two would drop the historical
    /// re-apply transition, so the decoder must keep them distinguishable.
    #[test]
    fn test_decode_light_command_set_light_without_mask_bits_is_a_lamp_frame() {
        assert_eq!(
            decode_light_command(LGT_CMD_SET_LIGHT, &[0; 16]),
            Some([None, None, None]),
            "mask 0 carries no value but is still a lamp frame"
        );
    }

    #[test]
    fn test_apply_combined_mask_starts_one_transition() {
        reset_for_test();
        fake_clock::set_ticks(1000);
        status_probe::reset();
        FakeMmio::clear_writes();

        let params = [
            0x34, 0x12, // brightness = 0x1234
            0x78, 0x56, // temperature (and independent cw) = 0x5678
            0x34, 0x12, // independent ww = 0x1234
            0, 0,   //
            0x7, // every mask bit
            0, 0, 0, 0, 0, 0, 0,
        ];

        apply(decode_light_command(LGT_CMD_SET_LIGHT, &params).expect("lamp opcode"));

        assert_eq!(
            transition_starts(),
            1,
            "one frame is one transition, however many mask bits it sets"
        );
        assert_eq!(
            lamp_state(),
            (0x5678, 0x1234, 0, true),
            "the independent channels win over the temperature slot, and the dark lamp stays dark"
        );
        assert_eq!(
            status_probe::calls(),
            0,
            "a level frame never reports an on/off change"
        );
    }

    #[test]
    fn test_administration_and_ota_opcodes_decode_to_nothing() {
        use mesh_protocol::mesh_types::{
            CMD_END_OTA, CMD_OTA_DATA, CMD_START_OTA, LGT_CMD_CONFIG_DEV_ADDR, LGT_CMD_KICK_OUT,
            LGT_CMD_LIGHT_CONFIG_GRP, LGT_CMD_MESH_PAIR, LGT_CMD_SET_MAC_ADDR, LIGHT_ADD_GRP_PARAM,
        };

        // A fully populated parameter block: only the opcode may decide, so no
        // administration or OTA opcode can decode because of a byte in here.
        let params = [
            LIGHT_ADD_GRP_PARAM,
            0x34,
            0x12,
            0x00,
            0x01,
            0x02,
            0x03,
            0x04,
            0x7,
            0x09,
            0x0A,
            0x0B,
            0x0C,
            0x0D,
            0x0E,
            0x0F,
        ];

        for opcode in [
            LGT_CMD_LIGHT_CONFIG_GRP,
            LGT_CMD_CONFIG_DEV_ADDR,
            LGT_CMD_SET_MAC_ADDR,
            LGT_CMD_KICK_OUT,
            LGT_CMD_MESH_PAIR,
            CMD_START_OTA,
            CMD_OTA_DATA,
            CMD_END_OTA,
            0xFF,
        ] {
            assert_eq!(
                decode_light_command(opcode, &params),
                None,
                "opcode {opcode:#04x} is not a lamp operation"
            );
        }
    }

    #[test]
    fn test_apply_on_off_reports_the_new_state() {
        reset_for_test();
        fake_clock::set_ticks(1000);
        status_probe::reset();

        apply([Some(LightCommand::OnOff(true)), None, None]);

        assert_eq!(status_probe::calls(), 1, "one report per on/off command");
        assert_eq!(status_probe::last(), Some([1, 0xff]), "the lit lamp is on");
        assert!(!is_light_off());
        assert_eq!(
            get_current_light_state().brightness.to_num::<u16>(),
            MAX_LUM_BRIGHTNESS_VALUE,
            "turning on targets the saved brightness"
        );

        status_probe::reset();
        apply([Some(LightCommand::OnOff(false)), None, None]);

        assert_eq!(status_probe::calls(), 1, "one report per on/off command");
        assert_eq!(
            status_probe::last(),
            Some([0, 0xff]),
            "the dark lamp is off"
        );
        assert!(is_light_off());
    }

    #[test]
    fn test_set_light_without_mask_bits_applies_one_transition() {
        // A frame that sets no mask bit re-applies the level the lamp already
        // has, and has always started one transition for it. `apply` keeps that
        // contract for every typed caller.
        reset_for_test();
        fake_clock::set_ticks(1000);
        light_onoff_hw(true);
        FakeMmio::clear_writes();

        let batch = decode_light_command(LGT_CMD_SET_LIGHT, &[0; 16])
            .expect("mask 0 is still a lamp frame");
        assert_eq!(batch, [None, None, None], "no mask bit carries no value");
        apply(batch);

        assert_eq!(
            transition_starts(),
            1,
            "an empty mask still applies one transition"
        );
    }

    // --- PWM tick constants (moved from `sdk::light::tests`) ---

    #[test]
    fn test_pwm_tick_constants() {
        // PWM constants
        assert_eq!(PMW_MAX_TICK_BASE, 255);
        assert_eq!(PMW_MAX_TICK_MULTI, 41);
        assert_eq!(PMW_MAX_TICK, PMW_MAX_TICK_BASE * PMW_MAX_TICK_MULTI);
        // `pwm_set_lum` divides by `255 * 256` and the compare field is 16 bits,
        // so the tick count must stay inside both bounds.
        assert!(u32::from(PMW_MAX_TICK) <= 255 * 256);
    }
}
