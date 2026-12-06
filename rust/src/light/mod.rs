//! The light subsystem: lamp state, PWM, persistence, LED indication and the
//! mesh command path.
//!
//! The dependency direction is strictly downward. This directory owns every
//! light-domain decision and may reach only `tlsr8266_hal`, `mesh_protocol`,
//! `tlsr8266_platform` (the node-status publisher, the product flash sector
//! and the receive-window query, and nothing else),
//! `crate::config` and the crates the lamp maths already needs (`fixed`,
//! `embassy_sync`, `embassy_time`, `const_format`). It never names the SDK, the
//! OTA subsystem, the UART bridge, a firmware-local mesh module, the reset
//! subsystem, diagnostics, logging or the PAC register crate, and every
//! line of it is plain safe code (`sdk/check_layering.py` enforces all of it).
//!
//! Reporting the on/off state is a direct call into the platform's node table
//! (`tlsr8266_platform::mesh::node::update_local_status`): the publisher is a
//! plain function, so nothing has to be registered at boot and no report goes
//! through a function pointer.

pub mod effects;
pub mod transitions;

use mesh_protocol::legacy::light::{
    LGT_CMD_LIGHT_ONOFF, LGT_CMD_SET_LIGHT, LIGHT_OFF_PARAM, LIGHT_ON_PARAM,
};
use tlsr8266_hal::drivers::pwm::{pwm_set_duty, pwm_start};
use tlsr8266_hal::mcu::clock::CLOCK_SYS_CLOCK_1S;
use tlsr8266_hal::mcu::gpio::{gpio_set_func, AS_GPIO};
use tlsr8266_hal::mcu::irq_i::irq_enable_tmr1;
use tlsr8266_hal::mcu::timer::tmr1_configure;

use crate::config::{PWMID_B, PWMID_G, PWM_B, PWM_G};
use transitions::{is_light_off, LIGHT_CMD_CHANNEL, LIGHT_HW};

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

/// Report the current on/off state to the mesh status buffer.
pub fn device_status_update() {
    let st_val_par = status_par();

    tlsr8266_platform::mesh::node::update_local_status(st_val_par);

    #[cfg(test)]
    status_probe::record(&st_val_par);
}

/// The advertised status parameter block for the current on/off state.
///
/// Snapshots the on/off state under [`LIGHT_HW`]'s lock; a caller that
/// publishes must do so outside that lock. The block is the on/off byte (`1`
/// on, `0` off) plus its reserved companion byte; the publisher's
/// `[u8; MESH_NODE_ST_PAR_LEN]` signature fixes the length, exactly as the
/// fixture's literal does.
pub fn status_par() -> [u8; 2] {
    let on = if is_light_off() { 0 } else { 1 };
    [on, 0xff]
}

/// Bring the lamp hardware up and hand the caller the persisted-brightness
/// store the main loop owns from here on.
///
/// TMR1 is the one timer this product owns; TMR0 is the platform's time base
/// and is configured by `runtime::platform_init`. The saved luminance state is
/// restored last, so the first transition starts from the stored colour.
pub fn light_hw_init() -> LightFlashStore {
    // ~120 Hz transition tick: the step rate the smoothing maths assumes.
    irq_enable_tmr1();
    tmr1_configure(CLOCK_SYS_CLOCK_1S / 120);

    pwm_set_duty(PWMID_G, PMW_MAX_TICK, 0);
    pwm_set_duty(PWMID_B, PMW_MAX_TICK, PMW_MAX_TICK);

    pwm_start(PWMID_G);
    pwm_start(PWMID_B);

    gpio_set_func(PWM_G as u32, !AS_GPIO);
    gpio_set_func(PWM_B as u32, !AS_GPIO);

    // Restore the saved colour and on/off state.
    LightFlashStore::retrieve_from_flash()
}

/// Queue one decoded frame for [`light_manager_task`].
///
/// Dropped when the queue is full: the mesh callback must never block, and a
/// lost frame is the pre-existing back-pressure policy.
pub fn send_light_commands(batch: LightCommandBatch) {
    let _ = LIGHT_CMD_CHANNEL.try_send(batch);
}

/// The one owner of the light command queue.
///
/// Runs in its own Embassy task: the mesh ingress only enqueues, and every lamp
/// effect (the [`LIGHT_HW`] transition, the PWM writes and the status report)
/// happens here, never in the callback that received the frame.
#[coverage(off)]
pub async fn light_manager_task() {
    loop {
        let batch = LIGHT_CMD_CHANNEL.receive().await;
        wait_for_ble_receive_window().await;
        apply(batch);
    }
}

/// Wait until no BLE receive window is open.
///
/// Applying a batch runs the first transition step under [`LIGHT_HW`], which
/// keeps interrupts masked for up to 0.7 ms. With a receive window open that
/// is long enough for the radio to overwrite a packet it has already
/// acknowledged (see `tlsr8266_platform::runtime::ble_receive_window_open`),
/// so the lamp waits until the window has closed. One 5 ms sleep outlasts a
/// normal window, and its timer interrupt does not fall inside it.
///
/// A host build has no timer driver and no radio: it returns at once.
#[coverage(off)]
async fn wait_for_ble_receive_window() {
    #[cfg(target_os = "none")]
    while tlsr8266_platform::runtime::ble_receive_window_open() {
        embassy_time::Timer::after(embassy_time::Duration::from_millis(5)).await;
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
/// frame is one transition and one persistence decision. The status is
/// published once, after the guard is dropped, when the batch carries an
/// `OnOff` **or** the on/off state changed: a `SET_LIGHT` level of zero really
/// turns the lamp off and must be reported. The publisher touches the mesh node
/// table and the UART bridge, and the critical section must not cover either.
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

    let was_off = is_light_off();
    LIGHT_HW.lock().apply_batch(&batch);
    let now_off = is_light_off();

    if reports || was_off != now_off {
        device_status_update();
    }
}

#[cfg(test)]
pub(crate) mod status_probe {
    //! Host-test observer for [`super::device_status_update`].
    //!
    //! There is no hook to install any more: the lamp publishes straight into
    //! the platform node table. This recorder captures the same buffer on its
    //! way past and counts publisher calls so a test can still assert "reported
    //! once". The state is process-wide, so every test resets it first.
    //!
    //! Only the lamp's own host tests read it, so it is compiled for `cfg(test)`
    //! alone; a production image carries the direct call and nothing else.

    use core::sync::atomic::{AtomicU32, Ordering};

    /// Last two status bytes packed as `byte0 << 8 | byte1`; `u32::MAX` = never.
    static LAST: AtomicU32 = AtomicU32::new(u32::MAX);
    static CALLS: AtomicU32 = AtomicU32::new(0);

    pub(crate) fn record(data: &[u8]) {
        let byte0 = data.first().copied().unwrap_or(0xff) as u32;
        let byte1 = data.get(1).copied().unwrap_or(0xff) as u32;
        LAST.store(byte0 << 8 | byte1, Ordering::SeqCst);
        CALLS.fetch_add(1, Ordering::SeqCst);
    }

    /// Clear the recorder and the node table slot the next report lands in.
    pub(crate) fn reset() {
        LAST.store(u32::MAX, Ordering::SeqCst);
        CALLS.store(0, Ordering::SeqCst);
        tlsr8266_platform::mesh::node::reset_for_test();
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
    use crate::light::transitions::get_current_light_state;
    use mesh_protocol::uart::UartMsg;
    use tlsr8266_hal::mcu::clock::fake_clock;
    use tlsr8266_pac::fake_mmio::FakeMmio;
    use tlsr8266_platform::mesh::node;
    use tlsr8266_platform::test_support::set_observations_enabled_for_test;
    use tlsr8266_platform::uart::queues::{try_receive_for_test, tx_len_for_test};
    use transitions::light_onoff_hw;

    /// Drop every queued UART frame, so a later count starts from zero.
    fn drain_tx() {
        while try_receive_for_test().is_some() {}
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
    fn test_device_status_update_publishes_into_the_node_table_without_registration() {
        // No boot-time registration step exists any more: the report reaches the
        // platform's node table by a direct call, so this is the whole contract.
        reset_for_test();
        status_probe::reset();
        light_onoff_hw(true);

        device_status_update();

        let par = node::local_par_for_test();
        let miss = node::local_miss_for_test();
        assert_eq!(par, [1, 0xff], "the lit lamp publishes [on, 0xff]");
        assert_eq!(miss, 1, "the local node starts a fresh miss count");
        assert_eq!(
            tlsr8266_platform::mesh::node::report_mask_for_test()[0] & 1,
            1,
            "the local node is marked for status reporting"
        );
        assert_eq!(status_probe::calls(), 1, "one status report per update");
    }

    // --- light_hw_init ---

    /// `light_hw_init` claims the product's timer and nothing else, and brings
    /// up both PWM channels and their pins.
    ///
    /// Moved from the composition root's
    /// `test_light_hw_timer_config_enables_tmr1_only`: TMR1 is the product's
    /// timer, so the init enables it and programs its capture; TMR0 is the
    /// platform's time base and belongs to `runtime::platform_init`. The PWM and
    /// pin-mux assertions were the other half of the deleted `test_user_init`
    /// and are kept here, next to the code they prove.
    #[test]
    fn test_light_hw_init_enables_only_the_product_timer() {
        /// `reg_gpio_pc_func`: port C's peripheral-function select.
        const REG_GPIO_PC_FUNC: u32 = 0x596;

        use tlsr8266_hal::drivers::flash::fake_flash::FakeFlash;
        use tlsr8266_hal::mcu::analog::fake_analog::FakeAnalog;
        use tlsr8266_hal::mcu::clock::CLOCK_SYS_CLOCK_1S;
        use tlsr8266_pac::{FLD_IRQ, FLD_TMR};

        // Seed an unrelated irq-mask bit and TMR0 as already running, so the
        // read-modify-writes are proved to preserve other bits. The port C
        // function register starts all-GPIO, so the two pin-mux writes show.
        FakeMmio::reset();
        FakeAnalog::reset();
        FakeFlash::reset();
        fake_clock::set_ticks(1000);
        reset_for_test();
        status_probe::reset();
        FakeMmio::set_reg32(0x640, FLD_IRQ::SYSTEM_TIMER.bits());
        FakeMmio::set_reg8(0x620, FLD_TMR::TMR0_EN.bits() as u8);
        FakeMmio::set_reg8(REG_GPIO_PC_FUNC, 0xff);

        let _store = super::light_hw_init();

        // Both PWM channels: the max tick in the cycle field, G's compare at 0
        // and B's at max (inverted), then both enable bits in one register.
        let max_tick = u32::from(PMW_MAX_TICK);
        assert_eq!(
            FakeMmio::reg32(0x794),
            max_tick << 16,
            "channel G must be configured with max tick and compare 0"
        );
        assert_eq!(
            FakeMmio::reg32(0x798),
            max_tick | (max_tick << 16),
            "channel B must be configured with max tick and compare max"
        );
        assert_eq!(
            FakeMmio::reg8(0x780),
            0b11,
            "both PWM channels must be enabled"
        );
        // The pin mux selects the peripheral function for PC0 and PC2, leaving
        // every other port C pin as GPIO.
        assert_eq!(
            FakeMmio::reg8(REG_GPIO_PC_FUNC),
            0xfa,
            "light_hw_init must select the PWM function for PC0 and PC2"
        );

        // The product's timer interrupt is enabled, the seeded bit survives and
        // the reserved timer's mask bit was not claimed.
        let irq_mask = FakeMmio::reg32(0x640);
        assert!(
            irq_mask & FLD_IRQ::TMR1_EN.bits() != 0,
            "TMR1 interrupt must be enabled"
        );
        assert_eq!(
            irq_mask & FLD_IRQ::TMR0_EN.bits(),
            0,
            "TMR0 is the platform's; the product must not enable its interrupt"
        );
        assert!(
            irq_mask & FLD_IRQ::SYSTEM_TIMER.bits() != 0,
            "pre-existing irq mask bits must be preserved"
        );

        // The TMR1 capture is ~120 Hz, and restoring the lamp started it.
        assert_eq!(FakeMmio::reg32(0x628), CLOCK_SYS_CLOCK_1S / 120);
        assert_eq!(
            FakeMmio::reg32(0x634),
            0,
            "restoring the lamp on starts the colour timer from a zero tick"
        );
        assert_eq!(
            FakeMmio::reg32(0x624),
            0,
            "TMR0's capture belongs to the platform runtime"
        );
        // `tmr1_start` owns TMR1's enable bit, so configuration must not touch
        // TMR0's.
        assert!(
            FakeMmio::reg8(0x620) & FLD_TMR::TMR0_EN.bits() as u8 != 0,
            "TMR0 enable must not be cleared"
        );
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
        use mesh_protocol::legacy::light::LIGHT_ADD_GRP_PARAM;
        use mesh_protocol::legacy::platform::{
            CMD_END_OTA, CMD_OTA_DATA, CMD_START_OTA, LGT_CMD_CONFIG_DEV_ADDR, LGT_CMD_KICK_OUT,
            LGT_CMD_LIGHT_CONFIG_GRP, LGT_CMD_MESH_PAIR, LGT_CMD_SET_MAC_ADDR,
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

    /// A `SET_LIGHT` level of zero really turns the lamp off, so the state change
    /// is published even though the batch carries no `OnOff` command.
    #[test]
    fn set_level_zero_publishes_off() {
        reset_for_test();
        fake_clock::set_ticks(1000);
        // Start from a lit lamp; the reset below clears the recorder and table.
        light_onoff_hw(true);
        status_probe::reset();
        set_observations_enabled_for_test(true);
        node::set_local_dev_adr_for_test(0x21);
        drain_tx();

        let params = [
            0x00, 0x00, // brightness = 0
            0, 0, // temperature
            0, 0, // independent ww
            0, 0,   //
            0x1, // brightness flag
            0, 0, 0, 0, 0, 0, 0,
        ];
        apply(decode_light_command(LGT_CMD_SET_LIGHT, &params).expect("lamp opcode"));

        assert!(is_light_off(), "level 0 turns the lamp off");
        assert_eq!(status_probe::calls(), 1, "the off change is published once");
        assert_eq!(status_probe::last(), Some([0, 0xff]));
        assert_eq!(node::local_par_for_test()[0], 0, "self advertises off");

        assert_eq!(tx_len_for_test(), 1, "one self observation");
        let msg = try_receive_for_test().expect("self observation");
        assert_eq!(msg.data[2], u8::from(UartMsg::NodeStatus));
        assert_eq!(&msg.data[3..6], &[0x21, 1, 0], "self is online and off");
        assert_eq!(msg.data[6], 0, "exactly one observation entry");
    }

    /// A level update while the lamp is off changes nothing observable, so the
    /// lamp publishes nothing and stays off.
    #[test]
    fn set_level_while_off_publishes_nothing() {
        reset_for_test();
        fake_clock::set_ticks(1000);
        status_probe::reset();
        set_observations_enabled_for_test(true);
        assert!(is_light_off(), "the default core starts off");
        drain_tx();

        let params = [
            0x40, 0x06, // brightness = 0x0640
            0, 0, // temperature
            0, 0, // independent ww
            0, 0,   //
            0x1, // brightness flag
            0, 0, 0, 0, 0, 0, 0,
        ];
        apply(decode_light_command(LGT_CMD_SET_LIGHT, &params).expect("lamp opcode"));

        assert!(is_light_off(), "a dark lamp stays dark");
        assert_eq!(status_probe::calls(), 0, "no state change, no publish");
        assert_eq!(tx_len_for_test(), 0, "no UART observation");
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
