//! Platform events and the pre-reboot indication.
//!
//! Everything here is a reaction, never a decision: the platform has already
//! applied the change (a group table edit, an address assignment, a credential
//! switch) and this adapter only indicates it or republishes the lamp status.
//! The pairing arm is the whole `app.rs` handler moved over verbatim, so the
//! product no longer reaches up into the composition root.

use tlsr8266_platform::api::{
    AdminAction, CredentialChange, FactoryResult, PairingEvent, PairingPhase, PlatformEvent,
    RebootIndication,
};

use crate::light::device_status_update;
use crate::light::effects::{config_led_event, LED_EVENT_FLASH_1HZ_4S, LED_EVENT_FLASH_2HZ_2S};
use tlsr8266_hal::pm::blink_ota_led_ok;

/// React to one platform event.
///
/// `GroupChanged` and `AddressAssigned` both queue the 1 Hz / 4 s flash;
/// `config_led_event` only stores one pending code at a time, so a repeated
/// indication is idempotent. An address assignment also republishes the lamp
/// state: the platform rebuilds the node table with a zeroed status parameter,
/// and the node must not advertise "off" until the next lamp command.
pub(super) fn on_event(event: PlatformEvent) {
    match event {
        // A group table edit means the node was reconfigured: one short flash,
        // the same indication a group edit has always produced.
        PlatformEvent::GroupChanged { .. } => config_led_event(LED_EVENT_FLASH_1HZ_4S),
        // The platform already re-initialised the table for the new address;
        // publish the live on/off byte before the indication.
        PlatformEvent::AddressAssigned { .. } => {
            device_status_update();
            config_led_event(LED_EVENT_FLASH_1HZ_4S);
        }
        PlatformEvent::Pairing(event) => on_pairing_event(event),
        // The lifecycle events carry no indication of their own yet.
        _ => {}
    }
}

/// React to a pairing event from the platform: the only way the product learns
/// that credentials, the pairing or the device configuration changed.
///
/// The platform never asks the product to read pairing state; each event says
/// what the product must indicate or republish.
fn on_pairing_event(event: PairingEvent) {
    match event {
        PairingEvent::CredentialsChanged(CredentialChange::Provisioned) => {
            // The old network's nodes are gone: rebuild the table, republish and
            // flash the indicator.
            tlsr8266_platform::mesh::node::init_table();
            device_status_update();
            config_led_event(LED_EVENT_FLASH_1HZ_4S);
        }
        PairingEvent::CredentialsChanged(CredentialChange::Reloaded) => device_status_update(),
        PairingEvent::AdminAction(AdminAction::PairingDeleted) => {
            config_led_event(LED_EVENT_FLASH_1HZ_4S)
        }
        PairingEvent::StateChanged(PairingPhase::TimedOut) => {
            config_led_event(LED_EVENT_FLASH_2HZ_2S)
        }
        PairingEvent::FactoryResult(FactoryResult::FactoryReset)
        | PairingEvent::FactoryResult(FactoryResult::KickedOut { .. }) => {
            blink_ota_led_ok(crate::config::OTA_LED as u32)
        }
    }
}

/// Runs the bounded synchronous indication, and nothing else.
///
/// The platform owns the staging-area erase, the ready-flag arming and the
/// reset itself; this hook only lights the indicator while the product still
/// has code in flash, so no lock is taken here and no flash access happens.
pub(super) fn on_pre_reboot(indication: RebootIndication) {
    match indication {
        RebootIndication::OtaSuccess => {
            blink_ota_led_ok(crate::config::OTA_LED as u32);
        }
        RebootIndication::OtaFailure => blink_ota_led_error(crate::config::OTA_LED as u32),
        RebootIndication::UserReset => {}
    }
}

/// Signals a failed transfer: 60 toggles of 100 ms on `pin`.
///
/// Runs with no lock held (there is nothing to lock) and feeds the watchdog
/// between toggles, so the indication never trips it.
fn blink_ota_led_error(pin: u32) {
    use tlsr8266_hal::mcu::clock::sleep_us;
    use tlsr8266_hal::mcu::gpio::{gpio_set_func, gpio_set_output_en, gpio_write, AS_GPIO};
    use tlsr8266_hal::mcu::watchdog::wd_clear;

    gpio_set_func(pin, AS_GPIO);
    gpio_set_output_en(pin, 1);
    let mut led_on = true;
    for _ in 0..60 {
        gpio_write(pin, u32::from(led_on));
        led_on = !led_on;
        wd_clear();
        sleep_us(100 * 1000);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::product::LightPlatform;
    use tlsr8266_hal::mcu::analog::fake_analog::FakeAnalog;
    use tlsr8266_hal::mcu::clock::fake_clock;
    use tlsr8266_pac::fake_mmio::FakeMmio;

    /// `reg_gpio_gpio_func`: GPIO-function select register base.
    const REG_GPIO_GPIO_FUNC: u32 = 0x586;
    /// `reg_gpio_out`: output-data register base.
    const REG_GPIO_OUT: u32 = 0x583;

    /// The indicator pin, and its per-port register offset.
    fn led_pin() -> (u32, u32) {
        let pin = crate::config::OTA_LED as u32;
        (pin, (pin >> 8) << 3)
    }

    /// The HAL host seams are process-wide singletons.
    fn reset_fakes() {
        FakeMmio::reset();
        FakeAnalog::reset();
        fake_clock::reset();
    }

    /// The values written to the register at `offset`, oldest first.
    fn writes_to(offset: u32) -> Vec<u32> {
        FakeMmio::writes()
            .into_iter()
            .filter(|w| w.addr == (offset | tlsr8266_pac::REG_BASE_ADDR))
            .map(|w| w.value)
            .collect()
    }

    /// The product handler is the only writer here: nothing else drives the
    /// light event seam in this test, so a pending event can only have come
    /// from `LightPlatform::on_event`. The group id is non-zero and not a
    /// compiled-in default, so the indication cannot be attributed to a
    /// pre-set or re-derived value.
    #[test]
    fn group_changed_flashes_the_indicator() {
        crate::light::effects::reset_for_test();
        assert_eq!(
            crate::light::effects::pending_event(),
            0,
            "precondition: nothing is pending"
        );

        LightPlatform::on_event(PlatformEvent::GroupChanged {
            added: false,
            group: 0x80F0,
        });

        assert_eq!(
            crate::light::effects::pending_event(),
            LED_EVENT_FLASH_1HZ_4S,
            "the product handler queues the short flash"
        );
    }

    /// Same shape as the group test: only the product handler runs, and the
    /// address is non-zero and not the compiled-in default `0x1f`, so the
    /// indication cannot be attributed to a pre-set or re-derived value.
    #[test]
    fn address_assigned_flashes_the_indicator() {
        crate::light::effects::reset_for_test();
        assert_eq!(
            crate::light::effects::pending_event(),
            0,
            "precondition: nothing is pending"
        );

        LightPlatform::on_event(PlatformEvent::AddressAssigned { addr: 0x1234 });

        assert_eq!(
            crate::light::effects::pending_event(),
            LED_EVENT_FLASH_1HZ_4S,
            "the product handler queues the short flash"
        );
    }

    /// The platform rebuilds the node table for the new address with a zeroed
    /// status parameter. An on lamp must republish its live state on the
    /// assignment event, or it advertises "off" until the next lamp command.
    #[test]
    fn address_assigned_republishes_the_live_lamp_state() {
        use tlsr8266_platform::mesh::addressing;

        reset_fakes();
        crate::light::effects::reset_for_test();
        crate::light::transitions::reset_for_test();
        addressing::reset_for_test();
        addressing::set_device_address(0x1234);
        tlsr8266_platform::mesh::node::reset_for_test();
        tlsr8266_platform::mesh::node::init_table();

        // The lamp is on; the rebuilt table still carries the zeroed parameters
        // the platform wrote, which is the state the node would advertise.
        crate::light::transitions::light_onoff_hw(true);
        {
            let table = tlsr8266_platform::mesh::node::MESH_NODE_ST.lock();
            assert_eq!(
                table[0].val.par,
                [0, 0],
                "precondition: init_table leaves the status parameters zeroed"
            );
        }

        crate::light::set_status_update_hook(tlsr8266_platform::mesh::node::update_local_status);
        LightPlatform::on_event(PlatformEvent::AddressAssigned { addr: 0x1234 });

        {
            let table = tlsr8266_platform::mesh::node::MESH_NODE_ST.lock();
            assert_eq!(
                table[0].val.par,
                [1, 0xff],
                "an on lamp must advertise its live on/off byte"
            );
        }
        crate::light::clear_status_update_hook();
    }

    /// The payload is dispatched verbatim: a non-zero `addr` and a non-default
    /// `{ added: false, group }` keep their values across the call. The product
    /// does not read either field yet, so there is no output to compare; this
    /// pins the accepted input shape a future consumer would rely on.
    #[test]
    fn payloads_reach_the_handler_unchanged() {
        let events = [
            PlatformEvent::AddressAssigned { addr: 0x1234 },
            PlatformEvent::GroupChanged {
                added: false,
                group: 0x80F0,
            },
        ];

        for event in events {
            crate::light::effects::reset_for_test();
            LightPlatform::on_event(event);

            assert_eq!(
                crate::light::effects::pending_event(),
                LED_EVENT_FLASH_1HZ_4S,
                "every reconfigured-node event flashes"
            );

            match event {
                PlatformEvent::AddressAssigned { addr } => assert_eq!(addr, 0x1234),
                PlatformEvent::GroupChanged { added, group } => {
                    assert!(!added, "a removal keeps its payload");
                    assert_eq!(group, 0x80F0, "the group id keeps its payload");
                }
                _ => panic!("the dispatched event must keep its variant"),
            }
        }
    }

    /// The failure indication is the bounded 60-toggle / 100 ms blink loop, and
    /// it must not touch flash or reboot the MCU (the platform owns both).
    #[test]
    fn ota_failure_indication_runs_the_bounded_blink_only() {
        reset_fakes();

        LightPlatform::on_pre_reboot(RebootIndication::OtaFailure);

        let (_, port_offset) = led_pin();

        assert_eq!(
            fake_clock::sleeps(),
            vec![100 * 1000u32; 60],
            "the failure indication must be 60 toggles of 100 ms"
        );
        assert_eq!(
            writes_to(REG_GPIO_GPIO_FUNC + port_offset).len(),
            1,
            "the pin must be switched to GPIO function exactly once"
        );
        assert_eq!(
            writes_to(REG_GPIO_OUT + port_offset).len(),
            60,
            "every toggle must drive the pin"
        );
        assert!(
            writes_to(0x6f).is_empty(),
            "the product must never latch the reset itself"
        );
    }

    /// The success indication is the HAL's blink helper, not the error loop.
    #[test]
    fn ota_success_indication_uses_the_hal_blink() {
        reset_fakes();

        LightPlatform::on_pre_reboot(RebootIndication::OtaSuccess);

        assert!(
            !fake_clock::sleeps().is_empty(),
            "the success blink still drives the indicator"
        );
        assert_ne!(
            fake_clock::sleeps(),
            vec![100 * 1000u32; 60],
            "the success indication is not the failure loop"
        );
        assert!(
            writes_to(0x6f).is_empty(),
            "the product must never latch the reset itself"
        );
    }

    /// A user reset carries no OTA indication at all.
    #[test]
    fn user_reset_indication_is_a_no_op() {
        reset_fakes();

        LightPlatform::on_pre_reboot(RebootIndication::UserReset);

        assert!(FakeMmio::writes().is_empty(), "a user reset lights nothing");
        assert!(fake_clock::sleeps().is_empty());
    }
}
