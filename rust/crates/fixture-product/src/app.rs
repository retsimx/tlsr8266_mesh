//! The fixture image's composition root.
//!
//! Boot order is the platform's normative order: `runtime::boot` in
//! `main_entrypoint` runs the OTA recovery before any clock exists, then this
//! task brings the peripherals up through `runtime::platform_init`, installs
//! the fixture's identity and mesh defaults, seeds the platform's node table
//! from flash, starts the radio, publishes the advertisement the platform built
//! from that identity, spawns the stamped platform task set and enters the main
//! loop.
//!
//! There is no product work beyond that: the switch has no lamp to restore, no
//! transition to step and no indicator to blink. Where the lamp's `user_init`
//! programs PWM channels and starts a TMR1 tick, this root only brings the
//! mesh link up and, once the loop runs, publishes the state a GATT write or a
//! mesh toggle latched.

#![coverage(off)]

use embassy_executor::Spawner;
use embassy_time::{Duration, Timer};
use tlsr8266_hal::mcu::clock::{is_16mhz_xtal, CLOCK_SYS_CLOCK_1US};
use tlsr8266_platform::config::{RegionKind, FLASH_MAP};
use tlsr8266_platform::uprintln;
use tlsr8266_radio::ble::connection::{
    light_check_tick_per_us, rf_link_slave_pairing_enable, rf_link_slave_proc,
};
use tlsr8266_radio::mesh_ll::adv::RfPower;
use tlsr8266_radio::rf::drv_8266::{rf_drv_init, rf_link_slave_init, rf_set_power_level_index};

use crate::config::{FIRMWARE_IDENTITY, LOOP_INTERVAL_US, MESH_DEFAULTS};
use crate::product::{report, report_if_due, FixturePlatformRadio, FixtureProduct};
use crate::version::BUILD_VERSION;

/// The application's single root task.
#[embassy_executor::task]
pub async fn main_task(spawner: Spawner) {
    let _reason = tlsr8266_platform::runtime::platform_init();
    uprintln!(
        "Fixture switch FW {}, xtal: {}MHz",
        BUILD_VERSION,
        if is_16mhz_xtal() { 16 } else { 12 }
    );

    // Install the board configuration and the firmware identity before the
    // radio starts: the first advertisement must already carry the vendor id.
    tlsr8266_platform::install_config(FIRMWARE_IDENTITY, MESH_DEFAULTS);

    rf_drv_init(true, FLASH_MAP.region(RegionKind::Mac).start);

    // Recover a staging area left dirty by a reset mid-transfer, before any OTA
    // machinery can run.
    tlsr8266_platform::ota::check_ota_area_startup();

    radio_init();

    // The platform owns identity: load the MAC/address/group log, seed the node
    // table and publish the retained MAC/version/CRC record before the radio
    // reads its identity snapshot.
    tlsr8266_platform::mesh::addressing::retrieve_dev_grp_address();
    tlsr8266_platform::mesh::node::init_table();
    tlsr8266_platform::publish_device_ident();
    rf_link_slave_init::<FixturePlatformRadio>(40_000);

    // The platform owns the whole five-step power-cycle policy: on a completed
    // sequence this erases the configuration, tells the product and reboots, so
    // it does not return on target.
    tlsr8266_platform::factory_reset::handle_boot_sequence::<FixtureProduct>();

    // Publish the manufacturer data built from the installed identity and the
    // MAC just loaded, so this product advertises its own MAC prefix and product
    // id rather than the radio's unconfigured zeros.
    tlsr8266_platform::advertising::publish();

    // The node table starts empty; publish the switch's real state once so this
    // device's node record is truthful from boot instead of advertising [0, 0]
    // until the first toggle.
    report();

    // Start the mesh packet sender / receiver, both UART tasks and the panic
    // report. Every boot spawn reports a spawn-graph wiring bug and reboots.
    tlsr8266_platform::runtime::spawn_platform_tasks::<FixtureProduct>(&spawner);

    // Ready to go, enable interrupts and announce the boot.
    tlsr8266_platform::runtime::enable_and_report();

    loop {
        Timer::after(Duration::from_micros(LOOP_INTERVAL_US)).await;

        tlsr8266_platform::runtime::main_loop_iteration();
        // The GATT write and the mesh toggle only latch the state; this is the
        // one place the node record is published, so changes inside one loop
        // coalesce and nothing publishes from an interrupt.
        report_if_due();
        rf_link_slave_proc::<FixturePlatformRadio>();
    }
}

/// Bring the BLE mesh link up for this product.
///
/// Nothing here is lamp-specific: the scan-response interval is calibrated from
/// the crystal (the radio keeps the legacy `light_check_tick_per_us` name),
/// re-pairing is armed by the platform's policy machine, advertising is
/// enabled and mesh encryption is switched on with the installed credentials.
fn radio_init() {
    light_check_tick_per_us(CLOCK_SYS_CLOCK_1US);
    rf_link_slave_pairing_enable(true);
    rf_set_power_level_index(RfPower::Power8dBm as u32);
    tlsr8266_platform::mesh::repair::mesh_pair_init();
    tlsr8266_platform::set_security_enabled(true);
}

/// The executor's initial closure: spawn the one root task.
///
/// `runtime::boot` takes a plain `fn(&Spawner)` so it never has to know a
/// product's task type, and this is where the task macro's constructor is
/// consumed.
pub fn spawn_main(spawner: &Spawner) {
    tlsr8266_platform::runtime::spawn_boot_task(spawner, "main_task", main_task(*spawner));
}
