//! The fixture image's composition root.
//!
//! `runtime::boot` in `main_entrypoint` runs the OTA recovery before any clock
//! exists, then this task calls the platform's boot in order: `platform_init`
//! brings the peripherals and the UART transport up and words the reset reason
//! plus the identity install, `start` runs the ordered radio/mesh steps, the
//! platform task set and the interrupt enable, and the loop below runs one
//! platform slice plus the fixture's report.
//!
//! There is no product hardware work: the switch has no lamp to restore, no
//! transition to step and no indicator to blink. It only brings the mesh link up
//! and, once the loop runs, publishes the state a GATT write or a mesh toggle
//! latched.

#![coverage(off)]

use embassy_executor::Spawner;
use embassy_time::{Duration, Timer};
use tlsr8266_hal::mcu::clock::is_16mhz_xtal;
use tlsr8266_platform::runtime::{main_loop_iteration, platform_init, start, RfPower};
use tlsr8266_platform::uprintln;

use crate::config::{FIRMWARE_IDENTITY, LOOP_INTERVAL_US, MESH_DEFAULTS};
use crate::product::{announce, report_if_due, FixtureProduct};
use crate::version::BUILD_VERSION;

/// The application's single root task.
#[embassy_executor::task]
pub async fn main_task(spawner: Spawner) {
    platform_init(FIRMWARE_IDENTITY, MESH_DEFAULTS);

    uprintln!(
        "Fixture switch FW {}, xtal: {}MHz",
        BUILD_VERSION,
        if is_16mhz_xtal() { 16 } else { 12 }
    );

    // The platform publishes these same two bytes into the node table in the
    // `update_local_status` step of `start`, so the advertised record is
    // truthful from the first advertisement. The boot must therefore add only
    // the outbound announcement (the UART `0x81`, the mesh `0x3e` and the GATT
    // notification when subscribed), never a second node-record write.
    start::<FixtureProduct>(
        &spawner,
        RfPower::Power8dBm,
        [u8::from(crate::product::is_on()), 0x00],
    );

    announce(u8::from(crate::product::is_on()));

    loop {
        Timer::after(Duration::from_micros(LOOP_INTERVAL_US)).await;

        main_loop_iteration::<FixtureProduct>();
        // The GATT write and the mesh toggle only latch the state; this is the
        // one place the node record is published, so changes inside one loop
        // coalesce and nothing publishes from an interrupt.
        report_if_due();
    }
}
