//! TLSR8266 hardware abstraction layer and async runtime.
//!
//! `mcu` holds the on-chip peripherals (GPIO, clocks, timers, DMA, analog,
//! watchdog, crypto), `drivers` the SPI, flash, PWM and UART peripheral
//! drivers, `common` the shared bit and critical-section helpers, `pm` the
//! power-management sequences, `runtime` the embassy executor and time
//! driver, and `rt` the target-only TC32 image header, reset stub and IRQ
//! frame. `tlsr8266-pac` is the only register-level dependency, and the
//! fake-MMIO host fakes compile under `cfg(not(target_os = "none"))` so the
//! same code is testable on the target and on the host.

#![feature(coverage_attribute)]
#![cfg_attr(target_os = "none", no_std)]

pub use tlsr8266_pac::{BIT, BIT_MASK_LEN, BIT_RNG};

pub mod common;
pub mod drivers;
pub mod mcu;
pub mod pm;
/// Generic TC32 runtime: image header, pre-cache reset stub, IRQ frame and
/// `startup_init`. Target-only and behind the `rt` feature (default-off here,
/// default-on from the firmware package), so a host build compiles no Thumb
/// or TC32 assembly.
#[cfg(all(target_os = "none", feature = "rt"))]
pub mod rt;
pub mod runtime;
