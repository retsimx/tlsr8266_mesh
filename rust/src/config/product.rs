//! Product-layer configuration: this lamp's identity and PWM wiring.
//!
//! Owned by the `product` layer. These values describe the concrete light
//! product; the platform layer knows nothing about them.

use tlsr8266_hal::mcu::gpio::GPIO_PIN_TYPE;
use tlsr8266_platform::config::{claims_are_valid, gpio_pin, PeripheralClaim, PeripheralId};

pub const DEVICE_NAME: &[u8] = b"Telink tLight";

/// The product's manufacturer and model, carried in the firmware identity.
///
/// The deployed GATT profile has no config-driven manufacturer or model
/// characteristic (handle 11 serves the mesh network name and handle 13 a static
/// legacy string), so these describe the product in the identity record without
/// changing a served byte.
pub const MANUFACTURER: &str = "Telink";
pub const MODEL: &str = "tLight";

/// Capability flags carried in the firmware identity.
///
/// The deployed protocol negotiates no capability bits yet, so the word is zero
/// rather than guessed.
pub const CAPABILITIES: u16 = 0;

pub const MAX_LUM_BRIGHTNESS_VALUE: u16 = 0x7fff;

// don't use GPIO_PB0(pwm5) of 8266, because its default status is ouput 1 as GPIO.
pub const PWM_G: GPIO_PIN_TYPE = GPIO_PIN_TYPE::GPIO_PC0;
pub const PWM_B: GPIO_PIN_TYPE = GPIO_PIN_TYPE::GPIO_PC2;
// pub const PWM_W: GPIO_PIN_TYPE = GPIO_PIN_PA1;

pub const PWMID_G: u32 = 0;
pub const PWMID_B: u32 = 1;
// pub const PWMID_W: u32 = 3;

pub const OTA_LED: GPIO_PIN_TYPE = PWM_G;

/// The hardware this product drives, proved at compile time.
///
/// TMR1 steps the light transition, PWM0 and PWM1 are the two lamp channels, and
/// PC0/PC2 are their output pins. PC0 is also the OTA indicator LED: that
/// overlap is pre-existing product behaviour (recorded here, not fixed), which
/// is why the LED is shown on the green channel rather than on a pin of its own.
pub const PERIPHERAL_CLAIMS: &[PeripheralClaim] = &[
    PeripheralClaim {
        id: PeripheralId::Tmr1,
        note: "120 Hz light transition tick",
    },
    PeripheralClaim {
        id: PeripheralId::Pwm0,
        note: "green channel duty",
    },
    PeripheralClaim {
        id: PeripheralId::Pwm1,
        note: "blue channel duty",
    },
    PeripheralClaim {
        id: PeripheralId::Gpio(gpio_pin(b'C', 0)),
        note: "PWM0 output; also the OTA indicator LED (known overlap)",
    },
    PeripheralClaim {
        id: PeripheralId::Gpio(gpio_pin(b'C', 2)),
        note: "PWM1 output",
    },
];

// The claim proof: every unit above is product-available and none is repeated.
// A reserved claim (TMR0, UART, flash SPI, ...) or a duplicate fails the build
// here rather than at runtime.
const _: () = assert!(claims_are_valid(PERIPHERAL_CLAIMS));
