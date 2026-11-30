//! Product-layer configuration: this lamp's identity and PWM wiring.
//!
//! Owned by the `product` layer. These values describe the concrete light
//! product; the platform layer knows nothing about them.

use tlsr8266_hal::mcu::gpio::GPIO_PIN_TYPE;

pub const DEVICE_NAME: &[u8] = b"Telink tLight";

pub const MAX_LUM_BRIGHTNESS_VALUE: u16 = 0x7fff;

// don't use GPIO_PB0(pwm5) of 8266, because its default status is ouput 1 as GPIO.
pub const PWM_G: GPIO_PIN_TYPE = GPIO_PIN_TYPE::GPIO_PC0;
pub const PWM_B: GPIO_PIN_TYPE = GPIO_PIN_TYPE::GPIO_PC2;
// pub const PWM_W: GPIO_PIN_TYPE = GPIO_PIN_TYPE::GPIO_PA1;

pub const PWMID_G: u32 = 0;
pub const PWMID_B: u32 = 1;
// pub const PWMID_W: u32 = 3;

pub const OTA_LED: GPIO_PIN_TYPE = PWM_G;

// The luminance record sits in the platform's 512K flash map
// (`platform::FLASH_ADR_*`), but the product owns its value.
pub const FLASH_ADR_LUM: u32 = 0x78000;
