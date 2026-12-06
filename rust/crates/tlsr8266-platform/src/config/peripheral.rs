//! Peripheral ownership: who a hardware unit belongs to, and the claim table a
//! product proves at compile time.
//!
//! A peripheral belongs either to the radio/platform or to the product, and the
//! classification here is the one declaration of that fact. A product states
//! what it drives as a claim table, and [`claims_are_valid`] proves the table at
//! compile time: every claim must be product-available and no unit may be
//! claimed twice. Nothing here is a capability token — a product names the unit
//! it uses, and the text gate keeps its subsystems from calling the HAL drivers
//! of a reserved one.
//!
//! # Interrupt-source ownership
//!
//! `reg_irq_src` (0x648) is the pending set and `reg_irq_mask` (0x640) is the
//! enable set; a source is live only in both. Exactly two bits are
//! product-owned, and they are the only ones [`crate::api::Product::on_irq`] can
//! observe:
//!
//! | Bit | `FLD_IRQ` | Owner | Reaches |
//! |---|---|---|---|
//! | 0 | `TMR0_EN` | platform | embassy time base, 64-bit clock, OTA supervision |
//! | 1 | `TMR1_EN` | **product** | `Product::on_irq` (acknowledged by the platform) |
//! | 4 | `DMA_EN` | platform | radio/UART DMA |
//! | 13 | `ZB_RT_EN` | radio | the BLE/RF interrupt dispatcher |
//! | 18 | `GPIO_EN` | **product** | `Product::on_irq` (acknowledged by the platform) |
//! | 20 | `SYSTEM_TIMER` | radio | the BLE state machine |
//! | 21-23 | `GPIO_RISC0/1/2_EN` | not routed | no in-tree user; left masked |
//!
//! The GPIO pin interrupt is one shared source: a product claims the individual
//! pins it drives with [`PeripheralId::Gpio`], and the free-pin rule below is
//! what keeps a radio-critical pin out of a product's claim table.

/// Who a hardware unit belongs to.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PeripheralClass {
    /// The radio or the platform owns the unit; a product may not claim it.
    RadioReserved,
    /// The unit is free for a product to claim.
    ProductAvailable,
}

/// One claimable hardware unit.
///
/// GPIO is a single variant carrying the pin, so a product can claim exactly one
/// pin; [`gpio_pin`] builds that payload. Every other variant names one block.
///
/// # Contract
///
/// - **Owner**: platform classifies each unit (`class_of`); the product names units in its claims.
/// - **Context**: compile time; any context may read it.
/// - **Blocking**: n/a — a value.
/// - **Allocation**: n/a — a value.
/// - **Errors**: n/a — classification is checked by `claims_are_valid`.
/// - **Mutates**: n/a — `Gpio` takes the `gpio_pin` encoding, not the HAL's `0xPBB` pin word.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PeripheralId {
    SystemTimer,
    RfDma2,
    RfDma3,
    Tmr0,
    Tmr1,
    Uart,
    UartDma,
    Watchdog,
    Aes,
    FlashSpi,
    Adc,
    Pwm0,
    Pwm1,
    Pwm2,
    Pwm3,
    Pwm4,
    Pwm5,
    Pwm6,
    Pwm7,
    /// A GPIO pin, encoded by [`gpio_pin`].
    Gpio(u8),
}

/// Encode a GPIO pin for [`PeripheralId::Gpio`].
///
/// `port` is the port letter (`b'A'`..=`b'F'`) and `pin` the bit within it, so
/// `gpio_pin(b'C', 0)` is PC0. This keeps the whole GPIO block one variant while
/// still letting a product claim an individual pin.
pub const fn gpio_pin(port: u8, pin: u8) -> u8 {
    (port - b'A') * 8 + pin
}

/// The pins the radio, the platform or the platform's UART drives: PA0 (SWire),
/// PA7 (SWM), PA2 and PA3 (MSPI data and clock), PB2 and PB3 (MSPI data and chip
/// select), PB5 and PB6 (USB), and PC6 and PC7 (the platform UART's TX and RX).
const RESERVED_GPIO: [u8; 10] = [
    gpio_pin(b'A', 0),
    gpio_pin(b'A', 7),
    gpio_pin(b'A', 2),
    gpio_pin(b'A', 3),
    gpio_pin(b'B', 2),
    gpio_pin(b'B', 3),
    gpio_pin(b'B', 5),
    gpio_pin(b'B', 6),
    gpio_pin(b'C', 6),
    gpio_pin(b'C', 7),
];

/// Which side owns `id`.
///
/// The `match` is exhaustive and has no default arm: adding a [`PeripheralId`]
/// variant does not compile until someone classifies it.
pub const fn class_of(id: PeripheralId) -> PeripheralClass {
    match id {
        PeripheralId::SystemTimer
        | PeripheralId::RfDma2
        | PeripheralId::RfDma3
        | PeripheralId::Tmr0
        | PeripheralId::Uart
        | PeripheralId::UartDma
        | PeripheralId::Watchdog
        | PeripheralId::Aes
        | PeripheralId::FlashSpi => PeripheralClass::RadioReserved,
        PeripheralId::Tmr1
        | PeripheralId::Adc
        | PeripheralId::Pwm0
        | PeripheralId::Pwm1
        | PeripheralId::Pwm2
        | PeripheralId::Pwm3
        | PeripheralId::Pwm4
        | PeripheralId::Pwm5
        | PeripheralId::Pwm6
        | PeripheralId::Pwm7 => PeripheralClass::ProductAvailable,
        PeripheralId::Gpio(pin) => gpio_class(pin),
    }
}

/// Which side owns one GPIO pin: the radio-critical pins are reserved, every
/// other pin is available to a product.
const fn gpio_class(pin: u8) -> PeripheralClass {
    let mut i = 0;
    while i < RESERVED_GPIO.len() {
        if RESERVED_GPIO[i] == pin {
            return PeripheralClass::RadioReserved;
        }
        i += 1;
    }
    PeripheralClass::ProductAvailable
}

/// One hardware unit a product declares that it drives.
///
/// # Contract
///
/// - **Owner**: the product declares its claim table; the platform's classification judges it.
/// - **Context**: compile time (const data).
/// - **Blocking**: n/a — const data.
/// - **Allocation**: none; `note` is `&'static str`.
/// - **Errors**: a reserved or duplicate claim fails the product's `claims_are_valid` assert.
/// - **Mutates**: n/a — a declaration; it grants no access and enables nothing.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PeripheralClaim {
    pub id: PeripheralId,
    /// Why the product needs the unit, and any known overlap, in one line.
    pub note: &'static str,
}

/// A dense identity per unit, so a const proof can compare two ids.
///
/// `PartialEq` is not a const trait, so const equality is one integer per
/// peripheral; GPIO payloads sit above the fixed units and stay below 256.
const fn id_key(id: PeripheralId) -> u16 {
    match id {
        PeripheralId::SystemTimer => 0,
        PeripheralId::RfDma2 => 1,
        PeripheralId::RfDma3 => 2,
        PeripheralId::Tmr0 => 3,
        PeripheralId::Tmr1 => 4,
        PeripheralId::Uart => 5,
        PeripheralId::UartDma => 6,
        PeripheralId::Watchdog => 7,
        PeripheralId::Aes => 8,
        PeripheralId::FlashSpi => 9,
        PeripheralId::Adc => 10,
        PeripheralId::Pwm0 => 11,
        PeripheralId::Pwm1 => 12,
        PeripheralId::Pwm2 => 13,
        PeripheralId::Pwm3 => 14,
        PeripheralId::Pwm4 => 15,
        PeripheralId::Pwm5 => 16,
        PeripheralId::Pwm6 => 17,
        PeripheralId::Pwm7 => 18,
        PeripheralId::Gpio(pin) => 32 + pin as u16,
    }
}

/// Whether every claim is [`PeripheralClass::ProductAvailable`] and no unit is
/// claimed twice.
///
/// This is a declaration plus a compile-time collision check, not enforcement of
/// HAL use: the claim table is ordinary const data and one
/// `const _: () = assert!(claims_are_valid(..))` in the product rejects a
/// reserved or duplicated claim at build time. It does not prove the product
/// actually drives the unit it claims — the layering gate's
/// `reserved-peripheral` rule keeps product code from naming a reserved
/// driver, and that is the only check on use.
///
/// # Contract
///
/// - **Owner**: platform; the product calls it in `const _: () = assert!(..)`.
/// - **Context**: compile time (`const fn`); also callable at run time.
/// - **Blocking**: n/a — a bounded pairwise loop.
/// - **Allocation**: none.
/// - **Errors**: returns `false` for a reserved or duplicated unit, which fails the assert.
/// - **Mutates**: nothing; it does not check what the product actually drives.
pub const fn claims_are_valid(claims: &[PeripheralClaim]) -> bool {
    let mut i = 0;
    while i < claims.len() {
        if !matches!(class_of(claims[i].id), PeripheralClass::ProductAvailable) {
            return false;
        }
        let mut j = i + 1;
        while j < claims.len() {
            if id_key(claims[i].id) == id_key(claims[j].id) {
                return false;
            }
            j += 1;
        }
        i += 1;
    }
    true
}

#[cfg(test)]
#[coverage(off)]
mod tests {
    use super::*;

    /// The blocks the radio and the platform own are reserved, and the blocks a
    /// product may drive are available.
    #[test]
    fn class_of_classifies_every_reserved_and_available_block() {
        for id in [
            PeripheralId::SystemTimer,
            PeripheralId::RfDma2,
            PeripheralId::RfDma3,
            PeripheralId::Tmr0,
            PeripheralId::Uart,
            PeripheralId::UartDma,
            PeripheralId::Watchdog,
            PeripheralId::Aes,
            PeripheralId::FlashSpi,
        ] {
            assert_eq!(class_of(id), PeripheralClass::RadioReserved, "{id:?}");
        }
        for id in [
            PeripheralId::Tmr1,
            PeripheralId::Adc,
            PeripheralId::Pwm0,
            PeripheralId::Pwm1,
            PeripheralId::Pwm2,
            PeripheralId::Pwm3,
            PeripheralId::Pwm4,
            PeripheralId::Pwm5,
            PeripheralId::Pwm6,
            PeripheralId::Pwm7,
        ] {
            assert_eq!(class_of(id), PeripheralClass::ProductAvailable, "{id:?}");
        }
    }

    /// Only the radio-critical and platform UART pins are reserved; every other
    /// pin is claimable.
    #[test]
    fn class_of_reserves_only_the_radio_critical_gpio_pins() {
        for pin in [
            gpio_pin(b'A', 0),
            gpio_pin(b'A', 7),
            gpio_pin(b'A', 2),
            gpio_pin(b'A', 3),
            gpio_pin(b'B', 2),
            gpio_pin(b'B', 3),
            gpio_pin(b'B', 5),
            gpio_pin(b'B', 6),
            gpio_pin(b'C', 6),
            gpio_pin(b'C', 7),
        ] {
            assert_eq!(
                class_of(PeripheralId::Gpio(pin)),
                PeripheralClass::RadioReserved,
                "pin {pin}"
            );
        }
        for pin in [
            gpio_pin(b'A', 1),
            gpio_pin(b'A', 4),
            gpio_pin(b'B', 0),
            gpio_pin(b'B', 1),
            gpio_pin(b'B', 4),
            gpio_pin(b'B', 7),
            gpio_pin(b'C', 0),
            gpio_pin(b'C', 2),
        ] {
            assert_eq!(
                class_of(PeripheralId::Gpio(pin)),
                PeripheralClass::ProductAvailable,
                "pin {pin}"
            );
        }
    }

    /// The pin payload is `port * 8 + pin`, so a port letter and a bit identify
    /// one pin and two spellings cannot collide.
    #[test]
    fn gpio_pin_encodes_the_port_and_the_bit() {
        assert_eq!(gpio_pin(b'A', 0), 0);
        assert_eq!(gpio_pin(b'A', 7), 7);
        assert_eq!(gpio_pin(b'B', 2), 10);
        assert_eq!(gpio_pin(b'C', 0), 16);
        assert_eq!(gpio_pin(b'C', 2), 18);
        assert_eq!(gpio_pin(b'F', 1), 41);
    }

    /// Only TMR1 and a free GPIO pin are product interrupt sources; the platform
    /// and radio interrupt sources are not product-available.
    ///
    /// `ZB_RT_EN` is a radio interrupt with no claimable peripheral of its own,
    /// so the four units below are the whole product-free side of the table in
    /// this module's docs.
    #[test]
    fn only_tmr1_and_a_free_gpio_pin_are_product_irq_sources() {
        assert_eq!(
            class_of(PeripheralId::Tmr1),
            PeripheralClass::ProductAvailable,
            "TMR1 is the product-owned timer"
        );
        assert_eq!(
            class_of(PeripheralId::Gpio(gpio_pin(b'C', 0))),
            PeripheralClass::ProductAvailable,
            "a free pin may raise the product-owned GPIO interrupt"
        );

        for id in [
            PeripheralId::Tmr0,
            PeripheralId::SystemTimer,
            PeripheralId::RfDma2,
            PeripheralId::RfDma3,
        ] {
            assert_eq!(
                class_of(id),
                PeripheralClass::RadioReserved,
                "{id:?} is a platform or radio interrupt source"
            );
        }

        // The GPIO interrupt is shared, so a reserved pin stays out of the
        // product view even though the source itself is product-owned.
        assert_eq!(
            class_of(PeripheralId::Gpio(gpio_pin(b'A', 0))),
            PeripheralClass::RadioReserved,
            "a radio-critical pin cannot be a product interrupt source"
        );
    }

    /// A claim on the platform UART's pins is rejected: PC6 and PC7 are the
    /// platform's, not the product's, so a product must not drive them.
    #[test]
    fn uart_pins_are_reserved() {
        const PC6: &[PeripheralClaim] = &[PeripheralClaim {
            id: PeripheralId::Gpio(gpio_pin(b'C', 6)),
            note: "the platform UART's TX pin",
        }];
        const PC7: &[PeripheralClaim] = &[PeripheralClaim {
            id: PeripheralId::Gpio(gpio_pin(b'C', 7)),
            note: "the platform UART's RX pin",
        }];
        assert!(!claims_are_valid(PC6), "PC6 is the platform UART's TX pin");
        assert!(!claims_are_valid(PC7), "PC7 is the platform UART's RX pin");
    }

    /// A table of available, distinct units is valid.
    #[test]
    fn claims_are_valid_accepts_available_distinct_units() {
        const CLAIMS: &[PeripheralClaim] = &[
            PeripheralClaim {
                id: PeripheralId::Tmr1,
                note: "transition tick",
            },
            PeripheralClaim {
                id: PeripheralId::Pwm0,
                note: "channel 0",
            },
            PeripheralClaim {
                id: PeripheralId::Gpio(gpio_pin(b'C', 0)),
                note: "channel 0 pin",
            },
        ];
        assert!(claims_are_valid(CLAIMS));
        assert!(claims_are_valid(&[]));
    }

    /// A claim on a radio/platform-reserved unit is rejected.
    #[test]
    fn claims_are_valid_rejects_a_reserved_claim() {
        const CLAIMS: &[PeripheralClaim] = &[
            PeripheralClaim {
                id: PeripheralId::Pwm0,
                note: "channel 0",
            },
            PeripheralClaim {
                id: PeripheralId::Tmr0,
                note: "reserved: the platform's time base",
            },
        ];
        assert!(!claims_are_valid(CLAIMS));
    }

    /// Two claims on the same unit are rejected, whether or not a third claim
    /// separates them.
    #[test]
    fn claims_are_valid_rejects_a_duplicate_claim() {
        const ADJACENT: &[PeripheralClaim] = &[
            PeripheralClaim {
                id: PeripheralId::Pwm1,
                note: "first",
            },
            PeripheralClaim {
                id: PeripheralId::Pwm1,
                note: "second",
            },
        ];
        assert!(!claims_are_valid(ADJACENT));

        const SEPARATED: &[PeripheralClaim] = &[
            PeripheralClaim {
                id: PeripheralId::Pwm1,
                note: "first",
            },
            PeripheralClaim {
                id: PeripheralId::Pwm2,
                note: "between",
            },
            PeripheralClaim {
                id: PeripheralId::Pwm1,
                note: "second",
            },
        ];
        assert!(!claims_are_valid(SEPARATED));
    }
}
