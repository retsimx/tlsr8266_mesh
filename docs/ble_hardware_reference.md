# TLSR8266 BLE Mesh — Hardware & Software Technical Reference

> **Revision:** 1.1  
> **Target SoC:** Telink TLSR8266F512  
> **System clock:** 32 MHz (192 MHz PLL ÷ 6)  
> **RF:** 2.4 GHz BLE 1 Mbps GFSK

---

## Table of Contents

1. [Overview](#1-overview)
2. [Register Reference](#2-register-reference)
3. [System Initialisation Sequence](#3-system-initialisation-sequence)
4. [RF Subsystem](#4-rf-subsystem)
5. [DMA Configuration](#5-dma-configuration)
6. [Interrupt System](#6-interrupt-system)
7. [BLE Link Layer State Engine](#7-ble-link-layer-state-engine)
8. [Advertising](#8-advertising)
9. [Connection Management](#9-connection-management)
10. [BLE Channel Selection](#10-ble-channel-selection)
11. [Packet Format Reference](#11-packet-format-reference)
12. [GATT Attribute Table](#12-gatt-attribute-table)
13. [Pairing Protocol](#13-pairing-protocol)
14. [Mesh Advertising](#14-mesh-advertising)
15. [OTA Protocol](#15-ota-protocol)
16. [AES / Cryptography Hardware](#16-aes--cryptography-hardware)
17. [Flash Storage](#17-flash-storage)
18. [Timing Reference](#18-timing-reference)
19. [Mesh Protocol Overview](#19-mesh-protocol-overview)
20. [RF Hardware Configuration for Mesh](#20-rf-hardware-configuration-for-mesh)
21. [BLE / Mesh Coexistence — State Machine](#21-ble--mesh-coexistence--state-machine)
22. [Mesh Packet Format](#22-mesh-packet-format)
23. [Mesh Command Opcode Reference](#23-mesh-command-opcode-reference)
24. [Mesh Node Status Propagation](#24-mesh-node-status-propagation)
25. [Mesh Provisioning (Over-Mesh Re-pairing)](#25-mesh-provisioning-over-mesh-re-pairing)
26. [Over-Mesh OTA Firmware Update](#26-over-mesh-ota-firmware-update)
27. [Complete System Timing Reference (Mesh)](#27-complete-system-timing-reference-mesh)



---


## 1. Overview

### 1.1 Chip Architecture

The TLSR8266F512 is a Telink 32-bit RISC MCU with an integrated 2.4 GHz radio. Key blocks:

| Block | Description |
|-------|-------------|
| CPU | 32-bit RISC core, single-issue |
| Flash | 512 KB on-chip SPI NOR |
| SRAM | ~16 KB |
| PLL | 192 MHz, divided to 32 MHz system clock |
| RF | 2.4 GHz GFSK/FSK transceiver, BLE 1 Mbps |
| AES | Hardware AES-128 encrypt/decrypt engine |
| DMA | 6-channel DMA controller (channels 0–5) |
| Timers | 3 general-purpose timers (TMR0/1/2) + watchdog |
| GPIO | 6 ports (PA–PF), 48 pins total |
| PWM | Multi-channel PWM for LED control |
| UART | 1 UART with DMA support |
| ADC | SAR ADC |
| USB | Full-speed USB 2.0 |

### 1.2 Memory Map

All registers are memory-mapped starting at base address `0x800000`. Register addresses in this document are given as offsets from this base (i.e. register `0x640` is at physical address `0x800640`).

| Region | Offset Range | Description |
|--------|-------------|-------------|
| SPI | 0x00C–0x00D | Master SPI controller |
| UART | 0x090–0x09F | UART serial |
| Reset/Clock | 0x060–0x07F | System reset, clock gating, power management |
| ADC | 0x069–0x06D | ADC/DMIC clock control |
| Analog | 0x0B8–0x0BA | Indirect analog register interface |
| RF Modem | 0x400–0x4FF | RF transceiver, PLL, AGC, CRC |
| DMA/MAC | 0x500–0x52F | DMA channels 0–5, FIFO control |
| AES | 0x540–0x55F | AES-128 crypto engine |
| GPIO | 0x580–0x5CF | GPIO ports PA–PF |
| Timer | 0x620–0x63F | Timers 0/1/2 + watchdog |
| IRQ | 0x640–0x64F | Interrupt controller |
| System Tick | 0x740–0x74F | Free-running 32-bit tick counter |
| PWM | 0x780–0x7BF | PWM channels |
| RF Control | 0xF00–0xF2F | RF state machine, scheduling, RF IRQ |

### 1.3 Clock Tree

```
  ┌──────────────┐
  │ 16 MHz Xtal  │──► 192 MHz PLL ──► ÷6 ──► 32 MHz SYSTEM CLOCK
  └──────────────┘                              │
                                                ├──► CPU core
                                                ├──► System tick counter (reg 0x740)
                                                ├──► Timer 0/1/2
                                                ├──► RF baseband
                                                ├──► DMA controller
                                                ├──► AES engine
                                                └──► Peripherals (UART, SPI, PWM, ...)
```

**Key timing constants:**

| Symbol | Value | Meaning |
|--------|-------|---------|
| `CLOCK_PLL_CLOCK` | 192,000,000 Hz | PLL output |
| `CLOCK_SYS_CLOCK_HZ` | 32,000,000 Hz | System clock |
| `CLOCK_SYS_CLOCK_1US` | 32 ticks | Ticks per microsecond |
| `CLOCK_SYS_CLOCK_1MS` | 32,000 ticks | Ticks per millisecond |
| `CLOCK_SYS_CLOCK_1S` | 32,000,000 ticks | Ticks per second |
| `CLOCK_MAX_US` | 134,217,727 µs | Max representable span (~134 s) |

### 1.4 Modules Involved in BLE Operation

The firmware implements a combined BLE peripheral + proprietary mesh stack. Major software layers:

1. **MCU HAL** — register access, clock, IRQ, DMA, AES, analog, GPIO, flash
2. **RF Driver** — RF init, channel setting, TX/RX scheduling, power control, access code/CRC
3. **Link Layer** — advertising state machine, connection management, channel selection
4. **Attribute Protocol** — GATT server, ATT request dispatch
5. **Pairing** — challenge-response authentication, session key derivation, mesh provisioning
6. **Mesh Layer** — mesh packet relay, node status tracking, online status broadcast
7. **OTA** — over-the-air firmware update protocol
8. **Application** — light control, group/device address management


## 2. Register Reference

All addresses are offsets from `REG_BASE_ADDR = 0x800000`.

### 2.1 Interrupt Controller (0x640–0x64F)

| Register | Offset | Width | Access | Description |
|----------|--------|-------|--------|-------------|
| `reg_irq_mask` | 0x640 | 32 | R/W | Interrupt source enable mask |
| `reg_irq_en` | 0x643 | 8 | R/W | Global interrupt enable (1 = enabled) |
| `reg_irq_pri` | 0x644 | 32 | R/W | Interrupt priority |
| `reg_irq_src` | 0x648 | 32 | R/W1C | Interrupt source status (write 1 to clear) |
| `reg_irq_src3` | 0x64A | 8 | R/W1C | Interrupt source 3 |

**`reg_irq_mask` (FLD_IRQ) bit definitions:**

| Bit | Symbol | Description |
|-----|--------|-------------|
| 0 | `TMR0_EN` | Timer 0 interrupt |
| 1 | `TMR1_EN` | Timer 1 interrupt |
| 2 | `TMR2_EN` | Timer 2 interrupt |
| 3 | `USB_PWDN_EN` | USB power-down |
| 4 | `DMA_EN` | DMA interrupt |
| 5 | `DAM_FIFO_EN` | DMA FIFO interrupt |
| 6 | `SBC_MAC_EN` | SBC MAC interrupt |
| 7 | `HOST_CMD_EN` | Host command interrupt |
| 8 | `EP0_SETUP_EN` | USB EP0 setup |
| 9 | `EP0_DAT_EN` | USB EP0 data |
| 10 | `EP0_STA_EN` | USB EP0 status |
| 11 | `SET_INTF_EN` | USB set interface |
| 12 | `IRQ4_EN` | IRQ4 |
| 13 | `ZB_RT_EN` | ZigBee/BLE real-time (RF IRQ) |
| 14 | `SW_EN` | Software interrupt |
| 15 | `AN_EN` | Analog interrupt |
| 16 | `USB_250US_EN` | USB 250 µs frame |
| 17 | `USB_RST_EN` | USB reset |
| 18 | `GPIO_EN` | GPIO interrupt |
| 19 | `PM_EN` | Power management |
| 20 | `SYSTEM_TIMER` | System tick timer match |
| 21 | `GPIO_RISC0_EN` | GPIO RISC0 |
| 22 | `GPIO_RISC1_EN` | GPIO RISC1 |
| 23 | `GPIO_RISC2_EN` | GPIO RISC2 |

**Default IRQ mask after `irq_init()`:** `ZB_RT_EN` = bit 13 = `0x2000`. TMR1
belongs to the product: the platform's boot mask leaves it clear, and a product
that claims the timer unmasks it in its own hardware init.

**Owner and product availability.** `tlsr8266_hal::mcu::irq_i::PRODUCT_IRQ_SOURCES`
is exactly `TMR1_EN | GPIO_EN` (bits 1 + 18 = `0x0004_0002`); every other source is
platform or radio code:

| Bit | Symbol | Owner | Reaches the product |
|-----|--------|-------|---------------------|
| 1 | `TMR1_EN` | product | yes — `Product::on_irq` |
| 18 | `GPIO_EN` | product (a pin the product claims) | yes — `Product::on_irq` |
| 0 | `TMR0_EN` | platform (time base, OTA supervision) | never |
| 4 | `DMA_EN` | platform (UART RX/TX via DMA channels 0/1) | never |
| 13 | `ZB_RT_EN` | radio (RF packet TX/RX and state machine) | never |
| 20 | `SYSTEM_TIMER` | radio (BLE state machine) | never |
| 21–23 | `GPIO_RISC0/1/2_EN` | not routed — nothing unmasks them | never |

`IrqSources::product()` is `reg_irq_src & reg_irq_mask & PRODUCT_IRQ_SOURCES`: a
source the product never unmasked is neither reported nor acknowledged, even
when its status bit is latched while another interrupt fires. The platform
acknowledges each pending product source before `Product::on_irq` runs, and a
`ProductIrqSources` cannot name a platform or radio bit. The platform never
unmasks `GPIO_EN` or arms a pin interrupt itself.

### 2.2 RF Control Registers (0xF00–0xF2F)

| Register | Offset | Width | Access | Description |
|----------|--------|-------|--------|-------------|
| `reg_rf_mode_control` | 0xF00 | 8 | R/W | RF mode command (0x82=BRX, 0x85=SRX2TX, 0x87=STX2RX) |
| `reg_rf_sn` | 0xF01 | 8 | R/W | RF sequence number |
| `reg_rf_txrx_state` | 0xF02 | 8 | R/W | TX/RX state machine (0x45 = TRX_OFF) |
| `reg_rf_tx_wail_settle_time` | 0xF04 | 32 | R/W | TX wait/settle timing |
| `reg_rf_sys_timer_config` | 0xF0A | 16 | R/W | RF system timer interval (init: 700) |
| `reg_rf_mode` | 0xF16 | 8 | R/W | RF mode flags (bit 2 = cmd_schedule enable) |
| `reg_rf_sched_tick` | 0xF18 | 32 | R/W | Scheduled trigger tick |
| `reg_rf_irq_mask` | 0xF1C | 16 | R/W | RF interrupt mask |
| `reg_rf_irq_status` | 0xF20 | 16 | R/W1C | RF interrupt status |
| `reg_rf_event_clear` | 0xF28 | 32 | W | RF event clear |
| `reg_rf_timing_config` | 0xF2C | 16 | R/W | RF timing configuration (init: 0xC00) |

**`reg_rf_irq_mask` / `reg_rf_irq_status` (FLD_RF_IRQ_MASK) bit definitions:**

| Bit | Symbol | Description |
|-----|--------|-------------|
| 0 | `IRQ_RX` | Packet received |
| 1 | `IRQ_TX` | Packet transmitted |
| 2 | `IRQ_RX_TIMEOUT` | RX timeout |
| 5 | `IRQ_CMD_DONE` | Command done |
| 7 | `IRQ_RETRY_HIT` | Retry limit hit |

### 2.3 RF Modem Registers (0x400–0x4FF)

| Register | Offset | Width | Description |
|----------|--------|-------|-------------|
| `reg_rf_tx_mode1` | 0x400 | 8 | TX mode register 1 |
| `reg_rf_tx_mode` | 0x400 | 16 | TX mode (DMA_EN, CRC_EN, bandwidth, PN, FEC, interleave) |
| `reg_rf_access_code` | 0x408 | 32 | Access code for packet filtering |
| `reg_rf_channel` | 0x40D | 8 | RF channel number |
| `reg_rf_rx_sense_thr` | 0x422 | 8 | RX sensitivity threshold |
| `reg_rf_rx_mode` | 0x428 | 8 | RX mode (EN, 1M/2M mode, low-IF, LPF) |
| `reg_rf_rx_pilot` | 0x42B | 8 | Pilot/SFD configuration |
| `reg_rf_rx_rssi_offset` | 0x439 | 8 | RSSI offset calibration |
| `reg_rf_rx_status` | 0x443 | 8 | RX state machine status |
| `reg_rnd_number` | 0x448 | 16 | Hardware random number |
| `reg_rf_crc` | 0x44C | 32 | CRC initial value (24-bit) |
| `reg_rf_chn_rssi` | 0x458 | 8 | Channel RSSI measurement |
| `reg_rf_rx_gain_agc` | 0x480 | 32 | AGC gain table (indexed, 7 entries × 4 bytes) |

**`reg_rf_tx_mode` (0x400) bit definitions:**

| Bit | Symbol | Description |
|-----|--------|-------------|
| 0 | `DMA_EN` | Enable DMA for TX packet transfers |
| 1 | `CRC_EN` | Enable CRC generation |
| 3 | (modem) | Additional modem parameter; `TBL_RF_INI` sets 0x400 to `0x0B` then `0x0F`; final post-init value is `0x0F` |
| 2, 4–15 | (reserved) | Set via `TBL_RF_INI`; do not modify independently |

**`reg_rf_rx_mode` (FLD_RF_RX_MODE) bit definitions:**

| Bit | Symbol | Description |
|-----|--------|-------------|
| 0 | `EN` | RX enable |
| 1 | `MODE_1M` | 1 Mbps mode |
| 2 | `MODE_2M` | 2 Mbps mode |
| 3 | `LOW_IF` | Low-IF mode |
| 4 | `BYPASS_DCOC` | Bypass DC offset cancellation |
| 5 | `MAN_FINE_TUNE` | Manual fine tune |
| 6 | `SINGLE_CAL` | Single calibration |
| 7 | `LOW_PASS_FILTER` | Low-pass filter enable |

**`reg_rf_rx_status` (FLD_RF_RX_STATE) RX state machine values:**

| Value | State |
|-------|-------|
| 0 | IDLE |
| 1 | SET_GAIN |
| 2 | CIC_SETTLE |
| 3 | LPF_SETTLE |
| 4 | PE (preamble extraction) |
| 5 | SYN_START |
| 6 | GLOB_SYN |
| 7 | GLOB_LOCK |
| 8 | LOCAL_SYN |
| 9 | LOCAL_LOCK |
| 10 | ALIGN |
| 11 | ADJUST |
| 12 | DEMOD |
| 13 | FOOTER |

### 2.4 PLL Registers (0x4D0–0x4EF)

| Register | Offset | Width | Description |
|----------|--------|-------|-------------|
| `reg_pll_rx_coarse_tune` | 0x4D0 | 16 | RX PLL coarse tuning |
| `reg_pll_rx_fine_tune` | 0x4D4 | 16 | RX PLL fine tuning |
| `reg_pll_rx_fine_div_tune` | 0x4D6 | 16 | RX frequency setting (written during channel set) |
| `reg_pll_tx_coarse_tune` | 0x4D8 | 16 | TX PLL coarse tuning |
| `reg_pll_tx_fine_tune` | 0x4DC | 16 | TX PLL fine tuning |
| `reg_pll_rx_frac` | 0x4E0 | 32 | RX PLL fractional |
| `reg_pll_tx_frac` | 0x4E4 | 32 | TX PLL fractional |
| `reg_pll_ctrl` | 0x4E8 | 32 | PLL control (VCO, prescaler, modulation, SD) |
| `reg_pll_ctrl_a` | 0x4EB | 8 | PLL control A (tick enables, always-on, manual mode) |

### 2.5 DMA Registers (0x500–0x52F)

| Register | Offset | Width | Description |
|----------|--------|-------|-------------|
| `reg_dma0_addr` | 0x500 | 16 | DMA0 address (Ethernet RX) |
| `reg_dma0_ctrl` | 0x502 | 16 | DMA0 control |
| `reg_dma1_addr` | 0x504 | 16 | DMA1 address (Ethernet TX) |
| `reg_dma2_addr` | 0x508 | 16 | DMA2 address (**RF RX**) |
| `reg_dma2_ctrl` | 0x50A | 16 | DMA2 control |
| `reg_dma3_addr` | 0x50C | 16 | DMA3 address (**RF TX**) |
| `reg_dma3_ctrl` | 0x50E | 16 | DMA3 control |
| `reg_dma4_addr` | 0x510 | 16 | DMA4 address |
| `reg_dma5_addr` | 0x514 | 16 | DMA5 address |
| `reg_dma_chn_en` | 0x520 | 8 | DMA channel enable |
| `reg_dma_chn_irq_msk` | 0x521 | 8 | DMA channel IRQ mask |
| `reg_dma_tx_rdy0` | 0x524 | 8 | DMA TX ready 0 |
| `reg_dma_rx_rdy0` | 0x526 | 8 | DMA RX ready 0 / IRQ source |
| `reg_dma_tx_rptr` | 0x52A | 8 | DMA TX read pointer |
| `reg_dma_tx_wptr` | 0x52B | 8 | DMA TX write pointer |

**DMA channel aliases:**

| Alias | Maps To | Purpose |
|-------|---------|---------|
| `reg_dma_rf_rx_addr` | DMA2 addr | RF receive buffer |
| `reg_dma_rf_rx_ctrl` | DMA2 ctrl | RF receive control |
| `reg_dma_rf_tx_addr` | DMA3 addr | RF transmit buffer |
| `reg_dma_rf_tx_ctrl` | DMA3 ctrl | RF transmit control |

### 2.6 Timer Registers (0x620–0x63F)

| Register | Offset | Width | Description |
|----------|--------|-------|-------------|
| `reg_tmr_ctrl` | 0x620 | 32 | Timer master control (enable, mode, watchdog) |
| `reg_tmr_sta` | 0x623 | 8 | Timer interrupt status (write 1 to clear) |
| `reg_tmr0_capt` | 0x624 | 32 | Timer 0 capture/compare value |
| `reg_tmr1_capt` | 0x628 | 32 | Timer 1 capture/compare value |
| `reg_tmr2_capt` | 0x62C | 32 | Timer 2 capture/compare value |
| `reg_tmr0_tick` | 0x630 | 32 | Timer 0 current value |
| `reg_tmr1_tick` | 0x634 | 32 | Timer 1 current value |
| `reg_tmr2_tick` | 0x638 | 32 | Timer 2 current value |

**`reg_tmr_ctrl` (FLD_TMR) bit fields:**

| Bits | Symbol | Description |
|------|--------|-------------|
| 0 | `TMR0_EN` | Timer 0 enable |
| 1–2 | `TMR0_MODE` | Timer 0 mode |
| 3 | `TMR1_EN` | Timer 1 enable |
| 4–5 | `TMR1_MODE` | Timer 1 mode |
| 6 | `TMR2_EN` | Timer 2 enable |
| 7–8 | `TMR2_MODE` | Timer 2 mode |
| 9–22 | `TMR_WD_CAPT` | Watchdog capture/timeout value |
| 23 | `TMR_WD_EN` | Watchdog enable |

**`reg_tmr_sta` (FLD_TMR_STA) bit fields:**

| Bit | Symbol | Description |
|-----|--------|-------------|
| 0 | `TMR0` | Timer 0 interrupt pending |
| 1 | `TMR1` | Timer 1 interrupt pending |
| 2 | `TMR2` | Timer 2 interrupt pending |
| 3 | `WD` | Watchdog interrupt pending |

> **Caution:** The 32-bit `reg_tmr_ctrl` view at 0x620 overlaps the write-1-to-clear status byte at 0x623. A read-modify-write through that 32-bit view re-writes `reg_tmr_sta` and retires pending timer interrupts. Use the 8-bit `reg_tmr_ctrl8` accessor (0x620) for control updates; it still reaches `TMR0_EN` (bit 0) and `TMR1_EN` (bit 3).

**Watchdog timeout coefficient:** `WATCHDOG_TIMEOUT_COEFF = 18`  
**Watchdog init timeout:** 2000 ms → register value = `2000 × 32000 >> 18`

### 2.7 System Tick Registers (0x740–0x74F)

| Register | Offset | Width | Description |
|----------|--------|-------|-------------|
| `reg_system_tick` | 0x740 | 32 | Free-running 32-bit tick counter (32 MHz) |
| `reg_system_tick_irq` | 0x744 | 32 | Tick compare value — triggers `SYSTEM_TIMER` IRQ on match |
| `reg_system_wakeup_tick` | 0x748 | 32 | Wakeup tick value |
| `reg_system_tick_mode` | 0x74C | 8 | Tick mode |
| `reg_system_tick_ctrl` | 0x74F | 8 | Tick control (START=bit 0, STOP=bit 1) |

### 2.8 Clock and Reset Registers (0x060–0x07F)

| Register | Offset | Width | Description |
|----------|--------|-------|-------------|
| `reg_rst_clk0` | 0x060 | 32 | Combined reset + clock enable |
| `reg_clk_sel` | 0x066 | 8 | Clock source and divider selection |
| `reg_wakeup_en` | 0x06E | 8 | Wakeup source enable |
| `reg_pwdn_ctrl` | 0x06F | 8 | Power-down control (bit 5 = reboot, bit 7 = sleep) |
| `reg_fhs_sel` | 0x070 | 8 | Clock source (bit 0 = 192M PLL, bit 1 = 32M OSC) |

**`reg_clk_sel` (FLD_CLK_SEL) bit fields:**

| Bits | Symbol | Description |
|------|--------|-------------|
| 0–4 | `DIV` | Clock divider (set to 6 for 192÷6=32 MHz) |
| 5–7 | `SRC` | Clock source (1 = SEL_HS_DIV from PLL) |

### 2.9 Analog Control Registers (0x0B8–0x0BA)

| Register | Offset | Width | Description |
|----------|--------|-------|-------------|
| `reg_ana_addr` | 0x0B8 | 8 | Analog register target address |
| `reg_ana_data` | 0x0B9 | 8 | Analog register data |
| `reg_ana_ctrl` | 0x0BA | 8 | Analog control (START, RW, BUSY, RSV) |

**`reg_ana_ctrl` (FLD_ANA) bit fields:**

| Bit | Symbol | Description |
|-----|--------|-------------|
| 0 | `BUSY` | Operation in progress (poll until clear) |
| 4 | `RSV` | Set during reads |
| 5 | `RW` | 1 = write, 0 = read |
| 6 | `START` | Start operation |

**Analog register access procedures:**

The analog interface at 0x0B8–0x0BA is an indirect-access bus. Both read and write sequences must be executed atomically (with interrupts disabled).

**Write procedure:**
```c
void analog_write(uint8_t addr, uint8_t value) {
    REG8(0x800B8) = addr;          // 1. Set target address
    REG8(0x800B9) = value;         // 2. Write data
    REG8(0x800BA) = 0x60;          // 3. Trigger: START (bit 6) | RW (bit 5)
    while (REG8(0x800BA) & 0x01);  // 4. Poll BUSY (bit 0) until clear
    REG8(0x800BA) = 0x00;          // 5. Clear control register
}
```

**Read procedure:**
```c
uint8_t analog_read(uint8_t addr) {
    REG8(0x800B8) = addr;          // 1. Set target address
    REG8(0x800BA) = 0x50;          // 2. Trigger: START (bit 6) | RSV (bit 4)
    while (REG8(0x800BA) & 0x01);  // 3. Poll BUSY (bit 0) until clear
    uint8_t data = REG8(0x800B9);  // 4. Read result
    REG8(0x800BA) = 0x00;          // 5. Clear control register
    return data;
}
```

**Key analog register addresses (indirect):**

| Addr | Description |
|------|-------------|
| 0x04 | PA bias control (power table entry b) |
| 0x06 | SAR ADC power (0 = off) |
| 0x3F | Deep-sleep flag |
| 0x8D | RF output power (power table entry d) |
| 0x93 | Per-channel TX power adjustment |
| 0x99 | Gauss filter select |
| 0xA2 | PA gain control (power table entry a) |
| 0xA7 | RF output match (power table entry c) |
| 0x0A–0x14 | GPIO pull-up/pull-down configuration (2 bits per pin) |

### 2.10 AES Registers (0x540–0x55F)

| Register | Offset | Width | Description |
|----------|--------|-------|-------------|
| `reg_aes_ctrl` | 0x540 | 8 | Control: bit 0 = direction (0=encrypt, 1=decrypt); bit 2 = done flag (poll until set) |
| `reg_aes_data` | 0x548 | 32 | Data FIFO — auto-advances on each 32-bit access; write 4 words (source in), read 4 words (result out) |
| `reg_aes_key[0..15]` | 0x550–0x55F | 8 each | AES-128 key bytes, indexed 0–15 |

### 2.11 GPIO Registers (0x580–0x5CF)

Each GPIO port (PA–PF) occupies an 8-byte register block:

| Offset within port | Register | Description |
|---------------------|----------|-------------|
| +0 | `in` | Pin input value (read-only) |
| +1 | `ie` | Input enable (1 = enabled) |
| +2 | `oen` | Output enable (**inverted**: 0 = enabled) |
| +3 | `out` | Output data |
| +4 | `pol` | Polarity |
| +5 | `ds` | Drive strength |
| +6 | `gpio_func` | Function select (1 = GPIO, 0 = peripheral) |
| +7 | `irq_en` | IRQ enable per pin |

**Port base offsets:** PA=0x580, PB=0x588, PC=0x590, PD=0x598, PE=0x5A0, PF=0x5A8

**HAL wrapper surface.** Three functions, using the same pin encoding as the
other GPIO setters (`0xPBB`; `reg_offset = (pin >> 8) << 3`, `bit = pin & 0xff`):

| Function | Register | Address |
|----------|----------|---------|
| `gpio_set_interrupt_en(pin, enable)` | `reg_gpio_irq_wakeup_en` | `0x587 + port*8` (port block `+7`) |
| `gpio_set_interrupt_pol(pin, falling)` | `reg_gpio_pol` | `0x584 + port*8` (`+4`) |
| `gpio_read(pin) -> bool` | `reg_gpio_in` | `0x580 + port*8` (`+0`) |

`gpio_set_interrupt_en` and `gpio_set_interrupt_pol` are read-modify-write, so the
other pins of the port keep their setting. On the interrupt-controller side,
`irq_ack_gpio()` writes `FLD_IRQ::GPIO_EN` to `reg_irq_src` (0x648) and
`irq_enable_gpio()` ORs `GPIO_EN` into `reg_irq_mask` (0x640). That is the whole
surface: no debounce, no pin-change driver, no further setters.

**Unverified on silicon.** The GPIO interrupt is host-tested only; no in-tree
user drives a real pin interrupt. Four details are inferred rather than proven:

- whether `GPIO_EN` is edge- or level-triggered;
- that writing `BIT(18)` to `reg_irq_src` clears it (other sources clear by the
  same write-one, but nothing in the tree drives this bit);
- that `reg_gpio_pol` bit = 1 selects the falling edge / low level (only the PAC
  comment, following the vendor SDK, says so);
- whether `reg_gpio_wakeup_irq` (0x5B5) bit 3 `INTERRUPT_EN` must also be set.
  The HAL does **not** write 0x5B5; if a product's pin interrupt never fires on
  hardware, that bit is the first thing to try.


## 3. System Initialisation Sequence

From cold boot to BLE operational. Entry point: `main_entrypoint()`, emitted by
the product's one `tlsr8266_platform::entry!` call; its body delegates to
`tlsr8266_platform::runtime::boot`.

### 3.1 Boot Sequence (Numbered Steps)

`main_entrypoint()` delegates to `tlsr8266_platform::runtime::boot`; the
assembler bootstrap that branches to it lives in the HAL's `rt` module
(`rust/crates/tlsr8266-hal/src/rt/mod.rs`).

1. **OTA recovery** — `runtime::boot` calls
   the platform's boot-time OTA handler with `ota::BOOT_CONFIG` (the handler is
   platform-internal and `#[link_section = ".ram_code"]`). `BOOT_CONFIG` is a
   platform `const`, not a product input. Runs first, before any clock, task or
   interrupt exists. If the `OtaReady` region
   (`FLASH_MAP.region(RegionKind::OtaReady).start`, 0x3F000) reads
   `FLASH_OTA_READY_FLAG` (0xA5), it enables the peripheral clocks and system
   tick for the copy (`ota_enable_clocks_for_copy()`: `reg_rst1` = 0,
   `reg_clk_en1` = 0xFF, `reg_system_tick_ctrl` = 0x01), masks interrupts,
   copies the staged image from the `OtaStaging` region
   (`FLASH_MAP.region(RegionKind::OtaStaging).start`, 0x40000) page by page
   (erasing each 4 KiB sector first), clears the ready flag, and latches an MCU
   reboot (`reg_pwdn_ctrl` = `Reboot`). A flash bus stall returns *before* the
   flag is cleared, so the copy is retried on the next boot. The staging-area
   cleanup that runs later, in `start` (§15.7), is described there.
2. **CPU wakeup init** — `cpu_wakeup_init()` loads the 19-entry
   `TBL_CPU_WAKEUP_INIT` table through `load_tbl_cmd_set()`: it releases the
   module resets (`reg_rst0`–`reg_rst2` = 0), enables the peripheral clocks
   (`reg_clk_en0`/`reg_clk_en1` = 0xFF), unlocks and re-locks `reg_func_id`,
   starts TMR0 and the system tick, and applies the crystal-oscillator and
   power-down trims (analog 0x05, 0x20, 0x2C, 0x2D, 0x81).
3. **Create the executor** — `EXECUTOR.init(Executor::new())`. `EXECUTOR` is the
   `static_cell::StaticCell<Executor>` in `tlsr8266_platform::runtime` (one per
   image); `Executor::new()` wraps `embassy_executor::raw::Executor` with a null
   pender context.
4. **Spawn the root task** — `executor.run(|spawner| spawn_main(&spawner))`,
   where `spawn_main` is the `entry!`-generated `__tlsr8266_spawn_main`, which
   spawns the product's `main_task` through `spawn_boot_task`. `Executor::run`
   never returns; it polls the root task and every task the root task spawns
   later.

The rest of the sequence runs inside the product's root task
(`app::main_task`), which calls two platform functions around its own hardware
init (the boot order is normative — design 018 §5):

5. **`runtime::platform_init(identity, mesh)`** — everything a product needs
   before it touches its own hardware:
   1. **Clock init** — `clock_init()`:
      1. Write `0xFF000000 | USB_EN` to `reg_rst_clk0` (0x060) — assert resets, enable USB clock.
      2. Auto-detect the crystal: `detect_xtal_is_16mhz()` runs inside
         `critical_section::with`. It saves `reg_clk_sel`, switches the source to
         the crystal pad (`SEL_16M_PAD`, divider 0), aligns to a `32K_RC` tick
         edge, counts system ticks over a fixed `32K_RC` window (~1 ms), restores
         the saved `reg_clk_sel`, and caches the verdict in `IS_16MHZ_XTAL`
         (`is_16mhz_xtal()`). A bounded or failed measurement reports 12 MHz so the
         board still boots.
      3. Write clock source = `SEL_HS_DIV` (1), divider = 6 to `reg_clk_sel` (0x066) → 192 MHz ÷ 6 = 32 MHz.
      4. Write `reg_tmr_ctrl` (0x620) — enable Timer 0, set watchdog capture = `2000 × 32000 >> 18`, enable watchdog.
   2. **DMA init** — `dma_init()`: write 0 to `reg_dma_chn_irq_msk` (0x521) — disable all DMA IRQs.
   3. **GPIO init** — `gpio_init()`: for each port PA–PF:
      1. Write `setting1` register (input enable, output enable inverted, initial output).
      2. Write `setting2` register (drive strength, GPIO/peripheral function select).
      3. Write analog registers 0x0A–0x14 for pull-up/pull-down configuration (2 bits per pin via `analog_write()`).
   4. **IRQ init** — `irq_init()`: write `0x2000` (`ZB_RT_EN`) to `reg_irq_mask`
      (0x640). TMR1 stays masked: it is the product's to unmask. TMR0 is unmasked
      in the next step.
   5. **TMR0 and USB pull-up** — `usb_dp_pullup_en(true)`,
      `irq_enable_tmr0()` and `tmr0_configure_and_enable(CLOCK_SYS_CLOCK_1S)`.
      TMR0 is the platform's time base (the embassy deadlines, the 64-bit clock
      overflow and the OTA supervision tick), so no product claims it.
   6. **UART transport init** — `tlsr8266_platform::uart::init()` configures the
      peripheral (GPIO, DMA buffers, 115200 baud) before the first log line, so the
      boot banner reaches a host that is already attached. It is the only UART boot
      call: the transport, its queues and its command routing all live in
      `tlsr8266-platform`, so there are no seams left to wire around it.
   7. **Boot reset reason** — `boot_init()` reads the retained sentinel and
      breadcrumb, classifies the previous boot (clean, watchdog or panic) and
      re-arms the sentinel. It prints nothing: the platform prints the
      `[WD_RESET]` / `[PANIC]` line itself (`log_boot_reset_reason`, called right
      after `boot_init`), and the product prints its own
      `Booting FW version <n>, xtal: 12MHz|16MHz` banner once `platform_init`
      returns.
   8. **Radio config and GATT identity** — `install_config(identity, mesh)`
      installs `RadioConfig { vendor_id }` from the identity, remembers the
      product's `FirmwareIdentity` and `MeshDefaults`, and seeds the pairing
      credentials and the platform-owned GATT identity buffers,
      so the first advertisement carries the vendor id and the first GATT read the
      configured names and version. There is no separate GATT profile
      initialisation call: the 28-handle profile is a compile-time `.rodata`
      constant. There are no callback seams to register: the last one
      (`light::set_status_update_hook`) was deleted in F-14 (#125).
6. **Product hardware init** — the product's own code, after the platform
   peripherals exist and before the radio starts. The lamp configures TMR1, both
   PWM channels, their pins and the flash-store restore (`light_hw_init()`); the
   fixture has no hardware to bring up.
7. **`runtime::start::<P>(&spawner, power, status)`** — the ordered platform
   steps, then the platform task set, then interrupts on:
   1. **RF driver init** — `rf_drv_init(true, FLASH_MAP.region(RegionKind::Mac).start)`:
      the second argument is the MAC region's start address, the calibration
      sector the driver reads its power table from.
      1. Read deep-sleep flag from analog register 0x3F, mask with 0x40.
      2. Load the `TBL_RF_INI` entries — all 61 on a 16 MHz part, the first 57 on a 12 MHz part (selected by `is_16mhz_xtal()`); each entry is an `(address, data, command)` tuple written to the appropriate register or analog address (command 0xC3 = digital register write, command 0xC8 = analog register write).
      3. Load the first 6 AGC table entries from `TBL_AGC` (7 defined; the loop takes 6) into `reg_rf_rx_gain_agc` (0x480, indexed).
      4. Read power calibration bytes from flash in the `Mac` region (`FLASH_MAP.region(RegionKind::Mac).start`) at `+ 0x11` and `+ 0x12`. If valid (≠ 0xFF):
         - Set `RF_TP_BASE` from byte at offset 0x11.
         - Calculate `RF_TP_GAIN = ((RF_TP_BASE − 0x19) << 8) / 80` if base > 0x19, else 0.
         - Secondary calibration at offset 0x12 may override gain calculation.
   2. **OTA staging check** — `ota::check_ota_area_startup()` runs the boot rule in §15.7.
   3. **Pairing and transmit power** — `rf_link_slave_pairing_enable(true)`, then
      `rf_set_power_level_index(power as u32)` from the product's `RfPower`.
   4. **Mesh re-pair state** — `mesh::repair::mesh_pair_init()`.
   5. **Identity and address table** — `retrieve_dev_grp_address()` (loads or
      generates the MAC in the `Mac` region, then scans the device/group address
      log), `mesh::node::init_table()` and `publish_device_ident()` (MAC + build
      version into the SRAM identity record at `0x808004`; the radio no longer
      writes it).
   6. **Radio link start** — `rf_link_slave_init::<PlatformRadio<P>>(40_000)`:
      1. Call `blc_ll_init_basic_mcu()`:
         - `reg_rf_sys_timer_config` (0xF0A) = 700.
         - DMA2 address → `LIGHT_RX_BUFF[0]`, DMA2 control = 0x104.
         - `reg_dma_chn_irq_msk` = 0.
         - Enable `ZB_RT_EN` in `reg_irq_mask`.
         - Enable system tick mode bit 1 in `reg_system_tick_mode`.
         - `reg_rf_irq_mask` = 0, then `reg_rf_irq_status` = 0xFFFE, then `reg_rf_irq_mask` = `IRQ_RX | IRQ_TX`.
         - Set system tick IRQ with bit 31 set.
         - `reg_rf_timing_config` (0xF2C) = 0xC00.
      2. Set `CURRENT_RF_STATE = Advertising`.
      3. Set `BLE_PERIPHERAL_LINK_STATE = Disconnected`.
      4. Set `MESH_LISTEN_INTERVAL_US = interval × CLOCK_SYS_CLOCK_1US`.
      5. Schedule the first system tick IRQ at `now + 100 ms`
         (`SLAVE_CONNECTED_TICK`), then write `0x68` to
         `reg_rf_tx_wail_settle_time_lo` (0xF04).
      6. Take the platform's link snapshot (`RadioCoexistence::link_mac()`):
         MAC into `PKT_ADV.adv_a`, primary advertisement data via
         `rf_link_slave_set_adv()`, credentials via `reload_security()`, mesh
         access code via `rf_set_ble_access_code()`. The RF IRQ answers a scan
         request by fetching the scan-response wire struct directly through
         `RadioCoexistence::scan_response()`; no buffer is serialised and
         re-parsed. The radio never reads or writes the address flash log.
      7. Enable advertising: `BLE_PERIPHERAL_ADVERTISING_ENABLED = true`.
   7. **Factory-reset boot sequence** — `factory_reset::handle_boot_sequence::<P>()`.
      A boot that completes a five-cycle factory reset reboots inside `start`.
   8. **Advertisement** — `advertising::publish()`, now that the MAC and the
      identity are loaded.
   9. **Initial status** — `mesh::node::update_local_status(status)` publishes the
      product's two status bytes into the node table.
   10. **Security** — `set_security_enabled(true)`.
   11. **Breadcrumb** — `record_breadcrumb(CRUMB_INIT_DONE)`.
   12. **Platform task set** — `spawn_platform_tasks::<P>(spawner)` starts
       `mesh_tx`, `mesh_rx`, `uart_rx`, `uart_tx`, then the one-shot
       `panic_check`. The two UART tasks are the platform's `uart::runtime` loops
       (`define_platform_tasks!` wrappers); `uart_tx` parks on
       `UART_STARTED_SIGNAL` until the first valid host frame arrives, so a
       headless light never retries DMA TX for the boot banners.
   13. **Enable interrupts and report** — `enable_and_report()`: `irq_enable()`
       (write 1 to `reg_irq_en`, 0x643), `record_breadcrumb(CRUMB_MAIN_LOOP)` and
       one `LGT_POWER_ON` broadcast to address 0xFFFF.
8. **Product loop** — after `start` returns, the product runs its own boot work
   (the lamp prints `MAC Address:` and spawns `light_manager`) and then loops: it
   awaits `Timer::after(LOOP_INTERVAL_US)`, calls
   `runtime::main_loop_iteration::<P>()` (heartbeat, watchdog clear, drop report,
   UART error clear, the factory-reset timing window, `mesh_pair_proc_effect` and
   `rf_link_slave_proc`) and then does its own work (lamp: flash-store save and
   `led_indicate_step`; fixture: `report_if_due()`). Each product owns its
   cadence; 10 ms is the deployed one. `HEARTBEAT` is the `AtomicU32` in
   `tlsr8266_platform::runtime`.
9. **Idle stall** — when no task is runnable, `Executor::run` writes
   `reg_pwdn_ctrl` (0x6F) = `0x80` (`FldPwdnCtrl::Sleep`) with the wakeup mask
   set to `reg_irq_mask & 0x00FF_FFFF`. The core sleeps until an enabled
   interrupt fires; in the idle case that is the TMR0 alarm the embassy time
   driver arms for the next deadline (capped at 1 s). `EXECUTOR_POLLS` counts
   loop iterations, `EXECUTOR_STALLS` counts parks, and
   `EXECUTOR_LOST_WAKES` counts parks that returned with no enabled source
   latched (see [swire.md](swire.md)).

### 3.2 RF Init Table (TBL_RF_INI) — Full Contents

Command byte: `0xC3` = digital register write, `0xC8` = analog register write.

| # | Address | Data | Cmd | Notes |
|---|---------|------|-----|-------|
| 0 | 0x5B4 | 0x02 | 0xC3 | GPIO config func4 |
| 1 | 0x474 | 0x08 | 0xC3 | RF modem |
| 2 | 0x85 | 0x00 | 0xC8 | Analog |
| 3 | 0x80 | 0x61 | 0xC8 | Analog |
| 4 | 0x06 | 0x00 | 0xC8 | SAR ADC off |
| 5 | 0x8F | 0x30 | 0xC8 | Analog |
| 6 | 0x81 | 0xD8 | 0xC8 | Analog |
| 7 | 0x8F | 0x38 | 0xC8 | Analog |
| 8 | 0x8B | 0xE3 | 0xC8 | Analog |
| 9 | 0x8E | 0x6B | 0xC8 | Analog |
| 10 | 0x8D | 0x67 | 0xC8 | Analog — RF output power |
| 11 | 0x402 | 0x26 | 0xC3 | RF modem |
| 12 | 0x9E | 0xAD | 0xC8 | Analog |
| 13 | 0xA0 | 0x28 | 0xC8 | Analog |
| 14 | 0xA2 | 0x2C | 0xC8 | PA gain control |
| 15 | 0xA3 | 0x10 | 0xC8 | Analog |
| 16 | 0xAC | 0xA7 | 0xC8 | Analog |
| 17 | 0xAA | 0x2E | 0xC8 | Analog |
| 18 | 0x439 | 0x72 | 0xC3 | RSSI offset |
| 19 | 0x400 | 0x0B | 0xC3 | TX mode 1 |
| 20 | 0x42B | 0xF3 | 0xC3 | RX pilot |
| 21 | 0x43B | 0xFC | 0xC3 | RX header |
| 22 | 0x74F | 0x01 | 0xC3 | System tick ctrl (START) |
| 23 | 0xF04 | 0x50 | 0xC3 | TX settle time |
| 24 | 0xF06 | 0x00 | 0xC3 | RF control |
| 25 | 0xF0C | 0x50 | 0xC3 | RF control |
| 26 | 0xF10 | 0x00 | 0xC3 | RF control |
| 27 | 0x400 | 0x0F | 0xC3 | TX mode 1 (update) |
| 28 | 0x42B | 0xF1 | 0xC3 | RX pilot (update) |
| 29 | 0x420 | 0x20 | 0xC3 | RX sense threshold |
| 30 | 0x421 | 0x04 | 0xC3 | RF modem |
| 31 | 0x422 | 0x00 | 0xC3 | RX sense threshold |
| 32 | 0x424 | 0x12 | 0xC3 | RF modem |
| 33 | 0x464 | 0x07 | 0xC3 | RF modem |
| 34 | 0x4CD | 0x04 | 0xC3 | RX DC I/Q |
| 35 | 0x9E | 0x56 | 0xC8 | Analog |
| 36 | 0xA3 | 0xF0 | 0xC8 | Analog |
| 37 | 0xAA | 0x26 | 0xC8 | Analog |
| 38 | 0x404 | 0xF5 | 0xC3 | RF modem |
| 39 | 0x408 | 0x8E | 0xC3 | Access code byte 0 |
| 40 | 0x409 | 0x89 | 0xC3 | Access code byte 1 |
| 41 | 0x40A | 0xBE | 0xC3 | Access code byte 2 |
| 42 | 0x40B | 0xD6 | 0xC3 | Access code byte 3 |
| 43 | 0x401 | 0x08 | 0xC3 | RF modem |
| 44 | 0x430 | 0x12 | 0xC3 | RF modem |
| 45 | 0x43D | 0x71 | 0xC3 | RX peak detect |
| 46 | 0x402 | 0x24 | 0xC3 | RF modem |
| 47 | 0xF04 | 0x68 | 0xC3 | TX settle time (final) |
| 48 | 0x42C | 0x30 | 0xC3 | RX channel DC |
| 49 | 0x4CA | 0x88 | 0xC3 | RX DC |
| 50 | 0x4CB | 0x04 | 0xC3 | RX DC I |
| 51 | 0x42D | 0x33 | 0xC3 | RF modem |
| 52 | 0x433 | 0x00 | 0xC3 | RF modem |
| 53 | 0x434 | 0x01 | 0xC3 | RX peak envelope |
| 54 | 0x43A | 0x77 | 0xC3 | RF modem |
| 55 | 0x43E | 0xC9 | 0xC3 | RF modem |
| 56 | 0x4CD | 0x06 | 0xC3 | RX DC I/Q |
| 57 | 0x4EB | 0x60 | 0xC3 | PLL ctrl A — 16 MHz part only (runtime-selected) |
| 58 | 0x99 | 0x31 | 0xC8 | Gauss filter select (16 MHz) |
| 59 | 0x82 | 0x34 | 0xC8 | RX ADC clock enable |
| 60 | 0x9E | 0x41 | 0xC8 | DC_MOD 500K |

Entries 57–60 are the 16 MHz tail of the table. `rf_drv_init()` loads all 61 entries when boot-time detection found a 16 MHz crystal and the first 57 (indices 0–56) on a 12 MHz part, so one image serves both boards.

### 3.3 AGC Table (TBL_AGC)

Written to `reg_rf_rx_gain_agc` (base 0x480), 4 bytes per entry at indices 0–6:

| Index | Offset | Value |
|-------|--------|-------|
| 0 | 0x480 | 0x30333231 |
| 1 | 0x484 | 0x182C3C38 |
| 2 | 0x488 | 0x000C0C1C |
| 3 | 0x48C | 0x00000000 |
| 4 | 0x490 | 0x1B150F0A |
| 5 | 0x494 | 0x322E2721 |
| 6 | 0x498 | 0x00003E38 |


## 4. RF Subsystem

### 4.1 Architecture

The TLSR8266 integrates a 2.4 GHz GFSK transceiver operating at 1 Mbps (BLE). Key parameters:

| Parameter | Value |
|-----------|-------|
| Modulation | GFSK, BT=0.5, 1 Mbps |
| Frequency range | 2402–2480 MHz |
| Channel spacing | 2 MHz |
| TX power | −37 dBm to +8 dBm (12 levels) |
| Access code width | 32 bits |
| CRC | 24-bit |

### 4.2 Channel Plan

BLE uses 40 channels. Three advertising channels and 37 data channels:

**Advertising channels:**

| BLE Channel | Frequency (MHz) | Gain Value | PLL Integral |
|-------------|-----------------|------------|--------------|
| 37 | 2402 | 0x02 | 2402 |
| 38 | 2426 | 0x1A | 2426 |
| 39 | 2480 | 0x50 | 2480 |

**Data channels (0–36):**

Channels 0–10 (low band): `gain = (ch + 2) × 2`, `freq = gain + 2400`  
Channels 11–36 (high band): `gain = (ch + 3) × 2`, `freq = gain + 2400`

Example data channel frequencies: Ch 0 = 2404 MHz, Ch 10 = 2424 MHz, Ch 11 = 2428 MHz, Ch 36 = 2478 MHz.

### 4.3 Channel Setting Procedure (`rf_set_ble_channel`)

1. Write channel number to `reg_rf_channel` (0x40D).
2. Power off SAR ADC: `analog_write(0x06, 0)`.
3. Enable LDO + baseband PLL: write `0x29` to `reg_rf_mode` (0xF16).
4. Disable receiver: write `0x00` to `reg_rf_rx_mode` (0x428).
5. Reset state machine: write `0x45` (TRX_OFF) to `reg_rf_txrx_state` (0xF02).
6. Set frequency: write PLL integral value to `reg_pll_rx_fine_div_tune` (0x4D6).
7. Set per-channel TX power: `analog_write(0x93, power_value)` where `power_value = RF_TP_BASE − ((gain × RF_TP_GAIN + 0x80) >> 8)`.

### 4.4 Power Calibration

Calibration values are stored in flash in the `Mac` region (`FLASH_MAP.region(RegionKind::Mac).start`):

- **Offset 0x11** — `RF_TP_BASE`: base power value (0x00–0xFF, 0xFF = uncalibrated).
- **Offset 0x12** — secondary calibration reference.

`RF_TP_GAIN` is a per-channel correction factor: `((RF_TP_BASE − 0x19) << 8) / 80` if base > 0x19, else 0.

### 4.5 TX Power Table (TBL_RF_POWER)

12 power levels, each defined by 4 analog register values:

| Index | Power | Reg 0xA2 (a) | Reg 0x04 (b) | Reg 0xA7 (c) | Reg 0x8D (d) |
|-------|-------|-------------|-------------|-------------|-------------|
| 0 | +8 dBm | 0x25 | 0x7C | 0x67 | 0x67 |
| 1 | +4 dBm | 0x0A | 0x7C | 0x67 | 0x67 |
| 2 | 0 dBm | 0x06 | 0x74 | 0x43 | 0x61 |
| 3 | −4 dBm | 0x06 | 0x64 | 0xC2 | 0x61 |
| 4 | −10 dBm | 0x06 | 0x64 | 0xC1 | 0x61 |
| 5 | −14 dBm | 0x05 | 0x7C | 0x67 | 0x67 |
| 6 | −20 dBm | 0x03 | 0x7C | 0x67 | 0x67 |
| 7 | −24 dBm | 0x02 | 0x7C | 0x67 | 0x67 |
| 8 | −28 dBm | 0x01 | 0x7C | 0x67 | 0x67 |
| 9 | −30 dBm | 0x00 | 0x7C | 0x67 | 0x67 |
| 10 | −37 dBm (a) | 0x00 | 0x64 | 0x43 | 0x61 |
| 11 | −37 dBm (b) | 0x00 | 0x64 | 0xCB | 0x61 |

Setting power level: `rf_set_power_level_index(index)` writes these 4 values to the corresponding analog registers.

### 4.6 Access Code and CRC Configuration

| Function | Action |
|----------|--------|
| `rf_set_ble_access_code_adv()` | Write `0xD6BE898E` to `reg_rf_access_code` (standard BLE advertising) |
| `rf_set_ble_access_code(ac)` | Write `ac.swap_bytes()` to `reg_rf_access_code` |
| `rf_set_ble_crc_adv()` | Write `0x555555` to `reg_rf_crc` (standard BLE advertising CRC init) |
| `rf_set_ble_crc(crc)` | Write `crc[0] | (crc[1]<<8) | (crc[2]<<16)` to `reg_rf_crc` |

### 4.7 TX/RX Mode Control

| Function | Registers Written | Description |
|----------|-------------------|-------------|
| `rf_stop_trx()` | `reg_rf_txrx_state` = 0x80 | Immediate stop |
| `rf_set_rxmode()` | `reg_rf_rx_mode` = LPF \| EN; `reg_rf_txrx_state` = 0x45 \| BIT(5) | Enable receiver |
| `rf_set_tx_rx_off()` | `reg_rf_mode`=0x29; `reg_rf_rx_mode`=LPF; `reg_rf_txrx_state`=0x45 | Disable both |
| `rf_reset_sn()` | `reg_rf_sn`=0x3F then 0x00 | Reset packet sequence numbers |

### 4.8 Scheduled State Transitions

| Function | Mode Code | Description |
|----------|-----------|-------------|
| `rf_start_stx2rx(addr, tick)` | 0x87 | TX at tick, then auto-switch to RX |
| `rf_start_srx2tx(addr, tick)` | 0x85 | RX at tick, then auto-switch to TX |
| `rf_start_brx(addr, tick)` | 0x82 | Broadcast RX at tick |

**Exact register write sequence for `rf_start_srx2tx(addr, tick)`** (order is critical):

```c
void rf_start_srx2tx(uint32_t packet_addr, uint32_t tick) {
    REG32(0x800F18) = tick;                        // 1. reg_rf_sched_tick — set trigger time
    REG16(0x80050C) = (uint16_t)(packet_addr);     // 2. reg_dma3_addr (reg_dma_rf_tx_addr) — 16-bit addr offset from 0x800000
    REG8(0x800F16) = REG8(0x800F16) | 0x04;        // 3. reg_rf_mode — enable scheduled mode (bit 2)
    REG8(0x800F00) = 0x85;                         // 4. reg_rf_mode_control — issue SRX2TX command
}
```

The same pattern applies to `rf_start_stx2rx` (mode `0x87`) and `rf_start_brx` (mode `0x82`), each setting `reg_dma3_addr` to the TX packet address and `reg_dma2_addr` to the RX buffer address before issuing the command.



## 5. DMA Configuration

### 5.1 Channel Assignments

| DMA Channel | Register Base | Purpose |
|-------------|---------------|---------|
| 0 | 0x500 | Ethernet RX (unused in BLE) |
| 1 | 0x504 | Ethernet TX (unused in BLE) |
| **2** | **0x508** | **RF RX** — receives packets from radio |
| **3** | **0x50C** | **RF TX** — transmits packets to radio |
| 4 | 0x510 | UART TX |
| 5 | 0x514 | UART RX |

### 5.2 BLE RX DMA Configuration

During `blc_ll_init_basic_mcu()`:

1. `reg_dma2_addr` ← address of `LIGHT_RX_BUFF[LIGHT_RX_BUFFER_WRITE_POINTER]` (16-bit offset from `0x800000`).
2. `reg_dma2_ctrl` ← `0x0104` — field breakdown:

| Bits | Description |
|------|-------------|
| [7:0] | Buffer size in units of 16 bytes. `0x04` = 4 × 16 = **64 bytes** per RX buffer slot. |
| [8] | Write-to-memory enable: `1` = hardware writes received data into the buffer address. |
| [15:9] | Reserved. |

Each entry in `LIGHT_RX_BUFF` must be at least **64 bytes** in size.

3. `reg_dma_chn_irq_msk` ← `0x00`.

> **Note:** The RF DMA channels (2 = RX, 3 = TX) are **not** enabled via `reg_dma_chn_en` (0x520). The RF state machine commands (`reg_rf_mode_control`) activate DMA implicitly. `reg_dma_chn_en` is used only for UART DMA channels; **do not set bits 2 or 3**.

### 5.3 RX Buffer Ring Management

The RX subsystem uses a circular buffer array `LIGHT_RX_BUFF[0..LIGHT_RX_BUFF_COUNT]` (8 slots of 64 bytes):

- **`LIGHT_RX_BUFFER_WRITE_POINTER`** — the slot DMA2 points at: the slot the radio fills next.
- **`RX_PENDING_ATT`** — one bit per slot. A set bit means the slot holds an L2CAP PDU that the radio has acknowledged and the ATT server has not seen yet.
- On IRQ_RX (`handle_rf_packet_reception`, RAM code):
  1. If `reg_rf_rx_status == 0x0B`, acknowledge the interrupt and return. The write pointer does not move (see "Late entry" below).
  2. Save the write pointer as `rx_index`, advance it, point DMA2 at the new slot: `reg_dma2_addr = &LIGHT_RX_BUFF[WRITE_POINTER]`. Acknowledge the interrupt.
  3. If PDUs are held and the slot after the new one is held too, the ring is full: stop the transceiver (`close_window_if_ring_full`).
  4. Mark the slot processed (`LIGHT_RX_BUFF[rx_index].dma_len = 1`), validate the packet and do the link layer's own work: sequence check, timing adjustment, connection-parameter and channel-map updates, LL control PDUs.
  5. A new L2CAP PDU is not dispatched here. Its `RX_PENDING_ATT` bit is set and the packet stays in its slot.
- ATT dispatch (`dispatch_pending_att`): `handle_rf_irq` calls it on every interrupt that finds PDUs held. It does nothing while the link state is `Receiving`. Otherwise it runs the ATT server on the held slots, oldest first (ring order starting at the write pointer), and clears the bits.

**Why the ATT server never runs while the receive window is open.** In a connection event the radio runs in `BRX` mode: it receives a packet, and 150 µs after the packet ends it sends the reply on its own, with the acknowledgement in it. Software is not asked. DMA2 has one address register, and the radio writes every packet to the slot that register points at, so the ring is exactly **one packet ahead** of the RX handler: the handler for packet N points DMA2 at the slot for packet N+1. If the handler has not been entered again when packet N+2 starts, N+2 is written over N+1. The central saw N+1 acknowledged and never sends it again.

A central that has data queued sends back-to-back. BlueZ sends 27-byte writes 676 µs apart (296 µs of packet, 150 µs gap, 80 µs reply, 150 µs gap), and it sent four per connection event on the bench. The next packet's sync word therefore arrives about 420 µs after a packet ends, and the RX handler must have been entered within about **370 µs** of the end of every packet.

The ATT server runs platform and product code: pairing with its AES operations, the mesh command bridge, the OTA staging, product GATT callbacks. Run from the RX handler, as it was until issue 126, it made that handler 0.4–1.1 ms long in ordinary traffic, and any longer handler lost acknowledged packets in three ways at once:

| Loss | Mechanism |
|------|-----------|
| Overwrite | Packet N+1 is overwritten in its slot by N+2 while the handler for N is still running. |
| Ring out of step | The late entry found `reg_rf_rx_status == 0x0B` and returned, but had already advanced the write pointer without moving DMA2. The packet then arriving was written to the old slot and looked for in the next one, so it was lost as well, and slots holding old packets were later handed on out of order. |
| False duplicate | The sequence check (`LIGHT_CONN_SN_MASTER`) compares the 1-bit link-layer sequence number and the first payload byte with the last packet *processed*. After one lost packet the next one has the same sequence bit again and, for equal-length writes, the same first byte: it was dropped as a retransmission. |

Measured on the bench (BlueZ central, 48.75 ms interval, bursts of 400 write commands, a busy-wait added to the ATT handler; "lost" = acknowledged by the radio and never dispatched):

| Added handler time | Before (ATT server in the RX handler) | Now (held, dispatched after the window) |
|---|---|---|
| 0, 300 µs | 0 of 4 000 lost | 0 of 4 000 lost |
| 600 µs | 1 000 of 2 000 lost (50%) | 0 of 2 000 lost |
| 1 000 µs | 1 000 of 2 000 lost (50%) | 0 of 2 000 lost |
| 2 000 µs | 1 098 of 2 000 lost (55%) | 0 of 2 000 lost |
| 5 000 µs | 1 488 of 2 000 lost (74%) | 0 of 2 000 lost |

With the ATT server out of the way the RX handler takes at most 363 µs (measured maximum, instrumentation included; it was 1.06 ms without any added time before) and was never entered more than 140 µs after a packet ended.

**Late entry.** `reg_rf_rx_status == 0x0B` is the receiver's `ADJUST` state (§2.3): the next packet is already being written to the slot this entry was raised for, so nothing can be read from it. DMA2 still points at that slot, so the write pointer stays on it too, and the packet now arriving is read from there by the interrupt it raises. This path now needs interrupts to stay masked for more than ~370 µs while a central sends back-to-back; what is known to do that is listed under "Interrupt masking" below.

**Ring full.** Seven PDUs can be held. When the seventh is taken in, the slot DMA2 was just pointed at is the last free one, and the transceiver is stopped: nothing more is acknowledged in that connection event and the central retransmits from the next. A packet that was already in the air lands in the free slot.

**Window close.** The connected-state handler (§9.2) first calls `collect_connection_event`: it serves an RX interrupt that is still pending, stops the transceiver, and serves one more that completed in between. Before issue 126 such a packet stayed pending across that handler, was handled with the link state already `Connected`, and, outside a GATT OTA, was passed to the mesh path and dropped. If PDUs are held after the collection, the handler marks the window closed, re-arms its tick 100 µs ahead and returns; `handle_rf_irq` dispatches them on the way back in, and the handler then services the slot. The ATT server runs from `handle_rf_irq` and not from underneath the connected-state handler because its call chain is the deepest in the image: from there the worst-case interrupt stack is 1 436 B, from underneath the handler it would be 1 972 B against `IRQ_STK_SIZE` = 1 536 B.

Outside a connection event (link state not `Receiving`) nothing is being acknowledged, and a PDU that reaches the connection-data path is dispatched by the same interrupt, right after the RX handler.

**Interrupt masking.** The 370 µs limit also applies to every stretch of code that keeps interrupts masked while a receive window is open, whatever it is doing: a critical section in a task, or any other interrupt handler (there is no nesting). Measured on the bench, with what each one costs a burst and what is done about it:

| Code | Interrupts masked | Loss before | Now |
|---|---|---|---|
| 16-byte flash program (`flash_write_page`) | ~140 µs | none | nothing needed: inside the ring's one packet of slack |
| Start of a mesh transmission on one channel (`transmit_mesh_packet`: radio off, access code, channel change with two analog writes), from the mesh transmit task | up to 190 µs, four times per mesh frame | none lost: the masking is inside the budget. But the transmission takes the radio away from the connection event, and 7 of 3 200 writes were then delivered to the ATT server twice (§20.2) | waits until no window is open: BLE has priority over mesh transmit (§20.2) |
| Credential switch after a re-pair (`mesh::repair::save_and_apply`: access code write, then RX interrupt clear), from the main loop | a few µs each | not measured (once per re-pair); the clear can discard a packet that completed just before it and is acknowledged 150 µs later | each write closes the window first, in the same critical section (§25.4) |
| TMR0 service (Embassy timer queue, `service_tmr0`) | 160–270 µs | none | nothing needed; the longest handler that still runs inside a window |
| 4 KiB sector erase (`flash_erase_sector`) | 19–28 ms (bench part; datasheet maximum 300–400 ms) | 20 of 4 000 writes, with one erase about every 230 ms | `tlsr8266_platform::flash::erase_sector` closes the window first |
| Lamp transition step in the TMR1 handler (`LightProduct::on_irq`) | up to 0.68 ms at every step of a fade | most of the 38 of 800 below | skipped while a window is open |
| Lamp command applied in its task (first transition step under the `LIGHT_HW` guard) | up to 0.75 ms | the rest of the 38 of 800 below | waits until no window is open |

`tlsr8266_radio::receive_window_open()` (for products: `tlsr8266_platform::runtime::ble_receive_window_open()`) is the question such code asks. It is `true` while the link state is `Receiving`, and already during the last millisecond before the tick that opens a window, so that work started just before the window cannot delay its opening. The two ways to use it:

- **Close the window** when the work cannot wait: `tlsr8266_radio::close_receive_window()` in the same critical section as the work. The transceiver is stopped, nothing is acknowledged while interrupts are masked, and the central retransmits from the next connection event. A sector erase does this; every platform erase goes through the crate-private `tlsr8266_platform::flash::erase_sector` (products reach only their own bounds-checked sector, `flash::product_store::erase`; only the boot copier, which runs before the radio exists, calls the HAL primitive directly). The credential switch after a re-pair does it too, for its two radio register writes: they are short, but they act on the radio itself.
- **Stay out of the window** when the work can be a few milliseconds late. The lamp's TMR1 handler skips its step (the next TMR1 tick does it), and its command task sleeps until the window has closed. The mesh transmitter does the same before each channel of a frame. Both re-check every 5 ms, a fixed granularity whose behaviour at short connection intervals is unmeasured (§20.2). A wait must not poll with a fast timer: every expiry is a TMR0 interrupt, and it would land inside the window.

Measured with all of it in place: a burst of 800 writes while the UART host toggled the lamp four times a second (continuous fades, mesh status traffic, the debounced state save) lost 38 writes before issue 126, between 16 and 55 with only the ATT server moved out of the RX handler, and 0 of 3 200 (four bursts) with the two lamp changes; no critical section and no product interrupt handler longer than 300 µs then started inside a receive window (before: 7–18 and 477 per burst).

What remains is the hardware limit itself. New code that masks interrupts for more than about 300 µs, in a task or in an interrupt handler, must use one of the two ways above; a synthetic 1 ms mask in the main loop, which no shipped code path has, still loses between 0 and 50% of a burst depending on how the main loop lines up with the connection events. The radio cannot be made to stop acknowledging on its own. After such a loss the link layer's duplicate check (`LIGHT_CONN_SN_MASTER`, one sequence bit plus the first payload byte) also drops the following packet when it has the same first byte, because it then carries the same sequence bit as the last packet processed.

### 5.4 TX DMA

TX uses DMA channel 3. The transmit buffer address is set per-packet:

- `rf_start_stx2rx(addr, tick)` → writes `addr` to `reg_dma3_addr`.
- `rf_start_brx(addr, tick)` → writes empty packet addr to `reg_dma3_addr`.

**TX circular buffer management:**

The TX subsystem uses an 8-slot software-managed circular FIFO with hardware read/write pointers:

| Register | Offset | Description |
|----------|--------|-------------|
| `reg_dma_tx_rptr` | 0x52A | Hardware read pointer (hardware decrements as packets are consumed) |
| `reg_dma_tx_wptr` | 0x52B | Software write pointer (software increments when queuing a packet) |

```c
bool is_tx_fifo_ready() {
    uint8_t used = (REG8(0x80052B) - REG8(0x80052A)) & 7;
    return used < 3;  // Ready when fewer than 3 of 8 slots occupied
}

void enqueue_tx_packet(Packet *pkt) {
    if (!is_tx_fifo_ready()) return;
    uint8_t wptr = REG8(0x80052B);
    // Copy pkt to BLE_TX_BUFF[wptr & (TX_FIFO_DEPTH - 1)]
    REG8(0x80052B) = wptr + 1;  // Advance write pointer
}
```

On disconnect, `reg_dma_tx_rptr` is reset to `0x10` (and `reg_dma_tx_wptr` synchronised) to drain any pending packets.

---


## 6. Interrupt System

### 6.1 Interrupt Sources

The init mask enables only the RF real-time source:

| Source | Mask Bit | Purpose |
|--------|----------|---------|
| ZB/BLE RT | `ZB_RT_EN` (bit 13) | RF packet TX/RX and state machine |

Timer 1 is a product peripheral, not part of the boot mask: a product that claims
it (`PeripheralClaim { id: PeripheralId::Tmr1 }`) unmasks it in its own hardware
init. The lamp does, for transition stepping; the fixture claims the timer but
never unmasks it.

Additional sources enabled at runtime:

| Source | Mask Bit | Purpose |
|--------|----------|---------|
| System Timer | `SYSTEM_TIMER` (bit 20) | BLE state machine tick (enabled during `blc_ll_init_basic_mcu`) |
| Timer 0 | `TMR0_EN` (bit 0) | 64-bit clock overflow + OTA timeout |
| Timer 1 | `TMR1_EN` (bit 1) | product-owned stepping, unmasked by the product (the lamp's transition engine) |

The GPIO pin interrupt (`GPIO_EN`, bit 18) is the only other product-available
source. The platform never unmasks it: a product that claims a pin arms that pin
(`gpio_set_interrupt_en`) and `irq_enable_gpio()` itself.

### 6.2 Global Interrupt Control

| Operation | Code |
|-----------|------|
| Enable | `write_reg_irq_en(1)` — returns previous state |
| Disable | `write_reg_irq_en(0)` — returns previous state |
| Restore | `write_reg_irq_en(saved_state)` |

### 6.3 TC32 Interrupt Vector and ISR Calling Convention

The TC32 core uses a fixed interrupt vector table in flash, defined in the HAL's `rt` module (`rust/crates/tlsr8266-hal/src/rt/mod.rs`) with `global_asm!`:

```asm
.org 0x0   b   __reset          ; Reset vector at flash offset 0x0
.org 0x10  b   __irq            ; IRQ vector at flash offset 0x10
```

The `__irq` thunk saves all registers, calls `irq_handler`, then restores them:

```asm
__irq:
    push    {lr}            ; save LR
    push    {r0-r7}         ; save low registers
    .short  0x6bd8          ; mrss r0: read saved status into r0
    mov     r1, r8          ; move high registers to r1-r5
    mov     r2, r9
    mov     r3, r10
    mov     r4, r11
    mov     r5, r12
    push    {r0-r5}         ; save status + r8-r12
    bl      irq_handler     ; call Rust handler
    pop     {r0-r5}         ; restore status + r8-r12
    mov     r8,  r1
    mov     r9,  r2
    mov     r10, r3
    mov     r11, r4
    mov     r12, r5
    .short  0x6bd0          ; mssr r0: write saved status
    pop     {r0-r7}         ; restore low registers
    .short  0x6900          ; reti {pc}: return from IRQ
```

The mnemonics are standard ARM Thumb-1; the three `.short` words are the
TC32-only status/IRQ instructions (see `llvm/docs/TC32InstructionSet.md` in the
LLVM fork).

**Implications for a C/Rust firmware implementation:**

- `irq_handler` must be a plain C function with external linkage and the symbol name `irq_handler` (no name-mangling). Do **not** mark it with any ISR attribute — all register save/restore is performed by `__irq`.
- The C function sees a normal calling environment on entry.
- The function **must reside in RAM** (`.ram_code` section) because the flash instruction cache may be disabled during RF operations.
- The startup code allocates a dedicated IRQ stack sized to the exact rounded worst case across the gated images: **0x600 bytes (1536 B)** (`IRQ_STK_SIZE`), and sets `r13` to the top-of-stack in IRQ mode (`mode = 0x12`). No stack setup is required in `irq_handler` itself. `make stack-check` fails if the measured IRQ maximum exceeds `IRQ_STK_SIZE`; `make stack-size-check` fails unless the constant equals `round_up(max IRQ max, 0x100)`.
- `irq_handler` is not hand-written: `tlsr8266_platform::entry!` emits it, with `#[no_mangle]` and `#[link_section = ".ram_code"]`, for the product type it is given (`rust/crates/tlsr8266-platform/src/entry.rs`).

### 6.4 IRQ Dispatch Flow (`irq_handler`)

`irq_handler()` is placed in `.ram_code`. `irq_handler`, the exported fan-out
`tlsr8266_handle_system_interrupts` and the short out-of-line
`handle_system_timer_irq` shim are all generated by
`tlsr8266_platform::entry!` (`rust/crates/tlsr8266-platform/src/entry.rs`); no
product has an `irq.rs`. `irq_handler` brackets the dispatch with the platform's
`isr_timing_start`/`isr_timing_end` (a no-op unless the platform's `rtt` feature
is on), delegates the RF path to `tlsr8266_radio::irq::handle_rf_irq`, and calls
the fan-out. The fan-out reads the pending sources and calls the owner of each:
the BLE system-timer path goes to `tlsr8266_radio::irq::handle_ble_system_timer_irq`
through the out-of-line shim, TMR0's time base and OTA supervision to
`tlsr8266_platform::runtime::service_tmr0`, the product-owned sources to
`tlsr8266_platform::runtime::service_product_irq`, and the UART path to
`tlsr8266_platform::uart::take_rx_and_ack_tx_irq`.

Execution sequence:

```
irq_handler()                                   ; .ram_code, entry!-generated
├── Read reg_rf_irq_status (0xF20)
├── If IRQ_TX set:
│   └── handle_rf_transmission_complete()
│       └── Write 0x0002 to reg_rf_irq_status (clear TX bit 1)
├── If IRQ_RX set:
│   └── handle_rf_packet_reception()
│       ├── Check reg_rf_rx_status (0x443) — if 0x0B acknowledge and return, write pointer unchanged (§5.3)
│       ├── Advance RX ring buffer write pointer
│       ├── Update DMA2 address to next buffer slot
│       ├── Write 0x0001 to reg_rf_irq_status (clear RX bit 0)
│       ├── If PDUs are held and the ring is full: stop the transceiver
│       ├── Validate packet:
│       │   ├── dma_len > 0x0E
│       │   ├── dma_len == (rf_len & 0x3F) + 0x11  (length consistency)
│       │   └── *(pkt_base + dma_len + 3) & 0x51 == 0x40  (hardware status footer)
│       ├── Timestamp duplicate check
│       └── Dispatch based on BLE_PERIPHERAL_LINK_STATE:
│           ├── Advertising: handle scan req (cmd=3) or connect req (cmd=5)
│           ├── Mesh: handle_mesh_packet (decrypt, deduplicate, forward)
│           └── Connected/Receiving: handle_ble_connection_data (SN check, timing adjust,
│               LL control); an L2CAP PDU is held in its slot (RX_PENDING_ATT), not dispatched
├── If RX_PENDING_ATT != 0:
│   └── dispatch_pending_att()                   ; nothing while the link state is Receiving
│       └── ATT server (C::handle_att) on each held slot, oldest first; responses queued
└── tlsr8266_handle_system_interrupts()          ; entry!-generated fan-out
    ├── SYSTEM_TIMER IRQ (reg_irq_src bit 20):
    │   ├── Clear: write 0x00100000 to reg_irq_src (0x648)
    │   ├── handle_system_timer_irq() → handle_ble_system_timer_irq::<PlatformRadio<P>>()
    │   └── Dispatch based on CURRENT_RF_STATE:
    │       ├── Advertising → handle_ble_advertisement_state()
    │       ├── Connected → handle_ble_connected_state()   ; closes the receive window first (§5.3, §9.2)
    │       ├── Receiving → configure_ble_receive_state()
    │       ├── MeshListening → handle_mesh_listening_state()
    │       └── Idle → (no action)
    ├── Timer 0 IRQ (reg_tmr_sta bit 0):
    │   └── service_tmr0::<P>() (#[inline(always)])
    │       ├── Clear: write 0x01 to reg_tmr_sta (0x623)
    │       ├── Deliver expired embassy timers and re-arm TMR0
    │       └── Mesh OTA supervision countdown (ota::on_1s_tick)
    ├── Product sources — IrqSources::product(), TMR1 and GPIO only:
    │   ├── TMR1 pending: tmr1_ack_irq() (write 0x02 to reg_tmr_sta, 0x623)
    │   ├── GPIO pending: irq_ack_gpio() (write BIT(18) to reg_irq_src)
    │   └── Product::on_irq(ProductIrqSources) once, with the acknowledged set
    │       (lamp: light::transition_step() when TMR1 fired)
    └── UART IRQ:
        └── Call tlsr8266_platform::uart::take_rx_and_ack_tx_irq()
            (frame queued for uart_rx; CRC, bridge start and
             status-report enabling run in that task)
```

**Surviving-symbol rule.** The stack gate builds its call graph from ELF symbols
only, so the dispatch layer must expose exactly three symbols: `irq_handler`,
`tlsr8266_handle_system_interrupts` (in `OPT_PRESERVE_ROOTS` and the stack gate's
strict indirect allowlist) and the `handle_system_timer_irq` shim, with the edge
`tlsr8266_handle_system_interrupts → handle_system_timer_irq`. `service_tmr0` and
`service_product_irq` are `#[inline(always)]` so that edge does not exist, and a
stack-gate tripwire fails the build if any symbol whose demangled name starts with
`tlsr8266_platform::runtime::service_` survives into the image.

**Interrupt clear values (write-1-to-clear):**

| IRQ | Register | Address | Value to Write |
|-----|----------|---------|----------------|
| SYSTEM_TIMER | `reg_irq_src` | 0x648 | `0x00100000` (bit 20) |
| Timer 0 | `reg_tmr_sta` | 0x623 | `0x01` (bit 0) |
| Timer 1 | `reg_tmr_sta` | 0x623 | `0x02` (bit 1) |
| RF RX | `reg_rf_irq_status` | 0xF20 | `0x0001` (bit 0) |
| RF TX | `reg_rf_irq_status` | 0xF20 | `0x0002` (bit 1) |

**Packet hardware status footer:**

The RF hardware appends a status byte immediately after the received packet payload in the DMA buffer. Its location and interpretation:

```c
// Location: packet_buffer_base + dma_len + 3
uint8_t status = *((uint8_t *)(packet_addr + dma_len + 3));

// Validity check:
// bit 6 set  → valid packet received
// bit 4 clear → no packet-type error
// bit 0 clear → no CRC error
if ((status & 0x51) != 0x40) { discard_packet(); }
```

The two-stage packet validation is:
1. `reg_rf_rx_status` (register 0x443) — check for `0x0B` before looking at the DMA buffer. `0x0B` is the `ADJUST` state (§2.3): the receiver is already taking in the next packet, so the handler was entered late and the buffer is being overwritten (§5.3, "Late entry").
2. DMA buffer status footer — check `(status & 0x51) == 0x40` after reading the packet.


## 7. BLE Link Layer State Engine

The firmware maintains two parallel state variables that together govern RF behaviour:

| Variable | Type | Purpose |
|----------|------|---------|
| `CURRENT_RF_STATE` | `RfOperationState` | Drives the system-timer IRQ dispatch (§6.4) |
| `BLE_PERIPHERAL_LINK_STATE` | `BlePeripheralLinkState` | Drives packet-reception dispatch (§6.4) |

Both are updated together on state transitions and must remain consistent.

### 7.1 `BlePeripheralLinkState` — Peripheral Link State

Controls packet reception handling. Has explicit discriminant values:

| State | Discriminant | Description |
|-------|-------------|-------------|
| `Disconnected` | 0 | No active BLE link; idle |
| `Advertising` | 1 | Broadcasting ADV_IND; accepting SCAN_REQ and CONNECT_IND |
| `Mesh` | 4 | Listening on mesh channel (access code = `PAIR_AC`) |
| `Connected` | 5 | Active BLE connection; connection data packets expected |
| `Receiving` | 7 | Awaiting next connection event packet from master |

### 7.2 `RfOperationState` — RF Operation State

Controls system-timer IRQ dispatch. Compiler-assigned sequential discriminants (0–4):

| State | Value | Description |
|-------|-------|-------------|
| `Idle` | 0 | No RF operation scheduled |
| `Advertising` | 1 | Transmit ADV_IND, cycle channels 37/38/39 |
| `Connected` | 2 | Bridge BLE↔mesh; run connection event |
| `Receiving` | 3 | Configure RX window for next connection event |
| `MeshListening` | 4 | Listen on mesh channel; periodically advertise |

### 7.3 State Transition Diagram

```
                  ┌──────────────────────────────────────────┐
                  │              Power-on / Reset             │
                  └───────────────────┬──────────────────────┘
                                      ▼
                               ┌──────────────┐
                          ┌───►│ MeshListening │◄──────────────────────┐
                          │    └──────┬───────┘                        │
                          │           │ every 4th listen cycle          │
                          │           │ (ADV_INTERVAL2LISTEN = 4)       │
                          │           ▼                                 │
                          │    ┌──────────────┐                        │
                          │    │  Advertising  │                        │
                          │    └──────┬────────┘                       │
                          │           │ CONNECT_IND received            │
                          │           ▼                                 │
                          │    ┌──────────────┐   disconnect/timeout    │
                          └────│   Connected   │────────────────────────┘
                               └──────────────┘
                                       ↕  (Receiving ↔ Connected loop
                                          within a connection)
```

### 7.4 Timing Parameters

| Parameter | Symbol | Default Value | Units |
|-----------|--------|---------------|-------|
| Advertisement interval per channel | — | 1,200 µs (0x4B0 ticks) | µs |
| Mesh listen interval | `MESH_LISTEN_INTERVAL_US` | Configurable (set at init) | sys ticks |
| Min RX window | — | 3,800 µs (0xED8 ticks) | µs |
| Connection interval | `SLAVE_LINK_INTERVAL` | From CONNECT_IND (× 1250 × 32 ticks) | sys ticks |
| Supervision timeout | `BLE_PERIPHERAL_CONNECTION_TIMEOUT_US` | From CONNECT_IND (× 10,000 µs) | µs |
| BLE login window | `AUTH_WINDOW_S` | 60 (platform policy) | s |
| Scan response delay | `BLE_SCAN_RESPONSE_INTERVAL_US` | 0x92 or 0x93 (set from the post-PLL system clock) | µs |
| Timing adjust window | — | 700–1100 µs (normal), ±200 µs correction | µs |
| OTA RX timeout | — | 10,000 µs (10 ms) | µs |

### 7.5 Main Loop Structure

The main loop runs outside interrupt context:

```
loop {
    wd_clear()                // Clear watchdog
    rf_link_slave_proc()      // Process mesh pairing + connection parameter updates
    main_loop()               // Application processing (async)
}
```

`rf_link_slave_proc()` calls:
1. `C::service_pairing()` — the typed coexistence call that runs the mesh re-pair state machine (`tlsr8266-platform` `mesh::repair::mesh_pair_proc`); it replaced the `on_mesh_pair_proc` hook.
2. `update_connect_para()` — delayed connection parameter update after service discovery.

---

## 8. Advertising

### 8.1 PDU Type

The device uses `ADV_IND` (connectable undirected advertising, type 0x00) with scan response support.

### 8.2 Advertising Data Construction

**Advertisement packet layout:**

| Field | Bytes | Value |
|-------|-------|-------|
| `dma_len` | 4 | `data_len + 8` |
| `_type` | 1 | 0x00 (ADV_IND) |
| `rf_len` | 1 | `data_len + 6` (max 0x25 = 37) |
| `adv_a[0..6]` | 6 | Device MAC address |
| `data[0..N]` | ≤31 | AD structures |

**AD structures included:**

| Type | Value | Description |
|------|-------|-------------|
| 0x01 | Flags | `0x05` (LE General Discoverable, BR/EDR not supported) |
| 0x09 | Complete Local Name | Mesh network name (pairing republishes it) |
| 0xFF | Manufacturer Specific | The 8-byte `AdvPrivate` payload below |
| UUID | (inserted at offset 3) | Service UUID |

`MAX_ADV_DATA_LEN = 0x25 (37)` = maximum rf_len.

**The platform builds both payloads.** `tlsr8266_platform::advertising` composes
the primary advertisement's manufacturer block and the scan-response block from
the installed `FirmwareIdentity`, `addressing::mac_id()` and
`addressing::device_address()`; no product or radio code composes these bytes.
`advertising::publish()` installs the 8 manufacturer bytes, and `pair_update_key`
republishes the name together with those same bytes, so a pairing name change
cannot drop the identity payload. `PlatformRadio::link_mac` and
`PlatformRadio::scan_response` hand the radio the MAC and the scan-response
struct.

**Manufacturer data (`AdvPrivate`, 8 bytes, AD type 0xFF):**

| Offset | Size | Field | Value |
|--------|------|-------|-------|
| 0 | 2 | `manufacture_id` | `identity.vendor_id` (LE) |
| 2 | 2 | `mesh_product_uuid` | `identity.vendor_id` (LE) |
| 4 | 4 | `mac_address` | `mac[0..4]` (LE) |

**Scan response payload (`AdvRspPrivate`, 29 bytes, after the `0xFF1E` handle):**

| Offset | Size | Field | Value |
|--------|------|-------|-------|
| 0 | 2 | `manufacture_id` | `identity.vendor_id` (LE) |
| 2 | 2 | `mesh_product_uuid` | `identity.vendor_id` (LE) |
| 4 | 4 | `mac_address` | `mac[0..4]` (LE) |
| 8 | 2 | `product_uuid` | `identity.product_id` (LE) |
| 10 | 1 | `status` | `0x01` |
| 11 | 2 | `device_address` | live `addressing::device_address()` (LE) |
| 13 | 16 | `rsv` | `00 01 02 … 0f` |

The lamp's `product_id` is `0x0002`, so its advertisement and scan-response bytes
are unchanged. The fixture sets its own vendor id `0x02A5` and `product_id
0x0001`, so it advertises its own MAC prefix, `product_uuid 0x0001` and the
`00..0f` reserved block instead of the MAC `0` and `0x1234` the radio statics
used to serve.

### 8.3 Channel Sequence

Advertising cycles through three channels in order:

1. Channel 37 (2402 MHz)
2. Channel 38 (2426 MHz)
3. Channel 39 (2480 MHz)

A static counter `ST_PNO` tracks position (0, 1, 2). After all three:
- `ST_PNO` resets to 0.
- `BLE_ADVERTISING_ENABLED = false`.
- State transitions to `MeshListening`.

### 8.4 Advertisement Timing

Each channel advertisement is scheduled 1,200 µs apart:

```
write_reg_system_tick_irq(CLOCK_SYS_CLOCK_1US × 0x4B0 + current_tick)  // 1200 µs
```

After the third channel, a short delay transitions to mesh listening:
- With online status pending: 100 µs delay.
- Without online status: 500 µs delay.

### 8.5 ADV_IND → SCAN_REQ → SCAN_RSP Flow

1. Device transmits `ADV_IND` via `rf_start_stx2rx(PKT_ADV, tick + 10µs)`.
2. Hardware auto-switches to RX after TX completes.
3. If `SCAN_REQ` received (cmd=3):
   - Validate MAC matches `MAC_ID[0..4]`.
   - Stop radio.
   - Build scan response packet:
     - `dma_len` = 0x27, `_type` = 0x04, `rf_len` = 0x25.
     - `adv_a` = MAC address.
     - `handle` = 0xFF1E (mesh handle).
     - `device_address` = current `DEVICE_ADDRESS`.
     - Append the platform's 29-byte `AdvRspPrivate` block (§8.2).
   - Schedule TX: write `reg_rf_sched_tick = rx_time + BLE_SCAN_RESPONSE_INTERVAL_US × 32`.
   - Set `reg_rf_mode_control = 0x85` (SRX2TX mode).
   - Point DMA3 to response packet.

### 8.6 CONNECT_IND Processing

If `CONNECT_IND` received (cmd=5):
- Validate MAC matches.
- Delegate to `rf_link_slave_connect()` (see §9).

---

## 9. Connection Management

### 9.1 CONNECT_IND Processing (`rf_link_slave_connect`)

**Pre-validation:**
1. `BLE_PERIPHERAL_CONNECTION_ENABLED` must be true.
2. Advertiser address in packet must match `MAC_ID`.
3. Connection parameters must pass `check_par_con()`:
   - `6 ≤ interval ≤ 3200` (7.5 ms to 4 s).
   - `0 < wsize ≤ interval`.
   - `10 < timeout ≤ 3200` (100 ms to 32 s).
   - `woffset ≤ interval`.
   - `0 < (hop & 0x1F) ≤ 16`.
   - At least one channel enabled in `chm`.
   - `latency × interval × 2 < timeout`.

**On acceptance:**
1. Stop radio: `rf_stop_trx()`.
2. Calculate window offset: `CLOCK_SYS_CLOCK_1US × 1250 × (woffset + 1)`.
3. Compute timing:
   - `SLAVE_LINK_INTERVAL = interval × 32 × 1250` ticks.
   - `SLAVE_WINDOW_SIZE = (wsize × 1250 + 1100) × 32` ticks (clamped to < `SLAVE_LINK_INTERVAL − 32 × 1250`).
   - `BLE_PERIPHERAL_CONNECTION_TIMEOUT_US = timeout × 10,000` µs.
4. Build channel table: `ble_ll_build_available_channel_table(chm, true)`.
5. Set CRC init: `rf_set_ble_crc([crcinit[0], crcinit[1], crcinit[2]])`.
6. Reset packet SN: `rf_reset_sn()`.
7. Init pairing: `pair_init()`.
8. Set `CURRENT_RF_STATE = Receiving`, `BLE_PERIPHERAL_CONNECTION_INSTANT = 0`.
9. `DEVICE_STATUS_TICK_COUNTER = (interval × 5) >> 2`.
10. Schedule first connection event interrupt.

### 9.2 Connection Event Handling (`handle_ble_connected_state`)

Called every `SYSTEM_TIMER` IRQ when `CURRENT_RF_STATE == Connected`. Sequential steps:

0. `collect_connection_event()` — close the receive window: serve an RX interrupt that is still pending, stop the transceiver, serve one more that completed in between. If L2CAP PDUs are held (`RX_PENDING_ATT != 0`), set the link state to `Connected`, re-arm the tick 100 µs ahead and return. `handle_rf_irq` runs the ATT server on them at the next interrupt entry, and this handler then starts again with nothing held. The ATT server has therefore seen every PDU of the event before step 4 (§5.3).
1. `initialize_connection_hardware()` — stop radio, clear RF, configure timing register.
2. `check_connection_supervision_timeout()` — if `(current_tick − SLAVE_CONNECTED_TICK) > timeout × CLOCK_SYS_CLOCK_1US`: disconnect + cleanup. Also fires on the radio's local post-termination deadline — `TERMINATE_GRACE_US` after `BLE_TERMINATE_ARMED_TICK` was armed — which ends the link even when the central keeps sending connection events. Returns true on either condition.
3. `handle_status_read_timeout()` — clear stale status reads.
4. `handle_ota_operations()` — if OTA active: process OTA, schedule next event, return early.
5. `handle_bridge_operations()` — mesh bridge TX: call `tx_packet_bridge()` if interval allows.
6. `process_mesh_operations()` — status responses, pairing, mesh node flush, status reporting.
7. `manage_connection_event_timing()` — handle missed events (advance `SLAVE_NEXT_CONNECT_TICK` in loop), channel hop, configure RX.
8. `schedule_next_connection_event()` — `write_reg_system_tick_irq(SLAVE_NEXT_CONNECT_TICK)`, `CURRENT_RF_STATE = Receiving`.

### 9.3 Channel Map and Hop Increment

Extracted from `CONNECT_IND`:
- **Channel map** (`chm`): 5 bytes (37 bits), one per data channel.
- **Hop increment** (`hop & 0x1F`): 5-bit value (1–16).

Channel map update via LL_CHANNEL_MAP_IND:
- When `BLE_PERIPHERAL_TIMING_UPDATE_TIMESTAMP == 1` and connection instant matches:
  - Apply new `SLAVE_CHN_MAP`.
  - Rebuild: `ble_ll_build_available_channel_table(new_map, false)`.

### 9.4 Connection Parameter Update

Via LL_CONNECTION_UPDATE_IND:
- When `BLE_PERIPHERAL_TIMING_UPDATE_TIMESTAMP == 2` and instant matches:
  - Apply `BLE_CONN_INTERVAL`, `BLE_CONN_TIMEOUT`.
  - Calculate new window size: `SLAVE_LINK_INTERVAL − CLOCK_SYS_CLOCK_1US × 0x4E2` (1250 ticks ≈ 1.25 ms).
  - Set `BLE_PERIPHERAL_TIMING_UPDATE_TIMESTAMP2_FLAG = true`.

### 9.5 Timing Adjustment PLL (`rf_link_timing_adjust`)

Compensates for crystal drift using one-shot adjustment:

```
timing_error = rx_time − BRIDGE_RECEIVE_TIMING_TICK

if timing_error < 700 µs:
    SLAVE_NEXT_CONNECT_TICK −= 200 µs    // Too early → advance
elif timing_error > 1100 µs:
    SLAVE_NEXT_CONNECT_TICK += 200 µs    // Too late → delay
else:
    (no adjustment — within tolerance)
```

### 9.6 Disconnection (`cleanup_ble_disconnection`)

Triggered by the supervision timeout, the local post-termination deadline, or an explicit disconnect:

1. Schedule advertisement: `tick_irq = current_tick + 100 µs`.
2. `CURRENT_RF_STATE = Advertising`.
3. Reset DMA TX pointer to 0x10.
4. `BLE_PERIPHERAL_CONNECTION_ACTIVE = false`.
5. `BLE_TERMINATE_ARMED_TICK = 0` (unconditional) — a central that connects within the 1 s grace must not be dropped by the stale deadline.
6. `PAIR_LOGIN_OK = false`.
7. `mesh_report_status_enable(false)`.
8. Load keys: `pair_load_key()`.
9. Set `PAIR_SETTING_FLAG = PairSetted`.
10. Restore RF timing register (0xF04) to 0x68 (or 0x5E for 16 MHz).
11. Clear `NEED_UPDATE_CONNECT_PARA`, `GATT_SERVICE_DISCOVERY_TIMEOUT_TIMESTAMP`.

### 9.7 Login Window Enforcement (`enforce_login_window`)

The platform owns the login window; the radio only carries it out. With security
enabled, a link that is not logged in at the platform's check once 60 s have
passed since connect is sent `LL_TERMINATE_IND` and treated as lost within 1 s
more, and the node advertises again. Logged-in links are unaffected.

`main_loop_iteration::<P>()` ends with the check. One pass terminates the link
only when all five predicates hold:

1. `<PlatformRadio<P> as RadioCoexistence>::security_enabled()` — security is on.
2. `!<PlatformRadio<P> as RadioCoexistence>::session_authenticated()` — the session
   is not logged in.
3. `tlsr8266_radio::is_ble_connected()` — a central is connected.
4. `tlsr8266_radio::link_connect_tick() != 0` — a connect tick was recorded.
5. `clock_time_exceed(link_connect_tick(), AUTH_WINDOW_S * 1_000_000)` — 60 s
   have elapsed since connect.

`AUTH_WINDOW_S` is 60 (§7.4). The same coexistence predicates back the GATT
`LoginRequired` access check and the SPP bridge gate (§12.2), so the rule and
those gates agree on which links count as logged in.

On a match, `tlsr8266_radio::terminate_link` queues `LL_TERMINATE_IND`, clears
the connect tick and arms the radio's 1 s local deadline (§9.2), so the rule
fires once per link. A full TX FIFO defers the termination to the next pass: the
tick is not cleared and no deadline is armed until the packet is queued. The
window is measured from connect, not from the last packet, so a central that
keeps transmitting cannot hold the link past it.

A login revoked on a live link after 60 s — `rf_link_delete_pair`, or a failed
re-verify — is terminated on the next pass. Logged-in links are unaffected: the
GATT OTA start already requires the login (§12.2), so the window cannot cut an
OTA.

**Tick-wrap bound.** `clock_time_exceed` compares the wrapped 32-bit system tick
(32 MHz), which wraps about every 134.2 s. A link that never logs in is
terminated at 60 s as specified. A login revoked more than ~134 s after connect
can be detected up to ~60 s late, until the wrapped difference passes 60 s
again. Accepted: a 64-bit deadline would need a critical section on the hot path
for no security gain.

The platform owns the rule in full: no product calls it, and no product event
exists for it.


## 10. BLE Channel Selection

### 10.1 Algorithm 1 Implementation

The firmware implements BLE Channel Selection Algorithm #1 (CSA #1) as defined in the Bluetooth specification.

**State variables:**

| Variable | Type | Description |
|----------|------|-------------|
| `BLE_LL_CHANNEL_NUM` | usize | Count of enabled channels (0–37) |
| `BLE_LL_LAST_UNMAPPED_CH` | usize | Last unmapped channel index (0–36) |
| `BLE_LL_CHANNEL_TABLE` | [u8; 40] | Lookup table of enabled channel indices |

### 10.2 Building the Channel Table (`ble_ll_build_available_channel_table`)

Input: 5-byte channel map (`chm`), optional reset flag.

```
BLE_LL_CHANNEL_NUM = 0
if reset: BLE_LL_LAST_UNMAPPED_CH = 0

for chan_id in 0..37:
    byte_idx = chan_id >> 3       // byte index (0–4)
    bit_pos  = chan_id & 0x07     // bit position within byte
    if chm[byte_idx] & (1 << bit_pos) != 0:
        BLE_LL_CHANNEL_TABLE[BLE_LL_CHANNEL_NUM] = chan_id
        BLE_LL_CHANNEL_NUM += 1
```

### 10.3 Selecting the Next Data Channel (`ble_ll_select_next_data_channel`)

Input: channel map, hop increment.

```
1. unmapped = (BLE_LL_LAST_UNMAPPED_CH + hop) % 37
2. BLE_LL_LAST_UNMAPPED_CH = unmapped

3. Check if channel is enabled:
   byte_idx = unmapped >> 3
   bit_pos  = unmapped & 0x07
   if (chm[byte_idx] & (1 << bit_pos)) == 0:
       // Channel disabled — remap
       channel = BLE_LL_CHANNEL_TABLE[unmapped % BLE_LL_CHANNEL_NUM]
   else:
       channel = unmapped

4. return channel
```

This matches the BLE spec: compute unmapped channel via modular hop, then remap to an enabled channel if the unmapped channel is disabled.

---

## 11. Packet Format Reference

All packets are accessed through a 48-byte `Packet` union type. `const_assert!(size_of::<Packet>() == 48)`.

### 11.1 Common L2CAP Header (`PacketL2capHead` — 10 bytes)

| Offset | Size | Field | Description |
|--------|------|-------|-------------|
| 0 | 4 | `dma_len` | DMA transfer length (includes RF overhead) |
| 4 | 1 | `_type` | Bits [3:0]=PDU type, bit 4=NESN, bit 5=SN, bit 6=MD |
| 5 | 1 | `rf_len` | RF payload length (bits [4:0]) |
| 6 | 2 | `l2cap_len` | L2CAP payload length (little-endian) |
| 8 | 2 | `chan_id` | L2CAP channel ID: 0x04=ATT, 0xFF03=vendor mesh, 0xFFFF=broadcast |

### 11.2 Mesh Packet (`MeshPkt` — 48 bytes)

| Offset | Size | Field | Description |
|--------|------|-------|-------------|
| 0 | 10 | `head` | L2CAP header (chan_id: 0xFFFF for broadcast, 0xFF03 for direct) |
| 10 | 2 | `src_tx` | Source transmitter address (relay hop address) |
| 12 | 1 | `handle1` | Flags/marker byte |
| 13 | 3 | `sno` | 24-bit sequence number [0][1][2] (little-endian) |
| 16 | 2 | `src_adr` | Original source address (little-endian) |
| 18 | 2 | `dst_adr` | Destination address (little-endian) |
| 20 | 1 | `op` | Operation code |
| 21 | 2 | `vendor_id` | Vendor ID (little-endian) |
| 23 | 10 | `par` | Parameters [0–9] |
| 33 | 5 | `internal_par1` | Internal relay parameters — see §22.2 for field layout |
| 38 | 1 | `ttl` | Time to live |
| 39 | 4 | `internal_par2` | Internal: [1] used as MIC buffer for broadcast |
| 43 | 5 | `no_use` | Unused/padding |

### 11.3 ATT Write Packet (`PacketAttWrite` / `PacketAttCmd` — 43 bytes)

| Offset | Size | Field | Description |
|--------|------|-------|-------------|
| 0 | 10 | `head` | L2CAP header (chan_id=0x0004) |
| 10 | 1 | `opcode` | ATT opcode (0x52=Write Cmd, 0x12=Write Req) |
| 11 | 1 | `handle` | Attribute handle low byte |
| 12 | 1 | `handle1` | Attribute handle high byte |
| 13 | 30 | `value` | `PacketAttValue`: sno[3] + src[2] + dst[2] + val[23] |

### 11.4 ATT Value Payload (`PacketAttValue` — 30 bytes)

| Offset | Size | Field | Description |
|--------|------|-------|-------------|
| 0 | 3 | `sno` | Sequence number [0][1][2] |
| 3 | 2 | `src` | Source address [0][1] |
| 5 | 2 | `dst` | Destination address [0][1] |
| 7 | 23 | `val` | Payload (op + vendor_id + params + internal) |

### 11.5 Advertising Packet (`RfPacketAdvIndModuleT` — 43 bytes)

| Offset | Size | Field | Description |
|--------|------|-------|-------------|
| 0 | 4 | `dma_len` | DMA length |
| 4 | 1 | `_type` | PDU type: RA(1)\|TA(1)\|RFU(2)\|TYPE(4) |
| 5 | 1 | `rf_len` | RF payload length |
| 6 | 6 | `adv_a` | Advertiser address [0–5] |
| 12 | 31 | `data` | Advertisement data [0–30] |

### 11.6 Connection Request (`PacketLlInit`)

| Offset | Size | Field | Description |
|--------|------|-------|-------------|
| 0 | 4 | `dma_len` | DMA length |
| 4 | 1 | `_type` | 0x05 (CONNECT_IND) |
| 5 | 1 | `rf_len` | RF payload length |
| 6 | 6 | `adv_a` | Advertiser address |
| 12 | 6 | `scan_a` | Scanner address |
| 18 | 4 | `aa` | Access address for link [0–3] |
| 22 | 3 | `crcinit` | CRC init value [0–2] |
| 25 | 1 | `wsize` | Window size (1.25 ms units) |
| 26 | 2 | `woffset` | Window offset (1.25 ms units) |
| 28 | 2 | `interval` | Connection interval (1.25 ms units) |
| 30 | 2 | `latency` | Slave latency |
| 32 | 2 | `timeout` | Supervision timeout (10 ms units) |
| 34 | 5 | `chm` | Channel map (37 bits) |
| 39 | 1 | `hop` | Hop increment (bits [4:0]) |

### 11.7 Control Packets

**Version Indication (14 bytes):** opcode 0x0C, main_ver=0x08, vendor=VENDOR_ID, sub_ver=0x08.

**Feature Response (13 bytes):** opcode 0x09, 8-byte feature data (byte 0 = 1, rest 0).

**MTU Response (14 bytes):** opcode 0x03, MTU = 0x0017 (23 bytes).

**Error Response (15 bytes):** opcode 0x01, err_opcode, err_handle[2], err_reason.

---

### 11.8 Worked Example: Minimal Mesh Broadcast Packet

The following example constructs a `MeshPkt` to broadcast a `LGT_CMD_LIGHT_ONOFF` (turn-on) command to all nodes (group address `0xFFFF`):

```c
MeshPkt pkt = {0};

// L2CAP / BLE header fields
pkt.head.dma_len    = 40;        // Total payload length
pkt.head.rf_len     = 37;        // Over-air length (dma_len - 3)
pkt.head.l2cap_len  = 29;        // ATT payload (rf_len - 8)
pkt.head.chan_id    = 0x0004;    // BLE L2CAP ATT channel

// Mesh addressing
pkt.sno[0]          = sno & 0xFF;  // 24-bit sequence number, LE
pkt.sno[1]          = (sno >> 8) & 0xFF;
pkt.sno[2]          = (sno >> 16) & 0xFF;
pkt.src_adr         = MY_DEVICE_ADDR;     // 16-bit, LE
pkt.dst_adr         = 0xFFFF;             // broadcast

// Command
pkt.op              = LGT_CMD_LIGHT_ONOFF; // 0xD0
pkt.vendor_id       = VENDOR_ID;           // 0x0211 (LE)
pkt.par[0]          = 1;                   // param: ON

// Internal relay control
pkt.internal_par1[INTERNAL_PAR_STATUS_DATA]        = 0;
pkt.internal_par1[INTERNAL_PAR_PACKET_FORMAT_MODE] = 0;
pkt.internal_par1[INTERNAL_PAR_RETRANSMIT_COUNT]   = 2; // relay twice
pkt.internal_par1[INTERNAL_PAR_SEND_ACK]           = 0; // no ACK

pkt.ttl = 10;

// Encrypt payload (bytes 10–37) with mesh LTK
aes_att_encryption_packet(MESH_LTK, &pkt);

// Transmit on mesh channel
rf_start_stx(&pkt, get_system_tick() + TX_DELAY_TICKS);
```

---

## 12. GATT Attribute Table

### 12.1 Attribute Structure

The deployed profile is a compile-time Rust constant, not a C table. Every row is
a `CompiledAttr<AttrBinding<Id>>` from
`rust/crates/tlsr8266-radio/src/gatt/model.rs`:

```rust
pub struct CompiledAttr<B: 'static> {
    pub role: AttrRole,
    pub uuid: AttrUuid,   // Uuid16(u16) or Uuid128(&'static [u8; 16])
    pub len: u8,          // default value length
    pub max_len: u8,      // largest value the row may serve
    pub binding: B,       // AttrBinding<Id>
}
```

`len` and `max_len` are declarative, not enforced: the server never consults
them when serving a row, so a backend that returns more than `max_len` bytes is
not stopped. They are asserted only by the compatibility fixture
(`tests/fixtures/gatt_compat.txt`, read by `sdk/tests/test_compat_fixtures.py`);
the profile validator uses them only as a static bound (`len <= max_len <= 20`).

`AttrRole` is the row's type; the server derives discovery responses from it:

| Role | Carries | Used for |
|------|---------|----------|
| `PrimaryService { end_handle }` | Group end handle | Service rows (ends 6, 9, 28) |
| `CharacteristicDecl { properties, value_handle }` | Property byte and value handle | 0x2803 rows |
| `CharacteristicValue { permissions }` | Read/write/command permissions | Value rows |
| `Descriptor { permissions }` | Read/write/command permissions | 0x2901 / 0x2902 rows |

The profile is a `ProfileView { platform, product }` holding two `'static` slices.
Handles are one-based: handles 1..=28 are the platform slice and the product
slice starts at `PRODUCT_FIRST_HANDLE` (29). `ProfileView::get(0)` returns
`None`, and an empty product slice (`LightProduct::PROFILE`, today) leaves only
the 28 platform handles.

All dispatch data is one typed enum. There are no raw value pointers and no
read/write function pointers in the profile:

```rust
pub enum AttrBinding<Id: Copy + 'static> {
    Static,                    // characteristic declaration
    ConstValue(&'static [u8]), // service UUIDs, appearance, user descriptions
    Cccd,                      // the one mutable CCCD (platform slice only)
    Platform(PlatformAttrId),  // platform value, matched directly (platform slice only)
    Product { id: Id, read: Access, write: Access }, // dispatched to P::on_gatt_*
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Access {
    Open,
    #[default]
    LoginRequired,
}

pub enum PlatformAttrId {
    DeviceName,
    ManufacturerName,
    FirmwareVersion,
    ModelNumber,
    MeshStatus,
    SppCommand,
    Ota,
    Pair,
}
```

`Cccd` and `Platform(_)` are legal only in the platform slice; a product profile
that binds either is rejected. `Product { .. }` also declares the access each
direction needs. `LoginRequired` is the default: with no mesh login the platform
answers ATT error `0x08` (Insufficient Authorization) from `read`/`write` and
never calls the product; `Open` calls it either way. `0x08` is used rather than
`0x05`/`0x0f` because stock centrals treat those as "raise link security and
retry", which this link layer does not implement.

Two ordering facts decide what a central actually sees. The server's
`AttrPermissions` gate runs first, so an operation the row's permissions do not
allow is refused by the radio without reaching the access gate: a Write Request
is acknowledged without calling the backend, a Write Command is silent, and
`0x08` appears only where the ATT permissions already allow the operation. And
Read By Type *skips* a gated row: a later matching row may still be returned, and
if none matches the central gets ATT error `0x0a` for the request's start handle,
not `0x08`.

The 28 rows are written once in `legacy_telink.rs` as a literal array (expanded
by `legacy_attrs!`, so the table stays generic over the product id type) and
referenced as `PlatformGatt::<P>::LEGACY_ATTRS`, a promoted const in `.rodata`.
The platform profile adds no GATT SRAM; its only mutable GATT bytes are the
identity, CCCD, status and SPP buffers in
`tlsr8266-platform/src/gatt/base.rs`, seeded by
`tlsr8266_platform::install_config` from the `FirmwareIdentity`.
A product's rows may own their own statics: the fixture keeps its CCCD's two
bytes in `fixture-product`, not in the platform.

There is no sentinel row at runtime. `tests/fixtures/gatt_compat.txt` keeps 29
rows because F-3 pins the legacy table including row 0; row 0's `span = 28` is a
compatibility datum (and `span` on a service row is its group length), not an
attribute the device serves.

### 12.2 Full Attribute Table (28 handles)

| Handle | UUID | Type | Len (default/max) | Description | Read binding | Write binding |
|--------|------|------|-----|-------------|----------|---------|
| 1 | 0x2800 | Primary Service | 2/2 | GAP Service (0x1800) | `ConstValue` | — |
| 2 | 0x2803 | Characteristic | 1/1 | Device Name properties (0x02) | `Static` | — |
| 3 | 0x2A00 | Char Value | 13/19 | Device Name string | `Platform(DeviceName)` | — |
| 4 | 0x2901 | User Desc | 7/7 | "DevName" | `ConstValue` | — |
| 5 | 0x2803 | Characteristic | 1/1 | Appearance properties (0x02) | `Static` | — |
| 6 | 0x2A01 | Char Value | 2/2 | Appearance (0x0000) | `ConstValue` | — |
| 7 | 0x2800 | Primary Service | 2/2 | Device Info Service (0x180A) | `ConstValue` | — |
| 8 | 0x2803 | Characteristic | 1/1 | FW Revision properties (0x02) | `Static` | — |
| 9 | 0x2A26 | Char Value | 4/4 | Firmware version (BUILD_VERSION) | `Platform(FirmwareVersion)` | — |
| 10 | 0x2803 | Characteristic | 1/1 | Manufacturer Name properties (0x02) | `Static` | — |
| 11 | 0x2A29 | Char Value | 6/16 | Manufacturer name (`identity.manufacturer`, "Telink") | `Platform(ManufacturerName)` | — |
| 12 | 0x2803 | Characteristic | 1/1 | Model Number properties (0x02) | `Static` | — |
| 13 | 0x2A24 | Char Value | 6/12 | Model number (`identity.model`, "tLight") | `Platform(ModelNumber)` | — |
| 14 | 0x2803 | Characteristic | 1/1 | HW Revision properties (0x02) | `Static` | — |
| 15 | 0x2A27 | Char Value | 4/4 | 0x22222222 | `ConstValue` | — |
| 16 | 128-bit | Primary Service | 16/16 | Telink SPP Service | `ConstValue` | — |
| 17 | 0x2803 | Characteristic | 1/1 | Server→Client (R\|W\|Notify) | `Static` | — |
| 18 | 128-bit | Char Value | 1/1 | Status data (1 byte, write-gated) | `Platform(MeshStatus)` | `Platform(MeshStatus)` |
| 19 | 0x2902 | CCC Descriptor | 2/2 | Notification enable (0x01, 0x00) | `Cccd` | `Cccd` |
| 20 | 0x2803 | Characteristic | 1/1 | Client→Server (R\|W\|W_NoRsp) | `Static` | — |
| 21 | 128-bit | Char Value | 16/16 | Command buffer (consume on read) | `Platform(SppCommand)` | `Platform(SppCommand)` |
| 22 | 0x2901 | User Desc | 7/7 | "Command" | `ConstValue` | — |
| 23 | 0x2803 | Characteristic | 1/1 | OTA (R\|W_NoRsp) | `Static` | — |
| 24 | 128-bit | Char Value | 16/16 | OTA data buffer (16 × `0xe0`) | `Platform(Ota)` | `Platform(Ota)` |
| 25 | 0x2901 | User Desc | 3/3 | "OTA" | `ConstValue` | — |
| 26 | 0x2803 | Characteristic | 1/1 | Pair (R\|W) | `Static` | — |
| 27 | 128-bit | Char Value | 16/16 | Pairing data buffer (read deferred) | `Platform(Pair)` | `Platform(Pair)` |
| 28 | 0x2901 | User Desc | 4/4 | "Pair" | `ConstValue` | — |

**Product slice.** The table above is the platform slice, handles 1..=28. A
product appends its own rows from `PRODUCT_FIRST_HANDLE` (29) upwards, with
handles assigned consecutively. Its `PROFILE` must pass
`product_profile_is_valid`: row 0 is a primary service, each declaration is
followed by its value row, `NOTIFY` is paired with a CCCD descriptor, service
and declaration UUIDs are the mandated ones, product rows bind only
`ConstValue`/`Static`/`Product`, and every row satisfies `len <= max_len <= 20`.
`PlatformGatt::<P>::legacy_profile()` asserts it, so an invalid profile is a
build failure; the assert runs post-monomorphisation, so `cargo check` and
clippy alone do not see it. Per-direction access on a `Product` binding defaults
to `LoginRequired`.

Declarations are synthesised by the server, and a write to a declaration or
service row never mutates anything: write requests are acknowledged without
mutation (handle 1 is silent) and write commands are silent, matching the
deployed firmware. The notable platform bindings are:

- `Platform(DeviceName)`, `Platform(ManufacturerName)`, `Platform(FirmwareVersion)`
  and `Platform(ModelNumber)` are read-only. The three strings are the
  identity's `name`, `manufacturer` and `model`, each clamped to its row's
  `max_len` (19, 16 and 12); the firmware revision is the 4-byte build word.
- `Platform(MeshStatus)` writes are gated by
  `PlatformRadio::<P>::session_authenticated()`; a short write sets the enable
  flag and a longer one applies the node mask.
- `Platform(SppCommand)` writes are the SPP bridge (`0x12`/`0x52`): the platform
  builds the 48-byte `Packet` itself (handle 21, the ATT opcode and the payload
  zero-padded into the 30-byte value), wraps it in
  `RadioFrame { tag: GattBridge, packet }` and submits it to its own mesh ingress
  queue under the same login gate. The radio is profile-agnostic and never sees
  the SPP handle. An ordinary Read consumes (zeros) the buffer, while Read By
  Type does not.
- `Platform(Ota)` plain reads return 16 × `0xe0` and then call
  the platform's OTA read handler; writes go to
  `ota::gatt::on_write::<P>`, which bounds-checks them and stages them for the
  shared OTA engine.
- `Platform(Pair)` plain reads call `mesh::pairing::pair_read_arm` and return
  `Deferred`; Read By Type returns 16 × `0xe0`; writes call
  `mesh::pairing::pair_write_payload` and then deliver the product event.  The
  radio supplies `RadioCoexistence::poll_deferred_att`, which drains the reply
  `pair_proc` builds.

F-14 (#125) deleted the `RadioCoexistence::on_bulk_gatt_read`,
`on_bulk_gatt_write`, `on_pair_read` and `on_pair_write` methods these bindings
used to call.  The GATT backend, `ota::gatt` and `mesh::pairing` are all
platform code, so the round trip out to the radio trait and back had no reader;
the trait keeps only the seams where the radio genuinely owns the caller
(`handle_att`, `poll_deferred_att`).

### 12.3 Telink SPP Service UUIDs (128-bit)

| UUID | First Byte | Purpose |
|------|-----------|---------|
| Service | 0x10 | `00010203-0405-0607-0809-0A0B0C0D1910` |
| Server→Client | 0x11 | Status notifications |
| Client→Server | 0x12 | Command writes |
| OTA | 0x13 | Firmware updates |
| Pair | 0x14 | Pairing protocol |

### 12.4 GATT Request Handling (`RadioCoexistence::handle_att`)

`rf_link_slave_data` routes in a fixed order: type-3/extended packet checks, then
LL control, then ATT. It handles the first two itself, in the RF RX interrupt,
and returns `true` for an L2CAP PDU. That PDU is held in its ring slot and
reaches `dispatch_att` → `C::handle_att(packet)` only when no receive window is
open: inside a connection event, after the window has closed and before the
platform services the connection slot (§5.3). The ATT server and everything it
calls (pairing, the mesh command bridge, the OTA staging, product GATT
callbacks) therefore run in interrupt context with the transceiver stopped.
`C::handle_att(packet)` is `PlatformRadio<P>`'s
implementation; it builds
`GattServer::<PlatformGatt<P>>::new(PlatformGatt::<P>::legacy_profile())` and
calls `handle_packet`. `AttRequest::parse` rejects any frame whose L2CAP channel
is not 4, validates the L2CAP length against the opcode, and returns the typed
request. The server produces a typed `AttResponse` (reads and writes run through
`GattReadOutcome` / `GattWriteOutcome`), and `encode_att_response` returns the
frame — or `None` for a silent or deferred reply. `packet_processing` queues the
result best-effort: a full TX FIFO drops it, because the peer retries the ATT
request.

| ATT Opcode | Name | Direct behaviour |
|------------|------|------------------|
| 0x02 | Exchange MTU Request | `AttResponse::ExchangeMtu` → server MTU 23 (`0x17 0x00`) |
| 0x04 | Find Information Request | Walks both profile slices, 16- or 128-bit UUID format; stamps the discovery timeout; start 0, start > end or no match → ATT error `0x0a` |
| 0x06 | Find By Type Value Request | Matches the service UUID plus target value and returns the matching handles; only 16-bit UUID rows can match and the value is compared as a 16-bit word, so a 128-bit service is never found this way (Read By Group Type still discovers it); no match → ATT error `0x0a` |
| 0x08 | Read By Type Request | `0x2803` synthesises declarations from `AttrRole::CharacteristicDecl` (properties, value handle, value UUID); other UUIDs call `B::read(..., ReadByType)`; deferred/error rows are skipped; no match → ATT error `0x0a` |
| 0x0A | Read Request | Permission gate; a declaration returns its property byte; value/descriptor rows call `B::read(..., Read)`; `Deferred` → no response; `Error` → ATT error; handle 0, high byte or unknown handle → silent |
| 0x10 | Read By Group Type Request | `AttrRole::PrimaryService` rows only; the value comes from the binding (service UUIDs); the platform rows end at 6 / 9 / 28 and a product service reports its own end handle; no match → ATT error `0x0a` |
| 0x12 / 0x52 | Write Request / Write Command | Permission gate (`0x12` runs on `write \|\| write_without_rsp`, `0x52` needs `write_without_rsp`), then `B::write`; `Accepted` → `0x13` for a request and no response for a command, `Error` → ATT error for a request and silent for a command |

LL Control packets (type=3) are handled by `handle_ll_control_pdu` before the ATT
dispatcher:
- Handle 0x08 → Feature Response (opcode 0x09).
- Handle 0x0C → Version Indication (opcode 0x0C).
- Handle 0x02 → Set supervision timeout to 1 s.
- Other → Unknown Response (opcode 0x07).


## 13. Pairing Protocol

### 13.1 Overview

The pairing protocol operates over the GATT **Pair** characteristic (UUID `0x1914`). It establishes a session key for encrypted communication and optionally provisions new mesh network credentials. Two security modes are supported: **Simple** (XOR-based, for compatibility) and **Secure** (AES-based).

### 13.2 Key Material

| Symbol | Size | Description |
|--------|------|-------------|
| `pair_nn` | 16 B | Mesh network name (stored in flash) |
| `pair_pass` | 16 B | Mesh network password (stored in flash, AES-encoded) |
| `pair_ltk` | 16 B | Long-term key for mesh packet encryption |
| `pair_sk` | 16 B | Session key — derived per-session, never stored |
| `pair_randm` | 8 B | Device random challenge (sent to client) |
| `pair_rands` | 8 B | Client random challenge (received from client) |
| `pair_work` | 16 B | Scratch buffer for intermediate computation |

### 13.3 Pairing Opcodes (`pair_write`)

| Opcode | Hex | Direction | Description |
|--------|-----|-----------|-------------|
| `PAIR_OP_EXCHANGE_RANDOM` | `0x01` | Client → Device | Client sends 8-byte random; device records it as `pair_rands`; state → `AwaitingRandom` |
| `PAIR_OP_SET_MESH_NAME` | `0x04` | Client → Device | Encrypted mesh name; state → `ReceivingMeshName` |
| `PAIR_OP_SET_MESH_PASSWORD` | `0x05` | Client → Device | Encrypted mesh password; state → `ReceivingMeshPassword` |
| `PAIR_OP_SET_MESH_LTK` | `0x06` | Client → Device | Encrypted LTK; state → `ReceivingMeshLtk` |
| `PAIR_OP_GET_MESH_LTK` | `0x08` | Client → Device | Request LTK; state → `RequestingLtk` |
| `PAIR_OP_RESET_MESH` | `0x0A` | Client → Device | Reset mesh to defaults |
| `PAIR_OP_VERIFY_CREDENTIALS` | `0x0C` | Client → Device | Credential proof; state → `SessionKeyExchange` |
| `PAIR_OP_DELETE_PAIRING` | `0x0E` | Client → Device | Delete stored credentials; state → `DeletePairing` |

### 13.4 PairState Enum

| Value | Hex | Name | Description |
|-------|-----|------|-------------|
| 0 | `0x00` | `Idle` | No pairing in progress |
| 1 | `0x02` | `AwaitingRandom` | Device sent `pair_randm`; waiting for `pair_rands` |
| 2 | `0x05` | `ReceivingMeshName` | Processing `SET_MESH_NAME` |
| 3 | `0x06` | `ReceivingMeshPassword` | Processing `SET_MESH_PASSWORD` |
| 4 | `0x07` | `ReceivingMeshLtk` | Processing `SET_MESH_LTK` |
| 5 | `0x09` | `RequestingLtk` | Preparing LTK response |
| 6 | `0x0A` | `ResetMesh` | Resetting mesh configuration |
| 7 | `0x0B` | `DeletePairing` | Deleting stored pairing |
| 8 | `0x0C` | `RandomConfirmation` | Sending `pair_randm` to client |
| 9 | `0x0D` | `SessionKeyExchange` | Deriving and exchanging session key |
| 10 | `0x0E` | `Init` | Initialisation state (sends `pair_randm`, transitions to `RandomConfirmation`) |
| 11 | `0x0F` | `Completed` | Operation done; response ready to send |

### 13.5 Authentication Flow (`VERIFY_CREDENTIALS`)

**Simple mode** (when `pair_nn == pair_pass` after XOR, indicating legacy device):

```
SK[i] = pair_nn[i] XOR pair_pass[i]    (i = 0..15)
```

**Secure mode:**

```
1. key_padded  = pair_randm[0..8] || 0x00[0..8]          (16 B)
2. source      = pair_nn[i] XOR pair_pass[i]              (16 B)
3. sk_tmp      = AES_Encrypt(key_padded, source)
4. pair_sk     = sk_tmp[0..8] || pair_rands[0..8]        (16 B)
5. work        = pair_nn[i] XOR pair_pass[i]              (16 B)
6. pair_sk     = AES_Encrypt(work, pair_sk)
```

The device then encrypts a credential proof with `pair_sk` and sends it to the client via `pair_proc()` (`tlsr8266-platform` `mesh/pairing.rs`). The client verifies it by performing the same derivation independently.

### 13.6 `AwaitingRandom` Response

When in `AwaitingRandom`, `pair_proc()` sends the 8-byte device random challenge (`pair_randm`) to the client. State → `RandomConfirmation`.

### 13.7 `ReceivingMeshLtk` Response

```
work[i] = pair_nn[i] XOR pair_pass[i] XOR pair_ltk[i]    (i = 0..15)
response = AES_Encrypt(pair_sk, work)
```
Response is sent to client. State → `Completed`.

### 13.8 LTK Retrieval (`RequestingLtk`)

**Simple mode:** LTK sent in plaintext.

**Secure mode:**
```
work[0..8]   = pair_randm
work[8..16]  = pair_nn[i] XOR pair_pass[i] XOR pair_sk[i]   (i = 0..7)
encrypted_ltk = AES_Encrypt(pair_sk, pair_ltk)
```
`pair_sk` is then restored from `pair_sk_copy`. State → `Completed`.

### 13.9 Packet Encryption

All post-session data PDUs on the Command characteristic (`0x1912`) are AES-CCM encrypted using `pair_sk`. The packet encryption wrapper is `aes_att_encryption_packet()` and decryption is `aes_att_decryption_packet()` — see §16 for the AES hardware procedure.

Mesh packets are encrypted using `pair_ltk` via `pair_enc_packet_mesh()` / `pair_dec_packet_mesh()`.

---

## 14. Mesh Advertising

### 14.1 Overview

The device continuously broadcasts mesh node status via BLE advertisements when not in a BLE connection, or interleaves mesh advertisements with connection events when connected. Mesh advertisements allow nearby devices to learn the state of all nodes in the network.

### 14.2 `MeshNodeStValT` — Node Status Value (4 bytes)

| Offset | Size | Field | Description |
|--------|------|-------|-------------|
| 0 | 1 B | `dev_adr` | Mesh node address (1–63) |
| 1 | 1 B | `sn` | Sequence number — increments on each state change |
| 2–3 | 2 B | `par` | Parameters — typically `[lumen, reserved]` |

`MESH_NODE_ST_VAL_LEN = 4`

### 14.3 Mesh Advertising Data Construction (`mesh_node_adv_status`)

The advertising payload is filled with consecutive `MeshNodeStValT` records. The local device's own entry is always placed at index 0. Subsequent slots cycle through known mesh nodes (round-robin via a module-level `ADV_CURSOR`), up to the buffer capacity. Nodes that are offline (`miss == 0`, i.e. `!is_online`) are skipped.

### 14.4 Node Tracking and Timeout

`MESH_NODE_ST` holds up to `MESH_NODE_MAX_NUM` entries. Each entry has a `miss` field (8-bit sweep-age counter: `0` = offline, `>= 1` = online with age `miss - 1` sweeps). `mesh_node_flush_status()` sweeps at most once per `MESH_STATUS_SWEEP_MS` (500 ms) and ages every online remote; a node is marked stale when `miss > mesh_status_offline_sweeps(M)`, at which point `miss` is reset to 0 and its slot is set in `MESH_NODE_MASK` to trigger a status update notification.

### 14.5 Self-Keep-Alive (`mesh_node_keep_alive`)

`mesh_node_keep_alive()` refreshes the device's own entry (index 0):
- Updates `sn` to `DEVICE_NODE_SN`
- Sets `miss = 1` (online, age 0); self is never swept

### 14.6 Mesh Packet Relay

When a mesh command is received (e.g. from a BLE client or another mesh node), it is re-broadcast over the mesh. The `internal_par1[INTERNAL_PAR_RETRANSMIT_COUNT]` field tracks how many times the packet has been re-broadcast; packets are dropped once the retransmit count reaches the maximum.

---

## 15. OTA Protocol (BLE)

### 15.1 Overview

OTA firmware updates are delivered over the **OTA** GATT characteristic (UUID `0x1913`). Packets are written with `Write Command` (no response). The firmware is written to a staging area in flash, then verified and applied on reboot.

That is the BLE transport. There is no UART OTA transport in the firmware:
`utilities/meshutils/flash_fw_uart.py` performs the over-mesh OTA of §26 through
the UART `0x02` bridge, addressed to a mesh node (including the locally attached
one).

### 15.2 `OtaState` Enum

| Value | Name | Description |
|-------|------|-------------|
| 0 | `Continue` | Update in progress — awaiting more packets |
| 1 | `Ok` | Transfer complete and verified — ready to reboot |
| 2 | `Error` | Transfer failed — abort |
| 3 | `MasterOtaRebootOnly` | Master initiated OTA complete — reboot only |

### 15.3 Flash Storage for OTA

| Parameter | Value |
|-----------|-------|
| Staging base address | `FLASH_MAP.region(RegionKind::OtaStaging).start` = `0x40000` |
| Maximum firmware size | `FW_SIZE_MAX_K = 128 KB` |
| Sectors erased for OTA | `ceil(128 / 4) = 32 sectors` (each 4 KB) |
| Firmware size field offset | `+0x18` from start of staged firmware |

### 15.4 BLE OTA Packet Format

Each OTA write to the characteristic contains:

| Offset | Size | Field | Description |
|--------|------|-------|-------------|
| 0–1 | 2 B | `index` | Packet index (little-endian) |
| 2–(N-3) | N-4 B | `data` | Firmware bytes |
| N-2, N-1 | 2 B | `crc16` | CRC-16 of `[index(2B) || data]` (little-endian) |

Packet data length = 16 bytes (BLE) or 8 bytes (UART/mesh relay).

### 15.5 OTA Completion and Verification

When the last packet is received (`cur_idx == ota_pkt_total`):

1. Read `new_fw_size` from the `OtaStaging` region start (`FLASH_MAP.region(RegionKind::OtaStaging).start`) `+ 0x18` (4 bytes, little-endian).
2. Compute `ota_pkt_total = ceil(new_fw_size / packet_len)`.
3. Verify that at least 3 packets were received.
4. All checks passed → `OtaState::Ok` → device reboots and applies the staged firmware.

**Finish handshake (GATT).** After the finish the device does not reboot at once (`ota::engine::poll_finish_handshake`, run from every connection slot). It queues `LL_TERMINATE_IND` when the central reads the OTA attribute after the finish, or by itself two seconds after the finish; six connection slots later, or four seconds after the finish at the latest, it arms the ready flag, runs the product's success indication and reboots. The upload tools read the attribute right behind the last frame, in the same connection event, so that read is handled before the last frames are drained: on the bench all 101 reads of an upload were handled with frames still staged, and none after the finish, with the firmware before and after issue 126. In practice the two-second rule ends every transfer.

**Link lost after the finish.** `ota::engine::on_link_disconnected` fails a transfer that is still running (`OtaState::Continue` → `Error`: staging erased, failure indication, reboot into the old image). A transfer that had already finished keeps its result: `Ok` arms the ready flag and applies the image. Before issue 126 every link loss was a failure, so a central that disconnected before the handshake above had run made the device erase a complete, verified image while the tool had reported success. `flash_fw.py` leaves about two seconds after its last read, which is about as long as the device needs, so this hit a few uploads in a hundred (2 of about 80 on the bench).

The firmware itself never compares versions and cannot reject a downgrade — the platform's OTA engine (§15.7; `rust/crates/tlsr8266-platform/src/ota/`) checks only the packet count and CRC. The boot copy's configuration is `tlsr8266_platform::ota::BOOT_CONFIG`, a platform `const`. The version check is entirely host-side and runs *before* the first packet is sent: the Python tools read the device version (Firmware Revision characteristic over BLE, `OTA_START_RESP` over UART) and the new version from image offset 2, then refuse to transfer when `dev_ver >= fw_ver` unless `--force` is given (`flash_fw.py`, `flash_fw_uart.py`).

### 15.6 Version Word

The version word lives at **image offset 2**, not at `+0x18`: the HAL's `rt` module (`rust/crates/tlsr8266-hal/src/rt/mod.rs`) emits a 2-byte `b __reset` at offset 0 and the `.word (BUILD_VERSION)` immediately after it, so for the staged image the address is the `OtaStaging` region start `+ 2` (`+0x18` holds `new_fw_size`). The bit layout:

| Bit | Name | Description |
|-----|------|-------------|
| 31 | — | Always `0`; older 16 MHz firmware set it and host tools mask it |
| 30–0 | Version number | Monotonically increasing build number |

Bit 31 no longer encodes the crystal: one image serves both speeds, so the firmware writes a plain build number with the bit clear. Host tools still mask it (`VERSION_MASK` = `0x7FFF_FFFF`) when comparing versions, so a deployed 16 MHz device whose header has the bit set accepts the universal image without any override. The host tools' `--force` flag bypasses that host-side version number comparison.

### 15.7 Write Retry, Session Start and Boot-Time Staging Cleanup

**Device-side write retry.** The OTA characteristic is write-without-response, so the peer never learns that a chunk failed to store and cannot retransmit it. The device therefore retries a failed verified write itself: `MAX_WRITE_ATTEMPTS` = 3 attempts in total (the first plus two retries), always against the same staging address (`ota::engine::process_chunk`). The mesh and UART adapters share the same engine and so the same retry. The *engine accepted index* is published only after a write has verified, and the retries run inside one call, so they do not extend the 30 s supervision timeout. Exhausting all three attempts finishes the session as `OtaState::Error`: staging is erased and the device reboots. The retry cannot repair a write onto bytes that were not erased, or one that cleared a wrong bit, because NOR flash can only clear bits. It recovers only transient faults, such as a program that did not land or a read-back glitch. Two RTT counters, `ota verify fail:` (failed attempts) and `ota write retry:` (attempts after the first), report these events from the main loop.

**Session start and the receive window.** The first OTA write starts the session (window claim and reset, cursor reset, product event), which takes about 1 ms: longer than one packet time. The central is already sending the next chunks behind it. While the ATT server still ran inside the RF RX interrupt, chunks 1 and 2 were acknowledged by the radio and then lost, the drain saw index 0 followed by index 3, and the transfer failed with `OtaState::Error` at its very start, in about one upload in three (33–40% of session starts on the bench). The radio now holds the chunks of a connection event in its receive ring and runs the ATT server on them after the receive window has closed (§5.3), so `ota::gatt::on_write` needs no special handling: all chunks of the first event are staged, in order, before the drain runs. Because deployed firmware still has the defect, the host tool reads the OTA characteristic once after the first chunk (`docs/ble.md`), which keeps other chunks out of that chunk's connection event.

**Clean session start.** Starting a GATT OTA session puts the write cursor (`0`), the engine accepted index (`0xffff`) and the mesh monotonicity cursor (`u16::MAX`) back to their boot values before the first frame is processed. The diagnostic counters are run totals and are not cleared. The two indices are distinct: the engine accepted index decides which packet index is next, and the mesh monotonicity cursor is owned by the mesh adapter.

**Boot rule.** At boot, `ota::check_ota_area_startup()` reads the ready flag (`0x3F000`) first:

| Ready flag | Boot action |
|------------|-------------|
| Unarmed (not `0xA5`) | Full blank-scan of the 32 staging sectors; erase every sector that is not entirely `0xFF` (or cannot be read), one sector at a time |
| Armed (`0xA5`) | Nothing is scanned or erased: a complete staged image is waiting for the boot copier |
| Unreadable | Treated as armed: no erase, because erasing could destroy a pending image |

The boot copier disarms the flag with `0x00` before it reboots, so the next boot erases the copied image once.

**Measured flash timings** (one board, whose runtime banner reports a 16 MHz crystal and whose probe `info` reports 12 MHz; 4 Mbit GD25D40-class part, JEDEC `0x514013`; measured on target with `clock_time()`):

| Operation | Time |
|-----------|------|
| One 4 KiB sector erase | ~31 ms |
| Full 128 KiB blank-scan (256-byte pages) | ~171 ms |
| Erase all 32 sectors | ~0.9–1.0 s |

These are typical figures. The datasheet maxima are much larger (a sector erase can take 300–400 ms), so nothing may depend on the measured values. No second board with a physically different crystal was measured; flash timing should not depend on the crystal, since the system clock is 32 MHz either way.

---

## 16. AES / Cryptography Hardware

### 16.1 Registers

| Register | Address | Width | Description |
|----------|---------|-------|-------------|
| `reg_aes_ctrl` | `0x540` | 8-bit | Control register: bit 0 = direction (0=encrypt, 1=decrypt); bit 2 = done flag (read; set by hardware when operation completes) |
| `reg_aes_data` | `0x548` | 32-bit | Single auto-advancing 32-bit FIFO register. Each write shifts in one word of source data; each read shifts out one word of result data. The address does **not** increment — the register itself advances its internal pointer automatically. |
| `reg_aes_key[i]` | `0x550 + i` | 8-bit | Key byte `i` (write only; 16 bytes, i = 0–15) |

> **Caution:** The `reg_aes_data` register is a FIFO, **not** an addressable array. Do not construct indexed addresses from 0x548. Writing 4 consecutive 32-bit values to address 0x548 loads all 16 bytes of source data; reading 4 consecutive 32-bit values from address 0x548 retrieves the 16-byte result.

### 16.2 Low-Level AES Procedure (`aes_ll_encryption`)

```
Input:  key[16], source[16], direction ∈ {Encrypt=0, Decrypt=1}

1. Write direction bit to reg_aes_ctrl (0x540).

2. Write key bytes in REVERSED order (key[15] → index 0, key[0] → index 15):
     for i in 0..16: reg_aes_key[i] = key[15 - i]

3. Write source data as four big-endian 32-bit words in REVERSE index order.
   The hardware expects word index 3 first, word index 0 last:
     for i in [3, 2, 1, 0]:
         word = u32::from_be_bytes(source[i*4 .. i*4+4])
         write_u32(reg_aes_data /*0x548*/, word)

   (The FIFO auto-advances after each 32-bit write; do not change the address.)

4. Poll reg_aes_ctrl (0x540) until bit 2 (0x04) is set (done flag).

5. Read result as four 32-bit LE words in FORWARD index order:
     for i in 0..4:
         word = read_u32(reg_aes_data /*0x548*/)
         result[i*4]   = (word >>  0) & 0xFF  // little-endian byte extraction
         result[i*4+1] = (word >>  8) & 0xFF
         result[i*4+2] = (word >> 16) & 0xFF
         result[i*4+3] = (word >> 24) & 0xFF

6. Return result[16].
```

**Latency:** Typically completes within a few microseconds at 32 MHz.

### 16.3 ATT-Level Wrappers

| Function | Operation | Post-processing |
|----------|-----------|-----------------|
| `aes_att_encryption(key, src)` | `aes_ll_encryption(Encrypt)` | Byte-reverse the 16-byte result |
| `aes_att_decryption(key, src)` | `aes_ll_encryption(Decrypt)` | Byte-reverse the 16-byte result |
| `encode_password(pwd)` | `aes_att_encryption(GLOBAL_KEY, pwd)` | Password obfuscation for flash storage |
| `decode_password(pwd)` | `aes_att_decryption(GLOBAL_KEY, pwd)` | Password de-obfuscation on load |

The global password encryption key is `MESH_PWD_ENCODE_SK = "0123456789ABCDEF"` (16 ASCII bytes).

### 16.4 Packet Encryption (`aes_att_encryption_packet`)

Implements AES-CCM-like authenticated encryption:

1. **Phase 1 — Counter (CTR) mode decryption/encryption** of packet payload.
2. **Phase 2 — CBC-MAC (MIC) generation** over the plaintext payload using the same key and IV.

The IV is constructed from fields within the packet header. The 4-byte MIC is appended to or stripped from the packet.

---

## 17. Flash Storage

### 17.1 Flash Address Map

| Address | Size | Region (`tlsr8266_platform::config::FLASH_MAP`) | Contents |
|---------|------|--------|----------|
| `0x40000` | 128 KB | `RegionKind::OtaStaging` | OTA staging area for new firmware |
| `0x76000` | 4 KB | `RegionKind::Mac` | Device BLE MAC address |
| `0x77000` | 4 KB | `RegionKind::Pairing` | Mesh credentials (wear-leveled, 64-byte slots) |
| `0x78000` | 4 KB | `RegionKind::Product` | Luminosity / brightness state |
| `0x79000` | 4 KB | `RegionKind::DeviceGroup` | Mesh group address list (max 0x1000 B / 2048 entries) |
| `0x7A000` | 4 KB | `RegionKind::ResetCount` | Reset counter (used for factory reset detection) |
| `0x7B000` | 4 KB | `RegionKind::Panic` | Panic / crash information |

### 17.2 Pairing Sector Layout (`0x77000`, 4 KB)

The pairing sector is divided into **64-byte slots** for wear-leveling. The active slot is tracked by `FLASH_CONFIGURATION_INDEX` (offset within the sector). When the index reaches the end of the sector it wraps and the sector is erased.

Within each 64-byte slot:

| Slot Offset | Size | Symbol | Contents |
|-------------|------|--------|----------|
| `+0x00` | 16 B | `OFFSET_HEADER` | Validity header (`PAIR_VALID_FLAG = 0xFA` at byte 0) |
| `+0x10` | 16 B | `OFFSET_NAME` | Mesh network name (null-padded) |
| `+0x20` | 16 B | `OFFSET_PASSWORD` | Mesh password (AES-encoded with `MESH_PWD_ENCODE_SK`) |
| `+0x30` | 16 B | `OFFSET_LTK` | Long-term key (plaintext) |

A slot is valid if its header byte equals `PAIR_VALID_FLAG (0xFA)`. On load (`pair_load_key`), the sector is scanned from the beginning to find the latest valid slot.

### 17.3 Default Credentials

| Parameter | Default Value |
|-----------|---------------|
| Mesh name | `"out_of_mesh"` |
| Mesh password | `"123"` |
| Mesh LTK | `[0x00, 0x00, ..., 0x00]` (16 zero bytes) |
| Device name (GATT) | `"Telink tLight"` |
| Vendor ID | `0x0211` |

---

## 18. Timing Reference

### 18.1 System Clock

| Parameter | Value | Notes |
|-----------|-------|-------|
| System clock (`CLOCK_SYS_CLOCK_HZ`) | 32 MHz | Post-PLL |
| PLL clock (`CLOCK_PLL_CLOCK`) | 192 MHz | PLL oscillator |
| `CLOCK_SYS_CLOCK_1US` | 32 ticks | Ticks per microsecond |
| `CLOCK_SYS_CLOCK_1MS` | 32,000 ticks | Ticks per millisecond |
| `CLOCK_SYS_CLOCK_1S` | 32,000,000 ticks | Ticks per second |
| `CLOCK_SYS_CLOCK_4S` | 128,000,000 ticks | 4-second overflow guard |
| Max addressable interval (ms) | `u32::MAX / 32000 ≈ 134,217` ms | ~134 s |

### 18.2 BLE Connection Timing

All connection timing is expressed in units of **1250 µs** (one BLE slot = 1250 µs = 40,000 ticks at 32 MHz).

| Parameter | Formula | Example |
|-----------|---------|---------|
| Connection interval | `interval × 1250 µs` | `interval=20` → 25 ms |
| Window offset | `(woffset + 1) × 1250 µs` | `woffset=4` → 6250 µs |
| Window size | `(wsize × 1250 + 1100) µs` | `wsize=1` → 2350 µs |
| Timing correction — early threshold | `700 µs` | Advance by 200 µs |
| Timing correction — late threshold | `1100 µs` | Retard by 200 µs |
| Timing correction step | `200 µs` | Applied per event |
| Connection param update delay | `UPDATE_CONNECT_PARA_DELAY_MS × 1000 µs` | Implementation-specific |
| Latency constraint | `latency × interval × 2 ≤ interval × 8` | Simplified: `latency ≤ 4` |
| Supervision timeout (LL default) | 1000 ms | Set on receiving `0x02` LL control |

### 18.3 Advertising Timing

| Parameter | Value | Notes |
|-----------|-------|-------|
| ADV channel sequence | 37 → 38 → 39 | Fixed BLE primary advertising channels |
| IRQ timer source | Timer 1 | `FLD_IRQ::TMR1_EN`, forwarded to `Product::on_irq` |
| RF IRQ source | ZigBee/BLE RT | `FLD_IRQ::ZB_RT_EN` |

### 18.4 OTA Timing

| Parameter | Value |
|-----------|-------|
| BLE OTA packet data size | 16 bytes |
| Over-mesh OTA packet data size (also the size the UART `0x02` bridge carries) | 8 bytes |
| UART baud rate | 115,200 |
| UART ACK timeout | 200 ms |
| Max UART retries per packet | 100 |

---

## 19. Mesh Protocol Overview

The TLSR8266 firmware implements a **proprietary flooding mesh** layered on top of the BLE RF hardware. It is entirely distinct from Bluetooth Mesh (SIG specification) and has no compatibility with it. The same 2.4 GHz radio is shared between BLE advertisements, BLE connections, and mesh packet relay, with a cooperative state machine controlling which role is active at any time.

### 19.1 Protocol Philosophy

| Property | Value |
|----------|-------|
| Transport | BLE RF hardware (same radio, same modulation) |
| Topology | Flat flooding — every node repeats every packet |
| Addressing | 1-byte node address (1–254); `0xFF` = broadcast |
| Security | AES-128 encryption per packet when `SECURITY_ENABLE` is set |
| Access code | Derived from mesh name + password; hardware-level network isolation |
| Vendor ID | 16-bit constant (`VENDOR_ID`) included in every mesh command |

All mesh nodes are peers. There is no designated coordinator, router, or gateway. A smartphone connects to whichever node is in range and issues commands; that node relays the command across the mesh via flooding.

### 19.2 Key Constants

| Constant | Value | Location | Meaning |
|----------|-------|----------|---------|
| `SYS_CHN_LISTEN` | `[2, 12, 23, 34]` | `rust/crates/tlsr8266-radio/src/ble/flash_config.rs` | BLE data channels used for mesh RX/TX |
| `SYS_CHN_ADV` | `[0x25, 0x26, 0x27]` | `rust/crates/tlsr8266-radio/src/ble/flash_config.rs` | BLE advertising channels (37, 38, 39) |
| `ADV_INTERVAL2LISTEN_INTERVAL` | `4` | `rust/crates/tlsr8266-radio/src/types.rs` | Advertise every 4th listen cycle |
| `ONLINE_STATUS_INTERVAL2LISTEN_INTERVAL` | `8` | `rust/crates/tlsr8266-radio/src/types.rs` | Send online status every 8th cycle |
| `MESH_LISTEN_INTERVAL_US` | `100_000` (100 ms) | `rust/crates/tlsr8266-radio/src/irq/mesh.rs` | Duration of one listen cycle |
| `BRIDGE_MAX_CNT` | `8` | `rust/crates/tlsr8266-radio/src/types.rs` | Maximum relay hops per packet |
| `ONLINE_STATUS_TIMEOUT` | `3000` ms | `rust/crates/mesh-protocol/src/platform.rs` | **Floor** for the cadence-derived offline deadline; the deadline is `max(floor, ceil((M-1)/5) × 250 ms × 4)` (`mesh_status_timeout_ms`, e.g. 8 s at M=40, 13 s at M=64) |
| `MESH_PAIR_CMD_INTERVAL` | `500` ms | `rust/crates/tlsr8266-platform/src/mesh/repair/fsm.rs` | Interval between mesh-pair credential frames |
| `MESH_PAIR_TIMEOUT` | `10` s | `rust/crates/tlsr8266-platform/src/mesh/repair/fsm.rs` | Total time allowed to complete re-pairing |
| `MESH_NODE_MAX_NUM` | `64` | `rust/crates/mesh-protocol/src/platform.rs` (status table in `rust/crates/tlsr8266-platform/src/mesh/node/mod.rs`) | Maximum nodes tracked in status table |

### 19.3 Channel Strategy

Mesh packets are transmitted on **BLE data channels** (not advertising channels), specifically the four channels `[2, 12, 23, 34]`. This avoids the congested advertising channels (37/38/39) and allows the radio to listen for mesh traffic even when BLE advertising or connection events are not in progress.

```
BLE Advertising channels: 37 (0x25), 38 (0x26), 39 (0x27)  — used by BLE adv only
Mesh data channels:         2,        12,        23,        34 — used by mesh TX and RX
```

When transmitting a mesh packet, the firmware iterates over **all four** mesh channels in a random order, transmitting the packet on each. This ensures reception by all neighbours regardless of which channel they are currently listening on.

---

## 20. RF Hardware Configuration for Mesh

The same RF peripheral used for BLE is reconfigured on-the-fly when switching between BLE and mesh operation. The key differences are:

| Parameter | BLE Advertising | BLE Connected | Mesh |
|-----------|-----------------|---------------|------|
| Access code | Standard BLE preamble AC | Standard BLE connection AC | `PAIR_AC` (derived from credentials) |
| CRC | `rf_set_ble_crc_adv()` | Connection CRC | `rf_set_ble_crc_adv()` |
| Channel | 37 / 38 / 39 | Negotiated data channel | `SYS_CHN_LISTEN[cycle % 4]` |
| RF mode | TX (adv) | RX + TX | RX (listen), then SRX2TX (transmit) |
| Encryption | None at RF layer | BLE LL encryption | AES-128 at application layer |

### 20.1 Mesh RX Configuration

`configure_rf_for_mesh_listening()` (`irq/mesh.rs`):

```
rf_stop_trx()                                   // halt any ongoing operation
rf_set_ble_access_code(PAIR_AC.get())           // filter to this mesh network only
rf_set_ble_crc_adv()                            // use advertising CRC format
rf_set_ble_channel(SYS_CHN_LISTEN[cycle % 4])  // select channel in round-robin
rf_set_rxmode()                                 // enable receiver
BLE_PERIPHERAL_LINK_STATE = Mesh               // update state flag
```

The channel index (`MESH_LISTEN_CYCLE_COUNT`) advances by 1 each listen cycle, causing the device to rotate through all four mesh channels over successive 100 ms windows.

### 20.2 Mesh TX Configuration

`send_mesh_msg_iteration()` (`mesh/mod.rs`) — called from the async mesh TX task:

```
// Pick a random starting channel (XOR of system tick and hardware RNG)
start_chan_idx = (read_reg_system_tick() ^ read_reg_rnd_number()) as usize

for channel_index in start_chan_idx .. start_chan_idx + 4:
    loop:                                       // start_mesh_tx(), one critical section
        if !receive_window_open():
            rf_set_tx_rx_off()
            rf_set_ble_access_code(PAIR_AC.get())
            rf_set_ble_crc_adv()
            rf_set_ble_channel(SYS_CHN_LISTEN[channel_index % 4])
            rf_start_srx2tx(packet_addr, now + 30 µs)   // simultaneous RX+TX mode
            break
        Timer::after(5 ms).await                // a BLE receive window is open: wait
    Timer::after(600 µs).await                  // wait for TX to complete

if !receive_window_open():
    rf_set_rxmode()   // return to receive after all channels transmitted
```

The random start channel and 600 µs inter-channel gap ensure that each transmission completes before the next begins, and the random starting point reduces the probability that two nodes collide on the same channel sequence.

**BLE has priority over mesh transmit** (`start_mesh_tx` in `rf/drv_8266.rs`, issue 126). In a connection event the radio belongs to the link: it receives and acknowledges the central's packets in hardware and holds them in the receive ring until the window closes (§5.3). A mesh transmission started there would end the event in the middle and leave the radio listening on a mesh channel while the link layer still treats what arrives as connection data. So the transmitter asks `receive_window_open()` before each channel, in the same critical section as the radio sequence, and sleeps 5 ms when a window is open or opens within a millisecond. The one-millisecond lead is what lets a transmission that starts just before a window finish before it opens. After the last channel the radio is put back into receive mode only when no window is open; a connection event returns it to mesh listening itself when it closes.

What this costs: a mesh frame is late by up to 5 ms for every receive window it meets, per channel. The window flag is up for about 4 ms per connection interval (10 ms during a GATT OTA). At the bench's 48.75 ms interval that is under a tenth of the time, and small against the 0–8 ms random retransmit spacing. At the shortest connection intervals (7.5–10 ms) a window is open about half the time, so mesh frames of a connected node go out correspondingly later and its mesh throughput drops, most of all during a GATT OTA at such an interval. The re-check granularity is the fixed 5 ms sleep, so at intervals that are multiples of 5 ms (or 7.5 ms against the 10 ms OTA window) consecutive sleeps can line up with consecutive windows and defer a channel several times running; the lamp's command-task wait (§5.3) has the same granularity. None of this is measured: the bench central uses 48.75 ms, and 7.5–15 ms intervals are untested. Only the node holding the connection is affected, and only while it is connected. The cost was accepted by the maintainer.

Measured on the bench (16 MHz board, 48.75 ms interval): the UART host made the node transmit mesh frames continuously (commands to a device address no node has, about 13 000 channel starts per run) while a central sent bursts of 800 numbered writes.

| Image | Channel starts inside a receive window | Writes lost | Writes delivered twice |
|---|---|---|---|
| Guard neutralised (the transmit as it was) | 5 308 of 59 260 (9%) | 0 of 3 200 | 7 of 3 200 |
| Guard | none; 3 209 of 77 484 starts deferred (4%) | 0 of 4 800 | 0 of 4 800 |

So the unguarded transmit lost nothing that had been acknowledged, but writes got past the link layer's duplicate filter. The likely path, not traced packet by packet: the transmission ends the connection event before the acknowledgement of the last packet has gone out, so the central sends that packet again; meanwhile the radio listens on a mesh channel with the link still in its receive window, what it receives there goes through the connection-data path (about 100 rejected receptions per run against 40 with the guard), and the retransmission is then not recognised as one. Without forced mesh traffic none of this showed: in the ordinary bench runs a connected node makes few mesh transmissions or none, and none was ever deferred.

### 20.3 Retransmission

After transmitting on all four channels, if the packet's `send_count` is nonzero, the packet is re-queued with:

```
delay = 8000 - (((tick ^ rnd) % 16) * 500)   // 0–8000 µs random backoff
send_count -= 1
```

This adds up to 8 ms of random jitter between retransmissions, preventing synchronised collisions when multiple nodes relay the same packet simultaneously.

### 20.4 Access Code Derivation

`access_code(name, pass)` (`tlsr8266-radio` `ble/flash_config.rs`, a stateless RF derivation; the platform `mesh::security` owns the current value and calls it):

```
Stage 1 — AES encryption:
    key       = pass[0..16] (zero-padded)
    plaintext = name[0..16] (zero-padded)
    result    = AES-128-ECB(key=pass, plaintext=name)
    candidate = result[0]  (first 32 bits)

Stage 2 — Consecutive-bit limiting:
    Scan the 32-bit candidate for runs of identical bits longer than 6.
    Flip bits to break up runs > 6 consecutive identical bits.

Stage 3 — Bit density validation:
    Using test patterns 0xAAAAAAAA then 0x55555555,
    if fewer than 3 bits match, XOR lower byte with 0xFF.
    This ensures sufficient bit transitions for reliable radio sync.
```

The resulting 32-bit value is stored in `PAIR_AC` and loaded into the RF access code register. All nodes in the same mesh network derive the same access code from the shared name and password — the RF hardware will **reject at silicon level** any packet whose preamble does not match `PAIR_AC`. Devices on different networks are invisible to each other.

---

## 21. BLE / Mesh Coexistence — State Machine

### 21.1 `RfOperationState` Enum

The global `CURRENT_RF_STATE` variable (type `RfOperationState`) controls which handler the system-timer IRQ invokes. This is **distinct** from `BLE_PERIPHERAL_LINK_STATE` (type `BlePeripheralLinkState`) which controls packet-reception dispatch (see §7.1). Both variables coexist and must be kept consistent.

`RfOperationState` has **no explicit discriminant values** — the compiler assigns sequential integers:

| Variant | Compiler Value | Role in system-timer IRQ dispatch |
|---------|---------------|----------------------------------|
| `Idle` | 0 | No RF operation; IRQ does nothing |
| `Advertising` | 1 | Transmit ADV_IND on channels 37/38/39, then enter `MeshListening` |
| `Connected` | 2 | Run BLE connection event; bridge commands to mesh |
| `Receiving` | 3 | Configure RX window for next connection event |
| `MeshListening` | 4 | Listen on mesh channel; periodically enter `Advertising` |

Compare with `BlePeripheralLinkState` which uses **explicit non-sequential discriminants**: Disconnected=0, Advertising=1, Mesh=4, Connected=5, Receiving=7 (values 2, 3, 6 are invalid gaps).

### 21.2 State Transition Diagram

```
                      ┌─────────────────────────────────────────┐
                      │              Power-on / Reset            │
                      └────────────────────┬────────────────────┘
                                           ▼
                                   ┌───────────────┐
                              ┌───►│ MeshListening │◄───────────────────┐
                              │    └───────┬───────┘                    │
                              │            │ every 4th cycle            │
                              │            │ (ADV_INTERVAL2LISTEN = 4)  │
                              │            ▼                            │
                              │    ┌───────────────┐                    │
                              │    │  Advertising  │                    │
                              │    └───────┬───────┘                    │
                              │            │ connection request          │
                              │            │ received                    │
                              │            ▼                            │
                              │    ┌───────────────┐   disconnect       │
                              └────│   Connected   │────────────────────┘
                                   └───────────────┘
```

### 21.3 Timing Ratios

The listen cycle counter (`MESH_LISTEN_CYCLE_COUNT`) increments each 100 ms window:

```
cycle % 4 == 0  →  Advertising window (BLE adv packets transmitted)
cycle % 8 == 0  →  Online status broadcast via mesh (in addition to advertising)
other cycles    →  Pure mesh listening
```

Concrete timing with default 100 ms listen interval:

| Event | Period |
|-------|--------|
| Mesh listen window | 100 ms |
| BLE advertising opportunity | 400 ms |
| Online status broadcast | 800 ms |

### 21.4 Advertising Window Randomisation

When transitioning to the `Advertising` state, the IRQ timer is randomised to prevent all nodes from advertising simultaneously:

```rust
write_reg_system_tick_irq(
    (((read_reg_system_tick() ^ read_reg_rnd_number() as u32) & 0x7fff)
        * CLOCK_SYS_CLOCK_1US
    + read_reg_system_tick_irq()),
);
```

The `& 0x7fff` mask caps the random offset at 32,767 µs (~32 ms), spreading advertising events across a 32 ms window to reduce collision probability in dense deployments.

### 21.5 Connected State — Mesh Bridge

When a BLE connection is active (`Connected` state), the device acts as a bridge: commands received over BLE GATT are translated to mesh packets and relayed across the mesh network via `tx_packet_bridge()`.

```
Smartphone ──(BLE GATT write)──► Connected node
                                         │
                                  app_bridge_cmd_handle()
                                         │
                                  Adaptive relay delay:
                                  relay_time = min(
                                    (elapsed_us + 500) >> 10,
                                    255
                                  )
                                         │
                                  queues::enqueue_mesh_tx()
                                         │
                              ┌──────────┴──────────┐
                              ▼                     ▼
                         Node 0x02            Node 0x03
                              │                     │
                         (relay)               (relay)
                              │                     │
                         Node 0x04 ──── ... ──── Node 0x1F
```

`tx_packet_bridge()` also manages the periodic online status broadcast when the device is connected, using the same `ONLINE_STATUS_INTERVAL2LISTEN_INTERVAL` ratio.

---

## 22. Mesh Packet Format

### 22.1 `MeshPkt` Structure (48 bytes)

```
Offset  Size  Field           Description
──────  ────  ─────────────── ────────────────────────────────────────────
 0       10   head            PacketL2capHead (DMA len, type, rf_len, l2cap, chan_id)
10        2   src_tx          Address of the node that most recently transmitted this packet
12        1   handle1         Flag byte (bit 7 = encrypted when SECURITY_ENABLE)
13        3   sno             Sequence number (24-bit, little-endian)
16        2   src_adr         Originating node address
18        2   dst_adr         Destination address (0xFFFF = broadcast)
20        1   op              Opcode (with 0xC0 ORed in for mesh commands)
21        2   vendor_id       Vendor identifier (VENDOR_ID constant)
23       10   par             Application parameters (command-specific)
33        5   internal_par1   Internal relay parameters (see §22.2)
38        1   ttl             Time-to-live / hop counter
39        4   internal_par2   Internal relay parameters (extended)
43        5   no_use          Padding (must be 48 bytes total for DMA TX address alignment)
```

Total: 48 bytes. Verified at compile time: `const_assert!(size_of::<MeshPkt>() == 48)`.

### 22.2 `internal_par1` Field Layout

| Index | Constant | Meaning |
|-------|----------|---------|
| `[0]` | `INTERNAL_PAR_STATUS_DATA` | Status/response data |
| `[1]` | `INTERNAL_PAR_PACKET_FORMAT_MODE` | Packet format mode indicator |
| `[2]` | `INTERNAL_PAR_RETRANSMIT_COUNT` | Remaining relay hops (decrements at each node) |
| `[3]` | `INTERNAL_PAR_SEND_ACK` | `1` = destination should send an acknowledgement |
| `[4]` | (reserved) | Reserved |

### 22.3 `par` Field (Application Parameters)

The `par[10]` field is overlaid with application-layer fields when viewed as `PacketAttValue.val`:

```
val[0..2]   op[0..2]          Opcode bytes (op | 0xC0, vendor_id_lo, vendor_id_hi)
val[3..12]  params[0..9]      Command-specific parameters
val[13]     PKT_VAL_MAC_APP_TTC           Time-to-complete / status field
val[14]     PKT_VAL_MAC_APP_HOP_COUNT     Mesh hop counter
val[15]     PKT_VAL_MAC_APP_RESPONSE_TYPE Response type (GET_STATUS, GET_GROUP, etc.)
val[16]     PKT_VAL_MAC_APP_LINK_INTERVAL BLE connection link interval
val[17]     PKT_VAL_MAC_APP_RELAY_TIMING  Relay timing (congestion control, units = 1024 µs)
```

### 22.4 Sequence Number

The 24-bit `sno` field is used for **duplicate suppression**. When a node receives a mesh packet, it checks whether it has already processed a packet with this `(src_adr, sno)` pair. If so, it discards the packet. This prevents the flooding from looping indefinitely.

Sequence numbers are generated as:

```rust
cmd_sno = clock_time() + DEVICE_ADDRESS as u32
```

### 22.5 Routing and Flooding

There is no routing table. Every node that receives a packet and passes duplicate-suppression **re-queues it for transmission** on all four mesh channels. Propagation is therefore a flood that terminates naturally via:

1. `INTERNAL_PAR_RETRANSMIT_COUNT` reaching zero (counts down at each relay hop)
2. Duplicate suppression (each node processes each SNO only once)
3. `BRIDGE_MAX_CNT = 8` — hard cap on relay count per packet

---

## 23. Mesh Command Opcode Reference

Mesh opcodes are partitioned by owner in `rust/crates/mesh-protocol/src/`: the deployed platform opcodes (pairing, administration, OTA, link-level reports) in `legacy/platform.rs` (`mesh_protocol::legacy::platform`), the lamp-only opcodes in `legacy/light.rs` (`mesh_protocol::legacy::light`), and the product-neutral envelope facts in `platform.rs` (`mesh_protocol::platform`). The radio crate no longer re-exports any of them; consumers import the owning module directly, and the platform is gate-forbidden from naming `legacy::light`. Commands are transmitted as `op | 0xC0` in the packet opcode byte to distinguish them from BLE ATT opcodes.

| Constant | Hex | Direction | Description |
|----------|-----|-----------|-------------|
| `LGT_CMD_NOTIFY_MESH` | `0x02` | Node → App | Mesh notification / status event |
| `LGT_CMD_MESH_PAIR` | `0x09` | Node → Node | Credential distribution during re-pairing |
| `LGT_CMD_LIGHT_ONOFF` | `0x10` | App → Node(s) | Turn light on or off |
| `LGT_CMD_LIGHT_STATUS` | `0x1B` | Node → App | Report current light status |
| `LGT_CMD_KICK_OUT` | `0x23` | App → Node | Remove node from mesh (factory reset) |
| `LGT_CMD_START_OTA_REQ` | `0x24` | App → Node | Begin OTA firmware update |
| `LGT_CMD_START_OTA_RSP` | `0x25` | Node → App | Confirm OTA session started |
| `LGT_CMD_TRANSFER_OTA_DATA` | `0x26` | App → Node | OTA data chunk (8 bytes) |
| `LGT_CMD_END_OTA_REQ` | `0x28` | App → Node | Signal end of OTA data |
| `LGT_CMD_END_OTA_RSP` | `0x29` | Node → App | Confirm OTA complete |
| `LGT_CMD_SET_LIGHT` | `0x30` | App → Node(s) | Set light brightness/colour/CT |
| `LGT_CMD_SET_DEV_ADDR` | `0x08` | App → Node | Assign mesh node address |
| `LGT_CMD_CONFIG_DEV_ADDR` | `0x0A` | App → Node | Configure device address with validation |
| `LGT_CMD_SET_MESH_INFO` | `0xC0` | Internal | Reload mesh credentials; clear online status |
| `LGT_CMD_DEL_PAIR` | `0xC1` | App → Node | Delete pairing, revert to default mesh |
| `LGT_CMD_MESH_CMD_NOTIFY` | `0x05` | Internal | Internal notification relay |

The platform reserves the 24 opcodes in `RESERVED_MESH_OPS`
(`legacy/platform.rs`). `Product::on_mesh` never receives one, and a product
reply carrying one is refused:

| Opcode | Owner | Meaning |
|--------|-------|---------|
| `0x00` | platform | Malformed bridge command / re-pair confirm broadcast |
| `0x02` | platform | Mesh notification |
| `0x09` | platform | Mesh re-pair |
| `0x0A` | platform | Mesh command notify |
| `0x14` | platform | Group query response 1 |
| `0x15` | platform | Group query response 2 |
| `0x16` | platform | Group query response 3 |
| `0x17` | platform | Group add/remove |
| `0x1D` | platform | Group query |
| `0x20` | platform | Device address assign |
| `0x21` | platform | Device address response |
| `0x23` | platform | Kick-out (factory reset) |
| `0x24` | platform | OTA start request |
| `0x25` | platform | OTA start response |
| `0x26` | platform | OTA data request |
| `0x27` | platform | OTA data response |
| `0x28` | platform | OTA end request |
| `0x29` | platform | OTA end response |
| `0x2A` | platform | User-notify request |
| `0x2B` | platform | User-notify response |
| `0x31` | platform | Set MAC |
| `0x32` | platform | Power-on report |
| `0x34` | platform | Panic report |
| `0x35` | platform | Acknowledgement |

`0x1A` (status read) and `0x1B` (status reply) are not reserved: they stay
product opcodes, and a product must use different opcodes for a request and its
reply. Every other value in `0x00..=0x3F` is free for products.

Commands directed at `dst_adr = 0xFFFF` target all nodes (broadcast). Commands with a specific `dst_adr` are still flooded by intermediate nodes but only acted upon by the matching node.

---

## 24. Mesh Node Status Propagation

### 24.1 `MeshNodeStValT` (4 bytes)

Each node maintains a 4-byte status record:

```
Offset  Size  Field    Description
──────  ────  ──────── ─────────────────────────────
 0       1    dev_adr  Mesh node address (1–63)
 1       1    sn       Status sequence number
 2       2    par      Parameters: par[0]=lumen, par[1]=reserved
```

### 24.2 `MeshNodeStT` — Full Status Entry (5 bytes)

The runtime table stores each node's status with a saturating per-sweep age counter:

```
Offset  Size  Field  Description
──────  ────  ─────  ─────────────────────────────────────────
 0       1    miss   Sweep age: 0 = offline/never seen, >=1 = online, age = miss-1 sweeps
 1       4    val    MeshNodeStValT (dev_adr, sn, par)
```

The all-zero struct means offline, so the table stays in `.bss` and needs no runtime fill. `is_online(node)` is simply `miss != 0`. `mesh_node_flush_status()` runs at most once per `MESH_STATUS_SWEEP_MS` (500 ms) and increments every online remote's `miss` by one; when `miss > mesh_status_offline_sweeps(M)` the node is set to `miss = 0` and reported offline. Any observation (new node, accepted update, keep-alive, self status update) resets `miss` to 1.

```
mesh_status_offline_sweeps(M) = clamp(ceil(mesh_status_timeout_ms(M) / 500), 1, 254)
mesh_status_timeout_ms(M)     = max(3000, ceil((M-1)/5) × 250 × 4) ms
```

The deadline is derived from the status-broadcast cadence so it always exceeds the round-robin sweep period of a relayed node (a fixed 3 s would be shorter than the sweep at 40–64 nodes). The `1..=254` clamp guarantees an online `miss` (which starts at 1 and increments once per sweep) is reset to 0 before it can wrap.

### 24.3 Status Update Algorithm

`mesh_node_update_status()` processes incoming `MeshNodeStValT` records:

```
For each incoming node record:
  1. If dev_adr == self address: skip (no self-update)
  2. Search existing table for matching dev_adr
  3. If found:
     a. Accept update if the sn advance is plausible (<= 65)
        OR the node was offline (miss == 0)
        OR the node has been unseen longer than the escape gate
           (mesh_status_offline_sweeps(M) / 2, min 1, in sweeps)
     b. Update val; set miss = 1 (online, age 0)
     c. Set MESH_NODE_MASK bit on a par change or on revival
  4. If not found AND table not full:
     a. Allocate new entry
     b. Initialise val and miss = 1
     c. Set MESH_NODE_MASK bit
```

The 32-bit bitmask `MESH_NODE_MASK` tracks which nodes have pending status updates that need to be reported to a connected BLE master.

### 24.4 Status Report to BLE Master

`mesh_node_report_status()` is called when a BLE master queries node status:

```
For each set bit in MESH_NODE_MASK:
  1. Clear the bit (one-shot reporting)
  2. Copy MeshNodeStValT into output buffer
  3. If !is_online(node) (miss == 0), set sn = 0 in report
  4. Advance buffer pointer by MESH_NODE_ST_VAL_LEN (4 bytes)
  5. Stop if output buffer is full (chunked reporting across multiple packets)
```

### 24.5 Online Status Broadcast

`mesh_send_online_status()` is called every 8th listen cycle (every 800 ms):

```
1. Collect current status of all known nodes (mesh_node_adv_status())
2. Build a mesh packet with opcode LGT_CMD_LIGHT_STATUS
3. Inject into mesh TX queue via queues::enqueue_mesh_tx()
```

This keeps the entire mesh informed of every node's current lumen level and sequence number. Nodes receiving this broadcast update their local `MESH_NODE_ST` table via `mesh_node_update_status()`.

### 24.6 Timeout and Flush

`mesh_node_flush_status()` sweeps at most once per `MESH_STATUS_SWEEP_MS` (500 ms), gated by embassy-time `Instant`/`Duration`, and ages each online remote:

```
For node index 1..MESH_NODE_MAX:
  if is_online(node):              // miss != 0
    miss += 1
    if miss > mesh_status_offline_sweeps(M):
      miss = 0                     // mark offline
      set MESH_NODE_MASK bit       // trigger offline report (sn forced to 0)
```

`sn` is not cleared in the table; the offline report path in `mesh_node_report_status()` forces it to 0. A node is removed from the active set after the cadence-derived deadline of silence (floor `ONLINE_STATUS_TIMEOUT = 3000 ms`; 8 s at 40 nodes, 13 s at 64).

---

## 25. Mesh Provisioning (Over-Mesh Re-pairing)

### 25.1 Purpose

When the user adds a new node to an existing mesh via the mobile app, the app sends new network credentials (name, password, LTK) to the currently-connected node. That node relays the credentials across the mesh to all other nodes using the `LGT_CMD_MESH_PAIR` command sequence.

### 25.2 `MeshPairState` Enumeration

| Value | Variant | Description |
|-------|---------|-------------|
| `0` | `MeshPairName1` | First 8 bytes of the new mesh name |
| `1` | `MeshPairName2` | Second 8 bytes of the new mesh name |
| `2` | `MeshPairPwd1` | First 8 bytes of the new password |
| `3` | `MeshPairPwd2` | Second 8 bytes of the new password |
| `4` | `MeshPairLtk1` | First 8 bytes of the new LTK |
| `5` | `MeshPairLtk2` | Second 8 bytes of the new LTK |
| `6` | `MeshPairEffectDelay` | Apply credentials after a delay |
| `7` | `MeshPairEffect` | Apply credentials immediately (receive-only) |
| `8` | `MeshPairDefaultMesh` | Revert to factory default mesh credentials |

### 25.3 Credential Relay Sequence

```
App                  Connected Node              Other Nodes
 │                         │                         │
 │──LGT_CMD_MESH_PAIR ────►│                         │
 │   state=Name1            │──broadcast(Name1)──────►│
 │   data[8]=name[0..8]     │                         │ stores name[0..8]
 │                          │                         │
 │──LGT_CMD_MESH_PAIR ────►│                         │
 │   state=Name2            │──broadcast(Name2)──────►│
 │   data[8]=name[8..16]    │                         │ stores name[8..16]
 │                          │                         │
 │  (repeat for Pwd1, Pwd2, Ltk1, Ltk2)              │
 │                          │                         │
 │──LGT_CMD_MESH_PAIR ────►│                         │
 │   state=EffectDelay      │──broadcast(EffectDelay)►│
 │                          │                         │ waits MESH_PAIR_CMD_INTERVAL×2
 │                          │                         │ then calls save_effect_new_mesh()
 │                          │ calls save_effect_new_mesh()
 │                          │ • pair_save_key()
 │                          │ • rf_set_ble_access_code(new PAIR_AC)
 │                          │ • LGT_CMD_SET_MESH_INFO (clear online table)
```

Timing:
- Each credential frame is sent every `MESH_PAIR_CMD_INTERVAL = 500 ms`
- The entire sequence (6 frames) takes ~3 seconds
- `MESH_PAIR_TIMEOUT = 10 s` — if not completed, `LGT_CMD_MESH_PAIR_TIMEOUT` is fired
- After `MeshPairEffectDelay`, each node independently applies the new credentials after `MESH_PAIR_CMD_INTERVAL × 2 = 1000 ms`, staggering the network transition

### 25.4 `mesh_pair_cb()` — Receiving Credentials

Each node receiving `LGT_CMD_MESH_PAIR` calls `mesh_pair_cb(params)`:

```
params[0]    = MeshPairState variant
params[1..9] = 8 bytes of credential data
```

The state machine assembles the 16-byte name, password, and LTK from the two 8-byte halves. On `MeshPairEffectDelay`, the node schedules a call to `save_effect_new_mesh()` which:

1. Writes new credentials to flash via `pair_save_key()`
2. Regenerates `PAIR_AC` from new name+password
3. Immediately reloads the new access code into the RF hardware
4. Broadcasts `LGT_CMD_SET_MESH_INFO` to clear the network status table
5. Re-initialises the node status table (`mesh_node_table_init()`)

From this point the node is a member of the new mesh and is invisible to nodes on the old network.

Step 3 and the stale-RX clear that follows it one millisecond later (`mesh::repair::save_and_apply`) run in the main loop, usually with the provisioning phone still connected, so they can fall into a connection event. Each of the two register writes therefore closes the receive window first, in its own critical section (`with_receive_window_closed`, the pattern of `flash::erase_sector`, §5.3). Without that, the RX interrupt clear could discard a connection packet that had completed a moment before and was acknowledged by the radio 150 µs later, and the access-code write took the radio off the connection in the middle of the event. With the transceiver stopped first, nothing more is acknowledged and the central retransmits from the next connection event; the switch costs the rest of one connection event when it falls into one.

### 25.5 Default Mesh Reversion

`MeshPairDefaultMesh` causes the node to revert to the factory-default mesh credentials (stored separately as `PAIR_CONFIG_MESH_NAME` / `PAIR_CONFIG_MESH_PWD`). The delay (`params[1]` seconds) staggers the transition across the network to prevent all nodes from simultaneously losing contact with the app.

---

## 26. Over-Mesh OTA Firmware Update

When a BLE-connected node initiates OTA update for a remote (non-connected) node, it relays OTA packets through the mesh using the standard mesh flood mechanism.

### 26.1 OTA Command Sequence over Mesh

| Step | Command | Direction | Description |
|------|---------|-----------|-------------|
| 1 | `LGT_CMD_START_OTA_REQ` (`0x24`) | App → Target | Begin OTA session, specify target address |
| 2 | `LGT_CMD_START_OTA_RSP` (`0x25`) | Target → App | Confirm ready |
| 3 | `LGT_CMD_TRANSFER_OTA_DATA` (`0x26`) | App → Target | 8-byte data chunk + offset |
| 4 | `LGT_CMD_END_OTA_REQ` (`0x28`) | App → Target | Signal transfer complete |
| 5 | `LGT_CMD_END_OTA_RSP` (`0x29`) | Target → App | Confirm and schedule reboot |

Each `TRANSFER_OTA_DATA` packet carries 8 bytes of firmware data (compared to 16 bytes in direct BLE OTA, because the 10-byte `par` field is shared with mesh routing metadata).

The OTA packets are injected into the mesh flood like any other command. Intermediate nodes relay them without inspection. Only the target node (`dst_adr` match) processes the OTA payload.

### 26.2 Flash Write Target

The target node writes received OTA data to `0x40000` (OTA staging area, 128 KB max) and validates the image before rebooting into the new firmware (see §17 for full flash layout).

This is also the only OTA path a host reaches over a serial link: the UART `0x02`
bridge relays these commands into the mesh, and `flash_fw_uart.py` sends them.
There is no UART OTA transport and no separate UART OTA packet format.

---

## 27. Complete System Timing Reference (Mesh)

### 27.1 Mesh State Machine Cycle

```
Time 0ms       100ms      200ms      300ms      400ms      500ms ...
  │              │          │          │          │          │
  ├── Listen ────┼── Listen─┼── Listen─┼── Adv ───┼── Listen─┼── Listen ──►
  │  (ch 2)      │  (ch 12) │  (ch 23) │ (ch 37-39│  (ch 34) │  (ch 2) ...
  │              │          │          │  BLE adv) │          │
  │              │          │          │           │          │
  └──────────────────────── Online status (every 800ms) ─────►
```

### 27.2 Mesh TX Timing per Packet

```
Per channel (×4 channels):
  rf_set_tx_rx_off()          ~5 µs
  rf_set_ble_access_code()    ~2 µs
  rf_set_ble_crc_adv()        ~2 µs
  rf_set_ble_channel()        ~2 µs
  rf_start_srx2tx()           ~30 µs setup + packet air time
  Timer::after(600 µs)        600 µs guard
  ─────────────────────────────────────
  Per channel total:          ~640 µs

4 channels total:             ~2.56 ms
  (+ up to 5 ms for each BLE receive window a channel start meets, §20.2)

Retransmit delay (random):   0–8 ms

Per retransmit cycle:         ~2.56 + 0–8 ms
With BRIDGE_MAX_CNT=8:        ≤8 relay hops possible
```

### 27.3 Node Online Status Summary

| Parameter | Value | Derived From |
|-----------|-------|-------------|
| Status broadcast period | 800 ms | `100 ms × 8` |
| Status sweep cadence | 500 ms | `MESH_STATUS_SWEEP_MS` |
| Node timeout | derived (floor 3000 ms) | `mesh_status_timeout_ms(M) = max(3000, ceil((M-1)/5) × 250 × 4)` |
| Node timeout in sweeps | `ceil(timeout_ms / 500)`, clamped `1..=254` | `mesh_status_offline_sweeps(M)` |
| Node timeout examples | 8 s / 16 sweeps @ M=40; 13 s / 26 sweeps @ M=64 | derived |
| Re-pairing credential window | ~3 s | 6 × 500 ms frames |
| Re-pairing timeout | 10 s | `MESH_PAIR_TIMEOUT` |
| Post-credential apply delay | 1000 ms | `MESH_PAIR_CMD_INTERVAL × 2` |

---
