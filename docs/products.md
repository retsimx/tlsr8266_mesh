# Writing a product

The firmware is a platform plus a product. `tlsr8266-platform` owns everything
that is not specific to an appliance — the mesh runtime, pairing and security,
OTA, the UART bridge, the platform GATT rows, the boot order, the interrupt
fan-out, the flash map and the diagnostics — and a *product* crate supplies one
`Product` implementation, an identity, its mesh defaults, its own peripherals and
its main-task work.

This page is the product author's guide: how to create, build, test, gate and
flash a new product without reading radio or platform internals. The
`tlsr8266-platform` rustdoc is the API reference (see the [API index](#api-index)),
and every Rust excerpt below is quoted verbatim from compiled source and checked
by `sdk/tests/test_products_doc.py`. Wire bytes stay in
[ble_hardware_reference.md](ble_hardware_reference.md) and
[uart_api.md](uart_api.md); this page links to them instead of copying them.

The repository has two products:

| Product | Package | Ships |
|---|---|---|
| the lamp (`rust/src`) | `tlsr8266_mesh` | yes — this is what `make` builds |
| the two-command switch (`rust/crates/fixture-product`) | `fixture-product` | **no** — a compile- and HIL-tested proof, see [section 15](#15-the-fixture-is-a-proof-not-a-supported-appliance) |

The fixture is the executable example: it is compiled by
`cargo test -p fixture-product`, checked for `thumbv6m-none-eabi`, linked for
TC32 by `make fixture` and run on silicon by HIL stage 6. The lamp is quoted for
the three things the fixture deliberately does not do: an OTA reboot indication,
product flash storage and a product interrupt.

## 1. Ownership map

| Layer | Crate | Owns |
|---|---|---|
| radio | `tlsr8266-radio` | the RF driver, the BLE link layer, advertising and the ATT server. It is profile-agnostic: it serves a compiled attribute table and calls a backend, and never names a UUID, an opcode or a product |
| platform | `tlsr8266-platform` | the mesh runtime (router, relay, ACK/retry, queues, node table, status window), pairing, security and the 60 s login window, OTA over GATT and mesh plus the boot copier, the UART transport and bridge, GATT rows 1–28 and the validation of the product slice, the boot order, the main-loop slice, the interrupt fan-out, diagnostics (heartbeat, panic/watchdog record, RTT) and the flash map |
| product | your crate | its mesh opcodes, its UART opcodes `0x80..=0xFE`, its two status bytes, its GATT slice from handle 29, the peripherals it claims (TMR1, PWM, ADC, free GPIO pins), its identity and mesh defaults, and its main-task work and tasks |

The product never implements or calls `RadioCoexistence` or `GattBackend`. The
platform implements both, through two zero-sized adapters (`coex::PlatformRadio`
and `gatt::PlatformGatt`) that `entry!` and `runtime::start` instantiate for your
product type; nothing is constructed or stored. A product crate therefore has no
`tlsr8266-radio` dependency: everything it needs from the radio is re-exported
by the platform (`RfPower`, the `GattRead*`/`GattWrite*` request and outcome
types, `AttError` and the attribute model types).

## 2. Start a new product (checklist)

Follow these steps in order. `<name>` is your package name (for example
`walkthrough-product`) and `<stem>` the image file stem (for example
`walkthrough`).

1. **Create the crate directory** `rust/crates/<name>/` with `Cargo.toml` and
   `src/lib.rs`, `src/app.rs`, `src/config.rs`, `src/product.rs` and
   `src/version.rs`. The fixture's files in `rust/crates/fixture-product/src/`
   have this shape; sections 3, 4 and 11 quote them. The fixture also has unit
   tests in `src/product/tests.rs` and a `[lib]` section in its manifest; a new
   product does not need either.

2. **Write `src/version.rs`** with one line in exactly this form (the build
   driver and `sdk/increment_version.sh` parse it):

   ```text
   pub const BUILD_VERSION: u32 = 1;
   ```

3. **Write `Cargo.toml`.** The fixture's manifest
   (`rust/crates/fixture-product/Cargo.toml`) is the reference; a new product
   needs the same dependencies:

   ```toml
   [package]
   name = "<name>"
   version = "0.1.0"
   edition = "2021"
   publish = false

   [dependencies]
   mesh-protocol = { path = "../mesh-protocol" }
   tlsr8266-hal = { path = "../tlsr8266-hal", features = ["rt"] }
   tlsr8266-platform = { path = "../tlsr8266-platform" }
   embassy-executor = { version = "0.10", features = [] }
   embassy-time = { version = "0.5", features = ["tick-hz-32_000_000"] }

   [features]
   rtt = ["tlsr8266-platform/rtt"]
   ```

   - `tlsr8266-hal` with `features = ["rt"]` brings the reset vector, the
     pre-cache stub and the IRQ frame into the image; without it the image has
     no entry point.
   - `embassy-executor = "0.10"` is a direct dependency because `entry!` expands
     `define_platform_tasks!` inside *your* crate, and that expansion writes
     `#[embassy_executor::task]` wrappers, so the attribute's crate must resolve
     from your crate. Keep the version the platform uses (0.10).
   - `embassy-time` provides the `Timer` your main loop awaits; keep the
     `tick-hz-32_000_000` feature the rest of the workspace uses.
   - `[features] rtt` forwards to the platform, which forwards it to the HAL, so
     `--features rtt` mirrors log output into the RTT ring.
   - Do **not** add `tlsr8266-radio` or `tlsr8266-pac`: a product reaches the
     radio only through the platform, and the layering gate rejects edges that
     its `CARGO_DAG` row (step 5) does not allow.

4. **Add the member** to `rust/Cargo.toml`: append `"crates/<name>",` to the
   `members` list of `[workspace]` (the root package `"."` stays first). The
   first cargo or `make` run then adds a `[[package]]` entry for the crate to
   `rust/Cargo.lock`; commit that change together with the crate.

5. **Teach the layering gate** in `sdk/check_layering.py`:
   - add a `CARGO_DAG` row with the same edges as the fixture's:

     ```python
     "<name>": (
         frozenset({
             "tlsr8266-platform",
             "tlsr8266-hal",
             "mesh-protocol",
         }),
         frozenset({"embassy-executor", "embassy-time"}),
         frozenset(),
     ),
     ```

   - and exactly one of:
     - a proof or throwaway product: an entry `"<name>": "<stem>"` in
       `NON_SHIPPING_CRATES`, which keeps the crate off the default/`check`
       build surface and every CI upload, and exempts it from the `unsafe`
       ratchet;
     - a shipping product: an entry `"<name>": <count>` in
       `MAX_PRODUCTION_UNSAFE_BY_CRATE`, where `<count>` is the measured number
       of production `unsafe` sites (`0` for a product that has none).

   Nothing else in the gate needs a table entry: the audited crate roots come
   from `cargo metadata`, and a crate whose `lib.rs` invokes
   `tlsr8266_platform::entry!` is recognised as a product tree automatically, so
   the `reserved-peripheral` and `hook-field` rules apply to it. Keep the
   `entry!` invocation in `lib.rs`; an invocation in a submodule is not detected.

6. **No gate-test edit is needed.** `sdk/tests/test_check_layering.py` derives
   the audited roots, the product set and the expected number of
   `0 violations` lines from the gate's own discovery (`cargo metadata` plus the
   `entry!` check), and checks only that the lamp, the fixture and the platform
   crates are among them. The tests do require step 5 to be complete: every
   workspace member has a `CARGO_DAG` row and is in exactly one of
   `NON_SHIPPING_CRATES` or `MAX_PRODUCTION_UNSAFE_BY_CRATE` (a shipping crate's
   ceiling must equal its measured `unsafe` count). A missing row or entry fails
   both `python3 sdk/check_layering.py` and
   `python3 -m unittest discover -s sdk/tests`.

7. **Write the four source files** following sections 3 (crate root and main
   task), 4 (the `Product` impl) and 11 (identity, mesh defaults and claims).
   The smallest valid product has an empty GATT slice (`type GattId =
   core::convert::Infallible;`, `const PROFILE` set to `&[]`, as the lamp in
   [section 8](#8-gatt)) and an `on_mesh` that leaves `response.len` at `0`.

8. **Give it a build surface** (section 13): either pass the product inputs on
   the `make` command line, or add a Makefile target modelled on `fixture`.
   Its stack baseline gets its own name, and `make stack-size-check` reads it
   without a recipe edit. That check also requires the lamp's default and RTT
   baselines and the fixture's, so build and check those three first
   ([section 13](#13-build-test-gate-flash) lists the commands). A product
   gated in CI must produce its baseline in CI before the `stack-size-check`
   step.

9. **Run the gates** in section 13 and, before shipping, the release checklist
   in section 14.

## 3. Crate root and boot

The crate root is the `entry!` invocation and nothing else of substance:

<!-- snippet: rust/crates/fixture-product/src/lib.rs -->
```rust
#![feature(coverage_attribute)]
#![cfg_attr(not(test), no_std)]

mod app;
mod config;
mod product;
pub mod version;

use crate::product::FixtureProduct;

// The ABI entry points, the interrupt fan-out and the platform task wrappers
// are platform code: the expansion below stamps them for this product.
tlsr8266_platform::entry!(product = FixtureProduct, main = app::main_task);
```

`#![cfg_attr(not(test), no_std)]` is required. `#![feature(coverage_attribute)]`
is only there because the fixture's `app.rs` opts out of coverage with
`#![coverage(off)]`. `rust/run_tests.sh` reports line coverage for every
workspace crate, so a product without tests shows 0% for its `app.rs` and
`product.rs`. Nothing fails, but either opt the main-task module out the same
way (it runs only on silicon) or unit-test `on_mesh` and the other `Product`
methods, as `rust/crates/fixture-product/src/product/tests.rs` does.
`entry!(product = P, main = path)` expands, in your crate:

- the `#[panic_handler]` (target builds only), forwarding to the platform's
  panic recorder;
- `main_entrypoint`, the reset vector's boot branch, which calls
  `runtime::boot`: the OTA staged-image copy, `cpu_wakeup_init`, the executor,
  then a spawn of your `main` task;
- `irq_handler`, which services the RF interrupt first and then calls the
  out-of-line fan-out `tlsr8266_handle_system_interrupts`: SYSTEM_TIMER (BLE
  state machine), TMR0 (time base and OTA supervision), the product sources
  (`Product::on_irq`), then UART;
- the platform task wrappers (`define_platform_tasks!`) for `P`.

The symbol names are hardware and host-tool contracts (the reset vector, `opt`'s
preserve list and the stack gate resolve them), and they are written once, in
`rust/crates/tlsr8266-platform/src/entry.rs`.

The main task is the product's composition root:

<!-- snippet: rust/crates/fixture-product/src/app.rs -->
```rust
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
```

The order is normative: `platform_init` → banner → the product's hardware init
and state restore (the fixture has none; the lamp calls `light_hw_init()`, see
[section 11a](#11a-product-interrupts)) → `start::<P>(&spawner, power,
initial_status)` → the product's own task spawns → a loop of
`Timer::after(LOOP_INTERVAL_US)` + `main_loop_iteration::<P>()` + the product's
work. What the three platform calls do:

- **`runtime::platform_init(identity, mesh_defaults)`** — clock, DMA, GPIO and
  interrupt-controller init; the USB DP pull-up; TMR0 unmasked and armed as the
  platform time base; the UART transport; the retained-state read and the boot
  reset-reason line (`[WD_RESET]`/`[PANIC]`); then the identity and mesh-default
  install. Global interrupts are enabled later, by `start`.
- **`runtime::start::<P>(&spawner, power, status)`** — the ordered radio and
  mesh boot, 13 steps plus the init-done breadcrumb, in this order:
  `rf_drv_init`, `check_ota_area_startup`, `pairing_enable`, `power_level`,
  `mesh_pair_init`, `retrieve_dev_grp_address`, `init_table`,
  `publish_device_ident`, `rf_link_slave_init`,
  `factory_reset_boot_sequence`, `advertising_publish`,
  `update_local_status` (your `status` bytes), `set_security_enabled`, then
  `record_init_done`. It then spawns the platform tasks (`mesh_tx`, `mesh_rx`,
  `uart_rx`, `uart_tx` and the one-shot panic report) and finally enables
  interrupts, records the main-loop breadcrumb and sends the mesh power-on
  report. Nothing is transmitted before that interrupt enable.
- **`runtime::main_loop_iteration::<P>()`** — bumps `HEARTBEAT`, feeds the
  watchdog, reports queue-drop deltas, clears a latched UART error, services the
  factory-reset timing window, commits a due over-mesh credential switch, runs
  the radio's slave-link service (which drives the 500 ms re-pair broadcast) and
  enforces the login window. It awaits nothing.

**Cadence.** `main_loop_iteration` must run at least every 10 ms. That is the
deployed, HIL-proven value: the slice carries the 500 ms re-pair broadcast and
credential-switch windows, the factory-reset timing step and the radio slice.
Slower cadences are unproven, and the product's own loop work must fit inside
the same 10 ms. Each product declares its cadence next to its boot code:

<!-- snippet: rust/crates/fixture-product/src/config.rs -->
```rust
/// This product's own main-loop cadence: 10 ms.
///
/// Each product declares its cadence next to its boot code; the platform slice
/// only requires that it is called at least every 10 ms.
pub const LOOP_INTERVAL_US: u64 = 10_000;
```

**Product tasks.** Spawn them after `start` with
`runtime::spawn_boot_task(&spawner, "name", task())`; a failed spawn is logged
and reboots instead of panicking. The lamp spawns its command consumer this way.

**What a product must not call itself.** `start` already runs every
order-sensitive step, so a product never calls `runtime::boot`,
`tlsr8266_platform::install_config`, `tlsr8266_platform::publish_device_ident`,
`runtime::spawn_platform_tasks`, `runtime::enable_and_report`,
`tlsr8266_platform::set_security_enabled`, a radio initialisation function or the
global interrupt enable, and never adds boot steps around `platform_init` and
`start`.

## 4. The Product trait

`tlsr8266_platform::api::Product` is the whole interface between a product and
the platform: three required items and six defaulted methods.

| Item | Required | Context | Rule |
|---|---|---|---|
| `type GattId: Copy + PartialEq + 'static` | yes | — | `Infallible` when no product GATT rows |
| `const PROFILE: &'static [ProductAttribute<GattId>]` | yes | compile time | validated by `product_profile_is_valid` |
| `on_mesh(MeshRequest, &mut MeshResponse)` | yes | `mesh_rx` Embassy task | no block/await; reply iff `len != 0` |
| `on_uart(UartRequest, &mut UartResponse)` | default: no reply | `uart_rx` Embassy task | only `0x80..=0xFE`; reply iff `len != 0` |
| `on_gatt_read(id, GattReadRequest) -> GattReadOutcome` | default: `ReadNotPermitted` | RF IRQ (receive window closed) | no flash, no block; `Deferred` answered as `ReadNotPermitted` |
| `on_gatt_write(id, GattWriteRequest) -> GattWriteOutcome` | default: `WriteNotPermitted` | RF IRQ (receive window closed) | no flash, no block |
| `on_event(PlatformEvent)` | default: no-op | task, RF IRQ, SYSTEM_TIMER IRQ, main task, or IRQs masked before reboot | bounded, non-blocking |
| `on_pre_reboot(RebootIndication)` | default: no-op | TMR0 or SYSTEM_TIMER IRQ | bounded busy-wait, feed the watchdog; reboot follows |
| `on_irq(ProductIrqSources)` | default: no-op | shared IRQ fan-out (IRQ stack) | sources already acknowledged; only TMR1/GPIO; bounded, no flash, no blocking |

A product is a zero-sized type; the platform reaches it only through the
`P: Product` bound on its generic entry points:

<!-- snippet: rust/crates/fixture-product/src/product.rs -->
```rust
/// The one product: a switch with its own four-row GATT service.
pub struct FixtureProduct;

impl Product for FixtureProduct {
    type GattId = FixtureAttr;

    const PROFILE: &'static [ProductAttribute<Self::GattId>] = &FIXTURE_PROFILE;
```

The platform does not serialise the methods against each other: the RF,
SYSTEM_TIMER and TMR0 interrupts can preempt `on_mesh`/`on_uart` and run
`on_gatt_*`, `on_event`, `on_irq` or `on_pre_reboot` on the same product. Shared
state therefore needs interior mutability or a critical section. TC32 has no
atomic read-modify-write, so use plain `load`/`store` on atomics (as the fixture
does) or `critical_section::with`; never `fetch_add` or `compare_exchange`.

What each method may mutate: its own product state, the `response` it is handed
(`on_mesh`, `on_uart`), the `request.out` buffer (`on_gatt_read`), and the
outbound ports in sections 5–8, which are all callable from task and interrupt
context. Platform state (pairing, the node table beyond the two status bytes,
addresses, OTA) is changed only by the platform; the product learns about it
through `on_event`.

## 5. Mesh

**What reaches `on_mesh`.** A mesh command reaches `on_mesh` when it is a
3-byte vendor command carrying this image's `vendor_id`, its destination matches
this node (its address, a group it belongs to, or `0xffff`), it is not a
duplicate, and its op is not reserved. `MeshRequest::op` is the 6-bit operation
(`0..=0x3f`, the `0xc0` marker already stripped) and `params` is a zero-padded
16-byte block: up to 10 parameter bytes for every op except `0x06`, whose
special 15-byte form carries up to 15.

**Bridge ingress vs local traffic.** UART `0x02` (the host's mesh-bridge send)
and writes to the SPP characteristic at handle 21 are *platform bridge ingress*:
the platform authenticates, relays and acknowledges them, and the product never
sees the bridge frame. It sees only what is delivered locally — a request
addressed to this node, from a peer on RF, from the phone through SPP, from the
host through UART `0x02`, or from its own `mesh::send` (self-delivery). Frames
relayed for other nodes never reach it.

**Replying.** Fill `MeshResponse { op, payload, len }`; the platform replies iff
`len != 0` after `on_mesh` returns and stamps the envelope (source, destination,
vendor id, sequence, ACK and retry). The reply payload is at most 8 bytes for
every origin, because a reply bridged to a phone keeps only 8 payload bytes and
the product cannot tell which path it is on; `op` must be `<= 0x3f`. A reply
with a reserved op, an op above `0x3f` or `len > 8` is refused: no frame goes on
RF and nothing reaches the phone. An RF request is answered on RF with the
request's retransmit budget; a bridged request is answered to the phone through
the BLE status window.

The fixture's two commands, a query and a toggle, both answered with `0x3e`:

<!-- snippet: rust/crates/fixture-product/src/product.rs -->
```rust
    fn on_mesh(request: MeshRequest, response: &mut MeshResponse) {
        match request.op {
            // A query is answered, not applied: the switch state does not move.
            OP_QUERY => {
                response.op = OP_STATUS;
                response.payload[0] = PRESENT;
                response.len = 1;
            }
            OP_TOGGLE => {
                let next = !is_on();
                set_state(next);

                response.op = OP_STATUS;
                response.payload[0] = u8::from(next);
                response.len = 1;
            }
            // Not ours: the platform (or another product) owns this opcode.
            _ => {}
        }
    }
```

**Reserved and free opcodes.** The platform owns
`mesh_protocol::legacy::platform::RESERVED_MESH_OPS` (`0x00`, `0x02`, `0x09`,
`0x0a`, `0x14..=0x17`, `0x1d`, `0x20`, `0x21`, `0x23..=0x29`, `0x2a`, `0x2b`,
`0x31`, `0x32`, `0x34`, `0x35`; test one with `is_reserved_mesh_op`). `on_mesh`
never receives a reserved op. Product opcodes live in the free ranges `0x01`,
`0x03..=0x08`, `0x0b..=0x13`, `0x18..=0x1c`, `0x1e`, `0x1f`, `0x22`,
`0x2c..=0x30`, `0x33` and `0x36..=0x3f`.

**`0x1a`/`0x1b`, the product status pair.** `0x1a` (status read) and `0x1b`
(status reply) stay product opcodes. A remote `0x1b` reaches a phone only as the
answer to a running `0x1a` read, through the platform's status window, so use
another free op for any other reply. A bridged product reply with any other
non-reserved op reaches the phone.

**Bridged replies to the phone.** When the phone sends a request through the
bridge, the platform remembers one awaited request sequence and forwards the
matching reply — this node's own `on_mesh` reply or a peer's — to the phone.
Three limitations are known and pinned by tests:

- a status read (`0x1a`) and a bridged request to the same node in one window
  lose one answer: a bridged reply delivered into a running read can be dropped
  as a duplicate source, or can cause that node to be told not to answer;
- only one bridged sequence is awaited at a time, so a late reply to an earlier
  request reaches `on_mesh` as a request;
- a relayed copy of a reply that was already delivered can reach the phone a
  second time after a stopped read; it is recognisable by its request sequence
  and address.

**Outbound: `mesh::send`.**
`tlsr8266_platform::mesh::send(op, params, dst, retransmit, ack)` queues one
product command on RF only (it never goes to a phone): `op` must be a free op
`<= 0x3f`, `params` at most 10 bytes (`MESH_PRODUCT_PARAM_MAX`), `dst` a device
address, group or `0xffff`. It returns the 3-byte sequence number stamped on the
frame, or `ReservedOpcode`, `TooLong` or `QueueFull`. On any error nothing was
transmitted and nothing was delivered locally. A `dst` this node matches is also
delivered to its own `on_mesh` (self-delivery). For a group or `0xffff` the local
copy is handed over only after the frame is queued for transmission, so a send
that returns `QueueFull` never reaches your own `on_mesh`; a successful send's
local copy can still be dropped when the local receive queue is full, which is
counted (not reported) and leaves the send `Ok` because the frame was
transmitted. A device-addressed `dst` (this node's address or `0`) is delivered
locally only and never transmitted. A queued frame is sent when the radio is
free: on a node with a phone connected it waits while a BLE receive window is
open (BLE has priority, `docs/ble_hardware_reference.md` §20.2), which makes it
a few milliseconds late at ordinary connection intervals. A peer's reply to your command arrives
through `on_mesh` too — so a request and its reply must use
different opcodes, or the reply is indistinguishable from a fresh request. The
fixture's `0x3e` broadcast in [section 7](#7-status) is a report the fixture
ignores on receipt.

Wire layout of the mesh command and the status window:
[ble_hardware_reference.md §11](ble_hardware_reference.md#11-packet-format-reference).

## 6. UART

The product owns opcodes `0x80..=0xFE` in both directions; the platform owns
`0x01..=0x07` and the `0xFF` ACK marker, and a product never sees them.

**Inbound.** A CRC-valid host frame with a product opcode is handed to
`on_uart` in the `uart_rx` task as `UartRequest { op, payload }`. The platform
replies iff `response.len != 0`, framing `response.payload[..len]` with the
request's own opcode; the payload holds up to 39 bytes
(`UART_PAYLOAD_MAX_SIZE`).

<!-- snippet: rust/crates/fixture-product/src/product.rs -->
```rust
    fn on_uart(request: UartRequest<'_>, response: &mut UartResponse) {
        if request.op == OP_READ_STATE {
            response.payload[0] = u8::from(is_on());
            response.len = 1;
        }
    }
```

**Outbound.** `tlsr8266_platform::uart::send_product(op, payload)` queues one
device-to-host frame: `op` must be in `0x80..=0xFE` (else `ReservedOpcode`) and
the payload at most 39 bytes (else `TooLong`). It joins the shared 12-slot UART
transmit channel that the platform's log lines and observation frames also use;
a full channel returns `QueueFull` and the drop is counted. Frames sent before
the host's first frame wait in that channel — the transmit task parks until a
host attaches — so a product that reports without a host attached fills slots
the platform's own output also needs. Frame layout:
[uart_api.md](uart_api.md#product-local-range).

## 7. Status

A product publishes its node status as two bytes with
`tlsr8266_platform::mesh::node::update_local_status([u8; 2])`. It is callable
from any context: it stores the bytes in this node's record, marks it online and
changed, and (when host observations are enabled) emits one UART node-status
observation. The platform carries the two bytes verbatim into the BLE node
report and the node's mesh status records; the UART host is shown
`par[0] != 0` as this node's on/off bit.

The initial status is the `status` argument of `start`, published inside the
boot steps (`update_local_status`), so the first advertisement is already
truthful; do not write the record a second time at boot. When the device
address or the mesh credentials change, the platform rebuilds the node table,
keeps the two status bytes and republishes them itself; the product only
indicates the change (`on_event`).

The fixture latches a change from either context and publishes it from the main
loop, so nothing publishes from an interrupt and two changes inside one 10 ms
loop coalesce into one report of the latest state:

<!-- snippet: rust/crates/fixture-product/src/product.rs -->
```rust
/// Latch a new switch state and mark the node record stale.
///
/// Two plain stores and no publication: this runs in the RF interrupt (GATT
/// write) and in the mesh task (the `0x3d` toggle), and the main loop owns
/// reporting.
fn set_state(on: bool) {
    SWITCH_ON.store(on, Ordering::Relaxed);
    REPORT_DUE.store(true, Ordering::Relaxed);
}

/// Whether the central subscribed to state notifications.
///
/// The platform does not check subscriptions, so this is the product's own
/// check: bit `0x0001` of the fixture's CCCD, read from its low byte. The high
/// byte is zero for every subscription value this descriptor serves.
fn cccd_notify_enabled() -> bool {
    CCCD_LO.load(Ordering::Relaxed) & 0x01 != 0
}
```

<!-- snippet: rust/crates/fixture-product/src/product.rs -->
```rust
/// Publish the latched state: the node record first, then the announcement.
///
/// The one publication path. Only the main task calls it: from the loop, for
/// each latched change. The boot does not: `start` already wrote the node
/// record, so it calls [`announce`] alone.
fn publish(state: u8) {
    tlsr8266_platform::mesh::node::update_local_status([state, 0x00]);
    announce(state);
}

/// Announce the state to every outbound direction the fixture proves.
///
/// The node record is not touched here; [`publish`] writes it and then calls
/// this. The GATT notification goes out when the central subscribed, then the
/// UART `0x81` report and the mesh `0x3e` broadcast.
/// Every port error is ignored on purpose: a dropped state report is not fatal
/// for a switch, and the platform already counts each drop in the queue's
/// counter.
///
/// With no UART host attached the `0x81` frames wait in the shared 12-slot TX
/// channel until the host's first frame and, once it is full, further sends
/// return `QueueFull`. The fixture treats that like any other drop.
pub fn announce(state: u8) {
    if cccd_notify_enabled() {
        // Subscription is the product's own decision; the platform only queues.
        let _ = tlsr8266_platform::gatt::notify::<FixtureProduct>(FixtureAttr::State, &[state]);
    }
    let _ = tlsr8266_platform::uart::send_product(OP_STATE_REPORT, &[state]);
    let _ = tlsr8266_platform::mesh::send(OP_STATUS, &[state], 0xffff, 0, false);
}

/// Publish the current switch state to every outbound direction.
///
/// The loop's publication path: the node record and then the announcement.
pub fn report() {
    publish(u8::from(is_on()));
}

/// Publish the node record if a state change latched since the last report.
///
/// Load the flag, clear it, then read the state: a change that latches between
/// the two stores is still the value reported here, and one that latches after
/// the read leaves the flag set for the next loop.
pub fn report_if_due() {
    if !REPORT_DUE.load(Ordering::Relaxed) {
        return;
    }
    REPORT_DUE.store(false, Ordering::Relaxed);
    report();
}
```

`report()` uses all four outbound calls: the node record
(`update_local_status`), the GATT notification (`gatt::notify`, only when the
central subscribed), the UART report (`uart::send_product`) and the mesh
broadcast (`mesh::send`). The boot calls `announce` alone, because `start`
already wrote the record.

The two status bytes, the one-byte node address in the record and the single
on/off bit per node in the UART observation are legacy wire limits; widening
any of them needs a new wire version, not a product change.

## 8. GATT

**Two slices.** The platform serves handles 1–28 (GAP, Device Information, the
Telink mesh service, OTA and pairing;
[ble_hardware_reference.md §12.2](ble_hardware_reference.md#122-full-attribute-table-28-handles)).
A product's `PROFILE` rows are served from `PRODUCT_FIRST_HANDLE` (29), one
handle per row, in order. An empty slice is legal — the lamp serves none:

<!-- snippet: rust/src/product/mod.rs -->
```rust
impl Product for LightProduct {
    /// The lamp serves no product-owned GATT attribute, so the id type is
    /// uninhabited and [`Self::PROFILE`] is empty. Every read and write is
    /// therefore refused by the contract defaults.
    type GattId = Infallible;

    const PROFILE: &'static [tlsr8266_platform::api::ProductAttribute<Self::GattId>] = &[];
```

The fixture appends one four-row service at handles 29–32: the service, a
characteristic declaration, the state value and its CCCD, both of the latter
`LoginRequired` in both directions:

<!-- snippet: rust/crates/fixture-product/src/product.rs -->
```rust
static FIXTURE_PROFILE: [ProductAttribute<FixtureAttr>; 4] = [
    ProductAttribute {
        role: AttrRole::PrimaryService { end_handle: 32 },
        uuid: AttrUuid::Uuid16(GATT_UUID_PRIMARY_SERVICE),
        len: 16,
        max_len: 16,
        binding: AttrBinding::ConstValue(&FIXTURE_SERVICE_UUID),
    },
    ProductAttribute {
        role: AttrRole::CharacteristicDecl {
            properties: STATE_PROPERTIES,
            value_handle: 31,
        },
        uuid: AttrUuid::Uuid16(GATT_UUID_CHARACTER),
        len: 1,
        max_len: 1,
        binding: AttrBinding::Static,
    },
    ProductAttribute {
        role: AttrRole::CharacteristicValue {
            permissions: STATE_PERMISSIONS,
        },
        uuid: AttrUuid::Uuid128(&FIXTURE_STATE_UUID),
        len: 1,
        max_len: 1,
        binding: AttrBinding::Product {
            id: FixtureAttr::State,
            read: Access::LoginRequired,
            write: Access::LoginRequired,
        },
    },
    ProductAttribute {
        role: AttrRole::Descriptor {
            permissions: CCCD_PERMISSIONS,
        },
        uuid: AttrUuid::Uuid16(GATT_UUID_CLIENT_CHAR_CFG),
        len: 2,
        max_len: 2,
        binding: AttrBinding::Product {
            id: FixtureAttr::StateCccd,
            read: Access::LoginRequired,
            write: Access::LoginRequired,
        },
    },
];
```

**Validation fails the build.** The platform asserts
`gatt::product_profile_is_valid(P::PROFILE)` in a post-monomorphisation
constant, so a malformed profile fails `cargo build`, `cargo test` and the TC32
build — but **not** `cargo check` or clippy. The seven rules: (1) the slice is
empty or starts with a primary service; (2) every service's `end_handle` is the
handle before the next service, or the slice's last handle; (3) every
characteristic declaration's `value_handle` is the next row, which is a
characteristic value, and every value row is directly preceded by its
declaration; (4) the declaration's properties use only `CHAR_PROP_READ`,
`CHAR_PROP_WRITE`, `CHAR_PROP_WRITE_WITHOUT_RSP` and `CHAR_PROP_NOTIFY`, and its
read/write bits agree exactly with the value row's `AttrPermissions`; (5) a
`NOTIFY` characteristic has a `0x2902` descriptor bound to
`AttrBinding::Product` before the next declaration or service; (6) services
carry `0x2800` and a 2- or 16-byte `AttrBinding::ConstValue`, declarations
carry `0x2803` and `AttrBinding::Static`, values and descriptors carry
`ConstValue` or `Product` only; (7) `len <= max_len <= 20`. `len`/`max_len` are
not enforced when a row is served.

**Access.** `AttrBinding::Product { id, read, write }` declares `Access::Open`
or `Access::LoginRequired` (the default, and the recommendation) per direction.
Without a mesh login a `LoginRequired` access is answered with ATT `0x08`
(Insufficient Authorization) before `on_gatt_*` is called. It is deliberately
not `0x05` or `0x0f`: BlueZ and Android read those as "start SMP bonding", which
this link layer does not support. The radio's permission gate runs first, so
`0x08` appears only where the row's permissions already allow the operation;
Read By Type skips a gated row (a later matching row may still be returned,
otherwise the central gets `0x0a`).

**Callbacks.** `on_gatt_read` and `on_gatt_write` run in the RF interrupt, on
the IRQ stack the stack gate measures: no flash, no blocking, no logging. The
radio does not call them while it is receiving. It holds the requests of a
connection event and runs the callbacks, in arrival order, once it has closed
that event's receive window, so a slow callback delays its own answer but can
not cost the central a packet (`docs/ble_hardware_reference.md` §5.3). A
`Deferred` read outcome is answered as `ReadNotPermitted`.

<!-- snippet: rust/crates/fixture-product/src/product.rs -->
```rust
    fn on_gatt_read(id: FixtureAttr, request: GattReadRequest<'_>) -> GattReadOutcome {
        match id {
            FixtureAttr::State => {
                if request.out.is_empty() {
                    return GattReadOutcome::Value(0);
                }
                request.out[0] = u8::from(is_on());
                GattReadOutcome::Value(1)
            }
            FixtureAttr::StateCccd => {
                if request.out.len() < 2 {
                    return GattReadOutcome::Value(0);
                }
                // The high byte is zero for every subscription value this
                // descriptor serves, so the two byte loads cannot tear in a way
                // that matters.
                request.out[0] = CCCD_LO.load(Ordering::Relaxed);
                request.out[1] = CCCD_HI.load(Ordering::Relaxed);
                GattReadOutcome::Value(2)
            }
        }
    }

    fn on_gatt_write(id: FixtureAttr, request: GattWriteRequest<'_>) -> GattWriteOutcome {
        match id {
            FixtureAttr::State => match request.payload {
                [0] => {
                    set_state(false);
                    GattWriteOutcome::Accepted
                }
                [1] => {
                    set_state(true);
                    GattWriteOutcome::Accepted
                }
                // One byte, but not a switch state.
                [_] => GattWriteOutcome::Error(AttError::WriteNotPermitted),
                // Empty or more than one byte: the value has a fixed width.
                _ => GattWriteOutcome::Error(AttError::InvalidAttributeValueLength),
            },
            FixtureAttr::StateCccd => match request.payload {
                [lo, hi] => {
                    CCCD_LO.store(*lo, Ordering::Relaxed);
                    CCCD_HI.store(*hi, Ordering::Relaxed);
                    GattWriteOutcome::Accepted
                }
                _ => GattWriteOutcome::Error(AttError::InvalidAttributeValueLength),
            },
        }
    }
```

**CCCD and notifications.** A product CCCD is a `Descriptor` row bound
`AttrBinding::Product { .. }` with product-owned storage (the fixture's
`CCCD_LO`/`CCCD_HI`). A host enables it by subscribing — bleak's
`start_notify`, after which BlueZ writes `01 00` with a Write Request; BlueZ
refuses direct D-Bus writes to a CCCD — so with `LoginRequired` a subscription
works only after login. `gatt::notify::<P>(id, value)` queues one handle-value
notification for the value row bound to `id`, whose declaration must carry
`CHAR_PROP_NOTIFY`. The product checks its own CCCD first; the platform does not
check subscriptions. Notifications are unencrypted and at most 20 bytes; the
two-entry mailbox is drained by the radio's per-connection-event loop while TX
slots are free, after any pending status-window response and before node
reports, and is emptied on link reset. Errors: `TooLong`, `NotConnected`,
`UnknownAttribute`, `QueueFull`.

**MTU-23 limits.** The server answers at MTU 23: a read returns at most 22
bytes, a Read By Type entry at most 19, a write carries at most 20; there are no
long reads or writes and no indications. Find By Type Value compares a 16-bit
value only, so a 128-bit product service cannot be found by that request
(discover it with Read By Group Type instead).

## 9. Events, OTA and reboot

`on_event(PlatformEvent)` tells the product what the platform already did; the
product only indicates it:

| Event | Meaning |
|---|---|
| `OtaStarted` | a GATT or mesh OTA session was claimed (once per session; a refused start emits nothing) |
| `Pairing(PairingEvent::StateChanged(PairingPhase::TimedOut))` | a re-pair window expired; the stored credentials were restored |
| `Pairing(PairingEvent::CredentialsChanged(..))` | `Provisioned` (a new network was switched to and persisted) or `Reloaded` (stored credentials re-read); the node table is already rebuilt and republished |
| `Pairing(PairingEvent::AdminAction(AdminAction::PairingDeleted))` | a peer deleted the stored pairing |
| `Pairing(PairingEvent::FactoryResult(..))` | `FactoryReset` or `KickedOut { out_of_mesh_written }`; delivered with interrupts masked, immediately before the reboot |
| `GroupChanged { added, group }` | a group was added to or removed from this node |
| `AddressAssigned { addr }` | a new device address was assigned and validated |

It runs in the context of the platform code that raised the event: the
`mesh_rx` task (`GroupChanged`, `AddressAssigned`, mesh `OtaStarted`), the RF
interrupt with the receive window closed, as for `on_gatt_*` (GATT `OtaStarted`,
`CredentialsChanged` from a GATT pair write), the
SYSTEM_TIMER interrupt (`AdminAction::PairingDeleted`, raised by the deferred
GATT pair reply), the main task (`StateChanged` and `CredentialsChanged` from
the re-pair switch in the main loop), or with interrupts masked before a reboot
(`FactoryResult`: `KickedOut` from the `mesh_rx` task, `FactoryReset` from the
boot sequence). It must be bounded and non-blocking; under masked interrupts
only a busy-wait indication works.

One OTA engine serves both transports, GATT and mesh. Host-side "UART OTA"
(`utilities/meshutils/flash_fw_uart.py`) is mesh OTA carried through the UART
`0x02` bridge; there is no UART OTA transport in the firmware. The boot
configuration, `tlsr8266_platform::ota::BOOT_CONFIG`, is a platform constant
built from the flash map and passed to the boot copier by `runtime::boot`; it is
not a product input. The downgrade guard is host-side
(`utilities/meshutils/flash_fw.py`).

`on_pre_reboot(RebootIndication)` fires only for OTA success or failure, in the
TMR0 or SYSTEM_TIMER interrupt, immediately before the platform latches the
reset. It may busy-wait for a bounded time and must feed the watchdog in any
loop. A mesh OTA that times out in the `Continue` state reboots silently: no
event and no `on_pre_reboot`. The lamp blinks its indicator:

<!-- snippet: rust/src/product/mod.rs -->
```rust
    fn on_pre_reboot(indication: RebootIndication) {
        events::on_pre_reboot(indication)
    }
```

<!-- snippet: rust/src/product/events.rs -->
```rust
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
    }
}

/// Signals a successful transfer: 6 toggles of 1 s on `pin`.
///
/// This is the product's short indication, next to its long failure sibling;
/// the HAL does not know which pin a product uses, so the helper lives here.
fn blink_ota_led_ok(pin: u32) {
    use tlsr8266_hal::mcu::clock::sleep_us;
    use tlsr8266_hal::mcu::gpio::{gpio_set_func, gpio_set_output_en, gpio_write, AS_GPIO};
    use tlsr8266_hal::mcu::watchdog::wd_clear;

    gpio_set_func(pin, AS_GPIO);
    gpio_set_output_en(pin, 1);
    let mut led_on = true;
    for _ in 0..6 {
        gpio_write(pin, u32::from(led_on));
        led_on = !led_on;
        wd_clear();
        sleep_us(1000 * 1000);
    }
}
```

## 10. Errors and backpressure

Every outbound port is non-blocking, callable from task or interrupt context,
allocation-free, and either accepts the send or returns one
`tlsr8266_platform::api::PlatformError`:

| Port | `QueueFull` | `TooLong` | `ReservedOpcode` | `NotConnected` | `UnknownAttribute` |
|---|---|---|---|---|---|
| `mesh::send` | mesh TX queue (or, for a device-addressed frame, the local RX queue) full; nothing was transmitted or delivered locally | more than 10 params | op `> 0x3f` or reserved | — | — |
| `uart::send_product` | 12-slot UART TX channel full | more than 39 bytes | op outside `0x80..=0xFE` | — | — |
| `gatt::notify` | two-entry mailbox full | more than 20 bytes | — | no central connected | `id` is not a notifiable product value |

`QueueFull` always means nothing was sent: no port queues part of a send and
then reports a failure (for `mesh::send`'s local copy, see
[section 5](#5-mesh)).

`mesh::node::update_local_status` cannot fail. `flash::product_store` calls
return `Result<(), ()>`: `Err(())` for an access outside the product sector or a
flash bus failure. A dropped send is counted by the platform's queue counters and
reported by `main_loop_iteration`; a product that can tolerate the loss ignores
the error, as the fixture does.

## 11. Identity, mesh defaults, flash, peripherals

**Identity.** `config::FirmwareIdentity` is installed by `platform_init` and
appears on the wire as follows:

| Field | Where it appears |
|---|---|
| `vendor_id` | advertisement manufacturer data and scan response, and every mesh frame's vendor id |
| `product_id` | the scan response's product id |
| `firmware_version` | DIS Firmware Revision (0x2A26), the retained SRAM identity record and the mesh OTA start answer |
| `manufacturer` (clamped to 16 bytes) | DIS Manufacturer Name (0x2A29) |
| `model` (clamped to 12 bytes) | DIS Model Number (0x2A24) |
| `name` (clamped to 19 bytes) | GAP Device Name (0x2A00) |

The platform builds the advertisement and scan response from the identity, the
MAC and the device address
([ble_hardware_reference.md §8.2](ble_hardware_reference.md#82-advertising-data-construction)).
`config::MeshDefaults` carries the default mesh `name`, `pwd`, `pwd_encode_sk`
(strings clamped to 16 bytes), the 16-byte `ltk`, the `out_of_mesh_name` a
blank device advertises, and `pair_valid_flag`, the pairing-record sentinel
(keep `0xFA`, a wire contract with the master).

<!-- snippet: rust/crates/fixture-product/src/config.rs -->
```rust
/// The firmware identity the platform stamps on this image.
pub const FIRMWARE_IDENTITY: tlsr8266_platform::config::FirmwareIdentity =
    tlsr8266_platform::config::FirmwareIdentity {
        vendor_id: VENDOR_ID,
        product_id: PRODUCT_ID,
        firmware_version: crate::version::BUILD_VERSION,
        manufacturer: MANUFACTURER,
        model: MODEL,
        name: DEVICE_NAME,
    };

/// The default mesh credentials the platform seeds its pairing buffers from.
pub const MESH_DEFAULTS: tlsr8266_platform::config::MeshDefaults =
    tlsr8266_platform::config::MeshDefaults {
        name: MESH_NAME,
        pwd: MESH_PWD,
        pwd_encode_sk: MESH_PWD_ENCODE_SK,
        ltk: MESH_LTK,
        out_of_mesh_name: OUT_OF_MESH,
        pair_valid_flag: PAIR_VALID_FLAG,
    };
```

**Flash.** `config::FLASH_MAP` is fixed; flash addresses are not product
configuration. A product owns exactly one 4 KiB sector at `0x78000`, erased by
a factory reset, reached only through `tlsr8266_platform::flash::product_store`
(`read`, `write`, `erase`, offsets relative to `PRODUCT_SECTOR`). The store
refuses any access past the 4 KiB sector; more product flash is a platform
flash-map change. Do flash work from the main loop or a task, never from an
interrupt callback. The lamp keeps a wear-levelled record log there, written
from its main loop:

<!-- snippet: rust/src/light/transitions.rs -->
```rust
use tlsr8266_platform::flash::product_store::{self, PRODUCT_SECTOR};
```

<!-- snippet: rust/src/light/transitions.rs -->
```rust
    //erase flash
    fn light_lum_erase(&mut self) {
        self.light_lum_addr = PRODUCT_SECTOR;
        // The cursor is reset regardless; a failed erase just means the next
        // save lands on non-erased bytes, the pre-existing wear-levelling risk.
        let _ = product_store::erase();
```

<!-- snippet: rust/src/light/transitions.rs -->
```rust
        // Best-effort persistence: the in-RAM value is authoritative. The cursor
        // advances below regardless, so a lost program loses this sample for
        // good; the next save writes the next slot.
        let _ = product_store::write(self.light_lum_addr - PRODUCT_SECTOR, &lum_save.encode());
```

**Peripherals.** A product declares what it drives as a `PeripheralClaim` table
and proves it at compile time with `claims_are_valid`, which rejects a reserved
or duplicated unit. It is a declaration and collision check, not enforcement of
HAL use (the layering gate's `reserved-peripheral` rule keeps product code from
naming a reserved driver). Reserved: SYSTEM_TIMER, TMR0, the RF DMA channels,
the UART and its DMA (including PC6/PC7), the watchdog, AES and the flash SPI;
also pins PA0, PA7, PA2, PA3, PB2, PB3, PB5 and PB6. The product's: TMR1, the
eight PWM channels, the ADC and every other GPIO pin. TMR1 is not unmasked by
the platform's boot mask; a product that uses it configures and unmasks it
itself (section 11a).

<!-- snippet: rust/crates/fixture-product/src/config.rs -->
```rust
use tlsr8266_platform::config::{claims_are_valid, PeripheralClaim, PeripheralId};
```

<!-- snippet: rust/crates/fixture-product/src/config.rs -->
```rust
pub const PERIPHERAL_CLAIMS: &[PeripheralClaim] = &[PeripheralClaim {
    id: PeripheralId::Tmr1,
    note: "product-owned timer; the switch programs no transition tick",
}];

// The claim proof: every unit above is product-available and none is repeated.
// A reserved claim (TMR0, UART, flash SPI, ...) or a duplicate fails the build
// here rather than at runtime.
const _: () = assert!(claims_are_valid(PERIPHERAL_CLAIMS));
```

## 11a. Product interrupts

Only two interrupt sources reach a product; the platform and the radio own the
rest ([ble_hardware_reference.md §6.1](ble_hardware_reference.md#61-interrupt-sources)):

| `reg_irq_src` bit | Source | Reaches `on_irq` |
|---|---|---|
| 1 | TMR1 | **yes** |
| 18 | GPIO pin interrupt | **yes** |
| 0 | TMR0 (platform time base) | no |
| 4 | DMA (UART, `DMA_EN`) | no |
| 13 | RF (`ZB_RT_EN`) | no |
| 20 | SYSTEM_TIMER (BLE state machine) | no |
| 21–23 | `GPIO_RISC0`–`GPIO_RISC2` | no (left masked) |

`Product::on_irq(ProductIrqSources)` runs once per interrupt in which a product
source is pending (never with an empty set), on the IRQ stack, after the
platform has acknowledged those sources, after SYSTEM_TIMER and TMR0 and before
UART. `sources.is_tmr1()`/`is_gpio()` tell
which fired. It must be bounded: no flash, no blocking, no logging. Prefer
latching in the interrupt and doing the work in the main loop or a task — the
fixture's `set_state`/`report()` in [section 7](#7-status) is the worked
example — when the extra IRQ depth is avoidable. The lamp steps its colour
transition from TMR1:

<!-- snippet: rust/src/product/mod.rs -->
```rust
    fn on_irq(sources: tlsr8266_platform::api::ProductIrqSources) {
        // A transition step takes up to 0.6 ms, and nothing else is served
        // while an interrupt handler runs. With a BLE receive window open that
        // is long enough for the radio to overwrite a packet it has already
        // acknowledged, so the step is skipped until the next TMR1 tick, and
        // the step works from the clock, so the fade loses nothing but one PWM
        // update.
        if sources.is_tmr1() && !tlsr8266_platform::runtime::ble_receive_window_open() {
            crate::light::transition_step();
        }
    }
```

**Interrupt-masking budget.** While a BLE connection event's receive window is
open, the radio acknowledges the central's packets in hardware and its receive
ring is one packet deep until the RF RX interrupt runs
(`docs/ble_hardware_reference.md` §5.3). Interrupts that stay masked for more
than about 300 µs then cost the central packets it saw acknowledged. Two things
mask interrupts in a product: `on_irq` (no other handler runs meanwhile) and a
critical section in a task (`critical_section::with`, a held
`CriticalSectionMutex` guard). Work of either kind that can take longer than
300 µs must not start while `runtime::ble_receive_window_open()` is `true`; it
is `true` for about 4 ms per connection interval (10 ms during a GATT OTA),
starting 1 ms before the window opens. In `on_irq`, skip the work and let the
next interrupt do it, as the lamp does above. In a task, wait:

<!-- snippet: rust/src/light/mod.rs -->
```rust
async fn wait_for_ble_receive_window() {
    #[cfg(target_os = "none")]
    while tlsr8266_platform::runtime::ble_receive_window_open() {
        embassy_time::Timer::after(embassy_time::Duration::from_millis(5)).await;
    }
}
```

Wait with one sleep that outlasts the window, not with a fast poll: every timer
expiry is an interrupt of its own, and it would land inside the window. The
fixed 5 ms re-check is coarse on purpose: the work is late by up to 5 ms per
window it meets, and at connection intervals that are multiples of 5 ms the
sleeps can line up with several windows in a row. Only the 48.75 ms interval
of the bench central has been measured; 7.5–15 ms intervals have not.

The platform does this for its own long work: a flash sector erase
(`flash::product_store::erase` included) closes the window first. A 16-byte
`flash::product_store::write` masks interrupts for about 140 µs and needs
nothing. `on_gatt_read`/`on_gatt_write`
are not affected: the radio calls them only after the window has closed.

TMR1 must be configured and unmasked by the product (`tmr1_configure`,
`irq_enable_tmr1`); the lamp does it in its hardware init, before `start`
enables interrupts globally, and starts the timer with `tmr1_start` when a
transition begins:

<!-- snippet: rust/src/light/mod.rs -->
```rust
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
```

**IRQ stack rule (also for `on_gatt_*`).** `IRQ_STK_SIZE`
(`rust/crates/tlsr8266-hal/src/rt/mod.rs`) is one HAL constant for every
product, equal to the IRQ worst case over the gated images (default, RTT,
fixture) rounded up to the next `0x100`. The exact stack gate measures
`on_irq` and `on_gatt_*` with the rest of the IRQ graph, so a product whose IRQ
path is deeper fails `make stack-check`. The fix is to re-round `IRQ_STK_SIZE`
(which every product then carries; see the cross-image check in
[section 13](#13-build-test-gate-flash)) — or, better, to latch and defer.

**A GPIO pin interrupt with the HAL only.** No in-tree product uses one, so
these steps are a list of HAL calls rather than compiled example code:

- claim the pin in `PERIPHERAL_CLAIMS` as
  `PeripheralId::Gpio(gpio_pin(b'C', 3))` (any free pin; PC6/PC7 are the UART);
- `gpio_set_func(pin, AS_GPIO)`;
- `gpio_set_input_en(pin, 1)`;
- `gpio_set_interrupt_pol(pin, falling)` (`true` selects falling edge / low
  level);
- `gpio_set_interrupt_en(pin, true)`;
- `irq_enable_gpio()`;
- in `on_irq`, when `sources.is_gpio()`, call `gpio_read(pin)` on each armed pin
  to see which one fired — bit 18 is shared by every pin.

The two pin encodings are unrelated, and nothing in the code ties them:

| Used by | Encoding | Example (PC6) |
|---|---|---|
| HAL setters (`rust/crates/tlsr8266-hal/src/mcu/gpio.rs`, `GPIO_PIN_TYPE`, passed `as u32`) | `0xPBB`: `((port - b'A') as u32) << 8 \| (1 << n)` | `GPIO_PC6 = 0x200 \| BIT(6)` |
| claim table (`rust/crates/tlsr8266-platform/src/config/peripheral.rs`, `gpio_pin`) | `(port - b'A') * 8 + n` | `gpio_pin(b'C', 6) = 22` |

Claiming the pin and enabling its interrupt on the same pin is a product
convention; it is not checked. Unverified on silicon, because no in-tree
product uses GPIO interrupts: edge-versus-level behaviour, the acknowledge, the
meaning of the polarity bit, and whether `reg_gpio_wakeup_irq` (0x5B5) bit 3
must also be set (the HAL does not write it).

## 12. Security

- **Login window.** The platform enforces a 60 s login window in
  `main_loop_iteration`: a BLE link that is not logged in at the check, once
  60 s have passed since it connected, is disconnected — including a link whose
  login is revoked later. A product does nothing for this
  ([ble_hardware_reference.md §9.7](ble_hardware_reference.md#97-login-window-enforcement-enforce_login_window)).
- **Product GATT access.** Declare `Access::LoginRequired` unless an attribute
  must be readable or writable by any central in range (section 8).
- **Notifications are not encrypted**, whatever the row's access; do not notify
  secrets.
- **Credentials** come only from `MeshDefaults` and the pairing flow
  ([pairing.md](pairing.md)); the product never reads or writes pairing state.
  Ship real credentials, not the fixture's test values.

## 13. Build, test, gate, flash

Everything below runs from a clean clone. Cargo commands run in `rust/`; `make`
and the Python gates run from the repository root. The TC32 build needs the
patched LLVM (the TC32 fork, see [firmware.md](firmware.md#llvm)); set `B` to
its `bin` directory once:

```bash
B=/path/to/llvm/build-native/bin
```

**Host tests, lint and target checks** (`<package>` is your package):

```bash
cd rust && ./run_tests.sh
cd rust && cargo test -p <package> --target i686-unknown-linux-gnu -- --test-threads=1
cd rust && cargo fmt --all --check
cd rust && cargo clippy --workspace --all-targets --target i686-unknown-linux-gnu -- -D warnings
cd rust && cargo check -p <package> --target thumbv6m-none-eabi
cd rust && cargo check -p <package> --target thumbv6m-none-eabi --features rtt
python3 sdk/check_layering.py
python3 -m unittest discover -s sdk/tests
```

`rust/run_tests.sh` runs the whole workspace on the 32-bit host target that
matches the MCU's pointer width (it installs `cargo-llvm-cov` on first use).
`cargo test` (not `cargo check`) is what evaluates the GATT profile assert.

**TC32 build.** Four inputs select the product; each is a cache input:

| Flag | Driver default | Makefile variable |
|---|---|---|
| `--package` | `tlsr8266_mesh` | `PACKAGE` |
| `--image-name` | `lightblemesh` | `TARGET` |
| `--version-file` | `rust/src/version.rs` | `VERSION_FILE` |
| `--linker-script` | `sdk/boot.link` | `LINKER_SCRIPT` |

```bash
make PACKAGE=<package> TARGET=<stem> VERSION_FILE=rust/crates/<name>/src/version.rs \
     LLC=$B/llc LLVM_LINK=$B/llvm-link OPT=$B/opt LD=$B/ld.lld OBJCOPY=$B/llvm-objcopy
python3 sdk/build_firmware.py --package <package> --image-name <stem> \
    --version-file rust/crates/<name>/src/version.rs \
    --llc $B/llc --llvm-link $B/llvm-link --opt $B/opt --ld $B/ld.lld --objcopy $B/llvm-objcopy
```

Add `FEATURES=rtt` (or `--features rtt`) for the RTT image. Outputs:
`_build/<stem>` (ELF) and `_build/<stem>.bin`, copied from the selection's stage
directory `_build/<feature_slug>/` (`_build/default/`, `_build/rtt/`), which also
holds the intermediates; the per-feature IR cache is under
`rust/target/features`. Every product shares those directories, so building
another product after yours re-links once before the cache hits again.
`make bump-version VERSION_FILE=rust/crates/<name>/src/version.rs` increments
your `BUILD_VERSION`.

The fixture's checked-in target builds and gates it in one step:

```bash
LLVM_OBJDUMP=$B/llvm-objdump LLVM_NM=$B/llvm-nm make fixture \
     LLC=$B/llc LLVM_LINK=$B/llvm-link OPT=$B/opt LD=$B/ld.lld OBJCOPY=$B/llvm-objcopy
```

**Static gates.** `make check` runs `stack-check` and `image-size-check` on the
image already built; it does not rebuild. The gates find the ELF by `TARGET`
and the feature selection, and the stack baseline is named after them too: the
lamp (`TARGET=lightblemesh`) writes `_build/stack-baseline-<profile>.json`
(`-default.json`, `-rtt.json`), and any other `TARGET` writes
`_build/stack-baseline-<stem>-<profile>.json`, so checking your product never
overwrites the lamp's baseline. Pass `STACK_BASELINE=<path>` on the `make`
command line only to choose a different file (`make fixture` does this to keep
`_build/stack-baseline-fixture.json`).

```bash
LLVM_OBJDUMP=$B/llvm-objdump LLVM_NM=$B/llvm-nm make check TARGET=<stem>
LLVM_OBJDUMP=$B/llvm-objdump LLVM_NM=$B/llvm-nm make check FEATURES=rtt TARGET=<stem>
```

These write `_build/stack-baseline-<stem>-default.json` and
`_build/stack-baseline-<stem>-rtt.json`. The baseline JSON is written by the
gate (`_build/` is not committed). The stack gate is exact, with no margin:
every direct call edge must resolve, the main-stack worst case must fit the
free SRAM above `.bss` for each image, and the IRQ worst case must fit
`IRQ_STK_SIZE`. `make stack-size-check` then requires that every baseline it
reads carries the same `IRQ_STK_SIZE` and that it equals
`round_up(max IRQ worst case, 0x100)`. It always reads the three required
baselines (default, RTT, fixture), so a missing one fails, and also every other
`_build/stack-baseline-*.json` that exists, so your product's baselines join
the check without a recipe edit. A stale baseline from an earlier build is
checked too; `make clean` (or deleting the file) removes it. From a clean clone,
create the three required baselines, then run the check:

```bash
make LLC=$B/llc LLVM_LINK=$B/llvm-link OPT=$B/opt LD=$B/ld.lld OBJCOPY=$B/llvm-objcopy
LLVM_OBJDUMP=$B/llvm-objdump LLVM_NM=$B/llvm-nm make check
make FEATURES=rtt LLC=$B/llc LLVM_LINK=$B/llvm-link OPT=$B/opt LD=$B/ld.lld OBJCOPY=$B/llvm-objcopy
LLVM_OBJDUMP=$B/llvm-objdump LLVM_NM=$B/llvm-nm make check FEATURES=rtt
LLVM_OBJDUMP=$B/llvm-objdump LLVM_NM=$B/llvm-nm make fixture \
     LLC=$B/llc LLVM_LINK=$B/llvm-link OPT=$B/opt LD=$B/ld.lld OBJCOPY=$B/llvm-objcopy
make stack-size-check
```

`image-size-check` enforces the 128 KiB application slot. To read the real IRQ high-water and the
main-stack watermark from a running board over SWire, use the recipes in
[swire.md](swire.md#stack-watermark).

**Flash and observe** (the SWire probe; [swire.md](swire.md)):

```bash
probe-tlsr flash _build/rtt/<stem>.bin --reset
probe-tlsr --elf _build/rtt/<stem> rtt --timeout-ms 20000
probe-tlsr --elf _build/rtt/<stem> read HEARTBEAT
```

`rtt` needs `--elf`: it resolves `_TLSR_RTT` and `HEARTBEAT` from the ELF's
symbol table and refuses to start without it. Pass the RTT build's ELF from its
stage directory, `_build/rtt/<stem>`: `_build/<stem>` is a copy of whichever
selection of that stem was built last. The stream prints the log lines of a
`FEATURES=rtt` image: the boot banner and any `[PANIC]` or `[WD_RESET]` line.
It does not print `HEARTBEAT`; it reads the counter after every poll and exits 2
if the value does not change for `--watchdog-ms` (default 1000), and exits 3 on
a panic line. Both print an `inspect` report first. A panic leaves the core
stalled (`probe-tlsr reset --soft`); a frozen heartbeat soft-reboots a running
core after the report unless `--keep-stalled` is given. Without
`--timeout-ms` or `--until <text>` the stream runs until interrupted; when the
deadline expires it exits 1 with `stream deadline … expired`, which, with no
stall or panic before it, means the image ran cleanly for that long. Running
`read HEARTBEAT` twice, a second apart, shows the counter advancing. A 12 MHz
board is the default bench target; prove clock, RF or timing changes on the
16 MHz board as well.

**HIL suite.** `sdk/hil_acceptance.py` builds and stages the images listed in
`tests/fixtures/hil_matrix.json` and runs the bench suite; stage 6 flashes the
fixture and proves it on silicon, then restores the lamp
([firmware.md](firmware.md#hardware-in-the-loop-acceptance-suite)):

```bash
python3 sdk/hil_acceptance.py --profile 12mhz --dry-run
python3 sdk/hil_acceptance.py --profile 12mhz --stages 0,6
```

A new product has no stage of its own: flash its RTT image with `probe-tlsr`,
check its banner and a live `HEARTBEAT` with `rtt` and `read HEARTBEAT` as
above, then flash the lamp image back
(`probe-tlsr flash _build/lightblemesh.bin --reset`) before the next HIL run.

## 14. Release checklist and "do not" list

Before releasing a product image:

- bump `BUILD_VERSION` (`make bump-version VERSION_FILE=…`); the host OTA tools
  refuse a version that is not newer unless forced;
- pin the identity: `vendor_id`, `product_id`, `manufacturer`, `model` and
  `name` are what phones and the host tools match on;
- ship real `MeshDefaults` credentials, never test values;
- keep the `MAX_PRODUCTION_UNSAFE_BY_CRATE` ceiling equal to the measured count
  (a shipping product is never in `NON_SHIPPING_CRATES`);
- pass every gate in section 13 for the default and RTT selections, including
  `make check TARGET=<stem>` (which writes the product's own baseline) and
  `make stack-size-check`;
- flash it on the bench (both crystals for clock, RF or timing changes) and run
  the full HIL suite.

Do not:

- copy runtime, boot or IRQ code into the product (`entry!`, `platform_init`,
  `start` and `main_loop_iteration` own it);
- edit radio internals to fit a product;
- register or store function pointers (the `hook-field` gate rejects `fn(...)`
  types in product code);
- allocate another packet window;
- poke PAC registers;
- touch reserved peripherals (section 11);
- call `flash_*` directly — use `flash::product_store`;
- reuse a reserved mesh opcode or a platform UART opcode.

## 15. The fixture is a proof, not a supported appliance

`rust/crates/fixture-product` exists so that "the platform is replaceable" is a
linker and silicon result rather than a claim. It is **not shipped and not
supported**.

It has its own `Product` impl, one `entry!` call, identity and `MeshDefaults`
(vendor id `0x02A5`); two mesh opcodes (`0x3c` query, `0x3d` toggle, answered
with `0x3e`); one UART request (`0x80`) and one report (`0x81`); a four-row GATT
service at handles 29–32 with `LoginRequired` access and its own CCCD; a status
publish through `update_local_status`; a 10 ms loop; and one peripheral claim
(TMR1, never unmasked). It has no PWM, no light behaviour, no flash use, no
`on_irq`, no `on_pre_reboot` body, no release path and no default `make` target.
Its manifest has no `tlsr8266-radio` dependency
(`cargo tree -p fixture-product --depth 1` shows the direct edges).

The non-shipping status is enforced: `sdk/check_layering.py` keeps
`NON_SHIPPING_CRATES = {"fixture-product": "fixture_switch"}` and fails if
another workspace member depends on it, if the `fixture_switch` stem appears in
the `Makefile`'s default or `check` surface or in a CI `actions/upload-artifact`
step, or if the fixture and the lamp name each other's vocabulary.

HIL stage 6 runs it on the 12 MHz bench: boot and `HEARTBEAT`, its own identity
advertisement, a refused unauthenticated read (`0x08`), an over-mesh credential
switch driven by `utilities/meshutils/mesh_add.py`, the bridged `0x3c`/`0x3d`
commands with `0x3e` replies, its GATT read/write/notify and its stack
watermarks, then it restores the lamp. The fixture image is staged on the bench
only; CI never uploads it.

## 16. Known limits

- A plain CPU reset that lands during a flash sector erase can leave the boot
  hung until a second reset (pre-existing; unproven for real power cycles).
- The boot OTA copier leaves global interrupts masked on its clean early
  returns until the main task enables them (in `start`).
- RTT streaming does not disturb an OTA transfer. The old limit ("do not stream
  RTT during an OTA") came from `probe-tlsr rtt` itself, and is fixed (issue
  #126). After a successful upload the device runs its ~6 s success indication
  with interrupts masked, so `HEARTBEAT` stops. The 1000 ms `rtt` watchdog then
  stalled the core for its report and left it stalled, so the reboot that
  applies the image never happened. `rtt` now soft-reboots a core it found
  running once the report is written, and the boot copier applies the image.
  The stream still ends there with exit 2. Pass `--watchdog-ms 0` (the
  workaround for older `probe-tlsr` builds as well) to stream through the
  indication and the reboot. If the new image is not an RTT build, the stream
  then ends with exit 1 and a `[probe] no RTT control block …` line.

## API index

The rustdoc is the reference — build it with
`cargo doc -p tlsr8266-platform --no-deps` (and
`cargo doc -p tlsr8266-hal --no-deps` for the HAL items) — and each item's
rustdoc carries a
`# Contract` section (owner, context, blocking, allocation, errors, mutates).

| Item | Crate | Source | Role |
|---|---|---|---|
| `tlsr8266_platform::api::Product` | `tlsr8266-platform` | `rust/crates/tlsr8266-platform/src/api.rs` | the product contract: three required items, six defaulted methods |
| `tlsr8266_platform::api::ProductAttribute` | `tlsr8266-platform` | `rust/crates/tlsr8266-platform/src/api.rs` | one row of the product GATT slice served from handle 29 |
| `tlsr8266_platform::api::MeshRequest` | `tlsr8266-platform` | `rust/crates/tlsr8266-platform/src/api.rs` | a locally delivered mesh command: 6-bit `op`, zero-padded `params` |
| `tlsr8266_platform::api::MeshResponse` | `tlsr8266-platform` | `rust/crates/tlsr8266-platform/src/api.rs` | the `on_mesh` reply: `op <= 0x3f`, up to 8 payload bytes, sent iff `len != 0` |
| `tlsr8266_platform::api::UartRequest` | `tlsr8266-platform` | `rust/crates/tlsr8266-platform/src/api.rs` | a host frame with a product opcode `0x80..=0xFE` |
| `tlsr8266_platform::api::UartResponse` | `tlsr8266-platform` | `rust/crates/tlsr8266-platform/src/api.rs` | the `on_uart` reply, framed with the request's opcode iff `len != 0` |
| `tlsr8266_platform::api::PlatformEvent` | `tlsr8266-platform` | `rust/crates/tlsr8266-platform/src/api.rs` | lifecycle events delivered to `on_event` |
| `tlsr8266_platform::api::PairingEvent` | `tlsr8266-platform` | `rust/crates/tlsr8266-platform/src/api.rs` | pairing and credential events inside `PlatformEvent::Pairing` |
| `tlsr8266_platform::api::PairingPhase` | `tlsr8266-platform` | `rust/crates/tlsr8266-platform/src/api.rs` | re-pair progress (`TimedOut`) |
| `tlsr8266_platform::api::CredentialChange` | `tlsr8266-platform` | `rust/crates/tlsr8266-platform/src/api.rs` | why the credentials in force changed (`Provisioned`, `Reloaded`) |
| `tlsr8266_platform::api::AdminAction` | `tlsr8266-platform` | `rust/crates/tlsr8266-platform/src/api.rs` | administrative pairing action (`PairingDeleted`) |
| `tlsr8266_platform::api::FactoryResult` | `tlsr8266-platform` | `rust/crates/tlsr8266-platform/src/api.rs` | factory reset or kick-out outcome, delivered with interrupts masked |
| `tlsr8266_platform::api::RebootIndication` | `tlsr8266-platform` | `rust/crates/tlsr8266-platform/src/api.rs` | argument of `on_pre_reboot`: OTA success or failure |
| `tlsr8266_platform::api::PlatformError` | `tlsr8266-platform` | `rust/crates/tlsr8266-platform/src/api.rs` | the one error type of every outbound port |
| `tlsr8266_platform::api::ProductIrqSources` | `tlsr8266-platform` | `rust/crates/tlsr8266-platform/src/api.rs` | re-export of the HAL's pending product interrupt set passed to `on_irq` |
| `tlsr8266_platform::mesh::send` | `tlsr8266-platform` | `rust/crates/tlsr8266-platform/src/mesh/mod.rs` | queue one product mesh command on RF (up to 10 params) |
| `tlsr8266_platform::mesh::node::update_local_status` | `tlsr8266-platform` | `rust/crates/tlsr8266-platform/src/mesh/node/mod.rs` | publish this node's two status bytes |
| `tlsr8266_platform::uart::send_product` | `tlsr8266-platform` | `rust/crates/tlsr8266-platform/src/uart/mod.rs` | queue one device-to-host product frame |
| `tlsr8266_platform::gatt::PRODUCT_FIRST_HANDLE` | `tlsr8266-platform` | `rust/crates/tlsr8266-platform/src/gatt/mod.rs` | first product handle (29) |
| `tlsr8266_platform::gatt::Access` | `tlsr8266-platform` | `rust/crates/tlsr8266-platform/src/gatt/mod.rs` | per-direction access of a product row: `Open` or `LoginRequired` |
| `tlsr8266_platform::gatt::AttrBinding` | `tlsr8266-platform` | `rust/crates/tlsr8266-platform/src/gatt/mod.rs` | what serves a row: `Static`, `ConstValue` or `Product { id, read, write }` |
| `tlsr8266_platform::gatt::product_profile_is_valid` | `tlsr8266-platform` | `rust/crates/tlsr8266-platform/src/gatt/validate.rs` | the seven-rule profile validator the build asserts |
| `tlsr8266_platform::gatt::notify` | `tlsr8266-platform` | `rust/crates/tlsr8266-platform/src/gatt/mod.rs` | queue one notification of a product value row |
| `tlsr8266_platform::gatt::AttrRole` | `tlsr8266-platform` | `rust/crates/tlsr8266-platform/src/gatt/mod.rs` | row role: service, declaration, value or descriptor (re-exported from the radio) |
| `tlsr8266_platform::gatt::AttrUuid` | `tlsr8266-platform` | `rust/crates/tlsr8266-platform/src/gatt/mod.rs` | 16- or 128-bit attribute type (re-exported from the radio) |
| `tlsr8266_platform::gatt::AttrPermissions` | `tlsr8266-platform` | `rust/crates/tlsr8266-platform/src/gatt/mod.rs` | read/write/write-without-response permissions (re-exported from the radio) |
| `tlsr8266_platform::gatt::GattReadKind` | `tlsr8266-platform` | `rust/crates/tlsr8266-platform/src/gatt/mod.rs` | Read or Read By Type (re-exported from the radio) |
| `tlsr8266_platform::gatt::GattWriteKind` | `tlsr8266-platform` | `rust/crates/tlsr8266-platform/src/gatt/mod.rs` | Write Request or Write Command (re-exported from the radio) |
| `tlsr8266_platform::gatt::CHAR_PROP_*` | `tlsr8266-platform` | `rust/crates/tlsr8266-platform/src/gatt/legacy_telink.rs` | characteristic property bits for declarations |
| `tlsr8266_platform::gatt::GATT_UUID_*` | `tlsr8266-platform` | `rust/crates/tlsr8266-platform/src/gatt/legacy_telink.rs` | the mandated 16-bit attribute types (`0x2800`, `0x2803`, `0x2902`) |
| `tlsr8266_platform::GattReadRequest` | `tlsr8266-platform` | `rust/crates/tlsr8266-platform/src/lib.rs` | a product read: kind and the `out` buffer (re-exported from the radio) |
| `tlsr8266_platform::GattReadOutcome` | `tlsr8266-platform` | `rust/crates/tlsr8266-platform/src/lib.rs` | `Value(len)`, `Error(AttError)` or `Deferred` (re-exported from the radio) |
| `tlsr8266_platform::GattWriteRequest` | `tlsr8266-platform` | `rust/crates/tlsr8266-platform/src/lib.rs` | a product write: kind and payload (re-exported from the radio) |
| `tlsr8266_platform::GattWriteOutcome` | `tlsr8266-platform` | `rust/crates/tlsr8266-platform/src/lib.rs` | `Accepted` or `Error(AttError)` (re-exported from the radio) |
| `tlsr8266_platform::AttError` | `tlsr8266-platform` | `rust/crates/tlsr8266-platform/src/lib.rs` | ATT error codes a callback may return (re-exported from the radio) |
| `tlsr8266_platform::entry!` | `tlsr8266-platform` | `rust/crates/tlsr8266-platform/src/entry.rs` | the crate-root macro: ABI entry points, IRQ fan-out, task wrappers |
| `tlsr8266_platform::runtime::platform_init` | `tlsr8266-platform` | `rust/crates/tlsr8266-platform/src/runtime/mod.rs` | bring peripherals and UART up, install identity and mesh defaults |
| `tlsr8266_platform::runtime::start` | `tlsr8266-platform` | `rust/crates/tlsr8266-platform/src/runtime/mod.rs` | ordered radio/mesh boot, platform tasks, interrupt enable |
| `tlsr8266_platform::runtime::main_loop_iteration` | `tlsr8266-platform` | `rust/crates/tlsr8266-platform/src/runtime/mod.rs` | one platform main-loop slice; call at least every 10 ms |
| `tlsr8266_platform::runtime::spawn_boot_task` | `tlsr8266-platform` | `rust/crates/tlsr8266-platform/src/runtime/mod.rs` | spawn a boot task, reboot with a log line on failure |
| `tlsr8266_platform::runtime::ble_receive_window_open` | `tlsr8266-platform` | `rust/crates/tlsr8266-platform/src/runtime/mod.rs` | whether a BLE receive window is open or about to open: do not start work that masks interrupts for more than 300 µs |
| `tlsr8266_platform::runtime::RfPower` | `tlsr8266-platform` | `rust/crates/tlsr8266-platform/src/runtime/mod.rs` | the product's TX power choice for `start` (re-exported from the radio) |
| `tlsr8266_platform::define_platform_tasks!` | `tlsr8266-platform` | `rust/crates/tlsr8266-platform/src/tasks.rs` | stamps the platform task wrappers; used by `entry!` |
| `tlsr8266_platform::config::FirmwareIdentity` | `tlsr8266-platform` | `rust/crates/tlsr8266-platform/src/config/identity.rs` | vendor/product ids, version and the DIS/GAP strings |
| `tlsr8266_platform::config::MeshDefaults` | `tlsr8266-platform` | `rust/crates/tlsr8266-platform/src/config/identity.rs` | default mesh credentials and out-of-mesh name |
| `tlsr8266_platform::config::FLASH_MAP` | `tlsr8266-platform` | `rust/crates/tlsr8266-platform/src/config/flash_map.rs` | the fixed flash map, the one source of flash addresses |
| `tlsr8266_platform::config::RegionKind` | `tlsr8266-platform` | `rust/crates/tlsr8266-platform/src/config/flash_map.rs` | names a flash-map region (e.g. `Product`) |
| `tlsr8266_platform::config::PeripheralClaim` | `tlsr8266-platform` | `rust/crates/tlsr8266-platform/src/config/peripheral.rs` | one entry of the product's claim table |
| `tlsr8266_platform::config::PeripheralId` | `tlsr8266-platform` | `rust/crates/tlsr8266-platform/src/config/peripheral.rs` | a claimable hardware unit, including `Gpio(pin)` |
| `tlsr8266_platform::config::claims_are_valid` | `tlsr8266-platform` | `rust/crates/tlsr8266-platform/src/config/peripheral.rs` | compile-time reserved/duplicate check of a claim table |
| `tlsr8266_platform::flash::product_store` | `tlsr8266-platform` | `rust/crates/tlsr8266-platform/src/flash/product_store.rs` | bounds-checked read/write/erase of the 4 KiB product sector |
| `tlsr8266_platform::ota::BOOT_CONFIG` | `tlsr8266-platform` | `rust/crates/tlsr8266-platform/src/ota/boot.rs` | the platform-owned OTA boot-copier configuration |
| `tlsr8266_platform::uprintln!` | `tlsr8266-platform` | `rust/crates/tlsr8266-platform/src/log/mod.rs` | formatted log line to the UART host (and RTT) |
| `mesh_protocol::legacy::platform::RESERVED_MESH_OPS` | `mesh-protocol` | `rust/crates/mesh-protocol/src/legacy/platform.rs` | mesh opcodes the platform owns |
| `mesh_protocol::legacy::platform::is_reserved_mesh_op` | `mesh-protocol` | `rust/crates/mesh-protocol/src/legacy/platform.rs` | whether an opcode is reserved |
| `tlsr8266_hal::mcu::irq_i::PRODUCT_IRQ_SOURCES` | `tlsr8266-hal` | `rust/crates/tlsr8266-hal/src/mcu/irq_i.rs` | the two product-owned interrupt bits (TMR1, GPIO) |
| `tlsr8266_hal::mcu::irq_i::ProductIrqSources` | `tlsr8266-hal` | `rust/crates/tlsr8266-hal/src/mcu/irq_i.rs` | pending product sources: `is_tmr1`, `is_gpio`, `any` |
| `tlsr8266_hal::mcu::irq_i::irq_enable_gpio` | `tlsr8266-hal` | `rust/crates/tlsr8266-hal/src/mcu/irq_i.rs` | unmask the shared GPIO pin interrupt |
| `tlsr8266_hal::mcu::irq_i::irq_enable_tmr1` | `tlsr8266-hal` | `rust/crates/tlsr8266-hal/src/mcu/irq_i.rs` | unmask the TMR1 interrupt |
| `tlsr8266_hal::mcu::gpio::gpio_set_interrupt_en` | `tlsr8266-hal` | `rust/crates/tlsr8266-hal/src/mcu/gpio.rs` | arm or disarm one pin's interrupt |
| `tlsr8266_hal::mcu::gpio::gpio_set_interrupt_pol` | `tlsr8266-hal` | `rust/crates/tlsr8266-hal/src/mcu/gpio.rs` | select one pin's interrupt polarity |
| `tlsr8266_hal::mcu::gpio::gpio_read` | `tlsr8266-hal` | `rust/crates/tlsr8266-hal/src/mcu/gpio.rs` | read one pin's level (find which pin fired) |
