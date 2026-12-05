# Products

The firmware is a platform plus a product. `tlsr8266-platform` owns everything
that is not specific to an appliance — the mesh runtime, the GATT profile, OTA,
the UART bridge, pairing, the boot order, the flash map and the diagnostics —
and a *product* supplies the rest: an identity, its mesh defaults, its `Product`
behaviour and its own hardware init and loop work. The ABI entry points the final
TC32 image needs are one `entry!` call, not product code.

There are two products in this repository:

| Product | Package | Ships |
|---|---|---|
| the lamp (`rust/src`) | `tlsr8266_mesh` | yes — this is what `make` builds |
| the two-command switch (`rust/crates/fixture-product`) | `fixture-product` | **no** — it is a proof, see [below](#the-fixture-is-a-proof-not-a-supported-appliance) |

This page describes the contract and the steps to add a third. The
build top level is covered in [firmware.md](firmware.md#products-and-build-inputs).

## The product contract

`tlsr8266_platform::api::Product` is the whole interface between a product and
the platform. Three members are required; every behaviour beyond them has a
contract-guaranteed default:

| Member | Kind | The product owns |
|---|---|---|
| `type GattId` | required | the handle type of the product's own GATT attributes (`Infallible` when there are none) |
| `const PROFILE` | required | the product's `ProductAttribute` slice; `&[]` is legal |
| `on_mesh` | required | the product's mesh opcodes; the platform replies iff `response.len != 0` |
| `on_uart` | default: no reply | the product's UART opcodes; the platform replies iff `response.len != 0` |
| `on_gatt_read` | default: `ReadNotPermitted` | reads of the product's own attributes |
| `on_gatt_write` | default: `WriteNotPermitted` | writes of the product's own attributes |
| `on_event` | default: does nothing | platform lifecycle notifications |
| `on_irq` | default: does nothing | the product-owned interrupt sources (TMR1 and the GPIO pin interrupt), already acknowledged by the platform |
| `on_pre_reboot` | default: does nothing | the final indication before a reboot |

The product's slice of the GATT table is the other half of `PROFILE`'s contract.
The platform's rows occupy handles 1..=28; the product's rows start at
`PRODUCT_FIRST_HANDLE` (29) and take consecutive handles from there. The
platform validates the slice with `product_profile_is_valid` and asserts it in
`PlatformGatt::<P>::legacy_profile()`, so a malformed profile is a build
failure, not a runtime surprise — `cargo build`, `cargo test` and the TC32 build
run the assert, while `cargo check`/clippy do not (it is
post-monomorphisation). The validator checks the service/declaration/value
shape, the `NOTIFY`→CCCD pairing, the mandated UUIDs, the allowed bindings and
`len <= max_len <= 20`; `len`/`max_len` themselves are not enforced when a row
is served. A product binding also declares access per direction:
`Product { id, read: Access, write: Access }`, where `Access` is `Open` or
`LoginRequired` (the default). While the central has no mesh login, a
`LoginRequired` row is answered with ATT error `0x08` (Insufficient
Authorization) before `on_gatt_read`/`on_gatt_write` is called. Two refinements
of that picture: the radio's ATT permission gate runs before the access
declaration, so an operation the row's permissions do not allow is refused by
the server itself (a Write Request is acknowledged without reaching the product,
a Write Command is silent) and `0x08` only appears where those permissions
already allow it; and Read By Type skips a gated row — a later matching row may
still be returned, and otherwise the central gets `0x0a` for the request's start
handle rather than `0x08`.

The platform does not serialise the methods against each other, and each has its
own execution context: `on_mesh` runs in the Embassy `mesh_rx` task (thread
mode, not an interrupt); `on_uart` runs in the Embassy `uart_rx` task;
`on_gatt_read` and `on_gatt_write` run in the RF RX interrupt; `on_event` runs in
the context that raised the event, which can be an interrupt or masked
interrupts immediately before a reboot; `on_irq` runs on the shared IRQ stack
with its pending sources already acknowledged, so it must latch and defer; and
`on_pre_reboot` runs in the TMR0 or SYSTEM_TIMER interrupt immediately before the
platform latches the reset. Shared state therefore needs interior mutability or
a critical section, and no method may block: under masked interrupts only a
busy-wait indication works.

The platform never names a product. It reaches one through the `P: Product`
bound on its generic entry points, and two zero-sized adapters turn the product
into the platform's backends: `PlatformRadio<P>` is named as the type argument
that initialises the radio link, and `PlatformGatt<P>` is the GATT server's
backend parameter. Neither is constructed or stored, so a product is declared
directly:

```rust
use tlsr8266_platform::api::{MeshRequest, MeshResponse, Product, ProductAttribute};

pub struct SwitchProduct;

impl Product for SwitchProduct {
    type GattId = core::convert::Infallible;
    const PROFILE: &'static [ProductAttribute<Self::GattId>] = &[];

    fn on_mesh(_request: MeshRequest, _response: &mut MeshResponse) {
        // Answer the product's own opcodes; leave response.len at 0 for the rest.
    }
}

// The product crate root: the ABI entry points, the interrupt fan-out and the
// platform task wrappers, all stamped for this concrete product.
tlsr8266_platform::entry!(product = SwitchProduct, main = app::main_task);
```

`entry!` expands `define_platform_tasks!` for the concrete product, which
implements `runtime::PlatformTaskSet` so `runtime::spawn_platform_tasks::<P>()`
can start the mesh and UART tasks without the platform ever constructing a
product task type. The product does not name `coex::PlatformRadio<P>` itself:
the expansion supplies it (`rust/crates/tlsr8266-platform/src/entry.rs`).

A product publishes its node status through the platform's node table, not
through the trait: `tlsr8266_platform::mesh::node::update_local_status` takes the
two status bytes as `[u8; 2]`. It is callable from any context, marks the
local record online and dirty, and, when host observations are enabled, emits one
node-change observation. The platform
carries the two bytes verbatim into the BLE node report and the host observation
frames; the UART host sees `par[0] != 0` as this node's on/off bit. `start`
publishes the initial status for every product: one node-record write inside the
boot steps (the lamp's flash-store restore can publish once before it, so a lamp
boot emits two such frames). After that the lamp republishes with
`device_status_update` on a change. The fixture's mesh toggle and its GATT write
only latch the new state and raise `REPORT_DUE`, and its main loop calls
`report_if_due()` once after `main_loop_iteration`: the latch is cleared and one
`publish()` writes the record, so two changes in one 10 ms loop coalesce into a
single report of the latest state. That record write also queues the platform's
`NodeStatus` observation; the fixture's own outbound frames — the UART `0x81`
state report, the GATT notification and the mesh `0x3e` broadcast — are separate
and live in `announce()`. The loop's `publish()` writes the record and then
announces, while the boot calls `announce()` alone because `start` already wrote
the record.

## What a product has to own

### ABI entry points

These cannot live in a library. The reset vector, the interrupt controller and
rustc's language-item rules all resolve them in the final artifact, so
`tlsr8266_platform::entry!` expands them in the product crate:

```rust
tlsr8266_platform::entry!(product = SwitchProduct, main = crate::app::main_task);
```

| Item | Where the body lives | What the expansion writes |
|---|---|---|
| `#[panic_handler]` | `tlsr8266_platform::panic::panic_impl` | `__tlsr8266_panic` forwarding to it (gated on `target_os = "none"`) |
| `main_entrypoint` | `tlsr8266_platform::runtime::boot` | `#[no_mangle] extern "C" fn` that passes a private `spawn_main` |
| `irq_handler` | the HAL, radio and platform owners of each source | `#[no_mangle] #[link_section = ".ram_code"] extern "C" fn` that brackets the RF path and calls the fan-out |
| `tlsr8266_handle_system_interrupts` | the same fan-out | `#[export_name]` on the out-of-line helper, because `sdk/stack_analysis.py` resolves the IRQ root through that name |

The symbol names are contracts, not style choices: `irq_handler` is called
by the TC32 reset vector, `main_entrypoint` is the vector's boot branch,
`tlsr8266_handle_system_interrupts` is in `OPT_PRESERVE_ROOTS` and the stack
gate's strict indirect allowlist, and the out-of-line `handle_system_timer_irq`
shim is the symbol the gate attributes the BLE state machine's frame to. They are
defined once, in `rust/crates/tlsr8266-platform/src/entry.rs`, so a product
cannot get them wrong.

A product does not own the reset vector, the pre-cache stub or the IRQ frame:
`tlsr8266_hal::rt` emits those, and the product's `Cargo.toml` turns the `rt`
feature on for its HAL dependency. `fn(&Spawner)` is the only function-pointer
type in the platform surface, and it is a *parameter* of `runtime::boot`, not a
stored hook — `sdk/check_layering.py` rejects stored `fn(...)` fields.

### Identity and configuration

A product supplies its own values; the platform installs them and derives the
rest. `install_config(identity, mesh)` takes exactly two inputs:

| Value | Owner | Consumed by |
|---|---|---|
| `vendor_id` | `config::FirmwareIdentity` | the primary advertisement and the scan response (`manufacture_id` and `mesh_product_uuid`), and every mesh frame's vendor id |
| `product_id` | `config::FirmwareIdentity` | the scan response's `product_uuid` |
| `firmware_version` | `config::FirmwareIdentity` | DIS Firmware Revision (0x2A26), the SRAM identity record and the mesh OTA start answer |
| `manufacturer`, clamped to 16 bytes | `config::FirmwareIdentity` | DIS Manufacturer Name (0x2A29) |
| `model`, clamped to 12 bytes | `config::FirmwareIdentity` | DIS Model Number (0x2A24) |
| `name`, clamped to 19 bytes | `config::FirmwareIdentity` | GAP Device Name (0x2A00) |
| mesh name, password, password-encode key, LTK, out-of-mesh name, pairing flag | `config::MeshDefaults` | `install_config`, the pairing state machine and credential persistence |
| peripheral claims | `config::PeripheralClaim` slice | `claims_are_valid` at compile time, and the `reserved-peripheral` rule |

`MeshDefaults` replaces `RadioConfig` as the home of the mesh credentials. The
radio's own configuration is only `RadioConfig { vendor_id }`, fed from the
identity, so no mesh credential lives in a struct named "radio". The platform
builds both identity-derived payloads — the advertisement's manufacturer data
and the scan response — from the identity, the MAC and the device address; see
[`ble_hardware_reference.md` §8.2](ble_hardware_reference.md#82-advertising-data-construction).

The OTA boot configuration is **not** a product input.
`tlsr8266_platform::ota::BOOT_CONFIG` is a platform `const` built from the flash
layout, and `runtime::boot` passes it to the boot copier by value; the product
cannot supply or change it. It is a `const`, never a `static`: the boot copy
erases `.rodata`, so the configuration has to be materialised as immediates
before the erase. Flash addresses are not product configuration — the one source
is `tlsr8266_platform::config::FLASH_MAP`.

### The `Product` implementation

The platform hands `on_mesh` a `MeshRequest`: `op` is the 6-bit operation byte
already masked to `0..=0x3f`, and `params` is its zero-padded 16-byte parameter
block. A product answers only its own opcodes and fills `MeshResponse { op,
payload, len }`, whose `op` must also be `<= 0x3f` and whose payload cap is 8
bytes for every reply origin. Leaving `response.len == 0` means the platform
sends nothing, so it keeps ownership of the rest.

The platform owns the reserved mesh opcode namespace,
`mesh_protocol::legacy::platform::RESERVED_MESH_OPS` (`0x00`, `0x02`, `0x09`,
`0x0a`, `0x14..=0x17`, `0x1d`, `0x20`, `0x21`, `0x23..=0x29`, `0x2a`, `0x2b`,
`0x31`, `0x32`, `0x34`, `0x35`). `on_mesh` never receives a reserved op, and a
product reply whose `op` is reserved is refused: no frame goes on RF and nothing
reaches the phone. Product opcodes therefore live in the free ranges `0x01`,
`0x03..=0x08`, `0x0b..=0x13`, `0x18..=0x1c`, `0x1e`, `0x1f`, `0x22`,
`0x2c..=0x30`, `0x33` and `0x36..=0x3f`; `0x1a` (status read) and `0x1b` (status
reply) stay product opcodes rather than joining the reserved list.

A product must use different opcodes for a request and its reply. The bridge
remembers one awaited request sequence, and a reply to a request the product
itself sent is delivered back to `on_mesh`; reusing the opcode would make that
reply indistinguishable from a fresh request.

A bridged product reply reaches the phone for any non-reserved op. A remote
`0x1b`, by contrast, reaches the phone only as the answer to a running `0x1a`
read, through the platform's status window.

Three limits of that single awaited slot are known and pinned by tests:

- a bridged product reply delivered into a running `0x1a` read can be dropped for
  a node that already answered that read (duplicate source), or can cause such a
  node to be told not to answer;
- only one bridged request is awaited at a time, so a late reply to an earlier
  request reaches `on_mesh` as a request — which is why a request and its reply
  must use different opcodes;
- a relayed copy of a reply that was already delivered can reach the phone again
  after a status-read stop; it is recognisable by its request sequence and
  address.

The fixture is the smallest complete example: two mesh opcodes, one UART opcode
and one byte of state.

## Adding a product

1. **Create the crate.** A second product lives in its own workspace member at
   `rust/crates/<name>/` (the fixture is `rust/crates/fixture-product/`, package
   `fixture-product`, library name `fixture_product`; the lamp predates the split
   and keeps `rust/src/`). Give it its own `version.rs` holding
   `pub const BUILD_VERSION: u32`, so `--version-file` has a real product input
   to read.
2. **Declare the member** in `rust/Cargo.toml` (`members`), keeping the root
   package first.
3. **Write the crate root**: one `tlsr8266_platform::entry!(product = P, main =
   app::main_task)` call, plus `mod app`, `mod config`, `mod product` — the same
   shape as `rust/src/` and `rust/crates/fixture-product/src/`. There is no
   `mod irq` and no `mod ota`: the interrupt glue and the boot configuration are
   platform code.
4. **Write `app.rs`** in the platform's normative boot order: the product's
   `#[embassy_executor::task] main_task` calls
   `runtime::platform_init(identity, mesh)`, then does its own hardware init and
   prints its banner, then calls
   `runtime::start::<P>(&spawner, power, status)`, then runs its own boot tasks
   and a loop of `Timer::after(...)` + `runtime::main_loop_iteration::<P>()` +
   its own work. Do not add boot steps around those two calls: the identity
   install, the radio, mesh, security and task order all live inside `start`.
5. **Teach the gates about the crate** in `sdk/check_layering.py`: the audited
   roots need no table entry. `workspace_crate_roots` derives them from
   `cargo metadata --no-deps`, and a crate is recognised as a product tree
   because its root module invokes `tlsr8266_platform::entry!` (the crate that
   defines `macro_rules! entry` is excluded), so the `reserved-peripheral` and
   `hook-field` rules apply to it automatically. Keep that invocation in
   `lib.rs` (or `main.rs` for a binary crate): the scan reads only the crate
   root, so expanding `entry!` from a submodule is not detected and the tree
   would not get those rules. The remaining per-product items are `CARGO_DAG`
   (its workspace and external edges),
   `MAX_PRODUCTION_UNSAFE_BY_CRATE` (a shipping product, with its measured
   ceiling) or `NON_SHIPPING_CRATES` (a proof product, with its image stem — see
   [below](#the-fixture-is-a-proof-not-a-supported-appliance)), and the
   build/baseline surface in the next step.
6. **Give it a build surface.** Either pass the product inputs per invocation
   (next section) or add a target to the `Makefile` the way `fixture` does. A
   shipping product normally just overrides the four defaults; a second default
   target would need a product-selection design of its own.

## Building a product

`sdk/build_firmware.py` has no product literals. Four independent flags select
the product, and each one is also a cache input:

| Flag | Driver default | Makefile variable |
|---|---|---|
| `--package` | `tlsr8266_mesh` | `PACKAGE` |
| `--image-name` | `lightblemesh` | `TARGET` |
| `--version-file` | `rust/src/version.rs` | `VERSION_FILE` |
| `--linker-script` | `sdk/boot.link` | `LINKER_SCRIPT` |

`PACKAGE` is the Cargo package; `TARGET` is only the output stem, so the two are
deliberately separate. The default `make` produces `_build/lightblemesh` and
`_build/lightblemesh.bin` exactly as before.

The fixture, built through the driver directly:

```bash
B=/path/to/llvm/build-native/bin
python3 sdk/build_firmware.py \
    --package fixture-product \
    --image-name fixture_switch \
    --version-file rust/crates/fixture-product/src/version.rs \
    --llc $B/llc --llvm-link $B/llvm-link --opt $B/opt \
    --ld $B/ld.lld --objcopy $B/llvm-objcopy
```

The same selection through the Makefile variables:

```bash
make PACKAGE=fixture-product \
     TARGET=fixture_switch \
     VERSION_FILE=rust/crates/fixture-product/src/version.rs
```

and the checked-in target, which also runs the two static gates against the
product's own stack baseline:

```bash
make fixture
```

All three produce `_build/fixture_switch` and `_build/fixture_switch.bin`. Every
selection keeps its intermediates under `_build/<feature_slug>/`; the fixture
shares `_build/default/` with the light build, so a light build immediately
after a fixture build re-links once before the manifest cache hits again.

A new product is built the same way with its own package, stem and version file.
The linker script stays `sdk/boot.link` unless the product has a reason to
change the memory map.

## Gating a product

The same gates run for every product:

```bash
cd rust && cargo fmt --all --check
cd rust && cargo clippy --workspace --all-targets \
    --target i686-unknown-linux-gnu -- -D warnings
cd rust && cargo check -p <package> --target thumbv6m-none-eabi
cd rust && ./run_tests.sh
python3 sdk/check_layering.py
LLVM_OBJDUMP=$B/llvm-objdump LLVM_NM=$B/llvm-nm make check
```

For the fixture, `make check` is replaced by `make fixture`, which points
`STACK_BASELINE` at `_build/stack-baseline-fixture.json` and reuses the same
128 KiB application-slot ceiling. A shipping product that gets a Makefile target
should follow the same pattern: its own baseline file, the same image gate.

CI (`firmware` job) runs `make fixture` and asserts `main_entrypoint` and
`irq_handler` are present in the linked image. It uploads no fixture artifact:
`Upload firmware artifact` still names `_build/lightblemesh.bin` only, and the
`non-shipping fixtures` gate fails the build if that ever changes.

## The fixture is a proof, not a supported appliance

`rust/crates/fixture-product` exists so that "the platform is replaceable" is a
linker result rather than a claim. It is a two-command switch, and it is not an
appliance.

Its manifest composes `tlsr8266-platform`, `tlsr8266-hal` and `mesh-protocol`
only: there is no `tlsr8266-radio` dependency, so a product that builds proves the
platform re-exports everything a product needs. The direct-edge check is
`cargo tree -p fixture-product --depth 1`.

| It has | It does not have |
|---|---|
| its own `Product` impl, one `entry!` call, identity and `MeshDefaults` | PWM channels, light transitions or any lamp behaviour |
| two mesh opcodes: `0x3c` query and `0x3d` toggle, answered with `0x3e` plus one byte of state | a product GATT profile larger than its one four-row service |
| a four-row product GATT service at handles 29–32 (`GattId = FixtureAttr`): a 16-byte service UUID, a read/write state characteristic (`0x1a`), its CCCD descriptor and a state notification when the central has subscribed | indications, or notifications longer than 20 bytes |
| two UART opcodes: `0x80` read-state, answered with one byte of switch state, and `0x81` state reports sent to the host; a platform-built vendor advertisement carrying its own MAC prefix and `product_uuid` | a hand-written advertisement payload — the platform builds both payloads from the identity, the MAC and the device address |
| a status publish through `update_local_status` on every state change, and its own `announce` frames once at boot after `start` wrote the record | a release path, a CI artifact or a default `make` target |
| its own vendor id `0x02A5`, identity strings, mesh credentials, `BUILD_VERSION` file, image ceiling, a 10 ms loop cadence and one peripheral claim (TMR1, proved by `claims_are_valid`) | support as a shipped product |

The fixture's loop calls `main_loop_iteration::<FixtureProduct>()`, so it now
commits a due over-mesh re-pair exactly as the lamp does — that step is in the
platform slice, not in the lamp's loop. Its `rtt` feature forwards to
`tlsr8266-platform/rtt`, the same way the lamp's does, and its `on_irq` is the
default no-op: it owns TMR1 only as a peripheral claim, the platform's boot mask
leaves that interrupt masked, and the product never unmasks it.

Both products get their advertisement from the platform: `start` calls
`advertising::publish()` as step 8, after the radio link is initialised and the
factory-reset sequence has returned, and before the initial status publish. The
fixture's manufacturer data therefore carries its own MAC prefix and its scan
response `product_uuid` is `0x0001` — not the MAC `0` and `0x1234` the radio
statics used to serve. A MAC that has not loaded yet reads as `0`, and nothing is
transmitted before interrupts are enabled.

The state characteristic and the mesh toggle share one latch: `set_state` stores
the state and raises `REPORT_DUE`, and a one-byte `0`/`1` write to `State` does
the same from the RF interrupt. Nothing publishes from the interrupt — the GATT
write only latches the state. After `main_loop_iteration` the loop runs
`report_if_due`, which clears the latch and publishes the latest state in all
four outbound directions: the node record (`update_local_status([state, 0])`), a
mesh state report (`0x3e` to `0xffff`), a UART state frame (`0x81`) and, when the
central has subscribed, a notification of the state characteristic. Two writes in
one 10 ms loop coalesce into one report of the latest state.

The fixture also boots on silicon now. HIL stage 6 flashes it and proves its own
identity advertisement, an over-mesh credential switch driven by `mesh_add.py`,
a bridged `0x3c`/`0x3d` product command and reply, its own GATT
read/write/notify, and its stack watermarks against the image baseline, then
restores the lamp. That stage runs on the bench only: the fixture is still
absent from every release and every CI upload path (see
[the acceptance suite](firmware.md#hardware-in-the-loop-acceptance-suite)).

The non-shipping status is enforced, not just documented. `sdk/check_layering.py`
keeps `NON_SHIPPING_CRATES = {"fixture-product": "fixture_switch"}` and fails
the build if:

- another workspace member depends on `fixture-product` (normal, dev or build);
- the `fixture_switch` stem appears in the `Makefile`'s default or `check`
  prerequisite surface, or in a CI `actions/upload-artifact` step;
- `fixture-product` names lamp vocabulary, or the platform or the lamp names
  the fixture's (`platform-purity`, `product-purity`, `fixture-purity`).

Adding a second proof product means a `CARGO_DAG` row plus an entry in
`NON_SHIPPING_CRATES`; the shipping trees are untouched.
