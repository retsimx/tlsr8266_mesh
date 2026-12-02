# Products

The firmware is a platform plus a product. `tlsr8266-platform` owns everything
that is not specific to an appliance — the mesh runtime, the GATT profile, OTA,
the UART bridge, pairing, the boot order, the flash map and the diagnostics —
and a *product* supplies the rest: an identity, a radio configuration, an OTA
boot configuration, the `Product` behaviour and the ABI entry points the final
TC32 image needs.

There are two products in this repository:

| Product | Package | Ships |
|---|---|---|
| the lamp (`rust/src`) | `tlsr8266_mesh` | yes — this is what `make` builds |
| the two-command switch (`rust/crates/fixture-product`) | `fixture-product` | **no** — it is a proof, see [below](#the-fixture-is-a-proof-not-a-supported-appliance) |

This page describes the contract and the steps to add a third. The
build top level is covered in [firmware.md](firmware.md#products-and-build-inputs).

## The product contract

`tlsr8266_platform::api::Product` is the whole interface between a product and
the platform:

| Member | The product owns |
|---|---|
| `type GattId` | the handle type of the product's own GATT attributes (`Infallible` when there are none) |
| `const PROFILE` | the product's `ProductAttribute` slice; `&[]` is legal |
| `on_mesh` | the product's mesh opcodes: `Reply`, apply-and-reply, or `Ignored` |
| `on_uart` | the product's UART opcodes; the platform owns the reserved range and forwards only what is left |
| `on_gatt_read` / `on_gatt_write` | reads and writes of the product's own attributes |
| `on_status` | the product's status record |
| `on_event` / `on_pre_reboot` | platform lifecycle notifications |

The platform never names a product. It reaches one through three monomorphised
shells, which the product instantiates once:

```rust
pub type SwitchPlatform      = tlsr8266_platform::api::Platform<SwitchProduct>;
pub type SwitchPlatformGatt  = tlsr8266_platform::gatt::PlatformGatt<SwitchProduct>;
pub type SwitchPlatformRadio = tlsr8266_platform::coex::PlatformRadio<SwitchProduct>;

tlsr8266_platform::define_platform_tasks!(switch_platform_tasks, SwitchProduct);
```

`define_platform_tasks!` stamps the platform's mesh and UART task wrappers for
the concrete product and implements `runtime::PlatformTaskSet`, so
`runtime::spawn_platform_tasks::<P>()` can start them without the platform ever
constructing a product task type.

`Product::on_status` has no production caller today: the lamp publishes its
on/off state by calling the platform's node table directly, not through the
trait method. The method is still part of the contract and the fixture answers
it.

## What a product has to own

### ABI entry points

These cannot live in a library. The reset vector, the interrupt controller and
rustc's language-item rules all resolve them in the final artifact.

| Item | Where the body lives | What the product writes |
|---|---|---|
| `#[panic_handler]` | `tlsr8266_platform::panic::panic_impl` | a handler that forwards to it |
| `main_entrypoint` | `tlsr8266_platform::runtime::boot` | a `#[no_mangle] extern "C" fn` that passes the product's `OtaBootConfig` and its `spawn_main` |
| `irq_handler` | the HAL, radio and platform owners of each source | a `#[no_mangle] #[link_section = ".ram_code"] extern "C" fn` that fans out to them |
| `tlsr8266_handle_system_interrupts` | the same fan-out | `#[export_name]` on the out-of-line helper, because `sdk/stack_analysis.py` resolves the IRQ root through that name |

A product does not own the reset vector, the pre-cache stub or the IRQ frame:
`tlsr8266_hal::rt` emits those, and the product's `Cargo.toml` turns the `rt`
feature on for its HAL dependency. `fn(&Spawner)` is the only function-pointer
type in the platform surface, and it is a *parameter* of `runtime::boot`, not a
stored hook — `sdk/check_layering.py` rejects stored `fn(...)` fields.

### Identity and configuration

A product supplies its own values; the platform installs them and derives the
rest:

| Value | Type | Consumed by |
|---|---|---|
| manufacturer, model, device name, vendor id, product id, capabilities | `config::FirmwareIdentity` | `install_config`, the GATT identity and the vendor advertisement |
| mesh name, password, password-encode key, LTK, out-of-mesh name, pairing flag | `tlsr8266_radio::RadioConfig` | `install_config`, the pairing state machine |
| ready-flag address/value, staging address, header offset, image ceiling, sector size | `tlsr8266_platform::ota::OtaBootConfig` | `runtime::boot`'s OTA recovery |
| peripheral claims | `config::PeripheralClaim` slice | `claims_are_valid` at compile time, and the `reserved-peripheral` rule |

`OtaBootConfig` is a by-value `const`, never a `static`: the boot copy erases
`.rodata`, so the configuration has to be materialised as immediates before the
erase. Flash addresses are not product configuration — the one source is
`tlsr8266_platform::config::FLASH_MAP`.

### The `Product` implementation

The platform hands `on_mesh` the canonical 17-byte payload `[op, params0..15]`
with the 6-bit operation byte already masked. A product answers only its own
opcodes and returns `ProductResult::Ignored` for everything else, so the platform
keeps ownership of the rest.

The fixture is the smallest complete example: two opcodes, one byte of state.

## Adding a product

1. **Create the crate.** A second product lives in its own workspace member at
   `rust/crates/<name>/` (the fixture is `rust/crates/fixture-product/`, package
   `fixture-product`, library name `fixture_product`; the lamp predates the split
   and keeps `rust/src/`). Give it its own `version.rs` holding
   `pub const BUILD_VERSION: u32`, so `--version-file` has a real product input
   to read.
2. **Declare the member** in `rust/Cargo.toml` (`members`), keeping the root
   package first.
3. **Write the crate root**: the three ABI entry points above, plus
   `mod app`, `mod config`, `mod irq`, `mod ota`, `mod product` — the same shape
   as `rust/src/` and `rust/crates/fixture-product/src/`.
4. **Write `app.rs`** in the platform's normative boot order:
   `runtime::platform_init()` → `install_config(...)` → `rf_drv_init(...)` →
   the product's `user_init` → `spawn_platform_tasks::<P>()` → the product's own
   boot tasks → `runtime::enable_and_report()`, then the main loop. Do not
   reorder the first three: the first advertisement must already carry the
   product's identity.
5. **Teach the gates about the crate** in `sdk/check_layering.py`:
   `DEFAULT_CRATE_ROOTS` (so the universal rules audit it), `CARGO_DAG` (its
   workspace and external edges), and either
   `MAX_PRODUCTION_UNSAFE_BY_CRATE` (a shipping product, with its measured
   ceiling) or `NON_SHIPPING_CRATES` (a proof product, with its image stem — see
   [below](#the-fixture-is-a-proof-not-a-supported-appliance)).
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

| It has | It does not have |
|---|---|
| its own `Product` impl, entry points, identity, `RadioConfig` and `OtaBootConfig` | PWM channels, light transitions or any lamp behaviour |
| two mesh opcodes: `0x3c` query and `0x3d` toggle, answered with `0x3e` plus one byte of state | a product GATT characteristic (`GattId = Infallible`, `PROFILE = &[]`) |
| its own vendor id `0x02A5`, identity strings, mesh credentials and 10 ms loop cadence | a vendor advertisement payload or any UART opcode |
| one peripheral claim, TMR1, proved by `claims_are_valid` at compile time | a release path, a CI artifact or a default `make` target |
| its own `BUILD_VERSION` file and its own `OtaBootConfig` image ceiling | support as a shipped product |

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
