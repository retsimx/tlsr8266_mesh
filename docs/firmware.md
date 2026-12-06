# Firmware Development Guide

## Toolchain Versions

`rust/rust-toolchain.toml` pins the Rust toolchain to `nightly-2026-11-20` (`minimal` profile) with:
- **Components**: `rust-src` (for `-Z build-std=core`), `rustc`, `rustfmt`, `clippy`, and `llvm-tools`
- **Targets**:
  - `thumbv6m-none-eabi` for compiling the firmware to LLVM IR
  - `i686-unknown-linux-gnu` for running host tests (`./rust/run_tests.sh`) and Clippy

> **Note:** Make sure you have `rustup` installed. Running Cargo or `rustup show` inside `rust/` automatically installs the pinned `nightly-2026-11-20` toolchain, targets, and components from `rust/rust-toolchain.toml`. Additionally, `rustc`'s LLVM major version must not exceed the `retsimx/llvm-project` (`tc32` branch) fork's LLVM major version (`sdk/build_firmware.py` enforces this check).

## Building the Firmware

The firmware builds entirely with LLVM: a forked ARM backend lowers whole-program Rust IR straight to TC32 ELF objects (the core is standard ARMv4T Thumb-1 with a permuted top nibble), `ld.lld` links them, and `llvm-objcopy` produces the flash image. Telink's proprietary `tc32-elf-*` binutils are no longer used or vendored.

### Build Process

`sdk/build_firmware.py` (invoked by `make`) orchestrates the whole-module LLVM IR pipeline:

1. **Generate per-crate LLVM IR**: Cargo builds `rust/Cargo.toml` (a seven-package workspace: the two products `tlsr8266_mesh` and the non-shipping `fixture-product`, plus the `crates/mesh-protocol`, `crates/tlsr8266-pac`, `crates/tlsr8266-hal`, `crates/tlsr8266-radio` and `crates/tlsr8266-platform` libraries; `cargo build --package <package> --lib --release -Z build-std=core --target thumbv6m-none-eabi --message-format=json`, where `<package>` is the driver's `--package`, default `tlsr8266_mesh`) with `RUSTFLAGS="--emit=llvm-ir"`, emitting `.ll` IR files for `core`, dependencies, and the first-party crates. `sdk/build_firmware.py` maps Cargo's JSON `compiler-artifact` records to their exact `.ll` modules and links all first-party modules.

2. **Link and optimize whole-program IR**: `llvm-link` merges all selected `.ll` modules into a single bitcode module (`merged.bc`), and `opt` runs the project optimization pipeline (`OPT_PASSES`, inline threshold `50`) to produce `merged_opt.bc`.

3. **Emit a TC32 object**: A patched `llc` from our LLVM fork (`-march=thumb -mcpu=arm9 -mattr=+soft-float,-v6,+tc32`) lowers `merged_opt.bc` directly to an ELF object (`merged.o`) with `--filetype=obj --function-sections --data-sections`. The `+tc32` subtarget feature applies the top-nibble permutation at instruction-encode time; the assembler text layer is standard ARM Thumb-1 and needs no post-processing. The startup code (`reset` vectors and IRQ entry) is Rust `global_asm!` in `tlsr8266-hal`'s `rt` module (`rust/crates/tlsr8266-hal/src/rt/mod.rs`), so it is part of the same module; `RUSTFLAGS` also carries `-C target-feature=+tc32` so the per-CGU target attributes that accompany rustc's file-scope asm include the feature (otherwise `llc` would assemble those asm blocks with its own attribute-derived subtarget and skip the permutation). The five TC32-only status/IRQ instructions are written as pre-encoded `.short` values in that asm because rustc's embedded LLVM validates `global_asm!` but does not know them. The forked LLVM is available at: https://github.com/retsimx/llvm-project (see [LLVM build instructions](#llvm) below).

4. **Link and convert**: `ld.lld --tc32 --gc-sections -T <linker-script> --defsym=BUILD_VERSION=<n>` links `merged.o` into `_build/<image>` (`<linker-script>` is `--linker-script`, default `sdk/boot.link`; `<image>` is `--image-name`, default `lightblemesh`), and `llvm-objcopy -O binary` produces `_build/<image>.bin`. The `--tc32` flag teaches the linker to encode `bl` relocations in TC32 form; `--defsym=BUILD_VERSION` injects the single-sourced version word (`--version-file`, default `rust/src/version.rs`) into the vector table at link time. The same resolved linker-script path is the `-T` argument and the manifest's cache input, so a cache hit cannot claim a script the link did not use. No C runtime archive is linked; Rust's `compiler_builtins` supplies the helpers emitted by the backend.

5. **Flash the firmware**: The binary is flashed to the MCU via SWire (`probe-tlsr`), or over the air by direct BLE OTA, or by over-mesh OTA driven from the host's UART `0x02` bridge.

### What the LLVM fork provides

The fork is a normal LLVM checkout plus a TC32 backend that is selected with the
`+tc32` subtarget feature (implied by `-mcpu=arm9`):

- **MC layer** — applies the TC32 top-nibble permutation when encoding and its
  inverse when disassembling, including NOP/alignment fill (`ARMMCCodeEmitter`,
  `ARMAsmBackend`, `ARMDisassembler`). `llc -S` therefore prints ordinary ARM
  Thumb-1, and `llvm-objdump -d --mattr=+tc32` decodes any TC32 image.
- **Five TC32-only instructions** as first-class TableGen definitions:
  `mcsr`, `mrcs`, `mssr`, `mrss`, `reti` (plus the `t`-prefixed aliases).
- **`ld.lld --tc32`** — encodes `bl` relocations in TC32 form.
- **Codegen fixes** — fences lower to a zero-instruction compiler barrier,
  acquire/release atomics stay native, `pop {…, pc}` returns, no frame pointer,
  and safe `strex`/`mrs`/`msr` handling in `TC32IRFixupPass`.

The ISA reference now lives with the backend:
`llvm/docs/TC32InstructionSet.md` in
[retsimx/llvm-project](https://github.com/retsimx/llvm-project) (`tc32` branch).

`RUSTFLAGS` carries `-C target-feature=+tc32` as well as `--emit=llvm-ir`. That
is load-bearing: `rustc` attaches `target_features` to every file-scope asm
block, and `llc` assembles those blocks with a subtarget built from the
attributes rather than `-mattr`. Without it, `compiler_builtins` helpers would
be emitted unscrambled.

### Building Instructions

From the repository root, run:

```bash
make
```

The built firmware will be in the `_build` directory (`_build/lightblemesh` and `_build/lightblemesh.bin`; use `make FEATURES=rtt` for RTT logging and `make check` to run `stack-check` and `image-size-check`). `sdk/build_firmware.py` resolves `llc`, `llvm-link`, `opt`, `ld.lld`, and `llvm-objcopy` from, in order, the `--llc`/`--llvm-link`/`--opt`/`--ld`/`--objcopy` flags, the `LLC`/`LLVM_LINK`/`OPT`/`LLD`/`LLVM_OBJCOPY` environment variables, a `.env` file at the repository root, and finally `../llvm/build-native/bin/<tool>` then `../llvm/build/bin/<tool>`; `LLC=/path/to/llc make` still works because the Makefile forwards these as flags. Repeated `make` runs are incremental thanks to the per-feature manifest cache, and `make bump-version` is the explicit way to bump the selected product's `BUILD_VERSION`: it edits the file named by `VERSION_FILE` (default `rust/src/version.rs`, so `make bump-version VERSION_FILE=rust/crates/fixture-product/src/version.rs` bumps the fixture instead).

> **Clean builds on toolchain bumps:** Whenever `rust/rust-toolchain.toml` is bumped — especially across Cargo target-layout changes (such as Cargo 1.100+ moving build outputs from `deps/` to `build/<crate>/<hash>/out/`) — run `cd rust && cargo clean` (or `make distclean`) before rebuilding so stale `deps/` artifacts and new `build/` artifacts do not linger together in `rust/target/`. Use `make clean` to wipe `_build` alone, or `make distclean` to wipe `_build` and `rust/target/`.

### Products and build inputs

The build is parameterized by four independent product inputs rather than by a
product preset table. `sdk/build_firmware.py` takes them as flags; the
`Makefile` forwards its four variables verbatim and has no product literals of
its own.

| Flag | Driver default | Makefile variable | Selects |
|---|---|---|---|
| `--package` | `tlsr8266_mesh` | `PACKAGE` | the Cargo package to build |
| `--image-name` | `lightblemesh` | `TARGET` | the ELF/BIN stem under `_build/<slug>/` and `_build/` |
| `--version-file` | `rust/src/version.rs` | `VERSION_FILE` | the file holding `BUILD_VERSION` |
| `--linker-script` | `sdk/boot.link` | `LINKER_SCRIPT` | the `ld.lld -T` script |

`PACKAGE` and `TARGET` are deliberately separate: the package names the Cargo
selection, the stem names the output. All four are cache inputs, so switching
product, version source or linker script cannot reuse another selection's
`merged.o`. The defaults reproduce the shipping light product exactly:
`make` still writes `_build/lightblemesh` and `_build/lightblemesh.bin`.

The second product in the tree is the non-shipping fixture
(`rust/crates/fixture-product`, package `fixture-product`). It is built
explicitly, never by `all` or `check`:

```bash
# driver form
python3 sdk/build_firmware.py --package fixture-product \
    --image-name fixture_switch \
    --version-file rust/crates/fixture-product/src/version.rs

# Makefile variable form
make PACKAGE=fixture-product TARGET=fixture_switch \
     VERSION_FILE=rust/crates/fixture-product/src/version.rs

# with the fixture's own stack baseline and the shared image gate
make fixture
```

The driver form resolves the LLVM tools exactly as `make` does (flags, then
environment, then `.env`, then `../llvm/build-native/bin` and
`../llvm/build/bin`); pass `--llc`/`--llvm-link`/`--opt`/`--ld`/`--objcopy` when
the fork lives somewhere else.

All three produce `_build/fixture_switch` and `_build/fixture_switch.bin`. A new
product follows the same pattern with its own package, stem and version file.
[products.md](products.md) is the product-author guide: the contract a product
implements, the checklist for adding one, and the build and gate commands it
has to pass.

The fixture exists to prove the product boundary links; it is not a supported
appliance and is never a release artifact. `sdk/check_layering.py` enforces that
(`non-shipping fixtures`), including that its image stem never reaches the
default/`check` surface or a CI artifact upload.

A product's composition root is correspondingly small. The crate root is one
`tlsr8266_platform::entry!(product = P, main = app::main_task)` call — that is
the whole ABI surface (`main_entrypoint`, `irq_handler`, the internal fan-out,
the panic handler and the platform task wrappers). `main_task` calls
`runtime::platform_init(identity, mesh)`, does the product's own hardware init,
calls `runtime::start::<P>(&spawner, power, status)`, and then loops on
`runtime::main_loop_iteration::<P>()` at least every 10 ms. Everything
order-sensitive — the identity install, the OTA staging check, the radio driver,
pairing, the address table, security, the task set and the interrupt enable —
runs inside `start`, so no product can reorder or skip it.
[products.md §3](products.md#3-crate-root-and-boot) lists `start`'s steps in
order and quotes the fixture's main task.

### Protocol module ownership

`mesh-protocol` is partitioned by *owner*, not by convenience, so a layer
cannot accidentally acquire another layer's wire vocabulary:

| Module | Holds | Who may name it |
|---|---|---|
| `mesh_protocol::platform` | product-neutral envelope facts the platform composes: node-record lengths, status value/cadence/timeout budget, address masks, `START_UP_FLAG`, pairing opcodes | platform, product |
| `mesh_protocol::legacy::platform` | deployed Telink opcodes the platform answers: pairing, administration, OTA, link-level reports | platform, product |
| `mesh_protocol::legacy::light` | the lamp-only opcodes and payload parameters | the lamp product only |
| `mesh_protocol::mesh_types` | packed structs (`MeshNodeStValT`, `MeshNodeStT`, `PairState`, `OtaState`) and the pure layout functions that derive from the platform constants | every consumer |
| `packet_types`, `service`, `uart`, `crc` | frame layouts, UUIDs, UART framing, CRC | every consumer |

The split is physical, and `sdk/check_layering.py` enforces both directions:

- `platform-legacy-split` — `tlsr8266-platform` production code may name
  `mesh_protocol::platform` and `mesh_protocol::legacy::platform` but never
  `mesh_protocol::legacy::light`.
- `radio-legacy-purity` — `tlsr8266-radio` production code may carry the frame
  layouts in `mesh_protocol::packet_types`, but may not name `legacy::*`,
  `platform`, or the legacy/status identifiers the split moved out of it. The
  live `RadioCoexistence` link/security methods are the sanctioned seam and are
  not banned.
- `fixture-purity` / `product-purity` — neither product may name the other's
  vocabulary.

There are no re-export shims. `mesh_types` keeps no `pub const` of a moved name,
so a consumer that still expects a constant there fails to compile instead of
following an alias.

## Testing

Host tests run the firmware itself: the register file, flash controller, clock,
analog front end and AES engine all have host implementations, so the code that
ships on the MCU runs unmodified against faked hardware on the host. This works
by remapping the register space of the MCU to a local byte array that is
read/written instead and can be asserted on by tests.

To run the test suite, an x86 compatible machine is needed, and there is a helper script which runs the whole workspace (every package, including the non-shipping fixture) in a single process against the 32-bit target that matches the MCU's pointer width:

```bash
./rust/run_tests.sh
```

The pure `no_std` crates also run natively on x86_64, which needs neither the
`i686` target nor a cross-compile step; the radio crate runs there against the
same fakes:

```bash
cd rust && cargo test -p mesh-protocol
cd rust && cargo test -p tlsr8266-radio -- --test-threads=1
```

`./run_tests.sh` already covers every crate via `--workspace` (on the `i686`
target), so the native runs above are the same tests without the cross-compile
step; CI runs the `run_tests.sh` form.

### Host hardware fakes

There is no call-graph mocking framework in the workspace. Instead every
peripheral the firmware touches has a host implementation, gated on
`cfg(not(target_os = "none"))` — `target_os`, not `test`, because the firmware
crate compiles the lower crates as *dependencies*, which never carry the
firmware's `cfg(test)`, so a `#[cfg(test)]` fake would be invisible exactly where
it is needed.

| Fake | Path | Stands in for |
|---|---|---|
| `FakeMmio` | `tlsr8266_pac::fake_mmio::FakeMmio` | The register bank: seed with `set_reg8/16/32`, script read sequences with `on_read8/16/32`, inspect with `reg8/16/32`, and assert on the ordered `writes()` log after driving the real accessors. |
| `FakeAnalog` | `tlsr8266_hal::mcu::analog::fake_analog::FakeAnalog` | The 256-address analog register plane behind the `0xb8`/`0xb9`/`0xba` bus: an in-memory bank plus scripted read queues (PWM, PGA, ADC settings). |
| `FakeFlash` | `tlsr8266_hal::drivers::flash::fake_flash::FakeFlash` | A 512 KiB in-memory NOR device that the real `flash_read_page`/`flash_write_page`/`flash_erase_sector` entry points drive: `read_slice`, `write_slice`, `erase_count`, `fail_verify_next_write` for failure paths, and `drop_next_writes` (a write that does not land, for transient-fault recovery tests). |
| `fake_clock` | `tlsr8266_hal::mcu::clock::fake_clock` | `reg_system_tick` and `sleep_us`: `set_ticks`, `advance_ticks` (including 32-bit wraparound), `set_xtal_16mhz`, `sleeps()`. |
| `fake_crypto` | `tlsr8266_hal::mcu::crypto::fake_crypto` | AES transport: `FakeAesMode::SoftwareAes` (default; real FIPS-197 in pure Rust) or `MmioRegisters` for tests whose subject is the `0x540`/`0x548`/`0x550` write-poll-read sequence. |

The radio crate sits below the application layer and therefore never calls into
it directly: those edges are the `RadioCoexistence` trait, and host tests supply
their own implementation of the same trait.

| Seam | Path | Purpose |
|---|---|---|
| `RadioCoexistence` hooks | `tlsr8266_platform::coex::PlatformRadio<P>` | The radio's only route to application behaviour: `on_post_advertisement` and `on_connection_init(interval_units)` at the advertising/connection boundary, `on_connection_slot(current_tick)` for the connection event, `on_link_lost`/`on_connection_reset` for teardown, `link_mac`/`scan_response` for identity, `submit_aux_frame` for the mesh ingress, plus the bridge slots, status-notification polling, pairing service, auth and encryption. The platform implements the trait; the old `BleAppHooks`/`OtaHooks` registry is gone. |
| `test_support` | `tlsr8266_platform::test_support` | Host-only wrappers over state the narrowing hid: `reset_mesh_queues_for_test`, `mesh_tx_len_for_test`, `try_receive_mesh_tx_for_test`, `poll_status_notification_for_test`, `reset_observations_for_test`/`set_observations_enabled_for_test`, `set_connected_for_test` and the OTA seams. |
| `reset_for_test` | `tlsr8266_platform::uart` | Clear the platform UART transport: TX/RX queue contents, latches, flags and drop counters. |

The `*_for_test` accessors and the `test_support` module are host test seams, not
documented API: each one is `#[doc(hidden)]` and exists only off-target
(`cfg(not(target_os = "none"))`), so `cargo doc -p tlsr8266-platform` lists none
of them. The accessors that stay on the public `mesh::node` and `uart::queues`
modules (`local_par_for_test`, `try_receive_for_test`, `tx_len_for_test`, …) and
the crate-root `set_paired_login_for_test` make the same promise.

These are typed trait implementations, not registries. F-14 (#125) deleted the
last project-owned function-pointer hook (`light::set_status_update_hook` and its
`STATUS_UPDATE_HOOK` static): the lamp now calls
`tlsr8266_platform::mesh::node::update_local_status` directly, and the
`hook-field` rule rejects a stored `fn(...)` type in the radio, the platform or
the firmware's product modules. A `fn(&Spawner)` *parameter*
(`runtime::boot`) and `impl Fn` bounds remain legal. The interrupt entry points
are not seams at all: `entry!` emits them, and the product's only interrupt hook
is `Product::on_irq` for TMR1 and the GPIO pin interrupt.

The boot-time configuration injection is
`tlsr8266_platform::install_config(identity, mesh)`: it derives the radio's
vendor-only `RadioConfig { vendor_id }` from the identity, remembers the
product's `FirmwareIdentity` and the `MeshDefaults` it is handed, and seeds the
platform-owned GATT identity (device name, manufacturer, model and firmware
version, clamped into the buffers in `tlsr8266-platform/src/gatt/base.rs`) from
`identity` and the default mesh credentials from `mesh`.
There is no separate GATT profile initialisation call; the 28-handle profile is
a compile-time `.rodata` constant reached through
`PlatformGatt::<P>::legacy_profile()`.

All of these fakes are process-global singletons (one array or map per test
binary), which is why the suite runs with `--test-threads=1`: each test resets
the fakes it owns in its fixture (`FakeMmio::reset()`, `FakeFlash::reset()`,
`fake_clock::reset()`, `fake_crypto::reset()`,
`test_support::reset_mesh_queues_for_test()`) instead of paying to rebuild the
world per test.

> **Coverage tool version:** `nightly-2026-11-20` (Cargo 1.100+ target layout) requires `cargo-llvm-cov >= 0.8.6`. If an older version is already installed locally, upgrade it with `cargo install cargo-llvm-cov --force`.

### Hardware-in-the-loop acceptance suite

`sdk/hil_acceptance.py` drives a secret-free acceptance suite that runs only
against the bench: it reads `tests/fixtures/hil_matrix.json`, builds and stages
every image the matrix names, then invokes `/root/hil-accept/run.sh` over SSH.
The runner and the `.env` it reads live only on the bench host and are never
committed.

| Stage | Proves |
|---|---|
| 0 | SWire NVM baseline and RTT boot: banner, advancing `HEARTBEAT`, zero panics, `out_of_mesh` advertising |
| 1 | BLE provisioning to mesh address `0x1f`, and pairing state persistence across a flash reset |
| 2 | UART bridge active, live peer status |
| 3 | BLE and UART light control, PWM/analog output, reset persistence, groups |
| 4 | OTA gate: downgrade guard, dirty `0x40000` staging recovery, BLE OTA to the `next` image |
| 5 | Factory reset: five timed SWire resets, BLE kick-out |
| 6 | The non-shipping fixture product on silicon (12 MHz profile only) |

Stage 6 flashes the fixture, then proves that it boots on the platform (RTT
banner and advancing `HEARTBEAT`, no panics), advertises its own identity out of
mesh, refuses an unauthenticated read of its product characteristic with ATT
`0x08`, commits an over-mesh credential switch when `mesh_add.py` pairs it with
the bench credentials, answers the bridged `0x3c`/`0x3d` product commands with
`0x3e` replies, serves its own GATT characteristic (read, write and notify),
and finishes with its IRQ and main stack watermarks inside the staged baseline
bounds. It always restores the lamp image on the way out, including after a
failure. A negative image built from the same commit with the platform's
`mesh_pair_proc_effect` call removed passes steps 1–4 and fails step 5 on the
same bench script, so the credential switch is the firmware's work rather than
the harness's.

The matrix, driver and driver tests are committed; the bench runner
(`/root/hil-accept/run.sh`, `accept.py`) and its `.env` are not, and the HIL
driver reads no `.env`. The suite stages four `.bin`/`.elf` pairs — `rtt`,
`base`, `next` and `fixture` — plus `fixture.stack.json`, the fixture image's
stack baseline used as stage 6's bounds. The fixture image is flashed from the
bench artifacts directory only: CI never uploads it and it is never released.

`--profile 12mhz` runs stages 0–6; `--profile 16mhz` runs 0–4, the
timing-sensitive stages, so stage 6 is a 12 MHz-scoped proof. `--dry-run` prints
what would be built, staged and run without touching `_build` or the bench:

```bash
python3 sdk/hil_acceptance.py --profile 12mhz --dry-run
```

That prints the four artifact pairs plus the stack file, one `scp`, and the
single full run with stages 0–6. Drop `--dry-run` to build, stage and run;
`--stages 0,6` narrows a run and `--skip-build` reuses the images already in
`_build`.

<a id="llvm"></a>
## LLVM Build Instructions

### Prerequisites

The following tools must be installed before building LLVM:

- `cmake` (3.20 or later recommended)
- `ninja`
- A C/C++ compiler: `clang` and `clang++` (recommended), or `gcc`/`g++`

On Ubuntu/Debian:

```bash
sudo apt-get install -y cmake ninja-build clang lld
```

### Build Steps

1. **Clone the repository** (use the `tc32` branch):
   ```bash
   git clone -b tc32 https://github.com/retsimx/llvm-project.git
   ```

2. **Create a build directory**:
   ```bash
   mkdir build
   cd build
   ```

3. **Configure the build** (ARM target plus `lld`):
   ```bash
   cmake "../llvm-project/llvm" -G Ninja \
   -DLLVM_ENABLE_ASSERTIONS=ON \
   -DLLVM_ENABLE_PLUGINS=OFF \
   -DLLVM_TARGETS_TO_BUILD=ARM \
   -DLLVM_ENABLE_PROJECTS=lld \
   -DLLVM_INCLUDE_EXAMPLES=OFF \
   -DLLVM_INCLUDE_DOCS=OFF \
   -DLLVM_INCLUDE_BENCHMARKS=OFF \
   -DLLVM_INCLUDE_TESTS=OFF \
   -DLLVM_ENABLE_TERMINFO=OFF \
   -DLLVM_ENABLE_LIBEDIT=OFF \
   -DLLVM_ENABLE_BINDINGS=OFF \
   -DLLVM_ENABLE_Z3_SOLVER=OFF \
   -DLLVM_ENABLE_WARNINGS=ON \
   -DLLVM_ENABLE_ZSTD=OFF \
   -DLLVM_ENABLE_ZLIB=ON \
   -DLLVM_ENABLE_LIBXML2=OFF \
   -DCMAKE_C_COMPILER=clang \
   -DCMAKE_CXX_COMPILER=clang++ \
   -DCMAKE_BUILD_TYPE=Release
   ```

4. **Build the tools**:
   ```bash
   ninja -j$(nproc) llc llvm-link opt lld llvm-objcopy llvm-objdump llvm-nm
   ```

   `llvm-mc` and `FileCheck` are only needed to run the fork's two TC32 tests
   (`ninja llvm-mc FileCheck`).

5. **Locate the binaries**: The outputs will be at `build/bin/{llc,llvm-link,opt,ld.lld,llvm-objcopy,llvm-objdump,llvm-nm,llvm-mc}`. If your build directory differs from the default, pass the paths as command-line flags or environment variables (equivalent to `--llc`/`--llvm-link`/`--opt`/`--ld`/`--objcopy`), or set them in a `.env` file at the repository root:

   ```bash
   make LLC=/path/to/llc LLVM_LINK=/path/to/llvm-link OPT=/path/to/opt \
        LD=/path/to/ld.lld OBJCOPY=/path/to/llvm-objcopy
   ```

   Or, equivalently, put them in a repo-root `.env` (gitignored):

   ```bash
   LLC=../llvm/build/bin/llc
   LLVM_LINK=../llvm/build/bin/llvm-link
   OPT=../llvm/build/bin/opt
   LLD=../llvm/build/bin/ld.lld
   LLVM_OBJCOPY=../llvm/build/bin/llvm-objcopy
   LLVM_OBJDUMP=../llvm/build/bin/llvm-objdump
   LLVM_NM=../llvm/build/bin/llvm-nm
   ```

   `make check` uses `llvm-objdump`/`llvm-nm` for the static stack and image-size
   gates. Set `LLVM_OBJDUMP`/`LLVM_NM` if those tools are not on `PATH` (CI does).
   The stack gate **fails closed**: a disassembler that does not understand
   `--mattr=+tc32` would mis-decode every frame, so any such warning aborts the
   check instead of reporting a false result.

   There is no fixed margin. `make stack-check` fails on call cycles, an
   unresolved or invalid direct call edge (including a `+0x` target in another
   function or a cross-function conditional branch), an `sp` write outside
   `push`/`pop`/`add`/`sub sp, #imm` (outside `__reset`), an undecoded word
   outside the `__start`/`__reset`/`__irq` stubs, an IRQ soundness violation, a
   main stack that does not fit free SRAM, or an IRQ maximum above
   `IRQ_STK_SIZE`. `make stack-size-check` (not part of `make check`) then fails
   unless every baseline it reads carries the same `IRQ_STK_SIZE` and it equals
   the rounded worst case, `round_up(max irq_max, 0x100)`. It always reads the
   three required baselines (default, RTT, fixture) and also every other
   `_build/stack-baseline-*.json` present; a stale baseline from an earlier
   build is checked too, and `make clean` (or deleting the file) removes it.

   The lamp's baselines are `_build/stack-baseline-default.json` and
   `-rtt.json`; `make check TARGET=<stem>` for any other image writes
   `_build/stack-baseline-<stem>-<profile>.json` instead, so it never overwrites
   the lamp's, and `make fixture` writes `_build/stack-baseline-fixture.json`.

   The driver also **probes `llc`** at startup: an older or stock `llc` accepts
   `-mattr=+tc32` with a warning and would emit an unscrambled, unbootable
   image, so the build stops with exit code 2 instead.

### Troubleshooting

| Symptom | Cause / fix |
|---|---|
| `error: ... does not support the +tc32 subtarget feature` | `--llc`/`LLC` points at a stock or stale LLVM build. Rebuild the fork from the `tc32` branch. |
| `stack gate: ... cannot decode TC32` | `LLVM_OBJDUMP` resolves to a disassembler without `+tc32`; point it at the fork's `llvm-objdump` (or put it on `PATH`). |
| `'+tc32' is not a recognized feature ... (ignoring feature)` from cargo | Expected warning from rustc's own LLVM; the feature is forwarded to the IR and used by `llc`. |
| `undefined symbol: __sync_synchronize` | A stale `llc`/`opt` that still lowers fences to libcalls. Rebuild the fork. |

## Reliability: Interrupt-Masking Exemptions

One rule governs critical sections in this firmware: **never hold an
interrupt-masking lock across blocking I/O**. There are exactly two deliberate
exceptions, both pre-existing (the F-13 / #124 refactor moved them into
`tlsr8266-platform` without changing their shape). Do not add a third without a
reliability review.

- **Configuration erase** — `tlsr8266_platform::flash::erase_config_sectors`,
  driven by the factory-reset boot sequence. The whole erase plan (pairing,
  product, device/group, the panic sector, the four free sectors, and the
  reset-count sector last) runs inside one `critical_section::with`. It is safe
  because nothing may run the radio or a timer against a half-erased
  configuration, and the device reboots immediately after the sequence. The
  masking lasts the nine 4 KiB erases; no watchdog service is due in that window
  and there is no useful work for an interrupt to do.
- **The panic path** — `tlsr8266_platform::panic::panic_impl`. Sentinel and
  breadcrumb first, then one *blocking* UART send, the flash record, and a
  reboot, all inside one critical section. The device is already dead: the
  message must leave before the reboot, and it must not go through the async log
  queue, because the executor will never poll it again.
