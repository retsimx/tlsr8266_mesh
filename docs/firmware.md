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

1. **Generate per-crate LLVM IR**: Cargo builds `rust/Cargo.toml` (a six-crate workspace: the `tlsr8266_mesh` binary crate plus `crates/mesh-protocol`, `crates/tlsr8266-pac`, `crates/tlsr8266-hal`, `crates/tlsr8266-radio` and `crates/tlsr8266-platform`; `cargo build --package tlsr8266_mesh --lib --release -Z build-std=core --target thumbv6m-none-eabi --message-format=json`) with `RUSTFLAGS="--emit=llvm-ir"`, emitting `.ll` IR files for `core`, dependencies, and the first-party crates. `sdk/build_firmware.py` maps Cargo's JSON `compiler-artifact` records to their exact `.ll` modules and links all first-party modules.

2. **Link and optimize whole-program IR**: `llvm-link` merges all selected `.ll` modules into a single bitcode module (`merged.bc`), and `opt` runs the project optimization pipeline (`OPT_PASSES`, inline threshold `50`) to produce `merged_opt.bc`.

3. **Emit a TC32 object**: A patched `llc` from our LLVM fork (`-march=thumb -mcpu=arm9 -mattr=+soft-float,-v6,+tc32`) lowers `merged_opt.bc` directly to an ELF object (`merged.o`) with `--filetype=obj --function-sections --data-sections`. The `+tc32` subtarget feature applies the top-nibble permutation at instruction-encode time; the assembler text layer is standard ARM Thumb-1 and needs no post-processing. The startup code (`reset` vectors and IRQ entry) is Rust `global_asm!` in `tlsr8266-hal`'s `rt` module (`rust/crates/tlsr8266-hal/src/rt/mod.rs`), so it is part of the same module; `RUSTFLAGS` also carries `-C target-feature=+tc32` so the per-CGU target attributes that accompany rustc's file-scope asm include the feature (otherwise `llc` would assemble those asm blocks with its own attribute-derived subtarget and skip the permutation). The five TC32-only status/IRQ instructions are written as pre-encoded `.short` values in that asm because rustc's embedded LLVM validates `global_asm!` but does not know them. The forked LLVM is available at: https://github.com/retsimx/llvm-project (see [LLVM build instructions](#llvm) below).

4. **Link and convert**: `ld.lld --tc32 --gc-sections -T ./sdk/boot.link --defsym=BUILD_VERSION=<n>` links `merged.o` into `_build/lightblemesh`, and `llvm-objcopy -O binary` produces `_build/lightblemesh.bin`. The `--tc32` flag teaches the linker to encode `bl` relocations in TC32 form; `--defsym=BUILD_VERSION` injects the single-sourced version word (`rust/src/version.rs`) into the vector table at link time. No C runtime archive is linked; Rust's `compiler_builtins` supplies the helpers emitted by the backend.

5. **Flash the firmware**: The binary is flashed to the MCU via SWire (`probe-tlsr`) or BLE/UART OTA.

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

The built firmware will be in the `_build` directory (`_build/lightblemesh` and `_build/lightblemesh.bin`; use `make FEATURES=rtt` for RTT logging and `make check` to run `stack-check` and `image-size-check`). `sdk/build_firmware.py` resolves `llc`, `llvm-link`, `opt`, `ld.lld`, and `llvm-objcopy` from, in order, the `--llc`/`--llvm-link`/`--opt`/`--ld`/`--objcopy` flags, the `LLC`/`LLVM_LINK`/`OPT`/`LLD`/`LLVM_OBJCOPY` environment variables, a `.env` file at the repository root, and finally `../llvm/build/bin/<tool>`; `LLC=/path/to/llc make` still works because the Makefile forwards these as flags. Repeated `make` runs are incremental thanks to the per-feature manifest cache, and `make bump-version` is the explicit way to bump `BUILD_VERSION` (it now edits only `rust/src/version.rs`).

> **Clean builds on toolchain bumps:** Whenever `rust/rust-toolchain.toml` is bumped — especially across Cargo target-layout changes (such as Cargo 1.100+ moving build outputs from `deps/` to `build/<crate>/<hash>/out/`) — run `cd rust && cargo clean` (or `make distclean`) before rebuilding so stale `deps/` artifacts and new `build/` artifacts do not linger together in `rust/target/`. Use `make clean` to wipe `_build` alone, or `make distclean` to wipe `_build` and `rust/target/`.

## Testing

Host tests run the firmware itself: the register file, flash controller, clock,
analog front end and AES engine all have host implementations, so the code that
ships on the MCU runs unmodified against faked hardware on the host. This works
by remapping the register space of the MCU to a local byte array that is
read/written instead and can be asserted on by tests.

To run the test suite, an x86 compatible machine is needed, and there is a helper script which runs the whole workspace (all five crates) in a single process against the 32-bit target that matches the MCU's pointer width:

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
| `FakeFlash` | `tlsr8266_hal::drivers::flash::fake_flash::FakeFlash` | A 512 KiB in-memory NOR device that the real `flash_read_page`/`flash_write_page`/`flash_erase_sector` entry points drive: `read_slice`, `write_slice`, `erase_count`, and `fail_verify_next_write` for failure paths. |
| `fake_clock` | `tlsr8266_hal::mcu::clock::fake_clock` | `reg_system_tick` and `sleep_us`: `set_ticks`, `advance_ticks` (including 32-bit wraparound), `set_xtal_16mhz`, `sleeps()`. |
| `fake_crypto` | `tlsr8266_hal::mcu::crypto::fake_crypto` | AES transport: `FakeAesMode::SoftwareAes` (default; real FIPS-197 in pure Rust) or `MmioRegisters` for tests whose subject is the `0x540`/`0x548`/`0x550` write-poll-read sequence. |

The radio crate sits below the application layer and therefore never calls into
it directly: those edges are seams installed at boot, and host tests install
their own implementations through the same functions.

| Seam | Path | Purpose |
|---|---|---|
| `RadioCoexistence` hooks | `tlsr8266_platform::coex::PlatformRadio<P>` | The radio's only route to application behaviour: status notification polling, the bridge slot, pairing service, auth and identity hooks. The platform implements the trait; the old `BleAppHooks`/`OtaHooks` registry is gone. |
| `reset_for_test` | `tlsr8266_platform::uart` | Clear the platform UART transport: TX/RX queue contents, latches, flags and drop counters. |
| `queues::reset_for_test` | `tlsr8266_platform::mesh::queues` | Clear the mesh RX/TX queues and their drop counters. |

The boot-time configuration seam is
`tlsr8266_platform::install_config(identity, radio)`: it installs the radio
configuration, remembers the product's `FirmwareIdentity` and derives the rest
of the boot state from the two — the default mesh credentials and the
platform-owned GATT identity (device name, manufacturer/mesh name and firmware
version, clamped into the buffers in `tlsr8266-platform/src/gatt/base.rs`).
There is no separate GATT profile initialisation call; the 28-handle profile is
a compile-time `.rodata` constant reached through
`PlatformGatt::<P>::legacy_profile()`.

All of these fakes are process-global singletons (one array or map per test
binary), which is why the suite runs with `--test-threads=1`: each test resets
the fakes it owns in its fixture (`FakeMmio::reset()`, `FakeFlash::reset()`,
`fake_clock::reset()`, `fake_crypto::reset()`,
`queues::reset_for_test()`) instead of paying to rebuild the world per test.

> **Coverage tool version:** `nightly-2026-11-20` (Cargo 1.100+ target layout) requires `cargo-llvm-cov >= 0.8.6`. If an older version is already installed locally, upgrade it with `cargo install cargo-llvm-cov --force`.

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
   check instead of reporting a false margin.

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
  luminance, device/group, the panic sector, the four free sectors, and the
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
