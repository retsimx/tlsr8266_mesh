#!/usr/bin/env python3
"""Mechanical gates for the firmware workspace: Cargo DAG, subsystem isolation
and the per-crate ``unsafe`` ratchet.

``python3 sdk/check_layering.py`` — the no-argument form CI runs — executes
four independent passes over the shipping tree.

**Pass 1 — Cargo DAG.**  ``cargo metadata --manifest-path rust/Cargo.toml
--no-deps --format-version 1`` is validated against ``CARGO_DAG``: the
workspace members, the workspace edges each crate may have, the external crates
each may depend on, the global ``mry`` ban (normal, dev *and* build), and
acyclicity.  The validator, ``audit_cargo_dag``, is a pure function over the
parsed JSON so the tests feed synthetic metadata and never invoke cargo;
``load_cargo_metadata`` is the only part that runs the tool.  A missing cargo,
a non-zero exit or unparseable JSON is **exit 2**: the gate fails closed rather
than reporting a DAG it never checked.

**Pass 1b — non-shipping classification.**  ``NON_SHIPPING_CRATES`` names the
crates that exist only to prove the product boundary (F-14, #125) and must
never ship.  No other workspace member may depend on one — ``cargo-dag`` — and
a non-shipping crate is never charged to the shipping ``unsafe`` ratchet.
``audit_non_shipping_fixture`` enforces the other half over the build surface
it cannot see in Cargo metadata: the ``_build`` image stem may not appear in the
``Makefile``'s default/``check`` prerequisite surface, and it may not appear in
a CI ``actions/upload-artifact`` step.  Both files are read, never written.
A missing file is **exit 2**; a rule that cannot read its input must not report
OK.

**Pass 2 — universal rules** over the composition root (``rust/src``) and every
workspace member's source root, derived from ``cargo metadata --no-deps``
([`workspace_crate_roots`]).  One permanent rule per line of defence won by R-9
(#45):

* ``state-removed`` — any ``crate::state`` reference is a violation.  This rule
  scans the *whole raw file*, deliberately without the ``#[cfg(test)]`` mask:
  test modules import the deleted module too, and the acceptance criterion is
  literally ``rg 'crate::state' rust/src/`` returning nothing.  Whitespace
  around ``::`` is irrelevant to the Rust lexer and is matched.
* ``static-mut`` — a production ``static mut`` *item*.  The pattern is matched
  anywhere in production code, so an inline attribute or a one-line
  ``macro_rules!`` body does not hide it, while references such as
  ``fn run(&'static mut self, ...)`` and ``-> &'static mut [T; N]`` are
  rejected by the lookbehind (the preceding ``'`` is a lifetime).
* ``undocumented-unsafe`` — every production ``unsafe`` token must have
  ``SAFETY:`` in the contiguous ``//`` comment run directly above it.  The
  token is selected in ``production_code()`` (so test modules are excluded),
  but ``production_code()`` *blanks comments* — the raw ``text`` is therefore
  what the comment run is read from, while the ``#[cfg(test)]``-stripped mask
  proves each comment line is production code and not a test-only comment
  laundering a production site.

Path-level rules on every audited root (the first two used to guard only the
deleted ``rust/src/sdk/`` subtree):

* ``crate-alias`` — ``use crate as k;``, ``use crate::{self as k};`` and
  ``extern crate self as k;`` are violations.  Renaming the crate root defeats
  every ``crate::`` rule that follows, so the alias is banned outright.
* ``super-escape`` — a ``super::`` chain may not climb past the crate root.
  ``_module_segments`` is the single place that maps a file to its
  crate-relative module path, and a chain of *n* ``super`` hops from a file
  whose path has *n* segments lands exactly on the crate root:
  ``rust/src/light/mod.rs`` is ``light``, ``rust/src/ota/fsm.rs`` is
  ``ota::fsm``, ``rust/src/app.rs`` is ``app`` and ``lib.rs``/``main.rs`` is
  the empty path.  A chain one hop longer leaves the audited tree.  Module
  depth, not directory depth, is what the compiler resolves, so the rule
  matches Rust.
* ``app-pac`` — ``rust/src/app.rs`` (the composition root) may not *reference*
  ``tlsr8266_pac`` at all, in any production expression, not merely in a
  ``use``.  Registers arrive through the HAL, so a raw PAC path there is a
  layering inversion.  The hand-written ISR layer that used to sit beside it in
  ``rust/src/irq.rs`` is gone: F-21 (#150) made the interrupt fan-out
  macro-generated and moved it into ``tlsr8266-platform``.  ``irq.rs`` stays in
  the file set below as a regression guard, so it cannot come back with a raw
  register path.
* ``reserved-peripheral`` — every non-test module of a *product tree* (see
  [`is_product_tree`]; the lamp, the fixture and any future product, shipping or
  not) may not name a HAL entry point that claims a radio/platform-reserved
  peripheral: TMR0 configuration, ``uart::init``, ``spi::*``,
  ``crypto::aes*``/``crypto::encode_password``, the flash sector primitives,
  ``pm::usb_dp_pullup_en`` and the watchdog arming calls.  The classification is
  const data in ``tlsr8266-platform::config`` and the product proves its claim
  table at compile time; this rule is the other half, keeping the product's
  production code from seizing a reserved unit behind the table's back.
  ``watchdog::wd_clear`` is not banned: clearing the watchdog is the keepalive,
  not a claim.  The owner label in the report is the file's top-level module,
  or the crate name for the crate root.  ``#[cfg(test)] mod name;`` bodies are
  exempt, exactly like an inline test module.

**Pass 2 also carries the subsystem isolation table.**  ``SUBSYSTEM_PURITY``
maps each vertical subsystem of ``rust/src`` to the ``crate::`` modules and
external crate roots its production code may never name.  A row lists the
siblings and layers *above* its subsystem, never its own name, so the DAG is
enforced from both ends.  Each file under ``rust/src/<name>/`` gets that row's
``<name>-upward-dep`` and ``<name>-forbidden-crate`` rules.  A subsystem that is
*not* listed keeps the edge legal — ``light`` and ``product`` may both name
``crate::config`` because no row exists for it, and ``product`` is the only row
allowed ``tlsr8266_radio``.  There is no ``mesh`` row: the mesh runtime moved
into ``tlsr8266-platform``, so ``rust/src/mesh`` no longer exists.  The ``uart``
row has likewise outlived its subsystem: F-12 (#123) moved the transport into
``tlsr8266-platform::uart``, and the row stays as a regression guard.  F-13
(#124) moved ``diagnostics`` and ``logging`` into ``tlsr8266-platform`` as well;
those rows are gone rather than retired, because the platform now owns both
leaves and no firmware-side module can reappear under either name.

``logging-macro`` bans ``uprintln!`` / ``uprint!`` in the leaf subsystem
``ota``; the lamp, the node table and the composition root may log, and the
platform transport owns the wire.  Like every isolation rule it reads
``production_code()``, so ``#[cfg(test)]`` code stays exempt.  F-13 (#124) also
moved ``factory_reset`` into ``tlsr8266-platform``, so that leaf is no longer a
firmware-tree row: the rule follows it by module path, together with
``diagnostics``, because both still sit below the transport and still cost stack
in the paths ``make stack-check`` measures.  ``runtime`` is deliberately exempt
(its boot-abort line and the drop reporter are output contracts) and ``logging``
owns the macros.

Every row rule resolves real module paths, so a spelling cannot dodge it.  A
``super::`` chain that lands on the crate root is the same inversion as
``crate::``: ``use super::uart::send;`` in ``light/mod.rs`` is
``crate::uart`` and is reported as ``light-upward-dep: crate::uart``, not
silently accepted.  So is the expression path ``super::uart::send()`` — the
resolution reads every ``super::`` chain in production code, not only the ones
inside a ``use``, and both spellings name the same resolved module (so a
repeat collapses instead of double-reporting).  ``use crate::*`` — and a
``use super::*`` whose hops reach the crate root — is ``<name>-glob-import`` in
every row, because the glob hands the whole crate root to the subsystem.  A
glob of a deeper module (``use crate::light::*`` inside ``light/``) stays
legal; it reaches no layer above the subsystem.  Forbidden crate roots are
matched as *references* over production code, exactly like ``app-pac``, so a
qualified ``tlsr8266_pac::write_reg8(..)`` call and ``use ::tlsr8266_pac::…``
are caught too, not only a canonical ``use``.

**Pass 2 also carries the crate purity tables.**  ``CRATE_PURITY_TERMS`` audits
a workspace crate's production code with that crate's own term lists — the
generic half of ``platform-purity`` that used to be two literal
``name == "tlsr8266-platform"`` tests.  ``PRODUCT_AUDIT_ROOTS`` names the two
firmware modules that are the *shipping product*, so the product is audited as
product code with its own terms.  F-14 (#125) split the domains apart:

* ``platform-purity`` — ``tlsr8266-platform`` may not name lamp/PWM/product
  vocabulary (the original list, unchanged) *or* the non-shipping fixture's
  vocabulary (``fixture*``, the ``SWITCH_*`` constant family), so neither
  product can grow a reverse edge into the platform.
* ``product-purity`` — ``rust/src/{light,product}``, the shipping lamp, may not
  name the fixture either.
* ``fixture-purity`` — ``fixture-product`` may not name lamp vocabulary: the
  lamp package, the PWM/lamp opcode families, the composition types and the
  whole ``light_*`` helper family.  F-21 (#150) deleted the radio's
  ``light_check_tick_per_us``, so no product calls a lamp helper any more.
* ``platform-legacy-split`` — ``tlsr8266-platform/src/**`` production code may
  use ``mesh_protocol::platform`` and ``mesh_protocol::legacy::platform`` but
  never ``mesh_protocol::legacy::light``: the lamp-only opcodes are exactly the
  half the platform must be physically unable to name.
* ``radio-legacy-purity`` — ``tlsr8266-radio/src/**`` production code may carry
  the frame layouts in ``mesh_protocol::packet_types`` but not
  ``mesh_protocol::legacy::*`` or ``mesh_protocol::platform``, and not the
  legacy wire/status identifiers the split moved out of it.  The live
  ``RadioCoexistence`` link/security methods are *not* banned — they are the
  sanctioned seam, and the rule targets legacy wire semantics, not the trait.
* ``protocol-alias`` — the alias form of either path rule above.  Both read the
  path the source *spells*, so a renaming import would slip past them: ``use
  mesh_protocol as mp;`` then ``mp::legacy::light::LGT_CMD_SET_LIGHT`` is the
  banned module to the compiler, but no term matches ``mp``.  The renaming form
  (also ``use ::mesh_protocol as mp;`` and ``use mesh_protocol::{self as mp};``)
  is rejected in exactly the crates whose path rules it defeats
  (``PROTOCOL_ALIAS_GATED_CRATES``); a non-renaming import such as ``use
  mesh_protocol::packet_types::Packet;`` is untouched.
* ``hook-field`` — a ``fn(...)`` function-pointer *type* in the radio, the
  platform or any non-test module of a product tree is a project-owned hook
  seam.  Only a function definition's own parameter list is exempt
  (``runtime::boot``'s ``fn(&Spawner)``); ``impl Fn`` / ``FnOnce`` / ``FnMut``
  never match because they are statically dispatched and carry no ``fn(``
  spelling.

Every one of these reads ``production_code()`` and resolves
``#[cfg(test)] mod name;`` body files through ``test_only_module_files``, so a
rejection test may name what it rejects while production code may not.

**Pass 3 — per-crate ``unsafe`` ratchet.**  ``MAX_PRODUCTION_UNSAFE_BY_CRATE``
holds one ceiling per shipping workspace member, and the budget is enforced for
**every** shipping root, not just the firmware: a crate can no longer acquire
``unsafe`` freely.  The non-shipping fixture product is audited by every other
rule but is deliberately absent from the map: it never reaches an image, so it
must not be charged to a shipping ceiling (and it must not inflate the workspace
total either).  The tool reports ``unsafe-budget`` only when a root *exceeds* its
ceiling, so removing ``unsafe`` never fails the tool; the one-way half is a test
that asserts ``measured == ceiling`` for every shipping root, which is what
forces the map down when sites disappear.  Code gated by
``#[cfg(not(target_os = "none"))]`` never reaches the firmware image, so it is
excluded from the count — but it is *not* exempt from ``static-mut`` or
``undocumented-unsafe``.  Each audited root's package name is read from ``cargo
metadata``; the only hand-written mapping left is ``rust/src`` →
``tlsr8266_mesh`` inside [`_crate_name`], used by hermetic CLI runs.

**Known limitation.**  The gate is textual.  It sees the tokens and paths the
source *writes*, so a ``macro_rules!`` or proc-macro whose expansion names a
forbidden path is invisible to it: ``mry``-style derives, ``bitflags!`` bodies
and ``paste!``-generated identifiers are checked at the invocation site only.
No shipped macro expands to a forbidden edge today (the DAG pass and the
compiler cover the rest), but a new proc-macro dependency must be reviewed by
hand.  The scan is blind to re-export indirection for the same reason: a future
``pub use tlsr8266_pac as pac;`` in a permitted crate would hand a subsystem a
PAC path this gate does not know, so re-exporting a banned crate is a review
item, not a checked rule.

The ``super`` model is per *file*, not per lexical ``mod``: a ``super`` chain
inside an inline ``mod`` block is resolved against the file's own module path,
which is where the compiler starts only for a chain at the file's top level.
So ``mod inner { super::uart::x(); }`` in ``rust/src/light/mod.rs`` is read as
``crate::uart`` although the compiler resolves it to ``light::uart``.  Resolving
it properly needs a real module-tree walk (nested ``mod`` names, ``#[path]``
attributes), which is more machinery than this tree justifies: every inline
``mod`` in shipped subsystem code is ``#[cfg(test)]`` and stripped before the
scan, so the gap is latent, and it fails closed — a mislabelled or overshooting
chain is still reported, never silently accepted.
``test_inline_mod_super_chain_is_judged_by_the_file_scope`` pins that verdict.

Usage::

    python3 sdk/check_layering.py [--src-root PATH] [--crate-root PATH ...]

``--crate-root`` is repeatable.  When omitted, every workspace member's source
root is derived from ``cargo metadata`` and audited; when given, exactly the
named paths are.  Any explicit ``--src-root``/``--crate-root`` marks the run as
hermetic: the Cargo DAG pass, the non-shipping classification and the per-crate
ratchet are skipped, because a fixture tree has no ``Cargo.toml`` and must not
be charged to a shipping ceiling.  A ``--crate-root`` without ``--src-root``
also drops the firmware subsystem pass, because ``--crate-root`` then names
exactly the trees to audit.  A ``--src-root`` run still audits the workspace
crates around it, so a named firmware tree cannot lose the surrounding layout.
A hermetic run names every pass it skipped on one stdout line
(``hermetic mode: ... skipped``), so a copy-pasted invocation cannot be
mistaken for the full gate.  The no-argument form audits the DAG, the
non-shipping classification, the composition root and every other workspace
member, including the non-shipping fixture product.

Exit codes: ``0`` clean, ``1`` one or more violations in any pass, ``2``
usage/IO error, a root that was explicitly named but cannot be used, or a Cargo
DAG pass that could not be produced.  Violations are printed one per line as
``file:line: rule: violation``; a rule-level violation (a manifest dependency
edge or a per-tree budget) belongs to no source line and renders as
``path: rule: violation``.

The test stripper removes only ``#[cfg(test)]`` items and ``#[cfg(test)] mod
tests { ... }`` blocks, using brace balancing, so production code sitting
*below* an inline ``#[cfg(test)]`` item is still audited.  An attribute that is
not on an item (a struct field, a match arm, a statement) removes only its own
``;``/``,``-terminated unit, so the production item that follows it stays
visible.  Only strict ``#[cfg(test)]`` gates are stripped;
``#[cfg(not(test))]`` and ``#[cfg_attr(test, ...)]`` are production code.
"""

from __future__ import annotations

import argparse
import json
import os
import re
import subprocess
import sys
from typing import AbstractSet, Iterator, NamedTuple, Sequence

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
REPO_ROOT = os.path.dirname(SCRIPT_DIR)
DEFAULT_SRC_ROOT = os.path.join(REPO_ROOT, "rust", "src")

# ---------------------------------------------------------------------------
# Cargo DAG: (allowed workspace deps, allowed external non-dev, allowed dev).
# ---------------------------------------------------------------------------
# `None` is "no ceiling", never "no check": `WORKSPACE_FORBIDDEN_EXTERNAL` still
# applies, and no crate may be a dependency of another when it is a *product*
# tree (derived by `main` and passed to `audit_cargo_dag`).  A dependency whose
# name is a workspace member is a workspace edge; everything else is external.
# Build-dependencies count as non-dev.
#
# Why each row is what it is:
#
# * `mesh-protocol` is the pure wire crate: `bytemuck` only, no firmware edge.
# * `tlsr8266-pac` is the register/bit-macro leaf: `bitflags` + `paste`.
# * `tlsr8266-hal` builds on the PAC and the wire crate; its external deps
#   (`critical-section`, `embassy-*`) are the async/MMIO scaffolding it owns.
# * `tlsr8266-radio` (C-10) owns the BLE/RF layer and sits above the HAL: it may
#   name the PAC, the HAL and the wire crate, and the embassy/heapless/bytemuck
#   stack it already carried inside the firmware.
# * `tlsr8266-platform` owns the vertical subsystems, the boot runtime and the
#   diagnostics; its external list is the async/MMIO scaffolding plus the
#   `static_cell` the executor cell needs and the `portable-atomic` CAS backend
#   it must name itself so a standalone Thumb check of this crate works. F-13
#   (#124) closed this ceiling: the row used to be `None`, so a new external
#   dependency could arrive unnoticed.
# * `tlsr8266_mesh` is the composition root: it may depend on every workspace
#   crate, and nothing may depend on it.
# * `fixture-product` (F-14, #125) is the non-shipping second product: it
#   composes the platform the same way the lamp does, so it names the same
#   workspace crates minus the radio (F-23, #151: a product reaches the radio
#   only through the platform) and only the two embassy crates its own task set
#   needs.  It is a leaf: nothing may depend on it (see `NON_SHIPPING_CRATES`).
CARGO_DAG = {
    "mesh-protocol": (frozenset(), frozenset({"bytemuck"}), frozenset()),
    "tlsr8266-pac": (frozenset(), frozenset({"bitflags", "paste"}), frozenset()),
    "tlsr8266-hal": (frozenset({"tlsr8266-pac", "mesh-protocol"}), None, None),
    "tlsr8266-radio": (
        frozenset({"tlsr8266-pac", "tlsr8266-hal", "mesh-protocol"}),
        None,
        None,
    ),
    "tlsr8266-platform": (
        frozenset({"tlsr8266-hal", "tlsr8266-radio", "mesh-protocol"}),
        frozenset({
            "critical-section",
            "embassy-executor",
            "embassy-sync",
            "embassy-time",
            "heapless",
            "portable-atomic",
            "static_cell",
        }),
        None,
    ),
    "tlsr8266_mesh": (
        frozenset({
            "tlsr8266-pac",
            "tlsr8266-hal",
            "tlsr8266-radio",
            "tlsr8266-platform",
            "mesh-protocol",
        }),
        None,
        None,
    ),
    "fixture-product": (
        frozenset({
            "tlsr8266-platform",
            "tlsr8266-hal",
            "mesh-protocol",
        }),
        frozenset({"embassy-executor", "embassy-time"}),
        frozenset(),
    ),
}
# Crates that exist to prove the product boundary and must never ship: package
# name -> the `_build` image stem its build produces.  Three rules follow from
# the entry, all of them enforced below:
#
#   * no other workspace member may depend on it (`cargo-dag`);
#   * it is never charged to the shipping `unsafe` ratchet (`audit_universal`);
#   * its image stem never reaches the default/`check` build surface or a CI
#     artifact upload (`audit_non_shipping_fixture`).
#
# Adding a second fixture is a table edit plus a `CARGO_DAG` row; the shipping
# trees are untouched.
NON_SHIPPING_CRATES = {"fixture-product": "fixture_switch"}
# `mry` was the vendored mocking crate C-10 (#72) retired.  It is banned in
# every crate and every dependency kind, so it cannot come back by dev-dep.
WORKSPACE_FORBIDDEN_EXTERNAL = frozenset({"mry"})
# The manifest path used in DAG violation reports.
CARGO_MANIFEST_LABEL = os.path.join("rust", "Cargo.toml")

# ---------------------------------------------------------------------------
# Modules every vertical subsystem of `rust/src/` must not name.
# ---------------------------------------------------------------------------
# One row per subsystem directly under `rust/src/`: the `crate::` modules its
# production code may never name, and the external crate roots it may never
# import.  A row lists the siblings and layers *above* the subsystem, never its
# own name, so the DAG is enforced from both ends (`logging` forbids `uart`).  An
# edge a row does *not* list stays legal — `light` and `product` are
# allowed `crate::logging` exactly because `logging` is absent from their rows.
#
# Every row bans `tlsr8266_pac`: peripheral registers arrive through
# `tlsr8266_hal`, never by poking the PAC from a subsystem.  `tlsr8266_radio`
# is the platform contract surface, so it is banned everywhere except `product`,
# which hands platform events to it.  `app` and `irq` are the composition root
# and its ISR layer, so they are forbidden in every row — the subsystem docs'
# "it never names `app`" is a checked claim, not a comment.
#
# `rust/src/mesh` no longer exists: the mesh runtime (routing, observations,
# node table, queues) lives in `tlsr8266-platform::mesh`, so there is no `mesh`
# row to police.  The remaining rows still list `mesh` in their forbidden
# modules because a re-created firmware-local mesh module must not become an
# upward edge.
#
# `rust/src/factory_reset` is gone too: F-13 (#124) moved the whole policy into
# `tlsr8266-platform::factory_reset`, so there is no row to police.  The
# remaining rows still list `factory_reset` for the same reason `mesh` is
# listed: a reintroduced firmware-local module must not become an upward edge.
SUBSYSTEM_PURITY = {
    # The OTA subsystem owned all OTA state and logic and reached downward only.
    # F-21 (#150) deleted `rust/src/ota/`: the platform owns the boot
    # configuration (`ota::BOOT_CONFIG`) and the boot copier, so the row is kept
    # byte-identical as a regression guard, exactly like the `uart` row below.
    "ota": (
        frozenset(
            {
                "diagnostics",
                "logging",
                "factory_reset",
                "light",
                "uart",
                "mesh",
                "app",
                "irq",
            }
        ),
        frozenset({"tlsr8266_pac", "tlsr8266_radio"}),
    ),
    # The lamp: PWM, persistence, LED indication and the light-domain wire
    # protocol.  It publishes its status through a hook `app.rs` registers, so
    # it never needs the node table — nor the product that wraps it, which is
    # the other end of the same edge.
    "light": (
        frozenset(
            {"diagnostics", "factory_reset", "ota", "product", "uart", "mesh", "app", "irq"}
        ),
        frozenset({"tlsr8266_pac", "tlsr8266_radio"}),
    ),
    # The concrete lamp product: the typed `LightProduct` adapter that drives
    # `light`, its status/GATT/UART ingress and its indication UX.  It sits
    # above the lamp and the platform crates, so the layers above it and the
    # composition root stay out; `tlsr8266_radio` arrives through the platform
    # contracts, so this is the only row that may name it.
    "product": (
        frozenset({"diagnostics", "factory_reset", "ota", "uart", "mesh", "app", "irq"}),
        frozenset({"tlsr8266_pac"}),
    ),
    # The firmware's UART bridge was retired in F-12 (#123): the transport,
    # bridge and tasks now live in `tlsr8266-platform::uart`. The row is kept
    # byte-identical as a regression guard, so a reintroduced `rust/src/uart`
    # is still policed against `mesh`, `app` and the register crates.
    "uart": (
        frozenset({"diagnostics", "factory_reset", "ota", "light", "mesh", "app", "irq"}),
        frozenset({"tlsr8266_pac", "tlsr8266_radio"}),
    ),
}

# A subsystem is normally a directory of the same name.  A row may name a single
# module file instead by appearing here; no row needs that today (the two that
# did — `diagnostics` and `logging` — moved into `tlsr8266-platform` in F-13,
# #124), so the table is empty.  `subsystem_roots` still resolves through it, and
# the purity match accepts an exact file path as well as a directory.
SUBSYSTEM_ROOT_OVERRIDES: dict[str, str] = {}

# Rows whose subsystem no longer ships.  A row outlives its root on purpose — it
# is a regression guard against a re-created module — but an absent root is only
# acceptable for a name declared here.  Any other disappearance means the audit
# silently lost a tree, so the test that skips a missing root asserts the skipped
# set is exactly this one.  `uart` was retired by F-12 (#123), which moved the
# transport into `tlsr8266-platform`; `ota` was retired by F-21 (#150), which
# moved the boot configuration and copier there and deleted `rust/src/ota/`.
RETIRED_SUBSYSTEMS = frozenset({"ota", "uart"})

LOGGING_MACROS = ("uprintln", "uprint")
# The leaf subsystems are not allowed to log: they sit below the transport, and
# `uart`, `light`, `mesh` and the composition root are where output is emitted.
# `factory_reset` was the other leaf; its policy now lives in
# `tlsr8266-platform`, which the firmware-tree rule does not scan.
LOGGING_MACRO_FORBIDDEN_SUBSYSTEMS = frozenset({"ota"})

# The same rule follows the two stack-gate-sensitive leaves that F-13 (#124)
# moved into `tlsr8266-platform`: the firmware rows are gone, but `factory_reset`
# and `diagnostics` still sit below the transport, and a log call there still
# costs stack in the paths `make stack-check` measures. Selected by module path
# so the rule cannot silently lose them a second time. `runtime` is deliberately
# absent — its boot-abort line and the drop reporter are output contracts pinned
# by host tests — and `logging` itself owns the macros.
PLATFORM_LOGGING_MACRO_FORBIDDEN_MODULES = frozenset({"factory_reset", "diagnostics"})

# The composition root and its ISR layer: registers arrive through the HAL, so
# these two files may not reference the PAC at all.
COMPOSITION_ROOT_FILES = frozenset({"app.rs", "irq.rs"})

# ---------------------------------------------------------------------------
# Peripheral claims: a product declares a unit; it does not seize the driver.
# ---------------------------------------------------------------------------
# The classification itself is const data in `tlsr8266-platform::config`
# (`PeripheralClass`, `PeripheralId`, `class_of`), and the product proves its
# claim table with `const _: () = assert!(claims_are_valid(..))`. These are the
# HAL calls that *claim* a radio/platform-reserved unit, so the product's own
# subsystems may not name them: the unit arrives through a platform contract
# instead (the product store, the platform runtime's boot step, ...).
#
# `watchdog::wd_clear` is deliberately absent. Clearing the watchdog is the
# main-loop keepalive every product performs, not a claim on the peripheral; the
# product's 6-second factory-reset blink legitimately needs it.
RESERVED_HAL_ENTRY_POINTS = (
    "timer::tmr0_configure_and_enable",
    "timer::irq_enable_tmr0",
    # The HAL puts TMR0's own interrupt enable in the IRQ module, not in
    # `timer`; both spellings name the same claim on the platform's time base.
    "irq_i::irq_enable_tmr0",
    "uart::init",
    "crypto::encode_password",
    "flash::flash_write_page",
    "flash::flash_erase_sector",
    "flash::flash_read_page",
    "pm::usb_dp_pullup_en",
    "watchdog::wd_start",
    "watchdog::wd_stop",
    "watchdog::wd_set_interval",
)
# Whole blocks: every entry point of the module claims the unit (`spi::*`).
RESERVED_HAL_ENTRY_MODULES = ("spi",)
# Prefixes: every `crypto::aes*` routine drives the AES unit.
RESERVED_HAL_ENTRY_PREFIXES = ("crypto::aes",)

# The reserved-peripheral rule is applied to every non-test module of a product
# tree (`is_product_tree`), whichever product it is and whether or not it ships.
# A product proves its claim table at compile time and the platform hands each
# reserved unit over through its own contract; the product's own production code
# may not seize one behind that table's back.

# One-way ratchet, per crate: lower a ceiling when `unsafe` sites disappear,
# never raise it.  Every number was measured by running this gate on the tree
# that ships it, never by hand-counting:
#
#     python3 -c 'import sys; sys.path.insert(0, "sdk"); \
#       import check_layering as c; \
#       print(c.audit_universal(c.rust_files("rust/src"), "rust/src")[1])'
#
# The history is why the firmware ceiling is small: R-9 (#45) measured 132 sites
# in `rust/src`; R-10 (#46) moved 45 into `mesh-protocol`, C-2 (#64) 6 into
# `tlsr8266-pac`, C-4/C-5 (#66/#67) 17 into `tlsr8266-hal`, C-7 (#69) and
# C-8 (#70) removed 4 more, and C-10 (#72) moved the 44 RF/BLE sites into
# `tlsr8266-radio`: 132 - 45 - 6 - 17 - 4 - 44 = 16.  C-16 (#78) then deleted 4
# empty `unsafe` blocks in `tlsr8266-radio`, taking that crate 44 -> 40;
# issue #113 then removed 3 production `unsafe` sites, taking 40 -> 37.
# A subsequent upstream implementation audit measured 22 production unsafe sites,
# so this ceiling is ratcheted down to the current measured count.
# F-7 (#118) moved the OTA engine, storage and XIP boot copier into
# `tlsr8266-platform`, taking `rust/src/ota/` from 2 production `unsafe` sites to
# 0 and this crate 16 -> 14 (the two sites are now counted in the platform crate,
# which is why its ceiling rose 0 -> 2; the workspace total never increases).
# F-8 (#119) moved the BLE and mesh packet encrypt/decrypt code into
# `tlsr8266-platform`'s `mesh::security`: 16 production `unsafe` sites left
# `tlsr8266-radio` (22 -> 6) and landed there (2 -> 18); the workspace total
# stays 24.
# F-11 (#122) moved the last mesh runtime out of `rust/src` and deleted the
# radio's node-status/observation glue. `rust/src/uart/on_mesh_rx_packet` lost
# its two packed-wire views (they are field copies in the platform now), so
# `tlsr8266_mesh` goes 14 -> 12, and the deleted radio modules take
# `tlsr8266-radio` 6 -> 3. The workspace total falls 105 -> 100.
# F-13 (#124) moved the TC32 runtime into the HAL (8 sites were already counted
# there) and then `diagnostics`/`logging` into the platform: `tlsr8266_mesh` goes
# 8 -> 0 (the RTT ring and the three log sinks were its last `unsafe` sites) and
# `tlsr8266-platform` 18 -> 26. The workspace total stays 100.
# F-14 (#125) split `mesh-protocol` into `platform` and `legacy::{platform,light}`
# and deleted the last runtime seams; both are moves and deletions, so the
# re-measured tree is unchanged at 0 + 6 + 20 + 3 + 26 + 45 = 100, the same
# total as the baseline.  Every ceiling already equals its measured count, so
# there was nothing to lower; the non-shipping fixture product has no ceiling
# and is not part of this total.
# F-22 (#149) deleted the `publish_advertised_identity` packed byte view, so
# `tlsr8266-radio` goes 3 -> 2 and the workspace total falls to 99.
#
# `sdk/tests` asserts `measured == ceiling` for all six shipping roots.  The tool
# only fails on an *excess*, so an improvement never blocks a developer; that
# equality assertion is what forces the map down with the code.
MAX_PRODUCTION_UNSAFE_BY_CRATE = {
    "tlsr8266_mesh": 0,
    "tlsr8266-pac": 6,
    "tlsr8266-hal": 20,
    "tlsr8266-radio": 2,
    "tlsr8266-platform": 26,
    "mesh-protocol": 45,
}

# `tlsr8266-platform` is product-neutral.  Its production code may implement
# the platform contracts, but may not reach back into the PAC or firmware
# package or name concrete light/opcode/product implementations.  A module body
# declared as `#[cfg(test)] mod name;` is test code, exactly like an inline
# `#[cfg(test)] mod`, so it is exempt from this rule: a rejection test has to
# name what it rejects.
_PLATFORM_PURITY_TERMS = (
    re.compile(r"\btlsr8266_pac\b"),
    re.compile(r"\btlsr8266_mesh\b"),
    re.compile(r"\blight[a-z0-9_]*\b", re.IGNORECASE),
    re.compile(
        r"\b(?:lgt_[a-z0-9_]+|pmw_[a-z0-9_]+|pwm_[a-z0-9_]+)\b",
        re.IGNORECASE,
    ),
    re.compile(r"\b(?:LightProduct|LightPlatform(?:Gatt|Radio)?)\b"),
    re.compile(r"(?:crate|tlsr8266_mesh)\s*::\s*product\b"),
)

# The non-shipping fixture product's vocabulary.  The fixture is a second
# `Product`, so neither the platform (which it composes) nor the shipping lamp
# may name it: a reverse edge into either would make the non-shipping proof part
# of a shipped image.  `SWITCH_ON` is the fixture's one piece of state; the
# platform owns mesh-level `switch_to_default_mesh_credentials` /
# `SwitchToDefaultMesh` vocabulary, so the `switch` term is the SCREAMING_CASE
# constant family rather than a bare prefix that would reject those.
_FIXTURE_PURITY_TERMS = (
    re.compile(r"\bfixture[a-z0-9_]*\b", re.IGNORECASE),
    re.compile(r"\bSWITCH_[A-Z0-9_]+\b"),
)

# Lamp semantics the fixture may not name.  No product may name a lamp helper:
# the banned vocabulary is the lamp *product* (the firmware package, the
# PWM/lamp opcode families, the `LightProduct`/`LightPlatform*` composition
# types and the lamp-only wire module) plus the whole `light_*` helper family.
# `crate::product` is *not* banned here — the fixture has its own
# `crate::product` module and names it legitimately.
_FIXTURE_LAMP_TERMS = (
    re.compile(r"\btlsr8266_mesh\b"),
    re.compile(r"\blight_[a-z0-9_]+\b"),
    re.compile(
        r"\b(?:lgt_[a-z0-9_]+|pmw_[a-z0-9_]+|pwm_[a-z0-9_]+)\b",
        re.IGNORECASE,
    ),
    re.compile(r"\b(?:LightProduct|LightPlatform(?:Gatt|Radio)?)\b"),
    re.compile(r"\bmesh_protocol\s*::\s*legacy\s*::\s*light\b"),
)

# The lamp-only half of the protocol split.  `mesh_protocol::platform` and
# `mesh_protocol::legacy::platform` are the platform's own contract; `light` is
# the one module F-14 (#125) exists to keep out of it.
_PLATFORM_LEGACY_LIGHT_TERMS = (
    re.compile(r"\bmesh_protocol\s*::\s*legacy\s*::\s*light\b"),
)

# Radio purity: the radio owns the link layer, not the wire contract or the
# platform's envelope facts.  It may carry the frame layouts in
# `mesh_protocol::packet_types` (they are its own DMA structures), but not the
# legacy opcode modules, not `mesh_protocol::platform`, and not the
# legacy wire/status identifiers the protocol split moved out of it.  The live
# `RadioCoexistence` link/security methods are deliberately absent: they are the
# sanctioned seam, and the rule targets legacy wire semantics.
#
# F-14 (#125) moved the last three platform/status facts the radio still defined
# and exported — `SEND_MESH_STATUS_INTERVAL_MS`, `ONLINE_STATUS_COMP` and
# `SLAVE_READ_STATUS_BUSY_TIMEOUT` — into `mesh_protocol::platform`, so the radio
# owns no node-status cadence or response-timeout budget to name.
_RADIO_PURITY_TERMS = (
    re.compile(r"\bmesh_protocol\s*::\s*legacy\b"),
    re.compile(r"\bmesh_protocol\s*::\s*platform\b"),
    re.compile(r"\bMESH_NODE_ST[A-Z0-9_]*\b"),
    re.compile(r"\bMESH_STATUS_[A-Z0-9_]+\b"),
    re.compile(r"\bSEND_MESH_STATUS_INTERVAL_MS\b"),
    re.compile(r"\bONLINE_STATUS_COMP\b"),
    re.compile(r"\bSLAVE_READ_STATUS_BUSY_TIMEOUT\b"),
    re.compile(r"\bLGT_[A-Z0-9_]+\b"),
    re.compile(r"\bCMD_[A-Z0-9_]*OTA[A-Z0-9_]*\b"),
    re.compile(r"\bStatusRecord\b"),
    re.compile(r"\bONLINE_STATUS_TIMEOUT\b"),
)

# Crate name -> the `(rule, terms)` audits its production code receives.  A
# crate absent from this table gets no term audit; the universal rules still
# apply to it.  Several rows may share one rule name (the platform's lamp and
# fixture lists are both `platform-purity`).
CRATE_PURITY_TERMS = {
    "tlsr8266-platform": (
        ("platform-purity", _PLATFORM_PURITY_TERMS),
        ("platform-purity", _FIXTURE_PURITY_TERMS),
        ("platform-legacy-split", _PLATFORM_LEGACY_LIGHT_TERMS),
    ),
    "tlsr8266-radio": (("radio-legacy-purity", _RADIO_PURITY_TERMS),),
    "fixture-product": (("fixture-purity", _FIXTURE_LAMP_TERMS),),
}

# The crates audited as a separate domain from the products.  F-14 (#125)
# replaced the two literal `name == "tlsr8266-platform"` tests with this set:
# the platform's purity terms live in `CRATE_PURITY_TERMS`, and this membership
# also selects the platform logging-macro rule.  It is a set rather than a name
# comparison so a second platform-shaped crate is a table edit, and so nothing
# else can silently acquire the platform's exemptions.
PLATFORM_AUDIT_CRATES = frozenset({"tlsr8266-platform"})

# Firmware module roots audited as *product* code.  The shipping lamp is a
# product the same way the fixture is; these roots may not name the fixture's
# vocabulary either.  Selected inside a shipping product tree
# (`is_product_tree` and not `NON_SHIPPING_CRATES`), so the fixture's own
# `product` module keeps its own terms, and keyed by top-level module name so
# both the directory form (`light/mod.rs`) and the module-file form (`app.rs`)
# match.
PRODUCT_AUDIT_ROOTS = frozenset({"light", "product"})
PRODUCT_PURITY_TERMS = (("product-purity", _FIXTURE_PURITY_TERMS),)

# Crates whose *whole* production tree is hook-field-gated: the two layers that
# must not grow a callback registry.  Selected by crate name, like every other
# crate-level purity rule.  Every product tree (see `is_product_tree`) is gated
# the same way over its whole non-test production tree, whichever product it is.
HOOK_FIELD_GATED_CRATES = frozenset({"tlsr8266-radio", "tlsr8266-platform"})

# Crates whose `mesh_protocol` path terms a renaming import would defeat.  Both
# halves of the split are path rules — the platform must not name
# `legacy::light`, the radio must not name `legacy::*` or `platform` — and
# `use mesh_protocol as mp;` would reach the same modules under a name no term
# matches, so the renaming form is gated in exactly the crates those rules
# guard.
PROTOCOL_ALIAS_GATED_CRATES = frozenset({"tlsr8266-platform", "tlsr8266-radio"})

# The build surface the non-shipping audit reads: the Makefile's default goal
# and every target `make check` runs, plus the workflow that uploads artifacts.
MAKEFILE_DEFAULT_TARGETS = ("all", "check", "stack-check", "image-size-check")
CI_WORKFLOW_LABEL = os.path.join(".github", "workflows", "ci.yml")


# Root-module file names: the only files for which "directly under the root"
# means "the audited root's own module".
_CRATE_ROOT_FILES = frozenset({"lib.rs", "main.rs"})

# A crate that defines the `entry!` macro is the platform, not a product: the
# invocation below would otherwise make `tlsr8266-platform` its own product tree.
# The definition lives in `src/entry.rs`, not `lib.rs`, so every file is scanned.
_PRODUCT_ENTRY_DEFINITION_RE = re.compile(r"\bmacro_rules!\s+entry\b")
# A product proves itself by expanding the platform's ABI entry macro in its
# crate root.  `production_code()` masks comments and string literals, so a doc
# comment that merely mentions the macro cannot opt a crate in.
_PRODUCT_ENTRY_INVOCATION_RE = re.compile(
    r"\btlsr8266_platform\s*::\s*entry\s*!"
)

_CFG_TEST_RE = re.compile(r"#\s*\[\s*cfg\s*\(\s*test\s*\)\s*\]")
# A module body in its own file is declared from the parent, so the body file
# carries no `#[cfg(test)]` of its own.  Resolving the declaration keeps
# `#[cfg(test)] mod tests;` on the same footing as an inline test module.
_CFG_TEST_MOD_RE = re.compile(
    r"#\s*\[\s*cfg\s*\(\s*test\s*\)\s*\]"
    # Other outer attributes may sit between the test gate and the declaration:
    # `#[cfg(test)] #[coverage(off)] mod tests;` is the workspace's usual shape.
    r"(?:\s*#\s*\[[^\[\]]*\])*"
    r"\s*(?:pub(?:\([^)]*\))?\s+)?mod\s+"
    r"([A-Za-z_][A-Za-z0-9_]*)\s*;"
)
# `#[cfg(not(target_os = "none"))]` marks code that only builds for the host.
# `mask_source` blanks the `"none"` literal, so this pattern can never match the
# masked `code`; it is matched against the raw `text` instead (see
# `strip_host_only_code`).
_CFG_HOST_RE = re.compile(
    r'#\s*\[\s*cfg\s*\(\s*not\s*\(\s*target_os\s*=\s*"none"\s*\)\s*\)\s*\]'
)
_LOGGING_RE = re.compile(
    r"(?<![A-Za-z0-9_])(?:" + "|".join(LOGGING_MACROS) + r")\s*!"
)
_CRATE_REF_RE = re.compile(r"crate\s*::")
# A `use` statement can start a line, or follow a `{` (a block or `mod` body) or
# a `;` (mid-block).  Rustfmt puts a function-local `use` on its own line, but
# the rules must not depend on formatting: `pub fn f() { use crate::*; }` is the
# same crate-root glob as the top-level spelling.
_IMPORT_RE = re.compile(
    r"(?:^[ \t]*|(?<=[{;])[ \t\n]*)"
    r"(?:pub(?:[ \t]*\([^)\n]*\))?[ \t]+)?use[ \t\n]+",
    re.MULTILINE,
)
# `extern crate self as krate;` aliases the crate root exactly like
# `use crate as krate;`, but it is not a `use` statement, so `iter_imports`
# never visits it.  `extern crate <name>;` (core, std, a dependency) must not
# match: only the `self as` form is a crate-root rename.
_EXTERN_CRATE_SELF_RE = re.compile(
    r"(?<![A-Za-z0-9_])extern\s+crate\s+self\s+as\s+(?P<alias>[A-Za-z_][A-Za-z0-9_]*)"
)
# `use mesh_protocol as mp;` renames the protocol crate, which defeats the
# textual `mesh_protocol::legacy` / `mesh_protocol::platform` path terms the
# same way `use crate as k;` defeats the `crate::` rules: the compiler resolves
# `mp::legacy::light::X` to the banned path, but the source never spells it.
# Only a *renaming* import is banned; `use mesh_protocol::packet_types::Packet;`
# is every consumer's normal spelling.  `use ::mesh_protocol as mp;` is the
# same import, and `use mesh_protocol::{self as mp};` is the group form of it.
_PROTOCOL_CRATE_ALIAS_RE = re.compile(
    r"(?<![A-Za-z0-9_])use\s+(?:::\s*)?mesh_protocol\s*"
    r"(?:::\s*\{\s*self\s+as\s+|as\s+)(?P<alias>[A-Za-z_][A-Za-z0-9_]*)"
)
# One or more `super::` hops, e.g. `super::super::app`.  `\s*` is allowed so a
# chain that wraps across lines is still counted once.
_SUPER_CHAIN_RE = re.compile(r"(?:\bsuper\s*::\s*)+")
_SUPER_KEYWORD_RE = re.compile(r"\bsuper\b")
# The register-definition leaf crate.  `app.rs` may not *reference* it:
# the rule is a scan of production code, not only of `use` statements.
_PAC_REF_RE = re.compile(r"\btlsr8266_pac\b")
# One reference matcher per [`SUBSYSTEM_PURITY`] row for the crate roots it
# bans.  Matched as references, not `use` statements, so a qualified call and a
# leading-`::` absolute path are caught exactly like the `app-pac` rule.  The
# row's crate names do not overlap, so `group(0)` names the crate that matched.
SUBSYSTEM_FORBIDDEN_CRATE_RE = {
    name: re.compile(
        r"\b(?:" + "|".join(re.escape(root) for root in sorted(crates)) + r")\b"
    )
    for name, (_modules, crates) in SUBSYSTEM_PURITY.items()
}


def _hal_path_pattern(module: str, item: str) -> str:
    """One ``module::item`` alternative, tolerating whitespace around ``::``.

    The Rust lexer ignores that whitespace, so ``timer :: tmr0_…`` is the same
    call as the canonical spelling and must be matched as one.
    """
    return rf"{module}\s*::\s*{item}"


# One reference matcher for every reserved HAL entry point. Matched as
# references over production code (like `app-pac`), so a qualified call and a
# leading-`::` path are caught exactly like a canonical `use`.
_RESERVED_HAL_ENTRY_RE = re.compile(
    r"\b(?:"
    + "|".join(
        [
            _hal_path_pattern(*point.split("::", 1)) + r"(?![A-Za-z0-9_])"
            for point in RESERVED_HAL_ENTRY_POINTS
        ]
        + [
            _hal_path_pattern(module, r"[A-Za-z_][A-Za-z0-9_]*")
            for module in RESERVED_HAL_ENTRY_MODULES
        ]
        + [
            _hal_path_pattern(*prefix.split("::", 1)) + r"[A-Za-z0-9_]*"
            for prefix in RESERVED_HAL_ENTRY_PREFIXES
        ]
    )
    + r")"
)

# --- universal pass (R-9) -------------------------------------------------
# `state-removed` runs on the raw file text: the test mask would hide the
# `#[cfg(test)]` import sites, and those are exactly what must also be gone.
# The Rust lexer ignores whitespace around `::`, so `use crate :: state::X;` is
# the same reference and `\s*` is required.  Crate-alias evasion
# (`use crate as c; c::state::X`) needs no rule of its own and none is built:
# the module no longer exists, so `c::state` is a hard compile error and can
# never reach the tree.
_STATE_REF_RE = re.compile(r"crate\s*::\s*state")
# Matched anywhere in production code, so an attribute sharing the line
# (`#[link_section = ".data"] pub static mut X`) and a single-line
# `macro_rules!` body are both caught, and `\s` lets `static` and `mut` (or
# `mut` and the name) sit on different lines — whitespace is not a token
# boundary the Rust lexer respects.  It must never match a *reference*: in
# `&'static mut self` and `-> &'static mut [T; N]` the character before
# `static` is the `'` of the lifetime, which the lookbehind rejects.
_STATIC_MUT_RE = re.compile(r"(?<![&'\w])static\s+mut\s+[A-Za-z_]\w*")
_UNSAFE_RE = re.compile(r"\bunsafe\b")
# A `fn(...)` function-pointer *type*: `fn` immediately followed by `(`, as
# opposed to `fn name(...)` (a definition).  The lookbehind rejects the
# `from_fn(` / `array::from_fn(` call forms and any other identifier ending in
# `fn`; the capitalised `Fn` / `FnOnce` / `FnMut` bounds never match at all, so
# statically dispatched closures need no exemption.
_FN_TYPE_RE = re.compile(r"(?<![A-Za-z0-9_])fn\s*\(")


class GateError(RuntimeError):
    """A requested pass could not be run; ``main`` turns this into exit 2."""


class Violation(NamedTuple):
    path: str
    line: int
    rule: str
    violation: str

    def render(self) -> str:
        # A rule-level violation belongs to no source line: a manifest edge and
        # a per-tree `unsafe` budget carry `line = 0` because the path is a
        # manifest or a directory.  Printing `:0:` would send a reader looking
        # for a line that does not exist, so those render without a line.
        if self.line < 1:
            return f"{self.path}: {self.rule}: {self.violation}"
        return f"{self.path}:{self.line}: {self.rule}: {self.violation}"


# ---------------------------------------------------------------------------
# Cargo DAG: load metadata (the only subprocess) and validate it purely.
# ---------------------------------------------------------------------------


def load_cargo_metadata(repo_root: str) -> dict:
    """Run ``cargo metadata`` for the workspace at ``repo_root/rust``.

    ``cwd`` is the repository root and not ``rust/``, so the pinned toolchain in
    ``rust/rust-toolchain.toml`` is never resolved and a CI job without that
    channel installed does not have to download it.  ``--no-deps`` keeps the
    call offline and lists exactly the workspace members.

    Raises [`GateError`] if cargo cannot be run, exits non-zero or emits
    something that is not a JSON object: the DAG pass fails closed.
    """
    manifest = os.path.join(repo_root, "rust", "Cargo.toml")
    command = [
        "cargo",
        "metadata",
        "--manifest-path",
        manifest,
        "--no-deps",
        "--format-version",
        "1",
    ]
    try:
        completed = subprocess.run(
            command,
            cwd=repo_root,
            capture_output=True,
            text=True,
            check=False,
        )
    except OSError as exc:
        raise GateError(f"cannot run cargo metadata: {exc}") from exc
    if completed.returncode != 0:
        details = (completed.stderr or completed.stdout).strip().splitlines()
        tail = details[-1] if details else "no output"
        raise GateError(
            f"cargo metadata failed (exit {completed.returncode}): {tail}"
        )
    try:
        metadata = json.loads(completed.stdout)
    except json.JSONDecodeError as exc:
        raise GateError(f"cargo metadata emitted unparseable JSON: {exc}") from exc
    if not isinstance(metadata, dict):
        raise GateError("cargo metadata emitted a non-object JSON document")
    return metadata


def _package_source_target(package: dict) -> dict | None:
    """The ``lib`` target, else the ``bin`` target, of one metadata package."""
    targets = [
        target
        for target in package.get("targets", ())
        if isinstance(target, dict)
    ]
    for wanted in ("lib", "bin"):
        for target in targets:
            kinds = target.get("kind") or ()
            if isinstance(kinds, str):
                kinds = (kinds,)
            if wanted in kinds:
                return target
    return None


def workspace_crate_roots(metadata: dict) -> list[tuple[str, str]]:
    """``(package_name, src_dir)`` for every member in ``cargo metadata`` JSON.

    The audited roots used to be a hand-maintained tuple; they are derived from
    each member's ``lib`` target ``src_path`` (falling back to a ``bin`` target)
    so a new crate is audited by existing in the workspace, and a renamed crate
    cannot silently drop out of the gate.  Raises [`GateError`] when a member has
    neither target or when the target's source directory does not exist: the
    root set must not shrink without a failure.
    """
    roots: list[tuple[str, str]] = []
    for package in metadata.get("packages", ()):
        if not isinstance(package, dict):
            continue
        name = package.get("name")
        if not name:
            continue
        target = _package_source_target(package)
        if target is None:
            raise GateError(
                f"workspace member `{name}` has no `lib` or `bin` target"
            )
        src_path = target.get("src_path")
        if not src_path:
            raise GateError(
                f"workspace member `{name}` has a target with no `src_path`"
            )
        src_dir = os.path.abspath(os.path.dirname(src_path))
        if not os.path.isdir(src_dir):
            raise GateError(
                f"workspace member `{name}` has no source directory at {src_dir}"
            )
        roots.append((name, src_dir))
    return roots


def _dependency_kind(dependency: dict) -> str | None:
    """``"dev"``, ``"build"`` or ``None`` (a normal dependency)."""
    kind = dependency.get("kind")
    return kind if kind in ("dev", "build") else None


def audit_cargo_dag(
    metadata: dict, *, product_crates: AbstractSet[str] = frozenset()
) -> list[Violation]:
    """Validate ``cargo metadata --no-deps`` JSON against [`CARGO_DAG`].

    Pure: no cargo, no filesystem.  Every violation carries the rule name
    ``cargo-dag`` and the manifest as its path, because a dependency edge is a
    property of the manifest rather than of a source line.

    Rules: the workspace members are exactly the [`CARGO_DAG`] keys; a
    dependency whose name is a member must be on that crate's allowed workspace
    list, no member may depend (normal, dev or build) on a product tree crate or
    on a [`NON_SHIPPING_CRATES`] entry; every other dependency must be on the
    external/dev allowlist, or is a violation when the row has a ceiling;
    ``mry`` is a violation in every crate and every kind; and the workspace edge
    graph is acyclic.

    ``product_crates`` is derived by ``main`` from [`workspace_crate_roots`] and
    [`is_product_tree`], not read from the metadata: a product is a leaf, so no
    other member may ship on top of it.
    """
    violations: list[Violation] = []
    reported: set[str] = set()

    def report(message: str) -> None:
        if message in reported:
            return
        reported.add(message)
        violations.append(
            Violation(CARGO_MANIFEST_LABEL, 0, "cargo-dag", message)
        )

    packages = {
        package.get("name"): package
        for package in metadata.get("packages", ())
        if isinstance(package, dict) and package.get("name")
    }
    members = set(packages)

    for name in sorted(members - set(CARGO_DAG)):
        report(f"workspace member `{name}` is not in CARGO_DAG")
    for name in sorted(set(CARGO_DAG) - members):
        report(f"workspace member `{name}` is missing from the workspace")

    edges: dict[str, set[str]] = {name: set() for name in members}
    for name in sorted(members & set(CARGO_DAG)):
        allowed_workspace, allowed_external, allowed_dev = CARGO_DAG[name]
        for dependency in packages[name].get("dependencies", ()):
            if not isinstance(dependency, dict):
                continue
            dependency_name = dependency.get("name")
            if not dependency_name:
                continue
            kind = _dependency_kind(dependency)
            if dependency_name in members:
                edges[name].add(dependency_name)
                if dependency_name in NON_SHIPPING_CRATES:
                    report(
                        f"`{name}` may not depend on the non-shipping crate "
                        f"`{dependency_name}`: it exists to prove the product "
                        "boundary, never to ship"
                    )
                elif dependency_name in product_crates:
                    report(
                        f"`{name}` may not depend on the product crate "
                        f"`{dependency_name}`: a product is a leaf, so nothing "
                        "may ship on top of it"
                    )
                elif dependency_name not in allowed_workspace:
                    report(
                        f"`{name}` has a workspace edge to `{dependency_name}` "
                        "that CARGO_DAG does not allow"
                    )
                continue
            if dependency_name in WORKSPACE_FORBIDDEN_EXTERNAL:
                report(
                    f"`{name}` depends on `{dependency_name}` "
                    f"({kind or 'normal'}): banned in every crate"
                )
                continue
            ceiling = allowed_dev if kind == "dev" else allowed_external
            if ceiling is not None and dependency_name not in ceiling:
                bucket = "a dev-dependency" if kind == "dev" else "a dependency"
                report(f"`{name}` may not have `{dependency_name}` as {bucket}")

    finished: set[str] = set()
    visiting: list[str] = []

    def walk(node: str) -> None:
        if node in finished:
            return
        if node in visiting:
            cycle = visiting[visiting.index(node) :] + [node]
            report("workspace dependency cycle: " + " -> ".join(cycle))
            return
        visiting.append(node)
        for child in sorted(edges.get(node, ())):
            walk(child)
        visiting.pop()
        finished.add(node)

    for node in sorted(edges):
        walk(node)

    violations.sort(key=lambda item: item.violation)
    return violations


# ---------------------------------------------------------------------------
# Lexing: decide which characters are code (not string/char/comment).
# ---------------------------------------------------------------------------


def _is_ident_start(char: str) -> bool:
    return char.isalpha() or char == "_"


def _is_ident_continue(char: str) -> bool:
    return char.isalnum() or char == "_"


def _raw_string_start(text: str, index: int) -> tuple[int, int] | None:
    """Return ``(quote_index, hash_count)`` for a raw string starting at index."""
    if index > 0 and _is_ident_continue(text[index - 1]):
        return None
    if text[index] not in ("r", "b"):
        return None
    cursor = index
    if text[cursor] == "b":
        if text.startswith('b"', cursor):
            return None  # a plain byte string; handled by the quote branch
        if cursor + 1 >= len(text) or text[cursor + 1] != "r":
            return None
        cursor += 1
    if text.startswith('r"', cursor):
        return cursor + 1, 0
    cursor += 1
    hashes = 0
    while cursor < len(text) and text[cursor] == "#":
        hashes += 1
        cursor += 1
    if hashes and cursor < len(text) and text[cursor] == '"':
        return cursor, hashes
    return None


def mask_source(text: str) -> bytearray:
    """Return a per-character mask: 1 for code, 0 for comments/strings/chars.

    A ``{`` or ``}`` inside a comment, string literal, or char literal is not
    code and must not disturb brace balancing.  Rust raw strings are handled
    (``r"..."``, ``r#"..."#``, ``br#"..."#``).
    """
    length = len(text)
    mask = bytearray(b"\x01") * length
    index = 0
    while index < length:
        char = text[index]

        if char == "/" and index + 1 < length:
            nxt = text[index + 1]
            if nxt == "/":
                stop = text.find("\n", index)
                if stop < 0:
                    stop = length
                mask[index:stop] = b"\x00" * (stop - index)
                index = stop
                continue
            if nxt == "*":
                depth = 0
                cursor = index
                while cursor < length:
                    if text.startswith("/*", cursor):
                        depth += 1
                        mask[cursor : cursor + 2] = b"\x00\x00"
                        cursor += 2
                    elif text.startswith("*/", cursor):
                        depth -= 1
                        mask[cursor : cursor + 2] = b"\x00\x00"
                        cursor += 2
                        if depth == 0:
                            break
                    else:
                        mask[cursor] = 0
                        cursor += 1
                index = cursor
                continue

        raw = _raw_string_start(text, index)
        if raw is not None:
            quote, hashes = raw
            terminator = '"' + "#" * hashes
            stop = text.find(terminator, quote + 1)
            stop = length if stop < 0 else stop + len(terminator)
            mask[index:stop] = b"\x00" * (stop - index)
            index = stop
            continue

        if char == '"':
            cursor = index + 1
            while cursor < length:
                if text[cursor] == "\\":
                    cursor += 2
                    continue
                if text[cursor] == '"':
                    cursor += 1
                    break
                cursor += 1
            mask[index:cursor] = b"\x00" * (cursor - index)
            index = cursor
            continue

        if char == "'":
            # Char literal vs lifetime.  A lifetime is `'ident` not followed by
            # another quote; everything else is a char literal to blank.
            nxt = text[index + 1] if index + 1 < length else ""
            if nxt == "\\":
                cursor = index + 2
                while cursor < length and text[cursor] != "'":
                    cursor += 1
                cursor = min(cursor + 1, length)
                mask[index:cursor] = b"\x00" * (cursor - index)
                index = cursor
                continue
            if nxt and _is_ident_start(nxt):
                cursor = index + 1
                while cursor < length and _is_ident_continue(text[cursor]):
                    cursor += 1
                if cursor >= length or text[cursor] != "'":
                    index = cursor  # lifetime, keep as code
                    continue
            cursor = index + 1
            while cursor < length:
                if text[cursor] == "\\":
                    cursor += 2
                    continue
                if text[cursor] == "'":
                    cursor += 1
                    break
                cursor += 1
            mask[index:cursor] = b"\x00" * (cursor - index)
            index = cursor
            continue

        index += 1
    return mask


def blank_copy(text: str, mask: bytearray) -> str:
    """Render ``text`` with every non-code character replaced by a space.

    Newlines are preserved so regexes still see line structure.
    """
    return "".join(
        char if char == "\n" or mask[index] else " "
        for index, char in enumerate(text)
    )


def _matching(code: str, index: int, open_char: str, close_char: str) -> int:
    depth = 0
    for cursor in range(index, len(code)):
        char = code[cursor]
        if char == open_char:
            depth += 1
        elif char == close_char:
            depth -= 1
            if depth == 0:
                return cursor
    return -1


def _skip_space(code: str, index: int) -> int:
    while index < len(code) and code[index].isspace():
        index += 1
    return index


def _ident_at(code: str, index: int) -> tuple[str, int]:
    """The identifier at ``index`` (``""`` if none) and the index after it."""
    if index >= len(code) or not _is_ident_start(code[index]):
        return "", index
    cursor = index
    while cursor < len(code) and _is_ident_continue(code[cursor]):
        cursor += 1
    return code[index:cursor], cursor


def _skip_attributes(code: str, index: int) -> int | None:
    """Skip whitespace and a run of attributes; ``None`` if one is unbalanced."""
    length = len(code)
    while True:
        index = _skip_space(code, index)
        if index >= length or code[index] != "#":
            return index
        cursor = _skip_space(code, index + 1)
        if cursor < length and code[cursor] == "!":
            cursor = _skip_space(code, cursor + 1)
        if cursor >= length or code[cursor] != "[":
            return index
        close = _matching(code, cursor, "[", "]")
        if close < 0:
            return None
        index = close + 1


# ---------------------------------------------------------------------------
# Test stripping: remove only `#[cfg(test)]` items, never truncate the file.
# ---------------------------------------------------------------------------


# Tokens that may precede an item keyword without changing what is annotated.
# `pub` is handled separately because of `pub(crate)` / `pub(in path)`.
_ITEM_PREFIXES = frozenset({"unsafe", "async", "default"})
# The keywords that start an *item*.  Only these can be annotated by
# `#[cfg(test)]` and removed wholesale.
_ITEM_KEYWORDS = frozenset(
    {
        "fn",
        "mod",
        "struct",
        "enum",
        "union",
        "trait",
        "impl",
        "static",
        "const",
        "use",
        "type",
        "extern",
        "macro_rules",
    }
)


def _starts_item(code: str, index: int) -> bool:
    """Whether the token after the attributes at ``index`` starts an item.

    ``#[cfg(test)]`` on an item removes the whole item.  On a struct field, a
    match arm or an expression statement it annotates something *inside* an
    item, and its extent must stop at that unit instead — never at whatever
    brace block happens to come next.
    """
    length = len(code)
    cursor = _skip_attributes(code, index)
    if cursor is None:
        return False
    while cursor < length:
        cursor = _skip_space(code, cursor)
        name, cursor = _ident_at(code, cursor)
        if name == "pub":
            after = _skip_space(code, cursor)
            if after < length and code[after] == "(":
                close = _matching(code, after, "(", ")")
                if close < 0:
                    return False
                cursor = close + 1
            continue
        if name in _ITEM_PREFIXES:
            continue
        return name in _ITEM_KEYWORDS
    return False


def _annotation_extent(code: str, index: int) -> int | None:
    """End index (exclusive) of the unit a non-item ``#[cfg(test)]`` annotates.

    A struct field ends at its ``,`` and a statement at its ``;``.  Brackets
    and parentheses nest, so the ``;`` of ``[u8; 4]`` does not terminate, and a
    block-bodied statement is consumed as one unit.  The scan never runs past
    the enclosing block's ``}``: over-stripping is the failure mode this exists
    to prevent.
    """
    length = len(code)
    depth = 0
    cursor = index
    while cursor < length:
        char = code[cursor]
        if char in "([":
            depth += 1
        elif char in ")]":
            if depth == 0:
                return cursor
            depth -= 1
        elif char == "{":
            if depth == 0:
                close = _matching(code, cursor, "{", "}")
                if close < 0:
                    return None
                after = _skip_space(code, close + 1)
                if after < length and code[after] in ";,":
                    return after + 1
                return close + 1
            depth += 1
        elif char == "}":
            if depth == 0:
                return cursor
            depth -= 1
        elif depth == 0 and char in ";,":
            return cursor + 1
        cursor += 1
    return None


def _item_extent(code: str, index: int) -> int | None:
    """End index (exclusive) of the item starting at ``index``.

    Attributes and whitespace are skipped, then the first top-level ``{`` is
    balanced to its ``}``; an item without a body ends at its top-level ``;``.
    """
    length = len(code)
    index = _skip_attributes(code, index)
    if index is None:
        return None
    if index >= length:
        return None

    depth = 0
    cursor = index
    while cursor < length:
        char = code[cursor]
        if char in "([":
            depth += 1
        elif char in ")]":
            if depth:
                depth -= 1
        elif depth == 0 and char == "{":
            close = _matching(code, cursor, "{", "}")
            return None if close < 0 else close + 1
        elif depth == 0 and char == ";":
            return cursor + 1
        cursor += 1
    return None


def strip_test_code(text: str, mask: bytearray) -> bytearray:
    """Zero the mask over every ``#[cfg(test)]`` item / module.

    The extent depends on what the attribute annotates: an item is removed
    whole, while a field or statement (``#[cfg(test)]`` *inside* an item) is
    removed only up to its own ``,``/``;``.
    """
    code = blank_copy(text, mask)
    stripped = bytearray(mask)
    for match in _CFG_TEST_RE.finditer(code):
        if _starts_item(code, match.end()):
            end = _item_extent(code, match.end())
        else:
            end = _annotation_extent(code, match.end())
        if end is not None:
            stripped[match.start() : end] = b"\x00" * (end - match.start())
    return stripped


def production_code(text: str) -> str:
    """The file with test-only code blanked out, keeping line numbers intact."""
    return blank_copy(text, strip_test_code(text, mask_source(text)))


def is_product_tree(paths: Sequence[str], root: str) -> bool:
    """Whether the audited tree at ``root`` is a product.

    A product is a crate that expands the platform's ABI macro
    ``tlsr8266_platform::entry!`` in its crate root (``lib.rs``, else
    ``main.rs``): the macro stamps ``irq_handler``/``main_entrypoint``, so the
    marker cannot be forgotten without failing the link.  The crate that
    *defines* the macro is the platform, not a product, and it defines it in
    ``src/entry.rs`` rather than ``lib.rs`` — hence the whole file set is
    scanned for ``macro_rules! entry`` before the crate root is read.

    Both scans read [`production_code`], so a doc comment or string literal that
    mentions either form cannot opt a crate in or out.
    """
    for path in paths:
        name = os.fspath(path)
        if not name.endswith(".rs"):
            continue
        with open(name, "r", encoding="utf-8") as handle:
            text = handle.read()
        if _PRODUCT_ENTRY_DEFINITION_RE.search(production_code(text)):
            return False
    for name in ("lib.rs", "main.rs"):
        root_module = os.path.join(root, name)
        if not os.path.isfile(root_module):
            continue
        with open(root_module, "r", encoding="utf-8") as handle:
            text = handle.read()
        return bool(_PRODUCT_ENTRY_INVOCATION_RE.search(production_code(text)))
    return False


def _module_body_directory(path: str) -> str:
    """The directory a module body's children live in.

    ``<dir>/mod.rs`` and the crate roots keep children in ``<dir>/``; any other
    ``<dir>/<stem>.rs`` keeps them in ``<dir>/<stem>/``.  This is the file-level
    half of [`_module_segments`]'s rule, used by [`test_only_module_files`].
    """
    directory = os.path.dirname(path)
    stem = os.path.splitext(os.path.basename(path))[0]
    if stem in {"mod", "lib", "main"}:
        return directory
    return os.path.join(directory, stem)


def test_only_module_files(paths: list[str]) -> set[str]:
    """Resolve every module body declared as ``#[cfg(test)] mod name;``.

    ``strip_test_code`` blanks an inline ``#[cfg(test)] mod tests { .. }``, but a
    module whose body lives in its own file is declared from the *parent*: the
    body file carries no test attribute of its own. Resolving the declaration
    here keeps both test layouts on the same footing for rules that read
    ``production_code()``. The set is closed transitively so a test module may
    declare further test modules.

    A parent has two possible homes, and both are searched because the
    declaration does not say which shape the module uses:

    - ``<dir>/mod.rs`` (or a crate root such as ``lib.rs``) keeps its children
      in ``<dir>/``: ``<dir>/tests.rs`` / ``<dir>/tests/mod.rs``;
    - any other ``<dir>/<stem>.rs`` keeps them in ``<dir>/<stem>/``:
      ``<dir>/<stem>/tests.rs`` / ``<dir>/<stem>/tests/mod.rs``.

    A resolved body's own module directory is then closed over whole: its child
    modules are declared with a plain ``mod name;`` (the parent is already
    ``#[cfg(test)]``), which Rust only compiles for a test build, so the whole
    tree is test code.  This is what keeps ``rust/src/wire_contract_tests/`` —
    an external ``#[cfg(test)] mod wire_contract_tests;`` whose children sit
    beside ``mod.rs`` — on the same footing as an inline test module.
    """
    known = {os.path.normpath(path) for path in paths}
    found: set[str] = set()
    pending = sorted(known)
    while pending:
        path = pending.pop()
        try:
            with open(path, "r", encoding="utf-8") as handle:
                text = handle.read()
        except OSError:
            continue
        code = blank_copy(text, mask_source(text))
        # The parent may be a `mod.rs`/crate root or any other file; a
        # declaration is looked for in both of its possible homes.
        bases = {os.path.dirname(path), _module_body_directory(path)}
        for match in _CFG_TEST_MOD_RE.finditer(code):
            name = match.group(1)
            for base in bases:
                for candidate in (
                    os.path.join(base, f"{name}.rs"),
                    os.path.join(base, name, "mod.rs"),
                ):
                    candidate = os.path.normpath(candidate)
                    if candidate in known and candidate not in found:
                        found.add(candidate)
                        pending.append(candidate)
                        # The body's own module directory is test code too.
                        prefix = _module_body_directory(candidate) + os.sep
                        for other in known:
                            if other.startswith(prefix) and other not in found:
                                found.add(other)
                                pending.append(other)
    return found


def strip_host_only_code(text: str, stripped: bytearray) -> bytearray:
    """Zero the mask over every ``#[cfg(not(target_os = "none"))]`` span.

    Host-only code never reaches the firmware image, so it is excluded from the
    ``unsafe-budget`` count.  It is *not* exempt from ``static-mut`` or
    ``undocumented-unsafe``: those rules keep running on ``stripped``, so the
    returned mask is used for the numeric budget only.

    The attribute is matched against the raw ``text``: ``mask_source`` blanks
    the ``"none"`` string literal, so a regex over the masked ``code`` can never
    match it.  The code/comment mask then rejects the same characters sitting in
    a comment or a string literal.  Extents are computed on the test-stripped
    ``code`` — offsets are identical, ``blank_copy`` keeps the length — so an
    item is removed whole while a field, statement or bare block annotation
    stops at its own unit.
    """
    code = blank_copy(text, stripped)
    mask = mask_source(text)
    target_stripped = bytearray(stripped)
    for match in _CFG_HOST_RE.finditer(text):
        if mask[match.start()] != 1:
            continue  # the attribute text is inside a comment or a string
        if _starts_item(code, match.end()):
            end = _item_extent(code, match.end())
        else:
            end = _annotation_extent(code, match.end())
        if end is not None:
            target_stripped[match.start() : end] = b"\x00" * (end - match.start())
    return target_stripped


# ---------------------------------------------------------------------------
# Path extraction.
# ---------------------------------------------------------------------------


def _parse_use_tree(
    code: str, index: int, prefix: tuple[str, ...], first: int | None
) -> Iterator[tuple[int, tuple[str, ...]]]:
    """Yield ``(first_segment_index, leading_segments)`` for a use-tree path."""
    length = len(code)
    index = _skip_space(code, index)
    if index < length and code[index] == "{":
        close = _matching(code, index, "{", "}")
        if close < 0:
            return
        depth = 0
        part = index + 1
        cursor = index + 1
        while cursor < close:
            char = code[cursor]
            if char in "{[(":
                depth += 1
            elif char in "}])":
                depth -= 1
            elif char == "," and depth == 0:
                # Inherit the path's first-segment index so a multi-line use
                # tree is reported on the line where the path starts.
                yield from _parse_use_tree(code, part, prefix, first)
                part = cursor + 1
            cursor += 1
        yield from _parse_use_tree(code, part, prefix, first)
        return
    if index >= length or not _is_ident_start(code[index]):
        if index < length and code[index] == "*":
            # A glob is the last stop of a path.  Recording it as a `*` segment
            # is what lets a rule tell `use crate::*` (the whole crate root)
            # from `use crate::light::*` (one deeper module).
            yield (index if first is None else first), prefix + ("*",)
        return
    cursor = index
    while cursor < length and _is_ident_continue(code[cursor]):
        cursor += 1
    head = prefix + (code[index:cursor],)
    if first is None:
        first = index
    after = _skip_space(code, cursor)
    if code[after : after + 2] == "::":
        yield from _parse_use_tree(code, after + 2, head, first)
    else:
        yield first, head


def iter_crate_references(code: str) -> Iterator[tuple[int, tuple[str, ...]]]:
    """Every ``crate::`` path in production code, as leading segments."""
    for match in _CRATE_REF_RE.finditer(code):
        yield from _parse_use_tree(code, match.end(), (), None)


def iter_imports(code: str) -> Iterator[tuple[int, tuple[str, ...]]]:
    """Every ``use`` statement's path, as leading segments.

    A statement is found wherever one can begin — a line start, after ``{`` or
    after ``;`` — so a function-local ``use`` is read exactly like its
    top-level spelling.
    """
    for match in _IMPORT_RE.finditer(code):
        yield from _parse_use_tree(code, match.end(), (), None)


def use_statement_spans(code: str) -> list[tuple[int, int]]:
    """``(start, end)`` of every ``use`` statement in ``code``.

    A ``super::`` chain inside a use tree is resolved by [`iter_imports`],
    which composes the brace groups and reports the whole path once.  A caller
    that also reads ``super::`` chains as *expression* paths uses these spans
    to stay out of the use tree's way.  An extent that cannot be measured
    stops at the ``use`` keyword, so a malformed statement can repeat a
    finding but never hide one.
    """
    spans: list[tuple[int, int]] = []
    for match in _IMPORT_RE.finditer(code):
        end = _item_extent(code, match.end())
        spans.append((match.start(), match.end() if end is None else end))
    return spans


# ---------------------------------------------------------------------------
# Rules.
# ---------------------------------------------------------------------------


def _line_of(text: str, index: int) -> int:
    return text.count("\n", 0, index) + 1


def _super_chain_hops(code: str, match: re.Match) -> int:
    """Hops in one ``super::`` chain, including a following brace group.

    ``use super::{super::app}`` resolves like ``super::super::app``: a brace
    group composes with the prefix, so its deepest chain adds to the outer one.
    Sibling chains in one group do not stack (the deepest wins), so
    ``super::{super::a, super::b}`` counts two hops, not three.
    """
    hops = len(_SUPER_KEYWORD_RE.findall(match.group(0)))
    after = _skip_space(code, match.end())
    if code[after : after + 1] == "{":
        close = _matching(code, after, "{", "}")
        if close > 0:
            inner = code[after + 1 : close]
            hops += max(
                (_super_chain_hops(inner, nested) for nested in _SUPER_CHAIN_RE.finditer(inner)),
                default=0,
            )
    return hops


class _Collector:
    def __init__(self, path: str, text: str) -> None:
        self.path = path
        self.text = text
        self.found: list[Violation] = []
        self._seen: set[tuple[int, str, str]] = set()

    def add(self, index: int, rule: str, violation: str) -> None:
        line = _line_of(self.text, index)
        key = (line, rule, violation)
        if key in self._seen:
            return
        self._seen.add(key)
        self.found.append(Violation(self.path, line, rule, violation))


def _statement_of(text: str, index: int) -> str:
    """The ``use`` statement starting at ``index``, on one line."""
    stop = text.find("\n", index)
    stop = len(text) if stop < 0 else stop
    return text[index:stop].strip().rstrip(";")


# ---------------------------------------------------------------------------
# Subsystem purity: a `rust/src/<subsystem>/**` file must not name the layers
# above it.  The table lives in `SUBSYSTEM_PURITY`.
# ---------------------------------------------------------------------------


def _root_module_of(head: tuple[str, ...], module: tuple[str, ...]) -> str | None:
    """The crate-root segment a path lands on, if it lands there exactly.

    ``head`` is a path's leading segments — an import path's, or a bare
    ``super::`` chain rebuilt as ``("super", ...)`` plus its next segment —
    and ``module`` is the file's own module path (empty for the crate root
    itself).  ``crate::uart::send`` starts at the root, so the root segment is
    ``uart``; ``super::uart::send`` in ``light/mod.rs`` pops the one module the
    file sits below and resolves to the same ``uart``.  A chain that climbs
    past the root returns ``None`` — ``super-escape`` already reports it, and
    double-reporting one path helps nobody — and so does an internal path
    (``super::fsm`` from ``ota/mod.rs``, ``self::x``): it never names a
    crate-root module.  A glob is the segment ``*``, which is how a caller
    tells a crate-root glob from a deeper one.
    """
    hops = 0
    while hops < len(head) and head[hops] == "super":
        hops += 1
    if hops == 0:
        return head[1] if head[:1] == ("crate",) and len(head) > 1 else None
    if hops != len(module) or len(head) <= hops:
        return None
    return head[hops]


def audit_subsystem_purity_source(
    text: str,
    path: str,
    directory: str,
    module: tuple[str, ...],
    code: str | None = None,
) -> list[Violation]:
    """Audit one subsystem file for upward and forbidden names.

    ``directory`` is the key of its row in [`SUBSYSTEM_PURITY`]; the reported
    rules are ``<directory>-upward-dep``, ``<directory>-forbidden-crate`` and
    ``<directory>-glob-import``.  ``module`` is the file's crate-relative module
    path (see [`_module_segments`]), so a ``super::`` chain that lands on the
    crate root names a real root module and is judged as one.

    Runs on ``production_code()``, so the subsystem's own ``#[cfg(test)]``
    modules are exempt: they legitimately use
    ``tlsr8266_pac::fake_mmio::FakeMmio`` to stand in for the flash/radio
    register block, and a raw text grep would fail a correct tree.  Production
    code is what the "zero imports" criterion is about, and that is what this
    reads — the same stripping that makes the ratchet a production count.

    ``crate::`` references are read from the whole production text (so a
    qualified ``crate::light::..`` path is caught wherever it appears), and so
    are the forbidden external crate roots: a qualified
    ``tlsr8266_pac::write_reg8(..)`` call and a leading-``::`` absolute path are
    the same inversion as a canonical ``use``.  ``use`` statements supply the
    relative spellings — ``super::uart`` in ``light/mod.rs`` is
    ``crate::uart`` — and the crate-root globs, which `_root_module_of` marks
    with a ``*`` segment; a bare ``super::`` chain outside a ``use`` (an
    expression path such as ``super::uart::send()``) goes through the same
    resolution.  ``code`` is the already-masked ``production_code(text)`` when
    the universal pass has it; passing it keeps a subsystem file masked once
    rather than twice.
    """
    forbidden_modules = SUBSYSTEM_PURITY[directory][0]
    if code is None:
        code = production_code(text)
    collector = _Collector(path, text)

    def report_root(index: int, name: str | None) -> None:
        """Report one path that resolves to a crate-root segment the row bans.

        All three scans below agree on what a resolved root segment means, so
        the rule name and the violation text are written once.
        """
        if name in forbidden_modules:
            collector.add(index, f"{directory}-upward-dep", f"crate::{name}")

    for index, head in iter_crate_references(code):
        report_root(index, head[0])
    for index, head in iter_imports(code):
        # Only a use tree can spell the crate-root glob (`crate::light::*` in a
        # row is an ordinary module path), so the glob rule lives here and the
        # scans below treat `*` as an ordinary segment that no row bans.
        root = _root_module_of(head, module)
        if root == "*":
            collector.add(index, f"{directory}-glob-import", "crate::*")
        else:
            report_root(index, root)
    # `super::` roots an *expression* path too: `super::uart::send()` is the
    # same `crate::uart` edge as `use super::uart::send;` and must be reported
    # as one.  Chains inside a `use` tree are left to `iter_imports`, which
    # composes brace groups and reports the whole path at the path's start;
    # both spellings resolve through `_root_module_of` to the identical name,
    # so a repeat lands on the collector's `(line, rule, violation)` key and
    # collapses.  A chain that climbs past the crate root resolves to `None`
    # here because `super-escape` already reports it.
    use_spans = use_statement_spans(code)
    for match in _SUPER_CHAIN_RE.finditer(code):
        if any(start <= match.start() < end for start, end in use_spans):
            continue
        name, _after = _ident_at(code, _skip_space(code, match.end()))
        head = ("super",) * _super_chain_hops(code, match) + (name,)
        report_root(match.start(), _root_module_of(head, module))
    for match in SUBSYSTEM_FORBIDDEN_CRATE_RE[directory].finditer(code):
        collector.add(match.start(), f"{directory}-forbidden-crate", match.group(0))
    collector.found.sort(key=lambda item: (item.line, item.rule, item.violation))
    return collector.found


def audit_reserved_peripheral_source(text: str, path: str, owner: str) -> list[Violation]:
    """Reject a product subsystem naming a reserved HAL entry point.

    ``owner`` is the product subsystem the file belongs to (its crate-relative
    top module, e.g. ``light`` or ``app``), and the reported rule is
    ``reserved-peripheral``. Runs on ``production_code()``, so a subsystem's own
    ``#[cfg(test)]`` module may still stand the HAL in.
    """
    code = production_code(text)
    found: list[Violation] = []
    for match in _RESERVED_HAL_ENTRY_RE.finditer(code):
        line = code.count("\n", 0, match.start()) + 1
        term = re.sub(r"\s+", "", match.group(0))
        found.append(
            Violation(
                path,
                line,
                "reserved-peripheral",
                f"{owner} may not name `{term}`: "
                "it belongs to a radio/platform-reserved peripheral",
            )
        )
    return found


def subsystem_roots(src_root: str) -> dict[str, str]:
    """The real path of every [`SUBSYSTEM_PURITY`] row under ``src_root``.

    A row is normally the directory of the same name; ``SUBSYSTEM_ROOT_OVERRIDES``
    can name a single module file instead, which is why the returned value may
    name a file rather than a directory.  Keeping the resolution here means
    `main` and the tests can never disagree about what a row covers.
    """
    return {
        name: os.path.join(src_root, SUBSYSTEM_ROOT_OVERRIDES.get(name, name))
        for name in SUBSYSTEM_PURITY
    }


def _subsystem_of(path: str, roots: dict[str, str]) -> str | None:
    """The subsystem row that owns ``path``, if any.

    A row's root is the directory holding its files, or — for a subsystem that
    is a single module file (``logging.rs``) — that exact file.  A file in a
    subdirectory of a row's root belongs to that row too, so a nested module
    cannot escape the isolation rule by adding a directory level.  Both shapes
    are matched, so the table needs no second lookup path.
    """
    normalized = os.path.normpath(path)
    for name, root in roots.items():
        root = os.path.normpath(root)
        if normalized == root or normalized.startswith(root + os.sep):
            return name
    return None


# ---------------------------------------------------------------------------
# Universal rules (R-9): they apply to every audited root.
# ---------------------------------------------------------------------------


def _line_spans(text: str) -> list[tuple[int, int]]:
    """``(start, end)`` offsets of each line; ``end`` excludes the newline."""
    spans: list[tuple[int, int]] = []
    start = 0
    for index, char in enumerate(text):
        if char == "\n":
            spans.append((start, index))
            start = index + 1
    spans.append((start, len(text)))
    return spans


def _newline_is_live(stripped: bytearray, text: str, end: int) -> bool:
    """Whether the line ending at ``end`` survives test-code stripping.

    ``strip_test_code`` zeroes every byte of a ``#[cfg(test)]`` span, newline
    included, while a production comment keeps a live newline (its ``//`` text
    is masked by ``mask_source``, but the newline itself is code).  The final
    line of a file has no newline; fall back to its last character.
    """
    if end < len(text):
        return bool(stripped[end])
    return end > 0 and bool(stripped[end - 1])


def _documented_above(text: str, stripped: bytearray, line: int) -> bool:
    """Whether the contiguous ``//`` run directly above ``line`` says SAFETY:.

    ``line`` is the 1-based line of an ``unsafe`` token.  Every line of the run
    must be live production text: a ``// SAFETY:`` inside a ``#[cfg(test)]``
    module must not launder a production site that follows it.
    """
    # `split("\n")` and `_line_spans` agree with `_line_of`, which counts "\n".
    lines = text.split("\n")
    spans = _line_spans(text)
    documented = False
    cursor = line - 1
    while cursor >= 1:
        raw_line = lines[cursor - 1]
        if not raw_line.lstrip().startswith("//"):
            break
        _start, end = spans[cursor - 1]
        if not _newline_is_live(stripped, text, end):
            return False
        if "SAFETY:" in raw_line:
            documented = True
        cursor -= 1
    return documented


def audit_universal_source(
    text: str,
    path: str,
    module: tuple[str, ...],
    subsystem: str | None = None,
    composition_root: bool = False,
) -> tuple[list[Violation], int]:
    """Apply every universal rule to one file.

    ``module`` is the file's crate-relative module path (see
    [`_module_segments`]): its length bounds how far a ``super::`` chain may
    climb before it leaves the audited root, and it resolves a chain that lands
    *on* the root to the crate-root module it names.  ``subsystem`` names the
    [`SUBSYSTEM_PURITY`] row the file belongs to (a directory name such as
    ``"ota"``); such a file also gets that row's purity rules and, for the leaf
    rows, ``logging-macro``.  ``composition_root`` marks ``app.rs``/``irq.rs``,
    which may not reference the PAC at all.

    The product-tree rules (``reserved-peripheral`` and ``hook-field``) are
    applied by [`audit_universal`], which resolves the tree's test-module bodies
    once; this per-file pass takes no product flag.

    Returns the violations and the number of production ``unsafe`` tokens, so
    the caller can total the budget across the tree.
    """
    collector = _Collector(path, text)

    # state-removed: raw text on purpose (see the module docstring).
    for match in _STATE_REF_RE.finditer(text):
        collector.add(match.start(), "state-removed", "crate::state")

    stripped = strip_test_code(text, mask_source(text))
    code = blank_copy(text, stripped)

    # `use crate as krate;` (and the group form `use crate::{self as krate}`)
    # renames the crate root, which defeats every `crate::` rule below.
    for index, head in iter_imports(code):
        if head == ("crate",) or head[:2] == ("crate", "self"):
            collector.add(index, "crate-alias", _statement_of(text, index))

    # `extern crate self as krate;` renames the crate root the same way but is
    # not a `use` statement.  Flag the declaration itself, used or not: the
    # alias is what allows `krate::app::...` to dodge the path rules.
    for match in _EXTERN_CRATE_SELF_RE.finditer(code):
        collector.add(
            match.start(),
            "crate-alias",
            f"extern crate self as {match.group('alias')}",
        )

    # `super::` climbs the module tree.  The gate works on file paths, so a
    # chain deeper than the file's own module path must cross the audited root
    # and land above it — exactly the inversion this gate exists to stop.
    for match in _SUPER_CHAIN_RE.finditer(code):
        climbs = _super_chain_hops(code, match)
        if climbs > len(module):
            collector.add(
                match.start(),
                "super-escape",
                f"super::{climbs - len(module)} past the audited root "
                f"(chain of {climbs}, depth {len(module)})",
            )

    # `static`/`mut`/name may each start on a new line, and the reported text
    # stays one line: the source snippet is normalised, never embedded verbatim.
    for match in _STATIC_MUT_RE.finditer(code):
        collector.add(
            match.start(), "static-mut", " ".join(match.group(0).split())
        )

    # `undocumented-unsafe` reads `code`: a host-only `unsafe` is still real
    # Rust in this tree and still needs its `// SAFETY:` comment.
    for match in _UNSAFE_RE.finditer(code):
        line = _line_of(text, match.start())
        if not _documented_above(text, stripped, line):
            collector.add(
                match.start(),
                "undocumented-unsafe",
                "no `// SAFETY:` comment directly above",
            )

    # The budget alone ignores host-only code: it cannot reach the firmware.
    target_code = blank_copy(text, strip_host_only_code(text, stripped))
    unsafe_total = len(_UNSAFE_RE.findall(target_code))

    # The composition root reaches hardware exclusively through the HAL: any
    # PAC reference here (expression, path or import) is a layering inversion.
    if composition_root:
        for match in _PAC_REF_RE.finditer(code):
            collector.add(match.start(), "app-pac", "tlsr8266_pac")

    if subsystem is not None:
        collector.found.extend(
            audit_subsystem_purity_source(text, path, subsystem, module, code)
        )
        if subsystem in LOGGING_MACRO_FORBIDDEN_SUBSYSTEMS:
            for match in _LOGGING_RE.finditer(code):
                collector.add(
                    match.start(), "logging-macro", match.group(0).replace(" ", "")
                )

    collector.found.sort(key=lambda item: (item.line, item.rule, item.violation))
    return collector.found, unsafe_total


def _module_segments(path: str, root: str) -> tuple[str, ...]:
    """Crate-relative module path of ``path`` within the audited root.

    This is the one place that maps a file to the ``mod`` items the compiler
    would build from it, and both ``super::`` rules read it:

    * ``lib.rs`` / ``main.rs`` -> ``()`` — the crate root itself.
    * ``<dir>/mod.rs`` -> ``(<dir>, ...)`` — the directory's module.
    * ``<dir>/<name>.rs`` -> ``(<dir>, ..., <name>)`` — a child of ``mod.rs``.

    So ``rust/src/light/mod.rs`` is ``("light",)``, ``rust/src/ota/fsm.rs`` is
    ``("ota", "fsm")``, ``rust/src/app.rs`` is ``("app",)`` and
    ``tlsr8266-radio/src/callbacks.rs`` is ``("callbacks",)``.  The length is
    how many ``super::`` hops still land on the crate root; one more leaves the
    audited tree.  Module depth, not directory depth, is what the compiler
    resolves: a non-``mod.rs`` file is one ``mod`` deeper than its ``mod.rs``
    sibling, which is why ``super::super`` from ``ota/fsm.rs`` is legal.
    """
    parts = os.path.relpath(path, root).split(os.sep)
    *directories, filename = parts
    if not directories and filename in _CRATE_ROOT_FILES:
        return ()
    stem = filename.removesuffix(".rs")
    if directories and stem == "mod":
        return tuple(directories)
    return (*directories, stem)


def _is_composition_root(path: str, root: str) -> bool:
    """Whether ``path`` is ``app.rs``/``irq.rs`` directly under ``root``."""
    if os.path.basename(path) not in COMPOSITION_ROOT_FILES:
        return False
    directory = os.path.normpath(os.path.abspath(os.path.dirname(path)))
    return directory == os.path.normpath(os.path.abspath(root))


def _crate_name(root: str) -> str:
    """The Cargo package that owns an audited source root.

    Used for the hermetic runs that name a root by path: ``rust/src`` belongs
    to ``tlsr8266_mesh`` and is the one root the directory name cannot answer,
    so it is special-cased; every other root is ``rust/crates/<package>/src``
    and takes the manifest directory's name.  The non-hermetic run derives the
    package name from ``cargo metadata`` and passes it in, so this fallback is
    only a convenience for ``--src-root``/``--crate-root`` fixtures.
    """
    normalized = os.path.normpath(os.path.abspath(root))
    if normalized == os.path.normpath(os.path.abspath(DEFAULT_SRC_ROOT)):
        return "tlsr8266_mesh"
    return os.path.basename(os.path.dirname(normalized))


def audit_universal(
    paths: list[str],
    root: str,
    *,
    crate_name: str | None = None,
    enforce_budget: bool = False,
    purity_roots: dict[str, str] | None = None,
) -> tuple[list[Violation], int]:
    """Audit every path; return violations and the tree-wide ``unsafe`` total.

    ``root`` is the audited tree root: it fixes each file's module depth and
    names the composition-root files, so a subset of paths (a subsystem, say)
    is still measured against the tree it lives in.

    ``crate_name`` selects the ceiling in [`MAX_PRODUCTION_UNSAFE_BY_CRATE`] and
    defaults to the package that owns ``root``; ``enforce_budget`` reports
    ``unsafe-budget`` only when the total *exceeds* that ceiling, so removing
    ``unsafe`` never fails the tool.  An unknown crate name with
    ``enforce_budget`` is a [`GateError`], unless the crate is declared in
    [`NON_SHIPPING_CRATES`]: a shipping root without a ceiling must not be
    silently unbudgeted, and a non-shipping one must not be charged to a
    shipping ceiling.  Explicit ``--src-root``/``--crate-root`` runs pass
    ``False``, which is what keeps hermetic fixtures from being charged at all.

    ``purity_roots`` maps a [`SUBSYSTEM_PURITY`] row name to the directory — or,
    for a single-file subsystem such as ``logging``, the exact file — that row
    covers; every file it owns also gets that subsystem's rules.  ``None``
    disables them, which is what the workspace crate trees want (they have no
    subsystems).

    Every file also gets its crate's [`CRATE_PURITY_TERMS`] rules and the
    shipping product roots get [`PRODUCT_PURITY_TERMS`].  A product tree (see
    [`is_product_tree`]) has ``reserved-peripheral`` and ``hook-field`` applied
    to every non-test module, and a [`HOOK_FIELD_GATED_CRATES`] member to every
    file likewise.  ``#[cfg(test)] mod name;`` bodies resolved by
    [`test_only_module_files`] are exempt from the crate purity, logging and
    product-tree rules, but never from the universal ones: only production code
    is what those rules are about, and a rejected site is still real Rust.
    """
    name = crate_name if crate_name is not None else _crate_name(root)
    ceiling = MAX_PRODUCTION_UNSAFE_BY_CRATE.get(name)
    if enforce_budget and ceiling is None and name not in NON_SHIPPING_CRATES:
        raise GateError(
            f"no `unsafe` ceiling for crate `{name}`: "
            "add it to MAX_PRODUCTION_UNSAFE_BY_CRATE"
        )
    # A non-shipping crate never reaches an image, so it is never charged to a
    # shipping ceiling; it is still audited by every universal and purity rule.
    ratcheted = enforce_budget and name not in NON_SHIPPING_CRATES

    violations: list[Violation] = []
    unsafe_total = 0
    roots = dict(purity_roots or {})
    # Resolving `#[cfg(test)] mod name;` bodies is what keeps a rejection test in
    # its own file exempt from the crate purity rules.  It is a per-tree read, so
    # it is done once for every audited root rather than only for the platform.
    test_modules = test_only_module_files(paths)
    # A product tree is detected from its own crate root, not from the presence
    # of a composition-root file: the fixture product has one too, and a future
    # product may lay its modules out differently.  The *shipping*-product audits
    # need one more condition: the fixture also owns a `product` module, so it
    # must not be judged with the lamp's purity terms.
    product_tree = is_product_tree(paths, root)
    shipping_product = product_tree and name not in NON_SHIPPING_CRATES
    for path in paths:
        with open(path, "r", encoding="utf-8") as handle:
            text = handle.read()
        module = _module_segments(path, root)
        found, count = audit_universal_source(
            text,
            _display_path(path),
            module,
            subsystem=_subsystem_of(path, roots),
            composition_root=_is_composition_root(path, root),
        )
        violations.extend(found)
        in_test_module = os.path.normpath(path) in test_modules
        if not in_test_module:
            violations.extend(
                audit_crate_purity_source(text, _display_path(path), name)
            )
            if name in PROTOCOL_ALIAS_GATED_CRATES:
                violations.extend(
                    audit_protocol_alias_source(text, _display_path(path))
                )
            if name in PLATFORM_AUDIT_CRATES and (
                module and module[0] in PLATFORM_LOGGING_MACRO_FORBIDDEN_MODULES
            ):
                violations.extend(
                    audit_logging_macro_source(text, _display_path(path))
                )
        if shipping_product and module and module[0] in PRODUCT_AUDIT_ROOTS:
            for rule, terms in PRODUCT_PURITY_TERMS:
                violations.extend(
                    audit_purity_terms_source(text, _display_path(path), rule, terms)
                )
        # A gated crate is gated whole; a product tree is gated over its
        # non-test modules.  The two sets are disjoint today, and the single
        # predicate keeps a future crate in both from being reported twice.
        if name in HOOK_FIELD_GATED_CRATES or (product_tree and not in_test_module):
            violations.extend(audit_hook_field_source(text, _display_path(path)))
        if product_tree and not in_test_module:
            # The owner label is the file's top-level module (`light`, `app`,
            # ...), or the crate itself for the crate root and any non-module
            # file, so every product file is claimed by a named layer.
            owner = module[0] if module else name
            violations.extend(
                audit_reserved_peripheral_source(text, _display_path(path), owner)
            )
        unsafe_total += count

    if ratcheted and ceiling is not None and unsafe_total > ceiling:
        violations.append(
            Violation(
                _display_path(root),
                0,
                "unsafe-budget",
                f"{unsafe_total} production unsafe tokens exceeds ceiling "
                f"{ceiling} for {name} (remove unsafe, or justify and ratchet "
                "the map deliberately)",
            )
        )

    violations.sort(key=lambda item: (item.line, item.rule, item.violation))
    return violations, unsafe_total


def _display_path(path: str) -> str:
    try:
        relative = os.path.relpath(path, REPO_ROOT)
    except ValueError:  # different drive on Windows
        return path
    return path if relative.startswith(os.pardir) else relative


def audit_purity_terms_source(
    text: str, path: str, rule: str, terms: tuple[re.Pattern, ...]
) -> list[Violation]:
    """Reject one term table from a file's production code.

    ``rule`` names the audited domain (``platform-purity``,
    ``radio-legacy-purity``, ``platform-legacy-split``, ...), so the violation
    says which side of the product boundary was crossed rather than only which
    word was found.  Runs on [`production_code`]: comments and string literals
    are masked by the lexer, so prose and fixtures may name a term, and
    ``#[cfg(test)]`` code is stripped, so a rejection test may name what it
    rejects.  ``(line, term)`` de-duplicates a term that two patterns in the
    same table both match.
    """
    code = production_code(text)
    found: list[Violation] = []
    reported: set[tuple[int, str]] = set()
    for pattern in terms:
        for match in pattern.finditer(code):
            line = code.count("\n", 0, match.start()) + 1
            term = match.group(0)
            key = (line, term)
            if key in reported:
                continue
            reported.add(key)
            found.append(
                Violation(path, line, rule, f"forbidden source term `{term}`")
            )
    return found


def audit_crate_purity_source(text: str, path: str, crate_name: str) -> list[Violation]:
    """Apply every [`CRATE_PURITY_TERMS`] row for one crate to one file.

    A crate without a row gets no term audit; its universal rules still apply.
    The caller decides whether the file is exempt as a resolved
    ``#[cfg(test)] mod name;`` body — this function audits what it is given.
    """
    found: list[Violation] = []
    for rule, terms in CRATE_PURITY_TERMS.get(crate_name, ()):
        found.extend(audit_purity_terms_source(text, path, rule, terms))
    found.sort(key=lambda item: (item.line, item.rule, item.violation))
    return found


def audit_protocol_alias_source(text: str, path: str) -> list[Violation]:
    """Reject a renaming import of ``mesh_protocol`` in one file.

    The crate's purity terms match the *spelled* path, so a crate alias is the
    one way left to reach the same module: ``use mesh_protocol as mp;`` then
    ``mp::legacy::light::LGT_CMD_SET_LIGHT`` compiles to the banned path while
    the source shows nothing a term matches.  Only the renaming form is
    banned; ``use mesh_protocol::packet_types::Packet;`` stays legal.  The
    caller selects the crates ([`PROTOCOL_ALIAS_GATED_CRATES`]) and decides
    whether the file is an exempt test-module body.
    """
    code = production_code(text)
    found: list[Violation] = []
    for match in _PROTOCOL_CRATE_ALIAS_RE.finditer(code):
        found.append(
            Violation(
                path,
                code.count("\n", 0, match.start()) + 1,
                "protocol-alias",
                f"renaming import of mesh_protocol as {match.group('alias')}",
            )
        )
    return found


def _enclosing_parameter_list(code: str, index: int) -> bool:
    """Whether ``index`` sits inside a function definition's parameter list.

    The brackets enclosing ``index`` are walked outward:

    * a ``(`` is skipped **only** when it cannot be a parameter list; when it is
      one (``fn boot(...``), the ``fn(...)`` inside it is a function *parameter*
      and is legal.  Skipping the others is what lets
      ``handler: Option<fn(u8)>`` — a parameter whose pointer type is nested in
      a generic argument — stay legal;
    * a ``{`` or ``[`` ends the walk with ``False``: a function body, a struct
      body, an array/slice type and a ``where`` clause are all outside any
      parameter list, so a ``fn(...)`` type there is a stored hook.
    """
    depth = 0
    cursor = index - 1
    while cursor >= 0:
        char = code[cursor]
        if char in ")]}":
            depth += 1
        elif char in "([{":
            if depth:
                depth -= 1
            elif char == "(":
                if _paren_opens_parameter_list(code, cursor):
                    return True
            else:
                return False
        cursor -= 1
    return False


def _paren_opens_parameter_list(code: str, index: int) -> bool:
    """Whether the ``(`` at ``index`` opens a ``fn name(...)`` parameter list."""
    cursor = index - 1
    while cursor >= 0 and code[cursor].isspace():
        cursor -= 1
    end = cursor + 1
    while cursor >= 0 and _is_ident_continue(code[cursor]):
        cursor -= 1
    name = code[cursor + 1 : end]
    if not name or not _is_ident_start(name[0]):
        return False
    while cursor >= 0 and code[cursor].isspace():
        cursor -= 1
    end = cursor + 1
    while cursor >= 0 and _is_ident_continue(code[cursor]):
        cursor -= 1
    return code[cursor + 1 : end] == "fn"


def audit_hook_field_source(text: str, path: str) -> list[Violation]:
    """Reject a project-owned ``fn(...)`` hook type outside a parameter list.

    ``fn(...)`` is a function *pointer*: dynamic dispatch to something the
    platform does not own, which is exactly the ``set_status_update_hook`` seam
    F-14 (#125) deleted.  A function definition's own parameter — ``runtime::
    boot``'s ``fn(&Spawner)`` — is a one-shot entry point handed in by the
    product, not a stored callback, and ``impl Fn``/``FnOnce``/``FnMut`` bounds
    are statically dispatched; neither is a violation.  Everything else (a
    struct field, a static, an associated const, a type alias, a local binding,
    a ``-> fn(...)`` return) is.
    """
    code = production_code(text)
    found: list[Violation] = []
    for match in _FN_TYPE_RE.finditer(code):
        if _enclosing_parameter_list(code, match.start()):
            continue
        found.append(
            Violation(
                path,
                code.count("\n", 0, match.start()) + 1,
                "hook-field",
                "`fn(...)` function-pointer type outside a function parameter "
                "list: a stored hook is a project-owned seam",
            )
        )
    return found


# --- non-shipping build surface -------------------------------------------
# The Makefile subset this repository uses: single-line `NAME = value` /
# `NAME ?= value` / `NAME := value` assignments, `target: prerequisites` lines
# and tab-indented recipe lines.  Nothing here evaluates make: it reads the
# spelled graph, expands only `$(NAME)`-style variables, and reports what the
# default/`check` surface reaches.  A variable defined *after* its first use
# would not expand — the repository's Makefile defines every product variable
# before the targets that use it, and a miss fails open (it can only miss a
# violation, never invent one).
_MAKE_ASSIGNMENT_RE = re.compile(
    r"^([A-Za-z_][A-Za-z0-9_]*)\s*(?:\?|:|)?=\s*(.*)$"
)
_MAKE_TARGET_RE = re.compile(r"^([^\s:#=][^:=]*)\s*:(?!=)\s*(.*)$")
_MAKE_VARIABLE_RE = re.compile(r"\$[({]([A-Za-z_][A-Za-z0-9_]*)[)}]")
_MAKE_WORD_RE = re.compile(r"\S+")


def _parse_makefile(text: str) -> tuple[dict[str, str], dict[str, tuple[str, str]]]:
    """``(variables, targets)`` for one Makefile.

    ``variables`` maps a name to its unexpanded value; ``targets`` maps a
    target's spelled name to ``(prerequisite text, recipe text)``.  Recipe lines
    are joined with newlines so the surface scan reads them as one string.
    """
    variables: dict[str, str] = {}
    targets: dict[str, tuple[str, list[str]]] = {}
    current: str | None = None
    for line in text.splitlines():
        if line.startswith("\t"):
            if current is not None:
                targets[current][1].append(line[1:])
            continue
        stripped = line.strip()
        if not stripped or stripped.startswith("#"):
            continue
        assignment = _MAKE_ASSIGNMENT_RE.match(stripped)
        if assignment is not None:
            variables[assignment.group(1)] = assignment.group(2).strip()
            current = None
            continue
        target = _MAKE_TARGET_RE.match(stripped)
        if target is not None:
            current = target.group(1).strip()
            targets[current] = (target.group(2).strip(), [])
            continue
        current = None
    return variables, {
        name: (prereqs, "\n".join(recipe))
        for name, (prereqs, recipe) in targets.items()
    }


def _expand_make_variables(text: str, variables: dict[str, str], depth: int = 0) -> str:
    """Expand ``$(NAME)`` / ``${NAME}`` from ``variables`` (bounded recursion).

    An undefined name stays spelled.  The depth cap makes a self-referential or
    mutually recursive assignment terminate instead of hanging the gate.
    """
    if depth >= 8:
        return text

    def replace(match: re.Match) -> str:
        value = variables.get(match.group(1))
        if value is None:
            return match.group(0)
        return _expand_make_variables(value, variables, depth + 1)

    return _MAKE_VARIABLE_RE.sub(replace, text)


def _makefile_default_surface(
    variables: dict[str, str], targets: dict[str, tuple[str, str]]
) -> str:
    """Expanded name/prerequisite/recipe text of the default/``check`` closure.

    Seeds are [`MAKEFILE_DEFAULT_TARGETS`]; a prerequisite that names another
    target is followed, so ``check: fixture`` reaches the fixture's recipe (and
    the variable contract it builds) instead of stopping at the target name.
    """
    chunks: list[str] = []
    seen: set[str] = set()
    pending = list(MAKEFILE_DEFAULT_TARGETS)
    while pending:
        name = pending.pop()
        if name in seen:
            continue
        seen.add(name)
        chunks.append(name)
        entry = targets.get(name)
        if entry is None:
            continue
        prereqs, recipe = entry
        chunks.append(prereqs)
        chunks.append(recipe)
        pending.extend(_MAKE_WORD_RE.findall(prereqs))
    return _expand_make_variables("\n".join(chunks), variables)


def _upload_artifact_steps(text: str) -> list[tuple[int, str]]:
    """``(first line number, body)`` of every ``upload-artifact`` workflow step.

    A step is a ``- `` list item; the step ends at the next ``- `` item at the
    same or a lower indentation, so a nested list inside a step does not split
    it.  Only the step body is returned — a build step may legitimately name the
    fixture, and only the upload surface is forbidden from it.
    """
    steps: list[tuple[int, list[str]]] = []
    current: tuple[int, list[str]] | None = None
    for number, line in enumerate(text.splitlines(), start=1):
        stripped = line.strip()
        indent = len(line) - len(line.lstrip())
        if stripped.startswith("- "):
            if current is None or indent <= current[0]:
                if current is not None:
                    steps.append(current)
                current = (indent, [line])
                continue
        if current is not None:
            current[1].append(line)
    if current is not None:
        steps.append(current)
    return [
        (number, "\n".join(body))
        for number, body in steps
        if any("upload-artifact" in line for line in body)
    ]


def _read_gate_input(path: str) -> str:
    """Read a file a non-shipping rule needs; a missing one is exit 2."""
    try:
        with open(path, "r", encoding="utf-8") as handle:
            return handle.read()
    except OSError as exc:
        raise GateError(f"cannot read {path}: {exc}") from exc


def audit_non_shipping_fixture(repo_root: str) -> list[Violation]:
    """Reject a non-shipping product on the build or upload surface.

    Every [`NON_SHIPPING_CRATES`] entry is checked twice:

    * ``Makefile`` — the default goal, ``all``, ``check``, ``stack-check`` and
      ``image-size-check`` (and everything they reach) may not name the package
      or its image stem, and the ``TARGET``/``PACKAGE`` defaults may not select
      it.  A build target of its own is fine: only the default surface is
      forbidden;
    * the CI workflow — an ``actions/upload-artifact`` step may not name the
      image stem, so a fixture image can never become a downloadable artifact.

    The violations are rule-level (``line = 0``) for the Makefile, because a
    build-surface property belongs to no source line; the CI ones carry the line
    of the offending key.  A file that cannot be read is a [`GateError`]: a rule
    that cannot see its input must not report OK.
    """
    if not NON_SHIPPING_CRATES:
        return []
    makefile = _read_gate_input(os.path.join(repo_root, "Makefile"))
    workflow = _read_gate_input(os.path.join(repo_root, CI_WORKFLOW_LABEL))
    variables, targets = _parse_makefile(makefile)
    surface = _makefile_default_surface(variables, targets)

    found: list[Violation] = []
    for package, stem in sorted(NON_SHIPPING_CRATES.items()):
        for name in ("TARGET", "PACKAGE"):
            value = _expand_make_variables(variables.get(name, ""), variables)
            for token in (package, stem):
                if token in value:
                    found.append(
                        Violation(
                            "Makefile",
                            0,
                            "fixture-non-shipping",
                            f"the default `{name}` selects the non-shipping "
                            f"`{token}` (`{value}`)",
                        )
                    )
        for token in (package, stem):
            if token in surface:
                found.append(
                    Violation(
                        "Makefile",
                        0,
                        "fixture-non-shipping",
                        f"the default/`check` surface reaches the "
                        f"non-shipping `{token}`",
                    )
                )
        for number, body in _upload_artifact_steps(workflow):
            for offset, line in enumerate(body.splitlines()):
                if stem in line:
                    found.append(
                        Violation(
                            CI_WORKFLOW_LABEL,
                            number + offset,
                            "fixture-non-shipping",
                            f"a CI artifact upload names the non-shipping "
                            f"image stem `{stem}`",
                        )
                    )
    found.sort(key=lambda item: (item.path, item.line, item.rule, item.violation))
    return found


def audit_logging_macro_source(text: str, path: str) -> list[Violation]:
    """Reject `uprintln!`/`uprint!` in a module that may not log.

    The firmware rows select the same rule by subsystem name; the platform's
    stack-gate-sensitive modules are selected by path (see
    [`PLATFORM_LOGGING_MACRO_FORBIDDEN_MODULES`]). Test code is exempt, exactly
    as it is for every other rule that reads [`production_code`].
    """
    collector = _Collector(path, text)
    for match in _LOGGING_RE.finditer(production_code(text)):
        collector.add(match.start(), "logging-macro", match.group(0).replace(" ", ""))
    return collector.found


def rust_files(root: str) -> list[str]:
    paths: list[str] = []
    for directory, _subdirs, filenames in os.walk(root):
        for filename in filenames:
            if filename.endswith(".rs"):
                paths.append(os.path.join(directory, filename))
    return sorted(paths)


def _build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description=(
            "Audit the Cargo workspace DAG, the non-shipping crate "
            "classification, the firmware subsystem isolation and the per-crate "
            "`unsafe` ratchet over rust/src/ plus every workspace member's "
            "source root, derived from `cargo metadata`."
        )
    )
    parser.add_argument(
        "--src-root",
        default=None,
        help=(
            "firmware source root for the universal pass "
            f"(default: {os.path.relpath(DEFAULT_SRC_ROOT, REPO_ROOT)}); naming "
            "it explicitly skips the Cargo DAG pass, the non-shipping "
            "classification and the `unsafe` ratchet"
        ),
    )
    parser.add_argument(
        "--crate-root",
        action="append",
        default=None,
        help=(
            "workspace crate source root for the universal pass; repeatable "
            "(default: every workspace member's source root, derived from "
            "`cargo metadata`; explicit values audit only those paths and skip "
            "the Cargo DAG pass, the `unsafe` ratchet and — unless `--src-root` "
            "is also given — the firmware subsystem pass)"
        ),
    )
    return parser


def _resolve(value: str, flag: str) -> str | None:
    root = os.path.abspath(os.path.expanduser(value))
    if not os.path.isdir(root):
        print(f"error: {flag} {root} is not a directory", file=sys.stderr)
        return None
    return root


def main(argv: list[str] | None = None) -> int:
    args = _build_parser().parse_args(argv)
    src_root_given = args.src_root is not None
    crate_roots_given = args.crate_root is not None
    # An explicit source root marks a hermetic fixture: its tree has no
    # `Cargo.toml`, and its `unsafe` count must not be charged to a shipping
    # ceiling.  Only the no-argument (CI) form runs the full gate.
    hermetic = src_root_given or crate_roots_given
    # An explicit `--crate-root` names exactly the trees to audit: the derived
    # list is a convenience for the no-argument run, never an implicit extra
    # root, and the firmware pass then runs only when `--src-root` asks for it.
    run_src = src_root_given or not crate_roots_given

    # The audited roots are derived from `cargo metadata`, loaded once for every
    # run that includes the workspace (the no-argument form, and a hermetic
    # `--src-root` run that keeps auditing the workspace crates around it).  A
    # hermetic `--crate-root` run names exactly its trees and needs no metadata.
    metadata: dict | None = None
    derived_roots: list[tuple[str, str]] = []
    if not crate_roots_given:
        try:
            metadata = load_cargo_metadata(REPO_ROOT)
            derived_roots = workspace_crate_roots(metadata)
        except GateError as exc:
            print(f"error: {exc}", file=sys.stderr)
            return 2

    dag_violations: list[Violation] = []
    fixture_violations: list[Violation] = []
    if not hermetic:
        try:
            # A product tree is a leaf: no other member may depend on it.  The
            # set is read from the trees, not from a hand-maintained table.
            product_crates = frozenset(
                name
                for name, src_dir in derived_roots
                if is_product_tree(rust_files(src_dir), src_dir)
            )
            dag_violations = audit_cargo_dag(
                metadata, product_crates=product_crates
            )
            fixture_violations = audit_non_shipping_fixture(REPO_ROOT)
        except (OSError, UnicodeDecodeError, GateError) as exc:
            print(f"error: {exc}", file=sys.stderr)
            return 2

    src_root = ""
    src_paths: list[str] = []
    if run_src:
        resolved_src = _resolve(
            args.src_root if src_root_given else DEFAULT_SRC_ROOT,
            "--src-root",
        )
        if resolved_src is None:
            return 2
        src_root = resolved_src
        src_paths = rust_files(src_root)
        if not src_paths:
            print(f"error: no .rs files under {src_root}", file=sys.stderr)
            return 2

    # `(crate name, source root, .rs files)` per audited workspace crate.  The
    # tree the firmware pass covers is not audited twice: `rust/src` is one of
    # the derived roots, and its package name comes from the metadata.
    crate_audits: list[tuple[str, str, list[str]]] = []
    crate_entries: list[tuple[str | None, str]] = (
        [(None, value) for value in args.crate_root]
        if crate_roots_given
        else [(name, src_dir) for name, src_dir in derived_roots]
    )
    for package, value in crate_entries:
        resolved_crate = _resolve(value, "--crate-root")
        if resolved_crate is None:
            return 2
        if (
            run_src
            and os.path.normpath(resolved_crate)
            == os.path.normpath(src_root)
        ):
            continue
        crate_paths = rust_files(resolved_crate)
        if not crate_paths:
            print(f"error: no .rs files under {resolved_crate}", file=sys.stderr)
            return 2
        crate_audits.append(
            (
                package if package is not None else _crate_name(resolved_crate),
                resolved_crate,
                crate_paths,
            )
        )

    src_violations: list[Violation] = []
    crate_violations: list[Violation] = []
    # `(label, display root, file count, violations)` per crate, so each root
    # reports itself instead of being folded into one anonymous total.
    crate_results: list[tuple[str, str, int, list[Violation]]] = []
    if hermetic:
        # A named root skips both the DAG pass and the ratchet; a `--crate-root`
        # without `--src-root` skips the firmware pass as well.  Name exactly
        # what was skipped: a copy-pasted invocation must not look like the full
        # gate.
        skipped = ["cargo DAG", "unsafe ratchet"]
        if not run_src:
            skipped.append("rust/src subsystem pass")
        print(f"hermetic mode: {', '.join(skipped[:-1])} and {skipped[-1]} skipped")
    try:
        if run_src:
            src_violations, _unsafe_total = audit_universal(
                src_paths,
                src_root,
                enforce_budget=not hermetic,
                purity_roots=subsystem_roots(src_root),
            )
        for label, crate_root, crate_paths in crate_audits:
            found, _crate_unsafe_total = audit_universal(
                crate_paths,
                crate_root,
                crate_name=label,
                enforce_budget=not hermetic,
            )
            crate_violations.extend(found)
            crate_results.append(
                (label, _display_path(crate_root), len(crate_paths), found)
            )
    except (OSError, UnicodeDecodeError, GateError) as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 2

    if (
        not dag_violations
        and not fixture_violations
        and not src_violations
        and not crate_violations
    ):
        if not hermetic:
            print(
                f"cargo dag OK: {len(CARGO_DAG)} workspace crates checked, "
                "0 violations"
            )
            print(
                f"non-shipping fixtures OK: {len(NON_SHIPPING_CRATES)} crate(s) "
                "kept off the default and CI-upload surfaces, 0 violations"
            )
        if run_src:
            print(
                f"rust src audit OK: {len(src_paths)} files scanned under "
                f"{_display_path(src_root)}, 0 violations"
            )
        for label, display, count, _found in crate_results:
            print(
                f"{label} audit OK: {count} files scanned under "
                f"{display}, 0 violations"
            )
        return 0

    for violation in sorted(
        dag_violations + fixture_violations + src_violations + crate_violations,
        key=lambda item: (item.path, item.line, item.rule, item.violation),
    ):
        print(violation.render())
    if dag_violations:
        print(
            f"cargo dag FAILED: {len(dag_violations)} violation(s) in "
            f"{len(CARGO_DAG)} workspace crates",
            file=sys.stderr,
        )
    if fixture_violations:
        print(
            f"non-shipping fixtures FAILED: {len(fixture_violations)} "
            "violation(s) on the build/upload surface",
            file=sys.stderr,
        )
    if src_violations:
        print(
            f"rust src audit FAILED: {len(src_violations)} violation(s) "
            f"in {len(src_paths)} files",
            file=sys.stderr,
        )
    for label, _display, count, found in crate_results:
        if found:
            print(
                f"{label} audit FAILED: {len(found)} violation(s) "
                f"in {count} files",
                file=sys.stderr,
            )
    return 1


if __name__ == "__main__":
    sys.exit(main())
