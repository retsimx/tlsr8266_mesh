#!/usr/bin/env python3
"""Static stack-depth analyzer for the TLSR8266 (TC32) firmware ELF.

Walks the disassembly produced by ``llvm-objdump -d``, derives each function's
stack frame from its prologue (``push {..}`` + ``sub sp, #N``), builds the
directed call graph from ``bl``/``b``, and reports the deepest root-to-leaf
stack path for the main stack and the IRQ stack separately. The legacy TC32
spellings (``tpush``, ``tpop``, ``tsub sp``, ``tadd sp``, ``tjl``, ``tj``,
``tjex``) are accepted too, so both disassemblers feed the same model.

This exists to evidence the RAM budget: the main stack grows down from the top
of RAM into the free region above ``_end_bss_`` (see ``sdk/boot.link`` and
``rust/src/startup.rs``), so the deepest reachable chain is the number the RAM
gate must fit. The IRQ stack (``irq_stk``, 1792 B) is separate.

Model and caveats (reported alongside the result):
  * Conservative frame model: a callee's whole frame is charged on top of the
    caller's whole frame, ignoring call-site sp offsets. This is an upper bound.
  * Tail calls (``b <sym>`` / ``tj <sym>`` to a known function) do not grow the
    stack; the callee replaces the caller's frame.
  * Interrupt nesting on the IRQ stack is not modelled (assumes non-nested);
    the ``__irq`` register-save preamble is added as a fixed constant.
  * Indirect dispatch (``fn`` pointers, ``bx rN`` / legacy ``tjex``) has no
    ``bl`` edge to walk, so the known dispatchers are declared explicitly in
    ``INDIRECT_EDGES`` (caller substring -> callee substrings, resolved against
    the linked symbols). That covers the three embassy-channel waker pads F-11
    (#122) inlined into the platform. The former light status hook
    (``light::notify_status_update`` -> ``platform::mesh::node::update_local_status``)
    was deleted by F-14 (#125): ``device_status_update`` now calls the platform
    publisher directly, so that call has a real ``bl`` edge and needs no row.
    The ``logging`` / ``uart`` seams C-8 (#70) introduced (``LogSinks``,
    ``UartTxOps`` and the UART command handler) were retired by F-12 (#123):
    the transport lives in ``tlsr8266-platform::uart`` and names its callers
    directly, so the table is now 3 legacy edges and carries no app-callback,
    mesh-relay, OTA or UART/log row.
    An indirect dispatch pushes a return address,
    so it is modelled as a *normal* call, never a tail call. Every entry must
    resolve to exactly one function; otherwise the gate fails rather than
    silently scoring the missing callee as 0 B (which is what ``longest_path``
    does with an unknown name).
  * The ``.ram_code`` boot-copy gate (``check_ram_reachability``) is separate
    from the stack model and fails closed: it is a reachability walk rooted at
    the boot OTA entry point, not a whole-image claim. A misspelled or inlined
    root, a root outside ``.ram_code``, a reachable callee in any non-``.ram_code``
    section (or in no known section when ELF sections were supplied), a
    reachable indirect branch, and a reachable ``.word`` literal-pool entry
    pointing into flash are all violations. Flash code must survive the copy
    loop erasing sector 0, so an unproven chain is a build failure, never a
    silent pass.

Usage:
    python3 sdk/stack_analysis.py [--elf _build/lightblemesh] [--top 15]

Strict GATT/project-indirect modeling is the direct-CLI default. Pass
``--legacy`` only to opt out to the compatibility 4-edge graph.

It also acts as a build gate: it derives the main/IRQ stack budgets from the
ELF's linker symbols and exits non-zero if either margin drops below
``--min-margin`` (default 400 B, >= the largest observed frame) or if a call
cycle is detected. Wire it into the build/CI with ``make stack-check``.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import re
import subprocess
import sys
from dataclasses import dataclass, field

# __irq saves r0-r3 + lr, then r12 and the saved status, before calling
# irq_handler on irq_stk. 5 + 1 + 1 registers * 4 bytes = 28 bytes. r4-r11 are
# callee-saved, so the AAPCS handler preserves them itself.
IRQ_PREAMBLE_BYTES = 28

HEADER_RE = re.compile(r"^([0-9a-fA-F]+) <(.*)>:\s*$")
# Accept both llvm-objdump's standard ARM Thumb spellings and the legacy TC32
# `t*` spellings. The optional address before `<symbol>` covers Thumb/TC32
# disassemblers that emit either `bl 0x1234 <sym>` or `bl <sym>`.
CALL_RE = re.compile(
    r"\b(?:tjl|bl|blx)\b\s+(?:(?:0x)?[0-9a-fA-F]+\s+)?<([^>]+)>"
)
TAIL_RE = re.compile(
    r"\b(?:tj|b)\b\s+(?:(?:0x)?[0-9a-fA-F]+\s+)?<([^>]+)>"
)
PUSH_RE = re.compile(r"\b(?:tpush|push)\s*\{([^}]*)\}")
POP_RE = re.compile(r"\b(?:tpop|pop)\s*\{([^}]*)\}")
_IMM = r"(0x[0-9a-fA-F]+|\d+)"
SUB_RE = re.compile(rf"\b(?:tsub(?:cs)?|sub)\s+sp,\s*#{_IMM}")
ADD_RE = re.compile(rf"\b(?:tadd(?:cs)?|add)\s+sp,\s*#{_IMM}")
# `bx lr`/`bx r14`/`bx pc` are returns or CPU special cases, not indirect
# dispatches. Thumb/TC32 `bx rN`, emitted `blx rN`/numeric targets, and legacy
# `tjex` are indirect unless a symbolic `bl/blx` target was parsed above.
INDIRECT_RE = re.compile(
    r"\btjex\b(?:\s+\S+)?"
    r"|\bbx\b\s+(?!lr\b|r14\b|pc\b)\S+"
    r"|\bblx\b\s+(?!lr\b|r14\b|pc\b)(?:r\d+\b|sp\b|ip\b|"
    r"(?:0x)?[0-9a-fA-F]+\b(?!\s+<))"
)
INSTRUCTION_ADDRESS_RE = re.compile(r"^\s*([0-9a-fA-F]+):")
# `llvm-objdump` prints a literal pool as raw `.word` lines inside (or right
# after) the function body: `     45c: 61 00 80 00  \t.word\t0x00800061`.
# The boot-copy gate needs those constants: a pool entry that lands in flash is
# a pointer the copy loop cannot follow once sector 0 is erased.
WORD_RE = re.compile(
    r"^\s*([0-9a-fA-F]+):\s+[0-9a-fA-F]{2}(?:\s+[0-9a-fA-F]{2})*\s+"
    r"\.word\s+(?:0x)?([0-9a-fA-F]+)\s*$"
)

# Dispatchers that reach the application through a function pointer, so the
# disassembly contains only a `bx rN` and no `bl` edge to the real callee.
# Keyed by a *caller* substring, valued by *callee* substrings; both are matched
# against source-qualified/demangled names produced by ``llvm-objdump --demangle``.
# Legacy TC32 disassembler spellings are accepted, but strict resolve logic uses
# stable source-qualified names and namespaced ABI exports rather than Rust-v0
# crate hashes. Substrings rather than full names
# because the crate disambiguator changes whenever the crate is rebuilt, but a
# stale/ambiguous entry is a hard gate failure (see ``apply_indirect_edges``)
# instead of a silently missing edge.
#
# C-8 (#70) added the ``logging`` / ``uart`` seams: ``LogSinks``, ``UartTxOps``
# plus the UART command handler. F-12 (#123) retired all four rows (and the
# seams themselves): the transport, bridge and panic sink now live in
# ``tlsr8266-platform::uart`` and ``logging`` names ``send_message`` directly,
# so no UART or log edge remains here.
#
# F-8 (#119) deleted the pairing seams: the radio asks the platform to service
# pairing through the static ``RadioCoexistence::service_pairing`` call
# (``on_mesh_pair_proc`` / ``mesh_pair_proc_hook`` are gone), and the re-pair code
# reports credential changes to the product as typed ``Product::on_event`` calls
# (``dispatch_mesh_light_event`` / ``publish_light_status`` are gone). All of
# those are direct monomorphised calls, so none needs a row here.
#
# F-7 (#118) deleted the OTA seam entirely: ``OtaHooks`` / ``OtaRadioOps`` are
# gone, OTA lives in ``tlsr8266-platform`` behind static ``<P>``/``<C>``
# monomorphisations, and the radio crate keeps no OTA policy, state or hooks.
#
# F-11 (#122) deleted the radio ``BleAppHooks`` / ``MeshEventHooks`` mesh seams
# (``emit_light_event``, ``on_light_data``, ``on_light_response``,
# ``on_uart_mesh_rx``, ``dispatch_uart_mesh_rx``): the platform router now owns
# mesh delivery and calls ``P::on_mesh`` / ``Product::on_event`` directly.
#
# F-14 (#125) deleted the last one: the light status hook. The lamp's
# ``device_status_update`` now calls
# ``platform::mesh::node::update_local_status`` directly, so the old
# ``notify_status_update`` dispatcher is gone and its row with it.
#
# F-11 also inlined the embassy channel/signal waker dispatch into three
# platform functions. Thumb-1 has no ``blx reg``, so the ARM asm printer emits a
# ``ThumbIndirectPads`` stub (``bl .LtmpN`` -> ``.LtmpN: bx rN``) after the
# function body; the pad's target is the waker vtable's ``wake`` slot
# (``ldr rN, [rM, #4]``), and the image links exactly one implementation,
# ``embassy_executor::raw::waker::wake``. Those three rows keep the pad's real
# callee charged instead of scoring it as 0 B.
#
# The table is 3 entries. A row for a symbol that no longer exists is a hard
# gate failure (``_resolve_one``), so leaving a stale row in would fail every
# build.
INDIRECT_EDGES: dict[str, tuple[str, ...]] = {
    "mesh::queues::submit_frame": ("waker::wake",),
    "mesh::queues::enqueue_mesh_tx": ("waker::wake",),
    "mesh::router::dispatch_local": ("waker::wake",),
}

# Narrow runtime allowlist used only by strict indirect classification.
# Treatment semantics:
#   leaf       - the runtime branch/target is stack-transparent or has no project frame;
#   normal_call - the indirect branch is a normal call and the function frame is charged;
#   isolated  - the runtime preamble owns an isolated/IRQ frame with a fixed treatment.
CORE_RUNTIME_ALLOWLIST: dict[str, str] = {
    "__pender": "leaf",
    "__irq": "isolated",
    "embassy_executor::": "normal_call",
    "embassy_sync::": "normal_call",
    "embassy_time::": "leaf",
    "embassy_time_queue_utils::": "leaf",
    "critical_section::": "normal_call",
    "tlsr8266_hal::runtime::executor::Executor": "normal_call",
    "tlsr8266_hal::runtime::executor::Executor::run": "normal_call",
    "tlsr8266_hal::runtime::executor::Executor::poll": "normal_call",
    "core::fmt::": "normal_call",
    "core::cell::": "normal_call",
    "core::panicking::": "normal_call",
    "compiler_builtins::": "leaf",
    "rust_begin_unwind": "normal_call",
    "rust_eh_personality": "normal_call",
    "__aeabi_": "leaf",
}
# Narrow project-indirect seams that are known live callers, but are not core or
# Embassy runtime callbacks. These use stable namespaced export names rather than
# Rust-v0 mangled hashes or crate disambiguators.
STRICT_PROJECT_INDIRECT_ALLOWLIST: dict[str, str] = {
    "tlsr8266_enqueue_mesh_rx": "normal_call",
    "tlsr8266_enqueue_mesh_tx": "normal_call",
    "tlsr8266_handle_system_interrupts": "normal_call",
}


@dataclass
class Func:
    addr: int
    frame: int = 0
    calls: list[tuple[str, bool]] = field(default_factory=list)  # (name, is_tail)
    size: int = 0
    indirect: bool = False  # contains an indirect branch (bx rN / blx/tjex)
    section: str = ""  # .ram_code, .text, .rodata, or another ELF section
    indirect_insts: list[tuple[int, str, str]] = field(default_factory=list)
    # (address, value) for every inline `.word` literal-pool entry in the body.
    literals: list[tuple[int, int]] = field(default_factory=list)

    @property
    def indirect_sites(self) -> list[tuple[int, str, str]]:
        """Backward-friendly name for sites (address, mnemonic, operand)."""
        return self.indirect_insts


def reg_count(spec: str) -> int:
    """Count registers in a tpush/tpop list, expanding ``r0-r7`` ranges."""
    total = 0
    for part in spec.split(","):
        part = part.strip().lower()
        if not part:
            continue
        m = re.fullmatch(r"r(\d+)-r(\d+)", part)
        if m:
            lo, hi = int(m.group(1)), int(m.group(2))
            total += abs(hi - lo) + 1
        elif re.fullmatch(r"r\d+|lr|pc", part):
            total += 1
        else:
            # Unknown token: assume one 32-bit slot to stay conservative.
            total += 1
    return total


def parse_functions(disasm: str) -> dict[str, Func]:
    funcs: dict[str, Func] = {}
    current: Func | None = None
    name: str | None = None
    sp_off = 0
    max_off = 0

    for line in disasm.splitlines():
        header = HEADER_RE.match(line)
        if header:
            if current is not None and name is not None:
                current.frame = max_off
                funcs[name] = current
            current = Func(addr=int(header.group(1), 16))
            name = header.group(2)
            sp_off = 0
            max_off = 0
            continue

        if current is None:
            continue

        push = PUSH_RE.search(line)
        if push:
            sp_off += reg_count(push.group(1)) * 4
            max_off = max(max_off, sp_off)

        sub = SUB_RE.search(line)
        if sub:
            sp_off += int(sub.group(1), 0)
            max_off = max(max_off, sp_off)

        pop = POP_RE.search(line)
        if pop:
            sp_off = max(0, sp_off - reg_count(pop.group(1)) * 4)

        add = ADD_RE.search(line)
        if add:
            sp_off = max(0, sp_off - int(add.group(1), 0))

        word = WORD_RE.match(line)
        if word:
            current.literals.append(
                (int(word.group(1), 16), int(word.group(2), 16))
            )

        call = CALL_RE.search(line)
        if call:
            current.calls.append((call.group(1), False))
            continue

        tail = TAIL_RE.search(line)
        if tail:
            current.calls.append((tail.group(1), True))
            continue

        indirect = INDIRECT_RE.search(line)
        if indirect:
            current.indirect = True
            addr_match = INSTRUCTION_ADDRESS_RE.match(line)
            inst_addr = int(addr_match.group(1), 16) if addr_match else current.addr

            mnemonic_match = re.search(r"\b(tjex|bx|blx)\b", line, re.IGNORECASE)
            mnemonic = mnemonic_match.group(1).lower() if mnemonic_match else "indirect"
            operand = ""
            if mnemonic_match:
                remainder = line[mnemonic_match.end():].strip()
                if remainder:
                    operand = remainder.split()[0].strip("(),")

            current.indirect_insts.append((inst_addr, mnemonic, operand))

    if current is not None and name is not None:
        current.frame = max_off
        funcs[name] = current

    return funcs


class IndirectEdgeError(Exception):
    """A configured indirect-edge entry did not resolve to one function."""


class StrictIndirectBranchError(Exception):
    """A strict-mode project indirect branch was unknown or ambiguous."""


class RamReachabilityError(Exception):
    """A .ram_code caller reaches .text/.rodata during its reachable graph."""


def _resolve_one(
    funcs: dict[str, Func],
    pattern: str,
    role: str,
    key: str,
    table_name: str = "INDIRECT_EDGES",
) -> str:
    """Resolve a substring to exactly one parsed function, or raise.

    Zero matches means the table is stale (the dispatcher was inlined, renamed
    or dropped) and more than one means the pattern is ambiguous. Both are hard
    errors: ``longest_path`` scores an unknown callee as 0 B, so a silently
    dropped edge would understate the stack depth this gate exists to bound.
    """
    matches = sorted(name for name in funcs if pattern in name)
    if len(matches) == 1:
        return matches[0]
    if not matches:
        raise IndirectEdgeError(
            f"{table_name}[{key!r}]: {role} {pattern!r} matches no parsed "
            f"function (of {len(funcs)}); the table is stale - was the "
            f"dispatcher inlined or renamed?"
        )
    candidates: list[str] = []
    for name in matches:
        func = funcs[name]
        if role == "caller" and func.indirect_insts:
            sites = ", ".join(
                f"0x{inst_addr:08x}" for inst_addr, _mnemonic, _operand in func.indirect_insts
            )
            candidates.append(f"{name}@{sites}")
        elif role == "caller" and func.indirect:
            candidates.append(f"{name}@0x{func.addr:08x}")
        else:
            candidates.append(name)
    raise IndirectEdgeError(
        f"{table_name}[{key!r}]: {role} {pattern!r} is ambiguous, it matches "
        f"{len(matches)} functions: {candidates}"
    )


def _resolve_indirect_table(
    funcs: dict[str, Func],
    table: dict[str, tuple[str, ...]],
    table_name: str = "INDIRECT_EDGES",
) -> list[tuple[str, str]]:
    """Resolve one indirect-edge table without mutating the call graph."""
    resolved: list[tuple[str, str]] = []
    for caller_pattern, callee_patterns in table.items():
        caller = _resolve_one(
            funcs,
            caller_pattern,
            "caller",
            caller_pattern,
            table_name=table_name,
        )
        for callee_pattern in callee_patterns:
            callee = _resolve_one(
                funcs,
                callee_pattern,
                "callee",
                caller_pattern,
                table_name=table_name,
            )
            resolved.append((caller, callee))
    return resolved


def _append_indirect_edges(
    funcs: dict[str, Func], resolved: list[tuple[str, str]]
) -> None:
    for caller, callee in resolved:
        funcs[caller].calls.append((callee, False))


def apply_indirect_edges(
    funcs: dict[str, Func], edges: dict[str, tuple[str, ...]] | None = None
) -> list[tuple[str, str]]:
    """Add ``INDIRECT_EDGES`` dispatch edges to ``Func.calls``.

    Must run after :func:`parse_functions` and before :func:`all_roots` /
    :func:`longest_path`, so roots, depth and cycle detection all see the same
    graph. Edges are appended as normal calls ``(callee, False)`` because an
    indirect dispatch pushes a return address; marking them tail would drop the
    dispatcher frame.

    Returns the resolved ``(caller, callee)`` pairs so the caller can report the
    symbols the table actually bound to. Raises :class:`IndirectEdgeError` if any
    entry does not resolve to exactly one function; nothing is mutated in that
    case.
    """
    table = INDIRECT_EDGES if edges is None else edges
    table_name = "INDIRECT_EDGES"
    resolved = _resolve_indirect_table(funcs, table, table_name)

    # Mutate only once every entry resolved, so a rejected table leaves the call
    # graph untouched and the failure is reported instead of half-applied.
    _append_indirect_edges(funcs, resolved)
    return resolved


def apply_strict_indirect_edges(
    funcs: dict[str, Func],
) -> tuple[list[tuple[str, str]], list[tuple[str, str]]]:
    """Resolve and append the 4 stable legacy indirect mappings.

    Project GATT callbacks are intentionally absent: monomorphized ATT dispatch
    must contain no GATT indirect branches, and strict classification fails
    closed on any unknown project indirect branch.
    """
    legacy_resolved = _resolve_indirect_table(
        funcs, INDIRECT_EDGES, "INDIRECT_EDGES"
    )
    _append_indirect_edges(funcs, legacy_resolved)
    return legacy_resolved, []


def runtime_allowlist_treatment(name: str) -> str | None:
    """Return narrow core/Embassy treatment, or None for project callbacks."""
    # With llvm-objdump --demangle, runtime symbols are source-qualified and
    # contain no Rust-v0 crate hash. Match only stable module/prefix families;
    # project callbacks remain outside this table and fail closed unless modelled.
    for pattern, treatment in CORE_RUNTIME_ALLOWLIST.items():
        if pattern in name:
            return treatment
    return None


def strict_project_indirect_treatment(name: str) -> str | None:
    """Return treatment for a narrow, source-reviewed project indirect seam."""
    for pattern, treatment in STRICT_PROJECT_INDIRECT_ALLOWLIST.items():
        if pattern in name:
            return treatment
    return None


def strict_indirect_treatment(name: str) -> str | None:
    """Combine narrow core/Embassy and reviewed project indirect treatments."""
    return runtime_allowlist_treatment(name) or strict_project_indirect_treatment(name)


def collect_strict_indirect_failures(
    funcs: dict[str, Func],
    resolved_legacy: list[tuple[str, str]] = (),
    resolved_gatt: list[tuple[str, str]] = (),
) -> tuple[list[str], list[str], list[str]]:
    """Return (failures, allowed-runtime names, classified caller names)."""
    classified = {
        caller for caller, _callee in list(resolved_legacy) + list(resolved_gatt)
    }
    classified.update(
        callee for _caller, callee in list(resolved_legacy) + list(resolved_gatt)
    )
    failures: list[str] = []
    allowed: list[str] = []

    for name, func in sorted(funcs.items(), key=lambda item: item[0]):
        if not func.indirect:
            continue
        if name in classified:
            continue

        treatment = strict_indirect_treatment(name)
        if treatment:
            allowed.append(name)
            continue

        sites = func.indirect_insts
        if not sites:
            sites = [(func.addr, "unknown", "")]
        for inst_addr, mnemonic, operand in sites:
            operand_text = f" {operand}" if operand else ""
            failures.append(
                f"strict unknown indirect project branch: full symbol {name!r}, "
                f"instruction 0x{inst_addr:08x} ({mnemonic}{operand_text}); "
                "it is neither a modeled legacy edge nor a narrow "
                "core/Embassy/runtime allowlist entry"
            )

    return failures, allowed, sorted(classified)


def validate_strict_indirect_branches(
    funcs: dict[str, Func],
    resolved_legacy: list[tuple[str, str]] = (),
    resolved_gatt: list[tuple[str, str]] = (),
) -> list[str]:
    """Fail closed on project indirect branches, returning allowed runtime names."""
    failures, allowed, _classified = collect_strict_indirect_failures(
        funcs, resolved_legacy, resolved_gatt
    )
    if failures:
        raise StrictIndirectBranchError("\n".join(f"FAIL: {error}" for error in failures))
    return allowed


def longest_path(
    funcs: dict[str, Func],
    root: str,
    exclude: tuple[str, ...] = (),
) -> tuple[int, list[str], list[str]]:
    """Return (max_bytes, deepest chain, cycle list) for a root.

    A tail callee replaces the caller's frame, so its depth is used directly;
    a normal callee is charged after the caller's frame. Functions whose name
    contains any ``exclude`` substring are treated as leaves (frame counted,
    callees ignored) so panic/unwind paths can be reported separately.
    """
    memo: dict[str, tuple[int, list[str]]] = {}
    in_progress: set[str] = set()
    cycles: list[str] = []

    def visit(name: str) -> tuple[int, list[str]]:
        if name in memo:
            return memo[name]
        if name in in_progress:
            cycles.append(name)
            return (0, [name])

        in_progress.add(name)
        node = funcs.get(name)
        if node is None:
            in_progress.discard(name)
            memo[name] = (0, [name])
            return memo[name]

        best = node.frame
        best_chain = [name]
        if not any(pat in name for pat in exclude):
            for callee, is_tail in node.calls:
                sub_bytes, sub_chain = visit(callee)
                candidate = sub_bytes if is_tail else node.frame + sub_bytes
                if candidate > best:
                    best = candidate
                    best_chain = [name] + sub_chain

        in_progress.discard(name)
        memo[name] = (best, best_chain)
        return memo[name]

    total, chain = visit(root)
    return total, chain, cycles


def _llvm_tool(name: str, env_key: str, *defaults: str) -> str:
    """Resolve an LLVM tool: explicit env var, then the repo builds in order, then PATH.

    ``../llvm/build-native/bin/`` is probed before ``../llvm/build/bin/`` (same
    order as ``build_firmware.py``): the ``build/`` tree on this host is a
    generic LLVM without the TC32 backend.
    """
    from os import environ
    from pathlib import Path
    from shutil import which

    explicit = environ.get(env_key)
    if explicit:
        return explicit
    for candidate in defaults:
        if Path(candidate).is_file():
            return candidate
    found = which(name)
    if found:
        return found
    return defaults[0]


def objdump(elf: str) -> str:
    tool = _llvm_tool(
        "llvm-objdump",
        "LLVM_OBJDUMP",
        "../llvm/build-native/bin/llvm-objdump",
        "../llvm/build/bin/llvm-objdump",
    )
    try:
        proc = subprocess.run(
            [tool, "-d", "--demangle", "--mattr=+tc32", elf],
            capture_output=True,
            text=True,
            check=False,
        )
    except OSError as exc:
        sys.exit(
            f"stack gate: cannot run {tool} ({exc}); "
            "set LLVM_OBJDUMP to the LLVM fork's llvm-objdump"
        )
    if proc.returncode != 0:
        sys.exit(f"objdump failed: {proc.stderr.strip() or proc.returncode}")
    # Fail closed: a disassembler without the TC32 feature warns on stderr and
    # then decodes the permuted bytes as gibberish, which would silently shrink
    # every measured frame. Refuse to report a margin we cannot trust.
    if proc.stderr.strip():
        first = proc.stderr.strip().splitlines()[0]
        sys.exit(
            f"stack gate: {tool} cannot decode TC32 ({first}); "
            "set LLVM_OBJDUMP to the LLVM fork's llvm-objdump"
        )
    if proc.stdout.count("\n") and proc.stdout.count("<") < 20:
        sys.exit(
            f"stack gate: {tool} produced an implausible disassembly; "
            "set LLVM_OBJDUMP to the LLVM fork's llvm-objdump"
        )
    return proc.stdout


def report(label: str, total: int, chain: list[str], funcs: dict[str, Func]) -> None:
    print(f"\n{label}: max {total} bytes")
    print(f"  deepest chain ({len(chain)} frames):")
    for depth, name in enumerate(chain):
        frame = funcs[name].frame if name in funcs else 0
        print(f"    {frame:4d} B  {name}")


def all_roots(funcs: dict[str, Func]) -> list[str]:
    """Functions never targeted by a direct/tail call.

    Embassy invokes each task's ``poll`` through a function pointer (``bx rN``),
    so those poll bodies have no direct caller and must be treated as roots of
    the main stack. Any genuinely dead function also lands here; since the
    linker garbage-collects unreferenced code, address-taken functions are the
    realistic set and taking their maximum is a valid upper bound.
    """
    targeted: set[str] = set()
    for f in funcs.values():
        for callee, _ in f.calls:
            if callee in funcs:
                targeted.add(callee)
    return [name for name in funcs if name not in targeted]


def executor_overhead(funcs: dict[str, Func]) -> int:
    """Frames of main_entrypoint -> Executor::run -> Executor::poll.

    These sit above every task poll body, which is reached indirectly. Chains
    rooted at ``main_entrypoint`` already include them; task roots do not.
    """
    total = 0
    for name, f in funcs.items():
        if (
            name == "main_entrypoint"
            or "Executor::run" in name
            or "Executor::poll" in name
        ):
            total += f.frame
    return total


def max_over_roots(
    funcs: dict[str, Func], exclude: tuple[str, ...] = ()
) -> tuple[int, list[str], str, list[str]]:
    overhead = executor_overhead(funcs)
    best = (0, [], "", [])
    cycles: list[str] = []
    for root in all_roots(funcs):
        depth, chain, cyc = longest_path(funcs, root, exclude)
        cycles += cyc
        # Indirectly-dispatched task poll bodies need the executor frames.
        if "TaskStorage" in root:
            depth += overhead
        if depth > best[0]:
            best = (depth, chain, root, cyc)
    return best[0], best[1], best[2], cycles


def read_symbols(elf: str) -> dict[str, int]:
    tool = _llvm_tool(
        "llvm-nm",
        "LLVM_NM",
        "../llvm/build-native/bin/llvm-nm",
        "../llvm/build/bin/llvm-nm",
    )
    try:
        proc = subprocess.run(
            [tool, "--demangle", elf], capture_output=True, text=True, check=False
        )
    except OSError as exc:
        sys.exit(
            f"stack gate: cannot run {tool} ({exc}); "
            "set LLVM_NM to the LLVM fork's llvm-nm"
        )
    syms: dict[str, int] = {}
    for line in proc.stdout.splitlines():
        parts = line.split()
        if len(parts) >= 3:
            try:
                syms[parts[2]] = int(parts[0], 16)
            except ValueError:
                pass
    return syms


def _parse_hex(value: str) -> int:
    return int(value.strip(), 16)


def parse_elf_sections(readelf_text: str) -> dict[str, tuple[int, int]]:
    """Parse ELF section names, VMA starts and byte sizes from readelf text.

    The format accepted here is enough for llvm-readelf/ GNU readelf ``-S --wide``
    output and for a small synthetic ``objdump -h``/section fixture.  It returns
    ``{section_name: (start_address, size)}`` so function addresses can be
    classified without adding a dependency.

    readelf rows are filtered to ``SHF_ALLOC`` sections: only those occupy the
    address space.  A non-allocatable section such as ``.symtab`` reports
    ``sh_addr = 0`` with a size that spans most of the file, so keeping it would
    make ``classify_function_sections`` label address ``0x1e0e`` as ``.symtab``
    instead of ``.text``.  The ``objdump -h`` and synthetic fixtures carry no
    flag column, so they are kept as written.
    """
    sections: dict[str, tuple[int, int]] = {}

    readelf_re = re.compile(
        r"^\s*\[\s*\d+\]\s+(\.[^\s]+)\s+\S+\s+"
        r"([0-9a-fA-F]+)\s+[0-9a-fA-F]+\s+([0-9a-fA-F]+)\s+"
        r"[0-9a-fA-F]+\s+(.*)$"
    )
    objdump_re = re.compile(
        r"^\s*\d+\s+(\.[^\s]+)\s+([0-9a-fA-F]+)\s+([0-9a-fA-F]+)"
    )
    simple_re = re.compile(
        r"^\s*(\.[A-Za-z0-9_.-]+)\s+(?:[^\s]+\s+)?"
        r"(?:0x)?([0-9a-fA-F]+)\s+(?:0x)?([0-9a-fA-F]+)\s*$"
    )

    for line in readelf_text.splitlines():
        match = readelf_re.match(line)
        if match:
            # `Flg Lk Inf Al` follows the entry size; a blank flags column means
            # the first trailing token is numeric (`Lk`), i.e. not allocatable.
            trailing = match.group(4).split()
            flags = trailing[0] if trailing else ""
            if "A" not in flags or not flags.isalpha():
                continue
            name = match.group(1)
            sections[name] = (_parse_hex(match.group(2)), _parse_hex(match.group(3)))
            continue

        match = objdump_re.match(line)
        if match:
            name = match.group(1)
            sections[name] = (_parse_hex(match.group(3)), _parse_hex(match.group(2)))
            continue

        match = simple_re.match(line)
        if match:
            name = match.group(1)
            sections[name] = (_parse_hex(match.group(2)), _parse_hex(match.group(3)))

    return sections


def read_elf_sections(elf: str) -> dict[str, tuple[int, int]]:
    """Read linked ELF section ranges, preferring llvm-readelf then llvm-objdump.

    CI sets only ``LLVM_OBJDUMP``/``LLVM_NM``, and ``_llvm_tool`` falls back to a
    repo-relative default that does not exist in a runner checkout, so a missing
    ``llvm-readelf`` must fall **through** to the objdump reader rather than
    giving up: the RAM-residency gate is fail-closed, and returning an empty map
    there would reject every boot root instead of classifying one. Both readers
    are TC32-capable LLVM tools.
    """
    tool = _llvm_tool(
        "llvm-readelf",
        "LLVM_READELF",
        "../llvm/build-native/bin/llvm-readelf",
        "../llvm/build/bin/llvm-readelf",
        "readelf",
    )
    proc = None
    try:
        proc = subprocess.run(
            [tool, "-S", "--wide", elf],
            capture_output=True,
            text=True,
            check=False,
        )
    except OSError:
        # No readelf (or the path does not exist): try the objdump reader below.
        proc = None
    if proc is not None and proc.returncode == 0:
        sections = parse_elf_sections(proc.stdout)
        if sections:
            return sections

    # llvm-objdump -h is a standard fallback and is sufficient for the sections
    # this gate needs.  It also keeps synthetic and host tests independent of
    # whether llvm-readelf happens to be on PATH.
    objdump_tool = _llvm_tool(
        "llvm-objdump",
        "LLVM_OBJDUMP",
        "../llvm/build-native/bin/llvm-objdump",
        "../llvm/build/bin/llvm-objdump",
    )
    try:
        proc = subprocess.run(
            [objdump_tool, "-h", elf],
            capture_output=True,
            text=True,
            check=False,
        )
    except OSError:
        return {}
    if proc.returncode != 0:
        return {}
    return parse_elf_sections(proc.stdout)


def _normalize_section_map(
    sections: dict[str, tuple[int, int] | dict[str, int] | int] | None,
) -> dict[str, tuple[int, int]]:
    """Normalize section fixtures and parsed ELF ranges to (address, size)."""
    normalized: dict[str, tuple[int, int]] = {}
    if not sections:
        return normalized
    for name, value in sections.items():
        section_name = name if name.startswith(".") else f".{name}"
        if isinstance(value, tuple) and len(value) == 2:
            normalized[section_name] = (int(value[0]), int(value[1]))
        elif isinstance(value, dict):
            address = value.get(
                "address", value.get("vma", value.get("addr", value.get("start", 0)))
            )
            size = value.get("size", 0)
            normalized[section_name] = (int(address), int(size))
        elif isinstance(value, int):
            normalized[section_name] = (0, int(value))
    return normalized


def classify_function_sections(
    funcs: dict[str, Func],
    sections: dict[str, tuple[int, int] | dict[str, int] | int] | None,
) -> None:
    """Assign every parsed function to the smallest ELF section containing it."""
    normalized = _normalize_section_map(sections)
    for func in funcs.values():
        matches: list[tuple[str, int, int]] = []
        for name, (start, size) in normalized.items():
            if size <= 0:
                continue
            if start <= func.addr < start + size:
                matches.append((name, start, size))
        if matches:
            func.section = min(matches, key=lambda item: item[2])[0]


BOOT_OTA_ROOT_PATTERN = "handle_ota_update"
RAM_REACHABILITY_ROOT_PATTERN = BOOT_OTA_ROOT_PATTERN


def _is_ram_section(name: str) -> bool:
    return name == ".ram_code" or name.startswith(".ram_code.")


def _is_flash_or_rodata_section(name: str) -> bool:
    return (
        name == ".text"
        or name.startswith(".text.")
        or name == ".rodata"
        or name.startswith(".rodata.")
        or name == ".init"
        or name.startswith(".init.")
    )


# Stable, self-describing pseudo-callee labels for the non-edge violations, so a
# caller never has to guess which half of the ``(caller, callee, section)``
# tuple carries the reason.
ROOT_VIOLATION = "<root>"
INDIRECT_VIOLATION = "<indirect>"
LITERAL_POOL_VIOLATION = "<literal-pool>"
UNKNOWN_SECTION = "<unknown>"

# `llvm-objdump` renders a branch to a local label as `<enclosing_symbol+0xNN>`
# rather than a named function, so the callee has to be resolved through the
# base symbol plus the offset before it can be classified.
OFFSET_LABEL_RE = re.compile(r"^(?P<base>.+?)(?P<sign>[+-])0x(?P<offset>[0-9a-fA-F]+)$")


def _section_of_address(
    addr: int, normalized: dict[str, tuple[int, int]]
) -> str:
    """Return the smallest ELF section containing ``addr``, or ``""``."""
    matches: list[tuple[str, int]] = []
    for name, (start, size) in normalized.items():
        if size > 0 and start <= addr < start + size:
            matches.append((name, size))
    if not matches:
        return ""
    return min(matches, key=lambda item: item[1])[0]


def _offset_label_address(
    name: str, funcs: dict[str, Func], symbols: dict[str, int] | None
) -> int | None:
    """Resolve ``<base_symbol+0xNN>`` to an absolute address, or ``None``."""
    match = OFFSET_LABEL_RE.match(name)
    if match is None:
        return None
    base = match.group("base")
    offset = int(match.group("offset"), 16)
    if match.group("sign") == "-":
        offset = -offset
    if symbols is not None and base in symbols:
        return symbols[base] + offset
    if base in funcs:
        return funcs[base].addr + offset
    return None


def _literal_target(
    value: int,
    normalized: dict[str, tuple[int, int]],
    symbol_addresses: frozenset[int] | None = None,
) -> str:
    """Return the flash section a literal-pool value points into, or ``""``.

    ``.rodata``/``.init`` hold data, so an interior address there is a real
    pointer (a string base, a table entry) and is flagged on range alone.
    ``.text`` holds code, where the only pointer a pool can legitimately carry
    is a function address — always a defined symbol.  A bare integer that merely
    ranges over ``.text`` (``flash_read_page`` keeps its 10000-iteration timeout
    in its pool as ``.word 0x2710``) is *not* a reference, so ``.text`` values
    are anchored on the symbol table.  With no symbol table available the gate
    fails closed and flags the range instead.
    """
    matches: list[tuple[str, int]] = []
    for name, (start, size) in normalized.items():
        if size <= 0 or not _is_flash_or_rodata_section(name):
            continue
        if not (start <= value < start + size):
            continue
        if name.startswith(".text") and symbol_addresses is not None:
            if value not in symbol_addresses:
                continue
        matches.append((name, size))
    if not matches:
        return ""
    return min(matches, key=lambda item: item[1])[0]


def check_ram_reachability(
    funcs: dict[str, Func],
    sections: dict[str, tuple[int, int] | dict[str, int] | int] | None = None,
    symbols: dict[str, int] | None = None,
    root_pattern: str | tuple[str, ...] | list[str] = RAM_REACHABILITY_ROOT_PATTERN,
) -> list[tuple[str, str, str]]:
    """Return every reason the rooted ``.ram_code`` boot path is unsafe.

    The gate fails closed on all five shapes, each as a
    ``(caller, callee, section)`` tuple:

    1. ``(patterns, "<root>", ...)`` — the root pattern matched *zero* functions.
       A renamed or inlined boot copier must never silently pass.
    2. ``(root, "<root>", ...)`` — a matched root is not in ``.ram_code``.
    3. ``(caller, callee, <section>)`` — a reachable direct or tail callee lives
       in ``.text``/``.rodata``/``.init``, any other non-``.ram_code`` section,
       or in no known section while ELF sections were supplied
       (``.ram_code`` is the *only* safe section once sector 0 is erased).
    4. ``(func, "<indirect>", ...)`` — a reachable ``.ram_code`` function has an
       indirect branch, so its real callee cannot be proven RAM-resident.
    5. ``(func, "<literal-pool>", ...)`` — a reachable ``.ram_code`` function has
       an inline ``.word`` literal-pool entry pointing into flash.

    The root pattern is a regex-friendly substring pattern.  String and sequence
    forms both support mangled ELF names (``handle_ota_update`` remains contained
    in the real Rust-v0 symbol).  Only the rooted call graph is walked; unrelated
    IRQ/main RAM callers (``irq_handler`` and friends) are deliberately outside
    this boot-erase safety check.
    """
    # Backward-friendly positional form: a string/sequence in the legacy
    # ``sections`` slot is accepted as the root pattern.
    if isinstance(sections, (str, tuple, list)):
        if root_pattern == RAM_REACHABILITY_ROOT_PATTERN:
            root_pattern = sections
        sections = None

    if sections:
        classify_function_sections(funcs, sections)

    normalized = _normalize_section_map(sections)
    sections_supplied = bool(normalized)
    patterns = (
        (root_pattern,)
        if isinstance(root_pattern, str)
        else tuple(str(pattern) for pattern in root_pattern)
    )

    roots: set[str] = set()
    for name in funcs:
        for pattern in patterns:
            if not pattern:
                continue
            try:
                matched = re.search(pattern, name) is not None
            except re.error:
                matched = pattern in name
            if matched:
                roots.add(name)
                break

    visited: set[str] = set()
    violations: list[tuple[str, str, str]] = []
    symbol_addresses = (
        frozenset(symbols.values()) if symbols is not None else None
    )

    # Fail closed on a stale root: no match means the copier was renamed or
    # inlined, and a pass would be a pass over an empty set.
    if not roots:
        violations.append(
            (
                "/".join(patterns),
                ROOT_VIOLATION,
                "boot OTA root pattern matches no parsed function",
            )
        )
        return violations

    def callee_section(name: str, callee: Func | None) -> str:
        if callee is not None and callee.section:
            return callee.section
        if symbols is not None and name in symbols:
            return _section_of_address(symbols[name], normalized)
        offset_addr = _offset_label_address(name, funcs, symbols)
        if offset_addr is not None:
            return _section_of_address(offset_addr, normalized)
        return ""

    def indirect_reason(func: Func) -> str:
        sites = func.indirect_insts or [(func.addr, "unknown", "")]
        inst_addr, mnemonic, operand = sites[0]
        operand_text = f" {operand}" if operand else ""
        suffix = " (+more)" if len(sites) > 1 else ""
        return f"{mnemonic}{operand_text} at 0x{inst_addr:08x}{suffix}"

    def visit(caller_name: str) -> None:
        if caller_name in visited:
            return
        visited.add(caller_name)
        caller = funcs.get(caller_name)
        if caller is None or not _is_ram_section(caller.section):
            return

        # 4. An indirect branch has no provable target, so it cannot be shown to
        # stay in RAM after sector 0 is erased.
        if caller.indirect:
            violation = (caller_name, INDIRECT_VIOLATION, indirect_reason(caller))
            if violation not in violations:
                violations.append(violation)

        # 5. A literal-pool pointer into flash code/rodata is just as fatal.
        for _pool_addr, value in caller.literals:
            target = _literal_target(value, normalized, symbol_addresses)
            if target:
                violation = (
                    caller_name,
                    LITERAL_POOL_VIOLATION,
                    f"{target} 0x{value:08x}",
                )
                if violation not in violations:
                    violations.append(violation)

        # 3. `.ram_code` is the only section that survives the erase.
        for callee_name, _is_tail in caller.calls:
            callee = funcs.get(callee_name)
            section = callee_section(callee_name, callee)

            if _is_ram_section(section):
                visit(callee_name)
                continue

            if section:
                violation = (caller_name, callee_name, section)
            elif sections_supplied:
                violation = (caller_name, callee_name, UNKNOWN_SECTION)
            else:
                continue
            if violation not in violations:
                violations.append(violation)

    for root in sorted(roots):
        root_func = funcs.get(root)
        root_section = root_func.section if root_func is not None else ""
        # 2. A root outside `.ram_code` would run from flash: the whole gate is
        # meaningless for it.
        if not _is_ram_section(root_section):
            # A missing section map is a tool-resolution problem, not a code
            # problem, and it is the one failure mode where "not in .ram_code"
            # would mislead: say so instead of blaming the copier. A root that
            # carries its own section needs no map, so it gets no hint.
            hint = (
                ""
                if root_section or normalized
                else " (no ELF sections were readable: set LLVM_READELF or LLVM_OBJDUMP)"
            )
            violations.append(
                (
                    root,
                    ROOT_VIOLATION,
                    f"root is not in .ram_code (section {root_section or UNKNOWN_SECTION}){hint}",
                )
            )
            continue
        visit(root)

    return violations


def _describe_violation(caller: str, callee: str, section: str) -> str:
    """Render one reachability violation so the reason is never ambiguous."""
    if callee == ROOT_VIOLATION:
        return f"boot OTA root {caller!r} is unusable: {section}"
    if callee == INDIRECT_VIOLATION:
        return f".ram_code boot function {caller!r} has an indirect branch ({section})"
    if callee == LITERAL_POOL_VIOLATION:
        return (
            f".ram_code boot function {caller!r} has a literal-pool pointer into "
            f"flash ({section})"
        )
    if section == UNKNOWN_SECTION:
        return (
            f".ram_code caller {caller!r} reaches {callee!r} in no known ELF "
            f"section (cannot prove it is RAM-resident)"
        )
    return (
        f".ram_code caller {caller!r} reaches flash/readonly target "
        f"{callee!r} in {section}"
    )


def validate_ram_reachability(
    funcs: dict[str, Func],
    sections: dict[str, tuple[int, int] | dict[str, int] | int] | None = None,
    symbols: dict[str, int] | None = None,
    root_pattern: str | tuple[str, ...] | list[str] = RAM_REACHABILITY_ROOT_PATTERN,
) -> list[tuple[str, str, str]]:
    """Raise a fail-closed RAM reachability error if a rooted violation exists."""
    violations = check_ram_reachability(funcs, sections, symbols, root_pattern)
    if violations:
        messages = [
            _describe_violation(caller, callee, section)
            for caller, callee, section in violations
        ]
        raise RamReachabilityError("\n".join(messages))
    return violations


def infer_bin_path(elf: str) -> str:
    if elf.endswith(".elf"):
        return elf[:-4] + ".bin"
    if elf.endswith(".bin"):
        return elf
    return elf + ".bin"


def read_image_bytes(elf: str) -> tuple[int, int]:
    elf_bytes = 0
    bin_bytes = 0
    try:
        elf_bytes = os.path.getsize(elf)
    except OSError:
        pass
    try:
        bin_bytes = os.path.getsize(infer_bin_path(elf))
    except OSError:
        pass
    return elf_bytes, bin_bytes


def build_baseline(
    elf: str,
    funcs: dict[str, Func],
    syms: dict[str, int],
    main_max: int,
    irq_max: int,
    sections: dict[str, tuple[int, int] | dict[str, int] | int] | None,
    legacy_edges: list[tuple[str, str]],
    gatt_edges: list[tuple[str, str]] | None = None,
    runtime_allowed: list[str] | None = None,
    strict: bool = False,
) -> dict[str, int | str | dict[str, int]]:
    """Build the optional machine-readable stack/image baseline record."""
    ram_top = syms["__RAM_START_ADDR"] + syms["__RAM_SIZE_MAX"]
    free_main = ram_top - syms["_end_bss_"]
    irq_budget = syms["IRQ_STK_SIZE"]

    elf_bytes, bin_bytes = read_image_bytes(elf)
    normalized = _normalize_section_map(sections)
    section_sizes = {
        name: size
        for name, (_start, size) in normalized.items()
    }
    for name in (".text", ".rodata", ".data", ".bss", ".ram_code"):
        section_sizes.setdefault(name, 0)

    gatt_edges = gatt_edges or []
    runtime_allowed = runtime_allowed or []
    allowed_count = len(legacy_edges) + len(gatt_edges) + len(runtime_allowed)

    return {
        "elf_bytes": elf_bytes,
        "bin_bytes": bin_bytes,
        "sections": section_sizes,
        "free_main_sram": free_main,
        "main_max": main_max,
        "irq_max": irq_max,
        "main_margin": free_main - main_max,
        "irq_margin": irq_budget - irq_max,
        "parsed_functions": len(funcs),
        "indirect_functions": sum(1 for func in funcs.values() if func.indirect),
        "allowed_indirect": allowed_count,
        "legacy_edges_resolved": len(legacy_edges),
        "gatt_edges_resolved": len(gatt_edges),
        "runtime_allowed_indirect": len(runtime_allowed),
        "mode": "strict" if strict else "legacy",
        "strict": strict,
    }


def write_baseline_json(destination: str, baseline: dict) -> None:
    text = json.dumps(baseline, indent=2, sort_keys=True)
    if destination == "-":
        print(text)
        return
    parent = os.path.dirname(os.path.abspath(destination))
    if parent:
        os.makedirs(parent, exist_ok=True)
    with open(destination, "w", encoding="utf-8") as handle:
        handle.write(text)
        handle.write("\n")
    print(f"baseline JSON written to {destination}")


def compare_baseline(current: dict, baseline_path: str) -> bool:
    """Print a readable, informational delta against a baseline JSON file."""
    try:
        with open(baseline_path, "r", encoding="utf-8") as handle:
            baseline = json.load(handle)
    except (OSError, json.JSONDecodeError, UnicodeDecodeError) as exc:
        print(f"baseline comparison: INVALID SCHEMA: {baseline_path}: {exc}")
        return False

    if not isinstance(baseline, dict) or not isinstance(current, dict):
        print(f"baseline comparison: INVALID SCHEMA: {baseline_path}: top-level object required")
        return False

    required_top_keys = (
        "elf_bytes",
        "bin_bytes",
        "free_main_sram",
        "main_max",
        "irq_max",
        "main_margin",
        "irq_margin",
        "allowed_indirect",
    )
    required_section_keys = (".text", ".rodata", ".data", ".bss", ".ram_code")

    def schema_numeric(value: object) -> int | None:
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            return None
        if isinstance(value, int):
            return value
        if not math.isfinite(value) or not value.is_integer():
            return None
        return int(value)

    baseline_sections = baseline.get("sections")
    current_sections = current.get("sections")
    if not isinstance(baseline_sections, dict) or not isinstance(current_sections, dict):
        print(f"baseline comparison: INVALID SCHEMA: {baseline_path}: sections object required")
        return False

    for name in required_top_keys:
        if name not in baseline:
            print(f"baseline comparison: INVALID SCHEMA: missing baseline metric {name}")
            return False
        if name not in current:
            print(f"baseline comparison: INVALID SCHEMA: missing current metric {name}")
            return False
        if schema_numeric(baseline[name]) is None:
            print(f"baseline comparison: INVALID SCHEMA: non-numeric baseline metric {name}")
            return False
        if schema_numeric(current[name]) is None:
            print(f"baseline comparison: INVALID SCHEMA: non-numeric current metric {name}")
            return False

    for name in required_section_keys:
        if name not in baseline_sections:
            print(f"baseline comparison: INVALID SCHEMA: missing baseline section key {name}")
            return False
        if name not in current_sections:
            print(f"baseline comparison: INVALID SCHEMA: missing current section key {name}")
            return False
        if schema_numeric(baseline_sections[name]) is None:
            print(f"baseline comparison: INVALID SCHEMA: non-numeric baseline section key {name}")
            return False
        if schema_numeric(current_sections[name]) is None:
            print(f"baseline comparison: INVALID SCHEMA: non-numeric current section key {name}")
            return False

    metrics = (
        ("elf_bytes", "elf_bytes"),
        ("bin_bytes", "bin_bytes"),
        (".text", "sections"),
        (".rodata", "sections"),
        (".data", "sections"),
        (".bss", "sections"),
        (".ram_code", "sections"),
        ("free_main_sram", "free_main_sram"),
        ("main_max", "main_max"),
        ("irq_max", "irq_max"),
        ("main_margin", "main_margin"),
        ("irq_margin", "irq_margin"),
        ("allowed_indirect", "allowed_indirect"),
    )

    print(f"\nBASELINE DELTA (informational: {baseline_path})")
    print(f"  {'metric':20s} {'baseline':>12s} {'current':>12s} {'delta':>12s}")
    for label, location in metrics:
        if location == "sections":
            old = schema_numeric(baseline_sections[label])
            new = schema_numeric(current_sections[label])
        else:
            old = schema_numeric(baseline[location])
            new = schema_numeric(current[location])
        assert old is not None and new is not None
        delta = new - old
        delta_text = f"{delta:+d}"
        print(
            f"  {label:20s} {old:12d} {new:12d} "
            f"{delta_text:>12s}"
        )
    return True


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--elf", default="_build/lightblemesh")
    ap.add_argument(
        "--profile",
        default=None,
        metavar="PROFILE",
        help=(
            "feature profile the ELF must be (default, rtt, or a feature slug); "
            "guards against measuring a different selection's image"
        ),
    )
    ap.add_argument("--top", type=int, default=15)
    ap.add_argument(
        "--min-margin",
        type=int,
        default=400,
        help="required free bytes per stack (>= largest observed frame)",
    )
    ap.add_argument(
        "--exclude-panic",
        action="store_true",
        help="also report depth ignoring panic/unwind callees",
    )
    mode = ap.add_mutually_exclusive_group()
    mode.add_argument(
        "--strict",
        dest="strict",
        action="store_true",
        help="explicit strict project-indirect mode (the default)",
    )
    mode.add_argument(
        "--legacy",
        dest="legacy",
        action="store_true",
        help="explicit legacy opt-out: model only the compatibility 21-edge graph",
    )
    ap.set_defaults(strict=True, legacy=False)
    ap.add_argument(
        "--baseline-json",
        "--baseline",
        dest="baseline_json",
        nargs="?",
        const="-",
        metavar="PATH",
        default=None,
        help="write a JSON stack/image baseline (use '-' or omit PATH for stdout)",
    )
    ap.add_argument(
        "--compare-baseline",
        dest="compare_baseline",
        metavar="PATH",
        default=None,
        help="print an informational structured delta against a baseline JSON; never fails the gate",
    )
    args = ap.parse_args(argv)
    if args.legacy:
        args.strict = False
    return args


# The RTT feature is the only build variant that carries the log ring, so its
# presence is a reliable fingerprint of which image a gate is looking at. A
# feature build refreshes the shared `_build/lightblemesh` copy, so without this
# check a gate could measure whichever selection was built last and still pass.
RTT_MARKER = "_TLSR_RTT"


def profile_mismatch(symbols: dict[str, int], profile: str) -> str | None:
    """Return a diagnostic when ``symbols`` is not the requested feature profile.

    ``profile`` is the Makefile's ``FEATURE_PROFILE`` (``default``, ``rtt`` or a
    slug such as ``rtt-foo``). ``None`` disables the check.
    """
    if not profile:
        return None
    expects_rtt = "rtt" in profile.split("-")
    has_rtt = any(RTT_MARKER in name for name in symbols)
    if expects_rtt and not has_rtt:
        return (
            f"profile '{profile}' expects a build with {RTT_MARKER}, but the "
            "analysed image has none (is this the default image?)"
        )
    if not expects_rtt and has_rtt:
        return (
            f"profile '{profile}' expects a build without {RTT_MARKER}, but the "
            "analysed image carries it (build the requested profile first)"
        )
    return None


def main(argv: list[str] | None = None) -> int:
    args = parse_args(argv)

    funcs = parse_functions(objdump(args.elf))
    if not funcs:
        sys.exit("no functions parsed; is the ELF built?")

    print(f"parsed {len(funcs)} functions from {args.elf}")
    indirect = sum(1 for f in funcs.values() if f.indirect)
    print(f"functions with indirect (bx/blx/tjex) branches: {indirect}")

    legacy_edges: list[tuple[str, str]] = []
    gatt_edges: list[tuple[str, str]] = []
    runtime_allowed: list[str] = []

    # Must precede every root/depth query: an unmapped dispatcher would score
    # its callback as 0 B and silently understate the margin.
    if args.strict:
        print("strict mode: no project GATT indirect-edge model; failing closed on unknown branches")
        try:
            legacy_edges, gatt_edges = apply_strict_indirect_edges(funcs)
        except IndirectEdgeError as exc:
            print(f"\nFAIL: {exc}")
            return 1

        print(f"legacy indirect dispatch edges ({len(legacy_edges)}):")
        for caller, callee in legacy_edges:
            print(f"  {caller} -> {callee}")
        try:
            runtime_allowed = validate_strict_indirect_branches(
                funcs, legacy_edges, gatt_edges
            )
        except StrictIndirectBranchError as exc:
            print(f"\nFAIL: {exc}")
            return 1

        if runtime_allowed:
            print("strict known/core and Embassy indirect allowlist:")
            for name in runtime_allowed:
                treatment = strict_indirect_treatment(name) or "unknown"
                print(f"  {name} -> {treatment} (modeled stack treatment)")
    else:
        try:
            legacy_edges = apply_indirect_edges(funcs)
        except IndirectEdgeError as exc:
            print(f"\nFAIL: {exc}")
            return 1
        print(f"indirect dispatch edges ({len(legacy_edges)}):")
        for caller, callee in legacy_edges:
            print(f"  {caller} -> {callee}")

    sections = read_elf_sections(args.elf)
    classify_function_sections(funcs, sections)

    # Read RAM/linker symbols before the depth report so a RAM-resident caller
    # cannot be checked against missing linker state or silently score a flash
    # target as a normal caller.
    syms = read_symbols(args.elf)
    mismatch = profile_mismatch(syms, args.profile or "")
    if mismatch is not None:
        print(f"\nGATE ERROR: {mismatch}")
        return 2
    needed = ["__RAM_START_ADDR", "__RAM_SIZE_MAX", "_end_bss_", "IRQ_STK_SIZE"]
    missing = [n for n in needed if n not in syms]
    if missing:
        print(f"\nGATE ERROR: missing linker symbols: {missing}")
        return 2

    try:
        ram_violations = validate_ram_reachability(
            funcs,
            sections,
            syms,
            root_pattern=BOOT_OTA_ROOT_PATTERN,
        )
    except RamReachabilityError as exc:
        print(f"\nFAIL: RAM reachability: {exc}")
        return 1
    if sections:
        print(
            "RAM reachability: ELF sections classified "
            f"({len(sections)} sections, {len(ram_violations)} violations)"
        )

    # Root the main stack at every in-degree-0 function, not __start: the
    # __start block contains the hardware vector table (tj __irq / tj __reset),
    # and embassy dispatches task polls indirectly.
    main_max, chain, root, cycles = max_over_roots(funcs)
    report(
        f"MAIN STACK (deepest of {len(all_roots(funcs))} roots; root {root})",
        main_max,
        chain,
        funcs,
    )

    if args.exclude_panic:
        calm, calm_chain, croot, _ = max_over_roots(funcs, ("panic", "unwind"))
        report(
            f"MAIN STACK excluding panic/unwind (root {croot})",
            calm,
            calm_chain,
            funcs,
        )

    # The IRQ stack is the number that matters most on this part: a missing
    # `irq_handler` used to leave `irq_max` at 0 and report a full-budget
    # margin, i.e. a gate satisfied by not measuring. A gate that cannot find
    # its root has to fail, not pass.
    if "irq_handler" not in funcs:
        print(
            "\nGATE ERROR: IRQ root 'irq_handler' is missing from the analysed "
            "image, so the IRQ stack depth cannot be measured"
        )
        return 2

    irq_bytes, irq_chain, irq_cycles = longest_path(funcs, "irq_handler")
    irq_max = irq_bytes + IRQ_PREAMBLE_BYTES
    report(
        f"IRQ STACK (root irq_handler, +{IRQ_PREAMBLE_BYTES} B __irq preamble)",
        irq_max,
        irq_chain,
        funcs,
    )
    cycles += irq_cycles
    if args.exclude_panic:
        calm, calm_chain, _ = longest_path(funcs, "irq_handler", ("panic", "unwind"))
        report(
            "IRQ STACK excluding panic/unwind",
            calm + IRQ_PREAMBLE_BYTES,
            calm_chain,
            funcs,
        )

    print(f"\ntop {args.top} functions by frame size:")
    for f in sorted(funcs.values(), key=lambda x: x.frame, reverse=True)[: args.top]:
        print(f"  {f.frame:5d} B  @0x{f.addr:06x}")

    # ---- budget gate ----------------------------------------------------
    ram_top = syms["__RAM_START_ADDR"] + syms["__RAM_SIZE_MAX"]
    free_main = ram_top - syms["_end_bss_"]
    irq_budget = syms["IRQ_STK_SIZE"]
    main_margin = free_main - main_max
    irq_margin = irq_budget - irq_max

    print("\nRAM GATE")
    print(f"  main: free {free_main} B - max {main_max} B = margin {main_margin} B")
    print(f"  irq:  size {irq_budget} B - max {irq_max} B = margin {irq_margin} B")
    print(f"  required margin: {args.min_margin} B")

    ok = True
    if cycles:
        print(f"  FAIL: recursion detected via {sorted(set(cycles))}")
        ok = False
    if main_margin < args.min_margin:
        print("  FAIL: main stack margin below minimum")
        ok = False
    if irq_margin < args.min_margin:
        print("  FAIL: IRQ stack margin below minimum")
        ok = False

    print("  PASS" if ok else "  FAIL")

    baseline = None
    if args.baseline_json is not None:
        baseline = build_baseline(
            args.elf,
            funcs,
            syms,
            main_max,
            irq_max,
            sections,
            legacy_edges,
            gatt_edges,
            runtime_allowed,
            args.strict,
        )
        write_baseline_json(args.baseline_json, baseline)

    if args.compare_baseline is not None:
        if baseline is None:
            baseline = build_baseline(
                args.elf,
                funcs,
                syms,
                main_max,
                irq_max,
                sections,
                legacy_edges,
                gatt_edges,
                runtime_allowed,
                args.strict,
            )
        try:
            if not compare_baseline(baseline, args.compare_baseline):
                print(
                    f"GATE NOTE: baseline comparison could not be validated: "
                    f"{args.compare_baseline}",
                    file=sys.stderr,
                )
        except (OSError, json.JSONDecodeError) as exc:
            print(
                f"GATE NOTE: could not compare baseline {args.compare_baseline}: {exc}",
                file=sys.stderr,
            )

    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
