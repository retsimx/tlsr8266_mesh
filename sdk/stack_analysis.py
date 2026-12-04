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
gate must fit. The IRQ stack (``irq_stk``) is separate and is sized from the
measured worst case, not from a fixed size plus a safety margin.

Model and caveats (reported alongside the result):
  * Conservative frame model: a callee's whole frame is charged on top of the
    caller's whole frame, ignoring call-site sp offsets. This is an upper bound.
  * Tail calls (``b <sym>`` / ``tj <sym>`` to a known function) do not grow the
    stack; the callee replaces the caller's frame.
  * The IRQ stack assumes no nesting: the handler runs to completion before the
    core takes another IRQ. Three checks run over the set of functions reachable
    from ``irq_handler`` and each one fails closed when that premise stops
    holding: (a) no main-context code (``main_entrypoint``, ``Executor::run``,
    ``TaskStorage::poll``); (b) no ``str``/``strh`` store overlapping
    ``reg_irq_mask``, with the address resolved through the literal pool;
    (c) no ``tlsr8266_hal::mcu::irq_i::irq_enable``. Every pattern must match at
    least one function or store site in each image, so a renamed symbol or a
    changed store shape cannot turn a check into a silent pass. The remaining
    premise is hardware: while the core is in IRQ mode it takes no further IRQ
    even with ``reg_irq_en`` set. The repo cannot prove that; the HIL stack read
    is the observation. The ``__irq`` register-save preamble is added as a fixed
    constant.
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
  * The direct-edge model fails closed. A ``bl``/``b``/``tjl``/``tj`` target
    that is not a parsed function and is not an intra-function ``+0x`` label
    (``b <self+0x10>``), a conditional branch that leaves its function, a
    ``+0x`` label into a different function, an unbalanced demangled target, a
    dynamic ``sp`` write outside ``__reset`` (``mov sp, rN``), and an undecoded
    word (``.short``/``.inst``/``<unknown>``) outside ``__start``/``__reset``/
    ``__irq`` all fail the gate instead of scoring a missing callee as 0 B.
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
ELF's linker symbols and exits non-zero if a call cycle is detected, if the IRQ
worst case overflows ``IRQ_STK_SIZE``, or if the main worst case does not fit
the free SRAM above ``_end_bss_``. There is no safety margin on either stack.
The IRQ stack must equal its rounded worst case across every gated image, which
``--irq-size-check <baseline...>`` enforces, and ``--irq-size-check`` needs no
ELF. Wire it into the build/CI with ``make stack-check`` and
``make stack-size-check``.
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

# Gate check (b): the 32-bit interrupt mask. `reg_irq_en` is its top byte
# (`reg_irq_mask` at 0x640, `reg_irq_en` at 0x643), so one store range covers
# both. Only `str`/`strh` count: a byte store is how a critical section restores
# the enable byte it read, which is legitimate inside the handler.
IRQ_MASK_START = 0x800640
IRQ_MASK_END = 0x800643
STORE_WIDTH = {"str": 4, "strh": 2}

# Gate check (a): main-context code that must never be reachable from
# irq_handler. These are the demangled shapes the linked lamp images use; the
# `Executor::run`/`Executor::poll` spellings match nothing (`poll` is inlined
# into `run`), which is exactly why this check must prove each pattern live.
MAIN_ENTRYPOINT_PATTERN = r"^main_entrypoint$"
EXECUTOR_RUN_PATTERN = r"^<tlsr8266_hal::runtime::executor::Executor>::run::"
TASK_POLL_PATTERN = r"^<embassy_executor::raw::TaskStorage<.*>>::poll$"
MAIN_CONTEXT_PATTERNS = (
    MAIN_ENTRYPOINT_PATTERN,
    EXECUTOR_RUN_PATTERN,
    TASK_POLL_PATTERN,
)
# The two frames that sit above every task poll body, which is dispatched
# indirectly. `Executor::poll` has no symbol of its own: it is inlined.
EXECUTOR_ENTRY_PATTERNS = (MAIN_ENTRYPOINT_PATTERN, EXECUTOR_RUN_PATTERN)

# Gate check (c): a real (non-inlined) irq_enable symbol, with an optional
# monomorphisation suffix.
IRQ_ENABLE_RE = re.compile(r"^tlsr8266_hal::mcu::irq_i::irq_enable(?:$|::)")

# The platform's IRQ fan-out helpers must leave no symbol behind.
# `runtime::service_tmr0` and `runtime::service_product_irq` are
# `#[inline(always)]` groups of calls: each one is a frame the fan-out would pay
# on the shared IRQ stack, so a surviving symbol means the fan-out changed shape
# and the measured IRQ depth no longer describes the source. The rule is a
# *prefix* rather than a list of two names: any future `runtime::service_*`
# helper joins the same contract, and a monomorphised `::<Product>` suffix must
# still match.
RUNTIME_SERVICE_PREFIX = "tlsr8266_platform::runtime::service_"

# The IRQ stack is the measured worst case rounded up to the next 0x100 B. That
# rounding slack is the only slack: there is no margin on top of it.
IRQ_STACK_QUANTUM = 0x100

HEADER_RE = re.compile(r"^([0-9a-fA-F]+) <(.*)>:\s*$")
# Accept both llvm-objdump's standard ARM Thumb spellings and the legacy TC32
# `t*` spellings. The optional address before `<symbol>` covers Thumb/TC32
# disassemblers that emit either `bl 0x1234 <sym>` or `bl <sym>`.
#
# A demangled Rust symbol can itself contain `<...>` (a monomorphised generic,
# e.g. `a::f::<b::C<d::E>>`), so each capture runs to the *last* `<...>` before
# the optional `@` comment or the end of the line. The old `<([^>]+)>` stopped at
# the first `>`, recording `a::f::<b::C<d::E` while HEADER_RE kept the full
# name: the callee then resolved to nothing and `longest_path` scored it as a
# 0-byte leaf. Group 1 is the mnemonic, group 2 the target.
CALL_RE = re.compile(
    r"\b(tjl|bl|blx)\b\s+(?:(?:0x)?[0-9a-fA-F]+\s+)?<(.+)>(?=\s*(?:@|$))"
)
TAIL_RE = re.compile(
    r"\b(tj|b)\b\s+(?:(?:0x)?[0-9a-fA-F]+\s+)?<(.+)>(?=\s*(?:@|$))"
)
# Conditional branches. They stay inside their function in the model (a branch
# does not push a return address), so they are recorded for validation but never
# added to the call graph. The legacy TC32 disassembler spells them `tj<cond>`;
# llvm-objdump emits `b<cond>`.
_COND_CODES = r"(?:eq|ne|cs|hs|cc|lo|mi|pl|vs|vc|hi|ls|ge|lt|gt|le)"
COND_BRANCH_RE = re.compile(
    rf"\b((?:b|tj){_COND_CODES})\b\s+(?:(?:0x)?[0-9a-fA-F]+\s+)?<(.+)>"
    r"(?=\s*(?:@|$))"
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
# A word the disassembler cannot decode is printed as a directive (`.short`,
# `.inst`) or as `<unknown>`. Either one hides an instruction from the frame and
# `sp` model, so the parser records it and the gate fails closed everywhere but
# the three assembly entry stubs (`__start`, `__reset`, `__irq`).
UNDECODED_RE = re.compile(r"\.(?:short|inst)(?:\.\w+)?\b|<unknown>")
# `sp` as the first operand is a destination, unless the mnemonic only reads its
# operand or the instruction is the modelled `add`/`sub sp, #imm` adjustment.
SP_OPERAND_RE = re.compile(r"\b([a-z][a-z0-9]*)\s+sp\b\s*(?:,\s*(.*?))?\s*(?:@.*)?$")
SP_IMMEDIATE_RE = re.compile(r"#(?:0x[0-9a-fA-F]+|\d+)$")
SP_READ_ONLY_MNEMONICS = frozenset({"cmp", "cmn", "tst", "teq"})
SP_IMMEDIATE_MNEMONICS = frozenset(
    {"add", "adds", "tadd", "taddcs", "sub", "subs", "tsub", "tsubcs"}
)
# A literal-pool load. `llvm-objdump` prints the resolved address in the
# trailing comment (`ldr r5, [pc, #0xc4]  @ 0x568 <irq_handler+0xcc>`); without
# the comment the Thumb arithmetic is `align(insn_addr + 4, 4) + offset`, which
# reproduces that comment on every such instruction in the audit images (2227
# in the default image, 2251 in RTT). The printed offset is already in bytes.
POOL_LOAD_RE = re.compile(
    r"\bldr\s+(r\d+),\s*\[pc(?:,\s*#(0x[0-9a-fA-F]+|\d+))?\]"
    r"(?:\s*@\s*0x([0-9a-fA-F]+))?"
)
# A store through a register. `strb` is deliberately absent: a byte store is how
# a critical section restores the enable byte it read, and the handler is
# allowed to do that.
POOL_STORE_RE = re.compile(
    r"\b(str|strh)\s+(r\d+),\s*\[(r\d+)(?:,\s*#(0x[0-9a-fA-F]+|\d+))?\]"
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
    # Every direct branch site: (address, mnemonic, raw target, conditional,
    # tail). Recorded even when the target is an intra-function label the call
    # graph drops, so validation can print caller, address and target.
    direct_sites: list[tuple[int, str, str, bool, bool]] = field(default_factory=list)
    # (address, instruction text) for every instruction whose destination is sp.
    sp_writes: list[tuple[int, str]] = field(default_factory=list)
    # (address, line) for every word the disassembler did not decode.
    undecoded: list[tuple[int, str]] = field(default_factory=list)
    # (instruction address, mnemonic, effective address) for every `str`/`strh`
    # whose base register came from this function's literal pool. Check (b)
    # fails if one overlaps `reg_irq_mask` and is reachable from `irq_handler`.
    resolved_stores: list[tuple[int, str, int]] = field(default_factory=list)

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


def _offset_target_base(target: str) -> str | None:
    """Return the base symbol of an objdump ``<sym+0xNN>`` target, or ``None``.

    ``llvm-objdump`` prints a branch to a local label as ``<enclosing+0xNN>``
    rather than as a named function. The base is the text before the last
    ``+0x`` so a demangled name that itself contains ``+0x`` is not split early.
    """
    match = re.fullmatch(r"(.+)\+0x[0-9a-fA-F]+", target)
    return match.group(1) if match else None


def _is_intra_function_target(target: str, caller: str) -> bool:
    """True when ``target`` is ``<caller+0xNN>``: a branch inside this frame."""
    return _offset_target_base(target) == caller


def _writes_sp(line: str) -> bool:
    """True when the instruction writes ``sp`` outside the modelled forms.

    ``push``/``pop`` and ``add``/``sub sp, #imm`` are the frame bookkeeping the
    model charges. Anything else naming ``sp`` as its destination (``mov sp,
    rN``, ``add sp, rN``, ``ldr sp, [..]``) makes the frame unknowable, so the
    gate fails closed. Mnemonics that only read their first operand are exempt.
    """
    if PUSH_RE.search(line) or POP_RE.search(line):
        return False
    match = SP_OPERAND_RE.search(line)
    if match is None:
        return False
    mnemonic = match.group(1).lower()
    if mnemonic in SP_READ_ONLY_MNEMONICS:
        return False
    if mnemonic in SP_IMMEDIATE_MNEMONICS:
        return SP_IMMEDIATE_RE.match((match.group(2) or "").strip()) is None
    return True


def _pool_address(inst_addr: int, match: "re.Match[str]") -> int:
    """Address of the literal a ``ldr rN, [pc, #imm]`` reads.

    ``llvm-objdump`` prints the resolved address in the ``@ 0xADDR`` comment.
    Without the comment the Thumb arithmetic is ``align(insn_addr + 4, 4) +
    offset``; the printed offset is already in bytes. That arithmetic
    reproduces every such comment in the 61fb663 audit images.
    """
    if match.group(3):
        return int(match.group(3), 16)
    offset = int(match.group(2), 0) if match.group(2) else 0
    return ((inst_addr + 4) & ~3) + offset


def _resolve_pool_stores(
    func: Func, pool_ops: list[tuple[int, str, str, int]]
) -> None:
    """Resolve ``str``/``strh`` effective addresses through the literal pool.

    ``pool_ops`` holds the function's ``ldr rN, [pc, ...]`` and ``str``/``strh``
    sites in address order, as ``(address, op, register, value)``: the literal
    address for a load, the immediate offset for a store. Replaying them in
    order keeps a register's value right when a function reloads it, and the
    pool word itself is looked up in this function's own ``.word`` entries.

    Both directions matter, because check (b) fails closed on a *reported*
    store:

    * A register overwritten by anything other than another pool load keeps its
      last pool value. An unrecognised instruction can therefore report a store
      that is not a mask write -- conservative, never a miss.
    * A load whose word is not in this function's own ``.word`` entries drops
      the register (``registers.pop``), so a later store through it is not
      reported. That is the only false-negative shape. It does not occur on the
      gated images (0 pc-relative loads resolve outside their own pool in
      default/RTT/fixture), and ``collect_irq_soundness`` fails closed if the
      store class disappears entirely: it requires at least one resolved
      ``reg_irq_mask`` store per image.
    """
    literals = dict(func.literals)
    registers: dict[str, int] = {}
    for addr, op, reg, value in pool_ops:
        if op == "ldr":
            if value in literals:
                registers[reg] = literals[value]
            else:
                registers.pop(reg, None)
        elif reg in registers:
            func.resolved_stores.append((addr, op, registers[reg] + value))


def parse_functions(disasm: str) -> dict[str, Func]:
    funcs: dict[str, Func] = {}
    current: Func | None = None
    name: str | None = None
    sp_off = 0
    max_off = 0
    # Literal-pool loads and register stores of the function being parsed, in
    # address order; resolved once its `.word` entries are all known.
    pool_ops: list[tuple[int, str, str, int]] = []

    for line in disasm.splitlines():
        header = HEADER_RE.match(line)
        if header:
            if current is not None and name is not None:
                current.frame = max_off
                _resolve_pool_stores(current, pool_ops)
                funcs[name] = current
            current = Func(addr=int(header.group(1), 16))
            name = header.group(2)
            sp_off = 0
            max_off = 0
            pool_ops = []
            continue

        if current is None:
            continue

        addr_match = INSTRUCTION_ADDRESS_RE.match(line)
        inst_addr = int(addr_match.group(1), 16) if addr_match else current.addr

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

        if _writes_sp(line):
            current.sp_writes.append((inst_addr, line.strip()))

        word = WORD_RE.match(line)
        if word:
            current.literals.append(
                (int(word.group(1), 16), int(word.group(2), 16))
            )

        if UNDECODED_RE.search(line):
            current.undecoded.append((inst_addr, line.strip()))

        load = POOL_LOAD_RE.search(line)
        if load:
            pool_ops.append(
                (inst_addr, "ldr", load.group(1), _pool_address(inst_addr, load))
            )
        else:
            store = POOL_STORE_RE.search(line)
            if store:
                offset = int(store.group(4), 0) if store.group(4) else 0
                pool_ops.append((inst_addr, store.group(1), store.group(3), offset))

        call = CALL_RE.search(line)
        if call:
            target = call.group(2)
            current.direct_sites.append(
                (inst_addr, call.group(1), target, False, False)
            )
            if name is None or not _is_intra_function_target(target, name):
                current.calls.append((target, False))
            continue

        conditional = COND_BRANCH_RE.search(line)
        if conditional:
            current.direct_sites.append(
                (inst_addr, conditional.group(1), conditional.group(2), True, False)
            )
            continue

        tail = TAIL_RE.search(line)
        if tail:
            target = tail.group(2)
            current.direct_sites.append(
                (inst_addr, tail.group(1), target, False, True)
            )
            if name is None or not _is_intra_function_target(target, name):
                current.calls.append((target, True))
            continue

        indirect = INDIRECT_RE.search(line)
        if indirect:
            current.indirect = True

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
        _resolve_pool_stores(current, pool_ops)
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
    """Resolve and append the 3 stable legacy indirect mappings.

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


class StackModelError(Exception):
    """A direct edge, sp write or undecoded word breaks the stack model."""


# The only function allowed to install a mode stack: the reset stub writes
# `mov sp, r0` for the IRQ and SVC stacks before any Rust code runs.
RESET_ENTRY = "__reset"
# The three assembly stubs whose undecoded halfwords the model accepts: the
# vector table, the reset stub's `mcsr`, and `__irq`'s `mrss`/`mssr`.
UNDECODED_ALLOWED = frozenset({"__start", "__reset", "__irq"})


def validate_direct_edges(funcs: dict[str, Func]) -> None:
    """Fail closed on every direct branch the stack model cannot resolve.

    A direct branch is sound only when it targets a parsed function header or
    an intra-function ``<caller+0xNN>`` label (already inside the frame the
    caller is charged for). A conditional branch additionally must not leave
    its function: the model charges no return address for it, so a conditional
    tail call would be a missing edge. Each failure prints the caller, the
    instruction address and the target.
    """
    failures: list[str] = []
    for caller in sorted(funcs):
        for site in funcs[caller].direct_sites:
            addr, mnemonic, target, is_conditional, _is_tail = site
            where = (
                f"function {caller!r} instruction 0x{addr:08x} "
                f"{mnemonic} -> {target!r}"
            )
            if target.count("<") != target.count(">"):
                failures.append(f"{where}: unbalanced '<'/'>' in target")
                continue
            if target in funcs:
                if is_conditional and target != caller:
                    failures.append(
                        f"{where}: conditional branch leaves its function"
                    )
                continue
            base = _offset_target_base(target)
            if base == caller:
                continue
            if is_conditional:
                failures.append(f"{where}: conditional branch leaves its function")
            elif base is not None:
                failures.append(
                    f"{where}: '+0x' target is not inside the calling function"
                )
            else:
                failures.append(f"{where}: target is not a parsed function")
    if failures:
        raise StackModelError("\n".join(f"FAIL: {failure}" for failure in failures))


def validate_sp_writes(funcs: dict[str, Func]) -> None:
    """Fail closed on a dynamic ``sp`` write outside ``__reset``.

    ``push``/``pop`` and ``add``/``sub sp, #imm`` are the only adjustments the
    frame model charges; a computed ``sp`` (``mov sp, rN``, ``add sp, rN``)
    makes every frame below it unknowable.
    """
    failures: list[str] = []
    for caller in sorted(funcs):
        if caller == RESET_ENTRY:
            continue
        for addr, text in funcs[caller].sp_writes:
            failures.append(
                f"function {caller!r} instruction 0x{addr:08x} writes sp: {text}"
            )
    if failures:
        raise StackModelError("\n".join(f"FAIL: {failure}" for failure in failures))


def validate_decoded_words(funcs: dict[str, Func]) -> None:
    """Fail closed on an undecoded word outside the assembly entry stubs.

    The ``sp`` check can only see decoded instructions, so a ``.short``/``.inst``
    /``<unknown>`` word inside Rust code would hide an instruction from the
    model. Only ``__start``, ``__reset`` and ``__irq`` may contain one.
    """
    failures: list[str] = []
    for caller in sorted(funcs):
        if caller in UNDECODED_ALLOWED:
            continue
        for addr, text in funcs[caller].undecoded:
            failures.append(
                f"function {caller!r} instruction 0x{addr:08x} is not decoded: {text}"
            )
    if failures:
        raise StackModelError("\n".join(f"FAIL: {failure}" for failure in failures))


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
    """Frames of main_entrypoint -> ``<Executor>::run::<...>``.

    These sit above every task poll body, which is reached indirectly. Chains
    rooted at ``main_entrypoint`` already include them; task roots do not.
    ``executor::Executor::poll`` is inlined into ``run`` in the linked images,
    so the real shapes are ``main_entrypoint`` and the monomorphised
    ``<tlsr8266_hal::runtime::executor::Executor>::run::<...>``. Fails closed
    when neither matches: a rename would otherwise silently drop the executor
    frames from every task-poll root.
    """
    matched = {
        name
        for name in funcs
        if any(re.search(pattern, name) for pattern in EXECUTOR_ENTRY_PATTERNS)
    }
    if not matched:
        raise StackModelError(
            "executor overhead: neither main_entrypoint nor "
            "'<' + Executor>::run:: matches a parsed function; the executor "
            "frames above every task poll would be scored as 0 B"
        )
    return sum(funcs[name].frame for name in matched)


def reachable_from(funcs: dict[str, Func], root: str) -> set[str]:
    """Every function reachable from ``root`` through the parsed call graph.

    The graph must already carry its indirect edges: the IRQ soundness checks
    walk the same graph the depth model does. A root that is not a parsed
    function reaches only itself, which the depth gate rejects separately.
    """
    reachable: set[str] = set()
    pending = [root]
    while pending:
        name = pending.pop()
        if name in reachable:
            continue
        reachable.add(name)
        node = funcs.get(name)
        if node is None:
            continue
        pending.extend(
            callee for callee, _is_tail in node.calls if callee not in reachable
        )
    return reachable


def collect_irq_soundness(
    funcs: dict[str, Func], root: str = "irq_handler"
) -> tuple[list[str], list[str]]:
    """Return (failures, report) for the no-nesting gate checks (a)-(c).

    Each check runs over the set reachable from ``root`` in the final call
    graph, and each also has to prove itself live in the image: a pattern that
    matches nothing is a failure, never a vacuous pass. ``report`` always
    carries the per-pattern match count and the reachable count so a change in
    either is visible in the gate output.
    """
    reachable = reachable_from(funcs, root)
    failures: list[str] = []
    report = [f"IRQ soundness over {len(reachable)} functions reachable from {root}:"]

    # (a) No main-context code. These functions only ever run in thread mode.
    matched_counts: list[int] = []
    main_context_hits: list[str] = []
    for pattern in MAIN_CONTEXT_PATTERNS:
        matched = sorted(name for name in funcs if re.search(pattern, name))
        matched_counts.append(len(matched))
        if not matched:
            failures.append(
                f"IRQ soundness (a): main-context pattern {pattern!r} matches no "
                "function, so the check would pass without checking anything"
            )
        main_context_hits.extend(name for name in matched if name in reachable)
    for name in main_context_hits:
        failures.append(
            f"IRQ soundness (a): main-context function {name!r} is reachable "
            f"from {root}"
        )

    # (b) No reg_irq_mask store. Resolved through the literal pool: an address
    # the model cannot resolve is not evidence of a write, so the gate also
    # requires at least one store that does resolve into the mask range.
    stores = [
        (name, addr, mnemonic, effective)
        for name, func in sorted(funcs.items())
        for addr, mnemonic, effective in func.resolved_stores
    ]
    mask_sites = [
        site
        for site in stores
        if IRQ_MASK_START < site[3] + STORE_WIDTH[site[2]]
        and site[3] <= IRQ_MASK_END
    ]
    if not mask_sites:
        failures.append(
            "IRQ soundness (b): no str/strh store resolves into "
            f"0x{IRQ_MASK_START:x}..0x{IRQ_MASK_END:x}, so the literal-pool "
            "resolver proved nothing and the check would pass vacuously"
        )
    mask_hits = [site for site in mask_sites if site[0] in reachable]
    for name, addr, mnemonic, effective in mask_hits:
        failures.append(
            f"IRQ soundness (b): {mnemonic} at 0x{addr:08x} in {name!r} writes "
            f"reg_irq_mask (0x{effective:08x}) and is reachable from {root}"
        )

    # (c) No irq_enable. Only a real symbol is checkable: an inlined copy has no
    # name, so irq_enable must stay `#[inline(never)]` for this to hold.
    irq_enable = sorted(name for name in funcs if IRQ_ENABLE_RE.search(name))
    if not irq_enable:
        failures.append(
            "IRQ soundness (c): symbol "
            "'tlsr8266_hal::mcu::irq_i::irq_enable' is absent from the image, "
            "so an inlined copy could enable interrupts unnoticed "
            "(irq_enable must be #[inline(never)])"
        )
    irq_enable_hits = [name for name in irq_enable if name in reachable]
    for name in irq_enable_hits:
        failures.append(
            f"IRQ soundness (c): {name!r} is reachable from {root}"
        )

    report.append(
        "  (a) main-context code: matches "
        + "/".join(str(count) for count in matched_counts)
        + f", reachable {len(main_context_hits)}"
    )
    report.append(
        f"  (b) reg_irq_mask stores: resolved {len(mask_sites)} of "
        f"{len(stores)} literal-pool stores, reachable {len(mask_hits)}"
    )
    report.append(
        f"  (c) irq_enable: matches {len(irq_enable)}, "
        f"reachable {len(irq_enable_hits)}"
    )
    return failures, report


def check_runtime_service_symbols(funcs: dict[str, Func]) -> list[str]:
    """Return every demangled symbol in the ``runtime::service_*`` family.

    ``service_tmr0`` and ``service_product_irq`` are ``#[inline(always)]`` call
    groups in the platform's IRQ fan-out. A surviving symbol is a whole extra
    frame on the shared IRQ stack, so the gate fails rather than letting the
    measured depth drift away from the source. Names are compared by prefix, so
    a future ``runtime::service_*`` helper is covered without a table edit.
    """
    return sorted(
        name for name in funcs if name.startswith(RUNTIME_SERVICE_PREFIX)
    )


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


def round_up(value: int, quantum: int = IRQ_STACK_QUANTUM) -> int:
    """Round ``value`` up to the next multiple of ``quantum``."""
    return (value + quantum - 1) // quantum * quantum


def baseline_image_name(path: str) -> str:
    """Image label for a baseline file: ``stack-baseline-rtt.json`` -> ``rtt``."""
    name = os.path.basename(path)
    if name.endswith(".json"):
        name = name[: -len(".json")]
    prefix = "stack-baseline-"
    if name.startswith(prefix):
        name = name[len(prefix):]
    return name


def irq_size_check(paths: list[str]) -> int:
    """Cross-image IRQ stack check over one or more baseline JSON files.

    Each baseline's ``IRQ_STK_SIZE`` is derived as ``irq_max + irq_margin``, so
    the schema does not grow a size key. The gate passes only when every
    baseline carries the same size *and* that size is
    ``round_up(max(irq_max), 0x100)``: one exact equality that catches both an
    overflowing stack (too small) and a wasteful one (too large). On failure it
    prints the value the rule requires and the image that sets it.

    A non-positive ``irq_max`` or a derived size ``<= 0`` fails outright: the
    equality alone would accept ``0x0`` from an empty or truncated baseline.
    The check is meant to see every gated image (default, RTT, fixture); with a
    single baseline it only tests the rounding equality, since there is no
    second image for the sizes to disagree with.
    """
    print(f"IRQ SIZE CHECK ({len(paths)} baselines)")
    sized: list[tuple[str, int, int]] = []  # (image, irq_max, derived size)
    for path in paths:
        image = baseline_image_name(path)
        try:
            with open(path, "r", encoding="utf-8") as handle:
                baseline = json.load(handle)
        except (OSError, json.JSONDecodeError, UnicodeDecodeError) as exc:
            print(f"FAIL: cannot read baseline {path}: {exc}")
            return 1
        if not isinstance(baseline, dict):
            print(f"FAIL: baseline {path} is not a JSON object")
            return 1
        values: dict[str, int] = {}
        for key in ("irq_max", "irq_margin"):
            value = baseline.get(key)
            if isinstance(value, bool) or not isinstance(value, int):
                print(f"FAIL: baseline {path} has no integer {key}")
                return 1
            values[key] = value
        if values["irq_max"] <= 0:
            print(
                f"FAIL: baseline {path} has irq_max "
                f"{values['irq_max']} B (must be positive)"
            )
            return 1
        size = values["irq_max"] + values["irq_margin"]
        if size <= 0:
            print(
                f"FAIL: baseline {path} derives IRQ_STK_SIZE {size} B "
                f"(irq_max {values['irq_max']} B + margin "
                f"{values['irq_margin']} B)"
            )
            return 1
        sized.append((image, values["irq_max"], size))
        print(
            f"  {image}: irq_max {values['irq_max']} B + margin "
            f"{values['irq_margin']} B = IRQ_STK_SIZE 0x{size:x} ({size} B)"
        )

    worst_image, worst_max = max(
        ((image, irq_max) for image, irq_max, _size in sized),
        key=lambda item: item[1],
    )
    required = round_up(worst_max)
    ok = True
    for image, irq_max, size in sized:
        if size != required:
            print(
                f"  FAIL: {image}: IRQ_STK_SIZE 0x{size:x} ({size} B) is not the "
                f"rounded worst case (irq_max {irq_max} B -> 0x{required:x})"
            )
            ok = False
    if ok:
        print(f"  PASS: IRQ_STK_SIZE 0x{required:x} ({required} B)")
        return 0
    print(
        f"IRQ_STK_SIZE must be 0x{required:x} "
        f"(worst case {worst_max} B in {worst_image})"
    )
    return 1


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
    ap.add_argument(
        "--irq-size-check",
        dest="irq_size_check",
        nargs="+",
        metavar="BASELINE",
        default=None,
        help=(
            "cross-image mode: fail unless every baseline's irq_max + irq_margin "
            "is the same value and equals round_up(max irq_max, 0x100); pass "
            "every gated image (default, rtt, fixture) so the sizes are compared "
            "across images, not just rounded; needs no ELF"
        ),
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

    if args.irq_size_check is not None:
        return irq_size_check(args.irq_size_check)

    funcs = parse_functions(objdump(args.elf))
    if not funcs:
        sys.exit("no functions parsed; is the ELF built?")

    print(f"parsed {len(funcs)} functions from {args.elf}")
    indirect = sum(1 for f in funcs.values() if f.indirect)
    print(f"functions with indirect (bx/blx/tjex) branches: {indirect}")

    # The direct-edge, sp and decoded-word checks run before any depth number is
    # reported: a silently dropped edge or hidden instruction would understate
    # the stack this gate exists to bound.
    try:
        validate_direct_edges(funcs)
        validate_sp_writes(funcs)
        validate_decoded_words(funcs)
    except StackModelError as exc:
        print(f"\nFAIL: {exc}")
        return 1
    direct_sites = sum(len(func.direct_sites) for func in funcs.values())
    sp_writes = sum(len(func.sp_writes) for func in funcs.values())
    allowed_sp = len(funcs[RESET_ENTRY].sp_writes) if RESET_ENTRY in funcs else 0
    undecoded = sum(len(func.undecoded) for func in funcs.values())
    allowed_undecoded = sum(
        len(funcs[name].undecoded) for name in UNDECODED_ALLOWED if name in funcs
    )
    print(
        f"stack-model checks: {direct_sites} direct branch sites resolved, "
        f"{sp_writes} sp writes ({allowed_sp} allowed in {RESET_ENTRY}), "
        f"{undecoded} undecoded words ({allowed_undecoded} allowed in entry stubs)"
    )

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

    # Checks (a)-(c) walk the graph the depth model walks, so they run after the
    # indirect edges are applied: a main-context or mask-writing function reached
    # only through a dispatcher must still be caught.
    try:
        overhead = executor_overhead(funcs)
        soundness_failures, soundness_report = collect_irq_soundness(funcs)
    except StackModelError as exc:
        print(f"\nFAIL: {exc}")
        return 1
    print(f"executor overhead (main_entrypoint + Executor::run): {overhead} B")
    for line in soundness_report:
        print(line)
    if soundness_failures:
        print()
        for failure in soundness_failures:
            print(f"FAIL: {failure}")
        return 1

    # The IRQ fan-out's `service_*` helpers are `#[inline(always)]` call groups.
    # A surviving symbol means the fan-out pays an extra frame on `irq_stk`,
    # which invalidates the measured depth below; fail before reporting it.
    service_symbols = check_runtime_service_symbols(funcs)
    if service_symbols:
        print()
        for name in service_symbols:
            print(f"FAIL: runtime service symbol survived inlining: {name}")
        return 1
    print("runtime service symbols OK: none survived")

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

    ok = True
    if cycles:
        print(f"  FAIL: recursion detected via {sorted(set(cycles))}")
        ok = False
    if main_max > free_main:
        print(
            f"  FAIL: main stack needs {main_max} B but only {free_main} B is free "
            "above _end_bss_"
        )
        ok = False
    if irq_max > irq_budget:
        print(
            f"  FAIL: IRQ stack overflow: worst case {irq_max} B exceeds "
            f"IRQ_STK_SIZE {irq_budget} B (raise IRQ_STK_SIZE to "
            f"0x{round_up(irq_max):x})"
        )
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
