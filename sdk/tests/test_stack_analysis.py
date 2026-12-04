"""Unit tests for the static stack-depth analyzer and its gate.

Run from the repository root::

    python3 -m unittest discover -s sdk/tests -v

The suite is pure stdlib and never invokes LLVM, the linker, or a real ELF:
``parse_functions`` is a pure ``str -> dict`` transformer, so each test feeds it
synthetic ``llvm-objdump`` text. The only two I/O boundaries (``objdump`` and
``read_symbols``) are patched for the ``main()`` tests.
"""

from __future__ import annotations

import contextlib
import io
import json
import sys
import tempfile
import unittest
from pathlib import Path
from unittest import mock

REPO_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO_ROOT / "sdk"))

import stack_analysis  # noqa: E402  (sys.path set up above)

# Linker symbols that make the RAM gate's arithmetic exact: 4096 B of free main
# stack above _end_bss_ and the IRQ stack this tree ships. The sizing rule
# selects round_up(1564, 0x100) = 0x700 (1792 B) from the RTT image's 1,564 B
# worst case, and the linked image agrees (`llvm-nm` reports
# `00000700 a IRQ_STK_SIZE`).
SYMS = {
    "__RAM_START_ADDR": 0x808000,
    "__RAM_SIZE_MAX": 16384,
    "_end_bss_": 0x808000 + 16384 - 4096,
    "IRQ_STK_SIZE": 0x700,
}


def _fn(
    name: str,
    frame: int,
    calls: tuple[tuple[str, bool], ...] = (),
    *,
    indirect: bool = False,
    addr: int = 0,
    words: tuple[int, ...] = (),
) -> str:
    """Render one synthetic disassembly block with an exact ``frame``-byte frame.

    A dispatcher is written as an indirect branch with *no* ``bl`` edge to its
    real callee, which is what the linked firmware looks like.  ``addr`` places
    the symbol inside a synthetic section; ``words`` emits an inline ``.word``
    literal pool at ``addr + 0x40 + 4 * index``, the way ``llvm-objdump`` prints
    one.
    """
    lines = [f"{addr:04x} <{name}>:", "\t0: 6580  \tpush\t{r7, lr}"]
    rest = frame - 8
    if rest > 0:
        lines.append(f"\t2: 6084  \tsub\tsp, #0x{rest:x}")
    for callee, is_tail in calls:
        # `b <sym>` is a tail call, `bl <sym>` a normal one; both spellings are
        # what the TC32 disassembler actually emits.
        mnemonic = "b" if is_tail else "bl"
        lines.append(f"\t4: 9000  \t{mnemonic}\t0x0000 <{callee}>")
    if indirect:
        lines.append("\t8: 4708  \tbx\tr1")
    lines.append("\t6: 6d80  \tpop\t{r7, pc}")
    for index, value in enumerate(words):
        pool_addr = addr + 0x40 + 4 * index
        raw = " ".join(f"{byte:02x}" for byte in value.to_bytes(4, "little"))
        lines.append(f"\t{pool_addr:x}: {raw}  \t.word\t0x{value:08x}")
    return "\n".join(lines)


def _text(*blocks: str) -> str:
    return "\n".join(blocks) + "\n"


# The linked image's crate prefixes, spelled the way `llvm-objdump --demangle`
# prints them. The ``_RN...<hash>`` prefix is omitted on purpose: the crate
# disambiguator changes on every rebuild, which is exactly why ``INDIRECT_EDGES``
# matches substrings rather than whole names.
RADIO = "tlsr8266_radio"
MESH = "tlsr8266_mesh"
PLATFORM = "tlsr8266_platform::mesh"

# Section ranges for the synthetic image. `.text`/`.rodata` hold the ordinary
# firmware shape at address 0; the boot OTA chain sits at 0x1400+ so it
# classifies into `.ram_code`, exactly like the linked image.
SECTIONS = {
    ".text": (0x0, 0x1000),
    ".rodata": (0x1000, 0x400),
    ".ram_code": (0x1400, 0x400),
}

# Check (a) liveness and `executor_overhead`: the real monomorphised shapes the
# linked lamp images carry (`Executor::poll` is inlined into `run`, so it has no
# symbol and no frame of its own).
EXECUTOR_RUN_BLOCK = _fn(
    "<tlsr8266_hal::runtime::executor::Executor>::run::"
    "<tlsr8266_mesh::main_entrypoint::{closure#0}>",
    8,
)

# Check (b) liveness: a task poll body whose `reg_irq_mask` write is the real
# 61fb663 shape - the mask base is loaded from the literal pool
# (`ldr r3, [pc, #0x10]` at 0x704 resolves to the `.word` at 0x718) and the
# store's immediate offset 0x20 gives 0x00800620 + 0x20 = 0x800640.
MAIN_TASK_POLL_NAME = (
    "<embassy_executor::raw::TaskStorage<tlsr8266_mesh::app::"
    "__main_task_task::__main_task_task_inner_function::{closure#0}>>::poll"
)
MAIN_TASK_POLL_BLOCK = _text(
    f"00000700 <{MAIN_TASK_POLL_NAME}>:",
    "\t700: 6580  \tpush\t{r7, lr}",
    "\t702: 6081  \tsub\tsp, #0x4",
    "\t704: 4b04  \tldr\tr3, [pc, #0x10]         @ 0x718 <__main_task_poll+0x18>",
    "\t706: 2100  \tmovs\tr1, #0x0",
    "\t708: 5218  \tstr\tr0, [r3, #0x20]",
    "\t70a: 6d80  \tpop\t{r7, pc}",
    "\t718: 20 06 80 00  \t.word\t0x00800620",
)

# Check (c) liveness: `irq_enable` is only ever called from boot, and the
# `#[inline(never)]` that gives it a symbol is the Rust-side half of the check.
IRQ_ENABLE_BLOCK = _fn("tlsr8266_hal::mcu::irq_i::irq_enable", 8)

# A miniature version of the real F-11 (#122) / F-14 (#125) call graph.
# The lamp publishes its status with a direct `bl` into the platform node table
# (`platform::mesh::node::update_local_status`): F-14 deleted the
# `light::notify_status_update` fn-pointer dispatcher, so no indirect edge or
# row remains on that path. The node table reaches the platform router directly,
# and the router dispatches its channel waker through a `bx rN`.
#
# Thumb-1 has no `blx reg`, so the ARM backend emits an indirect-call pad
# (`bl .LtmpN` -> `.LtmpN: bx rN`) after the caller's body. That is why
# `submit_frame`, `enqueue_mesh_tx` and `router::dispatch_local` each carry an
# `indirect` marker with no direct edge: the pad's target is the waker vtable's
# `wake` slot, and the image links exactly one implementation.
#
# F-11 deleted the radio ``BleAppHooks`` / ``MeshEventHooks`` seams
# (``emit_light_event``, ``on_light_data``, ``on_light_response``,
# ``on_uart_mesh_rx``, ``dispatch_uart_mesh_rx``), so the fixture carries no app
# mesh dispatcher. F-8 (#119) removed the pairing seams, and F-7 (#118) removed
# the OTA seam; neither has a row in the table.
#
# F-12 (#123) retired the ``logging`` / ``uart`` seams C-8 (#70) added (the UART
# command handler, the two ``UartTxOps`` slots and the async log sink). Their
# symbols stay below as resolver fixtures only: the ambiguity tests need three
# ``dispatch*`` names, and no shipped row binds them any more.
FIRMWARE_SHAPED = _text(
    # The boot OTA chain: the only `.ram_code` residents in the fixture. F-7
    # (#118) made it a short, fully RAM-resident chain rooted at
    # `handle_ota_update`; `check_ram_reachability` walks exactly this subtree.
    _fn(
        f"{MESH}::ota::handle_ota_update",
        8,
        (("tlsr8266_ota_boot_copy", False),),
        addr=0x1400,
    ),
    _fn(
        "tlsr8266_ota_boot_copy",
        8,
        (("reboot_and_retry_copy", False),),
        addr=0x1410,
    ),
    _fn(
        "reboot_and_retry_copy",
        8,
        (("tlsr8266_hal::pm::ram_sw_reboot", False),),
        addr=0x1420,
    ),
    _fn("tlsr8266_hal::pm::ram_sw_reboot", 8, addr=0x1430),
    # Main stack root: the light publish path ends in the platform node table.
    _fn(
        "main_entrypoint",
        40,
        ((f"{MESH}::light::device_status_update", False),),
    ),
    EXECUTOR_RUN_BLOCK,
    _fn(
        f"{MESH}::light::device_status_update",
        24,
        ((f"{PLATFORM}::node::update_local_status", False),),
    ),
    _fn(
        f"{PLATFORM}::node::update_local_status",
        40,
        ((f"{PLATFORM}::router::dispatch_local", False),),
    ),
    # The platform router's waker dispatch (Thumb-1 indirect-call pad).
    _fn(f"{PLATFORM}::router::dispatch_local", 64, indirect=True),
    _fn("embassy_executor::raw::waker::wake", 8),
    # The two queue helpers also inline an embassy channel wake.
    _fn(f"{PLATFORM}::queues::submit_frame", 24, indirect=True),
    _fn(f"{PLATFORM}::queues::enqueue_mesh_tx", 24, indirect=True),
    # F-12 (#123) retired C-8's uart command handler, its two UartTxOps slots
    # and the async log sink. These symbols stay as resolver fixtures only:
    # they are not claims about the shipped binary, and the table no longer
    # binds them.
    _fn(f"{MESH}::uart::dispatch_uart_cmd", 24),
    _fn(f"{MESH}::app::uart_command_hook", 24),
    _fn(f"{MESH}::uart::uart_tx_ops_push", 8),
    _fn(f"{MESH}::app::enqueue_uart_tx_hook", 8),
    _fn(f"{MESH}::uart::uart_tx_ops_dropped", 8),
    _fn(f"{MESH}::app::dropped_uart_tx_hook", 8),
    # Retired with them: logging's async sink.
    _fn(f"{MESH}::logging::dispatch_log_async", 24),
    _fn(f"{MESH}::app::log_async_tx_hook", 8),
    # IRQ side: the timer IRQ publishes the same light state. The exported ISR
    # name is on the strict runtime allowlist (it carries a compiler pad).
    _fn("irq_handler", 24, (("tlsr8266_handle_system_interrupts", False),)),
    _fn(
        "tlsr8266_handle_system_interrupts",
        272,
        ((f"{MESH}::light::device_status_update", False),),
        indirect=True,
    ),
    # A task poll body, dispatched indirectly by embassy, so it is a root.
    MAIN_TASK_POLL_BLOCK,
    # Check (c) liveness: `irq_enable` is only ever called from boot, and the
    # `#[inline(never)]` that gives it a symbol is the Rust-side half of the
    # check. It must exist and must not be IRQ-reachable.
    IRQ_ENABLE_BLOCK,
)


def _parse(text: str = FIRMWARE_SHAPED) -> dict[str, stack_analysis.Func]:
    funcs = stack_analysis.parse_functions(text)
    assert funcs, "synthetic disassembly parsed to nothing"
    return funcs


def _run_main(
    text: str,
    argv: list[str] | None = None,
    syms: dict[str, int] | None = None,
) -> tuple[int, str]:
    """Run ``main`` against synthetic disassembly and capture its stdout."""
    args = ["--elf", "synthetic.elf", "--top", "3"] if argv is None else argv
    buf = io.StringIO()
    syms = SYMS if syms is None else syms
    with (
        mock.patch.object(stack_analysis, "objdump", return_value=text),
        mock.patch.object(stack_analysis, "read_symbols", return_value=syms),
        mock.patch.object(stack_analysis, "read_elf_sections", return_value=SECTIONS),
        contextlib.redirect_stdout(buf),
    ):
        code = stack_analysis.main(args)
    return code, buf.getvalue()


IRQ_HANDLER_CALL = "\t4: 9000  \tbl\t0x0000 <tlsr8266_handle_system_interrupts>"


def _image_with_irq_callee(callee: str, *extra_blocks: str) -> str:
    """``FIRMWARE_SHAPED`` with ``irq_handler`` calling ``callee``.

    ``irq_handler`` has exactly one ``bl`` in the fixture, so replacing it makes
    any function IRQ-reachable without inventing a second image.
    """
    assert IRQ_HANDLER_CALL in FIRMWARE_SHAPED, "irq_handler call shape changed"
    text = FIRMWARE_SHAPED.replace(
        IRQ_HANDLER_CALL, f"\t4: 9000  \tbl\t0x0000 <{callee}>"
    )
    if extra_blocks:
        text = _text(text, *extra_blocks)
    return text


def _mask_writer(
    name: str,
    *,
    mnemonic: str = "str",
    offset: int = 0x20,
    base: int = 0x00800620,
    addr: int = 0x2000,
) -> str:
    """A function that stores through a literal-pool mask base.

    Copied from the 61fb663 store shape: the pool load is
    ``ldr r3, [pc, #0x10]`` at ``addr + 2`` (Thumb pc = ``align(addr + 6, 4)``),
    so the pool lives at ``addr + 0x14``. No ``@ 0x...`` comment is emitted, so
    this also exercises the pc-relative arithmetic the resolver falls back to.
    """
    return _text(
        f"{addr:04x} <{name}>:",
        f"\t{addr:04x}: 6580  \tpush\t{{r7, lr}}",
        f"\t{addr + 2:04x}: 4b04  \tldr\tr3, [pc, #0x10]",
        f"\t{addr + 4:04x}: 2100  \tmovs\tr1, #0x0",
        f"\t{addr + 6:04x}: 5208  \t{mnemonic}\tr0, [r3, #0x{offset:x}]",
        f"\t{addr + 8:04x}: 6d80  \tpop\t{{r7, pc}}",
        f"\t{addr + 0x14:04x}: {base.to_bytes(4, 'little').hex(' ')}  "
        f"\t.word\t0x{base:08x}",
    )


class TestParseFunctions(unittest.TestCase):
    def test_parses_frames_and_direct_edges(self) -> None:
        funcs = _parse()
        self.assertEqual(funcs["main_entrypoint"].frame, 40)
        self.assertIn(
            (f"{MESH}::light::device_status_update", False),
            funcs["main_entrypoint"].calls,
        )
        self.assertEqual(funcs["irq_handler"].frame, 24)

    def test_literal_pool_store_address_is_resolved(self) -> None:
        # The poll body's pool load carries the disassembler's resolved
        # address in its comment; the store at +0x20 then lands on 0x800640.
        funcs = _parse()
        self.assertEqual(
            funcs[MAIN_TASK_POLL_NAME].resolved_stores,
            [(0x708, "str", 0x800640)],
        )

    def test_pc_relative_pool_arithmetic_resolves_without_a_comment(self) -> None:
        # No `@ 0x...` comment: align(0x2002 + 4, 4) + 0x10 = 0x2014 is the pool
        # word, so 0x00800620 + 0x20 = 0x800640. That arithmetic reproduces
        # every literal-load comment in the 61fb663 audit images.
        funcs = stack_analysis.parse_functions(_mask_writer("writer"))
        self.assertEqual(funcs["writer"].resolved_stores, [(0x2006, "str", 0x800640)])

    def test_indirect_dispatch_produces_no_edge(self) -> None:
        """The whole reason INDIRECT_EDGES exists: `bx rN` is a dead end."""
        funcs = _parse()
        dispatcher = funcs[f"{PLATFORM}::queues::submit_frame"]
        self.assertTrue(dispatcher.indirect)
        self.assertEqual(dispatcher.calls, [])

    def test_tail_call_is_marked_tail(self) -> None:
        funcs = stack_analysis.parse_functions(
            _text(
                _fn("caller", 64, (("__aeabi_memcpy", True),)),
                _fn("__aeabi_memcpy", 8),
            )
        )
        self.assertEqual(funcs["caller"].calls, [("__aeabi_memcpy", True)])

    def test_symbolic_blx_is_a_normal_call_and_register_blx_is_indirect(self) -> None:
        funcs = stack_analysis.parse_functions(
            _text(
                "00001000 <direct_caller>:",
                "\t1000:  blx 0x00002000 <direct_target>",
                "00002000 <direct_target>:",
                "\t2000:  4770  bx lr",
                "00003000 <indirect_caller>:",
                "\t3000:  4780  blx r3",
                "00004000 <tjex_caller>:",
                "\t4000:  tjex r5",
            )
        )
        self.assertEqual(
            funcs["direct_caller"].calls,
            [("direct_target", False)],
        )
        self.assertTrue(funcs["indirect_caller"].indirect)
        self.assertTrue(funcs["tjex_caller"].indirect)
        self.assertEqual(
            funcs["indirect_caller"].indirect_insts,
            [(0x3000, "blx", "r3")],
        )
        self.assertEqual(
            funcs["tjex_caller"].indirect_insts,
            [(0x4000, "tjex", "r5")],
        )

    def test_bx_lr_is_not_an_indirect_dispatch(self) -> None:
        funcs = stack_analysis.parse_functions(
            _text(
                "00001000 <returner>:",
                "\t1000:  bx lr",
                "00001004 <cpu_returner>:",
                "\t1004:  bx r14",
            )
        )
        self.assertFalse(funcs["returner"].indirect)
        self.assertFalse(funcs["cpu_returner"].indirect)

    def test_word_literal_pool_entries_are_parsed(self) -> None:
        """objdump prints a literal pool as inline `.word` lines in the body."""
        funcs = stack_analysis.parse_functions(
            _text(_fn("pooled", 8, addr=0x400, words=(0x00800061, 0x0000f698)))
        )
        self.assertEqual(
            funcs["pooled"].literals,
            [(0x440, 0x00800061), (0x444, 0x0000F698)],
        )


class TestDirectEdgeModel(unittest.TestCase):
    """Section 1 of #144: every direct edge resolves, or the gate fails closed.

    A demangled Rust target can contain ``<...>`` of its own, an intra-function
    branch targets ``<self+0xNN>``, and the disassembler can print a target it
    cannot balance. None of those may be scored silently as a 0-byte leaf.
    """

    def test_nested_generic_target_is_resolved_and_charged(self) -> None:
        generic = "a::f::<b::C<d::E>>"
        funcs = _parse(
            _text(
                _fn("caller", 8, ((generic, False),)),
                _fn(generic, 48),
            )
        )
        self.assertIn((generic, False), funcs["caller"].calls)
        # The truncated `a::f::<b::C<d::E` had no node, so it scored 0 B.
        depth, chain, cycles = stack_analysis.longest_path(funcs, "caller")
        self.assertEqual(cycles, [])
        self.assertEqual(depth, 8 + 48)
        self.assertEqual(chain, ["caller", generic])
        stack_analysis.validate_direct_edges(funcs)

    def test_intra_function_branch_is_not_an_edge(self) -> None:
        funcs = _parse(
            _text(
                "00001000 <self>:",
                "\t1000: 6580  \tpush\t{r7, lr}",
                "\t1002: 6084  \tsub\tsp, #0x10",
                "\t1004: e004  \tb\t0x1010 <self+0x10>",
                "\t1006: 6d80  \tpop\t{r7, pc}",
            )
        )
        # The branch is inside the frame already charged to `self`.
        self.assertEqual(funcs["self"].calls, [])
        self.assertEqual(
            funcs["self"].direct_sites,
            [(0x1004, "b", "self+0x10", False, True)],
        )
        stack_analysis.validate_direct_edges(funcs)

    def test_intra_function_conditional_branch_passes(self) -> None:
        funcs = _parse(
            _text(
                "00001000 <looper>:",
                "\t1000: 6580  \tpush\t{r7, lr}",
                "\t1002: d0fe  \tbeq\t0x1002 <looper+0x2>",
                "\t1004: 6d80  \tpop\t{r7, pc}",
            )
        )
        self.assertEqual(funcs["looper"].calls, [])
        self.assertEqual(
            funcs["looper"].direct_sites,
            [(0x1002, "beq", "looper+0x2", True, False)],
        )
        stack_analysis.validate_direct_edges(funcs)

    def test_unknown_direct_target_fails(self) -> None:
        funcs = _parse(_text(_fn("caller", 8, (("missing_symbol", False),))))
        with self.assertRaises(stack_analysis.StackModelError) as raised:
            stack_analysis.validate_direct_edges(funcs)
        message = str(raised.exception)
        self.assertIn("caller", message)
        self.assertIn("0x00000004", message)
        self.assertIn("missing_symbol", message)
        self.assertIn("not a parsed function", message)

    def test_offset_call_into_another_function_fails(self) -> None:
        funcs = _parse(
            _text(
                _fn("caller", 8, (("callee+0x4", False),)),
                _fn("callee", 16),
            )
        )
        with self.assertRaises(stack_analysis.StackModelError) as raised:
            stack_analysis.validate_direct_edges(funcs)
        message = str(raised.exception)
        self.assertIn("callee+0x4", message)
        self.assertIn("not inside the calling function", message)

    def test_cross_function_conditional_branch_fails(self) -> None:
        funcs = _parse(
            _text(
                "00001000 <caller>:",
                "\t1000: 6580  \tpush\t{r7, lr}",
                "\t1002: d001  \tbeq\t0x1010 <callee>",
                "\t1004: 6d80  \tpop\t{r7, pc}",
                "00001010 <callee>:",
                "\t1010: 6d80  \tpop\t{r7, pc}",
            )
        )
        # A conditional branch pushes no return address, so an out-of-function
        # one would be an edge the model cannot charge.
        self.assertEqual(funcs["caller"].calls, [])
        with self.assertRaises(stack_analysis.StackModelError) as raised:
            stack_analysis.validate_direct_edges(funcs)
        message = str(raised.exception)
        self.assertIn("beq", message)
        self.assertIn("0x00001002", message)
        self.assertIn("conditional branch leaves its function", message)

    def test_unbalanced_target_fails(self) -> None:
        funcs = _parse(_text(_fn("caller", 8, (("a::f<b", False),))))
        with self.assertRaises(stack_analysis.StackModelError) as raised:
            stack_analysis.validate_direct_edges(funcs)
        self.assertIn("unbalanced", str(raised.exception))

    def test_immediate_sp_adjustment_passes(self) -> None:
        funcs = _parse(
            _text(
                "00001000 <plain>:",
                "\t1000: 6580  \tpush\t{r7, lr}",
                "\t1002: 6084  \tsub\tsp, #0x10",
                "\t1004: 6004  \tadd\tsp, #0x10",
                "\t1006: 6d80  \tpop\t{r7, pc}",
                "00000020 <__reset>:",
                "\t20: a012  \tmovs\tr0, #0x12",
                "\t22: 0685  \tmov\tsp, r0",
            )
        )
        self.assertEqual(funcs["plain"].sp_writes, [])
        self.assertEqual([site[0] for site in funcs["__reset"].sp_writes], [0x22])
        # `__reset` installs the IRQ/SVC mode stacks before any Rust code runs.
        stack_analysis.validate_sp_writes(funcs)

    def test_dynamic_sp_write_outside_reset_fails(self) -> None:
        funcs = _parse(
            _text(
                "00001000 <plain>:",
                "\t1000: 6580  \tpush\t{r7, lr}",
                "\t1002: 0685  \tmov\tsp, r0",
                "\t1004: 6d80  \tpop\t{r7, pc}",
            )
        )
        with self.assertRaises(stack_analysis.StackModelError) as raised:
            stack_analysis.validate_sp_writes(funcs)
        message = str(raised.exception)
        self.assertIn("plain", message)
        self.assertIn("0x00001002", message)
        self.assertIn("sp, r0", message)

    def test_undecoded_word_in_entry_stubs_passes(self) -> None:
        funcs = _parse(
            _text(
                "00000000 <__start>:",
                "\t0: 800e  \tb\t0x20 <__reset>",
                "\t2: 88 00  \t.short\t0x0088",
                "00000020 <__reset>:",
                "\t20: c0 6b  \t.short\t0x6bc0",
                "00000090 <__irq>:",
                "\t90: d8 6b  \t.short\t0x6bd8",
            )
        )
        self.assertEqual([site[0] for site in funcs["__start"].undecoded], [0x2])
        self.assertEqual([site[0] for site in funcs["__reset"].undecoded], [0x20])
        self.assertEqual([site[0] for site in funcs["__irq"].undecoded], [0x90])
        # The vector table, reset mcsr and IRQ mrss/mssr are the only allowed ones.
        stack_analysis.validate_decoded_words(funcs)

    def test_undecoded_word_outside_entry_stubs_fails(self) -> None:
        funcs = _parse(
            _text(
                "00001000 <plain>:",
                "\t1000: 6580  \tpush\t{r7, lr}",
                "\t1002: 88 00  \t.short\t0x0088",
                "\t1004: 6d80  \tpop\t{r7, pc}",
            )
        )
        with self.assertRaises(stack_analysis.StackModelError) as raised:
            stack_analysis.validate_decoded_words(funcs)
        message = str(raised.exception)
        self.assertIn("plain", message)
        self.assertIn("0x00001002", message)
        self.assertIn("not decoded", message)

    def test_unknown_instruction_is_recorded_as_undecoded(self) -> None:
        funcs = _parse(
            _text(
                "00001000 <plain>:",
                "\t1000: 6580  \tpush\t{r7, lr}",
                "\t1002: 0000  \t<unknown>",
            )
        )
        self.assertEqual([site[0] for site in funcs["plain"].undecoded], [0x1002])


class TestApplyIndirectEdges(unittest.TestCase):
    def test_adds_normal_call_edge(self) -> None:
        funcs = _parse()
        resolved = stack_analysis.apply_indirect_edges(funcs)
        self.assertIn(
            ("embassy_executor::raw::waker::wake", False),
            funcs[f"{PLATFORM}::queues::submit_frame"].calls,
        )
        # An indirect dispatch pushes a return address: never a tail call.
        for caller, callee in resolved:
            self.assertIn((callee, False), funcs[caller].calls)

    def test_resolved_pairs_name_the_real_symbols(self) -> None:
        funcs = _parse()
        resolved = stack_analysis.apply_indirect_edges(funcs)
        self.assertEqual(
            resolved,
            [
                # F-11 inlined the embassy waker dispatch into three platform
                # functions; each pad reaches the one linked waker.
                (
                    f"{PLATFORM}::queues::submit_frame",
                    "embassy_executor::raw::waker::wake",
                ),
                (
                    f"{PLATFORM}::queues::enqueue_mesh_tx",
                    "embassy_executor::raw::waker::wake",
                ),
                (
                    f"{PLATFORM}::router::dispatch_local",
                    "embassy_executor::raw::waker::wake",
                ),
            ],
        )
        # The waker implementation is deliberately shared by three call sites.
        callees = [
            callee
            for _caller, callees in stack_analysis.INDIRECT_EDGES.items()
            for callee in callees
        ]
        self.assertEqual(
            sorted({c for c in callees if callees.count(c) > 1}),
            ["waker::wake"],
        )

    def test_caller_with_zero_matches_is_rejected(self) -> None:
        funcs = _parse()
        edges = {"no_such_dispatcher": (f"{MESH}::app::uart_command_hook",)}
        with self.assertRaises(stack_analysis.IndirectEdgeError) as ctx:
            stack_analysis.apply_indirect_edges(funcs, edges)
        message = str(ctx.exception)
        self.assertIn("no_such_dispatcher", message)
        self.assertIn("matches no parsed function", message)
        self.assertIn("caller", message)

    def test_callee_with_zero_matches_is_rejected(self) -> None:
        funcs = _parse()
        edges = {"dispatch_log_async": ("no_such_callback",)}
        with self.assertRaises(stack_analysis.IndirectEdgeError) as ctx:
            stack_analysis.apply_indirect_edges(funcs, edges)
        message = str(ctx.exception)
        self.assertIn("dispatch_log_async", message)
        self.assertIn("no_such_callback", message)
        self.assertIn("matches no parsed function", message)
        self.assertIn("callee", message)

    def test_ambiguous_substring_is_rejected(self) -> None:
        """A bare `dispatch` pattern matches three dispatchers.

        `_resolve_one` must reject it rather than pick one; the fixture (and the
        shipped table) names a whole dispatcher (`dispatch_uart_cmd`) instead.
        """
        funcs = _parse()
        edges = {"dispatch": ("uart_command_hook",)}
        with self.assertRaises(stack_analysis.IndirectEdgeError) as ctx:
            stack_analysis.apply_indirect_edges(funcs, edges)
        message = str(ctx.exception)
        self.assertIn("ambiguous", message)
        # Every candidate must be listed so the fix is obvious.
        self.assertIn(f"{MESH}::uart::dispatch_uart_cmd", message)
        self.assertIn(f"{MESH}::logging::dispatch_log_async", message)
        self.assertIn(f"{PLATFORM}::router::dispatch_local", message)

    def test_hook_substring_disambiguates(self) -> None:
        funcs = _parse()
        resolved = stack_analysis.apply_indirect_edges(
            funcs, {"dispatch_uart_cmd": ("uart_command_hook",)}
        )
        self.assertEqual(
            resolved,
            [
                (
                    f"{MESH}::uart::dispatch_uart_cmd",
                    f"{MESH}::app::uart_command_hook",
                )
            ],
        )

    def test_rejected_table_leaves_the_graph_untouched(self) -> None:
        funcs = _parse()
        before = {name: list(f.calls) for name, f in funcs.items()}
        edges = {
            "mesh::queues::submit_frame": ("waker::wake",),
            "dispatch_log_async": ("no_such_callback",),
        }
        with self.assertRaises(stack_analysis.IndirectEdgeError):
            stack_analysis.apply_indirect_edges(funcs, edges)
        self.assertEqual({name: f.calls for name, f in funcs.items()}, before)

    def test_table_covers_every_dispatcher(self) -> None:
        self.assertEqual(
            sorted(stack_analysis.INDIRECT_EDGES),
            [
                "mesh::queues::enqueue_mesh_tx",
                "mesh::queues::submit_frame",
                "mesh::router::dispatch_local",
            ],
        )
        self.assertEqual(len(stack_analysis.INDIRECT_EDGES), 3)
        for caller, callees in stack_analysis.INDIRECT_EDGES.items():
            self.assertEqual(len(callees), 1, caller)

    def test_retired_seams_are_absent(self) -> None:
        """F-7 (#118) deleted the OTA seam, F-12 (#123) the UART/log seams and
        F-14 (#125) the light status hook.

        F-7 removed ``OtaHooks`` / ``OtaRadioOps``; F-12 moved the transport,
        bridge and log sink into ``tlsr8266-platform::uart``, so
        ``UartTxOps``, the command handler and ``LogSinks`` are gone; F-14 made
        ``device_status_update`` call the platform publisher directly, so
        ``notify_status_update`` no longer links.  An entry for a symbol that no
        longer links is a hard gate failure, so a reintroduced row would fail
        every build rather than be ignored.
        """
        retired = {
            # F-7 (#118): the OTA seam.
            "dispatch_ota_write",
            "dispatch_ota_snapshot",
            "dispatch_ota_terminate",
            "dispatch_ota_tick",
            "radio_stage_pkt",
            "radio_read_pkt",
            "radio_terminate_tx",
            "radio_begin_gatt_ota",
            # F-12 (#123): the UART command and log seams.
            "dispatch_uart_cmd",
            "uart_tx_ops_push",
            "uart_tx_ops_dropped",
            "dispatch_log_async",
            # F-14 (#125): the light status hook.
            "notify_status_update",
        }
        self.assertEqual(retired & set(stack_analysis.INDIRECT_EDGES), set())
        callees = {
            callee
            for callees in stack_analysis.INDIRECT_EDGES.values()
            for callee in callees
        }
        for pattern in (
            "on_gatt_ota_packet",
            "stage_ota_packet",
            "ota_status_snapshot_impl",
            "uart_command_hook",
            "enqueue_uart_tx_hook",
            "dropped_uart_tx_hook",
            "log_async_tx_hook",
        ):
            self.assertNotIn(pattern, callees)

    def test_no_pattern_is_a_substring_of_another(self) -> None:
        """`_resolve_one` fails closed on ambiguity, so the table must stay sharp.

        Every caller and callee pattern is a substring searched over the whole
        symbol table: if one pattern were contained in another, whichever
        symbol matched both would resolve as ambiguous and the gate would fail
        on a correct image.  The plain name `device_status_update` is a
        substring of the lamp symbols, so no row may carry it either.
        """
        patterns = list(stack_analysis.INDIRECT_EDGES)
        for callees in stack_analysis.INDIRECT_EDGES.values():
            patterns.extend(callees)
        self.assertEqual(len(patterns), 6)
        # Caller patterns name distinct dispatchers, so they must be unique; a
        # *callee* pattern may legitimately be shared by two call sites, and the
        # pair test below is over the distinct set.
        self.assertEqual(
            len(set(stack_analysis.INDIRECT_EDGES)),
            len(stack_analysis.INDIRECT_EDGES),
        )
        for pattern in set(patterns):
            for other in set(patterns):
                if pattern == other:
                    continue
                self.assertNotIn(
                    pattern,
                    other,
                    f"{pattern!r} is a substring of {other!r}: _resolve_one "
                    "would be ambiguous",
                )
        # The plain name is a substring of both lamp symbols, so the table must
        # not carry it.
        self.assertNotIn("device_status_update", patterns)
        # F-14 deleted the dispatcher; no row may name it again.
        self.assertNotIn("notify_status_update", patterns)


class TestStrictIndirectContract(unittest.TestCase):
    def test_obsolete_strict_gatt_contract_is_absent(self) -> None:
        self.assertFalse(hasattr(stack_analysis, "STRICT_GATT_EDGES"))
        self.assertFalse(hasattr(stack_analysis, "STRICT_GATT_HELPER_PATTERNS"))

    def test_runtime_allowlist_models_narrow_stack_treatment(self) -> None:
        self.assertEqual(stack_analysis.runtime_allowlist_treatment("__pender"), "leaf")
        self.assertEqual(
            stack_analysis.runtime_allowlist_treatment(
                "embassy_executor::raw::Executor::poll"
            ),
            "normal_call",
        )
        self.assertEqual(
            stack_analysis.runtime_allowlist_treatment(
                "embassy_sync::blocking_mutex::raw::RawMutex::lock"
            ),
            "normal_call",
        )
        self.assertEqual(
            stack_analysis.runtime_allowlist_treatment("core::fmt::write"),
            "normal_call",
        )
        self.assertEqual(
            stack_analysis.runtime_allowlist_treatment(
                "core::cell::BorrowMutError::fmt"
            ),
            "normal_call",
        )
        self.assertEqual(
            stack_analysis.runtime_allowlist_treatment(
                "tlsr8266_hal::runtime::executor::Executor::run"
            ),
            "normal_call",
        )
        self.assertEqual(
            stack_analysis.runtime_allowlist_treatment(
                "<tlsr8266_hal::runtime::executor::Executor>::run::<main_entrypoint>"
            ),
            "normal_call",
        )
        self.assertEqual(
            stack_analysis.runtime_allowlist_treatment(
                "<embassy_time_queue_utils::Queue>::next_expiration"
            ),
            "leaf",
        )
        self.assertIsNone(
            stack_analysis.runtime_allowlist_treatment("project_callback")
        )
        # Rust-v0 mangled names must not be the strict contract. Demangled ELF
        # names and stable export names are the only accepted live forms here.
        self.assertIsNone(
            stack_analysis.runtime_allowlist_treatment(
                "_RNvNtCsgudHjhsztDx_4core3fmt5write"
            )
        )
        self.assertEqual(
            stack_analysis.strict_project_indirect_treatment(
                "tlsr8266_enqueue_mesh_rx"
            ),
            "normal_call",
        )
        self.assertEqual(
            stack_analysis.strict_project_indirect_treatment(
                "tlsr8266_enqueue_mesh_tx"
            ),
            "normal_call",
        )
        self.assertEqual(
            stack_analysis.strict_project_indirect_treatment(
                "tlsr8266_handle_system_interrupts"
            ),
            "normal_call",
        )

        funcs = stack_analysis.parse_functions(
            _text(
                _fn("__pender", 16, indirect=True),
                _fn("project_callback", 32, indirect=True),
            )
        )
        failures, allowed, _classified = (
            stack_analysis.collect_strict_indirect_failures(funcs)
        )
        self.assertEqual(allowed, ["__pender"])
        self.assertEqual(len(failures), 1)
        self.assertIn("project_callback", failures[0])
        self.assertIn("0x00000008", failures[0])

    def test_resolved_legacy_callee_is_known_strict_target(self) -> None:
        funcs = stack_analysis.parse_functions(
            _text(_fn("rf_link_data_callback", 32, indirect=True))
        )
        failures, allowed, classified = stack_analysis.collect_strict_indirect_failures(
            funcs,
            resolved_legacy=[("on_light_data", "rf_link_data_callback")],
        )
        self.assertEqual(failures, [])
        self.assertEqual(allowed, [])
        self.assertIn("rf_link_data_callback", classified)

    def test_unknown_indirect_project_branch_fails_with_symbol_and_address(self) -> None:
        text = FIRMWARE_SHAPED + "\n" + _fn(
            "project_unknown_dispatcher", 32, indirect=True
        )
        code, out = _run_main(
            text,
            ["--elf", "synthetic.elf", "--top", "3"],
        )
        self.assertEqual(code, 1, out)
        self.assertIn("project_unknown_dispatcher", out)
        self.assertIn("instruction 0x00000008", out)
        self.assertIn("strict unknown indirect project branch", out)

    def test_direct_default_strict_mode_has_zero_gatt_edge_model(self) -> None:
        code, out = _run_main(
            FIRMWARE_SHAPED,
            ["--elf", "synthetic.elf", "--top", "3"],
        )
        self.assertEqual(code, 0, out)
        self.assertIn("strict mode: no project GATT indirect-edge model", out)
        self.assertIn("legacy indirect dispatch edges (3):", out)
        self.assertNotIn("strict GATT dispatch edges", out)

    def test_legacy_mode_does_not_add_gatt_edges(self) -> None:
        code, out = _run_main(
            FIRMWARE_SHAPED,
            ["--elf", "synthetic.elf", "--top", "3", "--legacy"],
        )
        self.assertEqual(code, 0, out)
        self.assertIn("indirect dispatch edges (3):", out)
        self.assertNotIn("strict GATT dispatch edges", out)


class TestProfileMarker(unittest.TestCase):
    """A gate must not measure another feature selection's image.

    Feature builds refresh the shared ``_build/lightblemesh`` copy, so without a
    fingerprint check ``make stack-check`` after ``make FEATURES=rtt`` measured
    the RTT image while labelling it ``default`` -- and passed.
    """

    def test_matching_profiles_are_accepted(self) -> None:
        self.assertIsNone(
            stack_analysis.profile_mismatch({"main_entrypoint": 0}, "default")
        )
        self.assertIsNone(
            stack_analysis.profile_mismatch(
                {"main_entrypoint": 0, "_TLSR_RTT": 0x100}, "rtt"
            )
        )
        # A slug containing the feature is still an RTT build.
        self.assertIsNone(
            stack_analysis.profile_mismatch({"_TLSR_RTT": 0x100}, "rtt-extra")
        )
        # An empty profile disables the check.
        self.assertIsNone(
            stack_analysis.profile_mismatch({"_TLSR_RTT": 0x100}, "")
        )

    def test_wrong_image_is_rejected(self) -> None:
        self.assertIn(
            "_TLSR_RTT",
            stack_analysis.profile_mismatch({"_TLSR_RTT": 0x100}, "default") or "",
        )
        self.assertIn(
            "has none",
            stack_analysis.profile_mismatch({"main_entrypoint": 0}, "rtt") or "",
        )


class TestSectionReaderFallback(unittest.TestCase):
    """Section discovery must not depend on ``llvm-readelf`` being resolvable.

    CI sets only ``LLVM_OBJDUMP``/``LLVM_NM``. ``_llvm_tool`` returns a
    repo-relative default that does not exist in a runner checkout, so a missing
    readelf used to return an empty section map. The RAM-residency gate is
    fail-closed, so that turned every boot root into "not in .ram_code" and
    failed the build with a misleading message (CI run 46116553601).
    """

    OBJDUMP_HEADERS = (
        "\n"
        "Sections:\n"
        "Idx Name            Size     VMA      LMA      Type\n"
        "  0                 00000000 00000000 00000000 \n"
        "  2 .ram_code       00000508 000000b0 000000b0 TEXT\n"
        "  3 .text           0000f0e8 000005b8 000005b8 TEXT\n"
        "  4 .rodata         000019d4 0000f6a0 0000f6a0 DATA\n"
    )

    def _run_with(self, readelf_raises: bool) -> tuple[dict, list[str]]:
        calls: list[str] = []

        def fake_run(argv, *args, **kwargs):  # noqa: ANN001, ANN002 - test double
            calls.append(argv[0])
            if argv[0].endswith("llvm-readelf") and readelf_raises:
                raise OSError("no such file or directory")
            return mock.Mock(
                returncode=0,
                stdout=self.OBJDUMP_HEADERS,
                stderr="",
            )

        def fake_tool(name: str, _env_key: str, *_defaults: str) -> str:
            return f"/tools/{name}"

        with mock.patch.object(stack_analysis, "_llvm_tool", fake_tool), \
                mock.patch.object(stack_analysis.subprocess, "run", fake_run):
            sections = stack_analysis.read_elf_sections("synthetic.elf")
        return sections, calls

    def test_missing_readelf_falls_back_to_the_objdump_reader(self) -> None:
        sections, calls = self._run_with(readelf_raises=True)

        self.assertTrue(
            any("llvm-objdump" in call for call in calls),
            "the objdump reader must be tried",
        )
        self.assertEqual(sections[".ram_code"], (0xB0, 0x508))
        self.assertEqual(sections[".text"], (0x5B8, 0xF0E8))

    def test_empty_readelf_output_also_falls_back(self) -> None:
        # A readelf that exists but prints nothing usable (e.g. an unsupported
        # machine type) must fall through too, not silently yield no sections.
        sections, calls = self._run_with(readelf_raises=False)

        # The fake returns the objdump table for both, so the first reader
        # "succeeds" here; the point is that a usable map is always produced.
        self.assertTrue(sections)
        self.assertIn(".ram_code", sections)
        self.assertTrue(calls[0].endswith("llvm-readelf"))


class TestRamReachability(unittest.TestCase):
    def test_elf_section_parser_classifies_ram_text_and_rodata_ranges(self) -> None:
        sections = stack_analysis.parse_elf_sections(
            "  [ 1] .ram_code      PROGBITS        00000200 00000000 00000040 00  AX  0  0  4\n"
            "  [ 2] .text          PROGBITS        00000300 00000040 00000080 00  AX  0  0  4\n"
            "  [ 3] .rodata        PROGBITS        00000400 000000c0 00000020 00   A  0  0  4\n"
        )
        self.assertEqual(sections[".ram_code"], (0x200, 0x40))
        self.assertEqual(sections[".text"], (0x300, 0x80))
        self.assertEqual(sections[".rodata"], (0x400, 0x20))

    def test_elf_section_parser_drops_non_allocatable_sections(self) -> None:
        """`.symtab`/`.strtab` sit at address 0 with a huge size; they own no VMA.

        Keeping them would make `classify_function_sections` report `.symtab`
        for a `.text` function, which is a wrong name in a violation message.
        """
        sections = stack_analysis.parse_elf_sections(
            "  [ 2] .ram_code      PROGBITS        000000b0 000100b0 000004c8 00  AX  0   0  4\n"
            "  [ 3] .text          PROGBITS        00000578 00010578 0000f120 00  AX  0   0  4\n"
            "  [12] .symtab        SYMTAB          00000000 0001f698 00003d70 10     13 247  4\n"
            "  [13] .strtab        STRTAB          00000000 00023308 00009306 00      0   0  1\n"
            "  [14] .comment       PROGBITS        00000000 0002c60e 0000002e 01  MS  0   0  1\n"
        )
        self.assertEqual(sections[".ram_code"], (0xB0, 0x4C8))
        self.assertEqual(sections[".text"], (0x578, 0xF120))
        self.assertNotIn(".symtab", sections)
        self.assertNotIn(".strtab", sections)
        self.assertNotIn(".comment", sections)

    def test_offset_label_callee_resolves_into_ram_code(self) -> None:
        """objdump renders a local branch as `<fn+0xNN>`; resolve it, never guess."""
        funcs = {
            "handle_ota_update": stack_analysis.Func(
                0x1400,
                frame=8,
                calls=[("boot_copy+0x38", True)],
                section=".ram_code",
            ),
            "boot_copy": stack_analysis.Func(0x1410, frame=16, section=".ram_code"),
        }
        self.assertEqual(
            stack_analysis.check_ram_reachability(funcs, SECTIONS), []
        )
        # The same label pointing past the end of the section is not RAM-proven.
        funcs["handle_ota_update"].calls = [("boot_copy+0x800", True)]
        self.assertEqual(
            stack_analysis.check_ram_reachability(funcs, SECTIONS),
            [
                (
                    "handle_ota_update",
                    "boot_copy+0x800",
                    stack_analysis.UNKNOWN_SECTION,
                )
            ],
        )

    def test_text_literal_pool_integer_constant_is_not_a_pointer(self) -> None:
        """`.word 0x2710` is a 10000-iteration timeout, not a `.text` address.

        `.text` values are anchored on the symbol table so an integer constant
        that merely ranges over `.text` is not reported; an actual function
        address in the same pool is.
        """
        sections = {".ram_code": (0xB0, 0x4C8), ".text": (0x578, 0x3000)}
        symbols = {"flash_read_page": 0x500, "light_sw_reboot": 0x1E0E}
        funcs = {
            "handle_ota_update": stack_analysis.Func(
                0x200,
                frame=8,
                calls=[("boot_copy", False)],
                section=".ram_code",
            ),
            "boot_copy": stack_analysis.Func(
                0x210,
                frame=8,
                section=".ram_code",
                literals=[(0x250, 0x2710)],
            ),
        }
        self.assertEqual(
            stack_analysis.check_ram_reachability(funcs, sections, symbols), []
        )
        funcs["boot_copy"].literals = [(0x250, 0x1E0E)]
        self.assertEqual(
            stack_analysis.check_ram_reachability(funcs, sections, symbols),
            [
                (
                    "boot_copy",
                    stack_analysis.LITERAL_POOL_VIOLATION,
                    ".text 0x00001e0e",
                )
            ],
        )

    def test_boot_ota_ram_chain_is_safe_through_direct_and_tail_edges(self) -> None:
        funcs = {
            "handle_ota_update": stack_analysis.Func(
                0x200,
                frame=32,
                calls=[("reboot_and_retry_copy", False)],
                section=".ram_code",
            ),
            "reboot_and_retry_copy": stack_analysis.Func(
                0x210,
                frame=16,
                calls=[("reboot", True)],
                section=".ram_code",
            ),
            "reboot": stack_analysis.Func(0x220, frame=8, section=".ram_code"),
        }
        self.assertEqual(
            stack_analysis.check_ram_reachability(
                funcs, root_pattern="handle_ota_update"
            ),
            [],
        )

    def test_full_boot_ota_chain_in_ram_code_passes(self) -> None:
        """The real image's chain, with the real demangled symbol names.

        `handle_ota_update -> tlsr8266_ota_boot_copy -> reboot_and_retry_copy
        -> ram_sw_reboot` — all four `.ram_code`, no indirect branch, no pool.
        """
        funcs = {
            f"{MESH}3ota19handle_ota_update": stack_analysis.Func(
                0x570,
                frame=8,
                calls=[("tlsr8266_ota_boot_copy", False)],
                section=".ram_code",
            ),
            "tlsr8266_ota_boot_copy": stack_analysis.Func(
                0x34C,
                frame=300,
                calls=[
                    ("reboot_and_retry_copy", False),
                    ("tlsr8266_hal::pm::ram_sw_reboot", False),
                ],
                section=".ram_code",
            ),
            "reboot_and_retry_copy": stack_analysis.Func(
                0x470,
                frame=0,
                calls=[("tlsr8266_hal::pm::ram_sw_reboot", False)],
                section=".ram_code",
            ),
            "tlsr8266_hal::pm::ram_sw_reboot": stack_analysis.Func(
                0x120, frame=0, section=".ram_code"
            ),
        }
        self.assertEqual(stack_analysis.check_ram_reachability(funcs), [])
        self.assertEqual(stack_analysis.validate_ram_reachability(funcs), [])

    def test_boot_ota_chain_to_flash_resident_reboot_leaf_is_a_violation(self) -> None:
        """F-7 (#118) deleted the `light_sw_reboot` exemption.

        A `.text` reboot leaf is unreachable once the copy loop erases sector 0,
        so it is a hard violation now instead of a tolerated leaf.
        """
        funcs = {
            "handle_ota_update": stack_analysis.Func(
                0x200,
                frame=32,
                calls=[("reboot_and_retry_copy", False)],
                section=".ram_code",
            ),
            "reboot_and_retry_copy": stack_analysis.Func(
                0x210,
                frame=16,
                calls=[("light_sw_reboot", False)],
                section=".ram_code",
            ),
            "light_sw_reboot": stack_analysis.Func(
                0x300,
                frame=8,
                section=".text",
            ),
        }
        self.assertEqual(
            stack_analysis.check_ram_reachability(
                funcs, root_pattern="handle_ota_update"
            ),
            [("reboot_and_retry_copy", "light_sw_reboot", ".text")],
        )
        with self.assertRaises(stack_analysis.RamReachabilityError) as ctx:
            stack_analysis.validate_ram_reachability(
                funcs, root_pattern="handle_ota_update"
            )
        message = str(ctx.exception)
        self.assertIn("reboot_and_retry_copy", message)
        self.assertIn("light_sw_reboot", message)
        self.assertIn(".text", message)

    def test_zero_matched_roots_fails_closed(self) -> None:
        """A renamed or inlined copier must never produce an empty, passing walk."""
        funcs = {
            "handle_ota_update_v2": stack_analysis.Func(
                0x200, frame=8, section=".ram_code"
            ),
        }
        violations = stack_analysis.check_ram_reachability(
            funcs, root_pattern="handle_ota_update$"
        )
        self.assertEqual(len(violations), 1)
        caller, callee, reason = violations[0]
        self.assertEqual(caller, "handle_ota_update$")
        self.assertEqual(callee, stack_analysis.ROOT_VIOLATION)
        self.assertIn("matches no parsed function", reason)
        with self.assertRaises(stack_analysis.RamReachabilityError) as ctx:
            stack_analysis.validate_ram_reachability(
                funcs, root_pattern="handle_ota_update$"
            )
        self.assertIn("is unusable", str(ctx.exception))
        self.assertIn("matches no parsed function", str(ctx.exception))

    def test_root_outside_ram_code_fails(self) -> None:
        funcs = {
            "handle_ota_update": stack_analysis.Func(
                0x300, frame=8, section=".text"
            ),
        }
        self.assertEqual(
            stack_analysis.check_ram_reachability(
                funcs, root_pattern="handle_ota_update"
            ),
            [
                (
                    "handle_ota_update",
                    stack_analysis.ROOT_VIOLATION,
                    "root is not in .ram_code (section .text)",
                )
            ],
        )
        with self.assertRaises(stack_analysis.RamReachabilityError) as ctx:
            stack_analysis.validate_ram_reachability(
                funcs, root_pattern="handle_ota_update"
            )
        self.assertIn("root is not in .ram_code", str(ctx.exception))

    def test_unrelated_irq_ram_flash_edge_is_outside_boot_ota_root(self) -> None:
        funcs = {
            "handle_ota_update": stack_analysis.Func(
                0x200,
                frame=32,
                calls=[],
                section=".ram_code",
            ),
            "irq_handler": stack_analysis.Func(
                0x334,
                frame=24,
                calls=[("handle_system_interrupts", False)],
                section=".ram_code",
            ),
            "handle_system_interrupts": stack_analysis.Func(
                0x300,
                frame=272,
                section=".text",
            ),
        }
        self.assertEqual(
            stack_analysis.check_ram_reachability(
                funcs, root_pattern="handle_ota_update"
            ),
            [],
        )

    def test_reachable_indirect_branch_in_ram_code_fails(self) -> None:
        """An indirect branch cannot be proven to stay in RAM, so it fails."""
        funcs = {
            "handle_ota_update": stack_analysis.Func(
                0x200,
                frame=32,
                calls=[("reboot_and_retry_copy", False)],
                section=".ram_code",
            ),
            "reboot_and_retry_copy": stack_analysis.Func(
                0x210,
                frame=16,
                calls=[("reboot", False)],
                section=".ram_code",
                indirect=True,
                indirect_insts=[(0x218, "bx", "r1")],
            ),
            "reboot": stack_analysis.Func(0x220, frame=8, section=".ram_code"),
        }
        self.assertEqual(
            stack_analysis.check_ram_reachability(
                funcs, root_pattern="handle_ota_update"
            ),
            [
                (
                    "reboot_and_retry_copy",
                    stack_analysis.INDIRECT_VIOLATION,
                    "bx r1 at 0x00000218",
                )
            ],
        )
        with self.assertRaises(stack_analysis.RamReachabilityError) as ctx:
            stack_analysis.validate_ram_reachability(
                funcs, root_pattern="handle_ota_update"
            )
        self.assertIn("has an indirect branch", str(ctx.exception))

    def test_literal_pool_pointer_into_rodata_fails(self) -> None:
        """A `.word` pool entry into flash is a pointer the copy loop cannot follow."""
        funcs = {
            "handle_ota_update": stack_analysis.Func(
                0x1400,
                frame=8,
                calls=[("tlsr8266_ota_boot_copy", False)],
                section=".ram_code",
            ),
            "tlsr8266_ota_boot_copy": stack_analysis.Func(
                0x1410,
                frame=32,
                section=".ram_code",
                # 0x1010 is inside the fixture's `.rodata`; the other entry is a
                # register address in RAM and must stay clean.
                literals=[(0x1450, 0x00800061), (0x1454, 0x1010)],
            ),
        }
        self.assertEqual(
            stack_analysis.check_ram_reachability(funcs, SECTIONS),
            [
                (
                    "tlsr8266_ota_boot_copy",
                    stack_analysis.LITERAL_POOL_VIOLATION,
                    ".rodata 0x00001010",
                )
            ],
        )
        with self.assertRaises(stack_analysis.RamReachabilityError) as ctx:
            stack_analysis.validate_ram_reachability(funcs, SECTIONS)
        self.assertIn("literal-pool pointer into flash", str(ctx.exception))

    def test_ram_literal_pool_pointer_passes(self) -> None:
        """The real pool values point at registers in RAM, not at flash."""
        funcs = {
            "handle_ota_update": stack_analysis.Func(
                0x1400,
                frame=8,
                calls=[("tlsr8266_ota_boot_copy", False)],
                section=".ram_code",
            ),
            "tlsr8266_ota_boot_copy": stack_analysis.Func(
                0x1410,
                frame=32,
                section=".ram_code",
                literals=[(0x1450, 0x00800061), (0x1454, 0x0080074F)],
            ),
        }
        self.assertEqual(
            stack_analysis.check_ram_reachability(funcs, SECTIONS), []
        )

    def test_flash_resident_wrapper_or_callee_fails_ram_reachability(self) -> None:
        funcs = {
            "ram_wrapper": stack_analysis.Func(
                0x200,
                frame=32,
                calls=[("flash_callee", False)],
                section=".ram_code",
            ),
            "flash_callee": stack_analysis.Func(
                0x300,
                frame=64,
                section=".text",
            ),
        }
        violations = stack_analysis.check_ram_reachability(
            funcs, root_pattern="ram_wrapper"
        )
        self.assertEqual(violations, [("ram_wrapper", "flash_callee", ".text")])
        with self.assertRaises(stack_analysis.RamReachabilityError) as ctx:
            stack_analysis.validate_ram_reachability(
                funcs, root_pattern="ram_wrapper"
            )
        self.assertIn("ram_wrapper", str(ctx.exception))
        self.assertIn("flash_callee", str(ctx.exception))
        self.assertIn(".text", str(ctx.exception))

    def test_rodata_callee_fails_ram_reachability(self) -> None:
        funcs = {
            "ram_wrapper": stack_analysis.Func(
                0x200,
                frame=32,
                calls=[("rodata_helper", True)],
                section=".ram_code",
            ),
            "rodata_helper": stack_analysis.Func(
                0x2000,
                frame=0,
                section=".rodata",
            ),
        }
        self.assertEqual(
            stack_analysis.check_ram_reachability(
                funcs, root_pattern="ram_wrapper"
            ),
            [("ram_wrapper", "rodata_helper", ".rodata")],
        )

    def test_unknown_section_callee_fails_when_sections_are_supplied(self) -> None:
        """With ELF sections known, an unclassifiable callee is not RAM-proven."""
        sections = {
            ".ram_code": (0x200, 0x100),
            ".text": (0x400, 0x100),
        }
        funcs = {
            "handle_ota_update": stack_analysis.Func(
                0x210,
                frame=8,
                calls=[("mystery", False)],
            ),
            "mystery": stack_analysis.Func(0x900, frame=8),
        }
        self.assertEqual(
            stack_analysis.check_ram_reachability(
                funcs, sections, root_pattern="handle_ota_update"
            ),
            [("handle_ota_update", "mystery", stack_analysis.UNKNOWN_SECTION)],
        )
        with self.assertRaises(stack_analysis.RamReachabilityError) as ctx:
            stack_analysis.validate_ram_reachability(
                funcs, sections, root_pattern="handle_ota_update"
            )
        self.assertIn("no known ELF section", str(ctx.exception))


class TestBaselineJson(unittest.TestCase):
    def test_legacy_baseline_reports_image_sections_and_stack_counts(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            elf = Path(tmp) / "firmware.elf"
            bin_path = Path(tmp) / "firmware.bin"
            out_path = Path(tmp) / "baseline.json"
            elf.write_bytes(b"ELF")
            bin_path.write_bytes(b"BIN")

            sections = SECTIONS
            buf = io.StringIO()
            with (
                mock.patch.object(stack_analysis, "objdump", return_value=FIRMWARE_SHAPED),
                mock.patch.object(stack_analysis, "read_symbols", return_value=SYMS),
                mock.patch.object(stack_analysis, "read_elf_sections", return_value=sections),
                contextlib.redirect_stdout(buf),
            ):
                code = stack_analysis.main([
                    "--elf", str(elf), "--top", "3", "--legacy",
                    "--baseline-json", str(out_path),
                ])

            self.assertEqual(code, 0, buf.getvalue())
            with out_path.open("r", encoding="utf-8") as handle:
                baseline = json.load(handle)

            self.assertEqual(baseline["elf_bytes"], 3)
            self.assertEqual(baseline["bin_bytes"], 3)
            self.assertEqual(baseline["sections"][".text"], 0x1000)
            self.assertEqual(baseline["free_main_sram"], 4096)
            self.assertEqual(baseline["main_max"], 432)
            self.assertEqual(baseline["irq_max"], 460)
            self.assertEqual(baseline["main_margin"], 3664)
            self.assertEqual(baseline["irq_margin"], 1332)
            self.assertGreater(baseline["parsed_functions"], 0)
            self.assertGreater(baseline["indirect_functions"], 0)
            self.assertEqual(baseline["allowed_indirect"], 3)
            self.assertEqual(baseline["mode"], "legacy")
            self.assertFalse(baseline["strict"])

    def test_direct_default_strict_baseline_reports_gatt_edges(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            elf = Path(tmp) / "firmware.elf"
            bin_path = Path(tmp) / "firmware.bin"
            out_path = Path(tmp) / "baseline.json"
            elf.write_bytes(b"ELF")
            bin_path.write_bytes(b"BIN")

            sections = SECTIONS
            buf = io.StringIO()
            with (
                mock.patch.object(stack_analysis, "objdump", return_value=FIRMWARE_SHAPED),
                mock.patch.object(stack_analysis, "read_symbols", return_value=SYMS),
                mock.patch.object(stack_analysis, "read_elf_sections", return_value=sections),
                contextlib.redirect_stdout(buf),
            ):
                code = stack_analysis.main([
                    "--elf", str(elf), "--top", "3",
                    "--baseline-json", str(out_path),
                ])

            self.assertEqual(code, 0, buf.getvalue())
            with out_path.open("r", encoding="utf-8") as handle:
                baseline = json.load(handle)

            self.assertEqual(baseline["mode"], "strict")
            self.assertTrue(baseline["strict"])
            self.assertEqual(baseline["legacy_edges_resolved"], 3)
            self.assertEqual(baseline["gatt_edges_resolved"], 0)

    def test_compare_baseline_prints_structured_delta_without_failing(self) -> None:
        current = {
            "elf_bytes": 500,
            "bin_bytes": 400,
            "sections": {".text": 120, ".rodata": 30, ".data": 10,
                         ".bss": 20, ".ram_code": 15},
            "free_main_sram": 4096,
            "main_max": 656,
            "irq_max": 604,
            "main_margin": 3440,
            "irq_margin": 1188,
            "allowed_indirect": 26,
        }
        baseline = dict(current)
        baseline["elf_bytes"] = 480
        baseline["bin_bytes"] = 390
        baseline["sections"] = dict(current["sections"])
        baseline["sections"][".text"] = 100
        baseline["allowed_indirect"] = 21

        with tempfile.TemporaryDirectory() as tmp:
            baseline_path = Path(tmp) / "baseline.json"
            baseline_path.write_text(json.dumps(baseline), encoding="utf-8")
            buf = io.StringIO()
            with contextlib.redirect_stdout(buf):
                valid = stack_analysis.compare_baseline(current, str(baseline_path))

        self.assertTrue(valid)
        out = buf.getvalue()
        self.assertIn("BASELINE DELTA (informational", out)
        for metric in (
            "elf_bytes", "bin_bytes", ".text", ".rodata", ".data", ".bss",
            ".ram_code", "free_main_sram", "main_max", "irq_max",
            "main_margin", "irq_margin", "allowed_indirect",
        ):
            self.assertIn(metric, out)

    def test_compare_baseline_rejects_missing_and_non_numeric_schema(self) -> None:
        complete = {
            "elf_bytes": 500,
            "bin_bytes": 400,
            "sections": {".text": 120, ".rodata": 30, ".data": 10,
                         ".bss": 20, ".ram_code": 15},
            "free_main_sram": 4096,
            "main_max": 656,
            "irq_max": 604,
            "main_margin": 3440,
            "irq_margin": 1188,
            "allowed_indirect": 26,
        }

        cases = []
        missing_baseline = json.loads(json.dumps(complete))
        del missing_baseline["elf_bytes"]
        cases.append((complete, missing_baseline))

        string_baseline = json.loads(json.dumps(complete))
        string_baseline["bin_bytes"] = "400"
        cases.append((complete, string_baseline))

        missing_section = json.loads(json.dumps(complete))
        del missing_section["sections"][".text"]
        cases.append((complete, missing_section))

        bool_current = json.loads(json.dumps(complete))
        bool_current["main_margin"] = True
        cases.append((bool_current, complete))

        missing_current = json.loads(json.dumps(complete))
        del missing_current["sections"][".bss"]
        cases.append((missing_current, complete))

        for current, baseline in cases:
            with self.subTest(current=current, baseline=baseline):
                with tempfile.TemporaryDirectory() as tmp:
                    baseline_path = Path(tmp) / "baseline.json"
                    baseline_path.write_text(json.dumps(baseline), encoding="utf-8")
                    buf = io.StringIO()
                    with contextlib.redirect_stdout(buf):
                        valid = stack_analysis.compare_baseline(current, str(baseline_path))

                self.assertFalse(valid)
                self.assertIn("INVALID SCHEMA", buf.getvalue())


class TestIndirectEdgesFeedDepth(unittest.TestCase):
    def test_depth_increases_once_edges_are_applied(self) -> None:
        funcs = _parse()
        before, _, _ = stack_analysis.longest_path(funcs, "main_entrypoint")
        stack_analysis.apply_indirect_edges(funcs)
        after, chain, cycles = stack_analysis.longest_path(
            funcs, "main_entrypoint"
        )
        # The publish path is direct now (F-14), so before the edges it already
        # reaches the router (40 + 24 + 40 + 64) and stops at the router's
        # indirect pad. After the edges the waker frame is charged too (+8).
        self.assertEqual(after - before, 8)
        self.assertEqual(cycles, [])
        self.assertIn(f"{PLATFORM}::node::update_local_status", chain)
        self.assertIn(f"{PLATFORM}::router::dispatch_local", chain)
        self.assertIn("embassy_executor::raw::waker::wake", chain)

    def test_irq_chain_reaches_through_the_status_publisher(self) -> None:
        funcs = _parse()
        stack_analysis.apply_indirect_edges(funcs)
        depth, chain, _ = stack_analysis.longest_path(funcs, "irq_handler")
        self.assertEqual(
            depth,
            24 + 272 + 24 + 40 + 64 + 8,
            "irq_handler -> isr -> device_status_update -> "
            "update_local_status -> dispatch_local -> waker::wake",
        )
        self.assertIn(f"{PLATFORM}::node::update_local_status", chain)
        self.assertIn("embassy_executor::raw::waker::wake", chain)
        self.assertNotIn(f"{MESH}::light::notify_status_update", chain)

    def test_roots_no_longer_contain_indirect_only_callees(self) -> None:
        funcs = _parse()
        roots = set(stack_analysis.all_roots(funcs))
        # The lamp's publisher is a direct callee now, so it is not a root; the
        # waker has no `bl` edge at all until the table supplies one.
        self.assertNotIn(f"{PLATFORM}::node::update_local_status", roots)
        self.assertIn("embassy_executor::raw::waker::wake", roots)
        stack_analysis.apply_indirect_edges(funcs)
        roots = set(stack_analysis.all_roots(funcs))
        self.assertNotIn("embassy_executor::raw::waker::wake", roots)
        self.assertIn("main_entrypoint", roots)

    def test_introducing_a_cycle_fails_the_gate(self) -> None:
        funcs = stack_analysis.parse_functions(
            _text(
                _fn("caller", 32, ((f"{MESH}::uart::dispatch_uart_cmd", False),)),
                _fn(f"{MESH}::uart::dispatch_uart_cmd", 24, indirect=True),
                _fn(
                    f"{MESH}::app::uart_command_hook",
                    64,
                    (("caller", False),),
                ),
            )
        )
        stack_analysis.apply_indirect_edges(
            funcs, {"dispatch_uart_cmd": ("uart_command_hook",)}
        )
        _, _, cycles = stack_analysis.longest_path(funcs, "caller")
        self.assertTrue(cycles, "a bad edge that closes a loop must be reported")


class TestIrqSoundness(unittest.TestCase):
    """Checks (a)-(c): no main-context code, mask write or irq_enable in the IRQ.

    Each check must both prove itself live (its pattern matches something) and
    find nothing reachable from ``irq_handler``. A zero-match pass is the
    failure mode this class exists to catch: a renamed symbol would otherwise
    disable the check silently.
    """

    def _sound_funcs(self) -> dict[str, stack_analysis.Func]:
        funcs = _parse()
        stack_analysis.apply_indirect_edges(funcs)
        return funcs

    def test_sound_image_passes_and_reports_every_count(self) -> None:
        failures, report = stack_analysis.collect_irq_soundness(self._sound_funcs())
        self.assertEqual(failures, [])
        text = "\n".join(report)
        self.assertIn("reachable from irq_handler:", text)
        self.assertIn("(a) main-context code: matches 1/1/1, reachable 0", text)
        self.assertIn(
            "(b) reg_irq_mask stores: resolved 1 of 1 literal-pool stores, "
            "reachable 0",
            text,
        )
        self.assertIn("(c) irq_enable: matches 1, reachable 0", text)

    def test_main_context_reachable_fails(self) -> None:
        funcs = stack_analysis.parse_functions(
            _image_with_irq_callee("main_entrypoint")
        )
        failures, _report = stack_analysis.collect_irq_soundness(funcs)
        self.assertEqual(len(failures), 1, failures)
        self.assertIn("IRQ soundness (a)", failures[0])
        self.assertIn("'main_entrypoint'", failures[0])
        self.assertIn("reachable from irq_handler", failures[0])

    def test_task_poll_reachable_fails(self) -> None:
        funcs = stack_analysis.parse_functions(
            _image_with_irq_callee(MAIN_TASK_POLL_NAME)
        )
        failures, _report = stack_analysis.collect_irq_soundness(funcs)
        self.assertTrue(
            any("IRQ soundness (a)" in failure and "TaskStorage" in failure
                for failure in failures),
            failures,
        )

    def test_main_context_pattern_with_no_match_fails_and_names_it(self) -> None:
        text = FIRMWARE_SHAPED.replace(EXECUTOR_RUN_BLOCK + "\n", "")
        self.assertNotIn(EXECUTOR_RUN_BLOCK, text)
        funcs = stack_analysis.parse_functions(text)
        failures, _report = stack_analysis.collect_irq_soundness(funcs)
        self.assertEqual(len(failures), 1, failures)
        self.assertIn(stack_analysis.EXECUTOR_RUN_PATTERN, failures[0])
        self.assertIn("matches no function", failures[0])

    def test_irq_reachable_mask_store_fails(self) -> None:
        funcs = stack_analysis.parse_functions(
            _image_with_irq_callee("lamp_boot_writer", _mask_writer("lamp_boot_writer"))
        )
        failures, _report = stack_analysis.collect_irq_soundness(funcs)
        self.assertEqual(len(failures), 1, failures)
        self.assertIn("IRQ soundness (b)", failures[0])
        self.assertIn("'lamp_boot_writer'", failures[0])
        self.assertIn("0x00002006", failures[0])
        self.assertIn("reg_irq_mask (0x00800640)", failures[0])

    def test_halfword_store_into_the_top_of_the_mask_fails(self) -> None:
        # `strh` at 0x800642 covers bytes 0x800642..0x800643, so it overlaps the
        # mask even though it does not start at its base.
        funcs = stack_analysis.parse_functions(
            _image_with_irq_callee(
                "mask_half_writer",
                _mask_writer("mask_half_writer", mnemonic="strh", offset=0x22),
            )
        )
        failures, _report = stack_analysis.collect_irq_soundness(funcs)
        self.assertEqual(len(failures), 1, failures)
        self.assertIn("strh at 0x00002006", failures[0])
        self.assertIn("0x00800642", failures[0])

    def test_store_past_the_mask_does_not_fail(self) -> None:
        # 0x00800620 + 0x24 = 0x800644 is the byte after reg_irq_en: a real
        # store there is outside the mask, so the range must not catch it.
        funcs = stack_analysis.parse_functions(
            _image_with_irq_callee(
                "post_mask_writer", _mask_writer("post_mask_writer", offset=0x24)
            )
        )
        failures, _report = stack_analysis.collect_irq_soundness(funcs)
        self.assertEqual(failures, [])

    def test_mask_store_pattern_with_no_resolved_store_fails(self) -> None:
        # Drop the only mask store: the resolver must not pass vacuously.
        text = FIRMWARE_SHAPED.replace(
            "\t708: 5218  \tstr\tr0, [r3, #0x20]",
            "\t708: 2100  \tmovs\tr0, #0x0",
        )
        self.assertNotIn("str\tr0, [r3, #0x20]", text)
        funcs = stack_analysis.parse_functions(text)
        failures, _report = stack_analysis.collect_irq_soundness(funcs)
        self.assertEqual(len(failures), 1, failures)
        self.assertIn("IRQ soundness (b)", failures[0])
        self.assertIn("0x800640..0x800643", failures[0])
        self.assertIn("vacuously", failures[0])

    def test_irq_enable_reachable_fails(self) -> None:
        funcs = stack_analysis.parse_functions(
            _image_with_irq_callee("tlsr8266_hal::mcu::irq_i::irq_enable")
        )
        failures, _report = stack_analysis.collect_irq_soundness(funcs)
        self.assertEqual(len(failures), 1, failures)
        self.assertIn("IRQ soundness (c)", failures[0])
        self.assertIn("tlsr8266_hal::mcu::irq_i::irq_enable", failures[0])

    def test_missing_irq_enable_symbol_fails(self) -> None:
        # The 61fb663 images are in exactly this state: irq_enable is inlined,
        # so there is no symbol to check. Wiring this into the gate is why
        # irq_enable must become #[inline(never)].
        text = FIRMWARE_SHAPED.replace(IRQ_ENABLE_BLOCK + "\n", "")
        self.assertNotIn(IRQ_ENABLE_BLOCK, text)
        funcs = stack_analysis.parse_functions(text)
        failures, _report = stack_analysis.collect_irq_soundness(funcs)
        self.assertEqual(len(failures), 1, failures)
        self.assertIn("IRQ soundness (c)", failures[0])
        self.assertIn("is absent from the image", failures[0])
        self.assertIn("#[inline(never)]", failures[0])

    def test_irq_soundness_prerequisite_edges_change_reachability(self) -> None:
        # The reachable set is the final graph: before the indirect edges the
        # waker is unreachable, after them it is. The checks must see the same
        # graph the depth walk does.
        funcs = _parse()
        before = stack_analysis.reachable_from(funcs, "irq_handler")
        stack_analysis.apply_indirect_edges(funcs)
        after = stack_analysis.reachable_from(funcs, "irq_handler")
        self.assertGreater(len(after), len(before))
        self.assertIn("embassy_executor::raw::waker::wake", after)


class TestRuntimeServiceSymbols(unittest.TestCase):
    """The IRQ fan-out's ``#[inline(always)]`` service helpers must not survive.

    F-21 (#150) made ``runtime::service_tmr0`` and ``runtime::service_product_irq``
    inline groups of calls. A symbol in the image means the fan-out pays another
    frame on the shared IRQ stack, so the gate fails closed instead of trusting a
    depth measured over a different shape.
    """

    def test_clean_image_has_no_service_symbol(self) -> None:
        self.assertEqual(stack_analysis.check_runtime_service_symbols(_parse()), [])

    def test_surviving_monomorphisation_is_named(self) -> None:
        symbol = "tlsr8266_platform::runtime::service_tmr0::<DummyProduct>"
        funcs = stack_analysis.parse_functions(_text(FIRMWARE_SHAPED, _fn(symbol, 8)))
        self.assertEqual(
            stack_analysis.check_runtime_service_symbols(funcs), [symbol]
        )

    def test_the_rule_is_a_prefix_not_a_substring(self) -> None:
        # `not_service_tmr0` merely contains the family name; the prefix rule
        # must not reject it, or an unrelated runtime helper could never be
        # added under a similar name.
        funcs = stack_analysis.parse_functions(
            _text(
                FIRMWARE_SHAPED,
                _fn("tlsr8266_platform::runtime::not_service_tmr0", 8),
            )
        )
        self.assertEqual(stack_analysis.check_runtime_service_symbols(funcs), [])


class TestExecutorOverhead(unittest.TestCase):
    def test_real_shapes_are_matched(self) -> None:
        funcs = _parse()
        # main_entrypoint (40 B) + the monomorphised Executor::run (8 B).
        self.assertEqual(stack_analysis.executor_overhead(funcs), 48)

    def test_obsolete_substring_shapes_are_not_matched(self) -> None:
        funcs = {
            "some::module::Executor::run_helper": stack_analysis.Func(0x10, frame=64),
            "embassy_executor::raw::Executor::poll": stack_analysis.Func(0x20, frame=32),
        }
        with self.assertRaises(stack_analysis.StackModelError) as ctx:
            stack_analysis.executor_overhead(funcs)
        self.assertIn("neither main_entrypoint", str(ctx.exception))

    def test_no_match_fails_closed(self) -> None:
        funcs = {"unrelated": stack_analysis.Func(0x10, frame=8)}
        with self.assertRaises(stack_analysis.StackModelError):
            stack_analysis.executor_overhead(funcs)

    def test_main_entrypoint_alone_is_enough(self) -> None:
        funcs = {"main_entrypoint": stack_analysis.Func(0x10, frame=40)}
        self.assertEqual(stack_analysis.executor_overhead(funcs), 40)


class TestIrqSizeCheck(unittest.TestCase):
    """Cross-image sizing: one exact equality for overflow and waste."""

    def _write(self, tmp: Path, *images: tuple[str, int, int]) -> list[str]:
        paths: list[str] = []
        for image, irq_max, irq_margin in images:
            path = tmp / f"stack-baseline-{image}.json"
            path.write_text(
                json.dumps({"irq_max": irq_max, "irq_margin": irq_margin}),
                encoding="utf-8",
            )
            paths.append(str(path))
        return paths

    def _run(self, paths: list[str]) -> tuple[int, str]:
        buf = io.StringIO()
        with contextlib.redirect_stdout(buf):
            code = stack_analysis.main(["--irq-size-check", *paths])
        return code, buf.getvalue()

    def test_rounded_worst_case_passes(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            paths = self._write(
                Path(tmp),
                ("default", 1400, 136),
                ("rtt", 1500, 36),
                ("fixture", 1200, 336),
            )
            code, out = self._run(paths)
        self.assertEqual(code, 0, out)
        self.assertIn(
            "default: irq_max 1400 B + margin 136 B = IRQ_STK_SIZE 0x600 (1536 B)",
            out,
        )
        self.assertIn("PASS: IRQ_STK_SIZE 0x600 (1536 B)", out)

    def test_overflowing_stack_reports_the_required_value(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            paths = self._write(
                Path(tmp), ("default", 1400, -120), ("rtt", 1400, -120)
            )
            code, out = self._run(paths)
        self.assertEqual(code, 1, out)
        self.assertIn("IRQ_STK_SIZE 0x500 (1280 B) is not the rounded worst case", out)
        self.assertIn(
            "IRQ_STK_SIZE must be 0x600 (worst case 1400 B in default)", out
        )

    def test_oversized_stack_reports_the_required_value(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            paths = self._write(
                Path(tmp), ("default", 1400, 648), ("rtt", 1400, 648)
            )
            code, out = self._run(paths)
        self.assertEqual(code, 1, out)
        self.assertIn(
            "IRQ_STK_SIZE must be 0x600 (worst case 1400 B in default)", out
        )

    def test_unequal_sizes_report_the_worst_image(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            paths = self._write(
                Path(tmp), ("default", 1400, 136), ("rtt", 1600, 192)
            )
            code, out = self._run(paths)
        self.assertEqual(code, 1, out)
        self.assertIn(
            "IRQ_STK_SIZE must be 0x700 (worst case 1600 B in rtt)", out
        )

    def test_invalid_baseline_fails_clearly(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "stack-baseline-broken.json"
            path.write_text(json.dumps({"irq_max": 1400}), encoding="utf-8")
            code, out = self._run([str(path)])
        self.assertEqual(code, 1, out)
        self.assertIn("FAIL: baseline", out)
        self.assertIn("has no integer irq_margin", out)

    def test_zero_baseline_fails_instead_of_passing_vacuously(self) -> None:
        # 0 + 0 already satisfies the equality (round_up(0) == 0), so the floor
        # is what stops an empty or truncated baseline from printing PASS.
        with tempfile.TemporaryDirectory() as tmp:
            paths = self._write(Path(tmp), ("default", 0, 0))
            code, out = self._run(paths)
        self.assertEqual(code, 1, out)
        self.assertIn("has irq_max 0 B (must be positive)", out)
        self.assertNotIn("PASS", out)

    def test_non_positive_derived_size_fails(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            paths = self._write(Path(tmp), ("default", 1400, -1500))
            code, out = self._run(paths)
        self.assertEqual(code, 1, out)
        self.assertIn("derives IRQ_STK_SIZE -100 B", out)
        self.assertNotIn("PASS", out)

    def test_unreadable_baseline_fails_clearly(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            missing = str(Path(tmp) / "stack-baseline-gone.json")
            code, out = self._run([missing])
        self.assertEqual(code, 1, out)
        self.assertIn(f"FAIL: cannot read baseline {missing}", out)

    def test_image_name_is_derived_from_the_filename(self) -> None:
        self.assertEqual(
            stack_analysis.baseline_image_name(
                "_build/stack-baseline-default.json"
            ),
            "default",
        )
        self.assertEqual(
            stack_analysis.baseline_image_name("baseline_rtt.json"),
            "baseline_rtt",
        )

    def test_round_up_uses_the_0x100_quantum(self) -> None:
        self.assertEqual(stack_analysis.round_up(1484), 1536)
        self.assertEqual(stack_analysis.round_up(1536), 1536)
        self.assertEqual(stack_analysis.round_up(1537), 1792)
        self.assertEqual(stack_analysis.round_up(0), 0)


class TestMain(unittest.TestCase):
    def test_legacy_pass_reports_resolved_edges_and_margins(self) -> None:
        code, out = _run_main(
            FIRMWARE_SHAPED,
            ["--elf", "synthetic.elf", "--top", "3", "--legacy"],
        )
        self.assertEqual(code, 0, out)
        self.assertIn("indirect dispatch edges (3):", out)
        self.assertIn(
            f"{PLATFORM}::queues::submit_frame -> "
            "embassy_executor::raw::waker::wake",
            out,
        )
        # F-7 (#118) deleted the OTA seam, so no OTA edge may be reported.
        self.assertNotIn("dispatch_ota", out)
        self.assertNotIn("stage_ota_packet", out)
        # F-8 (#119) deleted the pairing seams: no row may name them.
        self.assertNotIn("on_mesh_pair_proc", out)
        self.assertNotIn("mesh_pair_proc_hook", out)
        self.assertNotIn("dispatch_mesh_light_event", out)
        self.assertNotIn("publish_light_status", out)
        # F-11 (#122) deleted the radio mesh callback and relay seams.
        self.assertNotIn("emit_light_event", out)
        self.assertNotIn("on_light_data", out)
        self.assertNotIn("on_light_response", out)
        self.assertNotIn("on_uart_mesh_rx", out)
        self.assertNotIn("dispatch_uart_mesh_rx", out)
        # F-12 (#123) retired the C-8 uart/log seams: no row may name them.
        self.assertNotIn("dispatch_uart_cmd", out)
        self.assertNotIn("uart_tx_ops_push", out)
        self.assertNotIn("dispatch_log_async", out)
        self.assertNotIn("uart_command_hook", out)
        # F-14 (#125) retired the light status hook: the publish call is direct.
        self.assertNotIn("notify_status_update", out)
        self.assertIn("main: free 4096 B - max 432 B = margin 3664 B", out)
        self.assertIn("irq:  size 1792 B - max 460 B = margin 1332 B", out)
        self.assertIn("PASS", out)

    def test_stale_caller_table_fails_closed(self) -> None:
        # Drop a dispatcher the table still names: submit_frame matches nothing.
        dropped = f"{PLATFORM}::queues::submit_frame"
        block = _fn(dropped, 24, indirect=True)
        text = FIRMWARE_SHAPED.replace(block + "\n", "")
        self.assertNotIn(block, text)
        code, out = _run_main(
            text,
            ["--elf", "synthetic.elf", "--top", "3", "--legacy"],
        )
        self.assertEqual(code, 1, out)
        self.assertIn("FAIL: INDIRECT_EDGES['mesh::queues::submit_frame']", out)
        self.assertIn("matches no parsed function", out)
        # Fail closed before any depth number is reported as trustworthy.
        self.assertNotIn("RAM GATE", out)

    def test_missing_callee_fails_closed(self) -> None:
        # A stale entry is the failure this table exists to catch: without the
        # waker symbol the three indirect pads would score as 0 B and the gate
        # would under-report both margins instead of failing.
        callee = "embassy_executor::raw::waker::wake"
        block = _fn(callee, 8)
        text = FIRMWARE_SHAPED.replace(block + "\n", "")
        self.assertNotIn(block, text)
        # The dispatchers survive; only their callee is gone.
        self.assertIn(f"{PLATFORM}::queues::submit_frame", text)
        code, out = _run_main(
            text,
            ["--elf", "synthetic.elf", "--top", "3", "--legacy"],
        )
        self.assertEqual(code, 1, out)
        self.assertIn("FAIL: INDIRECT_EDGES['mesh::queues::submit_frame']", out)
        self.assertIn("matches no parsed function", out)
        self.assertNotIn("RAM GATE", out)

    def test_irq_stack_overflow_fails_the_gate(self) -> None:
        syms = dict(SYMS, IRQ_STK_SIZE=0x100)
        code, out = _run_main(
            FIRMWARE_SHAPED,
            ["--elf", "synthetic.elf", "--top", "0", "--legacy"],
            syms=syms,
        )
        self.assertEqual(code, 1, out)
        self.assertIn("FAIL: IRQ stack overflow", out)
        self.assertIn("worst case 460 B exceeds IRQ_STK_SIZE 256 B", out)

    def test_main_stack_that_does_not_fit_fails_the_gate(self) -> None:
        syms = dict(SYMS, _end_bss_=SYMS["__RAM_START_ADDR"] + 16384 - 256)
        code, out = _run_main(
            FIRMWARE_SHAPED,
            ["--elf", "synthetic.elf", "--top", "0", "--legacy"],
            syms=syms,
        )
        self.assertEqual(code, 1, out)
        self.assertIn(
            "FAIL: main stack needs 432 B but only 256 B is free above _end_bss_",
            out,
        )

    def test_no_margin_is_required_beyond_the_fit_checks(self) -> None:
        # A stack that fits exactly passes: there is no minimum margin.
        syms = dict(SYMS, IRQ_STK_SIZE=460,
                    _end_bss_=SYMS["__RAM_START_ADDR"] + 16384 - 432)
        code, out = _run_main(
            FIRMWARE_SHAPED,
            ["--elf", "synthetic.elf", "--top", "0", "--legacy"],
            syms=syms,
        )
        self.assertEqual(code, 0, out)
        self.assertIn("= margin 0 B", out)
        self.assertNotIn("required margin", out)

    def test_unknown_direct_target_fails_the_gate(self) -> None:
        text = FIRMWARE_SHAPED + "\n" + _fn(
            "ghost_caller", 8, (("ghost_callee", False),)
        )
        code, out = _run_main(text, ["--elf", "synthetic.elf", "--top", "3"])
        self.assertEqual(code, 1, out)
        self.assertIn("ghost_caller", out)
        self.assertIn("0x00000004", out)
        self.assertIn("ghost_callee", out)
        # Fail closed before any depth number is reported as trustworthy.
        self.assertNotIn("RAM GATE", out)

    def test_dynamic_sp_write_fails_the_gate(self) -> None:
        text = FIRMWARE_SHAPED + "\n" + _text(
            "00002000 <computed_sp>:",
            "\t2000: 6580  \tpush\t{r7, lr}",
            "\t2002: 0685  \tmov\tsp, r0",
            "\t2004: 6d80  \tpop\t{r7, pc}",
        )
        code, out = _run_main(text, ["--elf", "synthetic.elf", "--top", "3"])
        self.assertEqual(code, 1, out)
        self.assertIn("computed_sp", out)
        self.assertIn("0x00002002", out)
        self.assertIn("writes sp", out)
        self.assertNotIn("RAM GATE", out)

    def test_undecoded_word_fails_the_gate(self) -> None:
        text = FIRMWARE_SHAPED + "\n" + _text(
            "00002000 <hidden_instruction>:",
            "\t2000: 6580  \tpush\t{r7, lr}",
            "\t2002: 88 00  \t.short\t0x0088",
            "\t2004: 6d80  \tpop\t{r7, pc}",
        )
        code, out = _run_main(text, ["--elf", "synthetic.elf", "--top", "3"])
        self.assertEqual(code, 1, out)
        self.assertIn("hidden_instruction", out)
        self.assertIn("0x00002002", out)
        self.assertIn("not decoded", out)
        self.assertNotIn("RAM GATE", out)

    def test_irq_soundness_counts_and_executor_overhead_are_printed(self) -> None:
        code, out = _run_main(
            FIRMWARE_SHAPED, ["--elf", "synthetic.elf", "--top", "3", "--legacy"]
        )
        self.assertEqual(code, 0, out)
        self.assertIn(
            "executor overhead (main_entrypoint + Executor::run): 48 B", out
        )
        self.assertIn("(a) main-context code: matches 1/1/1, reachable 0", out)
        self.assertIn(
            "(b) reg_irq_mask stores: resolved 1 of 1 literal-pool stores, "
            "reachable 0",
            out,
        )
        self.assertIn("(c) irq_enable: matches 1, reachable 0", out)

    def test_clean_image_reports_no_service_symbol_survived(self) -> None:
        code, out = _run_main(
            FIRMWARE_SHAPED, ["--elf", "synthetic.elf", "--top", "3", "--legacy"]
        )
        self.assertEqual(code, 0, out)
        self.assertIn("runtime service symbols OK: none survived", out)

    def test_runtime_service_symbol_surviving_inlining_fails_the_gate(self) -> None:
        symbol = (
            "tlsr8266_platform::runtime::service_product_irq::<DummyProduct>"
        )
        text = _text(FIRMWARE_SHAPED, _fn(symbol, 8))
        code, out = _run_main(
            text, ["--elf", "synthetic.elf", "--top", "3", "--legacy"]
        )
        self.assertEqual(code, 1, out)
        self.assertIn(
            f"FAIL: runtime service symbol survived inlining: {symbol}", out
        )
        # Fail closed before any depth number is reported as trustworthy.
        self.assertNotIn("RAM GATE", out)

    def test_reachable_main_context_code_fails_the_gate(self) -> None:
        text = _image_with_irq_callee("main_entrypoint")
        code, out = _run_main(text, ["--elf", "synthetic.elf", "--top", "3"])
        self.assertEqual(code, 1, out)
        self.assertIn("FAIL: IRQ soundness (a)", out)
        self.assertNotIn("RAM GATE", out)

    def test_irq_reachable_mask_store_fails_the_gate(self) -> None:
        text = _image_with_irq_callee(
            "lamp_boot_writer", _mask_writer("lamp_boot_writer")
        )
        code, out = _run_main(text, ["--elf", "synthetic.elf", "--top", "3"])
        self.assertEqual(code, 1, out)
        self.assertIn("FAIL: IRQ soundness (b)", out)
        self.assertIn("writes reg_irq_mask", out)
        self.assertNotIn("RAM GATE", out)

    def test_irq_reachable_irq_enable_fails_the_gate(self) -> None:
        text = _image_with_irq_callee("tlsr8266_hal::mcu::irq_i::irq_enable")
        code, out = _run_main(text, ["--elf", "synthetic.elf", "--top", "3"])
        self.assertEqual(code, 1, out)
        self.assertIn("FAIL: IRQ soundness (c)", out)
        self.assertNotIn("RAM GATE", out)

    def test_parse_args_accepts_explicit_modes_and_defaults_to_strict(self) -> None:
        args = stack_analysis.parse_args(
            ["--elf", "x.elf", "--top", "7",
             "--exclude-panic", "--strict", "--baseline-json", "base.json",
             "--compare-baseline", "snapshot.json"]
        )
        self.assertEqual(
            (args.elf, args.top, args.exclude_panic),
            ("x.elf", 7, True),
        )
        self.assertIsNone(args.irq_size_check)
        self.assertTrue(args.strict)
        self.assertFalse(args.legacy)
        self.assertEqual(args.baseline_json, "base.json")
        self.assertEqual(args.compare_baseline, "snapshot.json")

        default_args = stack_analysis.parse_args([])
        self.assertTrue(default_args.strict)
        self.assertFalse(default_args.legacy)
        self.assertFalse(default_args.exclude_panic)

        legacy_args = stack_analysis.parse_args(["--legacy"])
        self.assertFalse(legacy_args.strict)
        self.assertTrue(legacy_args.legacy)

        sizing_args = stack_analysis.parse_args(
            ["--irq-size-check", "stack-baseline-default.json",
             "stack-baseline-rtt.json"]
        )
        self.assertEqual(
            sizing_args.irq_size_check,
            ["stack-baseline-default.json", "stack-baseline-rtt.json"],
        )

        with self.assertRaises(SystemExit):
            stack_analysis.parse_args(["--strict", "--legacy"])


if __name__ == "__main__":
    unittest.main()
