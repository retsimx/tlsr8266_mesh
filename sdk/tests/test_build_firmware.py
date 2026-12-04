"""Unit tests for the deterministic, incremental LLVM build driver.

Run from the repository root::

    python3 -m unittest discover -s sdk/tests -v

The suite is pure stdlib and never invokes cargo, LLVM, or the linker: every
subprocess goes through ``build_firmware.run_command``, which is patched.
"""

from __future__ import annotations

import contextlib
import hashlib
import io
import json
import os
import shutil
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from unittest import mock

REPO_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO_ROOT / "sdk"))

import build_firmware  # noqa: E402  (sys.path set up above)

DEPS_REL = "rust/target/thumbv6m-none-eabi/release/deps"
BUILD_REL = "rust/target/thumbv6m-none-eabi/release/build"
CACHE_HIT_MESSAGE = "Build manifest unchanged for 'default'; skipping LLVM/TC32 link."

RUSTC_VV_SAMPLE = """\
rustc 1.102.0-nightly (6905905bb 2026-11-19)
binary: rustc
commit-hash: 6905905bb7727fd0f9223f5fdc9ad4e62236d5a2
commit-date: 2026-11-19
host: x86_64-unknown-linux-gnu
release: 1.102.0-nightly
LLVM version: 23.1.6
"""

LLC_VERSION_SAMPLE = """\
LLVM (http://llvm.org/):
  LLVM version 23.1.7
  Optimized build with assertions.
  Default target:
  Host CPU: znver3
"""

FAKE_TOOLCHAIN = {
    "rustc_release": "1.102.0-nightly",
    "rustc_commit": "6905905bb7727fd0f9223f5fdc9ad4e62236d5a2",
    "rustc_llvm": "23.1.6",
    "rustc_llvm_major": 23,
    "fork_llvm": "23.1.7",
    "fork_llvm_major": 23,
}

# The pre-#37 flag literals, pinned here *on purpose*: the pipeline-argv test is
# the CI guard for the normative "flags and object order must not change"
# clause, so it must not read them back from the module under test.
OPT_SAFE_LITERAL = (
    "sroa,mem2reg,instcombine<no-verify-fixpoint>,simplifycfg,dce,"
    "loop-simplify,lcssa,loop-rotate,loop-mssa(licm),"
    "instcombine<no-verify-fixpoint>,simplifycfg,adce,dse"
)
OPT_PASSES_LITERAL = "internalize,default<O2>,mergefunc,constmerge,globaldce"
OPT_INLINE_THRESHOLD_LITERAL = 50
PRESERVE_ROOTS_LITERAL = (
    "__start",
    "__reset",
    "__irq",
    "irq_handler",
    "main_entrypoint",
    "startup_init",
    "HEARTBEAT",
    "irq_stk",
    "_TLSR_RTT",
    "__pender",
    "_critical_section_1_0_acquire",
    "_critical_section_1_0_release",
    "panic",
    "panic_fmt",
    "panic_bounds_check",
    "panic_cannot_unwind",
    "rust_begin_unwind",
    "rust_eh_personality",
    "_Unwind_Resume",
    "__rust_start_panic",
    "abort",
    "memcpy",
    "memmove",
    "memset",
    "memcmp",
    "tlsr8266_ota_boot_copy",
    "tlsr8266_enqueue_mesh_rx",
    "tlsr8266_enqueue_mesh_tx",
    "tlsr8266_handle_system_interrupts",
)
PRESERVE_REGEXES_LITERAL = (
    r"^__aeabi_[A-Za-z0-9_]+$",
    r"^_critical_section_[0-9]+_[0-9]+_(?:acquire|release)$",
    r"^_R(?:N|I)v.*4core9panicking(?:[0-9]+)(?:panic_fmt|panic_bounds_check|panic_cannot_unwind)$",
    r"^_R(?:N|I)v.*(?:[0-9]+)?rust_(?:begin_unwind|eh_personality)$",
    r"^(?:rust_begin_unwind|rust_eh_personality|__rust_start_panic)$",
    r"^_Unwind_[A-Za-z0-9_]+$",
)


def _write(path: Path, content: str | bytes = b"x\n") -> Path:
    target = Path(path)
    target.parent.mkdir(parents=True, exist_ok=True)
    target.write_bytes(content.encode() if isinstance(content, str) else content)
    return target


def _executable(path: Path) -> Path:
    tool = _write(path, "#!/bin/sh\nexit 0\n")
    tool.chmod(0o755)
    return tool


def _abi_fixture_ir(*extra_lines: str) -> str:
    """Synthetic linked IR that defines the two required product entry points."""
    return "\n".join(
        (
            "define void @irq_handler() { ret void }",
            "define void @main_entrypoint() { ret void }",
            *extra_lines,
        )
    ) + "\n"


def _artifact(*filenames: Path | str, kind: tuple[str, ...] = ("lib",)) -> str:
    return json.dumps(
        {
            "reason": "compiler-artifact",
            "target": {"kind": list(kind)},
            "filenames": [str(name) for name in filenames],
        }
    )


class _TempCase(unittest.TestCase):
    """A disposable directory per test."""

    def setUp(self) -> None:
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)


class _RepoCase(_TempCase):
    """A fake repository with every file the manifest hashes."""

    def setUp(self) -> None:
        super().setUp()
        self.repo = self.root / "repo"
        self.out = self.repo / "_build"
        # rustc emits IR as `<crate>-<hash>.ll`; the rlib carries the `lib` prefix.
        self.ll_a = _write(
            self.repo / DEPS_REL / "alpha-11111111.ll",
            _abi_fixture_ir("define void @alpha_marker() { ret void }"),
        )
        self.ll_b = _write(
            self.repo / DEPS_REL / "beta-22222222.ll",
            _abi_fixture_ir("define void @beta_marker() { ret void }"),
        )
        self.version_rs = _write(
            self.repo / "rust/src/version.rs", "pub const BUILD_VERSION: u32 = 3543;\n"
        )
        self.boot_link = _write(self.repo / "sdk/boot.link", "ENTRY(reset)\n")
        self.cargo_toml = _write(
            self.repo / "rust/Cargo.toml", "[profile.release]\nopt-level = \"s\"\n"
        )
        self.rust_toolchain = _write(
            self.repo / "rust/rust-toolchain.toml", "[toolchain]\nchannel = \"nightly\"\n"
        )
        self.tools = {
            "llc": _executable(self.repo / "tools/llc"),
            "llvm_link": _executable(self.repo / "tools/llvm-link"),
            "opt": _executable(self.repo / "tools/opt"),
            "ld": _executable(self.repo / "tools/ld.lld"),
            "objcopy": _executable(self.repo / "tools/llvm-objcopy"),
        }

    def compute(
        self,
        *,
        features: tuple[str, ...] = (),
        ll_paths: list[Path] | None = None,
        tools: dict[str, Path] | None = None,
        toolchain: dict[str, object] | None = None,
        package: str = build_firmware.DEFAULT_PACKAGE,
        linker_script: Path | None = None,
        build_inputs: list[Path] | None = None,
    ) -> dict:
        return build_firmware.compute_manifest(
            list(features),
            [self.ll_a, self.ll_b] if ll_paths is None else ll_paths,
            3543,
            (
                [self.cargo_toml, self.rust_toolchain, self.version_rs, self.boot_link]
                if build_inputs is None
                else build_inputs
            ),
            self.boot_link if linker_script is None else linker_script,
            self.tools if tools is None else tools,
            toolchain=toolchain,
            package=package,
        )


class TestFeatureSelection(unittest.TestCase):
    def test_parse_features_and_slug(self) -> None:
        cases = [
            (None, [], "default"),
            ("", [], "default"),
            ("   \t\n", [], "default"),
            ("rtt", ["rtt"], "rtt"),
            ("b, a", ["a", "b"], "a-b"),
            (" rtt , rtt,  foo\n\tbar ", ["bar", "foo", "rtt"], "bar-foo-rtt"),
            ("rtt,rtt", ["rtt"], "rtt"),
        ]
        for raw, expected_features, expected_slug in cases:
            with self.subTest(raw=raw):
                features = build_firmware.parse_features(raw)
                self.assertEqual(features, expected_features)
                self.assertEqual(build_firmware.feature_slug(features), expected_slug)


class TestToolTable(unittest.TestCase):
    def test_pipeline_is_llvm_only(self) -> None:
        self.assertEqual(build_firmware.SCHEMA_VERSION, 5)
        self.assertEqual(build_firmware.OPT_PASSES, OPT_PASSES_LITERAL)
        self.assertEqual(build_firmware.OPT_INLINE_THRESHOLD, OPT_INLINE_THRESHOLD_LITERAL)
        self.assertEqual(
            build_firmware.TOOL_ORDER, ("llc", "llvm_link", "opt", "ld", "objcopy")
        )
        self.assertEqual(build_firmware.LLVM_TOOLS, ("llc", "llvm_link", "opt"))
        self.assertEqual(build_firmware.LINK_TOOLS, ("ld", "objcopy"))
        self.assertEqual(
            build_firmware.DEFAULT_TOOLS,
            {
                "llc": ("../llvm/build-native/bin/llc", "../llvm/build/bin/llc"),
                "llvm_link": (
                    "../llvm/build-native/bin/llvm-link",
                    "../llvm/build/bin/llvm-link",
                ),
                "opt": ("../llvm/build-native/bin/opt", "../llvm/build/bin/opt"),
                "ld": ("../llvm/build-native/bin/ld.lld", "../llvm/build/bin/ld.lld"),
                "objcopy": (
                    "../llvm/build-native/bin/llvm-objcopy",
                    "../llvm/build/bin/llvm-objcopy",
                ),
            },
        )
        self.assertEqual(
            build_firmware.TOOL_ENV_KEYS,
            {
                "llc": "LLC",
                "llvm_link": "LLVM_LINK",
                "opt": "OPT",
                "ld": "LLD",
                "objcopy": "LLVM_OBJCOPY",
            },
        )
        self.assertEqual(build_firmware.TOOL_FLAGS["ld"], "--ld")
        self.assertEqual(build_firmware.TOOL_FLAGS["objcopy"], "--objcopy")
        self.assertEqual(
            build_firmware.LLC_FLAGS, "-march=thumb -mcpu=arm9 -mattr=+soft-float,-v6,+tc32"
        )
        self.assertEqual(
            build_firmware.LLD_FLAGS, "--tc32 --gc-sections"
        )
        # The linker script is a flag input, never a literal inside LLD_FLAGS.
        self.assertNotIn("-T", build_firmware.LLD_FLAGS)


class TestDotenvAndToolResolution(_TempCase):
    def test_parse_dotenv_syntax(self) -> None:
        dotenv = _write(
            self.root / ".env",
            "\n".join(
                [
                    "# a comment",
                    "",
                    "   ",
                    "export LLC=/opt/llc",
                    'OPT="/opt/opt with space"',
                    "LLVM_LINK='/opt/llvm-link'",
                    "EQUATION=a=b=c",
                    "   export   SPACED = value   ",
                    'MIXED="/unbalanced\'',
                    "EMPTY=",
                    "export",
                ]
            ),
        )
        self.assertEqual(
            build_firmware.parse_dotenv(dotenv),
            {
                "LLC": "/opt/llc",
                "OPT": "/opt/opt with space",
                "LLVM_LINK": "/opt/llvm-link",
                "EQUATION": "a=b=c",
                "SPACED": "value",
                "MIXED": "\"/unbalanced'",
                "EMPTY": "",
            },
        )

    def test_parse_dotenv_missing_file(self) -> None:
        self.assertEqual(build_firmware.parse_dotenv(self.root / "absent.env"), {})

    def test_parse_dotenv_never_overwrites_environment(self) -> None:
        dotenv = _write(self.root / ".env", "LLC=/from/dotenv\n")
        with mock.patch.dict(os.environ, {"LLC": "/from/env"}):
            values = build_firmware.parse_dotenv(dotenv)
            self.assertEqual(os.environ["LLC"], "/from/env")
        self.assertEqual(values["LLC"], "/from/dotenv")

    def test_resolve_tool_precedence(self) -> None:
        repo = self.root / "repo"
        defaults = ("../llvm/build-native/bin/llc", "../llvm/build/bin/llc")
        with mock.patch.dict(os.environ, {"LLC": "env/llc"}):
            self.assertEqual(
                build_firmware.resolve_tool("cli/llc", "LLC", {"LLC": "dotenv/llc"}, defaults, repo),
                repo / "cli/llc",
            )
            self.assertEqual(
                build_firmware.resolve_tool("", "LLC", {"LLC": "dotenv/llc"}, defaults, repo),
                repo / "env/llc",
            )
            self.assertEqual(
                build_firmware.resolve_tool(
                    None, "BUILD_FIRMWARE_TEST_UNSET", {"BUILD_FIRMWARE_TEST_UNSET": "dotenv/llc"}, defaults, repo
                ),
                repo / "dotenv/llc",
            )
            self.assertEqual(
                build_firmware.resolve_tool(None, "BUILD_FIRMWARE_TEST_UNSET", {}, defaults, repo),
                repo / "../llvm/build-native/bin/llc",
            )
        self.assertEqual(
            build_firmware.resolve_tool("/abs/tool", "LLC", {}, defaults, repo),
            Path("/abs/tool"),
        )

    def test_resolve_tool_anchors_at_repo_root_not_cwd(self) -> None:
        repo = self.root / "repo"
        repo.mkdir()
        elsewhere = self.root / "elsewhere"
        elsewhere.mkdir()
        defaults = ("../llvm/build-native/bin/opt", "../llvm/build/bin/opt")
        with contextlib.chdir(elsewhere):
            self.assertEqual(
                build_firmware.resolve_tool(
                    None, "BUILD_FIRMWARE_TEST_UNSET", {"BUILD_FIRMWARE_TEST_UNSET": "tools/opt"}, defaults, repo
                ),
                repo / "tools/opt",
            )
        native = _executable(repo / "../llvm/build-native/bin/opt")
        with contextlib.chdir(elsewhere):
            self.assertEqual(
                build_firmware.resolve_tool(None, "BUILD_FIRMWARE_TEST_UNSET", {}, defaults, repo),
                native,
            )

    def test_resolve_tools_prefers_cli_then_environment(self) -> None:
        repo = self.root / "repo"
        names = build_firmware.TOOL_ORDER
        cli_paths = {name: _executable(repo / f"cli/{name}") for name in names}
        env_paths = {name: _executable(repo / f"env/{name}") for name in names}
        args = build_firmware._build_parser().parse_args(
            ["--ld", str(cli_paths["ld"]), "--objcopy", str(cli_paths["objcopy"])]
        )
        environ = {
            build_firmware.TOOL_ENV_KEYS[name]: str(env_paths[name]) for name in names
        }
        with mock.patch.dict(os.environ, environ, clear=True):
            tools = build_firmware._resolve_tools(args, {}, repo)

        self.assertEqual(set(tools), set(names))
        self.assertEqual(tools["ld"], cli_paths["ld"])
        self.assertEqual(tools["objcopy"], cli_paths["objcopy"])
        for name in build_firmware.LLVM_TOOLS:
            self.assertEqual(tools[name], env_paths[name])

    def test_resolve_tools_rejects_a_missing_binary(self) -> None:
        args = build_firmware._build_parser().parse_args([])
        with mock.patch.dict(os.environ, {}, clear=True):
            with self.assertRaises(build_firmware.BuildError) as caught:
                build_firmware._resolve_tools(args, {}, self.root / "repo")
        self.assertEqual(caught.exception.exit_code, 2)
        self.assertIn("--llc", str(caught.exception))


class TestToolPrecedenceChain(_TempCase):
    """The full resolution chain, asserted in one place.

    CLI flag > environment > ``.env`` > ``build-native`` default >
    ``build`` default, plus the fail-closed error when no default exists.
    """

    def setUp(self) -> None:
        super().setUp()
        self.repo = self.root / "repo"
        self.repo.mkdir()
        self.cli = _executable(self.root / "cli/ld.lld")
        self.env = _executable(self.root / "env/ld.lld")
        self.dotenv = _executable(self.root / "dotenv/ld.lld")
        self.native = _executable(self.root / "llvm/build-native/bin/ld.lld")
        self.build = _executable(self.root / "llvm/build/bin/ld.lld")

    def resolve(self, cli_value=None, dotenv=None) -> Path:
        return build_firmware.resolve_tool(
            cli_value,
            "LLD",
            {} if dotenv is None else dotenv,
            build_firmware.DEFAULT_TOOLS["ld"],
            self.repo,
        )

    def test_cli_flag_beats_environment_and_dotenv(self) -> None:
        with mock.patch.dict(os.environ, {"LLD": str(self.env)}, clear=True):
            self.assertEqual(
                self.resolve(str(self.cli), {"LLD": str(self.dotenv)}), self.cli
            )

    def test_environment_beats_dotenv(self) -> None:
        with mock.patch.dict(os.environ, {"LLD": str(self.env)}, clear=True):
            self.assertEqual(self.resolve(dotenv={"LLD": str(self.dotenv)}), self.env)

    def test_dotenv_beats_defaults(self) -> None:
        with mock.patch.dict(os.environ, {}, clear=True):
            self.assertEqual(
                self.resolve(dotenv={"LLD": str(self.dotenv)}), self.dotenv
            )

    def test_defaults_prefer_build_native_when_both_exist(self) -> None:
        with mock.patch.dict(os.environ, {}, clear=True):
            self.assertEqual(
                self.resolve(), self.repo / "../llvm/build-native/bin/ld.lld"
            )

    def test_defaults_fall_back_to_build_when_build_native_is_absent(self) -> None:
        self.native.unlink()
        with mock.patch.dict(os.environ, {}, clear=True):
            self.assertEqual(self.resolve(), self.repo / "../llvm/build/bin/ld.lld")

    def test_no_default_candidate_exists_names_both_paths_and_flag(self) -> None:
        self.native.unlink()
        self.build.unlink()
        args = build_firmware._build_parser().parse_args([])
        with mock.patch.dict(os.environ, {}, clear=True):
            with self.assertRaises(build_firmware.BuildError) as caught:
                build_firmware._resolve_tools(args, {}, self.repo)
        message = str(caught.exception)
        self.assertEqual(caught.exception.exit_code, 2)
        self.assertIn(str(self.repo / "../llvm/build-native/bin/llc"), message)
        self.assertIn(str(self.repo / "../llvm/build/bin/llc"), message)
        self.assertIn("pass --llc <path> or set LLC", message)


class TestArtifactResolution(_RepoCase):
    def test_parse_cargo_artifacts_filters_messages(self) -> None:
        deps = self.repo / DEPS_REL
        wanted = deps / "libwanted-12345678.rlib"
        lines = [
            "   Compiling wanted v0.1.0",
            "{not json at all",
            json.dumps({"reason": "build-finished", "success": True}),
            _artifact(deps / "libbuildscript-87654321.rlib", kind=("custom-build",)),
            _artifact(deps / "libmacro-11112222.rlib", kind=("proc-macro",)),
            _artifact(Path("/home/user/.cargo/registry/other/libhost-33334444.rlib")),
            _artifact(wanted, deps / "libwanted-12345678.so"),
        ]
        self.assertEqual(build_firmware.parse_cargo_artifacts(lines), [wanted])
        self.assertEqual(build_firmware.parse_cargo_artifacts("\n".join(lines)), [wanted])

    def test_resolve_ll_paths_selects_own_ir_and_ignores_stale(self) -> None:
        deps = self.repo / DEPS_REL
        alpha_rlib = _write(deps / "libalpha-11111111.rlib", "alpha rlib")
        beta_rlib = _write(deps / "libbeta-22222222.rlib", "beta rlib")
        alpha_ll = self.ll_a
        beta_ll = self.ll_b
        stale = _write(deps / "stale-deadbeef.ll", "stale")
        macro_rlib = deps / "libmacro-99999999.rlib"  # must be skipped, has no .ll
        self.assertTrue(stale.is_file())

        stdout = "\n".join(
            [
                _artifact(alpha_rlib),
                _artifact(macro_rlib, kind=("proc-macro",)),
                _artifact(beta_rlib),
                _artifact(alpha_rlib),  # duplicate report -> deduplicated result
            ]
        )
        resolved = build_firmware.resolve_ll_paths(
            build_firmware.parse_cargo_artifacts(stdout)
        )
        self.assertEqual(resolved, sorted({alpha_ll, beta_ll}))
        self.assertNotIn(stale, resolved)

    def test_resolve_ll_paths_missing_ir_names_the_rlib(self) -> None:
        rlib = self.repo / DEPS_REL / "libgamma-44444444.rlib"
        with self.assertRaises(build_firmware.BuildError) as caught:
            build_firmware.resolve_ll_paths([rlib])
        self.assertIn(str(rlib), str(caught.exception))
        self.assertIn("gamma-44444444.ll", str(caught.exception))

    def test_resolves_both_workspace_crate_ir_modules_without_globbing(self) -> None:
        deps = self.repo / DEPS_REL
        protocol_out = self.repo / BUILD_REL / "mesh-protocol" / "5b2bc05443b1ef31" / "out"
        firmware_out = self.repo / BUILD_REL / "tlsr8266_mesh" / "d8471bd76b3061ca" / "out"

        protocol_rlib = _write(
            protocol_out / "libmesh_protocol-5b2bc05443b1ef31.rlib", "protocol rlib"
        )
        protocol_ll = _write(
            protocol_out / "mesh_protocol-5b2bc05443b1ef31.ll", "protocol ir"
        )
        firmware_rlib = _write(
            firmware_out / "libtlsr8266_mesh-d8471bd76b3061ca.rlib", "firmware rlib"
        )
        firmware_ll = _write(
            firmware_out / "tlsr8266_mesh-d8471bd76b3061ca.ll", "firmware ir"
        )

        # Stale IR beside the live modules must never be selected.
        stale = [
            _write(deps / "mesh_protocol-deadbeef.ll", "stale protocol ir"),
            _write(deps / "tlsr8266_mesh-deadbeef.ll", "stale firmware ir"),
        ]

        stdout = "\n".join([_artifact(protocol_rlib), _artifact(firmware_rlib)])
        resolved = build_firmware.resolve_ll_paths(
            build_firmware.parse_cargo_artifacts(stdout)
        )

        self.assertEqual(resolved, sorted({protocol_ll, firmware_ll}))
        for module in stale:
            self.assertNotIn(module, resolved)

        link_argv = next(
            argv
            for label, argv in build_firmware._pipeline_commands(
                self.out / "default",
                resolved,
                {name: Path(f"/tools/{name}") for name in build_firmware.TOOL_ORDER},
                3543,
                self.boot_link,
            )
            if label == "llvm-link"
        )
        self.assertIn(str(protocol_ll), link_argv)
        self.assertIn(str(firmware_ll), link_argv)

    def test_root_rlib_hardlink_inode_match(self) -> None:
        deps = self.repo / DEPS_REL
        release = self.repo / "rust/target/thumbv6m-none-eabi/release"
        hashed = _write(deps / "libroot-aaaa1111.rlib", "root rlib payload")
        expected_ll = _write(deps / "root-aaaa1111.ll", "root ir")
        root = release / "libroot.rlib"
        root.parent.mkdir(parents=True, exist_ok=True)
        os.link(hashed, root)

        self.assertEqual(os.stat(root).st_ino, os.stat(hashed).st_ino)
        self.assertEqual(
            build_firmware.resolve_ll_paths([root]), [expected_ll]
        )

    def test_root_rlib_non_hardlink_fallback(self) -> None:
        deps = self.repo / DEPS_REL
        release = self.repo / "rust/target/thumbv6m-none-eabi/release"
        content = b"identical root rlib payload"
        older = _write(deps / "libroot-aaaa1111.rlib", content)
        newer = _write(deps / "libroot-bbbb2222.rlib", content)
        older_ll = _write(deps / "root-aaaa1111.ll", "older ir")
        newer_ll = _write(deps / "root-bbbb2222.ll", "newer ir")
        root = release / "libroot.rlib"
        root.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(older, root)

        # Different inodes, so only the (st_size, sha256) fallback can match.
        self.assertNotEqual(os.stat(root).st_ino, os.stat(older).st_ino)
        self.assertEqual(os.stat(root).st_size, os.stat(older).st_size)
        self.assertEqual(
            hashlib.sha256(root.read_bytes()).hexdigest(),
            hashlib.sha256(older.read_bytes()).hexdigest(),
        )

        with self.subTest("newest mtime wins"):
            os.utime(older, ns=(1_600_000_000_000_000_000, 1_600_000_000_000_000_000))
            os.utime(newer, ns=(1_600_000_100_000_000_000, 1_600_000_100_000_000_000))
            self.assertEqual(build_firmware.resolve_ll_paths([root]), [newer_ll])

        with self.subTest("identical mtimes break lexically"):
            same = 1_600_000_200_000_000_000
            os.utime(older, ns=(same, same))
            os.utime(newer, ns=(same, same))
            self.assertEqual(build_firmware.resolve_ll_paths([root]), [older_ll])

    def test_resolve_ll_paths_cargo_1_100_build_out_layout(self) -> None:
        build_root = self.repo / BUILD_REL
        core_out = build_root / "core" / "2f8de896c3184f8b" / "out"
        builtins_out = build_root / "compiler_builtins" / "67c4781c90c5b76c" / "out"
        app_out = build_root / "tlsr8266_mesh" / "aeee5356951bbd14" / "out"

        core_rlib = _write(core_out / "libcore-2f8de896c3184f8b.rlib", "core")
        core_ll = _write(core_out / "core-2f8de896c3184f8b.ll", "core ir")
        builtins_rlib = _write(
            builtins_out / "libcompiler_builtins-67c4781c90c5b76c.rlib", "cb"
        )
        builtins_ll = _write(
            builtins_out / "compiler_builtins-67c4781c90c5b76c.ll", "cb ir"
        )
        app_rlib = _write(app_out / "libtlsr8266_mesh-aeee5356951bbd14.rlib", "app")
        app_ll = _write(app_out / "tlsr8266_mesh-aeee5356951bbd14.ll", "app ir")

        stale_build = _write(
            build_root / "tlsr8266_mesh" / "00000000deadbeef" / "out" / "tlsr8266_mesh-00000000deadbeef.ll",
            "stale",
        )
        stale_deps = _write(self.repo / DEPS_REL / "tlsr8266_mesh-deadbeef.ll", "stale")

        stdout = "\n".join(
            [
                _artifact(core_rlib, core_out / "libcore-2f8de896c3184f8b.rmeta"),
                _artifact(builtins_rlib),
                _artifact(app_rlib),
            ]
        )
        resolved = build_firmware.resolve_ll_paths(
            build_firmware.parse_cargo_artifacts(stdout)
        )
        self.assertEqual(resolved, sorted([core_ll, builtins_ll, app_ll]))
        self.assertNotIn(stale_build, resolved)
        self.assertNotIn(stale_deps, resolved)

    def test_root_rlib_matches_cargo_1_100_build_out_twin(self) -> None:
        release = self.repo / "rust/target/thumbv6m-none-eabi/release"
        out_dir = self.repo / BUILD_REL / "root" / "aeee5356951bbd14" / "out"
        hashed = _write(out_dir / "libroot-aeee5356951bbd14.rlib", "root payload")
        expected_ll = _write(out_dir / "root-aeee5356951bbd14.ll", "root ir")

        with self.subTest("hardlink twin in build/<crate>/<hash>/out"):
            root = release / "libroot.rlib"
            root.parent.mkdir(parents=True, exist_ok=True)
            os.link(hashed, root)
            self.assertEqual(build_firmware.resolve_ll_paths([root]), [expected_ll])
            root.unlink()

        with self.subTest("copied twin in build/<crate>/<hash>/out"):
            root = release / "libroot.rlib"
            shutil.copyfile(hashed, root)
            self.assertEqual(build_firmware.resolve_ll_paths([root]), [expected_ll])

        with self.subTest("ignores prefix-colliding sibling crate in build/<crate>/<hash>/out"):
            sibling_out = self.repo / BUILD_REL / "root-sibling" / "bbbb2222cccc3333" / "out"
            _write(sibling_out / "libroot-sibling-bbbb2222cccc3333.rlib", "root payload")
            _write(sibling_out / "root-sibling-bbbb2222cccc3333.ll", "sibling ir")
            hashed.unlink()
            with self.assertRaises(build_firmware.BuildError) as caught:
                build_firmware.resolve_ll_paths([root])
            self.assertEqual(caught.exception.exit_code, 1)


class TestManifestAndCache(_RepoCase):
    def _assert_edit_invalidates(self, baseline: dict, label: str, edit, restore) -> None:
        with self.subTest(label):
            edit()
            self.assertFalse(
                build_firmware.manifests_equal(baseline, self.compute()), label
            )
            restore()
            self.assertTrue(
                build_firmware.manifests_equal(baseline, self.compute()), label
            )

    def test_manifest_shape_is_llvm_only(self) -> None:
        baseline = self.compute()
        self.assertEqual(baseline["schema_version"], 5)
        self.assertEqual(baseline["build_version"], 3543)
        self.assertEqual(baseline["package"], "tlsr8266_mesh")
        self.assertEqual(set(baseline), {
            "schema_version",
            "features",
            "package",
            "build_version",
            "build_inputs",
            "ll_inputs",
            "linker_script",
            "linker_script_sha256",
            "tools",
            "toolchain",
            "flags",
        })
        self.assertEqual(
            baseline["linker_script"],
            build_firmware._display_path(self.boot_link),
        )
        self.assertEqual(list(baseline["tools"]), list(build_firmware.TOOL_ORDER))
        resolved_literal = sorted(PRESERVE_ROOTS_LITERAL)
        api_literal = "".join(f"{name}\n" for name in resolved_literal)
        self.assertEqual(
            baseline["flags"],
            {
                "opt_passes": OPT_PASSES_LITERAL,
                "opt_inline_threshold": OPT_INLINE_THRESHOLD_LITERAL,
                "preserve_roots": resolved_literal,
                "preserve_regexes": list(PRESERVE_REGEXES_LITERAL),
                "resolved_preserve_roots": resolved_literal,
                "resolved_preserve_roots_sha256": hashlib.sha256(api_literal.encode()).hexdigest(),
                "llc_flags": build_firmware.LLC_FLAGS,
                "llc_extra_flags": build_firmware.LLC_EXTRA_FLAGS,
                "objcopy_flags": build_firmware.OBJCOPY_FLAGS,
                "ldflags": build_firmware.LLD_FLAGS,
            },
        )
        self.assertEqual(
            baseline["linker_script_sha256"],
            hashlib.sha256(self.boot_link.read_bytes()).hexdigest(),
        )
        self.assertEqual(
            {entry["sha256"] for entry in baseline["ll_inputs"]},
            {
                hashlib.sha256(self.ll_a.read_bytes()).hexdigest(),
                hashlib.sha256(self.ll_b.read_bytes()).hexdigest(),
            },
        )
        paths = [entry["path"] for entry in baseline["ll_inputs"]]
        self.assertEqual(paths, sorted(paths))
        self.assertNotIn("startup_obj_sha256", baseline)

    def test_manifest_is_stable_then_invalidated_per_input(self) -> None:
        baseline = self.compute()
        self.assertTrue(build_firmware.manifests_equal(baseline, self.compute()))

        original_ll = self.ll_a.read_bytes()
        self._assert_edit_invalidates(
            baseline,
            ".ll content",
            lambda: self.ll_a.write_bytes(original_ll + b"\n; edited\n"),
            lambda: self.ll_a.write_bytes(original_ll),
        )

        original_link = self.boot_link.read_bytes()
        self._assert_edit_invalidates(
            baseline,
            "boot.link content",
            lambda: self.boot_link.write_bytes(original_link + b"/* edited */\n"),
            lambda: self.boot_link.write_bytes(original_link),
        )

        with self.subTest("OPT_PASSES"):
            changed = build_firmware.OPT_PASSES + ",tailcallelim"
            with mock.patch.object(build_firmware, "OPT_PASSES", changed):
                self.assertFalse(build_firmware.manifests_equal(baseline, self.compute()))

        with self.subTest("OPT_INLINE_THRESHOLD"):
            with mock.patch.object(build_firmware, "OPT_INLINE_THRESHOLD", 49):
                self.assertFalse(build_firmware.manifests_equal(baseline, self.compute()))

        with self.subTest("OPT_PRESERVE_ROOTS"):
            changed_roots = (*build_firmware.OPT_PRESERVE_ROOTS, "extra_preserve_root")
            with mock.patch.object(build_firmware, "OPT_PRESERVE_ROOTS", changed_roots):
                self.assertFalse(build_firmware.manifests_equal(baseline, self.compute()))

        with self.subTest("OPT_PRESERVE_ROOT_REGEXES"):
            changed_regexes = (*build_firmware.OPT_PRESERVE_ROOT_REGEXES, r"^extra_[A-Za-z0-9_]+$")
            with mock.patch.object(build_firmware, "OPT_PRESERVE_ROOT_REGEXES", changed_regexes):
                self.assertFalse(build_firmware.manifests_equal(baseline, self.compute()))

        with self.subTest("LLD_FLAGS"):
            with mock.patch.object(
                build_firmware, "LLD_FLAGS", "--tc32 --gc-sections --no-rosegment"
            ):
                self.assertFalse(build_firmware.manifests_equal(baseline, self.compute()))

        with self.subTest("feature list"):
            self.assertFalse(
                build_firmware.manifests_equal(baseline, self.compute(features=("rtt",)))
            )

        with self.subTest("package"):
            self.assertFalse(
                build_firmware.manifests_equal(
                    baseline, self.compute(package="fixture-product")
                )
            )

        with self.subTest("linker script path"):
            other_link = _write(self.repo / "sdk/fixture.link", "ENTRY(reset)\n")
            self.assertFalse(
                build_firmware.manifests_equal(
                    baseline, self.compute(linker_script=other_link)
                )
            )

        with self.subTest("tool mtime_ns"):
            llc = self.tools["llc"]
            stat = os.stat(llc)
            os.utime(llc, ns=(stat.st_atime_ns, stat.st_mtime_ns + 1_000_000_000))
            self.assertFalse(build_firmware.manifests_equal(baseline, self.compute()))

        with self.subTest("tool size"):
            opt = self.tools["opt"]
            opt.write_bytes(opt.read_bytes() + b"# grow\n")
            self.assertFalse(build_firmware.manifests_equal(baseline, self.compute()))

    def test_literal_preserve_contract_and_narrow_resolution(self) -> None:
        self.assertEqual(tuple(build_firmware.OPT_PRESERVE_ROOTS), PRESERVE_ROOTS_LITERAL)
        self.assertEqual(tuple(build_firmware.OPT_PRESERVE_ROOT_REGEXES), PRESERVE_REGEXES_LITERAL)

        synthetic = _write(
            self.repo / "synthetic.ll",
            _abi_fixture_ir(
                "define void @__aeabi_memcpy4() { ret void }",
                "declare i8 @_critical_section_1_0_acquire()",
                "declare void @_RNvNtCsgudHjhsztDx_4core9panicking5panic_fmt()",
                "declare void @_RNvNtCsgudHjhsztDx_4core9panicking18panic_bounds_check()",
                "declare void @_RNvNtCsgudHjhsztDx_4core9panicking20panic_cannot_unwind()",
                "declare void @_RNvCsk71k48rTdWK_7___rustc17rust_begin_unwind()",
                "declare void @rust_eh_personality()",
                "declare void @_Unwind_Resume()",
                "declare i32 @memcmp(ptr, ptr, i32)",
                "declare void @tlsr8266_rf_link_slave_data_write()",
                "declare void @tlsr8266_ota_boot_copy()",
                "declare void @tlsr8266_pair_write()",
                "declare void @tlsr8266_dispatch_ota_write()",
                "declare void @tlsr8266_l2cap_att_handler()",
                "declare void @_RNvNtCsgudHjhsztDx_4core9panicking23unreachable_default_msg()",
                "declare void @_RNvNtNtCsgudHjhsztDx_4core9panicking11panic_const23panic_const_rem_by_zero()",
                "define void @unrelated_public_symbol() { ret void }",
            ),
        )
        resolved = build_firmware.resolve_preserve_roots([synthetic])
        self.assertIn("__aeabi_memcpy4", resolved)
        self.assertIn("_critical_section_1_0_acquire", resolved)
        self.assertIn("_RNvNtCsgudHjhsztDx_4core9panicking5panic_fmt", resolved)
        self.assertIn("_RNvNtCsgudHjhsztDx_4core9panicking18panic_bounds_check", resolved)
        self.assertIn("_RNvNtCsgudHjhsztDx_4core9panicking20panic_cannot_unwind", resolved)
        self.assertIn("_RNvCsk71k48rTdWK_7___rustc17rust_begin_unwind", resolved)
        self.assertIn("rust_eh_personality", resolved)
        self.assertIn("_Unwind_Resume", resolved)
        self.assertIn("memcmp", resolved)
        self.assertIn("tlsr8266_ota_boot_copy", resolved)
        # F-8 (#119) retired `tlsr8266_pair_write` and the SPP write gate
        # `tlsr8266_rf_link_slave_data_write` as well: both are generic.
        self.assertNotIn("tlsr8266_pair_write", resolved)
        self.assertNotIn("tlsr8266_rf_link_slave_data_write", resolved)
        # F-7 (#118) retired both: they are no longer roots, so a stale IR symbol
        # of that name must not be kept alive by the preserve list.
        self.assertNotIn("tlsr8266_dispatch_ota_write", resolved)
        self.assertNotIn("tlsr8266_l2cap_att_handler", resolved)
        self.assertNotIn("_RNvNtCsgudHjhsztDx_4core9panicking23unreachable_default_msg", resolved)
        self.assertNotIn("_RNvNtNtCsgudHjhsztDx_4core9panicking11panic_const23panic_const_rem_by_zero", resolved)
        self.assertNotIn("unrelated_public_symbol", resolved)

        stage = self.out / "default"
        api = build_firmware.write_opt_public_api_file(stage, [synthetic])
        self.assertEqual(api, stage / "opt_preserve_api.txt")
        self.assertEqual(api.read_text(encoding="utf-8").splitlines(), resolved)

    def test_missing_irq_handler_definition_raises_build_error(self) -> None:
        synthetic = _write(
            self.repo / "missing-irq.ll",
            "\n".join(
                (
                    "define void @main_entrypoint() { ret void }",
                    # A declaration is not a definition: the ABI root is absent.
                    "declare void @irq_handler()",
                )
            )
            + "\n",
        )
        with self.assertRaises(build_firmware.BuildError) as caught:
            build_firmware.resolve_preserve_roots([synthetic])
        self.assertIn("irq_handler", str(caught.exception))
        self.assertNotIn("main_entrypoint", str(caught.exception))

    def test_missing_main_entrypoint_definition_raises_build_error(self) -> None:
        synthetic = _write(
            self.repo / "missing-main.ll",
            "\n".join(
                (
                    "define void @irq_handler() { ret void }",
                    "declare void @main_entrypoint()",
                )
            )
            + "\n",
        )
        with self.assertRaises(build_firmware.BuildError) as caught:
            build_firmware.resolve_preserve_roots([synthetic])
        self.assertIn("main_entrypoint", str(caught.exception))
        self.assertNotIn("irq_handler", str(caught.exception))

    def test_resolved_preserve_roots_invalidate_cache_and_hash_file(self) -> None:
        baseline = self.compute()
        original_ll = self.ll_a.read_bytes()
        self.ll_a.write_bytes(original_ll + b"\ndeclare void @__aeabi_extra()\n")
        changed = self.compute()
        self.assertFalse(build_firmware.manifests_equal(baseline, changed))
        self.assertIn("__aeabi_extra", changed["flags"]["resolved_preserve_roots"])
        rendered = "".join(
            f"{name}\n" for name in changed["flags"]["resolved_preserve_roots"]
        )
        self.assertEqual(
            changed["flags"]["resolved_preserve_roots_sha256"],
            hashlib.sha256(rendered.encode()).hexdigest(),
        )

    def test_cache_hit_skips_pipeline(self) -> None:
        stage = self.out / "default"
        _write(stage / "merged.o", b"untouched object")
        _write(stage / "lightblemesh", b"elf image")
        _write(stage / "lightblemesh.bin", b"binary image")
        args = build_firmware._build_parser().parse_args(
            [
                "--llc",
                str(self.tools["llc"]),
                "--llvm-link",
                str(self.tools["llvm_link"]),
                "--opt",
                str(self.tools["opt"]),
                "--ld",
                str(self.tools["ld"]),
                "--objcopy",
                str(self.tools["objcopy"]),
            ]
        )

        with mock.patch.object(build_firmware, "REPO_ROOT", self.repo):
            build_firmware._write_json(
                stage / "manifest.json", self.compute(toolchain=FAKE_TOOLCHAIN)
            )
            with mock.patch.object(
                build_firmware, "probe_toolchain", return_value=FAKE_TOOLCHAIN
            ), mock.patch.object(
                build_firmware, "_cargo_build", return_value=[self.ll_a, self.ll_b]
            ), mock.patch.object(build_firmware, "run_command") as runner:
                printed = io.StringIO()
                with contextlib.redirect_stdout(printed):
                    self.assertEqual(build_firmware._run_build(args), 0)

        self.assertIn(CACHE_HIT_MESSAGE, printed.getvalue())
        self.assertIn("Toolchain: rustc 1.102.0-nightly", printed.getvalue())
        runner.assert_not_called()
        self.assertEqual((stage / "merged.o").read_bytes(), b"untouched object")
        self.assertEqual((self.out / "lightblemesh").read_bytes(), b"elf image")
        self.assertEqual((self.out / "lightblemesh.bin").read_bytes(), b"binary image")


class TestBuildInputs(_RepoCase):
    """The cache key must cover every manifest that can change the emitted IR."""

    def _compute_from_driver_inputs(self) -> dict:
        """Build the manifest with exactly the input list the driver collects."""
        return build_firmware.compute_manifest(
            [],
            [self.ll_a, self.ll_b],
            3543,
            build_firmware._build_inputs(self.repo),
            self.boot_link,
            self.tools,
        )

    def test_crate_manifests_and_lockfile_are_hashed(self) -> None:
        pac_manifest = _write(
            self.repo / "rust/crates/tlsr8266-pac/Cargo.toml",
            '[package]\nname = "tlsr8266-pac"\n',
        )
        _write(self.repo / "rust/crates/alpha-sorted-first/Cargo.toml", "[package]\n")
        _write(self.repo / "rust/Cargo.lock", "# lock\n")

        with mock.patch.object(build_firmware, "REPO_ROOT", self.repo):
            baseline = self._compute_from_driver_inputs()

        self.assertEqual(
            [entry["path"] for entry in baseline["build_inputs"]],
            [
                "rust/Cargo.toml",
                "rust/rust-toolchain.toml",
                "rust/Cargo.lock",
                "rust/crates/alpha-sorted-first/Cargo.toml",
                "rust/crates/tlsr8266-pac/Cargo.toml",
                "rust/src/version.rs",
                "sdk/boot.link",
            ],
        )
        self.assertIn(
            {
                "path": "rust/crates/tlsr8266-pac/Cargo.toml",
                "sha256": hashlib.sha256(pac_manifest.read_bytes()).hexdigest(),
            },
            baseline["build_inputs"],
        )

        pac_manifest.write_text(
            '[package]\nname = "tlsr8266-pac"\nedition = "2021"\n', encoding="utf-8"
        )
        with mock.patch.object(build_firmware, "REPO_ROOT", self.repo):
            self.assertFalse(
                build_firmware.manifests_equal(
                    baseline, self._compute_from_driver_inputs()
                )
            )

    def test_absent_lockfile_and_crates_dir_are_tolerated(self) -> None:
        with mock.patch.object(build_firmware, "REPO_ROOT", self.repo):
            manifest = self._compute_from_driver_inputs()
        self.assertEqual(
            [entry["path"] for entry in manifest["build_inputs"]],
            [
                "rust/Cargo.toml",
                "rust/rust-toolchain.toml",
                "rust/src/version.rs",
                "sdk/boot.link",
            ],
        )

    def test_selected_version_file_and_linker_script_join_the_cache_key(self) -> None:
        fixture_version = _write(
            self.repo / "rust/src/fixture_version.rs",
            "pub const BUILD_VERSION: u32 = 3543;\n",
        )
        fixture_link = _write(self.repo / "sdk/fixture.link", "ENTRY(reset)\n")
        with mock.patch.object(build_firmware, "REPO_ROOT", self.repo):
            baseline = self._compute_from_driver_inputs()
            inputs = build_firmware._build_inputs(
                self.repo, version_file=fixture_version, linker_script=fixture_link
            )
            switched = build_firmware.compute_manifest(
                [], [self.ll_a, self.ll_b], 3543, inputs, fixture_link, self.tools
            )

        self.assertEqual(
            [entry["path"] for entry in switched["build_inputs"]][-2:],
            ["rust/src/fixture_version.rs", "sdk/fixture.link"],
        )
        self.assertEqual(switched["linker_script"], "sdk/fixture.link")
        self.assertFalse(build_firmware.manifests_equal(baseline, switched))

    def test_run_build_cache_key_covers_crate_manifests(self) -> None:
        _write(self.repo / "rust/crates/tlsr8266-pac/Cargo.toml", "[package]\n")
        stage = self.out / "default"
        _write(stage / "lightblemesh", b"elf image")
        _write(stage / "lightblemesh.bin", b"binary image")
        args = build_firmware._build_parser().parse_args(
            [
                "--llc",
                str(self.tools["llc"]),
                "--llvm-link",
                str(self.tools["llvm_link"]),
                "--opt",
                str(self.tools["opt"]),
                "--ld",
                str(self.tools["ld"]),
                "--objcopy",
                str(self.tools["objcopy"]),
            ]
        )

        with mock.patch.object(build_firmware, "REPO_ROOT", self.repo):
            seeded = self._compute_from_driver_inputs()
            seeded["toolchain"] = FAKE_TOOLCHAIN
            build_firmware._write_json(stage / "manifest.json", seeded)
            with mock.patch.object(
                build_firmware, "probe_toolchain", return_value=FAKE_TOOLCHAIN
            ), mock.patch.object(
                build_firmware, "_cargo_build", return_value=[self.ll_a, self.ll_b]
            ), mock.patch.object(build_firmware, "run_command") as runner:
                printed = io.StringIO()
                with contextlib.redirect_stdout(printed):
                    self.assertEqual(build_firmware._run_build(args), 0)

        self.assertIn(CACHE_HIT_MESSAGE, printed.getvalue())
        runner.assert_not_called()


class TestProductSelection(_RepoCase):
    """The four flag inputs select a product without touching the driver."""

    def _run_driver(self, extra_args: list[str]) -> tuple[list[tuple], list[list[str]]]:
        args = build_firmware._build_parser().parse_args(
            [
                *extra_args,
                *[
                    part
                    for name in build_firmware.TOOL_ORDER
                    for part in (
                        build_firmware.TOOL_FLAGS[name],
                        str(self.tools[name]),
                    )
                ],
            ]
        )
        cargo_calls: list[tuple] = []
        pipeline_calls: list[list[str]] = []

        def fake_cargo(manifest_path, features, package=build_firmware.DEFAULT_PACKAGE):
            cargo_calls.append((manifest_path, list(features), package))
            return [self.ll_a, self.ll_b]

        def fake_run(cmd, *, cwd=None, capture=False, capture_stderr=False, env=None):
            argv = [str(part) for part in cmd]
            pipeline_calls.append(argv)
            if "-o" in argv:
                output = Path(argv[argv.index("-o") + 1])
            else:
                output = Path(argv[-1])
            output.parent.mkdir(parents=True, exist_ok=True)
            output.write_bytes(b"artifact")
            return subprocess.CompletedProcess(argv, 0)

        with (
            mock.patch.object(build_firmware, "REPO_ROOT", self.repo),
            mock.patch.object(
                build_firmware, "probe_toolchain", return_value=FAKE_TOOLCHAIN
            ),
            mock.patch.object(
                build_firmware, "_cargo_build", side_effect=fake_cargo
            ),
            mock.patch.object(build_firmware, "run_command", side_effect=fake_run),
            contextlib.redirect_stdout(io.StringIO()),
        ):
            self.assertEqual(build_firmware._run_build(args), 0)

        return cargo_calls, pipeline_calls

    def test_help_documents_the_new_flag_defaults(self) -> None:
        parser = build_firmware._build_parser()
        args = parser.parse_args([])
        self.assertEqual(args.package, "tlsr8266_mesh")
        self.assertEqual(args.image_name, "lightblemesh")
        self.assertEqual(args.version_file, "rust/src/version.rs")
        self.assertEqual(args.linker_script, "sdk/boot.link")

        help_text = " ".join(parser.format_help().split())
        for flag in ("--package", "--image-name", "--version-file", "--linker-script"):
            self.assertIn(flag, help_text)
        for default in (
            "tlsr8266_mesh",
            "lightblemesh",
            "rust/src/version.rs",
            "sdk/boot.link",
        ):
            self.assertIn(f"default: {default}", help_text)

    def test_default_selection_keeps_lightblemesh_outputs(self) -> None:
        cargo_calls, _ = self._run_driver([])

        self.assertEqual(
            cargo_calls,
            [(self.repo / "rust/Cargo.toml", [], "tlsr8266_mesh")],
        )
        self.assertEqual((self.out / "lightblemesh").read_bytes(), b"artifact")
        self.assertEqual((self.out / "lightblemesh.bin").read_bytes(), b"artifact")
        manifest = json.loads((self.out / "default" / "manifest.json").read_text())
        self.assertEqual(manifest["package"], "tlsr8266_mesh")
        self.assertEqual(manifest["linker_script"], "sdk/boot.link")

    def test_fixture_selection_uses_package_image_and_linker_script(self) -> None:
        linker = _write(self.repo / "sdk/fixture.link", "ENTRY(reset)\n")
        cargo_calls, pipeline_calls = self._run_driver(
            [
                "--package",
                "fixture-product",
                "--image-name",
                "fixture_switch",
                "--linker-script",
                "sdk/fixture.link",
            ]
        )

        self.assertEqual(
            cargo_calls,
            [(self.repo / "rust/Cargo.toml", [], "fixture-product")],
        )
        self.assertEqual((self.out / "fixture_switch").read_bytes(), b"artifact")
        self.assertEqual((self.out / "fixture_switch.bin").read_bytes(), b"artifact")
        self.assertFalse((self.out / "lightblemesh").exists())
        self.assertFalse((self.out / "lightblemesh.bin").exists())

        # Stage paths carry the selected stem, and the default stage copy is the
        # per-feature directory the Makefile documents.
        self.assertTrue((self.out / "default" / "fixture_switch").is_file())
        self.assertTrue((self.out / "default" / "fixture_switch.bin").is_file())

        manifest = json.loads((self.out / "default" / "manifest.json").read_text())
        self.assertEqual(manifest["package"], "fixture-product")
        self.assertEqual(manifest["linker_script"], "sdk/fixture.link")

        ld_call = next(
            argv for argv in pipeline_calls if argv[0] == str(self.tools["ld"])
        )
        script_index = ld_call.index("-T") + 1
        self.assertEqual(ld_call[script_index], str(linker))
        self.assertEqual(
            ld_call[script_index], str(self.repo / manifest["linker_script"])
        )


class TestPipelineCommands(_TempCase):
    """Pin the normative argv of the five-step pure-LLVM pipeline.

    The flags are a contract shared with the recorded byte-identical image; this
    is the only CI-visible guard on them, so every element below is asserted
    literally rather than read back from the module.
    """

    def test_stage_paths_and_argv_are_frozen(self) -> None:
        stage = self.root / "_build" / "default"
        linker = self.root / "sdk" / "boot.link"
        tools = {name: Path(f"/tools/{name}") for name in build_firmware.TOOL_ORDER}
        ll_paths = [Path("/ir/alpha-11111111.ll"), Path("/ir/beta-22222222.ll")]

        self.assertEqual(
            build_firmware._stage_paths(stage),
            {
                "bc": str(stage / "merged.bc"),
                "opt_bc": str(stage / "merged_opt.bc"),
                "obj": str(stage / "merged.o"),
                "elf": str(stage / "lightblemesh"),
                "bin": str(stage / "lightblemesh.bin"),
                "preserve_api": str(stage / "opt_preserve_api.txt"),
            },
        )

        commands = build_firmware._pipeline_commands(
            stage, ll_paths, tools, 3543, linker
        )

        self.assertEqual(
            [label for label, _ in commands],
            ["llvm-link", "opt", "llc", "ld", "objcopy"],
        )
        self.assertEqual(
            [argv for _, argv in commands],
            [
                [
                    "/tools/llvm_link",
                    "/ir/alpha-11111111.ll",
                    "/ir/beta-22222222.ll",
                    "-o",
                    str(stage / "merged.bc"),
                ],
                [
                    "/tools/opt",
                    f"-passes={OPT_PASSES_LITERAL}",
                    "-inline-threshold=50",
                    f"-internalize-public-api-file={stage / 'opt_preserve_api.txt'}",
                    str(stage / "merged.bc"),
                    "-o",
                    str(stage / "merged_opt.bc"),
                ],
                [
                    "/tools/llc",
                    "-march=thumb",
                    "-mcpu=arm9",
                    "-mattr=+soft-float,-v6,+tc32",
                    "--filetype=obj",
                    "--function-sections",
                    "--data-sections",
                    str(stage / "merged_opt.bc"),
                    "-o",
                    str(stage / "merged.o"),
                ],
                [
                    "/tools/ld",
                    "--tc32",
                    "--gc-sections",
                    "-T",
                    str(linker),
                    "--defsym=BUILD_VERSION=3543",
                    "-o",
                    str(stage / "lightblemesh"),
                    str(stage / "merged.o"),
                ],
                [
                    "/tools/objcopy",
                    "-O",
                    "binary",
                    str(stage / "lightblemesh"),
                    str(stage / "lightblemesh.bin"),
                ],
            ],
        )
        with self.subTest("llc emits the final object directly"):
            self.assertEqual(commands[2][1][-1], str(stage / "merged.o"))
            self.assertIn("--filetype=obj", commands[2][1])
            self.assertIn("+tc32", " ".join(commands[2][1]))
        with self.subTest("ld.lld links the single merged object"):
            self.assertEqual(commands[3][1][-1], str(stage / "merged.o"))
            self.assertIn("--tc32", commands[3][1])
        with self.subTest("internalize is the only inlining boundary"):
            opt_argv = commands[1][1]
            opt_passes = next(
                arg[len("-passes=") :]
                for arg in opt_argv
                if arg.startswith("-passes=")
            )
            self.assertEqual(opt_passes, OPT_PASSES_LITERAL)
            self.assertIn("-inline-threshold=50", opt_argv)
            self.assertNotIn("always-inline", opt_passes)
            self.assertNotIn("inline", opt_passes)
            self.assertNotRegex(opt_passes, r"(?:^|,)strip(?:-|,|$)")
            self.assertNotRegex(opt_passes, r"(?:^|,)strip-dead")

    def test_image_name_selects_stage_and_output_stem(self) -> None:
        stage = self.root / "_build" / "default"
        linker = self.root / "sdk" / "boot.link"
        tools = {name: Path(f"/tools/{name}") for name in build_firmware.TOOL_ORDER}

        paths = build_firmware._stage_paths(stage, "fixture_switch")
        self.assertEqual(paths["elf"], str(stage / "fixture_switch"))
        self.assertEqual(paths["bin"], str(stage / "fixture_switch.bin"))

        commands = build_firmware._pipeline_commands(
            stage, [], tools, 1, linker, "fixture_switch"
        )
        ld_argv = next(argv for label, argv in commands if label == "ld")
        self.assertEqual(ld_argv[-2], str(stage / "fixture_switch"))
        self.assertEqual(
            commands[-1][1][-2:],
            [str(stage / "fixture_switch"), str(stage / "fixture_switch.bin")],
        )

    def test_linker_script_flag_and_manifest_agree(self) -> None:
        stage = self.root / "_build" / "default"
        linker = _write(self.root / "sdk" / "fixture.link", "ENTRY(reset)\n")
        ll_path = _write(self.root / "ir" / "alpha-11111111.ll", _abi_fixture_ir())
        tools = {name: Path(f"/tools/{name}") for name in build_firmware.TOOL_ORDER}
        ll_paths = [ll_path]

        commands = build_firmware._pipeline_commands(
            stage, ll_paths, tools, 7, linker
        )
        ld_argv = next(argv for label, argv in commands if label == "ld")

        tool_paths = {
            name: _executable(self.root / "tools" / name)
            for name in build_firmware.TOOL_ORDER
        }
        cargo_toml = _write(self.root / "rust" / "Cargo.toml", "[workspace]\n")
        with mock.patch.object(build_firmware, "REPO_ROOT", self.root):
            manifest = build_firmware.compute_manifest(
                [], ll_paths, 7, [cargo_toml], linker, tool_paths
            )
            self.assertEqual(
                build_firmware._display_path(linker), manifest["linker_script"]
            )

        script_index = ld_argv.index("-T") + 1
        self.assertEqual(ld_argv[script_index], str(linker))
        self.assertEqual(
            ld_argv[script_index], str(self.root / manifest["linker_script"])
        )
        self.assertEqual(manifest["linker_script"], "sdk/fixture.link")
        self.assertEqual(
            manifest["linker_script_sha256"],
            hashlib.sha256(linker.read_bytes()).hexdigest(),
        )


class TestBuildVersion(_RepoCase):
    def test_reads_static_and_const_declarations(self) -> None:
        _write(self.version_rs, "pub static BUILD_VERSION: u32 = 42;\n")
        self.assertEqual(build_firmware.read_build_version(self.repo), 42)
        _write(self.version_rs, "pub const BUILD_VERSION: u32 = 3543;\n")
        self.assertEqual(build_firmware.read_build_version(self.repo), 3543)

    def test_rejects_missing_file(self) -> None:
        self.version_rs.unlink()
        with self.assertRaises(build_firmware.BuildError) as caught:
            build_firmware.read_build_version(self.repo)
        self.assertIn(str(self.version_rs), str(caught.exception))
        self.assertEqual(caught.exception.exit_code, 2)

    def test_rejects_unparsable_file(self) -> None:
        _write(self.version_rs, "// no version here\n")
        with self.assertRaises(build_firmware.BuildError) as caught:
            build_firmware.read_build_version(self.repo)
        self.assertIn("no BUILD_VERSION", str(caught.exception))
        self.assertEqual(caught.exception.exit_code, 2)


def _compiler_message(rendered: str | None, level: str = "warning") -> str:
    return json.dumps(
        {
            "reason": "compiler-message",
            "message": {"level": level, "rendered": rendered},
        }
    )


class TestCargoDiagnostics(_RepoCase):
    def test_render_cargo_messages_writes_rendered_diagnostics(self) -> None:
        deps = self.repo / DEPS_REL
        lines = [
            "   Compiling app v0.1.0",
            "{not json",
            _artifact(deps / "libalpha-11111111.rlib"),
            _compiler_message(None),
            _compiler_message("   \n"),
            _compiler_message("warning: unused variable\n --> src/lib.rs:3:9\n"),
            _compiler_message("error[E0425]: cannot find value", level="error"),
        ]
        stderr = io.StringIO()
        count = build_firmware.render_cargo_messages(lines, stream=stderr)
        self.assertEqual(count, 2)
        self.assertEqual(
            stderr.getvalue(),
            "warning: unused variable\n --> src/lib.rs:3:9\n"
            "error[E0425]: cannot find value\n",
        )

    def test_cargo_build_renders_warnings_on_success(self) -> None:
        deps = self.repo / DEPS_REL
        alpha_rlib = _write(deps / "libalpha-11111111.rlib", "alpha rlib")
        stdout = "\n".join(
            [
                _compiler_message("warning: sample warning\n"),
                _artifact(alpha_rlib),
                json.dumps({"reason": "build-finished", "success": True}),
            ]
        )
        proc = subprocess.CompletedProcess(["cargo"], 0, stdout=stdout)
        stderr = io.StringIO()
        with mock.patch.object(
            build_firmware, "run_command", return_value=proc
        ), contextlib.redirect_stderr(stderr):
            ll_paths = build_firmware._cargo_build(self.repo / "rust/Cargo.toml", [])

        self.assertEqual(ll_paths, [self.ll_a])
        self.assertEqual(stderr.getvalue(), "warning: sample warning\n")

    def test_cargo_build_renders_errors_on_failure_before_raising(self) -> None:
        stdout = "\n".join(
            [
                _compiler_message("warning: earlier warning\n"),
                _compiler_message(
                    "error[E0308]: mismatched types\n --> src/lib.rs:10:5\n",
                    level="error",
                ),
                json.dumps({"reason": "build-finished", "success": False}),
            ]
        )
        proc = subprocess.CompletedProcess(["cargo"], 101, stdout=stdout)
        stderr = io.StringIO()
        with mock.patch.object(
            build_firmware, "run_command", return_value=proc
        ), contextlib.redirect_stderr(stderr):
            with self.assertRaises(build_firmware.BuildError) as caught:
                build_firmware._cargo_build(self.repo / "rust/Cargo.toml", [])

        self.assertEqual(caught.exception.exit_code, 1)
        self.assertIn("cargo build failed with exit code 101", str(caught.exception))
        self.assertIn("warning: earlier warning", stderr.getvalue())
        self.assertIn("error[E0308]: mismatched types", stderr.getvalue())


class TestToolchainProvenance(_RepoCase):
    def test_parse_rustc_version_and_llc_version(self) -> None:
        rustc = build_firmware.parse_rustc_version(RUSTC_VV_SAMPLE)
        self.assertEqual(
            rustc,
            {
                "release": "1.102.0-nightly",
                "commit": "6905905bb7727fd0f9223f5fdc9ad4e62236d5a2",
                "llvm_version": "23.1.6",
                "llvm_major": 23,
            },
        )
        llc = build_firmware.parse_llc_version(LLC_VERSION_SAMPLE)
        self.assertEqual(llc, {"llvm_version": "23.1.7", "llvm_major": 23})

        with self.assertRaises(build_firmware.BuildError) as bad_rustc:
            build_firmware.parse_rustc_version("rustc 1.0.0\n")
        self.assertEqual(bad_rustc.exception.exit_code, 2)

        with self.assertRaises(build_firmware.BuildError) as bad_llc:
            build_firmware.parse_llc_version("no version line\n")
        self.assertEqual(bad_llc.exception.exit_code, 2)

    def test_probe_toolchain_rejects_llc_without_tc32(self) -> None:
        with mock.patch.object(
            build_firmware,
            "run_command",
            return_value=subprocess.CompletedProcess(
                ["llc"],
                0,
                stdout="",
                stderr="'+tc32' is not a recognized feature (ignoring feature)",
            ),
        ):
            with self.assertRaises(build_firmware.BuildError) as caught:
                build_firmware._probe_tc32_feature(self.tools["llc"])
        self.assertEqual(caught.exception.exit_code, 2)
        self.assertIn("+tc32", str(caught.exception))

    def test_probe_toolchain_accepts_older_or_equal_llvm(self) -> None:
        rust_dir = self.repo / "rust"
        calls: list[tuple[list[str], Path | None]] = []

        def fake_run(cmd, *, cwd=None, capture=False, capture_stderr=False, env=None):
            argv = [str(part) for part in cmd]
            calls.append((argv, cwd))
            if argv[0] == "rustc":
                return subprocess.CompletedProcess(argv, 0, stdout=RUSTC_VV_SAMPLE)
            return subprocess.CompletedProcess(argv, 0, stdout=LLC_VERSION_SAMPLE)

        with mock.patch.object(
            build_firmware, "_probe_tc32_feature"
        ), mock.patch.object(build_firmware, "run_command", side_effect=fake_run):
            info = build_firmware.probe_toolchain(rust_dir, self.tools["llc"])

        self.assertEqual(info, FAKE_TOOLCHAIN)
        self.assertEqual(
            calls,
            [
                (["rustc", "-vV"], rust_dir),
                ([str(self.tools["llc"]), "--version"], None),
            ],
        )

        older_rustc = RUSTC_VV_SAMPLE.replace("23.1.6", "22.1.0")
        with mock.patch.object(
            build_firmware, "_probe_tc32_feature"
        ), mock.patch.object(
            build_firmware,
            "run_command",
            side_effect=[
                subprocess.CompletedProcess(["rustc"], 0, stdout=older_rustc),
                subprocess.CompletedProcess(["llc"], 0, stdout=LLC_VERSION_SAMPLE),
            ],
        ):
            older_info = build_firmware.probe_toolchain(rust_dir, self.tools["llc"])
        self.assertEqual(older_info["rustc_llvm_major"], 22)
        self.assertEqual(older_info["fork_llvm_major"], 23)

    def test_probe_toolchain_rejects_newer_rustc_llvm(self) -> None:
        newer_rustc = RUSTC_VV_SAMPLE.replace("23.1.6", "24.0.0")
        with mock.patch.object(
            build_firmware, "_probe_tc32_feature"
        ), mock.patch.object(
            build_firmware,
            "run_command",
            side_effect=[
                subprocess.CompletedProcess(["rustc"], 0, stdout=newer_rustc),
                subprocess.CompletedProcess(["llc"], 0, stdout=LLC_VERSION_SAMPLE),
            ],
        ):
            with self.assertRaises(build_firmware.BuildError) as caught:
                build_firmware.probe_toolchain(self.repo / "rust", self.tools["llc"])

        self.assertEqual(caught.exception.exit_code, 2)
        message = str(caught.exception)
        self.assertIn("24.0.0", message)
        self.assertIn("23.1.7", message)
        self.assertIn("retsimx/llvm-project", message)
        self.assertIn("rust/rust-toolchain.toml", message)

    def test_probe_toolchain_failure_raises_exit_2(self) -> None:
        with mock.patch.object(
            build_firmware,
            "run_command",
            side_effect=FileNotFoundError("rustc not found"),
        ):
            with self.assertRaises(build_firmware.BuildError) as caught:
                build_firmware.probe_toolchain(self.repo / "rust", self.tools["llc"])
        self.assertEqual(caught.exception.exit_code, 2)

        with mock.patch.object(
            build_firmware,
            "run_command",
            return_value=subprocess.CompletedProcess(["rustc"], 1, stdout=""),
        ):
            with self.assertRaises(build_firmware.BuildError) as caught:
                build_firmware.probe_toolchain(self.repo / "rust", self.tools["llc"])
        self.assertEqual(caught.exception.exit_code, 2)

    def test_manifest_invalidated_when_toolchain_changes(self) -> None:
        baseline = self.compute(toolchain=FAKE_TOOLCHAIN)
        for key, replacement in (
            ("rustc_release", "1.103.0-nightly"),
            ("rustc_commit", "deadbeef00000000000000000000000000000000"),
            ("rustc_llvm", "23.1.7"),
            ("fork_llvm", "23.1.8"),
        ):
            with self.subTest(changed=key):
                mutated = dict(FAKE_TOOLCHAIN)
                mutated[key] = replacement
                self.assertFalse(
                    build_firmware.manifests_equal(
                        baseline, self.compute(toolchain=mutated)
                    )
                )

    def test_run_build_probes_toolchain_prints_summary_and_hits_cache(self) -> None:
        stage = self.out / "default"
        _write(stage / "lightblemesh", b"elf")
        _write(stage / "lightblemesh.bin", b"bin")
        args = build_firmware._build_parser().parse_args(
            [
                "--llc",
                str(self.tools["llc"]),
                "--llvm-link",
                str(self.tools["llvm_link"]),
                "--opt",
                str(self.tools["opt"]),
                "--ld",
                str(self.tools["ld"]),
                "--objcopy",
                str(self.tools["objcopy"]),
            ]
        )
        seen: list[tuple[list[str], Path | None]] = []

        def fake_run(cmd, *, cwd=None, capture=False, capture_stderr=False, env=None):
            argv = [str(part) for part in cmd]
            seen.append((argv, cwd))
            if argv == ["rustc", "-vV"]:
                return subprocess.CompletedProcess(argv, 0, stdout=RUSTC_VV_SAMPLE)
            if argv == [str(self.tools["llc"]), "--version"]:
                return subprocess.CompletedProcess(argv, 0, stdout=LLC_VERSION_SAMPLE)
            raise AssertionError(f"unexpected pipeline command: {argv}")

        with mock.patch.object(build_firmware, "REPO_ROOT", self.repo):
            build_firmware._write_json(
                stage / "manifest.json", self.compute(toolchain=FAKE_TOOLCHAIN)
            )
            with mock.patch.object(
                build_firmware, "_probe_tc32_feature"
            ), mock.patch.object(
                build_firmware, "_cargo_build", return_value=[self.ll_a, self.ll_b]
            ), mock.patch.object(
                build_firmware, "run_command", side_effect=fake_run
            ):
                printed = io.StringIO()
                with contextlib.redirect_stdout(printed):
                    self.assertEqual(build_firmware._run_build(args), 0)

        out = printed.getvalue()
        self.assertIn(
            "Toolchain: rustc 1.102.0-nightly (6905905bb, LLVM 23.1.6) -> llc LLVM 23.1.7",
            out,
        )
        self.assertIn(CACHE_HIT_MESSAGE, out)
        self.assertEqual(
            seen,
            [
                (["rustc", "-vV"], self.repo / "rust"),
                ([str(self.tools["llc"]), "--version"], None),
            ],
        )


if __name__ == "__main__":
    unittest.main()
