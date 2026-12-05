"""Unit tests for the stdlib HIL acceptance driver."""

from __future__ import annotations

import contextlib
import io
import json
import re
import sys
import tempfile
import unittest
from pathlib import Path
from unittest import mock

REPO_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO_ROOT / "sdk"))

import hil_acceptance  # noqa: E402

MAKEFILE_PATH = REPO_ROOT / "Makefile"


def _write(path: Path, content: bytes) -> Path:
    target = Path(path)
    target.parent.mkdir(parents=True, exist_ok=True)
    target.write_bytes(content)
    return target


def _specs() -> list[hil_acceptance.ImageSpec]:
    return hil_acceptance.image_specs(hil_acceptance.load_matrix())


def _fixture_spec() -> hil_acceptance.ImageSpec:
    return _specs()[-1]


def _bench() -> dict:
    return {
        "host": "root@10.0.0.150",
        "artifacts_dir": "/root/hil-accept/artifacts",
        "runner": "/root/hil-accept/run.sh",
    }


class TestHilMatrix(unittest.TestCase):
    def test_matrix_is_secret_free_and_covers_profiles_and_stages(self) -> None:
        matrix = hil_acceptance.load_matrix()
        self.assertTrue(matrix["secret_free"])
        self.assertEqual(matrix["stages"], [0, 1, 2, 3, 4, 5, 6])
        self.assertEqual(
            set(matrix["images"]),
            {"rtt", "base", "next", "fixture"},
        )
        for name in ("rtt", "base", "next", "fixture"):
            self.assertEqual(matrix["images"][name]["elf"], f"{name}.elf")
            self.assertEqual(matrix["images"][name]["bin"], f"{name}.bin")

        self.assertEqual(matrix["build"]["image"], "lightblemesh")
        self.assertEqual(matrix["build"]["package"], "tlsr8266_mesh")

        self.assertEqual(matrix["bench"]["host"], "root@10.0.0.150")
        self.assertEqual(matrix["bench"]["artifacts_dir"], "/root/hil-accept/artifacts")
        self.assertEqual(matrix["bench"]["runner"], "/root/hil-accept/run.sh")
        self.assertEqual(matrix["preflight"]["dut_mesh_addr_range"], [1, 63])
        self.assertFalse(matrix["preflight"]["allow_silent_fallback"])

        self.assertEqual(matrix["profiles"]["12mhz"]["stages"], [0, 1, 2, 3, 4, 5, 6])
        self.assertEqual(matrix["profiles"]["16mhz"]["stages"], [0, 1, 2, 3, 4])
        self.assertEqual(
            matrix["profiles"]["16mhz"]["timing_sensitive_stages"], [0, 1, 2, 3, 4]
        )

        serialized = json.dumps(matrix)
        self.assertNotIn(".env", serialized)
        self.assertNotIn("AA:BB", serialized)

    def test_fixture_image_declares_its_own_selection(self) -> None:
        fixture = hil_acceptance.load_matrix()["images"]["fixture"]
        self.assertEqual(fixture["features"], "rtt")
        self.assertEqual(fixture["package"], "fixture-product")
        self.assertEqual(fixture["image"], "fixture_switch")
        self.assertEqual(
            fixture["version_file"], "rust/crates/fixture-product/src/version.rs"
        )
        self.assertEqual(
            fixture["description"],
            "Non-shipping fixture product (RTT), HIL stage 6 only",
        )

    def test_stage_six_assertions_match_the_stage(self) -> None:
        matrix = hil_acceptance.load_matrix()
        self.assertEqual(
            matrix["stage_assertions"]["6"],
            [
                "fixture RTT boot banner and HEARTBEAT present, zero panics",
                "fixture advertises its own identity out of mesh",
                "unauthenticated read of the product characteristic is refused with ATT 0x08",
                "pairing with mesh_add.py commits the over-mesh credential switch",
                "product mesh command and reply over the BLE bridge",
                "product GATT read, write and notify",
                "lamp image restored and advertising out of mesh",
            ],
        )

    def test_image_specs_merge_the_build_defaults_in_staging_order(self) -> None:
        specs = _specs()
        self.assertEqual(
            [spec.name for spec in specs], ["rtt", "base", "next", "fixture"]
        )
        for spec in specs[:3]:
            self.assertFalse(spec.gated)
            self.assertEqual(spec.package, "tlsr8266_mesh")
            self.assertEqual(spec.image, "lightblemesh")
            self.assertEqual(spec.version_file, "")
        self.assertEqual([spec.features for spec in specs], ["rtt", "", "", "rtt"])

        fixture = specs[3]
        self.assertTrue(fixture.gated)
        self.assertEqual(fixture.package, "fixture-product")
        self.assertEqual(fixture.image, "fixture_switch")
        self.assertEqual(
            fixture.version_file, "rust/crates/fixture-product/src/version.rs"
        )

    def test_build_section_is_required(self) -> None:
        matrix = hil_acceptance.load_matrix()
        del matrix["build"]
        with self.assertRaises(hil_acceptance.HilError):
            hil_acceptance.validate_matrix(matrix)

    def test_matrix_cannot_pin_a_path_in_the_image_stem(self) -> None:
        matrix = hil_acceptance.load_matrix()
        matrix["build"]["image"] = "../lightblemesh"
        with self.assertRaises(hil_acceptance.HilError):
            hil_acceptance.validate_matrix(matrix)

    def test_validation_rejects_a_partial_fixture_selection(self) -> None:
        for key in ("package", "image", "version_file"):
            matrix = hil_acceptance.load_matrix()
            del matrix["images"]["fixture"][key]
            with self.subTest(key=key):
                with self.assertRaises(hil_acceptance.HilError):
                    hil_acceptance.validate_matrix(matrix)

    def test_validation_rejects_a_path_bearing_fixture_image(self) -> None:
        for value in ("../fixture_switch", "gateway/fixture_switch", ".."):
            matrix = hil_acceptance.load_matrix()
            matrix["images"]["fixture"]["image"] = value
            with self.subTest(value=value):
                with self.assertRaises(hil_acceptance.HilError):
                    hil_acceptance.validate_matrix(matrix)

    def test_validation_rejects_a_path_bearing_fixture_version_file(self) -> None:
        for value in ("/abs/version.rs", "../version.rs", "rust/../../version.rs"):
            matrix = hil_acceptance.load_matrix()
            matrix["images"]["fixture"]["version_file"] = value
            with self.subTest(value=value):
                with self.assertRaises(hil_acceptance.HilError):
                    hil_acceptance.validate_matrix(matrix)

    def test_validation_rejects_a_missing_fixture_image(self) -> None:
        matrix = hil_acceptance.load_matrix()
        del matrix["images"]["fixture"]
        with self.assertRaises(hil_acceptance.HilError):
            hil_acceptance.validate_matrix(matrix)

    def test_validation_rejects_an_out_of_range_profile_stage(self) -> None:
        for profile, key in (
            ("12mhz", "stages"),
            ("16mhz", "stages"),
            ("16mhz", "timing_sensitive_stages"),
        ):
            matrix = hil_acceptance.load_matrix()
            matrix["profiles"][profile][key] = [0, 7]
            with self.subTest(profile=profile, key=key):
                with self.assertRaises(hil_acceptance.HilError):
                    hil_acceptance.validate_matrix(matrix)

    def test_validation_keeps_stages_mandatory_and_checks_extra_stage_lists(self) -> None:
        # `stages` is read directly by main(), so a profile that declares only
        # an extra *_stages list must be rejected here, not crash later.
        matrix = hil_acceptance.load_matrix()
        profile = matrix["profiles"]["12mhz"]
        profile["timing_sensitive_stages"] = [0, 1]
        del profile["stages"]
        with self.assertRaises(hil_acceptance.HilError) as caught:
            hil_acceptance.validate_matrix(matrix)
        self.assertIn("12mhz", str(caught.exception))

        matrix = hil_acceptance.load_matrix()
        matrix["profiles"]["12mhz"]["timing_sensitive_stages"] = [0, 7]
        with self.assertRaises(hil_acceptance.HilError) as caught:
            hil_acceptance.validate_matrix(matrix)
        self.assertIn("timing_sensitive_stages", str(caught.exception))


class TestHilBuildPaths(unittest.TestCase):
    def test_default_profile_keeps_the_shared_build_directory(self) -> None:
        self.assertEqual(
            hil_acceptance.image_artifact_paths(Path("/worktree"), "lightblemesh", ""),
            (
                Path("/worktree/_build/lightblemesh"),
                Path("/worktree/_build/lightblemesh.bin"),
            ),
        )

    def test_feature_profile_reads_its_own_build_directory(self) -> None:
        self.assertEqual(
            hil_acceptance.image_artifact_paths(Path("/worktree"), "lightblemesh", "rtt"),
            (
                Path("/worktree/_build/rtt/lightblemesh"),
                Path("/worktree/_build/rtt/lightblemesh.bin"),
            ),
        )

    def test_build_image_stages_the_feature_profile_artifact(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            worktree = root / "worktree"
            staging = root / "staging"
            staging.mkdir()
            _write(worktree / "_build" / "rtt" / "lightblemesh", b"ELF")
            _write(worktree / "_build" / "rtt" / "lightblemesh.bin", b"BIN")
            # The shared default copy is present but must not be used.
            _write(worktree / "_build" / "lightblemesh", b"STALE")

            with mock.patch.object(hil_acceptance.subprocess, "run") as run:
                staged = hil_acceptance.build_image(
                    worktree, Path("/toolchain"), _specs()[0], staging
                )

            command = run.call_args.args[0]
            self.assertIn("FEATURES=rtt", command)
            self.assertIn("PACKAGE=tlsr8266_mesh", command)
            self.assertIn("TARGET=lightblemesh", command)
            self.assertEqual(run.call_args.kwargs["cwd"], str(worktree))
            self.assertEqual(staged["elf"], staging / "rtt.elf")
            self.assertEqual(staged["elf"].read_bytes(), b"ELF")
            self.assertEqual(staged["bin"].read_bytes(), b"BIN")

    def test_fixture_build_gates_its_own_stack_and_stages_the_baseline(self) -> None:
        spec = _fixture_spec()
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            worktree = root / "worktree"
            staging = root / "staging"
            staging.mkdir()
            _write(worktree / "_build" / "rtt" / "fixture_switch", b"ELF")
            _write(worktree / "_build" / "rtt" / "fixture_switch.bin", b"BIN")
            _write(worktree / "_build" / "stack-baseline-fixture.json", b'{"irq_max": 1}')

            with mock.patch.object(hil_acceptance.subprocess, "run") as run:
                staged = hil_acceptance.build_image(
                    worktree, Path("/toolchain"), spec, staging
                )

            self.assertEqual(run.call_count, 2)
            build, gate = (call.args[0] for call in run.call_args_list)
            self.assertEqual(build[0], "make")
            self.assertIn("FEATURES=rtt", build)
            self.assertIn("PACKAGE=fixture-product", build)
            self.assertIn("TARGET=fixture_switch", build)
            self.assertIn(
                "VERSION_FILE=rust/crates/fixture-product/src/version.rs", build
            )
            self.assertFalse(any(part.startswith("STACK_BASELINE=") for part in build))

            self.assertEqual(gate[: len(build)], build)
            self.assertIn("STACK_BASELINE=_build/stack-baseline-fixture.json", gate)
            self.assertIn("LLVM_OBJDUMP=/toolchain/llvm-objdump", gate)
            self.assertIn("LLVM_NM=/toolchain/llvm-nm", gate)
            self.assertEqual(gate[-2:], ["stack-check", "image-size-check"])

            self.assertEqual(set(staged), {"elf", "bin", "stack"})
            self.assertEqual(staged["elf"], staging / "fixture.elf")
            self.assertEqual(staged["elf"].read_bytes(), b"ELF")
            self.assertEqual(staged["bin"], staging / "fixture.bin")
            self.assertEqual(staged["bin"].read_bytes(), b"BIN")
            self.assertEqual(staged["stack"], staging / "fixture.stack.json")
            self.assertEqual(staged["stack"].read_bytes(), b'{"irq_max": 1}')

    def test_default_images_emit_no_version_file_and_no_gate(self) -> None:
        for spec in _specs()[:3]:
            with tempfile.TemporaryDirectory() as tmp:
                root = Path(tmp)
                worktree = root / "worktree"
                staging = root / "staging"
                staging.mkdir()
                elf, bin_path = hil_acceptance.image_artifact_paths(
                    worktree, spec.image, spec.features
                )
                _write(elf, b"ELF")
                _write(bin_path, b"BIN")

                with mock.patch.object(hil_acceptance.subprocess, "run") as run:
                    staged = hil_acceptance.build_image(
                        worktree, Path("/toolchain"), spec, staging
                    )

                with self.subTest(image=spec.name):
                    self.assertEqual(run.call_count, 1)
                    command = run.call_args.args[0]
                    self.assertFalse(
                        any(part.startswith("VERSION_FILE=") for part in command)
                    )
                    self.assertNotIn("stack-check", command)
                    self.assertNotIn("image-size-check", command)
                    self.assertEqual(set(staged), {"elf", "bin"})

    def test_build_image_fails_instead_of_reading_the_shared_copy(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            worktree = root / "worktree"
            staging = root / "staging"
            staging.mkdir()
            _write(worktree / "_build" / "lightblemesh", b"STALE")
            _write(worktree / "_build" / "lightblemesh.bin", b"STALE")

            with mock.patch.object(hil_acceptance.subprocess, "run"):
                with self.assertRaises(hil_acceptance.HilError):
                    hil_acceptance.build_image(
                        worktree, Path("/toolchain"), _specs()[0], staging
                    )


class TestHilToolchain(unittest.TestCase):
    """The gate needs the analyser's tools, not just the build's."""

    TOOLS = (
        "llc",
        "llvm-link",
        "opt",
        "ld.lld",
        "llvm-objcopy",
        "llvm-objdump",
        "llvm-nm",
    )

    def _toolchain(self, root: Path) -> Path:
        toolchain = root / "bin"
        for name in self.TOOLS:
            _write(toolchain / name, b"")
        return toolchain

    def test_validate_toolchain_accepts_a_complete_directory(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            toolchain = self._toolchain(Path(tmp))
            self.assertEqual(
                hil_acceptance.validate_toolchain(str(toolchain)), toolchain
            )

    def test_validate_toolchain_rejects_a_missing_analyser_tool(self) -> None:
        for missing in ("llvm-objdump", "llvm-nm"):
            with tempfile.TemporaryDirectory() as tmp:
                toolchain = self._toolchain(Path(tmp))
                (toolchain / missing).unlink()
                with self.subTest(missing=missing):
                    with self.assertRaises(hil_acceptance.HilError) as caught:
                        hil_acceptance.validate_toolchain(str(toolchain))
                    self.assertIn(missing, str(caught.exception))


class TestHilCli(unittest.TestCase):
    def test_parse_args(self) -> None:
        args = hil_acceptance.parse_args([
            "--profile", "16mhz",
            "--stages", "0,2,5",
            "--toolchain-bin", "/tmp/toolchain",
            "--skip-build",
            "--dry-run",
        ])
        self.assertEqual(args.profile, "16mhz")
        self.assertEqual(args.stages, "0,2,5")
        self.assertEqual(args.toolchain_bin, "/tmp/toolchain")
        self.assertTrue(args.skip_build)
        self.assertTrue(args.dry_run)

    def test_parse_stages(self) -> None:
        self.assertEqual(hil_acceptance.parse_stages("0,2,6", [0, 1]), [0, 2, 6])
        self.assertEqual(hil_acceptance.parse_stages(None, [0, 1, 2]), [0, 1, 2])
        with self.assertRaises(hil_acceptance.HilError):
            hil_acceptance.parse_stages("1,1,7", [0])

    def test_dry_run_does_not_build_or_invoke_subprocesses(self) -> None:
        buf = io.StringIO()
        with (
            mock.patch.object(hil_acceptance.subprocess, "run") as run,
            contextlib.redirect_stdout(buf),
        ):
            code = hil_acceptance.main([
                "--profile", "12mhz",
                "--skip-build",
                "--dry-run",
            ])

        self.assertEqual(code, 0)
        run.assert_not_called()
        out = buf.getvalue()
        self.assertIn("DRY-RUN", out)
        self.assertIn("scp", out)
        self.assertIn("ssh", out)
        self.assertIn("stages=0,1,2,3,4,5,6", out)
        for name in ("rtt", "base", "next", "fixture"):
            self.assertIn(f"{name}.elf", out)
            self.assertIn(f"{name}.bin", out)
        self.assertIn("fixture.stack.json", out)

    def test_stage_images_sends_nine_paths_in_one_scp(self) -> None:
        staged: dict[str, dict[str, Path]] = {}
        for spec in _specs():
            staged[spec.name] = {
                "bin": Path("/tmp") / f"{spec.name}.bin",
                "elf": Path("/tmp") / f"{spec.name}.elf",
            }
            if spec.gated:
                staged[spec.name]["stack"] = Path("/tmp") / f"{spec.name}.stack.json"

        with mock.patch.object(hil_acceptance, "run", return_value=None) as run:
            hil_acceptance.stage_images(_bench(), staged, dry_run=True)

        run.assert_called_once()
        command = run.call_args.args[0]
        self.assertEqual(command[0], "scp")
        self.assertEqual(
            command[1:-1],
            [
                "/tmp/rtt.bin",
                "/tmp/rtt.elf",
                "/tmp/base.bin",
                "/tmp/base.elf",
                "/tmp/next.bin",
                "/tmp/next.elf",
                "/tmp/fixture.bin",
                "/tmp/fixture.elf",
                "/tmp/fixture.stack.json",
            ],
        )
        self.assertEqual(command[-1], "root@10.0.0.150:/root/hil-accept/artifacts/")
        self.assertTrue(run.call_args.kwargs["dry_run"])

    def test_skip_build_uses_named_prebuilt_images(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            build_dir = root / "_build" / "hil"
            build_dir.mkdir(parents=True)
            for name in ("rtt", "base", "next", "fixture"):
                (build_dir / f"{name}.elf").write_bytes(b"ELF")
                (build_dir / f"{name}.bin").write_bytes(b"BIN")
            stack = build_dir / "fixture.stack.json"
            stack.write_bytes(b"{}")

            staged = {spec.name: hil_acceptance.find_prebuilt(root, spec) for spec in _specs()}
            stack.unlink()
            with self.assertRaises(hil_acceptance.HilError):
                hil_acceptance.find_prebuilt(root, _fixture_spec())

        for name in ("rtt", "base", "next", "fixture"):
            self.assertEqual(staged[name]["elf"].name, f"{name}.elf")
            self.assertEqual(staged[name]["bin"].name, f"{name}.bin")
        self.assertEqual(staged["fixture"]["stack"].name, "fixture.stack.json")

    def test_full_run_invokes_runner_without_stage(self) -> None:
        with mock.patch.object(hil_acceptance, "run", return_value=None) as run:
            hil_acceptance.invoke_runner(_bench(), [0, 1, 2, 3, 4, 5, 6], dry_run=False)
        run.assert_called_once_with(
            ["ssh", "root@10.0.0.150", "/root/hil-accept/run.sh"],
            dry_run=False,
        )

    def test_six_stage_subset_is_not_a_full_run(self) -> None:
        with mock.patch.object(hil_acceptance, "run", return_value=None) as run:
            hil_acceptance.invoke_runner(_bench(), [0, 1, 2, 3, 4, 5], dry_run=False)
        self.assertEqual(run.call_count, 6)
        self.assertNotIn(
            ["ssh", "root@10.0.0.150", "/root/hil-accept/run.sh"],
            [call.args[0] for call in run.call_args_list],
        )

    def test_subset_invokes_one_stage_at_a_time(self) -> None:
        with mock.patch.object(hil_acceptance, "run", return_value=None) as run:
            hil_acceptance.invoke_runner(_bench(), [0, 4], dry_run=False)
        self.assertEqual(run.call_count, 2)
        self.assertIn(
            ["ssh", "root@10.0.0.150", "/root/hil-accept/run.sh", "--stage", "0"],
            [call.args[0] for call in run.call_args_list],
        )


class TestMakefilePins(unittest.TestCase):
    """The driver restates two Makefile facts; this pin keeps them equal."""

    def _variables(self, *names: str) -> dict[str, str]:
        text = MAKEFILE_PATH.read_text(encoding="utf-8")
        values = {}
        for name in names:
            match = re.search(rf"^{name}\s*=\s*(\S.*)$", text, re.MULTILINE)
            self.assertIsNotNone(match, f"{name} not found in the Makefile")
            values[name] = match.group(1).strip()
        return values

    def test_fixture_variables_match_the_matrix_fixture_spec(self) -> None:
        spec = _fixture_spec()
        values = self._variables(
            "BUILD_DIR",
            "FIXTURE_PACKAGE",
            "FIXTURE_TARGET",
            "FIXTURE_VERSION_FILE",
            "FIXTURE_STACK_BASELINE",
        )
        self.assertEqual(values["FIXTURE_PACKAGE"], spec.package)
        self.assertEqual(values["FIXTURE_TARGET"], spec.image)
        self.assertEqual(values["FIXTURE_VERSION_FILE"], spec.version_file)
        self.assertEqual(
            values["FIXTURE_STACK_BASELINE"],
            "$(BUILD_DIR)/stack-baseline-fixture.json",
        )
        self.assertEqual(
            values["FIXTURE_STACK_BASELINE"].replace("$(BUILD_DIR)", values["BUILD_DIR"]),
            f"_build/stack-baseline-{spec.name}.json",
        )


if __name__ == "__main__":
    unittest.main()
