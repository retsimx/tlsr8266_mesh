#!/usr/bin/env python3
"""Secret-free HIL acceptance driver for the TLSR8266 firmware."""

from __future__ import annotations

import argparse
import json
import re
import shutil
import subprocess
import sys
import tempfile
from dataclasses import dataclass
from pathlib import Path
from typing import Iterable


REPO_ROOT = Path(__file__).resolve().parents[1]
MATRIX_PATH = REPO_ROOT / "tests" / "fixtures" / "hil_matrix.json"
PATCHED_TOOLCHAIN = Path("/home/lewis/Projects/lights/llvm/build-native/bin")

STAGE_COUNT = 7
# Staging order: the lamp images, then the non-shipping fixture used by stage 6.
IMAGE_ORDER = ("rtt", "base", "next", "fixture")


class HilError(RuntimeError):
    pass


@dataclass(frozen=True)
class ImageSpec:
    """One image's build selection, with the matrix defaults already merged."""

    name: str
    features: str
    package: str
    image: str
    version_file: str

    @property
    def gated(self) -> bool:
        """A spec with its own version file also owns a stack baseline."""
        return bool(self.version_file)


def image_specs(matrix: dict) -> list[ImageSpec]:
    """Return every image in staging order, merging the top-level build block.

    Images that declare their own ``package``/``image``/``version_file`` carry
    the fixture's product selection; the rest inherit the shipping lamp's.
    """
    build = matrix["build"]
    return [
        ImageSpec(
            name=name,
            features=matrix["images"][name]["features"],
            package=matrix["images"][name].get("package", build["package"]),
            image=matrix["images"][name].get("image", build["image"]),
            version_file=matrix["images"][name].get("version_file", ""),
        )
        for name in IMAGE_ORDER
    ]


def load_matrix(path: str | Path = MATRIX_PATH) -> dict:
    matrix_path = Path(path)
    with matrix_path.open("r", encoding="utf-8") as handle:
        matrix = json.load(handle)
    validate_matrix(matrix)
    return matrix


def _validate_image_selection(name: str, image: dict) -> None:
    """Check an image that declares its own product selection.

    ``package``/``image``/``version_file`` are accepted together or not at all:
    a half-declared selection would fall back to the lamp's package while still
    naming the fixture's version file, and the build would gate the wrong tree.
    """
    declared = {key: image[key] for key in ("package", "image", "version_file") if key in image}
    if not declared:
        return
    if len(declared) != 3:
        raise HilError(
            f"incomplete {name} image selection: package, image and version_file "
            "are accepted together or not at all"
        )
    for key in ("package", "image"):
        value = declared[key]
        if (
            not isinstance(value, str)
            or not value
            or "/" in value
            or "\\" in value
            or value in (".", "..")
        ):
            raise HilError(f"invalid {name} {key}: {value!r}")
    version_file = declared["version_file"]
    if (
        not isinstance(version_file, str)
        or not version_file
        or version_file.startswith("/")
        or "\\" in version_file
        or ".." in version_file
    ):
        raise HilError(f"invalid {name} version_file: {version_file!r}")


def validate_matrix(matrix: dict) -> None:
    if not isinstance(matrix, dict):
        raise HilError("HIL matrix must be a JSON object")

    bench = matrix.get("bench")
    if not isinstance(bench, dict):
        raise HilError("HIL matrix bench section is required")
    required_bench = {
        "host": "root@10.0.0.150",
        "artifacts_dir": "/root/hil-accept/artifacts",
        "runner": "/root/hil-accept/run.sh",
    }
    for key, expected in required_bench.items():
        if bench.get(key) != expected:
            raise HilError(f"unexpected bench {key}: {bench.get(key)!r}")

    images = matrix.get("images")
    if not isinstance(images, dict):
        raise HilError("HIL matrix images section is required")
    for name in IMAGE_ORDER:
        image = images.get(name)
        if not isinstance(image, dict):
            raise HilError(f"missing {name} image metadata")
        if image.get("bin") != f"{name}.bin" or image.get("elf") != f"{name}.elf":
            raise HilError(f"invalid {name} image names")
        features = image.get("features")
        if not isinstance(features, str):
            raise HilError(f"invalid {name} features")
        if features and not re.fullmatch(r"[A-Za-z0-9_-]+", features):
            raise HilError(
                f"invalid {name} features {features!r}: "
                "the _build/<slug> directory must equal the feature token"
            )
        _validate_image_selection(name, image)

    build = matrix.get("build")
    if not isinstance(build, dict):
        raise HilError("HIL matrix build section is required")
    for key in ("package", "image"):
        value = build.get(key)
        if not isinstance(value, str) or not value or "/" in value:
            raise HilError(f"invalid build {key}: {value!r}")

    preflight = matrix.get("preflight")
    if not isinstance(preflight, dict):
        raise HilError("HIL matrix preflight section is required")
    if preflight.get("dut_mesh_addr_range") != [1, 63]:
        raise HilError("DUT mesh address range must be [1, 63]")
    if preflight.get("allow_silent_fallback") is not False:
        raise HilError("silent fallback must be disabled")

    stages = matrix.get("stages")
    if stages != list(range(STAGE_COUNT)):
        raise HilError(f"HIL stages must be {list(range(STAGE_COUNT))}")

    profiles = matrix.get("profiles")
    if not isinstance(profiles, dict):
        raise HilError("HIL profiles section is required")
    for name in ("12mhz", "16mhz"):
        if name not in profiles:
            raise HilError(f"missing {name} profile")
        profile = profiles[name]
        if not isinstance(profile, dict):
            raise HilError(f"invalid {name} profile")
        if "stages" not in profile:
            raise HilError(f"missing {name} profile stages")
        stage_lists = {
            key: value for key, value in profile.items() if key.endswith("stages")
        }
        for key, profile_stages in stage_lists.items():
            if not isinstance(profile_stages, list) or any(
                stage not in range(STAGE_COUNT) for stage in profile_stages
            ):
                raise HilError(f"invalid {key} in {name} profile")

    if matrix.get("secret_free") is not True:
        raise HilError("HIL matrix must declare secret_free=true")


def parse_stages(value: str | None, default: Iterable[int]) -> list[int]:
    if value is None:
        return list(default)
    stages: list[int] = []
    for item in value.split(","):
        item = item.strip()
        if not item:
            raise HilError("empty stage in --stages")
        try:
            stage = int(item)
        except ValueError as exc:
            raise HilError(f"invalid stage: {item}") from exc
        if stage not in range(STAGE_COUNT):
            raise HilError(f"stage out of range: {stage}")
        if stage not in stages:
            stages.append(stage)
    return stages


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--profile", choices=("12mhz", "16mhz"), default="12mhz")
    parser.add_argument("--stages", metavar="CSV", default=None)
    parser.add_argument("--toolchain-bin", default=str(PATCHED_TOOLCHAIN), metavar="DIR")
    parser.add_argument("--skip-build", action="store_true")
    parser.add_argument("--dry-run", action="store_true")
    return parser.parse_args(argv)


def validate_toolchain(toolchain_bin: str) -> Path:
    toolchain = Path(toolchain_bin)
    if not toolchain.is_dir():
        raise HilError(f"patched TC32 toolchain directory not found: {toolchain}")

    required = (
        "llc",
        "llvm-link",
        "opt",
        "ld.lld",
        "llvm-objcopy",
        "llvm-objdump",
        "llvm-nm",
    )
    missing = [name for name in required if not (toolchain / name).is_file()]
    if missing:
        raise HilError(
            "patched TC32 toolchain is incomplete; missing: " + ", ".join(missing)
        )
    return toolchain


def run(command: list[str], cwd: Path | None = None, dry_run: bool = False) -> subprocess.CompletedProcess[str]:
    if dry_run:
        print("DRY-RUN:", " ".join(str(part) for part in command))
        return subprocess.CompletedProcess(command, 0, "", "")
    return subprocess.run(command, cwd=str(cwd) if cwd else None, check=True)


def add_temp_worktree(repo: Path, parent: Path, label: str) -> Path:
    worktree = parent / label
    subprocess.run(
        ["git", "-C", str(repo), "worktree", "add", "--detach", str(worktree), "HEAD"],
        check=True,
    )
    return worktree


def bump_version_in_worktree(worktree: Path) -> tuple[int, int]:
    version_path = worktree / "rust" / "src" / "version.rs"
    text = version_path.read_text(encoding="utf-8")
    import re

    match = re.search(r"pub const BUILD_VERSION: u32 = (\d+);", text)
    if not match:
        raise HilError("could not find BUILD_VERSION in temporary worktree")
    old = int(match.group(1))
    new = old + 1
    version_path.write_text(
        text[: match.start(1)] + str(new) + text[match.end(1) :],
        encoding="utf-8",
    )
    return old, new


def image_artifact_paths(
    worktree: Path, image_stem: str, features: str
) -> tuple[Path, Path]:
    """Resolve the built ELF/BIN exactly where the Makefile leaves it.

    ``build_image`` passes the same stem as ``TARGET=``, so this is not a second
    guess: the default selection keeps the shared ``_build/<image>`` copy, while
    a feature selection reads its own ``_build/<slug>/`` directory. ``features``
    is a single feature token (validated from the matrix), so it is also the
    directory slug.
    """
    build_dir = Path(worktree) / "_build"
    if features:
        build_dir = build_dir / features
    return build_dir / image_stem, build_dir / f"{image_stem}.bin"


def build_image(
    worktree: Path,
    toolchain: Path,
    spec: ImageSpec,
    staging: Path,
) -> dict[str, Path]:
    """Build one image from its spec's product selection, then stage it.

    The spec names the cargo package, the image stem, the feature selection and
    (for a gated image) its version file, and all of them are passed through to
    ``make``: the driver must measure the product the matrix describes, so there
    is no second, implicit default to disagree with. A gated image also owns a
    stack baseline, produced by the same two gate goals ``make check`` runs, with
    ``STACK_BASELINE`` pointed at this image so a feature build cannot clobber
    another selection's baseline. The stack analyser reads the fork's objdump and
    nm, so those are passed explicitly too: their defaults point at a build that
    has neither.
    """
    command = ["make"]
    if spec.features:
        command.append(f"FEATURES={spec.features}")
    command += [
        f"PACKAGE={spec.package}",
        f"TARGET={spec.image}",
    ]
    if spec.version_file:
        command.append(f"VERSION_FILE={spec.version_file}")
    command += [
        f"LLC={toolchain / 'llc'}",
        f"LLVM_LINK={toolchain / 'llvm-link'}",
        f"OPT={toolchain / 'opt'}",
        f"LD={toolchain / 'ld.lld'}",
        f"OBJCOPY={toolchain / 'llvm-objcopy'}",
    ]
    subprocess.run(command, cwd=str(worktree), check=True)

    baseline = Path(worktree) / "_build" / f"stack-baseline-{spec.name}.json"
    if spec.gated:
        gate = [
            *command,
            f"STACK_BASELINE=_build/stack-baseline-{spec.name}.json",
            f"LLVM_OBJDUMP={toolchain / 'llvm-objdump'}",
            f"LLVM_NM={toolchain / 'llvm-nm'}",
            "stack-check",
            "image-size-check",
        ]
        subprocess.run(gate, cwd=str(worktree), check=True)

    elf, bin_path = image_artifact_paths(worktree, spec.image, spec.features)
    if not elf.is_file() or not bin_path.is_file():
        raise HilError(f"build did not produce {spec.name} ELF and BIN")

    staged_elf = staging / f"{spec.name}.elf"
    staged_bin = staging / f"{spec.name}.bin"
    shutil.copy2(elf, staged_elf)
    shutil.copy2(bin_path, staged_bin)
    staged: dict[str, Path] = {"elf": staged_elf, "bin": staged_bin}
    if spec.gated:
        if not baseline.is_file():
            raise HilError(f"gate did not produce {spec.name} stack baseline")
        staged_stack = staging / f"{spec.name}.stack.json"
        shutil.copy2(baseline, staged_stack)
        staged["stack"] = staged_stack
    return staged


def find_prebuilt(repo: Path, spec: ImageSpec) -> dict[str, Path]:
    """Locate every staged artifact for one spec under ``_build``."""
    candidates = (
        repo / "_build" / "hil",
        repo / "_build",
    )
    for directory in candidates:
        found = {
            "elf": directory / f"{spec.name}.elf",
            "bin": directory / f"{spec.name}.bin",
        }
        if spec.gated:
            found["stack"] = directory / f"{spec.name}.stack.json"
        if all(path.is_file() for path in found.values()):
            return found
    names = ", ".join(sorted(path.name for path in found.values()))
    raise HilError(
        f"--skip-build could not find prebuilt {names} under {repo / '_build'}"
    )


def stage_images(bench: dict, staged: dict[str, dict[str, Path]], dry_run: bool = False) -> None:
    paths = [
        str(staged[name][kind])
        for name in IMAGE_ORDER
        for kind in ("bin", "elf")
    ] + [
        str(staged[name]["stack"]) for name in IMAGE_ORDER if "stack" in staged[name]
    ]
    command = [
        "scp",
        *paths,
        f"{bench['host']}:{bench['artifacts_dir']}/",
    ]
    run(command, dry_run=dry_run)


def invoke_runner(bench: dict, stages: list[int], dry_run: bool = False) -> None:
    full_run = stages == list(range(STAGE_COUNT))
    if full_run:
        run(["ssh", bench["host"], bench["runner"]], dry_run=dry_run)
        return
    for stage in stages:
        run(
            ["ssh", bench["host"], bench["runner"], "--stage", str(stage)],
            dry_run=dry_run,
        )


def main(argv: list[str] | None = None) -> int:
    args = parse_args(argv)
    try:
        matrix = load_matrix()
        specs = image_specs(matrix)
        stages = parse_stages(args.stages, matrix["profiles"][args.profile]["stages"])

        print(
            f"HIL profile={args.profile} stages={','.join(str(stage) for stage in stages)}"
        )

        if args.dry_run:
            staged = {
                spec.name: {
                    "bin": Path("/tmp") / f"{spec.name}.bin",
                    "elf": Path("/tmp") / f"{spec.name}.elf",
                    **(
                        {"stack": Path("/tmp") / f"{spec.name}.stack.json"}
                        if spec.gated
                        else {}
                    ),
                }
                for spec in specs
            }
            if not args.skip_build:
                print(
                    "DRY-RUN: build "
                    + ", ".join(spec.name for spec in specs)
                    + " in temporary git worktrees"
                )
            else:
                print(
                    "DRY-RUN: skip-build; use prebuilt "
                    + "/".join(spec.name for spec in specs)
                    + " images"
                )
            stage_images(matrix["bench"], staged, dry_run=True)
            invoke_runner(matrix["bench"], stages, dry_run=True)
            return 0

        toolchain = None
        if not args.skip_build:
            toolchain = validate_toolchain(args.toolchain_bin)

        if args.skip_build:
            staged = {spec.name: find_prebuilt(REPO_ROOT, spec) for spec in specs}
        else:
            staged: dict[str, dict[str, Path]] = {}
            with tempfile.TemporaryDirectory(prefix="hil_acceptance_") as temp:
                parent = Path(temp)
                worktrees: list[Path] = []
                try:
                    for spec in specs:
                        worktree = add_temp_worktree(REPO_ROOT, parent, spec.name)
                        worktrees.append(worktree)
                        if spec.name == "next":
                            old_version, new_version = bump_version_in_worktree(worktree)
                            print(
                                "temporary next image BUILD_VERSION: "
                                f"{old_version} -> {new_version}"
                            )
                        staged[spec.name] = build_image(worktree, toolchain, spec, parent)

                    stage_images(matrix["bench"], staged)
                    invoke_runner(matrix["bench"], stages)
                finally:
                    for worktree in reversed(worktrees):
                        subprocess.run(
                            ["git", "-C", str(REPO_ROOT), "worktree", "remove", "--force", str(worktree)],
                            check=False,
                        )

        if args.skip_build:
            stage_images(matrix["bench"], staged)
            invoke_runner(matrix["bench"], stages)
        return 0

    except HilError as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 2
    except (OSError, json.JSONDecodeError, subprocess.CalledProcessError) as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
