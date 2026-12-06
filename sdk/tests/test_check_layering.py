"""Unit tests for the Cargo DAG, subsystem isolation and ``unsafe`` gates.

Run from the repository root::

    python3 -m unittest discover -s sdk/tests -v

Every test is hermetic: synthetic trees live in a temporary directory and
synthetic Cargo metadata is a dict, so neither cargo nor the network is needed.
The only real trees touched are ``rust/src/`` and the workspace crates
(read-only), by the tests that assert the shipped trees are clean and that the
per-crate ``unsafe`` ceilings equal their measured counts.
"""

from __future__ import annotations

import contextlib
import io
import os
import re
import sys
import tempfile
import unittest
from pathlib import Path
from unittest import mock

REPO_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO_ROOT / "sdk"))

import check_layering  # noqa: E402  (sys.path set up above)

SRC_ROOT = REPO_ROOT / "rust" / "src"
CRATE_ROOT = REPO_ROOT / "rust" / "crates" / "mesh-protocol" / "src"
PAC_ROOT = REPO_ROOT / "rust" / "crates" / "tlsr8266-pac" / "src"
HAL_ROOT = REPO_ROOT / "rust" / "crates" / "tlsr8266-hal" / "src"
RADIO_ROOT = REPO_ROOT / "rust" / "crates" / "tlsr8266-radio" / "src"
PLATFORM_ROOT = REPO_ROOT / "rust" / "crates" / "tlsr8266-platform" / "src"
FIXTURE_ROOT = REPO_ROOT / "rust" / "crates" / "fixture-product" / "src"

# The *known* shipping roots and the Cargo package each one belongs to.  These
# are a floor, not the whole set: the live-workspace tests derive the full root
# set from `check_layering`'s own discovery (`_discovered_roots`) and assert
# these are part of it, so a correctly registered new product crate needs no
# edit here.  The non-shipping fixture product is deliberately *not* here: it is
# audited by every universal and purity rule, but it is never charged to the
# shipping `unsafe` ratchet, so it has its own table below.
SHIPPING_ROOTS = {
    SRC_ROOT: "tlsr8266_mesh",
    CRATE_ROOT: "mesh-protocol",
    PAC_ROOT: "tlsr8266-pac",
    HAL_ROOT: "tlsr8266-hal",
    RADIO_ROOT: "tlsr8266-radio",
    PLATFORM_ROOT: "tlsr8266-platform",
}
# F-14 (#125): the second product that proves `Platform` composes more than the
# lamp.  Audited like every other root, never budgeted like a shipping one.
NON_SHIPPING_ROOTS = {FIXTURE_ROOT: "fixture-product"}
# The two known product trees (crate roots that invoke `entry!`).
KNOWN_PRODUCTS = frozenset({"tlsr8266_mesh", "fixture-product"})


def _discovered_roots() -> dict[str, Path]:
    """Package name -> resolved source root, from the gate's own discovery.

    This is the live workspace as `check_layering.main([])` sees it.  Asserts
    the known roots are all present (with the expected paths), so a discovery
    that finds nothing, or drops a known crate, fails instead of passing
    vacuously.
    """
    metadata = check_layering.load_cargo_metadata(str(REPO_ROOT))
    roots = {
        name: Path(path).resolve()
        for name, path in check_layering.workspace_crate_roots(metadata)
    }
    for path, name in {**SHIPPING_ROOTS, **NON_SHIPPING_ROOTS}.items():
        if roots.get(name) != path.resolve():
            raise AssertionError(
                f"discovery lost the known root `{name}` at {path}: {roots}"
            )
    return roots


def _discovered_products(roots: dict[str, Path]) -> set[str]:
    return {
        name
        for name, src_dir in roots.items()
        if check_layering.is_product_tree(
            check_layering.rust_files(str(src_dir)), str(src_dir)
        )
    }


def _write(path: Path, content: str) -> Path:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(content, encoding="utf-8")
    return path


def _lines(*lines: str) -> str:
    return "\n".join(lines) + "\n"


# The build surface the non-shipping rule reads: a Makefile shaped like the
# repository's (product variables, a variable-named target, `all:`, `check:`, a
# non-shipping `fixture` target off the default surface) and a workflow whose
# only artifact upload names the shipping image.
_MAKEFILE_CLEAN = _lines(
    "TARGET        ?= lightblemesh",
    "PACKAGE       ?= tlsr8266_mesh",
    "BUILD_DIR  = _build",
    "",
    ".PHONY: all $(BUILD_DIR)/$(TARGET) $(BUILD_DIR)/$(TARGET).bin",
    "all: $(BUILD_DIR)/$(TARGET).bin",
    "$(BUILD_DIR)/$(TARGET):",
    "\tpython3 sdk/build_firmware.py --package \"$(PACKAGE)\" --image-name \"$(TARGET)\"",
    "$(BUILD_DIR)/$(TARGET).bin: $(BUILD_DIR)/$(TARGET)",
    "\t@:",
    "",
    ".PHONY: check",
    "check: stack-check image-size-check",
    "",
    ".PHONY: stack-check",
    "stack-check:",
    "\tpython3 sdk/stack_analysis.py --strict --elf $(BUILD_DIR)/$(TARGET)",
    "",
    ".PHONY: image-size-check",
    "image-size-check:",
    "\t@wc -c < $(BUILD_DIR)/$(TARGET).bin",
    "",
    "# Non-shipping fixture product: a gate, never a release artifact.",
    "FIXTURE_PACKAGE      = fixture-product",
    "FIXTURE_TARGET       = fixture_switch",
    "",
    ".PHONY: fixture",
    "fixture:",
    "\t$(MAKE) PACKAGE=$(FIXTURE_PACKAGE) TARGET=$(FIXTURE_TARGET) \\",
    "\t\t$(BUILD_DIR)/$(FIXTURE_TARGET).bin",
)

_CI_CLEAN = _lines(
    "jobs:",
    "  firmware:",
    "    steps:",
    "      - uses: actions/checkout@v4",
    "      - name: Build fixture",
    "        run: make fixture",
    "      - name: Upload firmware artifact",
    "        uses: actions/upload-artifact@v4",
    "        with:",
    "          name: lightblemesh.bin",
    "          path: _build/lightblemesh.bin",
)


def _cargo_dependency(name: str, kind: str | None = None) -> dict:
    dependency = {"name": name, "source": None, "req": "*", "kind": kind}
    if kind is None:
        dependency["path"] = f"/repo/rust/crates/{name}"
    return dependency


def _package_lib_path(name: str) -> Path:
    """The real ``lib.rs`` path a metadata package's ``lib`` target names."""
    if name == "tlsr8266_mesh":
        return REPO_ROOT / "rust" / "src" / "lib.rs"
    return REPO_ROOT / "rust" / "crates" / name / "src" / "lib.rs"


def _cargo_package(name: str, dependencies: list[dict]) -> dict:
    return {
        "name": name,
        "version": "0.1.0",
        "id": f"path+file:///repo/rust#{name}@0.1.0",
        "dependencies": dependencies,
        # `workspace_crate_roots` reads the lib target, so the synthetic
        # metadata a CLI test feeds `main` must carry one.  It points at the
        # real tree so a mocked `load_cargo_metadata` audits the same roots the
        # live run does.
        "targets": [
            {
                "kind": ["lib"],
                "crate_types": ["lib"],
                "name": name.replace("-", "_"),
                "src_path": str(_package_lib_path(name)),
            }
        ],
    }


def _shipping_metadata() -> dict:
    """``cargo metadata --no-deps`` for the real workspace, as a dict."""
    return {
        "packages": [
            _cargo_package(
                "tlsr8266_mesh",
                [
                    _cargo_dependency("mesh-protocol"),
                    _cargo_dependency("tlsr8266-pac"),
                    _cargo_dependency("tlsr8266-hal"),
                    _cargo_dependency("tlsr8266-radio"),
                    _cargo_dependency("tlsr8266-platform"),
                    _cargo_dependency("embassy-time"),
                    _cargo_dependency("critical-section"),
                    _cargo_dependency("futures", "dev"),
                ],
            ),
            _cargo_package(
                "mesh-protocol", [_cargo_dependency("bytemuck")]
            ),
            _cargo_package(
                "tlsr8266-pac",
                [_cargo_dependency("bitflags"), _cargo_dependency("paste")],
            ),
            _cargo_package(
                "tlsr8266-hal",
                [
                    _cargo_dependency("tlsr8266-pac"),
                    _cargo_dependency("mesh-protocol"),
                    _cargo_dependency("critical-section"),
                    _cargo_dependency("embassy-executor"),
                ],
            ),
            _cargo_package(
                "tlsr8266-radio",
                [
                    _cargo_dependency("tlsr8266-pac"),
                    _cargo_dependency("tlsr8266-hal"),
                    _cargo_dependency("mesh-protocol"),
                    _cargo_dependency("heapless"),
                ],
            ),
            _cargo_package(
                "tlsr8266-platform",
                [
                    _cargo_dependency("tlsr8266-hal"),
                    _cargo_dependency("tlsr8266-radio"),
                    _cargo_dependency("mesh-protocol"),
                    _cargo_dependency("critical-section"),
                    _cargo_dependency("embassy-executor"),
                    _cargo_dependency("embassy-sync"),
                    _cargo_dependency("embassy-time"),
                    _cargo_dependency("heapless"),
                    _cargo_dependency("static_cell"),
                ],
            ),
            # F-14 (#125): the non-shipping second product.  Its dependency list
            # is the shipping composition surface it composes minus the ones it
            # does not use, plus the two embassy crates its own task set needs.
            # F-23 (#151): the radio is not on it — a product reaches the radio
            # only through the platform.
            _cargo_package(
                "fixture-product",
                [
                    _cargo_dependency("tlsr8266-platform"),
                    _cargo_dependency("tlsr8266-hal"),
                    _cargo_dependency("mesh-protocol"),
                    _cargo_dependency("embassy-executor"),
                    _cargo_dependency("embassy-time"),
                ],
            ),
        ],
        "workspace_members": [
            f"path+file:///repo/rust#{name}@0.1.0"
            for name in check_layering.CARGO_DAG
        ],
        "version": 1,
    }


def _synthetic_dag() -> dict:
    """The live `CARGO_DAG` rows for the crates `_shipping_metadata` models.

    The synthetic metadata models the known crates, not the whole live
    workspace, so the hermetic tests check it against exactly their rows: a new
    product row in the live table needs no edit here (the live metadata is
    checked against the full table by `test_the_live_metadata_matches_the_table`).
    A known row that disappears from the live table still fails, as "not in
    CARGO_DAG".
    """
    names = {package["name"] for package in _shipping_metadata()["packages"]}
    return {
        name: row
        for name, row in check_layering.CARGO_DAG.items()
        if name in names
    }


def _audit_dag(metadata: dict, **kwargs) -> list:
    """`audit_cargo_dag` against [`_synthetic_dag`] instead of the live table."""
    with mock.patch.object(check_layering, "CARGO_DAG", _synthetic_dag()):
        return check_layering.audit_cargo_dag(metadata, **kwargs)


def _metadata_with(package: str, *dependencies: dict) -> dict:
    """The shipping metadata with ``dependencies`` added to ``package``."""
    metadata = _shipping_metadata()
    for entry in metadata["packages"]:
        if entry["name"] == package:
            entry["dependencies"].extend(dependencies)
    return metadata


def _without_package(name: str) -> dict:
    metadata = _shipping_metadata()
    metadata["packages"] = [
        entry for entry in metadata["packages"] if entry["name"] != name
    ]
    return metadata


class TestRealTrees(unittest.TestCase):
    """Every shipped tree must pass every pass, and the CI run must say so."""

    @classmethod
    def setUpClass(cls) -> None:
        # The no-argument run audits every derived root, so the two tests that
        # assert on its output share one run rather than paying twice.
        out, err = io.StringIO(), io.StringIO()
        with contextlib.redirect_stdout(out), contextlib.redirect_stderr(err):
            cls.exit_code = check_layering.main([])
        cls.stdout = out.getvalue()
        cls.stderr = err.getvalue()
        cls.roots = _discovered_roots()
        # One `0 violations` line each for the cargo DAG and the non-shipping
        # pass, plus one per discovered root: `rust/src` reports as the
        # `rust src audit` line and every other root as `<crate> audit`.
        cls.expected_lines = 2 + len(cls.roots)

    def test_default_src_root_is_the_repo_src(self) -> None:
        self.assertEqual(
            Path(check_layering.DEFAULT_SRC_ROOT).resolve(), SRC_ROOT.resolve()
        )

    def test_default_audit_roots_are_derived_from_cargo_metadata(self) -> None:
        # The audited roots are no longer a hand-maintained tuple: every
        # workspace member contributes the parent of its `lib`/`bin` source
        # path, so a new crate is audited by existing.  The known roots are a
        # subset (checked by `_discovered_roots`); the full set is whatever the
        # workspace registers in CARGO_DAG, so a new product needs no edit here.
        known = {
            name: path.resolve()
            for path, name in {**SHIPPING_ROOTS, **NON_SHIPPING_ROOTS}.items()
        }
        self.assertLessEqual(known.items(), self.roots.items())
        self.assertEqual(set(self.roots), set(check_layering.CARGO_DAG))

    def test_real_trees_are_clean(self) -> None:
        # The no-argument run is what CI executes: the Cargo DAG, the
        # non-shipping classification, the composition root and every
        # discovered workspace crate, zero violations.
        self.assertEqual(self.exit_code, 0, self.stdout + self.stderr)
        self.assertEqual(self.stdout.count("0 violations"), self.expected_lines)
        self.assertEqual(self.stderr, "")
        # Every tree is named in the summary, relative to the repo, so a root
        # silently dropped from the derived list fails here.
        for root in self.roots.values():
            self.assertIn(str(root.relative_to(REPO_ROOT)), self.stdout)

    def test_real_tree_reports_every_pass(self) -> None:
        lines = self.stdout.splitlines()
        self.assertEqual(len(lines), self.expected_lines)
        self.assertTrue(lines[0].startswith("cargo dag OK"), lines[0])
        self.assertTrue(
            lines[1].startswith("non-shipping fixtures OK"), lines[1]
        )
        self.assertIn("rust src audit OK", lines[2])
        self.assertIn("mesh-protocol audit OK", self.stdout)
        self.assertIn("tlsr8266-pac audit OK", self.stdout)
        self.assertIn("tlsr8266-hal audit OK", self.stdout)
        self.assertIn("tlsr8266-radio audit OK", self.stdout)
        self.assertIn("tlsr8266-platform audit OK", self.stdout)
        self.assertIn("fixture-product audit OK", self.stdout)
        # Every other discovered crate reports its own pass line too.
        for name, root in self.roots.items():
            if root == SRC_ROOT.resolve():
                continue
            with self.subTest(crate=name):
                self.assertIn(f"{name} audit OK", self.stdout)

    def test_every_real_tree_passes_the_universal_rules(self) -> None:
        # Direct audit of each tree, independent of the CLI summary.
        floors = {
            SRC_ROOT: 15,
            CRATE_ROOT: 5,
            PAC_ROOT: 2,
            HAL_ROOT: 20,
            RADIO_ROOT: 20,
            PLATFORM_ROOT: 5,
            FIXTURE_ROOT: 5,
        }
        for root, floor in floors.items():
            with self.subTest(root=str(root.relative_to(REPO_ROOT))):
                paths = check_layering.rust_files(str(root))
                self.assertGreaterEqual(len(paths), floor, f"{root} is too small")
                violations, _total = check_layering.audit_universal(
                    paths, str(root), enforce_budget=False
                )
                self.assertEqual(violations, [])

    def test_radio_crate_carries_the_injected_config_seam(self) -> None:
        # C-9 (#71) replaced the radio layer's reads of the application's root
        # `config`/`version` modules with an injected `RadioConfig`; in a
        # separate crate the application's `crate::version` cannot resolve.
        config = (RADIO_ROOT / "config.rs").read_text(encoding="utf-8")
        self.assertIn("pub struct RadioConfig", config)
        self.assertIn("pub fn set_radio_config", config)
        for path in check_layering.rust_files(str(RADIO_ROOT)):
            text = Path(path).read_text(encoding="utf-8")
            self.assertIsNone(
                re.search(r"crate::version\b", text),
                f"{path} still names the application's version module",
            )

    def test_ratchet_matches_shipping_tree(self) -> None:
        # The one-way half of the ratchet: removing `unsafe` must lower the map,
        # because strict equality with the measured count is asserted here.  The
        # tool itself only fails on an excess, so an improvement mid-refactor
        # does not block the developer — this assertion is what makes the
        # ceiling follow the code down.  The shipping set is every discovered
        # crate that is not `NON_SHIPPING_CRATES`; the known shipping crates
        # must be in it, and a new shipping crate is ratcheted without an edit.
        shipping = {
            name: root
            for name, root in self.roots.items()
            if name not in check_layering.NON_SHIPPING_CRATES
        }
        self.assertLessEqual(set(SHIPPING_ROOTS.values()), set(shipping))
        self.assertEqual(
            set(check_layering.MAX_PRODUCTION_UNSAFE_BY_CRATE), set(shipping)
        )
        for name, root in shipping.items():
            with self.subTest(crate=name):
                paths = check_layering.rust_files(str(root))
                violations, total = check_layering.audit_universal(
                    paths, str(root), crate_name=name, enforce_budget=False
                )
                self.assertEqual(violations, [])
                self.assertEqual(
                    total,
                    check_layering.MAX_PRODUCTION_UNSAFE_BY_CRATE[name],
                    f"{name}: measured {total} production `unsafe` sites; the "
                    "map must equal the measured count",
                )

    def test_crate_name_falls_back_to_the_firmware_package(self) -> None:
        # `rust/src` is the firmware crate even though its directory is not the
        # package name.  The full run takes every package name from metadata;
        # this fallback is what a hermetic `--src-root rust/src` run uses.
        self.assertEqual(
            check_layering._crate_name(str(SRC_ROOT)), "tlsr8266_mesh"
        )
        for root, name in SHIPPING_ROOTS.items():
            if root == SRC_ROOT:
                continue
            with self.subTest(crate=name):
                self.assertEqual(check_layering._crate_name(str(root)), name)

    def test_every_shipping_subsystem_is_pure(self) -> None:
        # One row per vertical subsystem: the shipped production code names no
        # layer above it.  The fixtures below pin each rule's behaviour; this
        # asserts the real tree, which is what makes the table a ratchet rather
        # than a migration.
        roots = check_layering.subsystem_roots(str(SRC_ROOT))
        skipped = set()
        for name, subsystem_root in roots.items():
            # A row may outlive its subsystem: F-12 (#123) moved the UART
            # transport into `tlsr8266-platform` and kept the row as a
            # regression guard, so an absent root has nothing to audit.  Only a
            # declared retired subsystem may be absent — a second disappearance
            # must fail the equality assertion below.
            if not os.path.exists(subsystem_root):
                self.assertIn(
                    name,
                    check_layering.RETIRED_SUBSYSTEMS,
                    f"{name} is absent but is not declared retired",
                )
                skipped.add(name)
                continue
            with self.subTest(subsystem=name):
                # A row may name a single module file rather than a directory
                # (`SUBSYSTEM_ROOT_OVERRIDES`; no row does today).
                paths = (
                    [subsystem_root]
                    if os.path.isfile(subsystem_root)
                    else check_layering.rust_files(subsystem_root)
                )
                self.assertGreaterEqual(len(paths), 1, f"{name} has no files")
                violations, _total = check_layering.audit_universal(
                    paths,
                    str(SRC_ROOT),
                    enforce_budget=False,
                    purity_roots=roots,
                )
                self.assertEqual(violations, [])
        self.assertEqual(skipped, set(check_layering.RETIRED_SUBSYSTEMS))

    def test_shipping_additional_rules_are_clean(self) -> None:
        # `app-pac` and `logging-macro` are live rules on the real tree, so they
        # are asserted directly here rather than only through the CLI summary
        # (which cannot tell which rule was clean).  F-21 (#150) deleted
        # `rust/src/irq.rs`: the ISR layer is macro-generated in the platform
        # crate and is audited by that crate root's own pass, so `app.rs` is the
        # only live composition-root file this rule names.
        for path in ("app.rs",):
            text = (SRC_ROOT / path).read_text(encoding="utf-8")
            self.assertIsNone(
                check_layering._PAC_REF_RE.search(
                    check_layering.production_code(text)
                ),
                f"{path} references the PAC in production code",
            )
        platform_paths = check_layering.rust_files(str(PLATFORM_ROOT))
        test_modules = check_layering.test_only_module_files(platform_paths)
        for path in platform_paths:
            if os.path.normpath(path) in test_modules:
                continue
            text = Path(path).read_text(encoding="utf-8")
            self.assertEqual(
                check_layering.audit_crate_purity_source(
                    text, path, "tlsr8266-platform"
                ),
                [],
                f"{path} contains a forbidden platform term",
            )
        # The other two crate rows are live rules too: the radio may not name
        # legacy wire semantics and the fixture may not name the lamp.
        for root, crate in (
            (RADIO_ROOT, "tlsr8266-radio"),
            (FIXTURE_ROOT, "fixture-product"),
        ):
            for path in check_layering.rust_files(str(root)):
                text = Path(path).read_text(encoding="utf-8")
                self.assertEqual(
                    check_layering.audit_crate_purity_source(text, path, crate),
                    [],
                    f"{path} contains a forbidden {crate} term",
                )
        # The shipping product roots may not name the non-shipping fixture.
        for module in check_layering.PRODUCT_AUDIT_ROOTS:
            root = SRC_ROOT / module
            paths = [str(root)] if root.is_file() else check_layering.rust_files(str(root))
            for path in paths:
                text = Path(path).read_text(encoding="utf-8")
                for rule, terms in check_layering.PRODUCT_PURITY_TERMS:
                    self.assertEqual(
                        check_layering.audit_purity_terms_source(
                            text, path, rule, terms
                        ),
                        [],
                        f"{path} names the non-shipping fixture",
                    )
        for subsystem in check_layering.LOGGING_MACRO_FORBIDDEN_SUBSYSTEMS:
            root = SRC_ROOT / subsystem
            paths = (
                [str(root)]
                if root.is_file()
                else check_layering.rust_files(str(root))
            )
            for path in paths:
                text = Path(path).read_text(encoding="utf-8")
                self.assertIsNone(
                    check_layering._LOGGING_RE.search(
                        check_layering.production_code(text)
                    ),
                    f"{path} logs from a leaf subsystem",
                )
        # The same rule follows the leaves that moved into the platform: the
        # modules it selects must be clean on the real tree too, or the rule
        # would only be proven by a fixture.
        for module in check_layering.PLATFORM_LOGGING_MACRO_FORBIDDEN_MODULES:
            for path in check_layering.rust_files(str(PLATFORM_ROOT / module)):
                if os.path.normpath(path) in test_modules:
                    continue
                text = Path(path).read_text(encoding="utf-8")
                self.assertIsNone(
                    check_layering._LOGGING_RE.search(
                        check_layering.production_code(text)
                    ),
                    f"{path} logs from a stack-gate-sensitive platform module",
                )


class TestWorkspaceCrateRoots(unittest.TestCase):
    """`workspace_crate_roots` derives every audited root from metadata."""

    def setUp(self) -> None:
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        (self.root / "src").mkdir()
        _write(self.root / "src" / "lib.rs", _lines("pub fn f() {}"))
        _write(self.root / "src" / "main.rs", _lines("fn main() {}"))

    def _package(self, name: str, *targets: tuple[str, str]) -> dict:
        return {
            "name": name,
            "targets": [
                {"kind": [kind], "src_path": str(self.root / src)}
                for kind, src in targets
            ],
        }

    def _metadata(self, *packages: dict) -> dict:
        return {"packages": list(packages), "version": 1}

    def test_lib_target_source_directory_is_the_root(self) -> None:
        metadata = self._metadata(
            self._package("alpha", ("lib", "src/lib.rs")),
            self._package("beta", ("lib", "src/lib.rs")),
        )
        self.assertEqual(
            check_layering.workspace_crate_roots(metadata),
            [
                ("alpha", str(self.root / "src")),
                ("beta", str(self.root / "src")),
            ],
        )

    def test_bin_target_is_the_fallback(self) -> None:
        metadata = self._metadata(
            self._package(
                "binary",
                ("test", "src/lib.rs"),
                ("bin", "src/main.rs"),
            )
        )
        self.assertEqual(
            check_layering.workspace_crate_roots(metadata),
            [("binary", str(self.root / "src"))],
        )

    def test_lib_target_wins_over_a_bin_target(self) -> None:
        nested = self.root / "bin-src"
        nested.mkdir()
        metadata = self._metadata(
            {
                "name": "both",
                "targets": [
                    {"kind": ["bin"], "src_path": str(nested / "main.rs")},
                    {"kind": ["lib"], "src_path": str(self.root / "src" / "lib.rs")},
                ],
            }
        )
        self.assertEqual(
            check_layering.workspace_crate_roots(metadata),
            [("both", str(self.root / "src"))],
        )

    def test_a_member_without_a_lib_or_bin_target_is_a_gate_error(self) -> None:
        metadata = self._metadata(
            self._package("tests-only", ("test", "src/lib.rs"))
        )
        with self.assertRaises(check_layering.GateError):
            check_layering.workspace_crate_roots(metadata)

    def test_a_missing_source_directory_is_a_gate_error(self) -> None:
        metadata = self._metadata(
            self._package("gone", ("lib", "absent/lib.rs"))
        )
        with self.assertRaises(check_layering.GateError):
            check_layering.workspace_crate_roots(metadata)


class _TempSrcTree(unittest.TestCase):
    """A disposable firmware root and workspace crate root per test.

    The gate runs in hermetic mode here: ``--src-root``/``--crate-root`` are
    explicit, so the Cargo DAG pass and the per-crate ratchet are skipped and no
    real tree is read.  A test that names only one of the two roots exercises
    the default for the other, which is what pins the banner's shape.
    """

    # What a hermetic run that names both roots announces on stdout before any
    # summary or violation.  A `--crate-root`-only run names one more skipped
    # pass, which `test_crate_root_alone_audits_only_that_crate` pins.
    HERMETIC_NOTICE = "hermetic mode: cargo DAG and unsafe ratchet skipped"

    def setUp(self) -> None:
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.tmp = Path(tmp.name)
        self.src_root = self.tmp / "src"
        self.src_root.mkdir(parents=True)
        self.crate_root = self.tmp / "mesh-protocol" / "src"
        self.crate_root.mkdir(parents=True)
        _write(self.src_root / "clean.rs", _lines("pub fn f() {}"))
        _write(self.crate_root / "lib.rs", _lines("pub fn f() {}"))

    def write_src(self, relative: str, content: str) -> Path:
        return _write(self.src_root / relative, content)

    def write_crate(self, relative: str, content: str) -> Path:
        return _write(self.crate_root / relative, content)

    def run_gate(self) -> tuple[int, str, str]:
        """Run the hermetic gate, checking and removing its one-line banner.

        Every test here names a root, so every run is hermetic and says so.
        Asserting the banner here is what keeps it from disappearing — a silent
        hermetic run must fail the whole class — and stripping it lets the
        tests below read the output exactly like the bare CI gate's.
        """
        out, err = io.StringIO(), io.StringIO()
        with contextlib.redirect_stdout(out), contextlib.redirect_stderr(err):
            code = check_layering.main(
                [
                    "--src-root",
                    str(self.src_root),
                    "--crate-root",
                    str(self.crate_root),
                ]
            )
        stdout = out.getvalue()
        self.assertTrue(stdout.startswith(self.HERMETIC_NOTICE + "\n"), stdout)
        return code, stdout.split("\n", 1)[1], err.getvalue()

    def assert_clean(self) -> None:
        code, out, err = self.run_gate()
        self.assertEqual(code, 0, out + err)
        self.assertIn("rust src audit OK", out)
        self.assertIn("mesh-protocol audit OK", out)

    def assert_violations(self, *expected: str) -> str:
        code, out, err = self.run_gate()
        self.assertEqual(code, 1, out + err)
        for text in expected:
            self.assertIn(text, out)
        return out


class TestViolationFormat(_TempSrcTree):
    def test_format_is_file_line_rule_violation(self) -> None:
        path = self.write_src(
            "ota/plain.rs", _lines("fn a() {}", "use crate::app::App;")
        )
        out = self.assert_violations("ota-upward-dep")
        self.assertEqual(len(out.splitlines()), 1)
        self.assertEqual(out.splitlines()[0], f"{path}:2: ota-upward-dep: crate::app")

    def test_one_line_per_violation_in_file_order(self) -> None:
        self.write_src("ota/b.rs", _lines("use crate::mesh::is_online;", 'uprintln!("x");'))
        self.write_src("ota/a.rs", _lines("use crate::app::App;"))
        out = self.assert_violations("ota-upward-dep: crate::app")
        self.assertEqual(
            [line.split(": ", 1)[1] for line in out.splitlines()],
            [
                "ota-upward-dep: crate::app",
                "ota-upward-dep: crate::mesh",
                "logging-macro: uprintln!",
            ],
        )
        self.assertLess(out.index("ota/a.rs"), out.index("ota/b.rs"))


class TestTestCodeStripping(_TempSrcTree):
    """The parser must strip only `#[cfg(test)]` and never truncate a file."""

    def test_inline_cfg_test_item_above_a_violation_is_still_caught(self) -> None:
        path = self.write_src(
            "ota/trap.rs",
            _lines(
                "use crate::config::VENDOR_ID;",      # 1
                "",                                    # 2
                "#[cfg(test)]",                        # 3
                "pub static mut SCRATCH: u32 = 0;",    # 4
                "",                                    # 5
                "pub fn production() {}",              # 6
                "",                                    # 7
                "use crate::app::App;",                # 8
            ),
        )
        out = self.assert_violations(f"{path}:8: ota-upward-dep: crate::app")
        self.assertEqual(len(out.splitlines()), 1)  # no static-mut from the mask

    def test_inline_cfg_test_brace_item_above_a_violation_is_still_caught(self) -> None:
        self.write_src(
            "ota/trap.rs",
            _lines(
                "#[cfg(test)]",
                "fn helper() {",
                "    let x = 0;",
                "}",
                "",
                "pub fn production() { let _ = crate::logging::UartStream; }",
            ),
        )
        self.assert_violations("6: ota-upward-dep: crate::logging")

    def test_cfg_test_module_is_exempt(self) -> None:
        self.write_src(
            "ota/clean.rs",
            _lines(
                "pub fn production() {}",
                "",
                "#[cfg(test)]",
                "mod tests {",
                "    use crate::app::App;",
                '    const S: &str = "uprintln!(x)";',
                "}",
            ),
        )
        self.assert_clean()

    def test_cfg_test_module_with_unbalanced_brace_in_comment_and_string(self) -> None:
        self.write_src(
            "ota/clean.rs",
            _lines(
                "pub fn production() {}",
                "",
                "#[cfg(test)]",
                "mod tests {",
                "    // a brace that is not code: {",
                '    const S: &str = "}";',
                "    use crate::app::App;",
                "}",
                "",
                "pub fn still_production() { let _ = crate::mesh::is_online(0); }",
            ),
        )
        out = self.assert_violations("10: ota-upward-dep: crate::mesh")
        self.assertEqual(len(out.splitlines()), 1)
        self.assertNotIn("crate::app", out)

    def test_production_code_preserves_line_numbers_and_later_code(self) -> None:
        text = _lines(
            "#[cfg(test)]",
            "mod tests {",
            "    use crate::app::App;",
            "}",
            "",
            "pub fn later() { let _ = crate::ota::x; }",
        )
        code = check_layering.production_code(text)
        self.assertEqual(len(code.splitlines()), len(text.splitlines()))
        self.assertNotIn("crate::app", code)
        self.assertIn("crate::ota", code)

    def test_cfg_not_test_and_cfg_attr_are_production_code(self) -> None:
        self.write_src(
            "ota/trap.rs",
            _lines(
                "#[cfg(not(test))]",
                "pub fn real() {}",
                "",
                "#[cfg_attr(test, mry::mry)]",
                "pub fn mocked() {}",
                "",
                "pub fn bad() { let _ = crate::light::VENDOR_ID; }",
            ),
        )
        self.assert_violations("7: ota-upward-dep: crate::light")

    def test_cfg_test_on_a_struct_field_does_not_mask_the_next_item(self) -> None:
        # H-1: the field attribute used to run to the next brace block, hiding
        # the production item that followed it.
        self.write_src(
            "ota/trap.rs",
            _lines(
                "pub struct S {",
                "    #[cfg(test)]",
                "    locked: u8,",
                "}",
                "",
                "pub fn production() { let _ = crate::app::App; }",
            ),
        )
        self.assert_violations("6: ota-upward-dep: crate::app")

    def test_cfg_test_on_a_statement_does_not_mask_the_rest_of_the_body(self) -> None:
        # Same root cause, statement shape.
        self.write_src(
            "ota/trap.rs",
            _lines(
                "pub fn f() {",
                "    #[cfg(test)]",
                "    let scratch = 0;",
                "    let _ = crate::uart::send_message();",
                "    loop {",
                "        break;",
                "    }",
                "}",
            ),
        )
        self.assert_violations("4: ota-upward-dep: crate::uart")


class TestTestStrippingExtent(unittest.TestCase):
    """The stripper's extent: an item is removed whole, a field/statement unit
    only up to its own `,`/`;` (the H-1 root cause)."""

    def _masked(self, *lines: str) -> str:
        return check_layering.production_code(_lines(*lines))

    def test_item_extent_removes_the_whole_item(self) -> None:
        code = self._masked(
            "#[cfg(test)]",
            "mod tests {",
            "    pub static mut SCRATCH: u8 = 0;",
            "}",
            "pub fn production() {}",
        )
        self.assertNotIn("SCRATCH", code)
        self.assertIn("pub fn production", code)

    def test_field_extent_stops_at_the_comma_and_keeps_array_types_whole(self) -> None:
        code = self._masked(
            "pub struct S {",
            "    #[cfg(test)]",
            "    scratch: [u8; 4],",
            "    data: u8,",
            "}",
        )
        self.assertNotIn("scratch", code)
        self.assertIn("data: u8", code)

    def test_statement_extent_stops_at_the_semicolon(self) -> None:
        code = self._masked(
            "pub fn f() {",
            "    #[cfg(test)]",
            "    let scratch = 0;",
            "    let kept = 1;",
            "}",
        )
        self.assertNotIn("scratch", code)
        self.assertIn("let kept = 1;", code)

    def test_block_bodied_annotation_stops_at_its_own_brace_group(self) -> None:
        code = self._masked(
            "pub fn f() {",
            "    #[cfg(test)]",
            "    unsafe { probe() }",
            "    unsafe { production() }",
            "}",
        )
        self.assertNotIn("probe", code)
        self.assertIn("unsafe { production() }", code)


class TestCommentAndStringPolicy(_TempSrcTree):
    """Comments and strings are prose, not dependencies: they never count."""

    def test_banned_path_in_line_comment_is_ignored(self) -> None:
        self.write_src("ota/x.rs", _lines("// historically: use crate::app::App;"))
        self.assert_clean()

    def test_banned_path_in_block_comment_is_ignored(self) -> None:
        self.write_src("ota/x.rs", _lines("/* crate::mesh::is_online */", "pub fn f() {}"))
        self.assert_clean()

    def test_banned_path_in_string_literal_is_ignored(self) -> None:
        self.write_src("ota/x.rs", _lines('pub const S: &str = "crate::app";'))
        self.assert_clean()

    def test_unbalanced_brace_in_comment_does_not_break_the_parser(self) -> None:
        self.write_src(
            "ota/x.rs",
            _lines(
                "// if (flag) {",
                "pub fn f() { let _ = crate::app::App::default(); }",
            ),
        )
        self.assert_violations("2: ota-upward-dep: crate::app")


class TestPathBypasses(unittest.TestCase):
    """Relative and aliased paths must not be able to dodge the `crate::` rules."""

    def _audit(self, *lines: str, module: tuple[str, ...] = ()) -> list:
        violations, _total = check_layering.audit_universal_source(
            _lines(*lines), "x.rs", module=module
        )
        return violations

    def test_super_chain_at_the_root_is_rejected(self) -> None:
        violations = self._audit("use super::super::app::app;", module=())
        self.assertEqual(
            [(item.rule, item.violation) for item in violations],
            [
                (
                    "super-escape",
                    "super::2 past the audited root (chain of 2, depth 0)",
                )
            ],
        )

    def test_super_chain_deeper_than_the_module_depth_is_rejected(self) -> None:
        violations = self._audit(
            "use super::super::super::app::app;", module=("ota", "fsm")
        )
        self.assertEqual([item.rule for item in violations], ["super-escape"])

    def test_super_chain_inside_the_audited_root_is_legal(self) -> None:
        self.assertEqual(
            self._audit(
                "use super::mesh_management::mesh_send_online_status;",
                "pub fn f() { super::super::queues::enqueue_mesh_rx(&PKT); }",
                module=("radio", "ble"),
            ),
            [],
        )

    def test_sibling_super_chains_do_not_stack(self) -> None:
        # `super::{super::a, super::b}` is two hops, not three: the deepest
        # sibling wins, so it fits inside a two-segment module path.
        self.assertEqual(
            self._audit(
                "use super::{super::queues, super::mesh_management};",
                module=("radio", "ble"),
            ),
            [],
        )

    def test_grouped_super_chain_that_escapes_is_rejected(self) -> None:
        # The outer chain composes with the group (two hops) and the inner
        # `super::` is a chain of its own (one hop); at the crate root both
        # escape.
        violations = self._audit("use super::{super::app::app};", module=())
        self.assertEqual(
            [item.rule for item in violations], ["super-escape", "super-escape"]
        )
        self.assertIn(
            "super::2 past the audited root (chain of 2, depth 0)",
            [item.violation for item in violations],
        )

    def test_crate_alias_is_rejected(self) -> None:
        violations = self._audit(
            "use crate as krate;", "pub fn f() { let _ = krate::app::app(); }"
        )
        self.assertEqual(
            [(item.line, item.rule, item.violation) for item in violations],
            [(1, "crate-alias", "crate as krate")],
        )

    def test_grouped_crate_alias_is_rejected(self) -> None:
        violations = self._audit("use crate::{self as krate};")
        self.assertEqual(
            [(item.rule, item.violation) for item in violations],
            [("crate-alias", "crate::{self as krate}")],
        )

    def test_extern_crate_self_alias_is_rejected(self) -> None:
        # `extern crate self as krate;` aliases the crate root like
        # `use crate as krate;` but is not a `use` statement.  The declaration
        # alone is the violation: it is what lets `krate::app::..` dodge the
        # path rules, whether or not this file happens to use it.
        violations = self._audit("extern crate self as krate;")
        self.assertEqual(
            [(item.line, item.rule, item.violation) for item in violations],
            [(1, "crate-alias", "extern crate self as krate")],
        )

    def test_extern_crate_self_alias_with_qualified_use_is_rejected(self) -> None:
        violations = self._audit(
            "extern crate self as krate;",
            "pub fn f() { krate::app::app(); }",
        )
        self.assertEqual(
            [item.violation for item in violations],
            ["extern crate self as krate"],
        )

    def test_plain_extern_crate_declarations_are_legal(self) -> None:
        # Control for the matcher above: the general `extern crate <name>;`
        # form is not a crate-root alias.  `extern crate core;` compiles in a
        # `#![no_std]` crate with no real dependency (verified with rustc); it
        # can only warn as an unused extern crate.
        self.assertEqual(
            self._audit(
                "extern crate core;",
                "pub fn f() { core::mem::size_of::<u32>(); }",
            ),
            [],
        )
        for statement in ("extern crate core;", "extern crate std;", "extern crate alloc;"):
            self.assertIsNone(
                check_layering._EXTERN_CRATE_SELF_RE.search(statement), statement
            )

    def test_root_crate_file_may_use_one_super(self) -> None:
        # Module depth, not directory depth: a file directly under the root is
        # one `mod` below the crate root, so one `super::` stays inside the
        # audited tree. This is the shape a root-crate file such as
        # `tlsr8266-radio/src/queues.rs` ships.
        self.assertEqual(
            self._audit(
                "pub mod test_ota { use super::OtaHooks; }", module=("callbacks",)
            ),
            [],
        )


class TestModuleSegments(unittest.TestCase):
    """`_module_segments` is the one file -> module mapping both rules share."""

    def test_crate_root_files_are_the_empty_path(self) -> None:
        for name in ("lib.rs", "main.rs"):
            with self.subTest(name=name):
                self.assertEqual(check_layering._module_segments(name, "."), ())

    def test_a_mod_file_is_its_directory(self) -> None:
        self.assertEqual(
            check_layering._module_segments(os.path.join("light", "mod.rs"), "."),
            ("light",),
        )
        self.assertEqual(
            check_layering._module_segments(
                os.path.join("light", "sub", "mod.rs"), "."
            ),
            ("light", "sub"),
        )

    def test_any_other_file_is_one_mod_deeper_than_its_sibling(self) -> None:
        # This is the M-2 fix: `ota/fsm.rs` may spend two `super::` hops, the
        # same count as `ota/mod.rs`'s one hop plus the `fsm` child.
        self.assertEqual(
            check_layering._module_segments(os.path.join("ota", "fsm.rs"), "."),
            ("ota", "fsm"),
        )
        self.assertEqual(
            check_layering._module_segments(
                os.path.join("ota", "sub", "chunk.rs"), "."
            ),
            ("ota", "sub", "chunk"),
        )
        self.assertEqual(
            check_layering._module_segments("app.rs", "."), ("app",)
        )


class TestCli(_TempSrcTree):
    def test_missing_src_root_exits_2(self) -> None:
        out, err = io.StringIO(), io.StringIO()
        with contextlib.redirect_stdout(out), contextlib.redirect_stderr(err):
            code = check_layering.main(
                [
                    "--src-root",
                    str(self.tmp / "absent"),
                    "--crate-root",
                    str(self.crate_root),
                ]
            )
        self.assertEqual(code, 2)
        self.assertIn("not a directory", err.getvalue())

    def test_empty_src_root_exits_2(self) -> None:
        empty = self.tmp / "empty"
        empty.mkdir()
        out, err = io.StringIO(), io.StringIO()
        with contextlib.redirect_stdout(out), contextlib.redirect_stderr(err):
            code = check_layering.main(
                ["--src-root", str(empty), "--crate-root", str(self.crate_root)]
            )
        self.assertEqual(code, 2)
        self.assertIn("no .rs files", err.getvalue())

    def test_src_root_is_resolved_from_any_working_directory(self) -> None:
        self.write_src("ota/x.rs", _lines("use crate::app::App;"))
        elsewhere = self.tmp / "elsewhere"
        elsewhere.mkdir()
        out, err = io.StringIO(), io.StringIO()
        with contextlib.chdir(elsewhere):
            with contextlib.redirect_stdout(out), contextlib.redirect_stderr(err):
                code = check_layering.main(
                    ["--src-root", "../src", "--crate-root", "../mesh-protocol/src"]
                )
        self.assertEqual(code, 1, out.getvalue() + err.getvalue())
        # The hermetic banner is one line on stdout; the violations follow it.
        self.assertTrue(out.getvalue().startswith(self.HERMETIC_NOTICE + "\n"))
        self.assertTrue(
            out.getvalue().startswith(
                f"{self.HERMETIC_NOTICE}\n{self.src_root / 'ota' / 'x.rs'}:1: "
            )
        )
        self.assertTrue(re.search(r":1: ota-upward-dep: crate::app$", out.getvalue()))

    def test_stray_non_rust_files_are_ignored(self) -> None:
        self.write_src("notes.txt", "use crate::app::App;\n")
        self.assert_clean()

    def test_explicit_src_root_skips_the_cargo_dag_pass(self) -> None:
        # Hermeticity: a fixture tree has no Cargo.toml, so the DAG pass and the
        # ratchet must not run against the real workspace.
        code, out, err = self.run_gate()
        self.assertEqual(code, 0, out + err)
        self.assertNotIn("cargo dag OK", out)
        self.assertNotIn("unsafe-budget", out)

    def test_hermetic_run_announces_the_skipped_passes(self) -> None:
        # `run_gate` checks and strips the banner for every other test, so the
        # text is pinned here through a raw `main` call.  A copy-pasted
        # `--src-root rust/src` must not look like the full gate.
        out, err = io.StringIO(), io.StringIO()
        with contextlib.redirect_stdout(out), contextlib.redirect_stderr(err):
            code = check_layering.main(
                [
                    "--src-root",
                    str(self.src_root),
                    "--crate-root",
                    str(self.crate_root),
                ]
            )
        self.assertEqual(code, 0, out.getvalue() + err.getvalue())
        self.assertEqual(
            out.getvalue().splitlines()[0],
            "hermetic mode: cargo DAG and unsafe ratchet skipped",
        )
        self.assertNotIn("cargo dag OK", out.getvalue())
        # Both roots were named, so the firmware subsystem pass did run: the
        # banner above must not claim otherwise.
        self.assertIn("rust src audit OK", out.getvalue())

    def test_src_root_only_banner_names_the_two_skipped_passes(self) -> None:
        # `--src-root` alone still runs the firmware pass, so the banner names
        # only the DAG and the ratchet, and a subsystem violation is reported.
        self.write_src("ota/mod.rs", _lines("use crate::app::App;"))
        out, err = io.StringIO(), io.StringIO()
        with contextlib.redirect_stdout(out), contextlib.redirect_stderr(err):
            code = check_layering.main(["--src-root", str(self.src_root)])
        self.assertEqual(code, 1, out.getvalue() + err.getvalue())
        lines = out.getvalue().splitlines()
        self.assertEqual(
            lines[0], "hermetic mode: cargo DAG and unsafe ratchet skipped"
        )
        self.assertIn("ota-upward-dep: crate::app", lines[1])


class TestCargoDag(unittest.TestCase):
    """`audit_cargo_dag` is a pure function over `cargo metadata` JSON."""

    def test_real_shaped_metadata_passes(self) -> None:
        self.assertEqual(_audit_dag(_shipping_metadata()), [])

    def test_every_dag_violation_uses_the_cargo_dag_rule(self) -> None:
        metadata = _metadata_with(
            "tlsr8266-pac", _cargo_dependency("tlsr8266-hal")
        )
        violations = _audit_dag(metadata)
        self.assertTrue(violations)
        self.assertEqual({item.rule for item in violations}, {"cargo-dag"})
        self.assertEqual(
            {item.path for item in violations},
            {check_layering.CARGO_MANIFEST_LABEL},
        )
        # An edge is a manifest property, so it has no source line and must not
        # render a placeholder one.
        for item in violations:
            self.assertNotIn(":0:", item.render())
            self.assertTrue(
                item.render().startswith(
                    f"{check_layering.CARGO_MANIFEST_LABEL}: cargo-dag: "
                ),
                item.render(),
            )

    def test_illegal_workspace_edge_fails(self) -> None:
        # The PAC is the register leaf: it may not depend on the HAL above it.
        violations = _audit_dag(
            _metadata_with("tlsr8266-pac", _cargo_dependency("tlsr8266-hal"))
        )
        self.assertIn("tlsr8266-hal", " ".join(item.violation for item in violations))

    def test_platform_crate_may_not_reach_the_pac_or_a_product(self) -> None:
        pac_violations = _audit_dag(
            _metadata_with("tlsr8266-platform", _cargo_dependency("tlsr8266-pac"))
        )
        self.assertTrue(
            any("tlsr8266-pac" in item.violation for item in pac_violations),
            [item.violation for item in pac_violations],
        )
        firmware_violations = _audit_dag(
            _metadata_with("tlsr8266-platform", _cargo_dependency("tlsr8266_mesh")),
            product_crates={"tlsr8266_mesh"},
        )
        self.assertTrue(
            any("product crate" in item.violation for item in firmware_violations),
            [item.violation for item in firmware_violations],
        )

    def test_platform_crate_external_allowlist_is_closed(self) -> None:
        # F-13 (#124) closed the platform's external ceiling when the runtime
        # started using `static_cell`: an unlisted external crate is a violation
        # exactly as it is for the leaf crates.
        allowed = _audit_dag(
            _metadata_with("tlsr8266-platform", _cargo_dependency("static_cell"))
        )
        self.assertEqual(allowed, [])

        # `portable-atomic` is named by the platform itself so a standalone
        # `cargo check -p tlsr8266-platform --target thumbv6m-none-eabi` gets the
        # `critical-section` CAS backend without feature unification from the
        # root package (the crate fails with E0277 without it).
        atomic = _audit_dag(
            _metadata_with(
                "tlsr8266-platform", _cargo_dependency("portable-atomic")
            )
        )
        self.assertEqual(atomic, [])

        violations = _audit_dag(
            _metadata_with("tlsr8266-platform", _cargo_dependency("serde"))
        )
        self.assertTrue(
            any("serde" in item.violation for item in violations),
            [item.violation for item in violations],
        )

    def test_a_member_depending_on_a_product_crate_fails(self) -> None:
        # A product is a leaf: no other workspace member may depend on it,
        # whatever the dependency kind.  The lamp is the product the generic
        # rule exists for; the fixture is caught by the non-shipping rule too.
        for kind in (None, "dev", "build"):
            with self.subTest(kind=kind):
                violations = _audit_dag(
                    _metadata_with(
                        "tlsr8266-pac", _cargo_dependency("tlsr8266_mesh", kind)
                    ),
                    product_crates={"tlsr8266_mesh"},
                )
                # The edge also closes a cycle, so more than one message is
                # expected; the product-crate one is the invariant here.
                self.assertTrue(
                    any("product crate" in item.violation for item in violations),
                    [item.violation for item in violations],
                )

    def test_a_member_depending_on_the_fixture_fails_as_non_shipping(self) -> None:
        # `fixture-product` is a product tree *and* a `NON_SHIPPING_CRATES`
        # entry.  The non-shipping message stays the specific one, whether or
        # not the product set (derived by `main`) names it.
        for product_crates in (frozenset(), frozenset({"fixture-product"})):
            with self.subTest(product_crates=product_crates):
                violations = _audit_dag(
                    _metadata_with(
                        "tlsr8266-hal", _cargo_dependency("fixture-product")
                    ),
                    product_crates=product_crates,
                )
                self.assertTrue(
                    any("non-shipping crate" in item.violation for item in violations),
                    [item.violation for item in violations],
                )

    def test_mry_fails_in_every_dependency_kind(self) -> None:
        for kind in (None, "dev", "build"):
            with self.subTest(kind=kind):
                violations = _audit_dag(
                    _metadata_with("tlsr8266-hal", _cargo_dependency("mry", kind))
                )
                self.assertTrue(
                    any("banned in every crate" in item.violation for item in violations),
                    [item.violation for item in violations],
                )

    def test_unlisted_external_dependency_fails(self) -> None:
        violations = _audit_dag(
            _metadata_with("tlsr8266-pac", _cargo_dependency("serde"))
        )
        self.assertTrue(
            any("serde" in item.violation for item in violations),
            [item.violation for item in violations],
        )

    def test_unlisted_dev_dependency_fails(self) -> None:
        violations = _audit_dag(
            _metadata_with("mesh-protocol", _cargo_dependency("criterion", "dev"))
        )
        self.assertTrue(
            any("dev-dependency" in item.violation for item in violations),
            [item.violation for item in violations],
        )

    def test_unlisted_build_dependency_fails_as_non_dev(self) -> None:
        # Build-dependencies are external non-dev deps: a row with a non-dev
        # ceiling must list them, and a row with `None` has no external ceiling.
        violations = _audit_dag(
            _metadata_with("mesh-protocol", _cargo_dependency("cc", "build"))
        )
        self.assertEqual(len(violations), 1)
        self.assertIn("as a dependency", violations[0].violation)

    def test_missing_workspace_member_fails(self) -> None:
        violations = _audit_dag(_without_package("tlsr8266-hal"))
        self.assertTrue(
            any("is missing from the workspace" in item.violation for item in violations),
            [item.violation for item in violations],
        )

    def test_a_member_missing_from_cargo_dag_fails(self) -> None:
        metadata = _shipping_metadata()
        metadata["packages"].append(_cargo_package("tlsr8266-extra", []))
        violations = _audit_dag(metadata)
        self.assertTrue(
            any("is not in CARGO_DAG" in item.violation for item in violations),
            [item.violation for item in violations],
        )

    def test_cyclic_workspace_graph_fails(self) -> None:
        metadata = _metadata_with(
            "mesh-protocol", _cargo_dependency("tlsr8266-hal")
        )
        violations = _audit_dag(metadata)
        self.assertTrue(
            any("cycle" in item.violation for item in violations),
            [item.violation for item in violations],
        )

    def test_empty_metadata_reports_every_missing_member(self) -> None:
        violations = check_layering.audit_cargo_dag({})
        self.assertEqual(len(violations), len(check_layering.CARGO_DAG))
        self.assertTrue(all("missing" in item.violation for item in violations))

    def test_cargo_failure_exits_2_and_says_why(self) -> None:
        # Fail closed: a DAG pass that cannot run is exit 2, never a silent OK.
        out, err = io.StringIO(), io.StringIO()
        with mock.patch.object(
            check_layering,
            "load_cargo_metadata",
            side_effect=check_layering.GateError("cargo metadata failed (exit 127)"),
        ):
            with contextlib.redirect_stdout(out), contextlib.redirect_stderr(err):
                code = check_layering.main([])
        self.assertEqual(code, 2, out.getvalue() + err.getvalue())
        self.assertIn("cargo metadata failed (exit 127)", err.getvalue())
        self.assertNotIn("cargo dag OK", out.getvalue())

    def test_dag_violation_fails_the_no_argument_run(self) -> None:
        metadata = _metadata_with("tlsr8266-pac", _cargo_dependency("mry"))
        out, err = io.StringIO(), io.StringIO()
        with mock.patch.object(
            check_layering, "load_cargo_metadata", return_value=metadata
        ), mock.patch.object(
            # Only the rows the synthetic metadata models (see `_synthetic_dag`),
            # so a new live product row is not reported missing here.
            check_layering,
            "CARGO_DAG",
            _synthetic_dag(),
        ):
            with contextlib.redirect_stdout(out), contextlib.redirect_stderr(err):
                code = check_layering.main([])
        self.assertEqual(code, 1, out.getvalue() + err.getvalue())
        self.assertIn("cargo-dag", out.getvalue())
        self.assertIn("cargo dag FAILED: 1 violation(s)", err.getvalue())

    def test_the_live_metadata_matches_the_table(self) -> None:
        # Integration with the real tool: the shipping workspace validates, and
        # its members are exactly CARGO_DAG's keys.  The product set is derived
        # from the real crate roots; the two known products are part of it, and
        # every product (known or new) is a leaf.
        metadata = check_layering.load_cargo_metadata(str(REPO_ROOT))
        self.assertEqual(
            {package["name"] for package in metadata["packages"]},
            set(check_layering.CARGO_DAG),
        )
        product_crates = _discovered_products(_discovered_roots())
        self.assertLessEqual(KNOWN_PRODUCTS, product_crates)
        self.assertEqual(
            check_layering.audit_cargo_dag(
                metadata, product_crates=product_crates
            ),
            [],
        )


class TestNonShippingFixture(unittest.TestCase):
    """R4b: the fixture product is a gate, never a shipping artifact.

    It has a `CARGO_DAG` row like any member, but no member may depend on it and
    its image stem may not reach the default/`check` Makefile surface or a CI
    artifact upload.
    """

    def setUp(self) -> None:
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.makefile = _write(self.root / "Makefile", _MAKEFILE_CLEAN)
        self.workflow = _write(
            self.root / ".github" / "workflows" / "ci.yml", _CI_CLEAN
        )

    def _audit(self) -> list:
        return check_layering.audit_non_shipping_fixture(str(self.root))

    def test_the_clean_surface_passes(self) -> None:
        self.assertEqual(self._audit(), [])

    def test_the_live_surface_is_clean(self) -> None:
        self.assertEqual(check_layering.audit_non_shipping_fixture(str(REPO_ROOT)), [])

    def test_the_fixture_is_registered_non_shipping(self) -> None:
        # The fixture is one non-shipping crate; a second one is a table edit in
        # check_layering, not a test edit.  Every entry, known or new, must be a
        # workspace crate that is never charged to the shipping ratchet.
        self.assertIn("fixture-product", check_layering.NON_SHIPPING_CRATES)
        self.assertEqual(
            check_layering.NON_SHIPPING_CRATES["fixture-product"], "fixture_switch"
        )
        for package in check_layering.NON_SHIPPING_CRATES:
            with self.subTest(crate=package):
                self.assertIn(package, check_layering.CARGO_DAG)
                self.assertNotIn(
                    package, check_layering.MAX_PRODUCTION_UNSAFE_BY_CRATE
                )

    def test_a_shipping_crate_depending_on_the_fixture_fails(self) -> None:
        for package in ("tlsr8266_mesh", "tlsr8266-platform", "tlsr8266-pac"):
            with self.subTest(package=package):
                violations = _audit_dag(
                    _metadata_with(
                        package, _cargo_dependency("fixture-product")
                    )
                )
                self.assertTrue(
                    any(
                        "non-shipping crate" in item.violation
                        for item in violations
                    ),
                    [item.violation for item in violations],
                )

    def test_a_dev_dependency_on_the_fixture_also_fails(self) -> None:
        violations = _audit_dag(
            _metadata_with(
                "tlsr8266-hal", _cargo_dependency("fixture-product", "dev")
            )
        )
        self.assertTrue(
            any("non-shipping crate" in item.violation for item in violations),
            [item.violation for item in violations],
        )

    def test_the_fixture_row_allows_only_its_composition_surface(self) -> None:
        # The radio is platform-internal: a product names the platform, never
        # the layer below it.  The PAC is likewise platform/HAL vocabulary.
        for dependency in ("tlsr8266-radio", "tlsr8266-pac"):
            with self.subTest(dependency=dependency):
                metadata = _metadata_with(
                    "fixture-product", _cargo_dependency(dependency)
                )
                violations = _audit_dag(metadata)
                self.assertTrue(
                    any("workspace edge" in item.violation for item in violations),
                    [item.violation for item in violations],
                )

    def test_the_default_target_selecting_the_fixture_fails(self) -> None:
        _write(
            self.makefile,
            _MAKEFILE_CLEAN.replace(
                "TARGET        ?= lightblemesh", "TARGET        ?= fixture_switch"
            ),
        )
        messages = [item.violation for item in self._audit()]
        self.assertTrue(
            any("default `TARGET`" in item for item in messages), messages
        )

    def test_the_check_target_reaching_the_fixture_fails(self) -> None:
        # The stem itself is caught in the prerequisite list...
        _write(
            self.makefile,
            _MAKEFILE_CLEAN.replace(
                "check: stack-check image-size-check",
                "check: stack-check image-size-check fixture_switch.bin",
            ),
        )
        self.assertTrue(
            any("reaches the non-shipping" in item.violation for item in self._audit())
        )
        # ...and so is the fixture's own target, followed into its recipe where
        # the stem is spelled through `$(FIXTURE_TARGET)`.
        _write(
            self.makefile,
            _MAKEFILE_CLEAN.replace(
                "check: stack-check image-size-check",
                "check: stack-check image-size-check fixture",
            ),
        )
        self.assertTrue(
            any("reaches the non-shipping" in item.violation for item in self._audit())
        )

    def test_a_ci_artifact_upload_naming_the_stem_fails(self) -> None:
        _write(
            self.workflow,
            _CI_CLEAN.replace(
                "          path: _build/lightblemesh.bin",
                "          path: _build/lightblemesh.bin\n"
                "          # also _build/fixture_switch.bin",
            ),
        )
        violations = self._audit()
        self.assertEqual([item.rule for item in violations], ["fixture-non-shipping"])
        self.assertEqual(violations[0].path, check_layering.CI_WORKFLOW_LABEL)
        self.assertGreater(violations[0].line, 0)

    def test_a_ci_build_step_may_name_the_fixture(self) -> None:
        # Only the upload surface is forbidden: the workflow must be able to
        # build and gate the fixture image.
        _write(
            self.workflow,
            _CI_CLEAN.replace(
                "      - name: Build fixture\n        run: make fixture",
                "      - name: Build fixture\n"
                "        run: make fixture && ls _build/fixture_switch",
            ),
        )
        self.assertEqual(self._audit(), [])

    def test_a_missing_surface_is_a_gate_error(self) -> None:
        os.remove(self.makefile)
        with self.assertRaises(check_layering.GateError):
            self._audit()
        _write(self.makefile, _MAKEFILE_CLEAN)
        os.remove(self.workflow)
        with self.assertRaises(check_layering.GateError):
            self._audit()


class TestPlatformPurityRule(unittest.TestCase):
    """The platform crate stays product-neutral and platform-only."""

    def test_forbidden_terms_are_rejected(self) -> None:
        text = _lines(
            "use tlsr8266_pac::write_reg8;",
            "use tlsr8266_mesh::light::decode;",
            "pub struct LightProduct;",
            "pub const LGT_CMD_SET_LIGHT: u8 = 1;",
        )
        violations = check_layering.audit_crate_purity_source(
            text, "rust/crates/tlsr8266-platform/src/lib.rs", "tlsr8266-platform"
        )
        self.assertTrue(violations)
        self.assertTrue(all(item.rule == "platform-purity" for item in violations))

    def test_pure_contract_code_is_clean(self) -> None:
        text = _lines(
            "pub trait Product: 'static {}",
            "pub struct Platform<P>(core::marker::PhantomData<P>);",
        )
        violations = check_layering.audit_crate_purity_source(
            text, "rust/crates/tlsr8266-platform/src/api.rs", "tlsr8266-platform"
        )
        self.assertEqual(violations, [])

    def test_cfg_test_module_body_is_not_production(self) -> None:
        # A rejection test has to name the opcodes it rejects.  `#[cfg(test)]`
        # strips an inline module, so resolving `#[cfg(test)] mod tests;` must
        # put a separate body file on the same footing.
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        root = Path(tmp.name) / "tlsr8266-platform" / "src"
        parent = _write(
            root / "legacy" / "mod.rs",
            _lines("pub fn decode() {}", "#[cfg(test)]", "mod tests;"),
        )
        body = _write(
            root / "legacy" / "tests.rs",
            _lines("pub const LGT_CMD_SET_LIGHT: u8 = 1;"),
        )
        self.assertEqual(
            check_layering.test_only_module_files([str(parent), str(body)]),
            {os.path.normpath(str(body))},
        )
        violations, _ = check_layering.audit_universal(
            [str(parent), str(body)],
            str(root),
            crate_name="tlsr8266-platform",
        )
        self.assertEqual(violations, [])

        # Without the `#[cfg(test)]` declaration the same body is production and
        # the rule fires, so the exemption is the declaration, not the filename.
        _write(root / "legacy" / "mod.rs", _lines("pub fn decode() {}", "mod tests;"))
        violations, _ = check_layering.audit_universal(
            [str(parent), str(body)],
            str(root),
            crate_name="tlsr8266-platform",
        )
        self.assertTrue(
            any(item.rule == "platform-purity" for item in violations),
            violations,
        )

    def test_file_module_resolves_its_test_body_and_the_source_stays_audited(
        self,
    ) -> None:
        # F-12 (#123): `uart/bridge.rs` declares `#[cfg(test)] mod tests;`, so the
        # body lives in `uart/bridge/tests.rs`. Both module shapes must resolve —
        # and the declaring source file is still production.
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        root = Path(tmp.name) / "tlsr8266-platform" / "src"
        dir_parent = _write(
            root / "legacy" / "mod.rs",
            _lines("pub fn decode() {}", "#[cfg(test)]", "mod tests;"),
        )
        dir_body = _write(
            root / "legacy" / "tests.rs",
            _lines("pub const LGT_CMD_SET_LIGHT: u8 = 1;"),
        )
        file_parent = _write(
            root / "bridge.rs",
            _lines("pub fn decode() {}", "#[cfg(test)]", "mod tests;"),
        )
        file_body = _write(
            root / "bridge" / "tests.rs",
            _lines("pub const LGT_CMD_SET_LIGHT: u8 = 1;"),
        )

        paths = [str(dir_parent), str(dir_body), str(file_parent), str(file_body)]
        self.assertEqual(
            check_layering.test_only_module_files(paths),
            {os.path.normpath(str(dir_body)), os.path.normpath(str(file_body))},
        )
        violations, _ = check_layering.audit_universal(
            paths, str(root), crate_name="tlsr8266-platform"
        )
        self.assertEqual(violations, [])

        # The declaring file has no exemption of its own: a forbidden term in it
        # is still a violation while its declared test body stays clean.
        _write(
            root / "bridge.rs",
            _lines(
                "pub const LGT_CMD_SET_LIGHT: u8 = 1;",
                "#[cfg(test)]",
                "mod tests;",
            ),
        )
        violations, _ = check_layering.audit_universal(
            paths, str(root), crate_name="tlsr8266-platform"
        )
        self.assertEqual([item.rule for item in violations], ["platform-purity"])


class TestProductAuditSeparation(unittest.TestCase):
    """The platform, the shipping product and the fixture are audited apart.

    F-14 (#125) replaced the two literal ``name == "tlsr8266-platform"`` tests
    with ``PLATFORM_AUDIT_CRATES``/``PRODUCT_AUDIT_ROOTS`` and gave each domain
    its own term list: the platform may name neither product, and neither
    product may name the other.
    """

    def _crate_audit(self, crate: str, text: str) -> list:
        return check_layering.audit_crate_purity_source(text, "f.rs", crate)

    def test_platform_naming_the_fixture_is_rejected(self) -> None:
        violations = self._crate_audit(
            "tlsr8266-platform",
            _lines(
                "pub struct FixtureProduct;",
                "pub fn f() { let _ = SWITCH_ON; }",
            ),
        )
        self.assertEqual({item.rule for item in violations}, {"platform-purity"})
        terms = " ".join(item.violation for item in violations)
        self.assertIn("FixtureProduct", terms)
        self.assertIn("SWITCH_ON", terms)

    def test_platform_mesh_switch_vocabulary_is_not_the_fixture(self) -> None:
        # `switch_to_default_mesh_credentials` / `SwitchToDefaultMesh` are the
        # platform's own mesh semantics; a bare `switch` prefix would reject
        # them, which is why the fixture term is the SCREAMING_CASE family.
        text = _lines(
            "pub fn switch_to_default_mesh_credentials() {}",
            "pub enum MeshPairAction { SwitchToDefaultMesh }",
        )
        self.assertEqual(self._crate_audit("tlsr8266-platform", text), [])

    def test_fixture_naming_the_lamp_is_rejected(self) -> None:
        violations = self._crate_audit(
            "fixture-product",
            _lines(
                "use tlsr8266_mesh::light::Lamp;",
                "pub struct LightProduct;",
            ),
        )
        self.assertEqual({item.rule for item in violations}, {"fixture-purity"})

    def test_fixture_may_name_its_own_product_module(self) -> None:
        # The fixture owns a `crate::product` module; only the lamp *package*,
        # its opcode families and its composition types are banned here.
        text = _lines(
            "use crate::product::{FixturePlatform, FixtureProduct};",
            "pub fn version() -> u32 { crate::version::BUILD_VERSION }",
        )
        self.assertEqual(self._crate_audit("fixture-product", text), [])

    def test_fixture_naming_a_lamp_helper_is_rejected(self) -> None:
        # `light_check_tick_per_us` used to be a radio-owned helper every image
        # carried, which is why a bare `light*` term was excluded here. F-21
        # (#150) deleted it with the hand-written boot/loop, and no product may
        # name a lamp helper now, so the whole `light_*` family is banned.
        violations = self._crate_audit(
            "fixture-product",
            _lines("pub fn f() { light_check_tick_per_us(32); }"),
        )
        self.assertEqual({item.rule for item in violations}, {"fixture-purity"})
        self.assertIn(
            "light_check_tick_per_us",
            " ".join(item.violation for item in violations),
        )

    def test_shipping_product_root_naming_the_fixture_is_rejected(self) -> None:
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        root = Path(tmp.name) / "src"
        _write(root / "app.rs", _lines("pub fn a() {}"))
        _write(
            root / "light" / "mod.rs",
            _lines("pub fn f() { let _ = crate::x::FixtureProduct; }"),
        )
        _write(
            root / "lib.rs",
            _lines(
                "tlsr8266_platform::entry!(product = P, main = app::main);",
                "pub mod app;",
                "pub mod light;",
            ),
        )
        paths = check_layering.rust_files(str(root))
        violations, _ = check_layering.audit_universal(
            paths, str(root), enforce_budget=False
        )
        self.assertEqual(
            [item.rule for item in violations], ["product-purity"], violations
        )

    def test_a_non_product_module_is_out_of_scope(self) -> None:
        # Only `light`/`product` are the shipping product.  The rule is not a
        # second crate-wide term ban, so a sibling module keeps its own terms.
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        root = Path(tmp.name) / "src"
        _write(root / "app.rs", _lines("pub fn a() {}"))
        _write(
            root / "ota" / "mod.rs",
            _lines("pub const NAME: &str = \"FixtureProduct\";"),
        )
        _write(
            root / "lib.rs",
            _lines(
                "tlsr8266_platform::entry!(product = P, main = app::main);",
                "pub mod app;",
                "pub mod ota;",
            ),
        )
        paths = check_layering.rust_files(str(root))
        violations, _ = check_layering.audit_universal(
            paths, str(root), enforce_budget=False
        )
        self.assertEqual(violations, [])

    def test_platform_test_module_body_may_name_the_fixture(self) -> None:
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        root = Path(tmp.name) / "tlsr8266-platform" / "src"
        parent = _write(
            root / "api.rs",
            _lines("pub fn f() {}", "#[cfg(test)]", "mod tests;"),
        )
        body = _write(
            root / "api" / "tests.rs",
            _lines("pub fn t() { let _ = FixtureProduct; }"),
        )
        paths = [str(parent), str(body)]
        violations, _ = check_layering.audit_universal(
            paths, str(root), crate_name="tlsr8266-platform"
        )
        self.assertEqual(violations, [])


class TestPlatformLegacySplit(unittest.TestCase):
    """R2: the platform may use `legacy::platform`, never `legacy::light`.

    `mesh_protocol::platform` is the platform's own contract and
    `mesh_protocol::legacy::platform` the deployed opcodes it answers; the
    lamp-only module is the half F-14 (#125) exists to keep out of it.
    """

    def _audit(self, text: str) -> list:
        return check_layering.audit_crate_purity_source(
            text, "p.rs", "tlsr8266-platform"
        )

    def test_legacy_light_reference_fails_with_a_named_rule(self) -> None:
        violations = self._audit(
            _lines("use mesh_protocol::legacy::light::LGT_CMD_LIGHT_ONOFF;")
        )
        named = [item for item in violations if item.rule == "platform-legacy-split"]
        self.assertEqual(len(named), 1, violations)
        self.assertIn("mesh_protocol::legacy::light", named[0].violation)

    def test_a_qualified_legacy_light_call_is_the_same_violation(self) -> None:
        # Not an import: the path is banned wherever production code spells it.
        violations = self._audit(_lines(
            "pub fn f() -> u8 { mesh_protocol::legacy::light::LGT_CMD_SET_LIGHT }"
        ))
        self.assertIn(
            "platform-legacy-split", {item.rule for item in violations}
        )

    def test_platform_and_legacy_platform_are_allowed(self) -> None:
        text = _lines(
            "use mesh_protocol::platform::MESH_NODE_ST_VAL_LEN;",
            "use mesh_protocol::legacy::platform::CMD_NOTIFY_MESH_PAIR_END;",
        )
        self.assertEqual(self._audit(text), [])

    def test_a_renaming_protocol_import_is_rejected(self) -> None:
        # The split is a path rule, so `use mesh_protocol as mp;` would let
        # `mp::legacy::light::…` past it.  The alias is the violation even
        # though this crate may import `legacy::platform` legitimately.
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        root = Path(tmp.name) / "tlsr8266-platform" / "src"
        path = _write(root / "legacy.rs", _lines("use mesh_protocol as mp;"))
        violations, _ = check_layering.audit_universal(
            [path], str(root), crate_name="tlsr8266-platform"
        )
        self.assertEqual(
            [(item.rule, item.violation) for item in violations],
            [("protocol-alias", "renaming import of mesh_protocol as mp")],
        )

    def test_legacy_light_in_a_resolved_test_module_is_exempt(self) -> None:
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        root = Path(tmp.name) / "tlsr8266-platform" / "src"
        parent = _write(
            root / "legacy" / "mod.rs",
            _lines("pub fn decode() {}", "#[cfg(test)]", "mod tests;"),
        )
        body = _write(
            root / "legacy" / "tests.rs",
            _lines("use mesh_protocol::legacy::light::LGT_CMD_LIGHT_ONOFF;"),
        )
        paths = [str(parent), str(body)]
        violations, _ = check_layering.audit_universal(
            paths, str(root), crate_name="tlsr8266-platform"
        )
        self.assertEqual(violations, [])

        # Without the declaration the same body is production and the rule
        # fires, so the exemption is the attribute, not the file name.
        _write(root / "legacy" / "mod.rs", _lines("pub fn decode() {}", "mod tests;"))
        violations, _ = check_layering.audit_universal(
            paths, str(root), crate_name="tlsr8266-platform"
        )
        self.assertIn(
            "platform-legacy-split", {item.rule for item in violations}, violations
        )


class TestRadioPurity(unittest.TestCase):
    """R3: the radio carries frames, not wire or platform semantics."""

    def _audit(self, text: str) -> list:
        return check_layering.audit_crate_purity_source(
            text, "r.rs", "tlsr8266-radio"
        )

    def test_legacy_and_platform_paths_fail(self) -> None:
        for line in (
            "use mesh_protocol::legacy::platform::CMD_NOTIFY_MESH_PAIR_END;",
            "use mesh_protocol::platform::MESH_STATUS_VALUE_LEN;",
        ):
            with self.subTest(line=line):
                violations = self._audit(_lines(line))
                self.assertIn(
                    "radio-legacy-purity",
                    {item.rule for item in violations},
                    violations,
                )

    def test_legacy_wire_and_status_identifiers_fail(self) -> None:
        for term in (
            "MESH_NODE_ST_VAL_LEN",
            "MESH_STATUS_VALUE_LEN",
            "LGT_CMD_LIGHT_ONOFF",
            "CMD_END_OTA",
            "StatusRecord",
            "ONLINE_STATUS_TIMEOUT",
        ):
            with self.subTest(term=term):
                violations = self._audit(_lines(f"pub const X: u8 = {term};"))
                self.assertEqual(
                    [item.rule for item in violations],
                    ["radio-legacy-purity"],
                    term,
                )

    def test_the_moved_status_and_timeout_constants_fail(self) -> None:
        # These were the last three platform/status facts the radio still
        # defined and exported.  F-14 (#125) moved them into
        # `mesh_protocol::platform`; naming any of them here is now the same
        # violation as the rest of the moved family.
        for term in (
            "SEND_MESH_STATUS_INTERVAL_MS",
            "ONLINE_STATUS_COMP",
            "SLAVE_READ_STATUS_BUSY_TIMEOUT",
        ):
            with self.subTest(term=term):
                violations = self._audit(_lines(f"pub const {term}: u32 = 1;"))
                self.assertEqual(
                    [item.rule for item in violations],
                    ["radio-legacy-purity"],
                    term,
                )

    def test_packet_types_and_the_coexistence_seam_are_allowed(self) -> None:
        # The radio owns the frame layouts and the live `RadioCoexistence`
        # link/security methods; the rule targets legacy *wire* semantics.
        text = _lines(
            "use mesh_protocol::packet_types::Packet;",
            "impl RadioCoexistence for Radio {",
            "    fn on_link_lost() {}",
            "}",
        )
        self.assertEqual(self._audit(text), [])

    def test_a_renaming_protocol_import_is_rejected(self) -> None:
        # The purity terms read the path the source spells, so an alias is the
        # one way left to reach `legacy::*` / `platform` invisibly.  The alias
        # itself is the violation, whether or not this file uses it.
        for statement in (
            "use mesh_protocol as mp;",
            "use ::mesh_protocol as mp;",
        ):
            with self.subTest(statement=statement):
                tmp = tempfile.TemporaryDirectory()
                self.addCleanup(tmp.cleanup)
                root = Path(tmp.name) / "tlsr8266-radio" / "src"
                path = _write(root / "ble.rs", _lines(statement))
                violations, _ = check_layering.audit_universal(
                    [path], str(root), crate_name="tlsr8266-radio"
                )
                self.assertEqual(
                    [(item.rule, item.violation) for item in violations],
                    [("protocol-alias", "renaming import of mesh_protocol as mp")],
                )

    def test_a_non_renaming_protocol_import_is_allowed(self) -> None:
        # Control for the rule above: the ordinary item import names no banned
        # path and does not rename the crate.
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        root = Path(tmp.name) / "tlsr8266-radio" / "src"
        path = _write(
            root / "ble.rs", _lines("use mesh_protocol::packet_types::Packet;")
        )
        violations, _ = check_layering.audit_universal(
            [path], str(root), crate_name="tlsr8266-radio"
        )
        self.assertEqual(violations, [])

    def test_an_inline_test_module_is_exempt(self) -> None:
        text = _lines(
            "#[cfg(test)]",
            "mod tests {",
            "    const X: u8 = LGT_CMD_LIGHT_ONOFF;",
            "}",
        )
        self.assertEqual(self._audit(text), [])

    def test_a_resolved_test_module_body_is_exempt(self) -> None:
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        root = Path(tmp.name) / "tlsr8266-radio" / "src"
        parent = _write(
            root / "irq" / "mod.rs",
            _lines("pub fn f() {}", "#[cfg(test)]", "mod tests;"),
        )
        body = _write(
            root / "irq" / "tests.rs",
            _lines("use mesh_protocol::legacy::light::LGT_CMD_LIGHT_ONOFF;"),
        )
        paths = [str(parent), str(body)]
        violations, _ = check_layering.audit_universal(
            paths, str(root), crate_name="tlsr8266-radio"
        )
        self.assertEqual(violations, [])


class TestProductTreeDetection(unittest.TestCase):
    """A product is the crate that expands the platform's ABI entry macro."""

    def _tree(self, *files: tuple[str, str]) -> tuple[Path, list[str]]:
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        root = Path(tmp.name) / "src"
        for relative, content in files:
            _write(root / relative, content)
        return root, check_layering.rust_files(str(root))

    def test_entry_invocation_in_the_crate_root_is_a_product_tree(self) -> None:
        root, paths = self._tree(
            ("lib.rs", _lines("tlsr8266_platform::entry!(main = app::main);")),
            ("app.rs", _lines("pub fn main() {}")),
        )
        self.assertTrue(check_layering.is_product_tree(paths, str(root)))

    def test_main_rs_is_the_fallback_crate_root(self) -> None:
        root, paths = self._tree(
            ("main.rs", _lines("tlsr8266_platform :: entry!(main = app::main);")),
        )
        self.assertTrue(check_layering.is_product_tree(paths, str(root)))

    def test_a_doc_comment_mention_is_not_a_product_tree(self) -> None:
        # `production_code()` masks comments, so prose about the macro cannot
        # make a crate a product.
        root, paths = self._tree(
            (
                "lib.rs",
                _lines(
                    "//! This crate is not a product: `tlsr8266_platform::entry!` ",
                    "//! is expanded by the real products.",
                    "pub fn f() {}",
                ),
            ),
        )
        self.assertFalse(check_layering.is_product_tree(paths, str(root)))

    def test_a_crate_defining_entry_is_not_a_product_tree(self) -> None:
        # The platform defines the macro in `entry.rs`, not `lib.rs`.  The crate
        # root here *does* invoke it, so only the whole-file-set definition scan
        # keeps the platform out of the product set: delete that loop and this
        # assertion fails.
        root, paths = self._tree(
            (
                "lib.rs",
                _lines(
                    "tlsr8266_platform::entry!(main = app::main);",
                    "pub mod entry;",
                ),
            ),
            (
                "entry.rs",
                _lines(
                    "#[macro_export]",
                    "macro_rules! entry {",
                    "    (main = $main:path) => {};",
                    "}",
                ),
            ),
        )
        self.assertFalse(check_layering.is_product_tree(paths, str(root)))

    def test_entry_only_in_a_nested_module_is_not_detected(self) -> None:
        # Known design limitation (#152): the marker is looked for only in the
        # crate root (`lib.rs`, else `main.rs`).  A product that expands the
        # macro from `boot.rs` is not classified, so its whole tree loses the
        # product-tree rules.  This test pins the contract deliberately: widening
        # the scan to every file is a design change, not an implementation fix.
        root, paths = self._tree(
            ("lib.rs", _lines("pub mod boot;")),
            ("boot.rs", _lines("tlsr8266_platform::entry!(main = app::main);")),
        )
        self.assertFalse(check_layering.is_product_tree(paths, str(root)))

    def test_the_real_trees_are_classified_correctly(self) -> None:
        # The known products are product trees and the known library crates
        # are not; a new product crate is classified without a test edit.
        roots = _discovered_roots()
        products = _discovered_products(roots)
        self.assertLessEqual(KNOWN_PRODUCTS, products)
        libraries = set(SHIPPING_ROOTS.values()) - KNOWN_PRODUCTS
        self.assertTrue(libraries)
        self.assertEqual(products & libraries, set())


class TestHookFieldRule(unittest.TestCase):
    """R4: no project-owned `fn(...)` hook field in the gated roots."""

    def _audit(self, *lines: str) -> list:
        return check_layering.audit_hook_field_source(_lines(*lines), "f.rs")

    def test_a_struct_field_fails(self) -> None:
        self.assertEqual(
            [item.rule for item in self._audit("pub struct Hooks { pub cb: fn(u8) }")],
            ["hook-field"],
        )

    def test_a_static_and_an_associated_const_fail(self) -> None:
        for lines in (
            ("pub static CB: fn(u8) = f;",),
            ("impl X { pub const CB: fn(u8) = f; }",),
            ("pub trait T { const CB: fn(u8); }",),
            ("pub type Hook = fn(&[u8]);",),
        ):
            with self.subTest(lines=lines):
                self.assertEqual(
                    [item.rule for item in self._audit(*lines)], ["hook-field"]
                )

    def test_tuple_struct_and_enum_variant_fields_fail(self) -> None:
        for text in ("pub struct S(pub fn(u8));", "pub enum E { V(fn(u8)) }"):
            with self.subTest(text=text):
                self.assertEqual(
                    [item.rule for item in self._audit(text)], ["hook-field"]
                )

    def test_the_boot_entry_parameter_is_allowed(self) -> None:
        # The exact shape of `runtime::boot`: a one-shot entry handed in by the
        # product is a parameter, not a stored callback.
        text = _lines(
            "pub fn boot(ota_boot: OtaBootConfig, spawn_main: fn(&Spawner)) -> ! {",
            "    loop {}",
            "}",
        )
        self.assertEqual(self._audit(*text.splitlines()), [])

    def test_a_generic_nested_parameter_is_allowed(self) -> None:
        self.assertEqual(
            self._audit("pub fn run(cb: Option<fn(u8)>, tail: (fn(u8), u8)) {}"), []
        )

    def test_impl_fn_bounds_and_arguments_are_allowed(self) -> None:
        self.assertEqual(self._audit("pub fn each<F: Fn(u8)>(f: F) {}"), [])
        self.assertEqual(self._audit("pub fn each(f: impl FnOnce() -> u8) {}"), [])
        self.assertEqual(self._audit("pub fn each(f: impl FnMut(u8)) {}"), [])

    def test_from_fn_is_a_call_not_a_type(self) -> None:
        self.assertEqual(
            self._audit("pub fn f() -> [u8; 4] { core::array::from_fn(|i| i as u8) }"),
            [],
        )

    def test_a_comment_or_string_cannot_trip_the_rule(self) -> None:
        text = _lines(
            "// the deleted hook was `Option<fn(&[u8])>`",
            'pub const NOTE: &str = "cb: fn(u8)";',
            "pub fn f() {}",
        )
        self.assertEqual(self._audit(*text.splitlines()), [])

    def test_cfg_test_field_is_exempt(self) -> None:
        text = _lines(
            "#[cfg(test)]",
            "mod tests {",
            "    pub struct T { cb: fn(u8) }",
            "}",
        )
        self.assertEqual(self._audit(*text.splitlines()), [])

    def test_the_scope_is_a_gated_crate_or_a_whole_product_tree(self) -> None:
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        radio = Path(tmp.name) / "radio" / "src"
        radio_path = _write(radio / "coex.rs", _lines("pub struct H { cb: fn(u8) }"))
        violations, _ = check_layering.audit_universal(
            [str(radio_path)], str(radio), crate_name="tlsr8266-radio"
        )
        self.assertEqual([item.rule for item in violations], ["hook-field"])

        # A product tree is gated whole: a hook can be stored in any non-test
        # module, not only in the composition root.
        src = Path(tmp.name) / "product-tree" / "src"
        _write(
            src / "lib.rs",
            _lines("tlsr8266_platform::entry!(product = P, main = app::main);"),
        )
        _write(src / "app.rs", _lines("pub struct H { cb: fn(u8) }"))
        _write(src / "ota" / "mod.rs", _lines("pub struct H { cb: fn(u8) }"))
        violations, _ = check_layering.audit_universal(
            check_layering.rust_files(str(src)), str(src), enforce_budget=False
        )
        self.assertEqual(
            sorted((item.rule, os.path.basename(item.path)) for item in violations),
            [("hook-field", "app.rs"), ("hook-field", "mod.rs")],
        )

        # Control: the same field in a tree that is not a product and not a
        # hook-field-gated crate stays legal.
        plain = Path(tmp.name) / "plain" / "src"
        _write(plain / "lib.rs", _lines("pub fn f() {}"))
        _write(plain / "app.rs", _lines("pub struct H { cb: fn(u8) }"))
        violations, _ = check_layering.audit_universal(
            check_layering.rust_files(str(plain)), str(plain), enforce_budget=False
        )
        self.assertEqual(violations, [])

    def test_a_non_shipping_product_tree_is_hook_field_gated(self) -> None:
        # `fixture-product` is a product tree too, so the gate covers every
        # non-test module of it, not only the shipping lamp.  A stored `fn(...)`
        # field in a module other than its own `product.rs` must be caught, and
        # a resolved `#[cfg(test)] mod` body must stay exempt.
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        root = Path(tmp.name) / "fixture-product" / "src"
        _write(
            root / "lib.rs",
            _lines("tlsr8266_platform::entry!(main = app::main);"),
        )
        _write(root / "app.rs", _lines("pub fn main() {}"))
        _write(
            root / "board.rs",
            _lines(
                "pub struct Hooks { pub cb: fn(u8) }",
                "#[cfg(test)]",
                "mod tests;",
            ),
        )
        _write(
            root / "board" / "tests.rs",
            _lines("pub struct Hook { pub cb: fn(u8) }"),
        )
        violations, _ = check_layering.audit_universal(
            check_layering.rust_files(str(root)),
            str(root),
            crate_name="fixture-product",
            enforce_budget=False,
        )
        self.assertEqual(
            [(item.rule, os.path.basename(item.path)) for item in violations],
            [("hook-field", "board.rs")],
            violations,
        )

    def test_the_shipped_gated_trees_carry_only_the_boot_parameter(self) -> None:
        # The tree-wide claim the PR makes: the only `fn(...)` type left is
        # `runtime::boot`'s parameter.  `test_real_trees_are_clean` proves the
        # gate agrees; this asserts the property per root so a regression names
        # the file.
        for root in (RADIO_ROOT, PLATFORM_ROOT):
            for path in check_layering.rust_files(str(root)):
                text = Path(path).read_text(encoding="utf-8")
                self.assertEqual(
                    check_layering.audit_hook_field_source(text, path), [], path
                )
        for root in (SRC_ROOT, FIXTURE_ROOT):
            paths = check_layering.rust_files(str(root))
            self.assertTrue(
                check_layering.is_product_tree(paths, str(root)), root
            )
            test_modules = check_layering.test_only_module_files(paths)
            for path in paths:
                if os.path.normpath(path) in test_modules:
                    continue
                text = Path(path).read_text(encoding="utf-8")
                self.assertEqual(
                    check_layering.audit_hook_field_source(text, path), [], path
                )


class TestPlatformLoggingRule(unittest.TestCase):
    """`logging-macro` follows the moved leaves into the platform crate.

    F-13 (#124) moved `factory_reset` and `diagnostics` out of `rust/src`, so the
    firmware subsystem rows can no longer see them. The rule selects them by
    module path, and must not spread to the platform modules that legitimately
    log.
    """

    def _audit(self, relative: str, text: str) -> list:
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        root = Path(tmp.name) / "tlsr8266-platform" / "src"
        path = _write(root / relative, text)
        violations, _ = check_layering.audit_universal(
            [str(path)], str(root), crate_name="tlsr8266-platform"
        )
        return violations

    def test_leaf_modules_may_not_log(self) -> None:
        for relative in (
            "factory_reset/mod.rs",
            "factory_reset/fsm.rs",
            "diagnostics/rtt.rs",
            "diagnostics/mod.rs",
        ):
            with self.subTest(module=relative):
                violations = self._audit(
                    relative, _lines('pub fn f() { uprintln!("x"); }')
                )
                self.assertEqual(
                    [item.rule for item in violations], ["logging-macro"], relative
                )

    def test_runtime_and_logging_modules_may_log(self) -> None:
        # Controls: the boot-abort line and the drop reporter are output
        # contracts, and `logging` owns the macros themselves.
        for relative in ("runtime/drops.rs", "runtime/mod.rs", "logging/mod.rs"):
            with self.subTest(module=relative):
                violations = self._audit(
                    relative, _lines('pub fn f() { uprintln!("x"); }')
                )
                self.assertEqual(violations, [], relative)

    def test_test_code_in_a_leaf_module_is_exempt(self) -> None:
        violations = self._audit(
            "factory_reset/mod.rs",
            _lines(
                "pub fn f() {}",
                "#[cfg(test)]",
                "mod tests {",
                '    fn t() { uprintln!("x"); }',
                "}",
            ),
        )
        self.assertEqual(violations, [])


class TestOtaPurityRule(_TempSrcTree):
    """`rust/src/ota/**` production code may not name the layers above it."""

    def test_sibling_import_is_rejected(self) -> None:
        path = self.write_src(
            "ota/mod.rs", _lines("use crate::app::set_ota_hooks;")
        )
        out = self.assert_violations("1: ota-upward-dep: crate::app")
        self.assertEqual(out.splitlines()[0], f"{path}:1: ota-upward-dep: crate::app")

    def test_qualified_light_path_is_rejected(self) -> None:
        # Not an import: the rule reads every `crate::` reference, so a
        # fully-qualified call cannot dodge it.
        self.write_src(
            "ota/mod.rs",
            _lines("pub fn f() { crate::light::set_brightness(1); }"),
        )
        self.assert_violations("1: ota-upward-dep: crate::light")

    def test_tlsr8266_pac_import_is_rejected(self) -> None:
        self.write_src("ota/mod.rs", _lines("use tlsr8266_pac::fake_mmio::FakeMmio;"))
        self.assert_violations("1: ota-forbidden-crate: tlsr8266_pac")

    def test_tlsr8266_radio_import_is_rejected(self) -> None:
        self.write_src("ota/mod.rs", _lines("use tlsr8266_radio::rf::init;"))
        self.assert_violations("1: ota-forbidden-crate: tlsr8266_radio")

    def test_a_pac_call_without_an_import_is_rejected(self) -> None:
        # The row bans the crate root, not the `use` statement: a fully
        # qualified call reaches the same registers.
        self.write_src(
            "ota/mod.rs",
            _lines("pub fn poke() { tlsr8266_pac::write_reg8(0x8000, 1); }"),
        )
        self.assert_violations("1: ota-forbidden-crate: tlsr8266_pac")

    def test_a_use_inside_a_block_is_rejected(self) -> None:
        # `_IMPORT_RE` is line-anchored, so a `use` after `{` used to be
        # invisible; the reference scan does not care where the name sits.
        self.write_src(
            "ota/mod.rs",
            _lines("pub fn poke() { use tlsr8266_pac::gpio; gpio::x(); }"),
        )
        self.assert_violations("1: ota-forbidden-crate: tlsr8266_pac")

    def test_two_supers_from_a_child_module_reach_the_crate_root(self) -> None:
        # `ota/fsm.rs` is `ota::fsm`, so two hops still land on the crate root;
        # this is legal Rust the gate used to reject.
        self.write_src("ota/fsm.rs", _lines("use super::super::config::VENDOR_ID;"))
        self.assert_clean()

    def test_every_forbidden_module_is_rejected(self) -> None:
        banned = sorted(check_layering.SUBSYSTEM_PURITY["ota"][0])
        for module in banned:
            with self.subTest(module=module):
                _write(
                    self.src_root / "ota" / f"{module}.rs",
                    _lines(f"use crate::{module}::thing;"),
                )
        out = self.assert_violations(*[f"crate::{m}" for m in banned])
        self.assertEqual(len(out.splitlines()), len(banned))

    def test_downward_and_internal_imports_are_accepted(self) -> None:
        self.write_src(
            "ota/mod.rs",
            _lines(
                "use core::sync::atomic::Ordering;",
                "use critical_section;",
                "use mesh_protocol::mesh_types::OtaState;",
                "use tlsr8266_hal::flash::read_flash;",
                "use crate::config::VENDOR_ID;",
                "use crate::ota::fsm::OtaChunkDecision;",
                "use super::fsm::evaluate_chunk;",
            ),
        )
        self.assert_clean()

    def test_forbidden_import_inside_cfg_test_is_accepted(self) -> None:
        # A raw text grep would fail this file: the fake MMIO lives in a test
        # module, and a test may legitimately stand the layers in.
        self.write_src(
            "ota/mod.rs",
            _lines(
                "pub fn production() {}",
                "",
                "#[cfg(test)]",
                "mod tests {",
                "    use crate::app::set_ota_hooks;",
                "    use tlsr8266_pac::fake_mmio::FakeMmio;",
                "}",
            ),
        )
        self.assert_clean()

    def test_logging_macro_is_rejected(self) -> None:
        self.write_src(
            "ota/fsm.rs",
            _lines('pub fn f() { uprintln!("ota"); }'),
        )
        self.assert_violations("1: logging-macro: uprintln!")

    def test_a_nested_module_still_belongs_to_the_row(self) -> None:
        # A subdirectory must not let a module escape its subsystem's row.
        self.write_src(
            "ota/sub/chunk.rs", _lines("use crate::app::set_ota_hooks;")
        )
        self.assert_violations("1: ota-upward-dep: crate::app")

    def test_rule_is_scoped_to_the_ota_directory(self) -> None:
        # Control: the same import one directory up is production code but not
        # `ota` code, so the purity and logging rules leave it alone.
        self.write_src("config.rs", _lines("use tlsr8266_pac::write_reg8;"))
        self.assert_clean()


class TestLightPurityRule(_TempSrcTree):
    """`rust/src/light/**` production code may not name the layers above it."""

    def test_uart_import_is_rejected(self) -> None:
        path = self.write_src(
            "light/mod.rs", _lines("use crate::uart::send_message;")
        )
        out = self.assert_violations("1: light-upward-dep: crate::uart")
        self.assertEqual(
            out.splitlines()[0], f"{path}:1: light-upward-dep: crate::uart"
        )

    def test_super_import_is_the_same_upward_dep(self) -> None:
        # `super::uart` from `light/mod.rs` *is* `crate::uart`, and the report
        # names the resolved module, not the spelling that reached it.
        self.write_src("light/mod.rs", _lines("use super::uart::started;"))
        out = self.assert_violations("1: light-upward-dep: crate::uart")
        self.assertNotIn("super::", out)

    def test_super_call_without_a_use_is_the_same_upward_dep(self) -> None:
        # The relative spelling is an expression path here, not an import: the
        # resolution reads every `super::` chain, so `super::uart::send()`
        # cannot dodge the rule by skipping the `use`.
        path = self.write_src(
            "light/mod.rs", _lines("pub fn f() { super::uart::send(); }")
        )
        out = self.assert_violations("1: light-upward-dep: crate::uart")
        self.assertEqual(
            out.splitlines(), [f"{path}:1: light-upward-dep: crate::uart"]
        )

    def test_super_use_and_super_call_report_each_occurrence_once(self) -> None:
        # Both spellings resolve to the same name, and each occurrence gets
        # exactly one violation: never a duplicate, never a silent second form.
        path = self.write_src(
            "light/mod.rs",
            _lines(
                "use super::uart::started;",
                "pub fn f() { super::uart::send(); }",
            ),
        )
        out = self.assert_violations("1: light-upward-dep", "2: light-upward-dep")
        self.assertEqual(
            out.splitlines(),
            [
                f"{path}:1: light-upward-dep: crate::uart",
                f"{path}:2: light-upward-dep: crate::uart",
            ],
        )

    def test_a_super_chain_inside_a_use_group_is_reported_once(self) -> None:
        # `iter_imports` composes the brace group and `super-escape` judges the
        # composed chain; the expression-path scan must stay out of the use
        # tree and not re-read the same chain as a second finding.
        self.write_src(
            "light/mod.rs",
            _lines("use super::{", "    super::uart::started,", "};"),
        )
        out = self.assert_violations("super-escape")
        self.assertEqual(len(out.splitlines()), 1)

    def test_inline_mod_super_chain_is_judged_by_the_file_scope(self) -> None:
        # Known limitation, pinned: the `super` model is per file, so a chain
        # inside an inline `mod` is resolved against `light/mod.rs` rather than
        # `light::inner`.  It fails closed (reported, never silent), and no
        # shipped subsystem has a production inline `mod`.
        self.write_src(
            "light/mod.rs",
            _lines("mod inner { pub fn f() { super::uart::send(); } }"),
        )
        self.assert_violations("1: light-upward-dep: crate::uart")

    def test_crate_root_glob_is_rejected(self) -> None:
        # `use crate::*;` hands the whole root to the subsystem, so even a
        # qualified `uart::send()` becomes reachable without a path the row can
        # see.
        self.write_src(
            "light/mod.rs",
            _lines("use crate::*;", "pub fn f() { uart::send_message(); }"),
        )
        self.assert_violations("1: light-glob-import: crate::*")

    def test_super_glob_that_reaches_the_crate_root_is_rejected(self) -> None:
        # One hop from `light/mod.rs` lands on the crate root, so this is the
        # same glob as `use crate::*;` spelled relatively.
        self.write_src("light/mod.rs", _lines("use super::*;"))
        self.assert_violations("1: light-glob-import: crate::*")

    def test_glob_of_a_deeper_module_is_accepted(self) -> None:
        # A glob of the subsystem's own module reaches nothing above it.
        self.write_src(
            "light/mod.rs",
            _lines("use crate::light::*;", "use super::transitions::*;"),
        )
        self.assert_clean()

    def test_leading_colons_pac_path_is_rejected(self) -> None:
        # The absolute-path form is not a `use crate::` import and used to slip
        # past the import-only scan.
        self.write_src("light/mod.rs", _lines("use ::tlsr8266_pac::BIT;"))
        self.assert_violations("1: light-forbidden-crate: tlsr8266_pac")

    def test_qualified_sibling_path_is_rejected(self) -> None:
        # `factory_reset` is a sibling subsystem: a fully-qualified call must not
        # dodge the rule.
        self.write_src(
            "light/transitions.rs",
            _lines("pub fn f() { crate::factory_reset::erase_config_sectors(); }"),
        )
        self.assert_violations("1: light-upward-dep: crate::factory_reset")

    def test_tlsr8266_pac_import_is_rejected(self) -> None:
        self.write_src(
            "light/transitions.rs", _lines("use tlsr8266_pac::fake_mmio::FakeMmio;")
        )
        self.assert_violations("1: light-forbidden-crate: tlsr8266_pac")

    def test_tlsr8266_radio_import_is_rejected(self) -> None:
        self.write_src("light/transitions.rs", _lines("use tlsr8266_radio::rf::init;"))
        self.assert_violations("1: light-forbidden-crate: tlsr8266_radio")

    def test_every_forbidden_module_is_rejected(self) -> None:
        banned = sorted(check_layering.SUBSYSTEM_PURITY["light"][0])
        for module in banned:
            with self.subTest(module=module):
                _write(
                    self.src_root / "light" / f"{module}.rs",
                    _lines(f"use crate::{module}::thing;"),
                )
        out = self.assert_violations(*[f"crate::{m}" for m in banned])
        self.assertEqual(len(out.splitlines()), len(banned))

    def test_downward_and_internal_imports_are_accepted(self) -> None:
        self.write_src(
            "light/mod.rs",
            _lines(
                "use core::cmp::min;",
                "use critical_section;",
                "use fixed::types::I16F16;",
                "use mesh_protocol::mesh_types::LGT_CMD_LIGHT_ONOFF;",
                "use tlsr8266_hal::drivers::pwm::pwm_set_cmp;",
                "use crate::config::VENDOR_ID;",
                "use super::transitions::LIGHT_HW;",
                "use transitions::dispatch_message;",
            ),
        )
        self.assert_clean()

    def test_logging_macro_is_allowed_in_the_lamp(self) -> None:
        # The lamp publishes state through a hook and the logging-macro rule
        # bans only the leaf subsystems, so `uprintln!` from here is legal.
        self.write_src(
            "light/effects.rs",
            _lines('pub fn f() { uprintln!("l"); }'),
        )
        self.assert_clean()

    def test_forbidden_import_inside_cfg_test_is_accepted(self) -> None:
        self.write_src(
            "light/effects.rs",
            _lines(
                "pub fn production() {}",
                "",
                "#[cfg(test)]",
                "mod tests {",
                "    use crate::uart::reset_for_test;",
                "    use tlsr8266_pac::fake_mmio::FakeMmio;",
                "}",
            ),
        )
        self.assert_clean()


class TestReservedPeripheralRule(_TempSrcTree):
    """Every non-test module of a product tree may not claim a reserved HAL unit."""

    def setUp(self) -> None:
        super().setUp()
        # The crate root's `entry!` expansion is what marks this tree as a
        # product; the rule then covers every non-test module, not a hand-listed
        # set of subsystem names.
        self.write_src("app.rs", _lines("pub fn boot() {}"))
        self.write_src(
            "lib.rs",
            _lines(
                "tlsr8266_platform::entry!(product = P, main = app::boot);",
            ),
        )

    def test_flash_write_from_the_lamp_is_rejected(self) -> None:
        # The lamp used to name the flash driver directly. Flash SPI is
        # radio/platform-reserved, so the sector store is the only way in.
        path = self.write_src(
            "light/transitions.rs",
            _lines(
                "use tlsr8266_hal::drivers::flash::flash_write_page;",
                "pub fn save() { let _ = flash_write_page(0, 1, core::ptr::null()); }",
            ),
        )
        out = self.assert_violations("1: reserved-peripheral")
        self.assertEqual(
            out.splitlines(),
            [
                f"{path}:1: reserved-peripheral: light may not name "
                "`flash::flash_write_page`: it belongs to a "
                "radio/platform-reserved peripheral"
            ],
        )

    def test_watchdog_clear_is_a_keepalive_not_a_claim(self) -> None:
        # Clearing the watchdog is what every main-loop pass must do; the
        # product's 6-second factory-reset blink legitimately needs it. Arming
        # the watchdog is the claim, and that is what the rule bans.
        self.write_src(
            "product/events.rs",
            _lines(
                "use tlsr8266_hal::mcu::watchdog::wd_clear;",
                "pub fn keepalive() { wd_clear(); }",
            ),
        )
        self.assert_clean()

        self.write_src(
            "product/events.rs",
            _lines("pub fn claim() { tlsr8266_hal::mcu::watchdog::wd_start(); }"),
        )
        self.assert_violations("1: reserved-peripheral: product may not name `watchdog::wd_start`")

    def test_spi_and_aes_are_banned_wholesale(self) -> None:
        # `spi::*` is every SPI entry point and `crypto::aes*` every AES routine,
        # not just the ones the tree happens to call today.
        self.write_src(
            "product/mesh.rs",
            _lines(
                "pub fn a() { tlsr8266_hal::drivers::spi::mspi_write(1); }",
                "pub fn b() { tlsr8266_hal::mcu::crypto::aes_att_encryption(&k, &s); }",
            ),
        )
        out = self.assert_violations(
            "1: reserved-peripheral: product may not name `spi::mspi_write`",
            "2: reserved-peripheral: product may not name `crypto::aes_att_encryption`",
        )
        self.assertEqual(len(out.splitlines()), 2)

    def test_tmr0_and_uart_bringup_are_rejected_in_the_composition_root(self) -> None:
        # `app.rs` is the product's own composition root; the platform runtime
        # owns TMR0 and the transport, so neither call may reappear here.
        self.write_src(
            "app.rs",
            _lines(
                "pub fn init() {",
                "    tlsr8266_hal::mcu::irq_i::irq_enable_tmr0();",
                "    tlsr8266_hal::mcu::timer::tmr0_configure_and_enable(1);",
                "    tlsr8266_platform::uart::init();",
                "}",
            ),
        )
        out = self.assert_violations(
            "2: reserved-peripheral: app may not name `irq_i::irq_enable_tmr0`",
            "3: reserved-peripheral: app may not name `timer::tmr0_configure_and_enable`",
            "4: reserved-peripheral: app may not name `uart::init`",
        )
        self.assertEqual(len(out.splitlines()), 3)

    def test_cfg_test_code_may_stand_the_hal_in(self) -> None:
        # A subsystem's own tests exercise the real HAL fakes; production code is
        # what the claim rule is about.
        self.write_src(
            "light/transitions.rs",
            _lines(
                "pub fn production() {}",
                "",
                "#[cfg(test)]",
                "mod tests {",
                "    use tlsr8266_hal::drivers::flash::fake_flash::FakeFlash;",
                "    fn seed() { let _ = tlsr8266_hal::drivers::flash::flash_read_page(0, 1, core::ptr::null_mut()); }",
                "}",
            ),
        )
        self.assert_clean()

    def test_a_resolved_test_module_body_is_exempt(self) -> None:
        # The lamp's `rust/src/wire_contract_tests/` is an external
        # `#[cfg(test)] mod` whose children are plain `mod name;` files beside
        # `mod.rs`; the whole tree is test code, exactly like an inline module.
        self.write_src(
            "lib.rs",
            _lines(
                "tlsr8266_platform::entry!(product = P, main = app::boot);",
                "",
                "#[cfg(test)]",
                "mod wire_contract_tests;",
            ),
        )
        self.write_src(
            "wire_contract_tests/mod.rs",
            _lines("mod persistence;"),
        )
        self.write_src(
            "wire_contract_tests/persistence.rs",
            _lines(
                "use tlsr8266_hal::drivers::flash::flash_write_page;",
                "pub fn seed() { let _ = flash_write_page(0, 1, core::ptr::null()); }",
            ),
        )
        self.assert_clean()

    def test_any_non_test_module_of_the_product_tree_is_scoped(self) -> None:
        # The rule follows the product boundary, not a module-name allowlist: a
        # new `board.rs` cannot claim a reserved unit either.
        path = self.write_src(
            "board.rs",
            _lines("use tlsr8266_hal::drivers::flash::flash_write_page;"),
        )
        out = self.assert_violations("1: reserved-peripheral: board may not name")
        self.assertEqual(len(out.splitlines()), 1)
        self.assertIn(f"{path}:1: reserved-peripheral", out)

    def test_a_tree_without_entry_is_not_a_product_tree(self) -> None:
        # A workspace crate may have its own `config.rs` and legitimately name
        # the flash driver; only a product tree is policed.
        (self.src_root / "lib.rs").unlink()
        self.write_src(
            "config/mod.rs",
            _lines("use tlsr8266_hal::drivers::flash::flash_erase_sector;"),
        )
        self.assert_clean()


class TestReservedPeripheralTable(unittest.TestCase):
    """The banned-entry list and the shipping product tree agree."""

    def test_every_listed_entry_point_is_matched(self) -> None:
        # A typo in a table entry would make that alternative dead, so each one
        # is exercised by its own canonical spelling.
        for point in check_layering.RESERVED_HAL_ENTRY_POINTS:
            module, item = point.split("::", 1)
            text = _lines(f"pub fn f() {{ {module}::{item}(); }}")
            with self.subTest(point=point):
                self.assertTrue(
                    check_layering._RESERVED_HAL_ENTRY_RE.search(text), point
                )
        for module in check_layering.RESERVED_HAL_ENTRY_MODULES:
            text = _lines(f"pub fn f() {{ {module}::anything(); }}")
            with self.subTest(module=module):
                self.assertTrue(
                    check_layering._RESERVED_HAL_ENTRY_RE.search(text), module
                )
        for prefix in check_layering.RESERVED_HAL_ENTRY_PREFIXES:
            module, item_prefix = prefix.split("::", 1)
            text = _lines(f"pub fn f() {{ {module}::{item_prefix}_thing(); }}")
            with self.subTest(prefix=prefix):
                self.assertTrue(
                    check_layering._RESERVED_HAL_ENTRY_RE.search(text), prefix
                )

    def test_watchdog_clear_is_not_banned(self) -> None:
        self.assertNotIn("watchdog::wd_clear", check_layering.RESERVED_HAL_ENTRY_POINTS)
        self.assertIsNone(
            check_layering._RESERVED_HAL_ENTRY_RE.search(
                _lines("pub fn f() { tlsr8266_hal::mcu::watchdog::wd_clear(); }")
            )
        )

    def test_the_product_trees_name_no_reserved_entry_point(self) -> None:
        for root in (SRC_ROOT, FIXTURE_ROOT):
            paths = check_layering.rust_files(str(root))
            self.assertTrue(check_layering.is_product_tree(paths, str(root)), root)
            test_modules = check_layering.test_only_module_files(paths)
            offenders = []
            for path in paths:
                if os.path.normpath(path) in test_modules:
                    continue
                module = check_layering._module_segments(path, str(root))
                owner = (
                    module[0]
                    if module
                    else check_layering._crate_name(str(root))
                )
                text = Path(path).read_text(encoding="utf-8")
                offenders.extend(
                    violation.render()
                    for violation in check_layering.audit_reserved_peripheral_source(
                        text, path, owner
                    )
                )
            self.assertEqual(offenders, [], root)


class TestUartPurityRule(_TempSrcTree):
    """`rust/src/uart/**` production code may not name `mesh` or a peer."""

    def test_mesh_import_is_rejected(self) -> None:
        path = self.write_src(
            "uart/mod.rs", _lines("use crate::mesh::send_mesh_message;")
        )
        out = self.assert_violations("1: uart-upward-dep: crate::mesh")
        self.assertEqual(
            out.splitlines()[0], f"{path}:1: uart-upward-dep: crate::mesh"
        )

    def test_light_import_is_rejected(self) -> None:
        self.write_src(
            "uart/protocol.rs",
            _lines("use crate::light::transitions::LIGHT_HW;"),
        )
        self.assert_violations("1: uart-upward-dep: crate::light")

    def test_super_mesh_import_is_rejected(self) -> None:
        self.write_src("uart/mod.rs", _lines("use super::mesh::is_online;"))
        self.assert_violations("1: uart-upward-dep: crate::mesh")

    def test_crate_root_glob_is_rejected(self) -> None:
        self.write_src(
            "uart/mod.rs",
            _lines("use crate::*;", "pub fn f() { mesh::is_online(); }"),
        )
        self.assert_violations("1: uart-glob-import: crate::*")

    def test_crate_root_glob_inside_a_function_body_is_rejected(self) -> None:
        # A `use` may begin a statement, not only a line: a block-local glob is
        # the same crate-root glob and used to be invisible to the import scan.
        self.write_src(
            "uart/mod.rs",
            _lines("pub fn f() { use crate::*; mesh::is_online(); }"),
        )
        self.assert_violations("1: uart-glob-import: crate::*")

    def test_crate_root_glob_after_a_statement_is_rejected(self) -> None:
        # The second statement position: after a `;`, so the glob starts
        # mid-line rather than right after the block's `{`.
        self.write_src(
            "uart/mod.rs",
            _lines("pub fn f() { let _ = 1; use super::*; }"),
        )
        self.assert_violations("1: uart-glob-import: crate::*")

    def test_glob_of_a_deeper_module_inside_a_function_body_is_accepted(
        self,
    ) -> None:
        # A glob of the subsystem's own subtree reaches nothing above it, so the
        # wider statement detection must not turn every block-local glob red.
        self.write_src(
            "uart/mod.rs",
            _lines(
                "pub fn f() {",
                "    use crate::uart::protocol::*;",
                "    use super::protocol::*;",
                "}",
            ),
        )
        self.assert_clean()

    def test_tlsr8266_pac_import_is_rejected(self) -> None:
        self.write_src("uart/mod.rs", _lines("use tlsr8266_pac::fake_mmio::FakeMmio;"))
        self.assert_violations("1: uart-forbidden-crate: tlsr8266_pac")

    def test_every_forbidden_module_is_rejected(self) -> None:
        banned = sorted(check_layering.SUBSYSTEM_PURITY["uart"][0])
        for module in banned:
            with self.subTest(module=module):
                _write(
                    self.src_root / "uart" / f"{module}.rs",
                    _lines(f"use crate::{module}::thing;"),
                )
        out = self.assert_violations(*[f"crate::{m}" for m in banned])
        self.assertEqual(len(out.splitlines()), len(banned))

    def test_unlisted_sibling_and_the_hal_are_accepted(self) -> None:
        # `config` is absent from the uart row, so naming it and the HAL it
        # drives is the legal downward direction.
        self.write_src(
            "uart/mod.rs",
            _lines(
                "use core::fmt::Write;",
                "use critical_section;",
                "use mesh_protocol::uart::UartData;",
                "use tlsr8266_hal::drivers::uart::UartDriver;",
                "use crate::config::VENDOR_ID;",
                "pub fn f() { uprintln!(\"uart\"); }",
                "use protocol::decode_command;",
            ),
        )
        self.assert_clean()


class TestProductPurityRule(_TempSrcTree):
    """`rust/src/product/**` production code may not name the layers above it."""

    def test_uart_import_is_rejected(self) -> None:
        path = self.write_src(
            "product/mod.rs", _lines("use crate::uart::send_message;")
        )
        out = self.assert_violations("1: product-upward-dep: crate::uart")
        self.assertEqual(
            out.splitlines()[0], f"{path}:1: product-upward-dep: crate::uart"
        )

    def test_mesh_import_is_rejected(self) -> None:
        # The mesh runtime lives in the platform crate; a product may not grow
        # its own edge back to the firmware mesh module.
        self.write_src(
            "product/mesh.rs", _lines("pub fn f() { crate::mesh::send_mesh_message(); }")
        )
        self.assert_violations("1: product-upward-dep: crate::mesh")

    def test_tlsr8266_pac_import_is_rejected(self) -> None:
        self.write_src("product/mod.rs", _lines("use tlsr8266_pac::fake_mmio::FakeMmio;"))
        self.assert_violations("1: product-forbidden-crate: tlsr8266_pac")

    def test_tlsr8266_radio_is_allowed(self) -> None:
        # The product hands platform events to the radio; it is the only row
        # whose forbidden-crate set omits `tlsr8266_radio`.
        self.write_src(
            "product/mod.rs",
            _lines(
                "use tlsr8266_radio::types::PKT_VAL_MAC_APP_TTC;",
                "use tlsr8266_hal::mcu::clock::clock_time;",
                "use crate::config::VENDOR_ID;",
                "pub fn f() { uprintln!(\"product\"); }",
            ),
        )
        self.assert_clean()

    def test_super_unlisted_sibling_call_is_allowed(self) -> None:
        # Control for the expression-path scan: `config` is absent from the
        # product row, so `super::config::x()` in `product/mod.rs` is
        # `crate::config` and stays legal in either spelling.
        self.write_src("product/mod.rs", _lines("pub fn f() { super::config::x(); }"))
        self.assert_clean()

    def test_every_forbidden_module_is_rejected(self) -> None:
        banned = sorted(check_layering.SUBSYSTEM_PURITY["product"][0])
        for module in banned:
            with self.subTest(module=module):
                _write(
                    self.src_root / "product" / f"{module}.rs",
                    _lines(f"use crate::{module}::thing;"),
                )
        out = self.assert_violations(*[f"crate::{m}" for m in banned])
        self.assertEqual(len(out.splitlines()), len(banned))

    def test_composition_root_and_the_isr_layer_are_rejected(self) -> None:
        # The composition root and the ISR layer sit above the product; both
        # names must be in the row, or the claim is a comment.
        self.write_src(
            "product/mod.rs",
            _lines(
                "pub fn f() { crate::app::rf_link_data_callback(); }",
                "pub fn g() { crate::irq::handler(); }",
            ),
        )
        self.assert_violations(
            "1: product-upward-dep: crate::app", "2: product-upward-dep: crate::irq"
        )
        self.assertLessEqual(
            {"app", "irq"}, set(check_layering.SUBSYSTEM_PURITY["product"][0])
        )

    def test_forbidden_import_inside_cfg_test_is_accepted(self) -> None:
        self.write_src(
            "product/mod.rs",
            _lines(
                "pub fn production() {}",
                "",
                "#[cfg(test)]",
                "mod tests {",
                "    use crate::uart::UART_HW;",
                "    use tlsr8266_pac::fake_mmio::FakeMmio;",
                "}",
            ),
        )
        self.assert_clean()


class TestSubsystemPurityTable(unittest.TestCase):
    """The per-subsystem purity table is the single source of every row."""

    def test_table_is_exactly_the_issue_sets(self) -> None:
        # The normative table, pinned literally: widening or narrowing a row is
        # a deliberate act that has to change this test too.
        expected = {
            "ota": (
                {
                    "diagnostics",
                    "logging",
                    "factory_reset",
                    "light",
                    "uart",
                    "mesh",
                    "app",
                    "irq",
                },
                {"tlsr8266_pac", "tlsr8266_radio"},
            ),
            "light": (
                {
                    "diagnostics",
                    "factory_reset",
                    "ota",
                    "product",
                    "uart",
                    "mesh",
                    "app",
                    "irq",
                },
                {"tlsr8266_pac", "tlsr8266_radio"},
            ),
            "product": (
                {"diagnostics", "factory_reset", "ota", "uart", "mesh", "app", "irq"},
                {"tlsr8266_pac"},
            ),
            "uart": (
                {"diagnostics", "factory_reset", "ota", "light", "mesh", "app", "irq"},
                {"tlsr8266_pac", "tlsr8266_radio"},
            ),
        }
        actual = {
            name: (set(modules), set(crates))
            for name, (modules, crates) in check_layering.SUBSYSTEM_PURITY.items()
        }
        self.assertEqual(actual, expected)

    def test_factory_reset_is_no_longer_a_firmware_subsystem(self) -> None:
        # F-13 (#124) moved the whole factory-reset policy into
        # `tlsr8266-platform::factory_reset`, so `rust/src/factory_reset` is
        # gone and has no row.  It must stay a forbidden sibling for every row
        # that used to police it, or a re-created module could become an upward
        # edge unnoticed.
        self.assertNotIn("factory_reset", check_layering.SUBSYSTEM_PURITY)
        self.assertNotIn(
            "factory_reset", check_layering.subsystem_roots(str(SRC_ROOT))
        )
        for name in ("ota", "light", "product", "uart"):
            with self.subTest(row=name):
                self.assertIn(
                    "factory_reset", check_layering.SUBSYSTEM_PURITY[name][0]
                )

    def test_no_row_forbids_its_own_name(self) -> None:
        # A row lists siblings and layers *above* the subsystem.  Adding the
        # subsystem's own name would ban its own intra-module paths.
        for name, (modules, _crates) in check_layering.SUBSYSTEM_PURITY.items():
            with self.subTest(row=name):
                self.assertNotIn(name, modules)

    def test_every_row_bans_the_pac(self) -> None:
        for name, (_modules, crates) in check_layering.SUBSYSTEM_PURITY.items():
            with self.subTest(row=name):
                self.assertIn("tlsr8266_pac", crates)

    def test_only_the_product_row_allows_the_radio_crate(self) -> None:
        allowed = {
            name
            for name, (_modules, crates) in check_layering.SUBSYSTEM_PURITY.items()
            if "tlsr8266_radio" not in crates
        }
        self.assertEqual(allowed, {"product"})

    def test_logging_is_allowed_in_the_rows_that_omit_it(self) -> None:
        allowed = {
            name
            for name, (modules, _crates) in check_layering.SUBSYSTEM_PURITY.items()
            if "logging" not in modules
        }
        # The lamp, the product adapter and the retired uart row may log; the
        # rest sit below the transport and forbid it.
        self.assertEqual(allowed, {"light", "product", "uart"})

    def test_logging_macro_bans_only_the_leaf_subsystems(self) -> None:
        self.assertEqual(
            check_layering.LOGGING_MACRO_FORBIDDEN_SUBSYSTEMS,
            frozenset({"ota"}),
        )
        for subsystem in check_layering.LOGGING_MACRO_FORBIDDEN_SUBSYSTEMS:
            self.assertIn(subsystem, check_layering.SUBSYSTEM_PURITY)

    def test_no_row_resolves_to_a_module_file(self) -> None:
        # `diagnostics` and `logging` were the only single-file subsystems; both
        # moved into `tlsr8266-platform` in F-13 (#124), so every remaining row
        # is a directory.
        self.assertEqual(check_layering.SUBSYSTEM_ROOT_OVERRIDES, {})
        roots = check_layering.subsystem_roots("/src")
        self.assertEqual(roots["uart"], os.path.join("/src", "uart"))
        self.assertEqual(roots["product"], os.path.join("/src", "product"))
        self.assertEqual(
            check_layering._subsystem_of("/src/uart/mod.rs", roots), "uart"
        )
        self.assertIsNone(check_layering._subsystem_of("/src/app.rs", roots))


class TestAppPacRule(_TempSrcTree):
    """The composition root and its ISR layer may not reference the PAC."""

    def test_app_reference_is_rejected(self) -> None:
        path = self.write_src(
            "app.rs",
            _lines("pub fn f() { tlsr8266_pac::write_reg8(0x408, 1); }"),
        )
        out = self.assert_violations("1: app-pac: tlsr8266_pac")
        self.assertEqual(out.splitlines()[0], f"{path}:1: app-pac: tlsr8266_pac")

    def test_irq_import_is_rejected(self) -> None:
        self.write_src(
            "irq.rs", _lines("use tlsr8266_pac::REG_IRQ_SRC;")
        )
        self.assert_violations("1: app-pac: tlsr8266_pac")

    def test_a_reference_that_is_not_a_use_is_still_rejected(self) -> None:
        # The rule is a reference check: a fully-qualified constant expression
        # must not slip past it.
        self.write_src(
            "irq.rs",
            _lines("pub fn f() { let _ = 0x630 | tlsr8266_pac::REG_BASE_ADDR; }"),
        )
        self.assert_violations("1: app-pac: tlsr8266_pac")

    def test_the_rule_is_scoped_to_app_and_irq(self) -> None:
        self.write_src("config.rs", _lines("use tlsr8266_pac::REG_BASE_ADDR;"))
        self.assert_clean()

    def test_test_only_pac_use_is_exempt(self) -> None:
        # `app.rs`'s own tests stand `FakeMmio` in for the register block.
        self.write_src(
            "app.rs",
            _lines(
                "pub fn production() {}",
                "",
                "#[cfg(test)]",
                "mod tests {",
                "    use tlsr8266_pac::fake_mmio::FakeMmio;",
                "}",
            ),
        )
        self.assert_clean()


class TestStateRemovedRule(_TempSrcTree):
    """`crate::state` is gone: any reference fails, tests included."""

    def test_crate_state_reference_fails(self) -> None:
        path = self.write_src("x.rs", _lines("use crate::state::PairState;"))
        out = self.assert_violations("1: state-removed: crate::state")
        self.assertEqual(out.splitlines()[0], f"{path}:1: state-removed: crate::state")

    def test_whitespace_around_the_path_separator_fails(self) -> None:
        # `::` is whitespace-insensitive to the lexer.  A crate alias needs no
        # rule: `c::state` is a compile error once the module is deleted.
        self.write_src("x.rs", _lines("use crate :: state :: X;"))
        self.assert_violations("1: state-removed: crate::state")

    def test_crate_state_inside_cfg_test_also_fails(self) -> None:
        # The rule reads the raw file: test modules import the deleted module
        # too, so the test mask must not hide it.
        self.write_src(
            "x.rs",
            _lines(
                "pub fn f() {}",
                "",
                "#[cfg(test)]",
                "mod tests {",
                "    use crate::state::PAIR_LOGIN_OK;",
                "}",
            ),
        )
        self.assert_violations("5: state-removed: crate::state")

    def test_other_root_modules_are_legal(self) -> None:
        self.write_src(
            "x.rs",
            _lines("use crate::config::VENDOR_ID;", "use crate::BIT;"),
        )
        self.assert_clean()


class TestStaticMutRule(_TempSrcTree):
    """Production `static mut` items are banned; references are not items."""

    def test_static_mut_item_fails(self) -> None:
        self.write_src("x.rs", _lines("static mut X: u8 = 0;"))
        self.assert_violations("1: static-mut: static mut X")

    def test_pub_crate_static_mut_item_fails(self) -> None:
        self.write_src("x.rs", _lines("pub(crate) static mut X: u8 = 0;"))
        self.assert_violations("1: static-mut: static mut X")

    def test_static_mut_split_across_lines_fails(self) -> None:
        # Whitespace is not a token boundary: `static`, `mut` and the name may
        # each start on a new line, and `cargo fmt` does not run over
        # `#[rustfmt::skip]` code.
        self.write_src("a.rs", _lines("pub static", "    mut X: u32 = 0;"))
        self.write_src("b.rs", _lines("pub static mut", "    Y: u32 = 0;"))
        out = self.assert_violations("1: static-mut: static mut X")
        self.assertIn("b.rs:1: static-mut: static mut Y", out)
        # The reported snippet is normalised to one line even though the item
        # is not: a violation line must stay readable in a CI log.
        self.assertEqual(len(out.splitlines()), 2, out)

    def test_static_mut_reference_forms_are_legal(self) -> None:
        self.write_src(
            "executor.rs",
            _lines(
                "pub fn run(&'static mut self, init: u32) {",
                "    let _ = init;",
                "}",
            ),
        )
        self.write_src(
            "attribute.rs",
            _lines(
                "pub fn get_g_attributes() -> &'static mut [AttributeT; 29] {",
                "    todo!()",
                "}",
            ),
        )
        self.assert_clean()

    def test_cfg_test_static_mut_is_ignored(self) -> None:
        self.write_src(
            "x.rs",
            _lines(
                "pub fn production() {}",
                "",
                "#[cfg(test)]",
                "pub static mut SCRATCH: u32 = 0;",
            ),
        )
        self.assert_clean()

    def test_struct_field_cfg_test_does_not_hide_a_following_static_mut(self) -> None:
        # H-1: the field attribute used to mask everything up to the next brace
        # block, so a production `static mut` in that position was invisible.
        self.write_src(
            "x.rs",
            _lines(
                "pub struct S {",
                "    #[cfg(test)]",
                "    locked: u8,",
                "}",
                "",
                "pub static mut HIDDEN: u8 = 0;",
            ),
        )
        self.assert_violations("6: static-mut: static mut HIDDEN")

    def test_inline_attribute_static_mut_fails(self) -> None:
        # M-4: an attribute on the item's own line used to defeat the anchor.
        self.write_src(
            "x.rs",
            _lines('#[link_section = ".data"] pub static mut X: u8 = 0;'),
        )
        self.assert_violations("1: static-mut: static mut X")

    def test_static_mut_inside_a_macro_body_fails(self) -> None:
        # M-6: a single-line macro body used to defeat the line anchor.
        self.write_src(
            "x.rs",
            _lines("macro_rules! m { () => { pub static mut X: u8 = 0; } }"),
        )
        self.assert_violations("1: static-mut: static mut X")

    def test_cfg_test_field_inside_a_test_module_is_ignored(self) -> None:
        self.write_src(
            "x.rs",
            _lines(
                "pub fn production() {}",
                "",
                "#[cfg(test)]",
                "mod tests {",
                "    struct S {",
                "        #[cfg(test)]",
                "        scratch: u8,",
                "    }",
                "    fn helper() {",
                "        #[cfg(test)]",
                "        static mut SCRATCH: u32 = 0;",
                "    }",
                "}",
            ),
        )
        self.assert_clean()


class TestUndocumentedUnsafeRule(_TempSrcTree):
    """Every production `unsafe` needs `// SAFETY:` directly above it."""

    def test_documented_sites_pass(self) -> None:
        self.write_src(
            "x.rs",
            _lines(
                "// SAFETY: caller guarantees `ptr` points at one valid u8.",
                "pub unsafe fn read(ptr: *const u8) -> u8 {",
                "    // SAFETY: same contract as the caller.",
                "    unsafe { *ptr }",
                "}",
            ),
        )
        self.assert_clean()

    def test_undocumented_unsafe_fails(self) -> None:
        self.write_src("x.rs", _lines("pub unsafe fn f() {}"))
        self.assert_violations(
            "1: undocumented-unsafe: no `// SAFETY:` comment directly above"
        )

    def test_cfg_test_safety_comment_does_not_launder_production_unsafe(self) -> None:
        self.write_src(
            "x.rs",
            _lines(
                "#[cfg(test)]",
                "mod tests {",
                "    // SAFETY: test-only justification.",
                "    unsafe fn helper() {}",
                "}",
                "",
                "pub unsafe fn production() {}",
            ),
        )
        out = self.assert_violations("7: undocumented-unsafe")
        self.assertEqual(len(out.splitlines()), 1)

    def test_unsafe_inside_cfg_test_is_ignored(self) -> None:
        self.write_src(
            "x.rs",
            _lines(
                "pub fn production() {}",
                "",
                "#[cfg(test)]",
                "mod tests {",
                "    unsafe fn helper() {}",
                "}",
            ),
        )
        self.assert_clean()

    def test_safety_comment_above_a_blank_line_does_not_count(self) -> None:
        self.write_src(
            "x.rs",
            _lines("// SAFETY: stale note.", "", "pub unsafe fn f() {}"),
        )
        self.assert_violations("3: undocumented-unsafe")

    def test_struct_field_cfg_test_does_not_hide_a_following_unsafe(self) -> None:
        # H-1, undocumented-unsafe half of the same defect.
        self.write_src(
            "x.rs",
            _lines(
                "pub struct S {",
                "    #[cfg(test)]",
                "    locked: u8,",
                "}",
                "",
                "pub unsafe fn hidden() {}",
            ),
        )
        self.assert_violations("6: undocumented-unsafe")

    def test_cfg_test_statement_does_not_hide_a_following_unsafe(self) -> None:
        self.write_src(
            "x.rs",
            _lines(
                "pub fn f() {",
                "    #[cfg(test)]",
                "    let deadline = 0u32;",
                "    unsafe {}",
                "}",
            ),
        )
        self.assert_violations("4: undocumented-unsafe")

    def test_cfg_test_field_before_documented_unsafe_impls_is_clean(self) -> None:
        # The shape the HAL's `sync.rs` once shipped: the attribute is on a
        # field, and both production `unsafe impl`s must stay visible *and*
        # documented.
        self.write_src(
            "x.rs",
            _lines(
                "pub struct CriticalSectionMutex<T: ?Sized> {",
                "    #[cfg(test)]",
                "    locked: AtomicBool,",
                "    data: UnsafeCell<T>,",
                "}",
                "",
                "// SAFETY: (4) `Send` wrapper.",
                "unsafe impl<T: ?Sized + Send> Send for CriticalSectionMutex<T> {}",
                "// SAFETY: (4) `Sync` wrapper.",
                "unsafe impl<T: ?Sized + Send> Sync for CriticalSectionMutex<T> {}",
            ),
        )
        self.assert_clean()


class TestUnsafeRatchet(unittest.TestCase):
    """The per-crate production `unsafe` ceiling is a one-way ratchet."""

    def _documented_sites(self, count: int) -> str:
        blocks = [
            f"// SAFETY: generated probe {index}.\nunsafe fn probe_{index}() {{}}"
            for index in range(count)
        ]
        return "\n".join(blocks) + "\n"

    def test_the_known_ceilings_are_pinned(self) -> None:
        # The known crates' ceilings are pinned here so a change to one is a
        # visible, deliberate edit.  Whole-workspace coverage (every discovered
        # shipping crate has a ceiling, and nothing else does) is asserted by
        # `test_ratchet_matches_shipping_tree`, so a new shipping crate's row
        # needs no edit here.
        known = {
            name: check_layering.MAX_PRODUCTION_UNSAFE_BY_CRATE.get(name)
            for name in SHIPPING_ROOTS.values()
        }
        self.assertEqual(
            known,
            {
                "tlsr8266_mesh": 0,
                "tlsr8266-pac": 6,
                "tlsr8266-hal": 20,
                "tlsr8266-radio": 2,
                "tlsr8266-platform": 26,
                "mesh-protocol": 45,
            },
        )

    def test_at_the_ceiling_passes(self) -> None:
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        root = Path(tmp.name) / "src"
        root.mkdir(parents=True)
        ceiling = check_layering.MAX_PRODUCTION_UNSAFE_BY_CRATE["tlsr8266_mesh"]
        _write(root / "budget.rs", self._documented_sites(ceiling))
        violations, total = check_layering.audit_universal(
            check_layering.rust_files(str(root)),
            str(root),
            crate_name="tlsr8266_mesh",
            enforce_budget=True,
        )
        self.assertEqual(violations, [])
        self.assertEqual(total, ceiling)

    def test_exceeding_the_ceiling_fails(self) -> None:
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        root = Path(tmp.name) / "src"
        root.mkdir(parents=True)
        ceiling = check_layering.MAX_PRODUCTION_UNSAFE_BY_CRATE["tlsr8266-pac"]
        _write(root / "budget.rs", self._documented_sites(ceiling + 1))
        violations, total = check_layering.audit_universal(
            check_layering.rust_files(str(root)),
            str(root),
            crate_name="tlsr8266-pac",
            enforce_budget=True,
        )
        self.assertEqual(total, ceiling + 1)
        self.assertEqual(
            [(item.rule, item.line) for item in violations],
            [("unsafe-budget", 0)],
        )
        message = violations[0].violation
        self.assertIn(f"{ceiling + 1} production unsafe tokens", message)
        self.assertIn(f"ceiling {ceiling} for tlsr8266-pac", message)
        # The advice must be right for an *added* site, which is the only way
        # this violation can fire: the one-way framing belongs in the map's
        # docstring, not in a message read in the opposite direction.
        self.assertIn(
            "remove unsafe, or justify and ratchet the map deliberately", message
        )
        self.assertNotIn("never raise it", message)
        # A budget belongs to the whole tree, not to a source line: the report
        # must not send a reader looking for line 0.
        rendered = violations[0].render()
        self.assertNotIn(":0:", rendered)
        self.assertIn(": unsafe-budget: ", rendered)

    def test_budget_is_off_for_an_explicit_root(self) -> None:
        # Hermetic fixtures must not be charged to a shipping ceiling: the CLI
        # passes `enforce_budget=False` whenever a root was named explicitly.
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        root = Path(tmp.name) / "src"
        root.mkdir(parents=True)
        _write(root / "budget.rs", self._documented_sites(100))
        violations, total = check_layering.audit_universal(
            check_layering.rust_files(str(root)), str(root), enforce_budget=False
        )
        self.assertEqual(violations, [])
        self.assertEqual(total, 100)

    def test_an_unknown_crate_with_a_budget_is_an_error(self) -> None:
        # Fail closed: a root without a ceiling must not be silently unbudgeted.
        with self.assertRaises(check_layering.GateError):
            check_layering.audit_universal(
                [], "/tmp/whatever/src", crate_name="no-such-crate", enforce_budget=True
            )


class TestHostOnlyUnsafeBudget(_TempSrcTree):
    """`#[cfg(not(target_os = "none"))]` code never reaches the firmware image.

    It is excluded from the numeric `unsafe-budget` only.  The SAFETY and
    `static mut` rules keep applying: host-only code is still real Rust in the
    audited tree and still compiled for host tests.
    """

    def _audit_file(self, *lines: str) -> tuple[list, int]:
        path = self.write_src("x.rs", _lines(*lines))
        return check_layering.audit_universal_source(
            path.read_text(encoding="utf-8"), str(path), module=("x",)
        )

    def test_host_only_item_is_excluded_from_the_budget(self) -> None:
        violations, total = self._audit_file(
            '#[cfg(not(target_os = "none"))]',
            "// SAFETY: (1) host-only probe.",
            "unsafe fn host_probe() {}",
            "// SAFETY: (1) production probe.",
            "unsafe fn production_probe() {}",
        )
        self.assertEqual(violations, [])
        self.assertEqual(total, 1)  # only the production site is charged

    def test_host_only_unsafe_without_safety_still_fails(self) -> None:
        violations, total = self._audit_file(
            '#[cfg(not(target_os = "none"))]',
            "unsafe fn host_probe() {}",
        )
        self.assertEqual(
            [(item.rule, item.line) for item in violations],
            [("undocumented-unsafe", 2)],
        )
        self.assertEqual(total, 0)  # excluded from the budget, not from SAFETY

    def test_host_only_unsafe_with_safety_raises_nothing(self) -> None:
        violations, total = self._audit_file(
            '#[cfg(not(target_os = "none"))]',
            "// SAFETY: (1) host-only probe.",
            "unsafe fn host_probe() {}",
        )
        self.assertEqual(violations, [])
        self.assertEqual(total, 0)

    def test_host_only_static_mut_is_still_reported(self) -> None:
        violations, total = self._audit_file(
            '#[cfg(not(target_os = "none"))]',
            "static mut HOST_SCRATCH: u8 = 0;",
        )
        self.assertEqual(
            [(item.rule, item.line, item.violation) for item in violations],
            [("static-mut", 2, "static mut HOST_SCRATCH")],
        )
        self.assertEqual(total, 0)

    def test_production_unsafe_is_still_counted(self) -> None:
        # Positive control for the exclusion above.
        violations, total = self._audit_file(
            "// SAFETY: (1) production probe.",
            "unsafe fn production_probe() {}",
            "",
            "// SAFETY: (1) second production probe.",
            "unsafe fn production_probe_two() {}",
        )
        self.assertEqual(violations, [])
        self.assertEqual(total, 2)

    def test_unsafe_impl_and_nested_unsafe_inside_a_host_only_item(self) -> None:
        violations, total = self._audit_file(
            '#[cfg(not(target_os = "none"))]',
            "mod host {",
            "    // SAFETY: (4) audited wrapper.",
            "    unsafe impl Send for Probe {}",
            "    // SAFETY: (1) raw pointer probe.",
            "    pub unsafe fn probe(p: *const u8) -> u8 {",
            "        // SAFETY: (2) same contract as the caller.",
            "        unsafe { *p }",
            "    }",
            "}",
            "// SAFETY: (1) production probe.",
            "unsafe fn production_probe() {}",
        )
        self.assertEqual(violations, [])
        self.assertEqual(total, 1)

    def test_annotation_shaped_host_only_block_stops_at_its_own_braces(self) -> None:
        # The host-only attribute here annotates a bare block, not an item, so
        # the extent is `_annotation_extent`'s job: stopping one block early
        # would hide the target branch below it from the budget.
        violations, total = self._audit_file(
            "pub fn probe(v: u8) -> u8 {",
            '    #[cfg(not(target_os = "none"))]',
            "    {",
            "        // SAFETY: (1) host-only branch.",
            "        unsafe { host_read(v) }",
            "    }",
            '    #[cfg(target_os = "none")]',
            "    {",
            "        // SAFETY: (1) target branch.",
            "        unsafe { read(v) }",
            "    }",
            "}",
        )
        self.assertEqual(violations, [])
        self.assertEqual(total, 1)  # the target branch is still firmware code

    def test_host_only_attribute_text_in_a_comment_does_not_strip_code(self) -> None:
        # The attribute is matched on the raw text because `mask_source` blanks
        # the `"none"` literal; the mask guard is what keeps a copy of it in a
        # comment from swallowing the production `unsafe` below.
        violations, total = self._audit_file(
            '// historically: #[cfg(not(target_os = "none"))]',
            "",
            "// SAFETY: (1) production probe.",
            "unsafe fn production_probe() {}",
        )
        self.assertEqual(violations, [])
        self.assertEqual(total, 1)

    def test_host_only_sites_are_not_charged_to_the_crate_ceiling(self) -> None:
        # Gate-level proof: more documented host-only `unsafe` sites than the
        # whole firmware ceiling must still pass, because none of them ship.
        ceiling = check_layering.MAX_PRODUCTION_UNSAFE_BY_CRATE["tlsr8266_mesh"]
        self.write_src(
            "host.rs",
            "\n".join(
                '#[cfg(not(target_os = "none"))]\n'
                f"// SAFETY: (1) generated host-only probe {index}.\n"
                f"unsafe fn host_probe_{index}() {{}}"
                for index in range(ceiling + 1)
            )
            + "\n",
        )
        violations, total = check_layering.audit_universal(
            check_layering.rust_files(str(self.src_root)),
            str(self.src_root),
            crate_name="tlsr8266_mesh",
            enforce_budget=True,
        )
        self.assertEqual(violations, [])
        self.assertEqual(total, 0)


class TestWorkspaceCrateUniversalRules(_TempSrcTree):
    """A workspace crate is audited like the firmware for `unsafe` invariants."""

    def test_static_mut_inside_the_crate_tree_fails(self) -> None:
        path = self.write_crate(
            "packet_types.rs", _lines("pub static mut SCRATCH: u8 = 0;")
        )
        out = self.assert_violations("1: static-mut: static mut SCRATCH")
        self.assertEqual(out.splitlines()[0], f"{path}:1: static-mut: static mut SCRATCH")

    def test_undocumented_unsafe_inside_the_crate_tree_fails(self) -> None:
        # The shipped `Packet`-union view shape, with the SAFETY comment lost.
        self.write_crate(
            "packet_types.rs",
            _lines(
                "impl Packet {",
                "    pub fn head(&self) -> &[u8; 10] {",
                "        unsafe { &self.head }",
                "    }",
                "}",
            ),
        )
        self.assert_violations("3: undocumented-unsafe")

    def test_audited_unsafe_impl_inside_the_crate_tree_passes(self) -> None:
        # The real crate ships documented `Pod`/`Zeroable` impls; they must pass.
        self.write_crate(
            "mesh_types.rs",
            _lines(
                "// SAFETY: (4) audited packed-wire view: all-zero bytes are valid.",
                "unsafe impl Zeroable for MeshNodeStValT {}",
            ),
        )
        self.assert_clean()

    def test_crate_ceiling_is_its_own(self) -> None:
        # The PA C ceiling is 6, not the firmware's 16: `enforce_budget` on a
        # crate root reads that crate's row.
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        crate = Path(tmp.name) / "tlsr8266-pac" / "src"
        crate.mkdir(parents=True)
        ceiling = check_layering.MAX_PRODUCTION_UNSAFE_BY_CRATE["tlsr8266-pac"]
        _write(
            crate / "lib.rs",
            "\n".join(
                f"// SAFETY: probe {index}.\nunsafe fn probe_{index}() {{}}"
                for index in range(ceiling + 1)
            )
            + "\n",
        )
        violations, total = check_layering.audit_universal(
            check_layering.rust_files(str(crate)),
            str(crate),
            enforce_budget=True,
        )
        self.assertEqual(total, ceiling + 1)
        self.assertEqual([item.rule for item in violations], ["unsafe-budget"])

    def test_crate_failure_is_labelled_with_its_own_root(self) -> None:
        self.write_crate("uart.rs", _lines("pub static mut SCRATCH: u8 = 0;"))
        code, out, err = self.run_gate()
        self.assertEqual(code, 1, out + err)
        self.assertIn("mesh-protocol audit FAILED: 1 violation(s)", err)
        self.assertNotIn("rust src audit FAILED", err)

    def test_clean_run_reports_both_universal_roots(self) -> None:
        code, out, err = self.run_gate()
        self.assertEqual(code, 0, out + err)
        self.assertIn(f"under {self.src_root}", out)
        self.assertIn(f"under {self.crate_root}", out)


class TestUniversalPassCli(_TempSrcTree):
    """Each universal root reports independently; a failure exits 1."""

    def test_universal_failure_exits_1(self) -> None:
        self.write_src("x.rs", _lines("static mut GLOBAL: u8 = 0;"))
        code, out, err = self.run_gate()
        self.assertEqual(code, 1, out + err)
        self.assertIn("static-mut", out)
        self.assertIn("rust src audit FAILED", err)

    def test_all_passes_clean_prints_one_summary_per_root(self) -> None:
        code, out, err = self.run_gate()
        self.assertEqual(code, 0, out + err)
        self.assertEqual(
            [line.split(":")[0] for line in out.splitlines()],
            ["rust src audit OK", "mesh-protocol audit OK"],
        )


class TestRepeatableCrateRoot(_TempSrcTree):
    """`--crate-root` may be repeated, and an explicit value audits only itself."""

    def test_both_explicit_crate_roots_are_audited(self) -> None:
        second = self.crate_root.parent.parent / "second-crate" / "src"
        _write(second / "lib.rs", _lines("pub static mut OTHER: u8 = 0;"))
        self.write_crate("lib.rs", _lines("pub static mut SCRATCH: u8 = 0;"))
        out, err = io.StringIO(), io.StringIO()
        with contextlib.redirect_stdout(out), contextlib.redirect_stderr(err):
            code = check_layering.main(
                [
                    "--src-root",
                    str(self.src_root),
                    "--crate-root",
                    str(self.crate_root),
                    "--crate-root",
                    str(second),
                ]
            )
        self.assertEqual(code, 1, out.getvalue() + err.getvalue())
        self.assertIn("static-mut: static mut SCRATCH", out.getvalue())
        self.assertIn("static-mut: static mut OTHER", out.getvalue())
        self.assertIn("mesh-protocol audit FAILED: 1 violation(s)", err.getvalue())
        self.assertIn("second-crate audit FAILED: 1 violation(s)", err.getvalue())

    def test_crate_root_alone_audits_only_that_crate(self) -> None:
        # The repeatable flag replaces the derived list: no implicit firmware
        # pass and no implicit workspace crate is read along with it.  The
        # banner names that third skipped pass too, so a copy-pasted invocation
        # cannot look green with the purity rows unexecuted.
        self.write_src("ota/mod.rs", _lines("use crate::app::App;"))
        out, err = io.StringIO(), io.StringIO()
        with contextlib.redirect_stdout(out), contextlib.redirect_stderr(err):
            code = check_layering.main(["--crate-root", str(self.crate_root)])
        self.assertEqual(code, 0, out.getvalue() + err.getvalue())
        self.assertIn(f"under {self.crate_root}", out.getvalue())
        self.assertNotIn("rust src audit", out.getvalue())
        self.assertNotIn("tlsr8266-pac audit", out.getvalue())
        self.assertNotIn("tlsr8266-hal audit", out.getvalue())
        self.assertNotIn("cargo dag OK", out.getvalue())
        # The planted firmware violation proves the skipped pass really is off.
        self.assertNotIn("ota-upward-dep", out.getvalue())
        self.assertEqual(
            out.getvalue().splitlines()[0],
            "hermetic mode: cargo DAG, unsafe ratchet and rust/src subsystem "
            "pass skipped",
        )


if __name__ == "__main__":
    unittest.main()
