#!/usr/bin/env python3
"""Tests for the BUILD_VERSION bump script and its ``VERSION_FILE`` argument.

Run from the repository root::

    python3 -m unittest discover -s sdk/tests -p 'test_increment_version.py' -v

Every test runs a copy of the script inside a disposable fake repository, so the
real ``rust/src/version.rs`` and ``rust/crates/fixture-product/src/version.rs``
are never mutated (both are asserted byte-identical on cleanup).
"""

from __future__ import annotations

import shutil
import subprocess
import tempfile
import unittest
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
SCRIPT = REPO_ROOT / "sdk" / "increment_version.sh"
REAL_VERSION_FILE = REPO_ROOT / "rust/src/version.rs"
FIXTURE_VERSION_FILE = REPO_ROOT / "rust/crates/fixture-product/src/version.rs"

VERSION_LINE = "pub const BUILD_VERSION: u32 = {version};\n"


class IncrementVersionTests(unittest.TestCase):
    def setUp(self) -> None:
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.real_before = REAL_VERSION_FILE.read_bytes()
        self.fixture_before = FIXTURE_VERSION_FILE.read_bytes()
        self.addCleanup(self._assert_real_files_untouched)

    def _assert_real_files_untouched(self) -> None:
        self.assertEqual(REAL_VERSION_FILE.read_bytes(), self.real_before)
        self.assertEqual(FIXTURE_VERSION_FILE.read_bytes(), self.fixture_before)

    def _fake_repo(self, version: int = 7) -> Path:
        """A minimal repository: a script copy plus the default version file."""
        repo = self.root / "repo"
        (repo / "sdk").mkdir(parents=True)
        shutil.copy2(SCRIPT, repo / "sdk/increment_version.sh")
        (repo / "rust/src").mkdir(parents=True)
        (repo / "rust/src/version.rs").write_text(
            VERSION_LINE.format(version=version), encoding="utf-8"
        )
        return repo

    def _run(self, repo: Path, *args: str) -> subprocess.CompletedProcess[str]:
        # Run from outside the repository: the script must resolve paths from
        # its own location, not from the caller's working directory.
        return subprocess.run(
            ["sh", str(repo / "sdk/increment_version.sh"), *args],
            cwd=self.root,
            capture_output=True,
            text=True,
            check=False,
        )

    def test_default_path_bumps_the_repo_version_file(self) -> None:
        repo = self._fake_repo(version=7)

        result = self._run(repo)

        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn("BUILD_VERSION: 7 -> 8", result.stdout)
        self.assertEqual(
            (repo / "rust/src/version.rs").read_text(encoding="utf-8"),
            VERSION_LINE.format(version=8),
        )

    def test_repo_relative_version_file_bumps_only_that_file(self) -> None:
        repo = self._fake_repo(version=7)
        custom = repo / "rust/crates/fixture-product/src/version.rs"
        custom.parent.mkdir(parents=True)
        custom.write_text(VERSION_LINE.format(version=41), encoding="utf-8")

        result = self._run(repo, "rust/crates/fixture-product/src/version.rs")

        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn("BUILD_VERSION: 41 -> 42", result.stdout)
        self.assertEqual(custom.read_text(encoding="utf-8"), VERSION_LINE.format(version=42))
        self.assertEqual(
            (repo / "rust/src/version.rs").read_text(encoding="utf-8"),
            VERSION_LINE.format(version=7),
        )

    def test_absolute_version_file_is_accepted(self) -> None:
        repo = self._fake_repo(version=7)
        custom = self.root / "elsewhere/version.rs"
        custom.parent.mkdir(parents=True)
        custom.write_text(VERSION_LINE.format(version=99), encoding="utf-8")

        result = self._run(repo, str(custom))

        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn("BUILD_VERSION: 99 -> 100", result.stdout)
        self.assertEqual(custom.read_text(encoding="utf-8"), VERSION_LINE.format(version=100))
        self.assertEqual(
            (repo / "rust/src/version.rs").read_text(encoding="utf-8"),
            VERSION_LINE.format(version=7),
        )

    def test_missing_build_version_line_exits_1(self) -> None:
        repo = self._fake_repo(version=7)
        broken = repo / "rust/src/broken.rs"
        broken.write_text("// no version here\n", encoding="utf-8")

        result = self._run(repo, "rust/src/broken.rs")

        self.assertEqual(result.returncode, 1)
        self.assertIn("BUILD_VERSION", result.stderr)
        self.assertIn("rust/src/broken.rs", result.stderr)
        self.assertEqual(broken.read_text(encoding="utf-8"), "// no version here\n")
        self.assertEqual(
            (repo / "rust/src/version.rs").read_text(encoding="utf-8"),
            VERSION_LINE.format(version=7),
        )

    def test_nonexistent_version_file_exits_1_with_its_path(self) -> None:
        # A typo'd path should fail with the script's own named-file hint, not a
        # tool-native `sed: can't read ...` and the wrong exit code.
        repo = self._fake_repo(version=7)

        result = self._run(repo, "rust/src/typo.rs")

        self.assertEqual(result.returncode, 1)
        self.assertIn("no such version file", result.stderr)
        self.assertIn("rust/src/typo.rs", result.stderr)
        self.assertNotIn("sed:", result.stderr)
        self.assertEqual(
            (repo / "rust/src/version.rs").read_text(encoding="utf-8"),
            VERSION_LINE.format(version=7),
        )

    def test_two_arguments_exit_2(self) -> None:
        repo = self._fake_repo(version=7)

        result = self._run(repo, "rust/src/version.rs", "extra")

        self.assertEqual(result.returncode, 2)
        self.assertIn("[VERSION_FILE]", result.stderr)
        self.assertEqual(
            (repo / "rust/src/version.rs").read_text(encoding="utf-8"),
            VERSION_LINE.format(version=7),
        )


if __name__ == "__main__":
    unittest.main()
