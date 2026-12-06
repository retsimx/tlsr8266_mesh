"""Mechanical checks for the product-author guide, ``docs/products.md`` (#126).

Run from the repository root::

    python3 -m unittest discover -s sdk/tests -v

Each check is a pure function over the guide's text (plus a repository root for
the files it compares against) that returns a list of human-readable problems.
Every check has a synthetic negative test proving it bites, and a real-doc test
that runs it on the shipped guide with a non-vacuity minimum (snippets, paths,
commands, index rows, inline spans), because a regex checker that matches
nothing passes vacuously.  Stdlib plus ``sdk/build_firmware.py``'s own argparse
parser; no cargo, no network.

1. snippets   -- every ```rust fence has ``<!-- snippet: <repo path> -->`` on the
                 line directly above it, and its lines (trailing whitespace
                 ignored) appear verbatim and contiguously in that file.
2. paths      -- every backticked repository path exists.
3. make       -- every ``make <target>`` names a Makefile rule.
4. flags      -- every ``sdk/build_firmware.py --flag`` is in its argparse parser.
5. cargo      -- every ``cargo ... -p <pkg>`` names a workspace member.
6. API names  -- every ``## API index`` row resolves to a ``pub`` item, an
                 exported macro or a ``pub use`` in the listed crate's ``src/``.
7. contracts  -- every row's definition-site rustdoc has ``# Contract`` and the
                 six bold labels.
8. deleted    -- no name deleted by F-17..F-27 appears in an inline code span.
"""

from __future__ import annotations

import re
import shlex
import sys
import tempfile
import tomllib
import unittest
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO_ROOT / "sdk"))

import build_firmware  # noqa: E402  (sys.path set up above)

DOC = REPO_ROOT / "docs" / "products.md"

CONTRACT_LABELS = ("Owner", "Context", "Blocking", "Allocation", "Errors", "Mutates")
DELETED_NAMES = (
    "ProductResult",
    "on_status",
    "StatusRequest",
    "StatusResponse",
    "Platform<P>",
    "OtaChunk",
    "OtaBootConfig",
    "check_auth_timeout",
    "Connected",  # `(?<!\w)` keeps `PlatformError::NotConnected` allowed
    "Disconnected",
    "AuthWindowExpired",
    "OtaCompleted",
    "OtaFailed",
    "UserReset",
    "SwitchProduct",
)
MIN_SNIPPETS, MIN_INDEX_ROWS, MIN_COMMANDS, MIN_PATHS, MIN_SPANS = 10, 40, 5, 40, 200

# ---------------------------------------------------------------- markdown


FENCE_OPEN = re.compile(r"^(\s*)(```+)\s*([\w+-]*)")
SNIPPET_MARKER = re.compile(r"<!--\s*snippet:\s*(\S+)\s*-->")
SHELL_LANGS = {"bash", "sh", "shell", "console", "zsh"}


def fences(doc: str) -> list[tuple[int, int, str, list[str]]]:
    """``(open_index, close_index, lang, body)`` for every fenced block.

    Body lines lose up to the fence's own indent (a fence inside a list item).
    An unclosed fence runs to the end of the document.
    """
    lines, out, i = doc.splitlines(), [], 0
    while i < len(lines):
        m = FENCE_OPEN.match(lines[i])
        if not m:
            i += 1
            continue
        indent, ticks, lang = m.groups()
        close = re.compile(rf"^\s*{ticks}`*\s*$")
        j = i + 1
        while j < len(lines) and not close.match(lines[j]):
            j += 1
        body = [
            ln[len(indent) :] if ln.startswith(indent) else ln.lstrip() for ln in lines[i + 1 : j]
        ]
        out.append((i, j, lang.lower(), body))
        i = j + 1
    return out


def inline_spans(doc: str) -> list[tuple[int, str]]:
    """``(line_number, text)`` of every inline code span outside fences.

    A span may wrap onto the next line (joined with a space) but never crosses
    a blank line.  Double-backtick spans are supported for embedded backticks.
    """
    lines = doc.splitlines()
    for start, end, _, _ in fences(doc):
        for k in range(start, min(end + 1, len(lines))):
            lines[k] = ""
    prose = "\n".join(lines)
    spans = []
    for m in re.finditer(r"``\s?(.+?)\s?``|`([^`]+)`", prose, re.S):
        text = m.group(1) if m.group(1) is not None else m.group(2)
        if "\n\n" in text:
            continue
        spans.append((prose.count("\n", 0, m.start()) + 1, " ".join(text.split())))
    return spans


def split_commands(line: str) -> list[list[str]]:
    """Shell-tokenise one logical line into simple commands.

    Splits on space-separated ``&& || | & ( )`` and on ``;`` (attached or
    not); drops ``#`` comments, a ``$`` prompt and leading ``VAR=value``
    environment assignments.  ``<placeholder>`` stays one token.
    """
    try:
        words = shlex.split(line, comments=True)
    except ValueError:  # unbalanced quote in prose: fall back to plain words
        words = line.split()
    tokens = []
    for word in words:
        tokens += [word[:-1], ";"] if word.endswith(";") and word != ";" else [word]
    cmds, cur = [], []
    for tok in tokens + [";"]:
        if tok in {"&&", "||", ";", "|", "&", "(", ")"}:
            while cur and (cur[0] == "$" or re.match(r"^[A-Za-z_]\w*=", cur[0])):
                cur.pop(0)
            if cur:
                cmds.append(cur)
            cur = []
        else:
            cur.append(tok)
    return cmds


def doc_commands(doc: str) -> list[tuple[str, list[str]]]:
    """``(where, argv)`` for every command in shell fences and inline spans.

    Backslash continuations inside a fence are joined into one logical line.
    """
    out = []
    for start, _, lang, body in fences(doc):
        if lang not in SHELL_LANGS:
            continue
        logical, first = "", None
        for k, raw in enumerate(body):
            first = start + k + 2 if first is None else first
            if raw.rstrip().endswith("\\"):
                logical += raw.rstrip()[:-1] + " "
                continue
            for cmd in split_commands(logical + raw):
                out.append((f"products.md:{first}", cmd))
            logical, first = "", None
    for lineno, span in inline_spans(doc):
        for cmd in split_commands(span):
            out.append((f"products.md:{lineno}", cmd))
    return out


# ---------------------------------------------------------------- checks 1-5


def rust_fence_count(doc: str) -> int:
    return sum(1 for _, _, lang, _ in fences(doc) if lang == "rust")


def check_snippets(doc: str, root: Path) -> list[str]:
    problems, lines = [], doc.splitlines()
    for start, _, lang, body in fences(doc):
        if lang != "rust":
            continue
        where = f"products.md:{start + 1}"
        m = SNIPPET_MARKER.fullmatch(lines[start - 1].strip()) if start else None
        if not m:
            problems.append(
                f"{where}: ```rust fence has no `<!-- snippet: <path> -->` directly above it"
            )
            continue
        rel = m.group(1)
        src = root / rel
        if Path(rel).is_absolute() or ".." in Path(rel).parts or not src.is_file():
            problems.append(f"{where}: snippet source `{rel}` is not a file in the repository")
            continue
        excerpt = [ln.rstrip() for ln in body]
        source = [ln.rstrip() for ln in src.read_text(encoding="utf-8").splitlines()]
        best = 0  # longest run of excerpt lines matched from some source line
        for i in range(len(source)):
            k = 0
            while k < len(excerpt) and i + k < len(source) and source[i + k] == excerpt[k]:
                k += 1
            best = max(best, k)
        if not excerpt:
            problems.append(f"{where}: empty ```rust fence")
        elif best < len(excerpt):
            problems.append(
                f"{where}: excerpt line {best + 1} {excerpt[best]!r} breaks the verbatim run in `{rel}`"
            )
    return problems


# A backticked token is a path candidate only if it is made of path characters.
PATH_TOKEN = re.compile(r"[\w.@+-]+(?:/[\w.@+-]*)+")
PATH_SKIP = ("<", ">", "*", "…", "...", "://", "{", "$")
KNOWN_FILES = {"Makefile", "Cargo.toml"}


def doc_paths(doc: str, root: Path) -> list[tuple[int, str, list[Path]]]:
    """``(line_number, path, candidates)`` for every backticked repository path.

    A whitespace-separated token in an inline span is checked when, after a
    ``#anchor`` and a ``:N`` / ``:N-M`` line suffix are stripped, it is
    path-shaped and its first segment is a top-level entry of the repository
    (``rust/``, ``sdk/``, ``docs/``...), or it is a bare ``Makefile``, or it
    ends in ``Makefile``/``Cargo.toml`` (resolved from the root or ``rust/``).
    Skipped, to avoid false positives: tokens with ``< > * { $ … ...`` (globs,
    placeholders, shell variables), URLs, ``VAR=path`` assignments, ``./``
    and absolute paths, ``_build/`` and ``rust/target/`` (build outputs), and
    anything inside fenced blocks.
    """
    top = {p.name for p in root.iterdir()} - {"_build"}
    out = []
    for lineno, span in inline_spans(doc):
        for tok in span.split():
            if any(s in tok for s in PATH_SKIP) or "_build" in tok or "rust/target" in tok:
                continue
            tok = re.sub(r":\d+(?:-\d+)?$", "", tok.split("#")[0])
            if tok == "Makefile":
                candidates = [root / tok]
            elif not PATH_TOKEN.fullmatch(tok):
                continue
            elif tok.split("/")[0] in top:
                candidates = [root / tok]
            elif tok.split("/")[-1] in KNOWN_FILES and not tok.startswith("."):
                candidates = [root / tok, root / "rust" / tok]
            else:
                continue
            out.append((lineno, tok, candidates))
    return out


def check_paths(doc: str, root: Path) -> list[str]:
    return [
        f"products.md:{lineno}: path `{tok}` does not exist"
        for lineno, tok, candidates in doc_paths(doc, root)
        if not any(c.exists() for c in candidates)
    ]


def makefile_targets(makefile: str) -> set[str]:
    """Targets of every ``a b: deps`` rule line (``:=``/``?=`` are not rules)."""
    targets = set()
    for line in makefile.splitlines():
        m = re.match(r"^([^\s:=#][^:=]*?)\s*::?(?!=)", line)
        if m:
            targets.update(m.group(1).split())
    return targets


def check_make_targets(doc: str, root: Path) -> list[str]:
    targets = makefile_targets((root / "Makefile").read_text(encoding="utf-8"))
    problems = []
    for where, cmd in doc_commands(doc):
        if cmd[0] != "make":
            continue
        args = iter(cmd[1:])
        for tok in args:
            if tok in {"-C", "-f", "-I", "-o", "-W", "--file", "--directory"}:
                next(args, None)  # the flag's own argument
            elif tok.startswith("-") or "=" in tok or tok.isdigit() or "<" in tok or "…" in tok:
                continue
            elif tok not in targets:
                problems.append(f"{where}: `make {tok}` has no `{tok}:` rule in the Makefile")
    return problems


BUILD_FLAGS = {s for a in build_firmware._build_parser()._actions for s in a.option_strings}


def check_build_flags(doc: str, known: set[str] = BUILD_FLAGS) -> list[str]:
    """Flags on any command naming ``build_firmware.py``, plus the first cell
    of table rows that is a backticked ``--flag`` under a heading mentioning
    "build" (the guide's flag table), against the driver's argparse options."""
    problems = []
    for where, cmd in doc_commands(doc):
        if any(t.endswith("build_firmware.py") for t in cmd):
            for tok in cmd:
                flag = tok.split("=")[0]
                if re.fullmatch(r"--[a-z][a-z0-9-]*", flag) and flag not in known:
                    problems.append(
                        f"{where}: `build_firmware.py {flag}` is not an argparse option"
                    )
    in_build = False
    for k, line in enumerate(doc.splitlines(), 1):
        if line.startswith("#"):
            in_build = "build" in line.lower()
        m = re.match(r"^\s*\|\s*`(--[a-z][a-z0-9-]*)`\s*\|", line)
        if in_build and m and m.group(1) not in known:
            problems.append(
                f"products.md:{k}: table flag `{m.group(1)}` is not a build_firmware.py option"
            )
    return problems


def workspace_packages(root: Path) -> dict[str, Path]:
    """Cargo package name -> crate directory, from ``rust/Cargo.toml``."""
    rust = root / "rust"
    ws = tomllib.loads((rust / "Cargo.toml").read_text(encoding="utf-8"))
    out = {}
    if "package" in ws:
        out[ws["package"]["name"]] = rust
    for member in ws.get("workspace", {}).get("members", []):
        for d in [rust] if member == "." else sorted(rust.glob(member)):
            manifest = tomllib.loads((d / "Cargo.toml").read_text(encoding="utf-8"))
            out[manifest["package"]["name"]] = d
    return out


def check_cargo_packages(doc: str, root: Path) -> list[str]:
    members = workspace_packages(root)
    problems = []
    for where, cmd in doc_commands(doc):
        if cmd[0] != "cargo":
            continue
        for i, tok in enumerate(cmd):
            pkg = None
            if tok in {"-p", "--package"} and i + 1 < len(cmd):
                pkg = cmd[i + 1]
            elif tok.startswith("--package="):
                pkg = tok.split("=", 1)[1]
            if pkg and "<" not in pkg and pkg not in members:
                problems.append(f"{where}: `cargo ... -p {pkg}` is not a workspace member")
    return problems


def command_count(doc: str) -> int:
    """make commands with a target or variable, plus every cargo command;
    commands with a ``<placeholder>`` are not counted (nothing was checked)."""
    return sum(
        1
        for _, c in doc_commands(doc)
        if (c[0] == "cargo" or (c[0] == "make" and len(c) > 1)) and not any("<" in t for t in c)
    )


# ---------------------------------------------------------------- checks 6-7


def api_index_rows(doc: str) -> tuple[list[dict], list[str]]:
    """Rows of the table under ``## API index`` (until the next ``#``/``##``)."""
    lines = doc.splitlines()
    start = next((i for i, ln in enumerate(lines) if ln.strip() == "## API index"), None)
    if start is None:
        return [], ["docs/products.md has no `## API index` heading"]
    rows, problems = [], []
    for i in range(start + 1, len(lines)):
        line = lines[i].strip()
        if re.match(r"#{1,2}\s", line):
            break
        if not line.startswith("|"):
            continue
        cells = [c.strip() for c in line.strip("|").split("|")]
        if all(re.fullmatch(r":?-+:?", c) for c in cells) or cells[0].strip("` ") == "Item":
            continue
        code = [re.search(r"`([^`]+)`", c) for c in cells]
        if len(cells) < 4 or not code[0]:
            problems.append(
                f"products.md:{i + 1}: API index row is not | `Item` | crate | `source` | role |"
            )
            continue
        link = re.search(r"\]\(([^)]+)\)", cells[2])
        source = code[2].group(1) if code[2] else (link.group(1) if link else "")
        rows.append(
            {
                "line": i + 1,
                "item": code[0].group(1),
                "crate": cells[1].strip("` "),
                "source": source,
            }
        )
    return rows, problems


def item_pattern(item: str) -> str:
    """Regex for the item's simple name: last ``::`` segment, ``!``/``()``/
    generics stripped; a trailing ``*`` is a prefix wildcard."""
    name = re.sub(r"<.*|\(.*|!$", "", item.split()[0].split("::")[-1]).rstrip("!")
    return re.escape(name[:-1]) + r"\w*" if name.endswith("*") else re.escape(name) + r"\b"


QUALIFIERS = r"(?:(?:const|unsafe|async|extern[ \t]+\"[^\"]*\")[ \t]+)*"
ITEM_KINDS = {"const", "static", "fn", "struct", "enum", "trait", "type", "mod", "union"}
KINDS = "(" + "|".join(sorted(ITEM_KINDS)) + ")"


def rust_sources(src: Path) -> dict[Path, str]:
    return {p: p.read_text(encoding="utf-8") for p in sorted(src.rglob("*.rs"))}


def definitions(pattern: str, texts: dict[Path, str]) -> list[tuple[Path, int, str]]:
    """``(file, line_index, kind)`` of plain-``pub`` items and exported macros."""
    item_re = re.compile(rf"^[ \t]*pub[ \t]+{QUALIFIERS}{KINDS}[ \t]+(?:mut[ \t]+)?{pattern}", re.M)
    macro_re = re.compile(rf"^[ \t]*macro_rules![ \t]*{pattern}", re.M)
    hits = []
    for path, text in texts.items():
        lines = text.splitlines()
        for m in item_re.finditer(text):
            hits.append((path, text.count("\n", 0, m.start()), m.group(1)))
        for m in macro_re.finditer(text):
            idx = text.count("\n", 0, m.start())
            k = idx - 1  # walk up over attributes and comments to #[macro_export]
            while k >= 0 and lines[k].strip().startswith(("#[", "//")):
                if lines[k].strip().startswith("#[macro_export"):
                    hits.append((path, idx, "macro"))
                    break
                k -= 1
    return hits


def reexported(pattern: str, texts: dict[Path, str]) -> bool:
    """A ``pub use`` names the item as a leaf (``a::X``, ``{.., X}``, ``Y as X``)."""
    for text in texts.values():
        for m in re.finditer(r"^[ \t]*pub[ \t]+use[ \t]+([^;]*);", text, re.M):
            stmt = m.group(1)
            if re.search(rf"\bas\s+{pattern}", stmt) or re.search(
                rf"\b{pattern}(?!\s*::)(?!\s+as\b)", stmt
            ):
                return True
    return False


def item_hits(item: str, texts: dict[Path, str]) -> list[tuple[Path, int, str]]:
    """Definitions of the row's kind: a ``name!`` row wants an exported macro,
    a ``PREFIX_*`` row a ``pub const``, any other row a non-macro item."""
    if item.endswith("!"):
        want = {"macro"}
    elif item.endswith("*"):
        want = {"const"}
    else:
        want = ITEM_KINDS
    return [h for h in definitions(item_pattern(item), texts) if h[2] in want]


def check_api_names(doc: str, root: Path) -> list[str]:
    rows, problems = api_index_rows(doc)
    packages = workspace_packages(root)
    for row in rows:
        where, item = f"products.md:{row['line']}", row["item"]
        if not row["source"] or not (root / row["source"]).is_file():
            problems.append(f"{where}: source `{row['source']}` of `{item}` is not a file")
        if row["crate"] not in packages:
            problems.append(
                f"{where}: crate `{row['crate']}` of `{item}` is not a workspace member"
            )
            continue
        texts = rust_sources(packages[row["crate"]] / "src")
        found = bool(item_hits(item, texts))
        if not found and not item.endswith("*"):
            found = reexported(item_pattern(item), texts)
        if not found:
            problems.append(
                f"{where}: `{item}` is not a pub item, exported macro or `pub use` in {row['crate']}/src"
            )
    return problems


def doc_block(lines: list[str], idx: int) -> list[str]:
    """The ``///`` lines directly above ``lines[idx]``, skipping attributes
    (single- or multi-line ``#[...]``) and plain ``//`` comments."""
    out, i = [], idx - 1
    while i >= 0:
        s = lines[i].strip()
        if s.startswith("///"):
            out.append(s[3:])
        elif s.startswith("#[") or (s.startswith("//") and not s.startswith("//!")):
            pass
        elif s.endswith("]"):  # tail of a multi-line attribute: jump to its `#[`
            while i >= 0 and not lines[i].strip().startswith("#["):
                i -= 1
        else:
            break
        i -= 1
    return out[::-1]


def module_doc(path: Path) -> list[str]:
    """The file's leading ``//!`` block (blank lines and ``#![...]`` allowed)."""
    out = []
    for line in path.read_text(encoding="utf-8").splitlines():
        s = line.strip()
        if s.startswith("//!"):
            out.append(s[3:])
        elif s and not s.startswith(("//", "#![")):
            break
    return out


def contract_missing(block: list[str]) -> list[str]:
    head = next((i for i, ln in enumerate(block) if re.fullmatch(r"\s*#+\s*Contract\s*", ln)), None)
    if head is None:
        return ["`# Contract` heading"]
    after = block[head + 1 :]
    return [
        f"**{lb}**:"
        for lb in CONTRACT_LABELS
        if not any(re.search(rf"\*\*{lb}\*\*\s*:", ln) for ln in after)
    ]


def check_contracts(doc: str, root: Path) -> list[str]:
    """Definition site: the Source file, else the listed crate, else any
    workspace crate (re-exports); ties broken by how many of the item path's
    module segments appear in the file path, then file order."""
    rows, problems = api_index_rows(doc)
    packages = workspace_packages(root)
    everything = {}
    for d in packages.values():
        everything.update(rust_sources(d / "src"))
    for row in rows:
        where, item = f"products.md:{row['line']}", row["item"]
        if row["crate"] not in packages:
            problems.append(
                f"{where}: crate `{row['crate']}` of `{item}` is not a workspace member"
            )
            continue
        source = root / row["source"] if row["source"] else None
        pools = [
            {p: t for p, t in everything.items() if p == source},
            rust_sources(packages[row["crate"]] / "src"),
            everything,
        ]
        segments = set(item.split("::")[:-1])
        site = None
        for pool in pools:
            hits = item_hits(item, pool)
            if hits:
                site = min(
                    hits,
                    key=lambda h: (
                        -len(segments & {q.split(".")[0] for q in h[0].parts}),
                        h[0],
                        h[1],
                    ),
                )
                break
        if site is None:
            problems.append(f"{where}: no definition of `{item}` found in the workspace")
            continue
        path, idx, kind = site
        block = doc_block(everything[path].splitlines(), idx)
        if kind == "mod":
            name = item_pattern(item)[:-2].replace("\\", "")
            base = (
                path.parent
                if path.name in {"mod.rs", "lib.rs", "main.rs"}
                else path.parent / path.stem
            )
            for f in (base / f"{name}.rs", base / name / "mod.rs"):
                if f.is_file():
                    block += module_doc(f)
        missing = contract_missing(block)
        if missing:
            rel = path.relative_to(root) if path.is_relative_to(root) else path
            problems.append(
                f"{where}: `{item}` ({rel}:{idx + 1}) contract lacks {', '.join(missing)}"
            )
    return problems


# ---------------------------------------------------------------- check 8


def check_deleted_names(doc: str) -> list[str]:
    problems = []
    for lineno, span in inline_spans(doc):
        for name in DELETED_NAMES:
            hit = name in span if "<" in name else re.search(rf"(?<!\w){name}(?!\w)", span)
            if hit:
                problems.append(f"products.md:{lineno}: deleted API `{name}` named in `{span}`")
    return problems


# ---------------------------------------------------------------- tests


def _write(path: Path, content: str) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(content, encoding="utf-8")


CONTRACT = "/// # Contract\n" + "".join(f"/// - **{lb}**: n/a\n" for lb in CONTRACT_LABELS)


def _mini_repo(root: Path) -> None:
    """A two-crate workspace: `foo-crate` re-exports `Thing` from `bar-crate`."""
    _write(root / "Makefile", "X ?= y\n.PHONY: all fixture\nall check: a\nfixture:\n\t@:\n")
    _write(
        root / "rust/Cargo.toml",
        '[workspace]\nmembers = [".", "crates/foo", "crates/bar"]\n[package]\nname = "root_pkg"\n',
    )
    _write(root / "rust/src/lib.rs", "pub fn root() {}\n")
    _write(root / "rust/crates/foo/Cargo.toml", '[package]\nname = "foo-crate"\n')
    _write(root / "rust/crates/bar/Cargo.toml", '[package]\nname = "bar-crate"\n')
    _write(
        root / "rust/crates/foo/src/lib.rs",
        "pub use bar::Thing;\npub mod store;\npub mod mac;\n"
        + CONTRACT
        + "#[inline]\npub const fn good() {}\n"
        "/// no contract\npub fn bare() {}\npub(crate) fn hidden() {}\n"
        + CONTRACT
        + "#[macro_export]\nmacro_rules! mac { () => {} }\nmacro_rules! local { () => {} }\n"
        + CONTRACT
        + "pub const FLAG_A: u8 = 1;\npub const FLAG_B: u8 = 2;\n",
    )
    _write(
        root / "rust/crates/foo/src/store.rs", CONTRACT.replace("///", "//!") + "pub fn put() {}\n"
    )
    # `mac` is also an undocumented module: a `mac!` row must still find the macro.
    _write(root / "rust/crates/foo/src/mac.rs", "pub fn m() {}\n")
    _write(
        root / "rust/crates/bar/src/lib.rs",
        CONTRACT
        + "#[cfg_attr(\n    test,\n    derive(Debug)\n)]\n#[derive(Clone)]\npub struct Thing;\n",
    )


def _index(*rows: str) -> str:
    return (
        "## API index\n\n| Item | Crate | Source | Role |\n|---|---|---|---|\n"
        + "".join(rows)
        + "\n## Next\n"
    )


def _row(item: str, crate: str = "foo-crate", source: str = "rust/crates/foo/src/lib.rs") -> str:
    return f"| `{item}` | `{crate}` | `{source}` | role |\n"


class SyntheticChecks(unittest.TestCase):
    """Each check reports a planted problem and accepts a clean input."""

    def setUp(self) -> None:
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        _mini_repo(self.root)

    def test_snippets(self) -> None:
        good = "<!-- snippet: rust/crates/foo/src/lib.rs -->\n```rust\npub fn bare() {}\npub(crate) fn hidden() {}\n```\n"
        self.assertEqual(check_snippets(good, self.root), [])
        self.assertEqual(rust_fence_count(good), 1)
        bad = [
            ("```rust\npub fn bare() {}\n```\n", "no `<!-- snippet"),
            (
                "<!-- snippet: rust/crates/foo/src/lib.rs -->\n\n```rust\npub fn bare() {}\n```\n",
                "no `<!-- snippet",
            ),
            ("<!-- snippet: rust/nope.rs -->\n```rust\nfn x() {}\n```\n", "not a file"),
            (
                "<!-- snippet: rust/crates/foo/src/lib.rs -->\n```rust\npub fn bare() {}\npub fn hidden() {}\n```\n",
                "excerpt line 2 'pub fn hidden() {}'",
            ),
            (
                "<!-- snippet: rust/crates/foo/src/lib.rs -->\n```rust\n  pub fn bare() {}\n```\n",
                "excerpt line 1",
            ),
        ]
        for doc, expected in bad:
            with self.subTest(doc=doc):
                problems = check_snippets(doc, self.root)
                self.assertEqual(len(problems), 1, problems)
                self.assertIn(expected, problems[0])

    def test_paths(self) -> None:
        good = (
            "`rust/src/lib.rs:1-3` `Makefile` `crates/foo/Cargo.toml` `rust/crates/<name>/` `_build/x.bin` "
            "`rust/src/*.rs` `https://x.io/a/b` `elsewhere/x.rs` `VAR=rust/nope` `./run.sh` `$B/llc` "
            "`python3 sdk/build_firmware.py`"
        )
        self.assertEqual(check_paths(good, self.root), [])
        self.assertEqual(
            [tok for _, tok, _ in doc_paths(good, self.root)],
            ["rust/src/lib.rs", "Makefile", "crates/foo/Cargo.toml"],
        )
        problems = check_paths(
            "see `rust/src/nope.rs#L3` and\n`cd rust && cat rust/gone.py`", self.root
        )
        self.assertEqual(len(problems), 2, problems)
        self.assertIn("rust/src/nope.rs", problems[0])
        self.assertIn("products.md:2", problems[1])

    def test_make_targets(self) -> None:
        self.assertEqual(
            makefile_targets("X := a:b\nY ?= c\nall check: a\n\tcp a:b\nfixture::\n"),
            {"all", "check", "fixture"},
        )
        good = "```bash\nmake\nLLVM=x make -j 4 FEATURES=rtt check\ncd x && make -C . fixture;\n```\n`make all` `make <target>`"
        self.assertEqual(check_make_targets(good, self.root), [])
        self.assertEqual(command_count(good), 3)
        problems = check_make_targets(
            "```sh\nmake FEATURES=rtt \\\n    bogus\n```\nthen `make stack-chek`", self.root
        )
        self.assertEqual(
            problems,
            [
                "products.md:2: `make bogus` has no `bogus:` rule in the Makefile",
                "products.md:5: `make stack-chek` has no `stack-chek:` rule in the Makefile",
            ],
        )

    def test_build_flags(self) -> None:
        known = {"--package", "-o", "--out-dir"}
        good = "```bash\npython3 sdk/build_firmware.py \\\n    --package x --out-dir=y\n```\n"
        self.assertEqual(check_build_flags(good, known), [])
        self.assertIn("--package", BUILD_FLAGS)  # read from the real parser
        bad = (
            "## Building\n\n| Flag | Default |\n|---|---|\n| `--package` | a |\n| `--bogus` | b |\n\n"
            "```bash\npython3 sdk/build_firmware.py \\\n    --package x \\\n    --nope y\n```\n"
        )
        problems = check_build_flags(bad, known)
        self.assertEqual(len(problems), 2, problems)
        self.assertIn("--nope", problems[0])
        self.assertIn("--bogus", problems[1])

    def test_cargo_packages(self) -> None:
        self.assertEqual(set(workspace_packages(self.root)), {"root_pkg", "foo-crate", "bar-crate"})
        good = "```bash\ncd rust && cargo test -p foo-crate\ncargo check --package root_pkg -p <package>\n```\n"
        self.assertEqual(check_cargo_packages(good, self.root), [])
        problems = check_cargo_packages(
            "`cargo test -p nope` and `cargo doc --package=foo_crate`", self.root
        )
        self.assertEqual(len(problems), 2, problems)
        self.assertIn("-p nope", problems[0])
        self.assertIn("-p foo_crate", problems[1])

    def test_api_names(self) -> None:
        good = _index(
            _row("foo::good"),
            _row("foo::Thing"),
            _row("foo::mac!"),
            _row("foo::FLAG_*"),
            _row("foo::store"),
            _row("bar::Thing", "bar-crate", "rust/crates/bar/src/lib.rs"),
        )
        self.assertEqual(check_api_names(good, self.root), [])
        self.assertEqual(len(api_index_rows(good)[0]), 6)
        bad = _index(
            _row("foo::missing"),
            _row("foo::hidden"),
            _row("foo::local!"),
            _row("foo::NOPE_*"),
            _row("foo::good", "nope-crate"),
            _row("foo::good", source="rust/gone.rs"),
        )
        problems = check_api_names(bad, self.root)
        self.assertEqual(len(problems), 6, problems)
        for text, problem in zip(
            ("missing", "hidden", "local!", "NOPE_*", "nope-crate", "gone.rs"), problems
        ):
            self.assertIn(text, problem)
        self.assertEqual(
            check_api_names("# no index\n", self.root),
            ["docs/products.md has no `## API index` heading"],
        )

    def test_contracts(self) -> None:
        good = _index(
            _row("foo::good"),
            _row("foo::Thing"),
            _row("foo::mac!"),
            _row("foo::FLAG_*"),
            _row("foo::store"),
        )
        self.assertEqual(check_contracts(good, self.root), [])
        problems = check_contracts(_index(_row("foo::bare"), _row("foo::missing")), self.root)
        self.assertEqual(len(problems), 2, problems)
        self.assertIn("lacks `# Contract` heading", problems[0])
        self.assertIn("no definition", problems[1])
        lib = self.root / "rust/crates/foo/src/lib.rs"
        lib.write_text(lib.read_text().replace("/// - **Errors**: n/a\n", "", 1), encoding="utf-8")
        problems = check_contracts(_index(_row("foo::good")), self.root)
        self.assertEqual(len(problems), 1, problems)
        self.assertTrue(problems[0].endswith("contract lacks **Errors**:"), problems)
        self.assertEqual(
            check_contracts("", self.root), ["docs/products.md has no `## API index` heading"]
        )

    def test_deleted_names(self) -> None:
        self.assertEqual(
            check_deleted_names(
                "`ProductResults` `on_status_x` `PlatformError::NotConnected` prose ProductResult\n"
                "```rust\nProductResult\n```\n`Platform<Q>`"
            ),
            [],
        )
        problems = check_deleted_names(
            "use `api::ProductResult` and\n`Platform<P>` here, `PlatformEvent::Connected`"
        )
        self.assertEqual(len(problems), 3, problems)
        self.assertIn("ProductResult", problems[0])
        self.assertIn("products.md:2", problems[1])


class RealGuide(unittest.TestCase):
    """The shipped guide passes every check, and each check had work to do."""

    @classmethod
    def setUpClass(cls) -> None:
        cls.doc = DOC.read_text(encoding="utf-8")

    def assertClean(self, problems: list[str]) -> None:
        self.assertEqual(problems, [], f"{len(problems)} problem(s):\n" + "\n".join(problems))

    def test_snippets(self) -> None:
        self.assertClean(check_snippets(self.doc, REPO_ROOT))
        self.assertGreaterEqual(rust_fence_count(self.doc), MIN_SNIPPETS)

    def test_paths(self) -> None:
        self.assertClean(check_paths(self.doc, REPO_ROOT))
        self.assertGreaterEqual(len(doc_paths(self.doc, REPO_ROOT)), MIN_PATHS)

    def test_commands(self) -> None:
        self.assertClean(
            check_make_targets(self.doc, REPO_ROOT)
            + check_build_flags(self.doc)
            + check_cargo_packages(self.doc, REPO_ROOT)
        )
        self.assertGreaterEqual(command_count(self.doc), MIN_COMMANDS)

    def test_api_names(self) -> None:
        self.assertClean(check_api_names(self.doc, REPO_ROOT))
        self.assertGreaterEqual(len(api_index_rows(self.doc)[0]), MIN_INDEX_ROWS)

    def test_contracts(self) -> None:
        # Every index row is either checked or reported, so the row floor is
        # the contract floor.
        self.assertClean(check_contracts(self.doc, REPO_ROOT))
        self.assertGreaterEqual(len(api_index_rows(self.doc)[0]), MIN_INDEX_ROWS)

    def test_deleted_names(self) -> None:
        self.assertClean(check_deleted_names(self.doc))
        self.assertGreaterEqual(len(inline_spans(self.doc)), MIN_SPANS)


if __name__ == "__main__":
    unittest.main()
