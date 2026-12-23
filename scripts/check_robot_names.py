#!/usr/bin/env python3
"""Check that the program does not depend on one robot.

The robot comes from a cell file (``docs/dev/adr/0020-cell-file-and-task-type.md``). Code that
names the built-in robot, or one of its links or joints, would work with that robot only. The
links and joints are read from the robot's URDF. Comments are searched too: they mislead in the
same way. A name that code puts together (``format!("wrist_{i}_link")``) or compares in part
(``ends_with("_3_link")``) is not found here; ``crates/vg-eval/tests/renamed_robot.rs`` runs the
scenarios with other names and finds it.

Searched are the Rust sources and manifests under ``crates/`` and the page under ``web/``.
Tests are not: files in ``tests/``, ``benches/`` and ``__fixtures__/``, ``tests.rs``,
``*.test.ts(x)``, and the ``#[cfg(test)]`` items of a Rust file. ``BUILT_IN`` is the one file
that may name the robot, because it embeds the built-in cell.
"""

from __future__ import annotations

import re
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
BUILT_IN = "crates/vg-sim/src/cell/built_in.rs"
ROBOT = "ur5e"
# The robot's name as people write it: UR5, UR5e, UR-5e, ur_5e.
SPELLINGS = r"(?<![a-z])ur[-_ ]?5(?!\d)"
URDF = ROOT / f"assets/robots/{ROBOT}/robot.urdf"

SEARCHED = re.compile(r"crates/.+\.(rs|toml)|web/(index\.html|src/.+\.(ts|tsx|css|html))")
TEST_FILE = re.compile(r"(^|/)(tests|benches|__fixtures__)/|(^|/)tests\.rs$|\.test\.tsx?$")
# Links that other robots have as well. They also occur in normal text and as field names, so
# only a whole string or the end of a frame name (`"flange"`, `"{robot}/flange"`) counts.
COMMON = {"base_link", "flange"}
# Not searched: the world frame, and a word that code uses for much else.
IGNORED = {"world", "base"}


def names_of(urdf: str) -> set[str]:
    """Names of the links and joints of a URDF."""
    return set(re.findall(r'<(?:link|joint)\s+name="([^"]+)"', urdf))


def pattern(names: set[str]) -> re.Pattern[str]:
    """Matches the robot's name anywhere, and its links and joints as whole words."""
    own = "|".join(sorted(map(re.escape, names - COMMON - IGNORED), key=len, reverse=True))
    common = "|".join(sorted(map(re.escape, names & COMMON), key=len, reverse=True))
    quote = "[\"'`]"
    return re.compile(
        rf"(?i:{SPELLINGS})|(?<![\w-])(?:{own})(?![\w-])|(?:{quote}|/)(?:{common})(?={quote})"
    )


def without_tests(rust: str) -> list[tuple[int, str]]:
    """Numbered lines of a Rust file, without the top-level items under ``#[cfg(test)]``.

    Such an item ends at the first ``;`` or ``}`` that ends an unindented line; `rustfmt` keeps
    the closing brace of an item there.
    """
    kept, in_test = [], False
    for number, line in enumerate(rust.splitlines(), 1):
        if line.startswith("#[cfg(test)]"):
            # The item may begin on the same line, and end there.
            item = line.removeprefix("#[cfg(test)]").strip()
            in_test = not re.search(r"[;}]$", item)
        elif not in_test:
            kept.append((number, line))
        elif line[:1].strip() and re.search(r"[;}]\s*$", line):
            in_test = False
    return kept


def findings(files: dict[str, str], names: re.Pattern[str]) -> list[str]:
    """``path:line: text`` of every place that names the robot."""
    found = []
    for path, text in sorted(files.items()):
        if path == BUILT_IN or TEST_FILE.search(path) or not SEARCHED.fullmatch(path):
            continue
        rust = path.endswith(".rs")
        lines = without_tests(text) if rust else list(enumerate(text.splitlines(), 1))
        for number, line in lines:
            if match := names.search(line):
                found.append(f"{path}:{number}: `{match.group().strip()}` in: {line.strip()[:120]}")
    return found


def tracked() -> dict[str, str]:
    """The files under ``crates/`` and ``web/`` in git, new ones included."""
    command = ["git", "ls-files", "-z", "--cached", "--others", "--exclude-standard"]
    listed = subprocess.run(
        [*command, "crates", "web"], cwd=ROOT, capture_output=True, text=True, check=True
    )
    paths = [p for p in listed.stdout.split("\0") if SEARCHED.fullmatch(p)]
    return {p: (ROOT / p).read_text("utf-8") for p in paths if (ROOT / p).is_file()}


def main() -> int:
    names = names_of(URDF.read_text("utf-8"))
    files = tracked()
    found = findings(files, pattern(names))
    if not names or BUILT_IN not in files:
        print("robot names: nothing to search for, or the built-in cell has moved")
        return 1
    for line in found:
        print(line)
    if found:
        print(f"\n{len(found)} places name the built-in robot; take the name from the cell")
        return 1
    print(f"robot names ok: {len(files)} files")
    return 0


if __name__ == "__main__":
    sys.exit(main())
