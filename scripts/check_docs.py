#!/usr/bin/env python3
"""Check that documents and comments state current facts and that their links work.

    python3 scripts/check_docs.py

Fails when

* a chapter of the book carries a backlog ID, a milestone, a pull request or issue number, or
  an ISO date (the references chapter may);
* the number of such notes in a crate's Rust comments differs from `RUST_ALLOWANCE`;
* `AGENTS.md`, `docs/dev/status.md` or `docs/ROADMAP.md` is longer than its word budget;
* a relative link in a Markdown file points to nothing.

Rust comments are not clean yet, so `RUST_ALLOWANCE` holds the exact number of notes in each
crate. When you clean a crate, write the new number; otherwise the count could grow back
unnoticed. Never raise a number.

Scenario families (E0 to E6, G1, G7, G8) and the study names L0 to L4 are not reported: users
see them in scenario names and commands.
"""

from __future__ import annotations

import os
import re
import subprocess
import sys
from collections import Counter
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent

BOOK_DIR = "book/src/"
BOOK_EXCLUDED = {"book/src/ch15-references.md"}

WORD_BUDGET = {
    "AGENTS.md": 1300,
    "docs/dev/status.md": 850,
    "docs/ROADMAP.md": 1000,
}

RUST_ALLOWANCE: dict[str, int] = {
    "vg-cli": 17,
    "vg-control": 7,
    "vg-core": 3,
    "vg-eval": 31,
    "vg-perception": 7,
    "vg-server": 6,
    "vg-sim": 25,
    "vg-studies": 44,
}

# Process notes. Not reported: `Connectivity::C8`, the processor names "Apple M4" and "M4 Pro",
# HTML entities, and `F0`, the Fresnel reflectance at normal incidence.
PROCESS_NOTES = re.compile(
    r"""
      (?<![\w:.\-])(?!F0\b)[HFCTUQRBS]\d{1,3}[a-z]?\b(?!-)   # backlog and open-problem IDs
    | (?<![\w:.\-])(?<!Apple\ )M\d{1,2}[a-z]?\b(?!-|\ Pro) # milestones
    | \b(?:SIM|LIT)-\d+\b                                    # ledger and literature IDs
    | \bPRs?\s?\#?\d+\b                                      # pull requests
    | (?<![\w&/\#])\#\d{2,4}\b                               # issues
    | /(?:issues|pull)/\d+\b
    | \b20\d\d-\d\d-\d\d\b                                   # ISO dates
    | \bPhase\s\d+[a-z]?\b
    """,
    re.VERBOSE,
)

LINE_COMMENT = re.compile(r"(?<!:)//.*")
FENCE = re.compile(r"^\s*(```|~~~)")
CODE_SPAN = re.compile(r"(`+).+?\1")
INLINE_LINK = re.compile(r"!?\[[^\]]*\]\(\s*<?([^)\s>]+)>?(?:\s+\"[^\"]*\")?\s*\)")
REFERENCE_LINK = re.compile(r"^\s{0,3}\[[^\]]+\]:\s*<?([^\s>]+)>?")
HTML_LINK = re.compile(r"(?:src|href|srcset)=\"([^\"]+)\"")


def process_notes(text: str) -> list[str]:
    """Every process note in `text`."""
    return [m.group(0).strip() for m in PROCESS_NOTES.finditer(text)]


def rust_comment_notes(source: str) -> list[tuple[int, str]]:
    """`(line number, note)` for the `//` comments of a Rust source file."""
    found = []
    for number, line in enumerate(source.splitlines(), 1):
        comment = LINE_COMMENT.search(line)
        if comment:
            found += [(number, note) for note in process_notes(comment.group(0))]
    return found


def markdown_links(source: str) -> list[tuple[int, str]]:
    """`(line number, target)` of the links outside code in a Markdown file."""
    found = []
    in_fence = False
    for number, line in enumerate(source.splitlines(), 1):
        if FENCE.match(line):
            in_fence = not in_fence
            continue
        if in_fence:
            continue
        text = CODE_SPAN.sub("x", line)
        targets = INLINE_LINK.findall(text) + HTML_LINK.findall(text)
        targets += REFERENCE_LINK.findall(text)
        found += [(number, target) for target in targets]
    return found


def is_relative(target: str) -> bool:
    """Whether a link target is a path in the repository."""
    return not re.match(r"[a-zA-Z][a-zA-Z0-9+.\-]*:|//|#|/", target)


def repository_files() -> list[str]:
    """Tracked files and new files that are not ignored, relative to the root."""
    out = subprocess.run(
        ["git", "ls-files", "-z", "--cached", "--others", "--exclude-standard"],
        cwd=ROOT,
        check=True,
        capture_output=True,
        text=True,
    ).stdout
    return sorted(f for f in out.split("\0") if f and (ROOT / f).is_file())


def broken_links(files: list[str]) -> list[str]:
    """Relative links that point to no file or folder of the repository."""
    known = set(files)
    for name in files:
        known.update(str(parent) for parent in Path(name).parents)
    problems = []
    for name in files:
        if not name.endswith(".md"):
            continue
        for number, target in markdown_links((ROOT / name).read_text(encoding="utf-8")):
            if not is_relative(target):
                continue
            path = target.split("#")[0].split("?")[0]
            resolved = os.path.normpath(os.path.join(os.path.dirname(name), path))
            if resolved not in known:
                problems.append(f"{name}:{number}: broken link: {target}")
    return problems


def book_problems(files: list[str]) -> list[str]:
    """Process notes in the chapters of the book."""
    problems = []
    for name in files:
        if not name.startswith(BOOK_DIR) or not name.endswith(".md") or name in BOOK_EXCLUDED:
            continue
        for number, line in enumerate((ROOT / name).read_text(encoding="utf-8").splitlines(), 1):
            problems += [f"{name}:{number}: process note: {n}" for n in process_notes(line)]
    return problems


def compare_with_allowance(
    counts: dict[str, int], allowance: dict[str, int]
) -> tuple[list[str], list[str]]:
    """`(crates over their allowance, crates below it)`. Both are failures."""
    over, below = [], []
    for crate in sorted(set(counts) | set(allowance)):
        count, allowed = counts.get(crate, 0), allowance.get(crate, 0)
        if count > allowed:
            over.append(f"{crate}: {count} process notes in Rust comments, {allowed} allowed")
        elif count < allowed:
            below.append(
                f"{crate}: {count} process notes in Rust comments, {allowed} allowed: "
                f"write {count} in RUST_ALLOWANCE (scripts/check_docs.py)"
            )
    return over, below


def rust_notes(files: list[str]) -> dict[str, list[str]]:
    """Process notes in Rust comments, by crate."""
    notes: dict[str, list[str]] = {}
    for name in files:
        if not name.endswith(".rs"):
            continue
        crate = name.split("/")[1] if name.startswith("crates/") else name.split("/")[0]
        for number, note in rust_comment_notes((ROOT / name).read_text(encoding="utf-8")):
            notes.setdefault(crate, []).append(f"{name}:{number}: {note}")
    return notes


def budget_problems(budget: dict[str, int]) -> list[str]:
    """Documents longer than their word budget."""
    problems = []
    for name, limit in budget.items():
        words = len((ROOT / name).read_text(encoding="utf-8").split())
        if words > limit:
            problems.append(f"{name}: {words} words, budget {limit}")
    return problems


def main() -> int:
    files = repository_files()
    notes = rust_notes(files)
    counts = Counter({crate: len(found) for crate, found in notes.items()})
    over, below = compare_with_allowance(counts, RUST_ALLOWANCE)

    problems = book_problems(files) + broken_links(files) + budget_problems(WORD_BUDGET)
    problems += below + over
    for line in over:
        problems += [f"  {note}" for note in notes[line.split(":")[0]]]
    for problem in problems:
        print(problem, file=sys.stderr)
    if problems:
        return 1
    print(f"docs ok: {sum(counts.values())} process notes left in Rust comments")
    return 0


if __name__ == "__main__":
    sys.exit(main())
