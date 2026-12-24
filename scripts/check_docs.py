#!/usr/bin/env python3
"""Check that documents and comments state current facts and that their links work.

    python3 scripts/check_docs.py

Fails when

* a chapter of the book carries a backlog ID, a milestone, a pull request or issue number, or
  a date (the references chapter may);
* the number of such notes in a crate's Rust comments differs from `RUST_ALLOWANCE`;
* `AGENTS.md`, `docs/dev/status.md` or `docs/ROADMAP.md` is longer than its word budget;
* a relative link in a Markdown file points to nothing, or a reference link has no target.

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
    "vg-control": 5,
    "vg-core": 3,
    "vg-eval": 29,
    "vg-perception": 7,
    "vg-server": 6,
    "vg-sim": 21,
    "vg-studies": 44,
}

# Process notes. Not reported: `Connectivity::C8`, the processor names "Apple M4" and "M4 Pro",
# HTML entities, `F0`, the Fresnel reflectance at normal incidence, a rule number after a file
# name ("`AGENTS.md` #1"), and a month with a year only, which is how a citation dates a paper.
MONTH = (
    r"(?:Jan(?:uary)?|Feb(?:ruary)?|Mar(?:ch)?|Apr(?:il)?|May|June?|July?|Aug(?:ust)?"
    r"|Sept?(?:ember)?|Oct(?:ober)?|Nov(?:ember)?|Dec(?:ember)?)"
)
PROCESS_NOTES = re.compile(
    rf"""
      (?<![A-Za-z0-9:.])(?!F0\b)[HFCTUQRBS]\d{{1,3}}[a-z]?(?![A-Za-z0-9])  # backlog, open problems
    | (?<![A-Za-z0-9:.])(?<!Apple\ )M\d{{1,2}}[a-z]?(?![A-Za-z0-9]|\ Pro)  # milestones
    | \b(?:SIM|LIT)-\d+\b                                      # ledger and literature IDs
    | \b(?:PRs?|[Ii]ssues?|[Pp]ull\ [Rr]equests?)\s?\#?\d+\b    # pull requests and issues
    | (?<![\w&/\#])(?<!\.md`\ )\#\d{{1,4}}\b
    | /(?:issues|pull)/\d+\b
    | \b20\d\d([-/])\d\d?\1\d\d?\b                           # dates: 2026-01-31, 2026/1/31,
    | \b\d\d?/\d\d?/20\d\d\b                                  # 31/1/2026,
    | \b\d\d?\.?\ {MONTH}\b\.?(?:,?\ 20\d\d\b)?              # 31 January 2026,
    | \b{MONTH}\.?\ \d\d?(?:,\ |\ )20\d\d\b                   # January 31, 2026
    | \bPhase\s\d+[a-z]?\b
    """,
    re.VERBOSE,
)

LINE_COMMENT = re.compile(r"(?<!:)//.*")
FENCE = re.compile(r"^\s*(```|~~~)")
CODE_SPAN = re.compile(r"(`+).+?\1")
# Only the end of the label, so that `[![alt](image)](target)` gives both links.
INLINE_LINK = re.compile(r"\]\(\s*<?([^)\s>]+)>?(?:\s+\"[^\"]*\")?\s*\)")
REFERENCE_TARGET = re.compile(r"^\s{0,3}\[([^\]]+)\]:\s*<?([^\s>]+)>?")
REFERENCE_USE = re.compile(r"\[([^\[\]]+)\]\[([^\[\]]*)\]")
HTML_LINK = re.compile(r"(?:src|href|srcset)=([\"'])(.+?)\1")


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


def text_lines(source: str) -> list[tuple[int, str]]:
    """`(line number, line)` of a Markdown file without its code."""
    lines = []
    in_fence = False
    for number, line in enumerate(source.splitlines(), 1):
        if FENCE.match(line):
            in_fence = not in_fence
        elif not in_fence:
            lines.append((number, CODE_SPAN.sub("x", line)))
    return lines


def markdown_links(source: str) -> list[tuple[int, str]]:
    """`(line number, target)` of the links outside code in a Markdown file."""
    found = []
    for number, text in text_lines(source):
        targets = INLINE_LINK.findall(text) + [t for _, t in HTML_LINK.findall(text)]
        targets += [t for _, t in REFERENCE_TARGET.findall(text)]
        found += [(number, target) for target in targets]
    return found


def undefined_references(source: str) -> list[tuple[int, str]]:
    """`(line number, name)` of the reference links whose name has no target in the file."""
    lines = text_lines(source)
    defined = {name.casefold() for _, text in lines for name, _ in REFERENCE_TARGET.findall(text)}
    return [
        (number, name or label)
        for number, text in lines
        for label, name in REFERENCE_USE.findall(text)
        if (name or label).casefold() not in defined
    ]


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
    """Links that point to no file or folder of the repository, or to no reference."""
    known = set(files)
    for name in files:
        known.update(str(parent) for parent in Path(name).parents)
    problems = []
    for name in files:
        if not name.endswith(".md"):
            continue
        source = (ROOT / name).read_text(encoding="utf-8")
        for number, reference in undefined_references(source):
            problems.append(f"{name}:{number}: reference link without a target: {reference}")
        for number, target in markdown_links(source):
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
