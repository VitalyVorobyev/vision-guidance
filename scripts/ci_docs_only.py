#!/usr/bin/env python3
"""Decide whether a change touches documents only, so that CI can skip the simulation jobs.

Reads the changed paths from standard input, one per line, and prints ``true`` or ``false``.
Only paths known to be read by no Rust build, test or script are documents; every other path,
and an empty list, counts as code. The jobs that do read documents (the book build, and the
ledger check in the ML job) run on every change.
"""

import re
import sys

DOCUMENTS = re.compile(
    r"""
      [^/]+\.md                     # README, CHANGELOG, AGENTS, ...
    | docs/.+\.md
    | docs/media/[^/]+\.webp        # README images
    | docs/dev/sim-memory\.jsonl    # ledger, checked in the ML job
    | book/README\.md
    | book/src/(?!cell-file\.md$).+\.md  # built in the book job; a Rust test reads cell-file.md
    | crates/[^/]+/README\.md
    | ml/README\.md
    | \.claude/agents/[^/]+\.md
    """,
    re.VERBOSE,
)


def docs_only(paths: list[str]) -> bool:
    """Whether ``paths`` is not empty and names documents only."""
    return bool(paths) and all(DOCUMENTS.fullmatch(p) for p in paths)


if __name__ == "__main__":
    print(str(docs_only([p for p in sys.stdin.read().splitlines() if p])).lower())
