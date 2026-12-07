#!/usr/bin/env python3
"""Validate and render the Self-Improvement Memory (SIM) ledger and Literature KB."""

from __future__ import annotations

import argparse
import json
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
SIM_JSONL = ROOT / "docs" / "dev" / "sim-memory.jsonl"
SIM_MD = ROOT / "docs" / "dev" / "sim-memory.md"
LIT_DIR = ROOT / "docs" / "literature"
LIT_INDEX = LIT_DIR / "INDEX.md"
LIT_PAPERS = LIT_DIR / "papers"
REFERENCES_MD = ROOT / "docs" / "REFERENCES.md"
BOOK_REFS_MD = ROOT / "book" / "src" / "ch14-references.md"

BEGIN_MARKER = "<!-- BEGIN SIM-LEDGER-DIGEST -->"
END_MARKER = "<!-- END SIM-LEDGER-DIGEST -->"

ALLOWED_VERDICTS = {"retained", "reverted", "seed_luck", "confounded", "transfer_check"}
ALLOWED_LIT_STATUS = {"inbox", "indexed", "summarized", "evaluated", "integrated", "rejected"}
REQUIRED_SIM_KEYS = {
    "id",
    "date",
    "area",
    "verdict",
    "title",
    "context",
    "problem",
    "hypothesis",
    "intervention",
    "predicted_outcome",
    "observed_outcome",
    "lesson",
    "pr",
    "parent_sim_ids",
    "literature_refs",
}
REQUIRED_CARD_KEYS = {"id", "title", "year", "url", "status", "maps_to"}


def load_sim_entries() -> list[dict]:
    if not SIM_JSONL.is_file():
        raise ValueError(f"Missing SIM JSONL ledger: {SIM_JSONL}")
    raw_lines = SIM_JSONL.read_text(encoding="utf-8").splitlines()
    entries: list[dict] = []
    seen_ids: set[str] = set()
    for lineno, line in enumerate(raw_lines, start=1):
        if not line.strip():
            raise ValueError(f"{SIM_JSONL}:{lineno}: blank lines are forbidden in JSONL")
        try:
            obj = json.loads(line)
        except json.JSONDecodeError as exc:
            raise ValueError(f"{SIM_JSONL}:{lineno}: invalid JSON: {exc}") from exc
        if not isinstance(obj, dict):
            raise ValueError(f"{SIM_JSONL}:{lineno}: expected JSON object")
        missing = sorted(REQUIRED_SIM_KEYS - set(obj.keys()))
        if missing:
            raise ValueError(f"{SIM_JSONL}:{lineno}: missing required keys {missing}")
        sid = obj["id"]
        if not isinstance(sid, str) or not re.fullmatch(r"SIM-\d{4}", sid):
            raise ValueError(f"{SIM_JSONL}:{lineno}: invalid id {sid!r}")
        expected_id = f"SIM-{len(entries) + 1:04d}"
        if sid != expected_id:
            raise ValueError(f"{SIM_JSONL}:{lineno}: expected sequential id {expected_id}, got {sid}")
        if obj["verdict"] not in ALLOWED_VERDICTS:
            raise ValueError(f"{SIM_JSONL}:{lineno}: invalid verdict {obj['verdict']!r}")
        ctx = obj["context"]
        if not isinstance(ctx, dict):
            raise ValueError(f"{SIM_JSONL}:{lineno}: context must be an object")
        for ckey in ("fidelity_tier", "scenarios", "seeds", "n_trials"):
            if ckey not in ctx:
                raise ValueError(f"{SIM_JSONL}:{lineno}: context missing {ckey!r}")
        if not isinstance(ctx["scenarios"], list) or not ctx["scenarios"]:
            raise ValueError(f"{SIM_JSONL}:{lineno}: context.scenarios must be a non-empty list")
        if not isinstance(ctx["n_trials"], int) or ctx["n_trials"] < 1:
            raise ValueError(f"{SIM_JSONL}:{lineno}: context.n_trials must be int >= 1")
        if not isinstance(obj["parent_sim_ids"], list):
            raise ValueError(f"{SIM_JSONL}:{lineno}: parent_sim_ids must be a list")
        for parent_id in obj["parent_sim_ids"]:
            if parent_id not in seen_ids:
                raise ValueError(
                    f"{SIM_JSONL}:{lineno}: parent_sim_ids references unknown/future id {parent_id!r}"
                )
        if not isinstance(obj["literature_refs"], list):
            raise ValueError(f"{SIM_JSONL}:{lineno}: literature_refs must be a list")
        seen_ids.add(sid)
        entries.append(obj)
    return entries


def parse_lit_index() -> set[str]:
    if not LIT_INDEX.is_file():
        raise ValueError(f"Missing literature index: {LIT_INDEX}")
    lines = LIT_INDEX.read_text(encoding="utf-8").splitlines()
    if len(lines) > 150:
        raise ValueError(f"{LIT_INDEX} exceeds 150 lines ({len(lines)} lines)")
    lit_ids: set[str] = set()
    link_re = re.compile(r"\[[^\]]+\]\((papers/[^)]+\.md)\)")
    id_re = re.compile(r"^\|\s*`(LIT-\d{3})`\s*\|")
    for lineno, line in enumerate(lines, start=1):
        m = id_re.match(line)
        if m:
            lid = m.group(1)
            if lid in lit_ids:
                raise ValueError(f"{LIT_INDEX}:{lineno}: duplicate id {lid}")
            lit_ids.add(lid)
        for lm in link_re.finditer(line):
            target = LIT_DIR / lm.group(1)
            if not target.is_file():
                raise ValueError(f"{LIT_INDEX}:{lineno}: missing linked card {target}")
    if not lit_ids:
        raise ValueError(f"{LIT_INDEX}: no LIT-NNN entries found")
    return lit_ids


def parse_frontmatter(path: Path) -> dict[str, str]:
    text = path.read_text(encoding="utf-8")
    lines = text.splitlines()
    if len(lines) < 3 or lines[0].strip() != "---":
        raise ValueError(f"{path}: missing YAML frontmatter")
    end_idx = None
    for idx in range(1, len(lines)):
        if lines[idx].strip() == "---":
            end_idx = idx
            break
    if end_idx is None:
        raise ValueError(f"{path}: unterminated YAML frontmatter")
    meta: dict[str, str] = {}
    for line in lines[1:end_idx]:
        if ":" not in line:
            continue
        k, v = line.split(":", 1)
        meta[k.strip()] = v.strip().strip('"').strip("'")
    missing = sorted(REQUIRED_CARD_KEYS - set(meta.keys()))
    if missing:
        raise ValueError(f"{path}: frontmatter missing keys {missing}")
    if meta["status"] not in ALLOWED_LIT_STATUS:
        raise ValueError(f"{path}: invalid card status {meta['status']!r}")
    return meta


def validate_literature(entries: list[dict]) -> int:
    lit_ids = parse_lit_index()
    for obj in entries:
        for ref in obj["literature_refs"]:
            if ref not in lit_ids:
                raise ValueError(f"{obj['id']}: unknown literature_ref {ref!r}")
    card_paths = sorted(LIT_PAPERS.glob("*.md")) if LIT_PAPERS.is_dir() else []
    for card in card_paths:
        meta = parse_frontmatter(card)
        if meta["id"] not in lit_ids:
            raise ValueError(f"{card}: id {meta['id']!r} not listed in {LIT_INDEX}")
    for md_path in [REFERENCES_MD, BOOK_REFS_MD, LIT_INDEX, *card_paths]:
        if md_path.is_file() and "utm_source=" in md_path.read_text(encoding="utf-8"):
            raise ValueError(f"{md_path}: contains tracking parameter utm_source=")
    return len(card_paths)


def _cell_escape(text: str) -> str:
    return text.replace("|", "\\|").replace("\n", " ").strip()


def render_digest_table(entries: list[dict]) -> str:
    header = [
        "| ID | Area | Verdict | Context | Refs | Lesson / Transfer Rule |",
        "|---|---|---|---|---|---|",
    ]
    rows: list[str] = []
    for obj in entries:
        ctx = obj["context"]
        scenarios = ctx["scenarios"]
        scen_summary = scenarios[0] if len(scenarios) == 1 else f"{len(scenarios)} scenarios"
        ctx_str = f"{ctx['fidelity_tier']} · {scen_summary} (`N={ctx['n_trials']}`)"
        refs = ", ".join(f"`{r}`" for r in obj["literature_refs"]) if obj["literature_refs"] else "—"
        rows.append(
            f"| `{obj['id']}` | {_cell_escape(obj['area'])} | `{obj['verdict']}` | "
            f"{_cell_escape(ctx_str)} | {refs} | {_cell_escape(obj['lesson'])} |"
        )
    return "\n".join(header + rows)


def update_digest_file(entries: list[dict]) -> None:
    content = SIM_MD.read_text(encoding="utf-8")
    if BEGIN_MARKER not in content or END_MARKER not in content:
        raise ValueError(f"{SIM_MD} missing {BEGIN_MARKER!r} / {END_MARKER!r} markers")
    before, rest = content.split(BEGIN_MARKER, 1)
    _, after = rest.split(END_MARKER, 1)
    table = render_digest_table(entries)
    new_content = f"{before}{BEGIN_MARKER}\n{table}\n{END_MARKER}{after}"
    if len(new_content.splitlines()) > 150:
        raise ValueError(f"{SIM_MD} exceeds 150 lines after render")
    SIM_MD.write_text(new_content, encoding="utf-8")


def check_digest_matches(entries: list[dict]) -> None:
    content = SIM_MD.read_text(encoding="utf-8")
    if len(content.splitlines()) > 150:
        raise ValueError(f"{SIM_MD} exceeds 150 lines ({len(content.splitlines())})")
    if BEGIN_MARKER not in content or END_MARKER not in content:
        raise ValueError(f"{SIM_MD} missing {BEGIN_MARKER!r} / {END_MARKER!r} markers")
    _, rest = content.split(BEGIN_MARKER, 1)
    middle, _ = rest.split(END_MARKER, 1)
    expected = render_digest_table(entries)
    if middle.strip() != expected.strip():
        raise ValueError(
            f"{SIM_MD} digest table is out of date; run `python3 scripts/sim_ledger.py --render`"
        )


def main() -> int:
    parser = argparse.ArgumentParser(description="Validate and render SIM v2 ledger & Literature KB.")
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument("--check", action="store_true", help="Validate JSONL, KB links, and digest.")
    group.add_argument("--render", action="store_true", help="Regenerate SIM markdown digest.")
    args = parser.parse_args()

    entries = load_sim_entries()
    card_count = validate_literature(entries)

    if args.render:
        update_digest_file(entries)
        print(f"Rendered {len(entries)} SIM entries into {SIM_MD.relative_to(ROOT)}.")
        return 0

    check_digest_matches(entries)
    print(
        f"OK: {len(entries)} SIM entries, {card_count} literature cards, "
        f"digest and cross-references validated."
    )
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except ValueError as err:
        print(f"ERROR: {err}", file=sys.stderr)
        raise SystemExit(1)
