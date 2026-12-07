#!/usr/bin/env python3
"""Continual Self-Improvement (RSI) Loop Harness (`LIT-001`, `F25`).

Enforces anti-repeat memory guards from `docs/dev/sim-memory.jsonl`, tracks open paper
cards from `docs/literature/INDEX.md`, runs pre-registered `vg-cli` evaluation commands,
classifies verdicts (`retained`, `reverted`, `transfer_check`), and optionally appends
validated SIM v2 entries + re-renders `docs/dev/sim-memory.md`.
"""

from __future__ import annotations

import argparse
import json
import shlex
import subprocess
import sys
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "scripts"))
import sim_ledger  # noqa: E402


def collect_anti_repeat_guards(entries: list[dict[str, Any]]) -> list[dict[str, Any]]:
    """Extract negative/reverted/seed-luck/confounded lessons so RSI iterations avoid repeating them."""
    guards: list[dict[str, Any]] = []
    for obj in entries:
        verdict = obj["verdict"]
        lesson = str(obj["lesson"])
        title = str(obj["title"])
        if verdict in {"reverted", "seed_luck", "confounded", "transfer_check"} or any(
            k in (lesson + " " + title).lower()
            for k in ("negative", "overconfident", "fails", "fail", "regressed")
        ):
            guards.append(
                {
                    "id": obj["id"],
                    "verdict": verdict,
                    "title": title,
                    "lesson": lesson,
                    "literature_refs": obj["literature_refs"],
                }
            )
    return guards


def collect_open_literature_cards() -> list[dict[str, str]]:
    """Return all paper cards whose frontmatter status is not yet `integrated` or `rejected`."""
    open_cards: list[dict[str, str]] = []
    if not sim_ledger.LIT_PAPERS.is_dir():
        return open_cards
    for card in sorted(sim_ledger.LIT_PAPERS.glob("*.md")):
        meta = sim_ledger.parse_frontmatter(card)
        if meta["status"] not in {"integrated", "rejected"}:
            open_cards.append(
                {
                    "id": meta["id"],
                    "status": meta["status"],
                    "title": meta["title"],
                    "maps_to": meta["maps_to"],
                    "file": card.name,
                }
            )
    return open_cards


def evaluate_gate_metrics(metrics: dict[str, Any], gate: dict[str, Any]) -> tuple[str, list[str]]:
    """Classify candidate verdict against pre-registered quantitative acceptance gates."""
    failures: list[str] = []
    if "min_pass_rate" in gate:
        pr = float(metrics.get("pass_rate", 0.0))
        if pr < float(gate["min_pass_rate"]):
            failures.append(f"pass_rate {pr:.3f} < min_pass_rate {gate['min_pass_rate']:.3f}")
    if "max_mean_err_mm" in gate:
        err = float(metrics.get("mean_err_mm", 1e9))
        if err > float(gate["max_mean_err_mm"]):
            failures.append(f"mean_err_mm {err:.3f} > max_mean_err_mm {gate['max_mean_err_mm']:.3f}")
    if "max_p_value" in gate:
        pval = float(metrics.get("p_value", 1.0))
        if pval > float(gate["max_p_value"]):
            failures.append(f"p_value {pval:.4f} > max_p_value {gate['max_p_value']:.4f}")
    if "min_cov95_pct" in gate:
        cov = float(metrics.get("cov95_pct", 0.0))
        if cov < float(gate["min_cov95_pct"]):
            failures.append(f"cov95_pct {cov:.1f} < min_cov95_pct {gate['min_cov95_pct']:.1f}")

    if not failures:
        return "retained", []
    if gate.get("transfer_only", False) and not metrics.get("regression", False):
        return "transfer_check", failures
    return "reverted", failures


def build_sim_entry(
    entries: list[dict[str, Any]],
    gate: dict[str, Any],
    metrics: dict[str, Any],
    verdict: str,
    failures: list[str],
) -> dict[str, Any]:
    """Construct a schema-valid SIM v2 JSONL record."""
    next_id = f"SIM-{len(entries) + 1:04d}"
    today = datetime.now(timezone.utc)
    lit_refs = list(gate.get("literature_refs", ["LIT-001"]))
    lit_ids = sim_ledger.parse_lit_index()
    for ref in lit_refs:
        if ref not in lit_ids:
            raise ValueError(f"unknown literature_ref {ref!r}")
    seen_ids = {e["id"] for e in entries}
    parent_ids = list(gate.get("parent_sim_ids", [entries[-1]["id"]] if entries else []))
    for pid in parent_ids:
        if pid not in seen_ids:
            raise ValueError(f"unknown parent_sim_id {pid!r}")

    outcome_summary = json.dumps(metrics, sort_keys=True)
    if failures:
        outcome_summary += f" | gate_misses={failures}"

    return {
        "id": next_id,
        "date": today.strftime("%Y-%m-%d"),
        "timestamp": today.strftime("%Y-%m-%dT%H:%M:%SZ"),
        "repo": "vision-guidance",
        "pr": str(gate.get("pr", "RSI-loop")),
        "area": str(gate.get("area", "eval")),
        "verdict": verdict,
        "title": str(gate.get("title", f"RSI evaluation {next_id}")),
        "context": {
            "fidelity_tier": str(gate.get("fidelity_tier", "tier_b_lit")),
            "scenarios": list(gate.get("scenarios", ["custom_rsi"])),
            "seeds": str(gate.get("seeds", "default")),
            "n_trials": int(gate.get("n_trials", 1)),
        },
        "problem": str(gate.get("problem", "Automated RSI gate evaluation.")),
        "hypothesis": str(gate.get("hypothesis", "Candidate satisfies pre-registered gates.")),
        "intervention": dict(gate.get("intervention", {})),
        "predicted_outcome": str(gate.get("predicted_outcome", "Meets all pre-registered thresholds.")),
        "observed_outcome": outcome_summary,
        "baseline": dict(gate.get("baseline", {})),
        "outcome": dict(metrics),
        "lesson": str(gate.get("lesson", outcome_summary)),
        "parent_sim_ids": parent_ids,
        "literature_refs": lit_refs,
    }


def cmd_status() -> int:
    entries = sim_ledger.load_sim_entries()
    card_count = sim_ledger.validate_literature(entries)
    sim_ledger.check_digest_matches(entries)
    guards = collect_anti_repeat_guards(entries)
    open_cards = collect_open_literature_cards()
    print(f"RSI Memory Status: {len(entries)} SIM entries, {card_count} detailed cards validated.")
    print(f"\nAnti-repeat memory guards ({len(guards)}):")
    for g in guards:
        print(f"  - {g['id']} [{g['verdict']}]: {g['title']} -> {g['lesson'][:140]}")
    print(f"\nOpen / un-integrated literature cards ({len(open_cards)}):")
    for c in open_cards:
        print(f"  - {c['id']} [{c['status']}]: {c['title']} ({c['maps_to']})")
    return 0


def cmd_evaluate(cmd_str: str, gate_json_path: Path, append: bool) -> int:
    entries = sim_ledger.load_sim_entries()
    sim_ledger.validate_literature(entries)
    gate = json.loads(gate_json_path.read_text(encoding="utf-8"))

    argv = shlex.split(cmd_str)
    proc = subprocess.run(argv, cwd=ROOT, capture_output=True, text=True, check=True)
    metrics = json.loads(proc.stdout)
    verdict, failures = evaluate_gate_metrics(metrics, gate)
    record = build_sim_entry(entries, gate, metrics, verdict, failures)
    print(json.dumps(record, indent=2))

    if append:
        line = json.dumps(record, separators=(",", ":"))
        with sim_ledger.SIM_JSONL.open("a", encoding="utf-8") as f:
            f.write(line + "\n")
        updated = sim_ledger.load_sim_entries()
        sim_ledger.validate_literature(updated)
        sim_ledger.update_digest_file(updated)
        sim_ledger.check_digest_matches(updated)
        print(f"Appended {record['id']} ({verdict}) and re-validated SIM ledger.")
    return 0 if verdict == "retained" else 2


def main(argv: list[str] | None = None) -> int:
    p = argparse.ArgumentParser(description="Continual Self-Improvement (RSI) harness (LIT-001)")
    sub = p.add_subparsers(dest="sub", required=True)
    sub.add_parser("status", help="Inspect SIM anti-repeat guards and open literature cards")
    ev = sub.add_parser("evaluate", help="Run pre-registered evaluation command against gate JSON")
    ev.add_argument("--cmd", required=True, help="Shell-quoted command emitting JSON metrics")
    ev.add_argument("--gate-json", required=True, type=Path, help="Pre-registered gate spec JSON")
    ev.add_argument("--append", action="store_true", help="Append result to sim-memory.jsonl and render")
    args = p.parse_args(argv)
    if args.sub == "status":
        return cmd_status()
    return cmd_evaluate(args.cmd, args.gate_json, args.append)


if __name__ == "__main__":
    raise SystemExit(main())
