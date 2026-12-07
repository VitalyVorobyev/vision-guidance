"""Tests for Continual Self-Improvement (RSI) harness (`scripts/rsi_loop.py`, `LIT-001`)."""

from __future__ import annotations

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "scripts"))

import rsi_loop  # noqa: E402
import sim_ledger  # noqa: E402


def test_anti_repeat_guards_and_open_cards_load_cleanly() -> None:
    entries = sim_ledger.load_sim_entries()
    guards = rsi_loop.collect_anti_repeat_guards(entries)
    guard_ids = {g["id"] for g in guards}
    # Must surface known historical negative/transfer-check entries (e.g., F17/F18/L4 whole-frame).
    assert any(sid in guard_ids for sid in ("SIM-0006", "SIM-0007", "SIM-0012"))
    open_cards = rsi_loop.collect_open_literature_cards()
    assert isinstance(open_cards, list)


def test_verdict_classification_and_sim_entry_construction() -> None:
    entries = sim_ledger.load_sim_entries()
    gate_pass = {
        "pr": "test-rsi",
        "area": "control",
        "title": "Test retained candidate",
        "fidelity_tier": "tier_b_lit",
        "scenarios": ["bound-mpc"],
        "seeds": "401",
        "n_trials": 30,
        "min_pass_rate": 0.90,
        "max_mean_err_mm": 0.25,
        "max_p_value": 0.05,
        "parent_sim_ids": [entries[-1]["id"]],
        "literature_refs": ["LIT-001", "LIT-009"],
    }
    v_ok, f_ok = rsi_loop.evaluate_gate_metrics(
        {"pass_rate": 1.0, "mean_err_mm": 0.126, "p_value": 0.0001}, gate_pass
    )
    assert v_ok == "retained" and not f_ok

    v_fail, f_fail = rsi_loop.evaluate_gate_metrics(
        {"pass_rate": 0.50, "mean_err_mm": 0.40, "p_value": 0.20}, gate_pass
    )
    assert v_fail == "reverted" and len(f_fail) == 3

    rec = rsi_loop.build_sim_entry(entries, gate_pass, {"pass_rate": 1.0}, v_ok, f_ok)
    missing = sim_ledger.REQUIRED_SIM_KEYS - set(rec.keys())
    assert not missing
    assert rec["id"] == f"SIM-{len(entries) + 1:04d}"
