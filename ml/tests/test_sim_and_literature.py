"""Model-free CI checks for the SIM v2 ledger and Literature Knowledge Base."""

from __future__ import annotations

import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
SCRIPT = ROOT / "scripts" / "sim_ledger.py"


def test_sim_ledger_and_literature_kb_check() -> None:
    proc = subprocess.run(
        [sys.executable, str(SCRIPT), "--check"],
        cwd=ROOT,
        capture_output=True,
        text=True,
        check=False,
    )
    assert proc.returncode == 0, f"sim_ledger.py --check failed:\n{proc.stdout}\n{proc.stderr}"
    assert "OK:" in proc.stdout
