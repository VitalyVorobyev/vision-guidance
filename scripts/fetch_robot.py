#!/usr/bin/env python3
"""Copy the description of a robot from the pinned `etendue` into ``assets/robots/<id>/``.

    python3 scripts/fetch_robot.py abb_irb1200_5_90

A cell file names its robot by a path relative to itself. The UR5e of the built-in cell is
committed. Other robots are not: Cargo has downloaded them already with the pinned revision of
`etendue`, and this script copies ``robot.json``, ``robot.urdf`` and ``LICENSE`` from there. It
needs no network after a build. Meshes are not copied; only the Studio's 3D view uses them.
"""

from __future__ import annotations

import json
import shutil
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
FILES = ["robot.json", "robot.urdf", "LICENSE"]


def robots_folder(metadata: dict) -> Path:
    """The robots of the `etendue` checkout that Cargo builds with."""
    package = next(p for p in metadata["packages"] if p["name"] == "etendue-scene")
    return Path(package["manifest_path"]).parents[2] / "assets/robots"


def fetch(robots: Path, robot: str, assets: Path) -> Path:
    """Copy one robot; the folder it was copied to."""
    source = robots / robot
    known = sorted(p.parent.name for p in robots.glob("*/robot.json"))
    if robot not in known:
        raise SystemExit(f"no robot `{robot}` in etendue; it has {', '.join(known)}")
    target = assets / robot
    target.mkdir(parents=True, exist_ok=True)
    for name in FILES:
        shutil.copyfile(source / name, target / name)
    return target


def output(command: list[str]) -> str:
    """What `command` prints; its own message and one sentence if it fails."""
    try:
        done = subprocess.run(command, cwd=ROOT, capture_output=True, text=True, check=False)
    except FileNotFoundError:
        raise SystemExit(f"`{command[0]}` was not found, and it knows where etendue is") from None
    if done.returncode != 0:
        raise SystemExit(f"{done.stderr}`{' '.join(command)}` failed, so nothing was copied")
    return done.stdout


def main() -> None:
    if len(sys.argv) != 2:
        raise SystemExit(__doc__)
    command = ["cargo", "metadata", "--locked", "--format-version", "1"]
    print(fetch(robots_folder(json.loads(output(command))), sys.argv[1], ROOT / "assets/robots"))


if __name__ == "__main__":
    main()
