#!/usr/bin/env python3
"""Runs and judges the confirmation of the cold start (docs/dev/results/object-following.md,
"Cold start: wrong and refused poses"). Every limit and every scene count here is the one of that
section.

    python3 scripts/cold_start_confirmation.py run   <programs> <out>
    python3 scripts/cold_start_confirmation.py judge <programs> <out>

<programs> holds vg-cli-old and vg-cli-full. The scenes may be seen once: a run that was interrupted
starts again from the beginning in an empty folder, and nobody reads a result file before the end.
"""

from __future__ import annotations

import hashlib
import json
import math
import subprocess
import sys
import time
from collections import Counter
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

VERSIONS = ("old", "full")
SHA256 = {
    "old": "89232415c6a85a2cf73c634d337348f317911f3adb882f88c9f6e83e0cb45edb",
    "full": "9b4db283acfbc7cd1eac05453ba07d6ff29a20e63c4b71b0753b11d208f18236",
}
WRONG_MM, WRONG_DEG = 3.0, 5.0
SMALL_MM, SMALL_DEG = 1.5, 1.0
LIST_ABOVE_MM = 2.0
# A series runs in pieces of so many scenes, to show progress. A scene depends on its seed only.
PIECE = 50
WORKERS = 5

SCENARIOS = {
    "dome": "g7_dome_conveyor_wobble",
    "housing": "g7_housing_turntable",
    "snowflake": "g7_snowflake_turntable_tilt",
}
ARMS = ("plain", "brightness check", "full check", "simulated proposals")
ARM_LABELS = [
    "classical (no proposals)",
    "classical (no proposals) + appearance check (brightness)",
    "classical (no proposals) + appearance check (full)",
    "sim oracle (6 px, 0 % miss, 0 % confusion)",
]
# Share of the part's visible edges in the image, counted at the true pose. The part is moved until
# the share is between 0.4 and 0.9; the count can end just outside.
BANDS = ((0.0, 0.6, "below 0.6"), (0.6, 0.75, "0.6 to 0.75"), (0.75, 1.01, "0.75 and more"))


def cold(part: str, trials: int, base: int, **options: object) -> dict:
    config = {"scenario": SCENARIOS[part], "trials": trials, "base_seed": base, "placement_half_mm": 25.0}
    return {"config": config | options}


def clutter(scenes: int, base: int, drop_twins: bool) -> dict:
    config = {"scenario": "g7_clutter_classical", "scenes": scenes, "base_seed": base, "drop_twins": drop_twins, "marked_twin": False}
    return {"config": config}


SERIES: dict[str, dict] = {}
for _part, _close, _view in (("dome", 0.02, 0.08), ("housing", 0.02, 0.08), ("snowflake", 0.04, 0.25)):
    SERIES[f"ordinary {_part}"] = cold(_part, 2000, 2_200_000) | {"limit": 0.01}
    SERIES[f"edge {_part}"] = cold(_part, 1000, 2_250_000, in_view=[0.4, 0.9]) | {"limit": (None, None, _view)}
    for _finish in (1.0, 1.5):
        SERIES[f"beside {_part} x{_finish}"] = cold(_part, 500, 2_270_000, second_part=_finish) | {"limit": _close}
SERIES["clutter without twin"] = clutter(600, 2_600_000, True) | {"limit": (0.02, None, 0.02, None)}
SERIES["clutter with twin"] = clutter(600, 2_600_000, False) | {"limit": (None, None, 0.02, None)}


def fail(message: str) -> None:
    sys.exit(f"stopped: {message}")


def check_programs(programs: Path) -> None:
    for version, expected in SHA256.items():
        actual = hashlib.sha256((programs / f"vg-cli-{version}").read_bytes()).hexdigest()
        if actual != expected:
            fail(f"vg-cli-{version} has the checksum {actual}, not {expected}")


def pieces(config: dict) -> list[dict]:
    """The configurations of the pieces of one series, in the order of their seeds."""
    count = "scenes" if "scenes" in config else "trials"
    return [
        config | {count: min(PIECE, config[count] - first), "base_seed": config["base_seed"] + first}
        for first in range(0, config[count], PIECE)
    ]


def report_path(out: Path, version: str, name: str, config: dict) -> Path:
    return out / version / f"{name.replace(' ', '_')}_{config['base_seed']}.json"


def command(config: dict) -> list[str]:
    if "scenes" in config:
        args = ["g7-scene-study", "--design", "identity", "--scenes", str(config["scenes"]), "--threads", "1"]
        args += ["--drop-twins"] if config["drop_twins"] else []
    else:
        args = ["g7-cold-start", config["scenario"], "--trials", str(config["trials"])]
        if "in_view" in config:
            args += ["--in-view", ",".join(str(x) for x in config["in_view"])]
        if "second_part" in config:
            args += ["--second-part", str(config["second_part"])]
    return [*args, "--base-seed", str(config["base_seed"])]


def run(programs: Path, out: Path) -> None:
    check_programs(programs)
    if out.exists() and any(out.iterdir()):
        fail(f"{out} is not empty")

    work = [(name, piece) for name in SERIES for piece in pieces(SERIES[name]["config"])]
    for version in VERSIONS:
        (out / version).mkdir(parents=True)

        def one(job: tuple[str, dict], version: str = version) -> str:
            name, piece = job
            path = report_path(out, version, name, piece)
            args = [str((programs / f"vg-cli-{version}").resolve()), *command(piece), "--out", str(path)]
            with path.with_suffix(".txt").open("w") as log:
                code = subprocess.run(args, stdout=log, stderr=subprocess.STDOUT).returncode
            return f"{name} from {piece['base_seed']} " + ("done" if code == 0 else f"FAILED with {code}")

        with ThreadPoolExecutor(WORKERS) as pool:
            for done, line in enumerate(pool.map(one, work), 1):
                print(time.strftime("%H:%M"), version, f"{done} of {len(work)}:", line, flush=True)


def bin_of(trial: dict) -> tuple[str, bool]:
    """The bin of one trial (right, small, wrong, refused), and whether its pose was accepted."""
    result = trial.get("score") or trial["outcome"]
    if result in ("ambiguous", "not_found"):
        return "refused", False
    if result not in ("right", "wrong", "found_correct", "wrong_object", "wrong_pose"):
        fail(f"unknown result {result!r}")
    if result == "wrong_object":
        return "wrong", True
    if trial["error_mm_deg"] is None:
        fail(f"an accepted pose without an error: {trial}")
    mm, deg = trial["error_mm_deg"]
    if mm > WRONG_MM or deg > WRONG_DEG or result == "wrong_pose":
        return "wrong", True
    return ("small" if mm > SMALL_MM or deg > SMALL_DEG else "right"), True


def load(out: Path, version: str, name: str) -> dict:
    """The trials of one series by (seed, arm)."""
    trials: dict = {}
    for piece in pieces(SERIES[name]["config"]):
        trials |= load_piece(report_path(out, version, name, piece), version, name, piece)
    config = SERIES[name]["config"]
    expected = config["scenes"] * len(ARMS) if "scenes" in config else config["trials"]
    if len(trials) != expected:
        fail(f"{version}, {name}: {len(trials)} trials, {expected} expected")
    return trials


def load_piece(path: Path, version: str, name: str, want: dict) -> dict:
    """The trials of one piece, after a check that they are the scenes of the text."""
    try:
        report = json.loads(path.read_text())
        got, listed = report["config"], report["trials"]
    except (OSError, ValueError, KeyError) as error:
        fail(f"{version}, {name}: no complete result in {path} ({error!r}); see the .txt file beside it")
    where = f"{version}, {name}, {path.name}"
    if "scenes" in want:
        labels = [a["label"] for a in got["arms"]]
        extra = {k: v for k, v in got.items() if k not in ("arms", "threads")}
        if labels != ARM_LABELS or {"drop_twins": False} | extra != want:
            fail(f"{where}: ran with {extra}, arms {labels}")
        base = want["base_seed"]
        keys = [(base + k, a) for k in range(want["scenes"]) for a in range(len(ARMS))]
        trials = {(base + t["scene"], t["arm"]): t for t in listed}
    else:
        if got != want:
            fail(f"{where}: ran with {got}, not {want}")
        keys = [(want["base_seed"] + k, 0) for k in range(want["trials"])]
        trials = {(t["seed"], 0): t for t in listed}
    if len(listed) != len(keys) or trials.keys() != set(keys):
        fail(f"{where}: {len(listed)} trials, {len(keys)} scenes expected")
    return trials


def wilson(k: int, n: int) -> tuple[float, float]:
    if n == 0:
        return 0.0, 1.0
    z2 = 1.96**2
    p = k / n
    half = 1.96 * math.sqrt(p * (1 - p) / n + z2 / (4 * n * n))
    return max((p + z2 / (2 * n) - half) / (1 + z2 / n), 0.0), (p + z2 / (2 * n) + half) / (1 + z2 / n)


def groups(name: str, trials: dict) -> list[tuple[str, list, float | None]]:
    """(label, scenes, limit for lost starts) of every row that the series has."""
    limit = SERIES[name]["limit"]
    if "scenes" in SERIES[name]["config"]:
        return [(f"{name}, {arm}", [k for k in trials if k[1] == a], limit[a]) for a, arm in enumerate(ARMS)]
    if "in_view" not in SERIES[name]["config"]:
        return [(name, list(trials), limit)]
    rows = []
    for (lo, hi, band), lim in zip(BANDS, limit):
        rows.append((f"{name}, {band} in the image", [k for k, t in trials.items() if lo <= t["in_view"] < hi], lim))
    if sum(len(keys) for _, keys, _ in rows) != len(trials):
        fail(f"{name}: a scene is in no band")
    return rows


def scene_of(name: str, seed: int) -> tuple[str, int]:
    """A scene counts once over the finishes of the second part and over the arms in clutter."""
    return name.split(" x")[0], seed


def judge(out: Path) -> str:
    wrong: dict[str, set] = {v: set() for v in VERSIONS}
    missed: list[str] = []
    for name in SERIES:
        trials = {v: load(out, v, name) for v in VERSIONS}
        given = ("placement_mm_deg", "second_part_mm", "in_view", "twin_in_view")
        differ = sum(any(t.get(g) != trials["full"][k].get(g) for g in given) for k, t in trials["old"].items())
        print(f"{name}: placement and share in the image differ between the programs in {differ} of {len(trials['old'])}")
        for label, keys, limit in groups(name, trials["old"]):
            bins = {v: {k: bin_of(trials[v][k])[0] for k in keys} for v in VERSIONS}
            print(f"{label} ({len(keys)} scenes)")
            clutter_row = "scenes" in SERIES[name]["config"]
            # In clutter small errors are the normal case, so a small one before counts as right.
            good = ("right", "small") if clutter_row else ("right",)
            before = [k for k in keys if bins["old"][k] in good]
            for v in VERSIONS:
                count = Counter(bins[v].values())
                if sum(count.values()) != len(keys):
                    fail(f"{label}: a scene is in no bin")
                wrong[v] |= {scene_of(name, k[0]) for k in keys if bins[v][k] == "wrong"}
                line = f"  {v:5} " + " ".join(f"{b} {count[b]:4}" for b in ("right", "small", "wrong", "refused"))
                if v != "old":
                    lost = sum(bins[v][k] == "refused" for k in before)
                    lo, hi = wilson(lost, len(before))
                    worse = sum(bins["old"][k] == "right" and bins[v][k] == "small" for k in keys)
                    line += f" | lost {lost} of {len(before)} [{100 * lo:.2f}, {100 * hi:.2f}] %"
                    gained = sum(bins["old"][k] == "refused" and bins[v][k] == "right" for k in keys)
                    line += f", gained {gained}, right before and small now {worse}"
                    if limit is not None:
                        line += f" | limit {100 * limit:g} %: {'met' if hi <= limit else 'MISSED'}"
                        if hi > limit:
                            missed.append(label)
                print(line)
                shares = [(trials[v][k].get("other_place_support") or 0.0, bins[v][k] != "refused") for k in keys]
                if v == "full":
                    taken, refused = ([s for s, accepted in shares if accepted is a] for a in (True, False))
                    print(f"        share at a second place: accepted at most {max(taken, default=0):.3f}, "
                          f"refused at most {max(refused, default=0):.3f}")
                    if clutter_row:
                        beside = [(trials[v][k].get("other_place_support"), trials[v][k]["twin_in_view"]) for k in keys]
                        there, empty = ([s for s, twin in beside if s is not None and twin is t] for t in (True, False))
                        print(f"        twin in view: {len(there)} shares, lowest {min(there, default=1):.3f}; "
                              f"no twin: {len(empty)} shares, highest {max(empty, default=0):.3f}")
                for k in keys:
                    result, accepted = bin_of(trials[v][k])
                    error = trials[v][k]["error_mm_deg"]
                    if accepted and (result == "wrong" or error[0] > LIST_ABOVE_MM):
                        shown = "no error given" if error is None else f"{error[0]:.2f} mm {error[1]:.2f}°"
                        print(f"        {result}: seed {k[0]}, {trials[v][k].get('score') or trials[v][k]['outcome']}, {shown}")
    print("scenes with a wrong pose:", ", ".join(f"{v} {len(wrong[v])}" for v in VERSIONS))
    print("limits missed:", "; ".join(missed) or "none")
    return verdict(len(wrong["old"]), len(wrong["full"]), bool(missed))


def verdict(wrong_old: int, wrong_full: int, missed: bool) -> str:
    lines = []
    if wrong_full:
        lines.append("#257 stays open: the claim that wrong poses are gone is withdrawn")
        lines.append("merge" if wrong_full < wrong_old else "do not merge")
    else:
        lines.append("#257 is solved, merge")
    lines.append("#258 stays open: a limit for lost starts is missed" if missed else "#258: all limits met")
    if not wrong_full and not missed:
        lines.append("all criteria met: #257 and #258 are solved")
    return "\n".join(lines)


def main() -> None:
    if len(sys.argv) != 4 or sys.argv[1] not in ("run", "judge"):
        sys.exit(__doc__)
    programs, out = Path(sys.argv[2]), Path(sys.argv[3])
    if sys.argv[1] == "run":
        run(programs, out)
    else:
        check_programs(programs)
        print(judge(out))


if __name__ == "__main__":
    main()
