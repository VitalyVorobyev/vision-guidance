#!/usr/bin/env python3
"""Runs and judges the final seeds of the contour runs with a tool (docs/dev/results/tool-tip.md).
Every bound, seed and named preset here is the one of that page.

    python3 scripts/tool_tip_confirmation.py run      <vg-cli> <repository> <out>
    python3 scripts/tool_tip_confirmation.py rehearse <vg-cli> <repository> <out>
    python3 scripts/tool_tip_confirmation.py judge    <out>

`rehearse` goes the same way with the development seed 1 in two cells and one reference, and marks
its folder and its verdict as a rehearsal. The seeds of `run` may be seen once.

Both refuse another program, cell or robot file, and a folder that is not empty. They print only how
many runs are done. `judge` refuses to print anything before all runs are written, and if a result
was changed since.
"""

from __future__ import annotations

import copy
import hashlib
import json
import math
import os
import re
import shutil
import statistics
import subprocess
import sys
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

PROGRAM_SHA256 = "61c13274662b9dff3ede2c7845a65d440578c759bcc518620c91c6253cd96f5b"
FILES_SHA256 = {
    "assets/cells/ur5e-bench.json": "745e60940d5931edd4df9497c9387026795c4d4e29af0f44104352a1d921d009",
    "assets/cells/irb1200-bench.json": "08b284cd407ebd1fa40fc1a2d7bda076b1b4fc730adf7488822c1bbf46c36413",
    "assets/cells/irb1200-other-cameras.json": "abbf7146bd11a2514db25ad3c3f34f6049456411e9353774253e4bd68c4b25ba",
    "assets/robots/ur5e/robot.json": "34e1c04dfca12fa60cbe70d61d8d40ae047feda2a3a6bb06d7f91a51474d2f89",
    "assets/robots/ur5e/robot.urdf": "0b15491fb082a87521d4c11a38bf957c6ee61cf6b13865648ce887ef5006add7",
    "assets/robots/abb_irb1200_5_90/robot.json": "0294b3a288a88380038bc6ff13e1a30ed641f48dbc33b3743c84766a33c7d7d0",
    "assets/robots/abb_irb1200_5_90/robot.urdf": "2aa5443867ce1c4ef4c5e2bbfeb7ff2dfbec15e7904a69b374b4ceb496646a2e",
}
WORKERS = 5  # runs at the same time, each with one thread

# The presets that follow an edge, with their own seeds.
PRESETS = {
    "e0_calibration_mismatch": 104,
    "e0_line_follow_disturbance": 103,
    "e0_lost_observation_stop": 105,
    "e1_external_line_open_loop": 201,
    "e2_hybrid_textured_ablation": 203,
    "e2_unknown_contour_suite": 202,
    "e3_dynamic_constant_velocity": 301,
    "e3_dynamic_sinusoidal": 302,
    "e3_false_proposal_rejection": 304,
    "e3_multirate_occlusion_recovery": 303,
    "e4_eye_in_hand_contour_follow": 401,
    "e4_harsh_photometric": 404,
    "e4_occlusion_hold_stop": 403,
    "e4_open_loop_baseline": 401,
    "e4_photometric_cross_polarized": 408,
    "e4_photometric_metallic_glare": 407,
    "e4_servo_lag_burst_loss": 405,
    "e4_specular_glare": 505,
    "e6_prior_guided_acquisition_moved": 601,
    "e6_prior_guided_acquisition_scaled": 602,
}

GIVEN_PATH = {
    "e1_external_line_open_loop",
    "e2_unknown_contour_suite",
    "e2_hybrid_textured_ablation",
    "e4_open_loop_baseline",
}
CONTOUR = "e4_eye_in_hand_contour_follow"
SCALED = "e6_prior_guided_acquisition_scaled"
GLARE = "e4_photometric_metallic_glare"
CALIBRATION = "e0_calibration_mismatch"

# cell: (reference, distance from the tool link to the tip in mm, hash of the content in a log).
# The hashes are those of the development runs. OWN is the ABB cell with its own, measured tool.
REFERENCES = {"ref": "e2c98bb6ab23b723", "refM": "a7d31d1c9f85048f", "refN": "2257140a04fbde69"}
CELLS = {
    "T0": ("ref", 385.0, "54c617913c990eac"),
    "T10": ("ref", 385.0, "d9e051b127388538"),
    "T59": ("ref", 385.0, "e9a6c9bef44cd7ed"),
    "T90": ("ref", 385.0, "bf8533b4ce2e617b"),
    "M": ("refM", 375.0, "01c8240795170ce3"),
    "N": ("refN", 375.0, "938b0303b4d553c6"),
}
OWN = ("OWN", "refN", 374.3)

SHARED_SEEDS = (9001, 9002, 9003)
OWN_SEED = 9004
REHEARSAL_SEEDS = (1,)
REHEARSAL_CELLS = ("T0", "T59")

# Named in advance: the only reasons a run may fail by without a miss, as `kinds` writes them.
OVER_CROSS_TRACK = "cross_track_rms_mm # > gate #"
OVER_YAW = "yaw_rms_deg # > gate #"
NO_STOP = "controller did not stop; expected a stop because of lost observations at # to # s"
MAY_FAIL = {
    "T59": {"e3_multirate_occlusion_recovery": {OVER_CROSS_TRACK, OVER_YAW}, GLARE: {NO_STOP}},
    "M": {"e2_hybrid_textured_ablation": {OVER_YAW}, GLARE: {NO_STOP}},
    "N": {"e2_hybrid_textured_ablation": {OVER_YAW}, GLARE: {NO_STOP}},
}
# The glare preset has no limits for a run that works. These are the ones of the preset that differs
# from it only by the filters, `e4_photometric_cross_polarized`: field of the summary, limit.
GLARE_LIMITS = (("cross_track_rms_mm", 0.55), ("yaw_rms_deg", 4.0))
GLARE_PROGRESS = 0.15
# A run that fails like its reference may stop this much earlier (s).
STOPS_EARLIER_S = 0.5
FAILS_LIKE_REFERENCE = {("N", "e3_dynamic_constant_velocity")}
REFUSED = {
    ("N", SCALED): "Error: perception failed: Hybrid EdgeTracker rejected contour "
    "(provider=truth_perturbed_sim, support=0.00, reject=Some(TooFewObserved))",
}
# Known before the final seeds. It only marks a line and never changes a verdict.
EXPECTED_MISSES = {
    ("T0", CALIBRATION),
    ("M", "e3_multirate_occlusion_recovery"),
    ("M", "e3_false_proposal_rejection"),
    ("T10", SCALED),
    *((cell, "e4_photometric_cross_polarized") for cell in ("T59", "M", "N")),
}
POSSIBLE_MISSES = {("T90", "e4_specular_glare")}
SEEN_BEFORE = {
    *((cell, "e0_line_follow_disturbance") for cell in ("T0", "T59", "T90")),
    *((cell, "e1_external_line_open_loop") for cell in CELLS),
    ("OWN", CONTOUR),
}
# Steady cross-track (mm) and yaw error (deg) of `e0_calibration_mismatch`, as calculated.
STEADY = {
    "ref": (3.00, 1.50), "T0": (3.00, 1.50), "T10": (3.00, 1.50), "T59": (3.02, 1.50),
    "T90": (0.08, 1.50), "refM": (3.00, 1.50), "refN": (3.00, 1.50), "M": (3.04, 1.52), "N": (3.04, 1.52),
}
STEADY_WITHIN = (0.03, 0.03)
TILT_ABOVE_REFERENCE_DEG = 0.02
SMALLEST_RADIUS_MM = 16.0

Job = tuple[str, str, "int | None"]  # cell or reference, preset, seed; None is the preset's own


def fail(message: str) -> None:
    sys.exit(f"stopped: {message}")


def sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def grid(rehearsal: bool) -> tuple[dict, tuple]:
    """The cells that are compared with a reference, and the seeds."""
    if rehearsal:
        return {name: CELLS[name] for name in REHEARSAL_CELLS}, REHEARSAL_SEEDS
    return CELLS, (None, *SHARED_SEEDS)


def jobs(rehearsal: bool) -> list[Job]:
    """Every run of the measurement."""
    cells, seeds = grid(rehearsal)
    references = dict.fromkeys(cells[name][0] for name in cells)
    work: list[Job] = [(cell, slug, seed) for seed in seeds for cell in (*references, *cells) for slug in PRESETS]
    if rehearsal:
        return work
    return [*work, (OWN[0], CONTOUR, None), (OWN[0], CONTOUR, OWN_SEED), (OWN[1], CONTOUR, OWN_SEED)]


def seed_of(job: Job) -> int:
    _, slug, seed = job
    return PRESETS[slug] if seed is None else seed


def result_path(out: Path, job: Job) -> Path:
    cell, slug, seed = job
    return out / "runs" / f"{cell}-{'own' if seed is None else seed}" / f"{slug}.json"


def wrist_camera(cell: dict) -> dict:
    return next(c for c in cell["scene"]["cameras"] if c["id"] == "cam_eih")["parent_se3_self"]


def with_tool(cell: dict, z_m: float) -> dict:
    cell = copy.deepcopy(cell)
    pose = {"rotation": [0.0, 0.0, 0.0, 1.0], "translation": [0.0, 0.0, z_m]}
    cell["tools"] = [{"id": "torch", "parent_se3_self": pose}]
    cell["uncertainty"]["tools"] = {"torch": None}
    return cell


def lenses_of(cell: dict, other: dict) -> dict:
    """`cell` with the lenses and the pixels of `other`."""
    cell = copy.deepcopy(cell)
    for camera, source in zip(cell["scene"]["cameras"], other["scene"]["cameras"], strict=True):
        if camera["id"] != source["id"]:
            fail("the cameras of the two cells differ")
        camera["params"]["intrinsics"] = source["params"]["intrinsics"]
        camera["resolution"] = source["resolution"]
    return cell


def make_cells(repository: Path) -> dict[str, dict]:
    bench, abb, other = (
        json.loads((repository / f"assets/cells/{name}.json").read_text())
        for name in ("ur5e-bench", "irb1200-bench", "irb1200-other-cameras")
    )
    bare = copy.deepcopy(other)
    del bare["tools"], bare["uncertainty"]["tools"]
    bare["scene"]["description"] = bare["scene"]["description"].removesuffix(", and a straight torch whose tip was measured")
    cells = {"refM": abb, "refN": lenses_of(abb, bare), "T0": with_tool(bench, 0.385)}
    cells["refN"]["scene"]["description"] = bare["scene"]["description"]
    for name, beside_m in (("T10", 0.010), ("T59", 0.059)):
        cells[name] = with_tool(bench, 0.385)
        wrist_camera(cells[name])["translation"][1] = -beside_m
    cells["T90"] = with_tool(bench, 0.385)
    half = math.sqrt(0.5)
    wrist_camera(cells["T90"])["rotation"] = [0.0, 0.0, half, half]
    cells["M"] = with_tool(lenses_of(bare, abb), 0.375)
    cells["N"] = with_tool(bare, 0.375)
    cells["OWN"] = other
    return cells


def check_program(program: Path) -> None:
    if sha256(program) != PROGRAM_SHA256:
        fail(f"{program} has the checksum {sha256(program)}, not {PROGRAM_SHA256}")


def run(program: Path, repository: Path, out: Path, rehearsal: bool) -> None:
    check_program(program)
    for name, expected in FILES_SHA256.items():
        if sha256(repository / name) != expected:
            fail(f"{name} is another file than the one of the page")
    if out.exists() and any(out.iterdir()):
        fail(f"{out} is not empty")

    (out / "cells").mkdir(parents=True)
    for name, cell in make_cells(repository).items():
        (out / "cells" / f"{name}.json").write_text(json.dumps(cell, indent=1))
    for robot in ("ur5e", "abb_irb1200_5_90"):
        shutil.copytree(repository / "assets/robots" / robot, out / "robots" / robot)

    environment = os.environ | {"RAYON_NUM_THREADS": "1"}

    def one(job: Job) -> None:
        cell, slug, _ = job
        path = result_path(out, job)
        path.parent.mkdir(parents=True, exist_ok=True)
        args = [str(program.resolve()), "run", slug, "--seed", str(seed_of(job)), "--out", str(path)]
        args += [] if cell == "ref" else ["--cell", str(out / "cells" / f"{cell}.json")]
        with path.with_suffix(".txt").open("w") as log:
            subprocess.run(args, stdout=log, stderr=subprocess.STDOUT, check=False, env=environment)

    work = jobs(rehearsal)
    with ThreadPoolExecutor(WORKERS) as pool:
        for done, _ in enumerate(pool.map(one, work), 1):
            if done % 20 == 0 or done == len(work):
                print(time.strftime("%H:%M"), f"{done} of {len(work)} runs", flush=True)
    check_program(program)
    written = {str(p.relative_to(out)): sha256(p) for p in sorted(out.rglob("*")) if p.is_file()}
    record = {"rehearsal": rehearsal, "program": PROGRAM_SHA256, "files": written}
    (out / "written.json").write_text(json.dumps(record, indent=1))
    print("all runs are written" + (", REHEARSAL" if rehearsal else ""))


def check_written(out: Path) -> bool:
    """Whether the folder holds a rehearsal; stops if a run is missing or was changed."""
    try:
        written = json.loads((out / "written.json").read_text())
    except (OSError, ValueError):
        fail("the runs are not complete, so no result is read")
    if written["program"] != PROGRAM_SHA256:
        fail("the runs are of another program")
    for name, expected in written["files"].items():
        path = out / name
        if not path.is_file() or sha256(path) != expected:
            fail(f"{name} is missing or was changed after the runs")
    for job in jobs(written["rehearsal"]):
        if str(result_path(out, job).with_suffix(".txt").relative_to(out)) not in written["files"]:
            fail(f"no output of {job}")
    return written["rehearsal"]


def load(out: Path, job: Job) -> dict | None:
    """The log of a run after a check that it is the run of the page; `None` if it was refused."""
    cell, slug, _ = job
    path = result_path(out, job)
    if not path.exists():
        return None
    log = json.loads(path.read_text())
    expected = seed_of(job)
    ran = (log["scenario_id"], log["seed"], log["config"]["seed"])
    if ran != (slug, expected, expected):
        fail(f"{job} ran as {ran}")
    content = CELLS[cell][2] if cell in CELLS else REFERENCES.get(cell)
    if content is not None and log["cell"]["content_hash"] != content:
        fail(f"{job} ran in the cell {log['cell']}")
    if (log.get("tool") is None) != (cell in REFERENCES) or log["config"].get("tool_error_mm_deg"):
        fail(f"{job} ran with another tool")
    return log


def rms(values: list[float]) -> float:
    return math.sqrt(sum(v * v for v in values) / len(values)) if values else math.nan


def error_rms(log: dict, name: str) -> float:
    return rms([v for s in log["steps"] if (v := s["error"].get(name)) is not None])


def lean_mm(log: dict, length_mm: float) -> float:
    """RMS distance, seen from above, between the tool link and a point `length_mm` in front."""
    out = []
    for step in log["steps"]:
        x, y, z, w = step["true_world_se3_tcp"]["rotation"]
        out.append(math.hypot(2 * (x * z + y * w), 2 * (y * z - x * w)))
    return length_mm * rms(out)


def noise_deg(log: dict) -> float:
    """Noise of the edge angle from one image to the next."""
    angles, last = [], None
    for step in log["steps"]:
        seen = step["observation"]
        if seen["seq"] == last or seen.get("perception_yaw_err_deg") is None:
            continue
        last = seen["seq"]
        angles.append(seen["perception_yaw_err_deg"])
    if len(angles) <= 5:
        return 0.0
    steps = [abs(b - a) for a, b in zip(angles, angles[1:])]
    return statistics.median(steps) / 0.6745 / math.sqrt(2.0)


def bounds(cell: str, slug: str, reference: dict, length_mm: float) -> tuple[bool, list[float | None]]:
    """Whether better counts like worse, and the bounds for cross-track (mm), yaw (deg), height (mm)."""
    lean, noise = lean_mm(reference, length_mm), noise_deg(reference)
    yaw = 0.05 + math.degrees(lean / SMALLEST_RADIUS_MM)
    if cell == "T0":
        return True, [0.02 + lean, yaw, None]
    abb = cell in ("M", "N", "OWN")
    if slug in GIVEN_PATH:
        return (False, [0.02 + lean, yaw, 0.02 + lean]) if abb else (True, [0.001, 0.001, 0.001])
    side = 0.07 if cell == "T59" else 0.03
    share = 0.5 if cell == "T59" else 0.25
    return False, [side + lean, yaw + share * noise, 0.02 + (lean if abb else 0.0)]


def kinds(log: dict) -> set[str]:
    """What a run failed by, without the numbers."""
    return {re.sub(r"[-+]?\d+(\.\d+)?", "#", re.sub(r"\(.*\)", "", why)).strip() for why in log["summary"]["failure_reasons"]}


def outside(cell: str, slug: str, log: dict, reference: dict, given_reference: dict | None, length_mm: float) -> dict[str, str]:
    """The bounds against the reference that the run does not keep, each with its text."""
    both_ways, limits = bounds(cell, slug, reference, length_mm)
    # On a given path the camera takes no part, so T10, T59 and T90 are compared with T0.
    against = given_reference if slug in GIVEN_PATH and cell in ("T10", "T59", "T90") else reference
    texts = {}
    for (name, field, unit), limit in zip(
        (("cross-track", "cross_track_mm", "mm"), ("yaw", "yaw_deg", "deg"), ("height", "standoff_mm", "mm")), limits
    ):
        before, now = error_rms(against, field), error_rms(log, field)
        change = now - before
        if limit is not None and not (abs(change) if both_ways else change) <= limit:
            texts[name] = f"{name} {before:.3f} -> {now:.3f} {unit} ({change:+.3f}, bound {limit:.3f})"
    before, now = (x["summary"]["tilt_rms_deg"] for x in (reference, log))
    if not now - before <= TILT_ABOVE_REFERENCE_DEG:
        texts["tilt"] = f"tilt {before:.3f} -> {now:.3f} deg (bound +{TILT_ABOVE_REFERENCE_DEG})"
    return texts


def stop_time(log: dict) -> float | None:
    return next((s["sim_time_s"] for s in log["steps"] if s["command"]["status"] == "stopped"), None)


def stop_and_progress(log: dict) -> str:
    stop = stop_time(log)
    return f"{'no stop' if stop is None else f'stop at {stop:.2f} s'}, progress {log['summary']['final_progress_frac']:.3f}"


def fails_like_reference(log: dict, reference: dict) -> bool:
    """Whether both miss the same limits, or stop for the same reason, and the run not much earlier."""
    if reference["summary"]["success"] or not kinds(log) or not kinds(log) <= kinds(reference):
        return False
    stop, reference_stop = stop_time(log), stop_time(reference)
    if stop is None:
        return True
    return reference_stop is not None and stop >= reference_stop - STOPS_EARLIER_S - 1e-9


def beyond_glare_limits(log: dict) -> list[str]:
    """The limits that a run keeps where the glare does not stop it."""
    summary = log["summary"]
    texts = [
        f"{name} {summary[name]} > {limit}, the limit with crossed filters"
        for name, limit in GLARE_LIMITS
        if summary[name] is None or not summary[name] <= limit
    ]
    progress = summary["final_progress_frac"]
    if progress is None or not progress >= GLARE_PROGRESS:
        texts.append(f"progress {progress} < {GLARE_PROGRESS}, the limit with crossed filters")
    return texts


def verdict(cell: str, slug: str, log: dict | None, reference: dict | None, beyond: dict[str, str], output: str) -> str:
    """`output` is the last line that the program printed."""
    if log is None:
        return "refused" if REFUSED.get((cell, slug)) == output else "MISS"
    if (cell, slug) in REFUSED or reference is None:
        return "MISS"
    passed, reference_passed = log["summary"]["success"], reference["summary"]["success"]
    if (cell, slug) in FAILS_LIKE_REFERENCE and (passed or reference_passed):
        return "MISS"
    named = bool(kinds(log)) and kinds(log) <= MAY_FAIL.get(cell, {}).get(slug, set())
    if named and slug == GLARE:
        # The glare stops the reference before it moves, so its yaw is no measure for a run that works.
        return "named" if beyond.keys() <= {"yaw"} and not beyond_glare_limits(log) else "MISS"
    if beyond:
        return "MISS"
    if passed:
        return "pass"
    if fails_like_reference(log, reference):
        return "reference fails"
    return "named" if named else "MISS"


def last_second(log: dict, name: str) -> float:
    end = log["steps"][-1]["sim_time_s"]
    values = [s["error"][name] for s in log["steps"] if s["sim_time_s"] > end - 1.0]
    return abs(sum(values) / len(values))


def judge(out: Path) -> None:
    rehearsal = check_written(out)
    cells, seeds = grid(rehearsal)
    show = lambda seed: "own" if seed is None else str(seed)
    order = ("pass", "reference fails", "named", "refused", "MISS")
    table, misses, others, opposite, worst_tilt = [], [], [], [], {}
    inside_limits: dict[tuple[str, str], int] = {}

    def one(cell: str, slug: str, seed: int | None, reference_name: str, length_mm: float) -> str:
        log, reference = load(out, (cell, slug, seed)), load(out, (reference_name, slug, seed))
        given = load(out, ("T0", slug, seed)) if cell in ("T10", "T59", "T90") else None
        beyond = {} if log is None or reference is None else outside(cell, slug, log, reference, given, length_mm)
        printed = result_path(out, (cell, slug, seed)).with_suffix(".txt").read_text().strip().splitlines()[-1:]
        result = verdict(cell, slug, log, reference, beyond, "".join(printed))
        if log is not None and log["summary"]["success"]:
            inside_limits[cell, show(seed)] = inside_limits.get((cell, show(seed)), 0) + 1
        if log is not None and reference is not None:
            tilt = log["summary"]["tilt_rms_deg"] - reference["summary"]["tilt_rms_deg"]
            worst_tilt[cell] = max(worst_tilt.get(cell, (-math.inf,)), (tilt, slug, show(seed)))
            if log["summary"]["success"] and not reference["summary"]["success"]:
                opposite.append(f"{cell} {show(seed)} {slug}: {'; '.join(reference['summary']['failure_reasons'])}")
        marks = [text for there, text in (
            (seed is None and (cell, slug) in SEEN_BEFORE, "seen before"),
            ((cell, slug) in EXPECTED_MISSES, "expected"),
            ((cell, slug) in POSSIBLE_MISSES, "possible miss"),
        ) if there]
        why = printed if log is None else [*beyond.values(), *log["summary"]["failure_reasons"]]
        if log is not None and slug == GLARE and not log["summary"]["success"]:
            why += beyond_glare_limits(log)
        if log is not None and reference is not None and not log["summary"]["success"] and not reference["summary"]["success"]:
            why.append(f"{stop_and_progress(log)}; reference: {stop_and_progress(reference)}")
        line = f"{cell} {show(seed)} {slug}{' [' + ', '.join(marks) + ']' if marks else ''}: {'; '.join(why) or 'inside all bounds'}"
        if result == "MISS":
            misses.append(line)
        elif result != "pass" or marks or beyond:
            others.append(f"{result}: {line}")
        return result

    for cell, (reference_name, length_mm, _) in cells.items():
        for seed in seeds:
            results = [one(cell, slug, seed, reference_name, length_mm) for slug in PRESETS]
            table.append((cell, show(seed), [results.count(name) for name in order]))
    if rehearsal:
        print("REHEARSAL with development seeds. This is no result.\n")
    print("A miss breaks a limit of its preset or a bound against the reference. The last column")
    print("counts the runs that keep the limits of their preset, with or without the bounds.")
    print("cell  seed  " + "  ".join(order) + "  inside the limits")
    for cell, seed, counts in table:
        print(f"{cell:5} {seed:5} " + "  ".join(f"{n:{len(name)}}" for n, name in zip(counts, order)) + f"  {inside_limits.get((cell, seed), 0):4}")
    if not rehearsal:
        print("\nThe ABB cell with its own tool")
        for seed in (None, OWN_SEED):
            print(f"  {show(seed)}: {one(OWN[0], CONTOUR, seed, OWN[1], OWN[2])}")
    for title, lines in (("Misses", misses), ("Other runs that are no plain pass", others), ("Passes where the reference fails", opposite)):
        print(f"\n{title}: {len(lines)}")
        print("\n".join(f"  {line}" for line in lines) or "  none")

    print("\nLargest tilt above the reference (deg RMS), preset, seed")
    for cell, (tilt, slug, seed) in worst_tilt.items():
        print(f"  {cell:4} {tilt:+.4f} {slug} {seed}")
    print(f"\nSteady error of {CALIBRATION}: calculated, then measured; cross-track (mm) / yaw (deg)")
    for cell, expected in STEADY.items():
        if cell not in cells and cell not in {name for name, _, _ in cells.values()}:
            continue
        found = []
        for seed in seeds:
            log = load(out, (cell, CALIBRATION, seed))
            values = (last_second(log, "cross_track_mm"), last_second(log, "yaw_deg")) if log else (math.nan, math.nan)
            missed = any(not abs(v - e) <= w for v, e, w in zip(values, expected, STEADY_WITHIN))
            found.append(f"{values[0]:.3f} / {values[1]:.3f}{' MISS' if missed else ''}")
        print(f"  {cell:5} {expected[0]:.2f} / {expected[1]:.2f}: " + ", ".join(found))


def main() -> None:
    if len(sys.argv) == 5 and sys.argv[1] in ("run", "rehearse"):
        run(*map(Path, sys.argv[2:]), rehearsal=sys.argv[1] == "rehearse")
    elif len(sys.argv) == 3 and sys.argv[1] == "judge":
        judge(Path(sys.argv[2]))
    else:
        sys.exit(__doc__)


if __name__ == "__main__":
    main()
