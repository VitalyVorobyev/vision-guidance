#!/usr/bin/env python3
"""Seeded scenes for the laser seam follower, run through `vg-cli`.

    cargo build --release -p vg-cli
    python3 scripts/seam_scenes.py run before.json
    python3 scripts/seam_scenes.py run after.json --cell assets/cells/irb1200-bench.json
    python3 scripts/seam_scenes.py compare before.json after.json

`run` executes every E5 preset once and each kind of scene below for N seeds, and writes the run
summaries. Every scene starts from an exported preset and keeps its limits. The seed sets the
drawn values and the image noise. `compare` prints the median and the worst value of each error,
how many runs pass, and which runs pass in one file only.
"""

import argparse
import copy
import json
import os
import random
import statistics
import subprocess
import sys
import tempfile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
PRESETS = [
    "e5_tilted_plane_laser", "e5_curved_surface_seam", "e5_laser_calib_mismatch",
    "e5_grazing_ray_guard", "e5_lap_joint_laser", "e5_fillet_corner_laser",
    "e5_variable_gap_adaptive_speed", "e5_blind_search_and_lock",
    "e5_overhead_guided_laser_lock", "e5_cross_sensor_calib_watchdog",
    "e5_spatter_and_moving_seam",
]  # fmt: skip
METRICS = {
    "cross-track mm": "cross_track_rms_mm",
    "stand-off mm": "standoff_rms_mm",
    "tilt deg": "normal_rms_deg",
    "rotation deg": "yaw_rms_deg",
}


def move(cfg, rng):
    """Let the panel move and turn during the run."""
    motion = cfg["object_motion"]
    motion["vx_mm_s"] = rng.uniform(-4, 4)
    motion["vy_mm_s"] = rng.uniform(-7, 7)
    motion["omega_deg_s"] = rng.uniform(-1.5, 1.5)


def calm(cfg):
    """Take the spatter and the ghost reflection out of the image."""
    cfg["laser"]["hazards"].update(ghost_reflection_strength=0.0, spatter_blob_count=0)


def deepen(cfg, depth_mm):
    """Make the groove `depth_mm` deep, with the flank angle of the presets."""
    cfg["surface_3d"]["groove_depth_m"] = depth_mm / 1000
    cfg["surface_3d"]["groove_half_width_m"] = 0.0055 + 1.1 * (depth_mm / 1000 - 0.0035)


def scenes(preset, seed0, count):
    """Yield (kind, seed, config). `preset(slug)` gives a fresh copy of an exported preset."""
    for i in range(count):
        def draw(slug, offset, **tilt):
            cfg, rng = preset(slug), random.Random(seed0 + offset + i)
            cfg["seed"] = seed0 + offset + i
            cfg["surface_3d"].update({k: rng.uniform(-a, a) for k, a in tilt.items()})
            return cfg, rng

        cfg, rng = draw("e5_variable_gap_adaptive_speed", 0, tilt_x_deg=10, tilt_y_deg=10)
        cfg["surface_3d"]["lateral_amp_m"] = rng.uniform(0.004, 0.014) * rng.choice([-1, 1])
        cfg["surface_3d"]["lateral_wavelength_m"] = rng.uniform(0.20, 0.36)
        yield "variable gap", cfg["seed"], cfg

        for radius_m in (0.18, 0.28, 0.45, 0.90):
            cfg, _ = draw("e5_curved_surface_seam", 1000, roll_deg=10)
            cfg["surface_3d"]["radius_m"] = radius_m
            yield f"radius {radius_m * 1000:.0f} mm", cfg["seed"], cfg

        cfg, rng = draw("e5_spatter_and_moving_seam", 2000, tilt_x_deg=10, tilt_y_deg=10)
        move(cfg, rng)
        yield "moving, spatter", cfg["seed"], cfg
        clean = copy.deepcopy(cfg)
        calm(clean)
        yield "moving, clean", cfg["seed"], clean
        still = copy.deepcopy(cfg)
        still["object_motion"].update(vx_mm_s=0.0, vy_mm_s=0.0, omega_deg_s=0.0)
        yield "still, spatter", cfg["seed"], still

        for kind, slug, offset in (
            ("misplaced panel", "e5_tilted_plane_laser", 3000),
            ("misplaced lap joint", "e5_lap_joint_laser", 5000),
            ("misplaced fillet", "e5_fillet_corner_laser", 6000),
        ):
            cfg, rng = draw(slug, offset, tilt_x_deg=12, tilt_y_deg=12)
            cfg["laser"]["panel_pose_offset_mm_deg"] = [rng.uniform(-a, a) for a in (4, 4, 6)]
            yield kind, cfg["seed"], cfg

        cfg, rng = draw("e5_blind_search_and_lock", 4000, tilt_x_deg=10, tilt_y_deg=10)
        offset = [0.0, rng.uniform(-90, 90), rng.uniform(-8, 10), rng.uniform(-8, 8)]
        cfg["laser"]["initial_search_offset_mm_deg"] = offset
        yield "search", cfg["seed"], cfg

        # Deeper grooves than in any preset, up to the deepest that a scenario may have.
        for depth_mm in (3.5, 8, 15, 20, 30):
            for turn_deg in (3, 6):
                cfg, rng = draw("e5_tilted_plane_laser", 7000, tilt_x_deg=10, tilt_y_deg=10)
                deepen(cfg, depth_mm)
                turn = turn_deg * rng.choice([-1, 1])
                cfg["laser"]["panel_pose_offset_mm_deg"] = [0.0, 0.0, turn]
                yield f"{depth_mm:g} mm deep, turned {turn_deg} deg", cfg["seed"], cfg
        for depth_mm in (8, 12):
            cfg, rng = draw("e5_spatter_and_moving_seam", 8000, tilt_x_deg=10, tilt_y_deg=10)
            deepen(cfg, depth_mm)
            move(cfg, rng)
            calm(cfg)
            yield f"{depth_mm} mm deep, moving", cfg["seed"], cfg

        # The laser line first shows only a part of these grooves.
        for kind, slug in (
            ("search", "e5_blind_search_and_lock"),
            ("overhead", "e5_overhead_guided_laser_lock"),
        ):
            for depth_mm in (3.5, 8, 12, 16):
                cfg, _ = draw(slug, 9000, tilt_x_deg=15, tilt_y_deg=15)
                deepen(cfg, depth_mm)
                yield f"{kind}, {depth_mm:g} mm deep", cfg["seed"], cfg

        for kind, slug, offset in (
            ("groove", "e5_tilted_plane_laser", 10000),
            ("lap joint", "e5_lap_joint_laser", 11000),
            ("fillet", "e5_fillet_corner_laser", 12000),
            ("overhead", "e5_overhead_guided_laser_lock", 13000),
        ):
            cfg, rng = draw(slug, offset, tilt_x_deg=10, tilt_y_deg=10)
            hazards = preset("e5_spatter_and_moving_seam")["laser"]["hazards"]
            cfg["laser"]["hazards"] = hazards
            if kind != "overhead":
                cfg["laser"]["panel_pose_offset_mm_deg"] = [rng.uniform(-a, a) for a in (2, 2, 3)]
            if kind == "groove":
                deepen(cfg, rng.uniform(3.5, 25))
            yield f"{kind}, spatter", cfg["seed"], cfg

        cfg, rng = draw("e5_tilted_plane_laser", 14000, tilt_x_deg=10, tilt_y_deg=10)
        speed_m_s = rng.uniform(0.004, 0.012)
        cfg["laser"]["control"]["nominal_speed_m_s"] = speed_m_s
        cfg["duration_s"] = 0.08 / speed_m_s
        yield "slow feed", cfg["seed"], cfg

        # The noise of the stripe is up to three times what the cell file declares.
        for kind, slug in (
            ("search", "e5_blind_search_and_lock"),
            ("overhead", "e5_overhead_guided_laser_lock"),
        ):
            cfg, rng = draw(slug, 15000, tilt_x_deg=8, tilt_y_deg=8)
            cfg["render"]["noise_std_dn"] = rng.uniform(5, 30)
            yield f"{kind}, noisy image", cfg["seed"], cfg


def run(args):
    cell = ["--cell", str(Path(args.cell).resolve())] if args.cell else []
    cli = str(Path(args.bin).resolve())

    def call(*words):
        done = subprocess.run([cli, *words, *cell], cwd=ROOT, capture_output=True, text=True)
        if done.returncode:
            sys.exit(f"vg-cli {words[0]} failed:\n{done.stderr[-2000:]}")

    with tempfile.TemporaryDirectory() as tmp:
        exported = {}
        for slug in PRESETS:
            path = f"{tmp}/{slug}.json"
            call("export-config", slug, "--out", path)
            exported[slug] = json.loads(Path(path).read_text())
        fresh = lambda slug: copy.deepcopy(exported[slug])  # noqa: E731
        jobs = [("preset", slug, fresh(slug)) for slug in PRESETS]
        jobs += scenes(fresh, args.base_seed, args.seeds)
        jobs = [job for job in jobs if args.only in job[0]]

        def one(numbered):
            n, (kind, key, cfg) = numbered
            config, log = f"{tmp}/{n}.config.json", f"{tmp}/{n}.log.json"
            Path(config).write_text(json.dumps(cfg))
            call("run", "--config", config, "--out", log)
            summary = json.loads(Path(log).read_text())["summary"]
            os.remove(log)
            return {"kind": kind, "key": key, "summary": summary}

        with ThreadPoolExecutor(args.jobs) as pool:
            runs = list(pool.map(one, enumerate(jobs)))
    Path(args.out).write_text(json.dumps(runs))
    print(f"{len(runs)} runs, {sum(r['summary']['success'] for r in runs)} pass")


def compare(args):
    files = [
        {(r["kind"], r["key"]): r["summary"] for r in json.loads(Path(f).read_text())}
        for f in (args.before, args.after)
    ]
    if files[0].keys() != files[1].keys():
        sys.exit("the files hold different scenes")
    rows = [(k[1] if k[0] == "preset" else k[0], k) for k in files[0]]
    print("median (worst), before / after\n")
    print("| Scene | " + " | ".join(METRICS) + " | pass |\n|---|" + "---|" * (len(METRICS) + 1))
    for name in dict.fromkeys(name for name, _ in rows):
        keys, cells = [k for n, k in rows if n == name], []
        for metric in METRICS.values():
            values = [[f[k].get(metric) or 0.0 for k in keys] for f in files]
            cells.append(" / ".join(f"{statistics.median(v):.3f} ({max(v):.3f})" for v in values))
        passed = " / ".join(f"{sum(f[k]['success'] for k in keys)} of {len(keys)}" for f in files)
        print(f"| {name} | " + " | ".join(cells) + f" | {passed} |")
    for text, a, b in (("fail only after", 0, 1), ("pass only after", 1, 0)):
        print(f"\n{text}:", [k for k in files[0] if files[a][k]["success"] > files[b][k]["success"]])


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    commands = parser.add_subparsers(dest="command", required=True)
    p = commands.add_parser("run")
    p.add_argument("out")
    p.add_argument("--bin", default=ROOT / "target/release/vg-cli")
    p.add_argument("--cell", help="cell file (default: the built-in cell)")
    p.add_argument("--seeds", type=int, default=30, help="scenes of each kind")
    p.add_argument("--base-seed", type=int, default=70000)
    p.add_argument("--only", default="", help="kinds whose name contains this text")
    p.add_argument("--jobs", type=int, default=4)
    p = commands.add_parser("compare")
    p.add_argument("before")
    p.add_argument("after")
    args = parser.parse_args()
    run(args) if args.command == "run" else compare(args)


if __name__ == "__main__":
    main()
