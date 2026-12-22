#!/usr/bin/env python3
"""Write a `vg-real-views/1` dataset from published robot images (ADR 0019).

Inputs: a dataset's images, and the corner observations and the hand-eye export that
`calibration-rs` publishes for it. Output: `views.json`, `calibration.json` and 8-bit grey PNGs.
`scripts/fetch-real-datasets.sh` calls this; `assets/real/ds8` was made with `--first 8 --every 4`.

    uv run --with pillow --with numpy scripts/prepare_real_dataset.py ds8 \
        --images DS8/images --observations ds8.json --calibration calibration-rs.json --out DIR
"""

import argparse
import hashlib
import json
import math
from pathlib import Path

import numpy as np
from PIL import Image

DATASETS = {
    "ds8": {
        "cameras": [0, 1],
        "cols": 14,
        "rows": 10,
        "square_mm": 52.0,
        "files": lambda cam, pose: f"camera{cam}/image{pose}",
        "source": "https://doi.org/10.15482/USDA.ADC/1340592",
        "licence": "US public domain",
        "citation": "Tabb, A. and Ahmad Yousef, K. M. (2017). Solving the robot-world "
        "hand-eye(s) calibration problem with iterative methods. Machine Vision and "
        "Applications 28, 569-590.",
    },
    "kuka_1": {
        "cameras": [0],
        "cols": 28,
        "rows": 17,
        "square_mm": 20.0,
        "files": lambda cam, pose: f"{pose + 1:02d}",
        "source": "https://github.com/ihtishamaliktk/RWHE-Calib",
        "licence": "not stated; do not redistribute",
        "citation": "Ali, I. et al. (2019). Methods for simultaneous robot-world-hand-eye "
        "calibration: a comparative study. Sensors 19(12), 2837.",
    },
}


def grey(root, stem):
    """The image as 8-bit grey (PIL's ITU-R 601 conversion of the published colour image)."""
    for ext in (".tiff", ".png"):
        path = root / (stem + ext)
        if path.exists():
            return Image.open(path).convert("L")
    raise SystemExit(f"missing image {root / stem}.tiff or .png")


def board_contrast(image, corners, cols, rows):
    """How cleanly squares alternate between dark and bright at the observed corners, 0 to 1.

    Zero when the corners do not belong to this image.
    """
    px = np.asarray(image, dtype=float)
    c = np.asarray(corners).reshape(rows, cols, 2)
    centre = (c[:-1, :-1] + c[1:, :-1] + c[:-1, 1:] + c[1:, 1:]) / 4
    u, v = np.rint(centre[..., 0]).astype(int), np.rint(centre[..., 1]).astype(int)
    val = px[v, u]
    even = np.add.outer(np.arange(rows - 1), np.arange(cols - 1)) % 2 == 0
    a, b = val[even], val[~even]
    lo, hi = (a, b) if a.mean() < b.mean() else (b, a)
    return max(0.0, float(np.percentile(hi, 5) - np.percentile(lo, 95))) / 255.0


def corner_residual(image, corners):
    """Median grey-level asymmetry around the corners.

    A chessboard corner is a saddle: opposite points have equal brightness. The value grows as
    the corners move off the image's own, so it tells two almost equal images apart.
    """
    px = np.asarray(image, dtype=float)
    out = []
    for u, v in corners:
        r = []
        for k in range(8):
            a = math.pi * k / 8
            du, dv = 4 * math.cos(a), 4 * math.sin(a)
            r.append(abs(sample(px, u + du, v + dv) - sample(px, u - du, v - dv)))
        out.append(sum(r) / len(r))
    return float(np.median(out))


def sample(px, u, v):
    i, j = int(math.floor(u)), int(math.floor(v))
    a, b = u - i, v - j
    return (
        (1 - a) * (1 - b) * px[j, i]
        + a * (1 - b) * px[j, i + 1]
        + (1 - a) * b * px[j + 1, i]
        + a * b * px[j + 1, i + 1]
    )


def ds8_translations(images):
    """Gripper position in the robot base (m) of every pose in `robot_cali.txt`."""
    lines = [x.split() for x in (images.parent / "robot_cali.txt").read_text().splitlines()]
    values = [float(x) for line in lines[1:] for x in line]
    out = []
    for m in np.asarray(values).reshape(-1, 4, 4):  # base in gripper, mm
        out.append(-m[:3, :3].T @ m[:3, 3] / 1000.0)
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument("dataset", choices=sorted(DATASETS))
    ap.add_argument("--images", type=Path, required=True)
    ap.add_argument("--observations", type=Path, required=True)
    ap.add_argument("--calibration", type=Path, required=True)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--every", type=int, default=1, help="keep every n-th view")
    ap.add_argument("--first", type=int, default=None, help="then only the first n of those")
    args = ap.parse_args()

    spec = DATASETS[args.dataset]
    obs = json.loads(args.observations.read_text())
    views = obs["input"]["views"]
    positions = ds8_translations(args.images) if args.dataset == "ds8" else None
    chosen = list(range(len(views)))[:: args.every][: args.first]

    args.out.mkdir(parents=True, exist_ok=True)
    out_views, last_pose = [], -1
    for index, view in enumerate(views):
        pose = view["meta"]["base_se3_gripper"]
        cams = view["obs"].get("cameras") or [view["obs"]]
        # A camera that did not see the whole board has no observation in that view.
        seen = [c for c in spec["cameras"] if cams[c] is not None]
        corners = {c: cams[c]["points_2d"] for c in seen}

        # The observations do not name their images. Candidates are the images taken at the
        # reported pose; DS8 visits some poses twice, and then the corners decide.
        if positions is None:
            candidates = [k for k in range(len(views) + 1) if (args.images / f"{k + 1:02d}.png").exists()]
        else:
            t = pose["translation"]
            candidates = [k for k, p in enumerate(positions) if math.dist(p, t) < 1e-4]
        scored = []
        for k in candidates:
            imgs = {c: grey(args.images, spec["files"](c, k)) for c in seen}
            contrast = min(
                board_contrast(imgs[c], corners[c], spec["cols"], spec["rows"]) for c in seen
            )
            if contrast > 0.05:
                residual = max(corner_residual(imgs[c], corners[c]) for c in seen)
                scored.append((residual, k, imgs))
        if not seen:
            continue
        if not scored:
            raise SystemExit(f"view {index}: no image matches its corners")
        scored.sort(key=lambda s: s[0])
        residual, k, imgs = scored[0]
        runner_up = scored[1][0] if len(scored) > 1 else math.inf
        print(f"view {index:2d} -> image {k:2d} (asymmetry {residual:.2f}, next {runner_up:.2f})")
        if k <= last_pose:
            raise SystemExit(f"view {index}: image {k} is out of order")
        last_pose = k
        if index not in chosen:
            continue

        frames = []
        for cam in spec["cameras"]:
            if cam not in seen:
                frames.append(None)
                continue
            name = f"cam{cam}_{k:02d}.png"
            imgs[cam].save(args.out / name, optimize=True)
            digest = hashlib.sha256((args.out / name).read_bytes()).hexdigest()
            px = [[round(u, 4), round(v, 4)] for u, v in corners[cam]]
            frames.append({"file": name, "sha256": digest, "corners_px": px})
        out_views.append(
            {
                "calibration_view": index,
                "image_index": k,
                "base_se3_gripper": pose,
                "frames": frames,
            }
        )

    manifest = {
        "schema": "vg-real-views/1",
        "name": args.dataset,
        "source": spec["source"],
        "licence": spec["licence"],
        "citation": spec["citation"],
        "board": {"cols": spec["cols"], "rows": spec["rows"], "square_mm": spec["square_mm"]},
        "cameras": [
            {"calibration_camera": c, "resolution": obs["cameras"][c]["image_size"]}
            for c in spec["cameras"]
        ],
        "calibration": "calibration.json",
        "views": out_views,
    }
    (args.out / "views.json").write_text(json.dumps(manifest, separators=(",", ":")) + "\n")
    export = json.loads(args.calibration.read_text())["export"]
    keep = ("cameras", "camera", "cam_se3_rig", "handeye", "robot_refinement", "uncertainty")
    slim = {k: export[k] for k in keep if k in export}
    (args.out / "calibration.json").write_text(
        json.dumps({"export": slim}, separators=(",", ":")) + "\n"
    )
    print(f"{len(out_views)} views -> {args.out}")


if __name__ == "__main__":
    main()
