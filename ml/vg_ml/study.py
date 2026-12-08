"""Export frozen learned priors for a rendered scene set (offline protocol, ADR 0010).

Input: a directory written by `vg-cli learned-scenes` — tier B PNG images, teach images
and `scenes.json`, which contains no ground truth. Output: one `PriorProposal` JSON per
scene and method plus `manifest.json` with true provenance (model repository, exact
weights revision and SHA-256, licence, device, library versions, prompt, image hash,
runtime). The Rust runtime replays those files without Python.

    uv run --project ml --extra learned vg-ml-export-study \
        --scenes runs/learned/l1_clutter --out assets/priors/learned/l1_clutter \
        --split dev --device cpu
"""

from __future__ import annotations

import argparse
import datetime as dt
import json
import re
from pathlib import Path
from typing import Any

import numpy as np
from PIL import Image

from .protocol import PriorProposal

MANIFEST_SCHEMA = "vg-learned-prior-manifest/1"
SCENES_SCHEMA = "vg-learned-scenes/1"
FINGERPRINT_GRID = (8, 6)
#: Keys that must never appear in `scenes.json`: the sidecar refuses to run on an index
#: that carries ground truth.
FORBIDDEN_SCENE_KEYS = frozenset(
    {"pose", "table_pose_obj", "scene", "shape", "boundary", "truth", "distractors", "render", "seed"}
)


def image_block_means(gray: np.ndarray) -> list[float]:
    """Block-mean fingerprint, identical to `vg_studies::learned_study::image_block_means`."""
    nx, ny = FINGERPRINT_GRID
    h, w = gray.shape
    out = []
    for by in range(ny):
        for bx in range(nx):
            x0, x1 = bx * w // nx, (bx + 1) * w // nx
            y0, y1 = by * h // ny, (by + 1) * h // ny
            mean = float(gray[y0:y1, x0:x1].astype(np.float64).mean())
            out.append(float(np.floor(mean * 100.0 + 0.5) / 100.0))
    return out


def load_scenes_index(scenes_dir: Path) -> dict[str, Any]:
    index = json.loads((scenes_dir / "scenes.json").read_text(encoding="utf-8"))
    if index.get("schema") != SCENES_SCHEMA:
        raise ValueError(f"unexpected scenes schema: {index.get('schema')!r}")
    for scene in index["scenes"]:
        leaked = FORBIDDEN_SCENE_KEYS & set(scene)
        if leaked:
            raise ValueError(f"scene {scene.get('id')} carries ground-truth keys: {sorted(leaked)}")
    return index


def load_gray(path: Path) -> np.ndarray:
    return np.asarray(Image.open(path).convert("L"), dtype=np.uint8)


def write_prior(path: Path, proposal: PriorProposal) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(proposal.model_dump(), separators=(",", ":")) + "\n", encoding="utf-8")


def load_manifest(out_dir: Path, study: str) -> dict[str, Any]:
    path = out_dir / "manifest.json"
    if path.exists():
        manifest = json.loads(path.read_text(encoding="utf-8"))
        if manifest.get("schema") != MANIFEST_SCHEMA or manifest.get("study") != study:
            raise ValueError(f"{path} belongs to another schema or study")
        return manifest
    return {
        "schema": MANIFEST_SCHEMA,
        "study": study,
        "fidelity": "synthetic_image",
        "note": (
            "Frozen priors produced offline by real pretrained models on tier B synthetic "
            "images. Each model saw only the PNG image and the operator-style prompt recorded "
            "per entry. Regenerate the images with `vg-cli learned-scenes`."
        ),
        "methods": {},
        "entries": [],
    }


def save_manifest(out_dir: Path, manifest: dict[str, Any], scene_order: list[str]) -> None:
    order = {sid: i for i, sid in enumerate(scene_order)}
    manifest["entries"].sort(key=lambda e: (e["method"], order.get(e["scene_id"], 1 << 30)))
    manifest["methods"] = dict(sorted(manifest["methods"].items()))
    text = json.dumps(manifest, indent=1)
    # Keep arrays of numbers on one line (fingerprints, points) so the file stays small.
    text = re.sub(
        r"\[\s+((?:-?[\d.eE+-]+,\s+)*-?[\d.eE+-]+)\s+\]",
        lambda m: "[" + ", ".join(m.group(1).split(",\n")).replace("  ", "").replace("\n", "") + "]",
        text,
    )
    (out_dir / "manifest.json").write_text(text + "\n", encoding="utf-8")


def export_study(
    scenes_dir: Path,
    out_dir: Path,
    methods: list[str],
    split: str = "all",
    device: str = "cpu",
    scene_ids: list[str] | None = None,
) -> dict[str, Any]:
    """Run `methods` on the selected scenes and write prior files and the manifest."""
    from .learned import file_sha256, get_method

    index = load_scenes_index(scenes_dir)
    scenes = [
        s
        for s in index["scenes"]
        if (split == "all" or s["split"] == split) and (scene_ids is None or s["id"] in scene_ids)
    ]
    out_dir.mkdir(parents=True, exist_ok=True)
    manifest = load_manifest(out_dir, index["study"])
    stamp = dt.datetime.now(dt.timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")

    for key in methods:
        method = get_method(key, device)
        method.ensure_loaded()
        for ref in index["references"]:
            method.teach(ref["target"], load_gray(scenes_dir / ref["image"]), ref["image"])
        info = method.manifest_info()
        info["references"] = (
            [
                {
                    "target": r["target"],
                    "image": r["image"],
                    "image_sha256": file_sha256(scenes_dir / r["image"]),
                    "mask": "Otsu threshold of the teach image, largest component (computed in the sidecar)",
                }
                for r in index["references"]
            ]
            if method.prompt_kind == "reference_image"
            else []
        )
        previous = manifest["methods"].get(key)
        if previous is not None and previous != info:
            kept = [e for e in manifest["entries"] if e["method"] == key]
            if any(e["scene_id"] not in {s["id"] for s in scenes} for e in kept):
                raise ValueError(
                    f"method `{key}` was exported earlier with different models, parameters, "
                    "device or library versions; re-export all of its scenes in one run or "
                    "remove its entries first"
                )
        manifest["methods"][key] = info

        for scene in scenes:
            png = scenes_dir / scene["image"]
            gray = load_gray(png)
            fingerprint = image_block_means(gray)
            if max(abs(a - b) for a, b in zip(fingerprint, scene["block_means"])) > 0.011:
                raise ValueError(f"{png} does not match the fingerprint in scenes.json")
            result = method.run(gray, scene)
            rel = None
            if result.polygon is not None:
                rel = f"{key}/{scene['id']}.json"
                write_prior(
                    out_dir / rel,
                    PriorProposal(
                        provider=method.provider,
                        model_version=method.model_version,
                        license=method.license,
                        wall_ms=round(result.wall_ms, 3),
                        confidence=float(min(max(result.score, 0.0), 1.0)),
                        boundary_px=result.polygon,
                        closed=True,
                    ),
                )
            else:
                stale = out_dir / f"{key}/{scene['id']}.json"
                if stale.exists():
                    stale.unlink()
            entry = {
                "scene_id": scene["id"],
                "split": scene["split"],
                "method": key,
                "status": "ok" if rel else "no_detection",
                "file": rel,
                "image": scene["image"],
                "image_sha256": file_sha256(png),
                "image_block_means": fingerprint,
                "prompt": result.prompt,
                "wall_ms": round(result.wall_ms, 3),
                "score": round(float(result.score), 6),
                "selection_point_px": result.selection_point_px,
                "extra": result.extra,
                "exported_utc": stamp,
            }
            manifest["entries"] = [
                e for e in manifest["entries"] if not (e["scene_id"] == scene["id"] and e["method"] == key)
            ]
            manifest["entries"].append(entry)
            print(
                f"{key:18s} {scene['id']:22s} {entry['status']:12s} score={entry['score']:.3f} "
                f"{entry['wall_ms']:.0f} ms",
                flush=True,
            )
        save_manifest(out_dir, manifest, [s["id"] for s in index["scenes"]])
        del method
    return manifest


def main() -> None:
    from .learned import METHODS

    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--scenes", required=True, type=Path, help="directory written by `vg-cli learned-scenes`")
    parser.add_argument("--out", required=True, type=Path, help="frozen prior directory to write")
    parser.add_argument("--methods", default=",".join(METHODS), help=f"comma list of: {', '.join(METHODS)}")
    parser.add_argument("--split", default="all", choices=["dev", "heldout", "all"])
    parser.add_argument("--device", default="cpu", choices=["cpu", "mps", "cuda"])
    parser.add_argument("--scene-ids", default=None, help="optional comma list of scene ids")
    args = parser.parse_args()
    export_study(
        args.scenes,
        args.out,
        [m for m in args.methods.split(",") if m],
        args.split,
        args.device,
        args.scene_ids.split(",") if args.scene_ids else None,
    )


if __name__ == "__main__":
    main()
