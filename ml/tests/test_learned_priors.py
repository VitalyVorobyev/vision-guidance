"""Model-free checks of the offline learned-prior protocol.

Nothing here imports torch or loads a model: the tests validate the mask-to-polygon code,
the truth-free scene index contract and the frozen prior files committed under
`assets/priors/learned/` against the protocol schema and their manifest.
"""

from __future__ import annotations

import json
import re
from pathlib import Path

import numpy as np
import pytest

from vg_ml.learned import DINOV3_VITS16, METHODS, SAM3, SAM21_TINY, get_method
from vg_ml.masks import (
    connected_components,
    mask_to_polygon,
    otsu_threshold,
    polygon_area,
    simplify_closed_rdp,
    trace_outer_boundary,
)
from vg_ml.protocol import PriorProposal
from vg_ml.study import FORBIDDEN_SCENE_KEYS, MANIFEST_SCHEMA, image_block_means, load_scenes_index

REPO_ROOT = Path(__file__).resolve().parents[2]
PRIOR_SETS = sorted((REPO_ROOT / "assets" / "priors" / "learned").glob("l1_*/manifest.json"))
HEX40 = re.compile(r"^[0-9a-f]{40}$")
HEX64 = re.compile(r"^[0-9a-f]{64}$")
TOKEN = re.compile(r"hf_[A-Za-z0-9]{20,}")


def _disc(h: int, w: int, cx: float, cy: float, r: float) -> np.ndarray:
    yy, xx = np.mgrid[:h, :w]
    return (xx - cx) ** 2 + (yy - cy) ** 2 <= r * r


def test_boundary_trace_of_a_rectangle_is_its_outline() -> None:
    mask = np.zeros((40, 60), dtype=bool)
    mask[10:30, 15:45] = True
    mask[18:22, 25:30] = False  # a hole must not affect the outer boundary
    boundary = trace_outer_boundary(mask)
    assert len(boundary) == 2 * (30 + 20) - 4
    assert len(set(boundary)) == len(boundary)
    poly = mask_to_polygon(mask, min_area_px=10)
    assert poly == [[15.0, 10.0], [44.0, 10.0], [44.0, 29.0], [15.0, 29.0]]
    assert polygon_area(poly) == 29 * 19


def test_polygon_of_a_disc_has_the_right_area_and_stays_on_the_edge() -> None:
    mask = _disc(120, 160, 70.3, 55.8, 30.0)
    poly = mask_to_polygon(mask, rdp_eps_px=0.75)
    assert poly is not None and len(poly) < 80
    # Boundary runs through pixel centres, about half a pixel inside the true edge.
    radii = np.hypot(np.asarray(poly)[:, 0] - 70.3, np.asarray(poly)[:, 1] - 55.8)
    assert 28.5 < radii.min() and radii.max() <= 30.0
    assert abs(polygon_area(poly) - np.pi * 29.5**2) / (np.pi * 29.5**2) < 0.03


def test_component_selection_by_seed_and_by_size() -> None:
    mask = _disc(100, 200, 40, 50, 20) | _disc(100, 200, 150, 50, 30)
    comps = connected_components(mask)
    assert [int(c.sum()) for c in comps] == sorted((int(c.sum()) for c in comps), reverse=True)
    assert len(comps) == 2
    big = np.asarray(mask_to_polygon(mask))
    small = np.asarray(mask_to_polygon(mask, seed_xy=(40, 50)))
    assert big[:, 0].min() > 100 and small[:, 0].max() < 70
    # A seed on the background falls back to the largest component.
    assert np.array_equal(np.asarray(mask_to_polygon(mask, seed_xy=(100, 5))), big)
    assert mask_to_polygon(np.zeros((10, 10), dtype=bool)) is None
    assert mask_to_polygon(_disc(50, 50, 25, 25, 3)) is None  # below min_area_px


def test_rdp_keeps_corners_and_otsu_splits_two_levels() -> None:
    square = [(float(x), 0.0) for x in range(10)] + [(9.0, float(y)) for y in range(1, 10)]
    square += [(float(x), 9.0) for x in range(8, -1, -1)] + [(0.0, float(y)) for y in range(8, 0, -1)]
    assert sorted(simplify_closed_rdp(square, 0.5)) == [(0.0, 0.0), (0.0, 9.0), (9.0, 0.0), (9.0, 9.0)]
    gray = np.full((20, 20), 30, dtype=np.uint8)
    gray[5:15, 5:15] = 200
    assert 30 <= otsu_threshold(gray) < 200


def test_block_mean_fingerprint_matches_the_rust_definition() -> None:
    gray = (np.arange(480 * 640, dtype=np.int64).reshape(480, 640) % 251).astype(np.uint8)
    fp = image_block_means(gray)
    assert len(fp) == 48
    assert fp[0] == pytest.approx(float(np.floor(gray[:80, :80].mean() * 100 + 0.5) / 100))
    assert fp[-1] == pytest.approx(float(np.floor(gray[400:, 560:].mean() * 100 + 0.5) / 100))


def test_scene_index_with_ground_truth_keys_is_refused(tmp_path: Path) -> None:
    index = {
        "schema": "vg-learned-scenes/1",
        "study": "x",
        "references": [],
        "scenes": [{"id": "s0", "split": "dev", "image": "scenes/s0.png", "table_pose_obj": [0, 0, 0]}],
    }
    (tmp_path / "scenes.json").write_text(json.dumps(index))
    with pytest.raises(ValueError, match="ground-truth keys"):
        load_scenes_index(tmp_path)
    assert "boundary" in FORBIDDEN_SCENE_KEYS and "seed" in FORBIDDEN_SCENE_KEYS
    index["scenes"][0].pop("table_pose_obj")
    (tmp_path / "scenes.json").write_text(json.dumps(index))
    assert load_scenes_index(tmp_path)["scenes"][0]["id"] == "s0"


def test_learned_methods_declare_pinned_models_and_licences() -> None:
    for card in (SAM3, SAM21_TINY, DINOV3_VITS16):
        assert HEX40.match(card.revision), card
        assert card.license and card.license_url.startswith("https://")
    assert SAM21_TINY.license == "apache-2.0" and not SAM21_TINY.gated
    assert SAM3.gated and DINOV3_VITS16.gated
    for key in METHODS:
        method = get_method(key)  # no weights are loaded here
        assert method.provider and method.prompt_kind in {"text", "click", "reference_image"}
        for card in method.cards:
            assert card.version in method.model_version
    with pytest.raises(ValueError, match="Unknown learned method"):
        get_method("does_not_exist")


def test_frozen_prior_sets_exist() -> None:
    assert PRIOR_SETS, "no frozen learned-prior set under assets/priors/learned/"


@pytest.mark.parametrize("manifest_path", PRIOR_SETS, ids=lambda p: p.parent.name)
def test_frozen_priors_match_schema_and_manifest(manifest_path: Path) -> None:
    root = manifest_path.parent
    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    assert manifest["schema"] == MANIFEST_SCHEMA
    assert manifest["fidelity"] == "synthetic_image"
    methods = manifest["methods"]
    assert methods, "manifest lists no method"

    for key, info in methods.items():
        assert key in METHODS, f"unknown method {key}"
        assert info["provider"] == METHODS[key].provider
        assert info["device"] in {"cpu", "mps", "cuda"}
        assert info["dtype"] == "float32" and info["seed"] == 0
        for lib in ("torch", "transformers", "numpy", "pillow", "python"):
            assert info["libraries"][lib]
        assert [m["repo_id"] for m in info["models"]] == [c.repo_id for c in METHODS[key].cards]
        for model, card in zip(info["models"], METHODS[key].cards):
            assert model["revision"] == card.revision and HEX40.match(model["revision"])
            assert model["license"] == card.license
            assert HEX64.match(model["weights_sha256"])

    scene_ids = sorted({e["scene_id"] for e in manifest["entries"]})
    seen: set[tuple[str, str]] = set()
    files: set[str] = set()
    for entry in manifest["entries"]:
        key = entry["method"]
        info = methods[key]
        assert (entry["scene_id"], key) not in seen, "duplicate manifest entry"
        seen.add((entry["scene_id"], key))
        assert entry["split"] in {"dev", "heldout"}
        assert HEX64.match(entry["image_sha256"])
        assert len(entry["image_block_means"]) == 48
        assert entry["wall_ms"] > 0.0
        assert entry["prompt"]["kind"] == info["prompt_kind"]
        if entry["status"] == "no_detection":
            assert entry["file"] is None
            assert not (root / key / f"{entry['scene_id']}.json").exists()
            continue
        assert entry["status"] == "ok"
        files.add(entry["file"])
        proposal = PriorProposal.model_validate_json((root / entry["file"]).read_text(encoding="utf-8"))
        # True provenance: the file names the model that produced it, pinned to a revision.
        assert proposal.provider == info["provider"]
        assert proposal.model_version == " + ".join(f"{m['repo_id']}@{m['revision']}" for m in info["models"])
        assert proposal.license == " + ".join(m["license"] for m in info["models"])
        assert "truth" not in proposal.provider and "sim" not in proposal.provider.split("_")
        assert proposal.wall_ms == pytest.approx(entry["wall_ms"])
        assert proposal.closed and len(proposal.boundary_px) >= 3
        pts = np.asarray(proposal.boundary_px)
        assert pts.shape[1] == 2
        assert pts.min() >= -1.0 and pts[:, 0].max() <= 640.0 and pts[:, 1].max() <= 480.0

    # Every method covers every scene, and no stray prior file exists.
    for key in methods:
        assert sorted(s for s, m in seen if m == key) == scene_ids, f"{key} does not cover all scenes"
    on_disk = {str(p.relative_to(root)) for p in root.glob("*/*.json")}
    assert on_disk == files

    # No credential may ever be written into a committed asset.
    for path in root.rglob("*.json"):
        assert not TOKEN.search(path.read_text(encoding="utf-8")), f"token-like string in {path}"
