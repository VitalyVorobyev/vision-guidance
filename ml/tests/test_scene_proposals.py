"""Model-free checks of the G7 scene proposer (`vg_ml.scene_proposals`, ADR 0017 §5).

No torch and no model: the tests cover the truth-free index contract, polygon simplification,
mask suppression, labelling, the `vg-scene-proposals/1` writer and validator, the intensity
control descriptor, and the committed frozen proposal files under `assets/proposals/`.
"""

from __future__ import annotations

import json
import re
from pathlib import Path

import numpy as np
import pytest

from vg_ml.learned import DINOV3_VITS16, SAM21_TINY
from vg_ml.scene_proposals import (
    MANIFEST_SCHEMA,
    OTHER_LABEL,
    PROPOSALS_SCHEMA,
    instance_region,
    intensity_descriptor,
    intensity_similarity,
    label_by_similarity,
    load_survey_index,
    make_proposal,
    nms_masks,
    proposal_file,
    simplify_polygon,
    square_crop,
    validate_proposal_file,
    write_proposal_file,
)

REPO_ROOT = Path(__file__).resolve().parents[2]
FROZEN = sorted((REPO_ROOT / "assets" / "proposals" / "g7_identity").glob("*/sam2_*.json"))
TOKEN = re.compile(r"hf_[A-Za-z0-9]{20,}")
PROV = {"provider": "p", "model_version": "m@1", "license": "apache-2.0"}


def _index(tmp_path: Path, extra: dict | None = None, references: bool = True) -> Path:
    scene = {
        "id": "s_000",
        "split": "dev",
        "image": "scenes/s_000.png",
        "width": 8,
        "height": 6,
        "block_means": [0.0] * 48,
        "target": "dome_fixture",
    }
    scene.update(extra or {})
    index = {
        "schema": "vg-survey-scenes/1",
        "study": "s",
        "fidelity": "synthetic_image",
        "pixel_centre": "integer",
        "labels": ["dome_fixture"],
        "scenes": [scene],
    }
    if references:
        index["references"] = [{"target": "dome_fixture", "image": "references/dome_fixture.png"}]
    (tmp_path / "scenes.json").write_text(json.dumps(index))
    return tmp_path


def test_index_with_truth_keys_or_without_a_teach_image_is_refused(tmp_path: Path) -> None:
    assert load_survey_index(_index(tmp_path))["scenes"][0]["id"] == "s_000"
    for key in ("pose", "distractors", "seed", "render"):
        with pytest.raises(ValueError, match="ground-truth"):
            load_survey_index(_index(tmp_path, {key: 1}))
    with pytest.raises(ValueError, match="teach image"):
        load_survey_index(_index(tmp_path, references=False))


def test_polygon_simplification_caps_vertices_and_rounds_to_half_pixels() -> None:
    t = np.linspace(0, 2 * np.pi, 200, endpoint=False)
    circle = [[50 + 30.13 * np.cos(a), 40 + 30.13 * np.sin(a)] for a in t]
    poly = simplify_polygon(circle, max_vertices=10)
    assert 3 <= len(poly) <= 10
    assert all((2 * u).is_integer() and (2 * v).is_integer() for u, v in poly)


def test_labelling_names_the_most_similar_instance_and_near_ties() -> None:
    assert label_by_similarity([0.9, 0.95, 0.5], "t", 0.0, 0.0) == [OTHER_LABEL, "t", OTHER_LABEL]
    assert label_by_similarity([0.9, 0.95, 0.5], "t", 0.06, 0.0) == ["t", "t", OTHER_LABEL]
    assert label_by_similarity([0.4], "t", 0.0, 0.5) == [OTHER_LABEL]
    assert label_by_similarity([], "t", 0.0, 0.0) == []


def test_mask_nms_keeps_the_larger_of_overlapping_masks() -> None:
    m = np.zeros((3, 20, 20), dtype=bool)
    m[0, 2:12, 2:12] = True
    m[1, 3:11, 3:11] = True  # inside mask 0
    m[2, 14:18, 14:18] = True
    areas = m.reshape(3, -1).sum(axis=1)
    assert sorted(nms_masks(areas, m)) == [0, 2]


def test_proposal_file_round_trip_and_validation(tmp_path: Path) -> None:
    mask = np.zeros((60, 80), dtype=bool)
    mask[10:40, 20:70] = True
    mask[50:52, 2:4] = True  # a speck: not part of the instance
    region, polygon = instance_region(mask)
    assert not region[50:52, 2:4].any() and region.sum() == 30 * 50
    p = make_proposal(region, polygon, "dome_fixture", 1.3, PROV, 12.34, with_polygon=True)
    assert p["box_px"] == [20.0, 10.0, 69.0, 39.0] and p["confidence"] == 1.0
    assert 4 <= len(p["polygon_px"]) <= 6
    us = [v[0] for v in p["polygon_px"]]
    assert 18.0 <= min(us) <= 22.0 and 67.0 <= max(us) <= 71.0
    q = make_proposal(region, polygon, OTHER_LABEL, 0.2, PROV, 12.34, with_polygon=False)
    assert "polygon_px" not in q
    entry = {
        "scene_id": "s_000",
        "width": 80,
        "height": 60,
        "block_means": [1.0] * 48,
        "status": "ok",
        "wall_ms": 12.3,
        "proposals": [p, q],
    }
    d = proposal_file(PROV, [entry])
    path = tmp_path / "f.json"
    write_proposal_file(path, d)
    back = json.loads(path.read_text())
    assert back == d and back["schema"] == PROPOSALS_SCHEMA
    bad = json.loads(json.dumps(d))
    bad["scenes"][0]["proposals"][0]["provider"] = "other"
    with pytest.raises(ValueError, match="provenance"):
        validate_proposal_file(bad)
    bad = json.loads(json.dumps(d))
    bad["scenes"][0]["status"] = "no_detection"
    with pytest.raises(ValueError, match="status"):
        validate_proposal_file(bad)


def test_intensity_control_separates_a_brighter_finish() -> None:
    rng = np.random.default_rng(0)
    mask = np.zeros((80, 80), dtype=bool)
    mask[20:60, 20:60] = True
    a = rng.normal(80, 2, (80, 80)).clip(0, 255).astype(np.uint8)
    b = rng.normal(80, 2, (80, 80)).clip(0, 255).astype(np.uint8)
    c = rng.normal(120, 2, (80, 80)).clip(0, 255).astype(np.uint8)
    da, db, dc = (intensity_descriptor(x, mask) for x in (a, b, c))
    assert intensity_similarity(da, db) > 0.9
    assert intensity_similarity(da, dc) < 0.75
    crop, inside = square_crop(a, mask)
    assert crop.shape[0] == crop.shape[1] and inside.sum() == mask.sum()


@pytest.mark.parametrize("path", FROZEN, ids=[p.parent.name + "/" + p.name for p in FROZEN])
def test_committed_proposal_files_match_their_manifest(path: Path) -> None:
    d = json.loads(path.read_text())
    validate_proposal_file(d)
    assert not TOKEN.search(path.read_text())
    manifest_path = path.parent / "manifest.json"
    manifest = json.loads(manifest_path.read_text())
    assert manifest["schema"] == MANIFEST_SCHEMA
    assert not TOKEN.search(manifest_path.read_text())
    method = manifest["methods"][path.stem]
    assert method["provider"] == d["provider"]
    assert method["model_version"] == d["model_version"]
    assert method["license"] == d["license"]
    revisions = {m["repo_id"]: m["revision"] for m in method["models"]}
    assert revisions[SAM21_TINY.repo_id] == SAM21_TINY.revision
    if DINOV3_VITS16.repo_id in revisions:
        assert revisions[DINOV3_VITS16.repo_id] == DINOV3_VITS16.revision
    ids = {e["scene_id"] for e in manifest["entries"] if e["method"] == path.stem}
    assert {e["scene_id"] for e in d["scenes"]} == ids
    assert manifest["device"] == "cpu" and manifest["dtype"] == "float32"
