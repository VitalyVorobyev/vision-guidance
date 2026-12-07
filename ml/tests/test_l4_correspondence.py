"""Model-free unit tests for L4 dense-correspondence matching (`vg_ml.correspondence`)."""

from __future__ import annotations

import numpy as np

from vg_ml.correspondence import (
    letterbox_square_rgb,
    rotate_rgb_and_points,
    sample_feature_map_bilinear,
    transfer_keypoints_from_feature_maps,
    upsample_feature_map,
)


def _synthetic_feature_grid(h: int, w: int, c: int = 16, angle_deg: float = 0.0, shift_xy=(0.0, 0.0)) -> np.ndarray:
    """Create a smooth coordinate-encoded descriptor field so distinct 2D regions match uniquely."""
    yy, xx = np.meshgrid(np.linspace(-1.0, 1.0, h), np.linspace(-1.0, 1.0, w), indexing="ij")
    x_s = xx - shift_xy[0]
    y_s = yy - shift_xy[1]
    th = np.deg2rad(angle_deg)
    xr = x_s * np.cos(th) - y_s * np.sin(th)
    yr = x_s * np.sin(th) + y_s * np.cos(th)
    feats = []
    for freq in (1.0, 2.0, 3.0, 4.0):
        feats.extend([
            np.sin(freq * np.pi * xr * 0.5),
            np.cos(freq * np.pi * xr * 0.5),
            np.sin(freq * np.pi * yr * 0.5),
            np.cos(freq * np.pi * yr * 0.5),
        ])
    arr = np.stack(feats[:c], axis=0).astype(np.float32)
    norm = np.linalg.norm(arr, axis=0, keepdims=True)
    return arr / np.maximum(norm, 1e-8)


def test_letterbox_and_rotate_geometry() -> None:
    rgb = np.zeros((240, 320, 3), dtype=np.uint8)
    sq, (sc, px, py) = letterbox_square_rgb(rgb, size=384)
    assert sq.shape == (384, 384, 3)
    assert abs(sc - 1.2) < 1e-6
    assert px == 0.0
    assert py == 48.0

    im = np.zeros((240, 320, 3), dtype=np.uint8)
    im[88:93, 178:183] = 255
    kp = np.array([[180.0, 90.0], [120.0, 120.0]])
    rot_im, rot_kp = rotate_rgb_and_points(im, kp, 30.0)
    ys, xs = np.where(rot_im[:, :, 0] > 128)
    assert abs(xs.mean() - rot_kp[0, 0]) < 1.5
    assert abs(ys.mean() - rot_kp[0, 1]) < 1.5


def test_dense_correspondence_Recovers_shifted_keypoints() -> None:
    ref_feat = _synthetic_feature_grid(24, 24, shift_xy=(0.0, 0.0))
    # Shift by +0.2 in [-1, 1] normalized coords = +0.1 * 384 = +38.4 px in X, -19.2 px in Y
    var_feat = _synthetic_feature_grid(24, 24, shift_xy=(0.2, -0.1))

    ref_up = upsample_feature_map(ref_feat, (48, 48))
    assert ref_up.shape == (16, 48, 48)
    sampled = sample_feature_map_bilinear(ref_up, np.array([[192.0, 192.0]]), img_hw=(384, 384))
    assert abs(float(np.linalg.norm(sampled[0])) - 1.0) < 1e-5

    ref_kp = np.array([[160.0, 160.0], [220.0, 180.0], [150.0, 230.0]])
    banks = [(0.0, ref_feat, ref_kp)]
    preds, confs, best_ang = transfer_keypoints_from_feature_maps(
        banks, var_feat, img_hw=(384, 384), upsample_size=48
    )
    assert best_ang == 0.0
    assert np.all(confs > 0.90)
    expected = ref_kp + np.array([[38.4, -19.2]])
    err = np.linalg.norm(preds - expected, axis=1)
    assert float(err.max()) < 6.0, f"expected accurate shift recovery, got max err {err.max():.2f}px"


def test_l4_scenes_and_frozen_priors_match_adr0010() -> None:
    import json
    import re
    from pathlib import Path

    root = Path(__file__).resolve().parents[2]
    ds = root / "assets" / "datasets" / "l4_variant_tier_c"
    priors = root / "assets" / "priors" / "learned" / "l4_variant_tier_c"

    scenes = json.loads((ds / "scenes.json").read_text())
    assert scenes["schema"] == "vg-l4-scenes/1"
    assert len(scenes["scenes"]) == 24
    # Truth-isolation check: scenes.json entries must NEVER leak target poses or variant keypoints.
    for entry in scenes["scenes"]:
        assert set(entry.keys()) == {"id", "split", "family", "image_path", "width", "height"}

    manifest = json.loads((priors / "manifest.json").read_text())
    assert manifest["schema"] == "vg-l4-prior-manifest/1"
    assert len(manifest["dev_layer_sweep"]) >= 8
    hex40 = re.compile(r"^[0-9a-f]{40}$")
    hex64 = re.compile(r"^[0-9a-f]{64}$")
    for m_key, info in manifest["methods"].items():
        assert hex40.match(info["revision"])
        assert hex64.match(info["weights_sha256"])
        for entry in scenes["scenes"]:
            pfile = priors / m_key / f"{entry['id']}.json"
            assert pfile.exists(), f"missing frozen L4 proposal {pfile}"
            prop = json.loads(pfile.read_text())
            assert prop["scene_id"] == entry["id"]
            assert prop["method"] == m_key
            assert len(prop["keypoints_px"]) == 16
