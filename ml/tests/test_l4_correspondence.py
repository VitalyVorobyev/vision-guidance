"""Model-free unit tests for L4 dense-correspondence matching (`vg_ml.correspondence`)."""

from __future__ import annotations

import numpy as np

from vg_ml.correspondence import (
    compute_robust_roi_box,
    crop_square_roi_rgb,
    letterbox_square_rgb,
    map_points_to_roi,
    rotate_rgb_and_points,
    sample_feature_map_bilinear,
    transfer_keypoints_from_feature_maps,
    transfer_keypoints_two_stage_roi,
    unmap_points_from_roi,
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


def test_stage2_roi_crop_round_trip_and_two_stage_refinement() -> None:
    pts = np.array([[110.0, 75.0], [165.0, 75.0], [165.0, 140.0], [115.0, 140.0], [110.0, 110.0], [140.0, 100.0], [999.0, 999.0]])
    box = compute_robust_roi_box(pts, (240, 320), pad_frac=0.30, min_size_px=64.0)
    # Outlier [999, 999] must be trimmed; ROI should stay tight around [110..165, 75..140].
    assert box[2] - box[0] < 160
    assert box[3] - box[1] < 160

    rgb = np.zeros((240, 320, 3), dtype=np.uint8)
    roi, xform = crop_square_roi_rgb(rgb, box, out_size=384)
    assert roi.shape == (384, 384, 3)
    pts_in = pts[:6]
    mapped = map_points_to_roi(pts_in, xform)
    unmapped = unmap_points_from_roi(mapped, xform)
    assert np.allclose(unmapped, pts_in, atol=1e-9)

    # Paint spatially unique smooth RGB gradient into both ref and a (+12, -8) shifted variant.
    yy, xx = np.meshgrid(np.linspace(0.0, 1.0, 240), np.linspace(0.0, 1.0, 320), indexing="ij")
    def _paint(dx_norm: float, dy_norm: float) -> np.ndarray:
        r = np.clip((0.5 + 0.45 * np.sin(2.5 * np.pi * (xx - dx_norm))) * 255.0, 0, 255).astype(np.uint8)
        g = np.clip((0.5 + 0.45 * np.cos(2.5 * np.pi * (yy - dy_norm))) * 255.0, 0, 255).astype(np.uint8)
        b = np.clip((0.5 + 0.45 * np.sin(2.0 * np.pi * ((xx - dx_norm) + (yy - dy_norm)))) * 255.0, 0, 255).astype(np.uint8)
        return np.stack([r, g, b], axis=-1)

    def _synth_extract(roi_u8: np.ndarray) -> np.ndarray:
        # Downsample 384x384 ROI to 24x24 patch grid and lift RGB phase into L2-normalized descriptors.
        patch = roi_u8.reshape(24, 16, 24, 16, 3).mean(axis=(1, 3)).astype(np.float32) / 255.0 - 0.5
        ang = patch.transpose(2, 0, 1) * np.pi
        desc = np.concatenate([np.sin(ang), np.cos(ang), np.sin(2.0 * ang), np.cos(2.0 * ang)], axis=0)
        return desc / np.maximum(np.linalg.norm(desc, axis=0, keepdims=True), 1e-8)

    ref_rgb = _paint(0.0, 0.0)
    dx_px, dy_px = 12.0, -8.0
    var_rgb = _paint(dx_px / 320.0, dy_px / 240.0)
    ref_kp = np.array([[120.0, 95.0], [155.0, 100.0], [130.0, 135.0]])
    expected_kp = ref_kp + np.array([[dx_px, dy_px]])
    preds, confs, best_ang = transfer_keypoints_two_stage_roi(
        ref_rgb,
        ref_kp,
        var_rgb,
        expected_kp + np.array([[3.0, -2.0]]),
        0.0,
        _synth_extract,
        angle_offsets=(0.0,),
    )
    assert abs(best_ang) < 1e-6
    assert np.all(confs > 0.90)
    err = float(np.linalg.norm(preds - expected_kp, axis=1).max())
    assert err < 3.0, f"expected Stage-2 ROI recovery < 3.0 px, got {err:.2f} px"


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
