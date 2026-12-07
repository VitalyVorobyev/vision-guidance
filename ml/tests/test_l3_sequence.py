"""Model-free tests for L3 / Q3a multi-frame sequence tracking (`vg_ml.sequence`)."""

from __future__ import annotations

import numpy as np

from vg_ml.sequence import track_contour_sequence_features


def _synthetic_grid(h: int, w: int, c: int = 16, shift_xy: tuple[float, float] = (0.0, 0.0)) -> np.ndarray:
    yy, xx = np.meshgrid(np.linspace(-1.0, 1.0, h), np.linspace(-1.0, 1.0, w), indexing="ij")
    xs = xx - shift_xy[0]
    ys = yy - shift_xy[1]
    feats = []
    for freq in (1.0, 2.0, 3.0, 4.0):
        feats.extend([
            np.sin(freq * np.pi * xs * 0.5),
            np.cos(freq * np.pi * xs * 0.5),
            np.sin(freq * np.pi * ys * 0.5),
            np.cos(freq * np.pi * ys * 0.5),
        ])
    arr = np.stack(feats[:c], axis=0).astype(np.float32)
    return arr / np.maximum(np.linalg.norm(arr, axis=0, keepdims=True), 1e-8)


def test_sequence_tracker_detects_occlusion_and_reacquires() -> None:
    rng = np.random.default_rng(7)
    teach_kp = np.array(
        [[140.0, 140.0], [220.0, 140.0], [220.0, 220.0], [140.0, 220.0]], dtype=np.float64
    )
    f0 = _synthetic_grid(24, 24, shift_xy=(0.0, 0.0))
    f1 = _synthetic_grid(24, 24, shift_xy=(0.1, 0.0))
    # Uniform occluder over the camera FOV: constant descriptor across all spatial patches.
    f_occ = np.zeros((16, 24, 24), dtype=np.float32)
    f_occ[0, :, :] = 1.0
    f4 = _synthetic_grid(24, 24, shift_xy=(-0.15, 0.12))
    f5 = _synthetic_grid(24, 24, shift_xy=(-0.10, 0.12))

    out = track_contour_sequence_features(
        [f0, f1, f_occ, f_occ, f4, f5],
        teach_kp,
        img_hw=(384, 384),
        sim_threshold=0.72,
    )
    assert len(out) == 6
    assert not out[0]["lost"]
    assert not out[1]["lost"]
    assert out[2]["lost"] and out[3]["lost"], "occluded frames must report lost=True"
    assert not out[4]["lost"], "post-occlusion global re-acquisition must recover on frame 4"
    assert not out[5]["lost"]
    expected_f4 = teach_kp + np.array([[-0.075 * 384.0, 0.06 * 384.0]])
    err_f4 = np.linalg.norm(out[4]["contour_px_sq"] - expected_f4, axis=1).max()
    assert err_f4 < 12.0, f"expected re-acquisition accuracy, got max err {err_f4:.2f}px"
