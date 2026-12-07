"""Multi-frame sequence contour tracking & occlusion re-acquisition (`L3 / Q3a`, `LIT-011`).

Pure-NumPy local+global dense feature tracking (`track_contour_sequence_features`) runs without
heavy ML dependencies and is tested directly in `ml/tests/test_l3_sequence.py`.
Optional frozen sequence export (`export_l3_sequence_priors`) runs `DINOv3 ViT-S/16` (`L8`)
lazily on Apple MPS or CPU to export `dinov3_vits16_l8_seq.json` (`vg-l3-proposals/1`).
"""

from __future__ import annotations

import argparse
import json
import os
import time
from pathlib import Path
from typing import Any

import numpy as np
from PIL import Image

from .correspondence import (
    DinoV3SmallExtractor,
    letterbox_square_rgb,
    rotate_rgb_and_points,
    sample_feature_map_bilinear,
    transfer_keypoints_from_feature_maps,
    transfer_keypoints_two_stage_roi,
    upsample_feature_map,
)
from .learned import weights_sha256


def weighted_kabsch_2d(
    src_xy: np.ndarray, dst_xy: np.ndarray, weights: np.ndarray
) -> np.ndarray:
    """Fit a confidence-weighted 2D rigid transform (R, t) from `src_xy` to `dst_xy` and project `src_xy`."""
    w = np.maximum(np.asarray(weights, dtype=np.float64), 1e-6)
    w = w / w.sum()
    mu_s = (w[:, None] * src_xy).sum(axis=0)
    mu_d = (w[:, None] * dst_xy).sum(axis=0)
    s_c = src_xy - mu_s
    d_c = dst_xy - mu_d
    cov = (d_c * w[:, None]).T @ s_c
    u, _, vt = np.linalg.svd(cov)
    r = u @ vt
    if np.linalg.det(r) < 0:
        u[:, -1] *= -1.0
        r = u @ vt
    return (s_c @ r.T) + mu_d


def track_contour_sequence_features(
    feats_chw: list[np.ndarray],
    teach_kp_sq: np.ndarray,
    img_hw: tuple[int, int] = (384, 384),
    valid_box_uv: tuple[float, float, float, float] | None = None,
    upsample_size: int = 72,
    local_radius_px: float = 42.0,
    sim_threshold: float = 0.56,
    min_spread_px: float = 14.0,
) -> list[dict[str, Any]]:
    """Track taught contour keypoints across dense feature maps `[feat_0, ..., feat_{T-1}]`.

    Uses local search when a previous valid track exists, falls back to global search across
    `valid_box_uv` when tracking was lost or similarity dips, and flags `lost=True` whenever
    similarity falls below `sim_threshold` or spatial spread collapses (occlusion).
    """
    if not feats_chw:
        return []

    feat0_up = upsample_feature_map(feats_chw[0], (upsample_size, upsample_size))
    c_dim, hu, wu = feat0_up.shape
    scale_u = float(img_hw[1]) / float(wu)
    scale_v = float(img_hw[0]) / float(hu)

    q_desc = sample_feature_map_bilinear(feat0_up, teach_kp_sq, img_hw)
    k_count = len(teach_kp_sq)
    yy, xx = np.meshgrid(np.arange(hu), np.arange(wu), indexing="ij")
    uc_grid = (xx + 0.5) * scale_u - 0.5
    vc_grid = (yy + 0.5) * scale_v - 0.5

    valid_mask = np.ones((hu, wu), dtype=bool)
    if valid_box_uv is not None:
        u0, v0, u1, v1 = valid_box_uv
        valid_mask = (uc_grid >= u0) & (uc_grid <= u1) & (vc_grid >= v0) & (vc_grid <= v1)
    valid_flat = valid_mask.reshape(-1)

    prev_pts: np.ndarray | None = teach_kp_sq.copy()
    results: list[dict[str, Any]] = []

    for f_idx, feat in enumerate(feats_chw):
        var_up = upsample_feature_map(feat, (upsample_size, upsample_size))
        var_flat = var_up.reshape(c_dim, hu * wu)
        sim_all = (q_desc @ var_flat).reshape(k_count, hu, wu)

        def _decode(use_local: bool) -> tuple[np.ndarray, np.ndarray, float]:
            preds = np.zeros((k_count, 2), dtype=np.float64)
            peaks = np.zeros(k_count, dtype=np.float64)
            for k in range(k_count):
                smap = sim_all[k].copy()
                if use_local and prev_pts is not None:
                    du = uc_grid - prev_pts[k, 0]
                    dv = vc_grid - prev_pts[k, 1]
                    mask = ((du * du + dv * dv) <= (local_radius_px ** 2)) & valid_mask
                    smap = np.where(mask, smap, -2.0)
                else:
                    smap_flat = smap.reshape(-1)
                    smap_flat[~valid_flat] = -2.0
                    smap = smap_flat.reshape(hu, wu)

                idx = int(np.argmax(smap))
                py, px = divmod(idx, wu)
                peak = float(smap[py, px])
                peaks[k] = peak
                y0, y1 = max(0, py - 3), min(hu, py + 4)
                x0, x1 = max(0, px - 3), min(wu, px + 4)
                patch = smap[y0:y1, x0:x1]
                w = np.exp(np.clip((patch - peak) / 0.05, -40.0, 0.0))
                ws = float(w.sum())
                if ws > 1e-9:
                    cy_f = float((w * np.arange(y0, y1)[:, None]).sum() / ws)
                    cx_f = float((w * np.arange(x0, x1)[None, :]).sum() / ws)
                else:
                    cy_f, cx_f = float(py), float(px)
                preds[k, 0] = (cx_f + 0.5) * scale_u - 0.5
                preds[k, 1] = (cy_f + 0.5) * scale_v - 0.5
            return preds, peaks, float(peaks.mean())

        preds, peaks, mean_sim = _decode(use_local=(prev_pts is not None))
        spread = float(np.std(preds, axis=0).sum())
        if prev_pts is not None and (mean_sim < sim_threshold or spread < min_spread_px):
            # Try global re-acquisition over the valid frame.
            g_preds, g_peaks, g_sim = _decode(use_local=False)
            g_spread = float(np.std(g_preds, axis=0).sum())
            if g_sim > mean_sim and g_spread >= min_spread_px:
                preds, peaks, mean_sim, spread = g_preds, g_peaks, g_sim, g_spread

        lost = bool(mean_sim < sim_threshold or spread < min_spread_px)
        if not lost:
            prev_pts = preds
        else:
            prev_pts = None

        conf = float(np.clip(0.5 * (mean_sim + 1.0), 0.0, 1.0)) if not lost else float(
            np.clip(0.5 * (mean_sim + 1.0) * 0.4, 0.0, 0.49)
        )
        results.append(
            {
                "frame_idx": f_idx,
                "contour_px_sq": np.zeros((0, 2)) if lost else preds,
                "confidence": conf,
                "mean_sim": mean_sim,
                "lost": lost,
            }
        )
    return results


def export_l3_sequence_priors(
    dataset_dir: Path,
    out_dir: Path,
    device: str = "cpu",
    sim_threshold: float = 0.85,
) -> Path:
    seq = json.loads((dataset_dir / "sequence.json").read_text())
    teach_kp = np.asarray(seq["teach_contour_px"], dtype=np.float64)
    frames = seq["frames"]
    ext = DinoV3SmallExtractor(device)
    layer = 8  # Frozen from LIT-002 dev selection; never tuned per frame.

    # Multi-angle frame-0 bank for post-occlusion & in-plane rotation robustness.
    frame0_rgb = np.asarray(Image.open(dataset_dir / frames[0]["image_path"]).convert("RGB"), dtype=np.uint8)
    h_img, w_img = frame0_rgb.shape[:2]
    banks = []
    angles = (-24.0, -12.0, 0.0, 12.0, 24.0)
    for ang in angles:
        rot_im, rot_kp = rotate_rgb_and_points(frame0_rgb, teach_kp, ang)
        sq, (sc, px, py) = letterbox_square_rgb(rot_im, 384)
        feats = ext.extract_layers(sq, [layer])[layer]
        banks.append((ang, feats, rot_kp * sc + np.array([px, py])))

    roi_cache: dict[tuple[bytes, float], np.ndarray] = {}

    def _extract_roi(rgb_384: np.ndarray) -> np.ndarray:
        key = (rgb_384[::16, ::16, :].tobytes(), 1.0)
        if key not in roi_cache:
            roi_cache[key] = ext.extract_layers(rgb_384, [layer])[layer]
        return roi_cache[key]

    out_frames: list[dict[str, Any]] = []
    raw_sims: list[tuple[int, float, bool]] = []
    for f in frames:
        idx = int(f["frame_idx"])
        im = np.asarray(Image.open(dataset_dir / f["image_path"]).convert("RGB"), dtype=np.uint8)
        sq, (sc, px, py) = letterbox_square_rgb(im, 384)
        valid_box = (px, py, px + w_img * sc - 1.0, py + h_img * sc - 1.0)
        t0 = time.perf_counter()
        feat_map = ext.extract_layers(sq, [layer])[layer]
        pred_sq, confs, best_ang = transfer_keypoints_from_feature_maps(
            banks, feat_map, img_hw=(384, 384), valid_box_uv=valid_box
        )
        mean_cos = float(np.mean(2.0 * confs - 1.0))
        spread = float(np.std(pred_sq, axis=0).sum())
        lost = bool(mean_cos < sim_threshold or spread < 18.0)
        if not lost:
            pred_orig_s1 = (pred_sq - np.array([px, py])) / sc
            pred_roi, confs_roi, _ = transfer_keypoints_two_stage_roi(
                frame0_rgb,
                teach_kp,
                im,
                pred_orig_s1,
                best_ang,
                _extract_roi,
                local_radius_px=34.0,
                angle_offsets=(-6.0, 0.0, 6.0),
            )
            # Confidence-weighted 2D rigid consensus suppresses per-patch jitter using frame-0 shape.
            pred_rigid = weighted_kabsch_2d(teach_kp, pred_roi, np.maximum(confs_roi - 0.80, 0.02))
            pred_final = 0.35 * pred_roi + 0.65 * pred_rigid
            final_conf = float(np.mean(confs_roi))
        else:
            pred_final = np.zeros((0, 2))
            final_conf = float(np.mean(confs))
        lat_ms = (time.perf_counter() - t0) * 1000.0
        raw_sims.append((idx, mean_cos, lost))
        out_frames.append(
            {
                "frame_idx": idx,
                "contour_px": [] if lost else [[round(float(u), 3), round(float(v), 3)] for u, v in pred_final],
                "confidence": round(final_conf, 4),
                "lost": lost,
                "latency_ms": round(lat_ms, 2),
            }
        )

    out_dir.mkdir(parents=True, exist_ok=True)
    payload = {
        "schema": "vg-l3-proposals/1",
        "method": "dinov3_vits16_l8_seq",
        "provider": ext.provider,
        "model_id": ext.card.repo_id,
        "revision": ext.card.revision,
        "weights_sha256": weights_sha256(ext.card),
        "layer_index": layer,
        "frames": out_frames,
    }
    out_path = out_dir / "dinov3_vits16_l8_seq.json"
    out_path.write_text(json.dumps(payload, indent=2) + "\n")
    print(f"wrote L3 sequence proposals to {out_path} ({len(out_frames)} frames)")
    print("per-frame mean_cos / lost:", [(i, round(c, 3), l) for i, c, l in raw_sims])
    return out_path


def main(argv: list[str] | None = None) -> None:
    p = argparse.ArgumentParser(description="Export L3 sequence tracking priors with DINOv3 ViT-S/16")
    p.add_argument("--dataset", required=True)
    p.add_argument("--out", required=True)
    p.add_argument("--device", default=os.environ.get("VG_ML_DEVICE", "cpu"))
    args = p.parse_args(argv)
    export_l3_sequence_priors(Path(args.dataset), Path(args.out), device=args.device)


if __name__ == "__main__":
    main()
