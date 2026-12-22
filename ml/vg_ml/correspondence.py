"""Dense correspondence keypoint transfer for L4 / G6 (`PE-Core` LIT-002 vs `DINOv3` LIT-016).

Follows ADR 0010 & `docs/research/l4-gate-preregistration.md`:
- The model-free NumPy matching core (`letterbox_square_rgb`, `upsample_feature_map`,
  `sample_feature_map_bilinear`, `transfer_keypoints_from_feature_maps`) runs in pure NumPy
  and is covered by `ml/tests/test_l4_correspondence.py` without installing `torch` or `timm`.
- Real pretrained ViT backbones (`PE-Core-S/16` via `timm` and `DINOv3 ViT-S/16` via
  `transformers`) run lazily behind the optional `learned` extra, sweep intermediate
  transformer blocks ONLY on `split == "dev"`, freeze optimal block `L*`, and export one-shot
  frozen predictions for `dev + heldout` into `assets/priors/learned/l4_variant_tier_c/`.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import os
import time
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

import numpy as np
from PIL import Image

from .learned import DINOV3_VITS16, ModelCard, library_versions, seed_everything, weights_sha256

PE_CORE_S16 = ModelCard(
    repo_id="timm/vit_pe_core_small_patch16_384.fb",
    revision="255fa76e26fdf8daa47e0d607da46b7051879045",
    license="Apache-2.0",
    license_url="https://huggingface.co/timm/vit_pe_core_small_patch16_384.fb",
    restrictions="Model card metadata: `license: apache-2.0`; Meta Perception Encoder PE-Core-S/16.",
    gated=False,
    weights_file="model.safetensors",
)


def letterbox_square_rgb(
    rgb: np.ndarray, size: int = 384
) -> tuple[np.ndarray, tuple[float, float, float]]:
    """Letterbox `(H, W, 3)` RGB image into `(size, size, 3)` preserving aspect ratio.

    Returns `(padded_rgb_u8, (scale, pad_x, pad_y))` where image pixel `(u, v)` maps to
    `u_sq = u * scale + pad_x`, `v_sq = v * scale + pad_y`.
    """
    arr = np.asarray(rgb, dtype=np.uint8)
    if arr.ndim == 2:
        arr = np.stack([arr, arr, arr], axis=-1)
    h, w, _ = arr.shape
    scale = float(size) / float(max(h, w))
    nw = max(1, int(round(w * scale)))
    nh = max(1, int(round(h * scale)))
    resized = np.asarray(
        Image.fromarray(arr).resize((nw, nh), Image.Resampling.BICUBIC),
        dtype=np.uint8,
    )
    # Fill pad margins with border median (dark anodized table color).
    border = np.concatenate([resized[0], resized[-1], resized[:, 0], resized[:, -1]], axis=0)
    fill = np.rint(np.median(border, axis=0)).astype(np.uint8)
    canvas = np.empty((size, size, 3), dtype=np.uint8)
    canvas[:, :] = fill
    pad_x = (size - nw) // 2
    pad_y = (size - nh) // 2
    canvas[pad_y : pad_y + nh, pad_x : pad_x + nw] = resized
    return canvas, (scale, float(pad_x), float(pad_y))


def compute_robust_roi_box(
    points_xy: np.ndarray,
    img_hw: tuple[int, int],
    pad_frac: float = 0.30,
    min_size_px: float = 64.0,
) -> tuple[int, int, int, int]:
    """Compute a padded square ROI box `(u0, v0, u1, v1)` around `points_xy` with MAD outlier trimming."""
    h_img, w_img = int(img_hw[0]), int(img_hw[1])
    pts = np.asarray(points_xy, dtype=np.float64)
    if len(pts) == 0:
        side = min(h_img, w_img)
        u0 = max(0, (w_img - side) // 2)
        v0 = max(0, (h_img - side) // 2)
        return (u0, v0, u0 + side, v0 + side)

    if len(pts) >= 6:
        med = np.median(pts, axis=0)
        q75 = np.percentile(pts, 75, axis=0)
        q25 = np.percentile(pts, 25, axis=0)
        iqr = np.maximum(q75 - q25, 12.0)
        inliers = np.all(np.abs(pts - med[None, :]) <= 2.2 * iqr[None, :], axis=1)
        if int(inliers.sum()) >= max(4, len(pts) // 2):
            pts = pts[inliers]

    min_xy = pts.min(axis=0)
    max_xy = pts.max(axis=0)
    span = float(max(max_xy[0] - min_xy[0], max_xy[1] - min_xy[1], min_size_px))
    side = min(float(min(h_img, w_img)), span * (1.0 + 2.0 * pad_frac))
    cx, cy = (min_xy + max_xy) * 0.5
    u0 = float(np.clip(cx - 0.5 * side, 0.0, max(0.0, float(w_img) - side)))
    v0 = float(np.clip(cy - 0.5 * side, 0.0, max(0.0, float(h_img) - side)))
    u1 = min(w_img, int(round(u0 + side)))
    v1 = min(h_img, int(round(v0 + side)))
    return (int(round(u0)), int(round(v0)), max(u1, int(round(u0)) + 16), max(v1, int(round(v0)) + 16))


def crop_square_roi_rgb(
    rgb: np.ndarray,
    box_uv: tuple[int, int, int, int],
    out_size: int = 384,
) -> tuple[np.ndarray, tuple[float, float, float, float]]:
    """Crop `[u0:u1, v0:v1]` and resize to `(out_size, out_size, 3)`, returning `(roi, (sx, sy, u0, v0))`."""
    u0, v0, u1, v1 = box_uv
    arr = np.asarray(rgb, dtype=np.uint8)
    crop = arr[v0:v1, u0:u1]
    ch, cw = crop.shape[:2]
    resized = np.asarray(
        Image.fromarray(crop).resize((out_size, out_size), Image.Resampling.BICUBIC),
        dtype=np.uint8,
    )
    sx = float(out_size) / float(max(cw, 1))
    sy = float(out_size) / float(max(ch, 1))
    return resized, (sx, sy, float(u0), float(v0))


def map_points_to_roi(
    pts_uv: np.ndarray, roi_xform: tuple[float, float, float, float]
) -> np.ndarray:
    sx, sy, u0, v0 = roi_xform
    pts = np.asarray(pts_uv, dtype=np.float64)
    return np.stack([(pts[:, 0] - u0) * sx, (pts[:, 1] - v0) * sy], axis=-1)


def unmap_points_from_roi(
    pts_roi: np.ndarray, roi_xform: tuple[float, float, float, float]
) -> np.ndarray:
    sx, sy, u0, v0 = roi_xform
    pts = np.asarray(pts_roi, dtype=np.float64)
    return np.stack([pts[:, 0] / sx + u0, pts[:, 1] / sy + v0], axis=-1)


def rotate_rgb_and_points(
    rgb: np.ndarray, keypoints_xy: np.ndarray, angle_deg: float
) -> tuple[np.ndarray, np.ndarray]:
    """Rotate `rgb` around foreground centroid (or center) by `angle_deg` (CCW in +Y down -> wait: PIL rotates CCW around center) and rotate keypoints identically."""
    arr = np.asarray(rgb, dtype=np.uint8)
    h, w = arr.shape[:2]
    kp = np.asarray(keypoints_xy, dtype=np.float64).copy()
    if abs(angle_deg) < 1e-6:
        return arr, kp

    cx, cy = (kp[:, 0].mean(), kp[:, 1].mean()) if len(kp) > 0 else (w * 0.5, h * 0.5)
    border = np.concatenate([arr[0], arr[-1], arr[:, 0], arr[:, -1]], axis=0)
    fill = tuple(int(v) for v in np.rint(np.median(border, axis=0)))
    # PIL rotate(theta, center=(cx, cy)): rotates pixel grid counter-clockwise in screen (+Y down)
    # which moves (x - cx, y - cy) by -theta in standard (+X right, +Y down) matrix:
    # u' = cx + (x-cx)*cos(theta) + (y-cy)*sin(theta)
    # v' = cy - (x-cx)*sin(theta) + (y-cy)*cos(theta)
    pil_im = Image.fromarray(arr).rotate(
        angle_deg,
        resample=Image.Resampling.BICUBIC,
        center=(float(cx), float(cy)),
        fillcolor=fill,
    )
    th = math.radians(angle_deg)
    c, s = math.cos(th), math.sin(th)
    dx = kp[:, 0] - cx
    dy = kp[:, 1] - cy
    kp_rot = np.stack([cx + dx * c + dy * s, cy - dx * s + dy * c], axis=-1)
    return np.asarray(pil_im, dtype=np.uint8), kp_rot


def L2_normalize(feat: np.ndarray, axis: int = 0) -> np.ndarray:
    norm = np.linalg.norm(feat, axis=axis, keepdims=True)
    return feat / np.maximum(norm, 1e-8)


def upsample_feature_map(feat_chw: np.ndarray, out_hw: tuple[int, int]) -> np.ndarray:
    """Bilinearly upsample `(C, H_f, W_f)` feature map to `(C, H_u, W_u)` and L2-normalize."""
    c, h_in, w_in = feat_chw.shape
    h_out, w_out = out_hw
    if h_in == h_out and w_in == w_out:
        return L2_normalize(feat_chw.astype(np.float32, copy=False), axis=0)
    gy = np.clip((np.arange(h_out, dtype=np.float64) + 0.5) * (h_in / h_out) - 0.5, 0.0, h_in - 1.0)
    gx = np.clip((np.arange(w_out, dtype=np.float64) + 0.5) * (w_in / w_out) - 0.5, 0.0, w_in - 1.0)
    y0 = np.floor(gy).astype(np.int32)
    x0 = np.floor(gx).astype(np.int32)
    y1 = np.minimum(y0 + 1, h_in - 1)
    x1 = np.minimum(x0 + 1, w_in - 1)
    wy = (gy - y0).astype(np.float32)[None, :, None]
    wx = (gx - x0).astype(np.float32)[None, None, :]
    top = feat_chw[:, y0][:, :, x0] * (1.0 - wx) + feat_chw[:, y0][:, :, x1] * wx
    bot = feat_chw[:, y1][:, :, x0] * (1.0 - wx) + feat_chw[:, y1][:, :, x1] * wx
    up = top * (1.0 - wy) + bot * wy
    return L2_normalize(up.astype(np.float32), axis=0)


def sample_feature_map_bilinear(
    feat_chw: np.ndarray, xy_img: np.ndarray, img_hw: tuple[int, int]
) -> np.ndarray:
    """Sample `(C, H_f, W_f)` features at `(K, 2)` `(u, v)` coordinates in `img_hw=(H, W)`."""
    c, hf, wf = feat_chw.shape
    h_img, w_img = img_hw
    pts = np.asarray(xy_img, dtype=np.float64)
    gx = np.clip((pts[:, 0] + 0.5) * (wf / float(w_img)) - 0.5, 0.0, float(wf - 1))
    gy = np.clip((pts[:, 1] + 0.5) * (hf / float(h_img)) - 0.5, 0.0, float(hf - 1))
    x0 = np.floor(gx).astype(np.int32)
    y0 = np.floor(gy).astype(np.int32)
    x1 = np.minimum(x0 + 1, wf - 1)
    y1 = np.minimum(y0 + 1, hf - 1)
    tx = (gx - x0).astype(np.float32)[None, :]
    ty = (gy - y0).astype(np.float32)[None, :]
    top = feat_chw[:, y0, x0] * (1.0 - tx) + feat_chw[:, y0, x1] * tx
    bot = feat_chw[:, y1, x0] * (1.0 - tx) + feat_chw[:, y1, x1] * tx
    sampled = top * (1.0 - ty) + bot * ty
    return L2_normalize(sampled.T, axis=1)  # (K, C)


def transfer_keypoints_from_feature_maps(
    ref_banks: list[tuple[float, np.ndarray, np.ndarray]],
    var_feat_chw: np.ndarray,
    img_hw: tuple[int, int] = (384, 384),
    upsample_size: int = 72,
    window_radius: int = 3,
    temperature: float = 0.05,
    valid_box_uv: tuple[float, float, float, float] | None = None,
) -> tuple[np.ndarray, np.ndarray, float]:
    """Transfer keypoints from reference feature-map banks `(angle_deg, feat_chw, ref_kp_uv)` to variant `var_feat_chw`.

    Returns `(pred_kp_uv (K, 2), confidences (K,), best_angle_deg)` in `img_hw` coordinates.
    """
    var_up = upsample_feature_map(var_feat_chw, (upsample_size, upsample_size))
    c, hu, wu = var_up.shape
    var_flat = var_up.reshape(c, hu * wu)  # (C, N)
    scale_u = float(img_hw[1]) / float(wu)
    scale_v = float(img_hw[0]) / float(hu)

    # Restrict search inside valid letterboxed content region if provided.
    valid_mask = np.ones((hu, wu), dtype=bool)
    if valid_box_uv is not None:
        u0, v0, u1, v1 = valid_box_uv
        yy, xx = np.meshgrid(np.arange(hu), np.arange(wu), indexing="ij")
        uc = (xx + 0.5) * scale_u - 0.5
        vc = (yy + 0.5) * scale_v - 0.5
        valid_mask = (uc >= u0) & (uc <= u1) & (vc >= v0) & (vc <= v1)
    valid_flat = valid_mask.reshape(-1)

    best_score = -1e9
    best_out: tuple[np.ndarray, np.ndarray, float] | None = None

    for angle_deg, ref_feat_chw, ref_kp_uv in ref_banks:
        ref_up = upsample_feature_map(ref_feat_chw, (hu, wu))
        q_desc = sample_feature_map_bilinear(ref_up, ref_kp_uv, img_hw)  # (K, C)
        sim = q_desc @ var_flat  # (K, hu*wu)
        sim[:, ~valid_flat] = -2.0
        sim_2d = sim.reshape(len(ref_kp_uv), hu, wu)

        k_count = len(ref_kp_uv)
        preds = np.zeros((k_count, 2), dtype=np.float64)
        confs = np.zeros(k_count, dtype=np.float64)
        peak_sims = np.zeros(k_count, dtype=np.float64)

        for k in range(k_count):
            smap = sim_2d[k]
            flat_idx = int(np.argmax(smap))
            py, px = divmod(flat_idx, wu)
            peak = float(smap[py, px])
            peak_sims[k] = peak

            y0 = max(0, py - window_radius)
            y1 = min(hu, py + window_radius + 1)
            x0 = max(0, px - window_radius)
            x1 = min(wu, px + window_radius + 1)
            patch = smap[y0:y1, x0:x1]
            logits = (patch - peak) / max(temperature, 1e-4)
            w_patch = np.exp(np.clip(logits, -40.0, 0.0))
            w_sum = float(w_patch.sum())
            if w_sum > 1e-9:
                ys = np.arange(y0, y1, dtype=np.float64)[:, None]
                xs = np.arange(x0, x1, dtype=np.float64)[None, :]
                cy_f = float((w_patch * ys).sum() / w_sum)
                cx_f = float((w_patch * xs).sum() / w_sum)
            else:
                cy_f, cx_f = float(py), float(px)

            preds[k, 0] = (cx_f + 0.5) * scale_u - 0.5
            preds[k, 1] = (cy_f + 0.5) * scale_v - 0.5
            confs[k] = max(0.0, min(1.0, 0.5 * (peak + 1.0)))

        # Favor both high cosine similarity and non-collapsed spatial diversity across the contour.
        spread = float(np.std(preds, axis=0).sum())
        diversity_bonus = min(spread, 120.0) * 0.0015
        score = float(peak_sims.mean()) + diversity_bonus
        if score > best_score:
            best_score = score
            best_out = (preds, confs, angle_deg)

    assert best_out is not None
    return best_out


def transfer_keypoints_two_stage_roi(
    ref_rgb: np.ndarray,
    ref_kp_uv: np.ndarray,
    var_rgb: np.ndarray,
    stage1_pred_uv: np.ndarray,
    stage1_angle_deg: float,
    extract_fn: Any,
    roi_size: int = 384,
    upsample_size: int = 72,
    local_radius_px: float = 38.0,
    angle_offsets: tuple[float, ...] = (-12.0, -6.0, 0.0, 6.0, 12.0),
) -> tuple[np.ndarray, np.ndarray, float]:
    """Refine coarse Stage-1 keypoints inside tight padded square ROIs around ref & predicted part."""
    ref_box = compute_robust_roi_box(ref_kp_uv, ref_rgb.shape[:2], pad_frac=0.30, min_size_px=72.0)
    ref_roi_rgb, ref_xform = crop_square_roi_rgb(ref_rgb, ref_box, out_size=roi_size)
    ref_kp_roi = map_points_to_roi(ref_kp_uv, ref_xform)

    var_box = compute_robust_roi_box(stage1_pred_uv, var_rgb.shape[:2], pad_frac=0.34, min_size_px=76.0)
    var_roi_rgb, var_xform = crop_square_roi_rgb(var_rgb, var_box, out_size=roi_size)
    var_feat_roi = extract_fn(var_roi_rgb)
    var_up = upsample_feature_map(var_feat_roi, (upsample_size, upsample_size))
    c, hu, wu = var_up.shape
    var_flat = var_up.reshape(c, hu * wu)

    scale_u = float(roi_size) / float(wu)
    scale_v = float(roi_size) / float(hu)
    stage1_roi = map_points_to_roi(stage1_pred_uv, var_xform)
    rad_roi_u = local_radius_px * var_xform[0]
    rad_roi_v = local_radius_px * var_xform[1]
    yy, xx = np.meshgrid(np.arange(hu), np.arange(wu), indexing="ij")
    uc_grid = (xx + 0.5) * scale_u - 0.5
    vc_grid = (yy + 0.5) * scale_v - 0.5

    best_score = -1e9
    best_preds_orig: np.ndarray | None = None
    best_confs: np.ndarray | None = None
    best_ang = stage1_angle_deg

    for d_ang in angle_offsets:
        ang = stage1_angle_deg + d_ang
        rot_roi, rot_kp_roi = rotate_rgb_and_points(ref_roi_rgb, ref_kp_roi, ang)
        ref_feat = extract_fn(rot_roi)
        ref_up = upsample_feature_map(ref_feat, (hu, wu))
        q_desc = sample_feature_map_bilinear(ref_up, rot_kp_roi, (roi_size, roi_size))
        sim_all = (q_desc @ var_flat).reshape(len(ref_kp_uv), hu, wu)

        preds_roi = np.zeros((len(ref_kp_uv), 2), dtype=np.float64)
        confs = np.zeros(len(ref_kp_uv), dtype=np.float64)
        peak_sims = np.zeros(len(ref_kp_uv), dtype=np.float64)

        for k in range(len(ref_kp_uv)):
            # Constrain search locally around Stage-1 prediction to block cross-leg teleports.
            du = (uc_grid - stage1_roi[k, 0]) / max(rad_roi_u, 1e-6)
            dv = (vc_grid - stage1_roi[k, 1]) / max(rad_roi_v, 1e-6)
            local_mask = (du * du + dv * dv) <= 1.0
            smap = np.where(local_mask, sim_all[k], -2.0)

            flat_idx = int(np.argmax(smap))
            py, px = divmod(flat_idx, wu)
            peak = float(smap[py, px])
            peak_sims[k] = peak

            y0 = max(0, py - 3)
            y1 = min(hu, py + 4)
            x0 = max(0, px - 3)
            x1 = min(wu, px + 4)
            patch = smap[y0:y1, x0:x1]
            logits = (patch - peak) / 0.05
            w_patch = np.exp(np.clip(logits, -40.0, 0.0))
            w_sum = float(w_patch.sum())
            if w_sum > 1e-9:
                ys = np.arange(y0, y1, dtype=np.float64)[:, None]
                xs = np.arange(x0, x1, dtype=np.float64)[None, :]
                cy_f = float((w_patch * ys).sum() / w_sum)
                cx_f = float((w_patch * xs).sum() / w_sum)
            else:
                cy_f, cx_f = float(py), float(px)

            preds_roi[k, 0] = (cx_f + 0.5) * scale_u - 0.5
            preds_roi[k, 1] = (cy_f + 0.5) * scale_v - 0.5
            confs[k] = max(0.0, min(1.0, 0.5 * (peak + 1.0)))

        score = float(peak_sims.mean())
        if score > best_score:
            best_score = score
            best_preds_orig = unmap_points_from_roi(preds_roi, var_xform)
            best_confs = confs
            best_ang = ang

    assert best_preds_orig is not None and best_confs is not None
    return best_preds_orig, best_confs, best_ang


class _BaseViTFeatureExtractor:
    """Lazy ViT dense feature extractor for `PE-Core-S/16` and `DINOv3 ViT-S/16`."""

    key: str = ""
    provider: str = ""
    card: ModelCard
    input_size: int = 384

    def __init__(self, device: str) -> None:
        self.device = device

    def extract_layers(self, rgb_384_u8: np.ndarray, layers: list[int]) -> dict[int, np.ndarray]:
        raise NotImplementedError


class PeCoreSmallExtractor(_BaseViTFeatureExtractor):
    """Meta Perception Encoder `PE-Core-S/16` (`timm`, Apache-2.0, `LIT-002`)."""

    key = "pe_core_s16"
    provider = "pe_core_s16_timm"
    card = PE_CORE_S16
    available_layers = [4, 6, 8, 9, 10, 11, 12]

    def __init__(self, device: str) -> None:
        super().__init__(device)
        import timm
        import torch

        seed_everything(0)
        self.torch = torch
        self.model = (
            timm.create_model(
                f"hf-hub:{self.card.repo_id}@{self.card.revision}", pretrained=True
            )
            .to(device=device, dtype=torch.float32)
            .eval()
        )
        self.mean = np.array([0.5, 0.5, 0.5], dtype=np.float32)
        self.std = np.array([0.5, 0.5, 0.5], dtype=np.float32)

    def extract_layers(self, rgb_384_u8: np.ndarray, layers: list[int]) -> dict[int, np.ndarray]:
        a = (rgb_384_u8.astype(np.float32) / 255.0 - self.mean) / self.std
        x = self.torch.from_numpy(a).permute(2, 0, 1)[None].to(self.device)
        idx_0 = [b - 1 for b in layers]
        with self.torch.no_grad():
            _, inters = self.model.forward_intermediates(x, indices=idx_0, output_fmt="NCHW")
        if self.device == "mps":
            self.torch.mps.synchronize()
        return {
            b: L2_normalize(t[0].detach().cpu().numpy().astype(np.float32), axis=0)
            for b, t in zip(layers, inters)
        }


class DinoV3SmallExtractor(_BaseViTFeatureExtractor):
    """Meta `DINOv3 ViT-S/16` dense hidden-state extractor (`transformers`, `LIT-016`)."""

    key = "dinov3_vits16"
    provider = "dinov3_vits16_hf"
    card = DINOV3_VITS16
    available_layers = [6, 8, 10, 12]

    def __init__(self, device: str) -> None:
        super().__init__(device)
        import torch
        from transformers import AutoModel

        seed_everything(0)
        self.torch = torch
        self.model = AutoModel.from_pretrained(
            self.card.repo_id, revision=self.card.revision, torch_dtype=torch.float32
        ).to(device).eval()
        self.patch = int(self.model.config.patch_size)
        self.n_prefix = 1 + int(self.model.config.num_register_tokens)
        self.mean = np.array([0.485, 0.456, 0.406], dtype=np.float32)
        self.std = np.array([0.229, 0.224, 0.225], dtype=np.float32)

    def extract_layers(self, rgb_384_u8: np.ndarray, layers: list[int]) -> dict[int, np.ndarray]:
        a = (rgb_384_u8.astype(np.float32) / 255.0 - self.mean) / self.std
        x = self.torch.from_numpy(a).permute(2, 0, 1)[None].to(self.device)
        with self.torch.no_grad():
            out = self.model(pixel_values=x, output_hidden_states=True)
        if self.device == "mps":
            self.torch.mps.synchronize()
        gh = self.input_size // self.patch
        gw = self.input_size // self.patch
        res = {}
        for b in layers:
            tok = out.hidden_states[b][0, self.n_prefix :]  # (gh*gw, C)
            f = tok.reshape(gh, gw, -1).permute(2, 0, 1).detach().cpu().numpy().astype(np.float32)
            res[b] = L2_normalize(f, axis=0)
        return res


def _pixel_to_table_mm_approx(px_uv: np.ndarray, cam: dict[str, Any]) -> np.ndarray:
    """Invert pinhole+Brown-Conrady5 extrinsics cleanly onto `z_table = 0` for `dev` layer selection only."""
    fx, fy, cx, cy = float(cam["fx"]), float(cam["fy"]), float(cam["cx"]), float(cam["cy"])
    d = cam.get("distortion") or {"k1": 0.0, "k2": 0.0, "k3": 0.0, "p1": 0.0, "p2": 0.0}
    xd = (px_uv[:, 0] - cx) / fx
    yd = (px_uv[:, 1] - cy) / fy
    x, y = xd.copy(), yd.copy()
    for _ in range(8):
        r2 = x * x + y * y
        rad = 1.0 + d["k1"] * r2 + d["k2"] * (r2 ** 2) + d["k3"] * (r2 ** 3)
        dx_t = 2.0 * d["p1"] * x * y + d["p2"] * (r2 + 2.0 * x * x)
        dy_t = d["p1"] * (r2 + 2.0 * y * y) + 2.0 * d["p2"] * x * y
        x = (xd - dx_t) / rad
        y = (yd - dy_t) / rad

    def iso_to_mat(iso: dict[str, Any]) -> np.ndarray:
        qx, qy, qz, qw = [float(v) for v in iso["rotation"]]
        r = np.array([
            [1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy - qz * qw), 2 * (qx * qz + qy * qw)],
            [2 * (qx * qy + qz * qw), 1 - 2 * (qx * qx + qz * qz), 2 * (qy * qz - qx * qw)],
            [2 * (qx * qz - qy * qw), 2 * (qy * qz + qx * qw), 1 - 2 * (qx * qx + qy * qy)],
        ])
        m = np.eye(4)
        m[:3, :3] = r
        m[:3, 3] = [float(v) for v in iso["translation"]]
        return m

    w_se3_c = iso_to_mat(cam["world_se3_camera"])
    w_se3_t = iso_to_mat(cam["world_se3_table"])
    t_se3_c = np.linalg.inv(w_se3_t) @ w_se3_c
    org = t_se3_c[:3, 3]
    dirs_cam = np.stack([x, y, np.ones_like(x)], axis=-1)
    dirs_tbl = (t_se3_c[:3, :3] @ dirs_cam.T).T
    lam = -org[2] / dirs_tbl[:, 2]
    pts_m = org[None, :] + lam[:, None] * dirs_tbl
    return pts_m[:, :2] * 1000.0


def _build_ref_banks_for_layers(
    extractor: _BaseViTFeatureExtractor,
    ref_rgb: np.ndarray,
    ref_kp_xy: np.ndarray,
    layers: list[int],
    angles: tuple[float, ...] = (-36.0, -18.0, 0.0, 18.0, 36.0),
) -> dict[int, list[tuple[float, np.ndarray, np.ndarray]]]:
    banks: dict[int, list[tuple[float, np.ndarray, np.ndarray]]] = {l: [] for l in layers}
    for ang in angles:
        rot_img, rot_kp = rotate_rgb_and_points(ref_rgb, ref_kp_xy, ang)
        sq_img, (sc, px, py) = letterbox_square_rgb(rot_img, extractor.input_size)
        kp_sq = rot_kp * sc + np.array([px, py])
        feats = extractor.extract_layers(sq_img, layers)
        for l in layers:
            banks[l].append((ang, feats[l], kp_sq))
    return banks


def export_l4_study(
    dataset_dir: Path,
    out_dir: Path,
    device: str = "cpu",
    angles: tuple[float, ...] = (-36.0, -18.0, 0.0, 18.0, 36.0),
) -> Path:
    scenes_index = json.loads((dataset_dir / "scenes.json").read_text())
    # Used strictly on `split == "dev"` during intermediate-layer selection (`LIT-002`);
    # NEVER read or inspected for `split == "heldout"`!
    truth_all = json.loads((dataset_dir / "ground_truth.json").read_text())
    dev_truth_mm = {
        v["id"]: np.asarray(v["keypoints_table_mm"], dtype=np.float64)
        for v in truth_all["variants"]
        if v["split"] == "dev"
    }

    cam = scenes_index["camera"]
    ref_info = scenes_index["reference"]
    ref_rgb = np.asarray(Image.open(dataset_dir / ref_info["image_path"]).convert("RGB"), dtype=np.uint8)
    ref_kp = np.asarray(ref_info["keypoints_px"], dtype=np.float64)
    w_img, h_img = int(ref_info["width"]), int(ref_info["height"])

    dev_scenes = [s for s in scenes_index["scenes"] if s["split"] == "dev"]
    all_scenes = scenes_index["scenes"]

    # Load raw RGB + letterbox once.
    scene_raw: dict[str, np.ndarray] = {}
    scene_sq: dict[str, tuple[np.ndarray, tuple[float, float, float], tuple[float, float, float, float]]] = {}
    for s in all_scenes:
        im = np.asarray(Image.open(dataset_dir / s["image_path"]).convert("RGB"), dtype=np.uint8)
        scene_raw[s["id"]] = im
        sq, (sc, px, py) = letterbox_square_rgb(im, 384)
        valid_box = (px, py, px + w_img * sc - 1.0, py + h_img * sc - 1.0)
        scene_sq[s["id"]] = (sq, (sc, px, py), valid_box)

    extractors: list[tuple[str, _BaseViTFeatureExtractor, list[int]]] = [
        ("PE-Core-S/16", PeCoreSmallExtractor(device), [4, 6, 8, 9, 10, 11, 12]),
        ("DINOv3 ViT-S/16", DinoV3SmallExtractor(device), [6, 8, 10, 12]),
    ]

    dev_sweep_rows: list[dict[str, Any]] = []
    manifest_methods: dict[str, Any] = {}
    out_dir.mkdir(parents=True, exist_ok=True)
    lib_vers = library_versions()

    for fam_label, ext, cand_layers in extractors:
        banks = _build_ref_banks_for_layers(ext, ref_rgb, ref_kp, cand_layers, angles=angles)
        # Extract dev variant features across all candidate layers once.
        dev_feats: dict[str, tuple[dict[int, np.ndarray], float]] = {}
        for s in dev_scenes:
            sq, _, _ = scene_sq[s["id"]]
            t0 = time.perf_counter()
            fl = ext.extract_layers(sq, cand_layers)
            dt_ms = (time.perf_counter() - t0) * 1000.0 / float(len(cand_layers))
            dev_feats[s["id"]] = (fl, dt_ms)

        best_layer = cand_layers[-1]
        best_score_tuple = (1e9, 1e9)
        fam_points: list[dict[str, Any]] = []

        for l in cand_layers:
            raw_errs = []
            wrong_cnt = 0
            tot_cnt = 0
            for s in dev_scenes:
                sid = s["id"]
                _, (sc, px, py), valid_box = scene_sq[sid]
                fl, _ = dev_feats[sid]
                pred_sq, _, _ = transfer_keypoints_from_feature_maps(
                    banks[l], fl[l], img_hw=(384, 384), valid_box_uv=valid_box
                )
                pred_orig = (pred_sq - np.array([px, py])) / sc
                pred_mm = _pixel_to_table_mm_approx(pred_orig, cam)
                gt_mm = dev_truth_mm[sid]
                d = np.linalg.norm(pred_mm - gt_mm, axis=1)
                raw_errs.append(float(d.mean()))
                wrong_cnt += int((d > 5.0).sum())
                tot_cnt += len(d)
            mean_raw = float(np.mean(raw_errs))
            wrong_pct = 100.0 * float(wrong_cnt) / float(max(tot_cnt, 1))
            pt = {
                "model_family": fam_label,
                "layer_index": l,
                "is_selected": False,
                "dev_raw_err_mm": round(mean_raw, 4),
                "dev_wrong_pct": round(wrong_pct, 2),
            }
            fam_points.append(pt)
            tup = (mean_raw, wrong_pct)
            if tup < best_score_tuple:
                best_score_tuple = tup
                best_layer = l

        for pt in fam_points:
            if pt["layer_index"] == best_layer:
                pt["is_selected"] = True
        dev_sweep_rows.extend(fam_points)

        # Freeze selected layer L* + final layer 12, then run ONCE across dev + heldout.
        export_specs: list[tuple[str, int]] = [(f"{ext.key}_interm", best_layer)]
        if best_layer != 12:
            export_specs.append((f"{ext.key}_final", 12))
        else:
            # Always keep explicit final baseline named clearly for comparison.
            export_specs = [(f"{ext.key}_final", 12)]
            if len(cand_layers) >= 2:
                best_nonfinal = min(
                    [p for p in fam_points if p["layer_index"] != 12],
                    key=lambda p: (p["dev_raw_err_mm"], p["dev_wrong_pct"]),
                )
                export_specs.insert(0, (f"{ext.key}_interm", int(best_nonfinal["layer_index"])))

        export_layers = sorted({l for _, l in export_specs})
        roi_method = f"{ext.key}_interm_roi"
        for method_name, _ in export_specs:
            (out_dir / method_name).mkdir(parents=True, exist_ok=True)
        (out_dir / roi_method).mkdir(parents=True, exist_ok=True)

        # Pre-cache Stage-2 rotated ROI reference features at the frozen intermediate block `best_layer`.
        ref_roi_box = compute_robust_roi_box(ref_kp, ref_rgb.shape[:2], pad_frac=0.30, min_size_px=72.0)
        ref_roi_rgb, ref_xform = crop_square_roi_rgb(ref_rgb, ref_roi_box, out_size=384)
        ref_kp_roi = map_points_to_roi(ref_kp, ref_xform)
        roi_ref_cache: dict[float, tuple[np.ndarray, np.ndarray]] = {}

        def _extract_best_layer(rgb_384: np.ndarray) -> np.ndarray:
            return ext.extract_layers(rgb_384, [best_layer])[best_layer]

        for s in all_scenes:
            sid = s["id"]
            sq, (sc, px, py), valid_box = scene_sq[sid]
            t0 = time.perf_counter()
            fl = ext.extract_layers(sq, export_layers)
            feat_ms = (time.perf_counter() - t0) * 1000.0
            stage1_best_pred_orig: np.ndarray | None = None
            stage1_best_ang = 0.0
            stage1_wall_ms = 0.0
            for method_name, layer_idx in export_specs:
                t1 = time.perf_counter()
                pred_sq, confs, best_ang = transfer_keypoints_from_feature_maps(
                    banks[layer_idx], fl[layer_idx], img_hw=(384, 384), valid_box_uv=valid_box
                )
                match_ms = (time.perf_counter() - t1) * 1000.0
                pred_orig = (pred_sq - np.array([px, py])) / sc
                wall_this = feat_ms / float(len(export_layers)) + match_ms
                if method_name == f"{ext.key}_interm":
                    stage1_best_pred_orig = pred_orig
                    stage1_best_ang = best_ang
                    stage1_wall_ms = wall_this
                prop = {
                    "scene_id": sid,
                    "method": method_name,
                    "provider": ext.provider,
                    "model_version": ext.card.version,
                    "layer_index": layer_idx,
                    "keypoints_px": [[round(float(u), 3), round(float(v), 3)] for u, v in pred_orig],
                    "confidences": [round(float(c), 4) for c in confs],
                    "wall_ms": round(wall_this, 2),
                }
                (out_dir / method_name / f"{sid}.json").write_text(json.dumps(prop, indent=2) + "\n")

            # Stage-2 ROI zoom refinement using frozen `best_layer` (zero heldout truth read).
            assert stage1_best_pred_orig is not None
            t_roi0 = time.perf_counter()
            var_box = compute_robust_roi_box(
                stage1_best_pred_orig, scene_raw[sid].shape[:2], pad_frac=0.34, min_size_px=76.0
            )
            var_roi_rgb, var_xform = crop_square_roi_rgb(scene_raw[sid], var_box, out_size=384)
            var_feat_roi = _extract_best_layer(var_roi_rgb)
            var_up = upsample_feature_map(var_feat_roi, (72, 72))
            c_dim, hu, wu = var_up.shape
            var_flat = var_up.reshape(c_dim, hu * wu)
            scale_u, scale_v = 384.0 / float(wu), 384.0 / float(hu)
            stage1_roi = map_points_to_roi(stage1_best_pred_orig, var_xform)
            rad_u, rad_v = 38.0 * var_xform[0], 38.0 * var_xform[1]
            yy, xx = np.meshgrid(np.arange(hu), np.arange(wu), indexing="ij")
            uc_grid = (xx + 0.5) * scale_u - 0.5
            vc_grid = (yy + 0.5) * scale_v - 0.5

            best_roi_score = -1e9
            best_roi_preds = stage1_best_pred_orig
            best_roi_confs = np.ones(len(ref_kp), dtype=np.float64) * 0.5
            for d_ang in (-12.0, -6.0, 0.0, 6.0, 12.0):
                ang = round(stage1_best_ang + d_ang, 2)
                if ang not in roi_ref_cache:
                    rot_roi, rot_kp_roi = rotate_rgb_and_points(ref_roi_rgb, ref_kp_roi, ang)
                    roi_ref_cache[ang] = (_extract_best_layer(rot_roi), rot_kp_roi)
                r_feat, rot_kp_roi = roi_ref_cache[ang]
                r_up = upsample_feature_map(r_feat, (hu, wu))
                q_desc = sample_feature_map_bilinear(r_up, rot_kp_roi, (384, 384))
                sim_all = (q_desc @ var_flat).reshape(len(ref_kp), hu, wu)
                preds_roi = np.zeros((len(ref_kp), 2), dtype=np.float64)
                confs_roi = np.zeros(len(ref_kp), dtype=np.float64)
                peaks = np.zeros(len(ref_kp), dtype=np.float64)
                for k_idx in range(len(ref_kp)):
                    du = (uc_grid - stage1_roi[k_idx, 0]) / max(rad_u, 1e-6)
                    dv = (vc_grid - stage1_roi[k_idx, 1]) / max(rad_v, 1e-6)
                    smap = np.where((du * du + dv * dv) <= 1.0, sim_all[k_idx], -2.0)
                    f_idx = int(np.argmax(smap))
                    py, px_i = divmod(f_idx, wu)
                    peak = float(smap[py, px_i])
                    peaks[k_idx] = peak
                    y0, y1 = max(0, py - 3), min(hu, py + 4)
                    x0, x1 = max(0, px_i - 3), min(wu, px_i + 4)
                    patch = smap[y0:y1, x0:x1]
                    w_patch = np.exp(np.clip((patch - peak) / 0.05, -40.0, 0.0))
                    w_sum = float(w_patch.sum())
                    if w_sum > 1e-9:
                        cy_f = float((w_patch * np.arange(y0, y1)[:, None]).sum() / w_sum)
                        cx_f = float((w_patch * np.arange(x0, x1)[None, :]).sum() / w_sum)
                    else:
                        cy_f, cx_f = float(py), float(px_i)
                    preds_roi[k_idx, 0] = (cx_f + 0.5) * scale_u - 0.5
                    preds_roi[k_idx, 1] = (cy_f + 0.5) * scale_v - 0.5
                    confs_roi[k_idx] = max(0.0, min(1.0, 0.5 * (peak + 1.0)))
                sc_val = float(peaks.mean())
                if sc_val > best_roi_score:
                    best_roi_score = sc_val
                    best_roi_preds = unmap_points_from_roi(preds_roi, var_xform)
                    best_roi_confs = confs_roi
            roi_ms = (time.perf_counter() - t_roi0) * 1000.0
            prop_roi = {
                "scene_id": sid,
                "method": roi_method,
                "provider": f"{ext.provider}_roi_stage2",
                "model_version": ext.card.version,
                "layer_index": best_layer,
                "keypoints_px": [[round(float(u), 3), round(float(v), 3)] for u, v in best_roi_preds],
                "confidences": [round(float(c), 4) for c in best_roi_confs],
                "wall_ms": round(stage1_wall_ms + roi_ms, 2),
            }
            (out_dir / roi_method / f"{sid}.json").write_text(json.dumps(prop_roi, indent=2) + "\n")

        for method_name, layer_idx in export_specs:
            manifest_methods[method_name] = {
                "provider": ext.provider,
                "layer_index": layer_idx,
                "repo_id": ext.card.repo_id,
                "revision": ext.card.revision,
                "license": ext.card.license,
                "license_url": ext.card.license_url,
                "restrictions": ext.card.restrictions,
                "gated": ext.card.gated,
                "weights_file": ext.card.weights_file,
                "weights_sha256": weights_sha256(ext.card),
                "device": device,
                "dtype": "float32",
                "angles_deg": list(angles),
                "upsample_grid": 72,
                "temperature": 0.05,
                "libraries": lib_vers,
            }
        manifest_methods[roi_method] = {
            **manifest_methods[f"{ext.key}_interm"],
            "provider": f"{ext.provider}_roi_stage2",
            "stage": "two_stage_roi_zoom",
            "local_radius_px": 38.0,
            "roi_pad_frac": 0.34,
        }

    manifest = {
        "schema": "vg-l4-prior-manifest/1",
        "exported_utc": datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
        "methods": manifest_methods,
        "dev_layer_sweep": dev_sweep_rows,
    }
    m_path = out_dir / "manifest.json"
    m_path.write_text(json.dumps(manifest, indent=2) + "\n")
    print(f"wrote L4 priors manifest to {m_path} ({len(manifest_methods)} methods, {len(all_scenes)} scenes)")
    return m_path


def main(argv: list[str] | None = None) -> None:
    p = argparse.ArgumentParser(description="Export frozen L4 dense-correspondence priors (PE-Core & DINOv3)")
    p.add_argument("--dataset", required=True, help="L4 Tier C dataset dir (with scenes.json)")
    p.add_argument("--out", required=True, help="Output priors dir")
    p.add_argument("--device", default=os.environ.get("VG_ML_DEVICE", "cpu"))
    args = p.parse_args(argv)
    export_l4_study(Path(args.dataset), Path(args.out), device=args.device)


if __name__ == "__main__":
    main()
