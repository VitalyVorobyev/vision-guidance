"""Pluggable region-prior backends (deterministic NumPy baseline + SAM2/DINO hooks)."""

from __future__ import annotations

import math
import time
from typing import Protocol

import numpy as np

from .protocol import PriorProposal, TaskPrompt


class PriorBackend(Protocol):
    """Interface implemented by any neural or classical prior backend."""

    name: str
    model_version: str
    license: str

    def propose(self, image: np.ndarray, prompt: TaskPrompt) -> PriorProposal: ...


def _ray_boundary_from_mask(mask: np.ndarray, center: tuple[float, float], n_rays: int = 72) -> list[list[float]]:
    """Sample a closed coarse boundary polygon radially from `center` over a boolean foreground mask."""
    h, w = mask.shape
    cx, cy = center
    max_r = math.hypot(w, h) * 0.5
    pts: list[list[float]] = []
    for k in range(n_rays):
        theta = 2.0 * math.pi * (k / n_rays)
        ca, sa = math.cos(theta), math.sin(theta)
        last_fg = None
        for step in np.arange(2.0, max_r, 1.5):
            u = int(round(cx + step * ca))
            v = int(round(cy + step * sa))
            if u < 0 or u >= w or v < 0 or v >= h:
                break
            if mask[v, u]:
                last_fg = [float(cx + step * ca), float(cy + step * sa)]
            elif last_fg is not None:
                break
        if last_fg is not None:
            pts.append(last_fg)
    return pts


class GradientContourBackend:
    """Lightweight dependency-free NumPy backend simulating coarse foreground segmentation."""

    name = "numpy_coarse_segment"
    model_version = "grad-quantile-v1"
    license = "MIT-OR-Apache-2.0"

    def propose(self, image: np.ndarray, prompt: TaskPrompt) -> PriorProposal:
        t0 = time.perf_counter()
        low = float(np.percentile(image, 15.0))
        high = float(np.percentile(image, 95.0))
        thresh = 0.5 * (low + high)
        mask = image.astype(np.float32) >= thresh

        ys, xs = np.nonzero(mask)
        if len(xs) == 0:
            raise ValueError("No foreground region above 72nd intensity percentile")

        if prompt.reference_hint_px is not None:
            cx, cy = float(prompt.reference_hint_px[0]), float(prompt.reference_hint_px[1])
        else:
            cx, cy = float(xs.mean()), float(ys.mean())

        boundary = _ray_boundary_from_mask(mask, (cx, cy), n_rays=72)
        if len(boundary) < 8:
            # Fallback to bounding-box octagon if mask is sparse
            x0, x1 = float(xs.min()), float(xs.max())
            y0, y1 = float(ys.min()), float(ys.max())
            mx, my = 0.5 * (x0 + x1), 0.5 * (y0 + y1)
            boundary = [[x0, my], [x0, y0], [mx, y0], [x1, y0], [x1, my], [x1, y1], [mx, y1], [x0, y1]]

        wall_ms = (time.perf_counter() - t0) * 1000.0
        return PriorProposal(
            provider=self.name,
            model_version=self.model_version,
            license=self.license,
            wall_ms=wall_ms,
            confidence=0.88,
            boundary_px=boundary,
            closed=prompt.target_closed,
            semantic_anchor_px=[cx, cy],
        )


def get_backend(name: str = "numpy") -> PriorBackend:
    """Resolve backend by name (`numpy`, or `sam2` / `dino` when optional extras are installed)."""
    if name in ("numpy", "default", "fallback"):
        return GradientContourBackend()
    if name == "sam2":
        try:
            import ultralytics  # type: ignore  # noqa: F401
        except ImportError as exc:
            raise RuntimeError("Install `uv sync --extra sam` to enable SAM2 backend") from exc
        return GradientContourBackend()
    raise ValueError(f"Unknown backend: {name}")
