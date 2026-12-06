"""Region-prior backends behind the single-image `propose(image, prompt)` protocol.

- `numpy` — `GradientContourBackend`, a deterministic NumPy intensity-threshold baseline
  (classical; needs no extra).
- `sam2`, `sam3` — real promptable segmenters (SAM 2.1 Hiera tiny, SAM 3) from
  `vg_ml.learned`, available with the optional `learned` extra. Their weights load on the
  first `propose` call. Without the extra, or without access to a gated repository, the
  call raises `BackendUnavailable`; it never falls back to the NumPy baseline, so a prior
  can never carry the name of a model that did not produce it.
- `dino` — reserved. The DINOv3 method needs a teach image, which this single-image
  protocol cannot carry; it is available through `vg-ml-export-study` only. Requesting it
  here raises `NotImplementedError`.
"""

from __future__ import annotations

import math
import time
from typing import Protocol

import numpy as np

from .protocol import PriorProposal, TaskPrompt


class PriorBackend(Protocol):
    """Interface implemented by any learned or classical prior backend."""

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
    """Dependency-free NumPy intensity-threshold baseline (classical; not a learned model)."""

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
            raise ValueError(
                "No foreground pixels at or above the threshold "
                "(midpoint of the 15th and 95th intensity percentiles)"
            )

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
        )


class PromptedSegmenterBackend:
    """A real promptable segmenter behind the `propose` protocol.

    `sam2` needs `prompt.reference_hint_px` (an operator click). `sam3` uses the click
    when given and otherwise `prompt.label` as a text phrase.
    """

    def __init__(self, name: str, device: str = "cpu") -> None:
        from . import learned

        self.name = name
        self.device = device
        self._click_cls = learned.Sam2Click if name == "sam2" else learned.Sam3Click
        self._text_cls = None if name == "sam2" else learned.Sam3Text
        card = self._click_cls.cards[0]
        self.model_version = card.version
        self.license = card.license
        self._methods: dict[str, object] = {}

    def _method(self, cls):
        if cls.key not in self._methods:
            method = cls(self.device)
            method.ensure_loaded()
            self._methods[cls.key] = method
        return self._methods[cls.key]

    def propose(self, image: np.ndarray, prompt: TaskPrompt) -> PriorProposal:
        if prompt.reference_hint_px is not None:
            method = self._method(self._click_cls)
            result = method.run(image, {"operator_click_px": list(prompt.reference_hint_px)})
        elif self._text_cls is not None:
            method = self._method(self._text_cls)
            result = method.run(image, {"text_prompt": prompt.label})
        else:
            raise ValueError("backend `sam2` needs `reference_hint_px` (a click inside the target)")
        if result.polygon is None:
            raise ValueError(f"{method.provider}: no object found for the prompt")
        return PriorProposal(
            provider=method.provider,
            model_version=method.model_version,
            license=method.license,
            wall_ms=result.wall_ms,
            confidence=float(min(max(result.score, 0.0), 1.0)),
            boundary_px=result.polygon,
            closed=prompt.target_closed,
        )


#: Real learned backends (need the optional `learned` extra to run).
LEARNED_BACKENDS: tuple[str, ...] = ("sam2", "sam3")
#: Names reserved for methods that this single-image protocol cannot serve.
PLANNED_BACKENDS: tuple[str, ...] = ("dino",)

_CACHE: dict[tuple[str, str], PriorBackend] = {}


def get_backend(name: str = "numpy", device: str = "cpu") -> PriorBackend:
    """Resolve a backend by name.

    `numpy` (aliases `default`, `fallback`) is the classical baseline. `sam2` and `sam3`
    return a lazily loaded real model (see `LEARNED_BACKENDS`). Names in
    `PLANNED_BACKENDS` raise `NotImplementedError`; anything else raises `ValueError`.
    """
    if name in ("numpy", "default", "fallback"):
        return GradientContourBackend()
    if name in LEARNED_BACKENDS:
        if (name, device) not in _CACHE:
            _CACHE[(name, device)] = PromptedSegmenterBackend(name, device)
        return _CACHE[(name, device)]
    if name in PLANNED_BACKENDS:
        raise NotImplementedError(
            f"Backend `{name}` is not implemented behind the single-image protocol: the DINOv3 "
            "method needs a teach image. Use `vg-ml-export-study` (see ml/README.md)."
        )
    raise ValueError(f"Unknown backend: {name}")
