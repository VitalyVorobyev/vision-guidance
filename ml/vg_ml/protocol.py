"""Pydantic schemas mirroring Rust `vg_perception::prior::{TaskPrompt, PriorProposal}`."""

from __future__ import annotations

import base64
from typing import Optional

import numpy as np
from pydantic import BaseModel, Field


class TaskPrompt(BaseModel):
    """High-level semantic prompt for target region segmentation."""

    label: str = "primary_workpiece"
    reference_hint_px: Optional[list[float]] = Field(default=None, min_length=2, max_length=2)
    target_closed: bool = True


class ProposeRequest(BaseModel):
    """Grayscale u8 image + prompt payload sent from `HttpPriorClient`, `vg-server`, or notebooks."""

    width: int = Field(gt=0)
    height: int = Field(gt=0)
    image_u8_b64: str
    prompt: TaskPrompt = Field(default_factory=TaskPrompt)
    backend: Optional[str] = None
    device: Optional[str] = None

    def decode_gray_u8(self) -> np.ndarray:
        """Decode base64 row-major grayscale buffer into an `(H, W)` uint8 array."""
        raw = base64.b64decode(self.image_u8_b64)
        expected = self.width * self.height
        if len(raw) != expected:
            raise ValueError(f"Expected {expected} grayscale bytes, got {len(raw)}")
        return np.frombuffer(raw, dtype=np.uint8).reshape((self.height, self.width))


class PriorProposal(BaseModel):
    """Coarse pixel-space boundary proposal matching Rust `vg_perception::prior::PriorProposal`."""

    provider: str
    model_version: str
    license: str
    wall_ms: float
    confidence: float = Field(ge=0.0, le=1.0)
    boundary_px: list[list[float]]
    closed: bool
