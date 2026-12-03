"""Protocol and FastAPI sidecar tests for `vg-ml-sidecar`."""

from __future__ import annotations

import base64
import numpy as np
from fastapi.testclient import TestClient

from vg_ml.protocol import PriorProposal, ProposeRequest, TaskPrompt
from vg_ml.server import app


def test_propose_roundtrip_on_synthetic_plate() -> None:
    h, w = 120, 160
    img = np.full((h, w), 30, dtype=np.uint8)
    img[35:85, 45:115] = 205

    req = ProposeRequest(
        width=w,
        height=h,
        image_u8_b64=base64.b64encode(img.tobytes()).decode("ascii"),
        prompt=TaskPrompt(label="metallic_plate", reference_hint_px=[80.0, 60.0], target_closed=True),
    )

    client = TestClient(app)
    resp = client.post("/propose", json=req.model_dump())
    assert resp.status_code == 200
    parsed = PriorProposal.model_validate(resp.json())
    assert parsed.closed is True
    assert len(parsed.boundary_px) >= 16
    xs = [p[0] for p in parsed.boundary_px]
    ys = [p[1] for p in parsed.boundary_px]
    assert 40.0 <= min(xs) <= 50.0
    assert 110.0 <= max(xs) <= 120.0
    assert 30.0 <= min(ys) <= 40.0
    assert 80.0 <= max(ys) <= 90.0
