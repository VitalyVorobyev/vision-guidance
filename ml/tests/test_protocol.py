"""Protocol and FastAPI sidecar tests for `vg-ml-sidecar`."""

from __future__ import annotations

import base64
import numpy as np
import pytest
from fastapi.testclient import TestClient

from vg_ml.backends import LEARNED_BACKENDS, PLANNED_BACKENDS, get_backend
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


def test_numpy_backend_names_no_learned_model() -> None:
    backend = get_backend("numpy")
    assert backend.name == "numpy_coarse_segment"
    # Provenance must name the algorithm that ran, never a learned model.
    for field in (backend.name, backend.model_version):
        assert "sam" not in field.lower()
        assert "dino" not in field.lower()


@pytest.mark.parametrize("name", PLANNED_BACKENDS)
def test_reserved_backends_fail_loudly_instead_of_falling_back(name: str) -> None:
    with pytest.raises(NotImplementedError, match="not implemented"):
        get_backend(name)


def test_unknown_backend_is_rejected() -> None:
    with pytest.raises(ValueError, match="Unknown backend"):
        get_backend("does_not_exist")


@pytest.mark.parametrize("name", LEARNED_BACKENDS)
def test_learned_backends_resolve_without_loading_weights_and_name_the_real_model(name: str) -> None:
    backend = get_backend(name)
    # Resolution is lazy: nothing is downloaded or loaded until `propose` is called.
    repo, _, revision = backend.model_version.partition("@")
    assert repo.startswith("facebook/sam")
    assert len(revision) == 40 and all(c in "0123456789abcdef" for c in revision)
    assert backend.license in {"apache-2.0", "SAM License"}


def test_server_reports_unimplemented_backend_as_501(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setenv("VG_ML_BACKEND", "dino")
    img = np.full((8, 8), 30, dtype=np.uint8)
    req = ProposeRequest(width=8, height=8, image_u8_b64=base64.b64encode(img.tobytes()).decode("ascii"))
    resp = TestClient(app).post("/propose", json=req.model_dump())
    assert resp.status_code == 501
    assert "not implemented" in resp.json()["detail"]


def test_health_reports_available_backends() -> None:
    resp = TestClient(app).get("/health")
    assert resp.status_code == 200
    body = resp.json()
    assert body["status"] == "ok"
    assert isinstance(body["learned_available"], bool)
    assert "numpy" in body["available_backends"]


def test_propose_honors_explicit_backend_and_device_override(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setenv("VG_ML_BACKEND", "dino")
    h, w = 64, 64
    img = np.full((h, w), 25, dtype=np.uint8)
    img[16:48, 16:48] = 210
    req = ProposeRequest(
        width=w,
        height=h,
        image_u8_b64=base64.b64encode(img.tobytes()).decode("ascii"),
        prompt=TaskPrompt(label="square", reference_hint_px=[32.0, 32.0], target_closed=True),
        backend="numpy",
        device="cpu",
    )
    resp = TestClient(app).post("/propose", json=req.model_dump())
    assert resp.status_code == 200
    parsed = PriorProposal.model_validate(resp.json())
    assert parsed.provider == "numpy_coarse_segment"


def test_mapmaker_diagnose_endpoint_synthesizes_top_finding() -> None:
    payload = {
        "schema": "vg-mapmaker/1",
        "scenario": "e4_active_glare_avoidance",
        "text_map": "MEANDER-MAPMAKER v1 scenario=e4_active_glare_avoidance",
        "findings": [
            {
                "code": "glare_or_low_quality",
                "severity": "warning",
                "title": "Degraded Edge Support / Specular Glare",
                "evidence": "min_quality=0.210, max_sigma_lat=2.40 mm.",
            }
        ],
        "recommended_actions": [
            {
                "id": "switch_wrist_stereo_or_cross_pol",
                "label": "Switch to Wrist Stereo / Cross-Polarized Lighting",
                "rationale": "Suppresses specular bloom.",
                "config_patch": {"stereo_rig": "wrist_stereo"},
            }
        ],
    }
    resp = TestClient(app).post("/diagnose", json=payload)
    assert resp.status_code == 200
    body = resp.json()
    assert body["mode"] == "deterministic_mapmaker_synthesizer"
    assert body["finding_count"] == 1
    assert "Degraded Edge Support" in body["headline"]
    assert body["priority_action"]["id"] == "switch_wrist_stereo_or_cross_pol"
