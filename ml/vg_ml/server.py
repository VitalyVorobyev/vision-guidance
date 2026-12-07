"""FastAPI sidecar server exposing `/health` and `/propose` for `vg-perception` and `vg-server`."""

from __future__ import annotations

import importlib.util
import os
from typing import Any
from fastapi import FastAPI, HTTPException
from pydantic import BaseModel, ConfigDict, Field
import uvicorn

from .backends import LEARNED_BACKENDS, get_backend
from .learned import BackendUnavailable
from .protocol import PriorProposal, ProposeRequest

app = FastAPI(title="vision-guidance ML Prior Sidecar", version="0.2.0")


def _learned_packages_available() -> bool:
    """Check without importing heavy frameworks so `/health` stays instantaneous."""
    return (
        importlib.util.find_spec("torch") is not None
        and importlib.util.find_spec("transformers") is not None
    )


@app.get("/health")
def health() -> dict[str, object]:
    backend_name = os.environ.get("VG_ML_BACKEND", "numpy")
    device = os.environ.get("VG_ML_DEVICE", "cpu")
    learned_available = _learned_packages_available()
    available_backends = ["numpy"] + (list(LEARNED_BACKENDS) if learned_available else [])
    return {
        "status": "ok",
        "backend": backend_name,
        "device": device,
        "learned_available": learned_available,
        "available_backends": available_backends,
    }


@app.post("/propose", response_model=PriorProposal)
def propose(req: ProposeRequest) -> PriorProposal:
    backend_name = req.backend or os.environ.get("VG_ML_BACKEND", "numpy")
    device = req.device or os.environ.get("VG_ML_DEVICE", "cpu")
    try:
        backend = get_backend(backend_name, device=device)
    except NotImplementedError as exc:
        raise HTTPException(status_code=501, detail=str(exc)) from exc
    except ValueError as exc:
        raise HTTPException(status_code=400, detail=str(exc)) from exc
    try:
        gray = req.decode_gray_u8()
        return backend.propose(gray, req.prompt)
    except BackendUnavailable as exc:
        raise HTTPException(status_code=501, detail=str(exc)) from exc
    except Exception as exc:  # pragma: no cover
        raise HTTPException(status_code=400, detail=str(exc)) from exc


class MapMakerDiagnoseRequest(BaseModel):
    model_config = ConfigDict(extra="allow")

    scenario: str
    text_map: str = ""
    findings: list[dict[str, Any]] = Field(default_factory=list)
    recommended_actions: list[dict[str, Any]] = Field(default_factory=list)


@app.post("/diagnose")
def diagnose(req: MapMakerDiagnoseRequest) -> dict[str, Any]:
    """Synthesize a deterministic supervisory diagnosis from a truth-free MEANDER MapMaker report."""
    sev_rank = {"critical": 2, "warning": 1, "info": 0}
    sorted_findings = sorted(
        req.findings, key=lambda f: sev_rank.get(str(f.get("severity", "info")), 0), reverse=True
    )
    top = sorted_findings[0] if sorted_findings else None
    top_action = req.recommended_actions[0] if req.recommended_actions else None
    if top is None:
        headline = f"{req.scenario}: nominal telemetry"
        explanation = "No observable stress episodes detected in the MapMaker telemetry digest."
    else:
        headline = f"{req.scenario}: {top.get('title', top.get('code', 'finding'))}"
        explanation = str(top.get("evidence", ""))
    return {
        "mode": "deterministic_mapmaker_synthesizer",
        "scenario": req.scenario,
        "headline": headline,
        "explanation": explanation,
        "priority_action": top_action,
        "finding_count": len(req.findings),
    }


def main() -> None:
    host = os.environ.get("VG_ML_HOST", "127.0.0.1")
    port = int(os.environ.get("VG_ML_PORT", "8765"))
    uvicorn.run(app, host=host, port=port)


if __name__ == "__main__":
    main()
