"""FastAPI sidecar server exposing `/health` and `/propose` for `vg-perception`."""

from __future__ import annotations

import os
from fastapi import FastAPI, HTTPException
import uvicorn

from .backends import get_backend
from .learned import BackendUnavailable
from .protocol import PriorProposal, ProposeRequest

app = FastAPI(title="vision-guidance ML Prior Sidecar", version="0.1.0")


@app.get("/health")
def health() -> dict[str, str]:
    backend_name = os.environ.get("VG_ML_BACKEND", "numpy")
    return {"status": "ok", "backend": backend_name}


@app.post("/propose", response_model=PriorProposal)
def propose(req: ProposeRequest) -> PriorProposal:
    backend_name = os.environ.get("VG_ML_BACKEND", "numpy")
    try:
        backend = get_backend(backend_name)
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


def main() -> None:
    host = os.environ.get("VG_ML_HOST", "127.0.0.1")
    port = int(os.environ.get("VG_ML_PORT", "8765"))
    uvicorn.run(app, host=host, port=port)


if __name__ == "__main__":
    main()
