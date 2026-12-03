# `vg-ml-sidecar`

Optional Python (`uv`-managed) semantic region-prior sidecar for **E2 / E6** hybrid experiments in `vision-guidance`.

The core classical Rust workspace (`vg-perception`, `vg-control`, `vg-eval`) never depends on Python or deep-learning runtimes at build or CI time. Instead, semantic providers emit a coarse pixel polygon ([`PriorProposal`](vg_ml/protocol.py)) which `vg-perception::prior::extract_contour_from_prior` refines deterministically via two-pass `vision-metrology::measure::EdgeTracker`.

## Usage

```bash
# Run protocol & FastAPI tests
uv run --project ml --with pytest --with httpx pytest ml/tests

# Start HTTP sidecar on 127.0.0.1:8765 (optional; consumed by `vg-perception` `--features ml-bridge`)
uv run --project ml vg-ml-server

# Export a frozen JSON prior for deterministic Rust replay
uv run --project ml vg-ml-export path/to/frame.png --out assets/priors/custom.json --label workpiece
```
