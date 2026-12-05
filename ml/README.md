# `vg-ml-sidecar`

Optional Python (`uv`-managed) sidecar that produces coarse region priors for `vision-guidance`.

## What it is today

**No learned model is integrated.** The only implemented backend is `numpy`: a dependency-free intensity-threshold baseline (`GradientContourBackend`) that thresholds the image, casts rays from a centre point and returns a coarse polygon. It exists to exercise the protocol and the HTTP bridge.

Requesting a planned learned backend (`sam2`, `sam3`, `dino`) raises `NotImplementedError` (HTTP 501 from the server). It never falls back to the NumPy baseline, so an exported prior cannot carry the name of a model that did not produce it. The `sam` and `dino` extras in `pyproject.toml` only declare dependencies; no code uses them yet.

The frozen priors bundled under `assets/priors/` were **not** produced by this sidecar or by any model. They are a truth-perturbed simulation written by the Rust evaluation harness (`cargo run -p vg-cli -- e2-hybrid --write-assets assets/priors`, `provider = "truth_perturbed_sim"`).

## How it fits

The Rust workspace never depends on Python at build or CI time. A provider emits a coarse pixel polygon ([`PriorProposal`](vg_ml/protocol.py)) with provenance fields (`provider`, `model_version`, `license`); `vg-perception::prior::extract_contour_from_prior` refines it with two-pass `vision-metrology::measure::EdgeTracker`. Two ways to deliver a proposal:

- **Frozen file** (intended path for learned models): export a JSON prior offline and replay it deterministically with `ExternalPriorMode::FrozenJsonPrior`.
- **HTTP** (`vg-perception --features ml-bridge`, `HttpPriorClient`): `POST /propose` on a running sidecar. Not used by any scenario or test in the Rust workspace.

The planned learned-perception work is track 3 of [`docs/ROADMAP.md`](../docs/ROADMAP.md): real models run here, offline, and write frozen prior files whose provenance names the real model, weights and licence.

## Usage

Run from the repository root.

```bash
# Protocol, backend-resolution and FastAPI tests
uv run --project ml --with pytest --with httpx pytest ml/tests

# Start the HTTP sidecar on 127.0.0.1:8765 (VG_ML_HOST / VG_ML_PORT / VG_ML_BACKEND=numpy)
uv run --project ml vg-ml-server

# Export a frozen JSON prior from an image with the NumPy baseline
uv run --project ml vg-ml-export path/to/frame.png --out assets/priors/custom.json --label workpiece
```

`vg-ml-export --backend <name>` and `VG_ML_BACKEND=<name>` accept `numpy` (aliases `default`, `fallback`). Any other name fails: planned backends with "not implemented", unknown names with "Unknown backend".
