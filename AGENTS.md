# AGENTS.md — Implementation Agent Brief & Engineering Rules

Guidance for coding agents and contributors working in `vision-guidance`.

## Read First (Context Protocol)

Before planning or editing code, read these documents in order:

1. [`docs/dev/system-design.md`](docs/dev/system-design.md) — crate dependency DAG, numbered architectural invariants, and the ADR index ([`docs/dev/adr/`](docs/dev/adr/)).
2. [`docs/dev/status.md`](docs/dev/status.md) — what is actually implemented, measured metrics (with fidelity tags and seeds), and current limitations.
3. [`docs/dev/sim-memory.md`](docs/dev/sim-memory.md) (backed by [`docs/dev/sim-memory.jsonl`](docs/dev/sim-memory.jsonl)) — untruncated Self-Improvement Memory (`arXiv:2611.18856`) recording accepted interventions, negative results, seed-luck refutations, and confounded setups so subsequent iterations do not repeat them.
4. [`docs/literature/INDEX.md`](docs/literature/INDEX.md) — compact research knowledge base registry mapping modern papers (`LIT-NNN` cards in `docs/literature/papers/`) to project tracks and open problems (with full links in [`docs/REFERENCES.md`](docs/REFERENCES.md)).
5. [`docs/dev/upstream-gaps.md`](docs/dev/upstream-gaps.md) — audited state of `etendue`, `vision-metrology`, `calibration-rs`, and `lab-ui`.
6. [`CONTRIBUTING.md`](CONTRIBUTING.md) — mandatory quality gates, PR workflow, and documentation sync rules.
7. [`docs/ROADMAP.md`](docs/ROADMAP.md) — direction, milestones, tracks with acceptance gates; [`docs/BACKLOG.md`](docs/BACKLOG.md) — queued work (H/C/F IDs, one GitHub issue each, "Next up" order); [`docs/OPEN-PROBLEMS.md`](docs/OPEN-PROBLEMS.md) — open technical (T) and research (Q) questions. [`docs/DESIGN.md`](docs/DESIGN.md) and [`docs/EXPERIMENTS.md`](docs/EXPERIMENTS.md) give the design intent and experiment designs. Evidence tiers (A/B/C/R/L) are defined in [`docs/dev/adr/0008-fidelity-vocabulary.md`](docs/dev/adr/0008-fidelity-vocabulary.md).
8. [`docs/research.md`](docs/research.md) — December 2026 field research landscape, architectural thesis ("precision intelligent visual guidance"), and ranked research priorities.

Trust `docs/dev/status.md` and `docs/dev/system-design.md` over reconstructing state from git history, and keep them updated in every PR. Pick work from the top of "Next up" in `docs/BACKLOG.md` unless told otherwise.

## Working Principles

- Prefer existing Rust libraries (`etendue`, `vision-metrology`, `vision-calibration-core`) and shared `@vitavision/*` `lab-ui` React packages. Use Python for ML research/training/evaluation only when practical; keep the classical runtime pure Rust.
- Inspect actual APIs, dependency versions, coordinate conventions, and licenses before choosing integrations. Do not assume a README capability exists or fits online execution without verifying code.
- Extend the owning upstream library only for reusable missing primitives (with explicit authorization). Never fork kinematics, camera projection, calibration, metrology, or UI packages into this workspace.
- Keep the experiment runner headless and deterministic. Any studio/UI is a pure consumer of the Rust runner, never the source of truth.
- Make failures observable: timestamps, frame IDs, quality, missing data, loss of tracking, saturation, and singularity guards. Never silently substitute ground truth, fabricate geometry, or treat an unobserved surface normal as known.
- Separate simulated time (`sim_time_s`) from wall-clock execution time (`wall_time_ms`). Report both where relevant.
- Do not require hardware for CI. No automatic real-robot motion.
- Document what is actually implemented, measured, and still missing. Keep PRs scoped, demonstrable, testable, and reviewable.

## Mandatory Invariants

1. **No truth leakage**: `TrueCalibration`, true workpiece poses, and true object geometry must never be passed into `vg-perception` or `vg-control`.
2. **Explicit frame & unit conventions**: Internal 3D geometry uses SI metres (`f64`) and `a_se3_b` transforms (`etendue` / `calibration-rs`); `vision-metrology::metric` uses millimetres (`f32` storage). All conversions cross `vg_core::bridge` with unit tests.
3. **Single `nalgebra` and `vision-calibration-core` graph**: `nalgebra = "0.34"` and `etendue_core::calibration` are shared across all workspace crates.
4. **Exposure-time pose association**: Every observation carries `capture_time_s`, `arrival_time_s`, `frame_id`, `assumed_world_se3_camera_at_capture`, `quality`, and `ObservationStatus`.
5. **Determinism**: Seeded `ChaCha8Rng` only (`rand` `default-features = false`, no OS entropy). JSON parsed/serialized with `serde_json`'s `float_roundtrip`.
6. **Docs move with the code**: Every PR must update `docs/dev/status.md` and `CHANGELOG.md` (`[Unreleased]`), plus `docs/dev/system-design.md` / ADRs when contracts or architecture change, `docs/BACKLOG.md` (and the matching issue) when it fixes or finds a defect, `docs/literature/` when evaluating or integrating research papers, and `docs/dev/sim-memory.jsonl` + `docs/dev/sim-memory.md` (re-rendered & validated via `python3 scripts/sim_ledger.py --render && python3 scripts/sim_ledger.py --check`) whenever an experiment or tuning pass produces a reusable win, negative result, revert, or confounded finding.

## Verification Gates

CI (`.github/workflows/ci.yml`) is the authority; a PR that passes these locally passes CI. Run all applicable gates before committing or opening a PR:

```bash
cargo fmt --all -- --check
cargo clippy --workspace --all-targets --locked -- -D warnings
cargo test --workspace --locked
cargo run --release --locked -p vg-cli -- regress --check --wall-factor 8
cargo test --release --locked --workspace -- --ignored --skip stereo_glare_win_rates \
  --skip mesh_render::tests::timing --skip mesh_render::tests::photometric_timing \
  --skip mesh_render::tests::write_example_pngs
```

`regress --check` and the release `--ignored` run are the slow gates (minutes); run them whenever Rust code that changes a result is touched. If a result moves on purpose, re-bless (`regress --bless`) and say why in `status.md`.

Also, when the matching files change (exact commands in [`CONTRIBUTING.md`](CONTRIBUTING.md)):

- `web/`: `cd web && bun run typecheck && bun run test && bun run build`.
- `ml/`, `docs/dev/sim-memory.*`, `scripts/sim_ledger.py`: `uv run --project ml --locked --with pytest --with httpx pytest ml/tests` (this runs `python3 scripts/sim_ledger.py --check`).
- `assets/workpieces`, `scripts/*.py`: `python3 scripts/build_workpiece_models.py --check` and `python3 -m unittest discover -s scripts -p 'test_*.py'`.
- `book/` or `crates/vg-wasm`: `book/build-demos.sh`, `book/check-demo-parity.sh`, `mdbook build book` (see [`book/README.md`](book/README.md)).

## Tools

- [`crates/vg-cli/README.md`](crates/vg-cli/README.md) — headless CLI reference (run, compare, sweep, Monte Carlo, benchmarks, L1 study, replay, log comparison) and `vg-server` options. Use it to reproduce and re-measure numbers in `docs/dev/status.md`.
- [`docs/dev/system-design.md`](docs/dev/system-design.md) — crate purposes and dependency graph.
