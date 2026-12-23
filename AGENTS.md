# AGENTS.md — Implementation Agent Brief & Engineering Rules

Guidance for coding agents and contributors working in `vision-guidance`.

## Read First (Context Protocol)

Always read, in this order (about 15 pages):

1. This file: principles, invariants and gates.
2. [`docs/dev/status.md`](docs/dev/status.md): the current state, what the evidence does not show, known limitations.
3. [`docs/ROADMAP.md`](docs/ROADMAP.md): the goal and the milestones, then the current milestone in [`docs/BACKLOG.md`](docs/BACKLOG.md). Defects come first.

Read the rest when the task needs it:

| When you | Read |
|---|---|
| change a crate boundary, a schema or a convention | [`system-design.md`](docs/dev/system-design.md) and the relevant [ADR](docs/dev/adr/) |
| run or re-measure an experiment | the family's file in [`docs/dev/results/`](docs/dev/results/), and search [`sim-memory.md`](docs/dev/sim-memory.md) for earlier attempts at the same idea |
| touch an upstream library or a pin | [`upstream-gaps.md`](docs/dev/upstream-gaps.md), [`ECOSYSTEM.md`](docs/ECOSYSTEM.md) |
| plan new work | [`OPEN-PROBLEMS.md`](docs/OPEN-PROBLEMS.md), and the reporting rules in [`CONTRIBUTING.md`](CONTRIBUTING.md#experiment-reporting-protocol) |
| use a published method | [`literature/INDEX.md`](docs/literature/INDEX.md) |
| open a pull request | [`CONTRIBUTING.md`](CONTRIBUTING.md) |

Evidence tiers (A/B/C/R/L) are defined in [ADR 0008](docs/dev/adr/0008-fidelity-vocabulary.md). Trust these documents over reconstructing state from git history, and check a claim in the code before you build on it.

## Working Principles

- Prefer existing Rust libraries (`etendue`, `vision-metrology`, `vision-calibration-core`) and shared `@vitavision/*` `lab-ui` React packages. Use Python for ML research/training/evaluation only when practical; keep the classical runtime pure Rust.
- Inspect actual APIs, dependency versions, coordinate conventions, and licenses before choosing integrations. Do not assume a README capability exists or fits online execution without verifying code.
- Extend the owning upstream library for reusable missing primitives (see *Sibling repositories*). Never fork kinematics, camera projection, calibration, metrology, or UI packages into this workspace.
- Keep the experiment runner headless and deterministic. Any studio/UI is a pure consumer of the Rust runner, never the source of truth.
- Make failures observable: timestamps, frame IDs, quality, missing data, loss of tracking, saturation, and singularity guards. Never silently substitute ground truth, fabricate geometry, or treat an unobserved surface normal as known.
- Separate simulated time (`sim_time_s`) from wall-clock execution time (`wall_time_ms`). Report both where relevant.
- Do not require hardware for CI. No automatic real-robot motion.
- Document what is actually implemented, measured, and still missing. Keep PRs scoped, demonstrable, testable, and reviewable.

## Team

The principal architect (the main session) owns the roadmap, ADRs, crate boundaries, briefs, merges and releases. The other roles are defined in [`.claude/agents/`](.claude/agents/):

| Role | Owns |
|---|---|
| `guidance-engineer` | `vg-control`, `vg-perception`, `vg-core` |
| `simulation-engineer` | `vg-sim`, `vg-eval`, `vg-studies`, `vg-cli`, `vg-program`, cell files, Rust CI jobs |
| `studio-engineer` | `web/`, `vg-server`, `vg-wasm`, book demos |
| `docs-editor` | `README.md`, `book/`, `docs/`, wording of comments |
| `ecosystem-maintainer` | sibling repositories, version pins, releases |
| `evidence-reviewer` | independent read-only review |

- **Evidence.** Mark each claim *measured* or *hypothesis*. A bug fix starts with a test that fails for the reported reason. A result that moves is re-measured and explained, never only re-blessed.
- **Independent review.** A change to a result, to safety behaviour or to a public API needs an `evidence-reviewer` pass before merge. The author does not review it, and the reviewer gets the diff and the claim, not the author's reasoning.
- **Merging.** Merge only when every job of the run is read back as `success` or deliberately skipped. A pending job, or a watcher that ended, is not a pass.
- **Who edits what.** Implementers do not edit `docs/BACKLOG.md`, `docs/ROADMAP.md` or `CHANGELOG.md` on parallel branches; they report the lines and the architect adds them. They commit locally; the architect pushes and merges.
- **Machine.** At most two Rust builds at a time. Every worktree has its own target folder, because a shared one silently mixes code between worktrees. Set `CARGO_INCREMENTAL=0`, and delete the worktree and its target folder after the merge.

## Writing

Documents, comments and the book state what is true now. History lives in git, `CHANGELOG.md` and closed issues; ADRs and `docs/dev/results/` may say when something was decided or measured. Code comments and the book carry no backlog IDs, milestone names, pull request numbers or dates.

## Sibling repositories

The owner has authorised agents to open and merge pull requests on green CI, and to publish releases, in: `etendue`, `vision-metrology`, `calibration-rs`, `calib-light`, `lab-ui`, `calib-targets-rs`, `chess-corners-rs`, `ringgrid`, `radsym`, `corrmatch-rs`, `viva-genicam` and `visual-anomaly-lab`.

- Work in a new worktree from a fresh `origin/main` and follow that repository's own rules. Never commit files you did not write, and never touch another session's branch, worktree or uncommitted files.
- Never take over a release that is prepared but not tagged.
- Ask the owner before a breaking release of a package at 1.0 or later, and before the first publication of a new package name.
- Release order: `calibration-rs` → `etendue` → `calib-light` → this repository. `vision-metrology`, `viva-genicam` and `lab-ui` are independent and release before their consumers.

## Mandatory Invariants

1. **No truth leakage**: `TrueCalibration`, true workpiece poses, and true object geometry must never be passed into `vg-perception` or `vg-control`.
2. **Explicit frame & unit conventions**: Internal 3D geometry uses SI metres (`f64`) and `a_se3_b` transforms (`etendue` / `calibration-rs`); `vision-metrology::metric` uses millimetres (`f32` storage). All conversions cross `vg_core::bridge` with unit tests.
3. **Single `nalgebra` and `vision-calibration-core` graph**: `nalgebra = "0.34"` and `etendue_core::calibration` are shared across all workspace crates. The lockfile holds one nalgebra (`tests/upstream_pins.rs` checks it). `vision-metrology` works in millimetres and `f32`, so its geometry types cross only at `vg_core::bridge`.
4. **Exposure-time pose association**: Every observation carries `capture_time_s`, `arrival_time_s`, `frame_id`, `assumed_world_se3_camera_at_capture`, `quality`, and `ObservationStatus`.
5. **Determinism**: Seeded `ChaCha8Rng` only (`rand` `default-features = false`, no OS entropy). JSON parsed/serialized with `serde_json`'s `float_roundtrip`.
6. **Docs move with the code**: Every PR must update `CHANGELOG.md` (`[Unreleased]`); measured numbers go to `docs/dev/results/<family>.md`, and `docs/dev/status.md` changes only when the current state or a limitation does (one page, no history). Also update `docs/dev/system-design.md` / ADRs when contracts or architecture change, `docs/BACKLOG.md` when it fixes or finds a defect (delete the finished row and close its issue; a new row gets an issue), `docs/literature/` when evaluating or integrating research papers, and `docs/dev/sim-memory.jsonl` + `docs/dev/sim-memory.md` (re-rendered & validated via `python3 scripts/sim_ledger.py --render && python3 scripts/sim_ledger.py --check`) whenever an experiment or tuning pass produces a reusable win, negative result, revert, or confounded finding.

## Verification Gates

CI (`.github/workflows/ci.yml`) is the authority; a PR that passes these locally passes CI. Run all applicable gates before committing or opening a PR:

```bash
cargo fmt --all -- --check
cargo clippy --workspace --all-targets --locked -- -D warnings
cargo test --workspace --locked
cargo run --release --locked -p vg-cli -- regress --check --wall-factor 8
cargo test --release --locked --workspace -- --ignored \
  --skip every_preset_reproduces_its_golden_log_hash --skip stereo_glare_win_rates \
  --skip mesh_render::tests::timing --skip mesh_render::tests::photometric_timing \
  --skip mesh_render::tests::write_example_pngs
```

`regress --check` (preset gates, tracked metrics and golden log hashes) and the release `--ignored` run are the slow gates (minutes); run them whenever Rust code that changes a result is touched. CI splits them over the jobs `regress` and `whole-study`. If a result moves on purpose, re-bless (`regress --bless`) and say why in the family's results file.

Also, when the matching files change (exact commands in [`CONTRIBUTING.md`](CONTRIBUTING.md)):

- `web/`: `cd web && bun run typecheck && bun run test && bun run build`.
- `ml/`, `docs/dev/sim-memory.*`, `scripts/sim_ledger.py`: `uv run --project ml --locked --with pytest --with httpx pytest ml/tests` (this runs `python3 scripts/sim_ledger.py --check`).
- Any Markdown or Rust comment: `python3 scripts/check_docs.py`.
- `assets/workpieces`, `scripts/*.py`: `python3 scripts/build_workpiece_models.py --check` and `python3 -m unittest discover -s scripts -p 'test_*.py'`.
- `book/` or `crates/vg-wasm`: `book/build-demos.sh`, `book/check-demo-parity.sh`, `mdbook build book` (see [`book/README.md`](book/README.md)).

## Tools

- [`crates/vg-cli/README.md`](crates/vg-cli/README.md) — headless CLI reference (run, compare, sweep, Monte Carlo, benchmarks, L1 study, replay, log comparison) and `vg-server` options. Use it to reproduce and re-measure numbers in `docs/dev/results/`.
- [`docs/dev/system-design.md`](docs/dev/system-design.md) — crate purposes and dependency graph.
