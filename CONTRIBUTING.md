# Contributing & Workflow Guide

## PR & Branch Workflow

All work lands on `main` via focused, reviewable pull requests merged one by one (squash merge preferred):

1. Start from an up-to-date `main` branch (`git checkout main && git pull --ff-only`).
2. Create a descriptive branch (`feat/...`, `fix/...`, `docs/...`).
3. Implement scoped changes with regression tests.
4. Update long-term context docs in the same PR:
   - [`docs/dev/status.md`](docs/dev/status.md) with implemented capabilities, measured metrics (with fidelity tag and seed), and known limitations.
   - [`docs/ROADMAP.md`](docs/ROADMAP.md) when an item's status changes. An item is `done` only if its acceptance gate is checked by code in the repository.
   - [`docs/BACKLOG.md`](docs/BACKLOG.md) when a backlog item is fixed or found: mark the row `done` with the PR, add new defects with the next free ID, and close or open the matching GitHub issue (its title starts with the ID). New questions that need an experiment or a design decision go to [`docs/OPEN-PROBLEMS.md`](docs/OPEN-PROBLEMS.md).
   - [`CHANGELOG.md`](CHANGELOG.md) under `[Unreleased]`.
   - [`docs/dev/system-design.md`](docs/dev/system-design.md) and a new ADR under [`docs/dev/adr/`](docs/dev/adr/) whenever crate boundaries, data schemas, or coordinate/control conventions change.
5. Run all quality gates locally and verify they pass cleanly.
6. Open the PR (`gh pr create`) and merge only when CI / local gates pass.

## Quality Gates

Every PR must pass:

```bash
cargo fmt --all -- --check
cargo clippy --workspace --all-targets -- -D warnings
cargo test --workspace
```

When `web/` is present:

```bash
cd web && bun run typecheck && bun run build
```

`cd web && bun run test` runs the web unit tests.

Never commit `.DS_Store`, `target/`, `node_modules/`, or `runs/`.

## README Media

The hero image and clips in `docs/media/` are captured from the Studio's presentation mode (`/?present=1&scenario=…&shape=…&seed=…`). Regenerate them after a visible change to the cell, the renderer or the Studio:

```bash
cargo build --release -p vg-server
cd web && bun run build && bun run media          # add `-- --only e4,g1` or `-- --mp4`
```

The script starts its own server on port 8799, steps the playhead frame by frame (the output does not depend on timing), and encodes animated WebP with `img2webp`. It needs Playwright's Chromium (`bunx playwright install chromium`), ffmpeg, libwebp's `img2webp` and `cwebp`, and the robot meshes (`scripts/fetch-robot-meshes.sh`). Each clip must stay under 3 MiB; MP4 copies for a release go to `target/media/` and are not committed. Captions in the README state scenario, tier and seed.

## Experiment Reporting Protocol

Whenever reporting numerical results in `docs/dev/status.md`, PR descriptions, or commit messages:

- State the **fidelity tier** as defined in [ADR 0008](docs/dev/adr/0008-fidelity-vocabulary.md): **A** `analytical`, **B** `synthetic-image`, **C** `physically-rendered`, **R** `replayed-real`, or **L** `live-physical`. Only A and B exist today. Do not use "Mode A/B/C/D".
- State the **prior source** when a region prior is involved: classical, simulated (`truth_perturbed_sim`), or a named learned model with its weights version and licence. A simulated prior is never reported as a learned-model result.
- Record the **scenario ID**, **seed**, **simulated duration**, and **wall-clock duration**.
- Report failures, saturation, dropped/stale frames, and limitations alongside nominal successes.
- Never extrapolate metrics from one fidelity tier to another without re-running.

## Upstream Coordination Rules

- Do **not** modify sibling upstream checkouts (`../etendue`, `../vision-metrology`, `../calibration-rs`, `../lab-ui`), publish packages, or open upstream issues without explicit authorization.
- Record discovered upstream gaps and proposed minimal additions in [`docs/dev/upstream-gaps.md`](docs/dev/upstream-gaps.md).
