# vision-guidance

Simulation-first research platform for adaptive industrial visual robot guidance.

## Mission

Build a robot guidance system that uses camera observations to generate and continuously correct non-contact inspection motion along known or previously unseen objects. The central demonstrator is a robot-mounted camera following an arbitrary physical edge while maintaining a specified relative position and orientation. Begin with planar geometry; extend to spatial edges and surface normals once depth is observable.

This is an R&D platform for comparing classical computer vision, learned perception and hybrid methods. It is not a general-purpose robotics stack or a bin-picking project.

## What exists today

Read this before quoting any number from the repository.

- **Everything measured is simulation**, at evidence tier A (analytical) or tier B (synthetic image). The five tiers are defined in [ADR 0008](docs/dev/adr/0008-fidelity-vocabulary.md).
- **Implemented and tested in simulation**: a deterministic closed-loop UR5e workcell, PBVS and IBVS setpoint control, pose reach relative to a part detected in the image with four interchangeable guidance laws (look-then-move, PBVS, IBVS, hybrid 2.5D) and a Monte Carlo comparison, planar contour following with a wrist camera, a delay-compensating estimator, recovery after occlusion, uncertainty propagation, 3D laser-seam following, and the Guidance Studio.
- **Not implemented**: no learned model runs in any closed-loop scenario (the "coarse prior" in the E2/E6 scenarios is ground truth plus noise, labelled `truth_perturbed_sim`; real models — SAM 3, SAM 2.1, DINOv3 — have run only offline on tier B images in the L1 acquisition study, see `docs/research/learned-vision-track.md`); no real image has been processed; no physically based rendering; no embedded-device run; no hardware. Robot motion is kinematic, without dynamics or contact.

[docs/ROADMAP.md](docs/ROADMAP.md) is the plan, [docs/BACKLOG.md](docs/BACKLOG.md) the queued work and [docs/OPEN-PROBLEMS.md](docs/OPEN-PROBLEMS.md) the open technical and research questions; [docs/dev/status.md](docs/dev/status.md) holds the measured numbers and known limitations.

## Architecture

```text
            scene / robot / disturbances (true world, vg-sim)
                                │
                      observation provider
      tier A analytical        │        tier B synthetic image
      (exact features + noise) │  (fast rasteriser: planar parts, laser stripe)
                                │
        tier C physically rendered, tier R replayed real, tier L live
        hardware: NOT implemented (a PNG replay manifest can ingest
        B/C/R images; only tier B frames exist)
                                │
          perception / state estimation (assumed calibration only)
     LSD line · contour extraction · local edge tracking · re-acquisition
     · coarse-prior refinement · laser triangulation · delay-comp. EKF
                                │
                     visual task controller
     PBVS · IBVS · contour follower (+ uncertainty policy, active view)
     · 6-DOF surface/seam follower · open-loop baseline · safety monitor
                                │
              bounded kinematic actuator (limits, optional lag)
                                │
                      next simulation state

   Independent evaluator (vg-eval) reads truth and logs at every stage.
```

The headless Rust runner is the single source of truth. Ground-truth geometry, poses, and true calibration are isolated from perception and control via distinct Rust types (`TrueCalibration` vs `AssumedCalibration`).

## Workspace Crates

| Crate | Purpose |
|---|---|
| `vg-core` | Frame conventions (`a_se3_b`), m ↔ mm `CalibrationBridge` (camera and laser plane), truth/assumed calibration newtypes, `FidelityTier`, observation envelopes, task covariance, deterministic RNG, and the `ExperimentLog` schema. |
| `vg-sim` | Incremental UR5e workcell (backed by `etendue`), kinematic actuator with limits, servo lag, command delay and hidden joint bias, moving-object disturbances, delayed/lossy observation queue with staged latency and burst drops, tier A observers, and the tier B rasterisers (planar SDF shapes with texture, glare and motion blur; 3D surface laser stripe). |
| `vg-perception` | Classical perception composed over `vision-metrology`: LSD line and unknown-contour extraction, local eye-in-hand `EdgeTracker` with covariance, three-tier re-acquisition (`reacquire`), coarse-prior providers and refinement (`prior`; classical Otsu, a truth-perturbed simulation, frozen-file replay — no learned model), laser-stripe seam tracking (`laser3d`). |
| `vg-control` | Damped-least-squares Jacobian velocity resolver, PBVS, IBVS, contour follower with curvature feedforward, uncertainty policy and innovation gate (`uncertainty`), Darboux-frame EKF (`estimator`), active viewpoint (`active_view`), 6-DOF surface/seam controller (`surface3d`), `Hold` → `Stopped` safety monitor. |
| `vg-eval` | Deterministic scenario runners (analytical, image, laser), scenario catalog and metadata, independent metric evaluation and gates, E2 contour suite, coarse-prior ablation, latency sweeps, multi-seed benchmark, PNG replay-dataset ingestion, log comparison contract, passive frame sink. |
| `vg-cli` | Headless CLI; subcommands below. |
| `vg-server` | Axum HTTP/JSON API over `vg-eval` (and `vg-sim` for frame re-rendering): scenarios, run, compare, sweep, pose-reach law comparison and Monte Carlo, per-step frames, robot mesh assets; optionally hosts the built SPA and preloads a saved log. |
| `web/` | Guidance Studio: React + `@vitavision/*` workbench that replays runs computed by `vg-server`. Holds no simulation or perception logic. |
| `ml/` | Optional `uv`-managed Python sidecar for region priors. Runs real models offline (SAM 3, SAM 2.1, DINOv3; optional `learned` extra) and writes frozen prior files that Rust replays (roadmap track 3, ADR 0010); the default install has only a NumPy threshold backend. Not needed to build or test the Rust workspace. |

Dependency graph and invariants: [docs/dev/system-design.md](docs/dev/system-design.md).

## Quickstart

### Headless CLI

```bash
cargo run -p vg-cli -- list
cargo run -p vg-cli -- run e4_eye_in_hand_contour_follow --out run.json
cargo run -p vg-cli -- compare e4_open_loop_baseline e4_eye_in_hand_contour_follow
cargo run --release -p vg-cli -- pose-reach-mc g1_pose_reach_nominal --trials 50
```

Add `--release` for speed: the closed-loop E4 run takes about 5 s in a debug build and about 0.4 s in release.

| Subcommand | What it does |
|---|---|
| `list` | List scenarios with their evidence tier. |
| `run <scenario> [--seed N] [--delay-ms X] [--controller pbvs\|ibvs\|contour_closed_loop\|open_loop_baseline] [--law look_then_move\|pbvs\|ibvs\|hybrid_2_5d] [--estimator] [--out log.json]` | Run one scenario and optionally save its `ExperimentLog`. `--law` and `--estimator` select the guidance law and the target pose filter on the `g1_pose_reach_*` scenarios. |
| `pose-reach-mc <g1 scenario> [--trials 50] [--base-seed 1000] [--laws a,b] [--estimator off\|on\|both] [--out report.json]` | Seeded Monte Carlo comparison of guidance laws on a pose-reach scenario: prints a Markdown table (success rate with counts, error p50/p95, time to converge, loss and saturation figures) and optionally writes every trial as JSON. |
| `compare <baseline> <candidate> [--baseline-controller ...]` | Run two scenarios and print the difference. |
| `sweep <scenario> [--delays-ms 0,20,40,80,120]` | Observation-delay sweep. |
| `replay <log.json>` | Print the summary of a saved `ExperimentLog`. |
| `e2-suite [--seed N]` | Unknown-contour extraction benchmark over four shapes. |
| `e2-hybrid [--seed N] [--write-assets DIR]` | Coarse-prior vs subpixel-refined ablation with a **simulated** prior; `--write-assets` regenerates `assets/priors/*.json`. |
| `bench [--tier all\|nominal\|photometric\|timing] [--seeds N] [--base-seed N] [--out report.json]` | Multi-seed benchmark across perturbation sets. |
| `replay-dataset --manifest manifest.json [--out log.json]` | Replay a PNG dataset (ingestion format for tier B, C or R images; only tier B data exists). |
| `diff-embedded --desktop a.json --device b.json` | Compare two logs against the desktop-vs-device tolerances. No device log exists yet. |

Scenario IDs renamed in the roadmap clean-up still work as input aliases: `e5_active_glare_avoidance` → `e4_active_glare_avoidance`, `e6_teach_repeat_rigid` → `e6_prior_guided_acquisition_moved`, `e6_teach_repeat_variant` → `e6_prior_guided_acquisition_scaled`.

### Guidance Studio

Development mode (two terminals; the Vite dev server on port 5174 proxies `/api` to the Rust server):

```bash
# Terminal 1: Rust simulation server on http://127.0.0.1:8787
cargo run --release -p vg-server -- --port 8787

# Terminal 2: React workbench on http://localhost:5174
cd web && bun install && bun run dev
```

Single process (build the SPA once, then let `vg-server` host it at http://127.0.0.1:8787):

```bash
cd web && bun install && bun run build && cd ..
cargo run --release -p vg-server -- --static-dir web/dist
```

Robot meshes (optional, once): the 3D view draws the UR5e from its real link meshes when they are installed, and from spheres and cylinders otherwise. The meshes (about 10 MB, BSD-3-Clause, from Universal Robots' ROS 2 description) are not committed; copy them from an [`etendue`](https://github.com/VitalyVorobyev/etendue) checkout next to this repository:

```bash
scripts/fetch-robot-meshes.sh            # or: scripts/fetch-robot-meshes.sh /path/to/etendue
```

Options: `--host` (default `127.0.0.1`), `--port` (default `8787`), `--static-dir <dir>`, `--robot-assets-dir <dir>` (default: this checkout's `assets/robots`), `--log <ExperimentLog.json>` to preload a saved run as `replay-0`. Set `VG_SERVER_URL` to point the dev server at a different backend.

In the Studio, pick a scenario in the inspector (this loads its defaults and runs it); after changing settings press **Run simulation** again. The run is computed on the server; the page replays it. The header shows the evidence tier, and the camera view shows the image the tracker actually processed where one exists.

### Python sidecar (optional)

```bash
uv run --project ml --with pytest --with httpx pytest ml/tests
```

See [ml/README.md](ml/README.md).

## Start Here

- [book/](book/src/SUMMARY.md) — **the book**: concepts, mathematics, code and measured results from first principles (preface, chapters 1–12, the experiments catalogue and references are all written; chapter 11 covers the offline learned-prior study). Build it with `mdbook build book` (needs `mdbook` 0.4.52 and `mdbook-katex` 0.9.4; HTML in `book/book/html/`). Chapters 3 and 5 contain live demos that run the Rust code in the browser: build them first with `book/build-demos.sh` (needs `rustup target add wasm32-unknown-unknown` and `wasm-pack` 0.15.1), then `mdbook serve book`, since the demos need HTTP; without that step the book builds and the demo areas say "live demo not built". `book/check-demo-parity.sh` (needs Node) checks the WebAssembly results against the native runner. The book is published at <https://vitalyvorobyev.github.io/vision-guidance/> by the Pages workflow on every push to `main` that touches it.
- [docs/ROADMAP.md](docs/ROADMAP.md) — **the plan**: where we are, direction, milestones, tracks with acceptance gates.
- [docs/BACKLOG.md](docs/BACKLOG.md) — queued work: defects (H), chores (C), capability gaps (F), each with a GitHub issue.
- [docs/OPEN-PROBLEMS.md](docs/OPEN-PROBLEMS.md) — open technical problems (T) and research questions (Q), with evidence so far.
- [docs/dev/status.md](docs/dev/status.md) — what is implemented, measured numbers with evidence tier and seed, known limitations.
- [docs/dev/system-design.md](docs/dev/system-design.md) — crate dependency graph, numbered invariants, and ADR index.
- [docs/dev/adr/0008-fidelity-vocabulary.md](docs/dev/adr/0008-fidelity-vocabulary.md) — the five evidence tiers.
- [docs/DESIGN.md](docs/DESIGN.md) — design intent: system boundaries, simulation, and data contracts.
- [docs/EXPERIMENTS.md](docs/EXPERIMENTS.md) — experiment designs E0–E7 with per-experiment implementation status.
- [docs/research.md](docs/research.md) — field research landscape and ranked opportunities (mapped to research questions in `docs/OPEN-PROBLEMS.md`).
- [docs/ECOSYSTEM.md](docs/ECOSYSTEM.md) — upstream repositories and their roles.
- [docs/dev/upstream-gaps.md](docs/dev/upstream-gaps.md) — audited upstream state and the single gap list.
- [AGENTS.md](AGENTS.md) — implementation-agent brief, working principles, and engineering rules.
- [CONTRIBUTING.md](CONTRIBUTING.md) — quality gates, PR workflow, ADR rules, and experiment reporting protocol.

## Verification Gates

```bash
cargo fmt --all -- --check
cargo clippy --workspace --all-targets -- -D warnings
cargo test --workspace
cd web && bun run typecheck && bun run build && bun run test
uv run --project ml --with pytest --with httpx pytest ml/tests   # optional sidecar
```

CI runs the three `cargo` gates and the Studio typecheck and build. The Studio unit tests and the sidecar tests are run locally only.
