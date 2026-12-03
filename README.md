# vision-guidance

Simulation-first research platform for adaptive industrial visual robot guidance.

## Mission

Build a robot guidance system that uses camera observations to generate and continuously correct non-contact inspection motion along known or previously unseen objects. The central demonstrator is a robot-mounted camera following an arbitrary physical edge while maintaining a specified relative position and orientation. Begin with planar geometry; extend to spatial edges and surface normals once depth is observable.

This is an R&D platform for comparing classical computer vision, learned perception and hybrid methods. It is not a general-purpose robotics stack or a bin-picking project.

## Architecture

```text
                  scene / robot / disturbances (true world)
                                     │
                           observation provider
                    (Mode A analytical / Mode B fast images)
                                     │
                    perception / state estimation (assumed cal)
                                     │
                           visual task controller
                         (PBVS / IBVS / contour follower)
                                     │
                     bounded motion / kinematic actuator
                                     │
                           next simulation state
```

The headless Rust runner is the single source of truth. Ground-truth geometry, poses, and true calibration are strictly isolated from perception and control via distinct Rust types (`TrueCalibration` vs `AssumedCalibration`).

## Workspace Crates

| Crate | Purpose |
|---|---|
| `vg-core` | Frame conventions (`a_se3_b`), m ↔ mm `CalibrationBridge`, truth/assumed calibration isolation, deterministic RNG, and experiment log schema. |
| `vg-sim` | Incremental UR5e workcell simulator (backed by `etendue`), bounded kinematic actuator, moving-object disturbances, delayed/lossy observation queue, and Mode B fast SDF image synthesis. |
| `vg-perception` | Image-driven external line/contour extraction and online eye-in-hand `EdgeTracker` composed over `vision-metrology`. |
| `vg-control` | Adaptive DLS Jacobian velocity resolver, PBVS, IBVS, and contour-following controller (with curvature yaw feedforward and `Hold` -> `Stopped` safety). |
| `vg-eval` | Deterministic experiment runner, independent metric evaluator, E2 contour suite, and latency sweeps for E0, E1, E2, E4. |
| `vg-cli` | Headless CLI (`list`, `run`, `compare`, `sweep`, `replay`, `e2-suite`). |
| `vg-server` & `web/` | Axum HTTP/JSON server and `@vitavision/*` React Guidance Studio workbench. |

## Quickstart

### Headless CLI

```bash
cargo run -p vg-cli -- list
cargo run -p vg-cli -- e2-suite
cargo run -p vg-cli -- compare e4_open_loop_baseline e4_eye_in_hand_contour_follow
```

### Interactive Guidance Studio

```bash
# Terminal 1: start the Rust simulation/replay server
cargo run -p vg-server -- --port 8787

# Terminal 2: start the React workbench
cd web && bun install && bun run dev
```

Or build the SPA and host everything from `vg-server`:

```bash
cd web && bun run build && cd ..
cargo run -p vg-server -- --static-dir web/dist
```

## Start Here

- [AGENTS.md](AGENTS.md) — implementation-agent brief, working principles, and engineering rules.
- [CONTRIBUTING.md](CONTRIBUTING.md) — quality gates, PR workflow, ADR rules, and experiment reporting protocol.
- [docs/DESIGN.md](docs/DESIGN.md) — system boundaries, simulation, and data contracts.
- [docs/EXPERIMENTS.md](docs/EXPERIMENTS.md) — staged demonstrators (E0–E7) and evaluation protocol.
- [docs/ROADMAP.md](docs/ROADMAP.md) — implementation sequence and acceptance gates.
- [docs/research.md](docs/research.md) — field research landscape, ranked opportunities, and precision intelligent guidance thesis.
- [docs/ECOSYSTEM.md](docs/ECOSYSTEM.md) — upstream repositories, pinned revisions, and integration audit.
- [docs/dev/system-design.md](docs/dev/system-design.md) — crate architecture, numbered invariants, and ADR index.
- [docs/dev/status.md](docs/dev/status.md) — living implementation status, measured metrics, and limitations.
- [docs/dev/upstream-gaps.md](docs/dev/upstream-gaps.md) — audited upstream gaps and proposed additions.

## Verification Gates

```bash
cargo fmt --all -- --check
cargo clippy --workspace --all-targets -- -D warnings
cargo test --workspace
cd web && bun run typecheck && bun run build
```
