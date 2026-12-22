# vision-guidance

A simulation-first research platform for industrial visual robot guidance. A robot-mounted camera finds a part, an edge or a seam, and steers the robot along it at a set position and orientation, correcting continuously from what it sees.

It is a platform for comparing classical computer vision, learned perception and hybrid methods under controlled, reproducible conditions. It is not a general-purpose robotics stack.

![The Guidance Studio: a UR5e in a lit workcell above a plate with a hole; inset, the overhead camera's synthetic image with the detected edge](docs/media/hero.webp)

*Simulated cell and synthetic (tier B) camera image, not a real camera. The overhead camera finds the plate's edge; the robot follows the path planned from it.*

## See it run

| Wrist camera follows an unknown contour | Reach a pose from the detected part | Plan a path from an overhead image |
|---|---|---|
| ![E4: the wrist camera image tracks the kidney-shaped part's edge while the arm moves](docs/media/e4.webp) | ![G1: the wrist camera sees the L-shaped part rotated; error lines shrink as the camera reaches the goal pose](docs/media/g1.webp) | ![E1: the overhead image of a plate with a hole and the edge found in it, while the view turns around the cell](docs/media/e1.webp) |
| E4 · tier B · seed 401 | G1 · tier B · seed 702 | E1 · tier B · seed 201 |

![G7: the wrist camera detects the dome fixture (rejected hypotheses fade), tracks and follows it on a conveyor, loses it behind an occluder (ambiguous detections in violet) and re-acquires it; the cyan wireframe is the tracker's estimate on the solid true part](docs/media/g7.webp)

*G7 · tier B · seed 771: follow a moving 3D workpiece. The solid part is the true pose, the cyan edges the tracker's estimate.*

![G7 on a cluttered table: the robot surveys from above, the classical search covers the whole image, locks onto the brighter twin of the dome fixture and follows the wrong part; the pink outline marks the true target](docs/media/g7_clutter.webp)

*G7 · tier B · seed 776: which part is the target? A CAD-edge search cannot tell a part from a same-geometry twin with a brighter finish; simulated proposals (a stand-in for a model) pick the right one.*

Each clip is a deterministic run replayed in the Studio's presentation mode. The inset is the image perception processed, at the playhead.

## What exists today

- **Everything measured is simulation**, at evidence tier A (analytical) or tier B (synthetic image), plus a few offline tier C datasets (Blender Cycles renders, replayed in tests). The tiers are defined in [ADR 0008](docs/dev/adr/0008-fidelity-vocabulary.md). No real image, no closed-loop run on physically rendered images, no hardware and no embedded device yet.
- **In simulation:** a deterministic closed-loop UR5e workcell. Pose reach to a detected part with four guidance laws (look-then-move, PBVS, IBVS, hybrid 2.5D) compared by Monte Carlo. Planar contour following with a wrist camera. A delay-compensating estimator, recovery after occlusion, uncertainty propagation, 3D laser-seam following, and following a moving 3D workpiece (simplified models of a real dome fixture and bead snowflake) in 6-DoF with a model-based edge tracker.
- **Learned models** (SAM 3, SAM 2.1, DINOv3, PE-Core) run offline in a Python sidecar on rendered images. None runs inside a control loop. Their output enters a closed-loop run only as one proposal that names a region to search, replayed from a frozen file (the `g7_clutter_learned` preset) or, optionally, requested live once at the start of a Studio run.

## Read the book

**<https://vitalyvorobyev.github.io/vision-guidance/>** explains the mathematics and the code from first principles: frames, kinematics, cameras, visual servoing, perception, timing, uncertainty, robustness, learned perception and embedded deployment. It quotes measured results with their tier, seed and N. Chapters 3 and 5 contain live demos that run the project's Rust code in your browser.

## Run the Guidance Studio

The Studio is a web workbench that runs scenarios on a local Rust server and replays them. It shows the 3D cell, the image the tracker actually processed, and time-aligned telemetry. You need Rust (stable) and [Bun](https://bun.sh).

```bash
cd web && bun install && bun run build && cd ..
cargo run --release -p vg-server -- --static-dir web/dist
# open http://127.0.0.1:8787
```

Choose a scenario with the scenario button in the header: the browser groups them by what they study, lets you search, and previews each one's goal, pass criteria and pipeline before it runs. After you change settings, press **Run simulation**. The header shows the evidence tier of the run. Both cameras are visible: the one that drives perception is large, the other is a corner inset you can swap, fold or move.

Optional: the 3D view draws the UR5e from its real link meshes (about 10 MB, BSD-3-Clause) when they are installed, and from simple shapes otherwise. To install them from an [`etendue`](https://github.com/VitalyVorobyev/etendue) checkout next to this repository, run `scripts/fetch-robot-meshes.sh`.

The server answers only this computer. To open the Studio from another machine, start it with `--host 0.0.0.0 --allow-host <name or address of this computer>`; there is no login, so do this only on a network you trust.

For development, run the server (`cargo run --release -p vg-server`) and the UI (`cd web && bun run dev`, port 5174, which proxies `/api` to the server) side by side.

## How it works

```text
   true world (vg-sim): robot, parts, disturbances
          │  observations: tier A analytical | tier B synthetic image
          ▼
   perception (vg-perception): assumed calibration only, never truth
          ▼
   guidance laws and controllers (vg-control), safety monitor
          ▼
   bounded kinematic actuator ──► next simulation state

   An independent evaluator (vg-eval) compares every stage against the truth.
```

The headless Rust runner is the single source of truth. The Studio and the book only display its results. Perception and control receive only observations and an assumed calibration; the true calibration has its own type, and tests check the boundary.

## Project documents

| Document | Contents |
|---|---|
| [docs/ROADMAP.md](docs/ROADMAP.md) | Direction, milestones and tracks with acceptance gates. |
| [docs/BACKLOG.md](docs/BACKLOG.md) | Queued work, with one GitHub issue per item. |
| [docs/OPEN-PROBLEMS.md](docs/OPEN-PROBLEMS.md) | Open technical problems and research questions. |
| [docs/dev/status.md](docs/dev/status.md) | Current state and limits, with links to the measured results. |
| [docs/DESIGN.md](docs/DESIGN.md) · [docs/EXPERIMENTS.md](docs/EXPERIMENTS.md) · [docs/research.md](docs/research.md) | Design intent, experiment designs, research landscape. |
| [CONTRIBUTING.md](CONTRIBUTING.md) · [AGENTS.md](AGENTS.md) | How to contribute: quality gates, architecture rules, tooling. |

## License

Dual-licensed under [MIT](LICENSE-MIT) or [Apache-2.0](LICENSE-APACHE), at your option.
