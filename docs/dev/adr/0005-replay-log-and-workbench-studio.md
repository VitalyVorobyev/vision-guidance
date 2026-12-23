# ADR 0005: Replay Log Contract and Workbench Studio Architecture

- **Status**: Accepted
- **Date**: 2026-12-03

## Context

`vision-guidance` needs an interactive visual workbench (Guidance Studio) to inspect 3D UR5e motion, 2D camera frames and `EdgeTracker` overlays, synchronized error/manipulability charts, side-by-side comparisons, and parameter sweeps—without duplicating kinematics, simulation, or perception logic in TypeScript.

## Decision

1. **Rust Headless Runner as Single Source of Truth (`vg-server`)**:
   - `vg-server` exposes an Axum HTTP/JSON API (`/api/health`, `/api/scenarios`, `/api/run`, `/api/compare`, `/api/sweep`, `/api/runs/:run_id/frame/:step_index`) and optionally serves the built SPA (`--static-dir`) or replays an offline `ExperimentLog` (`--log`).
   - Camera frames are rendered on demand per scrubbed step via `vg_sim::render_planar_image` using cached `RayCache`s and encoded to PNG (`base64`), keeping `ExperimentLog` compact while delivering exact pixel-accurate frames + `OverlaySnapshot2D`.
2. **React Studio Consumer (`web/`, `@vitavision/*`)**:
   - Built with React 19, TypeScript, Vite 8, Tailwind v4, Zustand, and shared `@vitavision/*` packages (`ui`, `workbench`, `stage2d`, `overlays`, `charts`, `three`, `three-react`).
   - Uses a zero-scroll tabbed left rail (`Scenario | Perturbations | Control`), synchronized 3D robot cell + 2D camera inspection stage + playback transport bar, and dedicated Compare and Sweep/Inspector tabs.

## Consequences

- Zero simulation or metrology logic exists in frontend code; UI is a pure deterministic replay/control consumer.
- Both live local runs and offline saved `ExperimentLog` files share the same visualization pipeline.

## Amendment (Studio redesign)

- **Frames**: for image-based runners `vg-server` captures the exact eye-in-hand image fed to perception through a passive `vg_eval::EihFrameSink` and serves it (`source: "tracker_input"`, with the frame's own `step_index` / `sim_time_s`). On-demand re-rendering remains only as a labelled fallback (`source: "re_render"`) for analytical scenarios, runners without a sink, and the external camera. Encoded frames are cached per run; the run cache is LRU-bounded.
- **Explanatory text is backend data**: each scenario's `goal`, `success_criteria` (generated from its `AcceptanceGate`), `pipeline` and `fidelity_note` come from `/api/scenarios`; the frontend holds no per-scenario prose.
- **Layout**: the tabbed left rail and the telemetry column are replaced by a single right inspector (`Task | Scenario | Perturb | Control`) and a timeline dock under the 3D and camera views.


## Amendment (live streaming, backlog F33)

- **Streaming keeps the pure-consumer rule.** `POST /api/live` and `GET /api/live/{id}/events` (Server-Sent Events) let the Studio watch a run while `vg-server` computes it: `start` (scene skeleton), `step` (the `StepRecord`, the arm's link poses, and measured real-time statistics), `frame` (the tracker's image, rate-limited, PNG-encoded on its own thread), `done` (summary and the `run_id` of the finished, cached run) and `run_error`. The page only appends what arrives to the same store the replay uses and draws it with the same components; it computes nothing. At `done` it fetches the cached run (`GET /api/runs/{id}`) and from then on it is an ordinary run: frames, replay and comparisons use the existing endpoints.
- **The source of truth is unchanged.** The run is the shared headless loop; the only addition is an optional, passive `vg_eval::StepSink` in the loop kernel that observes finished steps and may cancel the run. It cannot influence RNG draws, perception or control, and with no sink every output is byte-identical (golden hashes, preset pins and the regression baseline are untouched). A live run's cached log equals a normal run's after the wall-clock scrub.
- **Wall time stays out of the simulation** (invariant 7). Pacing only delays when an event is emitted: the sink sleeps until the stream's wall time reaches the end of the step in simulated time. The real-time factor, lag and "perception + control exceeded the camera period" flag are measured on the host, reported next to the step, and never read back by the simulation; the sink's time is excluded from the logged wall times. This is a budget measured on the machine running the server, not hardware-in-the-loop.
- **Limits.** One stream per live run, at most two live runs, cancel by dropped connection or `DELETE`; G1 pose-reach is refused (its scene needs the seeded draw); a stopped live run is not replayable.

## Amendment (robot link meshes, roadmap R1)

- **New response field.** Every `RunResponse` (single runs, `/api/compare`, each run of `/api/pose-reach/compare`) carries `link_frames`: `{ robot_id, dt, frames, samples }`. `frames` is `"world"` followed by `"<robot_id>/<link>"` for every URDF link; `samples[k]` holds `frames.len()` poses of step `k`, each `[tx, ty, tz, qx, qy, qz, qw]` (`world_se3_frame`, metres, scalar-last quaternion) as `f32`. It is the baked scenario that `@vitavision/three`'s `FrameTree` consumes (`dt`, `frames`, one sample per step), with the poses packed to keep the response small; the page unpacks it (`web/src/lib/robotScene.ts`) and adds the logged true TCP, camera and workpiece frames. The poses are `Workcell::link_poses_world` at the logged joint positions plus the scenario's hidden joint bias. `link_keyframes` stays for the primitive fallback.
- **New endpoints.** `GET /api/robot` returns the robot id, the manifest's `visuals` with per-mesh `available` / `bytes`, `meshes_available`, `assets_url`, `setup_command`, and the manifest's `license` and `source` blocks (`Cache-Control: no-store`). `GET /api/robot/assets/{*path}` serves `robot.json` (the manifest compiled into `vg-sim`, i.e. the one the kinematic model is built from), `LICENSE`, and the meshes named by the manifest (`model/gltf-binary`, `ETag`, `Cache-Control: no-cache`, `304` on `If-None-Match`). The request path is matched against that list and never joined into a filesystem path, so nothing else can be reached.
- **Assets are not in the repository.** The meshes are built by `etendue` (`tools/robot-assets/build.py`, pinned upstream commits) and copied by `scripts/fetch-robot-meshes.sh` into the git-ignored `assets/robots/ur5e/meshes/`. The conversion pipeline is not duplicated here. Licence: BSD-3-Clause (`assets/robots/ur5e/LICENSE`; evidence in `robot.json`).
- **Truth boundary.** The link poses are visualisation of the simulated robot and are sent only to the page. Nothing in `vg-perception` or `vg-control` reads them (invariant 1 is unaffected).
- **Degradation.** The page draws the primitive arm when `meshes_available` is false, a mesh fails to load, `link_frames` is absent or malformed, or the view cannot keep 25 frames per second with the meshes; it states the reason and, where it helps, the setup command.

## Amendment (cells in the Studio)

- **A request names a cell by name and content hash** (`cell` in the body; absent means the built-in one). The server takes the name only from the files it has listed and never makes it into a path. It reads and checks a cell once, keeps it under its hash and runs what it checked. A hash that it does not have is refused with 422, so a run never uses other content than the page showed.
- **What belongs to a cell lies under its address**, `/api/cells/{name}/{content_hash}/`: `robot`, `robot/assets/{*path}` and `textures/{table,part}.png`. They replace `/api/robot/assets` and `/api/cell/textures`. `GET /api/robot` still describes the built-in robot, and `meshes_hint` replaces `setup_command`. `GET /api/cells` reads the folder again.
- **Meshes** are sent only after a check: a complete glTF binary file of at most 64 MB without a reference to another file or address, because a page would load what a mesh refers to.
- **Not for all cells**: the sweeps, the Monte Carlo trials and the learned studies refuse a cell. A saved log (`--log`) opens in the cell with the hash that it names; without that cell only the log is shown.
