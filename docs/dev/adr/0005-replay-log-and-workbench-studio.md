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


## Amendment (robot link meshes, roadmap R1)

- **New response field.** Every `RunResponse` (single runs, `/api/compare`, each run of `/api/pose-reach/compare`) carries `link_frames`: `{ robot_id, dt, frames, samples }`. `frames` is `"world"` followed by `"<robot_id>/<link>"` for every URDF link; `samples[k]` holds `frames.len()` poses of step `k`, each `[tx, ty, tz, qx, qy, qz, qw]` (`world_se3_frame`, metres, scalar-last quaternion) as `f32`. It is the baked scenario that `@vitavision/three`'s `FrameTree` consumes (`dt`, `frames`, one sample per step), with the poses packed to keep the response small; the page unpacks it (`web/src/lib/robotScene.ts`) and adds the logged true TCP, camera and workpiece frames. The poses are `Workcell::link_poses_world` at the logged joint positions plus the scenario's hidden joint bias. `link_keyframes` stays for the primitive fallback.
- **New endpoints.** `GET /api/robot` returns the robot id, the manifest's `visuals` with per-mesh `available` / `bytes`, `meshes_available`, `assets_url`, `setup_command`, and the manifest's `license` and `source` blocks (`Cache-Control: no-store`). `GET /api/robot/assets/{*path}` serves `robot.json` (the manifest compiled into `vg-sim`, i.e. the one the kinematic model is built from), `LICENSE`, and the meshes named by the manifest (`model/gltf-binary`, `ETag`, `Cache-Control: no-cache`, `304` on `If-None-Match`). The request path is matched against that list and never joined into a filesystem path, so nothing else can be reached.
- **Assets are not in the repository.** The meshes are built by `etendue` (`tools/robot-assets/build.py`, pinned upstream commits) and copied by `scripts/fetch-robot-meshes.sh` into the git-ignored `assets/robots/ur5e/meshes/`. The conversion pipeline is not duplicated here. Licence: BSD-3-Clause (`assets/robots/ur5e/LICENSE`; evidence in `robot.json`).
- **Truth boundary.** The link poses are visualisation of the simulated robot and are sent only to the page. Nothing in `vg-perception` or `vg-control` reads them (invariant 1 is unaffected).
- **Degradation.** The page draws the primitive arm when `meshes_available` is false, a mesh fails to load, `link_frames` is absent or malformed, or the view cannot keep 25 frames per second with the meshes; it states the reason and, where it helps, the setup command.
