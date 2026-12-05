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

