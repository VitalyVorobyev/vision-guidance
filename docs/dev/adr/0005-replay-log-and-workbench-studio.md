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
