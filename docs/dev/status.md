# Implementation Status

Last updated: PR #1 (`feat/workspace-context-and-core`, 2026-12-03).

## Crate & Component Matrix

| Component | Status | Notes |
|---|---|---|
| `vg-core` | Implemented (PR #1) | Frames/units, `CalibrationBridge`, `TrueCalibration`/`AssumedCalibration`, `DeterministicRng`, `ExperimentLog` schema, unit tests. |
| `vg-sim` | Planned (PR #2, PR #3) | Incremental UR5e cell (`etendue`), bounded kinematic actuator, dynamic objects, Mode A & Mode B rasterizer. |
| `vg-control` | Planned (PR #2) | Adaptive DLS Jacobian resolver, PBVS, IBVS, planar contour follower, `Hold`/`Stopped` safety state machine. |
| `vg-perception` | Planned (PR #3) | External LSD & unknown-contour extractor + eye-in-hand `EdgeTracker` pipeline via `vision-metrology`. |
| `vg-eval` & `vg-cli` | Planned (PR #2, PR #3) | Headless deterministic experiment runner, evaluator, sweeps, and CLI for E0, E1, E2, E4. |
| `vg-server` & `web/` | Planned (PR #4) | Axum replay/runner API and `@vitavision/*` React Guidance Studio. |

## Measured Experiment Results

*No closed-loop experiments run yet; `vg-sim`, `vg-control`, and `vg-eval` land in PR #2.*

| Scenario | Fidelity | Seed | Cross-track RMS (mm) | Cross-track Max (mm) | Yaw RMS (deg) | Notes |
|---|---|---|---|---|---|---|
| — | — | — | — | — | — | Pending PR #2 (E0) and PR #3 (E1, E2, E4) |

## Known Limitations

- `vg_core::bridge` intentionally supports `ProjectionParams::Pinhole`, `DistortionParams::None | BrownConrady5`, and `SensorParams::Identity` because `vision-metrology::metric` does not yet model Scheimpflug tilt or equidistant fisheye lenses.
- Only UR5e kinematic files (`robot.urdf`, `robot.json`) are vendored locally in `assets/robots/ur5e/`; visual GLB meshes (9.8 MB) are omitted to keep git history compact, and the Studio renders articulated kinematic link geometry directly from FK poses.
