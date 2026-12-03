# Implementation Status

Last updated: PR #2 (`feat/sim-control-e0-closed-loop`, 2026-12-03).

## Crate & Component Matrix

| Component | Status | Notes |
|---|---|---|
| `vg-core` | Implemented (PR #1) | Frames/units, `CalibrationBridge`, `TrueCalibration`/`AssumedCalibration`, `DeterministicRng`, `ExperimentLog` schema. |
| `vg-sim` | Implemented (PR #2) | Incremental UR5e workcell (`etendue`), bounded `KinematicActuator`, `ObjectMotion` disturbances, delayed/lossy `ObservationQueue`, Mode A analytical observers. |
| `vg-control` | Implemented (PR #2) | `DlsVelocityResolver` with adaptive singularity damping & proportional saturation, `PbvsController`, `IbvsController`, `ContourFollowerController`, `OpenLoopPathController`, `SafetyMonitor` (`Hold` -> `Stopped`). |
| `vg-eval` & `vg-cli` | Implemented (PR #2) | Deterministic runner (`dt = 0.01s`), independent ground-truth evaluator, latency sweeps, and CLI (`list`, `run`, `compare`, `sweep`, `replay`). |
| `vg-perception` | Planned (PR #3) | External LSD & unknown-contour extractor + eye-in-hand `EdgeTracker` pipeline via `vision-metrology`. |
| `vg-server` & `web/` | Planned (PR #4) | Axum replay/runner API and `@vitavision/*` React Guidance Studio. |

## Measured Experiment Results (E0 — Analytical Mode A)

All runs below executed deterministically at `dt = 0.01 s` (`25 Hz` camera, `0.15 px` Gaussian pixel noise).

| Scenario | Fidelity | Seed | Sim / Wall | Cross-track RMS / Max (mm) | Yaw RMS (deg) | Final / Notes |
|---|---|---|---|---|---|---|
| `e0_pbvs_converge` | `Analytical` | 101 | 2.99 s / ~34 ms | 6.775 / 25.000 | 3.434 | Final 3D err `0.040 mm` (converged from `[35,-25,40] mm, 12 deg`) |
| `e0_ibvs_converge` | `Analytical` | 102 | 4.19 s / ~37 ms | 6.443 / 25.000 | 2.986 | Final 3D err `0.483 mm`, saturation `3.1%` |
| `e0_line_follow_disturbance` (Closed-Loop) | `Analytical` | 103 | 3.59 s / ~22 ms | 1.343 / 5.217 | 0.737 | `20 ms` delay + `6 mm / 2.5 deg` step shift; final `0.011 mm`; **4.39× better** than open-loop |
| `e0_line_follow_disturbance` (Open-Loop) | `Analytical` | 103 | 3.59 s / ~24 ms | 5.896 / 9.526 | 2.000 | Uncorrected step shift (`final 9.526 mm`, gate failed as expected) |
| `e0_calibration_mismatch` | `Analytical` | 104 | 2.99 s / ~25 ms | 3.281 / 3.325 | 1.494 | Unmodeled `3 mm / 1.5 deg` hand-eye offset manifests directly in TCP bias |
| `e0_lost_observation_stop` | `Analytical` | 105 | 2.49 s / ~17 ms | 0.004 / 0.015 | 0.021 | `32.0%` coverage; latches `Stopped` safely with zero velocity |

Latency sweep on `e0_line_follow_disturbance` (`seed = 103`):
- `0 ms`: `1.252 mm` RMS (`success=true`)
- `20 ms`: `1.343 mm` RMS (`success=true`)
- `40 ms`: `1.428 mm` RMS (`success=true`)
- `80 ms`: `1.583 mm` RMS (`success=true`)
- `120 ms`: `1.720 mm` RMS (`success=false`, exceeds `1.600 mm` gate)

## Known Limitations

- E0 currently exercises Mode A analytical feature projections; raw grayscale image synthesis (Mode B) and `vision-metrology` edge/contour perception (`vg-perception`) land in PR #3 (E1, E2, E4).
- `vg_core::bridge` supports `ProjectionParams::Pinhole`, `DistortionParams::None | BrownConrady5`, and `SensorParams::Identity` (Scheimpflug tilt is rejected explicitly).
- Only UR5e kinematic files (`robot.urdf`, `robot.json`) are vendored locally in `assets/robots/ur5e/`.
