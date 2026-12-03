# Implementation Status

Last updated: PR #6 (`feat/uncertainty-aware-control`, 2026-12-03).

## Crate & Component Matrix

| Component | Status | Notes |
|---|---|---|
| `vg-core` | Implemented (PR #1, PR #5, PR #6) | Frames/units, `CalibrationBridge`, `TrueCalibration`/`AssumedCalibration`, `CalibrationUncertainty`, `TaskCovariance2D`, `StepRecord::nees`, `DeterministicRng`, `ExperimentLog` schema + `ObservationTimings` + benchmark summary fields. |
| `vg-sim` | Implemented (PR #2, PR #3, PR #5, PR #6) | Incremental UR5e workcell (`etendue`), stateful `ActuatorState` (servo lag, FIFO command delay, repeatability, hidden joint bias), staged `PipelineLatencyModel`, Markov `BurstDropModel`, Mode A variance propagation, Mode B `PlanarShape` SDF + texture/glare/motion-blur `RayCache` rasterizer. |
| `vg-perception` | Implemented (PR #3, PR #6) | Image-driven external LSD (`extract_line_lsd`), unknown contour extraction (`extract_unknown_contour`), and online eye-in-hand `track_local_edge` with glare saturation detection, finite-difference ray-plane Jacobian `TaskCovariance2D`, and projected `uncertainty_2sigma` Studio ring. |
| `vg-control` | Implemented (PR #2, PR #3, PR #6) | `DlsVelocityResolver`, `PbvsController`, `IbvsController`, `ContourFollowerController` (curvature yaw feedforward, `UncertaintyPolicy` + sequence-deduplicated `InnovationGate` Huber outlier attenuation), `OpenLoopPathController`, `SafetyMonitor` (`Hold` -> `Stopped`). |
| `vg-eval` & `vg-cli` | Implemented (PR #2, PR #3, PR #5, PR #6) | Deterministic runner (`dt = 0.01s`), independent ground-truth evaluator + capture-time NEES / 95%-interval coverage, latency sweeps, E2 contour suite, `bench` harness, and `e4_uncertainty_ablation`. |
| `vg-server` & `web/` | Implemented (PR #4, PR #6) | Axum replay/runner API + `@vitavision/*` React Guidance Studio (3D UR5e cell, 2D camera stage with `2σ` uncertainty ring, telemetry `±2σ` error bands & NEES/95%-coverage readouts, Compare with `e4_uncertainty_ablation` preset, Sweep/Log). |

## Measured Experiment Results

### E0 — Analytical Mode A (`dt = 0.01 s`, `25 Hz` camera, `0.15 px` noise)

| Scenario | Fidelity | Seed | Sim / Wall (debug test) | Cross-track RMS / Max (mm) | Yaw RMS (deg) | Final / Notes |
|---|---|---|---|---|---|---|
| `e0_pbvs_converge` | `Analytical` | 101 | 2.99 s / ~34 ms | 6.775 / 25.000 | 3.434 | Final 3D err `0.040 mm` |
| `e0_ibvs_converge` | `Analytical` | 102 | 4.19 s / ~37 ms | 6.443 / 25.000 | 2.986 | Final 3D err `0.483 mm`, saturation `3.1%` |
| `e0_line_follow_disturbance` (Closed-Loop) | `Analytical` | 103 | 3.59 s / ~22 ms | 1.343 / 5.217 | 0.737 | `20 ms` delay + `6 mm / 2.5 deg` shift; **4.39×** better than open-loop |
| `e0_line_follow_disturbance` (Open-Loop) | `Analytical` | 103 | 3.59 s / ~24 ms | 5.896 / 9.526 | 2.000 | Uncorrected step shift (`final 9.526 mm`) |
| `e0_calibration_mismatch` | `Analytical` | 104 | 2.99 s / ~25 ms | 3.281 / 3.325 | 1.494 | Unmodeled `3 mm / 1.5 deg` hand-eye offset |
| `e0_lost_observation_stop` | `Analytical` | 105 | 2.49 s / ~17 ms | 0.004 / 0.015 | 0.021 | Latches `Stopped` safely (`32.0%` coverage) |

### E1, E2, E4 — Synthetic Image Mode B (`edge_sigma = 0.24 mm`, `noise_std = 2.0 DN`)

| Scenario / Case | Fidelity | Seed | Sim / Wall (debug) | Cross-track / Boundary RMS (mm) | Yaw RMS (deg) | Notes |
|---|---|---|---|---|---|---|
| `e1_external_line_open_loop` | `SyntheticImage` | 201 | 2.79 s / ~180 ms | 0.044 / max 0.179 | 0.004 | LSD line -> `pixel_to_plane` -> open-loop path |
| `e2_unknown_contour_suite` (`kidney`) | `SyntheticImage` | 202 | — | 0.028 (vs 0.348 stair) | — | `max 0.101 mm`, large-offset `Fold` detected |
| `e2_unknown_contour_suite` (`bracket_l`) | `SyntheticImage` | 202 | — | 0.042 (vs 0.372 stair) | — | `max 0.188 mm`, concave L-corner tracked |
| `e2_unknown_contour_suite` (`plate_with_hole`) | `SyntheticImage` | 202 | — | 0.036 (vs 0.372 stair) | — | `holes_detected = 1` |
| `e2_unknown_contour_suite` (`plate_with_distractor`) | `SyntheticImage` | 202 | — | 0.039 (vs 0.364 stair) | — | `distractors_ignored = 1` |
| `e4_eye_in_hand_contour_follow` (Closed-Loop) | `SyntheticImage` | 401 | 4.49 s / ~4.2 s | 0.485 / max 2.745 | 2.938 | Unseen `Kidney`, `20 Hz` `EdgeTracker`, `4.5 mm / 2 deg` step shift; `final 0.272 mm`, **3.02×** lower RMS than open-loop |
| `e4_open_loop_baseline` | `SyntheticImage` | 401 | 4.49 s / ~260 ms | 1.466 / max 3.334 | 3.368 | Same disturbance without live feedback (`final 3.334 mm`, gate failed) |
| `e4_occlusion_hold_stop` | `SyntheticImage` | 403 | 2.49 s / ~2.2 s | 0.223 / max 0.248 | 2.190 | Full-frame occlusion triggers `Hold` -> latched `Stopped` |

### PR #5 Monte Carlo Perturbation Baselines (`vg-cli bench --release`, `base_seed = 500`, 3 seeds)

| Tier | Scenario | Fidelity | Mean CT RMS (mm) | Worst Max (mm) | Mean Yaw RMS (deg) | Mean Jerk (rad/s^3) | Coverage | Recoveries |
|---|---|---|---|---:|---:|---:|---:|---:|
| `Nominal` | `e0_line_follow_disturbance` | `Analytical` | 1.342 | 5.218 | 0.744 | 93.36 | 99.4% | 3 |
| `Nominal` | `e4_eye_in_hand_contour_follow` | `SyntheticImage` | 0.484 | 2.749 | 2.952 | 463.01 | 99.6% | 3 |
| `Photometric` | `e4_harsh_photometric` | `SyntheticImage` | 0.490 | 2.863 | 2.696 | 498.04 | 99.6% | 3 |
| `Timing` | `e4_servo_lag_burst_loss` | `SyntheticImage` | 0.617 | 3.134 | 2.325 | 570.27 | 88.9% | 20 |

### PR #6 Uncertainty Propagation & Glare Ablation (`SyntheticImage`)

| Case / Policy | Calibration Mismatch | Seed | Cross-track RMS / Max (mm) | Jerk RMS (rad/s^3) | Mean NEES | 95% Unc Coverage | Notes |
|---|---|---|---|---:|---:|---:|---|
| `e4_eye_in_hand_contour_follow` | None | 401 | 0.485 / 2.745 | — | 0.018 | 100.0% | Conservative calibrated variance under zero cal error |
| `e4_eye_in_hand_contour_follow` | `0.25 mm / 0.15 deg` | 401 | — | — | 0.221 | 100.0% | Matches 1-sigma `CalibrationUncertainty` |
| `e4_uncertainty_ablation` (`Nominal`) | None | 406 | 0.267 / 0.566 | 701.5 | — | — | Glare + low contrast without covariance modulation |
| `e4_uncertainty_ablation` (`Heuristic`) | None | 406 | 0.131 / 0.325 | 405.5 | — | — | Holds on raw `support < 0.72` or `rms > 1.8 px` |
| `e4_uncertainty_ablation` (`CovarianceAware`) | None | 406 | **0.252 / 0.521** | 737.5 | — | — | Beats `Nominal` CT RMS & max; passes all gates |

## Known Limitations

- `vg_core::bridge` supports `ProjectionParams::Pinhole`, `DistortionParams::None | BrownConrady5`, and `SensorParams::Identity` (Scheimpflug tilt is rejected explicitly).
- E3 (dynamic moving objects benchmark), E5 (3D stereo/laser surface following), E6 (teach & repeat), and E7 (i.MX95 / physical adapters) remain post-central-milestone tracks.
