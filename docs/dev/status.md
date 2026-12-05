# Implementation Status

Last updated: PR #10 (`feat/active-viewpoint-and-replay-contracts`, 2026-12-03).

## Crate & Component Matrix

| Component | Status | Notes |
|---|---|---|
| `vg-core` | Implemented (PR #1, PR #5–#9) | Frames/units, `CalibrationBridge` (`to_vm_laser_plane`), `TrueCalibration`/`AssumedCalibration`, `LaserPlaneCalibration`, `LocalSurfaceSeamObservation`, `TaskCovariance2D`, `RecoveryEvent`, `StepRecord::{profile_3d_world_m, estimated_normal_world}`, `DeterministicRng`, `ExperimentLog` schema. |
| `vg-sim` | Implemented (PR #2, PR #3, PR #5, PR #6, PR #9, PR #10) | Incremental UR5e workcell (`etendue`, `new_with_laser`), stateful `ActuatorState`, staged `PipelineLatencyModel`, Markov `BurstDropModel`, Mode A variance propagation, Mode B `PlanarShape` & `Surface3D` laser rasterizer, `LaserCalibrationMismatch`, directional `GlareSpot::specular_lobe_rad`. |
| `vg-perception` | Implemented (PR #3, PR #6–#10) | `extract_line_lsd`, `extract_unknown_contour`, `track_local_edge` with glare detection, optical-axis focus table projection & `TaskCovariance2D`, `reacquire` 3-tier recovery, `prior` hybrid pipeline, and `laser3d` (`LaserSeamTracker`). |
| `vg-control` | Implemented (PR #2, PR #3, PR #6, PR #7, PR #9, PR #10) | `DlsVelocityResolver`, `PbvsController`, `IbvsController`, `ContourFollowerController` (`UncertaintyPolicy`, `InnovationGate`, Darboux EKF, `ActiveViewpointOptimizer`), 6-DOF `Surface3dController`, `OpenLoopPathController`, `SafetyMonitor`. |
| `vg-eval` & `vg-cli` | Implemented (PR #2, PR #3, PR #5–#10) | Deterministic runner, E0–E6 suites, `vg-cli {e2-hybrid, bench, replay-dataset, diff-embedded}`, Mode C `ReplayDatasetManifest` PNG ingestion, `compare_desktop_vs_device` i.MX95 parity verifier (`ADR 0007`). |
| `vg-server`, `web/`, `ml/` | Implemented (PR #4, PR #6–#10, Studio redesign) | Axum API serving the tracker's actual eye-in-hand frames (`tracker_input`; E0/E1/E2, the E4 open-loop baseline and the external camera are labelled `re_render`), cached frames, LRU run cache, and per-scenario goal/pipeline/gate metadata. `@vitavision/*` Guidance Studio: 3D scene + camera view over a shared-time-axis timeline dock (transport, event markers, cross-track / yaw / observation-age / manipulability charts), one inspector (`Task` goal + guidance loop + simulation notes, `Scenario`, `Perturb`, `Control`), single run control, `Compare` and `Sweep` workspaces, plus optional `uv`-managed Python prior sidecar (`ml/`). The robot is still drawn from primitives. |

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

### PR #7 E3 Dynamic Tracking & Multirate Recovery (`SyntheticImage`)

| Scenario | Variant / Perturbation | Seed | Cross-track RMS (mm) | Yaw RMS (deg) | Notes |
|---|---|---:|---:|---:|---|
| `e3_dynamic_constant_velocity` | Delayed Baseline (no EKF, 40 ms delay) | 301 | 0.900 | 0.81 | Type-1 velocity lag on moving/rotating Kidney |
| `e3_dynamic_constant_velocity` | **Darboux EKF Delay Comp** (`use_ekf_delay_comp`) | 301 | **0.142** | **0.70** | **6.34× lower CT RMS** than uncompensated delayed feedback |
| `e3_dynamic_sinusoidal` | Sinusoidal (`6.5 mm @ 0.35 Hz`, `35±8 ms` delay) | 302 | 0.360 | 2.80 | Tracks oscillating workpiece within gate |
| `e3_multirate_occlusion_recovery` | `0.5 s` occlusion + `7.5/3.5 mm` jump + `4 Hz` `ShapeMatcher` | 303 | 2.412 | — | `recoveries = 4`, `accepted_tier3 = 2`, mean recovery `0.128 s` |
| `e3_false_proposal_rejection` | 3 adversarial `+28/-22 mm, +25 deg` global proposals | 304 | 0.476 | — | `rejected = 3/3`, **`false_recovery_count = 0`** |

### PR #8 E2 Hybrid Semantic-to-Subpixel Ablation & E6 Teach-and-Repeat (`SyntheticImage`)

| Scenario / Strategy | Fidelity | Seed | CT / Acq RMS (mm) | Max (mm) | Yaw RMS (deg) | Notes |
|---|---|---:|---:|---:|---:|---|
| `otsu_textured_clutter` | `SyntheticImage` | 203 | 94.542 | — | — | Naive Otsu locks onto background clutter distractor |
| `hybrid_textured_clutter` | `SyntheticImage` | 203 | **0.474** | — | — | Same cluttered frame via `RegionPriorProvider` + two-pass `EdgeTracker` |
| `e2_hybrid_textured_ablation` (`CoarseMaskOnly`) | `SyntheticImage` | 203 | 1.414 | 2.917 | — | Unrefined noisy mask fails sub-mm accuracy |
| `e2_hybrid_textured_ablation` (`HybridSubpixelFromPrior`) | `SyntheticImage` | 203 | **0.457** | **0.576** | — | **3.09× lower CT RMS** than coarse mask (`mean_shift` snapped to true edge) |
| `e2_hybrid_textured_ablation` (`FrozenJsonPrior`) | `SyntheticImage` | 203 | **0.457** | **0.576** | — | Replays `assets/priors/e2_textured_prior.json` bit-identically without Python |
| `e6_teach_repeat_rigid` | `SyntheticImage` | 601 | **0.152** | **0.372** | 3.096 | Rigid `+18/-12 mm, +14 deg` shift with `-2.5 mm` taught metric offset |
| `e6_teach_repeat_variant` | `SyntheticImage` | 602 | **0.212** | **0.371** | 3.515 | Scaled `136×88 mm` plate variant from `assets/priors/e6_variant_prior.json` |

### PR #9 E5 Calibrated 3D Laser-Stripe Surface & Spatial Seam Following (`SyntheticImage`)

| Scenario | Seed | 3D Pos RMS (mm) | Cross-Track RMS (mm) | Standoff RMS (mm) | Normal Err RMS (deg) | Flips / Notes |
|---|---:|---:|---:|---:|---:|---|
| `e5_tilted_plane_laser` | 501 | **0.038** | 0.010 | 0.037 | **0.01** | `9/-10 deg` tilted V-groove plane, **0 normal flips** |
| `e5_curved_surface_seam` | 502 | **0.255** | 0.020 | 0.254 | **1.61** | `R = 280 mm` cylindrical panel + `8 deg` roll, **0 normal flips** |
| `e5_laser_calib_mismatch` | 503 | 14.799 | 0.010 | 14.799 | — | Observable 3D standoff bias under `1.5 deg / 2.2 mm` laser-sheet mismatch |
| `e5_grazing_ray_guard` | 504 | — | — | — | — | `grazing_rejected = 6250`, cleanly latches `Hold -> Stopped` |

### PR #10 Active Optical Viewpoint, Mode C Replay & Embedded i.MX95 Parity Contract

| Scenario / Contract | Fidelity | Seed | Cross-Track RMS (mm) | Obs Quality / Parity | Notes |
|---|---|---:|---:|---:|---|
| `e5_active_glare_avoidance` (Fixed View `0 deg`) | `SyntheticImage` | 505 | 0.812 | quality `0.468` | Fixed perpendicular view hits full specular reflection lobes (`360 DN`) |
| `e5_active_glare_avoidance` (**Active View** `<= 6.5 deg`) | `SyntheticImage` | 505 | **0.778** | quality **0.503** | Redundant pitch/roll tilts off glare lobe with zero pivot slip (`w × lever` canceled) |
| `e4_eye_in_hand_contour_follow_replay` (15 PNG frames) | `ReplayedReal` | — | **<= 0.80** | `15/15` steps | Mode C manifest + grayscale PNG replay via `vg-cli replay-dataset` |
| Desktop vs i.MX95 Parity Contract (`vg-cli diff-embedded`) | `ReplayedReal` | — | — | `passed = true` | Enforces `<= 0.05 mm` obs/sigma diff, `<= 0.005 m/s` twist diff, `0` status/mode mismatches |

## Known Limitations

- Studio perturbation controls are not honoured by every runner: on the E5 laser scenarios `dropout_enabled` and `disturbance_mm` are silent no-ops (the laser runner reads neither the occlusion window nor `object_motion`).
- Gate gaps found while writing scenario metadata: `e3_false_proposal_rejection` computes `false_recovery_count` but the gate never fails on it; `e2_unknown_contour_suite` sets `contour_offset_mm = -3` but follows the un-offset contour; `e2_hybrid_textured_ablation` advertises a closed-loop default controller but runs open-loop; `e4_open_loop_baseline` carries the same 1.0 mm gate as the closed-loop run.

- `vg_core::bridge` supports `ProjectionParams::Pinhole`, `DistortionParams::None | BrownConrady5`, and `SensorParams::Identity` (Scheimpflug tilt is rejected explicitly).
- Mode D live-hardware adapters (physical robot arm / GenICam / live i.MX95 NPU runner over hardware bus) remain gated out of CI by policy (`ADR 0007` defines the replay & parity boundary prior to lab integration).
