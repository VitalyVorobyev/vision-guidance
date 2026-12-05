# Implementation Status

Last updated: roadmap and docs clean-up (`docs/roadmap-honesty-cleanup`, 2026-12-05).

## Evidence Level (read this first)

Every number in this file comes from **simulation at tier A (analytical) or tier B (synthetic image)**. The tiers are defined in [ADR 0008](adr/0008-fidelity-vocabulary.md): **A** analytical, **B** synthetic image, **C** physically rendered (not implemented), **R** replayed real (no real data exists), **L** live hardware (not implemented).

- **No learned model has run.** Rows marked *simulated prior* use a coarse boundary that `vg-eval` projects from ground truth and perturbs (3.6 px bias, 3.0 px jitter, 2.2 px wobble; `provider = "truth_perturbed_sim"`). Rows marked *frozen simulated prior* replay that same boundary from `assets/priors/*.json`. They measure the classical refinement stage, not a model.
- **No real or physically rendered image has been processed.** Rows marked *synthetic replay* push tier B rasterised frames through the PNG replay manifest, which is an ingestion format and not a tier.
- **No embedded device has run.** The row marked *contract self-test* compares a desktop log with a perturbed copy of itself.
- Robot motion is kinematic (limits, optional first-order lag); no dynamics or contact.

Wall-clock figures are those recorded when each result was first added (debug test builds on the development machine); they were not re-measured in this clean-up except where stated. Cross-track and yaw numbers were re-run and are unchanged.

## Crate & Component Matrix

| Component | Status | Notes |
|---|---|---|
| `vg-core` | Implemented (PR #1, PR #5–#9) | Frames/units, `CalibrationBridge` (`to_vm_laser_plane`), `TrueCalibration`/`AssumedCalibration`, `LaserPlaneCalibration`, `LocalSurfaceSeamObservation`, `TaskCovariance2D`, `RecoveryEvent`, `StepRecord::{profile_3d_world_m, estimated_normal_world}`, `DeterministicRng`, `ExperimentLog` schema. |
| `vg-sim` | Implemented (PR #2, PR #3, PR #5, PR #6, PR #9, PR #10) | Incremental UR5e workcell (`etendue`, `new_with_laser`), stateful `ActuatorState`, staged `PipelineLatencyModel`, Markov `BurstDropModel`, tier A variance propagation, tier B `PlanarShape` & `Surface3D` laser rasterizer, `LaserCalibrationMismatch`, directional `GlareSpot::specular_lobe_rad`. |
| `vg-perception` | Implemented (PR #3, PR #6–#10) | `extract_line_lsd`, `extract_unknown_contour`, `track_local_edge` with glare detection, optical-axis focus table projection & `TaskCovariance2D`, `reacquire` 3-tier recovery, `prior` coarse-prior providers + two-pass refinement (classical Otsu, a truth-perturbed simulation, frozen-file replay; no learned model), and `laser3d` (`LaserSeamTracker`). |
| `vg-control` | Implemented (PR #2, PR #3, PR #6, PR #7, PR #9, PR #10) | `DlsVelocityResolver`, `PbvsController`, `IbvsController`, `ContourFollowerController` (`UncertaintyPolicy`, `InnovationGate`, Darboux EKF, `ActiveViewpointOptimizer`), 6-DOF `Surface3dController`, `OpenLoopPathController`, `SafetyMonitor`. |
| `vg-eval` & `vg-cli` | Implemented (PR #2, PR #3, PR #5–#10) | Deterministic runner, E0–E6 scenario families (E6 = prior-guided acquisition; teach-and-repeat is not implemented), `vg-cli {list, run, compare, sweep, replay, e2-suite, e2-hybrid, bench, replay-dataset, diff-embedded}`, `ReplayDatasetManifest` PNG ingestion (tested on tier B frames only), `compare_desktop_vs_device` log comparison (self-tested only; no device log exists) (`ADR 0007`, `ADR 0008`). |
| `vg-server`, `web/`, `ml/` | Implemented (PR #4, PR #6–#10, Studio redesign) | Axum API serving the tracker's actual eye-in-hand frames (`tracker_input`; E0/E1/E2, the E4 open-loop baseline and the external camera are labelled `re_render`), cached frames, LRU run cache, and per-scenario goal/pipeline/gate metadata. `@vitavision/*` Guidance Studio: 3D scene + camera view over a shared-time-axis timeline dock (transport, event markers, cross-track / yaw / observation-age / manipulability charts), one inspector (`Task` goal + guidance loop + simulation notes, `Scenario`, `Perturb`, `Control`), single run control, `Compare` and `Sweep` workspaces, plus optional `uv`-managed Python prior sidecar (`ml/`) whose only backend is a NumPy threshold baseline (asking for `sam2`, `sam3` or `dino` returns "not implemented"). The robot is still drawn from primitives. |

## Measured Experiment Results

### E0 — Tier A, analytical (`dt = 0.01 s`, `25 Hz` camera, `0.15 px` noise)

| Scenario | Tier | Seed | Sim / Wall (debug test) | Cross-track RMS / Max (mm) | Yaw RMS (deg) | Final / Notes |
|---|---|---|---|---|---|---|
| `e0_pbvs_converge` | A | 101 | 2.99 s / ~34 ms | 6.775 / 25.000 | 3.434 | Final 3D err `0.040 mm` |
| `e0_ibvs_converge` | A | 102 | 4.19 s / ~37 ms | 6.443 / 25.000 | 2.986 | Final 3D err `0.483 mm`, saturation `3.1%` |
| `e0_line_follow_disturbance` (Closed-Loop) | A | 103 | 3.59 s / ~22 ms | 1.343 / 5.217 | 0.737 | `20 ms` delay + `6 mm / 2.5 deg` shift; **4.39×** better than open-loop |
| `e0_line_follow_disturbance` (Open-Loop) | A | 103 | 3.59 s / ~24 ms | 5.896 / 9.526 | 2.000 | Uncorrected step shift (`final 9.526 mm`) |
| `e0_calibration_mismatch` | A | 104 | 2.99 s / ~25 ms | 3.281 / 3.325 | 1.494 | Unmodeled `3 mm / 1.5 deg` hand-eye offset |
| `e0_lost_observation_stop` | A | 105 | 2.49 s / ~17 ms | 0.004 / 0.015 | 0.021 | Latches `Stopped` safely (`32.0%` coverage) |

### E1, E2, E4 — Tier B, synthetic image (`edge_sigma = 0.24 mm`, `noise_std = 2.0 DN`)

| Scenario / Case | Tier | Seed | Sim / Wall (debug) | Cross-track / Boundary RMS (mm) | Yaw RMS (deg) | Notes |
|---|---|---|---|---|---|---|
| `e1_external_line_open_loop` | B | 201 | 2.79 s / ~180 ms | 0.044 / max 0.179 | 0.004 | LSD line -> `pixel_to_plane` -> open-loop path |
| `e2_unknown_contour_suite` (`kidney`) | B | 202 | — | 0.028 (vs 0.348 stair) | — | `max 0.101 mm`, large-offset `Fold` detected |
| `e2_unknown_contour_suite` (`bracket_l`) | B | 202 | — | 0.042 (vs 0.372 stair) | — | `max 0.188 mm`, concave L-corner tracked |
| `e2_unknown_contour_suite` (`plate_with_hole`) | B | 202 | — | 0.036 (vs 0.372 stair) | — | `holes_detected = 1` |
| `e2_unknown_contour_suite` (`plate_with_distractor`) | B | 202 | — | 0.039 (vs 0.364 stair) | — | `distractors_ignored = 1` |
| `e4_eye_in_hand_contour_follow` (Closed-Loop) | B | 401 | 4.49 s / ~4.2 s | 0.485 / max 2.745 | 2.938 | Unseen `Kidney`, `20 Hz` `EdgeTracker`, `4.5 mm / 2 deg` step shift; `final 0.272 mm`, **3.02×** lower RMS than open-loop |
| `e4_open_loop_baseline` | B | 401 | 4.49 s / ~260 ms | 1.466 / max 3.334 | 3.368 | Same disturbance without live feedback (`final 3.334 mm`, gate failed) |
| `e4_occlusion_hold_stop` | B | 403 | 2.49 s / ~2.2 s | 0.223 / max 0.248 | 2.190 | Full-frame occlusion triggers `Hold` -> latched `Stopped` |

### PR #5 Perturbation Baselines (`vg-cli bench --release`, `base_seed = 500`, 3 seeds per row)

Three seeds are enough for regression tracking, not for a success-rate claim. "Bench tier" is the perturbation set of the benchmark, unrelated to the evidence tier.

| Bench tier | Scenario | Tier | Mean CT RMS (mm) | Worst Max (mm) | Mean Yaw RMS (deg) | Mean Jerk (rad/s^3) | Coverage | Recoveries |
|---|---|---|---|---:|---:|---:|---:|---:|
| `Nominal` | `e0_line_follow_disturbance` | A | 1.342 | 5.218 | 0.744 | 93.36 | 99.4% | 3 |
| `Nominal` | `e4_eye_in_hand_contour_follow` | B | 0.484 | 2.749 | 2.952 | 463.01 | 99.6% | 3 |
| `Photometric` | `e4_harsh_photometric` | B | 0.490 | 2.863 | 2.696 | 498.04 | 99.6% | 3 |
| `Timing` | `e4_servo_lag_burst_loss` | B | 0.617 | 3.134 | 2.325 | 570.27 | 88.9% | 20 |

### PR #6 Uncertainty Propagation & Glare Ablation (tier B, synthetic image)

| Case / Policy | Calibration Mismatch | Seed | Cross-track RMS / Max (mm) | Jerk RMS (rad/s^3) | Mean NEES | 95% Unc Coverage | Notes |
|---|---|---|---|---:|---:|---:|---|
| `e4_eye_in_hand_contour_follow` | None | 401 | 0.485 / 2.745 | — | 0.018 | 100.0% | Variance is far too conservative (a calibrated estimate has NEES ≈ 1) |
| `e4_eye_in_hand_contour_follow` | `0.25 mm / 0.15 deg` | 401 | — | — | 0.221 | 100.0% | Still conservative (NEES ≈ 0.2, coverage 100 % instead of 95 %) |
| `e4_uncertainty_ablation` (`Nominal`) | None | 406 | 0.267 / 0.566 | 701.5 | — | — | Glare + low contrast without covariance modulation |
| `e4_uncertainty_ablation` (`Heuristic`) | None | 406 | 0.131 / 0.325 | 405.5 | — | — | Holds on raw `support < 0.72` or `rms > 1.8 px` |
| `e4_uncertainty_ablation` (`CovarianceAware`) | None | 406 | 0.252 / 0.521 | 737.5 | — | — | Beats `Nominal` CT RMS & max by a small margin; worse than `Heuristic` on RMS, max and jerk |

### PR #7 E3 Dynamic Tracking & Multirate Recovery (tier B, synthetic image)

| Scenario | Variant / Perturbation | Seed | Cross-track RMS (mm) | Yaw RMS (deg) | Notes |
|---|---|---:|---:|---:|---|
| `e3_dynamic_constant_velocity` | Delayed Baseline (no EKF, 40 ms delay) | 301 | 0.900 | 0.81 | Type-1 velocity lag on moving/rotating Kidney |
| `e3_dynamic_constant_velocity` | **Darboux EKF Delay Comp** (`use_ekf_delay_comp`) | 301 | **0.142** | **0.70** | **6.34× lower CT RMS** than uncompensated delayed feedback |
| `e3_dynamic_sinusoidal` | Sinusoidal (`6.5 mm @ 0.35 Hz`, `35±8 ms` delay) | 302 | 0.360 | 2.80 | Tracks oscillating workpiece within gate |
| `e3_multirate_occlusion_recovery` | `0.5 s` occlusion + `7.5/3.5 mm` jump + `4 Hz` `ShapeMatcher` | 303 | 2.412 | — | `recoveries = 4`, `accepted_tier3 = 2`, mean recovery `0.128 s` |
| `e3_false_proposal_rejection` | 3 adversarial `+28/-22 mm, +25 deg` global proposals | 304 | 0.476 | — | `rejected = 3/3`, **`false_recovery_count = 0`** (the gate now fails if this is ever non-zero) |

### PR #8 E2 Coarse-Prior Refinement Ablation & E6 Prior-Guided Acquisition (tier B, synthetic image)

**No learned model is involved in any row.** "Simulated prior" is ground truth projected into the image and perturbed by `PerturbedMaskPriorProvider`; because it is truth plus bounded noise it always lands near the correct part and cannot fail the way a real segmenter can. The rows show what the classical two-pass `EdgeTracker` refinement recovers from a boundary that is several pixels wrong. Scenario IDs `e6_teach_repeat_rigid` / `e6_teach_repeat_variant` were renamed; there is no teach phase.

| Scenario / Strategy | Tier | Prior source | Seed | CT / Acq RMS (mm) | Max (mm) | Yaw RMS (deg) | Notes |
|---|---|---|---:|---:|---:|---:|---|
| `otsu_textured_clutter` | B | classical Otsu | 203 | 94.542 | — | — | Naive Otsu locks onto a background distractor (acquisition only) |
| `hybrid_textured_clutter` | B | simulated prior | 203 | 0.474 | — | — | Same cluttered frame; simulated prior + two-pass `EdgeTracker` (acquisition only) |
| `e2_hybrid_textured_ablation` (`CoarseMaskOnly`) | B | simulated prior | 203 | 1.414 | 2.917 | — | Unrefined simulated prior, traced open-loop |
| `e2_hybrid_textured_ablation` (`HybridSubpixelFromPrior`) | B | simulated prior | 203 | 0.457 | 0.576 | — | Refined; 3.09× lower CT RMS than the unrefined prior, traced open-loop |
| `e2_hybrid_textured_ablation` (`FrozenJsonPrior`) | B | frozen simulated prior | 203 | 0.457 | 0.576 | — | Replays `assets/priors/e2_textured_prior.json`; identical to the row above by construction (same boundary read from disk) |
| `e6_prior_guided_acquisition_moved` | B | simulated prior | 601 | 0.152 | 0.372 | 3.096 | Plate moved `+18/-12 mm, +14 deg`; `-2.5 mm` offset path followed closed-loop |
| `e6_prior_guided_acquisition_scaled` | B | frozen simulated prior | 602 | 0.212 | 0.371 | 3.515 | Scaled `136×88 mm` plate; prior from `assets/priors/e6_variant_prior.json` |

### PR #9 E5 Calibrated 3D Laser-Stripe Surface & Spatial Seam Following (tier B, synthetic image)

| Scenario | Seed | 3D Pos RMS (mm) | Cross-Track RMS (mm) | Standoff RMS (mm) | Normal Err RMS (deg) | Flips / Notes |
|---|---:|---:|---:|---:|---:|---|
| `e5_tilted_plane_laser` | 501 | **0.038** | 0.010 | 0.037 | **0.01** | `9/-10 deg` tilted V-groove plane, **0 normal flips** |
| `e5_curved_surface_seam` | 502 | **0.255** | 0.020 | 0.254 | **1.61** | `R = 280 mm` cylindrical panel + `8 deg` roll, **0 normal flips** |
| `e5_laser_calib_mismatch` | 503 | 14.799 | 0.010 | 14.799 | — | Observable 3D standoff bias under `1.5 deg / 2.2 mm` laser-sheet mismatch |
| `e5_grazing_ray_guard` | 504 | — | — | — | — | `grazing_rejected = 6250`, cleanly latches `Hold -> Stopped` |

### PR #10 Active Viewpoint, Replay Ingestion Path & Log Comparison Contract

| Scenario / Check | Tier | Kind of evidence | Seed | Cross-Track RMS (mm) | Result | Notes |
|---|---|---|---:|---:|---:|---|
| `e4_active_glare_avoidance` (fixed view) | B | closed-loop simulation | 505 | 0.812 | quality `0.468` | Fixed perpendicular view under directional specular lobes (`360 DN` peak). Renamed from `e5_active_glare_avoidance`: it is a planar E4 run, not a laser run |
| `e4_active_glare_avoidance` (active view) | B | closed-loop simulation | 505 | 0.778 | quality `0.503` | Camera tilt moves the glare lobe off the edge. One seed; margin 0.034 mm |
| Replay of `e4_eye_in_hand_contour_follow` frames (15 PNG) | B | **synthetic replay** (ingestion-path test) | 401 | 0.187 | `15/15` usable | Tier B rasterised frames written and re-read through `ReplayDatasetManifest`. Open-loop for the robot. No tier C or tier R data exists |
| Log comparison (`compare_desktop_vs_device`) | — | **contract self-test** | — | — | accepts small / rejects large differences | Desktop log vs a hand-perturbed copy of itself. Not device parity: no embedded run exists. Compares lateral observation, sigma, **linear** twist and statuses only |

## Known Limitations

Evidence:

- All results are tier A or B simulation. There is no learned-model, real-image, physically rendered, embedded-device or hardware evidence (see "Evidence Level" above).
- The simulated prior is truth-derived. `PerturbedMaskPriorProvider` lives in `vg-perception` and is fed a truth-projected polygon by `vg-eval`; refinement and control see only its degraded output, but the provider would sit more honestly outside `vg-perception`. Its `confidence = 0.91` is a constant, not an estimate.
- Single-seed comparisons: the active-view margin (0.034 mm), the covariance-aware vs nominal margin (0.015 mm) and all E3/E5/E6 rows come from one seed each.
- The propagated covariance is conservative, not calibrated (mean NEES 0.018–0.221, 95 % coverage 100 %). The covariance-aware policy does not beat the heuristic hold policy on `e4_uncertainty_ablation`.
- `compare_desktop_vs_device` does not compare angular twist, joint commands, yaw observations or timing.
- The replay manifest's `fidelity` field is declared by the dataset author and copied into the log unverified.

Scenario and gate defects (open; tracked in [`docs/ROADMAP.md`](../ROADMAP.md), "Engineering hygiene"):

- `e2_unknown_contour_suite` sets `contour_offset_mm = -3` but follows the un-offset contour.
- On the E5 laser scenarios the Studio's `dropout_enabled` and `disturbance_mm` controls are silent no-ops (the laser runner reads neither the occlusion window nor `object_motion`).
- `e4_open_loop_baseline` carries the same 1.0 mm gate as the closed-loop run and therefore always reports a failed gate.
- `RunSummary::prior_provenance` embeds a wall-clock time, so that string differs between otherwise bit-identical runs.
- `Cargo.lock` is git-ignored; only the two upstream Git revisions are pinned.
- CI does not run the Studio unit tests (`bun run test`) or the sidecar tests (`pytest`).

Fixed in the roadmap and docs clean-up:

- `e3_false_proposal_rejection` now fails its gate when `false_recovery_count > 0` (it passes: the count is 0).
- `e2_hybrid_textured_ablation` now advertises the open-loop controller it actually runs.
- Scenario IDs renamed to say what they do; the old IDs are still accepted on input: `e5_active_glare_avoidance` → `e4_active_glare_avoidance`, `e6_teach_repeat_rigid` → `e6_prior_guided_acquisition_moved`, `e6_teach_repeat_variant` → `e6_prior_guided_acquisition_scaled`.

Modelling limits:

- `vg_core::bridge` supports `ProjectionParams::Pinhole`, `DistortionParams::None | BrownConrady5`, and `SensorParams::Identity` (Scheimpflug tilt is rejected explicitly).
- Tier L (live hardware: physical robot, GenICam camera, on-device NPU) is not implemented and stays out of CI by policy.
