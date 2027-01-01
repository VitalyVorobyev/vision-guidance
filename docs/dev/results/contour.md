# Set-point and planar contour guidance (E0–E4, E6)

Measured results, moved unchanged from `docs/dev/status.md` on 2026-12-22. Tiers are defined in [ADR 0008](../adr/0008-fidelity-vocabulary.md); the current state and the known limitations are in [`status.md`](../status.md).

## E0 — Tier A, analytical (`dt = 0.01 s`, `25 Hz` camera, `0.15 px` noise)

| Scenario | Tier | Seed | Sim / Wall (debug test) | Cross-track RMS / Max (mm) | Yaw RMS (deg) | Final / Notes |
|---|---|---|---|---|---|---|
| `e0_pbvs_converge` | A | 101 | 2.99 s / ~34 ms | 6.775 / 25.000 | 3.434 | Final 3D err `0.040 mm` |
| `e0_ibvs_converge` | A | 102 | 4.19 s / ~37 ms | 6.443 / 25.000 | 2.986 | Final 3D err `0.483 mm`, saturation `3.1%` |
| `e0_line_follow_disturbance` (Closed-Loop) | A | 103 | 3.59 s / ~22 ms | 1.343 / 5.217 | 0.737 | `20 ms` delay + `6 mm / 2.5 deg` shift; **4.39×** better than open-loop |
| `e0_line_follow_disturbance` (Open-Loop) | A | 103 | 3.59 s / ~24 ms | 5.896 / 9.526 | 2.000 | Uncorrected step shift (`final 9.526 mm`) |
| `e0_calibration_mismatch` | A | 104 | 2.99 s / ~25 ms | 3.281 / 3.325 | 1.494 | Unmodeled `3 mm / 1.5 deg` hand-eye offset |
| `e0_lost_observation_stop` | A | 105 | 2.49 s / ~17 ms | 0.004 / 0.015 | 0.021 | Latches `Stopped` safely (`32.0%` coverage) |

**Hash renewed on 2027-01-01: `e0_ibvs_converge`.** The goal pixels came from the true camera. They now come from the assumed calibration, as in every other pose-reach run, because a real program knows no other. The preset has no calibration error, so both are the same up to rounding: no pose of the run moves by more than 1.2e-12 mm, and every number in the table stays.

## E1, E2, E4 — Tier B, synthetic image (lit cell, ADR 0012; `edge_sigma = 0.24 mm`, `noise_std = 2.0 DN`)

| Scenario / Case | Tier | Seed | Sim / Wall (release) | Cross-track / Boundary RMS (mm) | Yaw RMS (deg) | Notes |
|---|---|---|---|---|---|---|
| `e1_external_line_open_loop` | B | 201 | 3.79 s / 91 ms | 0.052 / max 0.148 | 0.004 | LSD-like line -> `pixel_to_plane` -> open-loop path to its end |
| `vg-cli e2-suite` (`kidney`) | B | 202 | — | 0.047 (vs 0.349 stair) | — | `max 0.135 mm`, large-offset defect detected (`offset_defect=true`) |
| `vg-cli e2-suite` (`bracket_l`) | B | 202 | — | 0.053 (vs 0.371 stair) | — | `max 0.205 mm`, concave L-corner tracked, `offset_defect=true` |
| `vg-cli e2-suite` (`plate_with_hole`) | B | 202 | — | 0.053 (vs 0.374 stair) | — | `max 0.169 mm`, `holes_detected = 1`, `offset_defect=true` |
| `vg-cli e2-suite` (`plate_with_distractor`) | B | 202 | — | 0.056 (vs 0.366 stair) | — | `max 0.150 mm`, `distractors_ignored = 1`, inward `-40 mm` large-offset defect detected (`offset_defect=true`, required in `H8`) |
| `e2_unknown_contour_suite` (`vg-cli run`, offset-path follow on `kidney`) | B | 202 | 0.99 s / 74 ms | 0.391 / max 0.482 | 2.177 | **Passes** (`H1`, `H8`): `-3.0 mm` lateral offset path tracked cleanly (`success=true`) |
| `e4_eye_in_hand_contour_follow` (Closed-Loop) | B | 401 | 4.49 s / 0.99 s | 0.476 / max 2.747 | 3.043 | Unseen `Kidney`, `20 Hz` `EdgeTracker`, `4.5 mm / 2 deg` step shift; `final 0.236 mm`, **3.05×** lower RMS than open-loop (`vg-cli compare`) |
| `e4_open_loop_baseline` | B | 401 | 4.49 s / 75 ms | 1.449 / max 3.292 | 3.364 | Same disturbance without live feedback (`final 3.292 mm`). Uncompensated reference baseline (`H3`: `max_cross_track_rms_mm = None`, `success=true`) |
| `e4_servo_lag_burst_loss` | B | 405 | — | 0.603 / max 3.020 | 2.51 | Actuator lag, staged latency and burst loss: usable observations 86.0 %, mean observation age 53.7 ms (`vg-cli run`, one run). The 0.603 mm and 86.0 % are also in `baseline.json`; the maximum and the age were recorded in commit `c52358d` |
| `e4_occlusion_hold_stop` | B | 403 | 2.49 s / 0.41 s | 0.214 / max 0.240 | 2.277 | Full-frame occlusion triggers `Hold` (0.82 s) -> latched `Stopped` (1.32 s) |

Under the flat model (before ADR 0012) the same rows were: E1 0.044 / 0.179 mm; E2 refined boundary 0.028 / 0.042 / 0.036 / 0.039 mm; E2 run 0.543 mm, yaw 6.065°; E4 0.485 / 2.745 mm, yaw 2.938°, 3.02× better than open loop (1.466 mm). The lit images move the refined E2 boundaries by 0.01–0.02 mm (still about 1/15 of a pixel) and the E4 yaw RMS from just under to just over 3.0°.

**E4 yaw gate re-baselined (3.0° → 3.5°).** The old 3.0° gate sat on the measured value: over ten seeds (`cargo test --release -p vg-studies --test seed_studies -- --ignored --nocapture`, about 3 minutes) the E4 yaw RMS averaged 2.96° (maximum 2.98°) under the flat model and 3.05° (maximum 3.06°) under the lit one, so the single-seed pass by 0.06° was not a margin. All E4-family scenarios that inherited 3.0° now carry 3.5° ([ADR 0012](../adr/0012-lit-cell-sensor-model.md)).

**E4 under added delay** (`vg-cli sweep e4_eye_in_hand_contour_follow --delays-ms 0,40,80,120,160,200,240,280`; tier B, seed 401, one run per delay, no estimator; `0.93–1.00 s` wall per run, release). The scenario's own delay is 15 ms, at which it passes with a yaw RMS of 3.043° against the 3.5° gate.

| Delay (ms) | 0 | 40 | 80 | 120 | 160 | 200 | 240 | 280 |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| Cross-track RMS (mm) | 0.428 | 0.539 | 0.630 | 0.717 | 0.792 | 0.881 | 2.917 | 2.914 |
| Yaw RMS (deg) | 2.345 | 3.439 | 4.045 | 4.641 | 5.187 | 5.844 | 0.292 | 0.372 |
| `success` | true | true | false | false | false | false | false | false |

From 80 ms on the run fails its **yaw** gate (3.5°; at 40 ms it passes by 0.06°) while cross-track stays inside 1.0 mm up to 200 ms. At 240 ms (`H15` staleness hysteresis enabled) once the observation age reaches `max_stale_s = 0.25 s`, `SafetyMonitor` holds without Track/Hold chatter (previously `yaw = 15.681°`) and latches `Stopped` identically to 280 ms (the small yaw value belongs to a stopped robot). Under the flat model (before `H15`) the yaw RMS was 2.317° at 0 ms and 3.346° at 40 ms.

**Stop of E4 at the staleness limit** (2026-12-26; `vg-cli run e4_eye_in_hand_contour_follow --delay-ms D`; tier B, seed 401, N = 1 per delay, no estimator). The time on hold adds up since then, with the wait for the first image, and motion on a current image takes it away ([ADR 0003](../adr/0003-visual-control-and-safety-policy.md)). No run passes its gate, before or after.

| Delay (ms) | 220 | 230 | 240 | 320 |
|---|---:|---:|---:|---:|
| Stop before the change (s) | none in 4.5 s | none in 4.5 s | 0.76 | 0.50 |
| Stop now (s) | 1.70 | 0.92 | 0.54 | 0.50 |

The table of errors above does not change: measured again at 200, 240 and 280 ms.

## PR #5 Perturbation Baselines (`vg-cli bench --tier all --seeds 3 --base-seed 500`, release build, 3 seeds per row)

Three seeds are enough for regression tracking, not for a success-rate claim. "Bench tier" is the perturbation set of the benchmark, unrelated to the evidence tier.

| Bench tier | Scenario | Tier | Mean CT RMS (mm) | Worst Max (mm) | Mean Yaw RMS (deg) | Mean Jerk (rad/s^3) | Coverage | Recoveries |
|---|---|---|---|---:|---:|---:|---:|---:|
| `Nominal` | `e0_line_follow_disturbance` | A | 1.342 | 5.218 | 0.744 | 93.36 | 99.4% | 3 |
| `Nominal` | `e4_eye_in_hand_contour_follow` | B | 0.476 | 2.751 | 3.053 | 466.83 | 99.6% | 3 |
| `Photometric` | `e4_harsh_photometric` | B | 0.472 | 2.838 | 2.951 | 484.88 | 99.6% | 3 |
| `Timing` | `e4_servo_lag_burst_loss` | B | 0.616 | 3.148 | 2.354 | 583.11 | 88.9% | 17 |

All rows pass 3/3 (the bench applies each scenario's own gate). `recoveries` now counts mid-run recovery transitions after initial acquisition (`H17`: `0` on undisturbed runs, `17` on `Timing` bursts). Bench wall time per three-seed row (release): 6.5 ms (tier A), 2.9 s, 9.4 s, 3.0 s. Under the flat model the three tier B rows were 0.484 / 0.490 / 0.617 mm mean cross-track RMS.

## PR #6 Uncertainty Propagation & Glare Ablation (tier B, synthetic image)

NEES (`0.5 * e^T P^-1 e` using full 2×2 task covariance `[var_lat_mm2, cov_lat_yaw; cov_lat_yaw, var_yaw_deg2]`, `H12`) and 95% coverage are now counted **once per distinct camera frame (`seq`)** (`H22`). Glare-station rejection (`reject_glare_stations = true`) is decoupled from policy selection (`H13`), and path progress (`final_progress_frac`) + `hold_fraction` are reported next to RMS:

*Measured with the earlier scoring: "Progress" is the tracker's position on the path, not the [travel of the tool](#progress-is-the-true-travel-2026-12-22-tier-b).*

| Case / Policy | Calibration Mismatch | Seed | CT RMS / Max (mm) | Progress / Hold | Mean 2×2 NEES | Lat / Yaw Cov95 | Notes |
|---|---|---:|---:|---:|---:|---:|---|
| `e4_eye_in_hand_contour_follow` | None | 401 | 0.476 / 2.747 | 0.285 / 0.004 | 0.031 | 100.0% / 100.0% | `90` frames; conservative on clean scene |
| `e4_eye_in_hand_contour_follow` | `0.25 mm / 0.15 deg` | 401 | — | — | 0.181 | 100.0% (joint 100.0%) | Still conservative (`contour_covariance` test, formerly `uncertainty_control`) |
| `e4_uncertainty_ablation` (`Nominal`) — *scenario removed 2026-12-08* | None | 406 | 0.188 / 0.434 | 0.287 / 0.004 | — | — | Last measurement, kept as history. Glare-station rejection enabled identically (`H13`) |
| `e4_uncertainty_ablation` (`Heuristic`) — *removed* | None | 406 | 0.134 / 0.230 | **0.085 / 0.711** | — | — | Holds 71.1% of steps; < 1/3 path throughput |
| `e4_uncertainty_ablation` (`CovarianceAware`) — *removed* | None | 406 | 0.192 / 0.441 | 0.278 / 0.004 | 0.089 | 100.0% / 100.0% | `90` frames; **+0.004 mm slower/worse** than `Nominal` on seed 406 |
| `e4_harsh_photometric` | None | 404 | 0.474 / 2.823 | 0.285 / 0.004 | 0.078 | 100.0% / 100.0% | `90` frames; conservative |
| `e4_active_glare_avoidance` (active view + `CovarianceAware`, post-T1 glare fix) — *scenario removed 2026-12-08* | None | 505 | 0.692 / 1.182 | 0.154 / 0.005 | 0.881 | 86.8% / 98.7% | Last measurement, kept as history. `76` frames; glare systematic bias variance (`T1`) raised coverage from `1.797` / `67.1%` |
| `e4_specular_glare` (fixed view, nominal policy; release, 2026-12-08) | None | 505 | 0.726 / p95 0.956 | 0.245 / 0.005 | **0.804** | **94.7%** / — | Same glare scene with the camera held perpendicular; current `T1` glare check (`contour_covariance.rs`: NEES `<= 1.2`, Lat Cov95 `>= 80%`). Yaw coverage not re-measured |
| `e3_multirate_occlusion_recovery` | None | 303 | 5.426 / 15.500 | 0.230 / 0.095 | 0.019 | 100.0% / 100.0% | `70` tracked frames (`2.95` s wall excluded during occlusion) |
| `e0_calibration_mismatch` (tier A) | `3 mm / 1.5 deg` | 104 | 3.281 / 3.325 | 0.899 / 0.000 | **197.056** | **0.0% / 0.0%** | `75` frames; unmodeled 3 mm / 1.5° error far outside prior |

**Perception error behind the clean E4 row** (`vg-cli run e4_eye_in_hand_contour_follow`, seed 401, one run, 90 frames, lit model, recorded in commit `c52358d`): lateral error RMS 0.067 mm, maximum 0.092 mm, mean offset +0.062 mm, against a reported standard deviation of 0.341 mm.

**Tracking with a calibration error of the declared size** (`0.25 mm / 0.15 deg`, seed 401, one run of the test `uncertainty_control`, flat image model, recorded in commit `a2dc627`): 0.585 mm cross-track RMS against 0.485 mm without the error, and a constant measurement bias of −0.22 mm. The tracking error was not measured again under the lit model.

**`N = 30` uncertainty-policy study — closed, negative, code removed 2026-12-08.** Measured with `vg-cli study uncertainty-ablation --seeds 30 --base-seed 406 --shading lit` (release, 270.7 s total wall) before the `CovarianceAware` / `HeuristicConfidenceGate` policies, `MeasurementConsistencyGate`, the scenario and the study were removed; the command no longer exists and the code is in git history. The numbers remain the evidence for the removal:

| Arm | Pass (LB95%) | CT RMS mean [95% CI] (mm) | Yaw RMS (°) | Progress | Hold frac | Jerk (rad/s³) | NEES | Lat Cov95 [95% CI] (%) | Wall (s) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `nominal` | 30/30 (91.7%) | 0.203 [0.198, 0.207] | 2.71 | 0.287 | 0.004 | 508.4 | 0.090 | 99.9 [99.7, 100.0] | 90.68 |
| `heuristic_gate` | 30/30 (91.7%) | 0.158 [0.145, 0.171] | 1.83 | **0.087** | **0.704** | 400.3 | 0.080 | 100.0 [99.9, 100.0] | 89.46 |
| `covariance_aware` | 30/30 (91.7%) | 0.204 [0.200, 0.208] | 2.85 | 0.279 | 0.004 | 482.4 | 0.137 | 99.9 [99.7, 100.0] | 90.57 |

- **`covariance_aware vs nominal` (`H13` un-confounded, N = 30):** wins **13/30** (two-sided exact sign test **p = 0.5847**), mean margin **−0.001 mm** (95% CI `[−0.006, +0.003]`). **No statistical advantage over `Nominal` (F18 confirmed).**
- **`heuristic_gate vs nominal` (N = 30):** lower CT RMS in **26/30** (`p = 0.0001`, `+0.045 mm` `[+0.030, +0.059]`), achieved by spending **70.4% of the run in `Hold`** (progress `0.087` vs `0.287`).
- **Decision (2026-12-08, `SIM-0015`):** neither policy is a practical controller (one does nothing measurable, the other buys RMS with stopping), so both were removed. Covariance-aware control may be revisited only once the covariance is calibrated on stressed scenes (`T1`, `Q2`).

**Correction (2026-12-22, `H50`).** Until this date the study reported 0.015 mm for wrist stereo. That number is wrong. The tracker averaged the two eyes' positions along the closed contour as plain numbers and landed on the opposite side of the part. The runs stopped at 0.57 s after seeing the edge in 1.3 % of the time, and the small error came from standing still. The stop went unnoticed because the gate did not check for it (`H36`).

**Passive stereo under glare, `N = 30` on `e4_specular_glare`** (`vg-cli study stereo-glare --seeds 30 --base-seed 505 --fixed-scene`, tier B lit, release, 2026-12-23, after the fix and with the true travel as progress):

| Arm | Pass (LB95%) | CT RMS mean [95% CI] (mm) | Yaw RMS (°) | Progress | Hold frac | Jerk (rad/s³) | NEES | Lat Cov95 [95% CI] (%) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| `mono_fixed` | 30/30 (91.7%) | 0.701 [0.694, 0.708] | 2.19 | 0.233 | 0.005 | 479.7 | 0.787 | 93.5 [92.4, 94.4] |
| `wrist_stereo` | 0/30 (0.0%) | **0.031 [0.030, 0.032]** | **1.15** | 0.248 | 0.005 | 407.2 | 0.037 | 100.0 [99.8, 100.0] |

Since the height of the tool is limited, no stereo run passes: the tool follows the edge at the wrong height (see *True height of the tool*). The other columns are unchanged.

Stereo wins 30 of 30 pairs (p < 0.0001), mean margin +0.670 mm (95 % interval 0.662 to 0.677). All 30 seeds show the same part and the same glare (`H42`): this is one scene with 30 noise draws.

**Superseded and wrong for `wrist_stereo`, kept as history** (measured 2026-12-08 with two arms):

| Arm | Pass (LB95%) | CT RMS mean [95% CI] (mm) | Yaw RMS (°) | Progress | Hold frac | Jerk (rad/s³) | NEES | Lat Cov95 [95% CI] (%) | Wall (s) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `mono_fixed` | 30/30 (91.7%) | 0.701 [0.694, 0.708] | 2.19 | 0.244 | 0.005 | — | 0.787 | 93.5 [92.4, 94.4] | — |
| `wrist_stereo` | 30/30 (91.7%) | **0.015 [0.011, 0.019]** | **0.93** | **0.424** | 0.097 | — | **0.069** | **100.0 [99.5, 100.0]** | — |

- The fixed mono arm now runs the nominal policy (it used `CovarianceAware` before); its RMS is unchanged within the CI (0.701 vs 0.702 mm) while its NEES fell from 1.515 to 0.787 and its lateral coverage rose from 73.4% to 93.5%. Jerk and wall time were not reported for this re-measurement (`—`).

*Previous measurement (superseded, kept as history; its `wrist_stereo` row and both comparisons are wrong for the same reason, `H50`):* before 2026-12-08 the study ran on `e4_active_glare_avoidance`, whose mono arms used the `CovarianceAware` policy (prior `0.6 mm`), and had a third arm `mono_active_tilt` (`GlareTiltController`, now removed). Release, 276.0 s total wall:

| Arm | Pass (LB95%) | CT RMS mean [95% CI] (mm) | Yaw RMS (°) | Progress | Hold frac | Jerk (rad/s³) | NEES | Lat Cov95 [95% CI] (%) | Wall (s) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `mono_fixed` | 30/30 (91.7%) | 0.702 [0.696, 0.708] | 2.25 | 0.236 | 0.005 | 464.4 | 1.515 | 73.4 [71.6, 75.2] | 74.95 |
| `mono_active_tilt` (removed) | 29/30 (86.4%) | 0.756 [0.718, 0.793] | 2.76 | 0.220 | 0.005 | 794.7 | 1.996 | 64.6 [62.6, 66.5] | 72.09 |
| `wrist_stereo` | 30/30 (91.7%) | 0.015 [0.011, 0.020] | 0.90 | 0.422 | 0.097 | 216.5 | 0.073 | 100.0 [99.5, 100.0] | 129.01 |

- `wrist_stereo vs mono_fixed`: wins 30/30 (`p = 0.0000`), mean margin `+0.686 mm` (`95% CI [+0.679, +0.694]`).
- `wrist_stereo vs mono_active_tilt`: wins 30/30 (`p = 0.0000`), mean margin `+0.740 mm` (`95% CI [+0.703, +0.778]`), cutting jerk 3.67× without active camera re-aiming.

**Reproducible `N = 30` elevated + tilted 6-DOF pose-reach study (`vg-cli study stereo-pose-reach --seeds 30 --base-seed 702 --shading lit`, release, `+60 mm` elevation, `[6°, -4°]` tilt, PBVS, 340.1 s total wall):**

| Arm | Pass (`1 mm` gate) | Final Pos Err mean [95% CI] (mm) | Final Rot Err (°) | Progress | Hold frac | Jerk (rad/s³) | Wall (s) |
|---|---:|---:|---:|---:|---:|---:|---:|
| `mono` | 0/30 (0.0%) | 54.960 [48.045, 61.874] | 15.14 | 0.000 | 0.100 | 0.0 | 49.87 |
| `wrist_stereo` | 25/30 (69.5% LB95) | 10.993 [1.927, 20.059] | 2.68 | 0.833 | 0.017 | 27.9 | 75.06 |
| `ceiling_stereo` | 18/30 (45.1% LB95) | **0.997 [0.780, 1.213]** | **0.19** | 0.600 | 0.000 | 16.3 | 215.13 |

- **`wrist_stereo vs mono` (N = 30):** wins **25/25** unclipped starts (`p = 0.0000`), mean margin **`+43.967 mm`** (`95% CI [+33.948, +53.986]`); 5/30 extreme elevated start draws clipped one EIH eye at `t = 0`.
- **`ceiling_stereo vs mono` (N = 30):** wins **30/30** (`p = 0.0000`), mean margin **`+53.963 mm`** (`95% CI [+46.972, +60.954]`); full overhead visibility yields **`0.997 mm`** mean error (`0.19°`) with `0/30` FOV stops (`12/30` end slightly between `1.0` and `~2.4 mm`, inside 3D precision expectations at `0.72 m` ceiling range).
- **End-to-end stereo guidance tests (`crates/vg-eval/tests/stereo_guidance.rs`, Tier B `Lit`, `--release`):** verifies `G1` `+60 mm / [6,-4]°` convergence (`WristStereo`, `CeilingStereo`) where `Mono` fails (`20.04 mm`), `G2` `DualStereo` elevated `+50 mm` contour tracking without `z_table = 0`, `G2` safe stop on a pitch error of the wrist pair (`stereo_pitch_fault`), and `G3` `CeilingStereo` passive 3D localization & seam lock on a `+80 mm` elevated E5 panel.

Readings:
- **Glare uncertainty calibrated (`T1`, Phase 4b); large unmodeled mismatch remains conservative-bound:** Clean scenes remain conservative (NEES `0.016–0.090`, Lat Cov95 `99.9–100%`), while calibrated glare-bloom systematic bias variance (`saturated_station_frac > 0`) brought the active-view `e4_active_glare_avoidance` from `NEES 1.797 / 67.1%` to `NEES 0.881 / Lat Cov95 86.8% / Yaw Cov95 98.7%` (`CT RMS 0.6917 mm`). Re-measured on 2026-12-08 on the fixed-view `e4_specular_glare` (same scene, nominal policy, seed 505, release): **`NEES 0.804`, `Lat Cov95 94.7%`, `CT RMS 0.726 mm`**. `F9` (`PartPoseMeasurement::covariance_xy_yaw`, `focal_sigma_px`, `principal_sigma_px`) and `F10` (`clock_offset_s`, `clock_drift_ppm` with interpolated 256-sample `q_history` exposure association) are now modeled (`0 ms` bit-identical; `30 ms + 2500 ppm` shifts `E3 CV` from `0.1209` to `2.4183 mm`).

**Phase 4b — `N >= 30` Control & Governor Studies (`vg-cli study --shading lit`, `--release`):**
- **`vg-cli study bound-mpc --seeds 30 --fixed-scene` (`LIT-009`, `F7`, high-speed `0.065 m/s` static Kidney):** `bound_mpc` wins **30/30 (`p = 0.0000`)**, cutting CT RMS **`0.256 [0.256, 0.257] mm` -> `0.126 [0.125, 0.126] mm`** (mean margin `+0.131 [+0.130, +0.131] mm`, `-51%`) and yaw `2.27° -> 1.75°` with equal progress (true travel `0.465` vs `0.467`, measured again on 2026-12-23, `30/30` pass). On sharp 90° `BracketL` corners (seed `401`), yaw RMS drops from `24.12°` to `9.33°`.
- **`vg-cli study fov-governor --seeds 50` (`LIT-010`, `g1_pose_reach_wide_start` PBVS):** `pbvs_fov_governed` reaches **`50/50 (94.9% LB95%)`**, `0.011 [0.009, 0.012] mm` / `0.01°` (`1.000` progress) vs `pbvs_ungoverned` `49/50 (91.5%)`, `0.970 [-0.910, 2.849] mm` / `2.07°` (mean margin `+0.959 mm`).
- **Adaptive IBVS (`LIT-008`) — closed, negative, code removed 2026-12-08.** Last measured with `vg-cli study adaptive-ibvs --seeds 30` (severe `65°` / `[4, -3, 5] mm` mismatch G1, base seed 703): right-multiplicative `6×6` `M_cal` beat unconstrained additive `2N×6` `Delta_L` (`22/30, 10.580 mm` vs `19/30, 15.795 mm`) and had lower final error in 21/23 paired trials over `fixed_ibvs` (`p = 0.0001`), but passed fewer trials than fixed IBVS (`22/30` vs `23/30`, one extra FOV exit, mean margin `-1.375 [-4.388, +1.638] mm`), and its log entries reported it as plain IBVS. With no gain in pass rate and a misleading log label, `AdaptiveIbvsController` and the study were removed (`SIM-0015`); the code is in git history.

## Pitch check of the wrist stereo pair (2026-12-23, tier B)

What the check compares, its limit and what it cannot see: [ADR 0013](../adr/0013-calibrated-stereo-vision.md). In a contour run with the wrist pair (`vg-cli run <preset> --stereo wrist`, three seeds per preset, one for `e4_specular_glare` and `e4_servo_lag_burst_loss`) it can judge this share of the image pairs:

| Preset | Judged | Longest time without (s) | Verdict of the run | Why not |
|---|---:|---:|---|---|
| `e4_eye_in_hand_contour_follow` | 100 % | 0.05 | in order | |
| `e4_servo_lag_burst_loss` | 100 % | 0.05 | in order | |
| `e4_photometric_cross_polarized` | 33 to 34 % | 2.50 | not checked | glare |
| `e4_occlusion_hold_stop` | 32 % | 1.70 | not checked | the camera is covered |
| `e4_harsh_photometric` | 21 to 23 % | 3.50 to 3.55 | not checked | glare |
| `e4_specular_glare` | 0 % | 3.75 | not checked | glare |
| `e4_photometric_metallic_glare` | 0 % | 4.45 | not checked | the edge is never found |
| part pose (G1), seam search with the ceiling pair (E5) | 0 % | whole run | not checked | no check exists |

With `dual_stereo` the shares are the same within two percentage points. The kidney's edge shows a pitch error everywhere on the path; straight edges, which hide it from 0.5° off the baseline on, are covered by unit tests. The advantage of two cameras under glare (above) is therefore measured with a rig that nothing checks during the run.

- **Correct rig:** residual at most 0.046 px on these presets, limit 0.345 px. The first 0.5 s are in order in 20 of 20 noise seeds.
- **Pitch errors of 0.1°, 0.5° and 1.0°**, both signs: reported in 20 of 20 noise seeds each, on the third image pair, 0.10 s after the first.
- **Large errors** (2.5° and 15° of pitch, 5° of vergence): only one eye sees the edge. Without glare the robot stops after 0.50 s. On `e4_specular_glare` glare explains the missing eye, so it goes on with one: it stops at 2.92 s with 2.5° of pitch and at 2.87 s with 5° of vergence, and at 0.50 s with 15° of pitch (one run each). The pitch check of these glare runs says `not_checked`.
- **Way until the stop:** with 0.3° the tool has moved 1.9 mm at that moment, nearly all of it along the path, and is 0.3 mm away from where it would be with a correct rig (three seeds, from standstill). At the full 40 mm/s, three image pairs are 4 mm.
- **No preset and no study changes its result.** On `stereo-glare` with 30 new scenes (base seed 45000) both eyes saw the edge in all 2,280 image pairs, so the limit of 57 mm for one eye is reached in no run; only unit tests cover it.

## PR #7 E3 Dynamic Tracking & Multirate Recovery (tier B, synthetic image)

The delay filter (`EdgeStateEstimator`, `contour.use_delay_filter`) was fixed in M1 to a honest **2-state linear workpiece-velocity Kalman filter** `[v_n, omega]` with `(pi/180)^2` yaw variance conversion (`H9`), zero state overwriting (`H10`), velocity preservation + covariance inflation on outlier rejection (`H23`), and prediction horizon tied to `max_stale_s = 0.25 s` (`H24`). Real `support` and `residual_rms_px` now pass through (`H11`), and `vg-cli run … --estimator on|off` toggles it (`H26`).

| Scenario | Variant / Perturbation | Seed | Cross-track RMS (mm) | Yaw RMS (deg) | Wall (s) | Notes |
|---|---|---:|---:|---:|---:|---|
| `e3_dynamic_constant_velocity` | Delayed Baseline (`--estimator off`, 40 ms delay) | 301 | 0.876 | 0.73 | 1.28 | Type-1 velocity lag on moving/rotating Kidney (`progress 0.229`, earlier scoring) |
| `e3_dynamic_constant_velocity` | **2-State Linear Velocity Filter** (`--estimator on`) | 301 | **0.121** | **0.86** | 1.21 | **7.24× lower CT RMS** (`progress 0.254`, earlier scoring, `final 0.027 mm`) |
| `e3_dynamic_sinusoidal` | Delayed Baseline (`--estimator off`) | 302 | 1.446 | 2.96 | 1.26 | Sinusoidal (`6.5 mm @ 0.35 Hz`, `35±8 ms` delay, `H26` baseline) |
| `e3_dynamic_sinusoidal` | **2-State Linear Velocity Filter** (`--estimator on`) | 302 | **0.359** | **2.81** | 1.23 | **4.03× lower CT RMS** (`max 0.932 mm`, `final 0.043 mm`) |
| `e3_multirate_occlusion_recovery` | `[0.85, 1.35] s` occlusion + `[14.0, 16.0] mm, 12°` jump + `4 Hz` `ShapeMatcher` | 303 | 5.426 | 3.54 | 1.27 | Gate `7.5 mm / 6.0°`. Live post-occlusion Tier-3 accept at `1.59 s` (`H16`); post-recovery (`t >= 2.2 s`) **`0.047 mm / 2.25°`**, `final 0.032 mm` |
| `e3_false_proposal_rejection` | 3 adversarial `+28/-22 mm, +25 deg` global proposals | 304 | 0.364 | 2.36 | 1.34 | `rejected = 3/3`, **`false_recovery_count = 0`** |

**Log of the false proposals** (`vg-cli run e3_false_proposal_rejection`, seed 304, one run, flat image model, recorded in commit `a2dc627`, when the jump limit was 24 mm; it is 35 mm now). At 0.99 s a false proposal was rejected because it lay 28.6 mm from the camera, more than the limit of 24.0 mm. At 1.89 s and 2.78 s the check against the live wrist image rejected a false proposal. At 2.34 s a true proposal was accepted with a shift of 3.8 mm, after the part's step at 2.0 s.

**Reproducible `N = 10` dynamic-estimator study (`vg-cli study dynamic-estimator --seeds 10 --base-seed 301 --shading lit --fixed-scene`, release, measured again on 2026-12-23 with the same errors):**
- `e3_dynamic_constant_velocity`: filter **on** `0.121 [0.120, 0.122] mm` vs **off** `0.875 [0.870, 0.881] mm` — wins **10/10** (`p = 0.0020`, mean margin `+0.754 mm`, 95% CI `[+0.749, +0.760]`).
- `e3_dynamic_sinusoidal`: filter **on** `0.365 [0.360, 0.371] mm` vs **off** `1.440 [1.436, 1.444] mm` — wins **10/10** (`p = 0.0020`, mean margin `+1.074 mm`, 95% CI `[+1.068, +1.081]`).

Notes on recovery (`H16`, `H17`):
- `H16` fixed Tier-3 verification so `verify_global_proposal` strictly evaluates the live current EIH frame (never a pre-occlusion cached image). When `E3MultirateOcclusionRecovery` applies a `21.3 mm / 12°` jump during `[0.85, 1.35] s`, occlusion holds until `1.35 s` and the live `1.59 s` `ShapeMatcher` proposal relocalizes to **`0.047 mm` CT RMS** steady-state (`t >= 2.2 s`).
- `recovery_count` (`H17`) ignores start-up latency before the first tracked observation and counts only recoveries after loss/occlusion.

## PR #8 E2 Coarse-Prior Refinement Ablation & E6 Prior-Guided Acquisition (tier B, synthetic image)

**No learned model is involved in any row of this section** (real models are in "L0 / L1" below). "Simulated prior" is ground truth projected into the image and perturbed by `PerturbedMaskPriorProvider`; because it is truth plus bounded noise it always lands near the correct part and cannot fail the way a real segmenter can. The rows show what the classical two-pass `EdgeTracker` refinement recovers from a boundary that is several pixels wrong. Scenario IDs `e6_teach_repeat_rigid` / `e6_teach_repeat_variant` were renamed; there is no teach phase.

| Scenario / Strategy | Tier | Prior source | Seed | CT / Acq RMS (mm) | Max (mm) | Yaw RMS (deg) | Notes |
|---|---|---|---:|---:|---:|---:|---|
| `otsu_textured_clutter` | B | classical Otsu | 203 | 94.497 | — | — | Naive Otsu locks onto a background distractor (acquisition only) |
| `hybrid_textured_clutter` | B | simulated prior | 203 | 0.434 | — | — | Same cluttered frame; simulated prior + two-pass `EdgeTracker` (acquisition only) |
| `e2_hybrid_textured_ablation` (`CoarseMaskOnly`) | B | simulated prior | 203 | 1.414 | 2.917 | — | Unrefined simulated prior, traced open-loop (no image involved after the prior: identical to the flat model) |
| `e2_hybrid_textured_ablation` (`HybridSubpixelFromPrior`) | B | simulated prior | 203 | 0.492 | 0.575 | 2.955 | Refined; **2.88×** lower CT RMS than the unrefined prior, traced open-loop (flat model: 0.457 mm, 3.09×). Passes the re-baselined 2.5× improvement gate (was 3.0×) |
| `e2_hybrid_textured_ablation` (`FrozenJsonPrior`) | B | frozen simulated prior | 203 | 0.492 | 0.575 | — | Replays `assets/priors/e2_textured_prior.json`; identical to the row above by construction (same boundary read from disk) |
| `e6_prior_guided_acquisition_moved` | B | simulated prior | 601 | 0.180 | 0.387 | 3.681 | Plate moved `+18/-12 mm, +14 deg`; `-2.5 mm` offset path followed closed-loop |
| `e6_prior_guided_acquisition_scaled` | B | frozen simulated prior | 602 | 0.196 | 0.341 | 3.578 | Scaled `136×88 mm` plate; prior from `assets/priors/e6_variant_prior.json` |

Commands: `vg-cli e2-hybrid --seed 203` (the five E2 rows; the yaw figure is `vg-cli run e2_hybrid_textured_ablation`), `vg-cli run <e6 scenario>`; release, 0.09 s (E2 run) and 0.53–0.54 s (each E6 run) wall. `PerturbedMaskPriorProvider` now lives in `vg-eval` (`H5`) and derives `confidence` from realized RMS normal perturbation (`H21`; frozen prior assets regenerated cleanly). The E2 hybrid yaw RMS of 2.955° is 0.045° inside its 3.0° gate. Under the flat model E6 gave 0.152 / 0.212 mm and yaw 3.10° / 3.52°.

## A new scene for every seed (2026-12-22, `H42`)

Measured again on 2026-12-23, because the limit of 15 % below now uses the [travel of the tool](#progress-is-the-true-travel-2026-12-22-tier-b). Same commands and seeds; the motion of the runs is the same, but other runs are scored. No gate changed its result. S3 ran on code with a defect and keeps its first values.

The studies above change only the image noise. Here every seed draws its own part (kidney, plate or L-bracket), pose, motion and glare. Claims and gates were committed before the runs: [`honest-robustness-preregistration.md`](../../research/honest-robustness-preregistration.md). Tier B, release, base seed 42000, stride 7919.

A run that stops, or covers less than 15 % of the contour, has no error to score. It loses against a scored run and is left out of the means. A pair is *decided* when at least one of its runs is scored. The two means of a row are over the scored runs of each arm, so they can cover different scenes and are not a paired comparison.

| Claim | Pairs won | Mean error, scored runs | Unscored runs | Gate |
|---|---|---|---|---|
| S1 Delay filter, constant velocity (N = 30) | 13 of 13 decided | 0.268 (13 runs) against 1.446 mm (5 runs) | 17 with, 25 without | **fail**: 24 wins needed |
| S2 Delay filter, sinusoid (N = 30) | 30 of 30 | 0.392 (30 runs) against 1.349 mm (29 runs) | 0 with, 1 without | **pass** |
| S3 Wrist stereo under glare (N = 30) | 7 of 23 decided | see below | 20 stereo, 9 mono | **fail**: defect `H50` |
| S3b The same after the fix, new seeds (N = 30) | 30 of 30 | 0.064 (30 runs) against 0.298 mm (27 runs), across the path only | 0 stereo, 3 mono | **pass**; the height is a defect, see below |
| S4 BoundMPC (N = 30) | 23 of 30 | 0.159 (27 runs) against 0.244 mm (30 runs) | 3 with, 0 without | **fail**: 24 wins needed |
| S5 Cross-polarisation (N = 20) | 20 of 20 | 0.340 mm (20 runs), no scored run without | 0 with, 20 without | **pass** |

**What it means**

- **S1.** The filter wins all 13 decided pairs. 13 runs with it and 5 without are scored, so in 8 of these pairs it wins only because the other run has no score. In the 5 pairs scored on both sides its error is smaller every time (margin +1.268 mm, 95 % interval 0.056 to 2.481). But the follower often loses the edge of a part that moves at constant speed: 11 of 30 runs stop with the filter, 22 without. Corners are the likely cause: with the filter 1 of 5 kidneys stops, 3 of 13 plates and 7 of 12 brackets (`F52`). The published 10 of 10 used one kidney.
- **S2.** The claim holds on all shapes. The error is similar to the published one.
- **S3.** 17 stereo runs stopped at 0.57 s. This led to the defect `H50`, which also invalidated the published result. The failed study stays here as it was measured.
- **S3b.** After the fix the claim holds on 30 scenes that had not been used before (base seed 45000): mean margin +0.232 mm (95 % interval 0.166 to 0.299), and no stereo run stops. The advantage is smaller than on the published scene, because the glare does not always lie on the path. The claim is about the error across the path. The height of the tool was not scored: with it 24 of the 30 stereo runs pass, and none of 30 on the published scene (*True height of the tool*).
- **S4.** BoundMPC missed its gate by one pair (p = 0.005). Three of its seven losses are runs without a score. Its smaller error comes partly from driving slower: it covers 0.301 of the contour against 0.395. The published study found equal progress on one kidney, and still does. Whether it is better at the same average speed is open (`F53`).
- **S5.** The claim holds. Without the polariser no run starts. With it, 19 of 20 runs stay below the 0.55 mm limit of the preset, but only 7 also meet its yaw limit.
- **Few runs meet their preset's own limits** (2 to 6 of 30 in S1, S2 and S4). With the delay filter on, all but one of the scored runs that miss them miss only the yaw limit. The exception is an L-bracket in S1 with 1.37 mm against 1.2 mm; the earlier scoring had left this run out. Those limits were set on one part.
- **Before the new scoring** the means were 0.157 (13 runs) against 1.233 mm (7 runs) in S1 and 0.064 against 0.360 mm (29 runs) in S3b. The number of pairs won was the same in every study. In S1 two plates left the scored set and two L-brackets came in (0.42 and 1.37 mm); this explains the larger mean of the filter. The program with the earlier scoring, run again on the same seeds, reproduces these numbers, and every run that both score has the same error.

## Progress is the true travel (2026-12-22, tier B)

`final_progress_frac` was the tracker's position on the path. It read about 1 for a robot just behind the start, 0 for every run without a tracker, and did not notice a robot that stands still. It is now the distance the true tool position has travelled along the true contour, divided by its length. Nothing else in these runs changes. One run per preset (release, preset seeds, `vg-cli regress`):

| Scenario | Before | Now |
|---|---:|---:|
| `e1_external_line_open_loop`, 2.8 s | 0.996 | 0.753 |
| `e2_unknown_contour_suite` (follow) | 0 | 0.104 |
| `e2_hybrid_textured_ablation` | 0 | 0.323 |
| `e3_dynamic_constant_velocity` | 0.254 | 0.188 |
| `e3_dynamic_sinusoidal` | 0.282 | 0.287 |
| `e3_false_proposal_rejection` | 0.297 | 0.300 |
| `e3_multirate_occlusion_recovery` | 0.230 | 0.233 |
| `e4_eye_in_hand_contour_follow` | 0.285 | 0.302 |
| `e4_open_loop_baseline` | 0 | 0.464 |
| `e4_harsh_photometric` | 0.285 | 0.303 |
| `e4_occlusion_hold_stop` | 0.047 | 0.052 |
| `e4_photometric_cross_polarized` | 0.284 | 0.302 |
| `e4_photometric_metallic_glare` | 0 | 0.004 |
| `e4_servo_lag_burst_loss` | 0.237 | 0.254 |
| `e4_specular_glare` | 0.245 | 0.233 |
| `e6_prior_guided_acquisition_moved` | 0.252 | 0.262 |
| `e6_prior_guided_acquisition_scaled` | 0.226 | 0.230 |

- **E1 ended before its path did:** 125 of 166 mm in 2.8 s, below its limit of 0.80. The duration now follows from the path length and the nominal speed (167.2 mm at 45 mm/s, 3.8 s). The run reaches the end with progress 0.993; it stops within 2 mm of the last point by design. Cross-track RMS 0.039 before and 0.048 mm now, because the run is longer.
- **The other tables of this file and of [rendering-and-replay.md](rendering-and-replay.md) hold the old progress.** The exceptions were measured again on 2026-12-23 and say so. Among them are all studies with a new scene per seed, because these use progress to decide which runs are scored.

**E0 (2026-12-23, tier A).** The progress of the straight line was still the position of the tool. It is now the distance from the lowest position reached, divided by the 160 mm of the line. A run that starts inside the line loses the part that it did not travel: `e0_calibration_mismatch` 0.899 → 0.837 (starts at 10 mm, limit 0.8), `e0_lost_observation_stop` 0.350 → 0.225 (starts at 20 mm, no limit), `e0_line_follow_disturbance` unchanged. No verdict changes.

**A jump of the part is no progress (2026-12-24).** The travel is measured along the part, so a part that jumped under the tool gave the tool progress, or took some away. Progress is now the share of the path that the tool followed: a stretch counts once, one that a jump skipped does not count, and neither does what lies past the end. A line run whose part jumps by 60 mm along the line gets 0.62 in either direction and fails. A slow motion of the part still counts, because the tool has to follow it. The laser runs are counted in the same way; no preset has a jump there. The motion of the robots is the same, and no verdict changes. Of the nine presets with a jump, `e0_line_follow_disturbance` and `e3_multirate_occlusion_recovery` keep their progress, because the jump sets the tool back. The other seven, one run each (release, preset seeds):

| Scenario | Before | Now |
|---|---:|---:|
| `e3_false_proposal_rejection` | 0.300 | 0.288 |
| `e4_eye_in_hand_contour_follow` | 0.302 | 0.290 |
| `e4_harsh_photometric` | 0.303 | 0.291 |
| `e4_open_loop_baseline` | 0.464 | 0.449 |
| `e4_photometric_cross_polarized` | 0.302 | 0.290 |
| `e4_photometric_metallic_glare` | 0.004 | 0.000 |
| `e4_servo_lag_burst_loss` | 0.254 | 0.243 |

The robot of `e4_photometric_metallic_glare` never moves: all of its progress was the jump.

**A run that uses no observation has no coverage (2026-12-24).** `e1_external_line_open_loop`, both `e2` presets and `e4_open_loop_baseline` reported 100 % coverage, no lost step and 0 ms latency. These values are now absent, and a limit on the coverage fails with "not measured".

## E1 with the repaired line detector (2026-12-23, tier B)

`vision-metrology` 0.4.2 repairs `LsdDetector` in two ways that matter here. It no longer drops a whole group of candidates at the first rejected region. It also tells the two sides of a bar apart: level lines have a direction, and the gradient floor scales with the image. Before, both edges and the weak shading between them could merge into one line along the middle. Only `e1_external_line_open_loop` uses the detector. Every other golden log hash is unchanged.

The part is a bar of 220 × 48 mm with two equally long edges. The path follows the longest segment, and the error counts to the nearest edge.

| Preset run, seed 201 | 0.4.1 | 0.4.2 |
|---|---:|---:|
| Edge followed | +24 mm side | −24 mm side |
| Cross-track RMS / p95 / max (mm) | 0.048 / 0.137 / 0.188 | 0.052 / 0.101 / 0.148 |
| Yaw RMS (deg) | 0.0064 | 0.0036 |

The RMS of this one run is 9 % larger, but the two runs follow different edges. Paired runs with both versions, same seed and pose in a pair:

| Runs | Runs that pass | Median RMS (mm) | Largest RMS (mm) | Same edge in both: RMS smaller with 0.4.2 |
|---|---:|---:|---:|---:|
| 30 noise seeds (5000–5029), preset pose | 29 → 30 | 0.064 → 0.051 | 23.76 → 0.052 | 17 of 19 |
| 60 random poses (seeds 6000–6059; x −20 to 30 mm, y −30 to 20 mm, yaw ±40°) | 52 → 60 | 0.076 → 0.049 | 23.90 → 0.092 | 27 of 28 |

- **0.4.1 failed 9 of 90 runs.** In 8 of them the measured line lay along the middle of the bar, 24 mm from either edge. In the ninth it found a short, tilted segment.
- **Which edge is followed is arbitrary.** It depends on the pose: 0.4.2 takes the −24 mm side in all 30 noise runs at the preset pose, but only in 34 of the 60 poses. A task that needs one particular edge has to say which.

## The occlusion preset has to follow the edge first (2026-12-23, tier B)

`e4_occlusion_hold_stop` passed with the view blocked from the start: no observation, progress 0, stopped. Its gate now also asks for a progress of 0.025, 10 mm of the 398 mm contour. In the 0.8 s before the view is blocked the tool covers 0.0522, in the preset (seed 403) and in 30 other seeds (0 to 29, range 0.05215 to 0.05228). The limit is about half of that. The run itself does not change.

## A run that has to stop is judged up to the event (2026-12-23, limits written before the values)

The two presets that lose the view on the way limited no error of the tool: `e0_lost_observation_stop` and `e4_occlusion_hold_stop` passed with the tool anywhere, as long as it stopped. A stop for any reason and at any time passed too.

**The path.** The RMS of the true error of the tool over the last 0.3 s before the event is limited. The event is the first camera frame that the scenario drops or covers, not the time of the stop. Every control step counts, with or without a usable measurement. One sample could be right by luck, and the limits of the sister presets are RMS limits too. Each preset has the limits of its sister, the same task without the event:

| Preset | Cross-track | Yaw | Limits of |
|---|---:|---:|---|
| `e0_lost_observation_stop` | 1.6 mm | 1.5° | `e0_line_follow_disturbance` |
| `e4_occlusion_hold_stop` | 1.0 mm | 3.5° | `e4_eye_in_hand_contour_follow` |

**Known before the limits were set:** `e4_photometric_metallic_glare` has a cross-track RMS of 2.92 mm, `e5_cross_sensor_calib_watchdog` a stand-off error of 4.4 mm (5.2 mm since 2027-01-01, [why](laser-seam.md#a-fault-arrives-with-its-result-2027-01-01-tier-b)), and in the ABB cell with other cameras, where the wrist camera is 59 mm beside the tool, three E4 presets that limit no error, `e4_occlusion_hold_stop` among them, are 25 to 27 mm off and `e0_lost_observation_stop` 59 mm. The whole-run RMS of the two presets in the built-in cell is in the tables above. The values before the event had not been read.

Fewer than five control steps before the event are not judged but count as not measured. The start pose of `e0_lost_observation_stop` lies on the line, so a robot that stands still has no error either. This preset therefore also needs a progress of 20 %: at 45 mm/s the tool covers 36 mm of the 160 mm line until 0.8 s, a share of 0.225, and a tenth of that is left for the start.

**The stop.** The gate names the reason, and the stop has to come at the right time. The time follows from the camera frames of the scenario:

- The event is the exposure of the first frame without a view. Gaps with no frame between them are one gap, and a gap between two frames is none.
- The robot holds when the lost frame arrives, or when its last good frame is older than `max_stale_s` if that is earlier. With the delay filter it holds when the last good frame is older than the longer one of `max_predict_s` and `max_stale_s`.
- It stops `max_dropout_s` after the start of the hold. The window is one control step wider on each side, because rounding decides whether the controller acts in the step of a limit or in one beside it. The jitter of the delay widens it further. With a fast camera the last good frame and the first lost one can then arrive in the same control step. The robot uses only the newer one, so the frame before counts as the last good one.
- A view that returns for less than `min_hold_s` does not end the hold. Before the first good frame of a run there is no shortest hold.
- A gap that the robot survives is not the event. The first gap that it cannot survive is.
- The settings are those of the controller that runs.

| Preset | Event | First lost frame arrives | Stop allowed | Stop |
|---|---:|---:|---:|---:|
| `e0_lost_observation_stop` | 0.80 s | 0.80 s | 1.29 to 1.31 s | 1.30 s |
| `e4_occlusion_hold_stop` | 0.80 s | 0.82 s | 1.31 to 1.33 s | 1.32 s |

In `e4_photometric_metallic_glare` and `e5_grazing_ray_guard` the scene hides the edge from the first frame on (`view_lost_from_start`), so the event is at 0 s and the stop has to come at 0.49 to 0.51 s. Both stop at 0.50 s. A robot that follows a false edge for some time and then stops fails.

Some scenarios of a user do not determine the time: random losses, frames that arrive too late, a camera so slow that the robot stops between two images, a view that returns just before the stop, or a controller with rules of its own for a lost view. Then only the reason of the stop is judged, and neither its time nor the path before it. With a wrong clock of the camera only the time and the way are not judged. The success criteria and the summary (`stop_not_judged`) say why, and `vg-cli run`, `vg-cli sweep` and the Studio show such a run as "passed, time of the stop not judged".

The rules were checked with runs of `e0_lost_observation_stop`: random camera rates (3 to 60 images/s), delays, limits, speeds and accelerations; 1620 runs with round values (20, 25 and 30 images/s) and 60 times of the loss; and 600 runs with two gaps. Every run whose time is judged passes. With a dropout limit that is three control steps longer, every run of the random set fails. At 60 images/s with the delay filter, a delay of 50 ms and a jitter of 5 ms, all of 200 runs pass; 8 of them failed while the window did not know of two frames in one control step.

**Fast cameras with jitter** (6,000 runs of `e0_lost_observation_stop`: 50 to 200 images/s, delay up to 100 ms, jitter up to ±10 ms, loss at 0.8 to 1.2 s, half of them with the delay filter). 2,848 runs are judged, and all of them pass. The other 3,152 are not judged, all for one reason: the longest and the shortest delay differ by an image period or more, so frames can arrive out of order. No run with a smaller difference is left out.

**What the runs give** (built-in cell, one run each):

| Preset | Cross-track before the event | Yaw before the event | Stop after the event | Way of the tool after the event |
|---|---:|---:|---:|---:|
| `e0_lost_observation_stop` (seed 105) | 0.004 mm | 0.02° | 0.50 s | 0.61 mm |
| `e4_occlusion_hold_stop` (seed 403) | 0.193 mm | 2.93° | 0.52 s | 0.65 mm |

Both pass, and also in the ABB cell with the cameras of the built-in cell (0.013 mm and 0.02°, 0.190 mm and 2.92°). A hand-eye error of 3 mm fails the first one. The robot brakes at the first step without an observation, in the hold, not at the stop.

The named reason also showed that one condition was met for the wrong reason: `e5_cross_sensor_calib_watchdog` with the right calibration and lost frames stopped for the lost frames, and its gate took that as the stop that it expects. Only the missing calibration fault failed the run. Now the reason fails it too.

**The way after the event** (limit set after the values above were seen). The tool may keep its speed until the robot can know of the loss, and then for one control step and the delay of the actuator. The braking distance $v^2/2a$ is added. The deceleration $a$ is 1.5 m/s² times the acceleration scale of the actuator: the joint limit of 5 rad/s² at a distance of 0.3 m from the axis. The speed is the one just before the event, and at most the commanded one. If the robot held in the last 0.3 s before the event, the commanded one counts, because the robot may still speed up. This applies only to a hold that the view explains: the view is missing or too old, or it has been good for at most `min_hold_s` plus one control step. With the delay filter a lost frame explains a hold only when the filter has stopped to bridge it, because the robot goes on until then. Any other hold leaves the limit at the measured speed. Otherwise a single needless hold of 10 ms would raise the limit of `e4_occlusion_hold_stop` from 1.17 to 2.09 mm, and a tool that goes on for 2 mm would pass. The limit is 1.6 mm for `e0_lost_observation_stop` at 45 mm/s and 1.2 mm for `e4_occlusion_hold_stop`, where the tool moves at 26.3 mm/s and not at the commanded 40 mm/s. A robot that brakes one image period late fails. The rule can be too strict in one case: a robot that holds for a singular joint system right before the event, and not for its view, is judged by its low speed and may fail if it speeds up again. A part that moves and a set-point law have no limit.

**No decision changed.** For every preset the hash of the motion without the new field `stop_cause` is the hash from before. This shows it for the presets and nothing more.

**No limit, with the reason in the catalogue:** `e4_open_loop_baseline`, `e4_photometric_metallic_glare`, `e5_grazing_ray_guard` and `e5_cross_sensor_calib_watchdog`.

## Tilt of the tool in planar runs: the limit (2026-12-23, written before the values)

Until this change a planar contour run reported one angle, the rotation about the normal of the part (yaw). `pose_rot_deg` is its magnitude there. A tool that leaned was neither reported nor limited.

**What is measured.** The angle between the true axis of the tool link and the normal of the true part. It has two signed parts: along the path (`tilt_along_deg`, the tool leans forwards or backwards) and across it (`tilt_across_deg`, it leans to the side). The yaw is measured at the same body, the tool link. A tool that leans because the camera is mounted at an angle leans all the same.

**The definition changed after the limit was committed.** The first version of this text measured the tilt against the goal of the controller, so a tool that leans because of its camera mount would have had almost none. The reason for the change was [ADR 0022](../adr/0022-tool-point.md): it scores the tool link, and it states a measured lean of 9° for a camera that is tilted by 9°. The 9° already stood in that text when the limit was committed, but the author of the limit had not read it by then. So this one value was known when the definition changed, and the change makes such a run fail. No value of a preset in the built-in cell or in the first ABB cell had been read. The number of the limit did not change.

**What the task gives.** Every seam preset limits the error of the surface normal and the rotation about it with the same angle. A planar path is the same task on a flat part, so the tilt gets the limit of the yaw. Some planar presets have a wide yaw limit because glare or a cover disturbs the measured direction of the edge: 10° in `e4_specular_glare`, 6° in `e3_multirate_occlusion_recovery`, 4° in four others. The tilt does not come from the image, so this reason does not hold for it.

**Limit: the RMS of the tilt over the whole run, both parts together, may not exceed the preset's yaw limit, and never 3.5°**, the yaw limit of `e4_eye_in_hand_contour_follow`, the plain task of the family. `e0_lost_observation_stop` and `e4_occlusion_hold_stop` have no yaw limit for the whole run and get that of their sister presets, 1.5° and 3.5°. The value at the end is reported and not limited. This is a rule carried over from the seam presets, not a tolerance of a process.

**Known before the limit was set:** the controller turns the camera to look straight down, as far as the assumed calibration tells it. In the built-in cell the camera is not tilted against the tool, and the hand-eye errors of the presets have no tilt, so small values were expected there. No value had been read.

**Arrived after the limit was set:** the RMS of the lean of the tool link in the logs of that day, computed by someone else, was at most 0.017° in the built-in cell and 0.043° in the ABB cell with the cameras of the built-in cell. The limit was not changed.

**What the runs give.** No preset fails its limit, in the built-in cell or in the ABB cell `irb1200-bench`. All values in degrees, over the whole run:

| Preset | Limit of the RMS | Built-in: RMS | largest | ABB: RMS | largest |
|---|---:|---:|---:|---:|---:|
| `e0_line_follow_disturbance` | 1.5 | 0.007 | 0.034 | 0.011 | 0.054 |
| `e0_calibration_mismatch` | 3.0 | 0.008 | 0.035 | 0.014 | 0.061 |
| `e0_lost_observation_stop` | 1.5 | 0.011 | 0.028 | 0.043 | 0.057 |
| `e1_external_line_open_loop` | 1.5 | 0.012 | 0.044 | 0.014 | 0.067 |
| `e2_unknown_contour_suite` | 3.5 | 0.000 | 0.001 | 0.011 | 0.037 |
| `e2_hybrid_textured_ablation` | 3.0 | 0.001 | 0.007 | 0.007 | 0.040 |
| `e3_dynamic_constant_velocity` | 3.0 | 0.000 | 0.001 | 0.002 | 0.012 |
| `e3_dynamic_sinusoidal` | 3.2 | 0.000 | 0.001 | 0.002 | 0.015 |
| `e3_multirate_occlusion_recovery` | 3.5 | 0.001 | 0.009 | 0.007 | 0.040 |
| `e3_false_proposal_rejection` | 3.5 | 0.003 | 0.033 | 0.006 | 0.066 |
| `e4_eye_in_hand_contour_follow` | 3.5 | 0.000 | 0.001 | 0.002 | 0.015 |
| `e4_open_loop_baseline` | none | 0.000 | 0.002 | 0.005 | 0.038 |
| `e4_occlusion_hold_stop` | 3.5 | 0.001 | 0.001 | 0.009 | 0.015 |
| `e4_harsh_photometric` | 3.5 | 0.000 | 0.001 | 0.002 | 0.015 |
| `e4_photometric_metallic_glare` | none | 0.000 | 0.000 | 0.000 | 0.000 |
| `e4_photometric_cross_polarized` | 3.5 | 0.000 | 0.001 | 0.002 | 0.015 |
| `e4_specular_glare` | 3.5 | 0.000 | 0.001 | 0.004 | 0.024 |
| `e4_servo_lag_burst_loss` | 3.5 | 0.017 | 0.049 | 0.017 | 0.042 |
| `e6_prior_guided_acquisition_moved` | 3.5 | 0.000 | 0.000 | 0.000 | 0.000 |
| `e6_prior_guided_acquisition_scaled` | 3.5 | 0.001 | 0.004 | 0.001 | 0.005 |

- **The limit is far away.** The largest RMS of a preset with a limit is 0.017° in the built-in cell and 0.043° in the ABB cell. The limit catches a tilted part and a tilted camera mount, both shown below, and not a small loss of accuracy. For that, `regress` compares the RMS with its baseline (tolerance 0.001° plus 2 %).
- **What passes.** A constant lean just below the limit passes, for example 3° in a preset of E4. A short lean passes as well: 10° during 5 % of a run is an RMS of 2.2°. `tilt_max_deg` shows it, and nothing limits it.
- **A wrong calibration is not shown.** A hand-eye error with a tilt would make the tool lean in the same way, but no planar preset can state such an error (`F47`).
- **The limit can fail.** With a part tilted by 5°, `e4_eye_in_hand_contour_follow` fails it. An analytical run (E0) has a flat part and refuses `part_tilt_deg` and `part_elevation_mm`, which it ignored before. With a wrist camera tilted by 5°, `e1_external_line_open_loop` fails it and no other limit.
- `e4_open_loop_baseline` and `e4_photometric_metallic_glare` limit no error, so they report the tilt without a limit. In the second one the tool never moves.
- **A camera that is mounted at an angle shows up in full.** In the ABB cell with other cameras, whose wrist camera is tilted by 9°, the RMS is 9.00° to 9.01° in all 19 runs. All 17 runs with a limit fail it. They also fail by their position, so no verdict changes there. `e4_open_loop_baseline` and `e4_photometric_metallic_glare` have no limit and pass with the 9°. `e6_prior_guided_acquisition_scaled` is refused in this cell.
- **Only the new fields changed the logs.** Without them, every log hash of the 52 presets is the one from before (macOS). On macOS and Linux the same 20 presets change, and no motion hash does.

Commands: `vg-cli regress --check` and `vg-cli run <preset> --cell <file>` with `assets/cells/irb1200-bench.json` and `assets/cells/irb1200-other-cameras.json`.

## True height of the tool: the limit (2026-12-23, written before the values)

A contour run logs the true stand-off error of every step, and its RMS is in the summary. No planar preset limits either, so a run may end as a success at any height. No preset uses stereo: a stereo contour run is a preset with `stereo_rig` set, and it has that preset's limits.

Every contour preset states a height: the camera is to be 0.35 m above the part (`desired_standoff_m`). None states a tolerance. What the task gives:

| Source | Height error allowed | Comment |
|---|---:|---|
| Depth of field: 8 mm lens at f/4, focused at 0.35 m, blur of 1 px at a focal length of 520 px | −88 to +177 mm | no useful limit |
| Image scale: an edge at the image border (120 px from the centre) must not shift by more than the cross-track limit | 4.3 × the cross-track limit | an upper bound |
| Tool distance: a tool that keeps a distance from the edge needs the same accuracy across the path and in height | 1 × the cross-track limit | 6 of the 9 seam gates of E5 do this; the other 3 have cross-track limits of 1.6 to 6.0 mm and a height limit of 0.95 or 1.0 mm |

**Limit: the stand-off RMS may not exceed the preset's cross-track RMS limit, and never 1.0 mm.** For `e4_eye_in_hand_contour_follow` that is 1.0 mm. The repository describes no tool that would give a number of its own, so this is a rule carried over from the seam presets, not a process tolerance.

Checked afterwards: at 0.35 m the 80 mm pair changes its height by 2.9 mm for each pixel of disparity, so 1.0 mm is a third of a pixel. The rig can hold the limit.

### What the runs give (2026-12-23, tier B)

The height was computed from the truth and limited by nothing. It was also the height of the camera, not of the tool. With the camera mounted 5 mm lower than calibrated, wrist stereo brings the camera to the right height and the tool 4.94 mm too high, and the log said −0.07 mm. The error is now that of the tool. In presets without a hand-eye error the value moves by less than 0.0001 mm.

`e4_eye_in_hand_contour_follow`, seeds 401 to 403 (largest value), or seed 401 where marked:

| Rig | Error that is not declared | Cross-track RMS (mm) | Height RMS (mm) | Height at the end (mm) | Before | Now |
|---|---|---:|---:|---:|---|---|
| wrist stereo | none | 0.472 | 0.036 | −0.08 | pass | pass |
| dual stereo | none | 0.490 | 0.031 | −0.07 | pass | pass |
| ceiling stereo (401) | none | 0.471 | 0.008 | 0.00 | pass | pass |
| wrist stereo | vergence 1° | 0.633 | 26.9 | 29.5 | pass | **fail** |
| wrist stereo | baseline 10 mm | 0.765 | 40.1 | 43.7 | pass | **fail** |
| wrist stereo | roll 2.5° | 0.465 | 10.1 | −11.4 | pass | **fail** |

Each of the 17 planar presets was also run once with each of the three stereo rigs (51 runs). Five of them fail for other reasons, before and now: four with ceiling stereo and one with dual stereo lose the edge or turn too far. The limit changes the verdict of one, `e4_specular_glare` (limit 0.90 mm): 2.86 mm with wrist stereo and 3.01 mm with dual stereo.

### The way to the height is not part of the process (2026-12-23, set after the values were seen)

With a part raised by 5, 10 or 40 mm, wrist stereo ends within 0.08 mm of the right height. The RMS over the whole run was 1.25, 2.52 and 10.27 mm, so all three runs failed. A process starts when the tool is at height. Until a path has separate approach and process segments, the scoring separates them:

- The height counts from the first step at which its error is within the limit. From there on the RMS and the last value are limited as above.
- The tool must be at height before it has covered 10 % of the contour. A tool that is never at height fails.
- The summary gives the length and time of the approach.

This rule was written after the values above were known. It comes from the task and not from them, but it was not a prediction. The 10 % is a choice.

`e4_eye_in_hand_contour_follow`, seed 401, limit 1.0 mm; for glare `e4_specular_glare`, seed 505, limit 0.90 mm:

| Rig | Part raised by (mm) | Error that is not declared | RMS, whole run (mm) | RMS that counts (mm) | At the end (mm) | Approach | Result |
|---|---:|---|---:|---:|---:|---|---|
| wrist | 0 | none | 0.04 | 0.04 | −0.07 | 0 | pass |
| wrist | 5 | none | 1.25 | 0.20 | −0.04 | 16.3 mm, 4.1 %, 0.66 s | pass |
| wrist | 10 | none | 2.52 | 0.22 | −0.07 | 22.5 mm, 5.7 %, 0.90 s | pass |
| wrist | 40 | none | 10.27 | 0.25 | −0.07 | 34.6 mm, 8.7 %, 1.37 s | pass |
| wrist | 50 | none | 12.95 | 0.24 | −0.03 | 36.7 mm, 9.2 %, 1.45 s | pass |
| dual | 0 to 50 | none | 0.03 to 0.05 | the same | −0.02 to −0.08 | 0 | pass |
| ceiling | 5 | none | 4.70 | 4.70 | −5.00 | 0 | **fail** |
| ceiling | 10 | none | 9.39 | 9.39 | −10.00 | 0 | **fail** |
| ceiling | 40 | none | 37.28 | 37.28 | −40.00 | 0 | **fail** |
| wrist | 0 / 10 | vergence 1° | 26.8 / 26.4 | 26.8 / 27.0 | 29.5 / 29.4 | 0 / 5.2 mm | **fail** |
| wrist | 0 / 10 | vergence −1° | 23.8 / 24.3 | 23.8 / 24.3 | −25.3 / −25.5 | 0 / never | **fail** |
| wrist | 0 / 10 | vergence 0.3° | 7.67 / 7.67 | 7.67 / 7.71 | 8.26 / 8.29 | 0 / 8.8 mm | **fail** |
| wrist | 0 / 10 | baseline 10 mm | 40.1 / 39.6 | 40.1 / 40.5 | 43.7 / 43.7 | 0 / 4.4 mm | **fail** |
| wrist | 0 / 10 | baseline −10 mm | 40.2 / 41.5 | 40.2 / 41.5 | −43.8 / −43.9 | 0 / never | **fail** |
| wrist | 0 / 10 | roll 2.5° | 10.1 / 10.8 | 10.1 / 10.8 | −11.3 / −11.5 | 0 / never | **fail** |
| wrist | 0 / 10 | roll −2.5° | 10.3 / 10.3 | 10.3 / 10.6 | 11.5 / 11.5 | 0 / 9.8 mm | **fail** |
| wrist | 0 | glare spots | 2.86 | 2.86 | −0.43 | 0 | **fail** |
| dual | 0 | glare spots | 3.01 | 3.01 | −0.52 | 0 | **fail** |

- No rig with an error passes because of the rule. The dual rig gives the same verdicts for every error in the table.
- All 51 combinations of preset and rig keep their verdict: every one starts at height.
- **The ceiling pair alone does not keep the height during the motion.** It measures the part before the start. While the tool moves, the law holds the height above the assumed table, so the tool sinks by the height of the part. The run fails rightly.
- **Limitation, the height of the part:** a correct wrist rig reaches a part raised by 50 mm, after 9.2 % of the contour. At 55 and 60 mm the tool never moves in height and ends 55 and 60 mm too low, and the run fails. The cause is probably that the tracker ignores a height change of 50 mm or more; that was read in the code and not tested.
- **Limitation, the length of the approach:** a run follows only a part of the contour (about 30 % in E4), so 10 % of the contour can be a third of the way that is followed. The limit also depends on the speed: at 80 mm/s a correct rig needs 10.9 % and fails. The rule stays; an approach segment of its own would replace it.
- **An RMS can also hide an error in the middle of the run.** One run was outside the limit on 21 % of the way, by up to 2.31 mm, and passes with an RMS of 0.79 mm.
- **A run that has to stop** (`e4_occlusion_hold_stop` with the part raised by 10 mm) may stop before the tool can be at height: the view is blocked at 0.8 s and the approach takes 0.9 s. If it stops as asked within the 10 %, the height is not judged. If the tool was at height, the limits hold as elsewhere.

### Known defects that the limit shows

- **Cause, a known defect:** glare moves the measured height by up to 6.4 mm while both eyes agree on the edge (largest error of each of the 30 runs on the fixed scene: 4.3 to 6.4 mm; RMS 2.5 to 3.3 mm). Without the glare spots the same run has 0.12 mm. The test `g2_wrist_stereo_keeps_its_place_across_the_start_of_the_contour` records the defect.
- **In the glare study** (`vg-cli study stereo-glare --seeds 30`) the passes of wrist stereo fall from 30 to 0 of 30 on the fixed scene (`--base-seed 505 --fixed-scene`). On new scenes (`--base-seed 45000`) they fall from 26 to 25 of 30 with the RMS limit, and to 24 with the limit at the end as well. The cross-track errors and the pairs won are the same as before.
- **The end of the run (added after the values were seen):** `e6_prior_guided_acquisition_moved` with wrist stereo had passed with 0.43 mm RMS (limit 0.55 mm) and ended at −3.77 mm, because the height starts to drift in the last 0.2 s. An RMS hides a late error, so the same limit now also holds for the last step. The number is the one written down before; the place where it applies was chosen because of this run. Of the 51 combinations of preset and rig, this is the only one that the second limit changes. The largest other value at the end is 0.52 mm (`e4_specular_glare`, dual stereo, which already fails).
- **Cause of the late drift, a known defect:** in a run of 6 s the height falls to −8.3 mm and then recovers, while the tool passes a straight edge. There is no glare, and both eyes agree. The edge runs parallel to the baseline of the pair within 3°, and such an edge gives no disparity. That this is the reason is likely and not yet shown. The test `g2_a_late_height_error_fails_the_run` records the defect.

## Outline matching of vision-metrology 0.5 (2026-12-25, tier B)

The global proposal and the outline prior use the shape matcher of `vision-metrology`. Runs with the same seed, 0.4.2 → 0.5.0:

| Runs | Pass | Median cross-track RMS (mm) | Mean change of the RMS ± its standard error (mm) |
|---|---:|---:|---:|
| `e6_prior_guided_acquisition_moved`, one camera, 200 seeds | 67 → 67 | 0.2071 → 0.2062 | −0.002 ± 0.021 |
| The same with wrist stereo, 1,000 seeds (110000 to 110999) | 652 → 657 | 0.1176 → 0.1168 | −0.001 ± 0.005 |

- **Both versions are equally good here.** With stereo 47 runs fail only after and 52 only before (sign test p = 0.69). An earlier set of 200 seeds had 136 → 126 passes (p = 0.09); the 1,000 new seeds were run to decide it.
- **Single runs change.** The preset with wrist stereo (seed 601) no longer ends 3.77 mm too low, but at −0.04 mm. It now fails because of its rotation: 4.11° RMS, the limit is 4°. The late loss of height itself is not repaired: it ends more than 3 mm off in 37 → 35 of the 1,000 runs. The test `g2_a_late_height_error_fails_the_run` therefore uses seed 741: the first one from 601 upwards whose run ends more than 3 mm off (−4.21 mm) and has no other failure.
- **The outline prior** (`classical_outline_match:refined`, `vg-cli learned-eval --q1a`) has no failure in either version. The mean RMS is 0.195 → 0.193 mm on the 65 lit scenes and 0.131 → 0.132 mm on the 49 flat ones. One flat scene, `l1_glare_06`, gets worse from 0.377 to 0.438 mm. Without the refinement the mean of the 65 lit scenes falls from 0.382 to 0.336 mm. Nearly all of this comes from three scenes with overlapping parts: `l1_overlap_01` (1.853 → 0.317 mm), `l1_overlap_15` (1.492 → 0.332 mm) and `l1_overlap_03` (0.855 → 0.391 mm). The 36 held-out scenes without overlap get slightly worse: the mean rises from 0.335 to 0.342 mm and the largest p95 from 0.928 to 1.247 mm. The change of the mean is more than the replay test allows (0.02 mm), so the recorded results in `assets/priors/learned/l1_clutter_lit/` were written again by `vg-cli learned-eval`. No other method moves by more than 0.0001 mm, and every count of failures and every gate stays.
- **Presets of the regression set, one run each.** All pass as before. No other E0 to E4 or E6 preset moves by more than 0.002 mm or 0.004°.

  | Preset | Seed | Cross-track RMS (mm) | p95 (mm) | Yaw RMS (deg) | Mean NEES | Recoveries |
  |---|---:|---:|---:|---:|---:|---:|
  | `e4_specular_glare` | 505 | 0.726 → 0.735 | 0.956 → 0.965 | 2.211 → 2.210 | 0.804 → 0.809 | 48 → 47 |
  | `e6_prior_guided_acquisition_moved` | 601 | 0.180 → 0.205 | 0.296 → 0.372 | 3.681 → 3.601 | 1.032 → 0.876 | 0 → 0 |

- **Runs without an image move by rounding only.** `pixel_to_plane` removes the lens distortion in `f64` since 0.5; before it did so in `f32`. The hit on the plane moves by up to 0.00003 mm. In `e0_pbvs_converge`, `e0_line_follow_disturbance`, `e0_calibration_mismatch`, `e0_lost_observation_stop` and `g1_pose_reach_reference` the tool moves by less than 0.000001 mm at any step.
