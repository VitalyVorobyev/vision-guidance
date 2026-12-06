# Implementation Status

Last updated: lit cell sensor model (2026-12-06) — every tier B number re-measured under [ADR 0012](adr/0012-lit-cell-sensor-model.md) with release builds; two gates re-baselined (E4 family yaw 3.0° → 3.5°, E2 hybrid improvement 3.0× → 2.5×); the active-viewpoint and covariance-aware comparisons are no longer claimed (10-seed study). Tier A numbers and the L1 study are unchanged.

## Evidence Level (read this first)

Every number in this file comes from **simulation at tier A (analytical) or tier B (synthetic image)**. The tiers are defined in [ADR 0008](adr/0008-fidelity-vocabulary.md): **A** analytical, **B** synthetic image, **C** physically rendered (not implemented), **R** replayed real (no real data exists), **L** live hardware (not implemented).

- **Learned models have run only offline, in one study, on tier B images.** SAM 3, SAM 2.1 Hiera tiny and DINOv3 ViT-S/16 ran in the Python sidecar on rendered PNG files and wrote frozen prior files that Rust replays (section "L0 / L1" below; [ADR 0010](adr/0010-offline-learned-prior-protocol.md)). Those rows name the model, its weights revision and licence. No learned model is in any closed-loop scenario, and tier B images are far from the images those models were trained on.
- Everywhere else, rows marked *simulated prior* use a coarse boundary that `vg-eval` projects from ground truth and perturbs (3.6 px bias, 3.0 px jitter, 2.2 px wobble; `provider = "truth_perturbed_sim"`). Rows marked *frozen simulated prior* replay that same boundary from `assets/priors/*.json`. They measure the classical refinement stage, not a model.
- **No real or physically rendered image has been processed.** Rows marked *synthetic replay* push tier B rasterised frames through the PNG replay manifest, which is an ingestion format and not a tier.
- **No embedded device has run.** The row marked *contract self-test* compares a desktop log with a perturbed copy of itself.
- Robot motion is kinematic (limits, optional first-order lag); no dynamics or contact.

**Sensor model.** Tier B images are rendered by the lit cell model of [ADR 0012](adr/0012-lit-cell-sensor-model.md) (overhead panel light, finite textured table, 3 mm brushed part with side walls, soft shadow and specular highlight). Every tier B number below was re-measured under it on 2026-12-06 (release builds, seeds as listed); before that change the images used the flat two-level model, and numbers that could not be re-run are labelled "measured under the flat model (before ADR 0012)". The L1 study is pinned to the flat model and was not re-measured. Tier A numbers do not depend on the renderer and were re-run unchanged (E0, G1 reference).

Wall-clock figures: tier B wall times are release-build figures from this re-measurement where a column says "release"; the E0 wall times are from the original debug test builds.

## Crate & Component Matrix

| Component | Status | Notes |
|---|---|---|
| `vg-core` | Implemented (PR #1, PR #5–#9, Phase 3) | Frames/units, `CalibrationBridge` (`to_vm_laser_plane`), `TrueCalibration`/`AssumedCalibration`, `LaserPlaneCalibration`, `LaserJointKind` (`VGroove | LapStep | FilletCorner`), `LocalSurfaceSeamObservation` (groove area/width & spatter rejected count), `ControllerStatus::{Searching, Approaching}`, `RecoveryEventKind::{SeamLocked, OverheadCoarseLocalized, CrossSensorCalibrationFault}`, `TaskCovariance2D`, `RecoveryEvent`, `StepRecord::{profile_3d_world_m, estimated_normal_world, groove_area_mm2, commanded_feed_mm_s, cross_sensor_residual_px}`, `RunSummary::{lock_time_s, cross_sensor_residual_px}`, `DeterministicRng`, `ExperimentLog` schema. |
| `vg-sim` | Implemented (PR #2, PR #3, PR #5, PR #6, PR #9, PR #10, Phase 1, Phase 3) | Incremental UR5e workcell (`etendue`, `new_with_laser`), stateful `ActuatorState`, staged `PipelineLatencyModel`, Markov `BurstDropModel`, tier A variance propagation, tier B `PlanarShape` & `Surface3D` laser rasterizer (`TiltedPlaneSeam`, `CurvedPanelSeam`, `LapJointSeam`, `FilletCornerSeam`, `CurvedVariableGapSeam`) + `LaserRenderHazards` (spatter blobs, ghost streaks) + `SurfaceMesh3D` & `render_surface_overhead_image`, `LaserCalibrationMismatch`, directional `GlareSpot::specular_lobe_rad`. |
| `vg-perception` | Implemented (PR #3, PR #6–#10, G1, Phase 3) | `extract_line_lsd`, `extract_unknown_contour`, `track_local_edge` with glare detection, optical-axis focus table projection & `TaskCovariance2D`, `reacquire` 3-tier recovery, `prior` coarse-prior providers + two-pass refinement (classical Otsu, a truth-perturbed simulation, frozen-file replay; no learned model runs in the crate), and `laser3d` (`LaserSeamTracker` with joint-aware 2D continuity + 15-pt 3D median spatter rejection, unbiased lap-step/fillet/V-groove fitters, camera-facing normal polarity, `localize_surface_from_overhead`, and `check_overhead_stripe_consistency`). L1: `flatten_illumination`, `ShapeDescriptor` and `ShapeSelectOtsuProvider`. G1: `part_pose::measure_part_pose`. |
| `vg-control` | Implemented (PR #2, PR #3, PR #6, PR #7, PR #9, PR #10, G1, Phase 3) | `DlsVelocityResolver`, `PbvsController`, `IbvsController`, `ContourFollowerController` (`UncertaintyPolicy`, `InnovationGate`, Darboux EKF, `ActiveViewpointOptimizer`), 6-DOF `Surface3dController` (`Approaching` / `Searching` / `Tracking` phases, trailing torch look-ahead compensation, adaptive speed from groove area, orthogonal pull-in, polyline seam query), `OpenLoopPathController`, `SafetyMonitor` (with `clear_loss_timer` and `latch_stop`). G1: `GuidanceLaw` trait with four laws (`LookThenMoveController`, `PbvsController`, `IbvsController`, `Hybrid25dController`) and `TargetPoseFilter`. |
| `vg-eval` & `vg-cli` | Implemented (PR #2, PR #3, PR #5–#10, G1, Phase 1–3) | Deterministic runner, E0–E6 scenario families (E6 = prior-guided acquisition; teach-and-repeat is not implemented), `ScenarioCategory` (`Experiment` vs. `RegressionSuite`: `12/14` passing in `vg-cli suite`), `ScenarioConfig::validate()` + editable `surface_3d`/`custom_title`, `AcceptanceGate::max_standoff_rms_mm`, E5 laser suite (11 scenarios across V-groove, lap, fillet, variable-gap adaptive speed, blind search, overhead coarse lock, cross-sensor watchdog, spatter + moving seam, occlusion/disturbance), `vg-cli {list, run [--config], export-config, suite, compare, sweep, replay, e2-suite, e2-hybrid, bench, replay-dataset, diff-embedded}`. G1: `pose_reach` runner & Monte Carlo. L0/L1: `learned_study`. |
| `vg-server`, `web/`, `ml/` | Implemented (PR #4, PR #6–#10, Studio UX overhaul, Phase 2–3, G1 API) | Axum API serving the tracker's actual eye-in-hand frames (`tracker_input`; E0/E1/E2, the E4 open-loop baseline and the external camera are labelled `re_render`), `RunResponse.surface_mesh` & E5 overhead `Surface3D` rendering, `GET /api/scenarios/{slug}/config`, `POST /api/run-config`, `POST /api/preview-scene`, cached frames, LRU run cache, and per-scenario goal/pipeline/gate/category metadata. `@vitavision/*` Guidance Studio: `Studio | Editor | Compare | Trials | Sweep` top-level workspaces; interactive `ScenarioEditor` with 3D surface presets (`tilted_plane`, `curved_panel`, `lap_joint`, `fillet_corner`, `curved_variable_gap`), laser mode/lookahead/adaptive-speed/hazard controls, live debounced `t = 0` 3D (`EditorPreview3D`) & camera previews, JSON import/export, `localStorage` custom saves, and Studio ↔ CLI reproducibility; 3D scene (`SurfaceWorkpiece` + trailing torch indicator) + camera view over timeline dock, compact 2-tab inspector (`Live` + `Setup`), plus optional `uv`-managed Python prior sidecar (`ml/`). |

## Documentation: the book

`book/` is an mdBook (roadmap S2, partial). Written: preface, chapters 1–12, experiments catalogue (all 30 scenarios and the L1 study), references. Chapter 11 (learned perception) describes the L1 study below and quotes the output of `vg-cli learned-eval --priors assets/priors/learned/l1_clutter --split heldout`; its two figures are computed from the committed `results.json` by `book/scripts/make_figures_ch11.py`. Chapters 6–10 and 13 list the disagreements between this file and the code that were found while writing them. Chapters 6–10 add single-run observations and a few extra-seed runs (policy ablation seeds 407–410, active viewpoint seeds 506–509, covariance consistency under glare); each is described with its provenance in the chapter that uses it, and those made with a scratch program are marked as not reproducible by a repository command. Those extra-seed runs were measured under the flat model (before ADR 0012); the book now cites the ten-seed `seed_studies` test for the policy and viewpoint comparisons, and every other tier B figure in it was re-measured under the lit model. The first part added three single-run observations, all reproducible with the commands printed in the book:

- **Camera retreat (tier A, `g1_pose_reach_wide_start`, seed 1004, with the filter):** IBVS backs away to a stand-off error of 134.8 mm at 0.72 s and still succeeds (path 258.6 mm); hybrid 2.5D and PBVS do not retreat (paths 43.6 mm and 30.9 mm). Seed 1109 with IBVS and the filter: part leaves the image, singularity guard (minimum manipulability 0.00004), latched stop 552.7 mm from the goal.
- **Success by start rotation (tier A, `g1_pose_reach_wide_start`, N = 200, base seed 1000):** every failure of IBVS with the filter (30/200) has a start rotation of at least 130°; grouped counts are in book chapter 5.
- **Cause of the 240 ms delay limit (tier B, `g1_pose_reach_nominal`, seed 702, `--delay-ms 240`):** the loop is not unstable. Observation age cycles between 240 ms and about 270 ms around `max_stale_s` = 250 ms, so the law alternates between tracking (233 of 500 steps) and hold (267), and ends 47.7 mm (IBVS) or 49.1 mm (PBVS) from the goal. At 320 ms every observation is stale and the law stops after 0.5 s. One seed only.

Build: `mdbook build book` (`mdbook` 0.4.52, `mdbook-katex` 0.9.4; `mdbook-linkcheck` 0.7.7 for the link check). The rendered pages were checked in a browser for math, figures and tables. CI job `book` builds the book and the demos and runs the parity check; the Pages workflow publishes it at <https://vitalyvorobyev.github.io/vision-guidance/>.

### Live demos (WebAssembly)

Two demos run the workspace's Rust code in the reader's browser ([ADR 0011](adr/0011-wasm-demo-boundary.md)); both are tier A.

| Demo | Chapter | What runs |
|---|---|---|
| Guidance laws on one situation | 5, "Try it: the laws side by side" | `vg_eval::run_pose_reach` on `g1_pose_reach_reference` with adjustable pixel noise, hand-eye stand-off error, delay, start box, seed, laws and pose filter; error curves, stand-off curve, image-plane feature tracks, outcome table, and a convergence-basin scatter over N seeds (`1000 + k`) |
| Damped least squares near a singularity | 3, "Live: the accuracy against joint-speed trade" | `DlsVelocityResolver::resolve` and `DlsConfig::damping` along a joint sweep of the UR5e through the elbow or the wrist singularity, with sliders for `lambda_min`, `lambda_max`, `w0` and the joint speed limit |

- **Feasibility:** all library crates compile to `wasm32-unknown-unknown` with the pinned upstream revisions; no upstream change was needed. Two changes to existing crates, neither affecting native results: `vg-eval::pose_reach` reads wall time through a `WallClock` that reports `0.0` on wasm (`Instant::now()` panics there), and the damping schedule is now the public `DlsConfig::damping`, called by `resolve`. Four `vg-cli run … --out` logs (`g1_pose_reach_reference --law ibvs`, `g1_pose_reach_wide_start --seed 1109 --law ibvs --estimator`, `g1_pose_reach_calib_mismatch --law pbvs`, `e0_pbvs_converge`) are identical before and after the change apart from the wall-clock fields.
- **Size:** `vg_wasm_bg.wasm` 965 557 bytes, 395 567 bytes with `gzip -9` (wasm-pack 0.15.1, wasm-bindgen 0.2.130, `-Os`).
- **Parity (native aarch64-apple-darwin against wasm32 under Node 24):** 14 cases, 87 809 numbers, 54 450 bit-identical; largest difference 9.1e-7 relative to max(1, |value|) (tolerance 1e-4), 1.5e-5 px for the `f32` feature pixels (tolerance 1e-4 px), 1.9e-6 relative for the ill-conditioned undamped joint rates (tolerance 1e-3). All booleans, counts and statuses identical. Not bit-identical because the two `libm` implementations round differently.
- **Agreement with the CLI (checked once by hand):** the demo's batch of 50 on the wide start box without the filter gave 50, 45, 20 and 12 successes for look-then-move, PBVS, IBVS and hybrid 2.5D, the same as `vg-cli pose-reach-mc g1_pose_reach_wide_start --trials 50 --estimator off`; IBVS at seed 701 with 240 ms delay ends at 0.795 mm in both.
- **Speed (Chromium via Playwright on the development machine, book served from localhost):** demo ready 70–80 ms after scrolling into view (chapter 5; 31–37 ms chapter 3), one 5 s run 6–7 ms, four laws 21 ms (44–52 ms for the very first four, which include warm-up), a batch of 200 runs of 8 s simulated time 1.5 s; a 240-posture DLS sweep 7 ms.
- **Looked at, not tested automatically:** both demos in the light and navy themes at 1280 px and 400 px width; presets, sliders, law and filter switches, seed field by keyboard, batch run. A 3 mm stand-off error at seed 701 with 0.05 px noise (the preset) ends at 3.01 mm (look-then-move) and 3.00 mm (PBVS) while IBVS and hybrid 2.5D end within tolerance (0.41 mm and 0.38 mm); with the pose filter all three closed-loop laws end at 3.00 mm. With the reference noise of 0.15 px the same case gives 3.01, 3.00, 0.92 and 1.00 mm: the unfiltered image-based laws are noise-limited near the tolerance, as in the tier A table of book chapter 5. The arrow keys inside a demo move its sliders and no longer turn the page (mdBook binds them at document level).
- **Not done:** no demo for tier B (rendering and perception are not exposed); no third demo; demos were not tried in Firefox or Safari (backlog C3).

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

### E1, E2, E4 — Tier B, synthetic image (lit cell, ADR 0012; `edge_sigma = 0.24 mm`, `noise_std = 2.0 DN`)

| Scenario / Case | Tier | Seed | Sim / Wall (release) | Cross-track / Boundary RMS (mm) | Yaw RMS (deg) | Notes |
|---|---|---|---|---|---|---|
| `e1_external_line_open_loop` | B | 201 | 2.79 s / 54 ms | 0.039 / max 0.171 | 0.006 | LSD line -> `pixel_to_plane` -> open-loop path |
| `e2_unknown_contour_suite` (`kidney`) | B | 202 | — | 0.047 (vs 0.349 stair) | — | `max 0.135 mm`, large-offset `Fold` detected |
| `e2_unknown_contour_suite` (`bracket_l`) | B | 202 | — | 0.053 (vs 0.371 stair) | — | `max 0.205 mm`, concave L-corner tracked |
| `e2_unknown_contour_suite` (`plate_with_hole`) | B | 202 | — | 0.053 (vs 0.374 stair) | — | `max 0.169 mm`, `holes_detected = 1` |
| `e2_unknown_contour_suite` (`plate_with_distractor`) | B | 202 | — | 0.056 (vs 0.366 stair) | — | `max 0.150 mm`, `distractors_ignored = 1`; the large-offset test reports no defect for this shape (`fold_detected=false`) and the suite still passes, because that flag is not part of its criterion |
| `e2_unknown_contour_suite` (`vg-cli run`, robot follows the kidney outline open-loop) | B | 202 | 0.99 s / 66 ms | 0.552 / max 0.711 | 6.074 | **`success=false`: yaw RMS 6.074° > gate 4.0°** (cross-track passes its 1.0 mm gate). The four rows above come from `vg-cli e2-suite`, which scores extraction only |
| `e4_eye_in_hand_contour_follow` (Closed-Loop) | B | 401 | 4.49 s / 0.92 s | 0.476 / max 2.747 | 3.043 | Unseen `Kidney`, `20 Hz` `EdgeTracker`, `4.5 mm / 2 deg` step shift; `final 0.236 mm`, **3.05×** lower RMS than open-loop (`vg-cli compare`) |
| `e4_open_loop_baseline` | B | 401 | 4.49 s / 66 ms | 1.449 / max 3.292 | 3.364 | Same disturbance without live feedback (`final 3.292 mm`). Fails the inherited cross-track gate (1.449 > 1.0 mm); its yaw 3.364° is inside the re-baselined 3.5° gate (it failed the old 3.0° gate) |
| `e4_occlusion_hold_stop` | B | 403 | 2.49 s / 0.38 s | 0.214 / max 0.240 | 2.277 | Full-frame occlusion triggers `Hold` (0.82 s) -> latched `Stopped` (1.32 s) |

Under the flat model (before ADR 0012) the same rows were: E1 0.044 / 0.179 mm; E2 refined boundary 0.028 / 0.042 / 0.036 / 0.039 mm; E2 run 0.543 mm, yaw 6.065°; E4 0.485 / 2.745 mm, yaw 2.938°, 3.02× better than open loop (1.466 mm). The lit images move the refined E2 boundaries by 0.01–0.02 mm (still about 1/15 of a pixel) and the E4 yaw RMS from just under to just over 3.0°.

**E4 yaw gate re-baselined (3.0° → 3.5°).** The old 3.0° gate sat on the measured value: over ten seeds (`cargo test --release -p vg-eval --test seed_studies -- --ignored --nocapture`, about 3 minutes) the E4 yaw RMS averaged 2.96° (maximum 2.98°) under the flat model and 3.05° (maximum 3.06°) under the lit one, so the single-seed pass by 0.06° was not a margin. All E4-family scenarios that inherited 3.0° now carry 3.5° ([ADR 0012](adr/0012-lit-cell-sensor-model.md); before / after values in [`docs/BACKLOG.md`](../BACKLOG.md), "Re-baselined gates").

**E4 under added delay** (`vg-cli sweep e4_eye_in_hand_contour_follow --delays-ms 0,40,80,120,160,200,240,280`; tier B, seed 401, one run per delay, no estimator; about 0.9 s wall per run, release). The scenario's own delay is 15 ms, at which it passes with a yaw RMS of 3.043° against the 3.5° gate.

| Delay (ms) | 0 | 40 | 80 | 120 | 160 | 200 | 240 | 280 |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| Cross-track RMS (mm) | 0.428 | 0.539 | 0.630 | 0.717 | 0.792 | 0.881 | 1.258 | 2.914 |
| Yaw RMS (deg) | 2.345 | 3.439 | 4.045 | 4.641 | 5.187 | 5.844 | 15.681 | 0.372 |
| `success` | true | true | false | false | false | false | false | false |

From 80 ms on the run fails its **yaw** gate (3.5°; at 40 ms it passes by 0.06°) while cross-track stays inside 1.0 mm up to 200 ms. At 240 ms the observation age straddles `max_stale_s` and the controller alternates between tracking and hold; at 280 ms every observation is stale and the controller stops (the small yaw value belongs to a stopped robot). Under the flat model the yaw RMS was 2.317° at 0 ms and 3.346° at 40 ms, and the run failed the old 3.0° gate from 40 ms on.

### PR #5 Perturbation Baselines (`vg-cli bench --tier all --seeds 3 --base-seed 500`, release build, 3 seeds per row)

Three seeds are enough for regression tracking, not for a success-rate claim. "Bench tier" is the perturbation set of the benchmark, unrelated to the evidence tier.

| Bench tier | Scenario | Tier | Mean CT RMS (mm) | Worst Max (mm) | Mean Yaw RMS (deg) | Mean Jerk (rad/s^3) | Coverage | Recoveries |
|---|---|---|---|---:|---:|---:|---:|---:|
| `Nominal` | `e0_line_follow_disturbance` | A | 1.342 | 5.218 | 0.744 | 93.36 | 99.4% | 3 |
| `Nominal` | `e4_eye_in_hand_contour_follow` | B | 0.476 | 2.751 | 3.053 | 466.83 | 99.6% | 3 |
| `Photometric` | `e4_harsh_photometric` | B | 0.472 | 2.838 | 2.951 | 484.88 | 99.6% | 3 |
| `Timing` | `e4_servo_lag_burst_loss` | B | 0.616 | 3.148 | 2.354 | 583.11 | 88.9% | 20 |

The tier A row is identical to the flat-model run, as it must be. All rows pass 3/3 (the bench applies each scenario's own gate; the E4 rows now carry the 3.5° yaw gate, with a nominal mean yaw of 3.053°, at least one of the three seeds would have failed the old 3.0°). Bench wall time per three-seed row (release): 4 ms (tier A), 2.8 s, 8.8 s, 2.7 s. Under the flat model the three tier B rows were 0.484 / 0.490 / 0.617 mm mean cross-track RMS.

### PR #6 Uncertainty Propagation & Glare Ablation (tier B, synthetic image)

| Case / Policy | Calibration Mismatch | Seed | Cross-track RMS / Max (mm) | Jerk RMS (rad/s^3) | Mean NEES | 95% Unc Coverage | Notes |
|---|---|---|---|---:|---:|---:|---|
| `e4_eye_in_hand_contour_follow` | None | 401 | 0.476 / 2.747 | — | 0.031 | 100.0% | Variance is far too conservative (a calibrated estimate has NEES ≈ 1) |
| `e4_eye_in_hand_contour_follow` | `0.25 mm / 0.15 deg` | 401 | — | — | 0.181 | 100.0% | Still conservative (NEES ≈ 0.2, coverage 100 % instead of 95 %) |
| `e4_uncertainty_ablation` (`Nominal`) | None | 406 | 0.188 / 0.434 | 473.7 | — | — | Glare + low contrast without covariance modulation |
| `e4_uncertainty_ablation` (`Heuristic`) | None | 406 | 0.134 / 0.230 | 459.7 | — | — | Holds on raw `support < 0.72` or `rms > 1.8 px` |
| `e4_uncertainty_ablation` (`CovarianceAware`) | None | 406 | 0.192 / 0.444 | 470.0 | 0.089 | 100.0% | 0.004 mm **worse** than `Nominal` on this seed; no benefit over ten seeds (below) |
| `e4_harsh_photometric` | None | 404 | 0.474 / 2.823 | — | 0.078 | 100.0% | Conservative |
| `e4_active_glare_avoidance` (active view) | None | 505 | 0.773 / 1.216 | — | **1.794** | **66.9%** | **Overconfident.** Lateral perception error over the 76 distinct frames: RMS 0.634 mm, mean −0.489 mm, while the reported sigma stays at 0.340–0.351 mm |
| `e3_multirate_occlusion_recovery` | None | 303 | 2.414 / 7.387 | — | **4.155** | 98.3% | Mean NEES above 1: large errors around the part jump |
| `e0_calibration_mismatch` (tier A) | `3 mm / 1.5 deg` | 104 | 3.281 / 3.325 | — | **102.1** | **0.0%** | A hand-eye error far larger than its prior (0.34 mm) is not covered at all (unchanged: tier A) |

How to reproduce the NEES and coverage columns: the first two rows and the three ablation cross-track figures are printed by `cargo test --release -p vg-eval --test uncertainty_control -- --nocapture`; every other row is `nees_mean` and `uncertainty_coverage_95_pct` in the summary of the log written by `vg-cli run <scenario> --out log.json` (one run each, seeds as listed). NEES is accumulated per control step (each camera frame counted for every step it is in use) and the coverage is lateral only. The per-frame error figures are `perception_lat_err_mm` and `sigma_lat_mm` of the logged observations, each camera frame (`seq`) counted once.

Under the flat model (before ADR 0012) the same rows were: E4 NEES 0.018, mismatch 0.221; ablation nominal / heuristic / covariance-aware 0.267 / 0.131 / 0.252 mm; harsh 0.492 mm, NEES 0.020; active glare 0.778 mm, NEES 4.252, coverage 63.5 % (error RMS 0.886 mm, mean −0.598 mm); E3 multirate NEES 4.122.

Corrections to the reading of this table:

- **The covariance is not calibrated in either direction.** It is conservative on clean scenes (NEES 0.031–0.18) and overconfident where the edge is displaced by glare or the calibration error exceeds its prior (NEES 1.8–102, coverage 66.9 % and 0 %). The reported lateral sigma is 0.3407–0.3408 mm on every frame of `e4_eye_in_hand_contour_follow`: it is almost entirely the constant calibration term.
- **The lit images add a small lateral bias on the clean E4 scene.** Over the 90 frames of `e4_eye_in_hand_contour_follow` (seed 401) the lateral perception error has RMS 0.067 mm, mean +0.062 mm, maximum 0.092 mm (flat model: RMS 0.041 mm, maximum 0.071 mm). The error is now mostly a constant offset rather than scatter; its cause (side wall, shadow or highlight shifting the detected edge) has not been isolated. It is far inside the reported sigma.
- **The ablation is confounded.** The runner switches the tracker's glare-station rejection off for the `Nominal` policy only (`reject_glare_stations = policy != Nominal` in `image_runner.rs`), so that row differs from the other two in perception as well as in control.
- **The heuristic row is not comparable on throughput.** Measured under the flat model (before ADR 0012), from a scratch program that called `run_scenario` with the policy changed (not reproducible with a repository command; the test prints only the RMS figures): the heuristic policy commanded `Hold` on 300 of 450 steps and ended at `final_progress_frac` 0.096, against 0.284 (nominal) and 0.273 (covariance-aware). Under the lit model the CLI log of the covariance-aware run gives 0.278; the heuristic figures were not re-measured.
- **The covariance-aware policy shows no benefit over nominal (claim withdrawn).** `cargo test --release -p vg-eval --test seed_studies -- --ignored --nocapture` runs ten seeds (`seed + k·7919`, k = 0…9) of both policies under both shading models: covariance-aware has the lower cross-track RMS in 5/10 seeds under the flat model (mean margin −0.010 mm) and 6/10 under the lit model (mean margin +0.003 mm). That is chance level; the single-seed margin of 0.015 mm reported earlier was seed luck. The test no longer asserts a winner ([ADR 0012](adr/0012-lit-cell-sensor-model.md); backlog F18).
- **Fixed-view figures under glare** (NEES 2.04, coverage 59.0 %, error RMS 0.686 mm for `e4_active_glare_avoidance` with the active view switched off) were measured under the flat model (before ADR 0012) with that scratch program and were not re-measured.

### PR #7 E3 Dynamic Tracking & Multirate Recovery (tier B, synthetic image)

| Scenario | Variant / Perturbation | Seed | Cross-track RMS (mm) | Yaw RMS (deg) | Notes |
|---|---|---:|---:|---:|---|
| `e3_dynamic_constant_velocity` | Delayed Baseline (no EKF, 40 ms delay) | 301 | 0.876 | 0.73 | Type-1 velocity lag on moving/rotating Kidney |
| `e3_dynamic_constant_velocity` | **Darboux EKF Delay Comp** (`use_ekf_delay_comp`) | 301 | **0.140** | **0.72** | **6.26× lower CT RMS** than uncompensated delayed feedback (flat model: 0.142 vs 0.900 mm, 6.34×) |
| `e3_dynamic_sinusoidal` | Sinusoidal (`6.5 mm @ 0.35 Hz`, `35±8 ms` delay) | 302 | 0.353 | 2.80 | Tracks oscillating workpiece within gate |
| `e3_multirate_occlusion_recovery` | `0.5 s` occlusion + `7.5/3.5 mm` jump + `4 Hz` `ShapeMatcher` | 303 | 2.414 | 3.05 | Gate 2.5 mm / 4.0°. `recovery_count = 4`, `accepted_tier3 = 2` (at 1.09 s, shift 0.1 mm, and 1.34 s, shift 6.8 mm), mean recovery `0.128 s`. See the notes below the table |
| `e3_false_proposal_rejection` | 3 adversarial `+28/-22 mm, +25 deg` global proposals | 304 | 0.477 | 2.32 | `rejected = 3/3`, **`false_recovery_count = 0`** (the gate now fails if this is ever non-zero) |

Wall time per run (release): 1.1–1.3 s for 4.0–4.5 s simulated. The cross-track figures moved by at most 0.024 mm from the flat model; the E3 test (`cargo test --release -p vg-eval --test e3_dynamic -- --nocapture`) prints the first and last two rows.

Notes on the recovery rows (from the logs written by `vg-cli run <scenario> --out log.json`; tier B, one run each):

- **Both accepted tier-3 proposals in `e3_multirate_occlusion_recovery` were verified against a frame from before the part jump.** The occlusion lasts 0.85–1.35 s and the jump is at 1.05 s; both acceptances (1.09 s, 1.34 s) fall inside the occlusion. The gate needs an eye-in-hand image and the runner gives it the last *unoccluded* one (`latest_unoccluded_eih`), taken before 0.85 s; the accepted observation is stamped with the current time. The run ends 0.021 mm from the edge, but the scenario does not show that the gate checked a proposal against the live image.
- **`recovery_count` counts every transition from an unusable to a usable observation**, including the first frame after start-up. It is 1 in every undisturbed image scenario, 20 over the three bench seeds of `e4_servo_lag_burst_loss` (one per burst of dropped frames) and 26 in `e4_active_glare_avoidance` (19 under the flat model). It is not a count of recoveries from loss of the target.
- **Recovery tier 2 (local re-registration) does not fire in either E3 recovery scenario.** It fires in one scenario of the repository, `e4_active_glare_avoidance`: 25 `tier2_local_recovered` events (seed 505; 18 under the flat model). No run compares tracking with and without it. (An earlier note in the book said tier 2 fired in no scenario; that was wrong and is corrected.)
- `e3_false_proposal_rejection`: rejections at 0.99 s (distance test, 28.6 mm > 24 mm) and at 1.89 s and 2.78 s (local tracker check); one genuine proposal accepted at 2.34 s (shift 3.8 mm). The injected proposal is 36 mm and 25° from the truth; a false proposal close to a real edge is not tested.

### PR #8 E2 Coarse-Prior Refinement Ablation & E6 Prior-Guided Acquisition (tier B, synthetic image)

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

Commands: `vg-cli e2-hybrid --seed 203` (the five E2 rows; the yaw figure is `vg-cli run e2_hybrid_textured_ablation`), `vg-cli run <e6 scenario>`; release, 0.08 s (E2 run) and 0.5 s (each E6 run) wall. The frozen prior files under `assets/priors/` are unchanged: the simulated prior is projected from ground truth and does not depend on the image. The E2 hybrid yaw RMS of 2.955° is 0.045° inside its 3.0° gate. Under the flat model E6 gave 0.152 / 0.212 mm and yaw 3.10° / 3.52°.

### PR #9 & Phase 3 E5 Calibrated 3D Laser-Stripe Surface & Spatial Seam Following (tier B, synthetic image)

| Scenario | Seed | 3D Pos RMS (mm) | Cross-Track RMS (mm) | Standoff RMS (mm) | Normal Err RMS (deg) | Flips / Notes |
|---|---:|---:|---:|---:|---:|---|
| `e5_tilted_plane_laser` | 501 | **0.039** | 0.010 | 0.037 | **0.01** | `9/-10 deg` tilted V-groove plane, **0 normal flips** (`success=true`, `wall=182.43 ms`) |
| `e5_curved_surface_seam` | 502 | **0.379** | 0.011 | 0.379 | **1.62** | `R = 280 mm` cylindrical panel + `8 deg` roll, **0 normal flips** (`success=true`, `wall=197.46 ms`) |
| `e5_laser_calib_mismatch` | 503 | 18.332 | 3.507 | 17.993 | 0.203 (yaw) | Stand-off bias under `1.5 deg / 2.2 mm` laser-sheet mismatch. Fails the 1.0 mm `max_standoff_rms_mm` gate (`H20`: `success=false`, `standoff_rms_mm 17.993 > gate 1.000`, `wall=175.38 ms`) |
| `e5_grazing_ray_guard` | 504 | — | — | — | — | `rejected = 9650`. **The run never tracks:** no valid observation at any of the 250 steps, `Hold` from step 0, latched `Stopped` at 0.50 s (`success=true`, `wall=132.52 ms`; `135.1 ms` in `vg-cli suite`) |
| `e5_lap_joint_laser` | 506 | **0.074** | 0.061 | 0.042 | **0.02** | `3.2 mm` lap-step edge with demeaned outer-flank plateau slope fit, **0 normal flips** (`success=true`, `wall=187.93 ms`) |
| `e5_fillet_corner_laser` | 507 | **0.027** | 0.023 | 0.015 | **0.01** | `95 deg` T-fillet corner with two-line OLS hinge & bisector normal, **0 normal flips** (`success=true`, `wall=188.36 ms`) |
| `e5_variable_gap_adaptive_speed` | 508 | **1.327** | 1.326 | 0.054 | **0.02** | `2.0–5.5 mm` V-groove with trailing torch look-ahead & adaptive feed modulation, **0 normal flips** (`success=true`, `wall=237.71 ms`) |
| `e5_blind_search_and_lock` | 509 | — | 0.675 | 0.089 | 0.07 | Wrist-only raster search from `[0, 92 mm, 10°, 6°]` offset; `SeamLocked` at **`0.97 s`** (`coverage=95.9%`, `success=true`, `wall=294.48 ms`) |
| `e5_overhead_guided_laser_lock` | 510 | — | 0.381 | 0.031 | 0.11 | Shifted `[50, -78 mm, 8°]` seam outside wrist FOV; overhead PCA coarse approach → `SeamLocked` at **`1.12 s`** (`coverage=95.1%`, `success=true`, `wall=255.17 ms`) |
| `e5_cross_sensor_calib_watchdog` | 511 | — | 0.074 | 4.405 | 0.024 (yaw) | `1.5° / 2.2 mm` laser fault detected against overhead stripe projection: median residual **`5.24 px`**, latches `Stopped` (`CrossSensorCalibrationFault`, `success=true`, `wall=340.96 ms`). Negative control on nominal cell: **`0.39 px`** |
| `e5_spatter_and_moving_seam` | 512 | — | 1.396 | 0.467 | 1.232 (yaw) | `R = 320 mm` seam with moving conveyor disturbance, burst spatter (`887` blobs rejected) & ghost reflection (`success=true`, `wall=195.19 ms`; passes in `vg-cli suite`) |

Measured on 2026-12-06 via release `vg-cli run <scenario>` (`Regression suite`: **`12/14 passed`** in `vg-cli suite`) and `cargo test --release -p vg-eval --test e5_laser -- --nocapture` (0.85 s wall for all 6 integration tests).

### PR #10 Active Viewpoint, Replay Ingestion Path & Log Comparison Contract

| Scenario / Check | Tier | Kind of evidence | Seed | Cross-Track RMS (mm) | Result | Notes |
|---|---|---|---:|---:|---:|---|
| `e4_active_glare_avoidance` (fixed view) | B | closed-loop simulation | 505 | 0.723 | quality `0.422` | Fixed perpendicular view under directional specular lobes (`360 DN` peak). Renamed from `e5_active_glare_avoidance`: it is a planar E4 run, not a laser run |
| `e4_active_glare_avoidance` (active view) | B | closed-loop simulation | 505 | 0.773 | quality `0.438` | Camera tilt is meant to move the glare lobe off the edge. On this seed it is **0.050 mm worse** than the fixed view (flat model: 0.034 mm better). No advantage over ten seeds (below) |
| Replay of `e4_eye_in_hand_contour_follow` frames (15 PNG) | B | **synthetic replay** (ingestion-path test) | 401 | 0.179 | `15/15` usable | Tier B rasterised frames written and re-read through `ReplayDatasetManifest`. Open-loop for the robot. No tier C or tier R data exists |
| Log comparison (`compare_desktop_vs_device`) | — | **contract self-test** | — | — | accepts small / rejects large differences | Desktop log vs a hand-perturbed copy of itself. Not device parity: no embedded run exists. Compares lateral observation, sigma, **linear** twist and statuses only |

Command: `cargo test --release -p vg-eval --test active_view_and_replay -- --nocapture` (fixed vs active, replay); 2.5 s wall for the active run (release). Flat-model values: fixed 0.812, active 0.778 mm, replay 0.187 mm.

**The active-viewpoint advantage is not supported (claim withdrawn).** `cargo test --release -p vg-eval --test seed_studies -- --ignored --nocapture` runs the fixed and the active view on ten seeds (`seed + k·7919`, k = 0…9) under both shading models: the active view has the lower cross-track RMS in 6/10 seeds under the flat model (mean margin 0.085 mm) and in 1/10 under the lit model (mean margin −0.068 mm, that is, the fixed view is better on average). The earlier single-seed margin (0.034 mm) and the book's extra seeds 506–509 were seed luck, or an effect too small and scene-specific to show. The test no longer asserts a winner ([ADR 0012](adr/0012-lit-cell-sensor-model.md); backlog F17).

### G1 Pose Reach with Guidance-Law Comparison (tiers A and B)

Task, laws, estimator and metric definitions: [ADR 0009](adr/0009-pose-reach-and-guidance-law-interface.md). Every table below is the unedited output of `cargo run --release -p vg-cli -- pose-reach-mc <scenario> --trials N` (tier B tables re-measured under the lit cell model of ADR 0012; the tier A reference table was re-run and is identical) (base seed 1000; trial `k` uses seed `1000 + k` for every law, so all rows of a table share the same part poses and start poses). Tolerance 1.0 mm / 0.5°. Part pose uniform in ±30 mm, ±30°; start offset from the goal ±35 mm lateral, 0 to +60 mm stand-off, ±25° about the optical axis, ±6° tilt (wide-start scenario: ±60 mm, −40 to +120 mm, ±170°, ±12°), conditioned on the part being fully in view. Run length 5 s (wide start: 8 s), `dt = 0.01 s`, 25 Hz camera.

Column meanings: *FOV exit* — trials in which a model point left the true image at any step; *Obs loss* — trials with at least one frame that gave no usable measurement; *Sat. steps* — mean share of steps on which a joint limit clipped the command (every run saturates acceleration briefly at the start); *Sing. guard* — trials in which the singularity guard acted; *Stopped* — trials ending in a latched safety stop. "+ estimator" is the target pose filter with delay compensation; it does not apply to look-then-move.

**Tier A reference** — exact projected model points + independent 0.15 px noise per point, N = 200. Scenario `g1_pose_reach_reference`. Perturbations: pixel noise 0.15 px; hand-eye error [0.0, 0.0, 0.0] mm / 0.0 deg; delay 0 ms ± 0 ms; camera 25 Hz. Wall time 0.5 s for 1400 runs of 5.0 s simulated time each.

| Law | Success | Pos err p50 / p95 (mm) | Rot err p50 / p95 (deg) | Converge p50 / p95 (s) | FOV exit | Obs loss | Sat. steps | Sing. guard | Stopped | Path (mm) | Peak (mm/s) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| Look-then-move | 200/200 (100%) | 0.045 / 0.094 | 0.036 / 0.095 | 1.58 / 1.73 | 0/200 | 0/200 | 3.2% | 0/200 | 0/200 | 43.8 | 99.8 |
| PBVS | 200/200 (100%) | 0.009 / 0.018 | 0.007 / 0.021 | 1.58 / 1.72 | 0/200 | 0/200 | 3.2% | 0/200 | 0/200 | 44.0 | 99.8 |
| PBVS + estimator | 200/200 (100%) | 0.009 / 0.018 | 0.007 / 0.021 | 1.58 / 1.72 | 0/200 | 0/200 | 3.2% | 0/200 | 0/200 | 43.9 | 99.8 |
| IBVS | 112/200 (56%) | 0.900 / 1.842 | 0.176 / 0.359 | 4.76 / 4.98 | 0/200 | 0/200 | 35.0% | 0/200 | 0/200 | 83.5 | 93.7 |
| IBVS + estimator | 200/200 (100%) | 0.009 / 0.018 | 0.007 / 0.021 | 1.64 / 1.85 | 0/200 | 0/200 | 3.3% | 0/200 | 0/200 | 44.8 | 88.2 |
| Hybrid 2.5D | 66/200 (33%) | 1.258 / 2.541 | 0.223 / 0.481 | 4.89 / 4.99 | 0/200 | 0/200 | 49.1% | 0/200 | 0/200 | 98.4 | 113.7 |
| Hybrid 2.5D + estimator | 200/200 (100%) | 0.009 / 0.018 | 0.007 / 0.021 | 1.56 / 1.70 | 0/200 | 0/200 | 3.2% | 0/200 | 0/200 | 44.2 | 107.0 |

Result: with independently noisy points the unfiltered image-space laws are noise-limited near the 1 mm tolerance (IBVS 56 %, hybrid 33 %) and saturate acceleration on 35–49 % of steps; the weakly observable tilt/translation direction turns pixel noise into millimetres at a 0.30 m stand-off. PBVS constrains the pose to the table plane and is not affected. Re-projecting a filtered planar pose removes the effect for IBVS and the hybrid law (200/200).

**Tier A wide start box** — same observations, much larger start offsets, N = 200. Scenario `g1_pose_reach_wide_start`. Perturbations: pixel noise 0.15 px; hand-eye error [0.0, 0.0, 0.0] mm / 0.0 deg; delay 0 ms ± 0 ms; camera 25 Hz. Wall time 0.7 s for 1400 runs of 8.0 s simulated time each.

| Law | Success | Pos err p50 / p95 (mm) | Rot err p50 / p95 (deg) | Converge p50 / p95 (s) | FOV exit | Obs loss | Sat. steps | Sing. guard | Stopped | Path (mm) | Peak (mm/s) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| Look-then-move | 200/200 (100%) | 0.045 / 0.104 | 0.041 / 0.114 | 2.49 / 3.35 | 10/200 | 18/200 | 11.3% | 0/200 | 0/200 | 78.6 | 97.4 |
| PBVS | 184/200 (92%) | 0.010 / 26.581 | 0.008 / 38.370 | 2.41 / 3.30 | 16/200 | 18/200 | 11.0% | 0/200 | 16/200 | 75.8 | 97.5 |
| PBVS + estimator | 192/200 (96%) | 0.009 / 0.021 | 0.006 / 0.025 | 2.45 / 3.33 | 10/200 | 18/200 | 11.2% | 0/200 | 8/200 | 77.2 | 97.5 |
| IBVS | 101/200 (50%) | 0.988 / 533.146 | 0.185 / 133.210 | 7.81 / 7.99 | 37/200 | 37/200 | 37.7% | 43/200 | 36/200 | 364.3 | 293.3 |
| IBVS + estimator | 170/200 (85%) | 0.010 / 542.931 | 0.008 / 127.778 | 2.70 / 4.98 | 35/200 | 36/200 | 12.8% | 41/200 | 29/200 | 324.6 | 284.1 |
| Hybrid 2.5D | 65/200 (32%) | 1.258 / 2.476 | 0.231 / 0.450 | 7.92 / 7.99 | 0/200 | 4/200 | 52.6% | 0/200 | 1/200 | 174.0 | 121.3 |
| Hybrid 2.5D + estimator | 200/200 (100%) | 0.009 / 0.018 | 0.006 / 0.019 | 2.49 / 3.34 | 1/200 | 4/200 | 10.9% | 0/200 | 0/200 | 88.9 | 114.8 |

Result: IBVS fails on large rotations about the optical axis — the camera retreats along the axis, the part leaves the image, the singularity guard acts and the law stops (failed trials end hundreds of millimetres away). PBVS loses the part on its straight Cartesian path in 16/200 trials and stops. The hybrid law never reaches the singularity guard and stops in 1/200 trials without the filter and 0/200 with it; with the filter it succeeds on 200/200, without it it is noise-limited as in the reference scenario. Look-then-move succeeds on 200/200: it needs only its first image. Its success here depends on perfect assumed calibration.

**Tier B nominal** — part pose measured from rendered images, no calibration error, N = 50. Scenario `g1_pose_reach_nominal`. Perturbations: image noise 2.0 DN; hand-eye error [0.0, 0.0, 0.0] mm / 0.0 deg; delay 0 ms ± 0 ms; camera 25 Hz. Wall time 70.7 s for 350 runs of 5.0 s simulated time each (flat model: 38.6 s).

| Law | Success | Pos err p50 / p95 (mm) | Rot err p50 / p95 (deg) | Converge p50 / p95 (s) | FOV exit | Obs loss | Sat. steps | Sing. guard | Stopped | Path (mm) | Peak (mm/s) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| Look-then-move | 50/50 (100%) | 0.019 / 0.033 | 0.005 / 0.022 | 1.57 / 1.68 | 0/50 | 0/50 | 3.1% | 0/50 | 0/50 | 45.2 | 103.7 |
| PBVS | 50/50 (100%) | 0.027 / 0.033 | 0.020 / 0.022 | 1.57 / 1.68 | 0/50 | 0/50 | 3.1% | 0/50 | 0/50 | 45.2 | 103.7 |
| PBVS + estimator | 50/50 (100%) | 0.027 / 0.033 | 0.020 / 0.022 | 1.57 / 1.68 | 0/50 | 0/50 | 3.1% | 0/50 | 0/50 | 45.2 | 103.7 |
| IBVS | 50/50 (100%) | 0.333 / 0.342 | 0.014 / 0.016 | 1.47 / 1.63 | 0/50 | 0/50 | 4.6% | 0/50 | 0/50 | 46.3 | 92.0 |
| IBVS + estimator | 50/50 (100%) | 0.027 / 0.033 | 0.020 / 0.022 | 1.65 / 1.83 | 0/50 | 0/50 | 3.2% | 0/50 | 0/50 | 45.9 | 88.7 |
| Hybrid 2.5D | 50/50 (100%) | 0.333 / 0.342 | 0.014 / 0.016 | 1.42 / 1.60 | 0/50 | 0/50 | 4.3% | 0/50 | 0/50 | 45.9 | 115.5 |
| Hybrid 2.5D + estimator | 50/50 (100%) | 0.027 / 0.033 | 0.020 / 0.022 | 1.55 / 1.68 | 0/50 | 0/50 | 3.1% | 0/50 | 0/50 | 45.4 | 110.3 |

Result: every law succeeds on every trial. Final errors are small and nearly identical across trials because they are the deterministic bias of the measurement at the goal view: 0.027 mm for the rigid pose, 0.33 mm for the similarity features used by unfiltered IBVS and hybrid (flat model: 0.025 mm and 0.14 mm). The similarity-feature bias more than doubled under the lit model; its source (apparent size of a part with side walls and a shadow) has not been isolated. It is still a third of the 1 mm tolerance.

**Tier B hand-eye mismatch** — true eye-in-hand camera differs from the assumed one by [2.0, −1.5, 3.0] mm and 1.0° about the optical axis, N = 50. Scenario `g1_pose_reach_calib_mismatch`. Perturbations: image noise 2.0 DN; hand-eye error [2.0, -1.5, 3.0] mm / 1.0 deg; delay 0 ms ± 0 ms; camera 25 Hz. Wall time 77.9 s for 350 runs of 5.0 s simulated time each (flat model: 42.1 s; measured while a light single-run job shared the machine).

| Law | Success | Pos err p50 / p95 (mm) | Rot err p50 / p95 (deg) | Converge p50 / p95 (s) | FOV exit | Obs loss | Sat. steps | Sing. guard | Stopped | Path (mm) | Peak (mm/s) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| Look-then-move | 0/50 (0%) | 3.095 / 3.277 | 0.006 / 0.021 | did not converge | 0/50 | 0/50 | 3.1% | 0/50 | 0/50 | 47.6 | 108.4 |
| PBVS | 0/50 (0%) | 3.000 / 3.001 | 0.010 / 0.011 | did not converge | 0/50 | 0/50 | 3.1% | 0/50 | 0/50 | 47.6 | 108.3 |
| PBVS + estimator | 0/50 (0%) | 3.000 / 3.001 | 0.010 / 0.011 | did not converge | 0/50 | 0/50 | 3.1% | 0/50 | 0/50 | 47.6 | 108.4 |
| IBVS | 50/50 (100%) | 0.338 / 0.344 | 0.013 / 0.016 | 1.48 / 1.64 | 0/50 | 0/50 | 4.6% | 0/50 | 0/50 | 46.3 | 91.7 |
| IBVS + estimator | 0/50 (0%) | 3.000 / 3.001 | 0.010 / 0.011 | did not converge | 0/50 | 0/50 | 3.3% | 0/50 | 0/50 | 48.2 | 93.3 |
| Hybrid 2.5D | 50/50 (100%) | 0.338 / 0.344 | 0.013 / 0.016 | 1.42 / 1.60 | 0/50 | 0/50 | 4.3% | 0/50 | 0/50 | 45.9 | 115.1 |
| Hybrid 2.5D + estimator | 0/50 (0%) | 3.000 / 3.001 | 0.010 / 0.011 | did not converge | 0/50 | 0/50 | 3.1% | 0/50 | 0/50 | 47.9 | 115.7 |

Result: the laws separate. Unfiltered IBVS and hybrid servo the apparent size of the part and reach the true stand-off (50/50, 0.338 mm; flat model 0.145 mm). Look-then-move and PBVS place the nominal-size part on the assumed table plane, which is 3 mm off along the optical axis, and stop 3.0 mm from the goal (0/50); look-then-move additionally keeps the lateral error of its single look (3.1–3.3 mm). **The filter turns the success of IBVS and hybrid into the same 3.0 mm failure**, because it re-projects a pose-based reconstruction. Lateral and yaw components of the hand-eye error are rejected by every closed-loop law.

**Tier B latency** — staged pipeline latency of about 118 ms ± 20 ms between exposure and arrival, N = 50. Scenario `g1_pose_reach_latency`. Perturbations: image noise 2.0 DN; hand-eye error [0.0, 0.0, 0.0] mm / 0.0 deg; staged latency 118 ms ± 20 ms; camera 25 Hz. Wall time 72.7 s for 350 runs of 5.0 s simulated time each (flat model: 40.3 s; measured while a light single-run job shared the machine).

| Law | Success | Pos err p50 / p95 (mm) | Rot err p50 / p95 (deg) | Converge p50 / p95 (s) | FOV exit | Obs loss | Sat. steps | Sing. guard | Stopped | Path (mm) | Peak (mm/s) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| Look-then-move | 50/50 (100%) | 0.019 / 0.033 | 0.005 / 0.022 | 1.70 / 1.80 | 0/50 | 0/50 | 3.1% | 0/50 | 0/50 | 45.2 | 103.7 |
| PBVS | 50/50 (100%) | 0.027 / 0.033 | 0.020 / 0.022 | 1.70 / 1.80 | 0/50 | 0/50 | 3.1% | 0/50 | 0/50 | 45.2 | 103.7 |
| PBVS + estimator | 50/50 (100%) | 0.027 / 0.033 | 0.020 / 0.022 | 1.70 / 1.80 | 0/50 | 0/50 | 3.1% | 0/50 | 0/50 | 45.2 | 103.7 |
| IBVS | 50/50 (100%) | 0.332 / 0.341 | 0.014 / 0.016 | 1.09 / 1.25 | 0/50 | 0/50 | 6.3% | 0/50 | 0/50 | 47.5 | 96.8 |
| IBVS + estimator | 50/50 (100%) | 0.027 / 0.033 | 0.020 / 0.022 | 1.76 / 1.95 | 0/50 | 0/50 | 3.2% | 0/50 | 0/50 | 45.9 | 88.7 |
| Hybrid 2.5D | 50/50 (100%) | 0.332 / 0.341 | 0.014 / 0.016 | 0.93 / 1.09 | 0/50 | 0/50 | 5.6% | 0/50 | 0/50 | 46.5 | 124.8 |
| Hybrid 2.5D + estimator | 50/50 (100%) | 0.027 / 0.033 | 0.020 / 0.022 | 1.67 / 1.79 | 0/50 | 0/50 | 3.1% | 0/50 | 0/50 | 45.4 | 110.3 |

Result: every law succeeds. Unfiltered IBVS and hybrid act on features about 118 ms old; they converge sooner (p50 1.09 s and 0.93 s against 1.70 s for PBVS) at a higher peak speed (hybrid 125 mm/s against 110 mm/s with the filter), without leaving the tolerance afterwards. With the filter their transient matches PBVS. A single-run probe on `g1_pose_reach_nominal` (seed 702, scalar `--delay-ms`, re-run under the lit model with the same outcome): all closed-loop laws, with and without the filter, still succeed at 160 ms; at 240 ms every one of them ends about 47–51 mm from the goal without converging. That limit was probed on one seed only.

**Single runs at the scenario seeds** (gates in `crates/vg-eval/tests/g1_pose_reach.rs`; final position error in mm, `—` = not within tolerance):

| Scenario | Tier | Seed | Look-then-move | PBVS | IBVS | IBVS + est. | Hybrid 2.5D | Hybrid + est. |
|---|---|---:|---:|---:|---:|---:|---:|---:|
| `g1_pose_reach_reference` | A | 701 | 0.061 | 0.002 | 0.918 | 0.002 | 1.004 — | 0.002 |
| `g1_pose_reach_nominal` | B | 702 | 0.018 | 0.025 | 0.330 | 0.025 | 0.330 | 0.025 |
| `g1_pose_reach_calib_mismatch` | B | 703 | 3.080 — | 3.000 — | 0.336 | 3.000 — | 0.336 | 3.000 — |
| `g1_pose_reach_latency` | B | 704 | 0.021 | 0.027 | 0.331 | 0.027 | 0.331 | 0.027 |

**Part-pose measurement (tier B, no calibration error).** First image of 24 seeded draws over the part and start boxes (`cargo test --release -p vg-eval --test g1_pose_reach -- --nocapture`): maximum error 0.029 mm in position, 0.038° in yaw, 0.19 px on the model-point features (gate: 0.15 mm, 0.15°, 0.3 px; flat model: 0.009 mm, 0.040°, 0.12 px). Over a whole nominal run (`vg-cli run g1_pose_reach_nominal --law pbvs`, seed 702, 125 frames): RMS 0.022 mm / 0.020°. The rendered part is a lit, band-limited plate on a matte table, with no clutter and exact geometry; these figures say nothing about real images.

What these results do not show: one part shape; a static, planar part; no clutter, occlusion or photometric stress; kinematic robot; tier B Monte Carlo at N = 50 from one base seed; IBVS uses the constant goal stand-off as depth and the hybrid law takes the plane normal from the task. The Studio shows G1 single runs, a law comparison and Monte Carlo trials; these views were checked in a browser, not covered by automated UI tests.

### L0 / L1 Learned-prior pipeline and clutter/texture acquisition (tier B, synthetic image; models run offline)

Real pretrained models ran **offline** in the sidecar on 49 rendered scenes and wrote frozen prior files; the numbers below are produced by Rust replaying those files (`vg-cli learned-eval --priors assets/priors/learned/l1_clutter`, test `crates/vg-eval/tests/l1_learned_priors.rs`). Acquisition of one static frame only: nothing here is closed-loop. Design, prompts, gate and critique: [`docs/research/learned-vision-track.md`](../research/learned-vision-track.md).

| Prior source | Hugging Face repo @ weights revision | Licence (as on the card) | Export device | Mean model time per image |
|---|---|---|---|---|
| SAM 3 | `facebook/sam3` @ `3c879f39826c281e95690f02c7821c4de09afae7` | SAM License (custom, gated) | CPU (Apple M4 Pro), float32 | 2.8 s text, 2.5 s click |
| SAM 2.1 Hiera tiny | `facebook/sam2.1-hiera-tiny` @ `de431c4043854a71d8101e17995dfe596bf101a5` | `apache-2.0` | same | 0.26 s |
| DINOv3 ViT-S/16 | `facebook/dinov3-vits16-pretrain-lvd1689m` @ `114c1379950215c8b35dfcd4e90a5c251dde0d32` | DINOv3 License (custom, gated) | same | 0.37 s |

Scenes: the E2 cluttered frame plus 16 each of `clutter`, `low_contrast`, `glare` (seeds `7000 + 100·family + index`); indices 00–03 and the E2 frame are the development split (13), indices 04–15 the held-out split (36). Operator inputs: a fixed text phrase per part, one simulated click per scene, or one teach image per part; no ground truth reaches the sidecar. The gate was written down before the held-out priors were exported ([`l1-gate-preregistration.md`](../research/l1-gate-preregistration.md)); the work was uncommitted, so git history does not prove that order.

**Held-out split, N = 36** (seeds 7004–7015, 7104–7115, 7204–7215). Failure = no contour or symmetric boundary RMS > 2.0 mm. RMS and p95 are over the successes of that row.

| Method : stage | Prior source | Failures | wrong / none / gross | RMS mean (mm) | RMS median (mm) | p95 mean (mm) | p95 max (mm) | Model time (ms, CPU) |
|---|---|---:|---:|---:|---:|---:|---:|---:|
| `classical_otsu_largest:native` | classical | 28/36 | 16 / 2 / 10 | 0.334 | 0.111 | 0.652 | 3.065 | — |
| `classical_flat_shape_select:alone` | classical | 12/36 | 2 / 2 / 8 | 0.315 | 0.312 | 0.579 | 0.736 | — |
| `classical_flat_shape_select:refined` | classical | 11/36 | 2 / 2 / 7 | 0.191 | 0.116 | 0.400 | 4.308 | — |
| `classical_flat_click:alone` | classical | 12/36 | 0 / 0 / 12 | 0.315 | 0.312 | 0.579 | 0.736 | — |
| `classical_flat_click:refined` | classical | 11/36 | 0 / 0 / 11 | 0.191 | 0.116 | 0.400 | 4.308 | — |
| `truth_perturbed_sim:alone` | simulated (truth-derived) | 36/36 | 0 / 0 / 36 | — | — | — | — | — |
| `truth_perturbed_sim:refined` | simulated (truth-derived) | 0/36 | 0 / 0 / 0 | 0.714 | 0.623 | 1.509 | 4.069 | — |
| `sam2_click:alone` | SAM 2.1 tiny | 3/36 | 0 / 0 / 3 | 0.404 | 0.387 | 0.809 | 1.467 | 258 |
| `sam2_click:refined` | SAM 2.1 tiny | 3/36 | 0 / 0 / 3 | 0.135 | 0.124 | 0.258 | 0.546 | 258 |
| `sam3_click:alone` | SAM 3 | 4/36 | 0 / 0 / 4 | 0.423 | 0.396 | 0.756 | 1.143 | 2454 |
| `sam3_click:refined` | SAM 3 | 3/36 | 0 / 0 / 3 | 0.207 | 0.126 | 0.361 | 3.688 | 2454 |
| `sam3_text:alone` | SAM 3 | 7/36 | 0 / 4 / 3 | 0.559 | 0.501 | 0.977 | 2.452 | 2845 |
| `sam3_text:refined` | SAM 3 | 7/36 | 0 / 4 / 3 | 0.202 | 0.113 | 0.315 | 1.934 | 2845 |
| `dinov3_ref:alone` | DINOv3 ViT-S/16 | 36/36 | 0 / 0 / 36 | — | — | — | — | 372 |
| `dinov3_ref:refined` | DINOv3 ViT-S/16 | 18/36 | 3 / 6 / 9 | 0.702 | 0.545 | 1.676 | 4.715 | 372 |
| `dinov3_ref+otsu_component:refined` | DINOv3 selection + classical segmentation | 15/36 | 5 / 0 / 10 | 0.203 | 0.115 | 0.428 | 4.308 | 372 |
| `dinov3_ref_sam2:alone` | DINOv3 + SAM 2.1 tiny | 10/36 | 7 / 0 / 3 | 0.408 | 0.387 | 0.788 | 1.536 | 608 |
| `dinov3_ref_sam2:refined` | DINOv3 + SAM 2.1 tiny | 10/36 | 7 / 0 / 3 | 0.137 | 0.132 | 0.257 | 0.443 | 608 |

The Rust-side work (threshold or lift, refinement, scoring) takes 4–13 ms per scene in a release build. The `truth_perturbed_sim:alone` row fails by construction: its 3.6 px bias alone is 2.7 mm.

Failures by family (held-out, `:refined` or `:native`):

| Method | `clutter` | `low_contrast` | `glare` | kidney target | bracket target |
|---|---:|---:|---:|---:|---:|
| `classical_otsu_largest` | 6/12 | 10/12 | 12/12 | 13/18 | 15/18 |
| `classical_flat_shape_select` | 0/12 | 0/12 | 11/12 | 5/18 | 6/18 |
| `classical_flat_click` | 0/12 | 0/12 | 11/12 | 5/18 | 6/18 |
| `sam2_click` | 0/12 | 1/12 | 2/12 | 0/18 | 3/18 |
| `sam3_click` | 0/12 | 0/12 | 3/12 | 1/18 | 2/18 |
| `sam3_text` | 0/12 | 2/12 | 5/12 | 0/18 | 7/18 |
| `dinov3_ref` | 1/12 | 6/12 | 11/12 | 7/18 | 11/18 |
| `dinov3_ref+otsu_component` | 1/12 | 3/12 | 11/12 | 5/18 | 10/18 |
| `dinov3_ref_sam2` | 2/12 | 3/12 | 5/12 | 3/18 | 7/18 |

Gate (held-out):

| Learned row | Comparator | Failures | Comparator | Learned-only / comparator-only successes | RMS on common scenes (mm) | Comparator RMS (mm) | Gate |
|---|---|---:|---:|---:|---:|---:|---|
| `sam2_click:refined` | `classical_flat_click` | 3/36 | 11/36 | 9 / 1 | 0.118 (n = 24) | 0.192 | **pass** |
| `sam3_click:refined` | `classical_flat_click` | 3/36 | 11/36 | 8 / 0 | 0.119 (n = 25) | 0.191 | **pass** |
| `sam3_text:refined` | `classical_flat_shape_select` | 7/36 | 11/36 | 6 / 2 | 0.117 (n = 23) | 0.194 | **pass** (weak) |
| `dinov3_ref_sam2:refined` | `classical_flat_shape_select` | 10/36 | 11/36 | 6 / 5 | 0.119 (n = 20) | 0.209 | **pass by one scene — not a meaningful difference** |
| `dinov3_ref+otsu_component:refined` | `classical_flat_shape_select` | 15/36 | 11/36 | 0 / 4 | 0.203 (n = 21) | 0.203 | **fail** |
| `dinov3_ref:refined` | `classical_flat_shape_select` | 18/36 | 11/36 | 0 / 7 | 0.702 (n = 18) | 0.210 | **fail** |

Reading, in short:

- Clutter and low contrast are solved classically once the baseline flattens illumination and selects by shape or click: 0/24 failures on those held-out scenes, against which no learned row is better.
- The learned rows that pass do so on the `glare` family only (classical 11/12 failures; SAM by click 2/12 and 3/12). The glare is a procedural additive blob, the classical side was given no glare remedy, and N is 12. Only the two click results differ from the comparator beyond chance (sign test p = 0.021 and 0.008); SAM 3 by text (p = 0.29) and DINOv3 → SAM 2.1 (p = 1.0) do not.
- Metric accuracy after the common classical refinement is not degraded: 0.117–0.119 mm mean RMS on common scenes for the learned rows, 0.19–0.21 mm for the classical comparator. Unrefined SAM masks are at about 0.40 mm.
- DINOv3 one-shot selection is a negative result: right object in 29/36 held-out scenes (12/13 on the development split), worse than the classical shape descriptor.
- SAM 3 is not better than SAM 2.1 tiny by click (3/36 each) at ten times the run time.
- Development split (13 scenes; prompts and settings were chosen on it): classical flattened 4/13, `sam2_click` 1/13, `sam3_click` 0/13, `sam3_text` 2/13, `dinov3_ref_sam2` 1/13, `dinov3_ref` 5/13.

Device dependence: the full export was repeated on Apple MPS (float32) and compared with the committed CPU files. All 245 (scene, method) results are the same: identical status, identical polygons vertex for vertex, identical DINOv3 selection points; scores differ by at most 1.2 × 10⁻⁵. A second CPU run of the 13 development scenes also reproduced the polygons exactly. MPS is about twice as fast (mean per image: DINOv3 0.21 s, DINOv3 + SAM 2.1 0.33 s, SAM 2.1 click 0.12 s, SAM 3 click 1.4 s, SAM 3 text 1.5 s). This was measured on one machine with one library set (torch 2.15.0, transformers 5.25.1); it is not a guarantee for other hardware, CUDA or other library versions — float differences that happen not to cross a mask threshold here could cross it elsewhere. Only `wall_ms` and `exported_utc` change between runs.

This study is pinned to the flat shading model (`Shading::Flat`, bit-identical to the renderer it was recorded with); it was not re-measured under the lit model of ADR 0012, and its scenes differ from the default tier B images (backlog C10).

Not done: any tier C/R image; closed-loop use of a learned prior; a classical glare remedy; touching or overlapping parts; more than two part shapes; any embedded-device timing.

## Robot meshes in the Studio (roadmap R1; visual only, no effect on any result)

- **Assets.** `assets/robots/ur5e/meshes/<link>.glb` (7 files, about 10 MB, 121 789 triangles; link frame, +Z up, metres) are **not committed** (git-ignored). `scripts/fetch-robot-meshes.sh` copies them from an `etendue` checkout (default `../etendue`, or `ETENDUE_DIR` / first argument), running etendue's own `tools/robot-assets/build.py` there first when they are not built, and verifies every mesh named in `robot.json`. Licence: BSD-3-Clause, converted from Universal Robots' `Universal_Robots_ROS2_Description` at the revision recorded in `robot.json` (`source`, `license`); the licence text is `assets/robots/ur5e/LICENSE`.
- **Server.** `GET /api/robot` lists the manifest's visuals and whether each mesh file exists; `GET /api/robot/assets/{robot.json | LICENSE | meshes/<link>.glb}` serves them (`model/gltf-binary`, `ETag` + `Cache-Control: no-cache`, 304 on `If-None-Match`). Only paths named by the manifest are served. Every run response (also G1 runs and each run of the law comparison) carries `link_frames`: the world pose of every URDF link at every step, from `Workcell::link_poses_world`, packed as `f32`. `link_keyframes` is kept for the fallback.
- **Which joint state is drawn.** The log's `StepRecord::q` is the encoder-side joint state the controller sees. The meshes are posed at `q` plus the scenario's hidden `joint_bias_rad` (clamped to the joint limits as the actuator does), which is the true joint state except for per-step repeatability jitter, which the log does not record. Only `e4_servo_lag_burst_loss` has jitter (1.5e-4 rad per joint, about 0.1 mm at the flange); no preset has a non-zero bias. In the tested runs (E4, G1) the drawn `tool0` is within 1e-6 of the logged true TCP. The TCP and camera frames in the view are still the logged true poses, so a disagreement would be visible, not hidden.
- **Studio.** `Viewport3D` uses `FrameTree` + `Robot` from `@vitavision/three-react`; the browser does no kinematics. Robot links, the true TCP, camera and workpiece frames are posed by the playhead once per rendered frame without a React render. The primitive arm is drawn instead, with a one-line note, when the server has no meshes, a mesh fails to load, the run has no `link_frames`, or the view stays under 25 frames per second with the meshes (software WebGL; the note then offers "Show meshes anyway").
- **Response size** (release build, measured 2026-12-05): `e4_eye_in_hand_contour_follow` (450 steps) 1 278 043 → 1 652 982 bytes (`link_frames` 374 924 bytes, 14 frames); `g1_pose_reach_reference` (500 steps) 1 084 702 → 1 503 439; four-law comparison 4 307 129 → 5 978 624. Uncompressed JSON; the server does not compress responses.
- **Playback cost** (E4, 1× speed, 1280×800, headless Chromium, Apple M4 Pro; camera-image step behind the playhead, sampled every animation frame; the tracker captures every 5th step, so 0–4 is the floor): with GPU rendering (ANGLE/Metal) 0–4 steps, median 2, 60 frames per second, the same as the primitive arm. With software WebGL (SwiftShader) the meshes ran at 20 frames per second and the camera image fell 20–34 steps behind; the frame-rate guard switches to the primitive arm after about two seconds, after which the figures are again 0–4 steps at 60 frames per second.
- **Checked by tests / only looked at.** Tests: `crates/vg-server/tests/robot.rs` (asset endpoints present / missing / traversal; frame names, sample count, link poses against `link_poses_world`, flange against the true TCP), `web/src/lib/robotScene.test.ts`, `web/src/lib/frameRateGuard.test.ts`. Looked at in a browser only (screenshots of E4 and G1 at start, middle and end in dark and light themes at 1280×800 and 1600×1000, one E5 frame, and each fallback): that the meshes load, that no link is flipped or offset, and that the TCP frame sits on the flange face with the camera frame 40 mm below it. There is no automated browser test, and CI has no meshes.
- **Not done.** The robot is not rendered into the tracker's camera images (that is tier C, R2). The guidance-law comparison view draws camera paths only, by design. In the lit cell (next section) the arm is drawn in the colours its meshes carry (`materials="source"`) and casts no shadow; without a cell description (older servers) it falls back to one theme-following matte colour.

## Studio cell scene (visual only, no effect on any result)

- **One cell in the view and in the images.** The 3D view draws the cell that the tier B renderer shades ([ADR 0012](adr/0012-lit-cell-sensor-model.md)), placed from the server's `cell` description on every run response: the overhead panel light (0.8 × 0.6 m, 1.3 m above the table), the finite 0.60 × 0.50 m textured table on its frame, the robot pedestal and the floor, and the workpiece as a 3 mm solid plate with its exact outline, holes included, in brushed metal (`web/src/components/cell/CellScene.tsx`). The table and part textures are the renderer's, served by the server. The view's light budget (spot, panel, ambient, environment) follows the renderer's normalisation and was adjusted by eye against the camera images; it is not a radiometric match.
- **External view.** A button puts the orbit camera at the external camera's pose and field of view, with the robot hidden, so the view can be compared with the overhead image, which contains no robot.
- **Both cameras at once.** The camera stage shows the camera that drives perception large and the other one as a picture-in-picture inset that can be swapped, folded or moved to another corner (`CameraInset.tsx`).
- **Presentation mode and README media.** `?present=1` shows the lit cell full-bleed with the lead camera's image and a caption giving the evidence tier and seed. `web/scripts/capture-media.mjs` steps the playhead frame by frame through that mode and writes the README's hero still and three looping clips (E1, E4, G1) to `docs/media/` (WebP). They are renderings of tier B simulation runs, labelled as such, not recordings of a real cell.
- **Checked by tests / only looked at.** Unit tests cover the overlay layering, the lead-camera rule and the cell geometry helpers; the appearance of the cell, the inset and the presentation mode were checked by eye in a browser only.

## Known Limitations

Evidence:

- All results are tier A or B simulation. Learned-model evidence is limited to the offline L1 acquisition study on tier B images (36 held-out scenes, two part shapes, one seed set; the learned advantage is confined to procedural glare and the classical side had no glare remedy). There is no real-image, physically rendered, embedded-device or hardware evidence (see "Evidence Level" above).
- The simulated prior is truth-derived. `PerturbedMaskPriorProvider` lives in `vg-perception` and is fed a truth-projected polygon by `vg-eval`; refinement and control see only its degraded output, but the provider would sit more honestly outside `vg-perception`. Its `confidence = 0.91` is a constant, not an estimate.
- Single-seed results: all E1–E6 rows come from one seed each. The two single-seed comparisons that were checked on ten seeds did not hold up: the active viewpoint beats the fixed view in 6/10 seeds (flat model) and 1/10 (lit), covariance-aware beats nominal in 5/10 (flat) and 6/10 (lit) (`seed_studies`; backlog F17, F18). Neither is claimed any more.
- The propagated covariance is not calibrated: conservative on clean scenes (mean NEES 0.031–0.181, 95 % coverage 100 %), overconfident under strong glare (`e4_active_glare_avoidance`: NEES 1.79, coverage 66.9 %) and under a calibration error larger than its prior (`e0_calibration_mismatch`: NEES 102, coverage 0 %). The covariance-aware policy beats neither the heuristic hold policy nor, over ten seeds, the nominal one on `e4_uncertainty_ablation`; that ablation is confounded (the nominal row also disables glare-station rejection) and the heuristic row holds on two thirds of the steps (section "PR #6").
- `e4_eye_in_hand_contour_follow` passes its re-baselined yaw gate by 0.46° (3.043° against 3.5°; the old 3.0° gate sat on the ten-seed mean of 2.96° flat / 3.05° lit) and fails it under any added delay of 80 ms or more (delay sweep above). `e2_hybrid_textured_ablation` passes its 3.0° yaw gate by 0.045° (2.955°) and its re-baselined 2.5× improvement gate at 2.88×.
- Tier B images contain no robot and no robot shadow: the arm never occludes or shades the part (ADR 0012, decision 6; backlog F16).
- The L1 learned-prior results are on the flat shading model, not on the default lit one (backlog C10).
- The lit model band-limits its textures to the pixel footprint. A real brushed part with streaks coarser than a pixel can break the LSD line detector: before the band limit, aliased brush marks made it merge a whole bar into one "line" (E1 cross-track 23.8 mm; ADR 0012, decision 4).
- The lit model costs about 3–4× the flat one per frame (external 640 × 480 ≈ 25–40 ms, eye-in-hand 320 × 240 ≈ 6–10 ms in the optimised test profile; ADR 0012).
- `compare_desktop_vs_device` does not compare angular twist, joint commands, yaw observations or timing.
- The replay manifest's `fidelity` field is declared by the dataset author and copied into the log unverified.

Scenario, gate and model defects are listed once, with IDs, size and GitHub issue, in [`docs/BACKLOG.md`](../BACKLOG.md) (H1–H28; H4 and H7 are done). Open technical and research questions are in [`docs/OPEN-PROBLEMS.md`](../OPEN-PROBLEMS.md). This file keeps only the measured numbers and the limits of the evidence.

Fixed in the roadmap and docs clean-up:

- `e3_false_proposal_rejection` now fails its gate when `false_recovery_count > 0` (it passes: the count is 0).
- `e2_hybrid_textured_ablation` now advertises the open-loop controller it actually runs.
- Scenario IDs renamed to say what they do; the old IDs are still accepted on input: `e5_active_glare_avoidance` → `e4_active_glare_avoidance`, `e6_teach_repeat_rigid` → `e6_prior_guided_acquisition_moved`, `e6_teach_repeat_variant` → `e6_prior_guided_acquisition_scaled`.

Modelling limits:

- `vg_core::bridge` supports `ProjectionParams::Pinhole`, `DistortionParams::None | BrownConrady5`, and `SensorParams::Identity` (Scheimpflug tilt is rejected explicitly).
- Tier L (live hardware: physical robot, GenICam camera, on-device NPU) is not implemented and stays out of CI by policy.
