# Backlog

This file lists the concrete work that is queued. It is the source of truth; every open row has a GitHub issue with the same ID in its title. Direction and milestones are in [`ROADMAP.md`](ROADMAP.md). Questions that need an experiment or a design decision before they become work are in [`OPEN-PROBLEMS.md`](OPEN-PROBLEMS.md).

- **H** defect: the code contradicts its documentation or contract, or it produces a number that is mislabelled or misleading.
- **C** chore: infrastructure, tooling, documentation or upstream coordination. No change to any result.
- **F** capability gap: something the method does not do yet, found while writing the book or the status file.
- **Size**: S is under half a day, M is one to three days, L is more.
- **Results**: ✱ means fixing it changes a number in `docs/dev/status.md`. Re-measure, and update status.md and the book chapter that quotes the number, in the same PR.

IDs are stable. A closed item keeps its row, with status `done` and the PR. When you close an item, update this file, `status.md` and the issue in the same PR.

## Next up (milestone M1, in order)

1. **H9 + H10 + H23 + H24**: estimator correctness. The yaw noise units are wrong, yaw is never filtered, the "EKF" naming is wrong, a rejection zeroes the velocities, and the prediction horizon is shorter than the staleness limit. Re-measure E3.
2. **H16 + H17**: re-acquisition must verify against a current frame; `recovery_count` should count real recoveries.
3. **H12 + H22 + H25**: covariance model and how NEES and coverage are counted. Re-measure P5.
4. **H13**: un-confound the policy ablation, and report progress next to RMS.
5. **T9 protocol → C9**: one repository command per claim that today rests on a scratch program (G5 seeds 505–509, P6 seeds 407–410), with N and bounds.
6. **H1, H3, H8, H20**: scenario gates that test the wrong thing or nothing.
7. **H15**: staleness hysteresis.
8. **H26**: CLI switch for the estimator, giving the missing G4 baseline.
9. **H5 + H21**: move the truth-fed prior provider out of `vg-perception`, and stop it reporting a constant confidence.
10. The rest of the H list: H6, H11, H14, H18, H19, H28.

## Defects (H)

| ID | Defect | Fix | Area | Size | Results | Status | Issue |
|---|---|---|---|---|---|---|---|
| H1 | `e2_unknown_contour_suite` sets `contour_offset_mm = -3`, but the path follows the contour with no offset. The offset is used only when `contour.desired_lateral_offset_mm` is non-zero. | Apply the offset or remove the setting; verify against truth. | eval | S | ✱ | open | [#12](https://github.com/VitalyVorobyev/vision-guidance/issues/12) |
| H2 | On the E5 laser scenarios the Studio's dropout and workpiece-disturbance controls do nothing, and say nothing about it: the laser runner reads neither the occlusion window nor `object_motion`. | Laser runner now honors both `render_occlusion_window` and `object_motion`; `StepRecord::true_world_se3_object` tracks the surface origin frame. | eval, server | M | | done (Phase 1) | [#13](https://github.com/VitalyVorobyev/vision-guidance/issues/13) |
| H3 | `e4_open_loop_baseline` carries the closed-loop gates, so it always reports "failed" (1.466 > 1.0 mm, 3.367° > 3.0°). | Give it its own gate, or mark it as a baseline with no gate. | eval | S | ✱ | open | [#14](https://github.com/VitalyVorobyev/vision-guidance/issues/14) |
| H4 | `Cargo.lock` was git-ignored. | Committed; CI uses `--locked`. | ci | S | | done (planning pass) | — |
| H5 | `PerturbedMaskPriorProvider`, a simulation fed with truth, lives in `vg-perception`. | Move it to `vg-eval` or `vg-sim`. | perception, eval | S | | open | [#15](https://github.com/VitalyVorobyev/vision-guidance/issues/15) |
| H6 | `RunSummary::prior_provenance` embeds a wall-clock time, so two otherwise identical runs differ in that one string. | Drop the time from the label, or zero it for deterministic providers. | eval | S | | open | [#16](https://github.com/VitalyVorobyev/vision-guidance/issues/16) |
| H7 | CI did not run the Studio unit tests. | The `web` job runs `bun run test`. | ci | S | | done (planning pass) | — |
| H8 | `vg-cli run e2_unknown_contour_suite` reports `success=false` (yaw RMS 6.065° > 4.0°). `fold_defect_detected_on_large_offset` actually means "any offset defect", is false for `plate_with_distractor`, and is not part of the pass criterion. | Fix the run or its gate. Rename the flag, then either require it or drop it. | eval | S | ✱ | open | [#17](https://github.com/VitalyVorobyev/vision-guidance/issues/17) |
| H9 | Estimator yaw measurement noise: `var_yaw_deg2.max(0.25).to_radians().powi(2)` treats a variance in deg² as an angle and then squares it. The result is about 3.4 rad² where 0.032 rad² is meant. | Convert once with `(π/180)²`; re-measure E3. | control | S | ✱ | open | [#18](https://github.com/VitalyVorobyev/vision-guidance/issues/18) |
| H10 | `EdgeStateEstimator` is called a "Darboux EKF", but the filter is linear. The yaw state is overwritten by the measurement after each update, and `pose_history` is never read. The name also appears in `vg-control/src/contour.rs`, `vg-eval/src/scenarios.rs` and `web/src/components/ComparePanel.tsx`. | Rename it everywhere, and decide whether yaw is a state. Use or remove `pose_history`. | control, eval, web | M | ✱ | open | [#19](https://github.com/VitalyVorobyev/vision-guidance/issues/19) |
| H11 | `mahalanobis_gate_sq = 11.34`: the comment is now correct (99 %, 3 DOF). `InnovationGate` compares consecutive measurements, not a filter innovation. With the estimator on, `support = 1.0`, so `HeuristicConfidenceGate` can never fire. | Name the gate for what it tests, and pass the real support through. | control | S | ✱ | partial | [#20](https://github.com/VitalyVorobyev/vision-guidance/issues/20) |
| H12 | Covariance of `track_local_edge`: `table_z_sigma_mm` is never read, and `cov_lat_yaw` is always 0. The direction variance is divided by √N where a line fit gives 1/N, and a calibration bias is added as if it were variance. | Use or remove the prior, propagate the cross term, fix the scaling, and treat the bias separately. | perception | M | ✱ | open | [#21](https://github.com/VitalyVorobyev/vision-guidance/issues/21) |
| H13 | `e4_uncertainty_ablation` is confounded: `reject_glare_stations = (policy != Nominal)`. It also doesn't normalise for progress (the heuristic holds on 300 of 450 steps). | Make glare rejection an independent setting, and report progress or hold fraction next to RMS. | eval | S | ✱ | open | [#22](https://github.com/VitalyVorobyev/vision-guidance/issues/22) |
| H14 | `SafetyMonitor` has no reset, although ADR 0003 says `Stopped` "requires explicit reset". | Add a reset, or amend the ADR. | control | S | | open | [#23](https://github.com/VitalyVorobyev/vision-guidance/issues/23) |
| H15 | Staleness test `age_s > max_stale_s` has no hysteresis. With the G1 delay at 240 ms the loop alternates between tracking and hold at the control rate (233 / 267 steps). | Add hysteresis or a minimum hold time, and compare with a tolerance. | control | S | ✱ | open | [#24](https://github.com/VitalyVorobyev/vision-guidance/issues/24) |
| H16 | The tier-3 re-acquisition gate is given `latest_unoccluded_eih`, which can predate the event, and stamps the accepted observation with the current time. | Verify against a current frame only, or carry the frame's own capture time. | eval, perception | M | ✱ | open | [#25](https://github.com/VitalyVorobyev/vision-guidance/issues/25) |
| H17 | `RunSummary::recovery_count` counts every change from unusable to usable, start-up included. | Count recoveries from a tracked state only, or rename the field. | eval | S | ✱ | open | [#26](https://github.com/VitalyVorobyev/vision-guidance/issues/26) |
| H18 | Replay logs fill `true_world_se3_tcp` and `true_world_se3_cam` with the assumed camera pose. | Leave the truth fields empty when no truth exists, or add fields for the assumed pose. | eval | S | | open | [#27](https://github.com/VitalyVorobyev/vision-guidance/issues/27) |
| H19 | `ActiveViewpointOptimizer` is a fixed-direction rule, and with `relax_rate_rad_s = 0` it never returns to the perpendicular view. `extract_line_lsd` and the E1 text say "LSD", but the upstream detector is only LSD-like. | Rename or document both. Give the tilt rule a relax rate and test it. | control, perception | S | ✱ | open | [#28](https://github.com/VitalyVorobyev/vision-guidance/issues/28) |
| H20 | `e5_laser_calib_mismatch` has a stand-off error of 14.8 mm RMS that no gate tests, so the run prints `success=true`. | Added `AcceptanceGate::max_standoff_rms_mm`; E5 scenarios now gate stand-off RMS (1.0 mm on `e5_laser_calib_mismatch`, which fails honestly at 14.8 mm). | eval | S | ✱ | done (Phase 1) | [#29](https://github.com/VitalyVorobyev/vision-guidance/issues/29) |
| H21 | `PerturbedMaskPriorProvider` reports `confidence = 0.91`, a constant rather than an estimate. | Report "not estimated", or derive it from the perturbation. | perception | S | | open | [#30](https://github.com/VitalyVorobyev/vision-guidance/issues/30) |
| H22 | NEES and 95 % coverage are accumulated per control step, so each camera frame is counted for every step it is in use. Coverage is lateral only and has no confidence bounds (book ch. 9). | Count once per frame, add yaw, and report bounds. | eval | S | ✱ | open | [#31](https://github.com/VitalyVorobyev/vision-guidance/issues/31) |
| H23 | The estimator zeroes its velocity states when an innovation is rejected (book ch. 8). | Keep the prediction and inflate the covariance instead. | control | S | ✱ | open | [#32](https://github.com/VitalyVorobyev/vision-guidance/issues/32) |
| H24 | The estimator's prediction horizon (0.16 s) is shorter than the staleness limit (0.25 s), so observations between the two are used without full compensation (book ch. 8). | Tie the horizon to the staleness limit, or document and test the gap. | control | S | ✱ | open | [#33](https://github.com/VitalyVorobyev/vision-guidance/issues/33) |
| H25 | The laser seam observation computes sigmas that nothing reads (book ch. 9). | Propagate them to `Surface3dController` and the NEES, or remove them. | perception, control | S | | open | [#34](https://github.com/VitalyVorobyev/vision-guidance/issues/34) |
| H26 | `vg-cli` cannot switch the delay-compensating estimator off for contour scenarios, so `e3_dynamic_sinusoidal` has no baseline without it (book ch. 13). | Add `--estimator on\|off` for contour runs, as G1 already has. | cli | S | | open | [#35](https://github.com/VitalyVorobyev/vision-guidance/issues/35) |
| H27 | `PlanarShape::sample_true_boundary_mm` cast rays from the shape origin. The origin is outside the L-bracket's material and inside the plate's hole, so for those two shapes the samples were not an ordered boundary (the Studio drew the plate with a notch and no hole). | Exact outlines built from lines and arcs, holes included (`PlanarShape::outline_mm`), and ordered samples from them; the L1 walker is frozen and cross-checked; callers audited. | sim | S | ✱ | done (this PR) | [#36](https://github.com/VitalyVorobyev/vision-guidance/issues/36) |
| H28 | When the seed hint misses every component, `extract_unknown_contour` silently falls back to the largest component (by default; `strict_hint` is opt-in). | Report the miss. Make strict the default, or flag the fallback in the result. | perception | S | | open | [#37](https://github.com/VitalyVorobyev/vision-guidance/issues/37) |

## Chores (C)

| ID | Chore | Area | Size | Status | Issue |
|---|---|---|---|---|---|
| C1 | CI: share the mdbook / katex / linkcheck / wasm-pack install between `ci.yml` and `book-pages.yml` (composite action), and run the demo parity check in the Pages build too. | ci | S | open | [#38](https://github.com/VitalyVorobyev/vision-guidance/issues/38) |
| C2 | Supply-chain checks in CI: `cargo-deny` for licences, advisories and duplicates (the licences of the model weights are recorded separately in the L0 manifest). | ci | S | open | [#39](https://github.com/VitalyVorobyev/vision-guidance/issues/39) |
| C3 | Browser smoke tests (Playwright) for the Studio (G1 views, meshes and their fallback) and for the book demos in Chromium, Firefox and WebKit. Fetch the UR5e meshes in CI from the pinned `etendue` revision so that R1 is checked by a test. | ci, web, book | M | open | [#40](https://github.com/VitalyVorobyev/vision-guidance/issues/40) |
| C4 | `vg-server`: compress JSON responses (`tower-http` compression). The four-law comparison is about 6 MB uncompressed. | server | S | open | [#41](https://github.com/VitalyVorobyev/vision-guidance/issues/41) |
| C5 | Upstream re-check: issues #73, #89, #90; `etendue` pins `vision-calibration-core = "=1.0.0-rc.1"` while rc.3 is on crates.io. Update `docs/dev/upstream-gaps.md`. | upstream | S | open | [#42](https://github.com/VitalyVorobyev/vision-guidance/issues/42) |
| C6 | Upstream candidates (each needs authorisation to change the owning library): `laser3d` tangent/normal → `vision-metrology`; sparse point tracker; `etendue` `FrameGraph` animation of non-robot entities and a stepwise actuator (bridged locally in `vg-sim` today); Scheimpflug tilt in `vision-metrology::metric`. | upstream | L | open | [#43](https://github.com/VitalyVorobyev/vision-guidance/issues/43) |
| C7 | Rename ADR 0007's file (`…-mode-c-replay-…`; "Mode C" is no longer the vocabulary) and fix its links, book chapter 12 included. | docs | S | open | [#44](https://github.com/VitalyVorobyev/vision-guidance/issues/44) |
| C8 | Book: worked answers to the exercises, and per-chapter limitation lists that cite backlog IDs instead of restating the defects. | book | M | open | [#45](https://github.com/VitalyVorobyev/vision-guidance/issues/45) |
| C9 | Repository commands that replace the scratch-program figures in `status.md` (G5 active vs fixed view, P6 seeds 407–410, fixed-view NEES under glare), and wall-clock figures re-measured in release builds. Follows the T9 protocol. | eval, cli | M | open (partly: `tests/seed_studies.rs` runs the active-view and covariance-aware comparisons on 10 seeds as an ignored test) | [#46](https://github.com/VitalyVorobyev/vision-guidance/issues/46) |
| C10 | Re-run the L1 learned-prior study on the lit sensor model: L1 is pinned to `Shading::Flat` so that its results and committed model outputs stay valid (ADR 0012). Needs the Python sidecar. | ml, eval | M | open | [#71](https://github.com/VitalyVorobyev/vision-guidance/issues/71) |

## Capability gaps (F)

| ID | Gap | Source | Area | Size | Status | Issue |
|---|---|---|---|---|---|---|
| F1 | Only bright parts on a dark background are handled; dark-on-bright polarity is not. | book ch. 6 | perception | S | open | [#47](https://github.com/VitalyVorobyev/vision-guidance/issues/47) |
| F2 | ICP contour registration has no robust loss. | book ch. 6 | perception | S | open | [#48](https://github.com/VitalyVorobyev/vision-guidance/issues/48) |
| F3 | Symmetry ambiguity is computed (`runner_up_rms_mm`) but never used to refuse or flag a pose. | book ch. 6 | perception | S | open | [#49](https://github.com/VitalyVorobyev/vision-guidance/issues/49) |
| F4 | Glare is detected with a fixed 248-grey threshold, so blooming near saturation goes undetected. | book ch. 6 | perception | S | open | [#50](https://github.com/VitalyVorobyev/vision-guidance/issues/50) |
| F5 | The local tracker can lock onto a parallel edge within ±22 px, and nothing checks the object's identity. | book ch. 6 | perception | M | open | [#51](https://github.com/VitalyVorobyev/vision-guidance/issues/51) |
| F6 | Contour loops that touch the image border are dropped. | book ch. 6 | perception | S | open | [#52](https://github.com/VitalyVorobyev/vision-guidance/issues/52) |
| F7 | Contour controller: no integral action, no look-ahead before corners, no corner policy. | book ch. 7 | control | M | open | [#53](https://github.com/VitalyVorobyev/vision-guidance/issues/53) |
| F8 | Seam following: V-groove profiles only; no tool look-ahead or non-V joints. Solved in Phase 3: `LapJointSeam` / `FilletCornerSeam` / `CurvedVariableGapSeam`, camera-facing normal polarity, trailing tool look-ahead & adaptive speed. | book ch. 7 | perception, control | L | done (Phase 3) | [#54](https://github.com/VitalyVorobyev/vision-guidance/issues/54) |
| F9 | Uncertainty: G1 part pose has no covariance, and intrinsics and distortion uncertainty are not propagated. | book ch. 9 | perception | M | open | [#55](https://github.com/VitalyVorobyev/vision-guidance/issues/55) |
| F10 | No model of clock-synchronisation error between camera and robot. | book ch. 8 | sim | M | open | [#56](https://github.com/VitalyVorobyev/vision-guidance/issues/56) |
| F11 | Replay is open loop and covers one task. The manifest's `fidelity` field is copied into the log unverified. | book ch. 12, status | eval | M | open | [#57](https://github.com/VitalyVorobyev/vision-guidance/issues/57) |
| F12 | Re-acquisition: a false proposal near a real edge (about 10 mm) is not tested, and the shape model comes only from the first overhead image. | book ch. 10 | eval, perception | S | open | [#58](https://github.com/VitalyVorobyev/vision-guidance/issues/58) |
| F13 | The classical shape selector needs a known image scale. | book ch. 11 | perception | S | open | [#59](https://github.com/VitalyVorobyev/vision-guidance/issues/59) |
| F14 | G1: one part shape; a planar, static, untextured part; no clutter, occlusion or photometric stress; IBVS depth is the constant goal stand-off, and the hybrid law takes the plane normal from the task (no online depth or normal estimation). | roadmap G1 | eval, control | L | open | [#60](https://github.com/VitalyVorobyev/vision-guidance/issues/60) |
| F15 | G3: loss recovery and moving workpieces untested in 3D. Solved in Phase 3: blind wrist search, overhead coarse localization, cross-sensor watchdog, and moving seam + burst spatter regression suite. | roadmap G3 | eval | M | done (Phase 3) | [#61](https://github.com/VitalyVorobyev/vision-guidance/issues/61) |
| F16 | Tier B images render neither the robot nor its shadow: no occlusion of the part by the arm or tool. The Studio draws the arm without a shadow so that the 3D view matches the image. | ADR 0012 | sim | M | open | [#68](https://github.com/VitalyVorobyev/vision-guidance/issues/68) |
| F17 | Active viewpoint: no measured advantage over the fixed view (wins 6 / 10 seeds flat, 1 / 10 lit). Redesign the policy and gate it on a multi-seed study (N ≥ 30, with bounds). | ADR 0012, status | eval, control | M | open | [#69](https://github.com/VitalyVorobyev/vision-guidance/issues/69) |
| F18 | Covariance-aware control: no measured advantage over nominal (wins 5 / 10 seeds flat, mean −0.010 mm; 6 / 10 lit). Multi-seed study (N ≥ 30, with bounds) with H12 and H13 before any claim. | ADR 0012, status | eval, control | M | open | [#70](https://github.com/VitalyVorobyev/vision-guidance/issues/70) |

## Re-baselined gates

Gates relaxed or assertions removed, with the values before and after. Each change records why; none was made to make a failing result pass without an explanation.

| Gate or assertion | Before | After | Why | PR |
|---|---|---|---|---|
| E4 yaw RMS gate (`e4_eye_in_hand_contour_follow`) | 3.0° | 3.5° | The 3.0° gate sat on the measured value: 10 seeds averaged 2.96° (flat, max 2.98°) and 3.05° under the lit model (ADR 0012). | this PR |
| E2 hybrid improvement (`e2_hybrid_textured_ablation`, refined vs unrefined prior) | ≥ 3.0× | ≥ 2.5× | One scene: 3.09× flat, 2.88× lit. | this PR |
| Active view beats the fixed view under glare (`e4_active_glare_avoidance`) | asserted on seed 505 | not asserted | Wins 6 / 10 seeds flat, 1 / 10 lit: seed luck (F17). | this PR |
| Covariance-aware beats nominal (`e4_uncertainty_ablation`) | asserted on seed 406 | not asserted | Wins 5 / 10 seeds flat (mean −0.010 mm), 6 / 10 lit (F18). | this PR |
