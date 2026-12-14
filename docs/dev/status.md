# Implementation Status

Last updated: documentation and CI hygiene pass (`2026-12-10`; no Rust or TypeScript behaviour, measured number, golden file or fixture changed): preset and case counts, the learned-model and tier C statements and the E4 margin corrected across the planning documents and the book, backlog issue links and the next-up order, CI gates documented in full, the book tools shared between the CI and Pages workflows. Before that: photometric mesh review follow-ups (`2026-12-10`, `F37`, `SIM-0022`) — only `g7_housing_turntable_photometric` moves (its golden log hash, `regress` entry, preset JSON line, request fixtures and wire fixture; every other hash, entry and fixture unchanged; Lit, Flat and the planar photometric E4 presets bit-identical): energy-conserving mesh materials (`calib-light-physics` at `c821bcf0`: upstream `directional_albedo`, `FresnelComplement` dielectrics, upstream brushed steel; machined aluminium with specular scale 0.9 and sheen 0.09), panel emitter disks at twice the equal-area radius (dome highlight ripple 22.8 % → 2.2 %), upstream banded PSF blur, a coarse lattice for the background and a lattice tolerance from the effective lobe width (a highlight peak cut by at most about 2 %), the ambient term's view cosine, the preset on a matte ceramic table, two latent bugs fixed (unscored object-follow trials scored 0 in the studies; panel samples beyond 32 shone through shadows), a pre-registered `g7-photometric` re-run and isolation arms (`RenderConfig::lit_lens_psf`, off and not serialised by default): the photometric arm's 29 % lower position error is half explained by the lens PSF and not at all by pixel noise; see *G7 photometric mesh renderer*. Before that, G8 review amendment (`2026-12-10`, ADR 0018 *Amendment (review)*, `SIM-0021`) — only G8 results change (golden log hashes of the G8 presets, their `regress` entries gain `true_blind_fraction`, one new preset `g8_static_guide_joint_error`; every other hash and baseline entry unchanged): the hidden-at-end gate is scored on ground truth instead of the tracker's verdict (changed after the first N = 50 study; re-run passes, 50/50), the mask is scored against truth (recall 99.98 %, false-mask fraction 11.6 % over the study), the `--no-mask` arm shows no measurable accuracy gain from the mask at N = 50, a joint-error preset and study arm, the model-edge geometry moved to `vg-core`, and a masked cold re-search; see *G8 static-camera guidance*. Before that, G8 static-camera guidance (`2026-12-09`, ADR 0018, `SIM-0020`). Before that, photometric shading of G7 mesh scenes (`2026-12-09`, `F37`; the first version of the model and study, superseded by the entry above). Before that, robot arm and held plate in the mesh renderer (`2026-12-09`, `F16` for mesh scenes) — no result changes (golden log hashes, preset and catalog JSON, server request fixtures and every `regress` metric unchanged; nothing turns it on yet): `MeshScene.robot` draws the UR5e link capsules and a held box, which occlude, are lit, and cast shadows; `vg_sim::robot_occluders` builds them from a `Workcell` and a joint vector; see *G7 mesh renderer*. Before that, mesh-derived workpieces (`2026-12-08`, `SIM-0018`) — existing results unchanged (golden log hashes, preset and catalog JSON, server request fixtures and `regress` metrics of every existing case; one new entry each for `g7_housing_turntable`): `scripts/import_workpiece_mesh.py` imports an STL or GLB as a G7 model with occluding contours, a smooth render mesh, a measured model tolerance (the tracker widens its residual tests and covariance floor by it) and a yaw edge fraction (a weakly pinned yaw gets a closer detector search); built-in stand-in `turned_housing`; see *Mesh-derived workpieces*. Before that, local workpieces (`2026-12-08`) — no result changes (golden log hashes, preset and catalog JSON, server request fixtures and the `regress` baseline unchanged): a G7 workpiece is a built-in asset or a local slug (`vg_core::WorkpieceRef`, same JSON string), resolved through an explicitly passed `vg_core::WorkpieceLibrary` (`RunOptions::workpieces`); `--workpiece-dir` / `VG_LOCAL_WORKPIECES_DIR`, `--asset`, `GET /api/workpieces`, a Studio editor Workpiece select; see *Local workpieces*. Before that, G7 performance (`2026-12-08`) — no result changes (golden log hashes and `regress` baseline metrics unchanged, baseline not re-blessed): criterion benches of the G7 hot paths (`cargo bench -p vg-eval --bench g7_hot_paths`, table under *Studio showcases and regression set*); `DepthRaster::rasterize` tests each row only over a conservative span of the triangle (bit-identical, proven bound plus an equivalence test), the tracker projects the overlay segments on its last pass only, the mesh renderer draws its noise on its own thread, shades 8-row bands from a queue in one pass and builds both shadow masks in two shared parallel rounds; a G7 preset run takes 1.9 s instead of 6.4 s (dome) and 1.7 s instead of 3.3 s (snowflake); `regress --wall-factor` no longer budgets the all-core G7 renders. Before that, G7 API soundness (`2026-12-08`) — no result changes (golden log hashes, `regress` baseline, preset JSON and the server request fixtures unchanged): `ObjectPoseStep.update` is a typed enum with the same JSON strings, the G7 tracker and detector take `&AssumedCalibration`, tracker and filter share `Matrix6` covariances in memory, and a wire contract test checks trimmed G7 / E4 `RunResponse` fixtures against the Studio's TypeScript types (`bun run typecheck`). Before that, workspace cleanup (`2026-12-08`, `C13`–`C23`) — no result changes. Second part (`C17`–`C23`): the research studies moved to the new crate `vg-studies`, E0 set-point runs build their law with `build_guidance_law`, `vg-perception` helpers de-duplicated (`segment`, `util`, `stereo/`, `prior/`), runner entry points take `RunOptions`, E5 laser log fields grouped in flattened `LaserStepExt` / `LaserSummaryExt` (same JSON), upstream Git pins tested against `Cargo.lock`, test files named by behaviour. First part (`C13`–`C16`): one scenario registry (`vg-eval/src/scenarios/`), one override path (`vg_eval::ScenarioOverrides`, used by the server, the CLI and the wasm demos; the demos' duration range is now the server's 0.2–30 s), `vg-server` and `vg-cli` split into modules; golden-log hashes, preset/catalog JSON and the server's request mapping unchanged. Before that, the showcase / regression split (`2026-12-08`, `SIM-0015`) — removed three controllers whose measured benefit was negative or nil (`GlareTiltController`, the `CovarianceAware` / `HeuristicConfidenceGate` policy with `MeasurementConsistencyGate`, `AdaptiveIbvsController`; their numbers stay below as negative findings), kept the glare scene as the fixed-view regression preset `e4_specular_glare` (`T1` re-measured: NEES `0.804`, lateral coverage `94.7%`), split the presets into 19 Studio showcases and 19 regression presets, and replaced `vg-cli suite` with the baselined `vg-cli regress`. Before that, Phase 4c (`F25` Completion, `2026-12-07`, `SIM-0014`) added `L4` Stage-2 ROI zoom (`dinov3_vits16_interm_roi` `5.82/5.81 mm`, `11/5/0`; `pe_core_s16_interm_roi` `9.01/8.89 mm`), `L3/Q3a` sequence tracking (`vg-cli l3-{export-seq,eval}`, `78.9%` DINOv3 ROI+Kabsch vs `84.2%` classical), `Q9` Tier C Cycles brushed-steel stereo (`z=60.71 mm`, `0.719 mm` / `1.441°`), truth-free `MEANDER MapMaker` (`GET /api/runs/{id}/mapmaker` + Studio `MapMakerTab`), and Continual RSI harness (`scripts/rsi_loop.py`). Preceded by Phase 4b (`T1/F9/F10/F7`, `SIM-0013`) and Phase 4a (`SIM-0012`).

## Evidence Level (read this first)

Every number in this file comes from **simulation at tier A (analytical), tier B (synthetic image, including shared `Shading::Photometric`), or tier C (physically rendered via Blender 5.2.2 LTS Cycles on a committed 15-frame E4 trajectory)**. The tiers are defined in [ADR 0008](adr/0008-fidelity-vocabulary.md): **A** analytical, **B** synthetic image, **C** physically rendered (`e4_tier_c_cycles`), **R** replayed real (no real data exists), **L** live hardware (not implemented).

- **Learned models run in the Python sidecar, on rendered images, and no model runs inside a control loop.** SAM 3, SAM 2.1 Hiera tiny, DINOv3 ViT-S/16 and PE-Core ran offline on rendered PNG files (tier B: the L0 / L1 study and the G7 identity study; tier C: the L4 variant-transfer study) and wrote frozen files that Rust replays ([ADR 0010](adr/0010-offline-learned-prior-protocol.md)). Those rows name the model, its weights revision and licence. A model output reaches a closed-loop run in exactly three ways, each as one acquisition proposal that a classical stage verifies and refines, never as a pose and never once per control step: (1) the preset `g7_clutter_learned` replays frozen SAM 2.1 + DINOv3 proposals at the G7 survey step (a replay of frozen files, not a live model; it is in the `regress` set); (2) the Studio *Vision Lab* replays a frozen L1 proposal as the prior of an E6-style contour run; (3) the same Vision Lab can, with `vg-ml-server` running and `torch` installed, request a proposal live on the scene's first still image and start that run from it (`F23`; opt-in, not run in CI, the run has no acceptance gate and no number in this file comes from it). Tier B and tier C images are far from the images those models were trained on.
- Everywhere else, rows marked *simulated prior* use a coarse boundary that `vg-eval` projects from ground truth and perturbs (3.6 px bias, 3.0 px jitter, 2.2 px wobble; `provider = "truth_perturbed_sim"`). Rows marked *frozen simulated prior* replay that same boundary from `assets/priors/*.json`. They measure the classical refinement stage, not a model.
- **No real (tier R) image has been processed.** Tier C (`PhysicallyRendered`) now has a committed 15-frame Blender 5.2.2 LTS Cycles E4 fixture (`assets/datasets/e4_tier_c_cycles/`, replayed deterministically in `crates/vg-studies/tests/tier_c_replay.rs` without requiring Blender in CI). Tier R (real camera data) remains unimplemented.
- **No embedded device has run.** The row marked *contract self-test* compares a desktop log with a perturbed copy of itself.
- Robot motion is kinematic (limits, optional first-order lag); no dynamics or contact.

**Sensor model.** Tier B images are rendered by the lit cell model of [ADR 0012](adr/0012-lit-cell-sensor-model.md) (overhead panel light, finite textured table, 3 mm brushed part with side walls, soft shadow and specular highlight). Every tier B number below was re-measured under it on 2026-12-06 (release builds, seeds as listed); before that change the images used the flat two-level model, and numbers that could not be re-run are labelled "measured under the flat model (before ADR 0012)". The L1 study is pinned to the flat model and was not re-measured. Tier A numbers do not depend on the renderer and were re-run unchanged (E0, G1 reference).

Wall-clock figures: tier B wall times are release-build figures from this re-measurement where a column says "release"; the E0 wall times are from the original debug test builds.

## Crate & Component Matrix

| Component | Status | Notes |
|---|---|---|
| `vg-core` | Implemented (PR #1, PR #5–#9, Phase 3, M1, Stereo PR 1) | Frames/units, `CalibrationBridge` (`to_vm_laser_plane`), `TrueCalibration`/`AssumedCalibration`, `LaserPlaneCalibration`, `LaserJointKind` (`VGroove | LapStep | FilletCorner`), `LocalSurfaceSeamObservation`, `ControllerStatus::{Searching, Approaching}`, `RecoveryEventKind::{SeamLocked, OverheadCoarseLocalized, CrossSensorCalibrationFault}`, `TaskCovariance2D` (`measurement_sigma_yaw_deg`, `calibration_sigma_yaw_deg`), `RecoveryEvent`, `StepRecord` (`assumed_world_se3_{tcp,cam}`, `has_ground_truth_poses`, `profile_3d_world_m`, etc.), `RunSummary` (`hold_fraction`, per-frame NEES/coverage & Wilson CI bounds), `DeterministicRng`, `ExperimentLog` schema. **Stereo (`F19`, ADR 0013):** `CameraId::{EyeInHandLeft, EyeInHandRight, ExternalLeft, ExternalRight}`, `StereoRigMode` (`Mono | WristStereo | CeilingStereo | DualStereo`), `StereoEyeMode` (`Binocular | LeftOnly | RightOnly`), `StereoRigCalibration`, `StereoPoint3D`, `StereoPlaneEstimate`, `StereoDiagnostics`, optional `CalibrationSet::{stereo_eih, stereo_ext}`, `PointSetObservation::{feature_depths_m, surface_normal_cam}`, and `LocalEdgeObservation::stereo`. |
| `vg-sim` | Implemented (PR #2, PR #3, PR #5, PR #6, PR #9, PR #10, Phase 1, Phase 3, M1, Stereo PR 1, Phase 3b) | Incremental UR5e workcell (`etendue`, `new_with_laser`, `new_with_calibration`), stateful `ActuatorState`, staged `PipelineLatencyModel`, Markov `BurstDropModel`, tier A variance propagation (ray-plane calibration term + separated measurement/calibration sigmas), tier B `PlanarShape` & `Surface3D` laser rasterizer + `LaserRenderHazards` + `SurfaceMesh3D` & `render_surface_overhead_image` + `render_surface_stereo_view`, `LaserCalibrationMismatch`, directional `GlareSpot::specular_lobe_rad`. **Stereo (`F19`):** wrist (`rig_eih`, `80 mm` baseline) and ceiling (`rig_ext`, `240 mm` baseline) stereo rigs via `etendue_scene::RigLayout` + `FrameGraph`, `StereoCalibrationMismatch`, and `sample_elevated_lit_intensity` for elevated/tilted 3D parts. **Photometric (`F24` / `F16` / ADR 0014):** shared `calib-light-physics` renderer (`Shading::Photometric`, `PhotometricConfig`, `OverheadPanel | CoaxialRing | LowAngleDarkfield`, `Unpolarized | CrossPolarized | ParallelPolarized`, thin-lens DoF PSF, EMVA 1288 readout, and UR5e `ArmCapsule` cast shadows & external view occlusion). |
| `vg-perception` | Implemented (PR #3, PR #6–#10, G1, Phase 3, M1, Stereo PR 1–2) | `extract_line_lsd` (LSD-like gradient-region detector), `extract_unknown_contour` (`strict_hint = true` default + `hint_missed_fallback`), `track_local_edge` with glare detection, optical-axis focus table projection & calibrated ray-plane `TaskCovariance2D` (`1/N` scaling, `table_z_sigma_mm`), `reacquire` 3-tier recovery, `prior` coarse-prior providers + two-pass refinement (classical Otsu, `ShapeSelectOtsuProvider`, `OutlineMatchPriorProvider`, `GlareSuppressConfig`, frozen-file replay; no learned model or truth-fed simulator lives in the crate), and `laser3d` (`LaserSeamTracker`, joint-aware fitters, overhead coarse localization & cross-sensor watchdog). L1: `flatten_illumination`, `ShapeDescriptor`. G1: `part_pose::measure_part_pose`. **Stereo (`F20`, `F21`):** `stereo::CalibratedStereoPair` (`triangulate_pixel_pair` `< 10 um` distorted round-trip, calibrated `N = 500` 3D NEES in `[2.65, 3.35]`, `project_epipolar_curve`), `StereoCalibrationWatchdog` (flags `0.25 deg` and `2.5 deg` pitch drift cleanly, `0/30` nominal false alarms), `measure_stereo_part_pose`, `acquire_stereo_contour` (`G2` 3D contour plane), `localize_surface_from_stereo_overhead` (`G3` passive 3D seam localization), and `StereoEdgeTracker` (binocular fusion, clean-eye fallback under coaxial glare, and unsaturated disagreement watchdog). |
| `vg-control` | Implemented (PR #2, PR #3, PR #6, PR #7, PR #9, PR #10, G1, Phase 3, M1, Stereo PR 2) | `DlsVelocityResolver`, `PbvsController` (with 6-DOF Kabsch SVD in `estimate_world_se3_object` when `feature_depths_m` is present), `IbvsController` (per-feature online `Z_i`), `Hybrid25dController` (online mean `Z_i` and normal `n`), `ContourFollowerController` (2-state linear velocity Kalman filter `EdgeStateEstimator` tied to `max_stale_s`, opt-in `BoundMpcGovernor` speed governor, surface `z_m` standoff regulation, `latch_stop`), opt-in `FovReferenceGovernor` for pose reach (`governor.rs`), 6-DOF `Surface3dController` (with `max_pos_sigma_mm` observability hold), `OpenLoopPathController`, resettable `SafetyMonitor` (staleness hysteresis, `clear_loss_timer`, `latch_stop`). G1: `GuidanceLaw` trait + 6-DOF `SE(3)` `TargetPoseFilter`. Removed on 2026-12-08 after negative studies (code in git history): `UncertaintyPolicy::{CovarianceAware, HeuristicConfidenceGate}` + `MeasurementConsistencyGate`, `GlareTiltController`, `AdaptiveIbvsController`. |
| `vg-eval` & `vg-cli` | Implemented (PR #2, PR #3, PR #5–#10, G1, Phase 1–4a, M1, Stereo PR 1–2, B1, PR B) | Scenario registry `scenarios/` (`SCENARIOS: &[ScenarioSpec]`) and `ScenarioOverrides` (`C13`, `C14`); deterministic runners as `LoopMode`s over one loop core (`sim_loop.rs`, ADR 0015; golden-log guard `tests/golden_logs.rs`, run with `--release --ignored`; image runner: live-frame Tier-3 verification, `reject_glare_stations` independent of policy, `PerturbedMaskPriorProvider` moved here from `vg-perception`), E0–E6 + G1 scenario families (52 presets: 33 `Showcase`, 19 `Regression`), performance-regression set `vg-cli regress` against `crates/vg-eval/regression/baseline.json` (`regression.rs`), per-frame NEES/coverage + Wilson 95% bounds, `vg-cli study` (`dynamic-estimator`, `stereo-pose-reach`, `stereo-glare`, `photometric-polarization`, `bound-mpc`, `fov-governor`), `export-blender` + `replay-dataset --compare` (`R2`/`T6`), `l4-export-spec` + `l4-eval` (`variant_transfer.rs`, `L4`/`G6`), `--stereo`/`--elevation-mm`/`--tilt-deg`/`--estimator`/`--shading` CLI flags (`clap` `ValueEnum`s, one module per subcommand, `C16`), E5 11-scenario laser suite. G1: `pose_reach` runner & Monte Carlo. L0/L1/L4 + Tier C: `learned_study`, `l4_variant_transfer`, `stereo_perception`, `stereo_guidance`, and `tier_c_replay` suites. |
| `vg-studies` | Implemented (PR B, `C17`) | Research studies split out of `vg-eval`: L1 learned priors (`learned_study`), L3 sequence tracking, L4 variant transfer, Blender export, the embedded replay contract, the benchmark suite, the `vg-cli study` paired studies and the truth-free MapMaker. Used by `vg-cli` and `vg-server`; its whole-study tests run in the release `regress` CI job. |
| `vg-server`, `web/`, `ml/` | Implemented (PR #4, PR #6–#10, Studio UX overhaul, Phase 2–4a, G1 API, Stereo PR 1–3, Vision Lab `F23`) | Axum API with gzip compression (`CompressionLayer`, `C4`) serving captured `tracker_input` and `re_render` frames (`FrameCamera` supporting `eih \| ext \| eih_left \| eih_right \| ext_left \| ext_right`, synchronized `GET /api/runs/{id}/stereo-frame/{step}?rig=eih\|ext`), `StereoRigWire` geometry, `RunRequest::{stereo_rig, part_elevation_mm, part_tilt_deg, bound_mpc, fov_governor}`, `GET /api/scenarios` (showcases; `?include=regression` for all presets), compare presets `stereo_vs_mono_{pose_reach,glare}` and `contour_bound_mpc`, `RunResponse.surface_mesh`, `GET /api/scenarios/{slug}/config`, `POST /api/run-config`, `POST /api/preview-scene`, and **Vision Lab (`F23`, `L4`)** endpoints (`GET /api/ml/status`, `/api/learned/studies*`, `/api/learned/propose`, `/api/learned/run-guidance`, `/api/learned/l4/{catalog,scenes/*,images/*,run-guidance}`). `@vitavision/*` Guidance Studio: `Studio \| Vision Lab (L1 & L4) \| Editor \| Compare \| Trials \| Sweep`; plus `uv`-managed Python sidecar (`ml/` with `PE-Core-S/16` & `DINOv3` correspondence). |

## Documentation: the book

`book/` is an mdBook (roadmap S2, partial). Written: preface, chapters 1–13 (chapter 13, *Detecting and following 3D objects*, covers G7: object model from a mesh, chamfer cold start, edge tracker and covariance, clutter and the identity study, follow results and runtimes, all quoted from the G7 sections below; its three figures come from `book/scripts/make_figures_ch13.py`), experiments catalogue (now chapter 14, with the eight G7 presets and the G7 studies added; written for the 30 scenarios that existed then and the L1 study; updated on 2026-12-08 for the 38 current presets, with the two removed scenarios kept as a note), references (now chapter 15; expanded in `C11` with verified 2020–2026 literature on predictive/constraint-based control, active inspection, adaptive Jacobian servoing, foundation encoders, VLM/world-model geometry diagnostics, and SIM methodology, linked via chapter reference sections and backed by `docs/literature/INDEX.md`). Chapter 11 (learned perception) describes the L1 study below and quotes the output of `vg-cli learned-eval --priors assets/priors/learned/l1_clutter --split heldout`; its two figures are computed from the committed `results.json` by `book/scripts/make_figures_ch11.py`. All multi-seed policy, glare-viewpoint, and estimator comparisons in this file now come from `vg-cli study` (`C9` / `T9`) rather than scratch programs, and `scripts/sim_ledger.py --check` validates `docs/dev/sim-memory.jsonl` + `docs/literature/` in CI (`ml/tests/test_sim_and_literature.py`). The first part added three single-run observations, all reproducible with the commands printed in the book:

- **Camera retreat (tier A, `g1_pose_reach_wide_start`, seed 1004, with the filter):** IBVS backs away to a stand-off error of 134.8 mm at 0.72 s and still succeeds (path 258.6 mm); hybrid 2.5D and PBVS do not retreat (paths 43.6 mm and 30.9 mm). Seed 1109 with IBVS and the filter: part leaves the image, singularity guard (minimum manipulability 0.00004), latched stop 552.7 mm from the goal.
- **Success by start rotation (tier A, `g1_pose_reach_wide_start`, N = 200, base seed 1000):** every failure of IBVS with the filter (30/200) has a start rotation of at least 130°; grouped counts are in book chapter 5.
- **Cause of the 240 ms delay limit (tier B, `g1_pose_reach_nominal`, seed 702, `--delay-ms 240`):** before `H15`, observation age cycled around `max_stale_s = 250 ms` so the law chattered (233 Track / 267 Hold steps). With `H15` staleness hysteresis (`stale_clear_margin_s = 0.02 s`, `min_hold_s = 0.03 s`), once an observation goes stale near `max_stale_s`, `SafetyMonitor` holds cleanly through the 250 ms boundary, latches `Stopped` after 0.5 s without chatter, and ends 63.820 mm from the goal (`lost_steps = 262`, `wall = 1.65 s` release). At 320 ms every observation is stale and the law stops after 0.5 s. One seed only.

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

## Studio showcases and regression set

Every preset has a `ScenarioCategory` (`vg-cli list` prints `show` or `regr`).

| Category | Count | Where it is used | Presets |
|---|---:|---|---|
| `Showcase` | 33 | Listed in the Studio (`GET /api/scenarios`) and run by `vg-cli regress` | `e1_external_line_open_loop`, `e2_unknown_contour_suite`, `e3_dynamic_constant_velocity`, `e3_dynamic_sinusoidal`, `e3_multirate_occlusion_recovery`, `e4_eye_in_hand_contour_follow`, `e4_photometric_cross_polarized`, `e5_{tilted_plane_laser, curved_surface_seam, lap_joint_laser, fillet_corner_laser, variable_gap_adaptive_speed, blind_search_and_lock, overhead_guided_laser_lock, cross_sensor_calib_watchdog, spatter_and_moving_seam}`, `g1_pose_reach_{nominal, calib_mismatch, wide_start}`, `g7_{dome_conveyor_wobble, snowflake_turntable_tilt, occlusion_reacquire, dome_fast_motion, clutter_classical, clutter_proposals, housing_turntable, housing_turntable_photometric, clutter_learned}`, `g8_static_{measure, guide, guide_occluded, guide_calib_error, guide_joint_error}` |
| `Regression` | 19 | Hidden from the Studio (`GET /api/scenarios?include=regression` lists them); run by `vg-cli regress` | `e0_*` (5), `e2_hybrid_textured_ablation`, `e3_false_proposal_rejection`, `e4_{open_loop_baseline, occlusion_hold_stop, harsh_photometric, photometric_metallic_glare, servo_lag_burst_loss, specular_glare}`, `e5_{laser_calib_mismatch, grazing_ray_guard}`, `e6_prior_guided_acquisition_{moved, scaled}`, `g1_pose_reach_{reference, latency}` |

**`vg-cli regress`** runs the gate of all 52 presets at their own seeds plus two fixed-seed pose-reach Monte Carlo cases (`g1_pose_reach_nominal`, `g1_pose_reach_calib_mismatch`; base seed 1000, 10 trials per law variant, all 7 variants) and compares pass/fail and the tracked metrics (cross-track RMS / p95, yaw and stand-off RMS, coverage, progress, hold fraction, recovery count, NEES, lateral coverage, lock time; final position / rotation error, convergence time, lost frames and FOV-exit steps for pose reach; per-law success rate and p50 final position / rotation error for Monte Carlo) with `crates/vg-eval/regression/baseline.json` (`vg-regression/1`). Tolerance `|current − baseline| ≤ 0.005 + 0.02·|baseline|` by default; `--wall-factor F` fails a case whose wall time exceeds `F · baseline + 200 ms`. Cases that run on every core are not budgeted (`wall_time_scales_with_cores`): the Monte Carlo cases (trials on every core; the 4-core CI runner took 9× the development machine's time for them, single-run cases about 3×) and the G7 and G8 presets, whose mesh renderer uses `render_threads: 0`.

- **Baseline (committed 2026-12-08, release build on the development Mac, `etendue@c412a90`, `vision-metrology@74faeee`):** 40 cases, 38 pass their gate. The two gate failures are by design and recorded as such: `e5_laser_calib_mismatch` (stand-off bias under laser-plane mismatch, `H20`) and `g1_pose_reach_calib_mismatch` with its default PBVS law (3.0005 mm final error). The Monte Carlo case on `g1_pose_reach_calib_mismatch` reproduces the separation of the N = 50 table below at N = 10: unfiltered IBVS and hybrid 10/10, every other law 0/10. Sum of case wall times 63.1 s for those 40 cases at the time.
- **CI:** job `regress` (release) runs `vg-cli regress --check --wall-factor 8` and `cargo test --release -- --ignored --skip stereo_glare_win_rates` (the whole-study tests `benchmark.rs::benchmark_suite_runs_across_all_tiers_deterministically` and `l1_learned_priors.rs::{heldout_gate_outcome_matches_the_recorded_one, classical_and_simulated_rows_need_no_prior_files}` are `#[ignore]` in the debug `cargo test` run).
- **G7 cases (added 2026-12-08):** the four G7 showcases extend the baseline to 44 cases; every earlier case is unchanged apart from wall time. They track follow and estimate RMS, follow p95, NEES, lock and re-acquisition time, lost frames after lock-on, symmetry flips and FOV exits (sum of their wall times about 19.5 s).
- **G7 cluttered-scene cases (added 2026-12-08, ADR 0017):** `g7_clutter_classical` and `g7_clutter_proposals` extend the baseline to 46 cases as new entries; every earlier entry is unchanged. Cluttered cases also track `scene_found_correct` and `understand_latency_s`. `g7_clutter_classical` fails its gate by design (it follows the same-geometry twin; 173.6 mm follow RMS), like the two calibration-mismatch cases. The two cases take about 3.5 s; the whole `regress --check --wall-factor 8` command took **76 s** (46 cases, release, development Mac).
- **Mesh-derived case (added 2026-12-08):** `g7_housing_turntable` (mesh-derived workpiece, see *Mesh-derived workpieces*) extends the baseline to 47 cases as a new entry; every earlier entry is unchanged. Its own wall time is about 5.5 s.
- **Learned-proposal case (added 2026-12-09, `F29`):** `g7_clutter_learned` (frozen real-model proposals, see *G7 scene identity*) extends the baseline to 48 cases as a new entry; every earlier entry is unchanged. Wall time about 1.5 s.
- **G8 cases (added 2026-12-09, ADR 0018):** `g8_static_{measure, guide, guide_occluded, guide_calib_error}` extend the baseline to 52 cases as new entries; every earlier entry is unchanged (the diff of `baseline.json` is additions only). They also track `final_tool_mm` / `final_tool_deg`, `blind_fraction` and the measured `object_pos_mm` / `object_rot_deg`. Their wall times are about 3 + 6 + 6 + 6 s (all cores, so not budgeted by `--wall-factor`).
- **G8 amendment (2026-12-10):** the four G8 entries gain `true_blind_fraction` (the truth-scored blind share after lock-on; 0, 0, 0.642, 0.650) and `g8_static_guide_joint_error` is a new entry (53 cases); no other entry changed (the diff of `baseline.json` touches G8 entries only, wall times of the old entries kept).
- **Photometric case (added 2026-12-09, `F37`; re-measured 2026-12-10):** `g7_housing_turntable_photometric` (see *G7 photometric mesh renderer*) extends the baseline to 54 cases as a new entry, spliced into the G8 baseline from a full `regress --bless` in which every other case's metrics were identical to it. Wall time about 9 s.
- **Wall time (re-measured 2026-12-08, release, 12-core M4 Pro development Mac, other jobs loading the machine, so a few seconds of noise):** the whole `regress --check --wall-factor 8` command over the 44 cases took **73 s** after the G7 performance work (sum of case wall times 73.1 s: the two Monte Carlo cases 28.8 s, the four G7 cases 7.0 s), against 86 s with the code before it (G7 cases 19.1 s) in back-to-back runs. The `wall_ms` fields of `baseline.json` were not refreshed.
- **Intended changes** are re-blessed with `cargo run --release -p vg-cli -- regress --bless`, and the diff of `baseline.json` is reviewed with the PR.
- `vg-cli regress` replaces `vg-cli suite --strict`, which ran the 14 presets of the former `RegressionSuite` category (14/14 passing on 2026-12-06) and compared no metrics.

### Per-stage wall time (`F32`)

Every step of every run logs `StepRecord.stage_wall_ms` (host wall time per stage, ms) and the run summary carries the per-stage `stage_wall_p50_ms` / `stage_wall_p95_ms` (nearest rank over the steps that ran the stage). A stage that did not run in a step is absent, never 0. G7 object follow measures `render` (simulated camera, simulator cost), `understand` (survey frame), `detect` (cold-start detection), `track` (frame-to-frame tracking and the refinement after a detection) and `control` (filter update plus controller). The E0 / image / laser / pose-reach runners measure only `control` and their whole capture hook as one `capture` block (render plus perception, not split). The timer lives in the shared loop kernel (`sim_loop::StageTimer`); timing is `None` on `wasm32` (no clock), in replayed datasets and in logs that predate it. It is host- and load-dependent, never feeds simulated time or any control decision, and the golden-hash / wire-contract scrubs remove its keys, so `log_hashes.json` and `regression/baseline.json` are unchanged. The Studio shows it as a stacked "Stage wall time" card in the timeline dock and a "Timing" block in the Inspector (p50 / p95 per stage and the rate perception + control would allow against the camera rate).

Measured with `vg-cli run <preset>` in release on the 12-core Apple M4 Pro development Mac, 2026-12-09 (one run each, render on all cores, 640 × 480, camera 30 Hz, 100 steps per second of simulated time). Perception + control is the per-frame sum over the frames that ran a perception stage.

| Preset | render p50 / p95 | understand p50 | detect p50 | track p50 / p95 | control p50 / p95 | perception + control p50 / p95 | rate possible (p95) |
|---|---:|---:|---:|---:|---:|---:|---:|
| `g7_dome_conveyor_wobble` | 3.11 / 3.60 | none | 80.3 (once) | 2.59 / 2.76 | 0.003 / 0.014 | 2.60 / 2.78 | 360 Hz |
| `g7_snowflake_turntable_tilt` | 3.41 / 6.98 | none | 89.7 (once) | 1.84 / 2.01 | 0.003 / 0.017 | 1.86 / 2.03 | 492 Hz |
| `g7_clutter_proposals` | 8.73 / 20.0 | 148.5 (once) | none | 2.62 / 3.30 | 0.003 / 0.018 | 2.64 / 3.46 | 289 Hz |
| `g8_static_guide_occluded` (static camera 1920 × 1200 at 15 Hz, added 2026-12-09) | 35.0 / 38.8 | none | 574 (once) | 7.4 / 7.8 | 0.002 / 0.009 | 7.5 / 7.8 | 128 Hz |

Reading: once locked, tracking plus control costs 2 to 3.5 ms per frame on this machine, well inside the 33 ms camera period; the one-off cold start (detection 80 to 90 ms, survey and understand about 150 ms) is what exceeds a frame period, and sits above the p95 because it runs once per run. Render is simulator cost and is excluded from the rate. These are one-machine numbers (not a deployment target such as the i.MX95, `F31`'s per-target re-measure applies) and one run each.

### Live run mode (`F33`)

The Studio's **Run live** computes the scenario on the server while the browser watches it: `POST /api/live` registers the run, `GET /api/live/{id}/events` (Server-Sent Events) starts it on a blocking thread and streams `start` (scene skeleton, camera period), one `step` per step (the `StepRecord`, the arm's link poses, and the measured `rtf`, `lag_ms`, `pipeline_ms`, `render_ms`, `over_budget`), `frame` (the image the tracker processed, base64 PNG, with its overlay and `encode_ms`) and `done` (summary and the `run_id` of the finished run, which is cached like any run and replays through the normal endpoints, including `GET /api/runs/{id}`). Dropping the connection or `DELETE /api/live/{id}` cancels the run at its next step (the loop kernel's `StepSink` returns `Break`) and frees the entry; two live runs at most; a G1 pose-reach scenario is refused with a 400 (its scene needs the seeded draw, known only after the run). The hook is `vg_eval::RunOptions::step_sink` in the shared loop kernel, so every runner family supports it; with no sink nothing changes (golden hashes, preset pins and `regression/baseline.json` untouched; `crates/vg-eval/tests/step_sink.rs` checks that a sink changes no byte of a G7, E4 and E0 log and that `Break` cancels).

What it is: pacing of *emission*. After step `i` the sink sleeps until the wall time since the stream started reaches the end of that step in simulated time, so a pipeline that keeps up streams at real-time factor 1.0; a step that computes slower than its simulated period is emitted as soon as it is done and the factor drops below 1. Wall time never feeds simulated time, modelled latency or control (invariant 7); the sink's own time (sleep, send) is excluded from `wall_step_ms`, the stage times and `total_wall_time_ms`, so a live run's cached log equals a normal run's after the wall-clock scrub (`crates/vg-server/tests/live.rs` compares them). Each `step` event says whether the step's perception + control (understand + detect + track + control; render is simulator cost and excluded) exceeded the camera frame period; runners that do not split render from perception report no figure there. The Studio shows a one-row readout (bar of perception + control against the camera period with the muted render segment, real-time factor, over-budget count, worst step with its stage), labelled *measured on this host, not hardware-in-the-loop*.

What it is not: not hardware-in-the-loop and not a deployment measurement. The simulated camera, the render and the PNG encoding share the host's cores with the pipeline; the pipeline time is the measured per-stage time of the same code, on this machine. The real-time factor includes the simulator's render, so it can fall below 1 while the pipeline alone keeps up. No capture latency of a real camera, no transport, no operating-system jitter of a target. PNG encoding runs on its own thread, at most one frame every 66 ms and never while the previous one is still encoding (about 15 frames per second at most), and is reported apart (`encode_ms`, `encode_total_ms`). The 3D view of a cluttered G7 scene lacks its distractors until the run ends (the scene report is built by the run); the Inspector verdict appears at `done`.

Measured on the 12-core Apple M4 Pro development Mac (macOS 27.2.1), release build, 2026-12-09, one live run each of the full showcase through `POST /api/live` read by a local client (`vg-server --port`), 640 x 480 frames, camera 30 Hz (period 33.3 ms), 100 steps per second of simulated time:

| Preset | steps | wall (s) | final RTF | over-budget frames | worst step | perception + control p50 / p95 (ms) | frames sent | PNG encode mean / max (ms), size |
|---|---:|---:|---:|---:|---|---:|---:|---|
| `g7_dome_conveyor_wobble` | 1000 | 10.1 | 0.997 | 1 of 334 | 77.0 ms detect, step 0 | 3.2 / 3.7 | 99 | 16.7 / 19.9, 204 KB |
| `g7_snowflake_turntable_tilt` | 1000 | 10.1 | 0.996 | 1 of 334 | 86.5 ms detect, step 0 | 2.4 / 2.8 | 99 | 14.6 / 15.3, 211 KB |
| `g7_dome_fast_motion` | 400 | 4.1 | 0.991 | 1 of 134 | 77.3 ms detect, step 0 | 3.3 / 3.7 | 39 | 15.2 / 17.4, 205 KB |
| `g7_clutter_proposals` | 500 | 5.1 | 0.993 | 1 of 167 | 71.7 ms understand, step 0 | 2.8 / 3.1 | 49 | 12.5 / 13.1, 216 KB |

Reading: the only over-budget frame of each run is the first, the cold start (detect or understand), which also drives the lowest real-time factor of the run to about 0.06 at step 0 (up to 158 ms behind simulated time) before the loop catches up, and leaves the final factor just under 1. Once locked, perception + control takes 2 to 4 ms of a 33 ms frame period. The render p50 was 3.6 to 8.6 ms, up to 70 ms on the first frame. PNG encoding cost 12 to 17 ms per 204 to 216 KB frame (1.2 to 1.7 s per 10 s run) on its own thread, so it did not delay a step; that cost, paid on the simulation thread, is why encoding is threaded and capped at about 15 frames per second. The clutter run's understand stage read 71.7 ms here against 148.5 ms in the F32 table above (one run each, different load; not resolved). A stopped live run keeps its steps on screen but is not replayable.

### G7 hot-path benchmarks

`cargo bench -p vg-eval --bench g7_hot_paths` (criterion 0.8, `crates/vg-eval/benches/g7_hot_paths.rs`; inputs as in `tests/g7_object_tracking.rs`: default workcell, 640 × 480 wrist camera, 2 × 2 supersampling, cast shadows, workpiece on its platform). Release, 12-core Apple M4 Pro (8 performance + 4 efficiency cores), 2026-12-08; each cell is the median of three interleaved criterion runs (each reporting its own median) of the code before and after the G7 performance work, while other jobs used part of the machine, so all-core figures carry a few percent of noise. Every output is bit-for-bit unchanged (golden log hashes, `regress` metrics).

| Bench | Before (ms) | After (ms) | Change |
|---|---:|---:|---:|
| `mesh_render_640x480/dome_t1` (one thread) | 18.29 | 17.40 | −5 % |
| `mesh_render_640x480/dome_all_cores` (as the G7 presets) | 6.33 | 2.98 | −53 % |
| `mesh_render_640x480/snowflake_t1` | 16.25 | 16.15 | −1 % |
| `mesh_render_640x480/snowflake_all_cores` | 6.88 | 2.95 | −57 % |
| `track_object_pose_640x480/dome` | 14.24 | 2.60 | −82 % |
| `track_object_pose_640x480/snowflake` | 2.84 | 1.61 | −43 % |
| `detect_object_pose_640x480/dome_cold` | 119.1 | 55.2 | −54 % |
| `detect_object_pose_640x480/snowflake_cold` | 73.2 | 61.5 | −16 % |

End to end, `vg-cli run` (release, including writing the log JSON) takes 1.93 s instead of 6.35 s for `g7_dome_conveyor_wobble` and 1.69 s instead of 3.27 s for `g7_snowflake_turntable_tilt` (300 frames each; three runs, all within 0.02 s).

What changed: 95 % of a tracker solve was `DepthRaster::rasterize` testing every pixel of each triangle's bounding box; it now tests each row only over the columns where the exact test's three edge forms are at least `−2·10⁻⁹·S` (`S` bounds the kernel's rounding), which provably skips only pixels the kernel rejects, and an equivalence test checks it against the full box on 3000 random, degenerate, edge-on and pixel-aligned triangles. The tracker rasterises the overlay's hidden-line buffer on its last pass only. In the renderer, the sequential noise draw (about a third of an all-core frame) runs on its own thread while the frame renders; workers take 8-row bands from a queue and rasterise, compute vertex irradiance for and shade each band in one pass; the platform and table shadow masks are built in two shared parallel rounds. Measured and dropped (below 3 % or slower): reusing frame-sized render buffers across frames, reusing the tracker's depth raster across passes, stack buffers in the tracker's normal search, a depth-only fast path for pixels inside a triangle (−10 % dome, +4 % snowflake), splitting shadow rasterisation by texel rows, one fewer render worker beside the noise thread; caching `cap_faces` per model was not tried (about 3000 vertex tests per frame). The single-thread render is dominated by per-sub-sample triangle tests, shading and the sequential noise; the all-core render is now bounded by the 2.5 ms noise draw.

Mesh-derived workpieces (`2026-12-08`): the bench adds `turned_housing` at its 0.45 m stand-off (detection from 0.49 m, yaw 250°). Same machine, before = the local-workpieces commit, after = this change, criterion medians; the dome rows were re-run alternately on an idle machine (the all-core cells still carry a few percent of noise). The built-ins take the same code paths as before; only a `None` check was added.

| Bench | Before (ms) | After (ms) |
|---|---:|---:|
| `mesh_render_640x480/dome_t1` | 17.12 | 16.75 |
| `mesh_render_640x480/dome_all_cores` | 3.32 | 3.70 (noisy: 2.99–5.03) |
| `mesh_render_640x480/snowflake_t1` | 15.74 | 15.88 |
| `mesh_render_640x480/snowflake_all_cores` | 3.34 | 2.95 |
| `mesh_render_640x480/housing_t1` (23,998 render triangles, smooth shading, shadows) | — | 90.3 |
| `mesh_render_640x480/housing_all_cores` | — | 19.2 |
| `track_object_pose_640x480/dome` | 2.57 | 2.50–2.56 |
| `track_object_pose_640x480/snowflake` | 1.56 | 1.58 |
| `track_object_pose_640x480/housing` (4,000 tracker triangles, contours + creases) | — | 4.38 |
| `detect_object_pose_640x480/dome_cold` | 52.7 | 53.3 |
| `detect_object_pose_640x480/snowflake_cold` | 59.4 | 59.8 |
| `detect_object_pose_640x480/housing_cold` (contours per yaw hypothesis) | — | 136.5 |

With the model tolerance and the weak-yaw search (`2026-12-08`, later the same day, on a busier machine: the dome rows read 3.14 ms tracking and 71.6 ms detection in the same session), `detect_object_pose_640x480/housing_cold` takes 217 ms: the 8 yaw-turned refinements add about a fifth relative to the dome. Tracking is unchanged relative to the dome (5.08 ms). The built-ins skip both additions.

The housing's render is dominated by its 24k render triangles (per-sub-sample triangle tests, per-vertex irradiance) and their shadow rasterisation; `g7_housing_turntable` runs 300 frames in about 5 s on all cores.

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
| `e1_external_line_open_loop` | B | 201 | 2.79 s / 64 ms | 0.039 / max 0.171 | 0.006 | LSD-like line -> `pixel_to_plane` -> open-loop path |
| `e2_unknown_contour_suite` (`kidney`) | B | 202 | — | 0.047 (vs 0.349 stair) | — | `max 0.135 mm`, large-offset defect detected (`offset_defect=true`) |
| `e2_unknown_contour_suite` (`bracket_l`) | B | 202 | — | 0.053 (vs 0.371 stair) | — | `max 0.205 mm`, concave L-corner tracked, `offset_defect=true` |
| `e2_unknown_contour_suite` (`plate_with_hole`) | B | 202 | — | 0.053 (vs 0.374 stair) | — | `max 0.169 mm`, `holes_detected = 1`, `offset_defect=true` |
| `e2_unknown_contour_suite` (`plate_with_distractor`) | B | 202 | — | 0.056 (vs 0.366 stair) | — | `max 0.150 mm`, `distractors_ignored = 1`, inward `-40 mm` large-offset defect detected (`offset_defect=true`, required in `H8`) |
| `e2_unknown_contour_suite` (`vg-cli run`, offset-path follow on `kidney`) | B | 202 | 0.99 s / 74 ms | 0.391 / max 0.482 | 2.177 | **Passes** (`H1`, `H8`): `-3.0 mm` lateral offset path tracked cleanly (`success=true`) |
| `e4_eye_in_hand_contour_follow` (Closed-Loop) | B | 401 | 4.49 s / 0.99 s | 0.476 / max 2.747 | 3.043 | Unseen `Kidney`, `20 Hz` `EdgeTracker`, `4.5 mm / 2 deg` step shift; `final 0.236 mm`, **3.05×** lower RMS than open-loop (`vg-cli compare`) |
| `e4_open_loop_baseline` | B | 401 | 4.49 s / 75 ms | 1.449 / max 3.292 | 3.364 | Same disturbance without live feedback (`final 3.292 mm`). Uncompensated reference baseline (`H3`: `max_cross_track_rms_mm = None`, `success=true`) |
| `e4_occlusion_hold_stop` | B | 403 | 2.49 s / 0.41 s | 0.214 / max 0.240 | 2.277 | Full-frame occlusion triggers `Hold` (0.82 s) -> latched `Stopped` (1.32 s) |

Under the flat model (before ADR 0012) the same rows were: E1 0.044 / 0.179 mm; E2 refined boundary 0.028 / 0.042 / 0.036 / 0.039 mm; E2 run 0.543 mm, yaw 6.065°; E4 0.485 / 2.745 mm, yaw 2.938°, 3.02× better than open loop (1.466 mm). The lit images move the refined E2 boundaries by 0.01–0.02 mm (still about 1/15 of a pixel) and the E4 yaw RMS from just under to just over 3.0°.

**E4 yaw gate re-baselined (3.0° → 3.5°).** The old 3.0° gate sat on the measured value: over ten seeds (`cargo test --release -p vg-studies --test seed_studies -- --ignored --nocapture`, about 3 minutes) the E4 yaw RMS averaged 2.96° (maximum 2.98°) under the flat model and 3.05° (maximum 3.06°) under the lit one, so the single-seed pass by 0.06° was not a margin. All E4-family scenarios that inherited 3.0° now carry 3.5° ([ADR 0012](adr/0012-lit-cell-sensor-model.md); before / after values in [`docs/BACKLOG.md`](../BACKLOG.md), "Re-baselined gates").

**E4 under added delay** (`vg-cli sweep e4_eye_in_hand_contour_follow --delays-ms 0,40,80,120,160,200,240,280`; tier B, seed 401, one run per delay, no estimator; `0.93–1.00 s` wall per run, release). The scenario's own delay is 15 ms, at which it passes with a yaw RMS of 3.043° against the 3.5° gate.

| Delay (ms) | 0 | 40 | 80 | 120 | 160 | 200 | 240 | 280 |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| Cross-track RMS (mm) | 0.428 | 0.539 | 0.630 | 0.717 | 0.792 | 0.881 | 2.917 | 2.914 |
| Yaw RMS (deg) | 2.345 | 3.439 | 4.045 | 4.641 | 5.187 | 5.844 | 0.292 | 0.372 |
| `success` | true | true | false | false | false | false | false | false |

From 80 ms on the run fails its **yaw** gate (3.5°; at 40 ms it passes by 0.06°) while cross-track stays inside 1.0 mm up to 200 ms. At 240 ms (`H15` staleness hysteresis enabled) once the observation age reaches `max_stale_s = 0.25 s`, `SafetyMonitor` holds without Track/Hold chatter (previously `yaw = 15.681°`) and latches `Stopped` identically to 280 ms (the small yaw value belongs to a stopped robot). Under the flat model (before `H15`) the yaw RMS was 2.317° at 0 ms and 3.346° at 40 ms.

### PR #5 Perturbation Baselines (`vg-cli bench --tier all --seeds 3 --base-seed 500`, release build, 3 seeds per row)

Three seeds are enough for regression tracking, not for a success-rate claim. "Bench tier" is the perturbation set of the benchmark, unrelated to the evidence tier.

| Bench tier | Scenario | Tier | Mean CT RMS (mm) | Worst Max (mm) | Mean Yaw RMS (deg) | Mean Jerk (rad/s^3) | Coverage | Recoveries |
|---|---|---|---|---:|---:|---:|---:|---:|
| `Nominal` | `e0_line_follow_disturbance` | A | 1.342 | 5.218 | 0.744 | 93.36 | 99.4% | 3 |
| `Nominal` | `e4_eye_in_hand_contour_follow` | B | 0.476 | 2.751 | 3.053 | 466.83 | 99.6% | 3 |
| `Photometric` | `e4_harsh_photometric` | B | 0.472 | 2.838 | 2.951 | 484.88 | 99.6% | 3 |
| `Timing` | `e4_servo_lag_burst_loss` | B | 0.616 | 3.148 | 2.354 | 583.11 | 88.9% | 17 |

All rows pass 3/3 (the bench applies each scenario's own gate). `recoveries` now counts mid-run recovery transitions after initial acquisition (`H17`: `0` on undisturbed runs, `17` on `Timing` bursts). Bench wall time per three-seed row (release): 6.5 ms (tier A), 2.9 s, 9.4 s, 3.0 s. Under the flat model the three tier B rows were 0.484 / 0.490 / 0.617 mm mean cross-track RMS.

### PR #6 Uncertainty Propagation & Glare Ablation (tier B, synthetic image)

NEES (`0.5 * e^T P^-1 e` using full 2×2 task covariance `[var_lat_mm2, cov_lat_yaw; cov_lat_yaw, var_yaw_deg2]`, `H12`) and 95% coverage are now counted **once per distinct camera frame (`seq`)** (`H22`). Glare-station rejection (`reject_glare_stations = true`) is decoupled from policy selection (`H13`), and path progress (`final_progress_frac`) + `hold_fraction` are reported next to RMS:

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

**`N = 30` uncertainty-policy study — closed, negative, code removed 2026-12-08.** Measured with `vg-cli study uncertainty-ablation --seeds 30 --base-seed 406 --shading lit` (release, 270.7 s total wall) before the `CovarianceAware` / `HeuristicConfidenceGate` policies, `MeasurementConsistencyGate`, the scenario and the study were removed; the command no longer exists and the code is in git history. The numbers remain the evidence for the removal:

| Arm | Pass (LB95%) | CT RMS mean [95% CI] (mm) | Yaw RMS (°) | Progress | Hold frac | Jerk (rad/s³) | NEES | Lat Cov95 [95% CI] (%) | Wall (s) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `nominal` | 30/30 (91.7%) | 0.203 [0.198, 0.207] | 2.71 | 0.287 | 0.004 | 508.4 | 0.090 | 99.9 [99.7, 100.0] | 90.68 |
| `heuristic_gate` | 30/30 (91.7%) | 0.158 [0.145, 0.171] | 1.83 | **0.087** | **0.704** | 400.3 | 0.080 | 100.0 [99.9, 100.0] | 89.46 |
| `covariance_aware` | 30/30 (91.7%) | 0.204 [0.200, 0.208] | 2.85 | 0.279 | 0.004 | 482.4 | 0.137 | 99.9 [99.7, 100.0] | 90.57 |

- **`covariance_aware vs nominal` (`H13` un-confounded, N = 30):** wins **13/30** (two-sided exact sign test **p = 0.5847**), mean margin **−0.001 mm** (95% CI `[−0.006, +0.003]`). **No statistical advantage over `Nominal` (F18 confirmed).**
- **`heuristic_gate vs nominal` (N = 30):** lower CT RMS in **26/30** (`p = 0.0001`, `+0.045 mm` `[+0.030, +0.059]`), achieved by spending **70.4% of the run in `Hold`** (progress `0.087` vs `0.287`).
- **Decision (2026-12-08, `SIM-0015`):** neither policy is a practical controller (one does nothing measurable, the other buys RMS with stopping), so both were removed. Covariance-aware control may be revisited only once the covariance is calibrated on stressed scenes (`T1`, `Q2`).

**Reproducible `N = 30` passive stereo glare study on `e4_specular_glare` (`vg-cli study stereo-glare --seeds 30 --base-seed 505 --shading lit`, seed stride 7919, release, re-measured 2026-12-08 with two arms):**

| Arm | Pass (LB95%) | CT RMS mean [95% CI] (mm) | Yaw RMS (°) | Progress | Hold frac | Jerk (rad/s³) | NEES | Lat Cov95 [95% CI] (%) | Wall (s) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `mono_fixed` | 30/30 (91.7%) | 0.701 [0.694, 0.708] | 2.19 | 0.244 | 0.005 | — | 0.787 | 93.5 [92.4, 94.4] | — |
| `wrist_stereo` | 30/30 (91.7%) | **0.015 [0.011, 0.019]** | **0.93** | **0.424** | 0.097 | — | **0.069** | **100.0 [99.5, 100.0]** | — |

- **`wrist_stereo vs mono_fixed` (N = 30):** wins **30/30** (`p = 0.0000`), mean margin **`+0.686 mm`** (`95% CI [+0.677, +0.695]`). The fixed mono arm now runs the nominal policy (it used `CovarianceAware` before); its RMS is unchanged within the CI (0.701 vs 0.702 mm) while its NEES fell from 1.515 to 0.787 and its lateral coverage rose from 73.4% to 93.5%. Jerk and wall time were not reported for this re-measurement (`—`).

*Previous measurement (superseded, kept as history):* before 2026-12-08 the study ran on `e4_active_glare_avoidance`, whose mono arms used the `CovarianceAware` policy (prior `0.6 mm`), and had a third arm `mono_active_tilt` (`GlareTiltController`, now removed). Release, 276.0 s total wall:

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
- **End-to-end stereo guidance tests (`crates/vg-eval/tests/stereo_guidance.rs`, Tier B `Lit`, `--release`, 4/4 pass):** verifies `G1` `+60 mm / [6,-4]°` convergence (`WristStereo`, `CeilingStereo`) where `Mono` fails (`20.04 mm`), `G2` `DualStereo` elevated `+50 mm` contour tracking without `z_table = 0`, `G2` `StereoCalibrationWatchdog` `CrossSensorCalibrationFault` safe stop on `2.5°` unmodeled pitch drift, and `G3` `CeilingStereo` passive 3D localization & seam lock on a `+80 mm` elevated E5 panel.

Readings:
- **Glare uncertainty calibrated (`T1`, Phase 4b); large unmodeled mismatch remains conservative-bound:** Clean scenes remain conservative (NEES `0.016–0.090`, Lat Cov95 `99.9–100%`), while calibrated glare-bloom systematic bias variance (`saturated_station_frac > 0`) brought the active-view `e4_active_glare_avoidance` from `NEES 1.797 / 67.1%` to `NEES 0.881 / Lat Cov95 86.8% / Yaw Cov95 98.7%` (`CT RMS 0.6917 mm`). Re-measured on 2026-12-08 on the fixed-view `e4_specular_glare` (same scene, nominal policy, seed 505, release): **`NEES 0.804`, `Lat Cov95 94.7%`, `CT RMS 0.726 mm`**. `F9` (`PartPoseMeasurement::covariance_xy_yaw`, `focal_sigma_px`, `principal_sigma_px`) and `F10` (`clock_offset_s`, `clock_drift_ppm` with interpolated 256-sample `q_history` exposure association) are now modeled (`0 ms` bit-identical; `30 ms + 2500 ppm` shifts `E3 CV` from `0.1209` to `2.4183 mm`).

**Phase 4b — `N >= 30` Control & Governor Studies (`vg-cli study --shading lit`, `--release`):**
- **`vg-cli study bound-mpc --seeds 30` (`LIT-009`, `F7`, high-speed `0.065 m/s` static Kidney):** `bound_mpc` wins **30/30 (`p = 0.0000`)**, cutting CT RMS **`0.256 [0.256, 0.257] mm` -> `0.126 [0.125, 0.126] mm`** (mean margin `+0.131 [+0.130, +0.131] mm`, `-51%`) and yaw `2.27° -> 1.75°` with equal progress (`0.462` vs `0.463`, `30/30` pass). On sharp 90° `BracketL` corners (seed `401`), yaw RMS drops from `24.12°` to `9.33°`.
- **`vg-cli study fov-governor --seeds 50` (`LIT-010`, `g1_pose_reach_wide_start` PBVS):** `pbvs_fov_governed` reaches **`50/50 (94.9% LB95%)`**, `0.011 [0.009, 0.012] mm` / `0.01°` (`1.000` progress) vs `pbvs_ungoverned` `49/50 (91.5%)`, `0.970 [-0.910, 2.849] mm` / `2.07°` (mean margin `+0.959 mm`).
- **Adaptive IBVS (`LIT-008`) — closed, negative, code removed 2026-12-08.** Last measured with `vg-cli study adaptive-ibvs --seeds 30` (severe `65°` / `[4, -3, 5] mm` mismatch G1, base seed 703): right-multiplicative `6×6` `M_cal` beat unconstrained additive `2N×6` `Delta_L` (`22/30, 10.580 mm` vs `19/30, 15.795 mm`) and had lower final error in 21/23 paired trials over `fixed_ibvs` (`p = 0.0001`), but passed fewer trials than fixed IBVS (`22/30` vs `23/30`, one extra FOV exit, mean margin `-1.375 [-4.388, +1.638] mm`), and its log entries reported it as plain IBVS. With no gain in pass rate and a misleading log label, `AdaptiveIbvsController` and the study were removed (`SIM-0015`); the code is in git history.

### PR #7 E3 Dynamic Tracking & Multirate Recovery (tier B, synthetic image)

The delay filter (`EdgeStateEstimator`, `contour.use_delay_filter`) was fixed in M1 to a honest **2-state linear workpiece-velocity Kalman filter** `[v_n, omega]` with `(pi/180)^2` yaw variance conversion (`H9`), zero state overwriting (`H10`), velocity preservation + covariance inflation on outlier rejection (`H23`), and prediction horizon tied to `max_stale_s = 0.25 s` (`H24`). Real `support` and `residual_rms_px` now pass through (`H11`), and `vg-cli run … --estimator on|off` toggles it (`H26`).

| Scenario | Variant / Perturbation | Seed | Cross-track RMS (mm) | Yaw RMS (deg) | Wall (s) | Notes |
|---|---|---:|---:|---:|---:|---|
| `e3_dynamic_constant_velocity` | Delayed Baseline (`--estimator off`, 40 ms delay) | 301 | 0.876 | 0.73 | 1.28 | Type-1 velocity lag on moving/rotating Kidney (`progress 0.229`) |
| `e3_dynamic_constant_velocity` | **2-State Linear Velocity Filter** (`--estimator on`) | 301 | **0.121** | **0.86** | 1.21 | **7.24× lower CT RMS** (`progress 0.254`, `final 0.027 mm`) |
| `e3_dynamic_sinusoidal` | Delayed Baseline (`--estimator off`) | 302 | 1.446 | 2.96 | 1.26 | Sinusoidal (`6.5 mm @ 0.35 Hz`, `35±8 ms` delay, `H26` baseline) |
| `e3_dynamic_sinusoidal` | **2-State Linear Velocity Filter** (`--estimator on`) | 302 | **0.359** | **2.81** | 1.23 | **4.03× lower CT RMS** (`max 0.932 mm`, `final 0.043 mm`) |
| `e3_multirate_occlusion_recovery` | `[0.85, 1.35] s` occlusion + `[14.0, 16.0] mm, 12°` jump + `4 Hz` `ShapeMatcher` | 303 | 5.426 | 3.54 | 1.27 | Gate `7.5 mm / 6.0°`. Live post-occlusion Tier-3 accept at `1.59 s` (`H16`); post-recovery (`t >= 2.2 s`) **`0.047 mm / 2.25°`**, `final 0.032 mm` |
| `e3_false_proposal_rejection` | 3 adversarial `+28/-22 mm, +25 deg` global proposals | 304 | 0.364 | 2.36 | 1.34 | `rejected = 3/3`, **`false_recovery_count = 0`** |

**Reproducible `N = 10` dynamic-estimator study (`vg-cli study dynamic-estimator --seeds 10 --base-seed 301 --shading lit`, release, 46.2 s total wall):**
- `e3_dynamic_constant_velocity`: filter **on** `0.121 [0.120, 0.122] mm` vs **off** `0.875 [0.870, 0.881] mm` — wins **10/10** (`p = 0.0020`, mean margin `+0.754 mm`, 95% CI `[+0.749, +0.760]`).
- `e3_dynamic_sinusoidal`: filter **on** `0.365 [0.360, 0.371] mm` vs **off** `1.440 [1.436, 1.444] mm` — wins **10/10** (`p = 0.0020`, mean margin `+1.074 mm`, 95% CI `[+1.068, +1.081]`).

Notes on recovery (`H16`, `H17`):
- `H16` fixed Tier-3 verification so `verify_global_proposal` strictly evaluates the live current EIH frame (never a pre-occlusion cached image). When `E3MultirateOcclusionRecovery` applies a `21.3 mm / 12°` jump during `[0.85, 1.35] s`, occlusion holds until `1.35 s` and the live `1.59 s` `ShapeMatcher` proposal relocalizes to **`0.047 mm` CT RMS** steady-state (`t >= 2.2 s`).
- `recovery_count` (`H17`) ignores start-up latency before the first tracked observation and counts only recoveries after loss/occlusion.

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

Commands: `vg-cli e2-hybrid --seed 203` (the five E2 rows; the yaw figure is `vg-cli run e2_hybrid_textured_ablation`), `vg-cli run <e6 scenario>`; release, 0.09 s (E2 run) and 0.53–0.54 s (each E6 run) wall. `PerturbedMaskPriorProvider` now lives in `vg-eval` (`H5`) and derives `confidence` from realized RMS normal perturbation (`H21`; frozen prior assets regenerated cleanly). The E2 hybrid yaw RMS of 2.955° is 0.045° inside its 3.0° gate. Under the flat model E6 gave 0.152 / 0.212 mm and yaw 3.10° / 3.52°.

### PR #9 & Phase 3 E5 Calibrated 3D Laser-Stripe Surface & Spatial Seam Following (tier B, synthetic image)

| Scenario | Seed | 3D Pos RMS (mm) | Cross-Track RMS (mm) | Standoff RMS (mm) | Normal Err RMS (deg) | Flips / Notes |
|---|---:|---:|---:|---:|---:|---|
| `e5_tilted_plane_laser` | 501 | **0.039** | 0.010 | 0.037 | **0.01** | `9/-10 deg` tilted V-groove plane, **0 normal flips** (`success=true`, `wall=182.43 ms`) |
| `e5_curved_surface_seam` | 502 | **0.379** | 0.011 | 0.379 | **1.62** | `R = 280 mm` cylindrical panel + `8 deg` roll, **0 normal flips** (`success=true`, `wall=197.46 ms`) |
| `e5_laser_calib_mismatch` | 503 | 18.332 | 3.507 | 17.993 | 0.203 (yaw) | Stand-off bias under `1.5 deg / 2.2 mm` laser-sheet mismatch. Fails the 1.0 mm `max_standoff_rms_mm` gate (`H20`: `success=false`, `standoff_rms_mm 17.993 > gate 1.000`, `wall=175.38 ms`) |
| `e5_grazing_ray_guard` | 504 | — | — | — | — | `rejected = 9650`. **The run never tracks:** no valid observation at any of the 250 steps, `Hold` from step 0, latched `Stopped` at 0.50 s (`success=true`, `wall=132.52 ms`; `127 ms` in the `vg-cli regress` baseline) |
| `e5_lap_joint_laser` | 506 | **0.074** | 0.061 | 0.042 | **0.02** | `3.2 mm` lap-step edge with demeaned outer-flank plateau slope fit, **0 normal flips** (`success=true`, `wall=187.93 ms`) |
| `e5_fillet_corner_laser` | 507 | **0.027** | 0.023 | 0.015 | **0.01** | `95 deg` T-fillet corner with two-line OLS hinge & bisector normal, **0 normal flips** (`success=true`, `wall=188.36 ms`) |
| `e5_variable_gap_adaptive_speed` | 508 | **1.327** | 1.326 | 0.054 | **0.02** | `2.0–5.5 mm` V-groove with trailing torch look-ahead & adaptive feed modulation, **0 normal flips** (`success=true`, `wall=237.71 ms`) |
| `e5_blind_search_and_lock` | 509 | — | 0.675 | 0.089 | 0.07 | Wrist-only raster search from `[0, 92 mm, 10°, 6°]` offset; `SeamLocked` at **`0.97 s`** (`coverage=95.9%`, `success=true`, `wall=294.48 ms`) |
| `e5_overhead_guided_laser_lock` | 510 | — | 0.381 | 0.031 | 0.11 | Shifted `[50, -78 mm, 8°]` seam outside wrist FOV; overhead PCA coarse approach → `SeamLocked` at **`1.12 s`** (`coverage=95.1%`, `success=true`, `wall=255.17 ms`) |
| `e5_cross_sensor_calib_watchdog` | 511 | — | 0.074 | 4.405 | 0.024 (yaw) | `1.5° / 2.2 mm` laser fault detected against overhead stripe projection: median residual **`5.24 px`**, latches `Stopped` (`CrossSensorCalibrationFault`, `success=true`, `wall=340.96 ms`). Negative control on nominal cell: **`0.39 px`** |
| `e5_spatter_and_moving_seam` | 512 | — | 1.396 | 0.467 | 1.232 (yaw) | `R = 320 mm` seam with moving conveyor disturbance, burst spatter (`887` blobs rejected) & ghost reflection (`success=true`, `wall=195.19 ms`; passes in `vg-cli regress`) |

Measured on 2026-12-06 via release `vg-cli run <scenario>` (at the time `vg-cli suite --strict` reported 14/14 passing; since 2026-12-08 every E5 preset is a case of `vg-cli regress`, where `e5_laser_calib_mismatch` is recorded as failing its gate by design) and `cargo test --release -p vg-eval --test e5_laser -- --nocapture` (0.85 s wall for all 6 integration tests).

### PR #10 Active Viewpoint (removed), Replay Ingestion Path & Log Comparison Contract

| Scenario / Check | Tier | Kind of evidence | Seed | Cross-Track RMS (mm) | Result | Notes |
|---|---|---|---:|---:|---:|---|
| `e4_active_glare_avoidance` (fixed view) — *scenario removed; the scene is now `e4_specular_glare`* | B | closed-loop simulation | 505 | 0.723 | quality `0.422` | Fixed perpendicular view under directional specular lobes (`360 DN` peak), with the `CovarianceAware` policy of that preset. Last measurement, kept as history |
| `e4_active_glare_avoidance` (`GlareTiltController`) — *removed* | B | closed-loop simulation | 505 | 0.788 | quality `0.426` | Fixed-azimuth glare tilt (`relax_rate_rad_s = 0.12`, `H19`); **0.065 mm worse** on seed 505. Last measurement, kept as history |
| Replay of `e4_eye_in_hand_contour_follow` frames (15 PNG) | B | **synthetic replay** (ingestion-path test) | 401 | 0.179 | `15/15` usable | Sets `assumed_world_se3_{cam,tcp}` separately with `has_ground_truth_poses` (`H18`). No tier C/R data |
| Log comparison (`compare_desktop_vs_device`) | — | **contract self-test** | — | — | accepts small / rejects large differences | Desktop log vs perturbed copy of itself. Not device parity: no embedded run exists |

Commands: replay and log comparison `cargo test --release -p vg-eval --test replay -- --nocapture` (renamed from `active_view_and_replay`). The two active-view rows came from that test and from `vg-cli study active-view`, both removed on 2026-12-08 with the controller.

**`N = 30` active-viewpoint statistical refutation — closed, negative, code removed 2026-12-08** (`vg-cli study active-view --seeds 30 --base-seed 505 --shading lit`, release, 154.8 s total wall; the command and `GlareTiltController` no longer exist, the code is in git history):

| Arm | Pass (LB95%) | CT RMS mean [95% CI] (mm) | Yaw RMS (°) | Progress | Hold frac | Jerk (rad/s³) | NEES | Lat Cov95 [95% CI] (%) | Wall (s) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `fixed_view` | 30/30 (91.7%) | **0.702** [0.696, 0.708] | 2.25 | 0.236 | 0.005 | 464.4 | 1.515 | 73.4 [71.6, 75.2] | 79.05 |
| `active_view` | 29/30 (86.4%) | 0.756 [0.718, 0.793] | 2.76 | 0.220 | 0.005 | 794.7 | 1.996 | 64.6 [62.6, 66.5] | 75.78 |

- **`active_view vs fixed_view` (`N = 30`):** `GlareTiltController` wins only **5/30 seeds** (`p = 0.0003`, two-sided exact sign test), mean margin **−0.054 mm** (95% CI `[−0.092, −0.016]`), with higher jerk (`794.7` vs `464.4`) and lower 95% coverage (`64.6%` vs `73.4%`). Fixed perpendicular view is statistically significantly better under `Shading::Lit` (`F17`). **Decision (`SIM-0015`):** the controller made results worse, so it was removed; the glare scene is kept as the fixed-view regression preset `e4_specular_glare`, and view diversity under glare is served by passive wrist stereo (`stereo-glare` study above).

### Shared Photometric Rendering & Coaxial Glare Suppression (Phase 3a/3b, ADR 0014, Tier B `Shading::Photometric`)

Backed by shared `calib-light-physics` (`VitalyVorobyev/calib-light#18`, `d9c4e32a`): `BrushedSteel` workpiece (`AnodizedDark` table) illuminated by a `0.85 W` `CoaxialRing` rig at `2.0 ms` exposure, `f/4.0`, `0.35 m` focus, with thin-lens DoF PSF, EMVA 1288 shot/read noise (IMX287 `33 ke-` full well), and UR5e `ArmCapsule` cast shadows & occlusion (`F16`).

- **Material caveat (2026-12-10, backlog `F38`):** the planar renderer keeps the metal values these numbers were measured with (`PhotometricMaterialPreset::planar_legacy_material`): this `BrushedSteel` is upstream brushed *aluminium* constants with diffuse 0.28 and reflects 1.055 of the light it receives at 0° (525 nm), which the energy check of the mesh model rejects. With the corrected steel (iron, sheen 0.07; measured 2026-12-10, not adopted) the cross-polarised part reads about 55 instead of 106 grey levels (table 6.7), `e4_photometric_cross_polarized` gives 0.4813 instead of 0.4828 mm (NEES 0.0219 instead of 0.0086) and the unpolarised preset still fails (2.9209 mm). The numbers below stand for the legacy material until `F38` re-measures them.

- **Single-seed radiometric check (`seed = 407`, E4 EIH initial pose + closed-loop `vg-cli compare`):**
  - `e4_photometric_metallic_glare` (`Unpolarized`): `138,509 e-` mean specular photo-electrons on part (`86.6%` saturated pixels, `247.1 DN` mean part vs `14.8 DN` table) -> glare overwhelms `EdgeTracker` (`0.0%` coverage, `progress = 0.000`, `hold_fraction = 0.111`, safe `Stopped`, `2.9209 mm` RMS, `wall = 7.99 s`).
  - `e4_photometric_cross_polarized` (`CrossPolarized`, exact same `0.85 W` cell): **`11,081 e-` specular photo-electrons (`-92%`)**, `7.8%` saturation (`106.1 DN` part vs `6.8 DN` table) -> **`99.6%` coverage**, `0.4828 mm` cross-track RMS (`2.90°` yaw RMS, `0.2434 mm` final pos, `progress = 0.284`, **`6.05×` lower RMS**, `wall = 7.92 s`, passes `< 0.55 mm` / `< 4.0°` gates).
- **`N = 10` paired study (`vg-cli study photometric-polarization --seeds 10 --shading photometric`, release, `193.15 s` total wall):**

| Arm | Pass (LB95%) | CT RMS mean [95% CI] (mm) | Yaw RMS (°) | Progress | Hold frac | Jerk (rad/s³) | NEES | Lat Cov95 [95% CI] (%) | Wall (s) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `unpolarized` | 10/10 (78.7%) | 2.916 [2.912, 2.920] | 0.38 | 0.000 | 0.111 | 0.0 | — | — | 97.15 |
| `cross_polarized` | 10/10 (78.7%) | **0.480** [0.479, 0.481] | 2.92 | **0.284** | **0.004** | 459.3 | 0.015 | 100.0 [99.6, 100.0] | 96.00 |

- **`cross_polarized vs unpolarized` (`N = 10`):** Cross-polarization wins **10/10 seeds** (two-sided exact sign test `p = 0.0020`), mean margin **+2.436 mm** (95% CI `[+2.432, +2.441] mm`).

### Offline Blender 5.2.2 LTS Cycles Tier C vs. Tier B Benchmark (`R2` / `T6`, `SIM-0011`)

Exported 15 frames (`t = 0.0..4.21 s`, `stride = 30`, `seed = 401`) from `e4_eye_in_hand_contour_follow` via `vg-cli export-blender`, rendered in `scripts/render_tier_c_blender.py` (`Blender 5.2.2 LTS`, `CYCLES`, `64 spp`, `METAL` GPU on Apple M4 Pro, `18.12 s` total, `340 KB` committed in `assets/datasets/e4_tier_c_cycles/`, `7` UR5e `.glb` links, `view_transform = Raw`, padded inverse Brown-Conrady5 warp with `0.0001 px` frame-0 vertex alignment error), and replayed identically through `vg-cli replay-dataset --compare`:

| Dataset / Fidelity Tier | Renderer | Coverage | Mean Perc. Err (mm) | Delta vs. Tier C | CT RMS (mm) | Notes |
|---|---|---:|---:|---:|---:|---|
| `tier_b_lit` (`SyntheticImage`) | `vg-sim` Lit | 100.0% (`15/15`) | 0.072 | −0.055 mm | 0.5008 | Crisp step edge; analytical Phong shading |
| `tier_b_photometric` (`SyntheticImage`) | `vg-sim` + `calib-light-physics` (`CrossPolarized`) | 100.0% (`15/15`) | 0.053 | −0.036 mm | 0.5008 | Closer to Cycles (`delta = −0.036 mm`) |
| `e4_tier_c_cycles` (`PhysicallyRendered`) | Blender `5.2.2 LTS` Cycles (`64 spp`, `METAL`) | **100.0%** (`15/15`) | **0.017** | — | **0.5008** | Linear `Raw` CMOS (`9..216 DN`, `0%` clipped); `crates/vg-studies/tests/tier_c_replay.rs` runs in CI without Blender |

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

Real pretrained models ran **offline** in the sidecar on 49 rendered scenes and wrote frozen prior files; the numbers below are produced by Rust replaying those files (`vg-cli learned-eval --priors assets/priors/learned/l1_clutter`, test `crates/vg-studies/tests/l1_learned_priors.rs`). Acquisition of one static frame only: nothing here is closed-loop. Design, prompts, gate and critique: [`docs/research/learned-vision-track.md`](../research/learned-vision-track.md).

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

This baseline study is pinned to the flat shading model (`Shading::Flat`). The **Milestone M2** update (`Q1a, Q1b, C10`) below re-evaluates the classical glare remedies and extends the full 5-model export to `Shading::Lit` plus 16 touching/overlapping scenes.

#### M2 Update — `Q1a` Classical Glare Remedies, `Q1b` Overlapping Parts, & `C10` `Shading::Lit` (`vg-cli learned-eval --priors assets/priors/learned/l1_clutter_lit --shading lit --include-overlap --split heldout --q1a`, tier B, release)

- **Flat held-out (`N = 36`, `vg-cli learned-eval --priors assets/priors/learned/l1_clutter --split heldout --q1a`):**
  - `classical_glare_mask_click:refined` / `classical_glare_mask_shape_select:refined` (`GlareSuppressConfig`: Otsu `< 225` DN, foreground MAD upper fence, hole fill, `close_radius = 2`): **`12/36`** failures (`0.122 mm` mean RMS; negative result — boundary glare skirts match part intensity and still merge into the mask).
  - `classical_outline_match:refined` (`OutlineMatchPriorProvider`: taught masked 360° `ShapeModel`, `flatten` + `225` DN clamp, `75.6 ms` CPU): **`0/36`** failures (`95%` Wilson CI `[0.0%, 9.6%]`, mean RMS `0.135 mm`, p95 max `0.439 mm`), defeating every teach/text learned row (`dinov3_ref` `18/36` `p=0.0000`, `dinov3_ref_sam2` `10/36` `p=0.0020`, `sam3_text` `7/36` `p=0.0156`). Without a teach template, `sam2_click` (`3/36`, `p=0.0215`) and `sam3_click` (`3/36`, `p=0.0078`) still beat `classical_flat_click` (`11/36`).
- **Lit + Overlap held-out (`N = 48`: 36 non-overlap + 12 `overlap`, seeds `7004–7015, 7104–7115, 7204–7215, 7304–7315`, Apple MPS `float32` export in `assets/priors/learned/l1_clutter_lit/`, replayed deterministically in Rust without Python):**

| Method (`:refined` or `:native`) | Operator input | Lit non-overlap (`36`) | `clutter` (`12`) | `low_contrast` (`12`) | `glare` (`12`) | `overlap` (`12`) | Total `N=48` [95% Wilson CI] | RMS mean (mm) | Model / Rust ms |
|---|---|---:|---:|---:|---:|---:|---|---:|---|
| `classical_otsu_largest:native` | none | 26/36 | 6 | 8 | 12 | 12 | 38/48 [65.7%, 88.3%] | 0.203 | — / 8.0 |
| `classical_flat_shape_select:refined` | teach image | 11/36 | 0 | 0 | 11 | 12 | 23/48 [34.5%, 61.7%] | 0.205 | — / 11.2 |
| `classical_flat_click:refined` | click | 11/36 | 0 | 0 | 11 | 12 | 23/48 [34.5%, 61.7%] | 0.205 | — / 14.5 |
| `classical_glare_mask_click:refined` | click | 12/36 | 0 | 0 | 12 | 12 | 24/48 [36.3%, 63.7%] | 0.160 | — / 18.8 |
| `classical_outline_match:refined` | teach image | **0/36** | **0** | **0** | **0** | **0** | **0/48** [0.0%, 7.4%] | 0.196 | — / 80.3 |
| `sam3_click:refined` | click | 1/36 | 0 | 0 | 1 | 2 | **3/48** [2.1%, 16.8%] | 0.218 | 1380 / 8.5 |
| `sam2_click:refined` | click | 2/36 | 0 | 1 | 1 | 3 | **5/48** [4.5%, 22.2%] | 0.219 | 122 / 8.6 |
| `sam3_text:refined` | text phrase | 5/36 | 0 | 2 | 3 | 4 | 9/48 [10.2%, 31.9%] | 0.186 | 1517 / 7.5 |
| `dinov3_ref_sam2:refined` | teach image | 8/36 | 1 | 3 | 4 | 7 | 15/48 [19.9%, 45.3%] | 0.185 | 325 / 8.5 |
| `dinov3_ref:refined` | teach image | 15/36 | 1 | 4 | 10 | 12 | 27/48 [42.3%, 69.3%] | 0.515 | 203 / 9.5 |

- **Gate outcome (`l1_gate_best_classical`, `N = 48`):** With a teach template, `classical_outline_match:refined` beats every teach/text learned method (`0/48`, sign test `p = 0.0000`..`0.0039`). Without a teach template (one operator click on an unseen shape), `sam3_click:refined` (`3/48`, `20/0` wins, `p = 0.0000`) and `sam2_click:refined` (`5/48`, `19/1` wins, `p = 0.0000`) beat click thresholding (`23/48`, which merges `12/12` overlapping parts) at equal or better refined accuracy (`0.153–0.156` vs `0.204–0.205 mm` common RMS).
- **L3/L4 Tier B verdict ([`docs/research/learned-vision-track.md`](../research/learned-vision-track.md)):** **No-go** for L3 and L4 at tier B because `ShapeMatcher` already solves L1 clutter/low-contrast/glare/overlap cleanly (`0/48`) and Tier B lacks material appearance cues; defer L3/L4 to Tier C (`R2`, `T6`).
- **Studio Vision Lab & live Apple MPS sidecar smoke test (`F23` / `S7`, `2026-12-07`, Tier B `Lit`):** `vg-server` + `vg-ml-server` (`sam2`, Apple M4 Pro `mps`) tested end-to-end on `l1_glare_04` via `POST /api/learned/propose`: `sam2.1_hiera_tiny_click` (`772.4 ms` model inference, `12.61 ms` Rust refinement, `5450.2 ms` cold roundtrip incl. weight load) achieved `status = success` (`0.131 mm` boundary RMS). Closed-loop handoff (`POST /api/learned/run-guidance` on `e2_clutter` with frozen `sam2_click`) passes in `crates/vg-server/tests/api.rs` (`> 50%` tracking coverage, `sam2.1_hiera_tiny_click` provenance preserved).

### L4 / G6 Part-Variant Correspondence at Tier C Cycles (`PE-Core` LIT-002 vs `DINOv3` LIT-016 vs `classical_similarity`, `SIM-0012`)

Pre-registered in [`l4-gate-preregistration.md`](../research/l4-gate-preregistration.md). Dataset `assets/datasets/l4_variant_tier_c/` contains `1` reference (`ref_00`), `8` `dev` variants (`8000..8007`), and `16` `heldout` variants (`8100..8115`) rendered in Blender 5.2.2 LTS Cycles (`320×240` RGB, `48 spp`, `METAL` GPU, `0.0000 px` alignment, 4 PBR metals + clutter), scored on canonical 16-pt contour transfer + Rust subpixel snapping (`vg-cli l4-eval`):

- **Dev Intermediate-Layer Sweep (`N = 8`):**
  - `PE-Core-S/16` (`timm/vit_pe_core_small_patch16_384.fb`, Apache-2.0): `L4 = 18.01 mm` (`66.4%`), **`L6 = 7.73 mm` (`59.4%`, selected)**, `L8 = 9.44 mm`, `L9 = 10.37 mm`, `L10 = 13.70 mm`, `L11 = 21.95 mm`, `L12 = 27.02 mm` (`94.5%`).
  - `DINOv3 ViT-S/16`: `L6 = 7.23 mm` (`53.9%`), **`L8 = 6.73 mm` (`51.6%`, selected)**, `L10 = 8.02 mm`, `L12 = 9.24 mm` (`75.0%`).
- **Held-Out Split (`N = 16`, frozen after `dev` selection):**

| Method | Block | Success (Wilson 95%) | Raw Err (mm) | Snapped Err (mm) | Wrong (`> 3.5 mm`) | vs `classical_similarity` (W/L/T, p) | Gate |
|---|---:|---|---:|---:|---:|---|:---:|
| `classical_similarity` | — | **2/16** (`12.5%` `[3.5%, 36.0%]`) | 11.59 | 10.53 | 62.1% | comparator | base |
| `dinov3_vits16_interm` | L8 | 0/16 (`0.0%` `[0.0%, 19.4%]`) | 7.38 | 6.58 | 59.0% | 10/6/0 (`p=0.4545`) | fail |
| `dinov3_vits16_interm_roi` (**Phase 4c**) | L8 | 0/16 (`0.0%` `[0.0%, 19.4%]`) | **5.82** | **5.81** | **55.9%** | **11/5/0** (`p=0.2101`) | fail |
| `dinov3_vits16_final` | L12 | 0/16 (`0.0%`) | 9.59 | 8.84 | 71.5% | 8/8/0 (`p=1.0000`) | fail |
| `pe_core_s16_interm` | L6 | 0/16 (`0.0%`) | 10.29 | 9.62 | 70.3% | 7/9/0 (`p=0.8036`) | fail |
| `pe_core_s16_interm_roi` (**Phase 4c**) | L6 | 0/16 (`0.0%`) | 9.01 | 8.89 | 62.1% | 10/6/0 (`p=0.4545`) | fail |
| `pe_core_s16_final` | L12 | 0/16 (`0.0%`) | 29.73 | 28.89 | 91.0% | 2/14/0 (`p=0.0042`) | fail |

**Findings:** (1) Strongly confirms `LIT-002`: extracting intermediate block `L6` in `PE-Core-S/16` slashes error by `2.89×` on `heldout` (`29.73 -> 10.29 mm`) and `3.50×` on `dev` (`27.02 -> 7.73 mm`) over final block `L12`, and `DINOv3 L8` (`6.58 mm` snapped) beats `L12` (`8.84 mm`) and cuts mean error vs `classical_similarity` (`10.53 mm`). (2) Adding **Stage-2 tight ROI zoom** (`dinov3_vits16_interm_roi`, `pe_core_s16_interm_roi`, Phase 4c) cuts raw & snapped error across both backbones (`7.38 -> 5.82 mm` and `10.29 -> 9.01 mm`; `11/5/0` vs classical), while unconstrained per-patch cosine peaks still fall short of `<= 2.0 mm` (`0/16`, `p=0.2101`), pointing next toward contour-topology regularization or spatial backbones (`PE-Spatial-S16-512`). Closed-loop `G6` teach-and-repeat (`POST /api/learned/l4/run-guidance`) executes cleanly in Studio (`> 50%` coverage in `l4_variant_transfer.rs`).

### Phase 4c — `L3 / Q3a` Sequence Tracking, `Q9` Tier C Stereo, `MEANDER MapMaker`, & RSI (`SIM-0014`)

- **`L3 / Q3a` Sequence Tracking (`assets/datasets/l3_occlusion_seq/`, 24 frames: 19 visible, 5 occluded `9..13`, 3 glare `17..19`, `vg-cli l3-eval`, `--release`):**
  - `classical_template_seq`: **`16/19` (`84.2%` `[62.4%, 94.5%]`)**, `Mean Err 1.399 mm`, `P95 1.558 mm`, `100.0%` occlusion reject, `1`-frame re-acquisition, `5.00 ms` mean latency (cleanly drops the 3 heavy coaxial glare frames).
  - `dinov3_vits16_l8_seq` (`L8`, Stage-2 ROI + weighted 2D Kabsch + `0.85` cosine occlusion gate, Apple MPS): **`15/19` (`78.9%` `[56.7%, 91.5%]`)**, `Mean Err 4.153 mm`, `P95 13.695 mm`, `100.0%` occlusion reject (`0.701–0.728` occluded vs `>= 0.916` visible), `1`-frame re-acquisition, `95.19 ms` mean latency (up from `4/19 = 21.1%`, `6.576 mm`, `0.0%` rejection without ROI+Kabsch+gate).
- **`Q9` Tier C Cycles Calibrated Stereo (`assets/datasets/q9_stereo_tier_c/`, Blender 5.2.2 LTS Cycles `METAL`, `64 spp`, `3.05 s`, `+60 mm / [6°, -4°]` brushed-steel L-bracket, `crates/vg-eval/tests/stereo_tier_c_replay.rs`):** `measure_stereo_part_pose` recovers **`z_est = 60.71 mm`**, **`pos_err = 0.719 mm`**, **`rot_err = 1.441°`**, whereas monocular `z_table = 0` lift fails the scale deviation gate (`999 mm`). (`FoundationStereo` `LIT-019` CUDA-only ops remain unavailable on Apple MPS.)
- **`MEANDER MapMaker` (`LIT-003`, `mapmaker.rs`, `GET /api/runs/{run_id}/mapmaker`, `POST /diagnose`, Studio `MapMakerTab.tsx`):** Verified strictly truth-free by byte-identical JSON invariance under arbitrary mutations to `true_world_se3_*`, `TaskError`, and `nees`.
- **Continual RSI Harness (`LIT-001`, `scripts/rsi_loop.py`):** Verified via `status` (`13` SIM entries, `6` anti-repeat guards) and `ml/tests/test_rsi_loop.py`.

Not done: Tier R real images; embedded-device timing; sub-2 mm contour-regularized L4 matching.

## Robot meshes in the Studio (roadmap R1; visual only, no effect on any result)

- **Assets.** `assets/robots/ur5e/meshes/<link>.glb` (7 files, about 10 MB, 121 789 triangles; link frame, +Z up, metres) are **not committed** (git-ignored). `scripts/fetch-robot-meshes.sh` copies them from an `etendue` checkout (default `../etendue`, or `ETENDUE_DIR` / first argument), running etendue's own `tools/robot-assets/build.py` there first when they are not built, and verifies every mesh named in `robot.json`. Licence: BSD-3-Clause, converted from Universal Robots' `Universal_Robots_ROS2_Description` at the revision recorded in `robot.json` (`source`, `license`); the licence text is `assets/robots/ur5e/LICENSE`.
- **Server.** `GET /api/robot` lists the manifest's visuals and whether each mesh file exists; `GET /api/robot/assets/{robot.json | LICENSE | meshes/<link>.glb}` serves them (`model/gltf-binary`, `ETag` + `Cache-Control: no-cache`, 304 on `If-None-Match`). Only paths named by the manifest are served. Every run response (also G1 runs and each run of the law comparison) carries `link_frames`: the world pose of every URDF link at every step, from `Workcell::link_poses_world`, packed as `f32`. `link_keyframes` is kept for the fallback.
- **Which joint state is drawn.** The log's `StepRecord::q` is the encoder-side joint state the controller sees. The meshes are posed at `q` plus the scenario's hidden `joint_bias_rad` (clamped to the joint limits as the actuator does), which is the true joint state except for per-step repeatability jitter, which the log does not record. Only `e4_servo_lag_burst_loss` has jitter (1.5e-4 rad per joint, about 0.1 mm at the flange); no preset has a non-zero bias. In the tested runs (E4, G1) the drawn `tool0` is within 1e-6 of the logged true TCP. The TCP and camera frames in the view are still the logged true poses, so a disagreement would be visible, not hidden.
- **Studio.** `Viewport3D` uses `FrameTree` + `Robot` from `@vitavision/three-react`; the browser does no kinematics. Robot links, the true TCP, camera and workpiece frames are posed by the playhead once per rendered frame without a React render. The primitive arm is drawn instead, with a one-line note, when the server has no meshes, a mesh fails to load, the run has no `link_frames`, or the view stays under 25 frames per second with the meshes (software WebGL; the note then offers "Show meshes anyway").
- **Response size** (release build, measured 2026-12-05): `e4_eye_in_hand_contour_follow` (450 steps) 1 278 043 → 1 652 982 bytes (`link_frames` 374 924 bytes, 14 frames); `g1_pose_reach_reference` (500 steps) 1 084 702 → 1 503 439; four-law comparison 4 307 129 → 5 978 624. Uncompressed JSON; the server does not compress responses.
- **Playback cost** (E4, 1× speed, 1280×800, headless Chromium, Apple M4 Pro; camera-image step behind the playhead, sampled every animation frame; the tracker captures every 5th step, so 0–4 is the floor): with GPU rendering (ANGLE/Metal) 0–4 steps, median 2, 60 frames per second, the same as the primitive arm. With software WebGL (SwiftShader) the meshes ran at 20 frames per second and the camera image fell 20–34 steps behind; the frame-rate guard switches to the primitive arm after about two seconds, after which the figures are again 0–4 steps at 60 frames per second.
- **Checked by tests / only looked at.** Tests: `crates/vg-server/tests/robot.rs` (asset endpoints present / missing / traversal; frame names, sample count, link poses against `link_poses_world`, flange against the true TCP), `web/src/lib/robotScene.test.ts`, `web/src/lib/frameRateGuard.test.ts`. Looked at in a browser only (screenshots of E4 and G1 at start, middle and end in dark and light themes at 1280×800 and 1600×1000, one E5 frame, and each fallback): that the meshes load, that no link is flipped or offset, and that the TCP frame sits on the flange face with the camera frame 40 mm below it. The Studio has a local browser smoke test (`bun run test:e2e`: E1 and G7 showcases, canvas, camera image, plots, console errors; backlog C3), which does not check meshes; CI has no meshes and does not run it yet.
- **Done (Tier C pipeline, `R2` / `T6`):** The robot link meshes are now also rendered directly into eye-in-hand camera images via `vg-cli export-blender` + `scripts/render_tier_c_blender.py` (`assets/datasets/e4_tier_c_cycles/`). Studio 3D WebGL view (`R1`) remains separate (`materials="source"`, Studio visual only).

## Studio cell scene (visual only, no effect on any result)

- **One cell in the view and in the images.** The 3D view draws the cell that the tier B renderer shades ([ADR 0012](adr/0012-lit-cell-sensor-model.md)), placed from the server's `cell` description on every run response: the overhead panel light (0.8 × 0.6 m, 1.3 m above the table), the finite 0.60 × 0.50 m textured table on its frame, the robot pedestal and the floor, and the workpiece as a 3 mm solid plate with its exact outline, holes included, in brushed metal (`web/src/components/cell/CellScene.tsx`). The table and part textures are the renderer's, served by the server. The view's light budget (spot, panel, ambient, environment) follows the renderer's normalisation and was adjusted by eye against the camera images; it is not a radiometric match.
- **External view.** A button puts the orbit camera at the external camera's pose and field of view, with the robot hidden, so the view can be compared with the overhead image, which contains no robot.
- **Both cameras at once.** The camera stage shows the camera that drives perception large and the other one as a picture-in-picture inset that can be swapped, folded or moved to another corner (`CameraInset.tsx`).
- **Presentation mode and README media.** `?present=1` shows the lit cell full-bleed with the lead camera's image and a caption giving the evidence tier and seed. `web/scripts/capture-media.mjs` steps the playhead frame by frame through that mode and writes the README's hero still and five looping clips (E1, E4, G1, G7, G7 cluttered table) to `docs/media/` (WebP). They are renderings of tier B simulation runs, labelled as such, not recordings of a real cell.
- **Checked by tests / only looked at.** Unit tests cover the overlay layering, the lead-camera rule and the cell geometry helpers; the appearance of the cell, the inset and the presentation mode were checked by eye in a browser only.
- **Wire contract.** `crates/vg-server/tests/wire_contract.rs` writes a trimmed G7 and E4 `RunResponse` as typed fixtures (`web/src/types/__fixtures__/runResponse.{g7,e4}.ts`, `satisfies RunResponse`); `bun run typecheck` fails when `web/src/types/api.ts` misses or mistypes a field the server sends, and the Rust test fails when a fixture is stale (regenerate with `VG_BLESS_WIRE=1`). Only the fields present in those two runs are checked: the pose-reach (G1) report and config, the E5 surface mesh and the stereo frames are not.

## G7 Following a moving 3D workpiece (tier B, ADR 0016)

The wrist camera detects a CAD-known 3D workpiece (`dome_fixture`, `bead_snowflake`), tracks its 6-DoF pose with a model-based edge tracker, fuses it in an SE(3) constant-velocity filter, and holds the camera at a fixed pose relative to the object while the object moves on a platform (conveyor, turntable, wobble, heave). The control law is PBVS on the predicted goal plus velocity feedforward, with the FOV governor on. Wrist camera 640 × 480 at 30 Hz, goal 0.32 m stand-off at 80° elevation. The follow error is scored **at the workpiece**: where the true camera sees the object centre against where the true goal camera would see it (mm), plus the relative rotation (deg). Steady-state window from lock-on + 2 s.

Measured (release, preset seeds, `vg-cli regress`, 2026-12-08):

| Scenario (seed) | Motion | Follow RMS at the workpiece | Follow p95 | Estimate RMS | NEES (6-DoF) | Other |
|---|---|---|---|---|---|---|
| `g7_dome_conveyor_wobble` (771) | 15 mm/s, 6°/s, 4° wobble, 3 mm heave, 10 s | 0.213 mm / 0.231° | 0.394 mm | 0.134 mm / 0.148° | 0.54 | lock 0.0 s, 0 lost, 0 FOV exits; camera-side 1.36 mm |
| `g7_snowflake_turntable_tilt` (772) | 20°/s turntable, 8° wobble, 10 s | 0.580 mm / 0.493° | 0.728 mm | 0.526 mm / 0.417° | 5.16 | 0 symmetry flips (near-6-fold symmetry); camera-side 2.81 mm |
| `g7_occlusion_reacquire` (773) | dome, conveyor; 60 % of the image covered 4.0–4.6 s | 0.527 mm / 0.286° | 1.175 mm | 0.204 mm / 0.202° | 1.06 | 18 lost frames during the occluder, re-acquired on the first clear frame, coasted at most 0.62 s, no false lock |
| `g7_dome_fast_motion` (774) | 60 mm/s, 30°/s, 4 s | 0.401 mm / 0.207° | 0.610 mm | 0.246 mm / 0.199° | 1.14 | 0 FOV exits |
| `g7_housing_turntable` (775) | turned housing (mesh-derived), 10 mm/s, 10°/s, 4° wobble, 10 s, 0.45 m stand-off | 0.208 mm / 0.198° | 0.408 mm | 0.158 mm / 0.058° | 0.22 | lock 0.0 s, 0 lost, 0 FOV exits; see *Mesh-derived workpieces* |

- **Feedforward is the mechanism.** `vg-cli study g7-feedforward --seeds 10` (base seed 771, stride 7919; seeded placement ±20 mm / ±30° plus render noise, both arms identical): feedforward wins **10/10** (sign test `p = 0.0020`); follow RMS at the workpiece 7.588 mm [7.585, 7.592] without and 0.235 mm [0.210, 0.259] with feedforward, mean paired margin +7.354 mm [+7.326, +7.382]; 10/10 pass the gates with feedforward (one-sided 95 % lower bound 78.7 %), 0/10 without.
- **Tracking from a 3 mm / 3° prior** (static, one seed): dome 0.21 mm / 0.009°, snowflake 0.26 mm / 0.003°. Mean NEES over 24 noise seeds 4.0 (dome), 6.8 (snowflake).
- **Cold start.** `vg-cli g7-cold-start <scenario> --trials 50` (seeds 6700–6749, placement ±25 mm and any yaw, one image from the start camera over the station; right = within 1.5 mm / 1.0°): snowflake **49/50 right, 1 ambiguous, 0 confidently wrong** (right rate [89.5, 99.6] %); dome **47/50 right, 3 ambiguous, 0 wrong** ([83.8, 97.9] %). One-sided 95 % bound on the confidently-wrong rate ≤ 5.1 % for each workpiece. The mesh-derived `turned_housing`: 50/50 right, 0 ambiguous, 0 confidently wrong, with the weak-yaw search (13 confidently wrong by 2–11° in yaw without it; see *Mesh-derived workpieces*).
- **Detection evidence in the log** (`2026-12-08`). Each step that ran a cold-start detection carries `object_pose.detect` (`ObjectDetectEvidence`): up to `DETECT_CANDIDATES = 4` mutually distinct refined hypotheses best first (`est_world_se3_object` in the assumed world, `score`, `inlier_ratio`, `misses` = unexplained model edges), `margin_misses` (runner-up minus best; absent without a runner-up), `min_margin_misses` (the tracker's `ambiguity_min_miss_gap`), `ambiguous` and `hypotheses` (tried). The hypotheses' outlines (at most 120 segments each) are on that step's eye-in-hand overlay, labelled `candidate_<rank>`. All of it comes from perception; none of it is truth. Adding it changed the golden log hashes of the four G7 presets only; every other hash and every `regress` baseline metric are unchanged.
- **Studio story** (`2026-12-08`, looked at in a browser, not measured). One `Detect · Track · Follow` strip (3D view and presentation mode) names the phase and its evidence: detection margin or ambiguity, inlier share and filter σ (or coast time when lost), follow error at the part. 3D: hypotheses as faint wireframes for 0.6 s after a detection (violet with no winner when ambiguous), true (solid) and estimated (dashed) object paths, the 3σ position ellipsoid drawn ×5, the occluder as a dark pane in the camera's view, the goal camera with the camera-to-goal error drawn ×10, and the other feedforward setting's camera path (same seed) once both have run. The wrist image outlines the hypotheses with their fit. Pure logic in `web/src/lib/g7Story.ts` with unit tests; `bun run test:e2e` checks the strip is on G7 and off E1. Wrist-image lag (Studio at 1×, `g7_dome_conveyor_wobble`, Playwright probe): 30.0 image updates per second (the capture rate), playhead-to-image lag median 3 steps, p95 5, max 6 (≤ 60 ms), longest hold 51–69 ms; at 2×, 48.6 updates per second. Not changed.
- **Camera-side error** (true camera vs true goal camera position) is larger because it multiplies any object rotation error by the 0.32 m stand-off.
- **Studio Understand stage** (`2026-12-08`, looked at in a browser, not measured). Cluttered runs (`object_follow.scene`) get a fourth strip cell, `Understand`, first: source (classical search, simulated proposals, or `provider model_version` with the licence as a badge and on hover), modelled latency, hypotheses and any non-found outcome; and a verdict chip, `right part` / `wrong part` / `right part, wrong pose` / `ambiguous` / `not found` with the error to the target, from `object_follow.scene.score` (truth, used for scoring only). The wrist survey frame is held until the result arrived plus 1 s (`UNDERSTAND_HOLD_S`; the viewer requests the survey step's frame meanwhile) and shows each proposal from the step's `scene` record: outline (polygon, else box), label, confidence and verdict, or the whole-frame search of the classical source. 3D: `ObjectAssetWire.extra_instances` drawn at their static poses with `scale` and a tinted copy of the cached GLB (`instanceTint`: ×0.5 muted, the brighter twin ×(1 + 3·(albedo − 1)) = ×2.5, an exaggeration so it reads at a glance), the true target's plate outlined in pink, a "survey · looking down" tag on the camera while the survey frame is held, and the other showcase's camera path (same seed) as an orange ghost once both have run (`sceneCounterpart`, a hint row until then). The server's `proposal_chosen` / `proposal_rejected` overlay boxes are not drawn (the record has the verdicts). Pure logic in `g7Story.ts` / `frameOverlay.ts` with unit tests; `bun run test:e2e` runs both showcases and checks the cell and the chip (this seed: classical `wrong part`, proposals `right part`). Distractors without a GLB fall back to the target's tracking edges (same asset) or a plain block.
- **Caveats.** The image is drawn from the same simplified CAD model the tracker uses, so tier B overstates real tracking accuracy (tier C GLB renders are the follow-up). The dome filter NEES (0.54) is conservative. The tracker has a cast-shadow bias that grows at oblique views (below about 72° elevation); G7 goals look down at 80°. The preset table is one seed per preset; the feedforward and cold-start studies are multi-seed.

### G7 on a static camera: camera-generic perception (tier B, backlog `C24`)

The G7 perception entry points have `_in` variants taking the assumed `CameraCalibration` explicitly, and `ObjectFollowTask.tool0_se3_controlled` selects the controlled frame (`None` = the eye-in-hand mount, bit-identical to before; golden hashes, preset pins and the regress baseline did not move). `vg-eval/tests/g7_static_camera.rs` (1280 × 960, f = 2200 px, 0.35 m range, 65° elevation, 3 mm / 2° prior): tracker 0.037 mm / 0.017° (dome) and 0.071 mm / 0.021° (turned housing); cold detection 0.378 mm / 0.205° and 0.084 mm / 0.024°.

**Limits at oblique views** (default `ObjectTrackerConfig`, measured by varying the elevation of that test; nothing was changed for them):
- Measured: the tracker holds (dome, 0.35 m) at 75° and 60° (0.33 / 0.24 mm) and 0.5 m / 60° (1.0 mm, over the 0.5 mm bar); at 45° it drifts (7 mm / 4.5°, `Degraded`). Cold detection is exact at 65–75° (0.1–0.4 mm), 0.59 mm at 70° for the dome, and at 60° the dome comes back 3 mm off and `ambiguous`; 45° is 4–12 mm off. At 0.65 m the dome tracker misses the 0.5 mm bar at 70° (0.86 mm) and 60° (1.8 mm) and drifts at 50° (7.8 mm / 5.7°); depth along the view axis is weakly observed at long range.
- `detection_view_samples` selects the occluding contour for the camera position seen from the search-centre hypothesis, once per yaw; at an oblique, long-range view the viewpoint changes across the search box, so off-centre positions score the wrong contour set (a likely cause of the cold-start degradation above; only models with `occluding_contours` are affected).
- `SupportPlaneHint` is an axis-aligned world box on a horizontal plane `z = const`; at an oblique view its image footprint is a strongly foreshortened quadrilateral, and `region_footprint` (the back-projection of a proposal outline) returns `None` for rays near the horizon (`|d.z| < 1e-9`, `t <= 0`).
- Pixel-scale constants assume wrist-scale imagery (G8 scales the search radii and the detection step with `ObjectTrackerConfig::for_image_scale`; the others stay as they are): `sample_spacing_px` 6 and `max_samples`, `search_radius_px` 20 → `refine_radius_px` 4 (a seed 20 px off a 1280 px image is a different physical error than at 640 px), `min_gradient` and `min_scale_px` 0.35 / `verify_tolerance_px` (no scaling with range or resolution), and `detect_step_m` / `detect_yaw_steps` (a metric grid independent of the pixel footprint of one step, 3 mm is under a pixel at 0.35 m here but several at 1 m).
- `Cam::project` rejects `z <= 1e-4`.
- The follower with a controlled tool frame turns the wrist FOV governor off; nothing yet protects the static camera's view of the object from the arm. G8 (ADR 0018) masks the predicted arm and coasts while the part is hidden; it still does not plan the approach to keep the part in view.

### G7 scene understanding before metric tracking (tier B, ADR 0017)

A cluttered G7 scene runs **Survey → Understand → Detect → Track → Follow**: the run starts at a survey pose 0.55 m above the station, understands the survey frame (which part is the target, and roughly where), delivers the result after its modelled latency, then approaches and runs the ADR 0016 detect → track → follow. The scene (`g7_clutter_*`): the `dome_fixture` target anywhere in a 160 × 90 mm region on a vibrating plate (3° wobble, 2 mm heave), and three distractors on their own 128 mm carrier plates — a **same-geometry twin with a brighter finish** (albedo × 1.5, drawn inside the survey view when it fits), a **0.85-scale dome** and a **bead snowflake**. Plates never overlap (12 mm gap).

**Survey reach.** A straight-down wrist camera reaches about 0.60 m above the station on the UR5e (0.65 m fails IK). At 0.55 m the frame covers about 338 × 254 mm of the support plane; the 600 × 500 mm table would need about 1.08 m. The survey covers the target region and its surroundings, **not the table** (`U2` partial, `F31`).

**Classical baseline (`none`).** The oriented-chamfer detector of ADR 0016 over the whole survey footprint less a 20 mm margin (about ±149 × 107 mm), the same 4 mm / 15° grid (97,200 hypotheses), the top 12 refined by the model tracker, the same dense verifier and ambiguity gap (6 misses). Measured 463–470 ms per frame single-thread (release, development Mac). Modelled latency 0.485 s (`UnderstandCost`: 4.5 ms per 1000 hypotheses + 4 ms per refined hypothesis, calibrated to these wall times).

**Simulated proposals.** Truth-derived boxes per instance (centre noise 6 px, inflation 15 %, label = instance label, latency 0.15 s, provenance `truth_perturbed_sim` / `n/a`), searched in their central half: about 9,500 hypotheses, 5 refined, 64–65 ms, modelled latency 0.213 s. **A labelled simulated proposer is an identity oracle by construction**: these rows say what a proposer of the stated miss / confusion / noise would buy, nothing about whether any model reaches it.

`vg-cli g7-scene-study --scenes 200 --threads 1` (scenes 9100–9299 of `g7_clutter_classical`, one survey frame each, every arm on the same frame; right = within 5 mm / 5° of the target modulo symmetry, the survey frame's accuracy at 0.55 m; Wilson 95 % intervals; pose error and wall time Student-t 95 % CIs; paired exact sign test on found-correct against the classical arm). Tier B, release, single thread, 2026-12-08.

**With the twin** (193/200 scenes have the twin inside the searched area):

| Arm | Found correct (95 % CI) | Wrong object | Ambiguous | Not found | Pose error of correct, mm / ° | Wall ms | Modelled latency s | vs classical (wins/losses, p) |
|---|---|---|---|---|---|---:|---:|---|
| classical (no proposals) | **4/200** [0.8, 5.0] % | **53/200** [20.9, 33.0] % | 143/200 | 0 | 0.58 [0.30, 0.85] / 1.46 [1.02, 1.91] (n = 4) | 470 | 0.485 | — |
| sim nominal | **196/200** [95.0, 99.2] % | 0 | 4 | 0 | 0.98 [0.91, 1.04] / 1.34 [1.28, 1.39] | 65 | 0.213 | 192/0, p < 10⁻⁵⁰ |
| sim miss 10 % | 177/200 [83.3, 92.2] % | 0 | 3 | 20 | 0.94 / 1.35 | 59 | 0.206 | 174/1 |
| sim miss 30 % | 129/200 [57.7, 70.8] % | 0 | 1 | 70 | 0.95 / 1.35 | 42 | 0.191 | 126/1 |
| sim confusion 10 % | 174/200 [81.6, 91.0] % | 0 | 6 | 20 | 0.97 / 1.34 | 59 | 0.207 | 170/0 |
| sim confusion 30 % | 134/200 [60.2, 73.1] % | 3 | 18 | 45 | 0.96 / 1.32 | 50 | 0.198 | 131/1 |
| sim centre noise 20 px | 198/200 [96.4, 99.7] % | 0 | 2 | 0 | 0.96 / 1.34 | 64 | 0.213 | 194/0 |
| sim centre noise 40 px | 188/200 [89.8, 96.5] % | 0 (1 wrong pose) | 11 | 0 | 0.97 / 1.34 | 64 | 0.212 | 184/0 |

One-sided 95 % upper bound of the confidently-wrong rate: classical 31.9 %, nominal simulated 1.3 %.

**Control: twins dropped** (`--drop-twins`, same scenes, the 0.85-scale dome and the snowflake remain):

| Arm | Found correct (95 % CI) | Wrong object | Ambiguous | Not found | Pose error of correct, mm / ° | Wall ms | vs classical (wins/losses, p) |
|---|---|---|---|---|---|---:|---|
| classical (no proposals) | **196/200** [95.0, 99.2] % | 0 | 4 | 0 | 1.13 [1.06, 1.20] / 1.41 [1.33, 1.48] | 463 | — |
| sim nominal | 199/200 [97.2, 99.9] % | 0 | 1 | 0 | 1.10 [1.03, 1.16] / 1.37 [1.31, 1.43] | 64 | 4/1, p = 0.375 |
| sim miss 10 % | 178/200 [83.9, 92.6] % | 0 | 2 | 20 | 1.09 / 1.37 | 57 | 4/22, p = 0.001 |
| sim miss 30 % | 128/200 | 0 | 2 | 70 | 1.11 / 1.38 | 41 | 1/69 |
| sim confusion 10 % | 177/200 [83.3, 92.2] % | 0 | 1 | 22 | 1.09 / 1.36 | 57 | 4/23, p < 0.001 |
| sim confusion 30 % | 140/200 | 0 | 13 | 47 | 1.10 / 1.36 | 47 | 3/59 |
| sim centre noise 20 px | 198/200 | 0 (1 wrong pose) | 1 | 0 | 1.10 / 1.37 | 63 | 4/2, p = 0.688 |
| sim centre noise 40 px | 187/200 | 0 (2 wrong pose) | 11 | 0 | 1.08 / 1.35 | 63 | 4/13, p = 0.049 |

What it shows:

- **The classical search fails on identity, not on clutter.** Without a twin it is right on 196/200 (the size variant and the snowflake are rejected by verification); with a same-geometry twin of another finish in view it is right on 4/200, and confidently wrong on 53/200 because the brighter twin's edges win the chamfer score and pass the same verification. CAD-edge verification cannot reject a part with the target's geometry. In a 40-scene pilot with a **darker** twin (albedo × 0.55) the classical arm was right on 32/40 with 8 ambiguous and 0 wrong: the twin's finish decides between holding and following the wrong part. More hypotheses would not help; an appearance check after the pose would (`U4`, `F30`; added and measured in the identity study below). That check is the baseline a learned proposer must then beat.
- **Without a twin, proposals buy speed, not correctness**: 199 vs 196 right (p = 0.375), 64 vs 463 ms, modelled latency 0.213 vs 0.485 s (lock-on 0.22 s vs 0.49 s in the presets). An **imperfect** proposer is *worse* than the classical search there (miss 10 %: 178 vs 196, p = 0.001), because a missed or mislabelled target is never searched: the stage has no classical fallback when every proposal fails (a design choice, listed as an open question).
- **Pose error is unchanged by proposals**: the same refinement measures (1.10 vs 1.13 mm in the control; the with-twin classical 0.58 mm is n = 4). The pose error of the survey frame (about 1 mm / 1.4° at 0.55 m) is what the approach starts from; the tracker refines it to the ADR 0016 numbers once close.
- **Frozen replay.** `assets/proposals/g7_clutter_sim.json` (scenes 9100–9102, written by `g7-scene-export --simulated-proposals`) replays to exactly the simulated source on those frames (test `frozen_replay_matches_the_simulated_source_it_was_written_from`); a frame with no entry gets no proposals.

**Showcases** (preset seed 776, release, `vg-cli regress`): `g7_clutter_proposals` — the labelled proposal skips the twin, found correct (0.75 mm / 0.76° from the survey frame), result and lock-on at 0.22 s, follow RMS at the workpiece 0.58 mm / 0.16° (p95 1.22 mm), estimate 0.21 mm / 0.16°, NEES 0.72, gate pass. `g7_clutter_classical` — the classical search picks the brighter twin (`wrong_object`), result and lock-on at 0.49 s, the robot follows the wrong part (follow RMS 173.6 mm / 35.8°), gate **fails by design**. Other seeds of the classical preset are ambiguous and hold at the survey pose.

**Caveats.** Tier B: the image is drawn from the same simplified models the detector matches. The simulated proposer is truth-derived. `UnderstandCost` is calibrated on one machine. The survey covers 34 × 25 cm, not the table. One survey attempt; re-surveys (`survey_attempts`) re-render the same static scene and change only the noise.

### G7 scene identity: classical appearance check vs a real learned proposer (tier B, `F29`, `F30`)

Pre-registered study: [`docs/research/g7-scene-identity-study.md`](../research/g7-scene-identity-study.md) (design and gate committed before the held-out run). 400 scenes per condition from seed 9100 of `g7_clutter_classical`, dev = even, held-out = odd (200). Both remedies get the same operator input, one teach image of the target alone.

- **Appearance check (`F30`)** — `vg_perception::appearance`: after the classical pose, per material the eroded region's mean intensity, interquartile spread and mean gradient against the teach image (log-ratio bounds 0.25 / 0.5 / 0.45, chosen on dev). Rejected poses are dropped before the ranking and ambiguity gap. Off by default (`SceneSpec.appearance`); modelled cost 2 ms per refined candidate (+24 ms per survey).
- **Learned proposer (`F29`)** — `vg-ml-export-g7`: SAM 2.1 Hiera tiny instances (12 × 9 point grid), one-shot identity against the teach instance with DINOv3 ViT-S/16 or PE-Core-S/16, and an intensity-statistics control; target label for the best instance and any within 0.05; boxes; CPU float32; frozen held-out files in `assets/proposals/g7_identity/`.

Held-out, found correct of 200 (`vg-cli g7-scene-study --design identity --split heldout --threads 1`, release, 2026-12-08):

| Arm | brighter twin | twins dropped | marked twin (same mean, stripes) | modelled latency s |
|---|---:|---:|---:|---:|
| classical | 3 (57 wrong object) | 197 | 19 (29 wrong object) | 0.485 |
| + brightness check | 188 (8 wrong) | 197 | 19 | 0.509 |
| **+ full check** | **196** (0 wrong) | **198** | **199** | 0.509 |
| sim oracle (truth-derived) | 197 | 200 | 197 | 0.213 |
| SAM 2.1 + DINOv3 | 192 (5 wrong) | 199 | 197 | 1.57–1.87 |
| SAM 2.1 + DINOv3 + full check | 197 | 199 | 197 | 1.58–1.88 |
| SAM 2.1 + PE-Core | 190 (7 wrong) | 199 | 197 | 1.71–2.08 |
| SAM 2.1 + PE-Core + full check | 197 | 199 | 197 | 1.72–2.09 |
| SAM 2.1 + intensity control | 197 | 199 | 197 | 1.15–1.28 |

Pose error of correct finds 0.93–0.94 mm (twin, marked) and 1.06–1.09 mm (no twin) in every arm with a check or proposals. Measured proposer time 1.09–2.02 s per frame on CPU (SAM 2.1 ≈ 1.1 s of it); the Rust understand stage 60–70 ms with proposals, about 470 ms for the survey-wide search.

**Gate** (ADR 0017 §6, each learned arm against classical + full check): **all 12 fail** (smallest one-sided p = 0.50; failures 3–10 vs 1–4). **Verdict: at tier B a learned proposer is not needed once the classical appearance check exists**, in any condition; it costs 3–4× the latency. The learned identity features were no better than the intensity control (DINOv3 / PE-Core named the brighter twin first in 5 / 7 scenes, the control in none). What the proposer arms add is SAM 2.1's instance regions: a 7× cheaper Rust search, paid for by 1.1 s of segmentation. Conditions where a learned proposer could win (tier C/R appearance shifts, markings the statistics miss, table-wide survey, a sub-0.4 s proposer) are listed in the study.

**Showcase `g7_clutter_learned`** (seed 776, release): the frozen file is the real proposer's output on this preset's survey frame (DINOv3 0.972 target, 0.957 brighter twin, both labelled; target tried first and verified). Found correct, result and lock-on at 1.71 s (proposer 1.6 s measured), follow RMS 0.75 mm / 0.22° (p95 1.33 mm), estimate 0.26 mm / 0.19°, NEES 1.10, gate pass. The follower's dropout limit is 2.5 s in this preset: with the default 1 s the 1.7 s-old survey result stopped the controller on arrival.

**Caveats.** Tier B (the detector matches the models that drew the image). Thresholds and margin were chosen on dev; the held-out run used them unchanged. Proposer times were measured on a laptop shared with other jobs. One teach image, rendered under the survey lighting.

### G7 mesh renderer (tier B, `vg_sim::mesh_render`)

`render_mesh_scene` draws `ObjectModel` meshes (`dome_fixture`, `bead_snowflake`) in any 6-DoF pose on their `PlatformSpec` slabs, inside the lit cell of ADR 0012 (same table, floor, panel light, ambient and noise). Measured in `crates/vg-sim/src/mesh_render/` tests with the G7 wrist camera (the eye-in-hand lens at 640 × 480, `fx = 1040`, Brown–Conrady `k1 = −0.06`, `k2 = 0.015`):

| Check | Result |
|---|---|
| Silhouette of a straight 3D edge vs its analytic projection (475 rows, coverage integral per row) | 2 × 2 sub-samples: mean 0.064 px, max 0.144 px; 4 × 4: mean 0.019 px, max 0.055 px. Same with strong distortion (`k1 = −0.25`, `k2 = 0.06`, `p1/p2 ≠ 0`, ≈15 px at the corners): 0.064 / 0.148 and 0.020 / 0.061 px. The 2 × 2 error is the coverage quantisation (±⅛ px per row), not geometry. |
| Empty scene vs lit planar renderer (part out of view, `grad_x = 0`), same seed | bit-identical, with and without shadows |
| Grey levels (noise-free, dome tilted 10°, snowflake 6°, 300 mm) | dome cap 99 DN, dark plate 21 DN, platform through the holes 169 DN; white beads 235 DN, blue 37 DN, apertures 15 DN |
| Thread count (`MeshRenderConfig::threads` 1, 3, all) | bit-identical frames |
| Release time per 640 × 480 frame, 2 × 2 sub-samples, Apple M4 Pro (`cargo test --release -p vg-sim mesh_render::tests::timing -- --ignored --nocapture`) | 1 thread: snowflake (3056 triangles) 12.5 ms, with shadows 16.3 ms; dome (992 triangles + analytic cap) 14.7 / 18.1 ms. All cores: 5.4–7.1 ms. The lit planar renderer takes 41 ms for the same camera. |

A model with a `render_mesh` (mesh-derived models such as `turned_housing`) is drawn from that mesh instead of its tracker mesh, with per-vertex normals interpolated over each triangle (Phong) and per-vertex irradiance, and the render mesh also casts the shadows. Models without one render as before (bit-identical).

Limitations: objects do not shadow themselves (the dome does not shadow its own plate) or the floor; the platform tops and the table receive shadows from 16 panel samples on a 2 mm mask. Materials follow the Blender convention (`α = roughness²`, `F0 = 0.08 · specular`); the specular term is a representative-point GGX approximation. Only `Shading::Lit` is implemented; the planar renderer's ramp, textures, glare spots and pixel occluder are not applied.

**Robot arm and held plate (`F16` for mesh scenes, opt-in, `2026-12-09`; used by the G8 runner since ADR 0018).** `MeshScene.robot` (`vg_sim::RobotOccluders`, default empty) holds UR5e link capsules (`ArmCapsule`, the photometric path's shapes) and an optional box (`HeldBox`: half extents, world pose), each with a grey `OccluderSurface` (albedo, roughness, specular; `UR5E_ARM` 0.30 / 0.45 / 0.5, `TARGET_PLATE` 0.35 / 0.9 / 0.2, simulation values chosen so neither saturates 0.4 m above the table). `vg_sim::robot_occluders(cell, q, Some(&HeldPlateSpec { half_extents_m, tool0_se3_plate, surface }))` builds them from the true kinematics at `q` (empty for an empty `q`). The G8 static-camera runner (`vg_eval::object_follow`, ADR 0018) sets it at the true joints; no other preset, runner or server path does.

- **Drawn**: each capsule is tessellated into 512 triangles (32 segments, 4 rings per rounded end, exact vertex normals, smooth-shaded), the box into 12 flat ones; they go through the same ray–triangle rasterisation, depth test and Lit shading (panel irradiance, ambient, GGX specular) as the workpieces, after the platforms. They hide workpieces, platforms and the table.
- **Shadowed** (with `MeshScene::shadows`): the tabletop and the platform tops receive the capsules' and the box's shadows through the existing 2 mm masks over the same 16 panel samples (each caster is convex, so its shadow from a sample is the convex hull of its projected vertices); the workpieces' faces, and the box's faces from the capsules, receive them per shaded point (share of the 16 samples whose segment to the point misses the exact capsules and box).
- **Not shadowed**: the arm links (not by each other, not by the box), the floor, the platforms' sides. The UR5e capsule set has no base, shoulder or tool-flange geometry beyond the four capsules (upper arm, forearm, wrist body, end effector); the end-effector capsule is shortened by its 34 mm radius so it ends at `tool0` instead of poking through a plate mounted there.

| Check (`mesh_render` / `mesh_occluders` tests; external overhead camera 640 × 480, default posture: wrist straight down 0.39 m over the table centre, 120 × 90 × 6 mm plate on the flange, dome under it and snowflake beside it) | Result |
|---|---|
| Frames without robot occluders, hashed before the change (wrist dome and housing, overhead dome with and without shadows) | byte-identical (`aarch64-macos`; other platforms skip, like the golden log hashes); an empty `RobotOccluders` with another surface renders the same bytes and RNG state |
| Arm where the capsules project | 35 / 35 axis samples of the two capsules in view (wrist body, end effector) owned by robot triangles; at least two plate corners owned by the plate |
| Workpieces behind the arm and plate | 25,673 workpiece pixels replaced, the dome centre among them |
| Shadow on the table | 75,175 of 141,064 visible table pixels darker by > 2 DN (mean 7.3 DN on a 42 DN table); 17 brighter by > 1 DN (the mask grid moves to cover the arm's shadow, shifting the bilinear edges of the workpieces' own shadows); without shadows the visible table is bit-identical |
| Shadow on the workpieces | 1,024 of 1,350 visible workpiece pixels darker by > 2 DN, none brighter |
| Convex-hull fill vs the triangle-by-triangle mask of a capsule | 0 of 50,135 shadowed texels differ |
| Thread count (1, 2, 5, all) | bit-identical frames and RNG state |

Cost (criterion, `cargo bench -p vg-eval --bench g7_hot_paths -- mesh_render_640x480/overhead`, release, 12-core Apple M4 Pro, 2026-12-09; the machine was not checked to be idle): `overhead_dome_t1` 20.15 ms → `overhead_dome_arm_t1` 36.37 ms; `overhead_dome_all_cores` 3.38 ms → `overhead_dome_arm_all_cores` 6.33 ms. In this posture the wrist fills about half of the image (2,060 extra triangles, many of them large), the plate and the dome are shaded with the per-point shadow test, and in the test scene (dome and snowflake) the table mask grows from 188 × 201 to 665 × 321 texels. The first version rasterised every light-facing capsule triangle into the masks: 78 ms / 14 ms; the convex-hull fill and clipping the platform masks to the platform tops brought it to the figures above. The unchanged paths read `dome_t1` 17.37 ms and `dome_all_cores` 3.05 ms in the same session.

### G7 photometric mesh renderer (tier B, `Shading::Photometric` on meshes, ADR 0014 addendum)

**Paired study, stated before it was run (2026-12-09).** `vg-cli study g7-photometric --seeds 12` pairs `g7_housing_turntable` (lit) with `g7_housing_turntable_photometric` (machined aluminium, panel shadows, EMVA 1288 sensor) on the same seeds (775 + k · 7919) and the same seeded placement (±20 mm, ±30°). Expectation: both arms lock on in every trial and lose no track (lost frames after lock-on ≤ 2 % in each arm); the photometric follow RMS and estimate RMS are within 2× of the lit arm's (arm means); the photometric arm is worse more often than not (highlight edges, clipped and blurred faces and shadow edges move image edges off the model's), so a sign test favouring the lit arm would not surprise; its NEES may rise but stays below 3. A failure of any of these is reported as measured, not tuned away.

*Note added 2026-12-10, after the run (the paragraph above is unedited):* the `photometric_dark_table` arm is removed from the study. It could not differ from the ceramic arm by construction: the 240 × 240 mm platform keeps the table outside the detector's window and the tracker's edge samples. Its "no difference" outcome is uninformative, not a confirmed prediction.

**Result of the first model** (release, 2026-12-09, `vg-cli study g7-photometric --seeds 12`, tier B, N = 12 paired; superseded by the re-run below, kept as the record of what was stated and measured then):

| Arm | Pass | Follow RMS mean [95 % CI] (mm) | Follow RMS (deg) | Estimate RMS (mm / deg) | NEES | Lost after lock-on | Never locked | Jerk (rad/s³) | Hold frac |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `lit` (`g7_housing_turntable`) | 12/12 | 0.226 [0.198, 0.254] | 0.20 | 0.157 / 0.058 | 0.221 | 0/3588 | 0/12 | 89.7 | 0.000 |
| `photometric` (`g7_housing_turntable_photometric`) | 12/12 | 0.226 [0.196, 0.257] | 0.20 | 0.141 / 0.087 | 0.253 | 0/3575 | 0/12 | 133.6 | 0.004 |

Paired: follow RMS lower for photometric in 8/12 (two-sided sign p = 0.39, mean margin −0.000 mm, 95 % CI [−0.014, +0.014]); estimate position RMS lower for photometric in 9/12 (p = 0.15, mean margin +0.016 mm [+0.005, +0.026]). Against the stated expectation: lock-on, no lost track, within 2× and NEES < 3 all hold; "photometric worse more often" did not: position is at parity (estimate slightly better, not significant by the sign test), while the rotation estimate error is 1.5× and the command jerk 1.5× the lit arm's (arm means; no paired test on these). Single preset run (seed 775): follow 0.192 mm / 0.204° (p95 0.356 mm), estimate 0.135 mm / 0.087°, NEES 0.24, 0 lost (lit twin 0.208 mm / 0.198°, 0.158 mm / 0.058°).

**Exposure finding (`SIM-0022`).** The preset's 0.4 ms exposure was chosen after the first runs, and that choice matters. With the first model, at the photometric default of 2 ms (16 % of the frame clipped, the flat faces mirror the 0.8 × 0.6 m panel) and at 0.6–1.0 ms with the lens blur on, the first detection was rejected as ambiguous (best pose right, 96 % inliers, residual above the widened 0.5 px `Degraded` threshold) and the part was never acquired; 0.6 ms without blur, 0.3–0.5 ms, and brushed steel at 0.6 ms acquired on the first frame. Re-checked with the corrected model (2026-12-10, seed 775, one run each): at 2 ms the part is still never acquired (about 12 % of a noise-free housing view at 0.45 m clips: 35,592 of 307,200 pixels), while 1.0 ms and 0.6 ms now acquire and pass (final position 0.215 mm and 0.107 mm), because the darker sheen keeps more of the part below full well. Clipped, blurred highlights shift the edges of flat metal faces; the results here hold for an exposure set so the part does not clip, which is what an integrator would do, but nothing in the pipeline sets it (backlog `F39`).

**Three-arm re-run with the corrected model, stated before it was run (2026-12-10).** Since the result above the photometric mesh model changed: energy-conserving materials (machined aluminium specular scale 0.9 and sheen 0.09 instead of 1.0 and the model's 0.24 albedo; Fresnel-complement diffuse on the dielectric platform), panel emitter disks twice the equal-area radius, the coarse background lattice, and the preset's table is now matte ceramic (`CeramicMatte`, about 14 grey levels at 0.4 ms in the noise-free housing view, against 3 for the dark anodised table and 48 for the part). Unscored trials (never locked on, or no frame in the steady window) now lose their pairs instead of scoring 0. Command: `vg-cli study g7-photometric --seeds 12`, same seeds (775 + k · 7919) and placements, three arms: `lit`, `photometric` (ceramic table) and `photometric_dark_table` (the same preset on `AnodizedDark`). Expectation, all arms: lock on in 12/12, no unscored trial, lost frames after lock-on ≤ 2 %, NEES < 3. Follow RMS: both photometric arm means within ±20 % of the lit mean (the follow error is dominated by the loop, not the image; it was at parity before). Estimate position RMS: both photometric arm means within ±30 % of lit, no sign test below p = 0.05 in either direction. Estimate rotation RMS: both photometric arms worse than lit, arm mean 1.2–2× the lit mean (1.5× before), and lit lower in at least 9 of 12 pairs for at least one photometric arm (the darker sheen gives the faces less contrast against the table, and the blurrier mirrored panel moves the highlight edges). Ceramic against dark table: no difference beyond the seed-to-seed spread expected; if one differs, the dark table more likely the better, because the part's silhouette contrast against it is larger (about 45 against 34 grey levels), while the ceramic table shows the cast shadows as extra edges. A failure of any of these is reported as measured, not tuned away.

**Result of the three-arm re-run** (release, 2026-12-10, `vg-cli study g7-photometric --seeds 12`, tier B, N = 12 paired per arm, 4 min 44 s on the 12-core M4 Pro, load average 2.2 at the start and 6.4 at the end; raw Markdown and JSON not committed):

| Arm | Pass | Follow RMS mean [95 % CI] (mm) | Follow RMS (deg) | Estimate RMS (mm / deg) | NEES | Lost after lock-on | Never locked | Unscored | Jerk (rad/s³) | Hold frac |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `lit` (`g7_housing_turntable`) | 12/12 | 0.226 [0.198, 0.254] | 0.20 | 0.157 / 0.058 | 0.221 | 0/3588 | 0/12 | 0/12 | 89.7 | 0.000 |
| `photometric` (`g7_housing_turntable_photometric`, ceramic table) | 12/12 | 0.219 [0.162, 0.276] | 0.20 | 0.112 / 0.081 | 0.196 | 0/3576 | 0/12 | 0/12 | 134.0 | 0.003 |
| `photometric_dark_table` (same, `AnodizedDark` table) | 12/12 | 0.219 [0.162, 0.276] | 0.20 | 0.112 / 0.081 | 0.196 | 0/3576 | 0/12 | 0/12 | 134.0 | 0.003 |

Paired against `lit` (identical for both photometric arms): follow RMS lower for photometric in 9/12 (two-sided sign p = 0.146, mean margin +0.008 mm, 95 % CI [−0.022, +0.037]); estimate position RMS lower in 12/12 (p = 0.0005, +0.045 mm [+0.042, +0.047]); estimate rotation RMS higher in 12/12 (p = 0.0005, −0.023° [−0.026, −0.020]).

- **Against the stated expectation.** Held: every arm 12/12 locked on, no unscored trial, no lost frame after lock-on, NEES below 3; follow RMS within ±20 % of lit (−3 %); rotation worse in 12/12 pairs with an arm mean 1.40× lit (expected 1.2–2×). Uninformative: the two tables gave identical numbers, but could not differ by construction (next bullet). **Contradicted:** position. The expectation was parity (within ±30 % and no sign test below 0.05); the photometric estimate was lower in all 12 pairs (p = 0.0005), arm mean 0.112 against 0.157 mm (−29 %). This gain is unexplained and confounded, not a finding in favour of the photometric model: the arms differ in pixel noise, lens blur, contrast and polarity besides the shading (isolated below). The first model showed the same direction (9/12 pairs, +0.016 mm), so the changes between the two photometric versions are unlikely causes.
- **Why the two tables give identical numbers.** On the preset seed the two runs' logs are identical step by step in every field but wall time. Their tracker-input frames differ in 98,829 of 307,200 pixels (mean 14.4 against 3.3 grey levels), all at least 202 px from the image centre: the 240 × 240 mm platform surrounds the part, so the table never reaches the detector's search window or the tracker's edge samples. The ceramic table changes the image, not any tracking number, in this geometry; the reason stated for the switch (that the table and its shadows would count) is not borne out for tracking.
- **Against the first model** (same seeds and placements): estimate 0.141 mm / 0.087° → 0.112 mm / 0.081°, follow 0.226 → 0.219 mm, NEES 0.253 → 0.196, command jerk 133.6 → 134.0 rad/s³. Single preset run (seed 775, after the lattice and ambient fixes): follow 0.173 mm / 0.205° (p95 0.361 mm), estimate 0.110 mm / 0.080°, NEES 0.188, 0 lost (first model 0.192 mm / 0.204°, p95 0.356 mm, 0.135 mm / 0.087°, NEES 0.241).
- **Unscored-trial fix.** Before 2026-12-10 an object-follow trial that never locked on scored 0 mm and won its pairs; no trial of this study or of `g7-feedforward` was unscored, and `vg-cli study g7-feedforward --seeds 10` re-run with the fix gave the published numbers unchanged (7.588 / 0.235 mm, +7.354 mm, 10/10).

**Isolation arms, stated before they were run (2026-12-10).** The photometric arm's 29 % lower position error is unexplained, and it is confounded: the two arms differ in more than the shading. The lit preset adds Gaussian noise of 2.0 DN to every pixel; the photometric sensor has Poisson shot noise and 3.1 e⁻ read noise, about 0.6 grey levels on the part (about 48 levels at 0.4 ms). Only the photometric arm applies the thin-lens PSF; the lit arm has only the 2 × 2 box supersampling, which leaves edges sharper and more prone to pixel-locking. The edge contrast and polarity differ (lit: a light part on a dark platform at about 2 DN noise; photometric: a part at about 48 levels on a nearly black platform). The first model already showed the same direction (9/12 pairs, +0.016 mm), so the changes between the two photometric versions are unlikely causes. Three arms on the lit preset isolate the first two confounds, same command, seeds and placements, together with a re-run of `lit` and `photometric` (the photometric arm now with the lattice tolerance from the effective lobe width and the ambient view cosine): `lit_lens_psf` (the photometric preset's lens PSF, `RenderConfig::lit_lens_psf`), `lit_photometric_noise` (Gaussian noise 0.6 DN instead of 2.0) and `lit_lens_psf_photometric_noise` (both). Expectation:

- Every arm locks on in 12/12, no unscored trial, lost frames after lock-on ≤ 2 %, NEES < 3; `lit` reproduces its numbers exactly (its configuration is unchanged).
- `photometric`: position, rotation and follow means within ±10 % of the three-arm re-run (0.112 mm, 0.081°, 0.219 mm); position lower than lit in at least 10/12 pairs.
- `lit_lens_psf` (the main hypothesis: the PSF removes pixel-locking of box-filtered edges): position lower than lit in at least 9/12 pairs, arm mean within ±20 % of the photometric arm's.
- `lit_photometric_noise`: position mean within ±15 % of lit, no sign test against lit below p = 0.05 (the estimate error is dominated by systematic error, which the filter does not average away, not by pixel noise).
- `lit_lens_psf_photometric_noise`: position mean within ±15 % of `lit_lens_psf`.
- Rotation: every isolation arm within 0.5–2× lit; no direction predicted.

If no isolation arm comes within ±20 % of the photometric position, the cause is elsewhere (contrast, polarity or the shading itself) and stays unexplained; a failure of any line is reported as measured.

**Result of the isolation arms** (release, 2026-12-10, `vg-cli study g7-photometric --seeds 12`, tier B, N = 12 paired per arm, same seeds and placements, 6 min 29 s on the 12-core M4 Pro, load average 3.0 at the start and 7.3 at the end; the photometric arm with the lattice and ambient fixes; raw Markdown and JSON not committed):

| Arm | Pass | Follow RMS mean [95 % CI] (mm) | Estimate RMS (mm / deg) | NEES | Lost after lock-on | Unscored | Jerk (rad/s³) |
|---|---:|---:|---:|---:|---:|---:|---:|
| `lit` | 12/12 | 0.226 [0.198, 0.254] | 0.157 / 0.058 | 0.221 | 0/3588 | 0/12 | 89.7 |
| `photometric` | 12/12 | 0.219 [0.162, 0.277] | 0.112 / 0.082 | 0.198 | 0/3576 | 0/12 | 133.4 |
| `lit_lens_psf` (lit + the photometric preset's lens PSF) | 12/12 | 0.203 [0.170, 0.235] | 0.137 / 0.093 | 0.306 | 0/3588 | 0/12 | 91.7 |
| `lit_photometric_noise` (lit, 0.6 DN noise instead of 2.0) | 12/12 | 0.226 [0.198, 0.254] | 0.157 / 0.058 | 0.221 | 0/3588 | 0/12 | 89.6 |
| `lit_lens_psf_photometric_noise` (both) | 12/12 | 0.202 [0.171, 0.233] | 0.137 / 0.093 | 0.307 | 0/3588 | 0/12 | 90.0 |

Paired, position estimate RMS: `photometric` lower than lit in 12/12 (p = 0.0005, +0.044 mm [+0.042, +0.047]); `lit_lens_psf` lower than lit in 12/12 (p = 0.0005, +0.020 mm [+0.018, +0.022]) and higher than photometric in 12/12 (−0.025 mm [−0.028, −0.021]); `lit_photometric_noise` against lit 6/12 (p = 1.0, −0.000 mm [−0.001, +0.000]); both against lit as `lit_lens_psf` (+0.020 mm). Rotation: `lit_lens_psf` higher than lit in 12/12 (−0.035° [−0.038, −0.031]), `photometric` in 12/12 (−0.023°), the noise arm 7/12 lower (p = 0.77). Follow: `lit_lens_psf` lower than lit in 12/12 (+0.024 mm [+0.019, +0.029]), `photometric` 9/12 (p = 0.146).

- **Against the stated expectation.** Held: every arm 12/12, no unscored trial, no lost frame, NEES below 3; `lit` reproduced exactly; `photometric` within ±10 % of the re-run (0.112 mm, 0.082°, 0.219 mm) and lower than lit in 12/12; `lit_lens_psf` lower than lit in 12/12; `lit_photometric_noise` within ±15 % of lit with no significant sign test (it changed nothing measurable); the combined arm equal to `lit_lens_psf` within ±15 %; rotation of every isolation arm within 0.5–2× lit. **Missed:** `lit_lens_psf` is 22 % above the photometric position mean (0.137 against 0.112 mm; expected within ±20 %).
- **What this isolates.** The lens PSF accounts for about half of the position gap (0.020 of 0.044 mm), for the follow gain and for all of the rotation penalty (the PSF alone raises rotation error to 0.093°, above photometric's 0.082°): blurring the box-filtered lit edges trades position for rotation. Pixel noise at 0.6 against 2.0 DN accounts for none of it. The other half of the position gap (0.025 mm, lower for photometric in 12/12 pairs against `lit_lens_psf`) remains unexplained: contrast, polarity and the shading itself were not isolated. Neither model is shown to be closer to a real camera by this; the photometric model's lens blur is one reason its position estimate is better.

**What the model is** (`crates/vg-sim/src/mesh_render/photometric.rs`; ADR 0014 addendum):

- *Shading:* each shaded point is evaluated with `calib-light-physics` `evaluate_surface_electrons_with_occluder_fn`, once per panel source with its own visibility, plus the room ambient (its Fresnel-complement coupling at the view cosine `n · wo`; before 2026-12-10 the camera's off-axis cosine, 2.4 times too much ambient on a grazing dielectric face); the pixel's electrons per unit radiance come from `CameraSpec::electrons_per_unit_radiance`. The panel is 16 point sources upstream, not an area light: a sample's emitter radius only widens its GGX lobe (`α_eff = √(α² + (δ/2)²)`, `δ = atan(r / d)`), its irradiance stays inverse-square. The mesh model gives each panel sample twice the radius of the disk of its share of the panel (196 mm; the planar path keeps 25 mm), so neighbouring highlights overlap and a convex glossy face mirrors one panel (dome highlight ripple 2.2 %; 22.8 % with equal-area disks), at the price of a mirrored panel about one sample spacing blurrier than its outline (backlog `F40`).
- *Materials:* every material reflects at most what it receives (diffuse plus specular directional albedo ≤ 1, 0°–85°, upstream `TargetMaterial::directional_albedo`). `PhotometricConfig::object_material` (here `MachinedAluminum`: conductor `(n, k)` with `R(0°)` 0.923, GGX roughness 0.14, specular scale 0.9, sheen 0.09; albedo 0.920 at 0°); a metal has no subsurface diffuse, so a conductor workpiece takes the preset's sheen (darker only where the model's albedo is lower). Without a preset each model material is a Blender-convention dielectric (`F0 = 0.08 · specular`, `α = roughness²`) with the model's albedo under upstream `FresnelComplement` coupling. Platforms matte, robot links and the held box dielectrics from their `OccluderSurface` (also `FresnelComplement`), tabletop and floor `table_material` (the preset: `CeramicMatte`) with the planar path's white fractions. `BrushedSteel` is upstream brushed steel (iron, `R(0°)` 0.51); the planar renderer still uses the former, non-conserving metal values (`planar_legacy_material`, backlog `F38`).
- *Shadows (overhead panel only):* tabletop and platform tops read the lit model's 2 mm masks bit by bit per sample; workpiece faces read one `DepthRaster` shadow map per sample (1 mm texels over the workpieces' bounding sphere, at most 512², cast by every workpiece's tracker mesh and the platforms, 2 × 2 PCF, normal offset and a 2.5 mm bias that covers the tracker-vs-render-mesh difference); the robot's capsules and box block per sample exactly. The penumbra is the sum of 16 hard shadows, so it is a 16-step staircase about as wide as the panel's angular size. With more than 32 panel samples each sample takes its nearest shadow light's visibility (until 2026-12-10 the samples between the 32 shadow lights shone through every shadow).
- *Sensor:* one thin-lens PSF for the frame, at the first workpiece's depth (`effective_psf_aniso_px`, then upstream `convolve_separable_aniso_banded` on the render threads, bit-identical to the serial convolution), then `readout_pixel_emva1288` per pixel (IMX287-like: 33 ke⁻ full well, 3.1 e⁻ read noise, 12 bit, 8-bit output), each row from its own `ChaCha8` stream forked in row order.
- *Sampling:* the lit model's sub-sample groups; pixels whose sub-samples fall on several triangles of one smooth surface are shaded once; smooth regions are interpolated from a 2-pixel lattice when neighbours agree and every source's half vector moves by at most a tenth of the lobe's effective GGX width (roughness widened by the source's angular size; a highlight peak is cut by at most about 2 %: 1.80 % at the largest accepted tilt under the coaxial ring, 32.2 % with the former roughness-only tolerance), the matte background (table, floor, sky, platforms) from a 4-pixel lattice. Against shading every pixel, after the lens PSF and without clipping (`photometric_lattice_matches_exact_shading`, grey levels of the default sensor): housing view (69.6 % background) at 0.4 ms mean 0.0021, at most 0.63 (0.47 within 2 px of an image edge); at 2 ms mean 0.0061, at most 1.57, 72 pixels above one level; under the coaxial ring, where highlights reach 160 times full well, at most 2.7 % relative error above 10 levels; overhead view of the dome and snowflake (88.5 % background) at most 0.98. The largest errors at 2 ms exceed the shot noise at full well (182 e⁻, 1.4 levels).

| Check (`mesh_render` tests) | Result |
|---|---|
| Self-shadowing: housing alone, shadows on vs off | > 200 object pixels darker by > 10 %, none brighter, the top of the cap unchanged within 2 % |
| Cast shadow of the housing on the table | > 500 table pixels darker by > 10 %, a frame corner unchanged within 1 % |
| Arm (overhead camera, default posture) | > 2,000 arm pixels, most lit; > 1,000 pixels of unchanged surfaces darker by > 10 % (its shadow); none brighter by more than the mask resampling (≤ 6 %, the lit model shows the same) |
| Readout noise on a uniform field (8, 16, 28 ke⁻) | grey-level variance within 15 % of `s² (μ + σ_r²) + 1/12`, increasing with the signal |
| Thread count (1, 2, 3, 8) | byte-identical frames; another seed differs |
| Energy (`photometric_mesh_materials_conserve_energy`) | every material the mesh model builds (each built-in workpiece with each object preset and its own materials, platforms, robot links and box, each preset as table) ≤ 1 + 2·10⁻³ from 0° to 85° in 5° steps, point and 0.25 rad emitter; highest 0.920 (machined aluminium at 0°); the planar renderer's metals 1.055 and 1.162 at 0° (negative control) |
| Dome highlight (`photometric_dome_highlight_has_no_sample_grid`) | peak-to-valley ripple 2.2 % on the housing's dome and 2.1 % on the dome fixture (22.8 % and 23.3 % with equal-area disks); peak 83,134 and 81,573 e⁻ (128,276 and 125,493) |
| 8 × 8 panel samples (64 > 32 shadow lights) | the housing's shadow on the table takes 3.889·10⁶ e⁻ against 3.896·10⁶ with 16 samples (re-measured 2026-12-10; about 2.0·10⁶ before the fix) |
| Lit and flat output | frame hash pins, all golden log hashes and every `regress` entry other than `g7_housing_turntable_photometric` unchanged; the planar photometric E4 presets too |

Cost (criterion, `cargo bench -p vg-eval --bench g7_hot_paths -- mesh_render_640x480`, release, 12-core Apple M4 Pro, 2026-12-10 after the lattice and ambient fixes; load average 11.7 at the start and 5.5 at the end from other sessions, so the all-core figures carry noise; in brackets the same day before those fixes, load 6.8–7.6):

| Scene (640 × 480, 2 × 2 sub-samples, shadows) | Lit, 1 thread | Lit, all cores | Photometric, 1 thread | Photometric, all cores |
|---|---:|---:|---:|---:|
| Housing on the wrist camera (bench pose, 0.45 m, the preset's platform for photometric) | 64.8 ms (65.3) | 11.6 ms (11.5) | 170.0 ms (157.0) | **25.7 ms** (24.9) |
| Overhead dome, no arm | 21.7 ms (21.9) | 3.16 ms (3.34) | 91.0 ms (66.7) | 12.4 ms (10.3) |
| Overhead dome with arm and plate | 37.1 ms (37.8) | 5.97 ms (6.04) | 131.6 ms (108.0) | 18.4 ms (16.7) |

The housing frame fits a 33 ms live budget on all cores (25.7 ms, 2.2× lit), with about 7 ms left, not enough for perception on the same cores. The lattice tolerance from the effective lobe width costs 8 % on the housing and 36 % on the overhead dome on one thread (more pixels shaded exactly, and a pass over the sources per interpolated pixel); the lit numbers moved by at most 5 % between the two runs, so this is not load alone. Where the time goes (ignored test `photometric_timing`, housing): about 70 % of the single-thread time in the upstream per-source BRDF evaluation (≈ 1 µs per point for 16 sources), the rest in the geometry pass, the frame build (lit masks and the 16 shadow maps: about 30 ms on one thread, 9 ms on all cores) and the readout (PSF and EMVA 1288: about 15 ms on one thread, 4 ms on all cores). The lattice cut the shading time by about a third (the machined metal's narrow specular lobe keeps most of the part exactly shaded); the per-pixel loop allocates nothing (lattice nodes and sub-sample buffers are per-band scratch). Next steps are upstream: a batched or SIMD BRDF over sources. A `g7_housing_turntable_photometric` run takes about 9 s (300 frames) against 5.5 s lit.

**Not modelled** (backlog `F39`–`F41`): a true area light (16 point samples with widened lobes, `F40`), exposure control (`F39`), interreflection (light bounced between the part's faces or from the platform), textures and decals beyond the table's albedo map and stripe markings, lens flare and ghosting, rolling shutter, colour (one wavelength, 525 nm), per-pixel depth of field (one PSF per frame), robot links shadowing each other or the floor, shadows for the coaxial and dark-field rigs (`F41`).

## G8 Static-camera guidance (tier B, ADR 0018)

A static (eye-to-hand) camera measures the `turned_housing` on a fixture plate on the table and guides a tool frame on the robot to a pose relative to it; in the occluded case the robot holds a 200 × 160 × 6 mm plate that hides the part as it arrives. Same object-follow loop as G7 (`ObjectFollowSpec.static_camera`), no separate runner.

- **Camera:** 1920 × 1200, f = 2730 px (a 2.3 MP global-shutter class sensor, 5.86 µm pixels, 16 mm lens), 0.85 m from the aim point at 70° elevation, on the far side of the table looking toward the robot: **3.21 px/mm** at the part (the G7 wrist camera has 3.25 px/mm), about 0.60 × 0.37 m field of view at the part. Ray cache 103 ms once; render 35 ms p50 on all cores (the first frame about 450 ms with the lazy subpixel rays).
- **Perception:** detection and tracking through the `_in` entry points with the assumed external calibration; search ±70 mm around the aim point on the fixture-plate plane; thresholds scaled to the image (`ObjectTrackerConfig::for_image_scale`, identity at the wrist reference); hidden-line removal in the detector (`detect_hidden_lines`, G8 only). The tracker's camera-origin covariance is converted to the observation contract (`covariance_about_object_origin`) on G8 only.
- **Predicted occlusion:** the UR5e capsules and the held plate at the **encoder** joints through the nominal model and the **assumed** camera pose (`predicted_occluders`, built once per capture); samples whose line of sight passes within 5 mm + 24 px of them are masked (not matched, not missed). Under 40 % visible: `Lost`, "occluded by robot", no re-detection; the filter coasts (60 s limits, near-zero process noise, feedforward off). A cold (re-)search masks them too (`detect_object_pose_masked_in`; its occluder depth map costs about 6 ms at 1920 × 1200, inside the detect stage); it ranks a partly masked pose by `misses + ⌈n_masked · p⁺⌉` (`p⁺` the upper 95 % Wilson bound of the visible miss rate), and a search whose every refinement is blind marks the capture "occluded by robot" rather than a plain miss. These two review follow-ups moved no result: golden log hashes unchanged, and the main, joint-bias and no-calibration-error study arms re-run with them came out identical trial by trial (the `--no-mask` arm does not take the masked path). Rendered robot: true joints.
- **Occlusion scored on truth (ADR 0018 amendment, 2026-12-10):** per capture, the true part's model-edge samples (shared `vg_core::model_edges` geometry, true camera, true pose) against the robot at its **true** joints with no margin (`true_occluders`, `score_occlusion`). The part is *truly blind* on a capture when more than 60 % of its samples are hidden; the hidden-at-end gate uses that (it used the tracker's own verdict before). The mask is compared with the truth: recall (truly hidden samples masked) and false-mask fraction (masked samples truly visible).
- **Reported uncertainty:** filter covariance plus the declared calibration σ (0.3 mm, 0.02° per camera axis) through the lever arm; checked against a Monte Carlo through the workcell chain (`static_camera::tests`).

Presets (release, one run each at the preset seed; first measured 2026-12-09, re-run 2026-12-10 with the amendment: every earlier number unchanged, truth columns new):

| Scenario (seed) | Case | Measured object pose (last visible frame) | Final tool error | Blind share after lock: tracker / truth | Mask recall / false-mask (truth) | Wall time |
|---|---|---|---|---|---|---|
| `g8_static_measure` (881) | robot parked, 3 s | 0.056 mm / 0.009° | (not guided) | 0 / 0 | — (nothing hidden or masked) | 2.9 s |
| `g8_static_guide` (882) | 100 mm tool to 40 mm above the part, arm partly in view (up to 64 samples masked) | 0.138 mm / 0.020° | **0.157 mm / 0.022°** | 0 / 0 | 100 % / 47.0 % | 6.1 s |
| `g8_static_guide_occluded` (883) | plate face to 30 mm above the part; part hidden from 2.6 s | 0.120 mm / 0.019° | **0.323 mm / 0.071°** (part hidden) | **0.68 / 0.64** | 100 % / 12.4 % | 6.2 s |
| `g8_static_guide_calib_error` (884) | as above, camera 0.92 mm / 0.047° off its calibration | 1.153 mm / 0.070° | **1.310 mm / 0.145°** | 0.68 / 0.65 | 100 % / 12.0 % | 6.2 s |
| `g8_static_guide_joint_error` (885, added 2026-12-10) | as the occluded guide, hidden 5 mrad bias on every joint (alternating signs) and 0.2 mrad repeatability: the predicted robot is not the drawn one | 0.123 mm / 0.019° | 3.699 mm / 0.694° (reported, not gated: the joint error moves the tool) | 0.68 / 0.63 | 99.8 % / 15.6 % | 7.5 s (machine shared with other builds) |

Every preset is hidden at the end on truth where its gate asks for it (occluded, calibration error, joint error).

**Pre-registered study** (ADR 0018 committed before the run): `vg-cli g8-study g8_static_guide_occluded --trials 50 --base-seed 8800`, tier B, N = 50 full closed-loop runs, part within ±50 mm of the aim point at any yaw, the camera's true pose drawn per trial from the declared σ. First run 2026-12-09: release, 6 min 10 s on the 12-core M4 Pro (median 6.6 s per run). **Gate amended after that run** (ADR 0018, *Amendment (review)*): "part hidden at the end" was the tracker's own verdict and is now scored on truth. Re-run 2026-12-10 with the amended code, same command and seeds: 7 min 57 s, median 8.4 s per run, on a machine shared with other builds.

| Gate | Threshold | First run, 2026-12-09 | Re-run, 2026-12-10 | Pass |
|---|---|---|---|---|
| Object position error RMS (last visible frame) | ≤ 1.0 mm | 0.656 mm | 0.656 mm | pass |
| Object rotation error RMS | ≤ 0.5° | 0.045° (tilt 0.038°, yaw 0.024°) | same | pass |
| Confidently wrong cold starts | 0 | 0/50 (one-sided 95 % bound ≤ 5.1 %); 0 ambiguous | same | pass |
| Mean position NEES (3 DoF) | [1.5, 6] | 2.91 (median 2.21, max 12.2) | 2.91 | pass |
| Part hidden by the robot at the end | 50/50 | 50/50 by the tracker's verdict | **50/50 on truth** (95 % CI [92.9, 100] %; the true hidden share at the last capture 76.6–100 %, median 89.9 %, threshold 60 %); tracker's verdict also 50/50 | pass |
| Final tool error, p95, part hidden | ≤ 1.5 mm | 1.093 mm (RMS 0.712, max 1.407; 50/50 within 1.5 mm, CI [92.9, 100] %); rotation p95 0.172° | same | pass |

Further arms of the re-run (same seeds, placements and calibration draws, so paired; raw outputs not committed, commands in ADR 0018):

| Arm | Object position RMS | Mean NEES | Final tool p95 (RMS, max) | Hidden at end: truth / tracker | Mask recall / false-mask (pooled) |
|---|---|---|---|---|---|
| Main (gated) | 0.656 mm | 2.91 | 1.093 mm (0.712, 1.407) | 50/50 / 50/50 | 99.98 % / 11.6 % |
| `--no-mask` (ablation) | 0.659 mm | 2.88 | 1.121 mm (0.701, 1.292) | 50/50 / 0/50 | — (nothing masked) |
| `--joint-bias-mrad 5` | 0.656 mm | 2.91 | 6.505 mm (4.627, 6.956), not gated | 50/50 / 50/50 | 99.99 % / 11.9 % |
| `--no-calibration-error` | 0.204 mm | 0.42 (filter alone 5.19) | 0.580 mm (0.359, 0.685) | 50/50 / 50/50 | 99.98 % / 11.5 % |

- **Without the mask, N = 50, paired by seed** (`vg-cli g8-compare study_main.json study_nomask.json`; without minus with): final tool error −0.011 mm (95 % CI −0.029 to +0.007 mm; 26 worse, 24 better; exact sign test p = 0.89): **no detectable effect**. Measured object position +0.004 mm (95 % CI −0.001 to +0.008 mm; 33 worse, 17 better; sign test p = 0.033, which does not survive a Bonferroni correction for the two outcomes tested, 0.066): a difference of a few micrometres at most, not shown at this N. The robust weights and the lost-frame verdict already keep most of the plate's edges out of the fused estimate. What the mask changes is that the tracker knows it is blind: without it the tracker never reports "occluded by robot" (0/50), the covered frames are `Lost`, and every few start a new cold search (72 against 1 on the preset seed), so a run took 49.3 s instead of 8.4 s (median, shared machine). The earlier single-seed ablation (seed 883: 0.483 mm against 0.323 mm final tool) was seed luck (`SIM-0021`).
- **Mask against truth:** of the samples the true robot hid, the mask removed 99.98 % (249 left in, in 4 of 50 trials); 11.6 % of what it removed was truly visible (5.2–19.0 % per trial). With a 5 mrad joint bias: 99.99 % and 11.9 %; the margins absorb it.
- **Joint error moves the tool, not the measurement:** with ±5 mrad per joint the measured part is unchanged (0.656 mm RMS) but the tool lands 6.5 mm p95 from the goal; the static camera does not see the tool, so eye-to-hand guidance cannot correct the arm's kinematic error.
- **Filter-only NEES** (`nees_pos_filter`, no declared calibration term): mean 65.7 (median 44.4) with the calibration error drawn, i.e. the filter's own covariance alone would be about 20× overconfident as a claim about the world. Without the calibration error (`--no-calibration-error`), where the filter's covariance is the one to test: mean 5.19 (median 4.44) against 3, about 1.7× overconfident; the reported NEES with the declared calibration term is then 0.42 (conservative, as expected; this arm is not gated).

- The calibration error dominates: without it (`--no-calibration-error`, N = 50 at the same seeds, 2026-12-10) the object error RMS is 0.204 mm and the final tool p95 0.580 mm (the N = 4 smoke run before pre-registration: 0.22 mm and 0.40 mm). The run-level gate of the preset (1.0 mm on the measured pose of one run) was exceeded in 5 of the 50 study runs (1.07–1.20 mm), each a calibration draw near 2σ; the pre-registered gate is the RMS over the study.
- Blind share after lock by the tracker's verdict 0.63–0.71 (mean 0.68), on truth 0.59–0.68 (mean 0.638): the plate hides the part for the last two thirds of the captures, and the tool lands on the estimate from before.
- Coasting is not free: over 5 s blind the filter's estimate drifts by about 0.2 mm (its velocity estimate is not exactly zero); `g8_static_guide_occluded` ends 0.32 mm from the goal against 0.16 mm for the unoccluded guide.

Per-stage wall time (`g8_static_guide_occluded`, release, 12-core M4 Pro, 2026-12-09): render 35.0 / 38.8 ms (p50 / p95, simulator cost), detect 574 ms (once, 1920 × 1200), track 7.4 / 7.8 ms, control 0.002 / 0.009 ms; perception + control 7.5 / 7.8 ms per frame, inside the 67 ms period of the 15 Hz camera. The amendment's masked cold search adds an occluder depth map of about 6 ms per search (measured 4.8–6.6 ms over the presets' searches, 2026-12-10, machine shared with other builds), counted in the detect stage.

**Limits.**
- **The model that draws the image is the model matched**: no model-to-part, finish or fixture error; real ones add to the systematic term.
- **Oblique elevation:** single frames without the arm at 60°, 70°, 80°, 90° tracked the housing to 0.02–0.24 mm; the dome fixture on the dark 0.15-albedo platform was not detected at 80–90°. Only 70° runs closed loop.
- **Encoder-only occluder prediction:** the nominal kinematic model is the true one apart from the joint error of `g8_static_guide_joint_error` and the `--joint-bias-mrad` arm (5 mrad per joint, absorbed by the 5 mm + 24 px margins); link-length error and cable dress are not modelled and would need a larger margin.
- **Robot shadows are not masked:** the shadow the arm or plate casts on the part is not predicted; a shadow edge near a model edge can still be matched.
- **The Studio cannot show prediction error:** it re-renders the static frame with the arm at the logged encoder angles (true joints are not logged), so the drawn arm is the predicted one.
- **Static part only** (the filter settings assume it); robot-to-world calibration is exact; only the camera's extrinsics err.
- The tool approach does not plan to keep the part in view; it simply finishes blind.
- G7 keeps the tracker's camera-origin covariance (see ADR 0018 §3); converting it would move G7 results and is left for a separate change.

## Dome fixture workpiece asset

[`dome_fixture`](../../assets/workpieces/dome_fixture/README.md) provides photo-derived nominal geometry, a Blender scene, a GLB mesh, and metre-scale landmarks. `scripts/build_workpiece_models.py` derives its simplified tracking model (`model.json`, 992 triangles, exact 4-fold symmetry) used by G7. The physical scale is unverified.

## Bead snowflake workpiece asset

The [bead snowflake model](../../assets/workpieces/bead_snowflake/bead_snowflake.blend) reproduces the 180-bead layout from two photographs, including the two-bead tip that can resolve the otherwise near-60° yaw ambiguity. It includes a [GLB mesh](../../assets/workpieces/bead_snowflake/bead_snowflake.glb) and [object-frame landmarks](../../assets/workpieces/bead_snowflake/landmarks.json) in metres for offline scene authoring and pose experiments. `scripts/build_workpiece_models.py` derives its simplified tracking model (`model.json`, 3,056 triangles, near-6-fold symmetry broken by the two-bead tip) used by G7. The 5 mm bead pitch, 4.5 mm thickness, and underside profile are provisional. Regenerate the asset with `blender -b --python-exit-code 1 --python assets/workpieces/bead_snowflake/build.py`.

## Local workpieces (G7, not committed)

A G7 workpiece is a built-in asset (`dome_fixture`, `bead_snowflake`, `turned_housing`, compiled in) or a *local* slug (`[a-z0-9_-]+`, `vg_core::WorkpieceRef`; on the wire the same plain string). Local models live outside git, by convention in the ignored `assets/privatepieces/` (CI fails if anything under it is tracked), one directory per part: `<dir>/<slug>/model.json` (schema `vg-object-model/1`, the same as the built-ins, `object_id` equal to `<slug>`) and optionally `<dir>/<slug>/<slug>.glb` for display. `vg_core::WorkpieceLibrary` resolves a slug, loads a local model on first use and keeps it for the library's lifetime (restart the server after editing a model). Point the server or CLI at the directory with `--workpiece-dir` or `VG_LOCAL_WORKPIECES_DIR` ([`crates/vg-cli/README.md`](../../crates/vg-cli/README.md)), then pick the part in the Studio editor (Scene → 3D Workpiece) or pass `--asset <slug>` / `RunRequest.asset`; any `g7_*` showcase runs with it. Without a GLB the Studio draws the tracking edges.

A local part comes from its CAD mesh through `scripts/import_workpiece_mesh.py` (STL or GLB; see *Mesh-derived workpieces* below and the vg-cli README), into `assets/privatepieces/<slug>/`. The plumbing was tested with a temp-dir copy of the dome model under another slug: the run matches the built-in dome run step for step (`crates/vg-eval/tests/local_workpiece.rs`, `crates/vg-server/tests/local_workpieces.rs`). The importer was also run on a local workpiece that stays out of the repository; its results are not published here.

## Mesh-derived workpieces (G7, tier B, ADR 0016 addendum)

`scripts/import_workpiece_mesh.py` turns an STL or GLB into a `vg-object-model/1` model. The model has a tracker mesh under 5,000 triangles, crease chains from the cleaned full-resolution mesh (a chain within 1 mm of a longer one for half its length is dropped), `occluding_contours`, a 24,000-triangle smooth-shaded `render_mesh`, and two measured fields: `model_tolerance_um` (RMS two-sided surface distance between tracker mesh and source mesh, chain simplification in quadrature) and `yaw_edge_fraction` (share of chain length that moves off every chain when the part turns ±5°). The importer core is plain Python with unit tests (`python3 -m unittest discover -s scripts -p 'test_*.py'`; Blender is used only to load GLBs and decimate). Two imports give byte-identical files, and the output carries no file name or path. The public stand-in `turned_housing` is a procedural turned part about 160 mm across and 70 mm tall. It has a milled flat on the flange, two bosses, a key block and a radial port, and is written as a messy STL (T-junctions, open-shell details, a sliver, a collapsed and two duplicated triangles). Imported: 44,650 cleaned triangles, a 4,000-triangle tracker mesh, 23,998 render triangles, 23 crease chains, symmetry `none`, model tolerance 33 µm, yaw edge fraction 0.19. `build_workpiece_models.py --check` re-runs the Blender-free steps (chains, symmetry, material, contour settings, and the two measured fields from the committed tracker mesh) and checks that the meshes are well formed; it does not re-decimate.

Measured (release, 2026-12-08):

| Check | Result |
|---|---|
| `g7_housing_turntable` (seed 775; 10 mm/s, 10°/s, 4° wobble, 10 s; 0.45 m stand-off, 240 mm dark platform) | follow RMS at the workpiece **0.208 mm / 0.198°** (p95 0.408 mm), estimate 0.158 mm / 0.058°, NEES 0.22, lock 0.0 s, 0 lost frames, 0 FOV exits, 0 symmetry flips |
| Cold start, `vg-cli g7-cold-start g7_housing_turntable --trials 50` (seeds 6700–6749, ±25 mm, any yaw) | **50/50 right, 0 ambiguous, 0 confidently wrong** (right rate [92.9, 100.0] %; wrong rate ≤ 5.1 %, one-sided 95 %). Before the weak-yaw search and the model tolerance were added: 37 right, 0 ambiguous, 13 confidently wrong, all within 0.3 mm and 2–11° off in yaw. |

- **Occluding contours.** Per pose, the contour samples come from the tracker-mesh edges whose two faces turn opposite ways seen from the camera (open edges are off for imported models). They are kept only if the edge is smooth (dihedral ≤ 40°) and its smooth normal is within 10° of grazing. Without the grazing test most flip edges of a decimated mesh are folds between two facets that both nearly face the camera. Samples have no polarity and go through the same hidden-line test and normal search as the crease chains. The adjacency (`vg_core::ContourEdges`) is built once when the model loads. Per pose the cost is one dot-product pass over the candidates (the stand-in has a few thousand), then the usual sampling.
- **Weakly pinned yaw.** On a body of revolution only the flat and the small details fix the yaw. Before the flat was added (bosses, key and port only), the cold start gave 30 right, 5 ambiguous and 15 wrong, with yaw errors up to 153°. The flat removed the gross errors, but 13/50 stayed confidently wrong by 2–11°: the tracker's search radius does not reach the details from a wrong yaw a few degrees off, and candidates less than 10° apart were not counted as distinct. The stand-in's yaw edge fraction is 0.19, under the detector's 0.35 threshold. The detector now refines yaw-turned copies of its best pose (±3° to ±12°) and counts poses more than 2° apart as distinct, which makes all 50 right. The built-ins carry no yaw edge fraction and are unaffected.
- **Model tolerance.** A tracker mesh decimated from a detailed CAD part does not fit its own image exactly: on a local workpiece, the residual at the true pose stayed above the fixed 0.5 px `Degraded` threshold, so every track was `Degraded` and every detection ambiguous, although the best hypothesis was right. The tracker now adds the model tolerance, projected at the object's range, in quadrature to the `Degraded` threshold and the verification tolerance, and to its covariance floor (ADR 0016 addendum). The stand-in's 33 µm is 0.08 px at 0.45 m and changes little. With the default configuration the local workpiece now locks on and follows, and its cold start has no confidently wrong result; its numbers are not published here.
- **What the render-mesh/tracker-mesh split shows, and what it does not.** The wrist image is drawn from the 24k-triangle render mesh with interpolated normals. The tracker matches contours of its 4k-triangle mesh and crease chains from the full mesh, so its decimation error is in the measured numbers, and smooth shading no longer marks the facet edges it searches for (cap shading roughness 49.7 against 171.6 for the facets, `mesh_render` test). Both meshes are still the same CAD geometry in the same renderer and camera model: manufacturing deviation, real materials, real optics and calibration error are not in it, so tier B still overstates real accuracy.
- **Built-ins unchanged.** The dome and snowflake models have none of the four optional fields, so their samples, renders, thresholds and detections are the same as before: golden log hashes and `regress` metrics are unchanged, with one entry added for the new preset.


## Known Limitations

Evidence:

- All results are tier A, B, or C simulation (`e4_tier_c_cycles` 15-frame E4 fixture and `l4_variant_tier_c` 25-frame L-bracket variant fixture, both rendered via Blender 5.2.2 LTS Cycles). Learned-model evidence covers L1 acquisition at tier B (`Flat` 36 held-out, `Lit` + `overlap` 48 held-out) and `L4` variant correspondence at tier C (`dev` `N=8` layer sweep + `heldout` `N=16` frozen gate: confirms `PE-Core` `L6` vs `L12` `2.89×` intermediate-layer gain and `DINOv3 L8` lower mean error `6.58 vs 10.53 mm` than `classical_similarity`, with an honest `p=0.4545` whole-frame quantization limit). There is no real-image (tier R), embedded-device (E3/E4), or live hardware (tier L) evidence.
- The simulated prior is truth-derived (`vg_eval::PerturbedMaskPriorProvider`): it now resides in `vg-eval` (`H5`) and derives `confidence` from realized perturbation RMS (`H21`), while measuring only the refinement stage rather than true object discovery.
- Reproducible multi-seed studies (`vg-cli study`, T9/C9) showed neither `GlareTiltController` (`5/30` wins, `p = 0.0003`, mean `-0.054 mm` under `lit`, `#69` closed as superseded) nor `CovarianceAware` control (`13/30` wins, `p = 0.5847`, mean `-0.001 mm` un-confounded, `#70` closed-negative) outperforming its baseline; `HeuristicConfidenceGate` lowered RMS by holding `70.4%` of steps (`progress 0.087` vs `0.287`); `AdaptiveIbvsController` passed `22/30` against `23/30` for fixed IBVS. All four were removed on 2026-12-08 (`SIM-0015`); no closed-loop controller in the repository uses the reported covariance to modulate speed, gain or gating. All remaining single-seed E1/E2/E5/E6 runs still reflect single seeds.
- Glare covariance bias (`T1` glare, `#77`) is now calibrated on the fixed-view `e4_specular_glare` (`NEES 0.804`, `Lat Cov95 94.7%`; on the removed active-view preset `0.881` / `86.8%`, earlier `1.797` / `67.1%`), `F9` (`PartPoseMeasurement::covariance_xy_yaw`, `focal_sigma_px`/`principal_sigma_px`) and `F10` (`clock_offset_s`/`clock_drift_ppm`) are modeled, and clean scenes remain conservative (`NEES 0.016–0.090`, `99.9–100%`). Large unmodeled calibration errors beyond the prior (`e0_calibration_mismatch` `3 mm / 1.5°` at default zero-mismatch prior: `NEES 197.1`, `0.0%`) and stereo baseline/vergence calibration uncertainty remain open under `T1` (`#77`).
- `e4_eye_in_hand_contour_follow` passes its re-baselined yaw gate by 0.46° (3.043° against 3.5°) and fails it under any added delay of 80 ms or more (delay sweep above). `e2_hybrid_textured_ablation` passes its 3.0° yaw gate by 0.045° (2.955°) and its re-baselined 2.5× improvement gate at 2.88×.
- In `Shading::Lit` / `Flat`, the planar tier B images render no robot or arm shadow (ADR 0012, decision 6). The G7 mesh renderer can draw the UR5e capsules and a held plate with their shadows (`MeshScene.robot`, ADR 0012 addendum), and the G8 runner turns it on for the static camera (ADR 0018: the arm at the true joints, the held plate); links do not shadow each other. Under `Shading::Photometric` (ADR 0014, `F16`), `vg-sim` renders physical UR5e arm capsules (`ArmCapsule`) for cast shadows and external camera occlusion, while Blender Cycles path-traced robot meshes remain open for Tier C (`R2` / `T6`).
- The lit model band-limits its textures to the pixel footprint. A real brushed part with streaks coarser than a pixel can break the LSD-like line detector: before the band limit, aliased brush marks made it merge a whole bar into one "line" (E1 cross-track 23.8 mm; ADR 0012, decision 4).
- The photometric mesh model renders the G7 housing in 25.7 ms on 12 cores (2.2× lit; criterion 2026-12-10, load 5.5–11.7), inside but close to a 33 ms live budget (`F39`); metal parts need an exposure that keeps them below full well, which no part of the pipeline sets (`SIM-0022`, `F39`); the panel is 16 point samples with widened highlights, not an area light (`F40`); the planar renderer's metals still reflect up to 1.16 of the incident light (`F38`); one PSF per frame, no interreflection, no colour (`F41`).
- The lit model costs about 3–4× the flat one per frame (external 640 × 480 ≈ 25–40 ms, eye-in-hand 320 × 240 ≈ 6–10 ms in the optimised test profile; ADR 0012).
- `compare_desktop_vs_device` does not compare angular twist, joint commands, yaw observations or timing.
- The replay manifest's `fidelity` field is declared by the dataset author and copied into the log unverified (though `StepRecord::{assumed_world_se3_tcp, assumed_world_se3_cam, has_ground_truth_poses}` now separates assumed vs optional truth poses cleanly, `H18`).

All 25 Milestone M1 defects and chores (`H1, H3, H5, H6, H8–H19, H21–H26, H28, C9, T9`) are resolved in [`docs/BACKLOG.md`](../BACKLOG.md). Open technical and research questions are in [`docs/OPEN-PROBLEMS.md`](../OPEN-PROBLEMS.md). This file keeps only the measured numbers and the limits of the evidence.

Fixed in the roadmap and docs clean-up:

- `e3_false_proposal_rejection` now fails its gate when `false_recovery_count > 0` (it passes: the count is 0).
- `e2_hybrid_textured_ablation` now advertises the open-loop controller it actually runs.
- Scenario IDs renamed to say what they do; the old IDs are still accepted on input: `e4_active_glare_avoidance` and `e5_active_glare_avoidance` → `e4_specular_glare` (since 2026-12-08; fixed view, nominal policy), `e6_teach_repeat_rigid` → `e6_prior_guided_acquisition_moved`, `e6_teach_repeat_variant` → `e6_prior_guided_acquisition_scaled`.

Modelling limits:

- `vg_core::bridge` supports `ProjectionParams::Pinhole`, `DistortionParams::None | BrownConrady5`, and `SensorParams::Identity` (Scheimpflug tilt is rejected explicitly).
- Tier L (live hardware: physical robot, GenICam camera, on-device NPU) is not implemented and stays out of CI by policy.
