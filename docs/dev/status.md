# Implementation status

The current state on one page. Measured tables are in [`results/`](results/); the history of changes is in [`CHANGELOG.md`](../../CHANGELOG.md).

## Evidence level

Closed-loop numbers come from **simulation** only: tier A (analytical), tier B (synthetic image) or tier C (offline Blender Cycles renders). Tiers are defined in [ADR 0008](adr/0008-fidelity-vocabulary.md). The committed tier C datasets are `e4_tier_c_cycles` (15 frames), `l3_occlusion_seq` (24), `l4_variant_tier_c` (25) and `q9_stereo_tier_c`.

- **Real images (tier R): one open-loop evaluation.** On 94 photographs of chessboards from two robot arms the edge tracker measures 0.16 and 0.27 px (median image), against 1.9 and 1.5 px for the robot chain alone. The stereo and uncertainty gates of that study failed ([real-robot.md](results/real-robot.md)). No real workpiece has been measured and no real robot has been controlled.
- **No embedded device has run this code.** `vg-cli diff-embedded` is self-tested on a perturbed desktop log.
- **No tier C run is closed-loop.** Robot motion is kinematic: limits and optional first-order lag, no dynamics or contact.
- **Learned models run in the Python sidecar, on rendered images, and no model runs inside a control loop.** SAM 3, SAM 2.1 Hiera tiny, DINOv3 ViT-S/16 and PE-Core ran offline on rendered PNG files (tier B: the L0 / L1 study and the G7 identity study; tier C: the L4 variant-transfer study) and wrote frozen files that Rust replays ([ADR 0010](adr/0010-offline-learned-prior-protocol.md)). Those rows name the model, its weights revision and licence. A model output reaches a closed-loop run in exactly three ways, each as one acquisition proposal that a classical stage verifies and refines, never as a pose and never once per control step: (1) the preset `g7_clutter_learned` replays frozen SAM 2.1 + DINOv3 proposals at the G7 survey step (a replay of frozen files, not a live model; it is in the `regress` set); (2) the Studio *Vision Lab* replays a frozen L1 proposal as the prior of an E6-style contour run; (3) the same Vision Lab can, with `vg-ml-server` running and `torch` installed, request a proposal live on the scene's first still image and start that run from it (`F23`; opt-in, not run in CI, the run has no acceptance gate and no number in this file comes from it). Tier B and tier C images are far from the images those models were trained on.
- Everywhere else, rows marked *simulated prior* use a coarse boundary that `vg-eval` projects from ground truth and perturbs (3.6 px bias, 3.0 px jitter, 2.2 px wobble; `provider = "truth_perturbed_sim"`). Rows marked *frozen simulated prior* replay that same boundary from `assets/priors/*.json`. They measure the classical refinement stage, not a model.

**Sensor model.** Tier B images are rendered by the lit cell model of [ADR 0012](adr/0012-lit-cell-sensor-model.md) (overhead panel light, finite textured table, 3 mm brushed part with side walls, soft shadow and specular highlight). Every tier B number below was re-measured under it on 2026-12-06 (release builds, seeds as listed); before that change the images used the flat two-level model, and numbers that could not be re-run are labelled "measured under the flat model (before ADR 0012)". The L1 study is pinned to the flat model and was not re-measured. Tier A numbers do not depend on the renderer and were re-run unchanged (E0, G1 reference).

Wall-clock figures: tier B wall times are release-build figures from this re-measurement where a column says "release"; the E0 wall times are from the original debug test builds.

## What works, by family

| Family | State | Results |
|---|---|---|
| Set-point and planar contour (E0–E4, E6) | Closed loop at tiers A and B; delay-compensating estimator; recovery after occlusion | [contour.md](results/contour.md) |
| Laser seam (E5, G3) | V, lap and fillet joints at tier B | [laser-seam.md](results/laser-seam.md) |
| Pose reach (G1) | Four guidance laws, Monte Carlo, mono and stereo | [pose-reach.md](results/pose-reach.md) |
| Moving 3D workpiece (G7) | Detect, track, follow, re-acquire, cluttered scenes at tier B | [object-following.md](results/object-following.md) |
| Static camera (G8) | Guides a held tool to a part the arm hides, tier B | [static-camera.md](results/static-camera.md) |
| Learned proposals (L0–L4) | Run offline; replayed from frozen files | [learned.md](results/learned.md) |
| Real robot images | Edge tracker, robot chain, stereo and uncertainty on DS8 and `kuka_1`, tier R, open loop | [real-robot.md](results/real-robot.md) |
| Rendering and replay | Photometric tier B, tier C fixtures, PNG replay | [rendering-and-replay.md](results/rendering-and-replay.md) |
| Crates, Studio, book, regression set, timing | 54 `regress` cases over 52 presets | [tooling.md](results/tooling.md) |

## Read these results with care (review of 2026-12-22)

A critical review found the following. Each is queued in [`BACKLOG.md`](../BACKLOG.md); the tables in `results/` predate the fixes.

- **The edge tracker does not notice when its window passes a corner (`F50`).** Found on real images: 284 sides reported valid were more than 2 px off.
- **The G7 presets use ideal timing and calibration.** With latency, servo lag and the errors of two real arms, following still holds (0.38 to 0.42 mm). The part's position in the robot's frame does not: it is off by 1.2 mm (KUKA) and 3.7 mm (DS8) ([object-following.md](results/object-following.md)). Exposure blur is not modelled.
- **Older multi-seed tables are one scene with many noise draws.** On new scenes per seed the delay filter (sinusoid) and cross-polarisation hold. The delay filter at constant speed and BoundMPC miss their gates. Wrist stereo under glare holds after a defect was fixed (`H50`) ([contour.md](results/contour.md)).
- **The follower often loses parts that move at constant speed (`F52`).** 11 of 30 new scenes end in a stop, even with the delay filter. Most of them have corners; the cause is not confirmed.
- **Open controller defects (`H43`–`H49`, `F44`–`F46`)** are listed in the backlog with the presets they affect.
- **The mono arm of stereo pose reach is a weak baseline (`F48`).** The part is raised 60 mm and tilted, which the mono estimator assumes away.

## Known Limitations

Evidence:

- All closed-loop results are tier A, B, or C simulation (`e4_tier_c_cycles` 15-frame E4 fixture and `l4_variant_tier_c` 25-frame L-bracket variant fixture, both rendered via Blender 5.2.2 LTS Cycles). Learned-model evidence covers L1 acquisition at tier B (`Flat` 36 held-out, `Lit` + `overlap` 48 held-out) and `L4` variant correspondence at tier C (`dev` `N=8` layer sweep + `heldout` `N=16` frozen gate: confirms `PE-Core` `L6` vs `L12` `2.89×` intermediate-layer gain and `DINOv3 L8` lower mean error `6.58 vs 10.53 mm` than `classical_similarity`, with an honest `p=0.4545` whole-frame quantization limit). There is no real-image (tier R), embedded-device (E3/E4), or live hardware (tier L) evidence.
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
