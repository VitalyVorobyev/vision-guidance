# Existing ecosystem and integration notes

Which upstream repositories this workspace builds on and what each is for. The audited, per-revision detail (what works, what is missing, how it is bridged) is in [`docs/dev/upstream-gaps.md`](dev/upstream-gaps.md); this file is the overview.

The repository table and the "inspect first" notes below are based on upstream documentation and selected source files. Consumed today: `etendue`, `vision-metrology`, `calib-light` (only its `calib-light-physics` crate), `calibration-rs` (through `etendue`) and `lab-ui`. `calib-targets-rs` and `ringgrid` are possible future sources and are not dependencies.

| Repository | Reuse / role |
|---|---|
| [etendue](https://github.com/VitalyVorobyev/etendue) | Simulation scene and frames, robot models, FK/IK, Jacobian, jerk-limited trajectories, camera projection, rendering, laser ground truth. |
| [vision-metrology](https://github.com/VitalyVorobyev/vision-metrology) | Subpixel edges, calipers, robust fitting, contours, LSD, shape matching, segmentation, registration, prior-guided bead measurement, metric projection, laser extraction. |
| [calibration-rs](https://github.com/VitalyVorobyev/calibration-rs) | Camera model, calibration, hand-eye, laser planes, parameter covariance, calibration exports and reference pose geometry where applicable. |
| [calib-light](https://github.com/VitalyVorobyev/calib-light) | Radiometry, BRDF, polarization, defocus and sensor noise behind `Shading::Photometric`. To be replaced by etendue's leaf crates, see below. |
| [calib-targets-rs](https://github.com/VitalyVorobyev/calib-targets-rs) | Labelled calibration-target detections for reference experiments, verification and known-feature baselines. |
| [ringgrid](https://github.com/VitalyVorobyev/ringgrid) | Subpixel ring detection, stable IDs and photometric refinement for metrology references. |
| [lab-ui](https://github.com/VitalyVorobyev/lab-ui) | React workbench, stage2d, charts, overlays and three.js robot-cell components. |

**Downstream.** [visual-anomaly-lab](https://github.com/VitalyVorobyev/visual-anomaly-lab) reads this repository's `vg-survey-scenes/1` documents and writes `vg-scene-proposals/1`. Changing either schema breaks it; there is no shared schema test yet (`F49`).

## Layering rules (etendue ADR 0013, 2026-12-20)

etendue's [ADR 0013](https://github.com/VitalyVorobyev/etendue/blob/main/docs/adrs/0013-ecosystem-layering.md) sets one home per formula across the ecosystem. For this repository it asks: take lens and light-transport formulas from `etendue-optics` and `etendue-radiometry`; keep `etendue-kinematics` and `etendue-scene`; use `etendue-core` only where a calibration-rs camera is needed; drop `calib-light-physics` once calib-light's copies are gone; pin release tags instead of revisions. Status: not done, tracked as `C28` and `C29`.

## etendue: inspect first

- [`etendue-kinematics`](https://github.com/VitalyVorobyev/etendue/blob/main/crates/etendue-kinematics/src/lib.rs) exposes `RobotModel`, FK/IK, TCP Jacobian, manipulability, trajectory compilation and baking. Existing robot assets include UR5e, ABB and igus ReBeL; FAIRINO FR5 is local-only with an unverified flange convention (see [robot documentation](https://github.com/VitalyVorobyev/etendue/blob/main/book/src/robots.md)). Use a supported model initially.
- [`etendue-scene`](https://github.com/VitalyVorobyev/etendue/blob/main/crates/etendue-scene/src/entity.rs) has camera/rig/laser/part entities and parent frame relationships. Reuse these, including camera attachment to `tool0` and external cameras in the world frame.
- [`etendue-synth`](https://github.com/VitalyVorobyev/etendue/blob/main/crates/etendue-synth/src/lib.rs) provides projections, synthetic observations with seeded errors, image remapping, laser synthesis and ground truth. Investigate arbitrary object-edge truth and image providers beyond calibration captures.
- [Rendering documentation](https://github.com/VitalyVorobyev/etendue/blob/main/book/src/rendering.md): Blender Cycles, depth/object-index passes, distortion/tilt remapping, sensor noise. Current documented rendering lacks defocus and vignetting. Avoid duplicating CalibLight's models; verify applicability to non-planar and dynamic scenes.
- Incremental execution, observations at arbitrary simulated time, independently moving objects and a fast image provider are not provided by `etendue`; `vg-sim` adds them on top of `RobotModel` and `FrameGraph` (see `docs/dev/upstream-gaps.md`, section 1). The Blender pipeline described upstream is **not used** here: this repository has its own script (`scripts/render_tier_c_blender.py`), which produced the committed tier C datasets. Merging the two is `F49`.

## vision-metrology: algorithmic gaps

The list of candidate additions that used to be here predated the upstream merges of December 3 and duplicated the audited list. It now lives in one place: [`docs/dev/upstream-gaps.md`](dev/upstream-gaps.md) (section 2, "Candidate-work list"), with each item checked against the pinned revision. In short: boundary extraction, prior-guided edge tracking, metric curve geometry and laser-stripe-to-profile are present upstream and used here; a sparse point tracker and 3D tangent/normal estimation are absent upstream.

Upstream references: [module documentation](https://github.com/VitalyVorobyev/vision-metrology/blob/main/crates/vision-metrology/README.md), [roadmap](https://github.com/VitalyVorobyev/vision-metrology/blob/main/docs/dev/roadmap.md) and [scope ADR](https://github.com/VitalyVorobyev/vision-metrology/blob/main/docs/dev/adr/0016-scope-what-we-do-not-build.md).

## Compatibility checks

Verify nalgebra versions, metre/mm units, image-centre conventions, transform direction and calibration model support (including tilted sensors) across the actual versions. Etendue's documented geometry uses metres, while vision-metrology's metric module uses millimetres. Use explicit conversion tests. Check whether a shared projection model can be used rather than silently discarding distortion or tilt. Pin reproducible versions or commits for experiments, and verify upstream licenses including pretrained weights and robot assets. Do not require all repositories as direct runtime dependencies: integrate each only where it provides immediate value.

## Upstream audit

The audited state of `etendue`, `vision-metrology`, `calibration-rs` and `lab-ui` (pinned revisions, what is present and missing upstream) is kept in one place: [`docs/dev/upstream-gaps.md`](dev/upstream-gaps.md). Upstream work items are tracked in [`docs/BACKLOG.md`](BACKLOG.md).
