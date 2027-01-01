# ADR 0013: Calibrated stereo vision across guidance tasks

- **Status**: Accepted
- **Date**: 2026-12-06
- **Extends**: [ADR 0002](0002-closed-loop-simulation-and-truth-isolation.md), [ADR 0004](0004-fast-image-synthesis-and-metrology-pipeline.md), [ADR 0009](0009-pose-reach-and-guidance-law-interface.md)

## Context

Monocular planar perception in `vision-guidance` (`part_pose::measure_part_pose`, `eye_in_hand::track_local_edge`) lifts pixel contours onto an assumed worktable plane (`world_se3_table`, `z = 0`). When a workpiece is elevated on a fixture, rests on a tilted surface, or suffers a hand-eye stand-off error, monocular lifting turns depth errors directly into scale and lateral pose errors, while IBVS/Hybrid 2.5D laws fall back on constant goal depth `Z*` and assumed task normals. Furthermore, single-eye specular glare saturation forces viewpoint re-planning rather than exploiting multi-view redundancy.

Rather than creating an isolated stereo experiment family, calibrated stereo is a first-class sensor and pose-measurement axis across the existing guidance tasks:

- **G1 (pose reach)**: full 6-DOF part pose, per-feature 3D depths `Z_i`, and measured surface normal `n_cam` for PBVS, IBVS, and Hybrid 2.5D without `z_table = 0` assumptions.
- **G2 (contour acquisition and following)**: metric 3D contour acquisition at arbitrary part elevation/tilt and glare-aware asymmetric binocular/monocular edge tracking on the wrist rig.
- **G3 (3D seam localization and following)**: ceiling stereo 3D localization for overhead-guided approach and passive wrist stereo 3D seam comparison alongside laser-plane triangulation.

## Decision

1. **Four sensor configurations (`StereoRigMode`)**:
   - `mono`: single eye-in-hand (`cam_eih`) + single overhead (`cam_ext`), existing baseline.
   - `wrist_stereo`: calibrated two-camera rig on `ur5e/tool0` (`rig_eih`: `rig_eih_cam0` left, `rig_eih_cam1` right), `80 mm` baseline verged to `0.35 m` (`320×240`, `fx = 520`).
   - `ceiling_stereo`: calibrated two-camera rig mounted in `world` (`rig_ext`: `rig_ext_cam0` left, `rig_ext_cam1` right), `240 mm` baseline verged to `0.72 m` (`640×480`, `fx = 950`).
   - `dual_stereo`: both wrist and ceiling calibrated stereo rigs active simultaneously.

2. **Upstream rig layout reuse (`etendue_scene`)**:
   - Both rigs are constructed via `etendue_scene::RigLayout` with `count: 2`, `phase_rad: π` (`cam0` at `-B/2`, `cam1` at `+B/2` along the rig `X` axis), `image_x: ImageX::Common` (classical stereo row alignment), and default vergence `tilt = atan(radius_m / working_distance_m)`.
   - `RigSpec` and the four expanded `CameraSpec`s sit in `Workcell::scene()` alongside legacy `cam_eih` and `cam_ext`, resolved by `etendue_scene::FrameGraph`. Existing monocular runs remain unchanged.

3. **Explicit frame, calibration, and uncertainty contracts (`vg-core`, `vg-sim`)**:
   - Each `StereoRigCalibration` stores `left`, `right`, relative extrinsics `left_se3_right` in SI metres (`f64`), and prior 1-sigma bounds (`baseline_sigma_mm`, `vergence_sigma_deg`).
   - `StereoCalibrationMismatch` perturbs `left_se3_right` (baseline mm and vergence/pitch/roll degrees) strictly on `TrueCalibration` inside `vg-sim`; `AssumedCalibration` is never mutated. When a hand-eye mount mismatch (`CalibrationMismatch`) is applied to `tool0`, `wrist_stereo` translates/rotates rigidly with the wrist mount while preserving internal `left_se3_right`.
   - `vg_sim::raster` extends `LitPose` so elevated/tilted `world_se3_object` poses generate genuine 3D stereo parallax and view-dependent specular reflection while keeping coplanar table poses bit-identical to the flat/lit baselines. `vg_sim::surface::render_surface_stereo_view` provides textured passive stereo rendering of 3D seam panels.

4. **Calibrated stereo metrology and observable faults (`vg-perception::stereo`)**:
   - `CalibratedStereoPair` unprojects distorted Brown-Conrady pixels via `CalibrationBridge::to_calib_camera`, computes optimal two-ray closest-approach midpoint triangulation, rejects grazing/behind-camera rays, evaluates joint distorted reprojection epipolar error (`epipolar_err_px`), and propagates `3×3` measurement (`cov_meas_m2`) and total (`cov_total_m2`) covariance.
   - `measure_stereo_part_pose` matches left/right subpixel boundaries along curved epipolar polylines with polarity filtering, fits the 3D object plane via deterministic `ChaCha8Rng` RANSAC + weighted SVD, lifts the refined contour onto that measured 3D plane, and reuses `part_pose::register_contour` to recover full 6-DOF pose plus `feature_depths_m` and `surface_normal_cam`.
   - `StereoPitchMonitor` stops the contour follower when the two eyes' edges differ as after a pitch error between the cameras (amendment of 2026-12-23).
   - `StereoEdgeTracker` fuses binocular subpixel edge tracks and falls back explicitly (`StereoEyeMode::LeftOnly` or `RightOnly`) on the last verified 3D plane with inflated systematic covariance while directional glare blinds only one eye, for a limited way along the edge.

## Consequences

- `CalibrationSet`, `PointSetObservation`, and `LocalEdgeObservation` gain backward-compatible optional fields (`#[serde(default)]`); all serialized logs from monocular runs remain valid.
- Stereo pose estimation (~0.34–0.44 mm/pt single-ray depth sigma at nominal geometry, ~0.07–0.09 mm plane fit over contour inliers) runs purely in Rust using `etendue` + `vision-metrology`, with no new upstream forks or external dependencies.
- Multi-task guidance integration (`F21`) and Studio visualization (`F22`) build directly on these contracts in subsequent PRs.

## Amendment (2026-12-22)

- `StereoEdgeTracker` fuses the two eyes only when their edges agree within the eyes' covariances and the rig's declared uncertainty. Otherwise the observation is `Ambiguous`, which holds and then stops the robot; the reason names calibration as a possible cause.
- Where the baseline runs across the edge, a wrong plane height has the same effect as two different edges, and one image pair cannot tell them apart. Until the eyes have agreed once, a disagreement without glare is taken as a wrong height, and the next pair is judged on a trial plane at the triangulated height. The trial plane becomes the tracking plane only when the eyes agree there. After the first agreement a disagreement leaves the height alone.
- One eye cannot judge a trial plane. It measures on the tracking plane, which is the last one on which the eyes agreed, or the initial one.
- **Open:** at the first lock, two eyes on two different parallel edges can agree at a false height. One image pair cannot exclude this without a declared tolerance of the part height, which the configuration does not have.

## Amendment (2026-12-23): what the pair can check about itself

A contour gives each eye one offset across the edge per point. A search along the epipolar curve always finds the other eye's edge, so its residual is zero by construction and says nothing about the rig. What remains is the shape of the difference between the two edges, and it separates only one of the six rig parameters from the height of the part:

| Error of the wrist pair | Smallest one the images show | Error of 1 mm at the tool |
|---|---:|---:|
| Pitch | 0.04 to 0.07° | 0.07 to 0.08° |
| Roll | 0.5° at best | 0.25° |
| Vergence | about 5° | 0.04° |
| Baseline | about 17 mm | 0.25 mm |

A vergence or baseline error looks like another height of the part. A run with 1° of vergence error ends successfully with a height error of 26.8 mm.

- **Pitch check.** The left edge is carried over the work plane into the right image; the offsets to the right edge are fitted with a height and a pitch. The residual is the rms offset that only the pitch explains. Three image pairs in a row above the limit stop the robot (`stereo_pitch_fault`).
- **Limit.** 2.3 times the sigma of an edge point in one image, 0.345 px at 0.15 px. The errors along one window are correlated, so `n` points are worth `n² / Σᵢⱼ ρ^|i−j|` independent ones. With ρ = 0.72 between neighbours, an estimate from rendered edges (on real edges it is not measured), that is 4.3 for the 23 points of a kidney window and 5.8 for 32 points. The residual's sigma is then √2 · 0.15 / √4.3 = 0.10 px or 0.088 px, and a correct rig exceeds the limit (3.4 or 3.9 sigma) at about 7 or 1 of 10,000 independent places. Consecutive images show nearly the same place (correlation 0.72 to 0.87 over 12 mm), so three in a row do not make a false alarm rarer; they only bridge a single bad image. Renders give 0.03 to 0.07 px instead of 0.15 px, but real images gave 0.16 and 0.27 px ([real-robot.md](../results/real-robot.md)). With 0.27 px and a limit for 0.15 px, 3 to 6 % of the independent places of a correct rig exceed it, more if real edge errors are correlated over a longer way. The sigma must therefore be that of the real edge: it is `uncertainty.pixel_noise_floor_px` of the cell file, 0.15 px in the built-in cell. Set it to the rms error of an edge point in your images, and the limit follows.
- **Three answers.** `in_order`, `fault`, `not_checked`. A pitch error is visible only on a curved edge or on a straight one along the baseline. On any straight edge from 0.5° off the baseline up to 90° it looks like another height, or slides along the edge, and is invisible. An image pair counts as checked only if a pitch error of 0.08° (1 mm at the tool) would exceed the limit, the edge is free of glare in both eyes, and no other difference between the edges remains. Under glare the eyes can follow different bright lines: on `e4_specular_glare` a correct rig reads up to 0.65 px with 5 to 20 % of the edge points in glare. A run is `in_order` only if no image pair was above the limit and no time without a judgement is longer than 0.5 s, the time after which a missing observation also stops the robot. A run that ends with pairs above the limit but without three in a row is `not_checked`, and the report gives their number. A log without the check's fields shows no pitch line at all.
- **One eye without glare.** The height is not measured, so there is no usable observation and the robot stops after 0.5 s. This is no calibration fault, even when a large rig error is the cause: without glare, runs with 2.5° and 15° of pitch and with 5° of vergence stop this way. Under glare such an error may go on for the way that one eye is allowed.
- **One eye under glare.** It goes on at the last measured height, for at most 57 mm along the edge: a surface that leaves this height at 1° is then 1 mm off. This holds for a settled height. Each image pair that measures the height takes over half of the change, so on a 1° slope with one such pair every 50 mm the error reaches 1.7 mm by calculation. Only an image pair that measures the height starts the 57 mm again; eyes that agree without a height do not. After more than 57 mm of such agreement one eye under glare is refused at once. Glare here is any area of 248 grey levels or more, so white paper over one eye also gets the 57 mm instead of the stop after 0.5 s.
- **Not covered.** Vergence, baseline and roll need a regular check on a target of known size. The part pose of the wrist and ceiling pairs has no pitch check; its runs report `not_checked`.
