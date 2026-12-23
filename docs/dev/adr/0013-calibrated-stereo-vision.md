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
   - `StereoCalibrationMismatch` perturbs `left_se3_right` (baseline mm and vergence/pitch/roll degrees) strictly on `TrueCalibration` inside `vg-sim`; `AssumedCalibration` is never mutated. When a hand-eye mount mismatch (`CalibrationMismatch`) is applied to `tool0`, `stereo_eih` translates/rotates rigidly with the wrist mount while preserving internal `left_se3_right`.
   - `vg_sim::raster` extends `LitPose` so elevated/tilted `world_se3_object` poses generate genuine 3D stereo parallax and view-dependent specular reflection while keeping coplanar table poses bit-identical to the flat/lit baselines. `vg_sim::surface::render_surface_stereo_view` provides textured passive stereo rendering of 3D seam panels.

4. **Calibrated stereo metrology and observable faults (`vg-perception::stereo`)**:
   - `CalibratedStereoPair` unprojects distorted Brown-Conrady pixels via `CalibrationBridge::to_calib_camera`, computes optimal two-ray closest-approach midpoint triangulation, rejects grazing/behind-camera rays, evaluates joint distorted reprojection epipolar error (`epipolar_err_px`), and propagates `3×3` measurement (`cov_meas_m2`) and total (`cov_total_m2`) covariance.
   - `measure_stereo_part_pose` matches left/right subpixel boundaries along curved epipolar polylines with polarity filtering, fits the 3D object plane via deterministic `ChaCha8Rng` RANSAC + weighted SVD, lifts the refined contour onto that measured 3D plane, and reuses `part_pose::register_contour` to recover full 6-DOF pose plus `feature_depths_m` and `surface_normal_cam`.
   - `StereoCalibrationWatchdog` monitors rolling median `epipolar_err_px` and raises an explicit fault if it stays above its limit. This does not detect a rig error, neither in `StereoEdgeTracker` nor in `measure_stereo_part_pose`: the match is the point where the epipolar curve crosses the right contour, so its residual is zero by construction. The edge tracker feeds a fixed value above the limit when only one eye loses the edge without glare ([#243](https://github.com/VitalyVorobyev/vision-guidance/issues/243)).
   - `StereoEdgeTracker` fuses binocular subpixel edge tracks and falls back explicitly (`StereoEyeMode::LeftOnly` or `RightOnly`) on the last verified 3D plane with inflated systematic covariance whenever directional glare saturates only one eye.

## Consequences

- `CalibrationSet`, `PointSetObservation`, and `LocalEdgeObservation` gain backward-compatible optional fields (`#[serde(default)]`); all serialized logs from monocular runs remain valid.
- Stereo pose estimation (~0.34–0.44 mm/pt single-ray depth sigma at nominal geometry, ~0.07–0.09 mm plane fit over contour inliers) runs purely in Rust using `etendue` + `vision-metrology`, with no new upstream forks or external dependencies.
- Multi-task guidance integration (`F21`) and Studio visualization (`F22`) build directly on these contracts in subsequent PRs.

## Amendment (2026-12-22)

- `StereoEdgeTracker` fuses the two eyes only when their edges agree within the eyes' covariances and the rig's declared uncertainty. Otherwise the observation is `Ambiguous`, which holds and then stops the robot; the reason names calibration as a possible cause.
- Where the baseline runs across the edge, a wrong plane height has the same effect as two different edges, and one image pair cannot tell them apart. Until the eyes have agreed once, a disagreement without glare is taken as a wrong height, and the next pair is judged on a trial plane at the triangulated height. The trial plane becomes the tracking plane only when the eyes agree there. After the first agreement a disagreement leaves the height alone.
- One eye cannot judge a trial plane. It measures on the tracking plane, which is the last one on which the eyes agreed, or the initial one.
- **Open:** at the first lock, two eyes on two different parallel edges can agree at a false height. One image pair cannot exclude this without a declared tolerance of the part height, which the configuration does not have.
