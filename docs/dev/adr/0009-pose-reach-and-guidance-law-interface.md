# ADR 0009: Pose Reach Task and the Guidance-Law Interface

- **Status**: Accepted
- **Date**: 2026-12-05
- **Roadmap item**: G1 (pose reach with guidance-law comparison)

## Context

Before G1 the simplest guidance task — arrive at a pose relative to an object — existed only as `e0_pbvs_converge` and `e0_ibvs_converge`: one start pose, a four-point target whose projections are exact, and two controllers selected by a scenario-specific code path. There was no way to run several guidance laws on identical conditions, no measurement of the object from an image, and no statistics over start poses.

## Decision

### One task

A planar part of known shape (an 80 × 60 mm L-bracket) lies on the table at an unknown planar pose. The eye-in-hand camera starts somewhere imperfect with the part in view. The goal is a camera pose **relative to the part**: `part_se3_cam_goal` (default: 0.30 m above the part origin, optical axis normal to the table, image axes aligned with the part).

The controller knows `vg_control::PoseReachTask { part_se3_cam_goal, feature_points_m }` and the assumed calibration. It does not know where the part is.

What counts as task knowledge and what counts as truth:

- The part's **nominal outline and model points** (six outline corners) are task knowledge, in the same sense as the object points of the E0 target. They are passed to perception as `vg_perception::PartModel`.
- The part's **pose**, the true camera pose and the true calibration are truth. They are used by `vg-sim` to form observations and by `vg-eval` to score, and never reach `vg-perception` or `vg-control`.

Seeded conditions (`vg_eval::sample_draw`, one `ChaCha8Rng` fork per run): part pose uniform in ±30 mm, ±30°; start offset from the goal uniform in ±35 mm lateral, 0 to +60 mm stand-off, ±25° about the optical axis, ±6° tilt. A draw is rejected and redrawn when the part is not fully inside the image (12 px margin) or the pose has no inverse-kinematics solution; the number of rejected draws is recorded. The draw depends on the seed only, never on the law, so every law at a given seed starts from the same part pose and the same robot configuration.

### One observation type for all laws

Every law consumes `ObservationEnvelope<PointSetObservation>`: the model points, their measured pixels and their goal pixels, with capture and arrival time, frame id, the assumed camera pose at capture, quality and status. No new observation type was added to `vg-core`.

- **Tier A**: `vg_sim::observe_point_set_mode_a` projects the model points exactly and adds independent Gaussian pixel noise per point.
- **Tier B**: `vg_perception::measure_part_pose` measures the part in the rendered image (next section) and reports the model points as image features.

### Part-pose measurement (tier B)

`vg_perception::measure_part_pose(image, model, assumed, assumed_world_se3_cam, cfg)`:

1. Otsu threshold, largest outer boundary. A boundary touching the image border is reported as `PerceptionError::OutOfView`, not measured.
2. Subpixel refinement of the boundary with the two-pass `vision-metrology` edge tracker.
3. The boundary is lifted onto the assumed table plane through the assumed intrinsics and the assumed camera pose at capture (`Curve::to_plane`).
4. The metric contour is registered to the nominal outline by point-to-polyline ICP (`Curve::nearest` + `fit_rigid`) from 12 yaw hypotheses; the lowest residual wins and the runner-up residual is reported as an ambiguity measure. The result is the **rigid pose** `[x, y, yaw]` of the nominal-size part on the assumed plane.
5. A **similarity** (rigid + scale) overlay is refined from that pose. The model points carried by it back into the image are the reported image features; its scale is reported as a diagnostic and bounded (±6 %).

Why this approach: the part has no texture and no fiducials, so its silhouette is the only measurement; contour registration uses every boundary sample (about 180 at 1.5 mm spacing) instead of a handful of detected corners, which makes it insensitive to corner rounding and blur; and it is built entirely from existing `vision-metrology` operators. Shape matching (`ShapeMatcher`) was not used for the pose because its output is a pixel-resolution similarity that would need the same metric refinement afterwards.

Why two registrations: a rigid overlay answers "where does the nominal part lie on the assumed plane", which is what a pose-based law needs. It also forces the apparent size of the part to nominal and thereby discards the only image cue for stand-off. Features from the similarity overlay sit where the outline actually appears in the image, so an image-based law can servo the apparent size. This distinction decides the calibration-mismatch result (see `docs/dev/status.md`).

Measured accuracy (tier B, no calibration error, first image of 24 seeded draws over the part and start boxes, test `g1_tier_b_part_pose_measurement_is_within_tolerance_across_the_pose_box`): maximum error 0.009 mm in position, 0.040° in yaw and 0.12 px on the model-point features. Stated tolerance, asserted by the test: 0.15 mm, 0.15°, 0.3 px. These figures describe the rasteriser's clean, high-contrast part on a uniform background; they are not a claim about real images.

### One guidance-law abstraction

```rust
pub trait GuidanceLaw: Send {
    fn kind(&self) -> GuidanceLawKind;
    fn step(&mut self, t_sim, model, q, assumed, latest_obs) -> Result<RobotCommand>;
    fn judge(&mut self, t_sim, command, predicted) -> RobotCommand; // a command changed after `step`
}
pub fn build_guidance_law(kind, &PoseReachTask, &GuidanceConfig) -> Box<dyn GuidanceLaw>;
```

`GuidanceLawKind` (`look_then_move`, `pbvs`, `ibvs`, `hybrid_2_5d`) is a run parameter (`PoseReachSpec::law`). A new law is added by implementing `step`, passing its command through `SafetyMonitor::judge`, and adding a variant; the runner, metrics, Monte Carlo, CLI and API need no change.

| Law | Follows | What it uses | Declared assumptions |
|---|---|---|---|
| Look-then-move (`LookThenMoveController`) | "Static look-and-move" in Hutchinson, Hager & Corke, *A tutorial on visual servo control*, IEEE T-RA 12(5), 1996 | The first usable measurement fixes the goal camera pose in the assumed world; the move runs on joint feedback only. Later images are ignored. | Assumed hand-eye, kinematics and table plane are trusted for the whole move. |
| PBVS (`PbvsController`, unchanged) | Chaumette & Hutchinson, *Visual servo control. I. Basic approaches*, IEEE RAM 13(4), 2006 | Part pose re-estimated from every measurement (planar rigid fit of the back-projected features), associated with the assumed camera pose at exposure. | Features lie on the assumed table plane. |
| IBVS (`IbvsController`, unchanged) | Same reference, point interaction matrix | Pixel error of the model points. | **Depth is the constant goal stand-off `Z*`** for every point at every step (not estimated, not the current depth). |
| Hybrid 2.5D (`Hybrid25dController`) | Malis, Chaumette & Boudet, *2 1/2 D visual servoing*, IEEE T-RA 15(2), 1999 | Rotation and depth ratio from the homography between goal and current views; rotation servoed in Cartesian space, translation in extended image coordinates `(x, y, ln Z)`. | **The plane normal and distance in the goal camera frame are taken from the task** instead of being estimated from the homography decomposition. The control law is the 2.5D law; the decomposition is simplified. |

All four reuse `DlsVelocityResolver`, `camera_twist_to_tcp_base_twist` and `SafetyMonitor`. The Cartesian pose step shared by PBVS and look-then-move was extracted from `PbvsController::step` into `cartesian_pose_twist` and `estimate_world_se3_object` without changing any operation; all 25 existing scenarios produce logs identical to the previous commit.

### Estimator and delay compensation

`vg_control::TargetPoseFilter` is a static-target filter: it low-pass filters the planar part pose in the assumed world frame and, at every control tick, re-projects the model points into the **current** assumed camera. A law fed with its output sees features predicted to the present, at the control rate, through dropouts shorter than the safety staleness limit.

- **IBVS and hybrid 2.5D**: meaningful. They otherwise act on features as old as the pipeline latency and on independently noisy points.
- **PBVS**: runs, but adds only smoothing. PBVS already associates each measurement with the camera pose at exposure, which is the delay compensation for a static target.
- **Look-then-move**: not meaningful (one measurement by definition); `estimator_applied` is `false` whatever was requested.

The filter is not free of cost: its output is a pose-based reconstruction, so a law fed through it inherits the pose-based sensitivity to calibration error. This is measured, not hidden.

It has no motion model for the part. The existing Darboux-frame EKF (`EdgeStateEstimator`) estimates an edge state for contour following and does not apply to a point-set pose task.

### Metrics

Scored against truth by `vg-eval` only (`PoseReachMetrics`):

- **Final pose error**: distance (mm) and angle (deg) between the true camera pose and `true_world_se3_part · part_se3_cam_goal` at the last step.
- **Success**: final error within the declared tolerance (default 1.0 mm and 0.5°). As implemented, a latched safety stop does not by itself make a trial a failure in the Monte Carlo count; it is reported separately (`stopped_trials`, and as a failure reason in single runs). Making a stop disqualifying is an open G1 item.
- **Time to converge**: first time after which the true pose error stays inside the tolerance until the end of the run; `None` is reported as "did not converge".
- **Path length** and **peak speed** of the true camera origin; **start distance** for reference.
- **FOV exit**: any step with a model point outside the true image.
- **Lost frames**: frames that reached the controller without a usable measurement (part clipped, not found, or dropped in transport).
- **Saturation**: steps on which a joint velocity/acceleration/position limit clipped the command, and the fraction of the run.
- **Singularity guard**: steps on which the DLS resolver reported proximity to a singularity.
- **Detection error**: every delivered measurement converted to a part pose and compared with the true part pose at its capture time (display and accuracy reporting only).

Monte Carlo (`run_pose_reach_monte_carlo`): trial `k` uses seed `base_seed + k` for every law variant; success rate is reported with numerator and denominator; quantiles are nearest-rank p50/p95/max; every trial is kept as a record with its start offset and outcome. Trials run on scoped threads and are collected in a fixed order, so the report is identical across runs and thread counts.

## Consequences

- G1 scenarios are ordinary `ScenarioId`s with `ScenarioConfig::pose_reach = Some(PoseReachSpec)`; `run_scenario` dispatches to `run_pose_reach`. Existing scenarios are untouched.
- A law's failure under a condition is a result recorded by a gate (for example PBVS under a stand-off calibration error), not a reason to exclude the condition.
- The comparison is only as general as its conditions: one part shape, a planar target, a static part, a kinematic robot, tier A and tier B observations.

## Not decided here

- Estimating the plane normal from the homography (full Malis decomposition), online depth estimation for IBVS, and partitioned or path-planned image-based laws.
- A part that moves during the reach.
- Parts without a known outline (roadmap L2).
