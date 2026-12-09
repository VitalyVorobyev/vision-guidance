# ADR 0018: Static-Camera Guidance and Predicted Robot Occlusion (`G8`)

- **Date:** 2026-12-09
- **Status:** Accepted (pre-registration: the gates in §8 were fixed and committed before the
  N = 50 study ran)
- **Related Items:** ADR 0002 (truth isolation), ADR 0012 (lit cell, mesh renderer robot
  occluders), ADR 0015 (simulation loop core), ADR 0016 (G7 object model, tracking and
  following), ADR 0017 (scene understanding), `F16` (robot occluders in the renderer)

## Context

G7 (ADR 0016) follows a CAD-known 3D part with a **wrist** camera: the camera rides on the
robot, so the robot never hides the part and a calibration error of the hand-eye transform is
partly corrected by re-observing the part from the goal. Many cells have the other
arrangement: a **static** (ceiling or oblique, eye-to-hand) camera measures the part once and
the robot moves a tool or a held object to a pose relative to it. Two things change:

1. The camera-to-world transform is a fixed calibration. Its error is not observable in the
   camera's own image and goes straight into the tool pose.
2. The robot, and anything it holds, comes between the camera and the part. When a held
   plate arrives above the part it hides it completely. The tracker must not match edges
   that the robot hides, must say when it cannot see the part, and guidance must finish on
   what was measured while the part was visible.

The mesh renderer already draws the UR5e and a held plate (`vg_sim::robot_occluders`,
`F16`). G8 uses that to make the occlusion real in the image and asks whether perception can
*predict* it without truth.

## Decision

### 1. One loop, one runner

G8 is an `ObjectFollowSpec` with `static_camera: Some(StaticCameraSpec)` (serde-skipped when
absent: every G7 config, log hash and regression entry is unchanged). The shared object-follow
mode (`vg_eval::object_follow`, on the ADR 0015 loop core) branches only where the camera
differs: render, perceive, capture, score. No parallel runner.

### 2. Frames and the static camera

- The camera is placed by azimuth, elevation and range about an aim point on the table
  (`look_at`), in the **assumed** table frame. `Workcell::new_with_external` installs it as
  the cell's external camera before the true and assumed calibration sets and the frame graph
  are built.
- An eye-to-hand error is `CalibrationMismatch.ext_d_mm` / `ext_drot_deg`: the true camera
  is `assumed · Δ`, `Δ` in the camera frame. Perception and control only see the assumed
  pose; the renderer only uses the true one.
- Chosen camera: 1920 × 1200 (a 2.3 MP global-shutter sensor class, 5.86 µm pixels, 16 mm
  lens: f = 2730 px), 0.85 m from the aim point, 70° above the table, looking from the far
  side of the table toward the robot base so the arm enters from behind the part. 3.21 px/mm
  at the part, within 2 % of the G7 wrist camera's 3.25 px/mm at its 0.32 m stand-off; the
  field of view at the part is about 0.60 × 0.37 m.

### 3. Perception from the static camera

- Detection and tracking use the `_in` entry points with the **assumed** external
  calibration and assumed camera pose; the support plane is the fixture plate's top on the
  table; the search window is centred on the camera's aim point (task knowledge of where the
  working area is), ±70 mm, never on the simulator's placement.
- **Scale awareness.** `ObjectTrackerConfig::for_image_scale(px_per_mm)` scales the pixel
  search radii and the metric detection step with the image scale relative to the G7
  reference (`REFERENCE_PX_PER_MM = 1040 / 320`). It is the identity at the reference; G7
  configs do not call it.
- **Hidden-line removal in detection** (`detect_hidden_lines`, default off, on for G8): the
  detector's edge samples are depth-tested against a coarse raster of the model at the
  search centre, so edges the part hides from itself at an oblique view are neither scored
  as misses nor matched to the wrong image edge.
- **Covariance about the object origin.** The tracker solves for a perturbation about the
  camera origin; its position block therefore carries `δθ × t`. At a 0.85 m camera this lever
  arm dominates. G8 converts to the observation contract (object-origin position,
  `covariance_about_object_origin`) before the filter sees it. G7 keeps the tracker output as
  it was so its logged results do not move; this inconsistency is recorded as a G7 limit.

### 4. Predicted occlusion (no truth)

Perception predicts the robot from the **measured** joint angles (encoder `q`, not true
joints), the **nominal** UR5e model and the **assumed** camera pose:
`predicted_occluders(cell, q_measured, plate, assumed_world_se3_camera)` returns capsules for
the links and an oriented box for the held plate (`vg_core::Occluders`, camera frame). The
tracker drops every model edge sample whose line of sight passes through an occluder
dilated by `margin_mm` (5 mm) plus `margin_px` (24 px) of angular margin. Dropped samples
are counted (`n_masked`) and never count as matches or misses; the inlier ratio is over the
unmasked samples; the covariance grows naturally because the normal equations have fewer
rows.

When less than `min_visible_fraction` (0.4) of the samples survive, or fewer than the
tracker's minimum, the result is `Lost` with `occluded = true` and the run logs "occluded by
robot". A blind capture after lock does **not** unlock the tracker or trigger re-detection:
the SE(3) filter coasts (`max_coast_s` and `max_dropout_s` of 60 s for a static part) and
the controller finishes on the held estimate. Feedforward is off and the filter's process
noise is near zero (static part).

The renderer draws the robot at the **true** joints. The difference between the predicted
and the rendered robot (encoder noise, any kinematic error) is what the margins absorb.

### 5. Guidance

Camera pose of the part → world through the assumed extrinsics → SE(3) filter → goal
`T̂_world_object · object_se3_tool` → PBVS on `tool0_se3_controlled` (the tool or plate face).
The measure preset fuses frames but commands zero velocity ("measuring (robot parked)").

### 6. Reported uncertainty

A static part seen by a static camera is measured over and over from the same viewpoint: the
filter averages noise but not the calibration error. The reported covariance of the measured
object pose is the filter's pose covariance **plus** the declared calibration uncertainty
propagated through the lever arm from the camera to the part
(`StaticCameraSpec::systematic_covariance`, `ext_sigma_mm` = 0.3 mm and `ext_sigma_deg` =
0.02° per camera axis; `Σ_pp = σ_t² I + σ_r² [r]×[r]×ᵀ`). It is added for reporting, never
fused. A unit test checks it against a Monte Carlo through the workcell's true-vs-assumed
chain.

### 7. Truth

Truth is used to render (true camera, true part, true joints) and to score (object frame
error at the last visible frame, final tool error against the true goal, NEES, cold-start
correctness, `in_view`). Nothing true reaches perception or control: the occluder
prediction uses encoder angles and assumed calibration; the detection hint uses the aim
point.

### 8. Pre-registered gates (tier B, N = 50)

Study: `vg-cli g8-study g8_static_guide_occluded --trials 50 --base-seed 8800` — 50 full
closed-loop runs; each places the housing uniformly within ±50 mm of the aim point at any
yaw and draws the static camera's true pose from the declared σ (`ext_sigma_mm`,
`ext_sigma_deg`). Scored at the **last visible frame** (the last fused measurement before the
plate hides the part) and at the end of the run.

| Gate | Threshold | Why this threshold |
|---|---|---|
| Object position error, RMS over trials | ≤ 1.0 mm | brief; includes the drawn calibration error (expected ≈ 0.7 mm) |
| Object rotation error, RMS | ≤ 0.5° | brief; tilt and yaw reported separately (the housing is near-symmetric in yaw) |
| Confidently wrong cold starts | 0 / 50 | brief. *Wrong* = not ambiguous and > 5 mm or > 2° from the truth modulo symmetry; G7's 1.5 mm / 1° "right" bound is inside the calibration error drawn here, so wrong is defined by basin, not by accuracy |
| Mean position NEES (3 DoF) | [1.5, 6] | brief: [0.5×, 2×] of the dimension |
| Part hidden by the robot at the end | 50 / 50 | the study must test the occluded case it claims to |
| Final tool error with the part hidden, p95 | ≤ 1.5 mm | brief's 1.5 mm, read as the 95th percentile: the drawn calibration error is Gaussian, so a per-trial maximum over 50 draws has an ~10 % chance of a 3σ tail even when the system is right. RMS and maximum are reported |

Wilson intervals are reported for the rates. The thresholds above were fixed before the
study ran. Exploration before pre-registration: the four preset runs (seeds 881–884, part at
the preset placement) and one N = 4 smoke run of the study command at seeds 100–103
(object position RMS 1.06 mm, mean NEES 6.4, final tool p95 1.19 mm with drawn calibration
error; 0.22 mm, 0.49 and 0.40 mm without). Seeds 8800–8849 were not run before this commit.

## Limits

- **The model that draws the image is the model matched.** The renderer draws the
  housing's render mesh and the tracker matches the same CAD's edges; there is no
  model-to-part difference, surface finish error or fixture tolerance. Real errors of that
  kind add to the systematic term.
- **Oblique elevation.** Single frames without the arm were explored at 60°, 70°, 80° and
  90° (housing tracked to 0.02–0.24 mm, detection unambiguous at each); the dome fixture on a
  dark platform was not detected at 80–90° (too little contrast). Only 70° is run closed loop
  and gated.
- **Encoder-only occluder prediction.** The nominal kinematic model is also the true one in
  simulation; a real arm's kinematic error and cable dress need a larger margin.
- **Static part only.** The part does not move while it is hidden; a moving part needs the
  G7 filter settings and a bounded coast.
- Robot-to-world calibration is exact in simulation; only the camera's extrinsics err.

## Consequences

- G8 presets (Showcase): `g8_static_measure`, `g8_static_guide`, `g8_static_guide_occluded`,
  `g8_static_guide_calib_error`.
- `ObjectPoseStep.static_view` logs per step the visible fraction, masked count, blind flag
  and reason, the tool goal and tool error; `ObjectFollowReport.static_guide` the summary.
- The occluder types live in `vg-core` so perception can use them without depending on the
  simulator.
