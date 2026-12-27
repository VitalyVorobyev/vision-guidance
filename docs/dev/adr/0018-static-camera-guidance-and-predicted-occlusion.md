# ADR 0018: Static-Camera Guidance and Predicted Robot Occlusion (`G8`)

- **Date:** 2026-12-09
- **Status:** Accepted (pre-registration: the gates in §8 were fixed and committed before the
  N = 50 study ran). Amended 2026-12-10 after review: the hidden-at-end gate is now scored on
  ground truth, a change made after the first study had run (see *Amendment (review)*).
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

**Since 2026-12-27 the camera and its uncertainty come from the cell** ([ADR 0020](0020-cell-file-and-task-type.md), decision 9). Where the text below says that the scenario places the camera (`look_at`, `StaticCameraSpec::systematic_covariance`, `ext_sigma_mm`, `ext_sigma_deg`, `static_camera.ext_mismatch_*`), read: the external camera of the cell `ur5e-fixed-camera`, its block in `uncertainty`, and `calibration_mismatch.ext_*`. The numbers are the same.

## Decision

### 1. One loop, one runner

G8 is an `ObjectFollowSpec` with `static_camera: Some(StaticCameraSpec)` (serde-skipped when
absent: every G7 config, log hash and regression entry is unchanged). The shared object-follow
mode (`vg_eval::object_follow`, on the ADR 0015 loop core) branches only where the camera
differs: render, perceive, capture, score. No parallel runner.

### 2. Frames and the static camera

- The camera is placed by azimuth, elevation and range about an aim point on the table
  (`look_at`), in the **assumed** table frame. `Cell::with_external_camera` installs it as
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
| Part hidden by the robot at the end | 50 / 50 | the study must test the occluded case it claims to (scored on ground truth since the amendment; it was the tracker's verdict when pre-registered) |
| Final tool error with the part hidden, p95 | ≤ 1.5 mm | brief's 1.5 mm, read as the 95th percentile: the drawn calibration error is Gaussian, so a per-trial maximum over 50 draws has an ~10 % chance of a 3σ tail even when the system is right. RMS and maximum are reported |

Wilson intervals are reported for the rates. The thresholds above were fixed before the
study ran. Exploration before pre-registration: the four preset runs (seeds 881–884, part at
the preset placement) and one N = 4 smoke run of the study command at seeds 100–103
(object position RMS 1.06 mm, mean NEES 6.4, final tool p95 1.19 mm with drawn calibration
error; 0.22 mm, 0.49 and 0.40 mm without). Seeds 8800–8849 were not run before this commit.

## Amendment (review), 2026-12-10

### What changed in the gates, and when

The gate "part hidden by the robot at the end" (§8) was **redefined after the first N = 50
study had run**. In the first study (2026-12-09, seeds 8800–8849, code of commit `208ebd3`)
it was scored by the tracker's own verdict: the last capture was blind because the
*predicted* mask left less than 40 % of the samples. A review pointed out that this is
circular: the tracker judges its own occlusion with the same prediction the gate is meant to
test, so a mask that over-predicted the plate would pass the gate with the part in plain view.
The gate is now scored on ground truth: at the last capture, the robot at its **true** joints,
seen from the **true** camera, hides more than 1 − 0.4 = 60 % of the true part's model-edge
samples (those the part does not hide from itself and that fall inside the image), with **no
margin** (`StaticGuideReport.true_hidden_at_end`; the per-preset `require_hidden_at_end` gate
uses the same flag). The threshold (all trials) is unchanged. This is a change to a
pre-registered gate made with the first result known; both results are given below. No other
gate or threshold changed.

The re-run uses the amended code (truth-scored occlusion, the masked cold re-search below,
the mask built once per capture). Same command, same seeds, tier B, release:

| Gate | Threshold | First study, 2026-12-09 (hidden-at-end by the tracker's verdict) | Re-run, 2026-12-10 (hidden-at-end on truth) |
|---|---|---|---|
| Object position error, RMS | ≤ 1.0 mm | 0.656 mm | 0.656 mm |
| Object rotation error, RMS | ≤ 0.5° | 0.045° (tilt 0.038°, yaw 0.024°) | 0.045° (tilt 0.038°, yaw 0.024°) |
| Confidently wrong cold starts | 0 / 50 | 0 / 50 (0 ambiguous) | 0 / 50 (0 ambiguous) |
| Mean position NEES (3 DoF) | [1.5, 6] | 2.91 | 2.91 |
| Part hidden by the robot at the end | 50 / 50 | 50 / 50 (tracker's verdict) | 50 / 50 on truth (tracker's verdict also 50 / 50) |
| Final tool error with the part hidden, p95 | ≤ 1.5 mm | 1.093 mm (RMS 0.712, max 1.407) | 1.093 mm (RMS 0.712, max 1.407) |

All six gates pass in both. Every number except the hidden-at-end row is identical to the
printed digit: in these runs the only cold start is at t = 0 with the arm parked away from the
part, and a blind capture after lock-on does not start a new search, so the masked re-search
never changes a result here. On truth the part was hidden at the last capture by 76.6–100 %
of its samples (median 89.9 %) against the 60 % threshold. The true blind share after
lock-on was 0.59–0.68 (mean 0.638); the tracker called 0.677 of the captures blind.

### The mask against truth

`score_occlusion` compares, on every tracked capture after lock-on, the predicted mask as the
tracker applied it (encoder joints, assumed camera, 5 mm + 24 px, placed at the tracker's
pose) with the truth (true joints, true camera, no margin), over the true part's samples.
Pooled over the re-run's 50 trials: 1,837,080 samples, 1,084,559 truly hidden, 1,226,465
masked. **Recall** (truly hidden samples the mask removed) **99.98 %**: 249 truly hidden
samples were left in, in 4 of 50 trials (per trial at least 99.47 %). **False-mask fraction**
(masked samples that were truly visible) **11.6 %** (5.2–19.0 % per trial): the margins give
up that share of visible edges for safety. On the presets: 100 % / 12.4 % (occluded),
100 % / 12.0 % (calibration error), 100 % / 47.0 % (`g8_static_guide`, where the arm only
grazes the view and its margin is most of what is masked).

### Ablation: without the mask (`--no-mask`)

The same 50 trials with `mask.predict = false` (identical placements and calibration draws,
so the comparison is paired). All six gates still pass: object position RMS 0.659 mm,
rotation RMS 0.045°, 0 / 50 wrong, mean NEES 2.88, final tool p95 1.121 mm (RMS 0.701,
max 1.292), hidden at the end on truth 50 / 50 (the tracker's verdict 0 / 50: without a
prediction it never says it is blind). Paired by seed, without the mask minus with it (two
outcomes tested, `vg-cli g8-compare`, command below):

| Outcome | Mean difference | 95 % CI | Worse / better | Exact sign test p | Bonferroni (× 2) |
|---|---|---|---|---|---|
| Final tool position error | −0.011 mm | −0.029 to +0.007 mm | 26 / 24 | 0.89 | 1.0 |
| Measured object position error | +0.004 mm | −0.001 to +0.008 mm | 33 / 17 | 0.033 | 0.066 |

**Final tool error: no detectable effect of the mask.** Measured object position: without
the mask the error is larger in 33 of 50 trials (sign test p = 0.033), but the mean
difference is about 4 µm with an interval that includes 0, and the sign test does not
survive a Bonferroni correction for the two outcomes tested (0.066). At most a few
micrometres of measurement accuracy, against an object RMS of 0.656 mm; not shown at this
N. The tracker's robust weights and its lost-frame verdict already keep most of the plate's
edges out of the fused estimate.
What the mask does change: the tracker knows it is blind and the filter coasts, where without
it the covered frames come out `Lost` and every few of them start a new cold search (72
searches against 1 on the preset seed), which took the median run from 8.4 s to 49.3 s wall
(both on a machine shared with other builds). The preset seed's earlier gap (final tool
0.483 mm without the mask against 0.323 mm with it) is that seed's luck, not the effect; the
ablation test no longer asserts it.

The paired numbers come from the two study JSON outputs:

```bash
vg-cli g8-compare study_main.json study_nomask.json   # the --out of the two arms above
```

### Joint error (`g8_static_guide_joint_error`, `--joint-bias-mrad 5`)

A new Showcase preset, seed 885: the occluded guide with a hidden bias of 5 mrad on every
joint (alternating signs) and 0.2 mrad (1σ) of per-step repeatability, so the robot predicted
from the encoders is not the robot drawn. Gates: measured pose ≤ 1.0 mm / 0.5° and hidden at
the end on truth. The same joint error moves the tool, and the static camera does not see the
tool. So the final tool error is limited without the effect of the declared joint error, to
1.5 mm / 0.5°, and reported in full
([static-camera.md](../results/static-camera.md#a-hidden-joint-error-the-limit-for-the-tool-2026-12-23-written-before-the-values)). Result: measured 0.123 mm /
0.019°, mask recall 99.84 %, false-mask fraction 15.6 %, hidden at the end, final tool
3.699 mm / 0.694° in full and 0.333 mm / 0.074° without the joint error. The study arm `--joint-bias-mrad 5` draws ±5 mrad with random signs per
joint and trial (after the placement and calibration draws, which stay paired with the main
arm): object position RMS 0.656 mm, rotation RMS 0.044°, 0 / 50 wrong, mean NEES 2.91,
hidden at the end 50 / 50 on truth, mask recall 99.99 % (86 truly hidden samples left in,
in 2 of 50 trials), false-mask fraction 11.9 %. The 5 mm + 24 px margins absorb a 5 mrad
joint error with room to spare. The final tool error is 6.505 mm p95 (RMS 4.627, max 6.956;
0 / 50 within 1.5 mm): the pre-registered tool gate does not apply to this arm (the arm is not
part of the pre-registration, and the error is the uncorrected kinematic error, not
perception's).

### Filter-only NEES

`ObjectFrameError.nees_pos_filter_alone` is the position NEES on the filter's covariance alone,
without the declared calibration term. With the calibration error drawn (the gated study) it
is meaningless as a consistency check, mean 65.7 (median 44.4), and shows how overconfident
the filter's own covariance would be as a claim about the world once the camera is off its
calibration (about 20× in NEES).
With the calibration error off (`--no-calibration-error`, same seeds, not gated) the filter's
own covariance is the right one to test: mean filter-only position NEES **5.19** (median
4.44, max 11.7, n = 50) against 3 for a consistent 3-DoF estimate, i.e. the filter alone is
about 1.7× overconfident; the reported NEES, which still adds the declared calibration term
although no calibration error was drawn, is 0.42 (it would fail the [1.5, 6] gate as too
conservative, as expected). The rest of that arm: object position RMS 0.204 mm, rotation RMS
0.029°, 0 / 50 wrong, final tool p95 0.580 mm (RMS 0.359, max 0.685), hidden at the end
50 / 50 on truth, mask recall 99.98 % and false-mask fraction 11.5 %.

### Other changes with the amendment

- A configuration that sets the config-level eye-to-hand error
  (`calibration_mismatch.ext_*`) together with a static camera is refused by validation; the
  static camera's error is `static_camera.ext_mismatch_*` and the other one would be
  overwritten silently.
- The truth-side scoring calls no perception function: the model-edge sample geometry is in
  `vg-core` (`CameraProjection`, `visible_model_edge_samples`), used by the tracker with the
  assumed camera and by the evaluator with the true camera.
- The detector masks the predicted robot too (`detect_object_pose_masked_in`): the chamfer
  search skips samples behind an occluder depth map of the predicted occluders (4 px cells,
  about 6 ms at 1920 × 1200, counted in the detect stage), seeds are refined by the masked
  tracker and verified on unmasked samples, blind refinements are dropped and counted
  (`ObjectDetectOutcome::occluded_refinements`). A re-search whose every refinement is blind
  marks the capture blind ("occluded by robot"), not a plain miss. In the ranking, the hidden
  samples of a partly masked pose are charged the upper end of the 95 % Wilson interval of
  its visible miss rate (`misses + ⌈n_masked · p⁺⌉`; exactly `misses` with nothing masked),
  so a mostly hidden hypothesis cannot outrank a visible one on a few lucky samples. These
  review follow-ups moved no result: the golden log hashes are unchanged, and the main,
  joint-bias and no-calibration-error study arms re-run with them came out identical trial
  by trial (the `--no-mask` arm does not take the masked path).

Commands of the re-run (release, 2026-12-10, a machine shared with other builds, so wall
times are inflated; raw outputs were kept outside the repository):

```bash
vg-cli g8-study g8_static_guide_occluded --trials 50 --base-seed 8800                 # gated
vg-cli g8-study g8_static_guide_occluded --trials 50 --base-seed 8800 --no-mask
vg-cli g8-study g8_static_guide_occluded --trials 50 --base-seed 8800 --joint-bias-mrad 5
vg-cli g8-study g8_static_guide_occluded --trials 50 --base-seed 8800 --no-calibration-error
```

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
  simulation, apart from the joint bias of `g8_static_guide_joint_error` and the
  `--joint-bias-mrad` arm (amendment; 5 mrad is absorbed by the margins). Link-length error
  and cable dress are not modelled and would need a larger margin.
- **Static part only.** The part does not move while it is hidden; a moving part needs the
  G7 filter settings and a bounded coast.
- Robot-to-world calibration is exact in simulation; only the camera's extrinsics err.
- **Robot shadows are not masked** (added with the review amendment). The mask removes the
  samples behind the predicted arm and plate, not the shadows they cast on the part and its
  fixture plate; a shadow edge near a model edge can still be matched.
- **The Studio cannot show the prediction error** (added with the review amendment). It
  re-renders the static frame with the arm at the logged encoder angles (the log does not
  carry the true joints), so the arm it draws is the predicted one; a joint bias that made
  the mask miss shows no gap there.

## Consequences

- Five G8 presets (Showcase): `g8_static_measure`, `g8_static_guide`,
  `g8_static_guide_occluded`, `g8_static_guide_calib_error` and, with the amendment,
  `g8_static_guide_joint_error`.
- `ObjectPoseStep.static_view` logs per step the visible fraction, masked count, blind flag
  and reason, the tool goal and tool error, and (amendment) the true hidden fraction;
  `ObjectFollowReport.static_guide` the summary, with the truth-scored blind share,
  hidden-at-end flag and mask recall / false-mask fraction.
- The occluder types and the model-edge sample geometry live in `vg-core` so perception can
  use them without depending on the simulator, and the evaluator can score truth without
  calling perception.
