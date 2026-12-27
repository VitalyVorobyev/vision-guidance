# Static-camera guidance (G8)

Measured results, moved unchanged from `docs/dev/status.md` on 2026-12-22. Tiers are defined in [ADR 0008](../adr/0008-fidelity-vocabulary.md); the current state and the known limitations are in [`status.md`](../status.md).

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
| `g8_static_guide_joint_error` (885, added 2026-12-10) | as the occluded guide, hidden 5 mrad bias on every joint (alternating signs) and 0.2 mrad repeatability: the predicted robot is not the drawn one | 0.123 mm / 0.019° | 3.699 mm / 0.694° (reported: the joint error moves the tool); **0.333 mm / 0.074°** without the effect of the joint error | 0.68 / 0.63 | 99.8 % / 15.6 % | 7.5 s (machine shared with other builds) |

Every preset is hidden at the end on truth where its gate asks for it (occluded, calibration error, joint error).

**Pre-registered study** (ADR 0018 committed before the run): `vg-cli g8-study g8_static_guide_occluded --trials 50 --base-seed 8800`, tier B, N = 50 full closed-loop runs, part within ±50 mm of the aim point at any yaw, the camera's true pose drawn per trial from the declared σ. First run 2026-12-09: release, 6 min 10 s on the 12-core M4 Pro (median 6.6 s per run). **Gate amended after that run** (ADR 0018, *Amendment (review)*): "part hidden at the end" was the tracker's own verdict and is now scored on truth. Re-run 2026-12-10 with the amended code, same command and seeds: 7 min 57 s, median 8.4 s per run, on a machine shared with other builds.

| Gate | Threshold | First run, 2026-12-09 | Re-run, 2026-12-10 | Pass |
|---|---|---|---|---|
| Object position error RMS (last visible frame) | ≤ 1.0 mm | 0.656 mm | 0.656 mm | pass |
| Object rotation error RMS | ≤ 0.5° | 0.045° (tilt 0.038°, yaw 0.024°) | same | pass |
| Confidently wrong cold starts | 0 | 0/50 (one-sided 95 % bound ≤ 5.1 %); 0 ambiguous | same | pass |
| Mean position NEES (3 DoF, 3 is consistent) | [1.5, 6] | 2.91 (median 2.21, max 12.2) | 2.91 | pass |
| Part hidden by the robot at the end | 50/50 | 50/50 by the tracker's verdict | **50/50 on truth** (95 % CI [92.9, 100] %; the true hidden share at the last capture 76.6–100 %, median 89.9 %, threshold 60 %); tracker's verdict also 50/50 | pass |
| Final tool error, p95, part hidden | ≤ 1.5 mm | 1.093 mm (RMS 0.712, max 1.407; 50/50 within 1.5 mm, CI [92.9, 100] %); rotation p95 0.172° | same | pass |

Further arms of the re-run (same seeds, placements and calibration draws, so paired; raw outputs not committed, commands in ADR 0018):

| Arm | Object position RMS | Mean position NEES (3 is consistent) | Final tool p95 (RMS, max) | Hidden at end: truth / tracker | Mask recall / false-mask (pooled) |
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

## A hidden joint error: the limit for the tool (2026-12-23, written before the values)

`g8_static_guide_joint_error` passed wherever the tool was: the error of the tool was reported and had no limit.

**What the preset shows.** Every joint angle that the robot reports is wrong by 5 mrad, with alternating signs, and scatters by 0.2 mrad. The robot is drawn where it is, and the mask of the robot in the image is predicted from the reported angles. The part must still be measured well enough. The camera does not see the tool, so nothing in this cell can correct the joint error at the tool. The error belongs in the result, but it is not an error of the guidance.

**What is limited: the error of the tool without the effect of the declared joint error.** In the last step the evaluation computes two poses of the tool from the reported angles: one with the declared joint error added, one without. Their difference is the effect of the joint error, a full pose with position and rotation. It is taken out of the true pose of the tool, and what is left is compared with the goal. The effect comes from the scenario and not from the true joints in the simulator, so a simulator that applies another error is noticed.

**Limit: 1.5 mm and 0.5°**, those of `g8_static_guide_occluded`, which is the same task without a joint error. The scatter of 0.2 mrad stays in the judged error and gets no allowance. It moves the tool by an estimated 0.3 mm (1 sigma) at most, at 0.85 m from the joints.

**Why not "at most 1.5 mm more than the effect":** a number has no direction, so a wrong guidance could hide behind the joint error.

**The check must not be empty.** A joint that is 0.5 m away from the tool moves it by 2.5 mm at 5 mrad, and six joints add up or cancel. The effect has to be larger than the limit of 1.5 mm. Otherwise the preset cannot tell a corrected tool from an uncorrected one, and that is reported here. If the effect were taken out with the wrong sign, about twice the effect would be left, and the run would fail. A test does this on purpose.

**What a user has to see.** The full error stays in the summary and in the Studio, next to the judged one, with a sentence that a robot with this joint error is really off by the full amount.

**Known before the limit was set:** the limits and results of the sister presets in the table above were there to read, but the error of the tool in this preset had not been read, neither here nor in the baseline of `regress`.

**What the run gives** (read after the limit was committed; tier B, one run per seed):

| Seed | Full error of the tool | Without the effect of the joint error |
|---|---|---|
| 885 (preset) | 3.699 mm / 0.694° | 0.333 mm / 0.074° |
| 1 | 3.611 mm / 0.701° | 0.334 mm / 0.075° |
| 2 | 3.802 mm / 0.722° | 0.330 mm / 0.080° |
| 3 | 3.809 mm / 0.720° | 0.257 mm / 0.070° |
| 4 | 3.783 mm / 0.724° | 0.358 mm / 0.076° |
| 5 | 3.636 mm / 0.686° | 0.286 mm / 0.092° |

All pass. What is left is as large as the error of the same task without a joint error (0.323 mm / 0.071°, seed 883). The scatter of the joints is part of it: over the last second of the preset the rest is between 0.11 and 0.64 mm, and the judged value is that of the last step.

**The check is not empty.** The declared joint error moves the tool by 3.78 mm and turns it by 0.70° in the preset, both more than the limits. Deliberate faults show it (seed 885):

| Fault | Full error | Judged error | Verdict |
|---|---|---|---|
| None | 3.699 mm / 0.694° | 0.333 mm / 0.074° | passes |
| The simulator applies 1.2 times the declared joint error | 4.461 mm / 0.830° | 0.738 mm / 0.142° | passes |
| The simulator applies 1.5 times the declared joint error | 5.579 mm / 1.047° | 1.823 mm / 0.350° | fails by the position |
| The simulator applies twice the declared joint error | 7.473 mm / 1.397° | 3.702 mm / 0.696° | fails both limits |
| The scoring takes out only half of the declared joint error | 3.699 mm / 0.694° | 1.824 mm / 0.347° | fails by the position |
| The scoring takes the effect out with the wrong sign | 3.699 mm / 0.694° | 7.470 mm / 1.394° | fails both limits |

A fault of the simulator changes the full error, and a fault of the scoring does not.

**What the check does not see.** A simulated joint error between 0.66 and 1.40 times the declared one passes (1.436 and 1.451 mm); 0.64 and 1.42 times fail (1.509 and 1.527 mm). An error in a single joint on top of the declared ones passes up to this size (preset, seed 885, runs in steps of 0.25 mrad):

| Joint | Largest positive error | Largest negative error | Limit that ends it |
|---|---:|---:|---|
| 1 | 3.25 mrad | 2.50 mrad | position |
| 2 | 3.50 mrad | 2.50 mrad | position |
| 3 | 3.25 mrad | 2.00 mrad | position |
| 4 | 8.00 mrad | 7.75 mrad | rotation, and position for the negative one |
| 5 | 7.75 mrad | 9.75 mrad | rotation |
| 6 | 8.00 mrad | 9.00 mrad | rotation |

No robot moves differently: the hash of the motion is the old one in all presets. Only the values outside the motion of this preset changed, by the new fields.

## NEES once per camera frame (2026-12-22, tier B)

The filter's mean 6-DoF NEES (6 is consistent) counts each camera frame of the steady window once instead of every control step, and the summary's joint coverage uses the limit for six degrees of freedom; see [object-following.md](object-following.md#nees-once-per-camera-frame-2026-12-22-tier-b). One run per preset (release, preset seeds, `vg-cli regress`):

| Scenario | Mean NEES before | now | Joint 95 % coverage in the summary before | now | Frames |
|---|---:|---:|---:|---:|---:|
| `g8_static_measure` | 0.420 | 0.436 | 100 % | 100 % | 38 |
| `g8_static_guide` | 4.392 | 4.428 | 43.3 % | 100 % | 113 |
| `g8_static_guide_occluded` | 0.901 | 0.664 | 100 % | 100 % | 31 |
| `g8_static_guide_joint_error` | 0.965 | 0.675 | 100 % | 100 % | 31 |
| `g8_static_guide_calib_error` | 73.0 | 155.4 | 0 % | 0 % | 31 |

- One run does not show whether the covariance is right, because the errors of neighbouring frames are strongly correlated; the evidence is the study of 50 runs above.
- In the occluded presets the control steps after the part is hidden no longer count.
- `g8_static_guide_calib_error` passes although its covariance does not contain the error: its limits do not include the covariance. It claims only that the tool ends within 1.5 mm with the part hidden, at a camera error of 1 to 2 declared sigma per axis. With the declared calibration term the NEES at the last visible frame is 9.1 for the position (3 values) and 13.4 for the pose (6 values); with the filter alone the position gives 199.6. One draw cannot judge a covariance: the study above does (3 DoF, one value per run), and gate N6 of [ADR 0021](../adr/0021-constant-calibration-error.md) will over 60 scenes.
- The images of the robot now show it at its true joint angles, also in the Studio. The presets' values do not change.

## The camera comes from the cell (2026-12-27, tier B)

The fixed camera and its uncertainty were settings of the scenario. They are now the external camera of the cell `ur5e-fixed-camera` ([ADR 0020](../adr/0020-cell-file-and-task-type.md), decision 9). **No result moves:** the golden hashes of all five presets are the old ones. How exactly the file has to state the pose, measured with changed files (aarch64-macos, release, one run per preset at its seed):

| Pose in the cell file | Presets with another hash | Largest change at the tool |
|---|---:|---:|
| all digits (the file) | 0 of 5 | 0 |
| last digit changed | 5 of 5 | 1e-11 mm |
| nine decimals | 5 of 5 | 8e-6 mm |
| six decimals | 5 of 5 | 0.045 mm |

In the bench, whose overhead camera has 640 × 480 pixels, all five presets fail, because the camera never finds the part.

A run now reports the uncertainty that its cell states. If the cell leaves an error of the lens open, sigma and the NEES with the calibration are empty. The gate for the mean NEES of the study passes only if every trial has a value; before, a trial without one was left out of the mean.
