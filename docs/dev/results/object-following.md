# Following a moving 3D workpiece (G7)

Measured results, moved unchanged from `docs/dev/status.md` on 2026-12-22. NEES values are those of a 6-DoF pose, not divided by the dimension: 6 is consistent. The values above the last section count every control step; the [last section](#nees-once-per-camera-frame-2026-12-22-tier-b) has the presets' values per camera frame. Tiers are defined in [ADR 0008](../adr/0008-fidelity-vocabulary.md); the current state and the known limitations are in [`status.md`](../status.md).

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
  - **Re-run with the placement hidden from the run (`H35`, 2026-12-22, `--seeds 30`, tier B lit).** Until then the search box and the start camera were centred on the part's true start pose. Now the run is told only the station and the part lies up to ±20 mm / ±30° from it. Feedforward wins **30/30** (sign test `p = 1.9e-9`); follow RMS 7.588 mm [7.582, 7.594] without and 0.247 mm [0.233, 0.261] with feedforward, mean paired margin +7.341 mm [+7.322, +7.360]; 30/30 pass the gates with feedforward (lower bound 91.7 %), 0/30 without; every trial locks on and no frame is lost afterwards. The conclusion stands. Measured again on 2026-12-23 with the same result; mean NEES per camera frame 1.00 with and 1.21 without feedforward (6 is consistent). Latency, servo lag and calibration error are zero here; see *G7 with real timing and robot errors*.
- **Tracking from a 3 mm / 3° prior** (static, one seed): dome 0.21 mm / 0.009°, snowflake 0.26 mm / 0.003°. Mean NEES over 24 noise seeds 4.0 (dome), 6.8 (snowflake).
- **Cold start.** 2,000 scenes per part, none started more than 3 mm or 5° off; see [the confirmation](#cold-start-result-of-the-confirmation).
- **Detection evidence in the log** (`2026-12-08`). Each step that ran a cold-start detection carries `object_pose.detect` (`ObjectDetectEvidence`): up to `DETECT_CANDIDATES = 4` mutually distinct refined hypotheses best first (`est_world_se3_object` in the assumed world, `score`, `inlier_ratio`, `misses` = unexplained model edges), `choice_log10_odds` (odds of the best against its closest rival; absent without a rival), `min_choice_log10_odds` (what they must reach), `ambiguous`, `refusal` (why no pose was reported: `fit_unclear`, `poses_tie` or `second_part`), `other_place_support` (highest share of its edges found at a place far enough away for a second part) and `hypotheses` (tried). The hypotheses' outlines (at most 120 segments each) are on that step's eye-in-hand overlay, labelled `candidate_<rank>`. All of it comes from perception; none of it is truth. Adding it changed the golden log hashes of the four G7 presets only; every other hash and every `regress` baseline metric are unchanged.
- **Studio story** (`2026-12-08`, looked at in a browser, not measured). One `Detect · Track · Follow` strip (3D view and presentation mode) names the phase and its evidence: detection margin or ambiguity, inlier share and filter σ (or coast time when lost), follow error at the part. 3D: hypotheses as faint wireframes for 0.6 s after a detection (violet with no winner when ambiguous), true (solid) and estimated (dashed) object paths, the 3σ position ellipsoid drawn ×5, the occluder as a dark pane in the camera's view, the goal camera with the camera-to-goal error drawn ×10, and the other feedforward setting's camera path (same seed) once both have run. The wrist image outlines the hypotheses with their fit. Pure logic in `web/src/lib/g7Story.ts` with unit tests; `bun run test:e2e` checks the strip is on G7 and off E1. Wrist-image lag (Studio at 1×, `g7_dome_conveyor_wobble`, Playwright probe): 30.0 image updates per second (the capture rate), playhead-to-image lag median 3 steps, p95 5, max 6 (≤ 60 ms), longest hold 51–69 ms; at 2×, 48.6 updates per second. Not changed.
- **Camera-side error** (true camera vs true goal camera position) is larger because it multiplies any object rotation error by the 0.32 m stand-off.
- **Studio Understand stage** (`2026-12-08`, looked at in a browser, not measured). Cluttered runs (`object_follow.scene`) get a fourth strip cell, `Understand`, first: source (classical search, simulated proposals, or `provider model_version` with the licence as a badge and on hover), modelled latency, hypotheses and any non-found outcome; and a verdict chip, `right part` / `wrong part` / `right part, wrong pose` / `ambiguous` / `not found` with the error to the target, from `object_follow.scene.score` (truth, used for scoring only). The wrist survey frame is held until the result arrived plus 1 s (`UNDERSTAND_HOLD_S`; the viewer requests the survey step's frame meanwhile) and shows each proposal from the step's `scene` record: outline (polygon, else box), label, confidence and verdict, or the whole-frame search of the classical source. 3D: `ObjectAssetWire.extra_instances` drawn at their static poses with `scale` and a tinted copy of the cached GLB (`instanceTint`: ×0.5 muted, the brighter twin ×(1 + 3·(albedo − 1)) = ×2.5, an exaggeration so it reads at a glance), the true target's plate outlined in pink, a "survey · looking down" tag on the camera while the survey frame is held, and the other showcase's camera path (same seed) as an orange ghost once both have run (`sceneCounterpart`, a hint row until then). The server's `proposal_chosen` / `proposal_rejected` overlay boxes are not drawn (the record has the verdicts). Pure logic in `g7Story.ts` / `frameOverlay.ts` with unit tests; `bun run test:e2e` runs both showcases and checks the cell and the chip (this seed: classical `wrong part`, proposals `right part`). Distractors without a GLB fall back to the target's tracking edges (same asset) or a plain block.
- **Caveats.** The image is drawn from the same simplified CAD model the tracker uses, so tier B overstates real tracking accuracy (tier C GLB renders are the follow-up). The dome filter NEES (0.54) is conservative. The tracker has a cast-shadow bias that grows at oblique views (below about 72° elevation); G7 goals look down at 80°. The preset table is one seed per preset; the feedforward and cold-start studies are multi-seed.

## G7 with real timing and robot errors (2026-12-22, `F43`)

Gates and error sizes were committed before the run: [`honest-robustness-preregistration.md`](../../research/honest-robustness-preregistration.md). `vg-cli study g7-realistic --seeds 20` (base 43000, tier B lit, release). Every seed draws the part's placement (±20 mm, ±30°) and the robot's errors. The controller knows neither and was not tuned.

- **Latency:** 33 ± 4 ms from exposure to command.
- **Servo lag:** 35 ms time constant, two steps of command delay, 0.15 mrad joint noise.
- **Robot error** (one sigma per axis, from the two arms in [real-robot.md](real-robot.md)): KUKA 0.57 mrad per joint, 0.56 mm and 0.51 mrad hand-eye. DS8 1.20 mrad, 2.1 mm and 1.08 mrad.

Measured again on 2026-12-23, because the NEES now counts [each camera frame once](#nees-once-per-camera-frame-2026-12-22-tier-b). All follow and estimate errors and all gate results are the same as in the first run.

| Arm | Dome: follow RMS | Dome: estimate RMS | Dome: NEES | Housing: follow RMS | Housing: estimate RMS | Housing: NEES |
|---|---:|---:|---:|---:|---:|---:|
| ideal | 0.230 mm / 0.24° | 0.141 mm / 0.15° | 0.89 | 0.221 mm / 0.20° | 0.159 mm / 0.06° | 0.32 |
| latency | 0.251 / 0.35 | 0.139 / 0.15 | 0.24 | 0.229 / 0.33 | 0.158 / 0.06 | 0.09 |
| servo lag | 0.351 / 0.41 | 0.201 / 0.16 | 1.04 | 0.395 / 0.37 | 0.220 / 0.06 | 0.41 |
| robot error, KUKA | 0.230 / 0.24 | 1.188 / 0.17 | 9.58 | 0.222 / 0.20 | 1.242 / 0.11 | 8.08 |
| robot error, DS8 | 0.232 / 0.24 | 3.667 / 0.24 | 80.0 | 0.224 / 0.20 | 3.747 / 0.20 | 69.1 |
| all, KUKA | 0.380 / 0.54 | 1.208 / 0.18 | 3.13 | 0.415 / 0.50 | 1.264 / 0.12 | 2.75 |
| **all, DS8** | **0.383 / 0.54** | **3.673 / 0.25** | **26.3** | **0.418 / 0.50** | **3.756 / 0.21** | **23.3** |
| all, DS8, no feedforward | 7.611 / 3.91 | 3.673 / 0.26 | 26.3 | 5.551 / 5.56 | 3.750 / 0.22 | 23.3 |

| Gate (per part, 20 trials) | Dome | Housing |
|---|---|---|
| G1 follow within 1.0 mm / 0.6° in ≥ 18, KUKA and DS8 | **pass**, 20 and 20; largest 0.44 mm / 0.55° | **pass**, 20 and 20; largest 0.50 mm / 0.51° |
| G2 feedforward better in ≥ 16 (DS8) | **pass**, 20 | **pass**, 20 |
| G3 estimate within 0.8 mm in ≥ 18 (DS8) | **fail**, 0 | **fail**, 0 |
| G4 mean NEES < 12 (DS8) | **fail**, 26.3 | **fail**, 23.3 |
| G5 no stop, always locked on, all eight arms | **pass** | **pass** |

- **Following survives real robot errors.** The camera measures the part relative to itself, so a constant robot or hand-eye error cancels. Servo lag costs the most. All errors together raise the follow error from 0.22–0.23 mm to 0.38–0.42 mm. Rotation comes close to its limit: 0.54° on average against 0.6°.
- **The part's position in the robot's frame does not survive them.** It is off by 1.2 mm (KUKA) and 3.7 mm (DS8). With all errors together the filter's covariance covers the error for KUKA (mean NEES 3.1 and 2.8; 6 is consistent), and for DS8 its variance is about four times too small (26.3 and 23.3, `F46`). With ideal timing the prediction adds less variance, and then it is too small for KUKA as well (9.6 and 8.1). The first run, which counted every control step, gave 6.7 and 5.7 there and 19.3 and 17.2 for DS8 with all errors. Do not use this estimate to send the robot to the part without looking, or to hand the pose to another robot.
- The prediction was right on every point except one: G1 was expected to be at risk for the dome, and it holds.
- **Not tested:** motion blur (no G7 preset renders it), errors that depend on load or temperature, lens errors, and a clock error between camera and robot.

### Cold start: wrong and refused poses (`H88`, `H89`)

**Criteria, fixed before the first of these scenes was run.** Two programs see the same scenes, once:

| Program | Detector | SHA-256 |
|---|---|---|
| old | commit `8c5ea21` | `89232415…5edb` |
| full | commit `2cca4ff5`: additional starts, and the new ranking and rule of [ADR 0016](../adr/0016-3d-object-model-tracking-and-following.md) | `9b4db283…8236` |

`scripts/cold_start_confirmation.py` runs and judges them. It stops if a program, an option, a scene count or a seed differs from this section. After an interruption the run starts again from the beginning in an empty folder, and nobody reads a result file before the end. The full program was built in a new clone with an empty build folder and no local changes.

**Classes of an accepted pose.** *Wrong*: more than 3 mm or 5° off, or on another part. *Small error*: more than 1.5 mm or 1° off. *Right*: the rest. The limit is 3 mm because a dome that settles one plate thickness too high is 3.4 to 4.8 mm off. The detector itself does not compare such a pose with the right one: poses within 5 mm and 10° are the same pose for it, and only the ranking protects against it. In development the full program accepted 7,064 poses, and the farthest was 2.63 mm off. The judge lists every accepted pose above 2 mm.

**A lost start** was accepted and right before and is refused now, or finds nothing. In clutter small errors are the normal case, before and after: about four of five accepted poses, with a median of about 1 mm and 1.3°. There a small error before counts as right. The judge also counts poses that were right before and are small errors now.

**A smaller version** with only the additional starts was considered and rejected on development scenes, because it accepts wrong parts beside a twin: 3 of 24 in clutter with a twin, as the old program, and 1 of 300 beside a second snowflake (the old program 3, the full one none).

**Criteria for the full program.** No wrong pose in any row, and in every row with a limit the upper end of the two-sided 95 % Wilson interval of the lost starts is at most the limit. Development results come from other scenes, on which the rules were chosen.

| Series, first seed | Scenes | Wrong before, development | Lost, development | Limit for lost |
|---|---|---|---|---|
| Ordinary, 2,200,000 | 2,000 per part | dome 1, housing 2, snowflake 3 of 1,000 each | dome 0 of 955, housing 0 of 988, snowflake 1 of 966 | 1 % |
| 0.75 and more of the part in the image, 2,250,000 | about 300 of 1,000 per part | dome 0 of 91, housing 1 of 91, snowflake 4 of 383 | 0 of 53, 2 of 85, 32 of 244 | 8 %, 8 %, 25 % |
| 0.6 to 0.75 in the image, same series | about 300 of 1,000 per part | dome 0 of 88, housing 0 of 88, snowflake 4 of 396 | none before, 46 of 47, 167 of 167 | none |
| Below 0.6 in the image, same series | about 400 of 1,000 per part | none of 121 each | no start accepted before or after | none |
| Second part 0 to 10 mm away, same finish, 2,270,000 | 500 per part | dome 1 of 200, housing 0 of 300, snowflake 3 of 300 | 0 of 189, 0 of 297, 3 of 281 | 2 %, 2 %, 4 % |
| The same scenes, second part 1.5 times as bright | 500 per part | dome 1 of 200, housing 1 of 300, snowflake 3 of 300 | 0 of 189, 0 of 296, 2 of 281 | 2 %, 2 %, 4 % |
| Clutter without a twin, 2,600,000 | 600, four arms | 0, 0, 0 and 1 of 300 | plain 0 of 290, full appearance check 0 of 297 | 2 % for these two arms |
| Clutter with a twin, 2,600,000 | 600, four arms | 80, 5, 0 and 1 of 300 | plain 1 of 9, full appearance check 0 of 299 | 2 % for the full check |

The full program accepted no wrong pose in any development scene. The four arms in clutter are: plain, brightness check, full appearance check, simulated proposals.

**What the result decides.** Whether #257 (`H89`, a wrong pose is accepted) and #258 (`H88`, a right pose is refused) are solved.

- All criteria met: both are solved and closed.
- A wrong pose with the full program: the claim that wrong poses are gone is withdrawn, and #257 stays open with that case. The full version is merged only if it has fewer scenes with a wrong pose than the old one. A scene counts once over the arms in clutter and over the two finishes of the second part.
- A limit for lost starts missed: the loss is stated as a result, and #258 stays open. The full version is merged if it has no wrong pose.
- Nothing is tuned on these scenes in any case.

A missed limit alone proves nothing. At exactly the development rates each limit is met with a chance of 0.98 or more. The rates are uncertain themselves; with that the chance is 0.83 for the housing at 0.75 and more, 0.88 to 1.00 for the others, and about one half for all limits together.

**What the scenes test and what not.**

- *0.6 to 0.75 in the image is a loss, not a success.* The full program refuses nearly every start there. The limit of 0.75 is the dome's: 16 of 59 of its poses at 0.6 to 0.7 were more than 1.5 mm or 1° off, up to 4.6 mm. It holds for all parts.
- *Second part, limit of 65 %.* In development an empty place had at most 59 %, a second part entirely in the image at least 70 %. A dome of 0.85 times the size reached 74 %, or ranked first at a wrong depth. This refused the start in 3 of 300 scenes without a twin; the old program refused them too. Each empty place above 65 % refuses a right pose, which is accepted; the limit does not move.
- *A second part beside the dome or the housing* is about 80 mm away, and the search covers ±40 mm. These rows only show that a neighbour does not disturb the start. The rule for a second part is tested by the snowflake and in clutter.
- *The height of the support plane is right* in every row. Separate runs with a plane 5 mm too high or too low, and closed-loop runs, are reported with the results.
- *Time.* CPU time of one start with the old and the full program, median / worst of 200 scenes, the smaller of two runs on a busy laptop: dome 126 / 166 and 174 / 223 ms (+38 %), snowflake 146 / 186 and 216 / 255 ms (+48 %), housing 410 / 450 and 497 / 596 ms (+21 %).

### Cold start: result of the confirmation

16,800 trials per program on the scenes above, 2026-12-23: simulated images of three parts only. **The full program accepted no wrong pose; the old one did in 157 scenes: 128 with the plain search beside a second, equal part in clutter, and 29 spread over the other series. One limit for lost starts is missed: the snowflake with 0.75 and more of it in the image.** `H88` stays open, and so does `H89`, because of scenes that were run later (next paragraph).

**Wrong poses on other scenes.** On 6,000 development scenes with the dome at the edge of the image, run after this test, the full program accepted 4 of about 3,820 poses more than 3 mm off: 0.10 %, 95 % interval 0.04 to 0.27 %. The test above had 300 such starts and could not show that. The cause and the remedy are in [the next section](#cold-start-a-shadow-beside-the-dome).

| Row | Scenes | Wrong, old → full | Refused, old → full | Lost, 95 % interval | Limit |
|---|---:|---:|---:|---|---|
| Ordinary, dome | 2,000 | 7 → 0 | 108 → 2 | 0 of 1,885, at most 0.20 % | 1 %, met |
| Ordinary, housing | 2,000 | 4 → 0 | 13 → 1 | 0 of 1,968, at most 0.19 % | 1 %, met |
| Ordinary, snowflake | 2,000 | 1 → 0 | 51 → 6 | 0 of 1,941, at most 0.20 % | 1 %, met |
| 0.75 and more in the image, dome | 306 | 0 → 0 | 134 → 6 | 0 of 172, at most 2.2 % | 8 %, met |
| 0.75 and more in the image, housing | 307 | 4 → 0 | 8 → 5 | 5 of 292, 0.7 to 4.0 % | 8 %, met |
| 0.75 and more in the image, snowflake | 305 | 2 → 0 | 112 → 145 | 36 of 189, 14.1 to 25.2 % | 25 %, **missed** |
| 0.6 to 0.75 in the image, dome | 325 | 0 → 0 | 325 → 323 | none before | none |
| 0.6 to 0.75 in the image, housing | 325 | 0 → 0 | 127 → 323 | 197 of 198 | none |
| 0.6 to 0.75 in the image, snowflake | 328 | 2 → 0 | 177 → 327 | 149 of 149 | none |
| Second part beside, dome, same finish / brighter | 500 | 0 → 0 / 0 → 0 | 27 → 1 / 28 → 1 | 0 of 473 / 0 of 472, at most 0.8 % | 2 %, met |
| Second part beside, housing, same finish / brighter | 500 | 3 → 0 / 4 → 0 | 4 → 1 / 4 → 1 | 0 of 489 / 0 of 488, at most 0.8 % | 2 %, met |
| Second part beside, snowflake, same finish / brighter | 500 | 3 → 0 / 3 → 0 | 18 → 7 / 18 → 9 | 0 / 1 of 479, at most 1.2 % | 4 %, met |
| Clutter without a twin, plain | 600 | 1 → 0 | 15 → 9 | 1 of 584, at most 1.0 % | 2 %, met |
| Clutter without a twin, full appearance check | 600 | 1 → 0 | 9 → 5 | 0 of 590, at most 0.7 % | 2 %, met |
| Clutter with a twin, plain | 600 | 128 → 0 | 462 → 573 | 1 of 10 | none |
| Clutter with a twin, full appearance check | 600 | 0 → 0 | 5 → 6 | 1 of 595, at most 1.0 % | 2 %, met |

Below 0.6 in the image neither program started. The brightness check and the simulated proposals gave no wrong pose either (before: 9 and 1).

- **The limit for the snowflake at the edge of the image is missed.** At 0.75 and more in the image 36 of 189 right starts are lost, with an upper end of 25.24 % against the limit of 25 %. That is 19 %, above the 13 % of the development scenes.
- **Below 0.75 in the image the full program hardly starts.** 197 of 198 housing and 149 of 149 snowflake starts are lost there. The whole part must be brought into view first.
- **For the snowflake, somewhat more of the part in the image does not help.** About half of its starts are refused at every share: 47 of 94 at 0.75 to 0.8, 47 of 106 at 0.8 to 0.85, 51 of 105 at 0.85 to 0.9. In 139 of these 145 refusals another pose fits about as well. The best pose was right in 88 of them and not in 57. With the whole part in view 6 of 2,000 are refused.
- **In clutter the limit of 3 mm is met only just.** The farthest accepted pose is 2.94 mm off (scene 2600115), and four of five accepted poses are small errors. The result for clutter therefore depends on the open question of the accuracy there ([#284](https://github.com/VitalyVorobyev/vision-guidance/issues/284)). The largest angle is 3.1° (scene 2600241). Outside clutter the farthest is 1.01 mm off and the largest angle 1.8°.
- **None in the scenes is not never.** 0 of 5,991 accepted poses in the ordinary rows allows a rate of up to 0.05 % (one-sided 95 % bound).
- **Limit of 65 % for a second part.** With a twin, the second place beside an accepted right part came up to it (0.650, twin partly outside the image); beside a snowflake it reached 0.640.
- **The detector in the repository is the tested one.** Commit `2cca4ff5` is not in the history; the detector was joined afterwards with a search area that follows the axes of a turned table. On 600 of the scenes (12 pieces of 50, from every series, with the results closest to a limit among them) both give the same reports bit by bit, except the wall time. In all of these scenes the table is at 0°, so they say nothing about a turned one.
- **Small errors remain.** In the ordinary rows 8 housing and 5 snowflake poses are more than 1° off (at most 1.8°). 6 of the 8 housing poses were right before.

### Cold start: a shadow beside the dome

<img src="../../media/g7_cold_start_shadow.webp" width="350" alt="Dome fixture seen from above. Green edges, the right pose, follow the plate on all sides. Red edges, the wrong pose, agree on the upper and left side and lie outside the plate at the bottom."><br>
*Scene 2110460: right pose green, accepted pose red. Beside the lower side of the plate the light grey of the table begins with a soft shadow.*

**Cause.** A soft shadow lies beside two sides of the plate: the grey rises evenly over 6 to 8 px, which is 2 to 2.7 mm. Its border gives edges. A pose 3 to 4 mm too high fits the plate on some sides and the shadow on the others: in the two scenes looked at, 87 % of its plate edges have support, against 98 to 99 % for the right pose. The right pose was not among the candidates. The tracker holds it when it starts there, and it has far fewer missing edges (299 against 443, and 276 against 451). But the start near the support plane took only the height with the lowest cost, and that was the wrong one.

**The old program was not better there.** In scene 2110460 it found the same wrong pose, in 2110562 one 2.8 mm off. It refused both only because it counted the edges outside the image as missing, which it also did to right poses.

**Remedy.** Each height near the support plane that fits better than its neighbours is a start now, not only the best one. The rule that accepts a pose is unchanged.

**Development scenes.** 10,200 scenes, first seeds 2,100,000 (ordinary), 2,110,000 (0.4 to 0.9 in the image) and 2,113,000 (0.75 to 0.9), 2026-12-24. Three versions of the detector. All have the rule that lets the edges that differ decide which pose is judged; they differ only in the starts near the support plane:

- *today:* the height with the lowest cost;
- *new:* also each height that fits better than its neighbours;
- *reference:* also every one of the 13 heights. It shows what is left if the right pose is among the candidates.

Every scene has the lamp of the built-in cell: 0.8 × 0.6 m, 1.3 m above the table. The table says nothing about other lamps, also not for the reference.

| Scenes | Number | Wrong: today, new, reference | Refused | Small errors |
|---|---:|---:|---:|---:|
| Dome, 0.75 to 0.9 in the image | 3,000 | 1, 0, 0 | 54, 43, 46 | 8, 2, 1 |
| Dome, 0.4 to 0.9 | 3,000 | 3, 0, 0 | 2,124, 2,121, 2,124 | 1, 1, 0 |
| Snowflake, 0.4 to 0.9 | 600 | 0, 0, 0 | 510, 508, 508 | 0, 0, 0 |
| Housing, 0.4 to 0.9 | 600 | 0, 0, 0 | 433, 434, 434 | 0, 0, 0 |
| Dome, ordinary | 1,000 | 0, 0, 0 | 0, 0, 5 | 0, 0, 0 |
| Snowflake, ordinary | 1,000 | 0, 0, 0 | 4, 4, 4 | 0, 0, 0 |
| Housing, ordinary | 1,000 | 0, 0, 0 | 0, 0, 0 | 1, 1, 0 |

Wrong today, by scene: 2110460 (3.69 mm), 2110562 (3.21 mm), 2111758 (3.15 mm), 2114224 (3.86 mm).

**Two of the conditions that were set before the series are missed:**

- *The proposal finds the right pose wherever the reference does.* In 18 scenes only the reference has the right pose first (11 domes, 7 snowflakes). Both refuse all 18. 16 scenes start only with the reference, 27 only with the proposal.
- *No start that is right today is lost.* 4 are: 2114921, 2114954, 2115304 and housing 2110425. The pose moves by hundredths of a millimetre, and the share of the part in the image falls from 0.751–0.756 to 0.744–0.749, below the limit of 0.75. All four poses are right. 19 starts are gained; in 10 of them the first pose was 2.5 to 4.9 mm off before.

The other two hold with this lamp: the reference has no wrong pose, and no right start becomes a small error (6 small errors become right).

**Decision, 2026-12-24:** the new starts are used all the same. With the lamp of the built-in cell they turn 4 wrong poses into none. What is lost are right starts at the limit of 0.75, which are refused now, and a refusal is the cheap error. The limit stays.

**Against the program before this change** (commit `a6950edb`; the new one also has the rule for the edges that differ) on 600 other scenes per part, first seed 2,116,000, 0.75 to 0.9 in the image: the housing loses and gains no start (592 of 600). The snowflake loses 4 of 341 right starts and gains 4. All 4 lost poses are right. One of the gained ones comes from the rule, the rest from the starts.

**Right at a limit, hundredths of a millimetre decide,** in both directions: 0.75 of the part in the image, or odds of 100 to 1 from one visible end of the snowflake. Such a start is refused or accepted by chance, although its pose is right. Another image from the same place only draws again at the same limit; more of the part in the image moves the start away from it.

**Fewer missing edges do not mean a more accurate pose.** They separate a wrong pose from a right one. Between two right poses, a few hundredths of a millimetre apart, they do not. The median and the 95 % value of the error change by at most 0.006 mm and 0.003° in every row, except the 95 % value of the snowflake at the edge (90 starts, 0.43° to 0.44°). Where the pose changed for the housing at the edge (24 starts), it is 0.018 mm farther from the truth on average, 95 % interval 0.003 to 0.036 mm.

**Poses close to each other are still not compared.** The rule treats poses within 5 mm and 10° as one. With the new starts 835 accepted domes at the edge have such a neighbour more than 1.5 mm or 1° away. In 3 of them the odds between the two are below 100 to 1, and all 3 are right. With the lamp of the built-in cell a finer comparison would only refuse these 3; with other lamps it is needed.

**Other lamps: wrong poses remain.** An independent review ran the new detector (commit `22e58a79`, which is not in the history: the branch was moved to a newer `main` before it was merged) on scenes that were not used before. With the lamp of the built-in cell it accepted 2,173 poses in 2,200 scenes, none of them wrong. The table shows domes with 0.75 to 0.9 in the image, a plane of the right height and other lamps. Their places and sizes were chosen by the reviewer, so the totals are no rate for a real cell. Centres are in the frame of the table; the panel faces down.

| Lamp: centre; size (m) | Scenes | Accepted | Wrong |
|---|---:|---:|---|
| (0.7, 0.18, 1.3); 0.8 × 0.6 | 1,200 | 1,181 | 1: 2911039 (3.65 mm) |
| (−0.7, 0.18, 1.3); 0.8 × 0.6 | 600 | 585 | 2: 2932384 (3.32 mm), 2932427 (3.33 mm) |
| (0.5, 0.5, 1.0); 0.1 × 0.1 | 800 | 784 | 1: 2911103 (3.56 mm) |
| seven others, 0.3 to 1.2 m wide, 0.5 to 1.3 m high | 1,600 | 1,578 | 0 |

- *Without the right pose among the candidates.* In 2911039, 2911103 and 2932384 the cost falls steadily past the true height, so no height there fits better than its neighbours, and the right pose is no candidate.
- *With the right pose among them.* In 2932427 the wrong pose ranks first with 376 missing edges against 379, and the two are too close together to be compared.
- *More starts alone are no remedy.* With a start at each of the 13 heights, scene 2932030 gets a pose 3.25 mm off, which is right today. That holds for the *reference* above too: it has no wrong pose with the lamp of the built-in cell only.
- *The new starts still help.* With the lamp at x = −0.7 a single start gives 11 wrong poses in the 600 scenes, the new ones 2.

**The final test has not run.** Its scenes, from 2,720,000 on, are unused. They are kept for the change that also handles other lamps ([#257](https://github.com/VitalyVorobyev/vision-guidance/issues/257)).

**Time.** CPU time of one start before and with the new starts, median / worst of 200 ordinary scenes, both programs alternating scene by scene, the smallest of three runs on a busy laptop: dome 148 / 196 and 149 / 192 ms, snowflake 186 / 234 and 191 / 223 ms, housing 450 / 557 and 453 / 540 ms. The median grows by 0.6 to 2.9 %.

**Presets.** The log hashes move for `g7_occlusion_reacquire`, `g8_static_guide` and `g8_static_guide_calib_error`: the first pose comes from another start of the same pose, 0.007 to 0.05 mm away. `final_tool_mm` of the last one goes from 1.310 to 1.345 mm. No decision changes.

### Cold start with a wrong support plane

The height of the support plane that the search assumes is 5 mm off. 400 scenes per part, first seed 2,100,000, on which the rules were also chosen. *Old* and *full* are the two programs of the [confirmation](#cold-start-wrong-and-refused-poses-h88-h89) with a changed plane height, so the full one still has a single start near the support plane. *Wrong*, *small error* and *lost* mean the same as there.

| Plane | Part | Old: wrong / refused | Full: wrong / refused | Lost |
|---|---|---:|---:|---:|
| 5 mm too low | dome | 0 / 17 | 0 / 2 | 0 |
| 5 mm too low | snowflake | 3 / 13 | 0 / 5 | 1 |
| 5 mm too low | housing | 7 / 6 | 0 / 0 | 0 |
| 5 mm too high | dome | 6 / 55 | 0 / 0 | 0 |
| 5 mm too high | snowflake | 0 / 13 | 0 / 5 | 0 |
| 5 mm too high | housing | 3 / 2 | 0 / 0 | 0 |

The farthest accepted pose of the full program is 0.76 mm off. It has one small error in each snowflake and each housing row, the largest 2.1° (snowflake, plane too high).

**Limit of use: a plane assumed 8 mm or more too high gives wrong poses.** The starts reach 6 mm above and below the assumed plane. In the review above, with the new starts, the lamp of the built-in cell and 150 domes with 0.75 to 0.9 in the image per height, 3 were wrong at 8 mm too high and 14 at 9 mm. None was at 5 or 7 mm too high, nor at 5, 7 or 9 mm too low; 0 of 150 still allows about 2.5 %, so 7 mm is not shown to be safe.

### Cold start in the closed loop

400 runs of 1.5 s per part with ideal timing and without robot errors, seeds from 2,300,000. The part starts within ±20 mm and ±30° of the station of the preset. Rates with two-sided 95 % Wilson intervals.

| Preset | Runs whose first image was refused, old | The same, full |
|---|---|---|
| `g7_dome_conveyor_wobble` | 16 of 400 [2.5, 6.4] % | 3 of 400 [0.3, 2.2] % |
| `g7_snowflake_turntable_tilt` | 8 of 400 [1.0, 3.9] % | 2 of 400 [0.1, 1.8] % |
| `g7_housing_turntable` | 2 of 400 [0.1, 1.8] % | 0 of 400 [0, 1.0] % |

The table counts the runs in which the detector gave no start on the first camera image, so that the follower held and looked again. These are starts refused now, not lost ones: the full program refused no first image that the old one accepted, for any part.

For the dome more first images are refused than in the ordinary scenes above: 3 of 400 against 2 of 2,000 (one-sided p = 0.035). The likely reason is the start offset of the camera in the preset (14 mm sideways, 25 mm in distance, 6° turned): in the pose of one of the three runs 31 of 40 noise draws were refused with it and 17 of 40 without it. That pose is hard in both cases.

With both programs every run found the part and none stopped (0 of 400 per part, at most 1.0 %). After 1.5 s the estimate was at most 0.49 mm and 0.50° off. A refused first image costs time only: with the full program the last start came after 40 ms, with the old one after 470 ms.

These runs do not show how often a follower stops with real timing and robot errors.

### Presets with the new cold start

`vg-cli regress`, one run per preset, the same on macOS and Linux. All other presets are unchanged. The hashes move for all 14 G7 and G8 presets, because the log has new fields. In 15 values the difference is above the tolerance of 2 %:

| Preset | Value | Before | Now | Reason |
|---|---|---:|---:|---|
| `g7_clutter_classical` | `lock_time_s` | 0.49 | none | refuses to choose between two equal parts |
| | `nees_mean` | 119,712 | none | no estimate; before it was the estimate of the wrong part |
| | `follow_rms_mm`, `follow_p95_mm` | 173.6, 173.8 | 0, 0 | nothing followed; 0 stands for no value |
| | `follow_rms_deg` | 35.8 | 0 | the same |
| | `estimate_rms_mm`, `estimate_rms_deg` | 174.5, 35.9 | 0, 0 | the same |
| | `fov_exit_steps` | 376 | 0 | the robot stays at the survey pose |
| | `understand_latency_s` | 0.485 | 0.513 | seven more poses refined |
| `g7_clutter_proposals` | `lock_time_s` | 0.22 | 0.23 | one more pose refined, one control step later |
| | `follow_rms_mm`, `follow_p95_mm` | 0.577, 1.218 | 0.550, 1.163 | later start of the approach |
| `g7_snowflake_turntable_tilt` | `follow_p95_mm`, `follow_rms_deg` | 0.728, 0.493 | 0.713, 0.481 | first pose refined from another start, 6 µm away |
| `g7_housing_turntable_photometric` | `follow_p95_mm` | 0.360 | 0.343 | the same, 1 µm away |

- **One run each: the small changes are no improvement and no loss.**
- **`g7_clutter_classical` still fails its gate on purpose**, now because no part is followed. It showed a robot that follows the wrong part; it shows a robot that holds and stops after 1 s.
- **The latency of the survey is modelled, not measured:** 4.5 ms per 1,000 hypotheses and 4 ms per refined pose, from an earlier measurement on the development Mac. With more poses refined, each preset with a survey starts later: by 4 ms with proposals (`g7_clutter_learned` too, 1.704 to 1.708 s), by 28 ms with the classical search. The presets without a survey do not model the time of a cold start; there the CPU time above (21 to 48 % more) is what a user sees.

### Cold start on fresh seeds (`H42`)

Result of the [pre-registered test](../../research/honest-robustness-preregistration.md), with the detector of commit `8c5ea21` ("old" above). `vg-cli g7-cold-start <scenario> --trials 200 --base-seed 26700`: placement ±25 mm, any yaw.

| Part | Right | Ambiguous | Confidently wrong |
|---|---:|---:|---:|
| `dome_fixture` | 185 | 15 | 0 |
| `bead_snowflake` | 194 | 6 | 0 |
| `turned_housing` | 198 | 2 | 0 |

Both gates held: no part was confidently wrong (one-sided 95 % bound 1.3 % each), and the housing was right in at least 190 of 200. The 2,000 scenes per part above found the wrong poses of this detector that 200 could not show.

## G7 on a static camera: camera-generic perception (tier B, backlog `C24`)

The G7 perception entry points have `_in` variants taking the assumed `CameraCalibration` explicitly, and `ObjectFollowTask.tool0_se3_controlled` selects the controlled frame (`None` = the eye-in-hand mount, bit-identical to before; golden hashes, preset pins and the regress baseline did not move). `vg-eval/tests/g7_static_camera.rs` (1280 × 960, f = 2200 px, 0.35 m range, 65° elevation, 3 mm / 2° prior): tracker 0.037 mm / 0.017° (dome) and 0.071 mm / 0.021° (turned housing); cold detection 0.378 mm / 0.205° and 0.084 mm / 0.024°.

**Limits at oblique views** (default `ObjectTrackerConfig`, measured by varying the elevation of that test; nothing was changed for them):
- Measured: the tracker holds (dome, 0.35 m) at 75° and 60° (0.33 / 0.24 mm) and 0.5 m / 60° (1.0 mm, over the 0.5 mm bar); at 45° it drifts (7 mm / 4.5°, `Degraded`). Cold detection is exact at 65–75° (0.1–0.4 mm), 0.59 mm at 70° for the dome, and at 60° the dome comes back 3 mm off and `ambiguous`; 45° is 4–12 mm off. At 0.65 m the dome tracker misses the 0.5 mm bar at 70° (0.86 mm) and 60° (1.8 mm) and drifts at 50° (7.8 mm / 5.7°); depth along the view axis is weakly observed at long range.
- `detection_view_samples` selects the occluding contour for the camera position seen from the search-centre hypothesis, once per yaw; at an oblique, long-range view the viewpoint changes across the search box, so off-centre positions score the wrong contour set (a likely cause of the cold-start degradation above; only models with `occluding_contours` are affected).
- `SupportPlaneHint` is a box on a horizontal plane `z = const`, along the axes of the table; at an oblique view its image footprint is a strongly foreshortened quadrilateral, and `region_footprint` (the back-projection of a proposal outline) returns `None` for rays near the horizon (`|d.z| < 1e-9`, `t <= 0`).
- Pixel-scale constants assume wrist-scale imagery (G8 scales the search radii and the detection step with `ObjectTrackerConfig::for_image_scale`; the others stay as they are): `sample_spacing_px` 6 and `max_samples`, `search_radius_px` 20 → `refine_radius_px` 4 (a seed 20 px off a 1280 px image is a different physical error than at 640 px), `min_gradient` and `min_scale_px` 0.35 / `verify_tolerance_px` (no scaling with range or resolution), and `detect_step_m` / `detect_yaw_steps` (a metric grid independent of the pixel footprint of one step, 3 mm is under a pixel at 0.35 m here but several at 1 m).
- `Cam::project` rejects `z <= 1e-4`.
- The follower with a controlled tool frame turns the wrist FOV governor off; nothing yet protects the static camera's view of the object from the arm. G8 (ADR 0018) masks the predicted arm and coasts while the part is hidden; it still does not plan the approach to keep the part in view.

## G7 scene understanding before metric tracking (tier B, ADR 0017)

A cluttered G7 scene runs **Survey → Understand → Detect → Track → Follow**: the run starts at a survey pose 0.55 m above the station, understands the survey frame (which part is the target, and roughly where), delivers the result after its modelled latency, then approaches and runs the ADR 0016 detect → track → follow. The scene (`g7_clutter_*`): the `dome_fixture` target anywhere in a 160 × 90 mm region on a vibrating plate (3° wobble, 2 mm heave), and three distractors on their own 128 mm carrier plates — a **same-geometry twin with a brighter finish** (albedo × 1.5, drawn inside the survey view when it fits), a **0.85-scale dome** and a **bead snowflake**. Plates never overlap (12 mm gap).

**Survey reach.** A straight-down wrist camera reaches about 0.60 m above the station on the UR5e (0.65 m fails IK). At 0.55 m the frame covers about 338 × 254 mm of the support plane; the 600 × 500 mm table would need about 1.08 m. The survey covers the target region and its surroundings, **not the table** (`U2` partial, `F31`).

**Classical baseline (`none`).** The oriented-chamfer detector of ADR 0016 over the whole survey footprint less a 20 mm margin (about ±149 × 107 mm), the same 4 mm / 15° grid (97,200 hypotheses), the best seeds refined by the model tracker and the same verdict on the odds between poses. Modelled latency 0.52 s (`UnderstandCost`: 4.5 ms per 1000 hypotheses + 4 ms per refined hypothesis, calibrated on the development Mac to the detector of commit `8c5ea21`, which took 463–470 ms per frame on one thread).

**Simulated proposals.** Truth-derived boxes per instance (centre noise 6 px, inflation 15 %, label = instance label, latency 0.15 s, provenance `truth_perturbed_sim` / `n/a`), searched in their central half: about 9,500 hypotheses, modelled latency 0.217 s. **A labelled simulated proposer is an identity oracle by construction**: these rows say what a proposer of the stated miss / confusion / noise would buy, nothing about whether any model reaches it.

`vg-cli g7-scene-study --scenes 200 --threads 1` (scenes 9100–9299 of `g7_clutter_classical`, one survey frame each, every arm on the same frame; right = within 5 mm / 5° of the target modulo symmetry, the survey frame's accuracy at 0.55 m; Wilson 95 % intervals; pose error Student-t 95 % CIs; paired exact sign test on found-correct against the classical arm). Tier B, release, aarch64-macos, 2026-12-23. The [confirmation](#cold-start-result-of-the-confirmation) measures the classical search on 600 other scenes with the same outcome.

**With the twin** (193/200 scenes have the twin inside the searched area):

| Arm | Found correct (95 % CI) | Wrong object | Ambiguous | Not found | Pose error of correct, mm / ° | Modelled latency s | vs classical (wins/losses, p) |
|---|---|---:|---:|---:|---|---:|---|
| classical (no proposals) | 9/200 [2.4, 8.3] % | 0 | 191 | 0 | 0.81 [0.51, 1.12] / 1.43 [1.24, 1.62] | 0.518 | — |
| sim nominal | 198/200 [96.4, 99.7] % | 0 | 2 | 0 | 0.96 [0.89, 1.02] / 1.32 [1.26, 1.37] | 0.217 | 189/0, p < 0.001 |
| sim miss 10 % | 179/200 [84.5, 93.0] % | 0 | 1 | 20 | 0.94 [0.88, 1.01] / 1.33 [1.28, 1.39] | 0.210 | 171/1, p < 0.001 |
| sim miss 30 % | 129/200 [57.7, 70.8] % | 0 | 1 | 70 | 0.94 [0.86, 1.02] / 1.35 [1.28, 1.41] | 0.193 | 123/3, p < 0.001 |
| sim confusion 10 % | 176/200 [82.8, 91.8] % | 0 | 4 | 20 | 0.95 [0.88, 1.02] / 1.31 [1.26, 1.37] | 0.210 | 167/0, p < 0.001 |
| sim confusion 30 % | 137/200 [61.8, 74.5] % | 2 | 16 | 45 | 0.94 [0.86, 1.02] / 1.29 [1.23, 1.36] | 0.202 | 130/2, p < 0.001 |
| sim centre noise 20 px | 200/200 [98.1, 100.0] % | 0 | 0 | 0 | 0.95 [0.89, 1.01] / 1.33 [1.28, 1.38] | 0.218 | 191/0, p < 0.001 |
| sim centre noise 40 px | 196/200 [95.0, 99.2] % | 0 | 4 | 0 | 0.96 [0.89, 1.03] / 1.33 [1.27, 1.39] | 0.223 | 187/0, p < 0.001 |

No arm accepts a wrong pose of the right part. One-sided 95 % upper bound of a rate of 0 in 200: 1.3 %.

**Control: twins dropped** (`--drop-twins`, same scenes, the 0.85-scale dome and the snowflake remain):

| Arm | Found correct (95 % CI) | Wrong object | Ambiguous | Not found | Pose error of correct, mm / ° | Modelled latency s | vs classical (wins/losses, p) |
|---|---|---:|---:|---:|---|---:|---|
| classical (no proposals) | 197/200 [95.7, 99.5] % | 0 | 3 | 0 | 1.10 [1.04, 1.17] / 1.37 [1.30, 1.43] | 0.529 | — |
| sim nominal | 200/200 [98.1, 100.0] % | 0 | 0 | 0 | 1.08 [1.02, 1.14] / 1.35 [1.29, 1.41] | 0.217 | 3/0, p = 0.250 |
| sim miss 10 % | 178/200 [83.9, 92.6] % | 0 | 2 | 20 | 1.08 [1.01, 1.14] / 1.36 [1.30, 1.43] | 0.210 | 3/22, p < 0.001 |
| sim miss 30 % | 128/200 [57.1, 70.3] % | 0 | 2 | 70 | 1.10 [1.02, 1.18] / 1.38 [1.31, 1.46] | 0.193 | 1/70, p < 0.001 |
| sim confusion 10 % | 178/200 [83.9, 92.6] % | 0 | 0 | 22 | 1.08 [1.01, 1.14] / 1.35 [1.28, 1.41] | 0.210 | 3/22, p < 0.001 |
| sim confusion 30 % | 141/200 [63.8, 76.4] % | 0 | 12 | 47 | 1.08 [1.00, 1.15] / 1.34 [1.27, 1.41] | 0.200 | 2/58, p < 0.001 |
| sim centre noise 20 px | 200/200 [98.1, 100.0] % | 0 | 0 | 0 | 1.09 [1.03, 1.16] / 1.36 [1.30, 1.42] | 0.218 | 3/0, p = 0.250 |
| sim centre noise 40 px | 196/200 [95.0, 99.2] % | 0 | 4 | 0 | 1.08 [1.01, 1.14] / 1.34 [1.28, 1.40] | 0.223 | 3/4, p = 1.000 |

What it shows:

- **The classical search fails on identity, not on clutter.** Without a twin it is right on 197/200. With a twin of another finish in view it does not choose: 191/200 are ambiguous, none is the wrong object. The edges of the CAD model cannot tell two parts of the same geometry apart, and more hypotheses would not help; an appearance check after the pose does (`U4`, `F30`, the identity study below). That check is the baseline a learned proposer must beat.
- **Without a twin, proposals buy speed, not correctness**: 200 vs 197 right (p = 0.25), modelled latency 0.217 vs 0.529 s. An **imperfect** proposer is *worse* than the classical search there (miss 10 %: 178 vs 197, p < 0.001), because a missed or mislabelled target is never searched: the stage has no classical fallback when every proposal fails (a design choice, listed as an open question).
- **Pose error is unchanged by proposals**: the same refinement measures (1.08 vs 1.10 mm in the control; the with-twin classical 0.81 mm is n = 9). The pose error of the survey frame (about 1 mm / 1.4° at 0.55 m) is what the approach starts from; the tracker refines it to the ADR 0016 numbers once close.
- **Frozen replay.** `assets/proposals/g7_clutter_sim.json` (scenes 9100–9102, written by `g7-scene-export --simulated-proposals`) replays to exactly the simulated source on those frames (test `frozen_replay_matches_the_simulated_source_it_was_written_from`); a frame with no entry gets no proposals.

**Showcases** (preset seed 776, release, `vg-cli regress`): `g7_clutter_proposals` — the labelled proposal skips the twin, found correct (0.75 mm / 0.76° from the survey frame), result and lock-on at 0.23 s, follow RMS at the workpiece 0.55 mm / 0.17° (p95 1.16 mm), estimate 0.21 mm / 0.16°, gate pass. `g7_clutter_classical` — the classical search finds the target and its brighter twin, refuses to choose (`second_part`), and the robot holds and stops after 1 s, gate **fails by design**.

**Caveats.** Tier B: the image is drawn from the same simplified models the detector matches. The simulated proposer is truth-derived. `UnderstandCost` is calibrated on one machine. The survey covers 34 × 25 cm, not the table. One survey attempt; re-surveys (`survey_attempts`) re-render the same static scene and change only the noise.

## G7 scene identity: classical appearance check vs a real learned proposer (tier B, `F29`, `F30`)

Pre-registered study: [`docs/research/g7-scene-identity-study.md`](../../research/g7-scene-identity-study.md) (design and gate committed before the held-out run). 400 scenes per condition from seed 9100 of `g7_clutter_classical`, dev = even, held-out = odd (200). Both remedies get the same operator input, one teach image of the target alone.

- **Appearance check (`F30`)** — `vg_perception::appearance`: after the classical pose, per material the eroded region's mean intensity, interquartile spread and mean gradient against the teach image (log-ratio bounds 0.25 / 0.5 / 0.45, chosen on dev). Rejected poses are dropped before the ranking and ambiguity gap. Off by default (`SceneSpec.appearance`); modelled cost 2 ms per refined candidate (+24 ms per survey).
- **Learned proposer (`F29`)** — `vg-ml-export-g7`: SAM 2.1 Hiera tiny instances (12 × 9 point grid), one-shot identity against the teach instance with DINOv3 ViT-S/16 or PE-Core-S/16, and an intensity-statistics control; target label for the best instance and any within 0.05; boxes; CPU float32; frozen held-out files in `assets/proposals/g7_identity/`.

Held-out, found correct of 200 (`vg-cli g7-scene-study --design identity --split heldout --threads 1`, release, 2026-12-08, with the detector of commit `8c5ea21`; the present one took the wrong object in none of the 200 scenes of the study above):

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

## G7 mesh renderer (tier B, `vg_sim::mesh_render`)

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

## G7 photometric mesh renderer (tier B, `Shading::Photometric` on meshes, ADR 0014 addendum)

*NEES in the tables of 2026-12-09 and 2026-12-10: measured with the earlier scoring, which counts every control step, not [each camera frame once](#nees-once-per-camera-frame-2026-12-22-tier-b).*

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

**Re-run with the part's offset hidden from the run** (`H35`, release, 2026-12-23, same command, seeds and placements). In the runs above the detector's search was centred on the true start pose. Here it is centred on the taught station, and the part's offset from it is unknown to the run. The NEES counts [each camera frame once](#nees-once-per-camera-frame-2026-12-22-tier-b).

| Arm | Pass | Follow RMS mean [95 % CI] (mm) | Estimate RMS (mm / deg) | NEES | Lost after lock-on | Unscored | Jerk (rad/s³) |
|---|---:|---:|---:|---:|---:|---:|---:|
| `lit` | 12/12 | 0.232 [0.218, 0.247] | 0.158 / 0.057 | 0.323 | 0/3588 | 0/12 | 86.0 |
| `photometric` | 12/12 | 0.222 [0.202, 0.242] | 0.112 / 0.079 | 0.272 | 0/3545 | 0/12 | 139.3 |
| `lit_lens_psf` | 12/12 | 0.211 [0.197, 0.224] | 0.141 / 0.088 | 0.429 | 0/3588 | 0/12 | 86.1 |
| `lit_photometric_noise` | 12/12 | 0.231 [0.217, 0.244] | 0.158 / 0.057 | 0.322 | 0/3588 | 0/12 | 84.7 |
| `lit_lens_psf_photometric_noise` | 12/12 | 0.211 [0.198, 0.225] | 0.141 / 0.088 | 0.429 | 0/3588 | 0/12 | 84.8 |

Paired, position estimate RMS: `photometric` lower than lit in 12/12 (p = 0.0005, +0.046 mm [+0.043, +0.048]); `lit_lens_psf` lower than lit in 12/12 (+0.017 mm [+0.015, +0.020]) and higher than photometric in 12/12 (−0.028 mm [−0.032, −0.025]); the noise arm against lit 6/12 (p = 1.0). Rotation: `lit_lens_psf` and `photometric` higher than lit in 12/12. Follow error of `photometric` against lit: 9/12 (p = 0.146), no difference shown.

- **Every ranking above holds. The share of the lens blur is smaller:** it accounts for 0.017 of the 0.046 mm position gap, about a third and not half. The blur model changed between the two runs (next point), so this is not a better measurement of the same thing. The rest (0.028 mm) stays unexplained.
- **Not from the scoring:** the first run of this table, on 2026-12-22, gave `lit_lens_psf` 0.137 mm / 0.093° and `photometric` 0.113 mm; `lit` had the same errors. Between the two runs `calib-light` replaced its lens blur model: out of focus the new one blurs less (0.68 instead of 0.80 px at 0.35 m, calculated). It is the only change found that reaches a `lit` arm with lens blur. No run isolated it. For `photometric` the corrected light physics and the exposure changed as well ([rendering-and-replay.md](rendering-and-replay.md)).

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

## Dome fixture workpiece asset

[`dome_fixture`](../../../assets/workpieces/dome_fixture/README.md) provides photo-derived nominal geometry, a Blender scene, a GLB mesh, and metre-scale landmarks. `scripts/build_workpiece_models.py` derives its simplified tracking model (`model.json`, 992 triangles, exact 4-fold symmetry) used by G7. The physical scale is unverified.

## Bead snowflake workpiece asset

The [bead snowflake model](../../../assets/workpieces/bead_snowflake/bead_snowflake.blend) reproduces the 180-bead layout from two photographs, including the two-bead tip that can resolve the otherwise near-60° yaw ambiguity. It includes a [GLB mesh](../../../assets/workpieces/bead_snowflake/bead_snowflake.glb) and [object-frame landmarks](../../../assets/workpieces/bead_snowflake/landmarks.json) in metres for offline scene authoring and pose experiments. `scripts/build_workpiece_models.py` derives its simplified tracking model (`model.json`, 3,056 triangles, near-6-fold symmetry broken by the two-bead tip) used by G7. The 5 mm bead pitch, 4.5 mm thickness, and underside profile are provisional. Regenerate the asset with `blender -b --python-exit-code 1 --python assets/workpieces/bead_snowflake/build.py`.

## Local workpieces (G7, not committed)

A G7 workpiece is a built-in asset (`dome_fixture`, `bead_snowflake`, `turned_housing`, compiled in) or a *local* slug (`[a-z0-9_-]+`, `vg_core::WorkpieceRef`; on the wire the same plain string). Local models live outside git, by convention in the ignored `assets/privatepieces/` (CI fails if anything under it is tracked), one directory per part: `<dir>/<slug>/model.json` (schema `vg-object-model/1`, the same as the built-ins, `object_id` equal to `<slug>`) and optionally `<dir>/<slug>/<slug>.glb` for display. `vg_core::WorkpieceLibrary` resolves a slug, loads a local model on first use and keeps it for the library's lifetime (restart the server after editing a model). Point the server or CLI at the directory with `--workpiece-dir` or `VG_LOCAL_WORKPIECES_DIR` ([`crates/vg-cli/README.md`](../../../crates/vg-cli/README.md)), then pick the part in the Studio editor (Scene → 3D Workpiece) or pass `--asset <slug>` / `RunRequest.asset`; any `g7_*` showcase runs with it. Without a GLB the Studio draws the tracking edges.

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

## NEES once per camera frame (2026-12-22, tier B)

The mean NEES and the coverage of the filter counted every control step of the steady window. Between two frames the filter only predicts, so these steps repeat one measurement. Both now count each camera frame once, at the first control step that uses it. The joint coverage in the log's summary also compared this 6-DoF value with the limit for two degrees of freedom (5.991 instead of 12.592). One run per preset (release, preset seeds, `vg-cli regress`); follow and estimate errors do not change:

| Scenario | Mean NEES before | now | Joint 95 % coverage in the summary before | now | Frames |
|---|---:|---:|---:|---:|---:|
| `g7_dome_conveyor_wobble` | 0.544 | 0.813 | 100 % | 100 % | 240 |
| `g7_snowflake_turntable_tilt` | 5.160 | 7.657 | 1.3 % | 99.6 % | 240 |
| `g7_occlusion_reacquire` | 1.063 | 1.586 | 99.1 % | 100 % | 147 |
| `g7_dome_fast_motion` | 1.142 | 1.694 | 90.0 % | 100 % | 60 |
| `g7_clutter_proposals` | 0.722 | 1.050 | 69.4 % | 100 % | 54 |
| `g7_clutter_learned` | 1.104 | 1.577 | 62.5 % | 100 % | 39 |
| `g7_clutter_classical` (with the earlier detector, which followed the wrong part) | 87 411 | 119 712 | 0 % | 0 % | 46 |
| `g7_housing_turntable` | 0.222 | 0.325 | 100 % | 100 % | 240 |
| `g7_housing_turntable_photometric` | 0.184 | 0.265 | 100 % | 100 % | 240 |

- The value belongs to the prediction that the controller uses at that step, not to the state at the capture time.
- The mean rises by about half because the value falls from step to step after a frame (dome: 0.82, 0.55, 0.37), while the covariance of the prediction grows.
- **One run does not show whether the covariance is right.** The position errors of neighbouring frames are strongly correlated (0.91 to 0.99 per axis for the dome, the snowflake and `g8_static_guide`), so a run holds few independent errors, whatever its number of frames. A coverage of 100 % or a mean above 6 in one run is no evidence either way. That takes many seeds, as in the study with latency and robot errors above.
- The study tables above say which scoring they use.
- **Yaw and progress are absent** from the log of an object-follow run. They were 0 and the elapsed time.
