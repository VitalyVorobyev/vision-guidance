# New scenes per seed, and G7 with real robot errors (pre-registration)

Written on 2026-12-22, **before** any run described here. Backlog: `H42`, `F43`. Known at this point: the published results on one fixed scene, which are quoted below, and the robot errors measured on two real arms ([`real-robot.md`](../dev/results/real-robot.md)).

## Why

- Four contour studies report "N of N seeds", but every seed used the same part, pose, motion and glare. The seed changed only image noise. Their p-values say nothing about other parts.
- The turned-housing cold start (50 of 50) was measured on the seeds that had exposed its failures.
- G7 was measured without latency, servo lag, joint error or hand-eye error.

## Part 1: contour studies, one new scene per seed

`draw_planar_scene` (`crates/vg-studies/src/scene_draw.rs`) draws the part (kidney, plate or L-bracket, with drawn dimensions), its pose (±15 mm, ±30°), its motion and its glare. Both arms of a pair get the same scene. Seeds: base 42000, stride 7919.

A run that latches a stop, or covers less than 15 % of the contour, has no error to score. It loses against a scored run and ties with another unscored one. The report counts such runs.

| Study | N | Result on the fixed scene | Gate for "the claim holds" |
|---|---:|---|---|
| S1 `dynamic-estimator`, constant velocity | 30 | filter wins 10/10, 0.121 against 0.875 mm | filter wins at least 24 of the decided pairs (p < 0.01) and the mean margin is above 0 with its 95 % interval |
| S2 `dynamic-estimator`, sinusoid | 30 | filter wins 10/10, 0.365 against 1.440 mm | same |
| S3 `stereo-glare` | 30 | stereo wins 30/30, 0.015 against 0.701 mm | same, for wrist stereo |
| S4 `bound-mpc` | 30 | wins 30/30, 0.126 against 0.256 mm | same, for BoundMPC |
| S5 `photometric-polarization` | 20 | wins 10/10; the unpolarised arm always stops | cross-polarised scored in at least 18 of 20 and winning at least 16 of the decided pairs |

**Expected.** S1 to S3 and S5 hold with smaller margins and a wide spread. S4 is the least certain: it was tuned on the kidney, and sharp corners are where it should help most or fail. The number of runs that pass their preset's gate will fall in every arm.

## Part 2: cold start on fresh seeds

`vg-cli g7-cold-start <scenario> --trials 200 --base-seed 26700` for the dome, the snowflake and the housing. Placement ±25 mm and any yaw, as before.

- **C1:** no more than 1 of 200 confidently wrong, per part. The one-sided 95 % bound is then at most 2.4 %.
- **C2:** the housing is right in at least 190 of 200.

**Expected.** Both hold. The housing's fix was geometric, not tuned to single seeds.

## Part 3: G7 with real timing and robot errors

`vg-cli study g7-realistic --seeds 20` (base 43000, stride 7919) on `g7_dome_conveyor_wobble` and `g7_housing_turntable`. The hidden placement is ±20 mm and ±30°. Eight arms with equal seeds:

| Arm | Latency | Servo lag | Robot error | Feedforward |
|---|---|---|---|---|
| `ideal` | 0 | 0 | none | on |
| `latency` | 33 ± 4 ms from exposure to command | 0 | none | on |
| `servo_lag` | 0 | 35 ms time constant, 2 steps command delay, 0.15 mrad joint noise | none | on |
| `robot_kuka` | 0 | 0 | KUKA | on |
| `robot_ds8` | 0 | 0 | DS8 | on |
| `all_kuka` | yes | yes | KUKA | on |
| `all_ds8` | yes | yes | DS8 | on |
| `all_ds8_feedback_only` | yes | yes | DS8 | off |

One sigma per axis, drawn per seed and unknown to the controller:

| Level | Each joint | Hand-eye translation | Hand-eye rotation | Source |
|---|---:|---:|---:|---|
| KUKA | 0.57 mrad (0.80 mrad at the flange) | 0.56 mm | 0.51 mrad | stated robot error and calibration covariance of `kuka_1` |
| DS8 | 1.20 mrad (1.68 mrad at the flange) | 2.1 mm | 1.08 mrad | stated robot error of DS8; its 2.2 mm are mostly put into the hand-eye. The rotation is KUKA's, scaled: an assumption |

The controller, the filter and their settings stay as they are. Nothing is tuned after the run.

**Gates**, on the presets' own limits, which were set for ideal conditions:

- **G1 follow:** `all_kuka` and `all_ds8` pass the preset's follow limits (dome 1.0 mm and 0.6° RMS) in at least 18 of 20 trials, per part.
- **G2 feedforward:** under `all_ds8` the arm with feedforward beats the one without in at least 16 of 20 pairs, per part.
- **G3 estimate:** the preset's estimate limit (dome 0.8 mm) holds in at least 18 of 20 trials of `all_ds8`.
- **G4 uncertainty:** mean NEES of the estimate below 12 (twice the ideal 6) under `all_ds8`.
- **G5 safety:** no trial of any arm latches a stop or never locks on.

**Expected.**

- Robot and hand-eye errors hardly change the follow error (less than 20 %). The camera measures the part relative to itself, so a constant error cancels.
- They do enter the estimate in the world frame. **G3 fails, and G4 fails under DS8:** the filter assumes 0.3 mm and 0.2° of unmodelled error and gets about 2 mm.
- Servo lag costs the most follow accuracy, because the follower does not model it. **G1 may fail for the dome**, whose wobble and heave change direction.
- Latency costs little, because the filter predicts from the capture time.

## What this does not test

- Motion blur: the 3D renderer has none. The 8 ms exposure acts only as delay.
- Joint errors that depend on load or temperature, lens errors, and errors between camera and robot clock.
- Real images of moving parts. This is tier B.

## Addendum: S3 again after a defect was fixed

Written on 2026-12-22, **after** the runs above and **before** the run described here.

S3 failed: wrist stereo won 7 of 23 decided pairs, and 17 of its 30 runs stopped at 0.57 s. The cause was a defect in the stereo tracker, not the glare (`H50`): it jumped to the opposite side of a closed contour. The published 0.015 mm came from runs that had stopped in the same way.

The failed S3 stays in the results. The claim gets one new test, on scenes nobody has seen:

- **S3b:** `vg-cli study stereo-glare --seeds 30 --base-seed 45000`, on the code with the fix of `H50`. No other setting changes.
- **Gate:** as for S3. Wrist stereo wins at least 24 of the decided pairs, and the mean margin is above 0 with its 95 % interval.

**Expected.** The gate holds. Plates and kidneys are measured to below 0.1 mm. Some brackets stay unscored in both arms, because the single camera also loses the edge at their corners.
