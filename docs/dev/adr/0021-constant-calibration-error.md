# ADR 0021: Report a constant calibration error beside the filter, not inside it

Status: accepted (2026-12-23). Details: [appendix](0021-appendix.md).

## Context

With DS8 errors the part is 3.7 mm off in the robot frame, and the mean NEES of the pose filter is 23 to 26 instead of 6 with latency and lag, and 69 to 80 with ideal timing (`F46`). The joint calibration covariance is unused (`F51`), and the moving-part tracker states its covariance about the wrong point (`F35`).

## Error model

| Error | Varies with | Carried by |
|---|---|---|
| Hand-eye, rig, external camera, intrinsics, laser plane | nothing during a run | calibration covariance |
| Robot pose (joint zeros, kinematics) | robot pose, nearly constant while following | 6×6 flange covariance or `J Σq Jᵀ` |
| Image noise, joint noise | frame | measurement covariance |

`Se3CvFilter` declares 0.3 mm and 0.2° for the first two, as noise that is new in every frame. The declared size, too small for DS8, is the main cause: the estimate is off by 3.7 mm where the filter states 0.3 to 0.7 mm per axis. Latency hides part of it. A linear model of the filter predicts this: all eight measured NEES values of the study are inside its 95 % range ([table and limits of the argument](0021-appendix.md#why-nees-is-23-to-26)). The two arms share their random draws, so they are not independent evidence.

## Decision

1. **The filter estimates from per-frame noise only.**
2. **The calibration part is added once, at the output:** `Σ_abs = Σ_filter + H Σ_cal Hᵀ + G Σ_robot Gᵀ`, with `H` and `G` at the last fused capture.
3. **Both parts are reported, never only the sum.**
4. **`Σ_cal` is one labelled matrix over all calibrated parameters, with their correlations.** Single sigmas become a diagonal matrix. If any source has no uncertainty, `Σ_abs` is missing (`H72`). `assumed_exact` is the only exception ([below](#parameters-taken-as-exact)).
5. **0.3 mm and 0.2° stand for these same errors.** They stay through step 3 and go in step 4. The one real frame noise they cover is joint noise. It gets its own declared value, one standard deviation, new in every image: 0.15 mrad in the study's latency arms, or 0.10 mm and 0.012° at the part.

**Which part to use.** `Σ_filter` is enough only if all of these hold:

- the wrist camera measures the part,
- the goal is a pose of that same camera relative to the part,
- the error, in robot axes, does not change over the filter's memory.

It is not enough for a tool or gripper on the flange, or for the part's pose in the robot frame. An intrinsics error does not cancel either, unless the goal was taught with the same camera at the same place in the image.

**Limit.** This holds for wrist-camera filters with a memory (1 / gain) of at most 3 frames. Today it is at most 1.8 frames, after step 4 it is 1.2. With 7 frames and a camera turning at 60°/s, a Schmidt-Kalman filter gives the better absolute pose (3.2 against 3.9 mm), output addition the better following (0.3 against 1.8 mm). That case needs a new decision. A static camera has no such limit.

### Parameters taken as exact

A calibration often holds a parameter fixed, such as `k3`. Its uncertainty is then not known. An evaluation may still take it as exact, within these limits:

- **Single names only** (`wrist_camera.k3`), no patterns and no whole blocks. A name that does not exist, or that has a stated uncertainty, is an error.
- **Every result repeats the list**: log, study table and report. It says "conditional on `k3`", not "calibrated". A stated sigma of exactly zero is repeated in the same way.
- **Never by default.** The import only reports what the calibration held fixed. Whoever evaluates accepts it by name. The gate presets list the distortion terms, because their simulated truth has the assumed distortion.
- **Checked against the simulated truth.** A parameter that counts as exact, from the list or by a stated zero, must not have a simulated error. The same holds for the robot.
- The cell file carries the list as the optional field `uncertainty.assumed_exact`.

The height of the table has a sigma, but no source yet: `Σ_abs` neither contains it nor reports it as missing (`F51`, step 5).

The frame of a camera rig is defined by its first camera. That camera's rig pose is exact by definition and needs no entry.

## What each path does

| Path | Calibration sigma today | With the labelled covariance |
|---|---|---|
| Moving part, wrist camera | 0.3 mm / 0.2° in gain, outlier gate and re-lock: **moves the robot** | leaves the filter in step 4, then only reported |
| Laser seam | both hand-eye sigmas in `pos_sigma_mm`; tracking **holds, then stops** above 5 mm | limit still tests the total, now `H Σ Hᵀ` at the seam, because the torch sits on the flange |
| Stereo edge | total variance of both eyes decides valid or ambiguous (**holds, then stops**), how far the plane height moves and whether it counts as confirmed | variance of the difference between the eyes. The shared hand-eye error cancels; baseline and vergence do not and stay. The stricter test changes measurements too |
| Edge tracker, simulated edge, part pose | own field; the contour estimator uses only the measurement part, the part pose's is read by nobody | filled by propagation; motion unchanged |
| Static camera | added at the output, scored only | same shared function |

No path turns a sigma into a speed limit.

With the stored DS8 sigmas the laser path declares 64 mm (8.9 mm without the common scale), so the robot would never follow. The joint matrix does not help (57 and 7.8 mm). The limit is not raised: such a cell needs a calibration of camera to torch. The same sigmas switch the stereo test off: edges tens of millimetres apart agree.

## What is reported for DS8

One sigma per axis for a part in the robot base, from the exported hand-eye covariance alone, 0.32 to 0.45 m from the camera:

| | As exported | Without common scale |
|---|---:|---:|
| DS8 | 33 mm, 0.64° | 4.5 mm, 0.09° |
| KUKA | 0.6 mm, 0.03° | 0.3 mm, 0.02° |

The small errors in [real-robot.md](../results/real-robot.md) hold **relative to the calibration board**, where hand-eye and board errors cancel (correlation 0.98). No measurement tells which DS8 value is right for the robot base. We report what the file states, not rescaled.

**Why DS8 looks too cautious** (exploratory). `calibration-rs` multiplies the whole covariance by one factor, 53. Without it and with a correlated robot covariance the held-out NEES is 1.01. With the calibration covariance set to **zero** it is 1.09, so the check says almost nothing about the calibration part. The robot covariance is scored on the corrections it was made from. An excess in the camera parameters is consistent with the numbers, not proven.

## Designs compared

| | A. Add at the output | B. Schmidt-Kalman | C. Bias states | D. More filter noise |
|---|---|---|---|---|
| Controller sees | same estimate | the same with a short memory | estimate shifted by a guess | slower estimate |
| Bias observable | not needed | not needed | **no**, while camera and part keep their relative pose | no |
| Cost | two 6×6 products | cross-covariance | 6 to 12 states | none |
| Sigma half / double | position NEES 8.6 to 12 / 0.75 (ideal 3) | same | motion leaks into the bias | changes the gain |

A is chosen: B gives the same result at a higher cost. C needs deliberate camera motion, which is calibration (`F64`).

## Checks

**Deterministic**, in CI:

- **T1.** Perturb the real workcell chain by each parameter and compare the reported `C = Σ_abs − Σ_filter` with `J Σ Jᵀ`. All 36 entries must agree within 0.1 % of `√(Cᵢᵢ Cⱼⱼ)`. `Σ` is **one** joint matrix over hand-eye, rig, external camera and intrinsics, read from a labelled file, with unequal sigmas and correlations inside and between the sources; the robot term is added to it. Each source gives at least a tenth of the variance. The camera is rotated and has turned 30° since the capture, and the part is off the axis. Step 5 adds the laser plane.
- **T2.** The noise given to the filter equals the tracker covariance about the object origin plus the declared joint noise, for all three sources of a pose: wrist tracking, survey and static camera.
- **T3.** Any missing source makes `Σ_abs` missing.
- **T4** (step 4). The position and rotation sigmas of `Σ_filter` agree with a reference within 1 %, **in both directions**, at the update and after predictions of 10, 20, 30 and 40 ms. The reference is a separate computation from the noise of T2 and the filter's process noise. The gate does not see a rotation sigma that is too large.
- **T5.** Between two frames no reported sigma shrinks, with and without latency. It runs on `Σ_filter` now and also on `Σ_abs` from step 3 on.

**Statistical** (tier B, 60 new scenes per cell, 120 for N5): mean NEES of a run, with a 95 % bootstrap interval over **seeds**.

**Scored steps:** the first control step after a camera frame has arrived, once per frame, in the steady window. A frame that the filter rejects is scored too. Scored is the pose the controller uses at that step, so with ideal timing the frame is 0 ms old, with latency 30 or 40 ms ([one frame per run can be older](0021-appendix.md#baseline-on-the-old-filter)). Later steps of the same frame only predict and are not scored. The static camera is scored once per run, at the last frame that shows the part. The mean NEES of every study and preset with a moving 3D part counts the same steps.

**Undecided cells.** A run is missing if the controller stopped, there is no score, or fewer than 90 % of the camera frames in the steady window were scored. A check with a missing run cannot pass. It **fails** if its interval is above the upper limit even when every missing run counts as 0: a NEES is never negative, so the missing runs cannot help. Otherwise it is undecided. The window counts up to the planned end of the run, so lost images count as missing. The window starts after the lock, so it must also hold at least 80 % of the frames of a run that locks on its first image: 192 of 240 in every wrist-camera cell. The pilot's runs have 239 or 240. Without this rule a run whose images end early passes as a normal one: 15 of 240 frames gave a NEES of 0.25. The report gives the smallest share of each cell.

Inside [1.2, 5.0] the declared variance is at most about 1.7 times too small and 2.5 times too large.

| Gate | Accepted | Expected |
|---|---|---|
| N1 KUKA and DS8, both parts, ideal timing | position interval inside [1.2, 5.0] | 2.8, 3.0 |
| N2 same with latency and lag | as N1 | 2.0, 2.9 |
| N3 N1 scored with half and double sigma | must fail | 8.6 to 12, 0.75 |
| N4 rotation: hand-eye 5 mrad, 0.5 mm, 0.45 m | position as N1; 6 values, upper end ≤ 7 | 2.9; 4.4 |
| N5 correlated: hand-eye 5 mrad **about the part**, 0.6 mm, 120 scenes | as N4 | 2.7; 5.4 |
| N6 static camera, occluded preset | position as N1 | 3.2 |
| N7 follow error, step 4 against step 3, paired | upper end ≤ +0.02 mm, +0.02° | not known |
| N8 safety, step 4 against step 3 | no new stop, lost lock, rejected frame or changed verdict | |
| N9 cells of N1, N4 and N5, **without the drawn error**, on `Σ_filter` alone | upper end: position ≤ 5.0, 6 values ≤ 7 | 0.4, 0.5; 2.4, 0.8 |

N5 tests `F51`: scored with single sigmas it must fail (expected 1.0). The DS8 matrix itself could not show that at this distance (2.8 against 3.0).

**Why N9.** A large calibration covariance also covers an error that nobody declared. A constant error of 0.5 mm from another source passes each cell of N1 in 98 % or more of the simulated studies. The study knows the error it has drawn, takes it out, and scores the rest on the filter's covariance alone. There 0.5 mm gives 5.4, 0.7 mm gives 10 and 0.3 mm gives 2.2. The smallest rotation it finds is about 0.25°, through the 6 values.

N9 depends on T2. If the 0.3 mm and 0.2° stay in the filter, 0.5 mm gives only 2.5 and is not found; the smallest errors found are then about 0.7 mm and 0.5°. The old filter hides more still, about 1 mm.

**What the gate cannot find:**

- a constant error below about 0.5 mm or 0.25° that comes from neither calibration nor robot. It stays below the limits of N9;
- such an error of any size on a part or motion that the cells do not contain, such as the snowflake (`H82`, [below](#consequences));
- a rotation sigma that is too large. A filter with 1° or even 10° of extra rotation sigma passes N1 to N5 and N9 as often as the right one (99 %). A lower limit on the six values would not be sharp, because the floors are wider than the tracker's real error. T4 finds it;
- a covariance that is right at the scored step and wrong at the steps between two frames. T4 will find it from step 4 on. T5 finds only a sigma that shrinks, not one that stays constant;
- a wrong model of an error that is not drawn: intrinsics, laser plane, rig.

**Probability that a right implementation passes N1 to N6 and N9:** about 98 % (simulated, with the tracker covariance and remaining errors of today's runs). N7 and N8 are not in it, and neither is a run that never finds the part (`H88`) or locks onto a wrong pose (`H89`): the baseline had both ([appendix](0021-appendix.md#baseline-on-the-old-filter)), and one such run leaves a gate undecided or failed ([order](#order-and-seeds)). The chances that single checks fail add up to 1.9 %, whether they are independent or not: N6 0.9 %, the four cells of N2 0.7 %, N1 0.1 %, N4 and N5 0.1 %, N3 and N9 below 0.1 %.

| Planted fault | Caught by | Passes N1, N2, N4, N5 at most (simulated) |
|---|---|---:|
| Hand-eye rotation or lever arm missing | T1, N4, N5 | 0 % |
| Sign of `r × t`; camera axes not rotated | T1, N4 (6 values) | 0 % |
| Order of `r` and `t`; degrees for radians | T1, N4, N5 | 0 % |
| Correlations inside the hand-eye dropped | T1, N5 | 0 % |
| Correlation between sources dropped | **T1 only** | not simulated |
| Rig inverse missing | **T1 only** | not simulated |
| Rotation transposed | T1, N4 | 8 % |
| Robot term with the camera's `R` and `t` | **T1 only** | not simulated |
| Intrinsics block wrong or missing | **T1 only** | not simulated |
| Sigma half or double | N1 | 0 % |
| Robot term missing | **T1 only** | 59 % |
| Position-rotation blocks dropped | **T1 only** | 70 % |
| Calibration added twice | T1, N2 | 4 % |
| Pose of now instead of the capture | **T1 only** | not simulated |
| `F35` not fixed | T2, sometimes N2 | 23 % |
| 0.3 mm / 0.2° kept | **T2 only** | 88 % |
| Rotation sigma too large by 1° or 10° | **T4 only** | 99 % |
| Missing uncertainty read as zero | **T3 only** | not simulated |

In Python the right formulas pass T1 at 2e-10. Over 200 random joint matrices the smallest pose fault was off by 7 %, and the pose of now by 1.3 % after a turn of only 1°. One 6×6 matrix per source would not show a missing rig inverse or a dropped correlation between sources at all.

**Changed after the first pilot.** The pilot decides no check, and no measured NEES set a limit. But these parts were added when its numbers were known:

- N9;
- the lower limit of N2;
- 120 runs for N5 instead of 60. This helps a right implementation: its chance to fail there falls from 5 % to 0.1 %;
- the expected value of N6, which uses the filter covariance of the pilot;
- the rule for undecided cells. Its last part, the 80 % window, was committed on 2026-12-23 at 06:48 (UTC+1), while the baseline was running and before its output was opened.

No accepted range became wider.

**Changed after the baseline.** A check that fails even with 0 for its missing runs is a failure and no longer undecided. This turns three checks of the baseline into failures and never helps a check to pass.

### Order and seeds

- The gate runs only after `H88` (the cold start refuses the right pose and the run stops) and `H89` (it accepts a wrong pose) are fixed. It runs with steps 3 and 4.
- Pilot, three runs per cell, decides no check: base 61000. Baseline on the old filter: base 63000. Gate: 65000. After a gate that did not pass and its fix: 66000, then 67000. Stride 7919; consecutive for the static camera.
- An undecided gate uses up its seeds like a failed one. A run that never locks is not replaced by another.
- **Chance of a decision.** In the baseline 2 of 60 dome scenes stopped. At that rate 13 % of the studies have no stop in 60 new scenes, and 34 % have such a study in at least one of three seed sets. Two stops are a rough rate; the rate measured after the fix of `H88` replaces it here. If a right filter then has less than a 90 % chance of a decision, the gate does not start before this section is decided again.
- `vg-cli nees-gate` holds limits, seeds and run counts as constants. It refuses the baseline seeds once the follower reports more than its filter's covariance. It refuses the gate seeds before that, and as long as any check has no score in a pilot run (today N5 without correlations). It prints one verdict for the gate and returns an error if a check failed or is undecided. Pilot and baseline are no verdict and return success. Cost: 720 runs of 3 to 15 s per pass.

## Steps

| Pull request | Moves |
|---|---|
| 1. Labelled covariance type, import, robot 6×6 | DS8 and KUKA consistency in `real-robot.md` |
| 2. Gate study, run once on the old filter | nothing; records the baseline |
| 3. `Σ_abs` in follower and static camera; T1, T3, T5 on `Σ_abs` | reported covariance, NEES, and the golden hashes, which contain it. Joints and commands are compared directly and must be **bit-exact** |
| 4. Object-origin covariance for wrist tracking and survey, 0.3 mm / 0.2° removed; T2, T4, then the gate | motion, hashes and NEES of all wrist 3D presets; the NEES of each is reported before and after |
| 5. Labelled covariance in edge, part-pose, stereo and laser paths, each with T1 | only runs that declare a labelled covariance; for stereo also the measured height |

Results are published after step 4 only.

## Consequences

- The exit of M8 can claim agreement within the range of N1 and N2, with ideal timing and with latency and lag.
- The cell file ([ADR 0020](0020-cell-file-and-task-type.md)) states single sigmas and the joint noise. It still needs room for a labelled matrix, including external camera and laser plane.
- A wrong edge (`F50`) or a lost corner (`F52`) is an outlier; no sigma may be raised to cover it.
- **Known overconfident case (`H82`):** `g7_snowflake_turntable_tilt` has no calibration error, yet its pose is 0.53 mm and 0.42° off. Its NEES is 7.7 today (one run) and about 20 after step 4 (estimated for this error in random directions, with the camera distances of the other two parts), because 0.3 mm and 0.2° hide a tracker error. No noise is added to hide it again.
- **Open:** the normalised innovation averaged 0.01 to 0.1 in eight of ten dome trials, where 6 is expected. For the dome the declared frame noise is too large; other parts were not tried.
- **Assumed:** Gaussian errors, a linear filter model for all expected values, independent robot errors at two distant poses. The study's DS8 level puts the robot's 2.1 mm into a constant hand-eye; in the data it changes between views.
