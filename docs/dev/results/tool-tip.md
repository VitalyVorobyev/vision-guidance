# The tip of a tool in contour runs

Step 2 of [ADR 0022](../adr/0022-tool-point.md): contour runs (E0 to E4, E6) steer, score and bring the tip of the cell's tool to the edge. "Contour runs" are the 20 presets that follow an edge. `e0_pbvs_converge` and `e0_ibvs_converge` are not among them: they bring the camera to a set point and score the camera, also in a cell with a tool.

The criteria come first, as they were fixed. The [results of the final seeds](#results-final-seeds-2026-12-24) and those of the [development runs](#results-development-runs-2026-12-23) follow.

## Criteria, fixed before the first run

Written on 2026-12-23, before any contour run with a tool. Nothing below changes after the first run. A result outside a bound is a finding and is reported as one; no limit, gain or window is tuned.

### Cells

All tools are straight, with `tool_gap_mm` 5. "Beside" is in the camera's `-Y`, without a tilt.

| Cell | Robot | Wrist camera | Tip in front of the tool link | Reference without a tool |
|---|---|---|---:|---|
| T0 | UR5e | as built in: on the axis, 320 x 240 px | 385 mm, so the camera is 350 mm above the edge as today | built-in cell |
| T10 | UR5e | 10 mm beside | 385 mm | built-in cell |
| T59 | UR5e | 59 mm beside | 385 mm | built-in cell |
| T90 | UR5e | turned by 90 deg about its axis | 385 mm | built-in cell |
| M | ABB | 55 mm beside, tilted by 9 deg, lens of the built-in cell | 375 mm | ABB cell with the cameras of the built-in cell |
| N | ABB | the same mount with a 6 mm lens and 720 x 540 px (`irb1200-other-cameras`), and its other overhead camera | 375 mm | ABB cell with the lenses of N on the mounts of the built-in cell |

The reference is what the same robot and lenses reach with the camera on the tool axis. The tool has to take away what the mount does, and nothing else.

### Seeds

Development uses the seeds 1 to 5. The final numbers use the seed of each preset, for its gate, and the seeds 9001, 9002 and 9003, for the comparison with the reference. None of the final seeds is run with a tool before the code is finished.

### 1. A tool on the camera axis changes nothing (T0)

The same presets pass. For each of the 20:

- cross-track RMS within **0.02 mm + the lean** of today's result,
- yaw RMS within **0.05 deg + the lean / 16 mm**, as an angle (16 mm is the smallest radius of the parts).

Not bit by bit, because today the program holds the camera over the edge and scores the tool link, 385 mm above the tip. Where the arm leans for a moment, these three points are not above each other. The lean is the RMS distance between the tool link and a point 385 mm in front of it, seen from above, in today's run:

| Preset | Lean, RMS (mm) |
|---|---:|
| `e4_servo_lag_burst_loss` | 0.116 |
| `e1_external_line_open_loop` | 0.079 |
| `e0_lost_observation_stop` | 0.072 |
| `e0_calibration_mismatch` | 0.054 |
| `e0_line_follow_disturbance` | 0.047 |
| `e3_false_proposal_rejection` | 0.020 |
| the other 14 | at most 0.010 |

### 2. A camera beside the tool or turned no longer matters

With the limits of the presets, unchanged, at the seed of the preset:

| Cell | Must pass | Named in advance |
|---|---|---|
| T10 | all 20 | |
| T59 | 18 | `e3_multirate_occlusion_recovery` may fail, see below. `e4_photometric_metallic_glare` may fail its gate and that is no fault: the gate expects that the glare stops the run, but the ring light sits around the camera, and 59 mm beside it the edge may be free of glare. The run then works |
| T90 | all 20 | |
| M | 18 | `e2_hybrid_textured_ablation` may fail: the reference fails too (yaw 3.03 deg, limit 3.0). `e4_photometric_metallic_glare` may fail as in T59 |
| N | 16 | `e3_dynamic_constant_velocity` must fail as in its reference: the search window of 22 px is only 9 mm wide with this lens. `e6_prior_guided_acquisition_scaled` must be refused: its frozen contour belongs to the overhead camera of the built-in cell (H100). `e2_hybrid_textured_ablation` may fail: about half of the seeds miss its yaw limit with either robot. `e4_photometric_metallic_glare` may fail as in T59 |

In T59, 63 to 100 % of the tracker's window around the edge point is inside the image (calculated); elsewhere all of it.

**What `e3_multirate_occlusion_recovery` needs with a camera beside the tool.** The wrist image has 320 x 240 px, 1.49 px/mm at the edge. With the camera 59 mm beside, the point under the tip is 32 px from the border, which is 21 mm. This part jumps by 21 mm and turns by 12 deg, which moves the edge by up to 34 mm, 51 px, and the search window has 22 px on each side. One of these is enough:

- the camera at most 31 mm beside the tool,
- a tilt of about 10 deg towards the tool, so that its axis meets the tip,
- a lens with a focal length of about 370 px instead of 520 px, or a sensor with more rows at the same scale,
- the camera beside the tool in the direction of travel, along the long side of the image.

### Bounds against the reference

The limits of the presets go up to 7.5 mm, and four presets have none, so a pass alone says little. This comparison counts for all presets and at all four seeds. A run that passes in the reference passes with the tool, except the presets named above, and the RMS errors are **at most** this much larger than in the reference:

| Runs | Cells | Cross-track (mm) | Yaw (deg) | Height (mm) |
|---|---|---|---|---|
| on a given path (`e1`, both `e2`, `e4_open_loop_baseline`) | T10, T59, T90 | 0.001 to T0, better or worse | 0.001 to T0 | 0.001 to T0 |
| the same | M, N | 0.02 + lean | 0.05 + lean / 16 mm | 0.02 + lean |
| on a measured edge | T10, T90 | 0.03 + lean | 0.05 + lean / 16 mm + 0.25 noise | 0.02 |
| the same | T59 | 0.07 + lean | 0.05 + lean / 16 mm + 0.5 noise | 0.02 |
| the same | M, N | 0.03 + lean | 0.05 + lean / 16 mm + 0.25 noise | 0.02 + lean |

Where the numbers come from:

- **Given path.** The camera does not take part, so its mount cannot show at all.
- **Lean**: as for T0, from the reference of the same robot.
- **Noise** is that of the edge angle from one image to the next in the reference: 0.05 to 0.5 deg, 0.9 deg in `e6_prior_guided_acquisition_scaled`, 2.1 deg in `e6_prior_guided_acquisition_moved`. Other images give other noise. The control loop (gain 4 per second, 30 images per second) lets about a quarter of it through. For the position that is less than 0.01 mm.
- **T59, part of the window outside the image.** The angle is measured on 63 % of the length, so its noise doubles. The middle of the visible part is up to 15 mm from the tip, which adds 15 mm x 0.5 deg x 0.25 = 0.03 mm.
- **Glare.** How it moves with the camera is not calculated. In `e4_specular_glare` the spots shine straight up with a width of 3 deg, so at 59 mm beside they are nearly gone and the run must not be worse.

**Added on 2026-12-23, after the first development runs and before the final seeds: a run that fails in the reference.** The rule above speaks only of runs that pass there. A run that misses a limit of its preset in the reference as well, and stays inside the bounds against it, counts as "reference fails", in a column of its own. It is neither a pass nor a miss of the tool. If it is outside the bounds, it is a miss. The reason for the addition is a result that was already known: at the development seeds 1 and 2 `e6_prior_guided_acquisition_moved` has 4.47 and 4.44 deg of yaw RMS in the reference, and its limit is 4.0 deg. At the seed of the preset it passes. No bound changes.

**Made stricter on 2026-12-24, before the final seeds:** a run counts as "reference fails" only if it misses the *same* limit as the reference, or stops for the same reason, and misses no other. Any other failure is a miss of the tool. The page states how many runs count this way, and also how many do the opposite, that is pass with the tool where the reference fails; those are no gain of the tool. At the seeds 1 and 2 every such run fails like its reference.

**An exemption that was noticed late, written on 2026-12-24, after the development runs and before the final seeds:** the yaw bound against the reference does not hold for `e4_photometric_metallic_glare` in T59, M and N. At the seeds 1 and 2 the yaw is 0.65 to 1.70 deg above the reference, with a bound of 0.05 deg. The reason: in the reference the glare stops the robot before it moves, so its small yaw error is no measure for a run that works and follows the edge. No other bound and no other run is exempt.

**Made stricter on 2026-12-24, after the second review and before the final seeds.** "May fail" accepted any failure, and with a made-up log the script counted a run that was 40 mm off as "named in advance". What may fail is now stated by its reason, and every other reason is a miss:

| Preset | Cells | What is allowed |
|---|---|---|
| `e4_photometric_metallic_glare` | T59, M, N | only that the expected stop does not come. The run must then work: cross-track RMS at most 0.55 mm, yaw RMS at most 4.0 deg, progress at least 0.15, and all bounds except that of the yaw. The preset has no such limits, because it expects a stop. These are the ones of `e4_photometric_cross_polarized`, which differs from it only by the filters |
| `e3_multirate_occlusion_recovery` | T59 | only its limits for cross-track and yaw; the bounds hold |
| `e2_hybrid_textured_ablation` | M, N | only its yaw limit; the bounds hold |
| `e6_prior_guided_acquisition_scaled` | N | only the refusal that the edge tracker finds too few points of the contour (`TooFewObserved`, support 0.00). Any other failed start is a miss |
| "reference fails" | all | not if the run stops more than 0.5 s earlier than the reference. The stop time and the progress of both are printed |

[`scripts/test_tool_tip_confirmation.py`](../../../scripts/test_tool_tip_confirmation.py) shows for each rule a run that it lets through and one that it does not. The new rules change no verdict of the development runs or of the rehearsal.

**The final runs are made and judged by a script**, [`scripts/tool_tip_confirmation.py`](../../../scripts/tool_tip_confirmation.py). It has the cells, seeds, bounds and named presets of this page, refuses another program or cell file, and gives no verdict before all runs are written. The program is the release build of `vg-cli` at a26ada59; its checksum is in the script. A rehearsal with seed 1 goes the same way and is marked as one.

### The tool stands perpendicular

In M and N the camera is tilted by 9 deg. Without a tool the run points the camera straight down, so the tool leans by 9 deg. With a tool the tip stands perpendicular to the part, whatever the camera does. So in **every cell and every preset** the RMS of the lean over all steps of the run is at most **0.02 deg** above that of the tool link in the reference, which is at most 0.02 deg with the UR5e and at most 0.05 deg with the ABB. What remains there is the arm that follows its commands late. 0.02 deg is the bound for angles of section 3 as well.

A camera beside the tool is worse by physics if the hand-eye calibration is wrong. The point under the tip is seen under an angle, and a wrong turn of the camera moves it. Among the presets only `e0_calibration_mismatch` has such an error, 3 mm along the camera's `Y` and 1.5 deg about its axis. With `l` for the distance beside, the steady cross-track error is `3 cos(1.5 deg) + l (1 - cos(1.5 deg))`:

| Cell | Steady cross-track error (mm) | Steady yaw error (deg) |
|---|---:|---:|
| reference, T0 | 3.00 | 1.50 |
| T10 | 3.00 | 1.50 |
| T59 | 3.02 | 1.50 |
| T90 | 0.08: the 3 mm lie along the travel, and 3 sin(1.5 deg) remains | 1.50 |
| M, N | 3.04: the tilted camera also rises by 0.47 mm | 1.52 |

each within 0.03 mm and 0.03 deg, as an amount, over the last second. The turn moves the point by 59 mm x 1.5 deg = 1.5 mm along the edge, where it does no harm.

One more error is not in a preset and is run on its own, in place of the one of `e0_calibration_mismatch`: a hand-eye tilt of 0.5 deg about the direction of travel gives 350 mm x tan(0.5 deg) = 3.05 mm in T0, and in T59 with `atan(59 / 350) = 9.57 deg` 350 mm x (tan(10.07 deg) - tan(9.57 deg)) = 3.14 mm.

### 3. The score measures the true tip, the controller knows the stated one

`tool_error_mm_deg` moves the true tip only. In T0 and T59, on the straight edge of E1 and on the closed part of `e4_eye_in_hand_contour_follow`:

- The motion is **the same bit by bit** with and without the error, joints and commands, in every preset. If it is not, the truth has leaked into the program or into its images.
- Mean cross-track error and mean height error over the run change by:

| Error of the tip | Cross-track (mm) | Height (mm) |
|---|---:|---:|
| X +1 mm and -1 mm | 0 | 0 |
| Y +1 mm / -1 mm | -1 / +1 | 0 |
| Z +1 mm / -1 mm | 0 | -1 / +1 |

each within 0.05 mm. The signs are worked out by hand: `+X` is the direction of travel and `+Z` points down, so `+Y` points to the right of the travel, and the cross-track error counts to the left. The closed part gets 0.1 mm for X and Y, because its edge is curved.

The angles, `roll, pitch, yaw` about the axes of the tip. The turn is about the tip itself:

| Error of the tip | Yaw error (deg) | Lean (deg) | Position |
|---|---:|---:|---|
| yaw +1 deg / -1 deg | -1 / +1: `+Z` points down, so a positive turn is clockwise seen from above, and the yaw error counts the other way | 0 | stays |
| roll or pitch by +1 deg or -1 deg | 0 | 1 | stays |

The angles within 0.02 deg, the positions within 0.05 mm.

**The lean** is the angle between the `+Z` of the true tool and the true surface normal. It is the tilt of the contour runs (`tilt_rms_deg`, `tilt_max_deg`, and its parts along and across the path). In a run with a tool that is the tilt of the tip, in one without it that of the tool link. The preset limits its RMS (`max_tilt_rms_deg`, [the limit](contour.md#tilt-of-the-tool-in-planar-runs-the-limit-2026-12-23-written-before-the-values)); the bound above is far stricter.

A tool that is mounted with a tilt has both errors, because the tip then moves with the length of the tool. A tilt of 1 deg about the tool link's `X` moves the tip of a tool of 385 mm by `Y = -385 sin(1 deg) = -6.72 mm` and `Z = -385 (1 - cos(1 deg)) = -0.06 mm`. So `tool_error_mm_deg = [0, -6.72, -0.06, 1, 0, 0]` changes the cross-track error by +6.72 mm and the height by +0.06 mm on the straight edge, within 0.05 mm. `[0, 0, 0, 1, 0, 0]` leaves both. The lean is 1 deg in both cases.

**The way after a stop** counts at the true tip as well, and so does the speed that its limit follows from (`stop_travel_mm`). The arm turns while it brakes, so the two points go different ways. With the tip at (150, -50, 360) mm and the camera at (100, -50, 40) mm, `e0_lost_observation_stop` at seed 131 goes 1.368 mm at the tool link and 1.790 mm at the tip; its limit is 1.575 mm. Until 2026-12-24 the tool link was measured and this run passed. It fails now. Runs without a tool measure the tool link as before.

### 4. Without a tool nothing changes, except what is refused

- All 54 cases of the regression set and the hashes of all 52 presets stay. `preset_configs.jsonl` stays.
- The 20 contour presets run in the built-in cell and in the first ABB cell.
- In a cell without a tool a contour run is refused if the camera is beside the tool link by more than a tenth of the run's cross-track limit, or turned by more than a tenth of its yaw limit; that is where the note begins today. A limit wider than the widest one of the presets counts as that one, 7.5 mm and 10 deg, so no scenario is let through beyond 0.75 mm beside or 1 deg turned. So all 20 are refused with the camera 59 mm beside or turned by 90 deg, and the message says which of the two, how much, and that the cell needs a tool.
- A camera that is only tilted gives the note and runs. Pose reach, part following and laser runs start as today.

## Results, final seeds (2026-12-24)

**36 of the 480 runs in the six cells are misses, 27 of them expected and 9 not; 432 of the 480 keep the limits of their preset.** They ran once and were judged once, by the script above. Mac, release build of a26ada59.

The program that was merged is a later one, on a newer `main`, so it has another checksum. 94 of the 723 runs were made again with it: each of the 20 presets once at its own seed, spread over the six cells and the UR5e reference; all 72 runs of the two presets that have to stop, `e0_lost_observation_stop` and `e4_occlusion_hold_stop`, because `main` changed how a stop is judged; and four runs at the shared seeds, one of them in the ABB cell with its own tool. Every log is the same number for number, with the same verdict, except for the measured computing times and the fields that `main` has added (program, platform, files).

What it means for a user:

- **The tip follows the edge in every camera position tested**, up to 59 mm beside the tool, tilted by 9 deg, or turned by 90 deg. Except for the runs that stop because they do not find the edge, the cross-track RMS is at most 0.12 mm above that with the camera on the tool axis. Without the tool in the cell file the error was the whole distance between the two, 19 to 59 mm.
- **The tool stands perpendicular**, within 0.002 deg of the reference (RMS), also with a camera tilted by 9 deg.
- **It does not find the edge** in `e4_photometric_cross_polarized` in T59, M and N: brushed steel, a ring light around the camera, crossed filters and a camera that looks from the side. The image is too dark. The robot stops before it moves.
- **Two E6 presets lie close to their yaw limit of 4.0 deg**, and a small change of the image decides between pass and fail: `e6_prior_guided_acquisition_moved` in T0, T10, T90 and their reference without a tool, and `e6_prior_guided_acquisition_scaled` in T10.

Each cell of the table shows the seed of the preset / 9001 / 9002 / 9003, 20 presets each.

| Cell | Pass | Reference fails | Named in advance | Refused | Miss | Keeps the limits of its preset |
|---|---:|---:|---:|---:|---:|---:|
| T0 | 18 / 18 / 18 / 18 | 0 / 1 / 1 / 0 | 0 | 0 | 2 / 1 / 1 / 2 | 20 / 19 / 19 / 20 |
| T10 | 19 / 17 / 18 / 19 | 0 / 1 / 1 / 0 | 0 | 0 | 1 / 2 / 1 / 1 | 19 / 17 / 18 / 19 |
| T59 | 18 / 17 / 18 / 18 | 0 / 1 / 0 / 0 | 1 at each seed | 0 | 1 / 1 / 1 / 1 | 18 / 17 / 18 / 18 |
| T90 | 20 / 18 / 19 / 19 | 0 / 1 / 1 / 0 | 0 | 0 | 0 / 1 / 0 / 1 | 20 / 18 / 19 / 19 |
| M | 15 / 14 / 15 / 16 | 1 / 0 / 0 / 0 | 1 at each seed | 0 | 3 / 5 / 4 / 3 | 17 / 17 / 18 / 18 |
| N | 16 / 16 / 16 / 16 | 1 at each seed | 1 at each seed | 1 at each seed | 1 / 1 / 1 / 1 | 16 / 16 / 16 / 16 |
| Sum | 416 | 12 | 12 | 4 | 36 | 432 |

The ABB cell with its own, measured tool is not in the table. `e4_eye_in_hand_contour_follow` passes there at the seed of the preset (seen before) and at 9004 (unseen): cross-track RMS 0.469 mm at both, reference 0.454 and 0.455 mm.

Of the 416 passes, 9 were seen before: `e1_external_line_open_loop` in all six cells and `e0_line_follow_disturbance` in T0, T59 and T90, at the seeds of the presets.

### The nine misses that were not expected

| Run | Value | Bound or limit |
|---|---|---|
| `e6_prior_guided_acquisition_moved`, T0, seed of the preset | yaw RMS 3.681 to 3.455 deg, **0.226 deg better** than the reference | 0.050 deg, better or worse |
| the same, T0, 9003 | cross-track RMS 0.187 to 0.224 mm, +0.037 | 0.020 mm |
| the same, T10, 9001 | yaw RMS 4.098 deg, reference 3.943 | limit 4.0 deg |
| the same, T10, 9003 | yaw RMS 4.263 deg, reference 3.960 | limit 4.0 deg |
| the same, T90, 9001 | yaw RMS 4.264 deg, reference 3.943 | limit 4.0 deg |
| the same, T90, 9003 | yaw RMS 4.014 deg, reference 3.960; cross-track RMS +0.035 mm | limit 4.0 deg; 0.030 mm |
| the same, M, 9001 | cross-track RMS 0.179 to 0.282 mm, +0.102 | 0.030 mm |
| the same, M, 9002 | cross-track RMS 0.151 to 0.215 mm, +0.064 | 0.030 mm |
| `e2_hybrid_textured_ablation`, M, 9001 | yaw RMS 3.663 deg, reference 3.354, +0.310; both miss the limit of 3.0 deg | 0.206 deg |

**`e6_prior_guided_acquisition_moved`: the bounds were too narrow for this preset.** That is a finding about the criteria and changes no verdict.

- *Measured:* in T0 at the seed of the preset the cameras of the two runs are 0.0001 mm and 0.0003 deg apart when image 43 is taken, with the same noise. The measured direction of the edge is 37.5 deg off in one and 7.5 deg in the other. From there on the runs differ. At 9001 and 9003 the same happens later in the run, at 9002 not at all. In the reference 0 to 5 of the 71 images of a run are off by more than 10 deg.
- *Read:* the bound of T0 has no term for noise. The one of T10, T90 and M takes the median change from image to image, and a median does not see a few images that are far off.
- *Not proven:* why the direction jumps in these images. Suspected is the way the tracker takes the direction and samples the edge (`H118`, `H121`). Until that is corrected, this preset says little about a tool: its reference passes at three of the four final seeds and at none of the seeds 1 and 2.

**`e2_hybrid_textured_ablation` in M: another overhead camera.** The path of this preset comes from the overhead camera, and the one in M hangs 130 mm higher than in its reference. The bound did not have that in it. At the seeds 1 to 5 the reference cell with only this camera raised changes the yaw RMS by -0.16 to +0.44 deg, and M is then within 0.12 deg of it (measured). So this is not the tool.

### The expected misses

| Preset | Cells | Final seeds | Value | Bound or limit |
|---|---|---:|---|---|
| `e4_photometric_cross_polarized` | T59, M, N | 12 of 12 | stop at 0.50 s without having seen the edge | must pass |
| `e3_multirate_occlusion_recovery` | M | 4 of 4 | yaw RMS +0.49 to +0.57 deg | 0.30 to 0.31 deg |
| `e3_false_proposal_rejection` | M | 4 of 4 | cross-track RMS +0.11 mm; at 9001 also yaw +0.278 deg | 0.07 mm; 0.270 deg |
| `e0_calibration_mismatch` | T0 | 4 of 4 | cross-track RMS 0.19 mm better | 0.07 mm, better or worse |
| `e6_prior_guided_acquisition_scaled` | T10 | 3 of 4 | yaw RMS 4.07 to 4.09 deg, +0.49 to +0.51 | limit 4.0 deg; 0.27 to 0.28 deg |

The causes are those of the [development runs](#what-misses-the-criteria). At 9003 `e6_prior_guided_acquisition_scaled` is inside all bounds in T10, and so is `e4_specular_glare` in T90 at all four seeds, which was named as possible.

**The steady error of `e0_calibration_mismatch` misses its own criterion** in all six cells and in all three references, at every seed: the cross-track error is 0.30 to 0.33 mm above the calculated one, with a bound of 0.03 mm. The formula lacked a term, `feed x sin(1.5 deg) / lateral gain = 0.294 mm` ([below](#the-steady-error-with-a-wrong-hand-eye-calibration)). These 36 checks are not in the 480 runs. The yaw error is inside its bound everywhere.

### What is no plain pass, and no miss

- **Reference fails, 12 runs.** Each misses the same limit as its reference, or stops for the same reason. `e2_hybrid_textured_ablation`: T0, T10, T59 and T90 at 9001, M at the seed of the preset. `e6_prior_guided_acquisition_moved`: T0, T10 and T90 at 9002. `e3_dynamic_constant_velocity`: N at all four seeds; it stops at 4.12 to 4.16 s.
- **The opposite, 2 runs** that pass where the reference fails: `e6_prior_guided_acquisition_moved` in T59 and M at 9002. They are no gain of the tool.
- **Named in advance, 12 runs:** `e4_photometric_metallic_glare` in T59, M and N. The glare does not stop the run, and it works: cross-track RMS 0.46 to 0.51 mm, yaw RMS 0.95 to 2.07 deg. Its yaw is above that of the reference by 0.62 to 1.71 deg, which is the exemption that was noticed late.
- **Refused, 4 runs:** `e6_prior_guided_acquisition_scaled` in N, with the expected text.

### What the misses mean for the merge

The criteria did not say beforehand what a miss means for the merge. Decided on 2026-12-24, with these results known: the change is merged. Without a tool nothing changes (all 52 presets keep both hashes). With a tool the alternative is a refusal or a tool that runs beside the edge. The misses stay open as listed here; after the tracker is corrected (`H118`) the cells are measured again with other seeds.

## Results, development runs (2026-12-23)

Seeds 1 and 2, all six cells, before the review and before the final seeds. The values are of the version before the start was changed (see below), Mac, release build. Ten more seeds, 11 to 20, ran for one preset; they are not final seeds either.

**The tool takes the 19 to 59 mm away.** Every run that steers by the edge and does not lose it has a cross-track RMS at most 0.11 mm above that with the camera on the tool axis.

A run counts as a pass only if it keeps the limits of its preset *and* the bounds against the reference. Until 2026-12-24 this table counted the limits only; that count is now the last column.

| Cell | Pass, seed 1 / 2 | Reference fails | Named in advance | Refused | Miss | Keeps the limits of its preset |
|---|---:|---:|---:|---:|---:|---:|
| T0 | 19 / 19 | 1 / 1 | 0 / 0 | 0 | 0 / 0 | 19 / 19 |
| T10 | 19 / 18 | 1 / 1 | 0 / 0 | 0 | 0 / 1 | 19 / 18 |
| T59 | 18 / 18 | 0 / 0 | 1 / 1 | 0 | 1 / 1 | 18 / 18 |
| T90 | 19 / 19 | 1 / 1 | 0 / 0 | 0 | 0 / 0 | 19 / 19 |
| M | 15 / 15 | 0 / 0 | 1 / 1 | 0 | 4 / 4 | 18 / 18 |
| N | 15 / 15 | 1 / 1 | 1 / 1 | 1 | 2 / 2 | 16 / 16 |

- With the corrected start, `e0_calibration_mismatch` changes sides at both seeds: a miss in T0, inside all bounds in M and N. That makes T0 18, M 16 and N 16 (this preset was run again in all six cells, and at seed 1 all presets in T0 and T59).
- The steady error of `e0_calibration_mismatch` is a criterion of its own. It is missed in every cell and in the reference, and is not in this table.
- "Reference fails" is `e6_prior_guided_acquisition_moved` in T0, T10 and T90 and `e3_dynamic_constant_velocity` in N. Each misses the same limit as its reference, or stops for the same reason. The number of these runs is 4 of 119 at each seed.
- The opposite, a pass where the reference fails: `e6_prior_guided_acquisition_moved` in T59 and M, 2 of 119 at each seed. The reference misses its yaw limit by 0.4 to 0.5 deg, and another view of the edge is enough to change that. The reviewer found the same in T59 at the seeds 101 and 103.
- `e4_photometric_metallic_glare` fails in T59, M and N, as named in advance: beside the ring light nothing glares, the run works (0.47 to 0.51 mm) and the stop that the gate expects does not come.
- The refused run is `e6_prior_guided_acquisition_scaled` (`H100`).
- T0 is within 0.006 mm and 0.014 deg of the reference in all presets.

### What misses the criteria

| Miss | Value | Bound | Cause |
|---|---|---|---|
| `e4_photometric_cross_polarized` fails in T59, M and N; not named in advance | edge not found from the first image, stop after 0.50 s | must pass | Too little light, below |
| `e6_prior_guided_acquisition_scaled` in T10 | at the reviewer's seeds 101 to 110, 8 of 10 miss the limit (3.83 to 4.10 deg). Yaw 0.46 deg above the reference at seed 2 (0.29 at seed 1, inside its bound); 0.51 ± 0.02 deg at ten more seeds, where all ten miss the limit of 4.0 deg (4.06 to 4.11) and the reference passes (3.55 to 3.59) | 0.27 deg at seed 2 | A shift and not spread. Not proven. Suspected are the direction of the measured edge, below (`H118`), and the place of the edge between two pixels (`H121`): at seed 101 the yaw RMS goes up and down between 3.39 and 4.08 deg for a camera 0 to 40 mm beside, without a trend |
| `e3_multirate_occlusion_recovery` in M | yaw +0.58 and +0.56 deg | 0.30 deg | The same |
| `e3_false_proposal_rejection` in M | cross-track +0.11 mm at both seeds | 0.07 mm | The place of the measured edge, below |
| `e0_calibration_mismatch` in M and N | lean RMS 0.061 deg, reference 0.014 deg | +0.02 deg | The start of the run, corrected, below |
| `e0_calibration_mismatch` in T0, since the start was corrected | cross-track RMS 0.19 mm *smaller* than in the reference | 0.07 mm, better or worse | The runs start in different places, below |
| `e0_calibration_mismatch`, steady cross-track in all cells and in the reference | 0.3 mm more than calculated | 0.03 mm | A term was missing in the calculation, below |

**Expected at the final seeds**, written before they run: `e6_prior_guided_acquisition_scaled` misses its yaw limit in T10, as at the seeds 11 to 20, and is reported as a miss. The tracker stays as it is for these runs. The suspected causes are the direction of the measured edge (`H118`) and the sampling of the image (`H121`). Neither is proven here: the static view does not show 0.5 deg for this preset. `e4_photometric_cross_polarized` fails in T59, M and N, as at every seed so far. `e0_calibration_mismatch` breaks its bound in T0 at all four seeds, because of the corrected start. `e3_multirate_occlusion_recovery` and `e3_false_proposal_rejection` break their bounds in M, as at the seeds 1 and 2. **Possible:** `e4_specular_glare` in T90 breaks its yaw bound. Over ten seeds of the second reviewer its yaw RMS is between 0.22 deg below and 0.37 deg above the reference, and the bound is about 0.18 deg. The bound stays. "Expected" and "possible" mean only that the miss was known before. They change no verdict, and the first sentence of the results counts all misses. After the tracker is corrected, the cells are measured again with other seeds.

**One final run was seen before.** The test of the ABB cell with other cameras and its own tool runs `e4_eye_in_hand_contour_follow` at the seed of the preset, and it passed before the code was final. That run stays in the table and is marked "seen before". Seed 9004 is added for this preset in this cell as the unseen one. This was written before any of the final seeds ran.

**Two more presets were seen before**, found on 2026-12-24. The tests in `tool_tip.rs` ran `e0_line_follow_disturbance` and `e1_external_line_open_loop` with the seeds of the presets, in cells that are the same as T0, T59 and T90. The tests passed, so their errors were known to differ by less than 0.03 mm and 0.03 deg. The tests now use seed 1. By the second reviewer, who used the seeds of the presets by mistake: `e1_external_line_open_loop` in all six cells and `e0_line_follow_disturbance` in T0 and T59; all of them passed. All these runs are marked "seen before"; the seeds 9001 to 9003 are unseen for them.

### Not covered: a tip ahead of the tool link in the direction of travel

All cells above have a straight tool whose tip is on the axis of the tool link. The reviewer put the tip ahead of it: with 40 mm the cross-track RMS of `e6_prior_guided_acquisition_scaled` goes from 0.07 to 1.18 mm, with 80 mm to 1.82 mm, while the measured edge is right within 0.17 mm. With a yaw gain of 2.0 instead of 6.5 it is 0.30 mm. So such a tool works worse with the gains of the presets, and the results of this page do not hold for it.

### Why the measured edge depends on the view

The tip follows the measured edge, and that has two errors that are no noise. Both are there with and without a tool. The direction is a fault of the edge tracker; the place comes mostly from images that are too sharp. They were measured on single images, without a robot: camera, part and calibration exactly known, 6 or 12 images for each number, spread 0.002 to 0.003 mm and 0.03 to 0.07 deg.

**Its place, up to 0.16 mm.** With the camera moved to the side by one pixel (0.67 mm) in eight steps, the error of the edge goes through one full period: between -0.05 and +0.11 mm on a straight side, between +0.07 and +0.15 mm on the tightest arc (radius 16 mm). So it depends on where the edge falls between two pixels. The renderer takes the brightness at the centre of each pixel, with an edge blurred by only 0.24 mm, 0.36 px. The detector alone, on an ideal step edge with the exact share of each pixel, moves by 0.15 px (0.10 mm); with the blur and the pixel centres of the renderer by 0.18 px (0.12 mm); with a blur of 0.7 px or more by at most 0.04 px. On a curved edge a constant part remains, 0.02 mm at a radius of 65 mm and 0.08 mm at 16 mm. A camera on the tool axis always has the edge in the middle of the image, at the same place within a pixel, and gets one constant error. Another mount gets another constant. As the mean over 50 places along the contour it is +0.060 mm in the view of the reference and +0.017 mm in the view of M; in the steady parts of `e3_false_proposal_rejection` it is +0.064 and -0.004 mm. So the view alone explains the direction and about two thirds of the difference.

The error of the tool there is 0.044 and 0.106 mm, and together with that of the measurement 0.11 and 0.10 mm. So the loop stays about 0.1 mm behind on this part, and in the reference the error of the measurement cancels half of it. The bound allowed for noise only.

**Its direction, up to 4.5 deg.** With the camera fixed and the tracker's window moved along the edge in steps of 0.25 mm, the measured direction runs as a saw tooth with a period of about 2.75 mm: from 0 to -4.5 deg, then a jump to +4.0 deg, on the arc of 16 mm; by 1.7 to 2.5 deg to each side on arcs of 30 to 34 mm; by less than 0.1 deg on a straight side. The tracker gives the direction of the piece of its polyline that is nearest, and not one between two pieces (`H118`). Where the pieces lie depends on the last image and on the view, so another mount sees another part of the saw tooth. In M the static view has up to 5 deg where the reference has 0. This is why the yaw RMS is worse in two of the misses, and better by up to 1.0 deg in `e4_eye_in_hand_contour_follow`.

In `e3_multirate_occlusion_recovery` the mean yaw error after 2.4 s is 2.2 deg in the reference and 2.7 deg in M, of which the measured direction has 1.0 and 1.5. The remaining 1.2 deg are in both. At half the feed they are 0.5 deg, so this is mostly a lag that grows with the feed.

### Too little light with crossed filters

`e4_photometric_cross_polarized` has a ring light around the camera and crossed filters. Brightness 5 mm beside the edge, with the camera turned about the edge point (of 255, 10 places):

| Camera turned by | Steel | Table | Edge not found | Matt ceramic instead of steel |
|---:|---:|---:|---:|---:|
| 0 deg | 187 | 9 | 0 of 10 | 79 |
| 4 deg | 255 | 9 | 2 of 10 | 79 |
| 6 deg | 169 | 9 | 0 of 10 | 79 |
| 9 deg | 49 | 8 | 2 of 10 | 79 |
| 12 deg | 30 | 8 | 8 of 10 | 78 |
| 15 deg | 26 | 8 | 10 of 10 | 77 |

The matt part has nearly no reflection and stays the same. So the steel is bright only because the ring light is still mirrored into the camera through the crossed filters, and from 9 deg on that is gone. A camera 59 mm beside the tip looks at 9.6 deg. In the view of M the tracker finds the edge at 32 of 50 places, in that of the reference at all.

What a user can take from it: with a ring light, crossed filters and a camera that looks from the side, the image of metal can be too dark. In M the same run passes with 3, 4 or 8 ms of exposure instead of 2 ms (0.51 mm); these times belong to this scene, whose steel is brighter than real steel (`F38`). The run says only that the edge was expected inside the image and not found there; it does not say that the image is dark (`H119`).

### The start of `e0_calibration_mismatch`

The first runs broke the bound of the lean in M and N: 0.061 deg RMS against 0.014 deg, 0.235 deg at the start. This runner placed the *true* wrist camera above the edge. The preset has a hidden turn of the camera of 1.5 deg, and with a camera tilted by 9 deg the tool leaned by 1.5 deg x sin(9 deg) = 0.235 deg.

The start was changed after this was seen. The reason is not the bound but a rule that was there before: control and start may not use the truth, and no robot program knows where the true camera is. Runs with a tool now start with the stated tip above the edge on the declared table, as the image runner always did. The same seeds after the change:

| Cell | Lean RMS (deg), reference / before / after | Cross-track RMS (mm), before / after |
|---|---|---|
| T0 | 0.008 / 0.008 / 0.009 | 3.286 / 3.099 |
| T59 | 0.008 / 0.008 / 0.009 | 3.306 / 3.115 |
| T90 | 0.008 / 0.007 / 0.008 | 0.366 / 0.356 |
| M, N | 0.014 / 0.061 / 0.015 | 3.309 / 3.127 |

The cross-track error gets smaller, because the tool now starts at the edge and the wrong calibration moves it away only then. The steady error is the same as before. Runs without a tool still start with the true camera.

**This breaks a bound in T0**, found on 2026-12-24 in the rehearsal with seed 1. In T0 the result may be neither worse nor better than the reference, and it is 0.19 mm better (3.287 to 3.099 mm at seed 1, 3.283 to 3.095 at seed 2; bound 0.074). The reference starts at the true camera, which is 3.0 mm beside the edge; the run with a tool starts on the edge and drifts to the same 3.307 mm. The difference is the way there and not the tool. The bound stays, so this is a miss.

### The steady error with a wrong hand-eye calibration

Calculated were 3.00 mm for the reference and 3.04 mm for M; measured are 3.31 and 3.35 mm. The differences between the cells are as calculated (T59 +0.02, M and N +0.04, T90 0.39 instead of 3.31). In all of them 0.31 mm are missing: the measured edge is turned by 1.5 deg, so the feed along it drifts to the side, and the loop holds that with an offset of

    feed x sin(1.5 deg) / lateral gain = 45 mm/s x 0.0262 / 4 per s = 0.294 mm.

At half the feed it must be 0.147 mm less. Measured are 0.149 mm in the reference and 0.151 mm in M. The remaining 0.02 mm have no known cause. The criterion stays, and it is missed in every cell and in the reference, because its formula was incomplete. The yaw error is as calculated, 1.50 and 1.52 deg.

**A hand-eye tilt of 0.5 deg about the direction of travel** in place of the preset's error, seed 1, amount over the last second: 3.056 and 3.052 mm in T0 for the two signs (calculated 3.05), 3.138 and 3.144 mm in T59 (calculated 3.14). All within 0.03 mm.

### A wrong tool changes the score and not the motion

Seed 1, with the corrected start. Joints and commands are the same number for number with an error of `[3, -2, 1, 1, -2, 3]` and without it, in all 20 presets, in T0 and in T59. The errors of one axis changed the mean errors like this; T0 and T59 agree to 0.001 on the straight edge:

| Error of the tip | Expected | Straight edge | Closed part of `e4`, T0 | Closed part of `e4`, T59 |
|---|---|---|---|---|
| X +1 / -1 mm | cross-track 0 | 0.000 / 0.000 | +0.060 / -0.043 | +0.042 / -0.025 |
| Y +1 / -1 mm | cross-track -1 / +1 | -1.000 / +1.000 | -0.999 / +0.999 | -0.999 / +0.999 |
| Z +1 / -1 mm | height -1 / +1 | -1.000 / +1.000 | -1.000 / +1.000 | -1.000 / +1.000 |
| yaw +1 / -1 deg | yaw -1 / +1 | -1.000 / +1.000 | -1.000 / +1.000 | -1.000 / +1.000 |
| roll or pitch +1 / -1 deg | lean +1 | +0.991 to +1.000 | +1.000 | +1.000 |
| `[0, -6.72, -0.06, 1, 0, 0]` | cross-track +6.72, height +0.06, lean +1 | +6.720, +0.060, +0.996 | +6.711, +0.060, +1.000 | +6.716, +0.060, +1.000 |

All are inside the bounds. On the closed part an error of 1 mm along the travel also changes the yaw error by 0.94 deg, because the nearest point of a curved edge has another direction. The criteria did not name that.
