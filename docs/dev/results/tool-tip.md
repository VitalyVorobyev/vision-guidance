# The tip of a tool in contour runs

Step 2 of [ADR 0022](../adr/0022-tool-point.md): contour runs (E0 to E4, E6) steer, score and bring the tip of the cell's tool to the edge.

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

**The lean** is the angle between the `+Z` of the true tool and the true surface normal. A run with a tool reports its RMS and its largest value in the summary, the CLI and the Studio. It has no limit yet, so no run fails by it. A run without a tool does not have it.

A tool that is mounted with a tilt has both errors, because the tip then moves with the length of the tool. A tilt of 1 deg about the tool link's `X` moves the tip of a tool of 385 mm by `Y = -385 sin(1 deg) = -6.72 mm` and `Z = -385 (1 - cos(1 deg)) = -0.06 mm`. So `tool_error_mm_deg = [0, -6.72, -0.06, 1, 0, 0]` changes the cross-track error by +6.72 mm and the height by +0.06 mm on the straight edge, within 0.05 mm. `[0, 0, 0, 1, 0, 0]` leaves both. The lean is 1 deg in both cases.

### 4. Without a tool nothing changes, except what is refused

- All 54 cases of the regression set and the hashes of all 52 presets stay. `preset_configs.jsonl` stays.
- The 20 contour presets run in the built-in cell and in the first ABB cell.
- In a cell without a tool a contour run is refused if the camera is beside the tool link by more than a tenth of the run's cross-track limit, or turned by more than a tenth of its yaw limit; that is where the note begins today. So all 20 are refused with the camera 59 mm beside or turned by 90 deg, and the message says which of the two, how much, and that the cell needs a tool.
- A camera that is only tilted gives the note and runs. Pose reach, part following and laser runs start as today.
