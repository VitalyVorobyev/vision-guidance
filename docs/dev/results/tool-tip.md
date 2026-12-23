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
| T59 | 19 | `e3_multirate_occlusion_recovery` may fail: the point under the tip is 32 px from the border of the small image, which is 21 mm, and this part jumps by 21 mm and 12 deg |
| T90 | all 20 | |
| M | 19 | `e2_hybrid_textured_ablation` may fail: the reference fails too (yaw 3.03 deg, limit 3.0) |
| N | 17 | `e3_dynamic_constant_velocity` must fail as in its reference: the search window of 22 px is only 9 mm wide with this lens. `e6_prior_guided_acquisition_scaled` must be refused: its frozen contour belongs to the overhead camera of the built-in cell (H100). `e2_hybrid_textured_ablation` may fail: about half of the seeds miss its yaw limit with either robot |

In T59, 63 to 100 % of the tracker's window around the edge point is inside the image (calculated); elsewhere all of it.

Four presets have no limit on the cross-track error (`e0_lost_observation_stop`, `e4_open_loop_baseline`, `e4_occlusion_hold_stop`, `e4_photometric_metallic_glare`), so a pass says little. For them the comparison with the reference counts.

The comparison is made for all presets and at all four seeds: a run that passes in the reference passes with the tool, except the presets named above. A cross-track RMS more than 0.2 mm, or a yaw RMS more than 1 deg, away from the reference is explained, also if the run passes.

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

- A turn of the true tip by 1 deg about its `Z` changes the mean yaw error by 1 deg within 0.02 deg, and the position by less than 0.05 mm.

### 4. Without a tool nothing changes, except what is refused

- All 54 cases of the regression set and the hashes of all 52 presets stay. `preset_configs.jsonl` stays.
- The 20 contour presets run in the built-in cell and in the first ABB cell.
- In a cell without a tool a contour run is refused if the camera is beside the tool link by more than a tenth of the run's cross-track limit, or turned by more than a tenth of its yaw limit; that is where the note begins today. So all 20 are refused with the camera 59 mm beside or turned by 90 deg, and the message says which of the two, how much, and that the cell needs a tool.
- A camera that is only tilted gives the note and runs. Pose reach, part following and laser runs start as today.
