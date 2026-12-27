# Other robots

## The ABB IRB 1200-5/0.90 cell

`assets/cells/irb1200-bench.json` puts another robot at the bench of the built-in cell. The bench is turned by 180° about the robot's base, because joint 1 of the ABB turns by only ±170°. Without the turn `e4_eye_in_hand_contour_follow` (4.598 mm) and `g7_dome_conveyor_wobble` (81.6 mm) fail. The cameras are those of the UR5e cell; [the ABB cell with other cameras](#the-abb-cell-with-other-cameras) is step 4 of [ADR 0020](../adr/0020-cell-file-and-task-type.md).

`python3 scripts/fetch_robot.py abb_irb1200_5_90` copies the robot's files from the pinned `etendue` (Apache-2.0, ROS-Industrial `abb_irb1200_support`); they are not committed here. The values were fixed before the first run:

| Value | Source |
|---|---|
| Table, cameras, stereo pairs, laser plane, uncertainties, light, table and pedestal size | Those of `ur5e-bench.json` |
| Placement | The table, the ceiling camera and its stereo pair are turned together by 180 deg about the robot's base. The UR5e reaches behind its base, because the turn of its joint 1 is ±360 deg. Joint 1 of the ABB turns by ±170 deg, and the table would be 5.2 deg from its limit. Distances and heights stay, and so does everything that is measured from the table |
| Home position | Inverse kinematics for the flange pose, relative to the table, that the UR5e has at home. Of all solutions within the limits, the one with the largest smallest distance to a limit; if equal, the largest second smallest distance, and so on. The smallest distance is 0.84 rad, at joint 3 |
| Arm capsules | Axes between the origins of the links. The radius is the mean half-width of the link meshes around that axis, over 20 slices along it and 36 directions, rounded to 1 mm |

The same measurement on the UR5e gives 55, 48, 48 and 40 mm where the built-in cell has 45, 38, 38 and 34 mm.

The manipulability at home is 0.0761 (UR5e: 0.0820), so [ADR 0020](../adr/0020-cell-file-and-task-type.md) gives the singularity threshold 0.0139 for this robot.

### All 52 presets

**What no longer holds (2026-12-27).** The numbers on this page are not measured again. When they were measured, the five `g8_*` scenarios brought their fixed camera into any cell, and `e5_grazing_ray_guard` its laser. Now both belong to a cell, `ur5e-fixed-camera` and `ur5e-grazing-laser`, and `--cell` with one of the ABB files replaces this cell. A `g8_*` run then uses the overhead camera of the ABB cell, and `e5_grazing_ray_guard` its ordinary laser. One run each with today's program:

| Preset | At the time of the tables, both cells | `irb1200-bench` now | `irb1200-other-cameras` now |
|---|---|---|---|
| The five `g8_*` | pass, with the camera of the scenario | all five fail: the overhead camera never finds the part | all five pass, with the overhead camera of this cell |
| `e5_grazing_ray_guard` | passes, with the laser of the scenario | fails: the laser run does not stop | refused, because the cell states a tool now, as for every seam run |

So the lines about these six presets do not describe a run of today: their share in the passes of the tables, `g8_static_guide` in the list of RMS errors, and `e5_grazing_ray_guard` among the laser runs that pass. For a run with the camera or laser of the preset on an ABB, a cell file has to state it.

Each preset ran once with `--cell`, with no change to a preset, limit or gain (aarch64-macos): 44 pass, 8 fail, none is refused. Six of the eight fail with the UR5e as well: `e5_curved_surface_seam`, `e5_laser_calib_mismatch`, `e5_spatter_and_moving_seam`, `e5_variable_gap_adaptive_speed`, `g1_pose_reach_calib_mismatch` and `g7_clutter_classical`. The other two:

| Preset | Gate | UR5e | ABB |
|---|---|---|---|
| `e0_ibvs_converge` | final position error at most 0.8 mm | 0.483 mm | 0.910 mm |
| `e2_hybrid_textured_ablation` | RMS yaw error at most 3.0 deg | 2.955 deg | 3.034 deg |

Many seeds miss these two gates with either robot, and the seed of the preset falls on the other side with the ABB. Runs that pass, of 30 seeds each (first series: seeds 1 to 30; second series: other seeds, from the independent review):

| Preset | Series | UR5e | ABB |
|---|---|---|---|
| `e0_ibvs_converge` | first | 8 | 0 |
| | second | 4 | 0 |
| | second, ten times the joint acceleration | 1 | 1 |
| `e2_hybrid_textured_ablation` | first | 18 | 16 |
| | second | 17 | 17 |
| | second, ten times the joint acceleration | 22 | 22 |

The difference between the robots comes from the joint acceleration limit: with ten times the acceleration they agree, at the preset's seed too (0.772 and 0.771 mm, 1.376 and 1.381 deg). It is not the cause of the failures: more acceleration does not help `e0_ibvs_converge`, and the median error of the UR5e gets worse. The limit of 5 rad/s² in both robot files is a default of `etendue`, not a value of ABB, and the scenarios use 60 % of it.

The bench of this cell is turned, so the correction in the next section moved the RMS error of 19 of the 52 runs; no verdict changed. RMS errors before it and now, mm, the laser runs also with the [direction of the seam from 14 mm of samples](laser-seam.md#the-seam-direction-needs-a-baseline-2026-12-23-tier-b): `e5_overhead_guided_laser_lock` 0.486 and 0.100, `e5_blind_search_and_lock` 0.716 and 0.678, `e5_variable_gap_adaptive_speed` 1.271 and 1.263, `e5_spatter_and_moving_seam` 3.231 and 2.969, `e5_lap_joint_laser` 0.041 and 0.027, `e1_external_line_open_loop` 0.044 and 0.041, `g8_static_guide` 165.0 and 158.2 (over the whole approach). The others moved by less than 0.1 mm.

No run comes near a singularity: the smallest manipulability is 0.027, the threshold of the runs 0.015. The smallest distance to a joint limit is 0.42 rad. If the table stays where the built-in cell has it, joint 3 of the ABB reaches its limit (joint 6 in `e6_prior_guided_acquisition_moved`), and 21 more presets fail. The number depends on the home position: 13 to 21, by the choice of the inverse kinematics solution.

**A joint at its position limit fails a run (2026-12-24).** The simulator holds a joint at its limit, so the motion is not the one that was commanded, and a preset without a limit on its error could pass that way. Counted before the rule was set, all 52 presets in the built-in cell and in both ABB cells, one run each: no joint reaches the limit in any of the 155 runs that ran, so no verdict changes. The nearest joint stays 54.7° (UR5e), 21.1° (this cell) and 11.8° (other cameras) away. The control was the ABB with the table where the built-in cell has it: 12 of 49 runs reach the limit, 11 of them failed before, and `e4_open_loop_baseline` passed with joint 3 at its limit for 3.21 of 4.50 s. That case is a test in `other_robot.rs`. The limits of speed and acceleration are only reported: 48 of the 52 presets reach the acceleration limit in the built-in cell (the contour presets with a wrist camera in up to 58 % of their steps, `e4_open_loop_baseline` in 90 %, `e2_unknown_contour_suite` in 93 %), and `g1_pose_reach_wide_start` alone reaches the speed limit, in 43 of its 800 steps.

`crates/vg-eval/tests/other_robot.rs` keeps pose reach, contour following and part following passing in this cell.

## The ABB cell with other cameras

`assets/cells/irb1200-other-cameras.json` is the same bench and robot with cameras that a user could buy and mount in the usual way: 1440 × 1080 pixels of 3.45 µm. The values were committed before the first run.

| Item | UR5e cell and first ABB cell | This cell |
|---|---|---|
| Wrist camera | 320 × 240, focal length 520 px | binned to 720 × 540, 6 mm lens, 870 px |
| Its mount | on the tool axis, 40 mm in front of the tool link | 55 mm beside it, 30 mm in front, tilted by 9° towards the axis |
| Overhead camera | 640 × 480, 950 px, 0.72 m above the table | 1440 × 1080, 8 mm lens, 2319 px, 0.85 m above the table |
| Baseline of the wrist pair and of the overhead pair | 80 mm, 240 mm | 60 mm, 200 mm |
| Home position | as the first ABB cell | another one, with the wrist camera where it was at the start |

`vg-cli cell` says that the axis of the wrist camera passes the tool link at 59.0 mm, and that the camera is tilted by 9.0 deg against the axis of the tool link. In all contour runs the tool leans by these 9.0 deg (RMS 9.00 to 9.01), which [every limit for the tilt](contour.md#tilt-of-the-tool-in-planar-runs-the-limit-2026-12-23-written-before-the-values) refuses.

Each preset ran once, with no change to a preset, limit or gain. To find the causes, the mounts and the lenses were also changed alone:

| Cell | Pass | Fail | Refused |
|---|---:|---:|---:|
| ABB with the cameras of the UR5e cell | 44 | 8 | 0 |
| Only the new mounts | 28 | 24 | 0 |
| Only the new lenses and resolutions | 41 | 10 | 1 |
| Both, this cell | 26 | 25 | 1 |

**A cell that fails honestly.** 26 of the 52 presets do not pass here, for these reasons. "Measured" means that one change alone brings the failure or removes it; "read" means that the code or the log shows it.

| Runs | Cause | Known from |
|---|---|---|
| 17 contour runs of E0 to E4 and E6. `e2_hybrid_textured_ablation` is one of them and fails in the first ABB cell as well | They bring the camera over the edge, so the tool runs beside it (`H98`): by 56 to 59 mm RMS along the lines of E0 and E1, where the largest single error is 64 mm, and by 19 to 30 mm on the closed parts of E2 to E6, where the score takes the nearest edge. In `e1_external_line_open_loop` the error is 58.98 mm, the distance that the cell file gives. With the new mounts alone it is 11.03 mm: the overhead camera fitted the other long edge of the bar, 48 mm away, and the two errors partly cancel | measured |
| `e3_dynamic_constant_velocity`, also one of the 17, loses the edge after 3.5 s | The search window of the edge tracker is 22 px, whatever the lens (`H108`). With the new lens alone, five of five seeds fail; with the window scaled by the focal length (36.8 px), five of five pass at 0.19 to 0.21 mm | measured |
| `e6_prior_guided_acquisition_scaled` is refused | The frozen contour is stored in pixels of the UR5e cell's overhead camera (`H100`). Its length is 617.8 px in every cell, and a wider search does not find the edge | measured |
| `g7_clutter_learned` never finds the part | The frozen proposals are looked up by image size and brightness, which another camera never matches (`H100`). The run says only that the part was not acquired | lens or resolution alone: measured; the reason: read |
| `e5_overhead_guided_laser_lock` (yaw 3.65 deg, limit 3.5 deg) | The wider view sees the stripe after 0.02 s instead of 0.22 s. The arm is pulled to the seam before the approach has turned the camera, and the error of 7.7 deg stays for 1.6 s, because the direction of the seam is known only after 14 mm of travel (`H75`) | wider view alone: measured; the reason: read |

The other failures are known from the first ABB cell: `e0_ibvs_converge`, `e5_curved_surface_seam`, `e5_laser_calib_mismatch`, `e5_spatter_and_moving_seam`, `g1_pose_reach_calib_mismatch` and `g7_clutter_classical`.

**A pass that does not hold for the tool.** Nine of the 26 runs that pass. In all of them the tool link is up to 59 mm beside the point that the run guides (`H98`).

- `e4_open_loop_baseline` and `e4_photometric_metallic_glare` pass without a limit for the position, as their catalogue text says. The tool is 25.3 and 27.1 mm (RMS) beside the edge and leans by 9.0°.
- Seven laser runs score the point on the axis of the camera and not the tool, whose link is 59 mm beside it: `e5_tilted_plane_laser`, `e5_grazing_ray_guard`, `e5_lap_joint_laser`, `e5_fillet_corner_laser`, `e5_variable_gap_adaptive_speed`, `e5_blind_search_and_lock` and `e5_cross_sensor_calib_watchdog`. The note of each run says so.

`e0_lost_observation_stop` and `e4_occlusion_hold_stop` passed here in the same way until they got a [limit for the path before the loss](contour.md#a-run-that-has-to-stop-is-judged-up-to-the-event-2026-12-23-limits-written-before-the-values). Now they fail with 59.0 mm and 26.5 mm.

**One preset passes here and not in the first ABB cell.** `e5_variable_gap_adaptive_speed` has a yaw error of 2.67 deg here and 7.03 deg there (limit 4.5 deg). A wrist camera that is only shifted by 55 mm brings the pass; the tilt, the lens and the overhead camera do not (measured). In both cells the tool first turns the wrong way. In this cell it turns back after 0.5 s, at 6.3 deg, in the first one after 1.2 s, at 16.7 deg (read from the logs). Why it does so earlier is not known, so this pass says nothing in favour of such a mount. Before the seam direction came from 14 mm of samples, the tool turned away from the seam in this cell (76.6 deg).

### With a stated tool (2026-12-24)

**The 11 seam runs are refused here, because their controller does not steer the tip of a tool yet** (step 3 of [ADR 0022](../adr/0022-tool-point.md)). So the number of passes of all 52 presets says nothing about whether a tool helps. The contour runs do.

The tables above are of 2026-12-23. The cell file had no tool then, and every run brought the camera to the edge. It now states a straight torch, 374 mm long, whose tip was measured. Each preset ran once more, at its own seed, with no change to a preset, limit or gain:

| Runs | Before: camera over the edge | Now without a tool | Now with the tool |
|---|---|---|---|
| 20 contour runs | 2 pass, 17 fail, 1 refused | 20 refused | **16 pass, 3 fail, 1 refused** |
| 11 seam runs | 7 pass, 4 fail | 7 pass, 4 fail | 11 refused |
| 21 others: pose reach, part following, static guide | 17 pass, 4 fail | 17 pass, 4 fail | 17 pass, 4 fail, the same numbers |

**15 of the 17 contour runs that ran beside the edge pass now.** Their cross-track RMS is inside the limits of the presets, which are 0.5 to 7.5 mm, instead of 19 to 59 mm. `e4_open_loop_baseline` passes as before, now 1.475 mm beside the edge and not 25.3 mm. These four do not pass:

| Preset | Result | Cause |
|---|---|---|
| `e3_dynamic_constant_velocity` | loses the edge, stop at 4.16 s | The search window of 22 px is only 9 mm wide with this lens (`H108`), as before |
| `e4_photometric_cross_polarized` | does not find the edge, stop at 0.50 s | [Too little light](tool-tip.md#what-misses-the-criteria) from a ring light through crossed filters, seen from the side |
| `e4_photometric_metallic_glare` | works, 0.465 mm and 0.98 deg | The gate expects that the glare stops the run, and 59 mm beside the ring light nothing glares. It passed before only because it stopped |
| `e6_prior_guided_acquisition_scaled` | refused | The frozen contour belongs to another overhead camera (`H100`), as before |

The contour runs of this cell at other seeds, and against a reference, are on [the page of the tool](tool-tip.md).

`crates/vg-eval/tests/other_robot.rs` runs `e4_eye_in_hand_contour_follow` in this cell: with the tool it passes, and without it the run is refused with the 59 mm. No list of exceptions is kept.

## A cell turned as a whole

Robot, cameras and table of the built-in cell are turned together about the vertical by 37, 90, 180 or 217 deg, or moved by 0.5 m. Only the numbers of the world frame change, so every run should stay the same but for rounding. Turns by 1e-9 to 7e-8 deg show the size of rounding: up to 2.6 mm in one step, where it changes which points pass a threshold, and up to 0.013 mm in the RMS error of a run (both in `e6_prior_guided_acquisition_moved`).

Three things followed the axes of the world. Now they follow the table that the system is told about:

| What | Before | Now |
|---|---|---|
| The panel of a laser run, its shift and its motion | It did not turn with the table. **`e5_overhead_guided_laser_lock` failed** at 37 deg (0.927 mm, gate 0.9 mm; yaw 3.72 deg, gate 3.5 deg) and at 90 deg (0.876 mm, 3.71 deg) | A panel has a yaw (`surface_3d.yaw_deg`), which a preset takes from the table. A panel that a scenario states itself keeps its numbers, and 0 is the default |
| The direction of travel: the end of the line of `e1_external_line_open_loop`, and of the seam in the overhead view of one camera or of the pair | The end with the larger world `x`. `e1_external_line_open_loop` 0.0520 mm at 0 deg, 0.0448 mm at 90 and 180 deg | The end with the larger `x` of the table |
| The first search for a part (G7, G8): its area, its grid of positions and yaw angles, and the box around a proposal | Along the world axes. `g7_housing_turntable_photometric` 1.465 mm at 0 deg, 1.863 mm at 37 deg; `g8_static_guide` 159.2 mm at 0 deg, 166.0 mm at 180 deg, an RMS over the whole approach | Along the axes of the table |

The table of the built-in cell lies along the world axes, so **no preset of the built-in cell moved**: all hashes and baseline values are the same as before.

**After the change** all 52 presets ran at 37, 90 and 180 deg, and `e5_overhead_guided_laser_lock` with the ceiling pair as well. No verdict changes. The RMS error changes by at most 0.013 mm, which is rounding. The laser presets are measured again with the [direction of the seam from 14 mm of samples](laser-seam.md#the-seam-direction-needs-a-baseline-2026-12-23-tier-b); their errors now differ by at most 0.0005 mm and 0.002 deg between all cells, turned by 217 deg or moved as well:

| RMS error, mm | 0 deg | 37 deg | 90 deg | 180 deg |
|---|---|---|---|---|
| `e5_overhead_guided_laser_lock` before | 0.114 | 0.927 (fails) | 0.876 (fails) | 0.440 |
| `e5_overhead_guided_laser_lock` now | 0.113 | 0.113 | 0.113 | 0.113 |
| `e5_laser_calib_mismatch` before (fails) | 3.18 | 0.07 | 0.11 | 3.58 |
| `e5_laser_calib_mismatch` now (fails) | 0.053 | 0.053 | 0.053 | 0.053 |

`e5_laser_calib_mismatch` needed both changes. With the panel alone it still turned away from the seam, by 48 deg RMS, and its error depended on the last digits: 3.18, 4.97, 3.20 and 4.21 mm at the four angles, and 2.0 mm of change by a turn of 7e-8 deg. With the direction from 14 mm it follows the seam. It fails by its stand-off error, 14.87 mm at every angle, because the laser plane is wrong. That the error seemed to go away at 37 and 90 deg before was an effect of the panel, which did not turn with the arm.

The RMS yaw error changes by more than 0.05 deg in `e6_prior_guided_acquisition_moved` only: 3.681 deg, and 0.229 deg of change in the moved cell. Turns of the cell by 1e-9 to 0.01 deg change it as much, so this is rounding as well.

Two tests in `crates/vg-eval/tests/cell_values.rs` run every preset in the cell turned by 217 deg and in the cell moved by (0.37, -0.61, 0.23) m. In CI, the first four steps may differ by at most 1e-4 mm or deg. Before a release, whole runs must give the same verdict, and the RMS errors must agree within 0.025 mm and 0.5 deg, twice the size of rounding. No preset is left out. Both tests fail when the panel, the line and the search grid, or the two seam directions, follow the world again.

- **The border of the overhead image.** At 37 and 90 deg the panel that did not turn reached the lower border of the overhead image, so the localisation dropped it and the arm searched blind. In the built-in cell the panel ends at row 446 of 480, 34 pixels from the border. A panel that lies a little lower in the image is lost in the same way: the localisation accepts only an outline that is wholly in view, and does not say that it saw a cut one.
- **A panel that points away from the table.** The overhead view takes the table's `+X` as the direction of travel. With `surface_3d.yaw_deg` at 180 in the built-in cell, `e5_overhead_guided_laser_lock` scans the seam backwards and fails (1.96 mm, 13.6 deg); at 30 it passes. A run with such a panel prints a warning.
