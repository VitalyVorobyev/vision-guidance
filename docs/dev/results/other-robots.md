# Other robots

## The ABB IRB 1200-5/0.90 cell

`assets/cells/irb1200-bench.json` puts another robot at the bench of the built-in cell. The bench is turned by 180° about the robot's base, because joint 1 of the ABB turns by only ±170°. Without the turn `e4_eye_in_hand_contour_follow` (4.598 mm) and `g7_dome_conveyor_wobble` (81.6 mm) fail. The cameras are those of the UR5e cell, so step 4 of [ADR 0020](../adr/0020-cell-file-and-task-type.md), an ABB cell with different cameras, stays open.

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

The bench of this cell is turned, so the correction in the next section moved the RMS error of 19 of the 52 runs; no verdict changed. RMS errors before and after, mm: `e5_overhead_guided_laser_lock` 0.486 and 0.100, `e5_blind_search_and_lock` 0.716 and 0.679, `e5_variable_gap_adaptive_speed` 1.271 and 1.374, `e5_spatter_and_moving_seam` 3.231 and 3.072, `e5_lap_joint_laser` 0.041 and 0.077, `e1_external_line_open_loop` 0.044 and 0.041, `g8_static_guide` 165.0 and 158.2 (over the whole approach). `e5_laser_calib_mismatch` fails as before, but now as with the UR5e: yaw 0.12 and 50.5 deg. Its cross-track error (0.067 and 1.051 mm) is unstable: twelve turns of the cell by less than 1e-7 deg give 1.05 to 1.97 mm. The others moved by less than 0.1 mm.

No run comes near a singularity: the smallest manipulability is 0.027, the threshold of the runs 0.015. The smallest distance to a joint limit is 0.42 rad. If the table stays where the built-in cell has it, joint 3 of the ABB reaches its limit (joint 6 in `e6_prior_guided_acquisition_moved`), and 21 more presets fail. The number depends on the home position: 13 to 21, by the choice of the inverse kinematics solution.

`crates/vg-eval/tests/other_robot.rs` keeps pose reach, contour following and part following passing in this cell.

## A cell turned as a whole

Robot, cameras and table of the built-in cell are turned together about the vertical by 37, 90, 180 or 217 deg, or moved by 0.5 m. Only the numbers of the world frame change, so every run should stay the same but for rounding. Turns by 1e-9 to 7e-8 deg show the size of rounding: up to 2.6 mm in one step, where it changes which points pass a threshold, and up to 0.013 mm in the RMS error of a run (without `e5_laser_calib_mismatch`, see below).

Three things followed the axes of the world. Now they follow the table that the system is told about:

| What | Before | Now |
|---|---|---|
| The panel of a laser run, its shift and its motion | It did not turn with the table. **`e5_overhead_guided_laser_lock` failed** at 37 deg (0.927 mm, gate 0.9 mm; yaw 3.72 deg, gate 3.5 deg) and at 90 deg (0.876 mm, 3.71 deg) | A panel has a yaw (`surface_3d.yaw_deg`), which a preset takes from the table. A panel that a scenario states itself keeps its numbers, and 0 is the default |
| The direction of travel: the end of the line of `e1_external_line_open_loop`, and of the seam in the overhead view of one camera or of the pair | The end with the larger world `x`. `e1_external_line_open_loop` 0.0520 mm at 0 deg, 0.0448 mm at 90 and 180 deg | The end with the larger `x` of the table |
| The first search for a part (G7, G8): its area, its grid of positions and yaw angles, and the box around a proposal | Along the world axes. `g7_housing_turntable_photometric` 1.465 mm at 0 deg, 1.863 mm at 37 deg; `g8_static_guide` 159.2 mm at 0 deg, 166.0 mm at 180 deg, an RMS over the whole approach | Along the axes of the table |

The table of the built-in cell lies along the world axes, so **no preset of the built-in cell moved**: all hashes and baseline values are the same as before.

**After the change** all 52 presets ran at 37, 90 and 180 deg, and `e5_overhead_guided_laser_lock` with the ceiling pair as well. No verdict changes. The RMS error changes by at most 0.013 mm, which is rounding, in every preset but `e5_laser_calib_mismatch`:

| RMS error, mm | 0 deg | 37 deg | 90 deg | 180 deg |
|---|---|---|---|---|
| `e5_overhead_guided_laser_lock` before | 0.114 | 0.927 (fails) | 0.876 (fails) | 0.440 |
| `e5_overhead_guided_laser_lock` now | 0.114 | 0.114 | 0.114 | 0.114 |
| `e5_laser_calib_mismatch` before (fails) | 3.18 | 0.07 | 0.11 | 3.58 |
| `e5_laser_calib_mismatch` now (fails) | 3.18 | 4.97 | 3.20 | 4.21 |

All numbers of this section are from before the follower took the [direction of the seam from 14 mm of samples](laser-seam.md#the-seam-direction-needs-a-baseline-2026-12-23-tier-b). With it, `e5_laser_calib_mismatch` no longer turns away from the seam: at 0 deg it has 0.053 mm and still fails its stand-off limit. The other angles are not measured again yet.

The RMS yaw error changes by more than 0.05 deg in three presets only. Turns of the cell by 1e-9 to 0.01 deg change it as much, so this is rounding as well:

| RMS yaw error, deg | Built-in cell | Largest change, tiny turns | Turned by 217 deg | Moved |
|---|---|---|---|---|
| `e5_curved_surface_seam` | 0.284 | 0.091 | 0.016 | 0.052 |
| `e5_spatter_and_moving_seam` | 8.473 | 0.225 | 0.053 | 0.055 |
| `e6_prior_guided_acquisition_moved` | 3.681 | 0.229 | 0.000 | 0.229 |

Two tests in `crates/vg-eval/tests/cell_values.rs` run every preset in the cell turned by 217 deg and in the cell moved by (0.37, -0.61, 0.23) m, with no list of exceptions. In CI, the first four steps may differ by at most 1e-4 mm or deg. Before a release, whole runs must give the same verdict, and the RMS errors must agree within 0.025 mm and 0.5 deg, twice the size of rounding; of `e5_laser_calib_mismatch` only the verdict is compared. Both tests fail when the panel, the line and the search grid, or the two seam directions, follow the world again.

- **The border of the overhead image.** At 37 and 90 deg the panel that did not turn reached the lower border of the overhead image, so the localisation dropped it and the arm searched blind. In the built-in cell the panel ends at row 446 of 480, 34 pixels from the border. A panel that lies a little lower in the image is lost in the same way: the localisation accepts only an outline that is wholly in view, and does not say that it saw a cut one.
- **`e5_laser_calib_mismatch` is unstable.** Its error is a tilt and an offset of the laser plane in the frame of the wrist camera, not along a world axis. The run turns away from the seam (77 deg after 3 s) until the stripe is lost, and its cross-track error then depends on the last digits: a turn of the cell by 7e-8 deg changes it by 2.0 mm. Its stand-off error is 17.8 to 18.9 mm and its RMS yaw error 46.5 to 48.6 deg, at every angle. That the error seemed to go away at 37 and 90 deg was an effect of the panel, which did not turn with the arm.
- **A panel that points away from the table.** The overhead view takes the table's `+X` as the direction of travel. With `surface_3d.yaw_deg` at 180 in the built-in cell, `e5_overhead_guided_laser_lock` scans the seam backwards and fails (1.96 mm, 13.6 deg); at 30 it passes. A run with such a panel prints a warning.
