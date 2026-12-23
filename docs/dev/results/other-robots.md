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

No run comes near a singularity: the smallest manipulability is 0.027, the threshold of the runs 0.015. The smallest distance to a joint limit is 0.42 rad. If the table stays where the built-in cell has it, joint 3 of the ABB reaches its limit (joint 6 in `e6_prior_guided_acquisition_moved`), and 21 more presets fail. The number depends on the home position: 13 to 21, by the choice of the inverse kinematics solution.

`crates/vg-eval/tests/other_robot.rs` keeps pose reach, contour following and part following passing in this cell.

## A cell turned as a whole

Robot, cameras and table of the built-in cell are turned together about the vertical by 37, 90 and 180 deg, or moved by 0.5 m. Only the numbers of the world frame change, so every run should stay the same but for rounding. A move and a turn of 1e-9 deg give the size of rounding: at most 2.6 mm in one step, where it changes which points pass a threshold, and no verdict changes.

| Runs | Change with a turn | Cause |
|---|---|---|
| E5, all but the grazing guard | From the first steps. **`e5_overhead_guided_laser_lock` fails** at 37 deg (1.447 mm, gate 0.9 mm; yaw 3.72 deg, gate 3.5 deg) and at 90 deg (1.350 mm, 3.71 deg); 0.381 mm at 0 deg, 0.885 mm at 180 deg. These are values of the old score, which measured the camera; with the new one the values at 0 deg are 0.114 mm for this run and 3.18 mm for `e5_laser_calib_mismatch`, and the other angles are not measured yet. The largest change is that of `e5_laser_calib_mismatch`, which fails at every angle: 3.51 mm and 48.0 deg at 0 deg, 0.079 mm and 0.10 deg at 37 deg | The panel lies along the axes of the world and does not turn with the table. At 37 and 90 deg it reaches the lower border of the overhead image, the localisation finds nothing, and the arm searches |
| `e1_external_line_open_loop` | 0.0520 to 0.0448 mm at 90 and 180 deg | The end of the line is the one with the larger world `x` |
| G7 and G8 with a part search | `g7_housing_turntable_photometric` 1.465 to 1.863 mm at 37 deg, the other G7 runs less. `g8_static_guide` 159.2 to 166.0 mm at 180 deg, an RMS over the whole approach | The first search uses a grid of yaw angles and positions along the world axes. With a grid that turns with the cell, all runs agree to 1e-3 mm, except two G7 clutter runs, whose search box also lies along the world axes |

No other run changes by more than rounding. `only_the_known_scenarios_depend_on_the_direction_of_the_cell` in `crates/vg-eval/tests/cell_values.rs` holds the list of the 18 scenarios whose first four steps change, and fails when a scenario joins or leaves it.
