# Other robots

## The ABB IRB 1200-5/0.90 cell

`assets/cells/irb1200-bench.json` puts another robot at the bench of the built-in cell. `python3 scripts/fetch_robot.py abb_irb1200_5_90` copies the robot's files from the pinned `etendue` (Apache-2.0, ROS-Industrial `abb_irb1200_support`); they are not committed here. The values were fixed before the first run:

| Value | Source |
|---|---|
| Table, cameras, stereo pairs, laser plane, uncertainties, light, table and pedestal size | Those of `ur5e-bench.json` |
| Placement | The table, the ceiling camera and its stereo pair are turned together by 180 deg about the robot's base. The UR5e reaches behind its base, because the turn of its joint 1 is ±360 deg. Joint 1 of the ABB turns by ±170 deg, and the table would be 5.2 deg from its limit. Distances and heights stay, and so does everything that is measured from the table |
| Home position | Inverse kinematics for the flange pose, relative to the table, that the UR5e has at home. Of all solutions within the limits, the one with the largest smallest distance to a limit; if equal, the largest second smallest distance, and so on. The smallest distance is 0.84 rad, at joint 3 |
| Arm capsules | Axes between the origins of the links. The radius is the mean half-width of the link meshes around that axis, over 20 slices along it and 36 directions, rounded to 1 mm |

The same measurement on the UR5e gives 55, 48, 48 and 40 mm where the built-in cell has 45, 38, 38 and 34 mm.

The manipulability at home is 0.0761 (UR5e: 0.0820), so [ADR 0020](../adr/0020-cell-file-and-task-type.md) gives the singularity threshold 0.0139 for this robot.
