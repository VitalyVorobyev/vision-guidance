# Robot model and data

## Universal Robots UR5e

`assets/robots/ur5e` holds the kinematic description and the link meshes of the UR5e. They were converted from Universal Robots' [ROS 2 description](https://github.com/UniversalRobots/Universal_Robots_ROS2_Description) at commit `ae333289875f9ba5a9ea6649a54036efb5ccabee`: the meshes from COLLADA to GLB in link coordinates, the description from xacro to URDF. The description is also part of the `vg-server` executable. Licence: BSD-3-Clause, text in `assets/robots/ur5e/LICENSE`. Universal Robots did not make or endorse this program.

## ABB IRB 1200-5/0.90

`assets/robots/abb_irb1200_5_90` holds the kinematic description of the IRB 1200-5/0.90, without link meshes. It was converted from xacro to URDF from the package `abb_irb1200_support` of [ROS-Industrial](https://github.com/ros-industrial/abb) at commit `45f4769d826cf3ac62a65495f2db67b78b0c81df`. Licence: Apache-2.0, text in `assets/robots/abb_irb1200_5_90/LICENSE`. Neither ABB nor ROS-Industrial made or endorsed this program.

## Workpieces and priors

`assets/workpieces` and the simulated priors in `assets/priors/*.json` were made for this project and have its licence (MIT or Apache-2.0).
