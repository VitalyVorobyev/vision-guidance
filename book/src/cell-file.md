# The cell file

A cell file describes a robot cell as the guidance system knows it: the robot, the table, the cameras, the laser and how well they are calibrated. It is a JSON file of the format `vg-cell/1`. The bench, `assets/cells/ur5e-bench.json`, is a complete example. It is one of the [built-in cells](#the-built-in-cells).

The file holds the values that the system is *told*. How the real cell deviates from them belongs to the scenario, never to the cell file.

## The built-in cells

| Cell | What differs from the bench | Made for |
|---|---|---|
| [`ur5e-bench`](https://github.com/VitalyVorobyev/vision-guidance/blob/main/assets/cells/ur5e-bench.json) | | every scenario that names no cell |
| [`ur5e-fixed-camera`](https://github.com/VitalyVorobyev/vision-guidance/blob/main/assets/cells/ur5e-fixed-camera.json) | The external camera has 1920 × 1200 pixels and looks at the table from 0.85 m at an elevation of 70°. Its distortion is taken as exact | the scenarios `g8_*`, in which a fixed camera guides the robot |
| [`ur5e-grazing-laser`](https://github.com/VitalyVorobyev/vision-guidance/blob/main/assets/cells/ur5e-grazing-laser.json) | The light sheet is almost parallel to the viewing rays of the wrist camera, so the stripe cannot be measured safely | `e5_grazing_ray_guard` |

A scenario can name one of them in its field `cell`. A run is then made in this cell, unless you choose another one with `--cell` or in the Studio; a note then says for which cell the scenario is made. A scenario without the field gets this note only in another cell of the table, because it may be made for your own. A cell file of your own cannot be named in a scenario, because the program would not know where the file is.

The pose of the fixed camera is written with all its digits. It was computed from the point it looks at, a distance and two angles, and the images depend on it: with nine decimals the final position of the tool changes by up to 8 nm, with six by up to 0.05 mm. For a file of your own six decimals (1 µm) are enough, because no calibration is better.

## Check and use a file

`cargo run -p vg-cli -- cell my-cell.json` checks a file: it prints the first errors, or `valid` and whether the simulator can run the cell. `cargo run --release -p vg-cli -- run g1_pose_reach_nominal --cell my-cell.json` runs a scenario in it. It first says what does not fit: a value of the scenario that belongs to another cell, and an uncertainty that the file states and this run does not use. Part following takes its wrist images at a multiple of the resolution that the file states (`task.eih_scale`, 2 in the scenarios that come with the program), and says so too. Then it lists all values of the file that the run does not use. It names a value of a camera or a rig by its role, such as `roles.wrist_camera.resolution`, and a name stands for everything below it. The log of a run names the cell and a hash of its content. The path of a file, its layout, comments in the URDF and the way a number is written do not change the hash. `export-config <scenario> --cell my-cell.json` writes a scenario for this cell; the panel of a laser scenario is stated in the world and therefore fits one cell. A Rust program loads a file with `vg_sim::Cell::load` and gives it to a runner of `vg_eval`.

**A camera that does not look along the tool.** In a cell that states its [tool](#tool), contour following brings the tip to the edge, wherever the camera is. Without a tool, contour and seam following bring the *camera* there. A contour run is then refused if the camera is beside the axis of the tool link or turned about its own axis against it, because the tool would be beside the edge or turned against it. If the camera is only tilted, the run starts and the tool leans by that angle. A contour run reports this as the tilt of the tool and fails if it exceeds the limit; the score of a seam run does not show it. Seam runs start in all three cases. The program says which of the three applies, and by how much, both for a cell file and for a run, from a tenth of the run's limits on. A limit that is wider than any of the presets counts as the widest of them.

## In the Studio

The button *Cell* in the header lists the cells of one folder. A run, a live run, a comparison, the preview in the Editor and the 3D view then use the chosen cell. *As the scenario says*, the first entry, takes the cell that each scenario names, or the bench. The parameter sweeps, the Monte Carlo trials and the studies of the Vision Lab always do that, and say so.

`vg-server --cell-dir <folder>` names the folder; without the option it is the `assets` that come with the program. It is laid out like `assets`: cell files in `cells/`, and the robots they name anywhere else in it. A manifest, a URDF or a mesh outside the folder is refused. Whoever can open the page can read parts of what lies in the folder, so do not name your home folder.

- Next to a result, the same is said about its run: the sentences at once, the full list of unused values on a click.
- The list of cells shows every problem of a file and whether the wrist camera looks along the tool, and *Read the cell folder again* reads the files after a correction.
- A run uses the content that was checked, and its log has the hash of that content. If you change a file, the page offers the new version. Until you take it, runs still use the old content under its old hash, as long as the server has it. After a restart the server has only the present content of the file and refuses the old one.
- The link meshes are not part of the hash, because they change only the picture. A robot without meshes is drawn as a simplified arm, and so is one with a mesh that the server does not pass on. A mesh must be a glTF binary file (`.glb`) of at most 64 MB and at most 30 million numbers (vertices, normals, indices and so on). It must not have a field `uri`, not even one with the data inside.
- A URDF has at most 256 links and 10,000 elements, and 64 elements inside each other.
- A run, a comparison or a study ends in the server when you close the page or start a newer one in its place. The server finishes the step that it computes, which can take some seconds with the static camera.
- A run that can need more than 4 GB for its camera images and pixel rays is refused before it starts. The message names the size and what to reduce: the duration, the image rate, the resolution of the cameras or, for part following, `task.eih_scale`.
- After a reload the page runs each scenario in its own cell again.
- `vg-server --log run.json` opens the page with a saved run, in the cell that made it. The server finds the cell by the hash in the log, so its file may have another name. If the server does not have that cell, the page names it and shows what the log alone holds: the result, the curves and the events, without the 3D view and the camera images. It never draws the run in another cell. *Run simulation* repeats the run with the configuration from the log. If its cell is not there, or the log does not name one, the new run is made in the chosen cell, and its values differ. The page says when the log shows that a new run can differ from the saved one, and why. The log holds a hash of every local workpiece and frozen file that the run read. If the file here has another content, the page names it. The hash finds a file that changed by accident, not one that somebody changed so that the hash stays the same. The log also names the version of the program, the commit it was built from and the platform. A repeat with another version can differ, and a repeat on another platform can differ in the last digits; the page says so. An older log has none of this, and the page says that it is not known. `vg-cli replay run.json` prints the same notes about files and version.
- Large images need memory: one run took 1.0 GB with images of 3200 × 2400 pixels and 1.65 GB with 4096 × 3072 (measured). The server computes at most two runs at the same time, keeps up to six more waiting and refuses others with a message. A comparison or a Monte Carlo study counts as one run, but a Monte Carlo study uses all processor cores. Live runs have their own limit of two.

## Rules

- **Nothing is guessed.** An unknown field, a missing value or a value out of range is an error that names the field. Nothing is replaced by a default.
- **Units** are at the end of a field's name: `_m`, `_mm`, `_px`, `_deg`. The part under `scene` follows the scene format of [`etendue`](https://github.com/VitalyVorobyev/etendue), where lengths are in metres and angles in radians.
- **A pose** `parent_se3_self` maps points of the item into its parent: `p_parent = rotation · p_self + translation`. The translation is in metres, each coordinate between -10 and 10.
- **A rotation** is a unit quaternion in the order `x, y, z, w`. Write at least seven decimals. Its length may differ from 1 by up to 1e-6; if it is off by more than 1e-9, it is normalised. `etendue` itself accepts only 1e-9.
- **Camera frames** have `+Z` along the view, `+X` to the right in the image and `+Y` down.
- **Ids** are chosen freely, but each is used once. They have letters, digits, `_` and `-`.
- A list has at most 256 entries.

## Document

| Field | Unit | Meaning | Allowed |
|---|---|---|---|
| `format` | | Format and version | `"vg-cell/1"` |
| `calibration_version` | | Label of this calibration. Every run log repeats it | not empty |
| `table_size_m` | m | Size of the tabletop along X and Y of the table frame, centred on it | 0.05 to 4 |
| `floor_z_m` | m | Height of the floor in the world. It shows only where a camera sees past the table | -10 to 10, below the table |
| `pedestal_size_m` | m | Size of the robot's pedestal along X and Y of the world, centred under the robot. Only the 3D view and the Blender export draw it | 0.01 to 4 |

## Scene

The world frame is the base of the robot. Items may hang on frames and rigs, but not on a camera or a laser. Other kinds of `etendue` items (`lights`, `ambient`, `targets`, `parts`, `enclosures`), a rig's `layout`, a camera's `optics` and `film` and a robot's `reflectance` are not used and therefore refused, and so are cameras and lasers without a role, and frames and rigs that carry no camera, laser or table.

The robot is described by two files: a `robot.json` (the manifest) and the URDF that it names, found relative to it. The [robots of `etendue`](https://github.com/VitalyVorobyev/etendue/tree/main/assets/robots) are examples: UR5e, ABB IRB 1200 and igus ReBeL. For another robot, take the URDF from its manufacturer and write a `robot.json` like these.

| Field | Unit | Meaning | Allowed |
|---|---|---|---|
| `scene.version` | | Version of the scene format | `1` |
| `scene.description` | | Text for the reader (optional) | |
| `scene.frames[].id` | | Name of a frame | |
| `scene.frames[].parent` | | What it is fixed to | `"world"`, a robot link `"<robot>/<link>"`, a frame or a rig |
| `scene.frames[].parent_se3_self` | m | Pose in its parent | |
| `scene.robots[].id` | | Name of the robot | exactly one robot |
| `scene.robots[].parent` | | | `"world"` |
| `scene.robots[].parent_se3_self` | m | | no translation, no rotation |
| `scene.robots[].manifest` | | The robot's `robot.json`, which names its URDF and its tool link | a path relative to the cell file |
| `scene.robots[].initial_q` | rad, m | Home position of each joint, in the order of the manifest | one value for each joint, within its limits |
| `scene.rigs[].id` | | Name of a mount that carries sensors | |
| `scene.rigs[].parent` | | What it is fixed to | as for a frame |
| `scene.rigs[].parent_se3_self` | m | Pose in its parent | |
| `scene.cameras[].id` | | Name of the camera | |
| `scene.cameras[].parent` | | What it is fixed to | as for a frame |
| `scene.cameras[].parent_se3_self` | m | Pose in its parent, from the hand-eye or extrinsic calibration | the camera must see the centre of the table; a wrist camera from the home position |
| `scene.cameras[].resolution` | px | Width and height of the image | all cameras together: 14,000,000 pixels |
| `scene.cameras[].params.projection.type` | | Projection | `"pinhole"` |
| `scene.cameras[].params.intrinsics.fx` | px | Focal length along the image's X | 10 to 100,000 |
| `scene.cameras[].params.intrinsics.fy` | px | Focal length along the image's Y | 10 to 100,000 |
| `scene.cameras[].params.intrinsics.cx` | px | Principal point, X | in the image |
| `scene.cameras[].params.intrinsics.cy` | px | Principal point, Y | in the image |
| `scene.cameras[].params.distortion.type` | | Lens distortion | `"brown_conrady5"`, or `"none"` without the fields below |
| `scene.cameras[].params.distortion.k1` | | Radial coefficient | -100 to 100 |
| `scene.cameras[].params.distortion.k2` | | Radial coefficient | -100 to 100 |
| `scene.cameras[].params.distortion.k3` | | Radial coefficient | -100 to 100 |
| `scene.cameras[].params.distortion.p1` | | Tangential coefficient | -100 to 100 |
| `scene.cameras[].params.distortion.p2` | | Tangential coefficient | -100 to 100 |
| `scene.cameras[].params.distortion.iters` | | Most steps when a pixel is undistorted; 0 means 20. The simulator, stereo and most control laws use it. The edge trackers of a single camera use `vision-metrology`, which has a fixed number of steps | 0 to 100 |
| `scene.cameras[].params.sensor.type` | | Sensor tilt | `"identity"` (none) |
| `scene.lasers[].id` | | Name of the laser. Nothing draws or reads a laser in the scene yet; guidance uses `laser_plane` | |
| `scene.lasers[].parent` | | What it is fixed to | as for a frame |
| `scene.lasers[].parent_se3_self` | m | Pose in its parent. The light sheet is the laser's own plane `x = 0` | within 0.05 deg and 0.1 mm of `laser_plane` |
| `scene.lasers[].fan_half_angle` | rad | Half the opening angle of the sheet | between 0 and π/2 |
| `scene.lasers[].fan_length` | m | How far the sheet reaches | more than 0 |
| `scene.lasers[].wavelength_nm` | nm | Wavelength | more than 0 |
| `scene.lasers[].beam_waist_m` | m | Radius of the beam at its waist (1/e²) | more than 0 |
| `scene.lasers[].waist_distance_m` | m | Distance from the laser to the waist (optional) | |
| `scene.lasers[].power_w` | W | Optical power (optional) | |
| `scene.lasers[].camera` | | Camera that images the line (optional) | a camera id |

## Roles

The roles say what guidance uses each item for. A role that is absent means that the cell does not have the item. A camera has at most one role.

| Field | Meaning | Allowed |
|---|---|---|
| `roles.robot` | The robot | its id |
| `roles.table` | The frame at the centre of the work plane | a level frame, `+Z` up, fixed to the world |
| `roles.wrist_camera` | Camera on the robot (optional) | fixed to the robot's tool link |
| `roles.external_camera` | Camera beside or above the table (optional). In part following with a fixed camera it measures the part | fixed to the world |
| `roles.wrist_stereo.left` | Left camera of the pair on the robot (optional) | fixed to the robot's tool link |
| `roles.wrist_stereo.right` | Right camera of that pair | on the `+X` side of the left one |
| `roles.external_stereo.left` | Left camera of the fixed pair (optional) | fixed to the world |
| `roles.external_stereo.right` | Right camera of that pair | on the `+X` side of the left one |
| `roles.laser` | The laser of `laser_plane` (optional). The simulator refuses it until something draws it | fixed to the robot's tool link |

## Laser plane

Optional; seam following with the laser needs it. It is the calibrated light sheet of the wrist laser, in the frame of the wrist camera. A point `X` of the sheet satisfies

> `normal · X + offset_m = 0`

The offset is positive, so the normal points from the sheet towards the camera. For a sheet 0.2 m in front of the camera and at right angles to its view, the normal is `[0, 0, -1]` and the offset 0.2. If your calibration gives a negative offset, change the sign of all four numbers.

| Field | Unit | Meaning | Allowed |
|---|---|---|---|
| `laser_plane.normal` | | Unit normal in the wrist camera's frame | length 1 to within 1e-6 |
| `laser_plane.offset_m` | m | Offset, the distance of the sheet from the camera's centre | more than 0, at most 10 |

## Tool

Optional. The tip is the point where the process happens, for a torch the end of the wire and not of the nozzle. With a tool, contour following brings the tip to the edge. Without one, contour and seam following bring the camera there, see "A camera that does not look along the tool".

| Field | Unit | Meaning | Allowed |
|---|---|---|---|
| `tools[].id` | | Name of the tool; the list has at most one. The run log repeats it | letters, digits, `_` and `-` |
| `tools[].parent_se3_self` | m | Pose of the tip in the robot's tool link. `+Z` points out of the tool, `+X` in the direction of travel | a pose |

For example, a straight torch whose wire ends 312.4 mm in front of the tool link:

```json
"tools": [
  {
    "id": "torch",
    "parent_se3_self": {
      "rotation": [0.0, 0.0, 0.0, 1.0],
      "translation": [0.0, 0.0, 0.3124]
    }
  }
],
"uncertainty": {
  "tools": { "torch": { "position_sigma_mm": 0.3, "rotation_sigma_deg": 0.5 } }
}
```

The entry in `uncertainty` stands beside those of the other items; `"torch": null` says that it is not known.

A robot controller gives the tip in millimetres and with its own kind of angles. Divide the position by 1000. For the rotation `x, y, z, w`:

- **ABB** shows a quaternion `q1, q2, q3, q4`, which starts with `w`. Write `q2, q3, q4, q1`. In the wrong order, a tool without any rotation points back into the robot.
- **Universal Robots** shows a rotation vector. With its length `a` in radians and its direction `u`, write `u · sin(a/2)` and then `cos(a/2)`; for the vector (0, 0, 0) that is `0, 0, 0, 1`.
- **Three angles** `roll, pitch, yaw` about the fixed axes x, y and z, in this order (KUKA: `C, B, A`). With `cr = cos(roll/2)`, `sr = sin(roll/2)` and so on:
  - `x = sr·cp·cy − cr·sp·sy`
  - `y = cr·sp·cy + sr·cp·sy`
  - `z = cr·cp·sy − sr·sp·cy`
  - `w = cr·cp·cy + sr·sp·sy`

The four numbers must have length 1 to within 1e-6. If yours have fewer decimals, divide them by their length, the root of the sum of their squares.

`vg-cli cell` prints the tool for comparison with the controller: millimetres, the three angles, the quaternion in the order of ABB, and in words where the tool points. With a `pitch` of 90° many pairs of `roll` and `yaw` mean the same rotation; the one with `roll` 0 is printed. The tool link of the URDF may be turned against the flange of the controller, so compare one displayed pose of the robot as well.

In a cell with a tool, a contour scenario needs `task.tool_gap_mm`, the distance from the tip to the part. The stand-off then comes from the tool, so a scenario that states it (`task.contour.desired_standoff_m`) is refused. The start check also refuses a run whose camera does not see its point, or, for a seam, whose laser line is not ahead of the tip.

What a contour run with a tool does:

- It holds the tip `task.tool_gap_mm` above the edge, `+Z` straight down and `+X` along the edge. The feed is the speed of the tip. The camera measures the edge point nearest to the tip.
- The score is that of the *true* tip. `task.tool_error_mm_deg` in the scenario puts it beside the stated one, to see what a badly measured tool does: `x, y, z` in millimetres and `roll, pitch, yaw` in degrees, along and about the axes of the stated tip. The robot does not know this error.
- The tilt in the result is that of the tip: the angle between its true axis and the normal of the part. The run fails if its RMS exceeds the limit (`gate.max_tilt_rms_deg`).
- Each step has `tip_sigma_lat_mm` and `tip_sigma_yaw_deg`, the uncertainty of the measured edge together with that of the tool. They are missing if the uncertainty of the tool is not known.
- The run fails if the true tip touches the part. The gap rests on the assumed height of the table, so a run warns if the gap is below three sigma of that height.
- If the edge is lost, the reason of the stop says where in the image it was expected.

**Seam runs do not steer the tip yet**, so they are refused in a cell with a tool. To run them today, take `tools` and `uncertainty.tools` out of the file; they then bring a point on the axis of the wrist camera to the seam. The other tasks run and do not use the tool.

## Uncertainty

Every number is one standard deviation between 0 and 100. There is one block for each calibrated item: `robot` and `table` always, the others exactly when the cell has the item. A block may be `null`, which means that the uncertainty is not known. It is never replaced by a number.

`joint_noise_sigma_deg` is not the repeatability of a data sheet: that (ISO 9283) is a distance at the flange in mm, a different quantity.

The distortion of a camera has no uncertainty in the file, and counts as not known. If you accept a parameter as exact all the same, name it in `assumed_exact`, one name for each parameter, for example `["wrist_camera.k3"]`. The simulator then refuses a run in which that parameter has an error. A position or rotation sigma of 0 means the same: it says that the pose is exact. A run in which a fixed camera guides the robot states the uncertainty of the part from the pose of this camera alone. It therefore needs all other parameters of the camera to be exact: those of the distortion in this list, and 0 for `focal_sigma_px` and `principal_sigma_px`. Otherwise its result has no uncertainty of the part, and a note names the parameters. Names of the other cameras have no effect on a run yet, and a note says so. A name starts with the role, `wrist_camera`, `external_camera`, `wrist_stereo.left` or `wrist_stereo.right`. Then follows the parameter: `fx`, `fy`, `cx`, `cy`, `k1`, `k2`, `k3`, `p1`, `p2`, or `pose.rx`, `pose.ry`, `pose.rz`, `pose.tx`, `pose.ty`, `pose.tz` for the pose on the tool link or in the world. A parameter that has an uncertainty in the file cannot be in the list.

For a stereo pair the file states only the baseline and the vergence. How well the pair's pose on its mount and the lenses of its cameras are known cannot be stated yet, and counts as not known.

| Field | Unit | Meaning |
|---|---|---|
| `uncertainty.pixel_noise_floor_px` | px | Smallest error of an edge or feature position in the image. Cannot be `null` |
| `uncertainty.robot.position_sigma_mm` | mm | Constant error of the robot's flange position, from joint zeros and kinematics, for each axis |
| `uncertainty.robot.rotation_sigma_deg` | deg | Constant error of the flange's rotation, about each axis |
| `uncertainty.robot.joint_noise_sigma_deg` | deg | Noise of each joint angle that is new in every image |
| `uncertainty.table.height_sigma_mm` | mm | Height of the work plane |
| `uncertainty.wrist_camera.position_sigma_mm` | mm | Position on the tool link, for each axis |
| `uncertainty.wrist_camera.rotation_sigma_deg` | deg | Rotation on the tool link, about each axis |
| `uncertainty.wrist_camera.focal_sigma_px` | px | Focal length |
| `uncertainty.wrist_camera.principal_sigma_px` | px | Principal point, for each axis |
| `uncertainty.external_camera.position_sigma_mm` | mm | Position in the world, for each axis |
| `uncertainty.external_camera.rotation_sigma_deg` | deg | Rotation in the world, about each axis |
| `uncertainty.external_camera.focal_sigma_px` | px | Focal length |
| `uncertainty.external_camera.principal_sigma_px` | px | Principal point, for each axis |
| `uncertainty.wrist_stereo.baseline_sigma_mm` | mm | Distance between the two cameras |
| `uncertainty.wrist_stereo.vergence_sigma_deg` | deg | Angle between the two cameras |
| `uncertainty.external_stereo.baseline_sigma_mm` | mm | Distance between the two cameras |
| `uncertainty.external_stereo.vergence_sigma_deg` | deg | Angle between the two cameras |
| `uncertainty.laser_plane.offset_sigma_mm` | mm | Offset of the light sheet |
| `uncertainty.laser_plane.normal_sigma_deg` | deg | Direction of its normal |
| `uncertainty.tools.<id>.position_sigma_mm` | mm | Position of the tip on the tool link, for each axis: the residual that the controller reports |
| `uncertainty.tools.<id>.rotation_sigma_deg` | deg | Rotation of the tip on the tool link, about each axis |
| `uncertainty.assumed_exact` | | Names of camera parameters taken as exact although their uncertainty is not known (optional) |

## Robot arm

The arm as capsules between the origins of two links, for shadows and occlusion.

| Field | Unit | Meaning | Allowed |
|---|---|---|---|
| `arm_capsules[].name` | | Name of the segment | |
| `arm_capsules[].from_link` | | Link at one end | a link of the robot |
| `arm_capsules[].to_link` | | Link at the other end | a link of the robot |
| `arm_capsules[].radius_m` | m | Radius | 0.001 to 1 |

## Appearance

Light, tabletop and floor, for the rendered images. The part's material and the exposure belong to the scenario.

| Field | Unit | Meaning | Allowed |
|---|---|---|---|
| `appearance.light.position_m` | m | Centre of the light panel in the table frame | -10 to 10; the whole panel above the table |
| `appearance.light.rotation_xyzw` | | Rotation of the panel in the table frame. It shines along its own `-Z` axis, so `[0, 0, 0, 1]` shines straight down | must shine on the centre of the table |
| `appearance.light.size_m` | m | Size along the panel's own X and Y | 0.01 to 20 |
| `appearance.light.samples` | | Samples along X and Y, for soft shadows | 1 to 4096 in total |
| `appearance.ambient_fraction` | | Share of the light at the table's centre that comes from the room | 0 to 0.95 |
| `appearance.floor_albedo` | | Albedo of the floor | 0 to 1 |
| `appearance.table.texture_seed` | | Seed of the tabletop's texture | a whole number, 0 or more |
| `appearance.table.grain_contrast` | | Relative variation of the albedo by the grain | 0 to 1 |
| `appearance.table.scratches` | | Number of scratches | 0 to 1000 |
| `appearance.table.max_scratch_length_mm` | mm | Largest length of a scratch; the shortest has 4 mm | 4 to 200 |
| `appearance.table.scratch_contrast` | | Largest relative change of the albedo along a scratch | 0 to 1 |

## What the simulator can run

A file can be valid and still describe a cell that the simulator cannot run. It then says which field is the reason:

- It needs a wrist camera and an external camera. The stereo pairs and the laser plane are optional.
- It cannot use a laser in the scene (`scene.lasers`, `roles.laser`). Without them the laser plane alone is enough.
- Two robots have been checked: the UR5e and, in [`assets/cells/irb1200-bench.json`](https://github.com/VitalyVorobyev/vision-guidance/blob/main/assets/cells/irb1200-bench.json), an ABB IRB 1200. The table of the ABB cell is turned by 180° about the robot's base, because joint 1 of this robot turns by only ±170°; without the turn contour and part following fail. The [results](https://github.com/VitalyVorobyev/vision-guidance/blob/main/docs/dev/results/other-robots.md) say what passes. The robot's files are not in the repository: `python3 scripts/fetch_robot.py abb_irb1200_5_90` copies them. Another robot is accepted, but no result with one has been checked.
- It needs numbers for the uncertainty of the table, the cameras and the stereo pairs. A `null` is accepted for the robot, the laser plane and the tool.
- `focal_sigma_px` and `principal_sigma_px` must be the same for the wrist camera and the external camera.
- The uncertainty of the robot and of the laser plane must be `null`.

The limits on sizes and image resolutions bound the memory of a run: at most 256 MB for the texture of the tabletop and 4 GB for the camera rays, or 1.3 GB with the usual 2 × 2 samples per pixel.
