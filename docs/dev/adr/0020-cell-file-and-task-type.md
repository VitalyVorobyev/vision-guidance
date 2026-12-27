# ADR 0020: A cell file and an explicit task type

Status: accepted (2026-12-22)

## Context

The simulator knows one cell. `vg-sim/src/workcell.rs` holds the robot, home pose, table, both cameras, their mounts and two stereo rigs as constants. The arm's capsules are in `photometric.rs` and the link list of the 3D view in `vg-server/src/scene.rs`. Another robot or camera needs a change in Rust.

The task is not explicit either. `runner_kind` infers it from a scenario ID, from optional blocks and from the fidelity tier. A user's own scenario must borrow the ID of a preset and inherits hidden behaviour with it.

`Workcell` already assembles an `etendue` `SceneSpec`, a versioned format with frames, robots, rigs, cameras, lights and parts that rejects unknown fields. Today's instance is built from the **true** calibration, so it must not be saved as the cell file. `etendue` ships an ABB IRB 1200 and an igus ReBeL in the robot format used here.

## Decision

1. **Two files with separate jobs.** The *cell file* says what the system is told about the cell. The *scenario* says what happens in it: task, part, motion, timing, seed, gate, and how the truth deviates from the cell file. A cell file holds assumed values only, so it cannot leak a true one. The simulator derives the true scene from it by applying the scenario's deviations.
2. **Format `vg-cell/1`**, JSON. The reference for users is [the book's page](../../../book/src/cell-file.md); a test compares its fields with the type. The parts:
   - `calibration_version`: a label of the calibration, which every run log repeats;
   - `scene`: an `etendue` `SceneSpec`, unchanged, so that `etendue` can open it;
   - `roles`: which scene items are the robot, table, wrist camera, external camera, wrist and external stereo pair, and laser. Robot and table are required. The wrist sensors are fixed to the tool link of the robot's manifest, so the file does not repeat that link. A tool centre point will be a field of its own when tools are added;
   - `laser_plane`: the calibrated plane `normal · X + offset_m = 0` in the wrist camera's frame, optional. A scene can hold a laser's pose, but not the plane as it was calibrated. The plane is what guidance uses, and validation rejects a file in which the plane and a laser in the scene disagree;
   - `uncertainty`: one block of one-sigma values for each calibrated item (robot, table, wrist camera, external camera, both stereo pairs, laser plane), named like its role, and the smallest pixel error. A block is required exactly when the item exists. It may be `null`: not known. No number ever replaces a `null`, and a program that needs the number refuses the cell. The robot's block separates the constant error of its flange pose from the joint noise that is new in every image. The block of a stereo pair holds only baseline and vergence. The uncertainty of the pair's pose and of its lenses cannot be stated yet and counts as not known; when an optional field for it is added, its absence keeps this meaning. The optional list `assumed_exact` names camera parameters that count as exact although their uncertainty is not known ([ADR 0021](0021-constant-calibration-error.md));
   - `arm_capsules`: pairs of links with a radius, for shadows and later for collision checks. `etendue`'s robot manifest rejects extra fields, so they are kept here;
   - `appearance` (light, tabletop, floor), table size, floor height and pedestal size. The part's material and the exposure belong to the scenario and the renderer.

   **The format starts strict**, because allowing more later breaks nobody's file, and allowing less does:
   - Unknown fields are refused, and so is everything in the scene that nothing uses: lights, targets, parts, enclosures, rig layouts, camera optics, cameras or lasers without a role, and frames or rigs that carry no camera, laser or table.
   - A cell has exactly one robot, with its base at the world origin, and at most one laser plane. This is a decision for version 1.
   - Items hang on frames, rigs, the robot's links or the world, never on a camera or a laser. A deviation moves cameras and lasers, and an item below one would have two true poses.
   - The table is level, fixed to the world and above the floor. A camera has at most one role and sees the centre of the table, a wrist camera from the home position; this finds most rotations with swapped numbers. The right camera of a pair is on the `+X` side of the left one.
   - Every number has a range, because a slip in the unit would otherwise ask for terabytes. A cell can ask for at most 256 MB for the table's texture and 4 GB for the camera rays.
   - Numbers with a unit carry it in their name, except in the `etendue` part. Rotations are quaternions `x, y, z, w`. `etendue` accepts a length within 1e-9 of 1; a cell file may be off by 1e-6 and is then normalised.

   **What keeps the version.** A change is compatible, and the format stays `vg-cell/1`, when every file that was valid stays valid and means the same. A new optional field, a wider range, and one more accepted value are compatible. A full covariance matrix ([ADR 0021](0021-constant-calibration-error.md)) couples parameters of several blocks, so it will be a new optional field at the top level of the file. Single sigmas may not stand beside it for the same parameters. The absence of a new field must mean what the file meant before. A new required field or block, another name, unit, frame or sign, and a narrower range need `vg-cell/2`. An older program refuses a file with a newer field and names the field; it never ignores it.
3. **Missing means missing.** A task that needs a role the cell lacks is rejected by validation with the name of the role. Nothing is filled in with a default camera or laser. The format allows more than the simulator can use today, so `Workcell::from_cell` refuses, by name, a valid cell
   - without a wrist camera or an external camera, which `CalibrationSet` holds in every case;
   - with `null` for an uncertainty that perception computes with, or with different focal or principal point uncertainties for the two cameras, for which `CalibrationSet` has one value;
   - with a laser in the scene, until something draws it;
   - with another value than the built-in cell in a field that nothing reads yet: the uncertainties of the robot and the laser plane, for which it accepts only `null`.

   A deviation is refused in the same way when the cell lacks what it moves: a laser deviation without a laser plane, a stereo deviation without that pair. So is one that puts the right eye of a pair on the other side of the left one.

   The built-in cell states 0.3 mm and 0.02 deg for the external camera, and `null` for the robot and the laser plane, whose uncertainties nobody has measured or modelled.
4. **An explicit `task` in the scenario**: planar contour, seam, pose reach or part following. `id` becomes a free label. Behaviour now tied to an ID (open-loop E1, the E2 suite, the E5 surfaces) becomes a field. The registry stays as the list of shipped presets.
   The runs without images that guide the camera to a set point (PBVS and IBVS of E0) fit none of these four, so there is a fifth task, `set_point`.
   - `task` is a block. Its `kind` is `planar_contour`, `seam`, `pose_reach`, `part_following` or `set_point`, and beside it stand the settings that only this task has, so a file cannot hold a setting of another one. The block alone selects the runner: only contour runs and pose reach have a `fidelity`, because the others measure in one way.
   - Shared settings stay outside the block: identity, seed and duration, `object_motion`, `timing`, the errors of calibration and arm, `render`, `render_occlusion_window`, the stereo pairs and `gate`. Not every run reads each of them. `validate` refuses a value without effect where it would be taken for a result, and `notes` names others, one sentence for each reason. `tests/settings_effect.rs` changes every setting of the schema in a run of each task: it must change the run, be refused, be in a note, or stand in the list of the test with the reason why it is silent.
   - A run to a set point and a contour run have the same start and part, and each has a block of its own.
   - `external_prior_mode: straight_line` is what the name of E1 meant. `seam_kind` names the kind of seam of a run without a `surface_3d`; a `surface_3d` states the seam itself, and one of another kind beside it is refused. The outlines of the E2 suite are no part of a run: the regression case of E2 and `vg-cli e2-suite` check them.
   - A setting of a task that stands beside the block is refused, with the place where it belongs.
   - There are two older forms: without a `task`, from version 0.2.0 or older, and with the word for the task beside the settings of all of them. `scenarios/read.rs` turns both into the configuration that gives the same run, on every way in. A setting that such a run never read is left out, not refused, because the run does not depend on it, and a note names it if somebody has chosen its value. The seam runner took its safety monitor and its solver from the settings of the contour follower; the conversion copies them into the block of the seam. Version 0.2.0 also checked settings that the run did not read, and some of them by the name of the scenario and not by what ran. `validate` goes by the task, so a file that was refused only for such a reason runs now. `pose_reach` together with `object_follow` was refused and still is.
   - A changed controller can move a run without images to another task. The settings of the new task are then those of a preset, fitted to the tool of the cell, and the start stays. What the user had chosen for the old task is left out with a note. In the Editor any task can become any other one; the server makes the new configuration (`change_task`), and the settings of the old task are kept beside it until the user leaves the page or opens another scenario.
5. **Files are found relative to the cell file.** Shipped cells are also embedded, because the browser build has no file system. The server reads cells only from one folder chosen at start and refuses paths that leave it.
6. **The built-in cell becomes `assets/cells/ur5e-bench.json`** and is loaded like any other. `Workcell::from_cell` takes a cell and the deviations. Every runner takes the cell as an argument; the presets, studies and the Studio pass the built-in one. `crates/vg-sim/src/cell/built_in.rs` is the only file of the program that names the robot, and CI searches the rest for its name, links and joints (`scripts/check_robot_names.py`).
7. **`force_grazing_incidence` is not a deviation.** It changes the laser plane that guidance is given as well as the true one, so it describes another cell. `Workcell::from_cell` rejects it. Step 3 replaces it by a cell file; until then one constructor for it remains.

   **Done (2026-12-27).** The flag and the constructor are gone. The laser is that of the cell `ur5e-grazing-laser`, and `e5_grazing_ray_guard` names it. A deviation of the laser (`normal_tilt_deg`, `offset_mm`) is applied in this cell like in every other one. The old runner ignored it beside the flag, so the conversion of an older file leaves it out with a note.

8. **The run log names its cell**: `ExperimentLog.cell` holds the name and a hash of the cell's content, its robot's manifest and URDF. With the configuration, the seed, the program version (`program`), the platform (`host_platform`; `platform` alone is the carrier of a workpiece) and the hashes of the files that the configuration refers to (`files`: a local workpiece, a frozen prior) it says what a run depends on. The platform has a field of its own, because it is compared on its own: the same program on another platform gives other last digits, another program can give other results. Measured with the regression set on `aarch64-macos` and `x86_64-linux`: 51 of 52 preset logs have another hash, but every gate has the same answer, and the cross-track RMS or final position error, printed for 38 cases, is the same to 0.0001 mm. Golden hashes leave these fields out, like the configuration and the version strings: they compare results, not inputs.
9. **A scenario names the cell that it is made for (2026-12-27).** The optional field `cell` holds the name of an embedded cell; without it a scenario is made for the bench. An explicit choice (`--cell`, the Studio, a request) comes first, and a note then says for which cell the scenario is made. A scenario that names no cell may be made for a cell file of the user, so it gets the note only in another embedded cell. Another name is refused with the hint to use `--cell` or the cell folder: a file named in a configuration would let a request reach the disk (decision 5), and a name that is resolved on one machine only would give another run on the next.
   - **The camera of part following with a fixed camera is the external camera of the cell**, with its pose, lens and uncertainty. The scenario had stated all of them, relative to the table, so its camera replaced that of any cell. The five `g8_*` presets name `ur5e-fixed-camera`. Its pose is the one that the old code computed, with every digit: rounded to nine decimals all five golden hashes change, by at most 8e-6 mm at the tool, and with six decimals by 0.045 mm.
   - What stays in the scenario is an error to simulate, `calibration_mismatch.ext_d_mm` and `ext_drot_deg`, and the point around which the part is searched, `search_center_mm`. That was `aim_mm`, which also placed the camera.
   - **An older file is converted only if its camera is that of a preset.** A changed camera belongs in a cell file, which a program must not write unasked, so the file is refused with the complete fields for it and the command that then gives the same run. This is the one kind of older file that does not run as it is. One such run cannot be repeated: a camera with a sigma of 0, which counts as exact, and an error. A cell with this contradiction is refused, so the message names a sigma as large as the error. The robot moves as before, and only the stated uncertainty differs. A saved log with such a camera is still drawn with it.
   - **An uncertainty that is not known stays unknown.** The covariance of the measured part has a term for the pose of the camera and none for its lens. If the cell neither states the lens as exact nor lists it in `assumed_exact`, sigma and the NEES with the calibration are `null`, a note names the parameters, and the NEES gate of the G8 study fails.

## Steps

Each step is one pull request.

| Step | Change | Check |
|---|---|---|
| 1 | Cell type, loader, validation, the built-in cell as a file, written from the assumed calibration | A test with every deviation set shows that neither the cell nor the assumed calibration changes. Another compares every calibration and frame with the constants before they are deleted. Regression and golden hashes unchanged. |
| 2 (done) | Replace the remaining constants: capsules, link list, home pose, pedestal and table size; `Workcell::new*` removed; `vg-cli run --cell` | Hashes unchanged; no robot name in non-test code outside the assets; the UR5e with other names, link order and folder gives the same log hashes for all presets |
| 3 (done, apart from `id`, which is not a free label yet) | `task` block with the settings of the task; ID-dependent behaviour becomes fields; the external camera's uncertainty is read from the cell and not from the scenario; `force_grazing_incidence` becomes a cell; unknown scenario fields rejected | Hashes unchanged apart from the renamed configuration fields, shown by comparing the logs without the configuration |
| 4 | ABB IRB 1200 cell with different cameras | Pose reach, contour and part following pass gates written down before the first run |

**The singularity threshold in step 4**, fixed before the first run with another robot. `manipulability_threshold` is 0.015 for the UR5e, whose manipulability at the home position is 0.0820. The value depends on the size of the arm, so another robot gets the same fraction, 0.015 / 0.0820 = 0.18, of the manipulability at its own home position. The fraction is not changed to make a run pass.

## Consequences

- The scene format has one owner, `etendue`. A change there needs a new `vg-cell` version only if it breaks existing files.
- Poses are written as translation and quaternion, which is poor for hand editing. The Editor shows millimetres and degrees.
- **Last digit on Linux.** The table position is the same on macOS and Linux, because its forward kinematics uses the Rust `libm`. The one stored number that the two systems compute differently is the rotation of the ceiling stereo pair, in its last digit, and one file cannot match both. Measured on macOS with the digits of Linux: no preset changes its golden hash. Contour following (E4) with only the ceiling pair, which is not a preset, moves by up to 1.4 µm, and by up to 2.8 µm with calibration errors, because the rendered image amplifies the difference; its joints move by up to 4.7e-5 rad.
- **Not checked.** Controllers and the resolver use the robot model's joint count, but only the UR5e has run. Other joint counts are out of scope here.

## Alternatives

- **Our own complete format.** It would repeat the parts of `SceneSpec` that already exist and lose `etendue`'s validation and viewer.
- **Extend `SceneSpec` with roles and uncertainty.** These are guidance concepts, and every other user of `etendue` would carry them.
- **Put the cell inside each scenario.** One change to a camera would have to be repeated in every scenario, and two scenarios could not be shown to share a cell.
