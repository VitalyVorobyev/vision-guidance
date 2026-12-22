# ADR 0020: A cell file and an explicit task type

Status: accepted (2026-12-22)

## Context

The simulator knows one cell. `vg-sim/src/workcell.rs` holds the robot, home pose, table, both cameras, their mounts and two stereo rigs as constants. The arm's capsules are in `photometric.rs` and the link list of the 3D view in `vg-server/src/scene.rs`. Another robot or camera needs a change in Rust.

The task is not explicit either. `runner_kind` infers it from a scenario ID, from optional blocks and from the fidelity tier. A user's own scenario must borrow the ID of a preset and inherits hidden behaviour with it.

`Workcell` already assembles an `etendue` `SceneSpec`, a versioned format with frames, robots, rigs, cameras, lights and parts that rejects unknown fields. Today's instance is built from the **true** calibration, so it must not be saved as the cell file. `etendue` ships an ABB IRB 1200 and an igus ReBeL in the robot format used here.

## Decision

1. **Two files with separate jobs.** The *cell file* says what the system is told about the cell. The *scenario* says what happens in it: task, part, motion, timing, seed, gate, and how the truth deviates from the cell file. A cell file holds assumed values only, so it cannot leak a true one. The simulator derives the true scene from it by applying the scenario's deviations.
2. **Format `vg-cell/1`**, JSON, unknown fields rejected:
   - `calibration_version`: a label of the calibration, which every run log repeats;
   - `scene`: an `etendue` `SceneSpec`, unchanged, so that `etendue` can open it;
   - `roles`: which scene items are the robot, tool link, table, wrist camera, external camera, wrist and external stereo pair, and laser. Robot, tool and table are required. The others are optional;
   - `laser_plane` and `uncertainty`: calibration results. A scene can hold a laser's pose, but not the plane as it was calibrated. The plane is what guidance uses; a laser in the scene is only drawn, and validation rejects a file in which the two disagree. `laser_plane` is optional. Every uncertainty is required, and a stereo pair needs the one-sigma errors of its baseline and vergence: an unknown uncertainty must not read as a small one;
   - `arm_capsules`: pairs of links with a radius, for shadows and later for collision checks. `etendue`'s robot manifest rejects extra fields, so they are kept here;
   - `appearance`, table size, floor height and pedestal size.

   This version also requires: exactly one robot, with its base at the world origin; as `tool`, the tool link of the robot's manifest; a level table, fixed to the world and above the floor; at most one role per camera; the right camera of a pair on the `+X` side of the left one. Sizes, resolutions, sample counts and list lengths have upper limits, because they decide how much memory a run needs: a table size written in millimetres would ask for terabytes. Each rejection names the field.
3. **Missing means missing.** A task that needs a role the cell lacks is rejected by validation with the name of the role. Nothing is filled in with a default camera or laser. `CalibrationSet` still holds a wrist camera, an external camera and a laser plane in every case, so for now `Workcell::from_cell` refuses a cell that lacks one of them, by name.
4. **An explicit `task` in the scenario**: planar contour, seam, pose reach or part following. `id` becomes a free label. Behaviour now tied to an ID (open-loop E1, the E2 suite, the E5 surfaces) becomes a field. The registry stays as the list of shipped presets.
5. **Files are found relative to the cell file.** Shipped cells are also embedded, because the browser build has no file system. The server reads cells only from one folder chosen at start and refuses paths that leave it.
6. **The built-in cell becomes `assets/cells/ur5e-bench.json`** and is loaded like any other. `Workcell::from_cell` takes a cell and the deviations. The `Workcell::new*` constructors call it with the built-in cell and go away in step 2, except what `force_grazing_incidence` needs (7).
7. **`force_grazing_incidence` is not a deviation.** It changes the laser plane that guidance is given as well as the true one, so it describes another cell. `Workcell::from_cell` rejects it. Step 3 replaces it by a cell file; until then one constructor for it remains.

## Steps

Each step is one pull request.

| Step | Change | Check |
|---|---|---|
| 1 | Cell type, loader, validation, the built-in cell as a file, written from the assumed calibration | A test with every deviation set shows that neither the cell nor the assumed calibration changes. Another compares every calibration and frame with the constants before they are deleted. Regression and golden hashes unchanged. |
| 2 | Replace the remaining constants: capsules, link list, home pose, pedestal and table size; `Workcell::new*` removed | Hashes unchanged; no robot name in non-test code outside the assets |
| 3 | `task` field; ID-dependent behaviour becomes fields; `force_grazing_incidence` becomes a cell; unknown scenario fields rejected | Hashes unchanged apart from the renamed configuration fields, shown by comparing the logs without the configuration |
| 4 | ABB IRB 1200 cell with different cameras | Pose reach, contour and part following pass gates written down before the first run |

## Consequences

- The scene format has one owner, `etendue`. A change there needs a new `vg-cell` version only if it breaks existing files.
- Poses are written as translation and quaternion, which is poor for hand editing. The Editor shows millimetres and degrees.
- **Last digit on Linux.** The table position is the same on macOS and Linux, because its forward kinematics uses the Rust `libm`. The one stored number that the two systems compute differently is the rotation of the ceiling stereo pair, in its last digit, and one file cannot match both. Measured on macOS with the digits of Linux: no preset changes its golden hash. Contour following (E4) with only the ceiling pair, which is not a preset, moves by up to 1.4 µm, and by up to 2.8 µm with calibration errors, because the rendered image amplifies the difference.
- **Not checked.** Controllers and the resolver use the robot model's joint count, but only a six-joint arm has run. Other joint counts are out of scope here.

## Alternatives

- **Our own complete format.** It would repeat the parts of `SceneSpec` that already exist and lose `etendue`'s validation and viewer.
- **Extend `SceneSpec` with roles and uncertainty.** These are guidance concepts, and every other user of `etendue` would carry them.
- **Put the cell inside each scenario.** One change to a camera would have to be repeated in every scenario, and two scenarios could not be shown to share a cell.
