# Changelog

All notable changes to `vision-guidance` are documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/).

## [Unreleased]

### Added

- **The speed limits of the delay filter are settings,** and the reason of a command says when one of them is active. `EdgeFilterConfig` has the new public fields `max_part_speed_m_s` (0.08) and `max_part_turn_rate_rad_s` (0.35), and `EstimatedEdgeState` has `velocity_limited`. Code that writes out all fields of these structs has to add them.
- **A new crate `vg-runtime`: contour following in your own program, without the simulator.** `ContourPerceiver` turns an image, its time and the camera pose into an observation. `ContourGuide` turns robot states and observations into commands that say until when they are valid. Neither opens a device, starts a thread or reads a clock. The pose of the camera at an exposure comes with how far it was extrapolated and how far apart the robot states around it are, and it is refused if they do not tell it. The crate page shows the whole loop with two threads. The simulated runs and the replay of recorded images use the same two objects.
- **Pose reach in your own program, without the simulator,** with look-then-move, PBVS, IBVS or the hybrid law, one camera or a stereo pair, with or without the pose filter:
  - `PoseReachGuide` in `vg-runtime` takes the goal as the task defines it, robot states and measured points. The points can come from your own detector, for example of printed markers, and be others in every image. `PoseReachPerceiver` measures a part of known outline in an image.
  - `PoseReachGuide::goal_reached` says when the guide itself takes the goal as reached: three exposures in succession show the camera within 0.5 mm and 0.2° of it. A hold is never the goal, and neither is a pose that the pixels do not tell, for example of a small part with IBVS. Its documentation has the largest errors that were left, per law.
  - `part_pose_from_pixels` in `vg-control` gives the pose of a part from the pixels of its points alone, or nothing if they do not fix it.
  - Points off the plane of the part are refused where a law takes the part as flat. Nothing said before that the pose would be wrong.
- **Following a seam with a laser line in your own program, without the simulator:**
  - `SeamPerceiver` in `vg-runtime` measures the seam in an image of the wrist camera, or in the points of a laser profile sensor. Its documentation says in which frame the points have to be, and that the calibration has no role of its own for such a sensor yet.
  - `SeamGuide` approaches a start that you give, searches, locks and follows. `find_seam` and `find_seam_in_pair` give the start from the images of a fixed camera. `SeamPerceiver::check_overhead` compares the laser line with the image of an overhead camera.
  - The guide does not know where the seam ends. There it holds and stops, as after every loss.
- **Following a part, and bringing a tool to a part that a fixed camera sees, in your own program without the simulator:**
  - `PartFollowGuide` in `vg-runtime` keeps the wrist camera at a pose over a moving part, or moves a tool or a held part to its goal at the part (`PartGoal`). With a fixed camera no wrist camera is needed in the calibration.
  - `PartFollowPerceiver` searches for a part of known shape and tracks its edges. A detector of your own can take its place, or only find the part.
  - A fixed camera can be told the shape of the arm (`ArmMask`), so that the edges of the arm do not count as edges of the part.
  - Refused before the arm moves: a goal or a tool more than 1 m away (such as one in millimetres), a camera or a flange under the part, a tool more than 10 mm under it, and a goal from which the wrist camera does not see the middle of the part. A tool pose in the wrong direction (the flange in the tool) is not recognised. Compare `PartFollowGuide::tool_pose_at` with the real tool before the first motion.
- **The documentation of `timing.dropout_windows` says what it simulates:** the detector finds nothing, and the controller is told so. A camera that goes silent is another case, which the book describes now.
- **A stop has the new cause `robot_state_lost`** if the joint angles of the robot were missing or too old for too long. Simulated runs have no such stop.
- **`PerceptionError::is_wrong_setup`** tells a calibration or setting with which a function cannot run from an image in which it found nothing. A simulated run ends with the first and counts the second as a lost frame, in pose reach and in the search in the overhead image.
- **`face_normal_cam` in `vg-control`** gives the normal of a part's face on the side that the camera sees.
- **A new goal: a guidance library to embed in your own program** ([`docs/ROADMAP.md`](docs/ROADMAP.md)). Two decisions go with it: a guidance session does no input or output ([ADR 0023](docs/dev/adr/0023-session-api-without-io.md)), and a task is complete only with seven parts, from the theory to the steps on a user's own cell ([ADR 0024](docs/dev/adr/0024-task-contract.md)).
- **Literature by method** in [`docs/literature/topics/`](docs/literature/topics/): calibration, pose from points, calibration errors in filters, motion limits, model tracking, seams and conveyors, reporting of accuracy, learned proposers and learned servoing. The index has 61 new entries.
- **One script runs the verification gates (#330):** `python3 scripts/run_gates.py`. It prints the commit and the output of every gate, counts the tests, and ends with the names of the gates that failed and exit code 1.
- **A scenario can name the built-in cell that it is made for** in its field `cell`; without it, it is made for the bench. `--cell`, the Studio or a request can choose another one, and a note then says for which cell the scenario is made. A scenario without `cell` gets the note only in another built-in cell, because it may be made for your own. New built-in cells: `ur5e-fixed-camera` and `ur5e-grazing-laser`. The cell menu of the Studio starts with "As the scenario says".
- **The Studio says before a run that the chosen cell is not the one that the scenario is made for,** in the cell menu, in the list of scenarios and beside the run.
- **The Editor has sliders for the calibration error of the external camera** in a run that this camera guides.
- **A scenario of your own shows its name wherever the Studio names its run,** with the scenario that it comes from and the number of changes beside it. `vg-cli run` and `replay` print it as `name="…"` below the line `scenario=…`.

### Changed

- **Following a part is more careful with wrong views and wrong goals.** The results of the presets do not change.
  - An exposure that arrives twice counts once. Before, one wrong view that came three times moved the arm to the wrong place.
  - Views that contradict the track start it again only if they span at least 50 ms. Before, three images were enough, which is 4 ms at 500 images per second.
  - A part that is seen somewhere else than expected, in views that do not agree on a new place, makes the arm hold, and the reason says how far off it is. This is so for a part that moves although the filter settings say that it stands still. Before, the arm went to the old place without a word.
  - A goal that is more than 1.5 m away holds and then stops the arm. Before, the arm set off at its speed limit.
  - A hold becomes a stop after 5 s at most, also if `max_dropout_s` is longer.
- **Breaking: a run that follows a part refuses settings with which a check does not work,** for example `reinit_after_rejects` below 2, or a `max_coast_s` above 1 s with the wrist camera. With a fixed camera up to 60 s are taken, but only if the filter settings keep the predicted place of a hidden part good to 20 mm (one sigma) for that time.
- **Every simulated run says when it leaves images out** because the joint angles at their time stamp are not known (`image_without_pose`). Before, only the laser runs did.
- **Breaking: a calibration holds only the sensors that are there.** In `vg_core::CalibrationSet` every camera, stereo pair, the laser plane and the table is optional, with the names of the cell file:
  - `eye_in_hand` is now `wrist_camera`, `external` is `external_camera`, `stereo_eih` is `wrist_stereo` and `stereo_ext` is `external_stereo`. `world_se3_table` is an `Option`.
  - `CalibrationSet::new` and `with_wrist_camera`, `with_table` and so on build one. Accessors of the same names as the fields return the part or the new error `MissingRole`, for example "the calibration has no external camera".
  - Functions of `vg-perception` and `vg-control` return `MissingRole` when the calibration lacks what they need. Both error enums, `CoreError` and `SimError` have a variant for it. These return a `Result` now: `GuidedPoint::tool0_se3_point`, `PoseReachTask::goal_pixels`, `TargetPoseFilter::world_se3_part` and `CalibrationMismatch::apply_to_true`.
  - **Files with a calibration, such as the manifest of a replay dataset, need the new names.** Such a manifest has `schema_version` 2 now. An older one is refused, with both versions in the message, and not converted. Cell files, scenarios and saved logs stay as they are.
- **Breaking: a replay dataset needs the joint angles of every frame.** The home position took the place of missing ones, and the commands were then those of another pose. The error names the frame.
- **The recovery of a simulated contour run uses only what a real program knows.** It compared the part with the last image in which the simulator drew no occlusion, and now with the last one in which the edge was measured. It also used the true exposure time where a program has only the time stamp. No published result changes.
- **What perception notices beside the edge arrives with its observation,** no longer before it. A contour run that stops because one camera of a stereo pair is turned stops one delivery later, 20 ms in our runs.
- **The lock on a seam counts exposures, not results.** `Surface3dController` counted a result again that came twice under another number, so one image could lock. It has the new functions `hold`, `note_arrival` and `reset_track`.
- **The reason of a hold or a stop says why the laser line was lost:** too few points, a camera that looks along the light sheet, or a line that does not show the joint. `LaserTrackOutcome` has the new field `loss`.
- **A laser run stops for a wrong calibration when the result of the image arrives,** and not at the moment of the exposure. The run `e5_cross_sensor_calib_watchdog` stops after 0.12 s instead of 0.10 s, and its stand-off error (RMS) is 5.22 mm instead of 4.41 mm ([results](docs/dev/results/laser-seam.md)).
- **Breaking: a limit that is none is refused.** A time limit, speed limit or threshold that is not a number switched its check off: with `max_stale_s` at infinity the arm moved on one old image for as long as the run lasted. The guides and perceivers of `vg-runtime` return `InvalidSetting` for such settings, and for those outside their range. So does `ContourGuide` for a camera stand-off that is not above 0 and finite. `SafetyConfig::check` holds the range of the times for all: `max_stale_s` at most 1 s, `max_dropout_s` at most 5 s. A scenario is checked with it too.
- **The start of a seam gives the direction of travel.** The guide took the +x axis of the camera: with a start along -x and the camera over the seam it went 94 mm along +x, and an approach ended with up to 167° left to turn. Now the approach ends when the camera is also turned to within 3°, and a seam that runs at more than 30° to the start is refused with the reason. The direction of travel stays through a loss and a restart and follows the bends of the seam; the comparison begins again after each. The sign of the tangent in an observation does not matter.
- **`SeamGuide::approach` refuses a start that leads into the part:** a normal that points away from the camera, a start more than 1 m away, and a way on which the tip of the tool comes more than 10 mm under the surface. Without a robot state at the call, the first command decides, before the arm moves.
- **A simulated laser run says when it leaves an image out because there is no pose for its time stamp,** with the new event `image_without_pose`.
- **Breaking: `LaserTrackOutcome::overlay` is an `Option`,** because the new `LaserSeamTracker::extract_from_profile` has no image.
- **Breaking: the trait `GuidanceLaw` has the new functions `hold`, `note_arrival`, `restart` and `boxed_clone`,** and demands `Debug`. A law can now hold for a reason from outside, judge a time stamp when it arrives, and begin again.
- **A simulated pose-reach run does not use an image whose time stamp has no known robot pose,** for example with a camera clock that is 0.2 s ahead. It used to take the pose from the nearest time of the run. A hold says why the part was not found. No published result changes.
- **The log of a pose-reach run calls a measurement too old by the limit of the law that runs.** It used that of `pbvs` for every law.
- **Breaking: `pixel_in_view` is in `vg-core`** and no longer in `vg-sim`.
- **Breaking: joint angles that do not fit the robot, or are not finite, are `ControlError::InvalidInput`.** A wrong number of them was a panic, and a value that is not finite gave a hold. These now return a `Result`: `DlsVelocityResolver::resolve`, `FovReferenceGovernor::govern` and `govern_pixels`, `cartesian_pose_error_cam`, `cartesian_pose_error_frame`, `cartesian_pose_twist`, `OpenLoopPathController::step`, `ObjectFollowController::step`.
- **The time of every step that ends in an error counts as a hold,** in all guidance laws and followers except the open-loop path, which has no clock. After `max_dropout_s` of it the next good step finds a latched stop. Before, four pixels in one place or a lens model that cannot be built gave errors without end, and the next good image moved the arm.
- **Breaking: the covariance of a part pose is optional.** A pose that the image does not fix is `Lost` and has none. It used to claim near-certainty in five directions.
- **Each task has a block of its own settings.** `task` in a configuration is a block with the `kind` of the task, `planar_contour`, `seam`, `pose_reach`, `part_following` or `set_point`, and the settings that only this task has. Beside it stand those that several tasks share, for example `render`, `timing` and `gate`. A setting of another task is refused, and the message names its place. What a run does no longer depends on the name of its scenario: `seam_kind` and `external_prior_mode: straight_line` say what the names of the seam scenarios and of `e1_external_line_open_loop` meant.
- **Files and saved logs of version 0.2.0 and older give the same run as before.** A setting that such a run never used is left out, and a note names it if somebody had chosen its value. Such a setting no longer stops the run if its value is wrong.
- **The fixed camera of part following is the external camera of the cell,** with its pose, lens and uncertainty. Before, such a run had a camera of its own and ignored the one in the cell file. `task.static_camera` keeps the search, the tool and the mask; `aim_mm` is now `search_center_mm`, and an error of the camera is `calibration_mismatch.ext_d_mm` and `ext_drot_deg`. With `--cell` these scenarios now use the camera of that cell, and they fail if it is not made for them.
- **The one exception for older files: a fixed camera that somebody has changed is refused,** because it belongs into a cell file now. The message has the fields for that file and the command that gives the same run. If the file gives the camera an error and an uncertainty of 0, its run cannot be repeated as it was; the message says so and names an uncertainty with which the robot moves as before. A saved log with such a camera is still shown.
- **The Studio shows a refusal with settings to paste line by line,** with a button that copies it.
- **`laser_mismatch.force_grazing_incidence` is gone.** This laser is that of the cell `ur5e-grazing-laser`; older files are converted.
- **`custom_title`, the name of a scenario of your own, has at most 80 characters, at least one that can be seen, and no line breaks or other control characters.** The Editor refuses another one. In a file, a saved log or a run request it is replaced, and a note says so.
- **A run with a fixed camera states no uncertainty of the part if the cell leaves an error of the camera's lens open.** A note names the parameters. `uncertainty.assumed_exact` is used for this camera.
- **API:** entries of `GET /api/scenarios` have `cell`, `GET /api/cells` lists several built-in cells, `sigma_pos_mm` can be null, and a run has `changes_total`, because the list `changes` is cut after 12.
- **`vg-cli run` names changed settings that the run does not read,** with the reason.
- **API:** errors name a moved setting by its new place, for example `task.part_tilt_deg`. `default_controller` of a scenario is null if its task has no such setting.
- **In a cell with a tool a run can change between contour and set point.** Before, it was refused because of the tool gap or the stand-off.
- **`e2_unknown_contour_suite` checks only its own run.** The outlines of the four parts of the suite, one of which is the kidney of this scenario, are checked by `vg-cli e2-suite` and by the regression set, so a changed run of the scenario no longer fails because of them.
- **`POST /api/read-config` answers `{config, left_out, notes}`** instead of the configuration alone.
- **API:** `POST /api/change-task` gives a configuration another task, controller or fidelity, and says what it kept of the old one. `notes`, the changed settings that a run does not read, are in the answers of `/api/preview-scene` and `/api/read-config`, in runs and in saved logs. Each entry of `GET /api/scenarios` has `with_controller`, the settings that a run request can have with each controller.
- **Overrides that a run would not use are refused:** `--estimator` on a seam run, and `bound_mpc` on a run that does not follow a planar contour. Before, they were accepted without effect.
- **The Studio shows a changed or renamed scenario as what it runs,** by its `task` and not by its name. A change of the task in the Editor brings the complete settings of the new one, taken from a scenario of that task and fitted to the cell and its tool. The settings of the old task come back with it. A shared setting that somebody has changed stays, and if the new task cannot have it, the refusal names it. Saving names what is kept, because the saved scenario does not have it. The Editor and the page of a run name changed settings that the run does not read.
- **API:** `GET /api/scenarios` has the `task` of each scenario. A run has a `description` with its tags, pipeline and fidelity note, and for the log of an older version the configuration as this version reads it.
- **A scenario configuration with a setting that does not exist is refused** by `vg-cli run --config` and by the Studio server. The message names such settings by their paths, at most 20 of them, and suggests the ones that may be meant. Before, it was ignored without a message. The Editor can open such a scenario without these settings. A saved log with them is still shown, and its note says that the run cannot be repeated with them.
- **The README says what this is:** a workspace for robots that are guided by cameras, developed in simulation. It lists the implemented guidance laws, tasks, perception and evaluation with their methods, and says which of them steer the simulated robot, which are options and which run offline. It describes each crate and how to use one in another program.
- **A new page of the book, "Running the Studio",** covers how to start it, its workspaces, and how to use your own 3D part and robot cell. The README keeps the download and the commands from source.
- **The book is corrected:** results repeat exactly on the same platform, not on every machine, and the Studio needs one process, not two. It names the four scenarios in which perception gets a disturbed copy of the truth, and the cases in which a controller moves without asking the safety monitor.
- **The book said that no guidance law rejects a tilted camera mount. That holds only for rendered images,** where the corners come from an outline fit that cannot represent the tilt. With corners measured directly in the image, the unfiltered image-based and hybrid laws reject a tilt of 1° as far as the noise of the corners allows. Chapter 5, the pose-reach results and the open problems now say so, with the measured numbers.
- **The roadmap describes the next phase:** the robot stops when it should, and each task gets a configuration of its own.
- **Dependencies updated** in `Cargo.lock`, `ml/uv.lock` and `web/bun.lock`, within the versions that the manifests allow, with TypeScript 7.1.2, Playwright 1.66.1 and wasm-bindgen 0.2.131.
- **etendue 0.5.0, calib-light 0.4.0 and vision-calibration-core 1.6.1.** Every preset runs as before. `etendue` now knows a polarising film on a camera; a cell file with one is refused, because the simulator does not use it.
- **`vision-metrology` 0.5.0** (was 0.4.2). With spatter the laser tracker reports a wrong stripe in 2.4 % of the image rows instead of 3.8 %. The seam scenes pass in the same 194 of 371 runs. A stripe with about 17 grey levels of contrast, which no scenario has, is found in 95.6 % of the rows instead of 98.3 %. Every preset passes or fails as before. `e6_prior_guided_acquisition_moved` gets worse at its own seed: cross-track RMS 0.180 → 0.205 mm, 95th percentile 0.296 → 0.372 mm. Over 200 seeds its mean RMS shows no change (−0.002 mm, standard error 0.021 mm). `e4_specular_glare` and `e5_spatter_and_moving_seam` change by about 1 %.

### Fixed

- **A run with a survey of the scene goes on also if the camera clock is wrong.** With `timing.clock_offset_s` it stayed in the survey until its end, because it compared a time stamp with the true time.
- **Look-then-move holds and stops when the control clock goes back or gives no finite time.** After its one image it no longer asked the clock, and the arm moved on. No scenario has such a clock.
- **Pose-based servoing holds when the measured normal contradicts the points of the part,** which means that it is turned by more than 90° from the normal of the estimated pose. It used to follow a mirrored pose. A normal without depths is compared with the pose on the table.
- **An invalid measured depth gives no part pose.** If one depth was missing, not finite or at most 20 mm, the pose came from the table plane without a word, and the arm followed it.
- **A part seen at a flat angle beside the optical axis keeps its pose.** The pose filter and the stereo measurement of pose reach turned its normal the wrong way, so there was no pose.
- **A frame with a number that is not finite no longer spoils the pose filter or the delay filter.** One such pixel or edge point made every later good frame useless.
- **`vg-cli replay` escapes line breaks and control characters in the texts of a log.** A log from somebody else could print a second line `scenario=…` or change what the terminal shows.
- **Every hold ends in a stop (#221).** Too few points, a failed look, a degenerate view or a joint velocity that cannot be computed held the robot without a time limit. Now the safety monitor judges the command itself, and the stop comes after `max_dropout_s` (0.5 s).
- **A view that is lost again and again ends in a stop (#224).** Time on hold adds up, and motion takes it away only while the newest image shows the target and is used; before, one good image cleared the count. Motion on a prediction changes nothing. A robot whose view is current at least as long as it holds does not stop. No scenario changes. Runs with an image delay at the age limit, which failed before too, now stop earlier or stop at all: the contour run from 220 ms, the pose run from 230 ms. The seam search ignores positions that are less certain than `max_pos_sigma_mm`.
- **Only an image whose edge the delay filter accepts ends a hold (#296).** With a slow camera and a long prediction, the filter moved a robot that already held by up to 29.7 mm, and the stop could come 0.25 s late.
- **A stop before the view is lost fails a scenario that expects a stop for the lost view,** also when the exact time of the stop cannot be computed. This does not cover images that are lost at random, or a gap that hides no image.
- **`max_dropout_s` has to be positive.** A configuration with 0, a negative value or NaN is refused, and the message names the field.
- **A pose-reach run that fails only by a general limit of its gate** no longer shows "Pass" in the Task tab of the Studio. The tab names every limit that a run fails, also beside those of the task.
- **The Studio compares runs "with and without feedforward" only when no other setting differs.**
- **A tiny search step no longer keeps a run busy practically without end.** One search for a 3D part tries at most 1,000,000 positions, about ten times the largest search of a scenario. The refusal names the smallest step. Other settings of the search have limits too: in `task.tracker`, `max_samples` 10,000, `passes`, `iterations` and `detect_refine_top` 100, `detect_yaw_steps` 360, `search_radius_px` and `refine_radius_px` 1000 px; `task.scene.search_refine_top` 100 and `task.detect_half_extent_mm` 500 mm.
- **A seam run with adaptive speed whose highest speed is below its lowest is refused.** Before, it ended in a crash.
- **An error of a camera whose uncertainty is 0 in the cell is refused before the run,** with the names of both settings. Before, the run ended in an internal error that named neither.
- **API:** `POST /api/live` says why a request cannot be read, and refuses a scenario that does not fit the cell before the run starts.
- **The uncertainty check of the study of fixed cameras fails if a trial has no value.** Before, such a trial was left out of the mean.
- **Undoing the controller in the Studio brings back the settings that it had taken out.** In the Editor, a tool gap is kept while the run is in a cell without a tool.

## [0.2.0] - 2026-12-24

A release for people who see the project for the first time. The robot moves as in 0.1.0; what changed is what you see. Everything is still simulated, and no real robot is moved.

### Added

- **Five runs to try in the browser,** without installing anything: <https://vitalyvorobyev.github.io/vision-guidance/demo/> shows the Studio with recorded simulations.
- The README shows what the camera corrects: a chart of the same contour with and without camera feedback, and new clips from close by.

### Removed

- **Parts that led nowhere:** the MapMaker tab, the study of paths on part variants (L4), the sequence study (L3), and the comparison with an embedded device that never existed. With them go their commands (`l3-export-seq`, `l3-eval`, `l4-export-spec`, `l4-eval`, `diff-embedded`), the `/api/learned/l4/*` and `/api/runs/{id}/mapmaker` routes, the options `--l4-dataset-dir` and `--l4-priors-dir`, and their data. The measured results stay in `docs/dev/results/learned.md`.

### Changed

- **Open work is only in the GitHub issues.** `docs/BACKLOG.md` is gone, and the roadmap is one page: the goal, this phase and the next. What nobody plans is closed with the label `later`.
- **The Studio can be read without knowing its codes.** Scenarios have plain titles, and five runs to start with are at the top of the list. The slugs stay, and a link or a saved run may name any scenario, also one that the list does not offer.
- The three laser seam scenarios that fail are no longer offered as showcases: `e5_curved_surface_seam`, `e5_variable_gap_adaptive_speed` and `e5_spatter_and_moving_seam`.

### Fixed

- **Without WebGL only the 3D view is replaced by a message (#339).** Before, the whole page went blank.
- **On a phone the Studio shows the camera image.** Before, it had no height there.
- **The image of the ceiling camera no longer carries lines of the wrist image**, which lay beside the part in laser runs, pose reach and part following.

### Known limitations

- **Laser seams are still the weakest task** (#226). Three of the included seam scenarios fail. A new start of the seam passed 1,746 instead of 1,129 of 2,362 test runs, but missed two of the eight limits that were set before the test, so it is not included.
- The other limitations of 0.1.0 remain. They are in `docs/dev/status.md`.

### Downloads

Archives for Linux (x86-64), Windows (x86-64) and macOS (Apple silicon), without installation. They are not signed; `README.txt` in the archive says how to start them. They contain saved results of SAM 2.1, SAM 3 and DINOv3 on simulated images, not the models. The crates are not on crates.io.

## [0.1.0] - 2026-12-24

First release. The Guidance Studio simulates a robot arm that is guided by cameras and shows every run in the browser. Everything here is simulated: it moves no real robot, and its results do not show the accuracy of a real cell.

### What you can do

- **Try guidance tasks:** reach a pose relative to a part, follow a flat contour, follow a weld seam with a laser line, follow a moving 3D part, and guide a tool with a fixed camera. 52 scenarios are included.
- **Use your own cell.** A checked JSON file describes robot, cameras, laser, table, tool and calibration errors. Included are a UR5e and two cells with an ABB IRB 1200. The book explains every field.
- **Guide the tip of the tool** in contour runs, also when the camera is beside it or tilted.
- **Change every setting** in a form that explains it, and see at the field why a value is refused.
- **Compare** guidance laws, sweep the delay, and run many trials with one click.
- **Save a run and open it later.** The file names its program, its cell and the content of its files, and says when it cannot be repeated exactly.

### What a run tells you

- A run says why it failed or stopped. It fails if a joint reaches the limit of its position, if the tool leans too far, or if a limited error was never measured.
- A run that has to stop is judged by whether it stopped in time and how far the tool still moved.
- Two hashes per scenario show whether a change of the program moved the robot.

### Known limitations

- **Laser seams are the weakest task.**
  - Three of the included seam scenarios fail (#226), and in a set of 1,181 harder simulated runs less than half pass.
  - A plate or step beside a V-groove shifts the measured seam point, up to 5.7 mm in simulated images, and the run does not report it.
  - After an overhead look at a panel that leans by up to 15°, a torch can hit the panel before the laser sees the seam (#329). Such a run can still pass.
- **At constant speed, 11 of 30 new moving parts end in a stop.**
- **The first pose of a part can be wrong** (#257): about 0.1 % of the starts of one part, 3 to 4 mm too high, when the lamp is not where it is in the built-in cell. The robot often refuses to start when only a part of the piece is in the image.
- **The stated uncertainty is not calibrated.** With the errors of two real arms the position of a part is off by 1.2 and 3.7 mm.
- **Contour runs reach the limit of the joint acceleration in many steps** (#335). A real robot would smooth such commands.
- **The Studio needs WebGL** (#339). Without it the page stays blank.
- **No contact, no collision check and no path planning.**

### Downloads

Archives for Linux (x86-64), Windows (x86-64) and macOS (Apple silicon), without installation. They are not signed; `README.txt` in the archive says how to start them. They contain saved results of SAM 2.1, SAM 3, DINOv3 and PE-Core on simulated images, not the models. The crates are not on crates.io.
