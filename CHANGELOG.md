# Changelog

All notable changes to `vision-guidance` are documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/).

## [Unreleased]

### Changed

- **A laser seam is followed only after its direction is measured (#226).** The first 14 mm got an invented direction, and the tool turned by it. Now the tool follows the seam when its direction is known to 1°, and the run stops if that is not so after 18 mm. This stop is new: it comes with much image noise, and in about one of five overhead looks at panels that lean by up to 15°. `e5_curved_surface_seam` and `e5_variable_gap_adaptive_speed` pass now. A moving seam still fails.
- **A groove gives a seam point only with surface at the same height on both sides and two flanks that reach it.** A plate beside the groove moved the point by up to 5.7 mm without a sign, and a notch between pieces of spatter counted as a groove. A panel that is curved across the seam with a radius below about 500 mm, and a groove without the shape of a V, give no point now, and the log says why.

### Fixed

- **A groove that is only partly in the laser line** gave a point up to 2.5 mm off. Now there is none until both edges are seen.
- **Spatter beside a lap joint** no longer changes the measured step.
- **The point of a V-groove** no longer moves to the side when the tool is turned.

### Known limitations

- **Two raised plates, one on each side of a groove**, still give a point that is as wrong in height as they are high, if the strip between groove and plate is about as wide as the plate is high (18 of 400 synthetic profiles with random plates).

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
