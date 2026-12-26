<h1>
  <a href="https://vitavision.dev/">
    <picture>
      <source media="(prefers-color-scheme: dark)" srcset="book/src/img/vv-favicon-dark.svg">
      <img src="book/src/img/vv-favicon-light.svg" alt="vitavision.dev" height="48" align="left">
    </picture>
  </a>
  &nbsp;vision-guidance
</h1>

Part of the [vitavision.dev](https://vitavision.dev/) computer-vision atlas.

[![CI](https://github.com/VitalyVorobyev/vision-guidance/actions/workflows/ci.yml/badge.svg?branch=main)](https://github.com/VitalyVorobyev/vision-guidance/actions/workflows/ci.yml)
[![Book](https://github.com/VitalyVorobyev/vision-guidance/actions/workflows/book-pages.yml/badge.svg?branch=main)](https://vitalyvorobyev.github.io/vision-guidance/)
[![Live demo](https://img.shields.io/badge/demo-live-2ea44f)](https://vitalyvorobyev.github.io/vision-guidance/demo/)
[![Latest release](https://img.shields.io/github/v/release/VitalyVorobyev/vision-guidance)](https://github.com/VitalyVorobyev/vision-guidance/releases)
[![MSRV](https://img.shields.io/badge/MSRV-1.93-blue.svg)](https://blog.rust-lang.org/2026/01/22/Rust-1.93.0/)
[![License](https://img.shields.io/badge/license-MIT%20OR%20Apache--2.0-blue.svg)](#license)

**A Rust workspace for robots that are guided by cameras.** It holds guidance laws, perception, a simulator of robot cells, an evaluation that is independent of both, and the Studio, a web application that shows every run. Use it to try camera guidance in simulation, also with your own 3D part or robot cell, or take single crates into your own program.

It is simulation-first. There are no drivers for robots or cameras, and this code has not moved a real robot.

**[Try it in the browser](https://vitalyvorobyev.github.io/vision-guidance/demo/)**: five recorded runs of the simulator, nothing to install.

[![A robot arm follows a dome on a moving plate. Something covers the camera, the robot waits, and it catches up when it sees the part again. The inset shows the camera image with the edges that were found](docs/media/g7.webp)](https://vitalyvorobyev.github.io/vision-guidance/demo/)

*Simulated: no real robot and no real camera. Follow a moving part while something hides it for 0.6 seconds. Cyan is where the robot believes the part to be.*

## What the camera corrects

![Two lines over time. When the part jumps after 2 seconds, both robots are about 2 and 3 mm beside the edge. With camera feedback the error is back near zero after half a second. Without it, the robot ends 3.3 mm beside the edge](docs/media/feedback.svg)

Both robots plan the same path from one image of the ceiling camera. Then the part jumps by 4.5 mm and turns by 2°. The robot that keeps looking corrects itself; the other follows the old plan. *(Tier B simulation, seed 401, one run each.)*

| Follow a contour | Reach a pose above a part | Follow a weld seam |
|---|---|---|
| ![The camera on the wrist follows the edge of a curved part](docs/media/e4.webp) | ![The camera image shows a turned part; the robot moves until the part lies where it should](docs/media/g1.webp) | ![A laser line falls across a seam on a tilted panel, and the kink of the line shows where the seam is](docs/media/e5.webp) |

Every picture is a run of the Studio, the web application of this project. The inset is the image that the robot worked from.

## Features and algorithms

*In the loop*: steers the simulated robot in at least one of the 52 scenarios. *Option*: can be switched on for a run, but no scenario uses it by default. *Offline*: works on stored images, outside a loop.

### Guidance laws

Four laws for one task, to reach a pose relative to a part. All four run in the loop, and you choose one per run. [Chapter 5][ch5] derives and compares them.

| Law | What it does | Method |
|---|---|---|
| Look-then-move | Looks once, then moves there without looking again | Pose of the part from the first usable image, then joint feedback only |
| Position-based (PBVS) | Measures where the part is in every image and closes the remaining distance | Pose from image points by ray–plane intersection, or by a Kabsch fit if depth is measured |
| Image-based (IBVS) | Moves image points to where they should be, without computing a pose | Interaction matrix of three or more points |
| Hybrid 2.5D | Turns by geometry and centres in the image | Homography of a plane whose normal is known |

### Tasks

All of them run in the loop.

| Task | What it does | Method | Explained in |
|---|---|---|---|
| Follow a contour | The wrist camera guides along an edge on a plane, also when the part moves | Feedforward along the curve, feedback on side offset and heading; a Kalman filter makes up for the delay of the image | [7][ch7], [8][ch8] |
| Follow a weld seam | Approaches, searches for the seam and follows it in six degrees of freedom | Laser stripe on the wrist, control relative to the measured surface | [7][ch7] |
| Follow a moving 3D part | Keeps the camera at a fixed pose relative to the part | Constant-velocity Kalman filter on SE(3), PBVS on the predicted pose, velocity feedforward | [13][ch13] |
| Guide a tool with a fixed camera | Brings the tool to a part, even when the arm hides the part | The same follower; edges behind the predicted arm are left out | [13][ch13] |

### Motion and safety

| Function | Method | Status | Explained in |
|---|---|---|---|
| Joint velocities from a camera motion | Damped least squares, with more damping near a singular pose; speed limits | In the loop | [3][ch3] |
| Stop when the camera sees nothing | Zero velocity when images stay missing or become too old, and a stop that stays if the loss lasts. Some holds do not end in a stop yet. Not a certified safety function | In the loop | [10][ch10] |
| Keep the part in the image | Predicts the image points and changes a motion that would lose them | In the loop for 3D parts, option for pose reach | [5][ch5] |
| Smooth the pose of a part at rest | Low-pass filter that also makes up for the delay | Option | [5][ch5] |
| Slow down on a contour | Takes the fastest of seven speeds whose predicted error stays small enough | Option | [7][ch7] |

Nothing here avoids joint limits or collisions, or uses spare joints.

### Perception

| Function | Method | Status | Explained in |
|---|---|---|---|
| Edge near the tool | Subpixel edge tracking along an expected outline | In the loop | [6][ch6] |
| Pose of a flat part | Edges, then ICP registration to the nominal outline from several start angles | In the loop | [6][ch6] |
| Unknown outline | Threshold, then subpixel edges, in one image of the ceiling camera | In the loop, at the start | [6][ch6] |
| Straight line | Line segment detector on one image of the ceiling camera | One scenario, which then moves without feedback | [6][ch6] |
| Find a 3D part from its CAD model | Oriented chamfer search over position and yaw on a known plane, then a check of the edges; it refuses to choose between two parts that fit equally well | In the loop | [13][ch13] |
| Track a 3D part | Visible model edges, robust Gauss–Newton on SE(3) with a covariance | In the loop | [13][ch13] |
| Weld seam in a laser stripe | Triangulated profile; V-groove, lap joint or fillet | In the loop | [7][ch7] |
| Find a lost edge again | Image shift, then shape matching that the wrist camera must confirm | In the loop | [10][ch10] |
| Stereo pair, on the wrist or fixed | Matching along epipolar curves, triangulation with a covariance | Option | [10][ch10] |
| Tell parts of the same shape apart | Brightness and texture against one taught image | Option | [13][ch13] |
| Learned models: SAM 2.1, SAM 3, DINOv3, PE-Core | Propose a region to search; the pose always comes from image edges. Nothing is trained here | Offline. One scenario replays stored proposals, and the Studio can request one at the start of a run | [11][ch11], [13][ch13] |

### Simulation and evaluation

| Function | What it covers | Explained in |
|---|---|---|
| Robot cell | Robot, cameras, table, laser, tool and their uncertainties, read from one JSON file. The built-in cell has a UR5e, and there is an example with an ABB IRB 1200 | [Cell file][cell] |
| Arm | Limits on joint position, speed and acceleration, with optional lag, delay and joint errors | [3][ch3] |
| Images | Exact points with noise, or drawn images of flat parts, 3D parts and laser stripes, with lens distortion, glare, shadows and sensor noise | [4][ch4] |
| Time | Exposure, delay and lost frames; sweeps over the delay | [8][ch8] |
| Scoring | Compares perception and control with the simulated truth, which they never receive, and tests whether the reported uncertainty matches the error | [9][ch9] |
| Statistics | Monte Carlo runs of the guidance laws; paired studies over many seeds, with confidence intervals | [5][ch5], [13][ch13] |
| Regression | Every scenario is compared with a stored result; the same scenario and seed repeat exactly on the same platform | [Scenarios][ch14] |
| Recorded images | PNG sequences are replayed through the edge tracker, without a robot | [12][ch12] |

## Workspace

```text
   true world (vg-sim): robot, parts, disturbances
          │  observations: exact points | synthetic image
          ▼
   perception (vg-perception): assumed calibration only, never truth
          ▼
   guidance laws and controllers (vg-control), safety monitor
          ▼
   bounded kinematic actuator ──► next simulation state

   An independent evaluator (vg-eval) compares every stage against the truth.
```

| Part | Contents |
|---|---|
| `vg-core` | Frames and units, observations with time stamps, the run log. The true and the assumed calibration have different types |
| `vg-perception` | From an image to an edge, a pose or a seam |
| `vg-control` | Guidance laws, followers, filters, joint velocities, safety monitor |
| `vg-sim` | Robot cell, arm, moving parts, images, delay |
| `vg-eval` | Scenarios, the closed loop, scoring, regression set |
| `vg-studies` | Studies over many seeds and on recorded images |
| `vg-server`, [`web/`](web) | The Studio: local server and web page |
| `vg-wasm` | The project's Rust code in the browser, for the demos in the book |
| `vg-cli`, `vg-program` | Internal: command line for development, version of the running program |
| [`ml/`](ml/README.md) | Optional Python program that runs the learned models |

Four libraries do the groundwork: [`etendue`](https://github.com/VitalyVorobyev/etendue) (robot kinematics and scene), [`vision-metrology`](https://github.com/VitalyVorobyev/vision-metrology) (edges, contours, shape matching, laser stripes), [`calibration-rs`](https://github.com/VitalyVorobyev/calibration-rs) (camera model) and [`calib-light`](https://github.com/VitalyVorobyev/calib-light) (light, materials and sensor noise).

### Use a crate in your program

`vg-perception` and `vg-control` do not depend on the simulator. Nothing is on crates.io, so depend on a release tag:

```toml
[dependencies]
vg-core = { git = "https://github.com/VitalyVorobyev/vision-guidance", tag = "v0.2.0" }
vg-control = { git = "https://github.com/VitalyVorobyev/vision-guidance", tag = "v0.2.0" }
vg-perception = { git = "https://github.com/VitalyVorobyev/vision-guidance", tag = "v0.2.0" }
```

Know these limits first:

- **You connect the hardware.** You supply images with their capture time and the joint angles, and you get joint velocities.
- **Versions must match.** The robot model is a type of `etendue` and the image a type of `vision-metrology`. Take both from the versions in the `Cargo.toml` of the same tag.
- **The calibration needs all of these**: a wrist camera, an external camera and the plane of the table, even if you use only one camera. Cameras are pinhole models with five distortion coefficients.
- **Contours must lie on a known plane.**
- **Little tried.** The number of joints is not fixed in the code, but only two six-axis arms have been run, both simulated. We know of no program outside this repository that uses the crates.

## Evidence and limits

- **Every closed-loop result is simulated**, on images the program draws (evidence tier B) or on exact features with added noise (tier A). A few datasets rendered with Blender (tier C) are replayed offline. The tiers are defined in [ADR 0008](docs/dev/adr/0008-fidelity-vocabulary.md).
- **The drawn image comes from the model that perception looks for**, so tier B overstates the accuracy in a real cell.
- **The simulated arm has no dynamics, contact or collisions.**
- **Real images were used once, offline.** The edge tracker measured printed chessboard edges in 94 photographs from two robot arms with a median error of 0.16 and 0.27 px ([results](docs/dev/results/real-robot.md)). Nothing has run on an embedded device.
- **Known failures are listed**, with links to all measured results, in [status.md](docs/dev/status.md).

## Read the book

**<https://vitalyvorobyev.github.io/vision-guidance/>** explains the mathematics and the code from first principles: frames, kinematics, cameras, visual servoing, perception, timing, uncertainty, robustness, learned perception and embedded deployment. It quotes measured results with their tier, seed and N. Chapters 3 and 5 contain live demos that run the project's Rust code in your browser.

## Run the Guidance Studio

The Studio is a web workbench that runs scenarios on a local Rust server and replays them. It shows the 3D cell, the image the tracker actually processed, and time-aligned telemetry.

**Download:** the [releases page](https://github.com/VitalyVorobyev/vision-guidance/releases) has archives for Linux, Windows and macOS (Apple silicon). Unpack one, start `vg-server` (`vg-server.exe` on Windows) and open <http://127.0.0.1:8787>. The programs are not signed; `README.txt` in the archive says how to start them anyway.

**From source** you need Rust (stable) and [Bun](https://bun.sh):

```bash
cd web && bun install && bun run build && cd ..
cargo run --release -p vg-server -- --static-dir web/dist
# open http://127.0.0.1:8787
```

Choose a scenario with the scenario button in the header: the browser groups them by what they study, lets you search, and previews each one's goal, pass criteria and pipeline before it runs. After you change settings, press **Run simulation**. The header shows the evidence tier of the run. Both cameras are visible: the one that drives perception is large, the other is a corner inset you can swap, fold or move.

Optional: the 3D view draws the UR5e from its real link meshes (about 10 MB, BSD-3-Clause) when they are installed, and from simple shapes otherwise. To install them from an [`etendue`](https://github.com/VitalyVorobyev/etendue) checkout next to this repository, run `scripts/fetch-robot-meshes.sh`.

The server answers only this computer. To open the Studio from another machine, start it with `--host 0.0.0.0 --allow-host <name or address of this computer>`; there is no login, so do this only on a network you trust.

For development, run the server (`cargo run --release -p vg-server`) and the UI (`cd web && bun run dev`, port 5174, which proxies `/api` to the server) side by side.

### Use your own part and scene

- **Editor.** The Editor workspace changes the scene, cameras, timing, errors and control settings of any scenario, runs the result, and saves or exports it as JSON. *All settings* lists every setting that the run reads, with an explanation, a mark on what differs from the scenario, and a reset.
- **Your own 3D part.** `scripts/import_workpiece_mesh.py` turns an STL or GLB file into a trackable model (it needs [Blender](https://www.blender.org)). Start the server with `--workpiece-dir <folder>` and the part appears in the Editor under *3D Workpiece*.

  ```bash
  python3 scripts/import_workpiece_mesh.py part.stl --slug my_part --out-dir my_parts
  cargo run --release -p vg-server -- --static-dir web/dist --workpiece-dir my_parts
  ```
- **Your own robot cell.** A cell file describes the robot, the cameras and the table; [the book](book/src/cell-file.md) explains its fields. Start from the example with an ABB IRB 1200 and change its values:

  ```bash
  mkdir -p my_cells/cells my_cells/robots
  python3 scripts/fetch_robot.py abb_irb1200_5_90
  cp -R assets/robots/abb_irb1200_5_90 my_cells/robots/
  cp assets/cells/irb1200-bench.json my_cells/cells/my-cell.json
  cargo run --release -p vg-server -- --static-dir web/dist --cell-dir my_cells
  ```

  The cell appears in the *Cell* menu in the header. If the file states the tip of the tool, contour following guides the tip, wherever the camera is. Seam runs guide the camera and need a file without a tool.

## Project documents

| Document | Contents |
|---|---|
| [docs/ROADMAP.md](docs/ROADMAP.md) | The goal, this phase and the next. |
| [Issues](https://github.com/VitalyVorobyev/vision-guidance/issues) | Open work. |
| [docs/OPEN-PROBLEMS.md](docs/OPEN-PROBLEMS.md) | Open technical problems and research questions. |
| [docs/dev/status.md](docs/dev/status.md) | Current state and limits, with links to the measured results. |
| [docs/research.md](docs/research.md) | Research landscape. |
| [CONTRIBUTING.md](CONTRIBUTING.md) · [AGENTS.md](AGENTS.md) | How to contribute: quality gates, architecture rules, tooling. |

## License

Dual-licensed under [MIT](LICENSE-MIT) or [Apache-2.0](LICENSE-APACHE), at your option.

[ch3]: https://vitalyvorobyev.github.io/vision-guidance/ch03-kinematics.html
[ch4]: https://vitalyvorobyev.github.io/vision-guidance/ch04-cameras.html
[ch5]: https://vitalyvorobyev.github.io/vision-guidance/ch05-visual-servoing.html
[ch6]: https://vitalyvorobyev.github.io/vision-guidance/ch06-perception.html
[ch7]: https://vitalyvorobyev.github.io/vision-guidance/ch07-contour-seam.html
[ch8]: https://vitalyvorobyev.github.io/vision-guidance/ch08-time.html
[ch9]: https://vitalyvorobyev.github.io/vision-guidance/ch09-uncertainty.html
[ch10]: https://vitalyvorobyev.github.io/vision-guidance/ch10-robustness.html
[ch11]: https://vitalyvorobyev.github.io/vision-guidance/ch11-learned-perception.html
[ch12]: https://vitalyvorobyev.github.io/vision-guidance/ch12-embedded.html
[ch13]: https://vitalyvorobyev.github.io/vision-guidance/ch13-3d-objects.html
[ch14]: https://vitalyvorobyev.github.io/vision-guidance/ch14-experiments.html
[cell]: https://vitalyvorobyev.github.io/vision-guidance/cell-file.html
