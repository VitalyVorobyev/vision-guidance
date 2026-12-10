# Preface

## What this book is

`vision-guidance` is a Rust workspace for studying camera-guided robot motion. It
contains a simulated six-axis arm (a UR5e) with a camera on its wrist, classical image
measurement, several visual-servoing controllers, a deterministic experiment runner and a
web application, the Studio, for looking at runs.

This book explains that system from first principles. It is written for an engineer or
student who is comfortable with linear algebra and some programming, and who has not
worked with visual servoing before. Each chapter states an idea in plain words, derives
the mathematics, shows where and how the code implements it, gives a command that
reproduces a result, and lists what the implementation does not do.

The book follows the code. Where the implementation takes a shortcut, the text says so.
Where a statement is about behaviour, it was checked against the source or against a
command that was run while writing; the commands are printed so that you can run them
again.

## What is written and what is not

| Chapter | State |
|---|---|
| Preface, 1–11 | written |
| 12 Embedded deployment | written; short, because no device and no recorded image exist |
| 13 Detecting and following 3D objects | written (task G7: model from mesh, detection, tracking, clutter, the identity study) |
| 14 Experiments catalogue | written for 29 of the 38 scenario presets that existed before G7 and G8, the nine G7 presets, the five G8 presets, the two removed scenarios and the offline learned-prior study |
| 15 References | written |

## How to read it

Chapters 1–4 are foundations: the problem and the loop (1), coordinate frames and
calibration (2), robot kinematics (3), and how a camera forms an image and how the
simulator imitates one (4). Chapter 5 is the first place where everything meets: four
guidance laws are derived and then compared by Monte Carlo simulation on one task.

Chapters 6–10 build on that: how edges and outlines are measured in an image (6),
following a contour or a seam instead of reaching a pose (7), delay and moving parts
(8), measurement uncertainty and its use in control (9), and loss of tracking and
recovery (10). Several results in these chapters are weak or negative, and they are
reported as measured. Chapter 11 describes the one study in which pretrained models
(SAM 2.1, SAM 3, DINOv3) were run offline and compared with a strengthened classical
baseline. Chapter 12 states what exists towards embedded deployment, which is little. Chapter 13
turns from outlines to solids: how a part known only by its mesh is detected, tracked
and followed in six degrees of freedom, and what a learned proposer did and did not add.

Read chapter 2 before anything else if you intend to read code: the naming convention
for transforms (`a_se3_b`) is used on every page and in every source file.

Each chapter ends with exercises. Most of them can be answered with pencil and paper or
with one `vg-cli` command.

## How to run the examples

You need a Rust toolchain (the workspace pins a stable channel in
`rust-toolchain.toml`). From the repository root:

```bash
cargo run --release -p vg-cli -- list
cargo run --release -p vg-cli -- run e0_pbvs_converge
cargo run --release -p vg-cli -- pose-reach-mc g1_pose_reach_reference --trials 200
```

The first build compiles two pinned upstream libraries from Git and takes a few minutes.
Throughout the book commands are written in the short form

```bash
vg-cli run e0_pbvs_converge
```

which stands for `cargo run --release -p vg-cli -- run e0_pbvs_converge`.

All runs are deterministic: the same scenario and seed give the same numbers on every
machine. Only wall-clock times differ.

The Studio needs two processes:

```bash
cargo run --release -p vg-server -- --port 8787    # terminal 1: simulation server
cd web && bun install && bun run dev               # terminal 2: web application
```

The Studio has four workspaces, selected in the left rail: **Studio** (one run: 3D scene,
camera image, timeline charts, and an inspector with the tabs *Task*, *Scenario*,
*Perturb* and *Control*), **Compare** (several runs side by side, with a guidance-law
mode), **Trials** (Monte Carlo batches with convergence-basin plots) and **Sweep**
(latency sweeps). The Studio only displays what the Rust runner computes; nothing in this
book depends on it.

## Evidence tiers: why every number carries a label

A simulation result is a statement about the simulator. To keep that visible, the
project labels every measurement with the origin of its observations. There are exactly
five *evidence tiers* (defined in `docs/dev/adr/0008-fidelity-vocabulary.md`):

| Tier | Name | Observations are | State today |
|---|---|---|---|
| **A** | analytical | exact projected features with injected noise, delay and dropouts; no image is formed | implemented, measured |
| **B** | synthetic image | images from the fast in-process rasteriser, processed by the real perception code | implemented, measured |
| **C** | physically rendered | images from an offline physically based renderer (Blender Cycles) | implemented as offline datasets replayed in tests; not used in this book's numbers |
| **R** | replayed real | recorded images from a real camera | ingestion path exists; no real data exists |
| **L** | live hardware | a physical camera and robot in the loop | not implemented |

**Every number in this book is tier A or tier B.** A few physically rendered (tier C)
datasets exist and are replayed in tests; their results are in `docs/dev/status.md`, not
in this book. No real image has been processed.
Learned models have run only offline, in a Python sidecar on rendered images, in the
studies of chapters 11 and 13; the output of one is replayed from a frozen file in a
closed-loop preset (chapter 13), where it can only name a region to search. The Studio can
also request one proposal live, once at the start of a run. No model runs inside a
control loop or produces a pose. The robot is a kinematic model with velocity and
acceleration limits, without dynamics, collisions or contact. A result at tier A or B
does not transfer to a real cell without being measured again there.

A measured number is quoted with four things:

- the **tier**;
- the **scenario** (an identifier such as `g1_pose_reach_nominal` that `vg-cli` accepts);
- the **seed** (for a single run) or the **base seed** (for a batch: trial $k$ uses seed
  base $+\,k$);
- **N**, the number of trials, with success rates given as a fraction such as 184/200
  and not only as a percentage.

The numbers come from two sources: `docs/dev/status.md` in the repository, and commands
run while writing. Where both exist they agree, and the command is printed.

## Notation

The code names a rigid transform `a_se3_b`: it converts coordinates expressed in frame
`b` into coordinates expressed in frame `a`. The mathematics uses the same order of
indices.

| Symbol | Meaning | In code |
|---|---|---|
| ${}^{a}\mathbf{T}_{b}$ | rigid transform taking coordinates in frame $b$ to frame $a$: ${}^{a}\mathbf{p} = {}^{a}\mathbf{T}_{b}\,{}^{b}\mathbf{p}$ | `a_se3_b` (`Isometry3<f64>`) |
| ${}^{a}\mathbf{R}_{b}$, ${}^{a}\mathbf{t}_{b}$ | rotation and translation parts of ${}^{a}\mathbf{T}_{b}$; ${}^{a}\mathbf{t}_{b}$ is the origin of $b$ expressed in $a$ | `.rotation`, `.translation` |
| ${}^{a}\mathbf{p}$ | a point expressed in frame $a$ | `p_a` |
| $w$, $b$ | world frame and robot base frame (identical in this cell) | `world`, `ur5e/base` |
| $e$ | flange frame at the end of the arm; the code calls it the TCP | `ur5e/tool0` |
| $c$, $c^{*}$ | camera frame now, and camera frame at the goal | `cam_eih`, `cam_goal` |
| $\pi$ | table frame; the table surface is its plane $z = 0$ | `table` |
| $o$ | object (part, target) frame | `object`, `part` |
| $\mathbf{q}$, $\dot{\mathbf{q}}$ | joint angles (rad) and joint velocities (rad/s) | `q`, `q_dot` |
| $\mathbf{J}(\mathbf{q})$ | $6 \times 6$ geometric Jacobian of the flange in the base frame | `tcp_jacobian` |
| $w(\mathbf{q})$ | manipulability, $\sqrt{\det(\mathbf{J}\mathbf{J}^{\top})}$ | `manipulability` |
| $\mathbf{v}$, $\boldsymbol{\omega}$ | linear and angular velocity; a *twist* is the pair $(\mathbf{v}, \boldsymbol{\omega})$, linear part first | `[vx, vy, vz, wx, wy, wz]` |
| $[\mathbf{a}]_{\times}$ | skew-symmetric matrix with $[\mathbf{a}]_{\times}\mathbf{b} = \mathbf{a} \times \mathbf{b}$ | — |
| $(X, Y, Z)$ | a point in the camera frame, metres; $Z$ is its depth | `p_cam` |
| $(x, y)$ | normalised image coordinates $x = X/Z$, $y = Y/Z$ (dimensionless) | `dir.x / dir.z` |
| $(u, v)$ | pixel coordinates; pixel $i$ is centred at coordinate $i$ | `observed_pixels` |
| $f_x, f_y, c_x, c_y$ | focal lengths and principal point, pixels | `FxFyCxCy` |
| $\mathbf{s}$, $\mathbf{s}^{*}$, $\mathbf{e}$ | feature vector, its goal value, and the error $\mathbf{e} = \mathbf{s} - \mathbf{s}^{*}$ | `err_vec` |
| $\mathbf{L}$ | interaction matrix: $\dot{\mathbf{s}} = \mathbf{L}\,(\mathbf{v}_c, \boldsymbol{\omega}_c)$ | `point_interaction_matrix` |
| $\theta\mathbf{u}$ | rotation vector: axis $\mathbf{u}$ (unit) times angle $\theta$ | `scaled_axis()` |
| $\lambda$ | a gain (1/s) in control laws; a damping factor in chapter 3 (the text says which) | `gain`, `lambda_min` |
| $Z^{*}$ | depth of the target at the goal pose (the goal *stand-off*) | `goal_depth_m` |
| $s$ | arc length along a curve (chapters 6–8); not to be confused with the feature vector $\mathbf{s}$ | `s_mm` |
| $\mathbf{t}$, $\mathbf{n}$ | unit tangent of a curve and its left normal $(-t_y, t_x)$; on a surface $\mathbf{n}$ is the outward normal | `tangent_world`, `normal_world` |
| $\kappa$ | curvature of a planar curve, positive when turning towards $\mathbf{n}$ | `curvature_inv_mm` |
| $e_n$, $e_\psi$, $e_z$ | cross-track, heading and stand-off error of contour following | `cross_track_mm`, `yaw_deg`, `standoff_mm` |
| $\tau$ | delay between exposure and arrival of a measurement | `delay_s` |
| $\sigma$, $\boldsymbol{\Sigma}$ | standard deviation; covariance matrix | `sigma_lat_mm`, `TaskCovariance2D` |
| $\varepsilon$ | normalised estimation error squared (NEES), chapter 9 | `nees` |
| $d^{2}$ | squared Mahalanobis distance | `mahalanobis_gate_sq` |

Conventions that hold everywhere:

- **Units.** Geometry is in SI metres and radians (`f64`). The image-measurement library
  `vision-metrology` works in millimetres (`f32`); every conversion goes through one
  module, `vg_core::bridge` (chapter 2). Results are reported in millimetres and degrees.
- **Camera frame.** $z$ forward along the optical axis, $x$ to the right, $y$ down, as
  in OpenCV.
- **True and assumed.** A quantity is *true* when it describes the simulated world and
  *assumed* when it is what the controller believes. The two are distinct Rust types
  (chapter 2).
- **Spelling** is British.

## Building the book

```bash
cargo install mdbook --version 0.4.52 --locked
cargo install mdbook-katex --version 0.9.4 --locked
mdbook build book          # HTML in book/book/html/
mdbook serve book --open   # live preview
```

The link check used in continuous integration needs `mdbook-linkcheck` 0.7.7; without it
the build prints a note and still produces the HTML. The data-driven figures are
regenerated with `python3 book/scripts/make_figures.py`.
