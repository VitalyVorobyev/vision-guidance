# Frames, units, transforms and calibration

## The idea

Every geometric number in a robot cell is meaningful only together with two pieces of
context: the coordinate frame it is expressed in, and its unit. "The part is at
(0.49, 0.13, 0.11)" says nothing until we add "metres, in the robot base frame". A large
share of the bugs in vision-guided systems are a correct number used in the wrong frame,
or a transform applied in the wrong direction.

This chapter fixes the conventions used in the rest of the book and in every source
file: how frames are named, how transforms between them are written and composed, how
velocities change frame, where metres become millimetres, and what *calibration* means.
It ends with the distinction that shapes the whole project: the calibration the world
really has, and the calibration the controller believes it has.

## Rigid transforms

A *frame* is an origin and three perpendicular unit axes. The same physical point has
different coordinates in different frames. If ${}^{b}\mathbf{p}$ are its coordinates in
frame $b$, its coordinates in frame $a$ are

$$
{}^{a}\mathbf{p} \;=\; {}^{a}\mathbf{R}_{b}\,{}^{b}\mathbf{p} + {}^{a}\mathbf{t}_{b},
$$

where ${}^{a}\mathbf{R}_{b}$ is a $3\times3$ rotation matrix (orthogonal, determinant
$+1$) whose columns are the axes of $b$ expressed in $a$, and ${}^{a}\mathbf{t}_{b}$ is
the origin of $b$ expressed in $a$. The pair is a *rigid transform*, an element of the
group $SE(3)$. It is convenient to write it as one $4\times4$ matrix acting on
$(x, y, z, 1)$:

$$
{}^{a}\mathbf{T}_{b} =
\begin{bmatrix} {}^{a}\mathbf{R}_{b} & {}^{a}\mathbf{t}_{b} \\ \mathbf{0}^{\top} & 1 \end{bmatrix}.
$$

Two transforms compose by multiplication, and the frame indices show whether the
composition makes sense: the inner indices must match and cancel.

$$
{}^{a}\mathbf{T}_{c} \;=\; {}^{a}\mathbf{T}_{b}\;{}^{b}\mathbf{T}_{c}
$$

The inverse swaps the indices:

$$
{}^{b}\mathbf{T}_{a} = \left({}^{a}\mathbf{T}_{b}\right)^{-1} =
\begin{bmatrix} {}^{a}\mathbf{R}_{b}^{\top} & -{}^{a}\mathbf{R}_{b}^{\top}\,{}^{a}\mathbf{t}_{b} \\ \mathbf{0}^{\top} & 1 \end{bmatrix}.
$$

A transform ${}^{a}\mathbf{T}_{b}$ can be read in two ways, both correct: it *converts
coordinates* from $b$ to $a$, and it *is the pose* of frame $b$ as seen from $a$.

### The naming convention in code

The code writes ${}^{a}\mathbf{T}_{b}$ as `a_se3_b`, of type
`nalgebra::Isometry3<f64>`. This is invariant 1 of `docs/dev/system-design.md`, and the
names make the cancellation rule visible in source. From
`crates/vg-sim/src/workcell.rs`:

```rust
pub fn assumed_world_se3_cam_eih(&self, q: &[f64]) -> Isometry3<f64> {
    let base_se3_tcp = self.model.tcp_pose(q);
    base_se3_tcp * self.poses.assumed_tcp_se3_cam_eih
}
```

`base_se3_tcp * tcp_se3_camera` gives `base_se3_camera`: the inner `tcp` cancels. (The
function is called `world_se3_cam…` because world and base coincide in this cell.) A
product such as `world_se3_cam * world_se3_part` would be visibly wrong: the adjacent
names do not match, and the correct expression is `world_se3_cam.inverse() *
world_se3_part`, which is `cam_se3_part`.

### The frames of the cell

![Schematic side view of the cell showing the world/base frame at the robot foot, the flange frame, the camera frame below it with its z axis pointing down along the optical axis, the table frame and the part frame, and the transforms that connect them.](figures/frames.svg)

*Figure 2.1 — Frames and the transforms between them. The camera pose in the world is
the product of forward kinematics and the hand-eye transform; the part pose in the world
is the product of the table pose and the part's planar pose on the table.*

| Frame | Symbol | Definition |
|---|---|---|
| World | $w$ | right-handed, $z$ up, metres. The robot base $b$ is placed at the world origin with identity rotation, so $w = b$ |
| Flange | $e$ | `ur5e/tool0`, the last link of the arm. The code calls its pose the TCP pose |
| Camera | $c$ | OpenCV convention: $z$ forward along the optical axis, $x$ right, $y$ down |
| Table | $\pi$ | the table surface is the plane $z = 0$, normal along $+z$ |
| Object | $o$ | the part; a planar pose on the table |

The chain used everywhere is

$$
{}^{w}\mathbf{T}_{c} = {}^{b}\mathbf{T}_{e}(\mathbf{q})\;{}^{e}\mathbf{T}_{c},
\qquad
{}^{w}\mathbf{T}_{o} = {}^{w}\mathbf{T}_{\pi}\;{}^{\pi}\mathbf{T}_{o},
\qquad
{}^{c}\mathbf{T}_{o} = \left({}^{w}\mathbf{T}_{c}\right)^{-1}\,{}^{w}\mathbf{T}_{o}.
$$

The first factor, ${}^{b}\mathbf{T}_{e}(\mathbf{q})$, is forward kinematics (chapter 3).
The second, ${}^{e}\mathbf{T}_{c}$, is the *hand-eye transform*: where the camera sits
on the flange. In the nominal cell it is a pure translation of 40 mm along the flange
axis, so the camera axes are parallel to the flange axes.

A camera that looks straight down has its $z$ axis along $-z_w$. The helper
`vg_core::frames::downward_camera_pose` builds such a pose as a rotation by $\pi$ about
the $x$ axis:

$$
{}^{w}\mathbf{R}_{c} = \begin{bmatrix} 1 & 0 & 0 \\ 0 & -1 & 0 \\ 0 & 0 & -1 \end{bmatrix},
$$

so that the image $x$ axis is aligned with world $x$ and the image $y$ axis with world
$-y$.

### Planar poses

A part lying on the table has three degrees of freedom: two translations and a rotation
about the table normal (*yaw*). `vg_core::frames::Pose2D` stores $(x, y, \psi)$ in
metres and radians, and `Pose2D::to_isometry` embeds it in 3D:

$$
{}^{\pi}\mathbf{T}_{o} =
\begin{bmatrix}
\cos\psi & -\sin\psi & 0 & x\\
\sin\psi & \cos\psi & 0 & y\\
0 & 0 & 1 & 0\\
0 & 0 & 0 & 1
\end{bmatrix}.
$$

### Rotation vectors

A rotation matrix has nine entries and three degrees of freedom. Controllers need a
three-component error that is zero for "no rotation" and grows with the angle. The
*rotation vector* $\theta\mathbf{u}$ has this property: $\mathbf{u}$ is the unit axis
and $\theta \in [0, \pi]$ the angle. The matrix is recovered by Rodrigues' formula

$$
\mathbf{R} = \mathbf{I} + \sin\theta\,[\mathbf{u}]_{\times} + (1-\cos\theta)\,[\mathbf{u}]_{\times}^{2},
$$

and the vector from the matrix by

$$
\theta = \arccos\frac{\operatorname{tr}\mathbf{R} - 1}{2},
\qquad
\sin\theta\;\mathbf{u} = \tfrac{1}{2}\begin{bmatrix} R_{32}-R_{23}\\ R_{13}-R_{31}\\ R_{21}-R_{12}\end{bmatrix}.
$$

In code this is `rotation.scaled_axis()` on a `UnitQuaternion`. The representation is
singular at $\theta = \pi$, where the axis is defined only up to sign. That is a
half-turn error, which no scenario in this book reaches exactly, although the wide-start
experiment of chapter 5 goes to 170°.

## Velocities and how they change frame

The motion of a rigid body at one instant is described by six numbers, a *twist*: the
linear velocity $\mathbf{v}$ of one chosen point of the body and the angular velocity
$\boldsymbol{\omega}$. Two choices have to be stated with every twist: **which point**
$\mathbf{v}$ refers to, and **in which frame** the two vectors are expressed. The
project uses two kinds of twist.

1. The **camera twist** $(\mathbf{v}_c, \boldsymbol{\omega}_c)$: velocity of the camera
   origin and angular velocity of the camera, both expressed in the camera frame. This
   is what the visual control laws of chapter 5 produce.
2. The **flange twist in the base frame** $(\mathbf{v}_e, \boldsymbol{\omega}_e)$:
   velocity of the flange origin and angular velocity, both expressed in the base
   frame. This is what the robot Jacobian of chapter 3 relates to joint velocities.

Camera and flange are bolted together, so they share one angular velocity. Their
origins differ by the lever arm $\mathbf{r} = {}^{b}\mathbf{R}_{e}\,{}^{e}\mathbf{t}_{c}$
(the vector from the flange origin to the camera origin, expressed in the base frame).
For two points of one rigid body,

$$
\mathbf{v}_{\text{camera origin}} = \mathbf{v}_{\text{flange origin}} + \boldsymbol{\omega}\times\mathbf{r}.
$$

Rotating the camera twist into the base frame with ${}^{b}\mathbf{R}_{c} =
{}^{b}\mathbf{R}_{e}\,{}^{e}\mathbf{R}_{c}$ and solving for the flange velocity gives the
conversion used by every controller:

$$
\boldsymbol{\omega}_e = {}^{b}\mathbf{R}_{c}\,\boldsymbol{\omega}_c,
\qquad
\mathbf{v}_e = {}^{b}\mathbf{R}_{c}\,\mathbf{v}_c \;-\; \boldsymbol{\omega}_e \times \mathbf{r}.
$$

This is `camera_twist_to_tcp_base_twist` in `crates/vg-control/src/jacobian.rs`:

```rust
let r_b_t = base_se3_tool0.rotation;
let r_b_c = r_b_t * assumed_tool0_se3_cam.rotation;
let r_tcp_to_cam_b = r_b_t * assumed_tool0_se3_cam.translation.vector;

let w_b = r_b_c * w_cam_c;
let v_cam_b = r_b_c * v_cam_c;
// Rigid-body kinematics: v_cam = v_tcp + w x r_tcp_to_cam => v_tcp = v_cam - w x r_tcp_to_cam
let v_tcp_b = v_cam_b - w_b.cross(&r_tcp_to_cam_b);
```

A unit test in the same file checks it against finite differences of forward
kinematics.

### Relation to the adjoint

Textbooks state the same fact with the *adjoint* of a transform. If both twists are
expressed in their own body frames, with linear part first, then

$$
\begin{bmatrix}\mathbf{v}\\ \boldsymbol{\omega}\end{bmatrix}_{e}
= \operatorname{Ad}\!\left({}^{e}\mathbf{T}_{c}\right)
\begin{bmatrix}\mathbf{v}\\ \boldsymbol{\omega}\end{bmatrix}_{c},
\qquad
\operatorname{Ad}\!\left({}^{e}\mathbf{T}_{c}\right) =
\begin{bmatrix}
{}^{e}\mathbf{R}_{c} & [{}^{e}\mathbf{t}_{c}]_{\times}\,{}^{e}\mathbf{R}_{c}\\
\mathbf{0} & {}^{e}\mathbf{R}_{c}
\end{bmatrix}.
$$

To check: the lower row gives $\boldsymbol{\omega}_e = {}^{e}\mathbf{R}_{c}\boldsymbol{\omega}_c$;
the upper row gives ${}^{e}\mathbf{R}_{c}\mathbf{v}_c + {}^{e}\mathbf{t}_{c}\times({}^{e}\mathbf{R}_{c}\boldsymbol{\omega}_c)$,
which is the camera-origin velocity minus $\boldsymbol{\omega}\times{}^{e}\mathbf{t}_{c}$,
as above. The function in the code is this adjoint followed by a rotation of both
three-vectors into the base frame by ${}^{b}\mathbf{R}_{e}$, because the robot Jacobian
expects base-frame components.

Note what the conversion depends on: the **assumed** hand-eye transform. If the camera
is really mounted elsewhere, the commanded flange motion produces a slightly different
camera motion from the one the control law asked for. Feedback tolerates that kind of
error well, as chapter 5 shows.

## Units: metres, millimetres and the bridge

The robot, the scene and the controllers work in SI metres with 64-bit floats. The image
measurement library `vision-metrology` works in millimetres with 32-bit floats, which
suits its purpose: a sensor-sized problem measured in millimetres keeps full
single-precision resolution.

Mixing the two silently would be a thousand-fold error, so every crossing goes through
one module, `vg_core::bridge` (invariant 3 of the system design). Its functions say what
they convert:

| Function | From | To |
|---|---|---|
| `CalibrationBridge::to_vm_camera` | camera parameters (`f64`) | `vision-metrology` camera model (`f32`) |
| `CalibrationBridge::world_poses_to_vm_pose3` | `world_se3_camera`, `world_se3_plane` in metres | `cam_se3_plane` in millimetres |
| `CalibrationBridge::iso_m_to_vm_pose3_mm` | any `Isometry3<f64>` in metres | the same transform in millimetres, `f32` |
| `CalibrationBridge::to_vm_laser_plane` | laser plane, offset in metres | laser plane, offset in millimetres |

A rotation has no unit, so only the translation is scaled:

```rust
let t_mm = iso_m.translation.vector * MM_PER_M;
let axis_angle = iso_m.rotation.scaled_axis();
```

The bridge refuses what it cannot represent. The metrology library models a pinhole
camera with Brown–Conrady distortion and an untilted sensor; asking the bridge to
convert a tilted-sensor (Scheimpflug) camera returns
`CoreError::UnsupportedCameraModel` instead of dropping the tilt. The accompanying test
projects points on a tilted plane 450 mm away with the `f64` model, back-projects them
with the `f32` model and requires agreement within 10 µm.

Scalar helpers `m_to_mm`, `mm_to_m` and `wrap_angle_rad` (wraps an angle to
$[-\pi, \pi]$) live in `vg_core::frames`. Reported quantities carry their unit in the
field name: `cross_track_rms_mm`, `yaw_rms_deg`, `desired_standoff_m`.

## Calibration

*Calibration* is the set of numbers that connect pixels, the robot and the world. The
project keeps them in one structure, `vg_core::CalibrationSet`:

| Part | Content | Role |
|---|---|---|
| **Intrinsics** | focal lengths $f_x, f_y$, principal point $c_x, c_y$, distortion coefficients | pixel ↔ viewing ray (chapter 4) |
| **Hand-eye** (`wrist_camera.parent_se3_camera`) | ${}^{e}\mathbf{T}_{c}$, camera pose on the flange | joint angles → camera pose |
| **External camera pose** (`external_camera.parent_se3_camera`) | ${}^{w}\mathbf{T}_{c_\text{ext}}$ | overhead camera → world |
| **Table plane** (`world_se3_table`) | ${}^{w}\mathbf{T}_{\pi}$ | lets a single camera turn a pixel into a 3D point by intersecting its ray with the plane |
| **Laser plane** | plane of the laser light sheet in the camera frame | triangulation in the seam-following scenarios |
| **Uncertainty priors** | assumed standard deviations of pixel noise, hand-eye and table height | used by uncertainty propagation (chapter 9) |

Every camera, the table and the laser plane is optional, because not every cell has them. A
function that needs a missing one returns the error `MissingRole`, which names it. It never
takes another camera instead.

In a real cell these numbers come from calibration procedures: imaging a known target
for the intrinsics, moving the robot while observing a target for the hand-eye
transform, probing or imaging the table for the plane. Each procedure leaves a residual
error. This project does not perform calibration; it *sets* a calibration and then asks
what happens when reality differs from it.

## True and assumed calibration

The simulator plays the role of reality. It needs a calibration to know where the camera
really is and what it really sees: the **true** calibration. The controller needs a
calibration to interpret pixels: the **assumed** calibration. In an ideal world they are
equal. In a real cell they never quite are.

The project makes the difference a matter of types (`crates/vg-core/src/types/calibration.rs`):

```rust
/// Ground-truth calibration used **strictly** by the simulator and independent evaluator.
pub struct TrueCalibration(CalibrationSet);

/// Assumed calibration provided to perception and control (may contain deliberate mismatch).
pub struct AssumedCalibration(CalibrationSet);
```

Both wrap the same structure, but they are not interchangeable. Every function in
`vg-perception` and `vg-control` that needs a calibration takes `&AssumedCalibration`.
Neither crate depends on `vg-sim`, where `TrueCalibration` values are created, so a
controller that tried to use the truth would not compile. The same rule applies to the
true part pose. This is invariant 5 of the system design ("no truth leakage"), and it
is the reason the experiments in this book mean anything: the controller is never
handed the answer. Four scenarios give perception a disturbed copy of it on purpose, as a
labelled stand-in for a proposal (chapter 1).

One field in the observation envelope deserves a remark. It is called
`assumed_world_se3_camera_at_capture`: the camera pose at the instant the image was
taken, computed from the joint angles at that instant through the *assumed* hand-eye
transform. The simulator fills it in, but from the assumed side. A measurement made in
an image is a statement relative to the camera at exposure time, not at the time the
result arrives. Chapter 5 shows how much depends on that.

### Injecting a calibration error

A scenario may specify a `CalibrationMismatch`. For the wrist camera it has three
translations, a rotation about the optical axis and a tilt about the camera's $x$ and $y$
axes. `CalibrationMismatch::apply_to_true` builds the true hand-eye transform from the
assumed one:

```rust
let true_wrist_pose = assumed_wrist.parent_se3_camera * delta;
```

that is,

$$
{}^{e}\mathbf{T}_{c}^{\,\text{true}} \;=\; {}^{e}\mathbf{T}_{c}^{\,\text{assumed}}\;\boldsymbol{\delta},
\qquad \boldsymbol{\delta} = {}^{c_\text{assumed}}\mathbf{T}_{c_\text{true}} .
$$

The error $\boldsymbol{\delta}$ is right-multiplied, so its components are expressed in
the assumed camera frame. The pose of the fixed overhead camera can be made wrong in the
same way. Intrinsics and the table plane are identical on both sides in every simulated
run.

### What a hand-eye error does to a measurement

Take the wrist camera looking straight down from height $h$ above the table, and let the
true camera be displaced from the assumed one by $(d_x, d_y, d_z)$ in camera axes. A
pixel defines a viewing ray with normalised coordinates $(x, y)$ (chapter 4). The point
on the table that the pixel really shows, and the point the controller reconstructs by
intersecting the same ray from where it believes the camera to be, are

$$
\mathbf{P}^{\text{true}}_{xy} = \mathbf{C}^{\text{true}}_{xy} + h^{\text{true}}\,(x, y),
\qquad
\mathbf{P}^{\text{recon}}_{xy} = \mathbf{C}^{\text{assumed}}_{xy} + h^{\text{assumed}}\,(x, y),
$$

written in camera-aligned axes, with $h^{\text{true}} = h^{\text{assumed}} - d_z$ (the
optical axis points down, so a positive $d_z$ puts the real camera closer to the table).
Subtracting,

$$
\mathbf{P}^{\text{recon}}_{xy} - \mathbf{P}^{\text{true}}_{xy} \;=\; -\,(d_x, d_y) \;+\; d_z\,(x, y).
$$

Two effects are visible:

- a **lateral shift** of the whole reconstruction, equal and opposite to the camera's
  lateral mounting error;
- a **scale error** proportional to $d_z / h$: the scene is reconstructed larger or
  smaller than it is. With $d_z = 3$ mm at $h = 300$ mm the scale is wrong by 1 %,
  which moves a point 40 mm from the image centre by 0.4 mm.

Whether these matter depends on what the task controls, and this is worth stating
carefully because it is often misunderstood.

- If the task is defined for the **camera** ("put the camera 0.30 m above the part"),
  a lateral shift cancels in closed loop: the reconstruction is shifted, the believed
  camera position is shifted by the same amount, and their difference, which is what
  the controller drives to zero, is unaffected. The height error does not cancel.
  Chapter 5 measures exactly this.
- If the task is defined for the **tool** ("keep the flange over the edge"), the
  controller places the *camera* correctly over the edge and then relies on the assumed
  hand-eye transform to know where the flange is relative to the camera. The lateral
  mounting error appears in full.

## Showcase: a hand-eye error in a tool-centred task

```bash
vg-cli run e0_calibration_mismatch
```

```text
scenario=e0_calibration_mismatch fidelity=Analytical seed=104 steps=300 sim=2.99s wall=1.56ms success=true
  cross_track: rms=3.2811mm p95=3.3155mm max=3.3248mm | yaw: rms=1.4935deg max=1.5234deg | standoff_rms=0.0501mm standoff_final=-0.0079mm
  coverage=100.0% lost_steps=0 hold=0.000 progress=0.837 mean_lat=15.0ms min_manip=0.07049 sat=1.3% final_pos=3.2943mm
```

The scenario follows a straight edge with a camera that is really mounted 3 mm sideways
and 1.5° rotated relative to the assumed hand-eye transform. Feedback is active, and the
loop is healthy: full coverage, no saturation to speak of. Yet the flange runs 3.28 mm
beside the edge and 1.49° rotated for the whole run. The evaluator measures the flange
against the true edge; the loop centred the camera. The error is constant (RMS, 95th
percentile and maximum nearly coincide), which is the signature of a calibration bias as
opposed to noise or lag. (Tier A, seed 104, one run.)

The scenario "succeeds" only because its gate is deliberately loose (5 mm); it exists to
quantify the bias, not to pass a tolerance.

## Limitations

- The showcase has an error of the hand-eye transform only, without tilt. The simulator can
  also make these wrong: the tilt of the wrist camera (chapter 5), the laser plane
  (chapter 7), the pose of the overhead camera and the joint angles, by a constant offset
  per joint (both chapter 13), the pose between the two cameras of a stereo pair, and the
  stated tip of a tool ([cell file](cell-file.md#tool)).
- Intrinsics, distortion, the pose of the table and the link lengths of the robot cannot be
  made wrong. A part can be raised or tilted against the table that the controller assumes.
- The hand-eye transform is constant. Thermal drift or a loose mount are not modelled.
- Rotation vectors are singular at 180°.

## References

Coordinate frames, rotations and rigid transforms: Corke (2017), part I. Twists and the
adjoint: Lynch and Park (2017), chapter 3; note that they order twists angular part
first, the opposite of this book. Hand-eye calibration as a problem: Tsai and Lenz
(1989). Camera calibration: Zhang (2000); Hartley and Zisserman (2004). Full entries in
[chapter 15](ch15-references.md).

## Exercises

1. Given `world_se3_cam` and `world_se3_part`, write the expression for `part_se3_cam`
   and say in words what it is the pose of.
2. Show that $\left({}^{a}\mathbf{T}_{b}\,{}^{b}\mathbf{T}_{c}\right)^{-1} =
   {}^{c}\mathbf{T}_{b}\,{}^{b}\mathbf{T}_{a}$ and check that the index rule holds on both
   sides.
3. The wrist camera is mounted 40 mm from the flange origin along the flange axis. The
   camera is commanded to rotate at 0.5 rad/s about its own $x$ axis without
   translating. What linear velocity must the flange origin have, in magnitude and
   direction? Use the conversion formula of this chapter.
4. With $d_z = 3$ mm and $h = 300$ mm, by how much does the reconstructed distance
   between two corners of a part that are 80 mm apart differ from the truth? Keep the
   answer; it reappears in chapter 5.
5. In the showcase, the flange is 3.28 mm off the edge although the lateral mounting
   error is 3 mm. Where could the remaining 0.28 mm come from? (The hand-eye error also
   has a rotational part, and the edge is observed over a 90 mm long segment.)
6. Why is it safe for the simulator to compute `assumed_world_se3_camera_at_capture`
   and hand it to the controller, although the simulator belongs to the truth side?
