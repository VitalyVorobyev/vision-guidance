# Contour and seam following

## The idea

Chapter 5 brought the camera to one pose and stopped. Many industrial tasks instead
require the tool to **travel along something**: the outline of a part for trimming or
sealing, a seam between two sheets for welding. The goal is no longer a pose but a
curve, to be traversed at a chosen speed while staying on it.

The motion splits naturally into two parts.

- **Along the curve** nothing needs correcting. The tool should simply advance at the
  process speed. This part is *feedforward*: a command computed from the plan, not from
  an error.
- **Across the curve** every deviation is an error to be removed. This part is
  *feedback*.

A camera on the wrist looks at the piece of curve just under the tool and measures, in
every image, where the curve is and which way it runs. The controller steers on that
measurement. If the part is not where the plan assumed, or moves during the process,
the tool still follows the real edge.

The chapter treats two versions of the task. On a **flat part** the curve lies in the
known table plane and the camera needs to control three quantities: lateral position,
height and heading. On a **curved surface** the height and the surface tilt are unknown
too; a laser line projected onto the surface makes them measurable, and the controller
steers all six degrees of freedom.

## Curves, frames and errors

A planar curve is described by a position $\mathbf{c}(s)$ as a function of *arc length*
$s$, the distance travelled along it. With this parameter the derivative is a unit
vector, the **tangent**

$$
\mathbf{t}(s) = \frac{d\mathbf{c}}{ds}, \qquad \lVert\mathbf{t}\rVert = 1 .
$$

The **normal** is the tangent turned by +90° (counter-clockwise seen from above):

$$
\mathbf{n} = (-t_y,\ t_x).
$$

It points to the left of the direction of travel. The code stores it as
`normal_world`, documented as the "left-hand unit normal `(-t_y, t_x)`".

The tangent turns as the curve bends. The rate of turning per unit of arc length is the
**curvature** $\kappa$:

$$
\frac{d\mathbf{t}}{ds} = \kappa\,\mathbf{n}, \qquad \kappa = \frac{d\psi}{ds},
$$

where $\psi = \operatorname{atan2}(t_y, t_x)$ is the direction of the tangent. $\kappa$
is positive where the curve turns left (towards $\mathbf{n}$) and negative where it
turns right; $1/\lvert\kappa\rvert$ is the radius of the circle that fits the curve
locally. The project stores curvature in 1/mm (`curvature_inv_mm`).

![A curve seen from above with a marked edge point, its tangent arrow along the direction of travel and its normal arrow to the left. A square marks the camera, offset from the curve; a dashed line shows its distance from the curve along the normal, and an arrow shows the camera x axis rotated away from the tangent direction.](figures/follow.svg)

*Figure 7.1 — The quantities of contour following, seen from above the table.*

Let $\mathbf{p}$ be the measured point of the curve nearest to the camera and
$\mathbf{c}_{\text{cam}}$ the position of the camera. Two errors describe how well the
camera follows the curve.

The **cross-track error** is the signed distance of the camera from the curve, measured
along the normal:

$$
e_n = (\mathbf{c}_{\text{cam}} - \mathbf{p})\cdot\mathbf{n} - d^{*}, \tag{7.1}
$$

where $d^{*}$ is the desired lateral offset (`desired_lateral_offset_mm`; zero to ride
on the edge, −2.5 mm to ride 2.5 mm to its right). $e_n > 0$ means the camera is too
far to the left.

The **heading error** $e_\psi$ is the angle between the camera's $x$ axis and the
tangent. The convention of this project is that the camera looks straight down with its
image $x$ axis along the direction of travel; the edge then appears as a horizontal
line through the image centre, which is the best-conditioned view for the tracker of
chapter 6.

A third error concerns the height: $e_z = (z_{\text{cam}} - z_{\text{table}}) - h^{*}$
with the desired stand-off $h^{*}$ (0.35 m in these scenarios).
The log records this error from the simulated truth, as the height of the tool. A run with one
camera is not judged by it: the law holds the height above the assumed table, and one view of
an edge does not measure the height of the part. A run with a stereo rig is judged by it:

- The tool must be at height before it has covered 10 % of the contour. The summary gives the
  length and time of this approach.
- From then on the height must stay within the limit of the cross-track error and at most 1 mm,
  as an RMS and at the end of the run.

Only the wrist pair measures the height while the tool moves. The ceiling pair measures it once,
before the start. With the ceiling pair alone the law still holds the height above the assumed
table, so on a raised part the tool sinks and the run fails.

The orientation has two more errors, because the tool can lean. The log records them from the
simulated truth: `tilt_along_deg` along the path and `tilt_across_deg` across it. They are zero
when the axis of the tool is perpendicular to the part, whatever the heading. The image measures
neither of them. The law turns the camera to look straight down as far as the assumed
calibration tells it, so the tool leans when the part is tilted, when the camera is mounted at an
angle to the tool, or when the calibration is wrong. If the cell states a tool, the law turns the
tip of the tool instead, and the tilt is that of the tip: the mount of the camera then does not
matter, and an error in the stated tool does. The RMS of both together is limited like
the heading, and to at most 3.5°.

"Along" and "across" refer to the edge that is nearest to the tool. If the tool runs far beside
its path, or loses it, the nearest edge can point another way than the tool travels, and the two
parts then do not describe its travel. The angle of both together does not depend on this.

## The control law on a plane

### Lateral feedback

Suppose first that the curve is a straight line and the camera moves with a velocity
$\mathbf{v}$ in the table plane. Differentiating (7.1) with $\mathbf{p}$ and
$\mathbf{n}$ fixed:

$$
\dot e_n = \mathbf{v}\cdot\mathbf{n}.
$$

Only the velocity component across the curve changes the cross-track error. Choosing
that component proportional to the error with opposite sign,
$\mathbf{v}\cdot\mathbf{n} = -k_n e_n$, gives

$$
\dot e_n = -k_n e_n \quad\Longrightarrow\quad e_n(t) = e_n(0)\,e^{-k_n t}. \tag{7.2}
$$

The error decays exponentially with time constant $1/k_n$. With $k_n = 4\ \text{s}^{-1}$
(`gain_lateral`, the default) an error falls to 13.5 % in half a second.

### Tangential feedforward

The component of $\mathbf{v}$ along the tangent does not appear in (7.2). It is free
and is set to the desired travel speed $v_t$. The complete planar velocity command is

$$
\mathbf{v} = \underbrace{v_t\,\mathbf{t}}_{\text{feedforward}}
\;-\; \underbrace{k_n\,e_n\,\mathbf{n}}_{\text{lateral feedback}}
\;-\; \underbrace{k_z\,e_z\,\hat{\mathbf{z}}}_{\text{height feedback}}. \tag{7.3}
$$

### Heading: feedback plus curvature feedforward

The heading error is removed in the same way as an orientation error in chapter 5. Let
$\mathbf{R}^{*}$ be the desired camera orientation (image $x$ along $\mathbf{t}$,
optical axis along $-\hat{\mathbf{z}}$) and $\mathbf{R}$ the present one. The rotation
vector $\theta\mathbf{u}$ of $\mathbf{R}^{\top}\mathbf{R}^{*}$ is the remaining
rotation, expressed in the camera frame, and the feedback is
$\boldsymbol{\omega} = k_\psi\,\theta\mathbf{u}$.

On a curve, feedback alone always lags. While the camera travels at $v_t$ along a curve
of curvature $\kappa$, the tangent turns at the rate

$$
\dot\psi = \frac{d\psi}{ds}\,\frac{ds}{dt} = \kappa\,v_t . \tag{7.4}
$$

A proportional controller can only produce this turning rate from a standing error
$e_\psi = \kappa v_t / k_\psi$. The remedy is to command the turning rate directly and
leave to the feedback only what remains:

$$
\boldsymbol{\omega}_c = k_\psi\,\theta\mathbf{u} \;+\; \mathbf{R}^{\top}\,(0,\ 0,\ \kappa\,v_t)^{\top}. \tag{7.5}
$$

This is **curvature feedforward**. The second term is a rotation about the world
vertical, converted to the camera frame. The sign needs no extra care: a left turn has
$\kappa > 0$ and is a positive rotation about $+\hat{\mathbf{z}}$.

### Speed scheduling

A corner taken at full speed asks for a turning rate $\kappa v_t$ that the joints may
not deliver, and the measurement is worst exactly there. The travel speed is therefore
reduced where the curve bends:

$$
v_t = \frac{v_{\text{nom}}}{1 + c_\kappa\,\lvert\kappa\rvert}. \tag{7.6}
$$

$c_\kappa$ is a length (`curvature_slowdown_mm`, 20 mm by default, 35 mm in the E4
scenarios): on a radius equal to $c_\kappa$ the speed is halved.

### A moving part

If the part itself moves with a velocity whose component across the curve is $v_n$,
then $\dot e_n = \mathbf{v}\cdot\mathbf{n} - v_n$, and the law (7.3) settles at the
constant error

$$
e_n = -\frac{v_n}{k_n}. \tag{7.7}
$$

A part drifting sideways at 5 mm/s is followed 1.25 mm behind with $k_n = 4\
\text{s}^{-1}$. Removing this lag needs an estimate of the velocity, added as a further
feedforward term. That is the estimator of chapter 8.

## How this project implements the planar law

`ContourFollowerController::step` in `crates/vg-control/src/contour.rs` implements
(7.1)–(7.6). After the safety check (chapter 10) and the optional estimator (chapter 8), the core is
short. `point` is what the run brings to the edge: the camera, or the tip of the tool if the cell
states one. For the tip, everything above holds with the pose of the tip in place of $T_{TC}$ and the
gap in place of $h^{*}$.

```rust
let r_desired = desired_downward_camera_rotation(obs.tangent_world);
let r_err = assumed_world_se3_point.rotation.inverse() * r_desired;
let raw_lat_err_m = (point_w - edge_w).dot(&n_w) - desired_lat_m;

let speed_scale = 1.0 / (1.0 + self.cfg.curvature_slowdown_mm * curvature_inv_mm.abs());
let v_tangent_nom = self.cfg.nominal_speed_m_s * speed_scale;
let mpc_out = self.bound_mpc.govern(dt_s, raw_lat_err_m, r_err.scaled_axis().z,
                                    curvature_inv_mm, v_tangent_nom);
let v_tangent = mpc_out.v_tangent_m_s;
let lat_err_m = mpc_out.effective_lat_err_m;

let omega_ff_world = Vector3::new(0.0, 0.0, v_tangent * curvature_inv_mm * 1000.0 + obj_omega_z);
let w_point = r_err.scaled_axis() * self.cfg.gain_yaw
    + assumed_world_se3_point.rotation.inverse() * omega_ff_world;

let height_err_m = (point_w.z - surface_z_m) - self.point.height_m();
let v_world = t_w * v_tangent + obj_ff_vel_world
    - n_w * (self.cfg.gain_lateral * lat_err_m)
    - Vector3::z() * (self.cfg.gain_standoff * height_err_m);
```

`bound_mpc` is the optional BoundMPC speed governor (`BoundMpcGovernor` in
`crates/vg-control/src/governor.rs`, switched off by default). Switched off, it returns
the nominal speed and the raw lateral error unchanged, and the code is (7.1)–(7.6).
The factor 1000 converts
the curvature from 1/mm to 1/m. `obj_ff_vel_world` and `obj_omega_z` are the velocity
feedforward of the estimator and are zero without it. The resulting twist of the
point is converted to a flange twist with the pose of the point at the flange and to joint velocities
by damped least squares, as in chapter 3.

Three properties of this implementation are worth stating.

**The error is recomputed at every control step.** The observation carries the edge
point $\mathbf{p}$, the tangent and the normal in *world* coordinates. The cross-track
error is computed from these and from the camera position **now**, not taken from the
image. Between two camera frames (the camera delivers 20–25 frames per second, the
controller runs at 100 Hz) the robot moves and the error is updated accordingly. For a
static part this makes the law insensitive to the age of the observation: an old
measurement of a line that has not moved is still correct.

**The same holds for height and for the hand-eye error.** Height is not measured by the
camera at all. $e_z$ uses the believed camera height above the assumed table. A wrong
table height or hand-eye offset along the optical axis goes straight into the true
stand-off, unseen (chapter 2).

**The controller follows the camera, not a tool.** All errors are defined for the
camera's optical centre. A tool mounted beside the camera would need its offset added
to $d^{*}$ and, on curves, a correction for the lever arm.

The desired orientation is built by `desired_downward_camera_rotation`: columns
$\mathbf{x}_c = (t_x, t_y, 0)$, $\mathbf{z}_c = (0, 0, -1)$,
$\mathbf{y}_c = \mathbf{z}_c \times \mathbf{x}_c$.

### Open loop, for comparison

`OpenLoopPathController` in the same file is the baseline without a camera in the loop.
It receives a list of waypoints with tangents, computed once from the overhead image
before the motion starts (chapter 6), and applies the *same* law (7.3) with the
waypoint in place of the measured edge point. It switches to the next waypoint when the
camera is within 4 mm of the current one. It has no curvature feedforward and no speed
scheduling.

"Open loop" here refers to the *visual* loop. The robot still closes its joint loops
and tracks the planned path accurately. What it cannot do is notice that the part is
not where the plan says.

## Showcase: a part that moves during the task

```bash
vg-cli compare e0_line_follow_disturbance e0_line_follow_disturbance \
       --baseline-controller open_loop_baseline
```

```text
--- Baseline ---
scenario=e0_line_follow_disturbance fidelity=Analytical seed=103 steps=360 sim=3.59s wall=1.45ms success=false
  cross_track: rms=5.8961mm p95=9.1729mm max=9.5262mm | yaw: rms=2.0003deg max=2.5000deg | standoff_rms=0.0438mm standoff_final=-0.0079mm
  ...
--- Candidate ---
scenario=e0_line_follow_disturbance fidelity=Analytical seed=103 steps=360 sim=3.59s wall=1.29ms success=true
  cross_track: rms=1.3433mm p95=3.5185mm max=5.2170mm | yaw: rms=0.7368deg max=2.4767deg | standoff_rms=0.0438mm standoff_final=-0.0082mm
  ...
Delta: cross_track_rms=-4.5528mm (4.39x improvement), yaw_rms=-1.2635deg
```

A straight edge is followed from a start 4 mm to the side. At 1.4 s the edge jumps by
6 mm and turns by 2.5°. Measurements are 20 ms old on arrival.

![Line chart of cross-track error against time. Both curves start at 4 mm and decay to zero by 1 s. At 1.4 s both jump to about minus 5.2 mm. The closed-loop curve returns to zero within about one second; the open-loop curve keeps growing linearly to minus 9.5 mm at 3.6 s.](figures/openclosed.svg)

*Figure 7.2 — Cross-track error with and without the camera in the loop. Tier A,
scenario `e0_line_follow_disturbance`, seed 103, one run each.*

Before the disturbance the two runs behave alike: both remove the initial 4 mm with the
time constant $1/k_n$. After it, the closed loop removes the new error along the same
exponential (−5.18 mm at 1.40 s, −0.69 mm at 1.92 s; equation (7.2) predicts a factor
$e^{-2} = 0.135$ over 0.5 s). The open loop keeps following the planned line. Its error
does not merely stay at 5.2 mm: the edge has also *turned*, so the planned line and the
real edge diverge, and the error grows to 9.5 mm.

The same comparison on rendered images, with a curved outline:

```bash
vg-cli compare e4_open_loop_baseline e4_eye_in_hand_contour_follow
```

```text
Delta: cross_track_rms=-0.9729mm (3.05x improvement), yaw_rms=-0.3205deg
```

Here the outline of a kidney-shaped part is first extracted from the overhead camera,
then followed with the wrist camera at 20 frames per second; the part is shifted by
4.5 mm and 2° at 2.0 s. Closed loop: 0.476 mm RMS, maximum 2.75 mm, 0.24 mm at the end.
Open loop: 1.449 mm RMS, 3.29 mm at the end. (Tier B, seed 401, one run each.)

The maximum of 2.75 mm in the closed-loop run is the disturbance itself, seen for the
few frames it takes to react. A closed loop cannot prevent an error it has not yet
observed; it bounds how long the error lasts.

The baseline has no acceptance limit, so its run always prints `success=true`. It is there
to be compared with, not to pass.

## Following a seam on a curved surface

### What a single camera cannot see

On a flat part the camera measures position in the plane, and height is taken from the
known table. On a curved panel the height under the camera changes along the path and
is not known. A single image cannot supply it: moving a surface away from the camera
and enlarging it produce the same picture.

*Laser triangulation* adds the missing information. A line laser fixed to the camera
projects a thin sheet of light. The sheet meets the surface in a bright stripe. Because
the laser looks at the surface from a different direction than the camera, the position
of the stripe in the image depends on the distance of the surface.

![Side view. A camera centre at the top with its optical axis pointing down. A laser to the right emits a sheet, drawn as a red line inclined at 35 degrees to the axis, which meets the surface at point P. A viewing ray from the camera centre reaches P. A second, lower surface is met at a point shifted to the left, seen under a different ray.](figures/triangulation.svg)

*Figure 7.3 — Laser triangulation in the camera's x–z plane. The sheet is seen edge-on.
A surface farther away is met at a different place and therefore under a different
viewing ray.*

### Ray–plane intersection

The laser sheet is a plane fixed in the camera frame. With unit normal $\mathbf{n}$
and offset $d$, a point $\mathbf{X}$ (camera coordinates) lies on it when

$$
\mathbf{n}\cdot\mathbf{X} + d = 0. \tag{7.8}
$$

A pixel on the stripe defines a viewing ray. With normalised image coordinates
$(x, y)$ of the undistorted pixel, the ray is $\mathbf{X} = t\,\mathbf{r}$ with
$\mathbf{r} = (x, y, 1)$ and $t > 0$. Substituting into (7.8):

$$
t = -\frac{d}{\mathbf{n}\cdot\mathbf{r}}, \qquad \mathbf{X} = t\,\mathbf{r}. \tag{7.9}
$$

Since $r_z = 1$, the parameter $t$ is the depth $Z$ of the point. Each stripe pixel
yields one 3D point; one image yields a whole *profile*, a cross-section of the surface
along the stripe.

The pair $(\mathbf{n}, d)$ is the **laser plane calibration**. It is part of the
calibration set (`LaserPlaneCalibration` in `crates/vg-core/src/types.rs`), with a true
and an assumed copy like every other calibration quantity. The default is
$\mathbf{n} = (-\cos 35°,\ 0,\ -\sin 35°)$ and $d = 0.2155$ m: the sheet makes an angle
of 35° with the optical axis and meets a surface at 0.35 m depth 18 mm ahead of the
optical axis, along the camera's $x$ axis, which is the direction of travel. The laser
therefore measures the seam slightly *before* the camera gets there.

### Sensitivity, and why grazing rays are rejected

How much does the 3D point move when the stripe is located one pixel differently?
Differentiate (7.9) with respect to an image coordinate $c$ (a column or a row), with
$\mathbf{r}_c = \partial\mathbf{r}/\partial c$:

$$
\frac{\partial\mathbf{X}}{\partial c}
= -d\,\frac{\mathbf{r}_c\,(\mathbf{n}\cdot\mathbf{r}) - \mathbf{r}\,(\mathbf{n}\cdot\mathbf{r}_c)}{(\mathbf{n}\cdot\mathbf{r})^{2}}. \tag{7.10}
$$

The denominator is the square of $\mathbf{n}\cdot\mathbf{r}$, which is proportional to
the sine of the angle between the viewing ray and the sheet. When a ray runs nearly
*within* the sheet, the two barely intersect, the denominator goes to zero, and a
small pixel error becomes an arbitrarily large error in space. Such a ray is called
*grazing*.

For the default geometry, at the image point where the stripe normally lies
($x \approx 0.051$), $\mathbf{n}\cdot\mathbf{r} = -0.616$ and (7.10) gives about
0.9 mm of depth per pixel of stripe position, against 0.67 mm per pixel within the
plane. A triangulation angle of 35° thus measures depth about as finely as position.
A sheet at only 5° to the optical axis, crossing it at the same depth, would cost
7.7 mm of depth per pixel.

The upstream function `laser_line_to_profile` computes (7.9) for every stripe point,
reports $\lVert\partial\mathbf{X}/\partial c\rVert$ as `mm_per_px`, and marks a sample
as `GrazingRay` when the angle between ray and sheet is below `min_incidence_deg`
(5° here).

### Finding the stripe and the seam

`LaserSeamTracker::extract` in `crates/vg-perception/src/laser3d.rs`:

1. **Stripe.** The upstream `LaserExtractor` scans every image row. In each row it
   finds the pair of a rising and a falling edge that bounds a bright band 1–12 px
   wide, and takes the **midpoint of the two subpixel edge positions** as the stripe
   centre. (It is not an intensity centroid.)
2. **Profile.** Each centre is triangulated with the *assumed* camera model and laser
   plane and transformed to the world with the assumed camera pose at capture time.
3. **Validity.** The observation is `Lost` if fewer than 24 points are valid or if more
   than 40 % of the detected points were grazing.
   Short stripe fragments and points far from the local median are dropped first: they are
   usually spatter or reflections.
4. **Seam.** The scenario states the kind of joint, and each kind has its own fit. A
   **lap joint** is a step between two parallel sheets: the seam lies at the step, on the
   lower sheet. A **fillet corner** is the intersection of two straight lines. The basic
   case is a **V-groove**, a notch 3.5 mm deep and 11 mm wide in the first scenarios. A
   straight chord is laid through the surface on both sides of the notch, up to 15 mm of it. The
   profile point farthest below the chord is the bottom of the groove, and the two flanks refine its
   position. The **seam point is then placed on the chord**, not at the groove bottom: the
   controller should hold its stand-off from the surface, not from the bottom of the notch. When the
   profile does not show at least 3 mm of straight surface on both sides, there is no seam point, and
   the log says why. The two surfaces must also be at the same height, to 0.8 mm: a chord from the
   surface on one side to a plate that lies on the other would put the point beside the groove. And
   the flanks must be straight and meet at the bottom, which the notches that spatter leaves do not.
   So only V-shaped grooves are measured, wide enough for four points on each flank.
5. **Lean of the sheet.** The laser sheet is inclined by 35°, so a point that lies $h$ below
   the surface is lit $h\tan 35°$ further along the camera's $x$ axis. If the tool is turned by
   $\psi$ against the seam, this shift has a part across the seam, $h\tan 35°\sin\psi$. The
   corner of a fillet is computed with the shift. The step of a lap joint does not need it,
   because its wall runs along the seam. The groove point leaves it out and is off to the
   side by 0.26 mm at 6° for a depth of 3.5 mm: its correction needs the direction of the
   seam, which one profile does not show.

### Building a surface frame

Six degrees of freedom need an orientation reference: a frame attached to the surface
at the seam. It consists of the tangent $\mathbf{t}$ along the seam, the outward
surface normal $\mathbf{n}$, and $\mathbf{b} = \mathbf{t}\times\mathbf{n}$ across the
seam. (A frame of tangent, surface normal and their cross product along a curve on a
surface is known as a *Darboux frame*; the code uses that name.)

One profile gives only the direction across the seam, that of the lit line on the surface. The
tangent needs motion. The tracker therefore measures single profiles and keeps nothing from one
image to the next; the follower keeps the points and fits the frame to them:

- **Side and heading** come from the lit points: the groove bottom, the fillet corner or the root
  of the lap step. The lit bottoms of a groove lie on a line parallel to the seam, whichever way the
  tool is turned.
- **Height and slope along the seam** come from the points on the surface beside them, because
  the bottom of a groove also rises and falls with its depth.
- Both are parabolas through the points up to 14 mm to either side of the place in question.
  The curvature is held back by the expectation that a seam has a radius of 360 mm or more (one
  sigma), so that noise on a short piece does not look like a curve. Points further than three
  sigma from the fit are left out and counted.
- **Normal**: tangent times the direction of the lit line, on the side of the camera.

The fit states a sigma for the direction. It contains the scatter of the points and the unknown
curvature, but not an error of the calibration or a motion of the part.

**The start.** Until the direction is known with a sigma of 1° or better, the frame does not
exist, and nothing takes its place. A tool at the seam keeps its orientation and closes its distance
to the seam. A tool that comes from a search or from an overhead look advances as soon as it sees the
seam and comes down only when the direction is known. Both rest on one declared assumption: that the
camera's $x$ axis points roughly along the seam, with a sigma of 10° and at most 30° off. The slope
of the points seen so far is weighted against it. The log calls this state `stated_direction`. If the
direction is still unknown after 18 mm, or is further off than that, the robot stops and says why.
If only noise hides the direction, the last 6 mm of this way are done with a quarter of the feed.

The first millimetres of the seam, about 9 in these runs, are used up for this measurement. If they
have to be processed, start the approach that much earlier or add a run-in. The run summary states
the place as `seam_followed_from_mm`. The progress of a run is the place that the tool reaches, so it
counts the advance.

### The six-degree-of-freedom law

`Surface3dController::step` in `crates/vg-control/src/surface3d.rs`. The desired camera
position is the seam point raised along the normal by the stand-off:

$$
\mathbf{p}^{*} = \mathbf{p}_{\text{seam}} + h^{*}\,\mathbf{n}.
$$

The position error $\mathbf{e} = \mathbf{p}^{*} - \mathbf{c}_{\text{cam}}$ is split.
Its component along the tangent is discarded; the remainder
$\mathbf{e}_\perp = \mathbf{e} - (\mathbf{e}\cdot\mathbf{t})\,\mathbf{t}$ contains
cross-track and stand-off error together. Then

$$
\mathbf{v} = v_t\,\mathbf{t} + k_p\,\mathbf{e}_\perp, \qquad
\boldsymbol{\omega}_c = k_o\,\theta\mathbf{u}, \tag{7.11}
$$

with $\theta\mathbf{u}$ from $\mathbf{R}^{\top}\mathbf{R}^{*}$ and the desired
orientation "optical axis along $-\mathbf{n}$, image $x$ along $\mathbf{t}$". Both
velocities are clamped (0.14 m/s and 0.75 rad/s). The structure is that of (7.3) with
the two feedback directions merged; there is no curvature feedforward. The travel speed is
constant, or, as an option, inversely proportional to the measured cross-section of the
groove, so that a wider gap is passed more slowly.

One detail is specific to the look-ahead of the laser. The stripe lies 18 mm ahead of
the camera, so the newest measurement describes a place the camera has not reached. The
controller keeps the seam samples and evaluates the fitted curve at the **place nearest to the
point under the camera**; this gives the point and the frame of (7.11).

### The simulated surface

`crates/vg-sim/src/surface.rs` provides surfaces with a V-groove seam, among them a plane
tilted by 9° and −10° and a cylindrical panel of 280 mm radius rolled by 8°, and two more
joints: a lap joint and a fillet corner. A preset lays its panel along the table. A panel that
a scenario states itself, in `surface_3d`, has a turn about the vertical, `yaw_deg`. Overhead
guidance takes the `+X` of the table as the direction of travel: if the panel points more than
90° away from it, the seam is scanned backwards and the run fails. `vg-cli run` warns of it.
`render_laser_stripe_image_with_hazards` intersects the **true** laser plane with the surface
(bisection along each cross-seam line), projects the intersection through the true
camera and draws a Gaussian stripe of $\sigma = 1.25$ px on a dark image with noise.
The image contains the stripe and nothing else: no ambient light, no surface texture and
no speckle. One scenario adds spatter and a ghost reflection.

## Showcase: seam following with a laser

```bash
vg-cli run e5_tilted_plane_laser
vg-cli run e5_curved_surface_seam
vg-cli run e5_laser_calib_mismatch
```

The program prints two orientation errors. "Normal error" is the angle between the
camera's viewing direction and the true surface normal; "yaw" is the rotation about that
normal, away from the seam direction. All errors are measured at the process point of the
tool: on the declared axis of the camera, at the stand-off of 350 mm. A torch with its tip
there would show these errors. A torch of another length, or one that is not on the camera
axis, is not represented. (Tier B, seeds 501, 502 and 503, one run each.)

| Scenario | Cross-track RMS | Stand-off RMS | Normal error RMS | Yaw RMS |
|---|---:|---:|---:|---:|
| Tilted plane | 0.006 mm | 0.046 mm | 0.01° | 0.01° |
| Cylinder, $R = 280$ mm | 0.005 mm | 0.076 mm | 1.53° | 0.02° |
| Tilted plane, wrong laser plane | 0.042 mm | **13.292 mm** | 0.00° | 0.00° |

On the plane the tool holds seam, height and tilt to hundredths of a millimetre and
of a degree. On the cylinder it holds the seam, and the tilt lags: 2.1° at the start, where the
direction is not known yet, and 1.65° later, because there is no feedforward for the turning
normal.

Where the tilt is measured matters. Against the normal at the surface point nearest to the
camera, the tilt would be smaller by the factor $(280 + 350)/280 = 2.25$, from the radius and
the stand-off of 350 mm.

**The third row is the lesson of this section: an error of the laser plane is not noticed by
anything in the loop.** The true laser plane is tilted by 1.5° and shifted by 2.2 mm relative
to the assumed one. The camera still looks along the surface normal and holds the seam, but the
triangulated depth is wrong, and the controller believes it. The same scenario with a share of
this error (tier B, seeds 70000–70004; the runs that go on agree between the UR5e and the ABB cell
to 0.02 mm):

| Share of the error | Stand-off error at the end | NEES | Run |
|---:|---:|---:|---|
| 0 | 0.05 mm | 0.00 | normal |
| 1/8 | 1.9 mm | 7.5 | not noticed |
| 1/4 | 3.8 mm | 31 | not noticed |
| 1/2 | 7.8 mm | 128 | not noticed |
| 3/4 | 11.8 mm | 297 | not noticed |
| 0.9 | 14.3 mm | 435 | not noticed |
| 1 | 15.9 mm (ABB) | 543 | ABB: not noticed. UR5e: stops at 0.7 s, direction of the seam not known after 18 mm |
| −1 | 14.7 mm | 450 | not noticed |

So such an error moves the tool by up to 16 mm, and nothing in the loop reports it. Only the
simulator sees it, as a NEES far above 1. A large one can end in a stop, but for another reason: the
tool climbs so fast at the start that the stripe hardly moves along the seam for the first 0.3 s, so
the direction does not become known. On the UR5e that begins at 95 % of this error, on the ABB
between 100 and 125 %. **This stop is not a check of the
calibration.** The same error with the opposite sign moves the tool by 14.7 mm the other way,
and the run goes on to its end.

Equation (7.9) predicts the size. An offset error $\delta d$ changes the depth by
$\delta d/\lvert\mathbf{n}\cdot\mathbf{r}\rvert = 2.2/0.616 = 3.6$ mm; a rotation of
the normal by $\delta$ about the camera $y$ axis changes $\mathbf{n}\cdot\mathbf{r}$ by
about $0.79\,\delta$ and the depth by $d \cdot 0.79\,\delta/(\mathbf{n}\cdot\mathbf{r})^{2}
= 11.8$ mm for 1.5°. Acting in the same direction, the two add to 15.4 mm for the full error. This
is linear in the errors: three quarters of it give 11.5 mm, and the run shows 11.8 mm.

This is the three-dimensional counterpart of the hand-eye result of chapters 2 and 5:
a feedback loop removes errors it can observe, and a calibration error along the
measuring direction is not one of them. The scenario has a stand-off limit of 1 mm and
prints `success=false`. That is its purpose.

**A second sensor sees it.** In `e5_cross_sensor_calib_watchdog` the triangulated stripe is
projected into the overhead camera and compared with the stripe seen there. With the wrong
laser plane the two differ by 5.51 px (median), with the correct one by 0.50 px, and the
controller stops after three readings above 3 px. (Tier B, seed 511, one run.) The check knows
the stripe only by its brightness and width: a highlight that runs along the stripe looks the
same to it. When the overhead camera sees too little of the stripe, the check judges nothing and
the robot goes on; the log marks these frames.

### Other joints, and finding the seam

| Scenario | What it adds | Cross-track RMS | Stand-off RMS |
|---|---|---:|---:|
| `e5_lap_joint_laser` | 4 mm lap step | 0.098 mm | 0.027 mm |
| `e5_fillet_corner_laser` | fillet corner of 100° | 0.024 mm | 0.004 mm |
| `e5_variable_gap_adaptive_speed` | groove depth 2.0–4.8 mm, speed follows the cross-section | 0.386 mm | 0.045 mm |
| `e5_blind_search_and_lock` | starts 92 mm beside the seam; the wrist sweeps until the laser finds it, locked after 0.97 s | 0.398 mm | 0.122 mm |
| `e5_overhead_guided_laser_lock` | seam outside the wrist view; the overhead camera gives the start, locked after 1.22 s | 0.174 mm | 0.042 mm |
| `e5_spatter_and_moving_seam` | the seam moves at 5 mm/s and turns; spatter and a ghost reflection | 2.328 mm | 0.419 mm |

(Tier B, seeds 506–510 and 512, one run each.) A search that finds nothing within its time
limit stops the robot. The moving seam is followed without a velocity estimate, so it lags as
equation (7.7) says.

The moving seam exceeds its limits on the cross-track error and on the yaw about the normal
(7.4° RMS, limit 3.5°). The direction is fitted to places that the stripe has passed. When the
seam moves sideways, the older ones no longer lie on it, so the fitted line is turned.

**A seam that starts beside the tool costs path error until the tool has closed the distance.** In
the scenes on a flat panel with a limit of 0.60 mm RMS, runs that start up to about 3 mm beside the
seam pass (0.55 to 0.60 mm) and runs that start 5.6 mm beside it do not (1.1 to 1.2 mm). The way to
the seam is what counts: from 0.5 s on, the error is 0.10 mm in a run that starts 5.6 mm beside. The
depth of the groove makes no difference.

### In the Studio

- An **E4** scenario in the **Studio** workspace: the 3D scene shows the outline, the
  planned path and the camera path; the timeline shows **Cross-track error** and
  **Yaw error** with the gate as a reference line. In the *Setup* tab, change the step
  disturbance under *Perturbations* and run again. *Control* switches between closed loop
  and the open-loop baseline; the **Compare** workspace overlays both.
- An **E5** scenario: the camera view shows the stripe with the detected seam point,
  the 3D scene the triangulated profile at each step and the estimated normal.

## Limitations and failure modes

- **After an overhead look, a torch can hit a leaning panel before the laser has seen the seam.** The
  overhead look does not know the tilt of the panel, and the tool goes to the seam as if the panel were
  level. In simulated scenes the point where the tool works came up to 7 mm below the surface with a
  tilt of up to 5°, up to 22 mm with 10° and up to 37 mm with 15° (tier B, 180 scenes per robot). The
  run does not report it, because only the part after the lock is scored. These are the largest
  values of the runs that were made and no bound, so they are no safe height for an approach.
- **A panel that is curved across the seam can give no seam point.** The groove needs a straight
  surface on both sides. In simulated profiles there was none at a radius of up to 280 mm, and in
  some cases at 500 mm.
- **Simulation at tiers A and B, one seed per result.** The E5 rows in particular are single
  runs on a rendered stripe without ambient light, texture or speckle. Real laser stripes on
  metal are dominated by exactly those effects.
- **Height on a plane is not measured.** The planar law holds the *believed* height
  above the *assumed* table.
- **Proportional feedback only.** There is no integral action. A constant disturbance,
  such as a steadily drifting part (7.7), leaves a constant error unless the estimator
  of chapter 8 supplies the feedforward.
- **Curvature feedforward uses the measured curvature**, a second derivative of a
  measured curve, estimated over a 6 mm window. It is noisy, and on the kidney outline
  the heading error (3.0° RMS in E4) is much larger than on a straight line (0.74°).
- **No look-ahead on the plane.** The planar controller reacts to the curvature under
  the camera. It does not slow down *before* a corner.
- **Sharp corners are not handled.** At a true corner the curvature is unbounded, the
  tracker's smoother rounds it, and the law cuts it. No scenario contains a path that
  must stop and turn.
- **On the plane the camera is the controlled point.** No tool offset is modelled there. The
  seam controller can hold a point that trails the laser line.
- **The seam detector must be told the kind of joint**, and expects the seam near the middle
  of the stripe. A butt joint without a gap leaves no mark in the profile and is not found.
- **The end of the seam is not detected.**
- **Most runs start on the seam.** Except in the two search scenarios the start pose comes from
  the true seam, and the stripe image has at most 2 grey levels of noise.
- **The surface frame needs motion.** The first 9 mm or so are used up to measure the direction. A
  seam that turns sharply within the 14 mm to either side of a place is cut short there.
- **A noisy image can make the start impossible.** The direction has to be known within 1° (one
  sigma, in the middle of the samples) after 18 mm. In the built-in cell this works up to a declared
  image noise of 0.6 px (`uncertainty.pixel_noise_floor_px`, 0.15 px by default); at 0.75 px the robot
  stops. With spatter on a moving seam it already stops at 0.3 px. A longer focal length allows more
  noise.
- **An overhead look at a leaning panel can stop.** The way of the tool from the side counts in the
  18 mm. With a tilt of up to 15° about one run in five stopped before it reached the seam.
- **Roll is the error of the camera's mount that matters most at the start.** At one sigma of the
  declared mount it turned the first direction by 0.2 to 0.3°, in the worst case by 1.1°.
- **The normal's sign is kept by continuity only.** No scenario shows a flip (the runs
  above report none), but nothing other than continuity prevents one.
- **A wrong laser plane is invisible to the loop** (up to 15 mm above) unless a second camera
  checks it. The reported uncertainty does not contain it either.

## References

Path-following and tracking laws in task coordinates, including feedforward of the
reference motion: Siciliano, Sciavicco, Villani and Oriolo (2009); Corke (2017).
Visual servoing on moving targets and the feedforward term for target motion:
Chaumette and Hutchinson (2007). Ray–plane geometry and camera models: Hartley and
Zisserman (2004). Subpixel extraction of line-shaped structures such as laser stripes:
Steger (1998). Related constraint-based task specification and bounded-deviation
path following include eTaSL/eTC (Aertbeliën and De Schutter 2014) and BoundMPC
(2025); recent industrial seam and surface-scanning work includes TAWP (2026) and
curvature-adaptive freeform scanning (2026). Full entries in
[chapter 15](ch15-references.md). Project documents:
`docs/dev/adr/0003-visual-control-and-safety-policy.md` and
`docs/dev/results/laser-seam.md`.

## Exercises

1. A circle of radius 50 mm is traversed counter-clockwise seen from above. Give
   $\mathbf{t}$, $\mathbf{n}$ and $\kappa$ at its rightmost point. Does $\mathbf{n}$
   point into or out of the circle? Repeat for clockwise travel.
2. With $v_{\text{nom}} = 40$ mm/s, $c_\kappa = 35$ mm and a radius of 25 mm, compute
   the travel speed from (7.6) and the turning rate from (7.4) in degrees per second.
3. Without curvature feedforward and with $k_\psi = 6.5\ \text{s}^{-1}$, what standing
   heading error does the situation of exercise 2 produce?
4. In figure 7.2 the open-loop error grows linearly after the disturbance. From the
   travel speed (45 mm/s) and the rotation of the edge (2.5°), predict the slope and
   compare with the figure (−5.21 mm at 1.40 s, −9.47 mm at 3.56 s).
5. Derive (7.9) and (7.10). For the default laser plane and a ray through the image
   centre, compute the depth and the depth change per pixel ($f = 520$ px).
6. A sheet makes an angle $\alpha$ with the optical axis and crosses it at depth $Z_0$.
   Show that for a ray near the axis the depth sensitivity is approximately
   $Z_0/(f \tan\alpha)$ per pixel. At which $\alpha$ does depth resolution equal the
   in-plane resolution $Z_0/f$?
7. Run `vg-cli run e5_grazing_ray_guard`. The run never moves. Using the validity rule
   of `LaserSeamTracker::extract`, explain why, and why this is the intended outcome.
