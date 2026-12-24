# Robot kinematics for visual control

## The idea

A visual controller decides how the camera should move: "translate 20 mm/s to the left
and rotate 0.1 rad/s about the optical axis". A robot arm is driven by joint motors. The
link between the two is *kinematics*: the geometry that relates joint angles to the pose
of the flange, and joint velocities to its velocity.

Three questions have to be answered at every control step.

1. Where is the camera, given the joint angles? (*forward kinematics*)
2. Which joint velocities produce a wanted camera velocity? (*the Jacobian and its
   inverse*)
3. What if the arm cannot produce that velocity, because it is near a configuration
   where it loses a direction of motion, or because a joint would have to move faster
   than it can? (*singularities, damping and limits*)

This chapter answers them for the six-axis arm used throughout the project, a Universal
Robots UR5e, and then describes how the simulation turns commanded joint velocities
into motion.

## Forward kinematics

The UR5e is a chain of six revolute joints. Each joint $i$ contributes a fixed transform
from the previous link to the joint (taken from the robot description file) and a
rotation by the joint angle $q_i$ about the joint axis $\mathbf{a}_i$. The pose of the
flange in the base frame is the product along the chain:

$$
{}^{b}\mathbf{T}_{e}(\mathbf{q}) \;=\; \prod_{i=1}^{6} \mathbf{A}_i \,\operatorname{Rot}(\mathbf{a}_i, q_i),
$$

where $\mathbf{A}_i$ is the fixed joint origin and $\operatorname{Rot}(\mathbf{a}, q)$
is the rotation by $q$ about the axis $\mathbf{a}$.

The project does not implement this itself. It uses `etendue_kinematics::RobotModel`,
loaded from the URDF and manifest that the [cell file](cell-file.md) names (`Cell::load`
in `crates/vg-sim/src/cell/mod.rs`); for the built-in cell they are in `assets/robots/ur5e/`. `RobotModel::tcp_pose(q)` returns
${}^{b}\mathbf{T}_{e}$, and the camera pose follows by one multiplication with the
hand-eye transform (chapter 2).

The built-in cell has one reference posture, `initial_q` in the cell file,

$$
\mathbf{q}_0 = \left(0,\; -\tfrac{\pi}{2},\; \tfrac{\pi}{2},\; -\tfrac{\pi}{2},\; -\tfrac{\pi}{2},\; 0\right),
$$

in which the upper arm points up, the elbow is bent by 90° and the flange points
straight down. The table is placed 0.39 m below the flange in this posture, which puts
it 0.35 m below the camera.

*Inverse kinematics*, finding joint angles for a wanted pose, is needed only once per
run, to place the robot at its start pose (`RobotModel::ik`, an iterative solver seeded
with the reference posture). It is not part of the control loop: the loop works with
velocities.

## The geometric Jacobian

Let the flange twist in the base frame be
$\boldsymbol{\nu} = (\mathbf{v}_e, \boldsymbol{\omega}_e)$, as defined in chapter 2. It
depends linearly on the joint velocities:

$$
\boldsymbol{\nu} \;=\; \mathbf{J}(\mathbf{q})\,\dot{\mathbf{q}} .
$$

The $6\times6$ matrix $\mathbf{J}$ is the *geometric Jacobian*. Its columns have a
direct physical meaning. Hold all joints still except joint $i$ and turn it at unit
speed. Everything beyond the joint rotates about the joint axis. If $\mathbf{z}_i$ is
the unit vector along that axis and $\mathbf{p}_i$ a point on it (both in the base
frame, both depending on $q_1 \dots q_{i-1}$), and $\mathbf{p}_e$ is the flange origin,
then the flange turns with angular velocity $\mathbf{z}_i$ and its origin moves with
velocity $\mathbf{z}_i \times (\mathbf{p}_e - \mathbf{p}_i)$. That is column $i$:

$$
\mathbf{J}_i \;=\; \begin{bmatrix} \mathbf{z}_i \times (\mathbf{p}_e - \mathbf{p}_i) \\ \mathbf{z}_i \end{bmatrix}.
$$

Because velocities of a rigid chain add, the twist for arbitrary joint velocities is the
sum of the columns weighted by $\dot q_i$.

`RobotModel::tcp_jacobian` computes exactly this, rows 0–2 linear and rows 3–5 angular,
in the base frame:

```rust
let (linear, angular) = if revolute {
    (z.cross(&(p_tcp - p)), z)
} else {
    (z, Vector3::zeros())
};
```

(The excerpt is from the pinned `etendue-kinematics` crate; the `else` branch handles
sliding joints, which the UR5e does not have.)

## Inverting the Jacobian, and why not to do it naively

The controller has $\boldsymbol{\nu}$ and wants $\dot{\mathbf{q}}$. When $\mathbf{J}$
is invertible the answer is $\dot{\mathbf{q}} = \mathbf{J}^{-1}\boldsymbol{\nu}$. The
difficulty is what happens when it is not, or nearly not.

### Singularities

At certain joint configurations the columns of $\mathbf{J}$ become linearly dependent.
The arm then cannot move its flange in some direction, whatever the joints do. Such a
configuration is a *singularity*. A six-axis arm of the UR type has three kinds:

- **elbow**: the arm is fully stretched (or fully folded); the flange cannot move
  further outward, and it has lost the radial direction;
- **wrist**: the axes of joints 4 and 6 are parallel ($q_5 = 0$ or $\pi$); two joints
  produce the same rotation and one rotational direction is lost;
- **shoulder**: the wrist centre lies on the axis of joint 1.

Near a singularity $\mathbf{J}^{-1}$ exists but has very large entries: a small
Cartesian velocity in the nearly lost direction demands enormous joint velocities.

To see this precisely, write the singular value decomposition
$\mathbf{J} = \mathbf{U}\boldsymbol{\Sigma}\mathbf{V}^{\top}$ with singular values
$\sigma_1 \ge \dots \ge \sigma_6 \ge 0$, left singular vectors $\mathbf{u}_i$ (directions
of flange motion) and right singular vectors $\mathbf{v}_i$ (patterns of joint motion).
Then

$$
\mathbf{J}^{-1}\boldsymbol{\nu} \;=\; \sum_{i=1}^{6} \frac{1}{\sigma_i}\,\mathbf{v}_i\,(\mathbf{u}_i^{\top}\boldsymbol{\nu}).
$$

Each Cartesian direction $\mathbf{u}_i$ is served by the joint pattern $\mathbf{v}_i$
with gain $1/\sigma_i$. At a singularity $\sigma_6 = 0$ and the gain is infinite.

### Manipulability

A single number that says how far the arm is from a singularity is Yoshikawa's
*manipulability measure*

$$
w(\mathbf{q}) \;=\; \sqrt{\det\!\left(\mathbf{J}\mathbf{J}^{\top}\right)} \;=\; \prod_{i=1}^{6}\sigma_i .
$$

It is zero exactly at singular configurations. Geometrically, the set of flange twists
reachable with joint velocities of unit norm is an ellipsoid with semi-axes $\sigma_i$,
and $w$ is proportional to its volume.

`RobotModel::manipulability` returns this value. Two cautions apply when reading it.
First, $\mathbf{J}$ mixes linear rows (metres per radian) with angular rows
(dimensionless), so $w$ has mixed units and its magnitude depends on the choice of
length unit; a threshold on $w$ is specific to this robot and to metres. Second, $w$ is
a product: it does not say which direction is weak, only that some direction is. In the
reference posture of this cell $w \approx 0.08$.

### Damped least squares

Instead of demanding $\mathbf{J}\dot{\mathbf{q}} = \boldsymbol{\nu}$ exactly, ask for
the joint velocity that balances tracking error against joint speed:

$$
\dot{\mathbf{q}} \;=\; \arg\min_{\dot{\mathbf{q}}}\;
\lVert \mathbf{J}\dot{\mathbf{q}} - \boldsymbol{\nu} \rVert^{2} + \lambda^{2}\lVert \dot{\mathbf{q}} \rVert^{2}.
$$

Here $\lambda \ge 0$ is the *damping factor* (in this chapter $\lambda$ is not a control
gain). Setting the gradient to zero gives the normal equations
$(\mathbf{J}^{\top}\mathbf{J} + \lambda^{2}\mathbf{I})\,\dot{\mathbf{q}} = \mathbf{J}^{\top}\boldsymbol{\nu}$.
Using the identity
$(\mathbf{J}^{\top}\mathbf{J} + \lambda^{2}\mathbf{I})^{-1}\mathbf{J}^{\top} =
\mathbf{J}^{\top}(\mathbf{J}\mathbf{J}^{\top} + \lambda^{2}\mathbf{I})^{-1}$
(multiply both sides by the two bracketed matrices to verify), the solution is

$$
\dot{\mathbf{q}} \;=\; \mathbf{J}^{\top}\left(\mathbf{J}\mathbf{J}^{\top} + \lambda^{2}\mathbf{I}\right)^{-1}\boldsymbol{\nu} .
$$

This is the *damped least-squares* (DLS) inverse, introduced for robot arms by Nakamura
and Hanafusa (1986) and by Wampler (1986). In terms of the singular values,

$$
\dot{\mathbf{q}} \;=\; \sum_{i=1}^{6} \frac{\sigma_i}{\sigma_i^{2} + \lambda^{2}}\,\mathbf{v}_i\,(\mathbf{u}_i^{\top}\boldsymbol{\nu}).
$$

The gain $1/\sigma_i$ has been replaced by $\sigma_i/(\sigma_i^{2}+\lambda^{2})$. For
$\sigma_i \gg \lambda$ the two are equal. For $\sigma_i \to 0$ the damped gain goes to
zero instead of infinity, and it never exceeds $1/(2\lambda)$, reached at
$\sigma_i = \lambda$.

Damping is not free. The twist actually produced is

$$
\mathbf{J}\dot{\mathbf{q}} \;=\; \sum_{i=1}^{6} \frac{\sigma_i^{2}}{\sigma_i^{2} + \lambda^{2}}\,\mathbf{u}_i\,(\mathbf{u}_i^{\top}\boldsymbol{\nu}),
$$

so the component of the command along a weak direction is attenuated by
$\sigma_i^{2}/(\sigma_i^{2}+\lambda^{2})$. Near a singularity the flange deviates from
the commanded path. That is the price of bounded joint speeds, and it is why $\lambda$
should be large only where it is needed.

![Two plots. Left: the gain applied to each singular direction as a function of the singular value, for the undamped inverse (which diverges at zero) and for damping factors 0.030 and 0.081 (which rise to a peak of one over two lambda and fall back to zero). Right: the damping factor as a function of manipulability used by the project, falling from 0.081 at zero manipulability to 0.001 for manipulability well above the threshold 0.015.](figures/dls.svg)

*Figure 3.1 — Left: gain per singular direction, $\sigma/(\sigma^{2}+\lambda^{2})$, for
the two damping values the project reaches at and below its guard threshold, against the
undamped $1/\sigma$. Right: the project's damping schedule $\lambda(w)$. Curves computed
from the formulae and default parameters in `crates/vg-control/src/jacobian.rs`.*

### Adaptive damping in this project

`DlsVelocityResolver::resolve` in `crates/vg-control/src/jacobian.rs` chooses the
damping from the manipulability at the current configuration:

$$
\lambda(w) \;=\; \lambda_{\min} + \lambda_{\max}\,\exp\!\left(-\left(\frac{w}{w_0}\right)^{2}\right)
$$

```rust
let (_, jac) = model.tcp_jacobian(q);
let manip = model.manipulability(q);
let ratio = manip / self.cfg.manipulability_threshold.max(1e-9);
let lambda = self.cfg.lambda_min + self.cfg.lambda_max * (-ratio * ratio).exp();
// ...
let jjt = &jac * jac.transpose();
let damped = jjt + Matrix6::identity() * (lambda * lambda);
let solved = damped.lu().solve(&twist_vec).map(|y| jac.transpose() * y)
```

with the defaults $\lambda_{\min} = 10^{-3}$, $\lambda_{\max} = 0.08$ and
$w_0 = 0.015$ (`DlsConfig::default()`).

| Manipulability $w$ | $\lambda(w)$ | Regime |
|---|---|---|
| 0.08 (reference posture) | 0.0010 | effectively the plain inverse |
| 0.03 | 0.0025 | |
| 0.015 ($= w_0$) | 0.0304 | guard threshold |
| 0.005 | 0.0726 | |
| 0 | 0.0810 | maximum damping |

Three things about this implementation should be stated plainly.

- The schedule is a smooth Gaussian blend. It is in the spirit of the
  variable-damping schemes of Nakamura and Hanafusa, but it is not their formula. The
  name `lambda_max` is the *additional* damping at $w = 0$; the largest damping factor
  is $\lambda_{\min} + \lambda_{\max}$.
- A small damping $\lambda_{\min}$ is always present, so the plain inverse is never
  used. At $w \approx 0.08$ its effect on the produced twist is negligible.
- The damping is isotropic: it attenuates all directions with small singular values and
  is driven by the product $w$, not by the smallest singular value. A scheme that damps
  only the weak direction would distort the motion less.

When $w < w_0$ the resolver also changes the reported status from `Tracking` to
`SingularityGuard`, with the manipulability in the reason text. The guard does not stop
the robot; it marks the steps on which the produced motion may differ from the commanded
one. The experiment runner counts them.

## Limits

Before and after the inversion the resolver applies speed limits, in this order.

1. **Cartesian speed.** If the linear part of the twist exceeds 0.25 m/s or the angular
   part exceeds 1.6 rad/s, the *whole* twist is multiplied by the smaller of the two
   ratios. Direction is preserved.
2. **Damped inversion**, as above.
3. **Joint speed.** If any joint velocity exceeds half of its rated maximum
   ($0.5 \times \pi$ rad/s $\approx 1.57$ rad/s for every UR5e joint), *all* joint
   velocities are multiplied by the same factor so that the fastest joint sits exactly
   on its limit:

```rust
for (v, j) in q_dot.iter().zip(model.active_joints()) {
    let lim = j.max_velocity * self.cfg.velocity_scale;
    if v.abs() > lim && v.abs() > 1e-12 {
        joint_scale = joint_scale.min(lim / v.abs());
    }
}
```

Scaling all joints together matters. Clipping each joint separately would change the
direction of the flange motion, and the camera would leave the path the control law
intended. Uniform scaling keeps the direction and only slows the motion down; the status
becomes `LimitSaturated`, as it does when the requested flange velocity itself exceeds the
Cartesian speed limits and is scaled down before it is resolved.

## The actuator model

The resolver produces a joint velocity command. The simulator must turn it into the next
joint state. `KinematicActuator::step` in `crates/vg-sim/src/actuator.rs` does so for
each joint independently, over one time step $\Delta t$ (10 ms in all scenarios):

$$
\begin{aligned}
v^{\text{cl}} &= \operatorname{clamp}\!\left(\dot q^{\text{cmd}},\, -v_{\max},\, v_{\max}\right)
&& \text{velocity limit}\\
\dot q_{k+1} &= \dot q_k + \operatorname{clamp}\!\left(v^{\text{cl}} - \dot q_k,\, -a_{\max}\Delta t,\, a_{\max}\Delta t\right)
&& \text{acceleration limit}\\
q_{k+1} &= q_k + \dot q_{k+1}\,\Delta t
&& \text{integration}
\end{aligned}
$$

followed by a position limit: if $q_{k+1}$ would pass within 0.05 rad of a joint limit
it is held there and the velocity is set to zero. The defaults (`ActuatorLimits::default()`)
are $v_{\max} = 0.5 \times$ and $a_{\max} = 0.6 \times$ the rated values of the robot
manifest, that is 1.57 rad/s and 3 rad/s². The acceleration limit allows a velocity
change of 0.03 rad/s per step, so a joint needs about half a second to go from rest to
full speed.

A run in which a joint is held at this position limit for one step or more fails,
whatever its other limits say: the motion is not the one that was commanded. The limit
of the simulation lies 0.05 rad inside the one in the robot's description, from which
`min_joint_margin_rad` in the summary is counted.

If any of the three limits changes the outcome, the step is flagged `saturated`. The
run summary reports the share of flagged steps (`sat=` in the CLI output), and under
`joint_limits` the joints and times at the position limit and the shares of the steps at
the speed and at the acceleration limit. Neither of the two fails a run, and reaching
the acceleration limit is normal. In pose reach it happens at the start, because a
proportional controller commands its largest velocity at the first instant, from rest;
that is the 3 % of a typical pose-reach run. Contour runs with a wrist camera reach it
during the whole path, `e4_eye_in_hand_contour_follow` in half of its steps.

This is a *kinematic* model: velocity is limited and integrated. There are no masses,
no torques, no gravity, no joint elasticity and no tracking error of an underlying
servo, unless one of the following optional imperfections is switched on
(`ActuatorState::step`):

| Option | Effect | Default |
|---|---|---|
| `command_delay_steps` | the command passes through a FIFO of that many steps | 0 |
| `tau_servo_s` | first-order lag on the command: $f \leftarrow f + \alpha(c - f)$ with $\alpha = \Delta t/(\tau + \Delta t)$ | 0 (off) |
| `repeatability_std_rad` | random jitter added to the true joint angles each step | 0 |
| `joint_bias_rad` | constant offset added to the true joint angles | none |

The last two act only on the *true* joint angles, the ones the simulator uses to place
the camera. The controller keeps reading the unbiased encoder values. This models a
robot whose real geometry differs from its kinematic model, and it respects the rule
that the controller never sees the truth. None of the experiments in chapters 1–5 turns
these options on.

## Showcase

### Reading manipulability and saturation in a normal run

```bash
vg-cli run e0_pbvs_converge
```

```text
  coverage=100.0% lost_steps=0 mean_lat=15.0ms min_manip=0.07740 sat=3.7% final_pos=0.0401mm
```

The smallest manipulability of the run is 0.077, five times the guard threshold, so
$\lambda$ stays at $\lambda_{\min}$ throughout. 3.7 % of the steps, 11 of 300, are
flagged as saturated: the acceleration limit at the start. (Tier A, seed 101, one run.)

### Live: the accuracy against joint-speed trade

The demo below sweeps one joint of the UR5e through a singular configuration. At every
posture of the sweep the same flange velocity is requested and resolved by
`DlsVelocityResolver::resolve`. The charts show the manipulability $w$, the damping
factor $\lambda(w)$ of the schedule above, the flange speed actually produced along the
requested direction, and the fastest joint speed, next to what the same resolver returns
with almost no damping and no joint speed limit.

<div class="vg-demo" data-demo="dls-singularity">
<p class="vg-demo-status">Live demo: damped least squares near a singularity. It loads when it scrolls into view and needs JavaScript and WebAssembly.</p>
</div>

Things to try:

- **Almost no damping.** The produced speed stays on the request until, a few degrees
  from the singularity, the fastest joint reaches its speed limit; from there all joints
  are scaled together and the flange slows down. The dashed curve is the same resolver
  without that limit: its joint speed grows without bound.
- **Project defaults.** Inside the shaded band the produced speed falls towards zero
  while the joint speeds stay bounded. This is the attenuation
  $\sigma_i^{2}/(\sigma_i^{2}+\lambda^{2})$ of the previous section.
- **Raise $w_0$.** Damping starts earlier: the flange deviates from the request at
  postures where the plain inverse would still have been harmless.
- **Change the requested direction.** With the elbow sweep, a translation along base $x$
  is hardly affected: the direction that the stretched arm cannot produce is the radial
  one (here base $z$), and isotropic damping costs little in directions with large
  singular values.

### Driving the arm into a singularity

The wide-start experiment of chapter 5 contains trials in which an image-based
controller backs the camera away from the part. This one runs the arm out of reach:

```bash
vg-cli run g1_pose_reach_wide_start --seed 1109 --law ibvs --estimator --out log.json
```

```text
scenario=g1_pose_reach_wide_start fidelity=Analytical seed=1109 steps=800 sim=7.99s ... success=false
  coverage=28.2% lost_steps=574 mean_lat=27.7ms min_manip=0.00004 sat=20.9% final_pos=552.7276mm
  final: pos=552.728mm rot=148.040deg ... fov_exit=true lost_frames=149/200 saturated_steps=167 singularity_steps=61 stopped=true
```

Reading `steps[i].command.status` and `steps[i].manipulability` from the log gives the
sequence of events:

| Time (s) | Status | Manipulability | What happens |
|---:|---|---:|---|
| 0.00 | `tracking` | 0.086 | normal start |
| 1.02 | `limit_saturated` | 0.057 | a joint reaches its speed limit; all joints are scaled |
| 1.36 | `singularity_guard` | 0.0146 | $w$ falls below 0.015 as the arm stretches; damping rises |
| 2.26 | `hold` | 0.0037 | the part has left the image; the last observation is older than 0.25 s |
| 2.76 | `stopped` | 0.0019 | 0.5 s without a usable observation: latched stop |

The control law asked for a motion the arm could not deliver. Damping and limits kept
the joint velocities bounded, the guard recorded that the motion was no longer
faithful, and the loss of the target ended the run in a safe stop 553 mm from the goal.
Why the control law asked for this motion is explained in chapter 5. (Tier A, seed 1109,
one run.)

### In the Studio

The timeline dock has a **Manipulability** chart with the guard threshold drawn as a
reference line. Run a G1 scenario with the wide start box, select the IBVS law in the
*Setup* tab (section *Control*), and watch the curve approach the line when the camera retreats.

## Limitations and failure modes

- **Kinematic robot.** No dynamics, no servo tracking error by default, no vibration.
  Results say nothing about how a real arm follows aggressive velocity commands.
- **No collision checking.** The arm, the camera and the table do not collide in the
  simulation. A real controller needs workspace limits.
- **Damping is driven by a mixed-unit scalar.** The threshold 0.015 is tuned for this
  robot in metres and would have to be revisited for another arm.
- **The guard reports, it does not avoid.** There is no singularity avoidance, no
  redundancy resolution and no use of joint-limit margins in the control law. A law
  that heads for a singularity is slowed by damping and eventually stopped by the loss
  of its target, as in the showcase.
- **No acceleration or jerk shaping in the controller.** Commands are clipped by the
  actuator model; nothing plans a smooth profile.
- **Velocity limits are conservative constants** (half of the rated joint speed,
  0.25 m/s Cartesian), not the limits of a certified safety function.

## References

Geometric Jacobian and singularities: Siciliano, Sciavicco, Villani and Oriolo (2009),
chapter 3; Lynch and Park (2017), chapter 5. Manipulability: Yoshikawa (1985). Damped
least squares: Nakamura and Hanafusa (1986); Wampler (1986); the tutorial by Buss (2004)
compares the methods. Modern extensions beyond per-step velocity clipping include
jerk-limited online trajectory generation (Berscheid and Kröger 2021, Ruckig),
reactive QP motion control (Haviland and Corke 2021, NEO), geometric motion policies
(Cheng et al. 2021, RMPflow) and GPU-parallelized collision-free motion generation
(Sundaralingam et al. 2023, cuRobo). Full entries in [chapter 15](ch15-references.md).

## Exercises

1. Derive the column of the Jacobian for a sliding (prismatic) joint with axis
   $\mathbf{z}_i$, and compare it with the `else` branch in the code excerpt.
2. Verify the identity
   $(\mathbf{J}^{\top}\mathbf{J} + \lambda^{2}\mathbf{I})^{-1}\mathbf{J}^{\top} =
   \mathbf{J}^{\top}(\mathbf{J}\mathbf{J}^{\top} + \lambda^{2}\mathbf{I})^{-1}$.
3. Show that the damped gain $\sigma/(\sigma^{2}+\lambda^{2})$ is largest at
   $\sigma = \lambda$ and equals $1/(2\lambda)$ there. With the project's maximum
   damping, what is the largest joint speed that a Cartesian speed of 0.25 m/s along a
   single singular direction can cause?
4. A singular direction has $\sigma = 0.01$ and the manipulability is 0.005. Using the
   table of $\lambda(w)$, what fraction of a commanded velocity along that direction is
   actually produced?
5. The actuator allows 3 rad/s². A controller with gain 2.5 s⁻¹ starts 40 mm from its
   goal at a stand-off where 1 rad of joint motion moves the camera by about 0.4 m.
   Estimate for how long the acceleration limit is active, and compare with `sat=3.7%`
   of a 3 s run.
6. Explain why clipping each joint velocity separately changes the direction of the
   flange motion while scaling all of them by one factor does not.
