# Visual servoing

## The idea

The task of this chapter is *pose reach*: bring the camera to a specified pose relative
to a part. The part lies somewhere on the table; its position is not known in advance.
The camera starts from a pose that is wrong by some centimetres and some degrees. The
goal is defined relative to the part, for example "0.30 m above the part origin, looking
straight down, image axes aligned with the part".

A *guidance law* is the rule that turns what the camera sees into a camera velocity.
All laws in this chapter have the same shape: define an error $\mathbf{e}$ that is zero
exactly at the goal, and choose the velocity so that the error decays exponentially,

$$
\dot{\mathbf{e}} = -\lambda\,\mathbf{e}, \qquad \lambda > 0 .
$$

They differ in **what the error is made of**, and that one choice decides almost
everything about their behaviour.

| Law | Error is defined in | Uses the camera |
|---|---|---|
| **Look-then-move** | 3D space, from one image | once |
| **Position-based (PBVS)** | 3D space, from every image | continuously |
| **Image-based (IBVS)** | the image: positions of feature points | continuously |
| **Hybrid 2.5D** | partly the image, partly 3D rotation | continuously |

A law that works in 3D space must reconstruct 3D quantities from the image, and for
that it needs the calibration. Its camera path is simple and predictable, and its
accuracy is the accuracy of the reconstruction. A law that works in the image needs no
reconstruction: when the image looks as it should, the camera is where it should be,
whatever the calibration says. Its camera path in space is a by-product, and can be a
bad one.

The chapter derives the four laws, shows how each is implemented, and then measures
them on one task under five conditions. The measurements confirm both statements of the
previous paragraph, with numbers.

## The task

`PoseReachTask` (`crates/vg-control/src/guidance.rs`) holds what the controller is told:

```rust
pub struct PoseReachTask {
    /// Desired camera pose expressed in the part frame (`part_se3_cam_goal`, metres).
    pub part_se3_cam_goal: Isometry3<f64>,
    /// Model points of the part in the part frame (metres, on the `z = 0` face).
    pub feature_points_m: Vec<[f64; 3]>,
}
```

In the experiments the part is an L-shaped bracket, 80 × 60 mm, and the model points
are its six sharp corners. The goal is ${}^{o}\mathbf{T}_{c^{*}}$: the camera 0.30 m
above the part origin, looking straight down. The controller knows the shape and size
of the part and the goal relative to it. It does not know where the part is.

From the task and the intrinsics alone one can compute what the model points look like
from the goal pose: the *goal features* $\mathbf{s}^{*}$. A model point
${}^{o}\mathbf{p}_i$ has goal-camera coordinates
${}^{c^{*}}\mathbf{p}_i = ({}^{o}\mathbf{T}_{c^{*}})^{-1}\,{}^{o}\mathbf{p}_i$ and
normalised image coordinates $(x_i^{*}, y_i^{*}) = (X_i/Z_i, Y_i/Z_i)$. The hand-eye
transform and the table plane are not involved.

Every law implements one trait:

```rust
pub trait GuidanceLaw: Send {
    /// Which law this is.
    fn kind(&self) -> GuidanceLawKind;

    /// Compute the command at simulation time `t_sim` for joint state `q`.
    fn step(
        &mut self,
        t_sim: f64,
        model: &RobotModel,
        q: &[f64],
        assumed: &AssumedCalibration,
        latest_obs: Option<&ObservationEnvelope<PointSetObservation>>,
    ) -> Result<RobotCommand>;

    /// Judge the command that the robot gets instead of the one that `step` returned.
    fn judge(&mut self, t_sim: f64, command: RobotCommand, predicted: bool) -> RobotCommand;
}
```

`judge` is for whoever changes a command of the law, such as the field-of-view governor: a hold
that comes from the change then ends in a stop like any other (chapter 10). `predicted` tells the
law that the target pose filter bridged a lost image. The inputs of `step`
are exactly the three things chapter 1 allowed: joint angles, assumed
calibration, an observation envelope. The output is a joint velocity command with a
status.

## Look-then-move

The oldest scheme: look once, compute where to go, go there on encoders alone.

1. From the first usable observation, estimate the part pose in the world,
   ${}^{w}\hat{\mathbf{T}}_{o}$ (how is described under PBVS below).
2. Fix the goal camera pose in the world once and for all:
   ${}^{w}\mathbf{T}_{c^{*}} = {}^{w}\hat{\mathbf{T}}_{o}\,{}^{o}\mathbf{T}_{c^{*}}$.
3. At every step compute the believed camera pose from the joint angles,
   ${}^{w}\mathbf{T}_{c} = {}^{b}\mathbf{T}_{e}(\mathbf{q})\,{}^{e}\mathbf{T}_{c}^{\,\text{assumed}}$,
   and drive it to the goal with the proportional pose law derived in the next section.

`LookThenMoveController` in `guidance.rs` does this. After the first image the camera is
not used again. This is feedback on the robot's own motion, and open loop with respect
to the part: any error in the single measurement, and any change after it, goes
uncorrected.

## Position-based visual servoing (PBVS)

### Pose error and control law

Let the believed current camera pose be ${}^{w}\mathbf{T}_{c}$ and the goal
${}^{w}\mathbf{T}_{c^{*}}$. The goal seen from the current camera is

$$
{}^{c}\mathbf{T}_{c^{*}} = \left({}^{w}\mathbf{T}_{c}\right)^{-1}\,{}^{w}\mathbf{T}_{c^{*}},
\qquad
\mathbf{t} = {}^{c}\mathbf{t}_{c^{*}},
\qquad
\theta\mathbf{u} = \text{rotation vector of } {}^{c}\mathbf{R}_{c^{*}} .
$$

$\mathbf{t}$ is the position of the goal in the current camera frame, and
$\theta\mathbf{u}$ is the rotation that would align the camera with the goal
(chapter 2). The control law is

$$
\mathbf{v}_c = \lambda_p\,\mathbf{t}, \qquad \boldsymbol{\omega}_c = \lambda_r\,\theta\mathbf{u}.
$$

In words: move towards where the goal is, turn about the axis that separates you from
it.

**Why it converges.** The goal is fixed in the world. A point fixed in the world, seen
from a camera moving with twist $(\mathbf{v}_c, \boldsymbol{\omega}_c)$, has camera
coordinates $\mathbf{p}$ that change as

$$
\dot{\mathbf{p}} = -\mathbf{v}_c - \boldsymbol{\omega}_c \times \mathbf{p}. \tag{5.1}
$$

Applied to $\mathbf{t}$:
$\dot{\mathbf{t}} = -\lambda_p\mathbf{t} - \boldsymbol{\omega}_c\times\mathbf{t}$. The
second term is perpendicular to $\mathbf{t}$, so it changes the direction of
$\mathbf{t}$ in the (rotating) camera frame and not its length:

$$
\frac{d}{dt}\lVert\mathbf{t}\rVert^{2} = 2\,\mathbf{t}^{\top}\dot{\mathbf{t}} = -2\lambda_p\lVert\mathbf{t}\rVert^{2}
\quad\Longrightarrow\quad
\lVert\mathbf{t}(t)\rVert = \lVert\mathbf{t}(0)\rVert\,e^{-\lambda_p t}.
$$

For the rotation, the camera turns about the axis $\mathbf{u}$ of the remaining
rotation itself, so the axis stays fixed and the angle obeys
$\dot\theta = -\lambda_r\theta$.

**The path.** The velocity of the camera origin expressed in the world is
${}^{w}\mathbf{R}_{c}\,\mathbf{v}_c = \lambda_p\,({}^{w}\mathbf{p}_{c^{*}} - {}^{w}\mathbf{p}_{c})$:
it always points at the goal. The camera origin travels on a **straight line** in
space, and the rotation follows the shortest arc. Chaumette and Hutchinson (2006)
describe this variant as the PBVS scheme in which translation and rotation are
decoupled.

The implementation is `cartesian_pose_twist` in `crates/vg-control/src/pbvs.rs`:

```rust
let cam_se3_cam_goal = assumed_world_se3_cam_now.inverse() * desired_world_se3_cam;
let p_err = cam_se3_cam_goal.translation.vector;
let r_err = cam_se3_cam_goal.rotation.scaled_axis();
```

with gains $\lambda_p = \lambda_r = 2.5\ \text{s}^{-1}$ in the pose-reach experiments.
The twist is then converted to a flange twist and to joint velocities as in chapters 2
and 3.

### Where the goal comes from

PBVS needs ${}^{w}\mathbf{T}_{c^{*}}$, hence the part pose ${}^{w}\hat{\mathbf{T}}_{o}$,
from each image. `estimate_world_se3_object` in `pbvs.rs` obtains it as follows.

1. Back-project each observed pixel to a ray (chapter 4) and intersect it with the
   **assumed table plane**, using the camera pose stored in the envelope,
   `assumed_world_se3_camera_at_capture`. This gives 3D points in the world.
2. Fit the planar rigid transform (two translations and yaw) that best maps the model
   points onto these points, in the least-squares sense.

At tier B the perception code delivers the part pose by fitting the whole outline; the
principle is the same.

Two simplifications should be noted. The estimate has three degrees of freedom, not
six: the part is assumed to lie flat on the known table, which is much better
conditioned than a general pose-from-points computation and is the reason PBVS is so
insensitive to pixel noise below. And the fit is rigid: the part is assumed to have its
nominal size. If the reconstructed points come out 1 % too large, the fit cannot
express that; it places a nominal-size part at the best position **on the assumed
plane**.

Between images the law keeps the latest goal and continues to act on the current joint
angles, at 100 Hz. Because the goal is a pose in the world and the part does not move,
an old image is as good as a new one, provided it was back-projected from the camera
pose at its capture time. PBVS on a static part is therefore not sensitive to delay.

## Image-based visual servoing (IBVS)

### Features and the interaction matrix

IBVS never reconstructs a pose. Its error is the difference between where the feature
points are in the image and where they should be:

$$
\mathbf{s} = (x_1, y_1, \dots, x_N, y_N)^{\top},
\qquad
\mathbf{e} = \mathbf{s} - \mathbf{s}^{*},
$$

in normalised coordinates, so that the camera intrinsics are already accounted for.

To control $\mathbf{s}$ we need to know how it changes when the camera moves. Take one
point with camera coordinates $\mathbf{p} = (X, Y, Z)$. Writing out (5.1) by components,

$$
\begin{aligned}
\dot X &= -v_x - \omega_y Z + \omega_z Y,\\
\dot Y &= -v_y - \omega_z X + \omega_x Z,\\
\dot Z &= -v_z - \omega_x Y + \omega_y X .
\end{aligned}
$$

Differentiate $x = X/Z$ with the quotient rule, $\dot x = \dot X/Z - x\,\dot Z/Z$, and
substitute $X = xZ$, $Y = yZ$:

$$
\dot x = -\frac{v_x}{Z} + \frac{x\,v_z}{Z} + xy\,\omega_x - (1+x^{2})\,\omega_y + y\,\omega_z ,
$$

and in the same way

$$
\dot y = -\frac{v_y}{Z} + \frac{y\,v_z}{Z} + (1+y^{2})\,\omega_x - xy\,\omega_y - x\,\omega_z .
$$

In matrix form $(\dot x, \dot y)^{\top} = \mathbf{L}(x, y, Z)\,(\mathbf{v}_c, \boldsymbol{\omega}_c)^{\top}$
with the *interaction matrix* of a point

$$
\mathbf{L} =
\begin{bmatrix}
-\dfrac{1}{Z} & 0 & \dfrac{x}{Z} & xy & -(1+x^{2}) & y\\[2mm]
0 & -\dfrac{1}{Z} & \dfrac{y}{Z} & 1+y^{2} & -xy & -x
\end{bmatrix}.
$$

This is `point_interaction_matrix(x, y, z_m)` in `crates/vg-control/src/ibvs.rs`, entry
for entry. For $N$ points the matrices are stacked into a $2N \times 6$ matrix.

![Six small panels, one per component of the camera twist, each showing as arrows how a grid of image points moves under that component.](figures/interaction.svg)

*Figure 5.1 — The six columns of the interaction matrix drawn as image motion fields,
computed from the formula above at $Z = 0.30$ m. Each panel is named after a camera
motion; the arrows show how image points move in response. Arrow lengths are normalised
within each panel. Translating along $x$ and tilting about $y$ produce nearly the same
field over a small field of view (top left and bottom middle), and translating along
$y$ and tilting about $x$ produce nearly opposite fields.*

Three properties of $\mathbf{L}$ explain most of what follows.

- **The translational columns contain the depth $Z$; the rotational ones do not.** The
  image cannot be servoed without some knowledge of depth.
- **Translation and tilt are nearly indistinguishable** for a small target near the
  image centre. For $x, y \to 0$ the column of $v_x$ is $(-1/Z, 0)$ and that of
  $\omega_y$ is $(-1, 0)$: a tilt of $\delta$ rad and a sideways translation of
  $Z\delta$ move the image the same way. They differ only through the terms $x^{2}$,
  $xy$, which are small (at most 0.09 for the wrist camera). Small image errors are
  therefore amplified into large opposite tilt and translation.
- **A rotation about the optical axis** moves points on circles, while a motion along
  the axis moves them radially.

### The control law

We want $\dot{\mathbf{e}} = -\lambda\mathbf{e}$ and have
$\dot{\mathbf{e}} = \mathbf{L}\,\boldsymbol{\nu}_c$ with
$\boldsymbol{\nu}_c = (\mathbf{v}_c, \boldsymbol{\omega}_c)$. With more equations than
unknowns ($2N > 6$) the least-squares solution is
$\boldsymbol{\nu}_c = -\lambda\,\mathbf{L}^{+}\mathbf{e}$ with the pseudo-inverse
$\mathbf{L}^{+} = (\mathbf{L}^{\top}\mathbf{L})^{-1}\mathbf{L}^{\top}$. The
implementation adds a damping term $\mu$, for the same reason as in chapter 3:

$$
\boldsymbol{\nu}_c = -\lambda\left(\hat{\mathbf{L}}^{\top}\hat{\mathbf{L}} + \mu^{2}\mathbf{I}\right)^{-1}\hat{\mathbf{L}}^{\top}\,(\mathbf{s} - \mathbf{s}^{*}).
$$

The hat on $\hat{\mathbf{L}}$ says that the matrix is an approximation. Which
approximation is a design choice with visible consequences. This project uses:

- the **current** feature positions $(x_i, y_i)$, measured in each image;
- a **constant depth** for all points, the goal stand-off $Z^{*} = 0.30$ m. Only if a stereo
  pair measures the part does each point have its own measured depth. Every IBVS result in
  this chapter has one camera and the constant depth.

The pose-reach experiments use $\lambda = 2.5\ \text{s}^{-1}$ and $\mu = 0.005$.
Using a constant depth is a standard simplification (Chaumette and Hutchinson 2006
discuss the alternatives: current depth, depth at the goal, or the mean of the two
interaction matrices). A wrong depth scales the translational response by $Z^{*}/Z$:
the loop is somewhat too fast or too slow far from the goal and exact at it.

### What IBVS does not depend on

Look at what enters the error: measured pixels, the intrinsics (to normalise them), and
$\mathbf{s}^{*}$, computed from the task and the part model. **The hand-eye transform
and the table plane do not appear.** They are used only afterwards, to convert the
camera twist into a flange twist. An error there changes the direction of the motion a
little during the transient; it cannot change where the error is zero. If the feature
points are at their goal positions in the image, and intrinsics and part model are
right, then the *true* camera is at the *true* goal.

### What goes wrong: the camera retreat

IBVS moves each feature point towards its goal position along a nearly straight line
*in the image*. It has no notion of the path of the camera in space.

Suppose the camera is at the right place but rotated about its optical axis by nearly
180°. Each feature must reach the diametrically opposite point of the image. The
straight line between a point and its opposite passes through the image centre: the
law asks for the pattern of points to **shrink**. Among the six camera motions, the one
that shrinks the image is moving backwards along the optical axis. So the camera
retreats, away from the part, although no translation was needed at all. At exactly
180° the law commands a pure backward translation and no rotation whatever. This
behaviour was analysed by Chaumette (1998) and is what Corke and Hutchinson (2001)
designed their partitioned scheme against.

In a real cell the retreat ends at a joint limit, at the edge of the workspace or in a
singularity. Chapter 3 showed one such run from the log.

## Hybrid 2.5D visual servoing

The hybrid scheme of Malis, Chaumette and Boudet (1999) takes the rotation from 3D
reconstruction, where a rotation about the optical axis is just a rotation, and keeps
the translation in the image, where calibration errors do not matter.

### The homography of a plane

All feature points lie on one plane, the top face of the part. Let $\mathbf{n}^{*}$ be
its unit normal in the goal camera frame and $d^{*}$ its distance from the goal camera
centre, so that every point satisfies $\mathbf{n}^{*\top}\,{}^{c^{*}}\mathbf{p} = d^{*}$.
The same point in the current camera frame is

$$
{}^{c}\mathbf{p} = {}^{c}\mathbf{R}_{c^{*}}\,{}^{c^{*}}\mathbf{p} + {}^{c}\mathbf{t}_{c^{*}}
= \underbrace{\left({}^{c}\mathbf{R}_{c^{*}} + \frac{{}^{c}\mathbf{t}_{c^{*}}\,\mathbf{n}^{*\top}}{d^{*}}\right)}_{\mathbf{H}}\,{}^{c^{*}}\mathbf{p},
$$

where the second step multiplies the translation by $\mathbf{n}^{*\top}\,{}^{c^{*}}\mathbf{p}/d^{*} = 1$.
Dividing by the depths, with $\mathbf{m} = (x, y, 1)$ and $\mathbf{m}^{*} = (x^{*}, y^{*}, 1)$:

$$
Z\,\mathbf{m} = Z^{*}\,\mathbf{H}\,\mathbf{m}^{*} .
$$

$\mathbf{H}$ is the *homography* induced by the plane. It can be estimated from four or
more point correspondences up to a scale factor, by the direct linear transform
(Hartley and Zisserman 2004): each correspondence gives two linear equations in the
nine entries, and the solution is the singular vector of the smallest singular value.
`estimate_homography` in `crates/vg-control/src/hybrid25d.rs` does this on normalised
coordinates.

### Rotation and depth ratio from the homography

A general homography decomposition has two solutions and needs care. This project
avoids it by using one more piece of knowledge: **the normal $\mathbf{n}^{*}$ is taken
from the task** (the goal pose looks at the plane from a known direction). Then, for
any vector $\mathbf{a}$ perpendicular to $\mathbf{n}^{*}$,

$$
\mathbf{H}\mathbf{a} = {}^{c}\mathbf{R}_{c^{*}}\,\mathbf{a},
$$

because the second term of $\mathbf{H}$ vanishes. A rotation preserves length, which
fixes the unknown scale; two such vectors and their cross product then determine the
rotation, which is projected onto a proper rotation matrix by a singular value
decomposition. Finally the third component of $\mathbf{H}\mathbf{m}^{*}$ for a chosen
reference point (the part origin) is the *depth ratio*

$$
\rho = \frac{Z}{Z^{*}} .
$$

This is `decompose_with_known_normal`. Using the known normal is a simplification
relative to the original method, which estimates it.

### The control law

Rotation is controlled as in PBVS:
$\boldsymbol{\omega}_c = \lambda\,\theta\mathbf{u}$, with $\theta\mathbf{u}$ from
${}^{c}\mathbf{R}_{c^{*}}$.

Translation is controlled through three *extended image coordinates* of the reference
point:

$$
\mathbf{e}_t = \begin{bmatrix} x - x^{*} \\ y - y^{*} \\ \ln\rho \end{bmatrix}.
$$

The first two are an image error; the third is the logarithm of how much farther away
the camera is than it should be. Differentiating as before ($\ln\rho = \ln Z - \ln Z^{*}$,
so its derivative is $\dot Z/Z$):

$$
\dot{\mathbf{e}}_t = \mathbf{L}_v\,\mathbf{v}_c + \mathbf{L}_\omega\,\boldsymbol{\omega}_c,
\qquad
\mathbf{L}_v = \frac{1}{Z}\begin{bmatrix} -1 & 0 & x\\ 0 & -1 & y\\ 0 & 0 & -1 \end{bmatrix},
\qquad
\mathbf{L}_\omega = \begin{bmatrix} xy & -(1+x^{2}) & y\\ 1+y^{2} & -xy & -x\\ -y & x & 0 \end{bmatrix}.
$$

$\mathbf{L}_v$ is triangular and always invertible. Requiring
$\dot{\mathbf{e}}_t = -\lambda\mathbf{e}_t$ and solving for the linear velocity:

$$
\mathbf{v}_c = \mathbf{L}_v^{-1}\left(-\lambda\,\mathbf{e}_t - \mathbf{L}_\omega\,\boldsymbol{\omega}_c\right).
$$

The term $\mathbf{L}_\omega\boldsymbol{\omega}_c$ compensates the image motion that
the rotation is about to cause, so the reference point is not pushed around by the
turning camera. The depth in $\mathbf{L}_v$ is $Z = \rho Z^{*}$, with $Z^{*}$ from the
task. If a stereo pair measures the part, $Z$ is the mean of the measured point depths
instead; $\ln\rho$ still comes from the homography. `Hybrid25dController::step` implements
these formulae.

For a pure rotation about the optical axis the homography reports a pure rotation,
$\mathbf{e}_t = 0$ if the reference point is on the axis, and the camera turns on the
spot. There is no retreat.

## An optional estimator: the target pose filter

`TargetPoseFilter` (`crates/vg-control/src/target_estimator.rs`) sits between
perception and the law when `--estimator` is given. It does two things.

1. It keeps a smoothed estimate of the **planar pose of the part in the assumed table
   frame**, $(x, y, \psi)$: each new measurement is blended in with weight 0.5, and
   the state is reset if a measurement jumps by more than 8 mm or 6°.
2. At every control step it **re-projects the model points** from that pose into the
   *current* assumed camera and hands those synthetic features to the law.

The effect is twofold. The features the law sees are those of a rigid, correctly sized
part, so point-wise noise is gone. And they correspond to the camera's present pose,
not to its pose when the last image was taken: the delay is compensated. The filter has
no motion model; it assumes the part is static.

The price is hidden in the phrase "assumed table frame". The filter is a 3D
reconstruction. An image-based law that is fed re-projected features is no longer
image-based.

## The experiment

All laws are run on the same randomly drawn situations (`crates/vg-eval/src/pose_reach.rs`).
The law, the filter and the stop rules are those of `PoseReachGuide` in the crate `vg-runtime`,
which a program with a real robot calls in the same way.

- **Part pose**: uniform within ±30 mm and ±30° on the table.
- **Start pose**: the goal pose plus an offset drawn uniformly from a box: ±35 mm
  lateral, 0 to +60 mm along the optical axis, ±25° about the optical axis, ±6° tilt.
  Draws in which the part would not be fully visible, or the start pose is unreachable,
  are rejected and redrawn.
- **Success**: at the end of the run (5 s) the true camera is within **1.0 mm and
  0.5°** of the true goal. The evaluator computes this from the truth.
- **Monte Carlo**: trial $k$ uses seed $1000 + k$ for every law, so every row of a
  table faces the same part poses, start poses and noise.

Reported per law: the success count; median (p50) and 95th percentile (p95) of the
final error; *time to converge*, the start of the final uninterrupted stay within
tolerance; and counts of trials in which a model point left the image (*FOV exit*), a
latched stop occurred (*stopped*), or the singularity guard acted.

Each table below except the one for a tilted camera is reproduced by one command, and each
was re-run while writing this chapter with identical results:

```bash
vg-cli pose-reach-mc g1_pose_reach_reference --trials 200
```

### Result 1: independent pixel noise (tier A, N = 200)

Scenario `g1_pose_reach_reference`: exact projections of the six corners with
independent 0.15 px noise on every coordinate; perfect calibration, no delay.

| Law | Success | Position error p50 / p95 (mm) | Converge p50 (s) | Saturated steps |
|---|---:|---:|---:|---:|
| Look-then-move | 200/200 | 0.045 / 0.094 | 1.58 | 3.2 % |
| PBVS | 200/200 | 0.009 / 0.018 | 1.58 | 3.2 % |
| IBVS | 112/200 | 0.900 / 1.842 | 4.76 | 35.0 % |
| IBVS + filter | 200/200 | 0.009 / 0.018 | 1.64 | 3.3 % |
| Hybrid 2.5D | 66/200 | 1.258 / 2.541 | 4.89 | 49.1 % |
| Hybrid 2.5D + filter | 200/200 | 0.009 / 0.018 | 1.56 | 3.2 % |

PBVS reaches 0.009 mm. Unfiltered IBVS hovers around 0.9 mm and fails the 1 mm
tolerance in 88 of 200 trials. It has not diverged: no trial leaves the field of view
or stops. It is **noise-limited**, and the mechanism is the second property of the
interaction matrix above. Noise of 0.15 px is $2.9 \times 10^{-4}$ in normalised
coordinates. The image of six corners constrains the combination "tilt plus
compensating translation" only through second-order terms, so the pseudo-inverse turns
that noise into a tilt of a few milliradians and a translation of $Z$ times as much: at
$Z = 0.30$ m, a tilt of 0.17° corresponds to 0.9 mm. These are the measured medians
(0.176°, 0.900 mm). The law chases this noise at every frame, which is also why it
saturates the acceleration limit on a third of all steps.

PBVS is immune because its estimate has only three degrees of freedom: a part flat on
a known table cannot tilt. The filter gives the image-based laws the same constraint.

Look-then-move is five times less accurate than PBVS (0.045 against 0.009 mm) because
it lives with the noise of one image, taken from the start pose.

### Result 2: clean synthetic images (tier B, N = 50)

Scenario `g1_pose_reach_nominal`: the part pose is measured from rendered images
(chapter 4). **Every law succeeds in 50/50 trials.** Final errors (median) are
0.019–0.027 mm for the pose-based laws and 0.333 mm for unfiltered IBVS and hybrid.
(Images from the lit cell model of chapter 4.)

The image-based laws are not noise-limited here, in contrast to result 1. The reason is
the features, not the laws. At tier B the "feature points" are not six independently
detected corners; they are the model corners mapped through one transform fitted to
the whole outline. Their errors are perfectly correlated, the pattern is always a
consistent shape, and no tilt-like noise exists. What remains is a bias that is the
same in every trial: 0.33 mm for the similarity features that the unfiltered
image-based laws servo, which grew from 0.14 mm when the renderer gained side walls and
a shadow (its exact source has not been isolated). This is an important caveat when
comparing the two tiers: tier A is pessimistic about feature noise (independent,
unfiltered), tier B is optimistic (a single clean outline).

### Result 3: a wrong hand-eye transform (tier B, N = 50)

Scenario `g1_pose_reach_calib_mismatch`: the true camera is displaced by
(2.0, −1.5, 3.0) mm and rotated by 1.0° about the optical axis relative to the assumed
hand-eye transform.

| Law | Success | Position error p50 / p95 (mm) |
|---|---:|---:|
| Look-then-move | 0/50 | 3.095 / 3.277 |
| PBVS | 0/50 | 3.000 / 3.001 |
| IBVS | 50/50 | 0.338 / 0.344 |
| IBVS + filter | 0/50 | 3.000 / 3.001 |
| Hybrid 2.5D | 50/50 | 0.338 / 0.344 |
| Hybrid 2.5D + filter | 0/50 | 3.000 / 3.001 |

This is the central result of the chapter.

**PBVS ends 3.000 mm from the goal in every trial** (p95 3.001 mm). Chapter 2 predicted it.
The lateral components of the mounting error (2.0 and −1.5 mm) and the 1° rotation
cancel in closed loop: the reconstruction of the part and the believed camera pose are
shifted together. The component along the optical axis does not cancel. The true
camera is 3 mm closer to the table than believed; the image is 1 % larger than
expected; the rigid fit cannot use that information and places the part on the assumed
plane. The controller brings the *believed* camera to 0.300 m above the table, and the
true camera is at 0.297 m.

**IBVS and the hybrid law succeed in every trial**, with about the same 0.34 mm they
reach without the calibration error. They servo the appearance of the part, including its
apparent size, and the appearance is right only at the true goal.

**With the filter, both fail at 3.000 mm.** The filter re-projects a pose
reconstructed with the assumed calibration, and the law then faithfully servos to the
wrong features. The same component that rescued these laws in result 1 removes their
advantage here.

**A tilted camera is different.** The mounting error above has no tilt. If the camera is
instead tilted by 1° about its own $x$ axis, every law fails on rendered images: IBVS and the
hybrid law end 5.26 mm and 1.0° from the goal, like PBVS (tier B, 0 of 10 trials each). For
IBVS and the hybrid law the cause is the features, not the laws. The fit behind them has a
position, a rotation and a size, and takes the perspective from the *assumed* camera. It
cannot represent the perspective that a tilt adds, so its corners match the goal image only
when the assumed camera looks straight down. PBVS fails with exact corners too.

With corners that are measured directly in the image, IBVS and the hybrid law reject the
tilt. These are the trials of result 1 with the same 1° tilt (tier A, N = 200; success and
median position error):

| Corner noise (px) | PBVS | IBVS | Hybrid 2.5D |
|---:|---:|---:|---:|
| 0.01 | 0/200, 5.272 mm | 200/200, 0.060 mm | 200/200, 0.075 mm |
| 0.05 | 0/200, 5.272 mm | 200/200, 0.295 mm | 196/200, 0.386 mm |
| 0.10 | 0/200, 5.272 mm | 168/200, 0.598 mm | 132/200, 0.781 mm |
| 0.15 | 0/200, 5.272 mm | 112/200, 0.900 mm | 65/200, 1.258 mm |

The price is the noise of result 1: at 0.15 px the two laws do as well as they do without a
tilt, which is not well enough. With the filter both fail like PBVS, at every noise level.

**It also holds only for a goal that is a camera pose.** The camera is scored here. PBVS and
look-then-move get the goal as numbers, the image-based laws as the image that belongs to
it. If that image is taken with the tool in place, the same mounting error is in both and
cancels. A goal given in coordinates of the
part is a different task: the program places the tool through the assumed hand-eye
transform, and the tool misses with every law. In the single runs below it misses by
3.67 mm and 1.0° with IBVS and by 2.55 mm with PBVS. The run prints this error and does not score it.

Look-then-move is slightly worse than PBVS (3.1–3.3 mm): the lateral error of its
single look does not cancel, because the camera afterwards moves and turns away from
the pose at which the look was taken.

Single runs that show the two outcomes:

```bash
vg-cli run g1_pose_reach_calib_mismatch --law pbvs   # final: pos=3.000mm ... success=false
vg-cli run g1_pose_reach_calib_mismatch --law ibvs   # final: pos=0.336mm ... success=true
```

(Tier B, seed 703.)

The tilt is a change of two settings:

```bash
vg-cli export-config g1_pose_reach_reference \
  | jq '.calibration_mismatch.eih_dtilt_deg = [1, 0] | .timing.pixel_noise_std_px = 0.01' > tilt.json
vg-cli run --config tilt.json --law pbvs   # final: pos=5.272mm ... success=false
vg-cli run --config tilt.json --law ibvs   # final: pos=0.081mm ... success=true
```

(Tier A, seed 701.)

### Result 4: large start offsets (tier A, N = 200)

Scenario `g1_pose_reach_wide_start`: the start box is widened to ±60 mm lateral, −40
to +120 mm along the axis, **±170° about the optical axis** and ±12° tilt; runs last
8 s.

| Law | Success | FOV exit | Singularity guard | Stopped | Mean path (mm) |
|---|---:|---:|---:|---:|---:|
| Look-then-move | 200/200 | 10/200 | 0/200 | 0/200 | 78.6 |
| PBVS | 184/200 | 16/200 | 0/200 | 16/200 | 75.8 |
| PBVS + filter | 192/200 | 10/200 | 0/200 | 8/200 | 77.2 |
| IBVS | 101/200 | 37/200 | 43/200 | 36/200 | 364.3 |
| IBVS + filter | 170/200 | 35/200 | 41/200 | 29/200 | 324.6 |
| Hybrid 2.5D | 65/200 | 0/200 | 0/200 | 1/200 | 174.0 |
| Hybrid 2.5D + filter | 200/200 | 1/200 | 0/200 | 0/200 | 88.9 |

Sorting the same 200 trials by the size of the start rotation shows where each law
breaks:

![Line chart of success rate against start orientation offset in 30 degree bins for four laws. Hybrid 2.5D with filter stays at 100 percent. PBVS stays near 100 percent up to 120 degrees and drops to about 70 percent beyond. IBVS with filter is at 100 percent up to 120 degrees and falls to 17 percent in the last bin. Unfiltered IBVS is between 50 and 70 percent and falls to 4 percent.](figures/basin.svg)

*Figure 5.2 — Success rate by start rotation, tier A, scenario
`g1_pose_reach_wide_start`, N = 200, base seed 1000. The same data as a table:*

| Start rotation | Trials | Look-then-move | PBVS | IBVS | IBVS + filter | Hybrid 2.5D | Hybrid + filter |
|---|---:|---:|---:|---:|---:|---:|---:|
| 0–30° | 34 | 34 | 34 | 20 | 34 | 11 | 34 |
| 30–60° | 40 | 40 | 40 | 28 | 40 | 15 | 40 |
| 60–90° | 39 | 39 | 38 | 21 | 39 | 10 | 39 |
| 90–120° | 40 | 40 | 40 | 24 | 40 | 12 | 40 |
| 120–150° | 24 | 24 | 16 | 7 | 13 | 9 | 24 |
| 150–180° | 23 | 23 | 16 | 1 | 4 | 8 | 23 |

(The bin counts were obtained by grouping the per-trial records written by
`pose-reach-mc --out`.)

**IBVS with the filter** is perfect up to 120° and collapses beyond: every one of its
30 failures has a start rotation of at least 130°. This is the camera retreat. Its
mean path is four times that of PBVS, the singularity guard acts in 41 trials, and the
failed trials end hundreds of millimetres away in a latched stop.

A single trial shows the retreat in a case that still succeeds:

```bash
vg-cli run g1_pose_reach_wide_start --seed 1004 --law ibvs --estimator
vg-cli run g1_pose_reach_wide_start --seed 1004 --law hybrid_2_5d --estimator
vg-cli run g1_pose_reach_wide_start --seed 1004 --law pbvs --estimator
```

![Line chart of stand-off error against time for three laws on one trial. The IBVS curve rises from 19 mm to a peak of 135 mm at 0.7 seconds and then decays to zero by about 3 seconds. The hybrid and PBVS curves decay directly from 19 mm to zero and overlap.](figures/retreat.svg)

*Figure 5.3 — Camera retreat. Stand-off error (how far the camera is beyond the goal
distance) for one trial that starts 30.4 mm and 89.7° from the goal. Tier A, scenario
`g1_pose_reach_wide_start`, seed 1004, all three laws with the filter.*

| Law (seed 1004) | Largest stand-off error | Path length | Final error |
|---|---:|---:|---:|
| IBVS + filter | 134.8 mm at 0.72 s | 258.6 mm | 0.018 mm |
| Hybrid 2.5D + filter | 19.2 mm (the start value) | 43.6 mm | 0.018 mm |
| PBVS + filter | 19.1 mm (the start value) | 30.9 mm | 0.018 mm |

With a 90° rotation the camera backs away by 135 mm before coming back. At 167°
(`--seed 1109`) it does not come back: that is the run dissected in chapter 3.

**PBVS** fails in 16 trials, all but one with rotations above 134° combined with
large translations. Its straight-line path in space says nothing about the image: on
the way, the part leaves the field of view, the law holds, and after 0.5 s it stops.
This is the mirror image of the IBVS failure: PBVS controls the path in space and
loses the image; IBVS controls the image and loses the path in space.

**The hybrid law with the filter succeeds in 200/200.** It turns on the spot like
PBVS and keeps the reference point in view like IBVS. Without the filter it is
noise-limited exactly as in result 1.

**Look-then-move** also succeeds in 200/200, since it needs only the first image. This
is a consequence of the perfect calibration in this scenario and should be read
together with result 3.

### Result 5: delay (tier B, N = 50)

Scenario `g1_pose_reach_latency`: about 118 ± 20 ms pass between exposure and arrival
of each measurement. **Every law succeeds in 50/50 trials** with the same final errors
as in result 2.

The transients differ. PBVS and the filtered laws are unaffected in shape (median time
to converge 1.70 s, 0.13 s later than without delay). The unfiltered image-based laws
act on features that are 118 ms old while the camera has already moved on, so they keep
pushing against an error that is partly gone: they converge sooner (IBVS 1.09 s, hybrid
0.93 s) at a higher peak speed (hybrid 125 mm/s against 110 mm/s with the filter). At
this delay the overshoot is harmless.

**How far can the delay go?** A probe on one seed (tier B, `g1_pose_reach_nominal`,
seed 702, a fixed delay set with `--delay-ms`):

| Delay | IBVS result |
|---|---|
| 160 ms | success, 0.329 mm, converged at 1.33 s |
| 240 ms | waits for the first image until 0.24 s, holds again from 0.26 s, latched stop at 0.54 s, 63.8 mm from the goal |
| 320 ms | holds from the start, latched stop at 0.5 s; the camera never moves |

```bash
vg-cli run g1_pose_reach_nominal --law ibvs --delay-ms 240
```

The failure at 240 ms is **not** an unstable loop. An observation is rejected as stale
when it is older than 0.25 s (chapter 1). With a 240 ms delay and a 40 ms camera period,
the age of the newest observation cycles between 240 ms and 270 ms. The law starts, holds
as soon as the age passes 250 ms, and does not resume, because that needs an observation
of at most 230 ms (chapter 8). After half a second of holding, the safety monitor stops
it for good. At 320 ms every observation is stale from the start.

So the limit found here is the staleness threshold of the safety monitor interacting
with the frame period, a configuration matter, and not a property of the control laws.
This probe covers one seed and one scenario.

## Try it: the laws side by side

The demo below runs the same pose-reach simulation as the experiments above, in the
browser, at tier A (exact projections of the six corners plus pixel noise). All selected
laws face the same part pose, start pose and noise; the seed fixes them.

<div class="vg-demo" data-demo="guidance-laws">
<p class="vg-demo-status">Live demo: guidance laws on one situation. It loads when it scrolls into view and needs JavaScript and WebAssembly.</p>
</div>

Things to try, each one a result of this chapter:

- **Stand-off error 3 mm** (result 3). The preset moves the true camera 3 mm along the
  optical axis and lowers the pixel noise to 0.05 px, so that the effect of result 1 does
  not blur the picture. Look-then-move and PBVS stop 3 mm from the goal; IBVS and the
  hybrid law reach it. Then switch the pose filter on: the image-based laws now stop at
  3 mm as well, because they are fed re-projected poses.
- **Pixel noise** (result 1). At the default 0.15 px the unfiltered image-based laws
  hover near 1 mm, on either side of the tolerance, while PBVS settles a hundred times
  closer. Raise $\sigma$ to 1 px and they miss by several millimetres. Switch the pose
  filter on and all three closed-loop laws end at the same error.
- **Wide start** (result 4). The preset selects seed 1004, the trial of figure 5.3.
  IBVS moves the features along short, nearly straight image paths, and its camera path
  is about ten times longer than that of PBVS, whose features travel on arcs. Switch the
  pose filter on to obtain the case of the figure: the stand-off chart shows IBVS backing
  away by about 135 mm before it comes in. *Run N random starts* draws the convergence
  basin of each law: start offset against outcome.
- **Delay** (result 5). At 120 ms look-then-move and PBVS arrive as before, and the
  unfiltered image-based laws keep hovering near the 1 mm tolerance as in result 1 (at
  seed 701 just outside it). At 240 ms the staleness rule of result 5 stops the
  closed-loop laws soon after they start. The pose filter does not change this;
  look-then-move, which uses one image, is unaffected.

The demo is tier A only. The tier B results (rendered images, measured part pose) are
reproduced with `vg-cli` and in the Studio.

## Summary of the comparison

| | Look-then-move | PBVS | IBVS | Hybrid 2.5D |
|---|---|---|---|---|
| Error defined in | 3D, one image | 3D, every image | image | image + 3D rotation |
| Independent pixel noise (tier A) | good | best | noise-limited without filter | noise-limited without filter |
| Hand-eye error along the axis | fails (3.1 mm) | fails (3.0 mm) | unaffected | unaffected |
| The same, with the pose filter | — | fails | fails (3.0 mm) | fails (3.0 mm) |
| Rotation above 130° about the axis | fine | may lose the part from view | camera retreat, stops | fine |
| 118 ms delay | unaffected | unaffected | faster transient, succeeds | faster transient, succeeds |
| Needs | hand-eye, plane, model | hand-eye, plane, model | depth estimate, model | plane normal, goal depth, model |

No law wins every row. The choice depends on which error dominates in the cell: a
calibration error along the optical axis favours the image-based laws without a pose filter,
a tilt only if the corners are measured directly; feature noise favours
the pose-based laws or a filter; large rotations rule out plain IBVS. And the estimator
is not a free improvement: it exchanges noise robustness for calibration robustness.

## Seeing it in the Studio

- **Studio** workspace: choose a `g1_pose_reach_*` scenario. The *Setup* tab, section
  *Control*, has the guidance-law selector and the switches "Target pose filter" and
  "FOV governor". The timeline
  shows **Position error to goal** and **Orientation error to goal** with the tolerance
  as a reference line; the camera view shows the features and their goal positions.
- **Compare** workspace, mode *Guidance laws (pose reach)*: runs the selected laws on
  the same seed and overlays their error curves. This is the quickest way to see the
  retreat (wide start box, IBVS against hybrid).
- **Trials** workspace: runs a Monte Carlo batch on the server and shows the table of
  this chapter together with **Convergence basin** scatter plots, one per law, of
  start offset against outcome.

## Following a moving 3D object (G7)

Everything above brings the camera to a goal that does not move. Task G7 keeps the camera
at a fixed pose relative to a real 3D workpiece that moves on a conveyor and a turntable
and wobbles. Finding the object, measuring its 6-DoF pose with a covariance and
deciding when to refuse are perception, and are the subject of
[chapter 13](ch13-3d-objects.md). Two changes to the PBVS loop are specific to the
control law.

**Predict to now.** An SE(3) constant-velocity Kalman filter fuses each measurement at its
capture time and predicts the object pose $\hat{T}(t)$ and twist $(\hat{v}, \hat{\omega})$
to the control time. Symmetric copies of the dome ($90°$ apart) are unwrapped to the copy
nearest the prediction, so the goal does not jump.

**Feed the object's motion forward.** The goal camera is $\hat{T}\,{}^{o}T_{c^{*}}$. With
PBVS feedback alone the camera trails a goal moving at speed $v$ by $v/\lambda$ (gain
$\lambda$): 20 mm/s and $\lambda = 2$ leave 10 mm. The follower adds the twist the camera
needs to move rigidly with the object,

$$
v_{c} = R_{wc}^{\top}\big(\hat{v} + \hat{\omega}\times(p_{c} - \hat{p}_{o})\big),\qquad
\omega_{c} = R_{wc}^{\top}\,\hat{\omega},
$$

so the feedback only corrects the estimate's error. On the dome on a 15 mm/s conveyor
with a 6°/s turntable and a 4° wobble (tier B, one seed), the follow error at the
workpiece is 0.21 mm / 0.23° RMS with feedforward and 7.6 mm / 3.8° without. Over 30
paired seeds with random placements of the part, feedforward wins all 30 (sign test
$p < 0.0001$): 0.247 mm against 7.59 mm on average
(`vg-cli study g7-feedforward --seeds 30`).

The error is measured **at the workpiece**: where the camera sees the object's centre
against where the goal camera would see it. A camera-position error would multiply any
rotation error by the 0.32 m stand-off and show 1–3 mm for the same run. The scenario
table, the cold start, the covariance and the clutter stages are in chapter 13.

## Limitations

- **One part, flat, static, alone.** One shape (the L-bracket), on a plane, not moving,
  with no clutter, occlusion or lighting stress (for G1). Moving parts are the subject of
  chapter 8 and of the G7 section above and chapter 13.
- **Kinematic robot** (chapter 3). The overshoot and saturation figures would change
  with real servo dynamics.
- **Statistics.** Tier B results are 50 trials from one base seed. A 50/50 result
  bounds the failure rate only loosely (about 7 % at 95 % confidence by the rule of
  three, $3/N$, for zero failures).
- **Only the hand-eye transform is perturbed.** Wrong intrinsics would hurt IBVS as
  well, since it relies on them to normalise pixels and to compute $\mathbf{s}^{*}$;
  no experiment here measures that. A wrong part model (size) would hurt every law.
- **With one camera IBVS uses a constant depth** equal to the goal stand-off. With a stereo
  pair it uses the measured depths, which no result here shows. Other choices of
  $\hat{\mathbf{L}}$, in particular the interaction matrix at the goal or the mean of
  current and goal, change the retreat behaviour and are not implemented.
- **The hybrid law is given the plane normal and, with one camera, the goal depth** by the
  task, and its homography needs at least four points in a plane. On a non-planar part it
  would need a different reconstruction.
- **Success is judged at the end of the run** by final pose alone. A latched stop is
  reported separately; a trial that stops within tolerance counts as a success in the
  Monte Carlo tables.
- **No field-of-view constraint in the laws themselves.** Without help they only react to a
  lost part by holding and stopping. An optional governor (`FovReferenceGovernor`, off by
  default for this task) scales the command back, and pulls the part towards the image
  centre, when the predicted motion would take it out of view. The results above were
  measured without it.
- **No stability proof is offered.** The convergence arguments above are for the ideal
  continuous-time laws with exact measurements. The implemented loop is sampled, delayed
  and rate-limited; its behaviour is established by experiment only.

## References

Chaumette and Hutchinson (2006, 2007) are the reference for all of this chapter;
Hutchinson, Hager and Corke (1996) is the earlier tutorial. The interaction matrix
formalism: Espiau, Chaumette and Rives (1992). The retreat and other failure modes:
Chaumette (1998); Corke and Hutchinson (2001). Hybrid 2.5D servoing: Malis, Chaumette
and Boudet (1999). Homography estimation: Hartley and Zisserman (2004). Recent
directions for constraint satisfaction and calibration-free deployment include
reference-governor predictive visual servoing (2023), neural Jacobian fields (Li et al.
2025) and online composite Jacobian IBVS (Huang, Xu and Fang 2026). Full entries in
[chapter 15](ch15-references.md); the project's own design record is
`docs/dev/adr/0009-pose-reach-and-guidance-law-interface.md`.

## Exercises

1. Derive the second row of the interaction matrix (the expression for $\dot y$) from
   equation (5.1).
2. For a single point at the image centre ($x = y = 0$), write out $\mathbf{L}$. Which
   camera motions leave the point where it is? What does this say about the number of
   points needed to control six degrees of freedom?
3. Four points at $(\pm a, \pm a)$ are rotated by exactly 180° about the optical axis
   relative to their goal positions. Show that
   $\hat{\mathbf{L}}^{\top}(\mathbf{s}-\mathbf{s}^{*})$ has a non-zero component only
   for $v_z$, and determine its sign. Relate the result to figure 5.3.
4. Using the result of exercise 4 in chapter 2, explain in one paragraph why PBVS ends
   exactly 3.000 mm from the goal in result 3, and why the 2.0 mm and −1.5 mm components
   leave no trace.
5. In result 1, how would you expect the unfiltered IBVS error to change if the
   stand-off were 0.15 m instead of 0.30 m, with the same pixel noise? Give the
   argument from the interaction matrix.
6. Run `vg-cli run g1_pose_reach_wide_start --seed 1004 --law ibvs` (without the
   filter) and compare `path` and `converge` with the filtered run. Which of the two
   effects of the filter matters here?
7. Predict the outcome of `vg-cli run g1_pose_reach_nominal --law pbvs --delay-ms 240`
   from the explanation in result 5, then run it.
8. Design question: describe an estimator that would keep the noise rejection of the
   pose filter without inheriting the stand-off error of result 3. Which quantity would
   it have to estimate in addition?
