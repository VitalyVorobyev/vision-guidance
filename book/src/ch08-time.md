# Time

## The idea

A camera reports the past. Between the moment light reaches the sensor and the moment
a number reaches the controller, the image is exposed, read out, transferred and
processed. During that time the robot keeps moving, and so may the part. A controller
that treats the measurement as a description of the present makes an error equal to
everything that happened in between.

Three separate questions arise, and the chapter takes them in turn.

1. **When was it true?** Every measurement must carry the time of its exposure and the
   pose the camera had then. Without this, a moving camera attributes what it saw to
   the wrong place.
2. **What to do between measurements?** The camera delivers 20–25 images per second;
   the controller runs at 100 Hz. Four out of five control steps have no new image.
3. **What is true now?** If the part moves, an old measurement must be *predicted
   forward* to the present, which needs an estimate of the part's velocity.

Behind all three stands a limit: a measurement that is too old is worth nothing, and
the controller must recognise that and stop.

## Why delay matters in a feedback loop

Take the simplest loop of chapter 7, $\dot e = -k\,e$, and let the controller see the
error only after a delay $\tau$:

$$
\dot e(t) = -k\,e(t - \tau). \tag{8.1}
$$

The controller now pushes against an error that has already partly gone. If $k\tau$ is
small, nothing much changes. As it grows, the correction arrives late and overshoots.
Trying $e(t) = e^{\lambda t}$ in (8.1) gives the characteristic equation
$\lambda = -k\,e^{-\lambda\tau}$, from which two classical thresholds follow:

$$
k\tau \le \frac{1}{e} \approx 0.37:\ \text{decay without oscillation}, \qquad
k\tau < \frac{\pi}{2} \approx 1.57:\ \text{stable}. \tag{8.2}
$$

The second is found by setting $\lambda = i\omega$: the real part requires
$\cos\omega\tau = 0$ and the imaginary part $\omega = k\sin\omega\tau$, so the loop
first sustains an oscillation at $\omega\tau = \pi/2$, $k = \omega$. For
$k = 4\ \text{s}^{-1}$ the loop stops being monotone at $\tau = 92$ ms and becomes
unstable at $\tau = 393$ ms. The usable gain is inversely proportional to the delay.
This is the fundamental cost of latency: **a slow measurement forces a slow loop.**

Equation (8.1) describes a loop whose *error* is delayed. Whether a visual loop has
that form depends on how the measurement is used, and this is where a careful design
gains most.

- If the controller uses the **image error** as measured (unfiltered image-based
  servoing, chapter 5), the loop is (8.1). In the delay experiment of chapter 5 the
  unfiltered image-based laws converge sooner and with a higher peak speed, which is
  the onset of the overshoot described here.
- If the measurement is first converted into a **fact about the world** ("the edge
  passes through this point of the table in this direction") and the error is then
  recomputed from the robot's *current* pose, the delay drops out of the loop for a
  static scene. The fact is as true now as it was at exposure. The robot's own motion
  since then is known from its joint encoders, which are read without noticeable
  delay. The contour follower of chapter 7 and the position-based law of chapter 5
  work this way.

The second form has two conditions: the measurement must be placed in the world
correctly, and the world must not have changed. They are the next two topics.

## The latency model

The simulator represents delay in stages (`PipelineLatencyModel` in
`crates/vg-sim/src/disturbance.rs`), so that a scenario can state where its latency
comes from:

| Stage | Field | Meaning |
|---|---|---|
| Exposure | `exposure_s` | the sensor integrates light; the image is attributed to the middle of this interval, so half of it counts as delay |
| Readout and transfer | `readout_transfer_s` | sensor readout and transport to the computer |
| Processing | `inference_mean_s` ± `inference_jitter_s` | the perception computation; the jitter is drawn uniformly per frame |
| Transport | `transport_s` | delivery of the result to the controller |

$$
\tau = \tfrac{1}{2}\,t_{\text{exposure}} + t_{\text{readout}} + t_{\text{processing}} + t_{\text{transport}} .
$$

Without a staged model a scenario gives one number, `delay_s`, with an optional uniform
jitter `jitter_s`. The option `--delay-ms` of `vg-cli run` sets that number
and replaces a staged model; so does a delay sweep.

`ObservationQueue::push_capture` (`crates/vg-sim/src/observer.rs`) draws the delay,
stamps the observation and queues it. `poll_ready` hands the controller the newest
observation whose arrival time has passed. Two details of this model should be known
when reading results:

- **Perception is computed at capture and delivered later.** The simulator runs the
  image processing immediately and holds the result back for the duration of the
  delay. The tracker's own state (where it will look in the next frame) therefore
  advances without delay. Only the controller sees old data.
- **Arrival is quantised to the control step.** With a 10 ms step, a delay of 15 ms
  becomes an age of 20 ms at first use.

### Burst loss

Frames are also lost. Independent random loss is the mild case: with a loss
probability of 10 %, two consecutive losses occur only 1 % of the time. Real loss tends
to come in **bursts** (a busy bus, a processing overrun that drops several frames).
`BurstDropModel` is a two-state Markov chain evaluated once per frame (shortened):

```rust
if self.in_burst_drop {
    if rng.bernoulli(burst.recover_prob) { self.in_burst_drop = false; }
} else if rng.bernoulli(burst.enter_drop_prob) {
    self.in_burst_drop = true;
}
```

A frame is dropped when the chain is in the burst state after this update. With
$p_e$ the probability of entering and $p_r$ of recovering, the long-run fraction of
lost frames and the mean length of a burst are

$$
\pi_{\text{lost}} = \frac{p_e}{p_e + p_r}, \qquad \bar{L} = \frac{1}{p_r}.
$$

The scenario `e4_servo_lag_burst_loss` uses $p_e = 0.08$, $p_r = 0.5$: 13.8 % of frames
lost, in bursts of two on average. Its run reports usable observations on 86.0 % of
steps (tier B, seed 405, one run), in agreement.

A lost frame still produces an envelope, with status `Lost` and no payload, so that the
controller is told about the loss instead of silently reusing the previous frame. In the
simulator, a dropout therefore means that the detector found nothing. A frame that is lost
on its way is another case: nothing arrives, and nobody tells the controller. It goes on
with the newest observation until that is older than `max_stale_s` (0.25 s), then it holds,
and after `max_dropout_s` (0.5 s) it stops. No scenario simulates this. A test of
`vg-runtime` does.

## Exposure-time pose association

Every observation travels in an envelope (`ObservationEnvelope` in
`crates/vg-core/src/types/observation.rs`; most field comments are left out):

```rust
pub struct ObservationEnvelope<T> {
    pub seq: u64,
    pub camera_id: CameraId,
    pub capture_time_s: f64,
    pub arrival_time_s: f64,
    pub frame_id: String,
    /// Assumed camera pose in world at `capture_time_s` (never true ground truth!).
    pub assumed_world_se3_camera_at_capture: Isometry3<f64>,
    pub quality: f64,
    pub status: ObservationStatus,
    pub timings: ObservationTimings,
    pub payload: Option<T>,
}
```

The field that matters here is the camera pose **at capture**. A pixel is a direction
in the camera frame. To turn it into a point of the world, the direction must be
transformed with the pose the camera had when the pixel was exposed (chapter 4):

$$
{}^{w}\mathbf{p} = {}^{w}\mathbf{T}_{c}(t_{\text{capture}})\;{}^{c}\mathbf{p}. \tag{8.3}
$$

**What goes wrong without it.** Suppose the result arrives $\tau$ later and is
transformed with the pose of that moment, ${}^{w}\mathbf{T}_{c}(t_{\text{capture}}+\tau)$.
The camera has meanwhile moved by its velocity times $\tau$ and turned by its angular
velocity times $\tau$. Every reconstructed point is displaced by exactly that motion:

$$
\delta\mathbf{p} \approx \tau\,\bigl(\mathbf{v}_c + \boldsymbol{\omega}_c \times \mathbf{r}\bigr), \tag{8.4}
$$

where $\mathbf{r}$ is the vector from the camera to the point. At a travel speed of
40 mm/s and $\tau = 60$ ms the first term is 2.4 mm. The second is often larger: a
camera turning at 20°/s while looking at a point 0.35 m away displaces it by
$0.35 \times 0.349 \times 0.06 = 7.3$ mm. The error is proportional to the camera's
own velocity. It therefore vanishes when the robot stands still and reappears when it
moves, which makes it look like a control problem and hard to find by inspecting
single images. In a closed loop it acts as an extra delay inside the loop: the faster
the correction, the larger the misplacement, so the loop behaves like (8.1) again.

**What the code does.** The runners pass the assumed camera pose of the capture step
to the perception function, and the result is expressed in world coordinates at once:
`track_local_edge` takes `assumed_world_se3_cam_at_capture`, `measure_part_pose` the
camera pose of its image, and the position-based law reconstructs the part with
`env.assumed_world_se3_camera_at_capture`. No code path uses the current pose for an
old pixel. Accordingly no experiment in the repository measures the error (8.4); the
numbers above are a calculation, not a result.

In the simulation the pose at capture is available for free, because capture and joint
reading happen in the same step. On real equipment it has to be obtained: the camera
trigger and the robot's joint data must be timestamped on a common clock, and the pose
interpolated to the middle of the exposure. A clock offset of 10 ms is equivalent to
$\tau = 10$ ms in (8.4).

## Multirate operation

The scenarios run the controller every 10 ms and the camera every 40 ms (25 Hz) or
50 ms (20 Hz). Between two images the controller has the same observation several
times.

The *age* of the observation in use is $t_{\text{now}} - t_{\text{capture}}$. It starts
at the delay when the observation arrives and grows by one control period per step
until the next one arrives: a sawtooth between $\tau$ and $\tau + T_{\text{cam}}$. In
`e4_eye_in_hand_contour_follow` (20 Hz, 15 ms delay) the logged ages are 20, 30, 40,
50, 60 ms, repeating; the mean is the 39.9 ms that the run prints as `mean_lat`.

What the controller does in the steps without a new image determines the quality of
the motion.

- **Hold the command** until the next image. The robot then moves in steps at the
  camera rate; the loop is effectively sampled at 20–25 Hz.
- **Hold the measurement, recompute the error.** The observation is a statement about
  the world; at every control step the error is recomputed from it and from the
  current joint angles. The robot's own motion between frames is accounted for at
  100 Hz. This is what the contour follower does (chapter 7), and what the target pose
  filter does for the pose-reach task (below).

The second approach turns the camera into a slow *corrector* of a fast loop closed on
the joint encoders. It is as good as the world is static between frames.

## Staleness and hold

The safety monitor (`crates/vg-control/src/safety.rs`; chapter 10) applies one rule to
age (shortened):

```rust
} else if age_s > self.cfg.max_stale_s + STALE_EPS {
    self.in_stale_hold = true;
    Some(/* "observation stale" */)
```

An observation older than `max_stale_s` (0.25 s by default) is not used; the command is
zero velocity (`Hold`). If this lasts `max_dropout_s` (0.5 s), the controller stops for
good. The time on hold adds up, and motion on a
current image takes it away again (chapter 10).

Leaving a hold is harder than entering it. After a stale observation the law resumes only
when the age has fallen to `max_stale_s − stale_clear_margin_s` (0.23 s) or less, and any
hold lasts at least `min_hold_s` (0.03 s). Without this *hysteresis* the law would switch
on and off with every camera frame when the delay is close to the limit.

The threshold interacts with the sawtooth. The largest age is the delay plus one camera
period, less one control step. With a camera period of 40 ms, a control step of 10 ms and
the default limits, the rule gives:

| Delay $\tau$ | Behaviour |
|---|---|
| up to 220 ms | every step tracks |
| 230 ms | the age reaches 260 ms and the law holds; a new frame is just young enough to release it, so tracking and holding alternate in blocks of 30 ms and 50 ms; each block of holding leaves 20 ms, and a latched stop comes at 1.34 s |
| 240 and 250 ms | the law holds at the first stale step; no later frame is young enough to release it; latched stop when the time on hold, with the wait for the first frame, reaches `max_dropout_s` |
| above 250 ms | the law never tracks; latched stop |

![Sawtooth chart of observation age against time. From 0.24 seconds the age steps through 240, 250, 260 and 270 milliseconds in each camera period. The first two steps track. Every step after that holds, although the age returns to 240 milliseconds with each new frame, because the hold ends only at 230 milliseconds. At 0.54 seconds the controller stops.](figures/age240.svg)

*Figure 8.1 — The staleness rule at a delay of 240 ms, camera period 40 ms, control step
10 ms. Calculated from the rule, not taken from a run. The robot has already held for 0.24 s
when the first frame arrives; two steps of motion take 0.02 s away, so 0.28 s are left at 0.26 s.*

A run shows the same. `g1_pose_reach_nominal` with 240 ms of delay (tier B, seed 702, one
run) holds from 0.26 s, stops at 0.54 s and ends 63.8 mm from the goal. This is the delay
limit chapter 5 reports. The loop is not unstable in the sense of (8.2). The failure is
the staleness limit meeting the frame period.

The conclusion: `max_stale_s` must exceed the delay by at least one camera period, or the
hold rule ends the motion long before the delay does.

## The edge-state estimator

When the part moves, a measurement converted to world coordinates is no longer true at
the time of use. The contour follower can then be given an estimator
(`EdgeStateEstimator` in `crates/vg-control/src/estimator.rs`, enabled by
`use_delay_filter`). It is a small linear Kalman filter (Kalman 1960). It estimates how
fast the edge is moving, predicts the latest measurement forward to the present, and
supplies the velocity as a feedforward term.

### What can be estimated

The camera sees a short piece of edge. If the edge slides along itself, the image does
not change: motion **along** a straight edge is unobservable from the edge alone. What
can be seen is motion **across** the edge and **rotation** of the edge. The state is
therefore just two velocities,

$$
\mathbf{x} = \bigl(v_n,\ \omega\bigr),
$$

the velocity of the edge along its normal (m/s) and the rate at which the *part* rotates
(rad/s). The position and direction of the edge are not states. They are taken from the
last accepted measurement, the *anchor*: an edge point, a direction and a capture time.

### Process model

The velocities are assumed to stay as they are, apart from an unknown acceleration. Over
an interval $\Delta t$ between two captures,

$$
\mathbf{x}^{-} = \mathbf{x}, \qquad
\mathbf{P}^{-} = \mathbf{P} + \mathbf{Q}, \qquad
\mathbf{Q} = \Delta t^{2} \begin{bmatrix} \sigma_a^{2} & 0\\ 0 & \sigma_\alpha^{2} \end{bmatrix}.
$$

$\mathbf{P}$ is the covariance of the state estimate. An acceleration of standard
deviation $\sigma_a$ acting over $\Delta t$ changes the velocity by $\sigma_a\Delta t$.
The defaults are $\sigma_a = 180\ \text{mm/s}^{2}$ for the normal motion and
$\sigma_\alpha = 90°/\text{s}^{2}$ for the rotation (`EdgeFilterConfig`).

### Preparing the measurement

Two consecutive observations give two edge points $\mathbf{p}_{k-1}$, $\mathbf{p}_k$
with tangents $\mathbf{t}_{k-1}$, $\mathbf{t}_k$. They are *different points of the
curve*, because the camera has travelled in between. The difference
$\Delta\mathbf{p} = \mathbf{p}_k - \mathbf{p}_{k-1}$ therefore contains the travel
along the curve, which says nothing about the motion of the part, and must be
separated from it.

The separation uses the **midpoint tangent**
$\mathbf{t}_m \propto \mathbf{t}_{k-1} + \mathbf{t}_k$ and its normal $\mathbf{n}_m$:

$$
\Delta s = \Delta\mathbf{p}\cdot\mathbf{t}_m, \qquad \Delta n = \Delta\mathbf{p}\cdot\mathbf{n}_m .
$$

The reason for the midpoint is geometric. On a circular arc the chord between two
points is parallel to the tangent at the middle of the arc. For a static curve of
constant curvature, $\Delta\mathbf{p}$ is such a chord and $\Delta n$ is exactly zero.
With the tangent of either end point, the bending of the curve (its sagitta) would be
mistaken for motion of the part.

The rotation is treated likewise. The tangent direction changes between the two
observations for two reasons: the part has rotated, and the camera has moved to a place
where the curve points elsewhere. The second contribution is $\bar\kappa\,\Delta s$
(equation (7.4)), with $\bar\kappa$ the mean of the two measured curvatures, and is
subtracted:

$$
\Delta\psi_{\text{rigid}} = (\psi_k - \psi_{k-1}) - \bar\kappa\,\Delta s .
$$

### Measurement update

The measurement is the pair of displacements, $\mathbf{z} = (\Delta n,\
\Delta\psi_{\text{rigid}})$. Each is a velocity multiplied by the elapsed time:

$$
\mathbf{H} = \Delta t\,\mathbf{I},
\qquad
\mathbf{y} = \mathbf{z} - \Delta t\,\mathbf{x}^{-},
\qquad
\mathbf{S} = \Delta t^{2}\,\mathbf{P}^{-} + \mathbf{R}.
$$

$\mathbf{y}$ is the *innovation*, the part of the measurement the prediction did not
expect, and $\mathbf{S}$ its covariance. The Kalman gain and the update are

$$
\mathbf{K} = \mathbf{P}^{-}\mathbf{H}^{\top}\mathbf{S}^{-1}, \qquad
\mathbf{x} = \mathbf{x}^{-} + \mathbf{K}\mathbf{y}, \qquad
\mathbf{P} = (\mathbf{I}-\mathbf{K}\mathbf{H})\mathbf{P}^{-}(\mathbf{I}-\mathbf{K}\mathbf{H})^{\top} + \mathbf{K}\mathbf{R}\mathbf{K}^{\top}.
$$

The measurement noise $\mathbf{R}$ is diagonal and comes from the *measurement* part of
the covariance that perception reports (chapter 9). A constant calibration error shifts
both points alike and cancels in the difference, so it is left out. A displacement is the
difference of two measurements, so its variance is twice that of one if their errors are
independent:

$$
R_{n} = 2\,\sigma_{\text{lat}}^{2}, \qquad
R_{\psi} = 2\,\sigma_{\text{yaw}}^{2} + \bigl(\tfrac14\bar\kappa\,\Delta s\bigr)^{2},
$$

with $\sigma_{\text{lat}}$ at least 0.15 mm and $\sigma_{\text{yaw}}$ at least 0.5°. The
second term of $R_\psi$ allows for an error in the measured curvature.

The filter also treats the errors of successive displacements as independent, and they are
not. Each measurement is in two of them, as the end of one and the start of the next, so its
error enters with opposite signs. For equal, independent noise in every image the correlation
is $-\tfrac12$. In the velocity these errors partly cancel, which the filter does not know:
$\mathbf{P}$ overstates what the image noise contributes to the velocity error. In the
prediction below, the newest error is in the anchor and in the velocity with the same sign.
The two add up, and the reported variance leaves this correlation out.

**Gating.** Before the update, the squared *Mahalanobis distance* of the innovation is
computed:

$$
d^{2} = \mathbf{y}^{\top}\mathbf{S}^{-1}\mathbf{y}. \tag{8.5}
$$

It measures the innovation in units of its own expected spread. If $d^{2}$ exceeds
`chi2_gate` (36, about six standard deviations), the measurement contradicts the
motion model. The filter then rejects it: the velocities and the anchor stay, and
$\mathbf{P}$ is enlarged. The larger $\mathbf{P}$ widens the gate for the next frame. A
single outlier is therefore ignored, and a jump that persists is accepted after a few
frames.

Three limits protect the controller. $v_n$ is clamped to ±80 mm/s and $\omega$ to
±0.35 rad/s, and the curve-turn correction $\bar\kappa\Delta s$ to ±0.35 rad.

### Prediction to "now"

At every control step the estimator extrapolates from the capture time $t_k$ of the anchor
to the present, $\Delta = t_{\text{now}} - t_k$ (shortened):

```rust
let n_shift_m = self.x[0] * dt_pred;
let yaw_pred = wrap_angle_rad(self.anchor_yaw_rad + self.x[1] * dt_pred);
// edge point moved along the last measured normal by n_shift_m,
// tangent and normal from yaw_pred
```

The controller receives this predicted edge in place of the measured one and proceeds
as in chapter 7. In addition it receives the estimated velocity
$v_n\,\mathbf{n}$ and rotation rate $\omega$, which are added to the command as
feedforward (the terms `obj_ff_vel_world` and `obj_omega_z` of the excerpt in chapter
7). The feedforward is what removes the lag of equation (7.7).

Both estimates are limited, to `max_part_speed_m_s` (default 0.08 m/s) and
`max_part_turn_rate_rad_s` (default 0.35 rad/s), so that one wrong measurement cannot drive the
arm away. Behind a faster part the arm falls back, and the reason of the command then says that the
part is above the limit.

Prediction is allowed for at most `max_predict_s` beyond the last capture. The default is
0.25 s, and the controller never uses less than `max_stale_s`. Within that horizon the
estimator also bridges lost frames: the output is flagged `is_predicted`, and the
controller keeps moving on the prediction, but a robot that already holds waits for an image
whose edge the estimator accepts (chapter 10). Beyond it the estimator returns nothing and the
staleness rule above takes over, so with the estimator on a lost edge stops the robot
later, by up to the prediction horizon. The reported lateral variance is enlarged with the
prediction time, by
$\bigl(\tfrac12\sigma_a\Delta^{2} + \sigma_{v}\Delta\bigr)^{2}$.

In the image-based runs, the runner also shifts the stored prior outline towards the
measured edge when the two differ by 0.25–12 mm, so that the tracker of chapter 6
keeps searching in the right place while the part drifts.

## The target pose filter of the pose-reach task

The pose-reach task (chapter 5) has its own, simpler device:
`TargetPoseFilter` in `crates/vg-control/src/target_estimator.rs`. It assumes a
**static** part.

- Each new usable observation is converted to a planar part pose $(x, y, \psi)$ in the
  assumed table frame, using the camera pose at capture.
- The state is a first-order low-pass of these poses with weight $\alpha = 0.5$ on the
  new value. A measurement that differs from the state by more than 8 mm or 6° replaces
  the state outright.
- At every control step the model points of the part are projected from this pose into
  the camera at its **current** pose, and the law is given these synthetic features.

It thereby does the three things of this chapter for a static target: it associates
each measurement with its exposure pose, it supplies features at the control rate, and
it removes the delay from the loop by expressing the measurement in the world. It has
no velocity state and no prediction. A moving part is followed only as fast as the
low-pass allows. The price, shown in chapter 5, is that it converts an image-based law
into a pose-based one, with the sensitivity to calibration that this implies.

## Showcase

### A moving part, with and without the estimator

The scenario `e3_dynamic_constant_velocity` moves the kidney-shaped part at
(8, −5) mm/s and rotates it at 1.5°/s while the camera follows its outline, with a
40 ms measurement delay.

```bash
vg-cli run e3_dynamic_constant_velocity
```

```text
scenario=e3_dynamic_constant_velocity fidelity=SyntheticImage seed=301 steps=450 sim=4.49s wall=1209.24ms success=true
  cross_track: rms=0.1209mm p95=0.3600mm max=0.5494mm | yaw: rms=0.8576deg max=1.2834deg | standoff_rms=0.0016mm standoff_final=-0.0006mm
```

The option `--estimator on|off` switches the filter. Without it the run gives 0.876 mm RMS
and 0.73° of yaw error. (Tier B, seed 301, one run each.)

| Scenario | Motion of the part | Delay | Without the filter | With the filter |
|---|---|---|---:|---:|
| `e3_dynamic_constant_velocity` (seed 301) | 9.4 mm/s and 1.5°/s, constant | 40 ms | 0.876 mm / 0.73° | 0.121 mm / 0.86° |
| `e3_dynamic_sinusoidal` (seed 302) | 6.5 mm at 0.35 Hz, up to 14 mm/s | 35 ± 8 ms | 1.446 mm / 2.96° | 0.359 mm / 2.81° |

(Tier B, RMS cross-track and yaw error, one run per cell.)

Without the estimator the error is the lag of equation (7.7). With a lateral gain of
5 s⁻¹ the lag is at most $9.4/5 = 1.9$ mm, when the motion is exactly across the edge. It
changes sign on the way, because the camera travels around the outline and the angle
between the edge normal and the direction of motion changes. With the estimator the lag
lasts only while the velocity estimate builds up from zero. The filter reduces the
position error, not the yaw error.

**Does it hold for other parts?** `vg-cli study dynamic-estimator` repeats the comparison
with a new part, pose and motion for every seed (tier B, N = 30):

- Sinusoidal motion: the filter wins 30 of 30. The mean error is 0.392 mm with it (30 runs)
  and 1.349 mm without (29 runs).
- Constant velocity: many runs lose the part. 11 of 30 stop early with the filter and 22 of
  30 without. A run that stops, or covers less than 15 % of the outline, has no error to
  score and loses against a run that has one. That leaves 13 scored runs with the filter and
  5 without, and 13 pairs with a winner. The filter wins all 13. The mean errors, 0.268 mm
  and 1.446 mm, are over these 13 and 5 runs, so they are not a paired comparison. Most of
  the parts that are lost are plates and brackets, so corners are the likely cause. The target
  set before the study, 24 wins, was missed.

The filter is not a cure for losing the edge of a moving part.

### How error grows with delay

```bash
vg-cli sweep e4_eye_in_hand_contour_follow --delays-ms 0,40,80,120,160,200,240,280
vg-cli sweep e0_line_follow_disturbance   --delays-ms 0,40,80,120,160,200,280
```

| Delay (ms) | Curved outline, tier B: cross-track RMS (mm) | yaw RMS (°) | Straight edge, tier A: cross-track RMS (mm) | yaw RMS (°) |
|---:|---:|---:|---:|---:|
| 0 | 0.428 | 2.35 | 1.252 | 0.70 |
| 40 | 0.539 | 3.44 | 1.428 | 0.77 |
| 80 | 0.630 | 4.05 | 1.583 | 0.84 |
| 120 | 0.717 | 4.64 | 1.720 | 0.91 |
| 160 | 0.792 | 5.19 | 1.845 | 0.97 |
| 200 | 0.881 | 5.84 | 1.960 | 1.03 |
| 240 | 2.917 | 0.29 | not measured | not measured |
| 280 | 2.914 | 0.37 | 2.754 | 1.31 |

(Tier B, seed 401, and tier A, seed 103; one run per row; no estimator in either. Both
scenarios contain a step disturbance of the part.)

Up to 200 ms the error grows smoothly, by about a factor of two on the curved outline.
Neither loop oscillates. That is the benefit of recomputing the error from the current
pose: the delay is not inside the loop. The remaining growth has two sources.

- **The disturbance is seen later.** After the part jumps, the error persists for the
  delay before any correction starts. This is the whole effect on the straight edge.
- **On a curve, the local description is stale.** The observation says "the edge
  passes through this point in this direction". On a straight edge that statement is
  valid anywhere along the edge. On a curve it is valid near the point where it was
  measured, and the camera has since moved on by $v_t\tau$. The direction is then wrong
  by $\kappa v_t \tau$ and the position by the sagitta
  $\tfrac12\kappa (v_t\tau)^{2}$. On the kidney outline (outer arc of 61 mm radius,
  travelled at about 25 mm/s by equation (7.6)) a delay of 225 ms means 6 mm of
  travel and about 5° of heading error, which is the size of the measured increase.
  An estimator that predicts the edge forward along a model of the curve would remove
  it; the present one predicts motion of the part, not travel along the curve.

From 240 ms on the staleness rule of figure 8.1 ends the run: the controller holds and
then stops. The small yaw values in the last two rows of the curved case belong to a robot
that stopped early and are not an improvement.

The sweep overrides the delay of a scenario whose gate was tuned at its own delay
(15 ms for E4). The E4 rows from 80 ms on print `success=false` because the yaw RMS
exceeds that gate of 3.5°; the nominal run passes it at 3.04°, and the 40 ms run by
0.06°.

### In the Studio

- **Studio** workspace, any closed-loop scenario: the timeline dock has an
  **Observation age** chart that shows the sawtooth. In the *Setup* tab, section
  *Perturbations*, contour runs have "Transport delay (ms)" and an occlusion/dropout window.
- **Sweep** workspace: runs the delay sweep above on the server and plots error against
  delay.
- **Compare** workspace, preset *E3: Delayed vs Delay Filter*: overlays runs with and
  without the filter.

## Is it fast enough?

Delay in the simulator is a model parameter; the time the code itself needs is a
measurement. Every step of a run logs the host wall time of each pipeline stage (render,
understand, detect, track, control), and the Studio's **Run live** streams a run while the
server computes it, paced to simulated time, and compares the pipeline's cost of each camera
frame, perception plus control, with the frame period. Render is the simulated camera and a
deployed pipeline does not pay it, so it is shown apart.

Measured at tier B on the 12-core Apple M4 Pro development Mac, release build, one live run
of each showcase (640 x 480 frames, camera 30 Hz, so a 33.3 ms frame period):

| Preset | perception + control p50 / p95 (ms) | over-budget frames | worst step | final real-time factor |
|---|---:|---:|---|---:|
| `g7_dome_conveyor_wobble` | 3.2 / 3.7 | 1 of 334 | 77 ms, cold-start detection | 0.997 |
| `g7_snowflake_turntable_tilt` | 2.4 / 2.8 | 1 of 334 | 87 ms, cold-start detection | 0.996 |
| `g7_dome_fast_motion` | 3.3 / 3.7 | 1 of 134 | 77 ms, cold-start detection | 0.991 |
| `g7_clutter_proposals` | 2.8 / 3.1 | 1 of 167 | 72 ms, scene understanding | 0.993 |

Once the part is locked, tracking and control use about a tenth of the frame period. The
one frame over budget in each run is the first: cold-start detection or scene understanding
runs once and takes two to four frame periods, during which the real-time factor falls to
about 0.06 before the loop catches up. A real system hides such a stall by holding the last
command (the staleness logic above) or by running the detector off the control thread.

Read these numbers for what they are. They are the cost of the same code on one laptop-class
machine, while it also renders the camera image and encodes PNGs for the browser; they are
not the latency of a camera, a transport or a target board, and not hardware-in-the-loop.
The per-stage tables are in `docs/dev/results/tooling.md`.

## Limitations and failure modes

- **Simulation, mostly single seeds.** Apart from the study of the filter, every result of
  this chapter is one run at tier A or B.
- **Time is perfect by default.** Capture time and joint state are read in the same step
  and the delay is known exactly. `timing.clock_offset_s` and `timing.clock_drift_ppm` put
  the camera clock ahead of the robot clock in every runner, so that an image is paired
  with the wrong robot pose, but no preset uses them and there is no multi-seed study.
- **Perception is instantaneous inside the simulator** and only its delivery is
  delayed. A slow tracker whose own search window lags behind a fast-moving edge is not
  modelled.
- **The estimator sees only normal motion and rotation.** A part sliding along a
  straight edge is invisible to it, as it is to the camera.
- **Constant-velocity model.** An accelerating part is tracked with a lag governed by
  the process noise: 0.36 mm for the sinusoidal motion against 0.12 mm at constant speed.
- **The direction is not filtered.** The predicted direction starts from the last measured
  one, with its noise.
- **The gate opens by itself.** Each rejected frame enlarges the covariance, so a wrong edge
  that stays wrong is accepted after a few frames.
- **No prediction along the curve.** On curved contours, delay degrades tracking
  through the stale local description of the edge.
- **A band of alternation remains.** At a delay of 230 ms, just inside the release limit,
  tracking and hold still alternate, in blocks instead of single steps, until the time on hold
  has added up to a stop.
- **The target pose filter assumes a static part** and inherits every calibration
  error (chapter 5).

## References

The Kalman filter: Kalman (1960). Process-noise models for constant-velocity tracking,
innovation gating and filter consistency: Bar-Shalom, Li and Kirubarajan (2001).
Tracking a moving target in visual servoing and the feedforward of its estimated
velocity: Chaumette and Hutchinson (2007). Recent work handling perception and AI
inference latency inside real-time robotic loops includes reference-governor
predictive visual servoing (2023) and latency-aware online trajectory generation for
robotic laser welding (Moscatelli et al. 2026). Full entries in
[chapter 15](ch15-references.md).

## Exercises

1. Substitute $e(t) = e^{\lambda t}$ into (8.1) and derive the stability limit
   $k\tau < \pi/2$. For $k = 2.5\ \text{s}^{-1}$ (the gain of the pose-reach laws),
   which delays give monotone decay, and which give instability?
2. A camera travels at 60 mm/s along a straight edge and at the same time turns at
   15°/s about the vertical, 0.30 m above the table. A measurement arrives 80 ms after
   exposure and is transformed with the current pose. Estimate the misplacement of a
   point under the camera with (8.4). Which part of it matters for the cross-track
   error?
3. For $p_e = 0.05$ and $p_r = 0.25$, compute the fraction of lost frames and the mean
   burst length. With a 40 ms camera period, how often does a burst exceed the 0.25 s
   staleness limit?
4. A camera runs at 25 Hz with a delay of 118 ms. Between which values does the
   observation age vary? What is the largest delay at which no control step holds,
   with `max_stale_s` = 0.25 s? Why does the law not resume at 240 ms, although every new
   frame is younger than `max_stale_s`?
5. Two points on a circle of radius $R$ are separated by an arc of length $\ell$. Show
   that the chord is perpendicular to the normal at the midpoint of the arc, and
   compute the component of the chord along the normal at one *end* point. Evaluate it
   for $R = 70$ mm and $\ell = 2$ mm.
6. Write the gain of the filter for the normal velocity alone, with variance $\sigma_v^{2}$
   before the update and measurement variance $R_n$. Show that it tends to $1/\Delta t$ for
   small $R_n$, and say what the filter then computes.
7. Run the delay sweep on `e0_line_follow_disturbance`. The maximum error is 5.217 mm
   in every row up to 200 ms. Explain why the maximum does not depend on the delay
   while the RMS does.
