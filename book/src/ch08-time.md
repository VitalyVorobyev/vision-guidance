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
jitter `jitter_s`. The option `--delay-ms` of `vg-cli run` sets that number.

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
`BurstDropModel` is a two-state Markov chain evaluated once per frame:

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
controller is told about the loss instead of silently reusing the previous frame.

## Exposure-time pose association

Every observation travels in an envelope (`ObservationEnvelope` in
`crates/vg-core/src/types.rs`):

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
$\tau = 10$ ms in (8.4). (The estimator of this chapter keeps a buffer of recent camera
poses, `pose_history`, intended for such a lookup. At present nothing reads it.)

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
age:

```rust
} else if age_s > self.cfg.max_stale_s {
    Some(format!("observation stale ({:.1} ms > {:.1} ms)", age_s * 1000.0, self.cfg.max_stale_s * 1000.0))
```

An observation older than `max_stale_s` (0.25 s by default) is not used; the command is
zero velocity (`Hold`). If this lasts `max_dropout_s` (0.5 s), the controller stops for
good.

The threshold interacts with the sawtooth. The age ranges over
$[\tau, \tau + T_{\text{cam}}]$, so:

| Condition | Behaviour |
|---|---|
| $\tau + T_{\text{cam}} \le$ `max_stale_s` | every step tracks |
| $\tau <$ `max_stale_s` $< \tau + T_{\text{cam}}$ | each camera period starts with tracking steps and ends with hold steps |
| $\tau \ge$ `max_stale_s` | every step holds; latched stop after `max_dropout_s` |

With a 40 ms camera period and the default limit, the middle regime covers delays from
210 ms to 250 ms.

![Sawtooth chart of observation age against time over 0.4 seconds. The age steps through 240, 250, 260 and 270 milliseconds in each camera period. Steps at 240 milliseconds track, steps at 260 and 270 milliseconds hold, and steps at exactly 250 milliseconds do one or the other. A dashed line marks the 250 millisecond limit.](figures/age240.svg)

*Figure 8.1 — Observation age at a delay of 240 ms. Tier B, scenario
`g1_pose_reach_nominal`, seed 702, `--law ibvs --delay-ms 240`, steps at 1.0–1.4 s.
Blue steps command motion, orange steps command zero velocity.*

```bash
vg-cli run g1_pose_reach_nominal --law ibvs --delay-ms 240 --out log.json
```

This is the run that chapter 5 reported as a failure at 240 ms. The log shows why. The
age cycles through 240, 250, 260, 270 ms. Steps at 240 ms track and steps at 260 and
270 ms hold. Steps at exactly 250 ms fall on either side, because the comparison
`age > 0.25` is made on floating-point times that differ in the last bits. Of the 500
steps of the run, 233 track and 267 hold. The law is switched on and off about every
20 ms; with the acceleration limit of the joints, the robot neither follows the
tracking command nor stops, and creeps towards the goal (peak speed 34 mm/s) without
arriving: it ends 47.7 mm away. The loop is not unstable in the sense of (8.2). The
failure is the staleness limit meeting the frame period. One seed, one scenario.

Two conclusions follow. `max_stale_s` must exceed the delay by more than one camera
period, or the hold rule itself degrades the motion long before the delay does. And a
`Hold` that alternates with tracking at the control rate is a poor behaviour in its
own right; the present monitor has no hysteresis.

## The edge-state estimator

When the part moves, a measurement converted to world coordinates is no longer true at
the time of use. The contour follower can then be given an estimator
(`EdgeStateEstimator` in `crates/vg-control/src/estimator.rs`, enabled by
`use_delay_filter`, formerly `use_ekf_delay_comp`). It estimates how fast the edge is moving, predicts the latest
measurement forward to the present, and supplies the velocity as a feedforward term.

Historically it was nicknamed "Darboux EKF", though its filter equations are those of a *linear* Kalman filter (Kalman 1960); in Milestone M1 (`H9, H10, H23, H24`) it was simplified into a clean 2-state workpiece-velocity filter `[v_n, omega]` with `(pi/180)^2` yaw variance conversion, zero overwritten states, outlier covariance inflation instead of zeroing velocities, and a prediction horizon tied to `max_stale_s = 0.25 s`.

### What can be estimated

The camera sees a short piece of edge. If the edge slides along itself, the image does
not change: motion **along** a straight edge is unobservable from the edge alone. What
can be seen is motion **across** the edge and **rotation** of the edge. The state is
therefore

$$
\mathbf{x} = \bigl(\delta_n,\ v_n,\ \psi,\ \omega\bigr),
$$

with $\delta_n$ the displacement of the edge along its normal since the last
measurement (m), $v_n$ the velocity of the edge along its normal (m/s), $\psi$ the
direction of the tangent (rad) and $\omega$ the rate at which the *part* rotates
(rad/s). The state is anchored at the last measured edge point: after every
measurement $\delta_n$ is reset to zero and the anchor moves to the new point.

### Process model

Both pairs follow a constant-velocity model. Over an interval $\Delta t$ between two
captures,

$$
\mathbf{x}^{-} = \mathbf{F}\,\mathbf{x}, \qquad
\mathbf{F} = \begin{bmatrix} 1 & \Delta t & 0 & 0\\ 0 & 1 & 0 & 0\\ 0 & 0 & 1 & \Delta t\\ 0 & 0 & 0 & 1 \end{bmatrix},
\qquad
\mathbf{P}^{-} = \mathbf{F}\mathbf{P}\mathbf{F}^{\top} + \mathbf{Q}.
$$

$\mathbf{P}$ is the covariance of the state estimate. The process noise $\mathbf{Q}$
expresses how much the velocity may change: an unknown acceleration of standard
deviation $\sigma_a$ acting over $\Delta t$ changes the velocity by $\sigma_a\Delta t$
and the position by $\tfrac12\sigma_a\Delta t^{2}$, which gives for each pair the block

$$
\mathbf{Q}_{\text{pair}} = \sigma_a^{2}\begin{bmatrix} \Delta t^{4}/4 & \Delta t^{3}/2\\ \Delta t^{3}/2 & \Delta t^{2} \end{bmatrix}.
$$

The defaults are $\sigma_a = 180\ \text{mm/s}^{2}$ for the normal motion and
$90°/\text{s}^{2}$ for the rotation (`EkfConfig`).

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

The measurement is $\mathbf{z} = (\Delta n,\ \psi_{k-1} + \Delta\psi_{\text{rigid}})$
and observes the first and third state:

$$
\mathbf{H} = \begin{bmatrix} 1 & 0 & 0 & 0\\ 0 & 0 & 1 & 0 \end{bmatrix},
\qquad
\mathbf{y} = \mathbf{z} - \mathbf{H}\mathbf{x}^{-},
\qquad
\mathbf{S} = \mathbf{H}\mathbf{P}^{-}\mathbf{H}^{\top} + \mathbf{R}.
$$

$\mathbf{y}$ is the *innovation*, the part of the measurement the prediction did not
expect, and $\mathbf{S}$ its covariance. The Kalman gain and the update are

$$
\mathbf{K} = \mathbf{P}^{-}\mathbf{H}^{\top}\mathbf{S}^{-1}, \qquad
\mathbf{x} = \mathbf{x}^{-} + \mathbf{K}\mathbf{y}, \qquad
\mathbf{P} = (\mathbf{I}-\mathbf{K}\mathbf{H})\mathbf{P}^{-}(\mathbf{I}-\mathbf{K}\mathbf{H})^{\top} + \mathbf{K}\mathbf{R}\mathbf{K}^{\top}.
$$

Since $\delta_n$ was reset to zero, its prediction is $v_n\Delta t$: the filter
compares the observed normal displacement with the one its velocity estimate predicts,
and corrects the velocity through the off-diagonal terms of $\mathbf{P}^{-}$. The
velocities are never measured directly.

The measurement noise $\mathbf{R}$ is diagonal and is taken from the covariance that
perception reports (chapter 9): the lateral entry is the square of the measurement
standard deviation, with a floor of 0.15 mm.

**Gating.** Before the update, the squared *Mahalanobis distance* of the innovation is
computed:

$$
d^{2} = \mathbf{y}^{\top}\mathbf{S}^{-1}\mathbf{y}. \tag{8.5}
$$

It measures the innovation in units of its own expected spread. If $d^{2}$ exceeds
`chi2_gate` (36, about six standard deviations), the measurement contradicts the
motion model: the part has jumped. The filter then does not blend. It discards its
velocities and restarts from the new measurement.

Details of the implementation that differ from a textbook filter, all visible in
`update_with_measurement`:

- After the update, $\psi$ is **replaced by the measured direction**. The direction is
  not filtered; only its rate is.
- $v_n$ is clamped to ±80 mm/s and $\omega$ to ±0.35 rad/s.
- The curve-turn correction $\bar\kappa\Delta s$ is clamped to ±0.35 rad.
- The yaw entry of $\mathbf{R}$ is computed as
  `cov.var_yaw_deg2.max(0.25).to_radians().powi(2)`: a variance in square degrees is
  multiplied by $\pi/180$ once and then squared. The correct conversion of a variance
  multiplies by $(\pi/180)^{2}$ without squaring; the two agree only for a variance of
  1 deg². With the yaw variance that perception reports on the kidney outline (about
  106 deg², chapter 9) the filter uses 3.4 rad² where 0.032 rad² is meant, and so
  gives the direction measurement about a hundred times less weight than its stated
  uncertainty implies. The rotation rate is estimated correspondingly slowly.

### Prediction to "now"

At every control step the estimator extrapolates from the last capture time
$t_k$ to the present, $\Delta = t_{\text{now}} - t_k$:

```rust
let n_shift_m = self.x[0] + self.x[1] * dt_pred;
let yaw_pred = wrap_angle_rad(self.x[2] + self.x[3] * dt_pred);
// edge point moved along the last measured normal by n_shift_m,
// tangent and normal from yaw_pred
```

The controller receives this predicted edge in place of the measured one and proceeds
as in chapter 7. In addition it receives the estimated velocity
$v_n\,\mathbf{n}$ and rotation rate $\omega$, which are added to the command as
feedforward (the terms `obj_ff_vel_world` and `obj_omega_z` of the excerpt in chapter
7). The feedforward is what removes the lag of equation (7.7).

Prediction is allowed for at most `max_predict_s` (0.16 s) beyond the last capture.
Within that horizon the estimator also bridges lost frames: the output is flagged
`is_predicted`, and the controller keeps moving on the prediction. Beyond it the
estimator returns nothing, and the staleness rule above takes over. The reported
lateral variance is enlarged with the prediction time, by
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
  cross_track: rms=0.1209mm p95=0.3600mm max=0.5494mm | yaw: rms=0.8576deg max=1.2834deg | standoff_rms=0.0016mm
```

`vg-cli run <scenario> --estimator on|off` switches the delay filter directly (`H26`), and `vg-cli study dynamic-estimator` compares both over many seeds, each with its own part and motion (results in chapter 14):

```bash
vg-cli run e3_dynamic_constant_velocity --estimator off
```

```text
E3 const vel: EKF ct_rms=0.121mm yaw=0.86deg | No-EKF ct_rms=0.876mm yaw=0.73deg
```

![Line chart of cross-track error against time. Without the estimator the error rises to 1.5 mm within 0.6 s, decreases slowly through zero at 3.3 s and reaches minus 1.4 mm at 4.5 s. With the estimator it peaks at 0.7 mm at 0.15 s and stays within a few hundredths of a millimetre from 0.7 s on.](figures/ekf.svg)

*Figure 8.2 — Following a moving part. Tier B, scenario
`e3_dynamic_constant_velocity`, seed 301, one run each; the second run has
`use_delay_filter = false` (`--estimator off`). Earlier figure plots the pre-M1 curve; M1 re-measured 0.121 mm against 0.876 mm RMS (`7.24×`, and 10/10 wins on this one scene).*

Without the estimator the error is the lag of equation (7.7). The part moves at
9.4 mm/s; with a lateral gain of 5 s⁻¹ the lag is at most $9.4/5 = 1.9$ mm, when the
motion is exactly across the edge, and the measured peak is 1.5 mm. It then changes
slowly and reverses sign, because the camera travels around the outline and the angle
between the edge normal and the direction of motion changes.

With the estimator the error peaks at 0.7 mm during the first 0.3 s, while the
velocity estimate builds up from zero, and then stays within a few hundredths of a
millimetre. Over the run: 0.140 mm against 0.876 mm RMS, a factor of 6.3. (Tier B,
seed 301, one run each.)

A second scenario, `e3_dynamic_sinusoidal`, moves the part sinusoidally (6.5 mm
amplitude at 0.35 Hz, so up to 14 mm/s) with a jittering delay of 35 ± 8 ms. With the
estimator the run gives 0.353 mm RMS (tier B, seed 302, one run). No baseline without
the estimator is recorded for it.

### How error grows with delay

```bash
vg-cli sweep e4_eye_in_hand_contour_follow --delays-ms 0,40,80,120,160,200,240,280
vg-cli sweep e0_line_follow_disturbance   --delays-ms 0,40,80,120,160,200,240,280
```

| Delay (ms) | Curved outline, tier B: cross-track RMS (mm) | yaw RMS (°) | Straight edge, tier A: cross-track RMS (mm) | yaw RMS (°) |
|---:|---:|---:|---:|---:|
| 0 | 0.428 | 2.35 | 1.252 | 0.70 |
| 40 | 0.539 | 3.44 | 1.428 | 0.77 |
| 80 | 0.630 | 4.05 | 1.583 | 0.84 |
| 120 | 0.717 | 4.64 | 1.720 | 0.91 |
| 160 | 0.792 | 5.19 | 1.845 | 0.97 |
| 200 | 0.881 | 5.84 | 1.960 | 1.03 |
| 240 | 1.258 | 15.68 | 1.791 | 1.36 |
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

At 240 ms both runs are in the alternating regime of figure 8.1, and at 280 ms every
observation is stale: the controller holds and then stops. The small yaw value in the
last row of the curved case belongs to a robot that stopped early and is not an
improvement.

The sweep overrides the delay of a scenario whose gate was tuned at its own delay
(15 ms for E4). The E4 rows from 80 ms on print `success=false` because the yaw RMS
exceeds that gate of 3.5°; the nominal run passes it at 3.04°, and the 40 ms run by
0.06°. (The gate was 3.0° until the lit cell model of chapter 4 was introduced; ten seeds
showed that it sat on the typical E4 value of about 3.0°, and it was raised to 3.5°.)

### In the Studio

- **Studio** workspace, any closed-loop scenario: the timeline dock has an
  **Observation age** chart that shows the sawtooth, and the *Perturb* tab has
  "Transport delay (ms)" and an occlusion/dropout window.
- **Sweep** workspace: runs the delay sweep above on the server and plots error against
  delay.
- **Compare** workspace, preset *E3: Delayed vs Delay Filter*: overlays the two runs of
  figure 8.2.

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

- **Simulation, single seeds.** Every result of this chapter is one run at tier A or
  B.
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
  the process noise. The sinusoidal scenario has no baseline, so the benefit there is
  not quantified.
- **The direction is not filtered**, and the yaw measurement noise has the unit error
  described above. The rotation-rate feedforward is therefore weak.
- **A jump resets the filter.** After a rejected innovation the velocities are zero
  and take several frames to rebuild (the first 0.3 s of figure 8.2 show the size of
  that transient).
- **Prediction is limited to 0.16 s**, shorter than the staleness limit of 0.25 s.
- **No prediction along the curve.** On curved contours, delay degrades tracking
  through the stale local description of the edge.
- **`Hold` has no hysteresis**: near the staleness limit the law alternates between
  tracking and hold at the control rate (figure 8.1).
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
   with `max_stale_s` = 0.25 s?
5. Two points on a circle of radius $R$ are separated by an arc of length $\ell$. Show
   that the chord is perpendicular to the normal at the midpoint of the arc, and
   compute the component of the chord along the normal at one *end* point. Evaluate it
   for $R = 70$ mm and $\ell = 2$ mm.
6. Write out $\mathbf{H}\mathbf{P}^{-}\mathbf{H}^{\top}$ and the first column of
   $\mathbf{K}$ for the normal-motion pair alone, starting from
   $\mathbf{P} = \operatorname{diag}(0, \sigma_v^{2})$. Through which element does a
   measured displacement correct the velocity?
7. Run the delay sweep on `e0_line_follow_disturbance`. The maximum error is 5.217 mm
   in every row up to 200 ms. Explain why the maximum does not depend on the delay
   while the RMS does.
