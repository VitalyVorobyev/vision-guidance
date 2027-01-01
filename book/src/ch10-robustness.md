# Robustness

## The idea

Every chapter so far assumed that the camera sees what it should. In a workshop it
often does not. A cable passes in front of the lens, a highlight sits on the edge, a
frame is lost, the part is bumped. A guidance system is judged less by its accuracy on
good images than by what it does on bad ones.

Three questions organise the subject.

1. **Does the system know that its information is bad?** Every failure must be
   *reported* by the stage that suffers it. A stage that returns a plausible number
   from a damaged image has turned a detectable failure into an undetectable one.
2. **What does it do while the information is bad?** The safe answer for a robot is
   to stop moving, and after a while to stop for good and ask for help.
3. **How does it come back?** Finding the target again is easy. Making sure that what
   was found is the right target is the hard part: a confident wrong answer moves the
   robot to the wrong place.

The rule of the project, laid down in its design record (ADR 0003), is **fail closed**:
without a valid measurement there is no motion, and no component substitutes a guess.

## A taxonomy of failures

| Failure | Typical cause | How it appears to the tracker | Detectable? |
|---|---|---|---|
| No image | dropped or late frame, burst loss | no data, or old data | yes: by sequence number and timestamp |
| Occlusion | cable, hand, fixture, the robot's own tool | no edge where one is expected | yes: low support |
| Out of view | part moved far, or robot off the path | prior projects outside the image | yes: geometric test |
| Glare, saturation | specular reflection of a lamp | the edge is displaced or missing locally | partly: saturated pixels can be counted, a displaced edge cannot |
| Low contrast, blur, texture | lighting, motion, surface finish | weak or noisy edge, extra edges | partly: residual and support |
| Wrong object | a similar edge nearby, a second part | a good edge in the wrong place | **no, not from the image alone** |
| Jump of the part | collision, re-clamping | the edge is elsewhere | yes, if the jump exceeds the search range |
| Calibration error | camera knocked, wrong file | consistent, biased measurements | **no** (chapters 2 and 5) |

The two rows marked "no" are the dangerous ones. Their measurements look healthy. The
only defences are *consistency checks against something independent*: continuity with
the recent past, a second sensor, a model of the part, or limits on how far the answer
may move.

## Statuses: saying what happened

The project encodes the outcome of each stage in two enumerations (chapter 4 lists
them).

`ObservationStatus` describes a measurement: `Valid`, `Delayed` (valid, with a known
delay), `Stale`, `Lost`, `Ambiguous`, `OutOfView`. Only `Valid` and `Delayed` are
*usable* (from `crates/vg-core/src/types/observation.rs`):

```rust
pub const fn is_usable(self) -> bool {
    matches!(self, Self::Valid | Self::Delayed)
}
```

`ControllerStatus` describes a command: `Tracking`, `Converged`, `Hold`, `Stopped`,
`LimitSaturated`, `SingularityGuard`.

Perception functions return a status with an optional payload, never a payload alone.
`track_local_edge` (chapter 6) returns `OutOfView` if fewer than six points of the
prior fall inside the image, and `Lost` if the tracker rejects the curve, too few
stations remain after glare rejection, or the residual is too large. An unusable
outcome has no observation attached, so that nothing downstream can use it by
accident.

## The safety state machine

`SafetyMonitor` in `crates/vg-control/src/safety.rs` does two things. `check` decides whether an
observation may move the robot, and `judge` looks at the command that the robot is given.

Not every step asks `check`: look-then-move ignores the camera after its first look, the
delay filter of the contour law may bridge a short loss, and the follower of 3D parts has its
own times for coasting and stopping (chapter 13). Its logic, shortened (the messages, the checks of the time stamps and the
criteria that a caller may add are left out):

```rust
let unhealthy_reason = if !has_payload || !status.is_usable() {
    Some(format!("observation {status:?}"))
} else if age_s > self.cfg.max_stale_s + STALE_EPS {
    self.in_stale_hold = true;
    Some(/* "observation stale" */)
} else if self.has_seen_healthy && self.in_stale_hold && age_s > clear_thresh_s + STALE_EPS {
    Some(/* "observation stale hysteresis" */)
} else if self.has_seen_healthy
    && let Some(start) = self.timer.hold_since_s()
    && (t_sim - start) < self.cfg.min_hold_s - STALE_EPS
{
    Some(/* "minimum hold dwell" */)
} else {
    None
};

if let Some(reason) = unhealthy_reason {
    return Err(Halt::hold(reason));
}
self.has_seen_healthy = true;
self.in_stale_hold = false;
self.note_view(t_sim, true); // sets `view_used_at_s`
Ok(status)
```

Every controller that uses the camera passes its command through `judge` as the last thing in a
step (the follower of 3D parts has a copy of it with its own limit), and only there does the
clock run:

```rust
let on_view = self.view_used_at_s == Some(t_sim);
let bad_s = self.timer.advance(t_sim, &command, self.refused_for, on_view);
if command.status == ControllerStatus::Hold && bad_s >= self.cfg.max_dropout_s - STALE_EPS {
    // ... the reason names the hold
    self.latch_stop(cause, reason);
}
```

So the clock does not ask why the robot holds. An image can be fresh and valid and still give no
motion: too few points were found, the points do not fix a pose, or the joint velocities cannot
be computed. Such a hold ends in a stop like a lost image does.

The clock knows three kinds of time:

| What the robot does | Effect on the clock |
|---|---|
| It holds, for any reason | runs up |
| It moves, and the newest image shows the target and is used | runs down at the same rate, never below zero |
| It moves on a prediction, because the newest image does not show the target or was rejected, or towards a goal seen earlier (look-then-move) | stands still |

**A robot that holds stops when the clock reaches `max_dropout_s`.** One continuous loss therefore
stops it at most 0.50 s after the hold began, however long everything was well before. A single
good image between two long losses does not help much. After 0.45 s on hold and one image that is
used for 0.04 s, 0.41 s are left, and the next hold ends in a stop after 0.09 s.

Two kinds of loss do not end in a stop by this rule. If the view is current for at least as long as
the robot holds, nothing adds up. Without the estimator of chapter 8 a view that is there half of
the time is enough, and with it less, because the time that it bridges is no hold. And motion on
predictions that never comes to a hold is limited only by the horizon of the prediction. An
example is one good image every 0.20 s, which the estimator bridges.

![State diagram with three boxes. Tracking has an arrow to Hold labelled observation unusable or older than 0.25 seconds, and Hold has an arrow back labelled usable observation again, at most 0.23 seconds old if it was stale, after at least 0.03 seconds. Hold has an arrow to Stopped labelled bad time reaches the dropout limit of 0.50 seconds. Stopped has no outgoing arrow and stays until the caller resets it.](figures/safety.svg)

*Figure 10.1 — The safety state machine with the default thresholds of
`SafetyConfig`.*

- **Tracking.** The latest observation is usable and at most `max_stale_s` (0.25 s)
  old.
- **Hold.** It is not, or no motion follows from it. The command is zero joint velocity. A clock
  runs from the first step on hold. A hold lasts at least `min_hold_s` (0.03 s), and one caused by a stale
  observation ends only when the age is 0.23 s or less (chapter 8). Then the controller
  tracks again and the clock runs down.
- **Stopped.** The clock reached `max_dropout_s` (0.50 s). The stop is *latched*: once
  set, `check` returns `Stopped` at every later call, whatever arrives. The command
  carries the kind of the reason (`StopCause`): lost observations, a calibration fault,
  a target that was not found, a clock fault or a missing path.

The distinction between the two unhealthy states has a purpose. Short losses are
normal (a dropped frame, a brief occlusion), and a system that needed an operator after
each would be useless. Long losses mean that the scene may have changed in ways the
controller cannot assess, and resuming automatically would be a guess.

Three properties of the implementation should be known.

**Staleness is judged from time stamps.** A frame stamped more than 40 ms ahead of the control
clock is refused, also later, when its stamp is no longer in the future. A control clock that
goes back, or gives no finite time, holds the robot and then stops it. The monitor cannot see a camera clock that runs
ahead by less than the frame latency plus 40 ms: such frames only look younger than they are.
The clocks must be synchronised.

**Only the caller can release the latch.** `SafetyMonitor::reset` clears it, and the contour
and seam controllers expose this as `reset_safety`, which also drops what they saw before the
stop. No scenario, command or Studio control
calls it: here a new run starts with a new controller. A deployed system needs a defined
procedure for who may reset a stop and what is checked first, and this project has none.

**A zero command is not a standstill.** `Hold` commands zero velocity. The simulated
joints follow commands through an acceleration limit, so the robot decelerates over a
few steps. Nothing models a brake, a protective stop of a robot controller, or the
behaviour of a real drive on loss of command.

### How the estimator changes the picture

With the estimator of chapter 8 enabled, a contour follower in motion consults the safety
monitor only when the latest observation is usable. When a frame is reported as lost, or the
estimator rejects it as a jump, the follower moves on the prediction for up to `max_predict_s`
(0.25 s) after the last accepted capture. The dropout clock stands still meanwhile. Then the
follower holds, and the clock runs. The stop therefore comes later than without the estimator, by
the time that the prediction bridges.

A robot that holds is not moved by a prediction. Only an image whose edge the estimator accepts
ends the hold. Without one the stop comes at most 0.50 s after the hold began, however far the
estimator may predict. This matters with a slow camera: the last good image grows too old and the
robot holds, and only then a frame without the edge arrives, or one with an edge at another place.

## Recovery in three tiers

After a loss, the tracker must find the edge again. The project arranges this in three
*tiers* of increasing search range and decreasing speed, in
`crates/vg-perception/src/reacquire.rs`.

| Tier | Method | Rate | Search range |
|---|---|---|---|
| 1 | `track_local_edge` on the current prior | every frame | ±22 px across the edge |
| 2 | estimate the image shift from the previous frame, move the prior, track with a wider search | every frame, on failure of tier 1 | ±24 px shift, then ±40 px across the edge |
| 3 | locate the part's outline by shape matching, then **verify** | slow (3–4 Hz) | anywhere in the image |

### Tier 1: the local tracker

Normal tracking is already a small recovery mechanism. It searches ±22 px (about
15 mm on the table at 0.35 m) around the projected prior, so a part that jumps by less
than this is simply found again in the next frame. The 4.5 mm step of the E4 scenario
is absorbed this way.

### Tier 2: wider, with a shift estimate

`track_hierarchical_edge` runs tier 1 first. If that fails and a previous frame is
available, it estimates the displacement of the image content between the two frames
(the upstream `displacement` function, on the central half of the image, searching
±24 px, accepting a match score of at least 0.45). It does not use a match at the limit of
the search or at the edge of the image, or one that the texture does not fix in both
directions, as on a straight edge. The displacement is converted to a
shift on the table and applied to the prior. The tracker then runs with a longer
window (×1.35), a wider search (×1.8) and a slightly lower support requirement
(×0.85).

Tier 2 works mainly under glare: in `e4_specular_glare` the summary counts 47 recoveries
while the robot holds on only 0.5 % of the steps (tier B, seed 505, one run), so nearly all
of them are tier 2 events. No test compares a run with and without tier 2, so no
measurement isolates its benefit.

### Tier 3: global proposal and gate

A global search answers "where in the image is something shaped like the outline?"
without reference to where it was. The implementation builds a shape model from the
initial overhead image (`build_global_contour_model`) and searches with the upstream
`ShapeMatcher`, a matcher of gradient directions in the manner of Steger: the model is
a set of edge points with gradient directions, and the score of a candidate position
and rotation is the mean agreement of model and image gradient directions, 1 for a
perfect match. A match with a score of at least 0.55 becomes a *proposal*: a shift of
the prior outline on the table.

A global search can be wrong with a high score. A second part, a similar feature of a
fixture, or a repetitive structure matches as well as the target. The proposal is
therefore **not used directly**. `verify_global_proposal` applies three tests:

| Test | Threshold | Purpose |
|---|---|---|
| Shape score | ≥ 0.55 | the proposal is a match at all |
| Distance of the proposed outline from the camera's position on the table | ≤ 35 mm | a correct outline must pass near where the wrist camera is looking |
| Local tracker on the wrist camera image, along the proposed outline, searching ±8 px | status `Valid`, support ≥ 0.62, residual ≤ 2.0 px | the high-resolution image must show an edge where the proposal says |

Only a proposal that passes all three replaces the prior. The third test is the
important one. It ties the slow, coarse, global answer to the fast, precise, local
measurement: **an independent check by a different sensor with a different view**.

The check is only independent if the wrist image is current. The runner uses a wrist frame
taken at about the same time as the proposal or later, and not older than `max_stale_s`.
Without such a frame the proposal is dropped. During an occlusion that frame shows the
occluder, so no proposal can pass until the wrist camera sees the part again.

## Showcase

### Hold, then stop

```bash
vg-cli run e4_occlusion_hold_stop
```

The wrist camera image is blanked from 0.8 s to the end of the run. The log shows
`Hold` from 0.82 s (the first step at which the blank frame has arrived) and `Stopped`
from 1.32 s, 0.50 s later. `success=true` means here that the gate `expect_stopped`
was met: the scenario *passes by stopping*. The gate names the reason, here lost
observations, and the stop has to come within one control step of 1.32 s: the blank frame
arrives at 0.82 s, and the dropout limit is 0.50 s. The tool also has to be on its path
until then: over the last 0.3 s before the cover the cross-track RMS may be 1.0 mm and the
yaw RMS 3.5°. After the cover it may move 1.2 mm at most: the way at its speed of 26.3 mm/s
until the robot knows of the loss, and the way that it needs to brake.

The cross-track RMS of 0.214 mm describes the 0.8 s of motion before the occlusion. (Tier B,
seed 403, one run. The tier A counterpart `e0_lost_observation_stop` behaves the same.)

```bash
vg-cli run e5_grazing_ray_guard
```

Here the assumed laser plane is set nearly parallel to the viewing rays. Every sample is
rejected as grazing (chapter 7), no observation is ever valid, and the controller holds from
the first step and stops at 0.50 s. The robot never moves; the zero errors in the printed
summary are the absence of data, not an accuracy. The scenario shows that an ill-conditioned
triangulation is refused, which is the intended behaviour. It does not show a *transition*
from tracking into a grazing condition, which is what would occur in practice. (Tier B, seed
504, one run.)

### Occlusion with a jump, recovered

```bash
vg-cli run e3_multirate_occlusion_recovery
```

The wrist camera is occluded from 0.85 s to 1.35 s. During the occlusion, at 1.05 s,
the part jumps by (14, 16) mm and turns by 12°. That is too far for the local tracker. The
overhead camera runs the global search at 4 Hz with 80 ms delay. The estimator is on and
`max_dropout_s` is raised to 1.2 s for this scenario.

The robot holds on 9.5 % of the steps. At 1.59 s, after the wrist camera sees the part
again, a tier 3 proposal passes the check on the current wrist image and replaces the
prior. From 2.2 s on the error is 0.047 mm and 2.25° RMS, and the run ends 0.032 mm from the
edge. (Tier B, seed 303, one run.)

Over the whole run the RMS is 5.4 mm (the limit is 7.5 mm) and the maximum 15.5 mm. That is
the jump itself, during the time the robot was blind to it. **Recovery limits the duration
of an error. It cannot prevent the error.**

The summary's `recovery_count` counts every return from an unusable to a usable observation
and every accepted tier 2 or tier 3 event, so it is larger than the number of times the
robot was lost.

### A false proposal, rejected

```bash
vg-cli run e3_false_proposal_rejection
```

This is the E4 run with a deliberately wrong proposal injected into the global search
channel three times: the outline shifted by (28, −22) mm and rotated by 25°, with a claimed
score of 0.91. A high score, and wrong. All three are rejected
(`false_recovery_count = 0`), and the robot follows the edge with 0.364 mm RMS. Acceptance
of any injected proposal fails the run. (Tier B, seed 304, one run.)

The limits of this evidence: one kind of false proposal, far from the truth (36 mm,
25°), three instances, one seed. A wrong proposal that lies *near* a real edge, such
as the parallel edge of a neighbouring part 10 mm away, would pass the distance test
and might pass the tracker test. That case is not tested.

### Stress scenarios

```bash
vg-cli bench
```

| Tier of stress | Scenario | Cross-track RMS (mm), mean of 3 | Worst maximum (mm) | Usable observations | Pass |
|---|---|---:|---:|---:|---:|
| Nominal | `e4_eye_in_hand_contour_follow` | 0.476 | 2.751 | 99.6 % | 3/3 |
| Photometric | `e4_harsh_photometric` | 0.472 | 2.838 | 99.6 % | 3/3 |
| Timing | `e4_servo_lag_burst_loss` | 0.616 | 3.148 | 88.9 % | 3/3 |

(Tier B, base seed 500, three seeds per scenario. "Tier of stress" is the benchmark's
own grouping and unrelated to the evidence tiers A and B.)

The photometric scenario lowers the contrast from 150 to 58 grey levels, adds texture,
softens the edge, blurs with the camera's motion and puts two glare spots on the part.
The result barely changes. The timing scenario adds a 35 ms actuator lag, a two-step
command delay, staged latency and burst loss of 14 % of frames (chapter 8); the error
rises by 29 % and no run stops.

Three seeds establish that these runs do not fail. They do not establish a failure
rate. The perturbations are also fixed by the scenario: there is no sweep that finds
the contrast or the loss rate at which tracking *does* fail, which is the number an
integrator would need.

## Moving the camera away from glare

A specular highlight is the mirror image of a lamp, so its position on the part depends on
the direction of view. Following an edge fixes the camera's lateral position, height and
heading, and leaves its two tilt angles free. An obvious idea is to use this freedom: tilt
the camera by a few degrees when the edge is saturated, and the highlight moves away.

The project tried a simple rule of this kind: tilt by 6.5° towards a fixed direction, reverse
if the glare got worse, return when it cleared. It did not help. Over 30 seeds of one glare
scene the fixed perpendicular camera was better in 25, with 0.702 mm RMS against 0.756 mm
(tier B, sign test $p = 0.0003$). The tilting run also moved less smoothly and reported a
less honest uncertainty. The rule is no longer in the code.

What the experiment teaches:

- **A moving highlight is not a missing one.** The rule had no model of the lamp and could
  not predict where the highlight would go. It tried one direction and hoped.
- **A second, fixed view does help.** A calibrated stereo pair on the wrist sees the
  highlight at two different places on the part. On the same scene it reduces the error from
  0.701 mm to 0.031 mm (30 of 30 seeds), and with a new part, pose and glare per seed from
  0.298 mm to 0.064 mm (30 of 30; tier B, `vg-cli study stereo-glare`). The 0.298 mm is the
  mean of 27 runs, because three runs with a single camera have no score.
- **Two eyes can check each other, but not everything.** If one camera of the pair is turned up or
  down, its image shifts across the baseline, and the two edges no longer fit together. The
  follower stops when this *pitch check* fails on three image pairs in a row; it notices 0.1°,
  which moves the tool by more than 1 mm. That takes a curved edge, or a straight
  one along the baseline. On any other straight edge the shift looks like another height of the
  part, or slides along the edge, and nobody can see it. Then the answer is "not checked", which is
  not the same as "in order".
- **The better cross-track error does not make the run good.** On the first of these scenes the
  highlight also moves the height that the pair measures, by 4.3 to 6.4 mm at the worst moment
  of a run, while both cameras agree on where the edge is. The tool follows. All 30 runs with stereo fail the height limit
  of 0.90 mm RMS. With a new part, pose and glare per seed it costs two more runs: 24 of 30
  pass, 26 without the limit.

## In the Studio

- **Studio** workspace: the *Setup* tab, section *Perturbations*, offers "Inject occlusion / dropout window"
  and a step disturbance of the part. Run an E4 scenario with an occlusion of 0.3 s
  and of 0.8 s and compare the controller status along the timeline: `Hold` and
  resume in the first case, latched `Stopped` in the second.
- Recovery events of the E3 scenarios are attached to their steps in the log and shown
  on the timeline.

- **Compare** workspace, preset *E4: Wrist Stereo vs Mono (Glare)*: one and two wrist
  cameras on the glare scene.

## Limitations and failure modes

- **Simulation only, and mostly one or three seeds.** Apart from the glare studies, no result
  here is a failure rate.
- **Detection relies on the tracker's own statistics.** A wrong but well-formed edge
  (a neighbouring part, a shadow line) has high support and low residual and is
  reported `Valid`. Nothing checks identity during normal tracking.
- **No reset procedure.** The code can clear a latched stop, but nothing defines when that is
  allowed.
- **`Hold` commands zero velocity** and models no brake or protective stop. Whether
  holding position is safe depends on the process (a welding torch that stops moving
  keeps heating), which is outside this project.
- **Tier 2 is not evaluated on its own.** No comparison isolates what it contributes.
- **False proposals are tested in one form**, far from the truth.
- **The shape model is built from the simulation's first overhead image.** A changed
  appearance of the part (lighting, partial occlusion in the overhead view) is not
  tested.
- **No method moves the camera to a better view.**
- **A stereo pair cannot see most errors of its own calibration.** If the cameras are turned
  towards each other a little more than believed, or stand closer together, the images still
  fit, and the part only seems to lie at another height: 1° of such a turn gives 27 mm. Only a
  regular check on a target of known size finds this. Under glare even the pitch is not checked.
- **Glare is detected by a threshold on saturated pixels.** A highlight below
  saturation that still shifts the edge is not detected, and the reported covariance
  does not reflect the bias (chapter 9).

## References

Shape-based matching by gradient directions, the principle behind the upstream matcher:
Steger (2002). Performance and robustness of visual servoing under loss of features:
Chaumette and Hutchinson (2007). Gating and track maintenance: Bar-Shalom, Li and
Kirubarajan (2001). Active view planning: Zeng et al. (2020). Full entries in
[chapter 15](ch15-references.md). Project documents:
`docs/dev/adr/0003-visual-control-and-safety-policy.md`,
`docs/dev/adr/0006-perturbation-model-and-benchmark-metrics.md` and
`docs/dev/results/contour.md`.

## Exercises

1. A camera at 20 Hz loses frames in bursts. With `max_stale_s` = 0.25 s, a delay of
   15 ms and no estimator, how many consecutive lost frames cause a `Hold`? How many
   more cause a latched stop?
2. With the estimator enabled (`max_predict_s` = 0.25 s) and `max_dropout_s` = 0.5 s,
   at what time after the last good capture does the controller enter `Hold`, and when
   does it stop? Compare with the log of `e4_occlusion_hold_stop`, which runs without
   the estimator.
3. The local tracker searches ±22 px at 0.35 m stand-off. What is the largest sideways
   jump of the part that tier 1 can absorb? Why can it absorb a larger jump along the
   edge?
4. A second, identical part lies with its edge parallel to the tracked edge, 10 mm
   away. Go through the three tests of `verify_global_proposal` for a proposal that
   places the outline on that part. Which tests pass? What additional information
   could reject the proposal?
5. Suppose the verification of a tier 3 proposal used the last wrist image from before an
   occlusion. Describe a jump of the part for which a wrong proposal would then pass.
6. A rule tilts the camera away from glare and reverses its direction when the saturated
   fraction rises. Describe a scene in which this rule oscillates, and one in which neither
   direction helps.
7. For a process of your choice (gluing, welding, inspection), state what the robot
   should do in `Hold` and in `Stopped`, and which of these the present
   implementation could and could not express.
