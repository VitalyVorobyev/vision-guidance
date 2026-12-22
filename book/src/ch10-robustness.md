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
*usable*:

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

`SafetyMonitor` in `crates/vg-control/src/safety.rs` is consulted by every controller
at every step. Its whole logic:

```rust
let unhealthy_reason = if !has_payload || !status.is_usable() {
    Some(format!("observation {status:?}"))
} else if age_s > self.cfg.max_stale_s {
    Some(format!("observation stale ({:.1} ms > {:.1} ms)", /* ... */))
} else {
    None
};

if let Some(reason) = unhealthy_reason {
    let start = *self.lost_since_s.get_or_insert(t_sim);
    let lost_dur = t_sim - start;
    if lost_dur >= self.cfg.max_dropout_s {
        // ...
        self.latched_stop_reason = Some(stop_msg.clone());
        return Err((ControllerStatus::Stopped, stop_msg));
    }
    return Err((ControllerStatus::Hold, reason));
}
self.lost_since_s = None;
Ok(status)
```

![State diagram with three boxes. Tracking has an arrow to Hold labelled observation unusable or older than 0.25 seconds, and Hold has an arrow back labelled usable observation. Hold has an arrow to Stopped labelled 0.50 seconds without a usable observation. Stopped has no outgoing arrow.](figures/safety.svg)

*Figure 10.1 — The safety state machine with the default thresholds of
`SafetyConfig`.*

- **Tracking.** The latest observation is usable and at most `max_stale_s` (0.25 s)
  old.
- **Hold.** It is not. The command is zero joint velocity. A clock starts at the first
  unhealthy step. One healthy observation returns the controller to tracking and
  clears the clock.
- **Stopped.** The clock reached `max_dropout_s` (0.50 s). The stop is *latched*: once
  set, `check` returns `Stopped` at every later call, whatever arrives.

The distinction between the two unhealthy states has a purpose. Short losses are
normal (a dropped frame, a brief occlusion), and a system that needed an operator after
each would be useless. Long losses mean that the scene may have changed in ways the
controller cannot assess, and resuming automatically would be a guess.

Two properties of the implementation should be known.

**The latch has no release.** The design record says that `Stopped` "requires explicit
reset". `SafetyMonitor` has no reset method; the only way out is to construct a new
controller, which is what starting a new run does. For a simulation this is adequate.
A deployed system needs a defined, deliberate reset path, and none exists here.

**A zero command is not a standstill.** `Hold` commands zero velocity. The simulated
joints follow commands through an acceleration limit, so the robot decelerates over a
few steps. Nothing models a brake, a protective stop of a robot controller, or the
behaviour of a real drive on loss of command.

### How the estimator changes the picture

With the estimator of chapter 8 enabled, the contour follower consults the safety
monitor only when the latest observation is usable. Otherwise it first asks the
estimator for a prediction, and moves on that for up to 0.16 s after the last capture.
Only then does it fall back to the monitor, whose dropout clock starts at that moment.
The stop therefore comes later by the prediction horizon.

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
±24 px, accepting a match score of at least 0.45). The displacement is converted to a
shift on the table and applied to the prior. The tracker then runs with a longer
window (×1.35), a wider search (×1.8) and a slightly lower support requirement
(×0.85).

Tier 2 does not fire in the two E3 recovery scenarios below: their logs contain no
`tier2_local_recovered` event. It fired in one scenario of the repository, the
active-viewpoint run `e4_active_glare_avoidance`, 25 times in two stretches (1.65–2.00 s
and 2.60–3.40 s) where the glare made the first-tier track fail (tier B, seed 505, one
run). That scenario was removed with its controller; its ID now runs the fixed-view
`e4_specular_glare`, whose events have not been counted for this chapter.
No test compares a run with and without tier 2, so its benefit is not isolated by any
measurement.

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
| Distance of the proposed outline from the camera's position on the table | ≤ 24 mm | a correct outline must pass near where the wrist camera is looking |
| Local tracker on the wrist camera image, along the proposed outline | status `Valid`, support ≥ 0.62, residual ≤ 2.0 px | the high-resolution image must show an edge where the proposal says |

Only a proposal that passes all three replaces the prior. The third test is the
important one. It ties the slow, coarse, global answer to the fast, precise, local
measurement: **an independent check by a different sensor with a different view**.

## Showcase

### Hold, then stop

```bash
vg-cli run e4_occlusion_hold_stop
```

```text
scenario=e4_occlusion_hold_stop fidelity=SyntheticImage seed=403 steps=250 sim=2.49s wall=261.10ms success=true
  cross_track: rms=0.2225mm p95=0.2482mm max=0.2482mm | yaw: rms=2.1895deg max=3.0561deg | standoff_rms=0.0044mm
  coverage=32.0% lost_steps=170 mean_lat=40.0ms min_manip=0.07930 sat=20.4% final_pos=0.2483mm
```

The wrist camera image is blanked from 0.8 s to the end of the run. The log shows
`Hold` from 0.82 s (the first step at which the blank frame has arrived) and `Stopped`
from 1.32 s, 0.50 s later. `success=true` means here that the gate `expect_stopped`
was met: the scenario *passes by stopping*. The cross-track figures describe the
0.8 s of motion before the occlusion. (Tier B, seed 403, one run. The tier A
counterpart `e0_lost_observation_stop` behaves the same.)

```bash
vg-cli run e5_grazing_ray_guard
```

```text
scenario=e5_grazing_ray_guard fidelity=SyntheticImage seed=504 steps=250 sim=2.49s wall=124.82ms success=true
  cross_track: rms=0.0000mm p95=0.0000mm max=0.0000mm | yaw: rms=0.0000deg max=0.0000deg | standoff_rms=0.0000mm
  coverage=0.0% lost_steps=250 mean_lat=0.0ms min_manip=0.09405 sat=0.0% final_pos=0.0000mm
```

Here the assumed laser plane is set nearly parallel to the viewing rays. Every sample
is rejected as grazing (chapter 7), no observation is ever valid, and the controller
holds from the first step and stops at 0.50 s. The robot never moves; the zeros are
the absence of data, not an accuracy. The scenario shows that an ill-conditioned
triangulation is refused, which is the intended behaviour. It does not show a
*transition* from tracking into a grazing condition, which is what would occur in
practice. (Tier B, seed 504, one run.)

### Occlusion with a jump, recovered

```bash
vg-cli run e3_multirate_occlusion_recovery
```

```text
scenario=e3_multirate_occlusion_recovery fidelity=SyntheticImage seed=303 steps=400 sim=3.99s wall=1268.25ms success=true
  cross_track: rms=2.4145mm p95=6.9574mm max=7.3871mm | yaw: rms=3.0459deg max=7.2988deg | standoff_rms=0.0040mm
  coverage=87.2% lost_steps=51 mean_lat=39.4ms min_manip=0.07186 sat=53.0% final_pos=0.0213mm
```

The wrist camera is occluded from 0.85 s to 1.35 s. During the occlusion, at 1.05 s,
the part jumps by (3.5, 7.5) mm and 2.5°. The overhead camera runs the global search
at 4 Hz with 80 ms delay. The estimator is on and `max_dropout_s` is raised to 1.2 s
for this scenario. The sequence in the log:

| Time (s) | Controller | Event |
|---|---|---|
| 0.87 | tracking on prediction | first occluded frame arrives; the estimator predicts |
| 0.97 | `Hold` | prediction horizon exceeded |
| 1.09 | tracking | tier 3 proposal accepted (shift 0.1 mm) |
| 1.26 | `Hold` | that observation has become stale |
| 1.34 | tracking | tier 3 proposal accepted (shift 6.8 mm) |
| 1.42 | tracking | wrist camera sees the edge again; normal tracking |

The run ends 0.02 mm from the edge. Its RMS of 2.41 mm (gate 2.5 mm) and maximum of
7.4 mm are the jump itself, during the time the robot was blind to it. Recovery limits
the duration of an error; it cannot prevent the error.

Two points in this log deserve attention.

**The gate checked against an old image.** Both accepted proposals fall inside the
occlusion window. The verification needs a wrist camera image, and the runner supplies
the *last unoccluded* one, which was taken before 0.85 s, that is, **before the
jump**. The first proposal (0.1 mm) was thus confirmed against the old scene and
changes almost nothing. The second (6.8 mm) proposes the new position and was verified
against a wrist image showing the old position; it passed, presumably because the
proposed outline still fell within the search range of that check around the old
edge. The accepted observation is stamped with the current time. In this run
the result was correct. But the independent check of the gate was not made on current
data, and the scenario cannot be cited as showing that it was.

**"Recoveries" count more than recoveries.** The summary of this run reports
`recovery_count = 4`. The count is of transitions from unusable to usable
observations. It is 1 in the undisturbed E4 run as well (the first frame after
start-up), 9 in the burst-loss scenario, where every burst of dropped frames ends
with one, and 26 in the removed active-view run `e4_active_glare_avoidance`, where each
tier 2 event counted. (These counts predate `H17`, which now excludes start-up.)

### A false proposal, rejected

```bash
vg-cli run e3_false_proposal_rejection
```

```text
scenario=e3_false_proposal_rejection fidelity=SyntheticImage seed=304 steps=450 sim=4.49s wall=1345.16ms success=true
  cross_track: rms=0.4775mm p95=0.9481mm max=2.9639mm | yaw: rms=2.3219deg max=4.6471deg | standoff_rms=0.0014mm
  coverage=99.6% lost_steps=2 mean_lat=39.7ms min_manip=0.07266 sat=54.0% final_pos=0.0375mm
```

This is the E4 run with a deliberately wrong proposal injected into the global search
channel: the outline shifted by (28, −22) mm and rotated by 25°, with a claimed score
of 0.91. A high score, and wrong. The log:

| Time (s) | Outcome | Reason logged |
|---|---|---|
| 0.99 | rejected | proposal 28.6 mm from camera exceeds `gate_max_jump` 24.0 mm |
| 1.89 | rejected | native EdgeTracker consistency check failed |
| 2.34 | accepted | a genuine proposal, 3.8 mm shift, after the part's step at 2.0 s |
| 2.78 | rejected | native EdgeTracker consistency check failed |

No false proposal was accepted (`false_recovery_count = 0`), and the tracking result
(0.477 mm RMS) equals that of the undisturbed E4 run within 0.01 mm. Acceptance of any
injected proposal fails the run. (Tier B, seed 304, one run.)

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

## Moving the camera away from glare (tried and removed)

This section describes an experiment with a negative result. The controller, its
scenario `e4_active_glare_avoidance`, the study `vg-cli study active-view` and the Studio
compare preset were removed in December 2026; the code is in the repository's git
history. The glare scene remains as the regression preset `e4_specular_glare`, run with
a fixed perpendicular camera, and `vg-cli run e4_active_glare_avoidance` now resolves to
it. The commands and outputs below are those printed before the removal.

### The idea

A specular highlight is the mirror image of a lamp. Its position on the part depends
on the direction of view. Tilting the camera by a few degrees moves the highlight,
possibly off the edge being tracked. The contour task does not fix the camera's tilt:
following an edge needs lateral position, height and heading, and leaves the two tilt
angles free within what the perception tolerates. They are a *redundancy* that can be
used for image quality.

### What was implemented

`GlareTiltController` in `crates/vg-control/src/active_view.rs` (renamed from `ActiveViewpointOptimizer` in M1 / `H19`, and given `relax_rate_rad_s = 0.12` rad/s). It was a fixed-azimuth tilt rule:

```rust
if sat_frac >= self.cfg.glare_trigger_frac || var_lat > 0.65 {
    // If glare persisted or worsened despite nonzero tilt, probe the opposite cone azimuth.
    if self.roll_rad.hypot(self.pitch_rad) > 0.06
        && sat_frac > self.last_sat_frac + 0.04
        && self.sign_flip_cooldown_s <= 0.0
    {
        self.active_sign = -self.active_sign;
        self.sign_flip_cooldown_s = 0.35;
    }
    self.target_roll_rad = self.active_sign * desired_mag * 0.92;
    self.target_pitch_rad = self.active_sign * desired_mag * 0.38;
}
// roll and pitch then move towards the targets at no more than max_tilt_rate_rad_s
```

- **Trigger:** the fraction of saturated stations reaches 2 %, or the lateral variance
  exceeds 0.65 mm².
- **Action:** tilt towards a fixed direction (mostly roll) of 6.5°, at no more than
  0.22 rad/s.
- **Direction:** if the saturated fraction has *risen* by more than 0.04 since the
  last check while the tilt is already above 0.06 rad, the sign is flipped, at most
  once per 0.35 s.
- **Limit:** the tilt is kept within a cone of 14° (never more than 15°).
- **Return (M1 `H19`):** relaxes back toward perpendicular at `0.12 rad/s` when glare clears.
- **Multi-seed refutation (`vg-cli study active-view --seeds 30`, since removed):** won `5/30` seeds (`p=0.0003`, mean margin `-0.054 mm`), confirming no benefit under `Shading::Lit` (`F17`).

When the camera tilts, the point it looks at would move. The controller therefore
controlled the *focus point*, the point on the optical axis at the stand-off distance,
and kept that on the contour.

It did not predict where the highlight would go, had no model of the lamp, and did
not search over viewpoints. It tried one direction and reversed if things got worse.

### The measured effect

```bash
vg-cli run e4_active_glare_avoidance    # before the removal
```

```text
scenario=e4_active_glare_avoidance fidelity=SyntheticImage seed=505 steps=380 sim=3.79s wall=2458.35ms success=true
  cross_track: rms=0.7728mm p95=1.1525mm max=1.2155mm | yaw: rms=3.0145deg max=7.5076deg | standoff_rms=0.2060mm
  coverage=99.5% lost_steps=2 mean_lat=39.9ms min_manip=0.06514 sat=72.4% final_pos=0.9768mm
```

The comparison with a fixed, perpendicular camera was made by a test (since removed):

```bash
cargo test --release -p vg-eval --test active_view_and_replay -- --nocapture
```

```text
Active glare avoidance: fixed_ct_rms=0.723mm (quality=0.422) vs active_ct_rms=0.773mm (quality=0.438)
```

On the scenario's seed the active camera is **worse by 0.050 mm**: 0.773 mm against
0.723 mm (tier B, lit cell model, seed 505, one run each). An earlier edition of this
chapter reported a gain of 0.034 mm on this seed under the flat shading model, and the
same pair on four more seeds (506–509, run with a scratch program) gave gains of 0.005
to 0.43 mm, all in favour of the active camera. A ten-seed study, which the repository
ran (`cargo test --release -p vg-studies --test seed_studies -- --ignored --nocapture`,
seeds `505 + 7919·k`; that test now runs only the stereo comparison), did not confirm it:

| Shading model | Active better than fixed | Mean margin (mm) |
|---|---:|---:|
| Flat (before ADR 0012) | 6 of 10 seeds | +0.085 |
| Lit (default) | 1 of 10 seeds | −0.068 |

(Tier B, one run per seed and view.) Under the flat model the effect is a coin toss
with a few large wins; under the lit model, which adds the panel's own highlight on the
part to the scenario's glare lobes, the fixed camera is better on nine seeds of ten. Why
the lit scene reverses the sign has not been analysed. **No advantage of the active viewpoint is demonstrated**; the
earlier five seeds happened to be favourable ones. The thirty-seed study confirmed the
fixed camera as significantly better (above), and the controller was removed.

Three further reservations applied.

- **Either result is poor.** 0.72–0.77 mm RMS, with a mean measurement bias of
  about −0.5 mm in the active run (chapter 9): the glare displaces the detected edge,
  and tilting does not remove it. The scenario's gate is set at 0.90 mm and 10° of yaw.
- **The scene is built for the method.** The highlights are specular lobes whose
  position depends strongly on view direction. A diffuse over-exposure would not move.
- **The cost was not measured.** Tilting changes the image scale across the field,
  the yaw error is large (3.0° RMS, 7.5° maximum), and the stand-off error is 0.21 mm RMS
  where the other E4 runs have 0.001–0.005 mm.

### In the Studio

- **Studio** workspace: the *Perturb* tab offers "Inject occlusion / dropout window"
  and a step disturbance of the part. Run an E4 scenario with an occlusion of 0.3 s
  and of 0.8 s and compare the controller status along the timeline: `Hold` and
  resume in the first case, latched `Stopped` in the second.
- Recovery events of the E3 scenarios are attached to their steps in the log and shown
  on the timeline.

The glare scene of this section is a regression preset, hidden from the Studio's
scenario list. A viewpoint that does help under the same glare is a second, fixed view:
the `stereo-glare` study puts a calibrated stereo pair on the wrist and, over 30 seeds,
reduces the cross-track RMS from 0.701 mm (fixed mono camera) to 0.031 mm (tier B, lit
model, one scene, `vg-cli study stereo-glare --seeds 30 --fixed-scene`; Compare preset *G2: Passive Wrist Stereo vs Mono (Glare)*).

## Limitations and failure modes

- **Simulation only; one or three seeds.** No result here is a failure rate.
- **Detection relies on the tracker's own statistics.** A wrong but well-formed edge
  (a neighbouring part, a shadow line) has high support and low residual and is
  reported `Valid`. Nothing checks identity during normal tracking.
- **`Stopped` cannot be reset** except by constructing a new controller.
- **`Hold` commands zero velocity** and models no brake or protective stop. Whether
  holding position is safe depends on the process (a welding torch that stops moving
  keeps heating), which is outside this project.
- **No hysteresis** between tracking and hold (chapter 8, figure 8.1).
- **Tier 2 was seen firing in one scenario only** (the removed active-view run), and no
  comparison isolates what it contributes.
- **The tier 3 gate was verified against a stale image** in the one scenario that
  accepts proposals during an occlusion.
- **False proposals are tested in one form**, far from the truth.
- **The shape model is built from the simulation's first overhead image.** A changed
  appearance of the part (lighting, partial occlusion in the overhead view) is not
  tested.
- **The viewpoint rule was a heuristic** with a fixed direction; at 30 seeds it made
  tracking worse, and it was removed. No active-view method remains in the repository.
- **Glare is detected by a threshold on saturated pixels.** A highlight below
  saturation that still shifts the edge is not detected, and the reported covariance
  does not reflect the bias (chapter 9).
- **The laser scenarios ignore occlusion settings** (chapter 7).

## References

Shape-based matching by gradient directions, the principle behind the upstream matcher:
Steger (2002). Performance and robustness of visual servoing under loss of features:
Chaumette and Hutchinson (2007). Gating and track maintenance: Bar-Shalom, Li and
Kirubarajan (2001). Active view planning (Zeng et al. 2020) and untruncated
self-improvement ledgers for recording negative or confounded results (Yu et al. 2026)
provide broader methodology context. Full entries in [chapter 15](ch15-references.md).
Project documents: `docs/dev/adr/0003-visual-control-and-safety-policy.md`,
`docs/dev/adr/0006-perturbation-model-and-benchmark-metrics.md` and
`docs/dev/sim-memory.md`.

## Exercises

1. A camera at 20 Hz loses frames in bursts. With `max_stale_s` = 0.25 s, a delay of
   15 ms and no estimator, how many consecutive lost frames cause a `Hold`? How many
   more cause a latched stop?
2. With the estimator enabled (`max_predict_s` = 0.16 s) and `max_dropout_s` = 0.5 s,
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
5. In `e3_multirate_occlusion_recovery` the accepted proposals were verified against
   an image from before the jump. Describe a change to the runner that would make the
   verification meaningful, and what the controller should do in the meantime.
6. The viewpoint rule flips its direction when the saturated fraction rises. Describe
   a scene in which this rule oscillates, and one in which neither direction helps.
7. For a process of your choice (gluing, welding, inspection), state what the robot
   should do in `Hold` and in `Stopped`, and which of these the present
   implementation could and could not express.
