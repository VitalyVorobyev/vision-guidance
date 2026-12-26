# What visual guidance is

## The idea

An industrial robot arm knows one thing about the world with great precision: its own
joint angles. From them it computes where its flange is. It does not know where the
workpiece is. If the part was placed two millimetres to the left of where the program
expects it, the robot executes its program two millimetres to the right of the part.

*Visual guidance* closes that gap with a camera. The camera observes the part; software
turns the image into a geometric statement ("the edge is 1.3 mm to the left of where it
should be"); a controller turns that statement into motion. When the observation is used
once, before the motion starts, the scheme is called *look-then-move*. When it is used
continuously while the robot moves, the scheme is a feedback loop and is called *visual
servoing*.

This project studies visual guidance for **non-contact** tasks: bringing a camera or a
tool to a pose relative to a part, and moving it along a feature of the part (an edge, a
seam) while holding a prescribed distance and orientation. It does not study grasping or
contact.

## Why feedback is worth its cost

Feedback costs a camera in the loop, image processing at frame rate, and a controller
that must stay stable in the presence of delay. What it buys is insensitivity to errors
that an open-loop program inherits in full. The simplest demonstration in the repository
is a straight edge that is pushed sideways while the robot follows it:

```bash
vg-cli compare e0_line_follow_disturbance e0_line_follow_disturbance \
    --baseline-controller open_loop_baseline
```

```text
--- Baseline ---
scenario=e0_line_follow_disturbance fidelity=Analytical seed=103 steps=360 sim=3.59s ... success=false
  cross_track: rms=5.8961mm p95=9.1729mm max=9.5262mm | yaw: rms=2.0003deg max=2.5000deg | ...
--- Candidate ---
scenario=e0_line_follow_disturbance fidelity=Analytical seed=103 steps=360 sim=3.59s ... success=true
  cross_track: rms=1.3433mm p95=3.5185mm max=5.2170mm | yaw: rms=0.7368deg max=2.4767deg | ...
Delta: cross_track_rms=-4.5528mm (4.39x improvement), yaw_rms=-1.2635deg
```

At 1.4 s the edge jumps by 6 mm and 2.5°. The open-loop baseline keeps following the
path it planned at the start and ends 9.5 mm off. The closed-loop controller sees the
jump in the next images and removes it: its error after the transient is 0.011 mm
(`final_pos` in the full output). The RMS figure of 1.343 mm is dominated by the
transient itself. (Tier A, scenario `e0_line_follow_disturbance`, seed 103, one run.)

*Cross-track error* is the signed distance of the tool from the feature it should follow,
measured perpendicular to the feature. It is the main quality measure for following
tasks.

## Where the camera is

Two camera placements are common.

- **Eye-in-hand**: the camera is mounted on the robot's wrist and moves with it. It sees
  a small area at high resolution, and the image changes when the robot moves. Most
  feedback loops in this project use the eye-in-hand camera.
- **Eye-to-hand** (external camera): the camera is fixed in the cell and looks at the
  whole work area. The project uses it to find a part or a contour once, before motion
  starts, to find a lost contour again (chapter 10), and to guide a tool to a part
  (chapter 13).

Either placement can carry a second camera. A calibrated stereo pair measures depth
instead of assuming it, and sees a highlight at two different places on the part.

The simulated cell has both: a 320 × 240 pixel wrist camera and a 640 × 480 pixel
overhead camera (the cell file `assets/cells/ur5e-bench.json`).

## The tasks this project studies

| Task | What must be achieved | Scenario family | Tier |
|---|---|---|---|
| **Pose reach** | Bring the camera to a specified pose relative to a part whose position is not known in advance, starting from an imperfect pose | `g1_pose_reach_*`, `e0_pbvs_converge`, `e0_ibvs_converge` | A, B |
| **Contour following** | Travel along a planar contour of a previously unseen part, correcting lateral offset and yaw live | `e0_line_follow_*`, `e4_*` | A, B |
| **3D seam following** | Follow a seam on a non-flat surface with a laser stripe, holding stand-off and orientation to the estimated surface | `e5_*` | B |
| **Dynamic targets** | Follow a contour on a part that moves while it is being traced, with delayed measurements | `e3_*` | B |
| **3D objects** | Detect a 3D part from its CAD model and keep the camera at a fixed pose relative to it while it moves | `g7_*` | B |
| **Static camera** | Bring a tool to a part that a fixed camera measures, also when the arm hides the part | `g8_*` | B |

*Stand-off* is the distance from the camera to the surface along the optical axis.

Chapters 1–5 concentrate on pose reach, because it is the smallest task that exercises
the whole loop and because the classical control laws are defined for it. Contour and
seam following, moving parts, uncertainty and recovery from lost tracking are the
subjects of chapters 6–10. Chapter 13 covers 3D objects and the static camera.

## The loop

![Block diagram of the closed loop. The truth side (world state, camera model, delay queue) is separated from the controller side (perception, optional estimator, guidance law, velocity resolver). The actuator feeds joint velocities back into the world state, and the evaluator reads the truth side without feeding anything back.](figures/loop.svg)

*Figure 1.1 — The closed loop as implemented. Solid arrows carry data used for control.
Dashed arrows are the joint-angle feedback (encoders) and the evaluator's read-only
access to the truth.*

One pass around the loop:

1. **World state.** The simulator holds the joint angles $\mathbf{q}$, the pose of the
   part and the *true* calibration (where the camera really is on the wrist, what its
   lens really does).
2. **Camera.** At the camera's frame rate (25 Hz in most scenarios) an observation is
   formed from the true state. At tier A it is a list of pixel coordinates with noise.
   At tier B it is a grey-level image (chapter 4).
3. **Delay and loss.** The observation is time-stamped with its *capture time* and
   placed in a queue. It becomes available to the controller at its *arrival time*,
   which is later by the configured latency. A frame may also be dropped.
4. **Perception** (tier B). The image is reduced to geometry: an edge position, a
   contour, or the pose of a part.
5. **Estimator** (optional). A filter smooths the measurements and predicts them
   forward to the present, compensating for the delay.
6. **Guidance law.** The controller compares what it sees with what it wants to see and
   computes a velocity for the camera: a *twist*, three linear and three angular
   components (chapter 5). If the observation is missing or too old it commands zero
   velocity instead.
7. **Velocity resolver.** The camera twist is converted into six joint velocities
   (chapter 3).
8. **Actuator.** The joint velocities are limited in speed and acceleration and
   integrated over one time step of 10 ms. The new joint angles are the next world
   state.

The control computation runs at every simulation step, that is at 100 Hz, while a new
image arrives only every fourth step. Between images the controller reuses the latest
observation.

### What the controller is allowed to know

The loop in figure 1.1 is drawn in two halves on purpose. Perception and control receive
only:

- observations, each wrapped in an envelope (`vg_core::ObservationEnvelope`) that carries
  the capture time, the arrival time, a quality score, a status and the camera pose *as
  the controller believed it to be* at capture time;
- the measured joint angles;
- the **assumed** calibration.

They never receive the true part pose or the true calibration. Four scenarios
(`e2_hybrid_textured_ablation`, the two `e6_prior_guided_acquisition_*` and
`g7_clutter_proposals`) give perception a disturbed copy of the true outline or position
instead of a proposal by a model, and the log labels it `truth_perturbed_sim`. The separation is
enforced by the type system and by the crate structure: `vg-perception` and `vg-control`
do not depend on `vg-sim` at all. Chapter 2 explains the mechanism.

### What happens when the camera sees nothing

Every observation has an explicit status (`vg_core::ObservationStatus`): `Valid`,
`Delayed`, `Stale`, `Lost`, `Ambiguous` or `OutOfView`. Every command has an explicit
controller status (`vg_core::ControllerStatus`):

| Status | Meaning |
|---|---|
| `Tracking` | normal operation, error not yet within tolerance |
| `Converged` | error within the controller's own convergence threshold |
| `Hold` | zero velocity because the latest observation is unusable or older than 0.25 s |
| `Stopped` | latched stop after 0.5 s on hold (chapter 10 gives the rule for a hold that comes back); needs an explicit reset |
| `LimitSaturated` | the robot follows, but the command was scaled down to respect a joint or Cartesian speed limit |
| `SingularityGuard` | the arm is close to a singular configuration and extra damping is active |

The thresholds are `SafetyConfig::default()` in `crates/vg-control/src/safety.rs`. The
rule behind them is that a controller without information does not move. It neither
extrapolates indefinitely nor substitutes a guess. Chapter 10 treats
loss and recovery in detail; chapter 5 shows these states deciding the outcome of
experiments.

## A first run, read line by line

```bash
vg-cli run e0_pbvs_converge
```

```text
scenario=e0_pbvs_converge fidelity=Analytical seed=101 steps=300 sim=2.99s wall=5.46ms success=true
  cross_track: rms=6.7750mm p95=17.9049mm max=25.0000mm | yaw: rms=3.4340deg max=12.0000deg | standoff_rms=10.6854mm standoff_final=0.0212mm
  coverage=100.0% lost_steps=0 hold=0.000 progress=1.000 mean_lat=15.0ms min_manip=0.07740 sat=3.7% final_pos=0.0401mm
```

The scenario places a square target with four corner points on the table. The camera
starts 35 mm, −25 mm and 40 mm away from its goal pose and rotated by 12°, and a
position-based controller brings it to the goal.

- `fidelity=Analytical` — tier A: the controller receives the four projected corners
  with 0.15 px of noise; no image is rendered.
- `seed=101` — the seed of the random number generator. The same seed reproduces every
  digit except `wall`.
- `steps=300 sim=2.99s` — 300 steps of 10 ms. `wall=5.46ms` is the computing time on the
  machine that produced this output; simulated time and wall-clock time are unrelated.
- `cross_track … max=25.0000mm`, `yaw … max=12.0000deg` — for a set-point task these
  are the lateral and rotational components of the remaining pose error; their maxima
  are the initial offsets. RMS values over a converging run mostly describe the
  transient and are not a quality measure here.
- `coverage=100.0% lost_steps=0` — every step had a usable observation.
- `mean_lat=15.0ms` — the mean age of the observation in use. With a 25 Hz camera, no
  transport delay and a 100 Hz loop, the ages cycle through 0, 10, 20 and 30 ms.
- `min_manip=0.07740` — the smallest manipulability during the run (chapter 3); far
  above the guard threshold of 0.015.
- `sat=3.7%` — the share of steps on which a joint limit clipped the command. Here it
  is the acceleration limit during the first tenth of a second.
- `final_pos=0.0401mm` — the distance between the true camera position and its goal at
  the last step. This number is computed by the evaluator from the truth; the controller
  never sees it.
- `success=true` — the scenario's gate (final error at most 0.5 mm) is met.

## Seeing it in the Studio

Start the Studio ([Running the Studio](studio.md)). In the **Studio** workspace
pick a scenario and run it.

- The **3D scene** shows the arm, the table, the part and the camera's viewing volume.
- The **camera view** shows the wrist-camera image with the measured features and their
  goal positions overlaid. In tier B closed-loop runs it is the very image the tracker
  processed (labelled `tracker_input`). Tier A runs form no image, so the server renders
  one for display only and labels it `re_render`.
- The **timeline dock** at the bottom has a transport bar and charts on a shared time
  axis. For following tasks: cross-track error, yaw error, observation age and
  manipulability. For pose reach: position and orientation error to the goal, with the
  tolerance drawn as a reference line. Event markers show scheduled disturbances and
  dropouts, recovery events and, for pose reach, the time from which the error stays
  within tolerance.
- The **inspector** on the right has two main tabs. *Live* states the goal and shows each
  stage of the pipeline at the playhead. *Setup* holds the run parameters: part and seed
  (*Scenario & workpiece*), controller settings (*Control*), and delays, dropouts and
  calibration errors (*Perturbations*).

The header of every run shows its tier ("Tier A · analytical" or "Tier B · synthetic
image").

## Limitations

- Every closed loop is simulated, at tier A or B (see the Preface). The loop of figure 1.1
  has never been closed around a physical camera or robot.
- The robot model is kinematic: commanded joint velocities are limited and integrated.
  There are no masses, torques, vibrations, collisions or contact forces.
- The parts are flat shapes on a flat table, except in the laser-seam scenarios (chapter 7)
  and the 3D objects of chapter 13.

## References

The standard introductions to the subject are Hutchinson, Hager and Corke (1996) and the
two-part tutorial by Chaumette and Hutchinson (2006, 2007). Corke's textbook (2017)
covers the same material with runnable examples. Full entries are in
[chapter 15](ch15-references.md).

## Exercises

1. Run `vg-cli run e0_lost_observation_stop`. The scenario drops every camera frame
   from 0.8 s on. From the status table above, predict at what time the controller
   enters `Hold` and at what time it latches `Stopped`; then confirm with
   `vg-cli run e0_lost_observation_stop --out log.json` by reading
   `steps[i].command.status` in the log.
2. In the first run above, `mean_lat` is 15.0 ms. What would it be with a 50 Hz camera
   and a 100 Hz control loop, and why?
3. The open-loop baseline in the comparison ends 9.53 mm from the edge although the edge
   moved by only 6 mm. Which other part of the disturbance explains the difference?
   (The tool is some distance along the edge from the point about which the edge was
   rotated.)
4. Run `vg-cli run e0_pbvs_converge --seed 7` twice and compare the two outputs. Which
   field differs, and why is that the only one?
