# Design intent

This document states what the platform is meant to be and the rules it follows. It is not a status report: what is implemented and measured is in [`docs/dev/status.md`](dev/status.md), the plan is in [`docs/ROADMAP.md`](ROADMAP.md), and the crate structure is in [`docs/dev/system-design.md`](dev/system-design.md). Where a section describes something not yet built, it says so.

## Scope and ownership

`vision-guidance` owns visual controllers, task/path-following logic, temporal perception composition, experiment orchestration, evaluation, and simulation/hardware adapters. Keep geometry, image operators, calibration, robot kinematics and rendering in existing libraries wherever reasonable.

Initially focus on free-space, non-contact inspection and guidance. Exclude grasping, contact forces, reinforcement learning, general-purpose autonomous manipulation and full physics simulation until a concrete experiment needs them. ROS 2 or a physics engine may be adopted later if justified, but neither is a prerequisite.

## Minimal architecture

```text
                  scene / robot / disturbances
                              |
                    observation provider
                              |
                 perception / state estimation
                              |
                     visual task controller
                              |
                  bounded motion / robot adapter
                              |
                     next simulation state

       Independent evaluator reads truth and logs at every stage.
```

Prefer ordinary functions and narrow interfaces. Separate runtime backends only where needed for the same experiment to run against simulated or physical observations. A simulator can use native library calls; a later hardware adapter may use existing Zenoh/robot communication services. Do not require IPC for the initial in-process loop.

## Simulation

Reuse etendue's scene/frame model, URDF robot models, FK/IK, Jacobians, motion constraints and camera projection. Its documented pipeline is primarily scenario-driven and stop-and-shoot; inspect the current implementation before extending it for feedback.

The simulator must advance incrementally, allowing commands to affect future robot poses. Support independently moving objects, a timestamped observation schedule, a configurable actuator-response approximation (initially kinematic), latency/jitter/dropouts, and reproducible disturbances. Respect reachable poses and joint limits. Start with conservative velocity/acceleration bounds; reuse existing motion generation where suitable. Do not claim realistic dynamics or collision safety merely because kinematic limits are checked.

### Observation fidelity

Evidence is labelled with one of five tiers, defined in [ADR 0008](dev/adr/0008-fidelity-vocabulary.md). The tier says where the observations came from.

| Tier | Name | Purpose | Approach | State |
|---|---|---|---|---|
| A | analytical | Fast controller development and Monte Carlo | Project exact geometry into camera observations; inject noise, bias, delay, visibility and outliers. Only expose the observation type assumed by the algorithm. | implemented |
| B | synthetic image | Closed-loop perception and CI | Rasterise simple parts, edges, textures, glare and laser stripes at the current pose with blur, noise and deterministic seeds (`vg-sim`). | implemented |
| C | physically rendered | Optical robustness, model evaluation and datasets | Offline physically based rendering: `vg-cli export-blender` + `scripts/render_tier_c_blender.py` (Blender Cycles), replayed in CI from committed frames (`R2`, `T6`). Slow rendering is acceptable in offline simulated time. | implemented for E4 contours, stereo pose, sequences and part variants; not for G7 |
| R | replayed real | Sim-to-real check of perception | Recorded real camera images with poses and calibration, replayed offline. | one open-loop study on images of calibration boards from two robot arms ([real-robot.md](dev/results/real-robot.md)); no real workpiece yet |
| L | live hardware | Physical validation | Real camera and robot in the loop, behind independent safety functions. | **not implemented**, out of CI |

The tiers need not be implemented together. A controller that consumes estimated geometry may share its interface across all of them. Raw-image perception is exercised in B and above, not falsely credited in A. Keep labels and ground-truth passes private to evaluation unless a deliberately named oracle baseline is being run.

The PNG replay manifest (`vg_eval::ReplayDatasetManifest`, `vg-cli replay-dataset`) is an **ingestion format**, not a tier: it can carry tier B, C or R images and declares which. It has carried tier B and tier C frames; the real-image study uses its own format (`vg-real-views/1`).

A simulated stand-in must be named as one. The coarse region prior used by the E2/E6 scenarios is generated from ground truth and perturbed inside the evaluation harness (`truth_perturbed_sim`); it is a declared simulation of a coarse segmenter and results that use it are not learned-model evidence.

## Geometry and data conventions

- Use explicit source/destination frames and units; follow `a_se3_b` conventions where available. Document robot base, flange, TCP, camera and object frames. Test transform direction and metre/mm conversion at adapter boundaries.
- Reuse the camera model from calibration-rs rather than independently implementing projection, distortion or sensor tilt. Verify vision-metrology's current model and unit compatibility before bridging it.
- Keep true simulated calibration separate from the calibration given to perception/control. True object geometry, robot state and visibility are evaluator inputs, not controller shortcuts.
- Every observation carries capture time, frame ID, sensor identity and validity. Associate robot pose at exposure time, not processing completion. Record processing and command times separately.
- A curve observation should carry ordered geometry, tangent/normal where observable, support/ambiguity and invalid sections. Never imply that a 2D boundary uniquely determines a spatial surface normal.
- A task is specified relative to an object or observed feature: desired lateral offset, travel direction, orientation, working distance where observable, and speed/limits. Keep geometric path generation distinct from time parameterization and control.
- Distinguish visual evidence, predicted state and reference/path geometry. Preserve tracking identity where meaningful. At corners and ambiguous branches, use an explicit policy rather than an arbitrary tangent.

## Controllers

Start with planar position-based control; compare image-based and hybrid visual servoing in experiments. PBVS uses metric estimates; IBVS uses image feature error and an interaction matrix with appropriate depth assumptions. Use etendue's robot Jacobian and carefully test signs, frame changes and singularity behaviour. Build feedforward tangential motion with lateral/orientation feedback as a separate task, then extend to additional observable DOFs.

Handle stale/lost/ambiguous observations, convergence, saturation and reachability explicitly. Bound commands and implement a conservative hold/stop policy in the simulated adapter. Real safety functions, watchdogs, workspace interlocks and motion limits require the actual robot controller and independent validation.

## Hybrid and embedded perception

**Current state: no learned component is in the Rust runtime, and nothing has run on an embedded device.** Real models have run offline on tier B images and are replayed from frozen files (roadmap track 3, [ADR 0010](dev/adr/0010-offline-learned-prior-protocol.md)). A learned prior has already driven a closed loop interactively: the Studio's Vision Lab sends a frame to a locally running `vg-ml-server`, refines its proposal classically and starts contour guidance from it (`F23`). G7 has a proposal plug point in a closed loop ([ADR 0017](dev/adr/0017-scene-understanding-before-metric-tracking.md)): a survey frame is understood before metric tracking, and proposals (simulated or frozen) only narrow the classical search. This section states the design intent; the plan is `docs/ROADMAP.md`, tracks 3 (scene understanding and learned perception) and 5 (embedded).

The learned component may select objects, masks, point correspondences or reinitialization candidates; geometric operators refine native image edges and estimate metric state. Consider a slower semantic layer and a faster local tracking layer, with confidence-gated refresh/reacquisition. Do not put an unconstrained neural output directly into motion commands.

Start with desktop inference and frozen pretrained weights; evaluate on synthetic and held-out real data. Only then choose compact models, distillation, quantization and runtime for Toradex i.MX95. Keep inference runtime choices behind narrow boundaries. Verify the actual NPU-supported operations, conversion/delegate availability, latency, memory and thermal behaviour on-device rather than extrapolating from desktop results.

## Workbench and replay

Implemented as `vg-server` + `web/` (Guidance Studio); see ADR 0005. Use existing `lab-ui` components for 2D overlays, 3D scenes, plots and playback. Show input image, selected target, native measured points, estimated and desired path, commanded/executed pose, controller status and errors. The experiment log must support offline replay and comparison, including configuration, seeds, calibration versions and timing. A recording alone does not demonstrate feedback: retain a live or simulated closed-loop run.
