# Design intent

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

| Mode | Purpose | Approach |
|---|---|---|
| A: Analytical | Fast controller development and Monte Carlo | Project exact geometry into camera observations; inject noise, bias, visibility and outliers. Only expose the observation type assumed by the algorithm. |
| B: Fast images | Closed-loop perception and CI | Rasterize simple parts, edges, masks and textures at the current pose; include depth/visibility when needed, image blur/noise and deterministic seeds. |
| C: Physically motivated rendering | Optical robustness, model evaluation and datasets | Reuse etendue's Blender pipeline, depth/object-index/normal passes where available, and investigate sharing calib-light's optics and noise operators. Slow rendering is acceptable in offline simulated time. |

The modes need not be implemented together. A controller that consumes estimated geometry may share its interface across all three. Raw-image perception is exercised in B/C, not falsely credited in A. Keep labels and ground-truth passes private to evaluation unless a deliberately named oracle baseline is being run.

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

The learned component may select objects, masks, point correspondences or reinitialization candidates; geometric operators refine native image edges and estimate metric state. Consider a slower semantic layer and a faster local tracking layer, with confidence-gated refresh/reacquisition. Do not put an unconstrained neural output directly into motion commands.

Start with desktop inference and frozen pretrained weights; evaluate on synthetic and held-out real data. Only then choose compact models, distillation, quantization and runtime for Toradex i.MX95. Keep inference runtime choices behind narrow boundaries. Verify the actual NPU-supported operations, conversion/delegate availability, latency, memory and thermal behaviour on-device rather than extrapolating from desktop results.

## Workbench and replay

Use existing `lab-ui` components for 2D overlays, 3D scenes, plots and playback. Show input image, selected target, native measured points, estimated and desired path, commanded/executed pose, controller status and errors. The experiment log must support offline replay and comparison, including configuration, seeds, calibration versions and timing. A recording alone does not demonstrate feedback: retain a live or simulated closed-loop run.
