# Roadmap

Where the project is going, in which order, and how each step is judged. Open work is in [`BACKLOG.md`](BACKLOG.md), open questions in [`OPEN-PROBLEMS.md`](OPEN-PROBLEMS.md), and the current state with its limits in [`dev/status.md`](dev/status.md).

## Goal

An engineer can describe their own robot cell, try guidance methods on it in simulation, see what limits the accuracy, and show the result to others.

Three rules hold for every step:

- **Learned models propose, classical geometry measures.** A model may choose a part or a region. Calibrated subpixel methods measure it, and only their output drives the robot.
- **Uncertainty and time are part of every observation.** The robot stops when the geometry cannot be observed.
- **Evidence before claims.** Every result carries its evidence tier ([ADR 0008](dev/adr/0008-fidelity-vocabulary.md)): A analytical, B synthetic image, C physically rendered, R recorded real images, L live hardware.

## What works today

The results come from one built-in cell: a UR5e, a table, a wrist camera on the tool axis and an overhead camera. Another cell can be loaded from a file. The letter-number codes are used in the results, ADRs and scenario names.

| Capability | State | What is missing | Results |
|---|---|---|---|
| **G1** Reach a pose relative to a detected part | Four guidance laws compared by Monte Carlo, one or two cameras, tier B | One planar part shape; no tool frame | [pose-reach](dev/results/pose-reach.md) |
| **G2** Follow a planar contour | Closed loop at the tip of the tool with a wrist camera, tier B | Tool tip ahead of its axis (H123); corners; thin margin on the orientation gate | [contour](dev/results/contour.md) |
| **G3** Follow a 3D seam with a laser stripe | V, lap and fillet joints on flat panels, search and lock-on, tier B | Tilt on curved panels (H91); seam heading (H75); end of seam | [laser-seam](dev/results/laser-seam.md) |
| **G4** Follow a moving planar part | Delay compensation, recovery after occlusion, tier B | At constant speed 11 of 30 new parts end in a stop (F52) | [contour](dev/results/contour.md) |
| **G7** Follow a moving 3D part | Detect, track, follow and find again, tier B | Part position in the robot frame is off by 1.2 to 3.7 mm with the errors of two real arms (F46) | [object-following](dev/results/object-following.md) |
| **G8** Guide a tool with a static camera | The arm may hide the part, tier B | Static part only (F36) | [static-camera](dev/results/static-camera.md) |
| Edge tracking on real images | One open-loop evaluation on two robot arms, tier R | A real workpiece; an independent reference | [real-robot](dev/results/real-robot.md) |

**G5**, tilting the camera to avoid glare, lost against a fixed view and was removed. **G6**, repeating a taught path on a variant of the part, reached 5.8 mm against a target of 2 mm and was removed too ([learned](dev/results/learned.md)).

## Milestones

**M7** leads. **M8** runs beside it, because it changes other crates. Each milestone starts with a decision record or a gate written down before the code.

| Milestone | Content | Done when |
|---|---|---|
| **M6 Sound base** | Repair safety, perception and scoring defects; true and shorter documents; faster CI | Every defect has a test that failed before its fix. `v0.1.0` is released with Studio binaries. |
| **M7 Your own cell** | A cell file for robot, cameras, tool point, table and parts; an explicit task type; an Editor generated from the schema; part import; sweeps, trials and export for any scenario | The built-in cell loads from a file and every golden hash is unchanged. An ABB IRB 1200 runs pose reach, contour and part following without a Rust edit. Both are [met](dev/results/other-robots.md) with the camera on the tool axis. Open: laser seams with the tool of the cell (H98). |
| **M8 Accuracy under real errors** | Constant hand-eye error, joint calibration covariance and corners; calibrate in the simulated cell and guide with the result; error budget | The reported covariance agrees with the actual error within the ranges of N1 and N2 of [ADR 0021](dev/adr/0021-constant-calibration-error.md), under both real arms' error models, with ideal timing and with latency and lag. Fewer moving parts end in a stop, against a target set beforehand. |
| **M9 Motion** | Approach, process and retract; joint position, acceleration and jerk limits; workspace and collision limits | No command in the regression set exceeds a limit, and planted violations are refused. |
| **M10 Tasks** | Pick, conveyor pick with an encoder, place, insertion alignment, multi-view pose, bead inspection | Each task passes a gate set beforehand, with a new scene per seed. |
| **M11 Interfaces** | Robot, camera and clock interfaces; URSim; GenICam with a fake camera; recorded replay | Pose reach against URSim agrees with the built-in simulator within a bound set beforehand. |
| **M12 Illustration** | Chapters on the error budget and the choice of method; more live demos | Every number in the book names the command that produces it. |

## Deferred

These wait until a task needs them:

- **More rendering fidelity** (F16, F38–F41) and a second offline renderer (F28).
- **Learned scene proposers and pose models** (F27, F29). On held-out tier B scenes the real proposer did not beat the classical search with an appearance check, at 3 to 4 times the latency ([study](research/g7-scene-identity-study.md)). The survey and proposal interface of [ADR 0017](dev/adr/0017-scene-understanding-before-metric-tracking.md) stays.
- **Embedded i.MX95** ([ADR 0007](dev/adr/0007-replay-and-embedded-imx95-contract.md)). The log comparison exists; nothing has run on the device.

## Out of scope

Contact forces, grasp physics, reinforcement learning, models that output robot motion, and ROS 2 integration. No code in this repository moves a physical robot.

## Definition of done

An item is done when a command or test in this repository checks its gate, the numbers are in [`dev/results/`](dev/results/) with scenario, seeds, sample size, evidence tier and limits, and the code, documents and issue agree. A gate that no code checks is not done.
