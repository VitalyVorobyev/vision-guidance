# Roadmap

What the project is for, what is being done now, and what comes next. The current state and its limits are in [`dev/status.md`](dev/status.md), open work is in the [GitHub issues](https://github.com/VitalyVorobyev/vision-guidance/issues), and questions that need an experiment first are in [`OPEN-PROBLEMS.md`](OPEN-PROBLEMS.md).

## Goal

An engineer with a robot arm and a camera, a laser line or a depth sensor can take a guidance task from this library, understand its theory in the book, see it work in simulation on their own cell, know what accuracy to expect, and run the same code in their own program.

Four rules hold for every step:

- **The library owns no device.** The user's program passes in images and robot states and receives commands ([ADR 0023](dev/adr/0023-session-api-without-io.md)). Development and CI need no hardware.
- **Learned models propose, geometry measures.** A model may propose a region, a correspondence, a depth or a first pose. Only a geometric measurement with a checked residual and a stated uncertainty guides the final motion or declares success.
- **Uncertainty and time are part of every observation.** The library says so when it does not know.
- **Evidence before claims.** Every result carries its evidence tier ([ADR 0008](dev/adr/0008-fidelity-vocabulary.md)): A analytical, B synthetic image, C physically rendered, R recorded real images, L live hardware.

## Tasks

A task is complete when it has the seven parts of [ADR 0024](dev/adr/0024-task-contract.md). None is complete yet.

| Task | Sensor | Phase |
|---|---|---|
| Follow a contour, still or moving | wrist camera | 1 (first page), 3 |
| Verify the cell: calibration, delay, error budget | any | 3 |
| Locate a part on a plane, then move to it | wrist or fixed camera | 3 |
| Reach a pose relative to a part | wrist camera or stereo pair | 3 |
| Place a held part with a fixed camera | fixed camera | 3 |
| Follow a seam | laser line and camera | 3 |
| Follow a moving 3D part | wrist camera | 3 |
| Track a conveyor | camera and encoder | 4 |
| Measure from several views | wrist camera or stereo pair | 4 |
| Align to a hole, up to contact | wrist camera | 4 |
| Locate a part in a depth image | depth camera | 4 |
| Scan a surface | laser line | 4 |

## This phase: 1, embed it (0.3.0)

**Done when** a program outside this workspace computes the commands of a contour run from recorded images, without the simulator among its dependencies, a recorded session replays to identical commands on the same platform, and no numeric result has changed without a listed reason.

1. Wrong input and impossible geometry are errors, not panics or false numbers.
2. Calibration by optional roles; robot states and commands with time and validity.
3. `vg-runtime`: the online part of every task, moved out of the simulator one task at a time.
4. `vg-session`: record and replay a session as an MCAP file.
5. `vision-guidance`: one crate to depend on, with examples; import of a calibration into a cell file; a user's own robot description.
6. The first task page, "Follow a contour", and the check of task pages in CI.

**Not in this phase:** new algorithms and new accuracy claims.

## Next phases

Each phase ends with a release, and the owner decides whether the next one starts.

- **2, trust it (0.4.0).** Motion limits up to jerk, ramped stops and a workspace. Each degree of freedom is measured, bounded or unobserved. Calibration errors are reported apart from noise. A lock is checked while it lasts. *Done when* the upper 95 % bound of the rate of silent errors, over at least 100 new scenes per task family, is below a limit set beforehand and no command exceeds a joint limit.
- **3, seven complete tasks (0.5.0).** The tasks above, chapters on calibration, stereo and filtering on SE(3), an error budget that predicts the accuracy, fiducials and general PnP. *Done when* the seven tasks pass their check and the predicted 95 % error covers 95 % of the simulated runs, within the binomial interval.
- **4, depth, conveyor, measurement (0.6.0).** Depth images, point clouds, laser profiles and encoders as input, and the five remaining tasks.
- **5, learned proposers (0.7.0).** Up to three experiments with rules for adoption written down beforehand, each against the classical method with the same refinement. A model that does not win is documented and not integrated.

The literature behind the choices is in [`literature/topics/`](literature/topics/).

## Out of scope

Device drivers, contact forces, grasp planning, reinforcement learning, models that output robot motion, and ROS 2 integration. The library is not a safety function.

## Definition of done

An item is done when a command or test in this repository checks its gate, the numbers are in [`dev/results/`](dev/results/) with scenario, seeds, sample size, evidence tier and limits, and the code, documents and issue agree. A gate that no code checks is not done.
