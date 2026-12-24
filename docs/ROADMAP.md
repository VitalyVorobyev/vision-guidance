# Roadmap

What the project is for, what is being done now, and what comes next. The current state and its limits are in [`dev/status.md`](dev/status.md), open work is in the [GitHub issues](https://github.com/VitalyVorobyev/vision-guidance/issues), and questions that need an experiment first are in [`OPEN-PROBLEMS.md`](OPEN-PROBLEMS.md).

## Goal

An engineer can describe their own robot cell, try guidance methods on it in simulation, see what limits the accuracy, and show the result to others.

Three rules hold for every step:

- **Learned models propose, classical geometry measures.** A model may choose a part or a region. Calibrated subpixel methods measure it, and only their output drives the robot.
- **Uncertainty and time are part of every observation.** The robot stops when the geometry cannot be observed.
- **Evidence before claims.** Every result carries its evidence tier ([ADR 0008](dev/adr/0008-fidelity-vocabulary.md)): A analytical, B synthetic image, C physically rendered, R recorded real images, L live hardware.

## This phase: a showcase

**Done when** a visitor opens one link, plays five recorded runs in the real Studio without installing anything, and understands in a minute what the camera corrects.

1. Remove the parts that led nowhere.
2. One list of work and one page of current state.
3. Scenario titles that a stranger understands, and five scenarios to start with.
4. The Studio with recorded runs, hosted beside the book.
5. A new front page and the release `v0.2.0`.

**Not in this phase:** new algorithms, scenarios or studies, and a more exact simulation. A finding becomes an issue only if a showcase run is wrong, or if a result is wrong without saying so.

## Next phase: one real measurement

Every closed loop so far is simulated, on images drawn from the model that is then matched. The next phase tests that against reality, and prepares the code for other tasks.

1. **One task, one configuration.** Split the configuration that five kinds of run share, so that a setting without effect cannot be written ([#194](https://github.com/VitalyVorobyev/vision-guidance/issues/194), [ADR 0020](dev/adr/0020-cell-file-and-task-type.md)).
2. **One real part, one real camera,** and a reference that does not come from the method under test ([T7](OPEN-PROBLEMS.md)). The accuracy that counts as success is written down before the first image.

The open issues are the known cases where a result is wrong without saying so, and what a visitor would notice. They are worked on when a phase touches them.

## Later

Nothing here is planned. Closed issues with the label [`later`](https://github.com/VitalyVorobyev/vision-guidance/issues?q=label%3Alater) hold the details; reopen one when a phase needs it.

- **Accuracy:** the joint calibration covariance in the control loop, and a calibration made inside the simulated cell.
- **Motion and tasks:** approach and retract, collision limits, pick and place, conveyor tracking.
- **Interfaces:** robot, camera and clock interfaces, a robot controller in simulation, GenICam cameras.
- **Rendering and models:** a finer light model, a second offline renderer, learned proposers in a loop. On held-out scenes the real proposer did not beat the classical search with an appearance check ([study](research/g7-scene-identity-study.md)).

## Out of scope

Contact forces, grasp physics, reinforcement learning, models that output robot motion, and ROS 2 integration. No code in this repository moves a physical robot.

## Definition of done

An item is done when a command or test in this repository checks its gate, the numbers are in [`dev/results/`](dev/results/) with scenario, seeds, sample size, evidence tier and limits, and the code, documents and issue agree. A gate that no code checks is not done.
