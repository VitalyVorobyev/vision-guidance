# Implementation agent brief

## Assignment

Bootstrap `vision-guidance` as a new Rust-first workspace. Read all documents in this kit, then inspect the current upstream repositories, especially `etendue` and `vision-metrology`. Treat this kit as intent and acceptance criteria, not a frozen architecture. Resolve implementation details from actual code and existing conventions.

Implement a thin end-to-end software-in-the-loop experiment first. Make successive changes demonstrable, testable and reviewable. Do not spend the first iteration building infrastructure for hypothetical future requirements.

## Working principles

- Prefer existing Rust libraries and shared `lab-ui` React packages. Use Python for ML research, training or evaluation when it is the practical choice; do not require Python for the classical runtime unnecessarily.
- Inspect actual APIs, dependency versions, coordinate conventions and licenses before choosing integrations. Do not assume a capability described in a README is already suitable for online execution.
- Extend the owning upstream library only for reusable missing primitives. Do not fork kinematics, camera projection, calibration, metrology or UI packages into this project. Propose small upstream changes if needed; avoid unrelated modifications and breaking changes. Check whether corresponding issues already exist.
- Keep the experiment runner headless and deterministic. A studio is a consumer, not the source of truth. Start with a CLI, logs and simple plots; add an interactive workbench when the experiment warrants it.
- Make failures observable: timestamps, frame IDs, quality, missing data, loss of tracking and command limits. Do not silently substitute ground truth, fabricate geometry or treat an unobserved surface normal as known.
- Separate simulated time from wall-clock execution time. Report both where relevant. Rendering throughput is not sensor frame rate.
- Do not require hardware for initial CI. No automatic real-robot motion. Physical deployment is a later explicit integration and safety-validation activity.
- Document what is actually implemented, measured and still missing. Avoid speculative APIs, unnecessary abstractions and large dependency additions.

## First implementation pass

1. Audit etendue's scene/frame tree, kinematics, trajectory execution, camera projection and synthetic observations. Check whether an incremental execution API already exists or can be extracted from existing components.
2. Define one simple planar scene, one robot and one camera configuration. Use the existing robot model and camera geometry.
3. Establish a deterministic stepping loop with synthetic observations and a simple bounded pose or velocity correction. Demonstrate that observations change future motion; do not replay a precomputed successful trajectory.
4. Log true state, observed state, assumed calibration, commands and task errors separately. Demonstrate a disturbance, a delayed observation and a missing observation.
5. Add headless regression tests and an example invocation. Document upstream gaps, choices and results. Then advance towards the first image-driven experiment.

## Deliverables

Working code in the new workspace, a concise README, reproducible examples, tests, and an implementation status report with actual metrics and limitations. Keep this starter kit's roadmap adjustable based on evidence. Do not publish packages, open upstream issues or modify upstream repositories without the appropriate authorization.
