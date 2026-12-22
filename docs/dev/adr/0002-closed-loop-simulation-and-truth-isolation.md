# ADR 0002: Closed-Loop Simulation and Truth Isolation

- **Status**: Accepted
- **Date**: 2026-12-03

## Context

`etendue` provides URDF kinematics, frame trees, and batch stop-and-shoot calibration datasets, while visual robot guidance requires:
- incremental stepping where visual observations alter future commands,
- independently moving or disturbed workpieces,
- explicit observation timestamps, latency, jitter, and frame dropouts,
- strict isolation between ground truth (simulator + evaluator) and assumed calibration / observations (perception + controller).

## Decision

1. Implement `vg-sim` around `etendue_kinematics::RobotModel` and `etendue_scene::FrameGraph` plus an explicit `KinematicActuator`, `DynamicObject` trajectory/disturbance model, and a timestamped `ObservationQueue<T>`.
2. Enforce truth isolation at the Rust type boundary: `TrueCalibration` and `AssumedCalibration` are distinct newtypes (`vg-core`). `vg-perception` and `vg-control` only depend on `vg-core` and never accept `TrueCalibration` or ground-truth object state.
3. Associate every observation envelope with `capture_time_s`, `arrival_time_s`, `frame_id`, `assumed_world_se3_camera_at_capture`, `quality`, and `ObservationStatus`.
4. Track `sim_time_s` separately from host `wall_step_ms` / `total_wall_ms` in every `StepRecord` and `RunSummary`.

## Consequences

- Ground-truth leakage into perception or control is structurally impossible across crate boundaries.
- Identical seeds reproduce bit-exact simulated trajectories (`float_roundtrip` JSON), independent of host CPU speed.

## Amendment (2026-12-22)

"Structurally impossible" is too strong. `TrueCalibration::inner()` returns the type that `AssumedCalibration::new` accepts, and true poses are plain `Isometry3`, so the evaluation harness can pass truth across the boundary by mistake. It did: the G7 detector was centred on the true start pose (`H35`). Stronger types are `C31`.
