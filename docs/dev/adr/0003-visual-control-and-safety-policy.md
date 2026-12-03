# ADR 0003: Visual Control Formulations and Conservative Safety Policy

- **Status**: Accepted
- **Date**: 2026-12-03

## Context

Experiments E0–E4 require comparing PBVS, IBVS, open-loop path replay, and closed-loop planar contour following on a 6-DOF UR5e arm with explicit failure handling.

## Decision

1. Use `etendue_kinematics::RobotModel::tcp_jacobian` and `manipulability` in `vg-control::DlsVelocityResolver`, applying adaptive Levenberg-Marquardt damping near singularities (`SingularityGuard`) and proportional velocity scaling to respect joint limits (`LimitSaturated`) while preserving Cartesian twist direction.
2. Transform camera-frame twists to robot-base TCP twists using the exact rigid-body velocity adjoint with `assumed_tool0_se3_cam`, verified against finite-difference FK.
3. Implement an explicit controller safety state machine (`Tracking` / `Converged` / `Hold` / `Stopped`):
   - If an observation is `Lost` or `Ambiguous`, or observation age exceeds `max_stale_s`, enter `Hold` and command zero velocity.
   - If loss persists past `max_dropout_s`, latch `Stopped` (requires explicit reset) rather than extrapolating blindly.
4. Keep hardware interlocks, watchdogs, and real robot motion out of scope for simulation-only CI.

## Consequences

- Lost or delayed observations fail visibly and safely without silent ground-truth fallback.
- PBVS, IBVS, open-loop, and contour-following controllers share the same `DlsVelocityResolver` and `KinematicActuator` boundary for fair ablation.
