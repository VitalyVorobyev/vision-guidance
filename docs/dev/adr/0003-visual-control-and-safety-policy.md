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

## Amendment (2026-12-22)

- `LimitSaturated` also covers the Cartesian speed limits of the resolver, not only the joint limits. Under `Tracking` and `LimitSaturated` the robot follows its target (`ControllerStatus::is_following`); scoring counts both as following, and only `saturation_fraction` tells them apart. `Searching` and `Approaching` name a phase and stay; the limit is then in the reason. A joint velocity system or an interaction matrix that cannot be inverted gives `Hold`.
- `Hold` also applies to an observation stamped more than `MAX_CAPTURE_LEAD_S` ahead of the control clock when it is first seen, and to one from a camera the law is not calibrated for. A frame refused for its stamp stays refused, in every filter and controller and also after the reset of a stop during which it came. Both escalate to `Stopped` like a lost observation.
- A control clock that goes back or gives no finite time is a fault: `Hold`, then `Stopped` after `max_dropout_s`. That time is measured from the last finite time, so the robot stays in `Hold` while no finite time arrives. Good frames do not clear it, since no age or timer that spans the jump can be trusted; only a reset does. Look-then-move does not use time once its goal is fixed and is not affected.
- `max_dropout_s` also limits how long a laser seam position may stay too uncertain and how long a followed object may stay unacquired before `Stopped` is latched.
- The reset of a stop also drops the edge, the governor integral and the seam samples from before it, since the part may have moved.

## Amendment (2026-12-26)

- The dropout time counts what the robot is told to do, not what the camera delivers. Every controller with feedback passes its outgoing command through `SafetyMonitor::judge` (the object follower through the same `HoldTimer`), and a `Hold` counts whatever its reason: too few points, a failed look, a degenerate homography, no finite joint velocity. A new way to hold therefore ends in `Stopped` without further code. The open-loop baseline has no monitor.
- Loss is judged by its share, not by its longest stretch. Time on hold adds up as bad time, time in motion takes it away at the same rate and never below zero, and `Stopped` is latched when the sum reaches `max_dropout_s`. Before, one healthy step cleared the timer, so 0.45 s without a view, one good frame and so on never stopped the robot. One continuous loss stops it when it did before. The wait for the first frame counts too, so a run whose frames are then too old stops earlier: at 240 ms of delay after 0.54 s instead of 0.76 s. One command to move takes away `max_stale_s` at most, because nobody looks during a jump of the clock.
- `min_hold_s` and the staleness hysteresis are unchanged. They decide when motion may resume.
- `max_pos_sigma_mm` holds for the pull-in and the lock count of the seam controller as well.
- The delay filter bridges lost frames only while the robot moves. Once the robot holds, only an image that shows the edge ends the hold. Before, a lost frame that arrived during a hold for old images woke the robot up when `max_predict_s` was longer than `max_stale_s`: with 3 images/s and 0.6 s it moved another 11.7 mm.
