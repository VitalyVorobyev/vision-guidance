//! Velocity-, acceleration-, and position-bounded kinematic actuator.

use etendue_kinematics::RobotModel;
use serde::{Deserialize, Serialize};

/// Conservative scale factors applied on top of UR5e manifest limits.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct ActuatorLimits {
    /// Fraction of manifest `max_velocity` permitted in simulation `(0, 1]`.
    pub velocity_scale: f64,
    /// Fraction of manifest `max_acceleration` permitted in simulation `(0, 1]`.
    pub accel_scale: f64,
    /// Safety buffer inside `[lower, upper]` joint limits (rad).
    pub position_margin_rad: f64,
}

impl Default for ActuatorLimits {
    fn default() -> Self {
        Self {
            velocity_scale: 0.5,
            accel_scale: 0.6,
            position_margin_rad: 0.05,
        }
    }
}

/// Output of one bounded kinematic integration step.
#[derive(Clone, Debug)]
pub struct ActuatorStep {
    /// Next joint positions `q` (rad).
    pub q: Vec<f64>,
    /// Next joint velocities `q_dot` (rad/s).
    pub q_dot: Vec<f64>,
    /// Whether any joint hit velocity, acceleration, or position limits.
    pub saturated: bool,
    /// Minimum distance to any joint position limit (rad).
    pub min_joint_margin_rad: f64,
}

/// Stateless integration step enforcing UR5e joint bounds.
pub struct KinematicActuator;

impl KinematicActuator {
    /// Advance `(q, q_dot)` over `dt_s` toward commanded `q_dot_cmd`.
    #[must_use]
    pub fn step(
        model: &RobotModel,
        limits: &ActuatorLimits,
        q: &[f64],
        q_dot: &[f64],
        q_dot_cmd: &[f64],
        dt_s: f64,
    ) -> ActuatorStep {
        let active = model.active_joints();
        let n = active.len();
        debug_assert_eq!(q.len(), n);
        debug_assert_eq!(q_dot.len(), n);
        debug_assert_eq!(q_dot_cmd.len(), n);

        let mut q_next = Vec::with_capacity(n);
        let mut qd_next = Vec::with_capacity(n);
        let mut saturated = false;
        let mut min_margin = f64::INFINITY;

        for i in 0..n {
            let j = &active[i];
            let v_lim = j.max_velocity * limits.velocity_scale;
            let a_lim = j.max_acceleration * limits.accel_scale;

            let v_clamped = q_dot_cmd[i].clamp(-v_lim, v_lim);
            if (v_clamped - q_dot_cmd[i]).abs() > 1e-9 {
                saturated = true;
            }

            let dv_max = a_lim * dt_s;
            let dv = (v_clamped - q_dot[i]).clamp(-dv_max, dv_max);
            if (dv - (v_clamped - q_dot[i])).abs() > 1e-9 {
                saturated = true;
            }
            let mut v = q_dot[i] + dv;

            let lo = j.lower + limits.position_margin_rad;
            let hi = j.upper - limits.position_margin_rad;
            let mut p = q[i] + v * dt_s;
            if p < lo {
                p = lo;
                v = 0.0;
                saturated = true;
            } else if p > hi {
                p = hi;
                v = 0.0;
                saturated = true;
            }

            let margin = (p - j.lower).min(j.upper - p);
            min_margin = min_margin.min(margin);
            q_next.push(p);
            qd_next.push(v);
        }

        ActuatorStep {
            q: q_next,
            q_dot: qd_next,
            saturated,
            min_joint_margin_rad: min_margin,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::workcell::{DEFAULT_INITIAL_Q, Workcell};

    #[test]
    fn actuator_respects_velocity_and_accel_limits() {
        let cell = Workcell::new(&Default::default()).unwrap();
        let limits = ActuatorLimits::default();
        let q = DEFAULT_INITIAL_Q.to_vec();
        let q_dot = vec![0.0; 6];
        let cmd = vec![100.0, -100.0, 0.0, 0.0, 0.0, 0.0];
        let step = KinematicActuator::step(cell.robot(), &limits, &q, &q_dot, &cmd, 0.01);
        assert!(step.saturated);
        let a0_lim = cell.robot().active_joints()[0].max_acceleration * limits.accel_scale;
        assert!((step.q_dot[0] - a0_lim * 0.01).abs() < 1e-12);
        assert!((step.q_dot[1] + a0_lim * 0.01).abs() < 1e-12);
    }
}
