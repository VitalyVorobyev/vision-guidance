//! Velocity-, acceleration-, and position-bounded kinematic actuator with
//! optional servo lag, command transport delay, repeatability scatter, and
//! hidden joint encoder bias.

use std::collections::VecDeque;

use etendue_kinematics::RobotModel;
use serde::{Deserialize, Serialize};
use vg_core::{DeterministicRng, JointLimitsStep};

/// Conservative limits and physical imperfection parameters for the simulated robot actuator.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct ActuatorLimits {
    /// Fraction of the joint speed limits of the robot that the simulated arm can reach.
    pub velocity_scale: f64,
    /// Fraction of the joint acceleration limits of the robot that the simulated arm can reach.
    pub accel_scale: f64,
    /// Distance that every joint keeps from the ends of its range (rad).
    pub position_margin_rad: f64,
    /// Time constant of the lag with which the joints follow a commanded velocity (s, 0 = none).
    #[serde(default)]
    pub tau_servo_s: f64,
    /// Delay of every command, in simulation steps (0 = none).
    #[serde(default)]
    pub command_delay_steps: usize,
    /// Standard deviation of the random error of the true joint angles in every step (rad).
    #[serde(default)]
    pub repeatability_std_rad: f64,
    /// Constant error of every joint: the true angle minus the angle that the robot reports (rad).
    /// The controller does not know it. Empty: none.
    #[serde(default)]
    pub joint_bias_rad: Vec<f64>,
}

impl Default for ActuatorLimits {
    fn default() -> Self {
        Self {
            velocity_scale: 0.5,
            accel_scale: 0.6,
            position_margin_rad: 0.05,
            tau_servo_s: 0.0,
            command_delay_steps: 0,
            repeatability_std_rad: 0.0,
            joint_bias_rad: Vec::new(),
        }
    }
}

/// Output of one bounded actuator integration step.
#[derive(Clone, Debug)]
pub struct ActuatorStep {
    /// Next encoder-measured joint positions `q` (rad, visible to controller).
    pub q: Vec<f64>,
    /// Next true physical joint positions `true_q` (rad, includes hidden bias & repeatability).
    pub true_q: Vec<f64>,
    /// Next joint velocities `q_dot` (rad/s).
    pub q_dot: Vec<f64>,
    /// Whether any joint hit velocity, acceleration, or position limits.
    pub saturated: bool,
    /// Which limits the joints were at. A joint that was commanded to move exactly as fast as it
    /// may is at its limit, but not saturated.
    pub limits: JointLimitsStep,
    /// Minimum distance to any joint position limit (rad).
    pub min_joint_margin_rad: f64,
}

/// Stateful actuator capturing command FIFO delay, first-order velocity lag,
/// repeatability scatter, and unmodeled true joint bias.
#[derive(Clone, Debug)]
pub struct ActuatorState {
    cmd_fifo: VecDeque<Vec<f64>>,
    filtered_vel: Vec<f64>,
}

impl ActuatorState {
    /// Initialize stateful actuator memory for `dof` joints.
    #[must_use]
    pub fn new(dof: usize) -> Self {
        Self {
            cmd_fifo: VecDeque::new(),
            filtered_vel: vec![0.0; dof],
        }
    }

    /// Advance actuator state over `dt_s` toward `q_dot_cmd`.
    #[allow(clippy::too_many_arguments)]
    pub fn step(
        &mut self,
        model: &RobotModel,
        limits: &ActuatorLimits,
        q: &[f64],
        q_dot: &[f64],
        q_dot_cmd: &[f64],
        dt_s: f64,
        rng: &mut DeterministicRng,
    ) -> ActuatorStep {
        let n = q.len();
        if self.filtered_vel.len() != n {
            self.filtered_vel.resize(n, 0.0);
        }

        // Apply integer-step command FIFO delay when configured.
        let delayed_cmd = if limits.command_delay_steps > 0 {
            self.cmd_fifo.push_back(q_dot_cmd.to_vec());
            if self.cmd_fifo.len() > limits.command_delay_steps {
                self.cmd_fifo.pop_front().expect("non-empty fifo")
            } else {
                vec![0.0; n]
            }
        } else {
            q_dot_cmd.to_vec()
        };

        // Apply first-order velocity lag filter when `tau_servo_s > 0`.
        let effective_cmd: Vec<f64> = if limits.tau_servo_s > 0.0 {
            let alpha = dt_s / (limits.tau_servo_s + dt_s);
            for (f, &c) in self.filtered_vel.iter_mut().zip(&delayed_cmd) {
                *f += alpha * (c - *f);
            }
            self.filtered_vel.clone()
        } else {
            delayed_cmd
        };

        let mut out = KinematicActuator::step(model, limits, q, q_dot, &effective_cmd, dt_s);

        // Apply hidden true physical bias and per-step repeatability jitter solely to `true_q`.
        let active = model.active_joints();
        for i in 0..n {
            let bias = limits.joint_bias_rad.get(i).copied().unwrap_or(0.0);
            let jitter = if limits.repeatability_std_rad > 0.0 {
                rng.normal(0.0, limits.repeatability_std_rad)
            } else {
                0.0
            };
            let phys = (out.q[i] + bias + jitter).clamp(active[i].lower, active[i].upper);
            out.true_q[i] = phys;
        }
        out
    }
}

/// Stateless integration step enforcing the robot's joint bounds.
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
        let mut hit = JointLimitsStep::default();
        let mut saturated = false;
        let mut min_margin = f64::INFINITY;

        for i in 0..n {
            let j = &active[i];
            let v_lim = j.max_velocity * limits.velocity_scale;
            let a_lim = j.max_acceleration * limits.accel_scale;

            let v_clamped = q_dot_cmd[i].clamp(-v_lim, v_lim);
            let too_fast = (v_clamped - q_dot_cmd[i]).abs() > 1e-9;

            let dv_max = a_lim * dt_s;
            let dv = (v_clamped - q_dot[i]).clamp(-dv_max, dv_max);
            let too_sudden = (dv - (v_clamped - q_dot[i])).abs() > 1e-9;
            let mut v = q_dot[i] + dv;
            hit.speed |= too_fast || v.abs() >= v_lim * (1.0 - 1e-6);
            hit.acceleration |= too_sudden;
            saturated |= too_fast || too_sudden;

            let lo = j.lower + limits.position_margin_rad;
            let hi = j.upper - limits.position_margin_rad;
            let mut p = q[i] + v * dt_s;
            if p < lo || p > hi {
                p = if p < lo { lo } else { hi };
                v = 0.0;
                hit.at_position.push(i + 1);
                saturated = true;
            }

            let margin = (p - j.lower).min(j.upper - p);
            min_margin = min_margin.min(margin);
            q_next.push(p);
            qd_next.push(v);
        }

        ActuatorStep {
            true_q: q_next.clone(),
            q: q_next,
            q_dot: qd_next,
            saturated,
            limits: hit,
            min_joint_margin_rad: min_margin,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cell::Cell;
    use crate::workcell::Workcell;

    #[test]
    fn actuator_respects_velocity_and_accel_limits() {
        let cell = Workcell::nominal(Cell::built_in()).unwrap();
        let limits = ActuatorLimits::default();
        let q = cell.home_q().to_vec();
        let q_dot = vec![0.0; 6];
        let cmd = vec![100.0, -100.0, 0.0, 0.0, 0.0, 0.0];
        let step = KinematicActuator::step(cell.robot(), &limits, &q, &q_dot, &cmd, 0.01);
        assert!(step.saturated);
        let a0_lim = cell.robot().active_joints()[0].max_acceleration * limits.accel_scale;
        assert!((step.q_dot[0] - a0_lim * 0.01).abs() < 1e-12);
        assert!((step.q_dot[1] + a0_lim * 0.01).abs() < 1e-12);
    }

    #[test]
    fn each_limit_is_named_and_a_joint_at_its_speed_limit_is_not_saturated() {
        let cell = Workcell::nominal(Cell::built_in()).unwrap();
        let limits = ActuatorLimits::default();
        let joint = &cell.robot().active_joints()[2];
        let v_lim = joint.max_velocity * limits.velocity_scale;
        let step = |q2: f64, v: f64, cmd: f64| {
            let mut q = cell.home_q().to_vec();
            q[2] = q2;
            let (mut q_dot, mut q_dot_cmd) = (vec![0.0; 6], vec![0.0; 6]);
            (q_dot[2], q_dot_cmd[2]) = (v, cmd);
            KinematicActuator::step(cell.robot(), &limits, &q, &q_dot, &q_dot_cmd, 0.01)
        };
        let free = step(0.5, 0.1, 0.1);
        assert_eq!(
            (free.limits, free.saturated),
            (JointLimitsStep::default(), false)
        );
        let cruising = step(0.5, v_lim, v_lim);
        assert!(cruising.limits.speed && !cruising.saturated);
        let too_fast = step(0.5, v_lim, 2.0 * v_lim);
        assert!(too_fast.limits.speed && !too_fast.limits.acceleration && too_fast.saturated);
        let too_sudden = step(0.5, 0.0, 0.5 * v_lim);
        assert!(!too_sudden.limits.speed && too_sudden.limits.acceleration);
        let end = joint.upper - limits.position_margin_rad;
        let held = step(end, 0.1, 0.1);
        assert_eq!(held.limits.at_position, [3]);
        assert!(held.saturated && held.q[2] == end);
    }

    #[test]
    fn stateful_actuator_applies_delay_lag_and_hidden_bias() {
        let cell = Workcell::nominal(Cell::built_in()).unwrap();
        let limits = ActuatorLimits {
            tau_servo_s: 0.04,
            command_delay_steps: 2,
            repeatability_std_rad: 0.0,
            joint_bias_rad: vec![0.01, -0.02, 0.0, 0.0, 0.0, 0.0],
            ..ActuatorLimits::default()
        };
        let mut state = ActuatorState::new(6);
        let mut rng = DeterministicRng::new(5);
        let q = cell.home_q().to_vec();
        let q_dot = vec![0.0; 6];
        let cmd = vec![0.5, 0.0, 0.0, 0.0, 0.0, 0.0];

        // First two steps are delayed (zero output velocity aside from bias on true_q).
        let s0 = state.step(cell.robot(), &limits, &q, &q_dot, &cmd, 0.01, &mut rng);
        assert!(s0.q_dot[0].abs() < 1e-12);
        assert!((s0.true_q[0] - (s0.q[0] + 0.01)).abs() < 1e-12);

        let s1 = state.step(
            cell.robot(),
            &limits,
            &s0.q,
            &s0.q_dot,
            &cmd,
            0.01,
            &mut rng,
        );
        assert!(s1.q_dot[0].abs() < 1e-12);

        // Third step sees delayed & first-order filtered command (ramping up from zero).
        let mut cur = state.step(
            cell.robot(),
            &limits,
            &s1.q,
            &s1.q_dot,
            &cmd,
            0.01,
            &mut rng,
        );
        assert!(cur.q_dot[0] > 0.0 && cur.q_dot[0] <= 0.10 + 1e-12);
        for _ in 0..8 {
            cur = state.step(
                cell.robot(),
                &limits,
                &cur.q,
                &cur.q_dot,
                &cmd,
                0.01,
                &mut rng,
            );
        }
        assert!(cur.q_dot[0] > 0.05 && cur.q_dot[0] < 0.5);
    }
}
