//! Where the arm was at a given time, and what it gets to do.

use std::collections::VecDeque;

use vg_core::RobotCommand;

use crate::error::{Result, RuntimeError};

/// Longest time after the newest robot state for which the joint angles are still extrapolated, and
/// largest age of the state that a command is computed from (s).
///
/// It covers the exposures that come after the last state of a slow robot interface, and a camera
/// clock that is ahead by [`vg_control::MAX_CAPTURE_LEAD_S`]. At the usual feed of 45 mm/s the arm
/// moves 7 mm in this time.
pub const MAX_EXTRAPOLATION_S: f64 = 0.15;

/// Tolerance of the comparisons of times (s), far above the rounding of a sum of control steps.
pub(crate) const TIME_EPS_S: f64 = 1e-9;

/// How long the robot states are kept (s): several times the age at which every task refuses a frame.
const HISTORY_S: f64 = 2.5;

/// Joint angles that the robot reported.
#[derive(Clone, Debug, PartialEq)]
pub struct RobotState {
    /// When the angles were measured (s). The clock of these times is the clock of the session.
    pub t_s: f64,
    /// Measured angle of every active joint (rad).
    pub q: Vec<f64>,
}

/// The recent robot states, to look up the pose of the arm at the time of an exposure.
#[derive(Clone, Debug)]
pub struct JointHistory {
    dof: usize,
    states: VecDeque<RobotState>,
}

impl JointHistory {
    /// An empty history of a robot with `dof` active joints.
    #[must_use]
    pub const fn new(dof: usize) -> Self {
        Self {
            dof,
            states: VecDeque::new(),
        }
    }

    /// Add a state. One with the time of the newest state replaces it.
    ///
    /// # Errors
    /// [`RuntimeError::RobotState`] for a wrong number of joints, a value or time that is not finite,
    /// and a time before that of the newest state. The history stays as it was.
    pub fn push(&mut self, state: RobotState) -> Result<()> {
        let refuse = |why: String| Err(RuntimeError::RobotState(why));
        if state.q.len() != self.dof {
            let n = state.q.len();
            return refuse(format!(
                "{n} joint angles for a robot with {} joints",
                self.dof
            ));
        }
        if let Some(i) = state.q.iter().position(|q| !q.is_finite()) {
            return refuse(format!("the angle of joint {} is {}", i + 1, state.q[i]));
        }
        if !state.t_s.is_finite() {
            return refuse(format!("its time is {}", state.t_s));
        }
        if let Some(newest) = self.states.back() {
            if state.t_s < newest.t_s {
                let back_ms = (newest.t_s - state.t_s) * 1000.0;
                return refuse(format!("its time is {back_ms:.1} ms before the newest one"));
            }
            if state.t_s == newest.t_s {
                self.states.pop_back();
            }
        }
        // Two states stay, so that the speed of the joints is known.
        while self.states.len() > 1 && state.t_s - self.states[1].t_s > HISTORY_S {
            self.states.pop_front();
        }
        self.states.push_back(state);
        Ok(())
    }

    /// The newest state.
    #[must_use]
    pub fn newest(&self) -> Option<&RobotState> {
        self.states.back()
    }

    /// Joint angles at `t_s` (rad): on the line between the two states around it, and after the newest
    /// one on the line through the last two, for up to [`MAX_EXTRAPOLATION_S`]. With one state, the
    /// arm counts as standing still after it.
    ///
    /// # Errors
    /// [`RuntimeError::RobotState`] for a time that is not finite or not covered by the states.
    pub fn at(&self, t_s: f64) -> Result<Vec<f64>> {
        let refuse = |why: String| Err(RuntimeError::RobotState(why));
        let (Some(oldest), Some(newest)) = (self.states.front(), self.states.back()) else {
            return refuse("none has arrived yet".to_owned());
        };
        if !t_s.is_finite() {
            return refuse(format!("there is no pose at the time {t_s}"));
        }
        if t_s < oldest.t_s {
            let ms = (oldest.t_s - t_s) * 1000.0;
            return refuse(format!("the oldest one is {ms:.1} ms after the asked time"));
        }
        let after_s = t_s - newest.t_s;
        if after_s > MAX_EXTRAPOLATION_S + TIME_EPS_S {
            return refuse(format!(
                "the newest one is {:.1} ms before the asked time (limit {:.1} ms)",
                after_s * 1000.0,
                MAX_EXTRAPOLATION_S * 1000.0
            ));
        }
        // The first state that is not before the asked time.
        let next = self.states.partition_point(|s| s.t_s < t_s);
        if after_s >= 0.0 {
            let before = self.states.len().checked_sub(2).map(|i| &self.states[i]);
            let Some(before) = before.filter(|_| after_s > 0.0) else {
                return Ok(newest.q.clone());
            };
            let dt_s = (newest.t_s - before.t_s).max(1e-6);
            return Ok(newest
                .q
                .iter()
                .zip(&before.q)
                .map(|(q1, q0)| q1 + ((q1 - q0) / dt_s) * after_s)
                .collect());
        }
        if next == 0 {
            return Ok(oldest.q.clone());
        }
        let (a, b) = (&self.states[next - 1], &self.states[next]);
        let alpha = ((t_s - a.t_s) / (b.t_s - a.t_s).max(1e-9)).clamp(0.0, 1.0);
        Ok(a.q
            .iter()
            .zip(&b.q)
            .map(|(q0, q1)| q0 + alpha * (q1 - q0))
            .collect())
    }

    /// Forget every state.
    pub fn clear(&mut self) {
        self.states.clear();
    }
}

/// A command and the time for which it holds.
#[derive(Clone, Debug)]
#[non_exhaustive]
pub struct GuideCommand {
    /// Time for which the command was computed: the argument of the call (s).
    pub issued_at_s: f64,
    /// End of the validity (s). Without a newer command the host must stop the arm then. A call that
    /// ends with an error does not move this time.
    pub valid_until_s: f64,
    /// Joint velocities with their status and the reason of a hold or a stop.
    pub command: RobotCommand,
}

#[cfg(test)]
mod tests {
    use super::*;

    fn state(t_s: f64, q: f64) -> RobotState {
        RobotState { t_s, q: vec![q] }
    }

    fn history(states: &[(f64, f64)]) -> JointHistory {
        let mut history = JointHistory::new(1);
        for &(t_s, q) in states {
            history.push(state(t_s, q)).unwrap();
        }
        history
    }

    /// 1 rad/s between 1.00 s and 1.10 s.
    #[test]
    fn the_pose_is_that_of_the_exposure_and_not_of_the_newest_state() {
        let history = history(&[(1.0, 0.0), (1.1, 0.1)]);
        for (t_s, expected) in [(1.0, 0.0), (1.04, 0.04), (1.1, 0.1), (1.2, 0.2)] {
            let q = history.at(t_s).unwrap()[0];
            assert!((q - expected).abs() < 1e-12, "{t_s} s: {q} rad");
        }
    }

    #[test]
    fn a_time_that_the_states_do_not_cover_has_no_pose() {
        assert!(JointHistory::new(1).at(1.0).is_err());
        let history = history(&[(1.0, 0.0), (1.1, 0.1)]);
        for t_s in [0.999, 1.1 + MAX_EXTRAPOLATION_S + 1e-6, f64::NAN] {
            assert!(history.at(t_s).is_err(), "{t_s}");
        }
    }

    #[test]
    fn a_refused_state_changes_nothing() {
        let mut history = history(&[(1.0, 0.0), (1.1, 0.1)]);
        for bad in [
            state(1.2, f64::NAN),
            state(f64::NAN, 0.2),
            state(1.05, 0.2),
            RobotState {
                t_s: 1.2,
                q: vec![0.2; 2],
            },
        ] {
            assert!(history.push(bad).is_err());
        }
        assert_eq!(history.newest(), Some(&state(1.1, 0.1)));
        // The same time again: the robot corrected itself.
        history.push(state(1.1, 0.12)).unwrap();
        assert_eq!(history.at(1.05).unwrap(), [0.06]);
    }

    #[test]
    fn old_states_go_and_two_stay() {
        let mut history = history(&[(0.0, 0.0), (1.0, 1.0), (3.0, 3.0)]);
        assert!(history.at(0.5).is_ok());
        history.push(state(10.0, 10.0)).unwrap();
        assert!(history.at(2.9).is_err());
        assert!((history.at(9.9).unwrap()[0] - 9.9).abs() < 1e-12);
    }
}
