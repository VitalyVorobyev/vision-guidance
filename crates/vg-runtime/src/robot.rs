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

/// Longest time between two robot states that the joint angles are interpolated across (s). Nobody
/// knows what the arm did in between.
///
/// An arm that stops in the middle of such a gap from the usual feed of 45 mm/s is 1.35 mm beside the
/// line between the states. An interface with 10 states per second is the slowest that fits. Its time
/// stamps may be wrong by up to 10 ms.
pub const MAX_STATE_GAP_S: f64 = 0.12;

/// Shortest time over which the speed of the joints is taken (s). Two states whose time stamps are
/// too close, because one waited on its way, would give any speed. Over 20 ms, a stamp that is wrong
/// by 8 ms changes the speed by 40 %: 0.14 mm for a feed of 45 mm/s that is extrapolated by 8 ms. An
/// acceleration of 0.5 m/s2 costs 0.04 mm there, and more over a longer time.
const MIN_SPEED_BASELINE_S: f64 = 0.02;

/// By how much a robot state may be older than the newest one without a fault of the clock (s): one
/// that was overtaken on its way, at 100 states per second or more. It is refused all the same.
const MAX_STATE_DISORDER_S: f64 = 0.01;

/// Tolerance of the comparisons of times (s), far above the rounding of a sum of control steps.
pub(crate) const TIME_EPS_S: f64 = 1e-9;

/// How long the robot states are kept (s): several times the age at which every task refuses a frame.
const HISTORY_S: f64 = 2.5;

/// Whether a state of `t_s` may come after that of `newest_s` without a fault of the clock.
fn is_overtaken(t_s: f64, newest_s: f64) -> bool {
    newest_s - t_s <= MAX_STATE_DISORDER_S + TIME_EPS_S
}

/// Joint angles that the robot reported.
#[derive(Clone, Debug, PartialEq)]
pub struct RobotState {
    /// When the angles were measured (s), by the robot and not when they arrived: a state that waits on
    /// its way would put the arm at the wrong place. The clock of these times is the clock of the
    /// session.
    pub t_s: f64,
    /// Measured angle of every active joint (rad).
    pub q: Vec<f64>,
}

/// What the robot states say about the arm at a time, with how well they know it.
#[derive(Clone, Debug, PartialEq)]
#[non_exhaustive]
pub struct AtTime<T> {
    /// The joint angles or the pose at the time.
    pub value: T,
    /// How long after the newest state the time is (s); 0 if the states cover it. The arm may have
    /// changed its speed since then. A host that can wait asks again after the next state.
    pub extrapolated_s: f64,
    /// Time between the two states around the time (s); 0 at a state and after the newest one. The
    /// value is on the line between them.
    pub gap_s: f64,
}

impl<T> AtTime<T> {
    /// The same for something computed from the value.
    pub(crate) fn map<U>(self, f: impl FnOnce(T) -> U) -> AtTime<U> {
        AtTime {
            value: f(self.value),
            extrapolated_s: self.extrapolated_s,
            gap_s: self.gap_s,
        }
    }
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
    /// and a time before that of the newest state; [`RuntimeError::Overtaken`] if that is at most 10 ms.
    /// The history stays as it was.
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
                let why = format!("its time is {back_ms:.1} ms before the newest one");
                return Err(if is_overtaken(state.t_s, newest.t_s) {
                    RuntimeError::Overtaken(why)
                } else {
                    RuntimeError::RobotState(why)
                });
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
    /// one with its speed, for up to [`MAX_EXTRAPOLATION_S`]. The speed is taken over at least 20 ms.
    ///
    /// # Errors
    /// [`RuntimeError::RobotState`] for a time that is not finite or not covered by the states, between
    /// two states that are more than [`MAX_STATE_GAP_S`] apart, and after the newest state while the
    /// states cover less than 20 ms. To take an arm of unknown speed as standing would be wrong by up
    /// to 7 mm without a word, and the next states bring the answer.
    pub fn at(&self, t_s: f64) -> Result<AtTime<Vec<f64>>> {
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
        let known = |state: &RobotState| AtTime {
            value: state.q.clone(),
            extrapolated_s: 0.0,
            gap_s: 0.0,
        };
        let too_far_apart = |a: &RobotState, b: &RobotState| {
            let gap_s = b.t_s - a.t_s;
            (gap_s > MAX_STATE_GAP_S + TIME_EPS_S).then(|| {
                RuntimeError::RobotState(format!(
                    "none for {:.1} ms around or before the asked time (limit {:.1} ms)",
                    gap_s * 1000.0,
                    MAX_STATE_GAP_S * 1000.0
                ))
            })
        };
        if after_s > TIME_EPS_S {
            let base_s = newest.t_s - MIN_SPEED_BASELINE_S + TIME_EPS_S;
            let after_base = self.states.partition_point(|s| s.t_s <= base_s);
            let Some(base) = after_base.checked_sub(1).map(|i| &self.states[i]) else {
                return refuse(format!(
                    "the speed of the arm is not known yet: the states cover {:.1} ms (at least {:.1} ms)",
                    (newest.t_s - oldest.t_s) * 1000.0,
                    MIN_SPEED_BASELINE_S * 1000.0
                ));
            };
            if let Some(error) = too_far_apart(base, &self.states[after_base]) {
                return Err(error);
            }
            let dt_s = newest.t_s - base.t_s;
            let joints = newest.q.iter().zip(&base.q);
            return Ok(AtTime {
                value: joints
                    .map(|(q1, q0)| q1 + ((q1 - q0) / dt_s) * after_s)
                    .collect(),
                extrapolated_s: after_s,
                gap_s: 0.0,
            });
        }
        // The first state that is not before the asked time.
        let next = self.states.partition_point(|s| s.t_s < t_s);
        let b = self.states.get(next).unwrap_or(newest);
        if next == 0 || b.t_s <= t_s {
            return Ok(known(b));
        }
        let a = &self.states[next - 1];
        if let Some(error) = too_far_apart(a, b) {
            return Err(error);
        }
        let gap_s = b.t_s - a.t_s;
        let alpha = (t_s - a.t_s) / gap_s;
        let joints = a.q.iter().zip(&b.q);
        Ok(AtTime {
            value: joints.map(|(q0, q1)| q0 + alpha * (q1 - q0)).collect(),
            extrapolated_s: 0.0,
            gap_s,
        })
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
        for (t_s, q, extrapolated_s, gap_s) in [
            (1.0, 0.0, 0.0, 0.0),
            (1.04, 0.04, 0.0, 0.1),
            (1.1, 0.1, 0.0, 0.0),
            (1.2, 0.2, 0.1, 0.0),
        ] {
            let found = history.at(t_s).unwrap();
            assert!((found.value[0] - q).abs() < 1e-12, "{t_s} s: {found:?}");
            assert!((found.extrapolated_s - extrapolated_s).abs() < 1e-12);
            assert!((found.gap_s - gap_s).abs() < 1e-12);
        }
    }

    /// 45 mm/s at 125 states per second. The arm is a lever of 1 m, so 1 mrad is 1 mm. One of the last
    /// two states waited on its way, so their time stamps are 0.1 ms apart instead of 8 ms.
    #[test]
    fn two_states_with_nearly_the_same_stamp_do_not_give_the_speed() {
        let at = |t_s: f64| 0.045 * t_s;
        let older_waited = [
            (0.0, at(0.0)),
            (0.008, at(0.008)),
            (0.0239, at(0.016)),
            (0.024, at(0.024)),
        ];
        let newest_came_early = [
            (0.0, at(0.0)),
            (0.016, at(0.016)),
            (0.024, at(0.024)),
            (0.0241, at(0.032)),
        ];
        for (states, limit_mm) in [(older_waited, 0.01), (newest_came_early, 0.5)] {
            let t_s = states[3].0 + 0.008;
            let error_mm = 1e3 * (history(&states).at(t_s).unwrap().value[0] - at(t_s));
            assert!(error_mm.abs() < limit_mm, "{error_mm} mm");
        }
    }

    #[test]
    fn a_time_that_the_states_do_not_cover_has_no_pose() {
        assert!(JointHistory::new(1).at(1.0).is_err());
        let covered = history(&[(1.0, 0.0), (1.1, 0.1)]);
        for t_s in [0.999, 1.1 + MAX_EXTRAPOLATION_S + 1e-6, f64::NAN] {
            assert!(covered.at(t_s).is_err(), "{t_s}");
        }
        // The speed is not known from 19 ms.
        for states in [&[(1.0, 0.0)][..], &[(1.0, 0.0), (1.019, 0.1)]] {
            let history = history(states);
            let newest_s = history.newest().unwrap().t_s;
            assert!(history.at(newest_s).is_ok());
            assert!(history.at(newest_s + 0.001).is_err());
        }
    }

    /// The arm may have stopped in a gap of 300 ms: 3.4 mm beside the line at 45 mm/s.
    #[test]
    fn nobody_knows_what_the_arm_did_in_a_long_gap() {
        let history = history(&[(1.0, 0.0), (1.3, 0.1), (1.31, 0.1)]);
        for t_s in [1.15, 1.32] {
            let error = history.at(t_s).unwrap_err().to_string();
            assert!(error.contains("300.0 ms"), "{error}");
        }
        for t_s in [1.0, 1.3, 1.305] {
            assert!(history.at(t_s).is_ok(), "{t_s}");
        }
    }

    /// Ten states per second, whose stamps are wrong by up to 1 ms to either side.
    #[test]
    fn a_slow_robot_with_some_jitter_has_a_pose_at_every_time() {
        let states: Vec<_> = (0..20)
            .map(|i| {
                let jitter_s = if i % 2 == 0 { 0.001 } else { -0.001 };
                (f64::from(i) * 0.1 + jitter_s, 0.0)
            })
            .collect();
        let history = history(&states);
        for i in 1..190 {
            let t_s = f64::from(i) * 0.01;
            assert!(history.at(t_s).is_ok(), "{t_s} s");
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
        assert!((history.at(1.05).unwrap().value[0] - 0.06).abs() < 1e-12);
    }

    #[test]
    fn old_states_go_and_two_stay() {
        let mut history = history(&[(0.0, 0.0), (0.1, 0.1), (1.0, 1.0)]);
        assert!(history.at(0.05).is_ok());
        history.push(state(2.7, 2.7)).unwrap();
        assert!(history.at(0.05).is_err());
        history.push(state(10.0, 10.0)).unwrap();
        assert_eq!(history.states.len(), 2);
    }
}
