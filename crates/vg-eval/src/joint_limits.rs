//! What the joint limits of the simulated robot did to a run, and the failure that follows.

use vg_core::{JointAtLimit, JointLimitsStep, JointLimitsSummary, RunSummary, StepRecord};

/// The joint limits over a run with control steps of `dt_s`. `None` if no simulated robot made the
/// steps, or if one of them does not tell which limit it was at.
pub(crate) fn joint_limits(steps: &[StepRecord], dt_s: f64) -> Option<JointLimitsSummary> {
    let known = |s: &StepRecord| {
        s.min_joint_margin_rad.is_some() && (s.joint_limits.is_some() || !s.actuator_saturated)
    };
    if steps.is_empty() || !steps.iter().all(known) {
        return None;
    }
    let hits: Vec<&JointLimitsStep> = steps
        .iter()
        .filter_map(|s| s.joint_limits.as_ref())
        .collect();
    let count = |of: &dyn Fn(&JointLimitsStep) -> bool| hits.iter().filter(|h| of(h)).count();
    let share = |n: usize| n as f64 / steps.len() as f64;
    let joints = hits.iter().flat_map(|h| &h.at_position).max();
    let at_position = (1..=joints.copied().unwrap_or(0))
        .map(|joint| (joint, count(&|h| h.at_position.contains(&joint))))
        .filter(|&(_, steps)| steps > 0)
        .map(|(joint, steps)| JointAtLimit {
            joint,
            time_s: steps as f64 * dt_s,
        })
        .collect();
    Some(JointLimitsSummary {
        at_position,
        steps_at_speed_limit_frac: share(count(&|h| h.speed)),
        steps_at_acceleration_limit_frac: share(count(&|h| h.acceleration)),
    })
}

/// Whether the simulator held a joint of the run at its position limit, so that the motion was not
/// the commanded one. A study that judges runs by their errors has to ask this too.
#[must_use]
pub fn joint_was_held(summary: &RunSummary) -> bool {
    joint_limit_failure(summary.joint_limits.as_ref()).is_some()
}

/// Why a run with a joint at its position limit fails.
pub(crate) fn joint_limit_failure(limits: Option<&JointLimitsSummary>) -> Option<String> {
    let joints = &limits?.at_position;
    let stood = |j: &JointAtLimit| format!("joint {} for {:.2} s", j.joint, j.time_s);
    let list: Vec<String> = joints.iter().map(stood).collect();
    (!list.is_empty()).then(|| {
        format!(
            "at the position limit of the simulation: {}. The simulator holds a joint there, so \
             the motion is not the one that was commanded",
            list.join(", ")
        )
    })
}

/// Fail a run for further `reasons`. The one of [`joint_limit_failure`] stays the last, because
/// it says how the run came to the others.
pub(crate) fn add_failures(summary: &mut RunSummary, reasons: impl IntoIterator<Item = String>) {
    let joint = joint_limit_failure(summary.joint_limits.as_ref());
    let all = &mut summary.failure_reasons;
    all.retain(|r| Some(r) != joint.as_ref());
    for reason in reasons {
        if !all.contains(&reason) && Some(&reason) != joint.as_ref() {
            all.push(reason);
        }
    }
    all.extend(joint);
    summary.success = all.is_empty();
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::scenarios::{AcceptanceGate, ScenarioConfig, ScenarioId};
    use crate::{run_scenario, summarize_run};

    /// A robot that is pushed against a limit for one control step does not move as commanded.
    #[test]
    fn one_step_at_the_position_limit_fails_a_run_and_comes_last() {
        let mut cfg = ScenarioConfig::preset(ScenarioId::E0LineFollowDisturbance);
        cfg.duration_s = 0.2;
        let mut steps = run_scenario(&cfg).unwrap().steps;
        let free = summarize_run(&steps, 0.0, &AcceptanceGate::NONE);
        assert!(free.success, "{:?}", free.failure_reasons);
        assert_eq!(free.joint_limits.unwrap().at_position, []);

        steps[4].actuator_saturated = true;
        steps[4].joint_limits = Some(JointLimitsStep {
            at_position: vec![3],
            ..JointLimitsStep::default()
        });
        let mut held = summarize_run(&steps, 0.0, &AcceptanceGate::NONE);
        let at_position = &held.joint_limits.as_ref().unwrap().at_position;
        assert_eq!(at_position.len(), 1);
        assert_eq!(at_position[0].joint, 3);
        assert!((at_position[0].time_s - 0.01).abs() < 1e-9);
        assert!(!held.success);
        assert!(held.failure_reasons[0].contains("joint 3 for 0.01 s"));

        add_failures(&mut held, ["too far".to_owned()]);
        assert_eq!(held.failure_reasons.len(), 2);
        assert_eq!(held.failure_reasons[0], "too far");
    }

    #[test]
    fn the_limits_of_speed_and_acceleration_are_counted_apart_and_fail_nothing() {
        let mut cfg = ScenarioConfig::preset(ScenarioId::E0LineFollowDisturbance);
        cfg.duration_s = 0.2;
        let mut steps = run_scenario(&cfg).unwrap().steps;
        for (i, step) in steps.iter_mut().enumerate() {
            step.actuator_saturated = i % 2 == 0;
            step.joint_limits = step.actuator_saturated.then(|| JointLimitsStep {
                speed: true,
                acceleration: i % 4 == 0,
                ..JointLimitsStep::default()
            });
        }
        let summary = summarize_run(&steps, 0.0, &AcceptanceGate::NONE);
        let limits = summary.joint_limits.unwrap();
        assert_eq!(limits.steps_at_speed_limit_frac, 0.5);
        assert_eq!(limits.steps_at_acceleration_limit_frac, 0.25);
        assert!(summary.success);
        steps[0].joint_limits = None;
        let unknown = summarize_run(&steps, 0.0, &AcceptanceGate::NONE);
        assert_eq!(unknown.joint_limits, None, "at a limit, but not at which");
        steps[0].actuator_saturated = false;
        steps[0].min_joint_margin_rad = None;
        let replay = summarize_run(&steps, 0.0, &AcceptanceGate::NONE);
        assert_eq!(replay.joint_limits, None, "no joint moved");
    }
}
