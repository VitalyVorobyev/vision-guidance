//! When a run that loses its view has to stop, and how far the tool may move until then.
//!
//! Everything here follows from the configuration: which camera frames the scenario takes away,
//! when the controller can know it, and the limits of its own safety settings.

use vg_control::{GuidanceLawKind, SafetyConfig};
use vg_core::StopCause;
use vg_core::frames::m_to_mm;
use vg_sim::ObjectMotion;

use super::catalog::ScenarioEventKind;
use super::config::{LaserSensorMode, ScenarioConfig};
use crate::runner::{RunnerKind, runner_kind};

/// Deceleration of the tool (m/s²) when every joint brakes with its full acceleration: 5 rad/s²,
/// the limit in the robot files, at a distance of 0.3 m from the axis.
const TOOL_BRAKING_M_S2: f64 = 1.5;

/// The loss of the view that has to stop the robot.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct StopEvent {
    /// Exposure time (s) of the first frame without a view. 0 when the view is bad from the start.
    pub lost_s: f64,
    /// Earliest and latest time of the stop (s).
    pub stop_window_s: [f64; 2],
    /// Longest way of the tool from the loss to standstill (mm). Absent for a task without a
    /// commanded speed and for a part that moves.
    pub max_travel_mm: Option<f64>,
}

/// Consecutive frames without a view.
struct Loss {
    last_seen_s: Option<f64>,
    first_lost_s: f64,
    seen_again_s: Option<f64>,
}

/// How a controller treats the age of its last frame.
struct Watch {
    safety: SafetyConfig,
    /// How long the delay filter bridges a lost frame, from the exposure of the last good one (s).
    bridges_s: Option<f64>,
}

/// First control step at or after `t_s`.
fn step_at(t_s: f64, dt_s: f64) -> f64 {
    (t_s / dt_s - 1e-6).ceil().max(0.0)
}

/// First control step after `t_s`.
fn step_after(t_s: f64, dt_s: f64) -> f64 {
    (t_s / dt_s + 1e-6).floor() + 1.0
}

impl Watch {
    /// Control step in which the controller first has no usable observation, when frames arrive
    /// `delay_s` after their exposure. The monitor counts `max_dropout_s` from there.
    fn first_unusable_step(&self, loss: &Loss, delay_s: f64, dt_s: f64) -> f64 {
        let Some(seen_s) = loss.last_seen_s else {
            return 0.0;
        };
        let lost = step_at(loss.first_lost_s + delay_s, dt_s);
        let stale = step_after(seen_s + self.safety.max_stale_s, dt_s);
        match self.bridges_s {
            // A frame that is too old stops the robot also with the filter; one that is reported
            // as lost does not, until the filter gives up.
            Some(bridges_s) if lost <= stale => step_after(seen_s + bridges_s, dt_s).max(lost),
            _ => lost.min(stale),
        }
    }

    /// Control step from which on the controller no longer moves the robot. Usually the first
    /// without a usable observation. With the filter, a robot that holds because its last frame is
    /// too old moves again when the next frame is reported as lost, until the filter gives up.
    fn standstill_step(&self, loss: &Loss, delay_s: f64, dt_s: f64) -> f64 {
        let unusable = self.first_unusable_step(loss, delay_s, dt_s);
        match (self.bridges_s, loss.last_seen_s) {
            (Some(bridges_s), Some(seen_s)) => {
                let given_up = step_after(seen_s + bridges_s, dt_s);
                let lost = step_at(loss.first_lost_s + delay_s, dt_s);
                if lost < given_up {
                    unusable.max(given_up)
                } else {
                    unusable
                }
            }
            _ => unusable,
        }
    }
}

impl ScenarioConfig {
    /// The loss of the view that has to stop the robot, for a gate that expects a stop because of
    /// lost observations. The error is a sentence that says why neither the time of the stop nor
    /// the path before it can be judged.
    #[must_use]
    pub fn stop_event(&self) -> Option<Result<StopEvent, &'static str>> {
        (self.gate.expect_stopped == Some(StopCause::ObservationLost)).then(|| self.find_event())
    }

    fn find_event(&self) -> Result<StopEvent, &'static str> {
        let timing = &self.timing;
        if timing.random_dropout_prob > 0.0 || timing.burst_drop.is_some() {
            return Err("The time of the stop is not judged: frames are also lost at random.");
        }
        if timing.clock_offset_s != 0.0 || timing.clock_drift_ppm != 0.0 {
            return Err("The time of the stop is not judged: the clock of the camera is wrong.");
        }
        let watch = self.watch().ok_or(
            "The time of the stop is not judged: this controller has other rules for a lost view \
             than the safety monitor.",
        )?;
        let delays_s = self.frame_delay_s();
        let safety = &watch.safety;
        if delays_s[1] > safety.max_stale_s - safety.stale_clear_margin_s
            || delays_s[1] - delays_s[0] >= self.camera_period_s()
        {
            return Err(
                "The time of the stop is not judged: the frames arrive too late or out of order.",
            );
        }
        // Between two good frames the robot then waits longer than it may.
        if delays_s[1] + self.camera_period_s() >= safety.max_stale_s + safety.max_dropout_s {
            return Err(
                "The time of the stop is not judged: the camera is so slow that the robot stops \
                 between two images.",
            );
        }

        let dt_s = self.dt_s;
        let wait_steps = step_at(safety.max_dropout_s, dt_s);
        for loss in self.losses() {
            let unusable = delays_s.map(|d| watch.first_unusable_step(&loss, d, dt_s));
            let first = unusable[0].min(unusable[1]);
            let last = unusable[0].max(unusable[1]);
            if let Some(again_s) = loss.seen_again_s {
                if step_at(again_s + delays_s[1], dt_s) <= first + wait_steps {
                    continue;
                }
                if step_at(again_s + delays_s[0], dt_s) <= last + wait_steps {
                    return Err(
                        "The time of the stop is not judged: the view returns at about the same \
                         time.",
                    );
                }
            }
            let moving = delays_s.map(|d| watch.standstill_step(&loss, d, dt_s));
            let blind_s = (moving[0].max(moving[1]) * dt_s - loss.first_lost_s).max(0.0);
            return Ok(StopEvent {
                lost_s: loss.first_lost_s,
                stop_window_s: [
                    (first + wait_steps) * dt_s,
                    (last + wait_steps + 1.0) * dt_s,
                ],
                max_travel_mm: self.commanded_speed_m_s().map(|v| {
                    let act = &self.actuator;
                    let steps = 1.0 + act.command_delay_steps as f64;
                    let braking_m = v * v / (2.0 * TOOL_BRAKING_M_S2 * act.accel_scale);
                    m_to_mm(v * (blind_s + steps * dt_s + act.tau_servo_s) + braking_m)
                }),
            });
        }
        Err(
            "The time of the stop is not judged: the scenario does not take the view away for long \
             enough to stop the robot.",
        )
    }

    fn camera_period_s(&self) -> f64 {
        1.0 / self.timing.camera_fps.max(1.0)
    }

    /// Shortest and longest time from the exposure of a frame to its arrival (s).
    fn frame_delay_s(&self) -> [f64; 2] {
        let t = &self.timing;
        let (fixed_s, mean_s, jitter_s) =
            t.pipeline_latency
                .map_or((0.0, t.delay_s, t.jitter_s), |p| {
                    let fixed_s = p.exposure_s.max(0.0)
                        + p.readout_transfer_s.max(0.0)
                        + p.transport_s.max(0.0);
                    (fixed_s, p.inference_mean_s, p.inference_jitter_s)
                });
        [mean_s - jitter_s, mean_s + jitter_s].map(|s| fixed_s + s.max(0.0))
    }

    /// The settings of the controller that runs, when the safety monitor alone decides about a lost
    /// view.
    fn watch(&self) -> Option<Watch> {
        let plain = |safety| Watch {
            safety,
            bridges_s: None,
        };
        let law = |kind| match kind {
            GuidanceLawKind::Pbvs => Some(plain(self.pbvs.safety)),
            GuidanceLawKind::Ibvs => Some(plain(self.ibvs.safety)),
            GuidanceLawKind::LookThenMove | GuidanceLawKind::Hybrid25d => None,
        };
        match runner_kind(self) {
            RunnerKind::Analytical | RunnerKind::Image => match self.controller.guidance_law() {
                Some(kind) => law(kind),
                None => {
                    let c = &self.contour;
                    Some(Watch {
                        safety: c.safety,
                        bridges_s: c
                            .use_delay_filter
                            .then(|| c.delay_filter.max_predict_s.max(c.safety.max_stale_s)),
                    })
                }
            },
            RunnerKind::Laser => {
                let searches = self.laser.control.search_enabled
                    || self.laser.sensor_mode == LaserSensorMode::OverheadGuided;
                (!searches).then(|| plain(self.contour.safety))
            }
            RunnerKind::PoseReach => self
                .pose_reach
                .as_ref()
                .filter(|spec| !spec.estimator_applied())
                .and_then(|spec| law(spec.law)),
            RunnerKind::ObjectFollow => None,
        }
    }

    /// Commanded speed (m/s) along the path of a part that stands still.
    fn commanded_speed_m_s(&self) -> Option<f64> {
        let speed_m_s = match runner_kind(self) {
            RunnerKind::Analytical | RunnerKind::Image
                if self.controller.guidance_law().is_none() =>
            {
                self.contour.nominal_speed_m_s
            }
            RunnerKind::Laser if self.laser.control.adaptive_speed_enabled => {
                self.laser.control.max_speed_m_s
            }
            RunnerKind::Laser => self.laser.control.nominal_speed_m_s,
            _ => return None,
        };
        (self.object_motion == ObjectMotion::Static).then_some(speed_m_s)
    }

    /// Every loss of the view, in order. Only frames count: a gap between two frames hides nothing,
    /// and two gaps with no frame between them are one.
    fn losses(&self) -> Vec<Loss> {
        if self.gate.view_lost_from_start {
            return vec![Loss {
                last_seen_s: None,
                first_lost_s: 0.0,
                seen_again_s: None,
            }];
        }
        let gaps: Vec<[f64; 2]> = self
            .scheduled_events()
            .iter()
            .filter(|e| e.kind == ScenarioEventKind::Dropout)
            .map(|e| [e.t_start_s, e.t_end_s.unwrap_or(self.duration_s)])
            .collect();
        let mut losses: Vec<Loss> = Vec::new();
        let (mut last_seen_s, mut lost) = (None, false);
        for t_s in self.capture_times_s() {
            if gaps.iter().any(|&[a, b]| t_s >= a && t_s <= b) {
                if !lost {
                    losses.push(Loss {
                        last_seen_s,
                        first_lost_s: t_s,
                        seen_again_s: None,
                    });
                }
                lost = true;
            } else {
                if lost && let Some(loss) = losses.last_mut() {
                    loss.seen_again_s = Some(t_s);
                }
                (last_seen_s, lost) = (Some(t_s), false);
            }
        }
        losses
    }

    /// Exposure times of the guiding camera (s): the first control step at or after each period.
    fn capture_times_s(&self) -> Vec<f64> {
        let n_steps = (self.duration_s / self.dt_s).round().max(1.0) as usize;
        let mut next_s = 0.0;
        (0..n_steps)
            .map(|i| i as f64 * self.dt_s)
            .filter(|t_s| {
                let due = t_s + 1e-12 >= next_s;
                if due {
                    next_s += self.camera_period_s();
                }
                due
            })
            .collect()
    }
}

#[cfg(test)]
mod tests {
    use vg_core::{ControllerStatus, DeterministicRng, ExperimentLog};
    use vg_sim::TimingPerturbations;

    use super::super::{AcceptanceGate, ControllerMode, ScenarioId};
    use super::*;
    use crate::metrics::summarize_scenario;
    use crate::run_scenario;

    fn lost_view(windows: &[(f64, f64)]) -> ScenarioConfig {
        let mut cfg = ScenarioConfig::preset(ScenarioId::E0LostObservationStop);
        cfg.duration_s = 4.0;
        cfg.gate = AcceptanceGate {
            expect_stopped: Some(StopCause::ObservationLost),
            ..AcceptanceGate::NONE
        };
        cfg.timing.dropout_windows = windows.to_vec();
        cfg
    }

    fn judged(cfg: &ScenarioConfig) -> StopEvent {
        cfg.stop_event().unwrap().unwrap()
    }

    fn stop_s(log: &ExperimentLog) -> f64 {
        let stopped = |s: &&vg_core::StepRecord| s.command.status == ControllerStatus::Stopped;
        log.steps.iter().find(stopped).expect("a stop").sim_time_s
    }

    /// The run passes as it is, and fails when its monitor waits three steps longer than the
    /// configuration says.
    fn assert_exact(cfg: &ScenarioConfig, what: &str) {
        let log = run_scenario(cfg).unwrap();
        assert!(
            log.summary.success && log.summary.stop_not_judged.is_none(),
            "{what}: {:?} {:?} {:?} {:?}",
            log.summary.failure_reasons,
            log.summary.stop_not_judged,
            judged(cfg),
            cfg.timing
        );
        let mut slow = cfg.clone();
        for safety in [&mut slow.contour.safety, &mut slow.pbvs.safety] {
            safety.max_dropout_s += 3.0 * cfg.dt_s;
        }
        let late = run_scenario(&slow).unwrap();
        let late = summarize_scenario(&late.steps, 1.0, cfg);
        assert!(!late.success, "{what}: a stop three steps too late passes");
    }

    /// The window and the travel limit are derived a second time here, from the configuration, so
    /// they have to agree with the runs over the whole range of cameras, delays and limits.
    #[test]
    fn a_correct_run_passes_with_any_camera_and_a_slow_monitor_does_not() {
        let mut rng = DeterministicRng::new(96);
        let mut n = 0;
        for i in 0..400 {
            let start_s = rng.uniform_range(0.3, 1.2);
            let mut cfg = lost_view(&[(start_s, 4.0)]);
            cfg.dt_s = [0.01, 0.005, 0.02][i % 3];
            cfg.timing.camera_fps = rng.uniform_range(3.0, 60.0);
            cfg.timing.delay_s = [0.0, rng.uniform_range(0.0, 0.2)][i % 2];
            let safety = &mut cfg.contour.safety;
            safety.max_dropout_s = rng.uniform_range(0.2, 1.0);
            safety.max_stale_s = rng.uniform_range(0.1, 0.4);
            cfg.contour.use_delay_filter = i % 4 == 0;
            cfg.contour.delay_filter.max_predict_s = rng.uniform_range(0.05, 0.5);
            cfg.contour.nominal_speed_m_s = rng.uniform_range(0.01, 0.08);
            cfg.actuator.accel_scale = rng.uniform_range(0.3, 1.0);
            cfg.actuator.tau_servo_s = [0.0, rng.uniform_range(0.0, 0.05)][i % 2];
            cfg.actuator.command_delay_steps = i % 3;
            if cfg.stop_event().unwrap().is_err() {
                continue;
            }
            assert_exact(&cfg, &format!("case {i}"));
            n += 1;
        }
        assert!(n > 250, "only {n} of 400 cases are judged");
    }

    #[test]
    fn jitter_widens_the_window_and_the_stop_stays_in_it() {
        let mut cfg = lost_view(&[(0.8, 4.0)]);
        cfg.timing.delay_s = 0.05;
        cfg.timing.jitter_s = 0.015;
        let [from_s, to_s] = judged(&cfg).stop_window_s;
        assert!(((to_s - from_s) - 0.04).abs() < 1e-9, "{from_s} {to_s}");
        for seed in 0..30 {
            cfg.seed = seed;
            let s = run_scenario(&cfg).unwrap().summary;
            assert!(s.success, "seed {seed}: {:?}", s.failure_reasons);
        }
    }

    /// The camera takes 25 images/s, so one is due every 0.04 s.
    #[test]
    fn only_the_frames_that_are_missing_count() {
        for (what, windows, lost_s) in [
            ("two gaps that touch", &[(0.8, 1.2), (1.2, 4.0)][..], 0.8),
            (
                "no frame between the gaps",
                &[(0.8, 1.21), (1.23, 4.0)],
                0.8,
            ),
            ("a gap between two frames", &[(0.41, 0.43), (0.8, 4.0)], 0.8),
            (
                "a gap that the robot survives",
                &[(0.4, 0.6), (0.8, 4.0)],
                0.8,
            ),
            ("a frame between the gaps", &[(0.4, 0.75), (0.79, 4.0)], 0.8),
            ("a second long gap", &[(0.8, 1.6), (2.0, 4.0)], 0.8),
            ("any order", &[(1.9, 4.0), (0.8, 1.7)], 0.8),
        ] {
            let cfg = lost_view(windows);
            assert!((judged(&cfg).lost_s - lost_s).abs() < 1e-9, "{what}");
            assert_exact(&cfg, what);
        }
    }

    /// 3.3 images/s: the last frame is already too old before the next one is missing.
    #[test]
    fn a_slow_camera_stops_the_robot_early_and_that_is_right() {
        let mut cfg = lost_view(&[(0.9, 4.0)]);
        cfg.timing.camera_fps = 3.3;
        assert_exact(&cfg, "slow camera");
        let since_loss_s = stop_s(&run_scenario(&cfg).unwrap()) - 0.9;
        assert!((since_loss_s - 0.47).abs() < 0.011, "{since_loss_s}");
    }

    #[test]
    fn the_filter_and_the_age_limit_count_from_the_same_frame() {
        let mut cfg = lost_view(&[(0.8, 4.0)]);
        cfg.contour.use_delay_filter = true;
        // The last good frame is from 0.76 s; the filter bridges at least the age limit of 0.25 s.
        for (max_predict_s, stop) in [(0.1, 1.52), (0.25, 1.52), (0.4, 1.67)] {
            cfg.contour.delay_filter.max_predict_s = max_predict_s;
            let [from_s, _] = judged(&cfg).stop_window_s;
            assert!((from_s - stop).abs() < 1e-9, "{max_predict_s}: {from_s}");
            assert_exact(&cfg, "filter");
        }
    }

    #[test]
    fn a_set_point_law_is_judged_by_its_own_limits() {
        let mut cfg = lost_view(&[(0.2, 3.0)]);
        cfg.controller = ControllerMode::Pbvs;
        cfg.pbvs.safety.max_dropout_s = 0.9;
        let event = judged(&cfg);
        assert!((event.stop_window_s[0] - 1.1).abs() < 1e-9, "{event:?}");
        assert_eq!(event.max_travel_mm, None);
        assert_exact(&cfg, "PBVS");
    }

    /// What the configuration does not determine is said and not failed. The reason of the stop
    /// is judged all the same.
    #[test]
    fn an_unknown_time_is_not_a_failure() {
        type Change = fn(&mut TimingPerturbations);
        let changes: [(&str, Change); 5] = [
            ("at random", |t| t.random_dropout_prob = 0.1),
            ("clock", |t| t.clock_offset_s = -0.02),
            ("too late", |t| t.delay_s = 0.24),
            ("so slow", |t| t.camera_fps = 1.2),
            ("long enough", |t| t.dropout_windows = vec![(0.8, 1.0)]),
        ];
        for (named, change) in changes {
            let mut cfg = lost_view(&[(0.8, 4.0)]);
            cfg.gate.max_cross_track_before_event_mm = Some(1.6);
            change(&mut cfg.timing);
            let log = run_scenario(&cfg).unwrap();
            let summary = |cause| {
                let mut steps = log.steps[..100].to_vec();
                let last = steps.last_mut().unwrap();
                last.command.status = ControllerStatus::Stopped;
                last.command.stop_cause = Some(cause);
                for s in steps.iter_mut().rev().skip(1) {
                    s.command.status = ControllerStatus::Tracking;
                    s.command.stop_cause = None;
                }
                summarize_scenario(&steps, 1.0, &cfg)
            };
            let right = summary(StopCause::ObservationLost);
            assert!(right.success, "{named}: {:?}", right.failure_reasons);
            let why = right.stop_not_judged.unwrap();
            assert!(why.contains("not judged") && why.contains(named), "{why}");
            assert!(!summary(StopCause::ClockFault).success, "{named}");
        }
    }

    /// The scene hides the edge from the first frame on, so a robot that follows something for a
    /// while and then stops has followed a false edge.
    #[test]
    fn a_view_that_is_bad_from_the_start_stops_the_robot_at_once() {
        for id in [
            ScenarioId::E4PhotometricMetallicGlare,
            ScenarioId::E5GrazingRayGuard,
        ] {
            let cfg = ScenarioConfig::preset(id);
            let event = judged(&cfg);
            assert_eq!(event.lost_s, 0.0);
            assert!((event.stop_window_s[0] - 0.5).abs() < 1e-9, "{event:?}");
            let log = crate::golden::ScenarioRun::run(vg_sim::Cell::built_in(), &cfg).unwrap();
            assert!(log.log().summary.success, "{id:?}");
            let mut steps = log.log().steps.clone();
            for s in steps.iter_mut().filter(|s| s.sim_time_s < 1.5) {
                s.command.status = ControllerStatus::Tracking;
                s.command.stop_cause = None;
            }
            let summary = summarize_scenario(&steps, 1.0, &cfg);
            assert!(!summary.success, "{id:?}: a stop after a false edge passes");
        }
    }
}
