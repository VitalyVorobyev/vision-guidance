//! When a run that loses its view has to stop, and how far the tool may move until then.
//!
//! Everything here follows from the configuration: which camera frames the scenario takes away,
//! when the controller can know it, and the limits of its own safety settings.

use vg_control::{GuidanceLawKind, IbvsConfig, PbvsConfig, SafetyConfig};
use vg_core::StopCause;
use vg_core::frames::m_to_mm;
use vg_sim::ObjectMotion;

use super::catalog::ScenarioEventKind;
use super::config::{LaserSensorMode, ScenarioConfig};
use crate::metrics::TIME_EPS_S;
use crate::runner::{RunnerKind, runner_kind};

/// Deceleration of the tool (m/s²) when every joint brakes with its full acceleration: 5 rad/s²,
/// the limit in the robot files, at a distance of 0.3 m from the axis.
const TOOL_BRAKING_M_S2: f64 = 1.5;

/// Why the time of a stop is not judged, and what is known of it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct UnknownStop {
    /// The reason, as a sentence.
    pub why: &'static str,
    /// Exposure time (s) of the first frame without a view: no loss stops the robot before it.
    /// Absent when frames are lost at random or no frame is taken away.
    pub not_before_s: Option<f64>,
}

/// A loss of the view that can stop the robot, with the limits for a stop by it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct StopEvent {
    /// Exposure time (s) of the first frame without a view. 0 when the view is bad from the start.
    pub lost_s: f64,
    /// Earliest and latest time of the stop (s), or why it is not judged. It does not begin before
    /// `lost_s`: a robot that stops earlier does so for an old image and not for the lost view.
    ///
    /// Without jitter it is three control steps wide, but not for a slow camera. With the default
    /// limits a robot holds for every image of a camera with less than about 4 images/s, and these
    /// holds can add up to almost a stop. How much of them is left when the view is lost is not
    /// computed, so there a stop that comes up to about 0.5 s too early or 0.25 s too late can pass.
    pub stop_window_s: Result<[f64; 2], UnknownStop>,
    /// Limit of the way of the tool from the loss to standstill. Absent for a task without a
    /// commanded speed, for a part that moves and for a stop whose time is not judged.
    pub travel: Option<TravelLimit>,
    /// Which hold before the loss the view explains.
    pub view_explains_hold: ViewExplainsHold,
}

/// The view explains a hold while it is missing or too old, and for a moment after that. A lost
/// frame that the delay filter bridges explains none, unless the robot holds for its view already.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ViewExplainsHold {
    /// A view that is at most this old is fresh, also after a hold for an old one (s).
    pub fresh_s: f64,
    /// Time for which the hold may go on after the view is good again (s).
    pub good_for_s: f64,
    /// How long the delay filter bridges lost frames, from the exposure of the last good one (s).
    pub bridges_s: Option<f64>,
}

/// How far the tool may move after the first frame without a view.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TravelLimit {
    /// Commanded speed along the path (m/s).
    pub nominal_speed_m_s: f64,
    /// Time until the robot can know of the loss and its joints begin to brake (s).
    reaction_s: f64,
    braking_m_s2: f64,
}

impl StopEvent {
    /// Whether the window contains `stop_s`; `None` when the time is not judged.
    pub(crate) fn contains(&self, stop_s: f64) -> Option<bool> {
        let [from_s, to_s] = self.stop_window_s.ok()?;
        Some(stop_s > from_s - TIME_EPS_S && stop_s < to_s + TIME_EPS_S)
    }

    /// The one of `events`, in order of time, whose limits hold for a run that stopped at `stop_s`:
    /// the one whose window contains it. The later of two, because the robot holds since the earlier
    /// one. Without any the run fails, and the last loss before the stop is the one to measure by.
    pub(crate) fn for_stop(events: &[Self], stop_s: Option<f64>) -> Option<Self> {
        let Some(stop_s) = stop_s else {
            return events.last().copied();
        };
        let last = |fits: &dyn Fn(&&Self) -> bool| events.iter().rev().find(|e| fits(e)).copied();
        last(&|e| e.contains(stop_s).unwrap_or(true))
            .or_else(|| last(&|e| e.lost_s < stop_s + TIME_EPS_S))
            .or_else(|| events.first().copied())
    }
}

impl TravelLimit {
    /// Longest way (mm) of a tool that moves at `speed_m_s` when the view is lost. A robot that is
    /// faster than commanded gets no more than one at the commanded speed.
    #[must_use]
    pub fn max_mm(&self, speed_m_s: f64) -> f64 {
        let v = speed_m_s.min(self.nominal_speed_m_s);
        m_to_mm(v * self.reaction_s + v * v / (2.0 * self.braking_m_s2))
    }
}

/// Consecutive frames without a view, or the time until the first frame arrives.
#[derive(Clone, Copy)]
struct Loss {
    last_seen_s: Option<f64>,
    /// Exposure of the last good frame that surely arrives in an earlier control step than the
    /// first lost one (s). Of two frames that arrive in one step only the newer one is used.
    surely_seen_s: Option<f64>,
    first_lost_s: f64,
    seen_again_s: Option<f64>,
}

/// How a controller treats the age of its last frame.
struct Watch {
    safety: SafetyConfig,
    /// How long the delay filter bridges a lost frame, from the exposure of the last good one (s).
    bridges_s: Option<f64>,
}

/// Time on hold that later motion has not taken away yet, from the least to the most that jitter
/// allows (control steps). The rule is that of [`SafetyConfig`].
struct Kept {
    steps: [f64; 2],
    /// When the robot moved on after its last hold, from the earliest to the latest control step.
    moves_since: [f64; 2],
}

/// Steps on hold and in motion for each frame of a camera so slow that the robot holds before the
/// next frame comes. No hold for a faster camera.
struct SlowCamera {
    hold: f64,
    motion: f64,
}

impl Kept {
    /// What is left when the last good view ends in one of the steps `ends`. Motion on a prediction
    /// after that changes nothing. `wait` is the time on hold that stops the robot.
    fn at(&self, ends: [f64; 2], camera: &SlowCamera, wait: f64) -> [f64; 2] {
        let [least, most] = self.steps;
        let longest = (ends[1] - self.moves_since[0]).max(0.0);
        let shortest = (ends[0] - self.moves_since[1]).max(0.0);
        let frame = camera.hold + camera.motion;
        if camera.hold == 0.0 || longest < frame {
            return [(least - longest).max(0.0), (most - shortest).max(0.0)];
        }
        // Every frame takes away the difference or adds it, and a part of a frame is not counted.
        let gained = camera.hold - camera.motion;
        let frames = if gained > 0.0 {
            (longest / frame).ceil()
        } else {
            (shortest / frame).floor()
        };
        let worst = most + frames * gained;
        // Then the robot can stop before the view is lost. If it does not, anything can be left.
        if most.max(worst) + camera.hold >= wait {
            return [0.0, wait];
        }
        [(least - longest).max(0.0), worst.max(0.0)]
    }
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
    /// `delay_s` after their exposure and the last good one was exposed at `seen_s`. The hold
    /// begins there.
    fn first_unusable_step(
        &self,
        loss: &Loss,
        seen_s: Option<f64>,
        delay_s: f64,
        dt_s: f64,
    ) -> f64 {
        let Some(seen_s) = seen_s else {
            return 0.0;
        };
        let lost = step_at(loss.first_lost_s + delay_s, dt_s);
        let stale = step_after(seen_s + self.safety.max_stale_s, dt_s);
        match self.bridges_s {
            // A frame that is too old puts the robot on hold also with the filter, and then it
            // stays there. One that is reported as lost before that does not, until the filter
            // gives up.
            Some(bridges_s) if lost <= stale => step_after(seen_s + bridges_s, dt_s).max(lost),
            _ => lost.min(stale),
        }
    }
}

impl ScenarioConfig {
    /// Every loss of the view that can stop the robot, in order, for a gate that expects a stop
    /// because of lost observations. There is at least one. Mostly it is the only one, but when the
    /// view returns just as the robot is about to stop, a later one follows. The error says why
    /// neither the time of the stop nor the path before it can be judged.
    #[must_use]
    pub fn stop_events(&self) -> Option<Result<Vec<StopEvent>, UnknownStop>> {
        (self.gate.expect_stopped == Some(StopCause::ObservationLost)).then(|| {
            let unknown = |why| UnknownStop {
                why,
                not_before_s: self.first_frame_without_view_s(),
            };
            let mut events = self.find_events().map_err(unknown)?;
            // The view is lost at the same time, but the controller reads another age.
            if (self.timing.clock_offset_s != 0.0 || self.timing.clock_drift_ppm != 0.0)
                && let Some(mut event) = events.pop()
            {
                event.travel = None;
                event.stop_window_s = Err(unknown(
                    "Neither the time of the stop nor the way after it is judged: the clock of \
                         the camera is wrong.",
                ));
                events = vec![event];
            }
            Ok(events)
        })
    }

    fn find_events(&self) -> Result<Vec<StopEvent>, &'static str> {
        let timing = &self.timing;
        if timing.random_dropout_prob > 0.0 || timing.burst_drop.is_some() {
            return Err(
                "Neither the time of the stop nor the path before it is judged: frames \
                        are also lost at random.",
            );
        }
        let watch = self.watch().ok_or(
            "Neither the time of the stop nor the path before it is judged: this controller has \
             other rules for a lost view than the safety monitor.",
        )?;
        let dt_s = self.dt_s;
        let delays_s = self.frame_delay_s();
        let period_s = self.camera_period_s();
        let safety = &watch.safety;
        // Between two good frames the last one gets this old. Exposure and arrival are at control
        // steps.
        let delay_s = step_at(delays_s[1], dt_s) * dt_s;
        let oldest_s = delay_s + period_s + dt_s;
        // A robot that holds for it goes on when the hold has lasted `min_hold_s`, if the next
        // frame is still fresh enough then.
        let goes_on_s =
            (safety.max_stale_s + 2.0 * dt_s + safety.min_hold_s - period_s).max(delay_s);
        if delays_s[1] - delays_s[0] >= period_s
            || (oldest_s > safety.max_stale_s + 1e-9
                && goes_on_s > safety.max_stale_s - safety.stale_clear_margin_s)
        {
            return Err(
                "Neither the time of the stop nor the path before it is judged: the \
                        frames arrive too late or out of order.",
            );
        }
        if oldest_s >= safety.max_stale_s + safety.max_dropout_s {
            return Err(
                "Neither the time of the stop nor the path before it is judged: the \
                        camera is so slow that the robot stops between two images.",
            );
        }

        let wait = step_at(safety.max_dropout_s, dt_s);
        let min_hold = step_at(safety.min_hold_s, dt_s);
        let too_old_s = oldest_s + delays_s[1] - delays_s[0] - safety.max_stale_s;
        let camera = if too_old_s > 1e-9 {
            let hold = step_after(too_old_s, dt_s).max(min_hold);
            let motion = (period_s / dt_s).floor() - hold;
            SlowCamera { hold, motion }
        } else {
            let (hold, motion) = (0.0, f64::INFINITY);
            SlowCamera { hold, motion }
        };
        let mut kept = Kept {
            steps: [0.0; 2],
            moves_since: [0.0; 2],
        };
        let act = &self.actuator;
        // The stop comes in one of the control steps `stops`, for a hold that begins in the step
        // `last` at the latest.
        let event = |loss: &Loss, last: f64, stops: [f64; 2]| {
            let lost_s = loss.first_lost_s;
            let blind_s = (last * dt_s - lost_s).max(0.0);
            StopEvent {
                lost_s,
                // The controller compares sums of times with its limits, and rounding decides
                // whether it acts in the step of the limit or in one beside it.
                stop_window_s: Ok([stops[0] - 1.0, stops[1] + 1.0].map(|n| (n * dt_s).max(lost_s))),
                travel: self
                    .commanded_speed_m_s()
                    .map(|nominal_speed_m_s| TravelLimit {
                        nominal_speed_m_s,
                        reaction_s: blind_s
                            + (1.0 + act.command_delay_steps as f64) * dt_s
                            + act.tau_servo_s,
                        braking_m_s2: TOOL_BRAKING_M_S2 * act.accel_scale,
                    }),
                view_explains_hold: ViewExplainsHold {
                    fresh_s: safety.max_stale_s - safety.stale_clear_margin_s,
                    // One step, because rounding can decide about the last one.
                    good_for_s: safety.min_hold_s + dt_s,
                    bridges_s: watch.bridges_s,
                },
            }
        };
        let mut events = Vec::new();
        let arrives = |t_s: f64| delays_s.map(|d| step_at(t_s + d, dt_s));
        let mut losses = self.losses().into_iter().peekable();
        while let Some(mut loss) = losses.next() {
            // Before the first good frame the monitor asks for no shortest hold.
            let dwell = loss.last_seen_s.map_or(0.0, |_| min_hold);
            let unusable = [
                (loss.surely_seen_s, delays_s[0]),
                (loss.last_seen_s, delays_s[1]),
            ]
            .map(|(seen_s, d)| watch.first_unusable_step(&loss, seen_s, d, dt_s));
            let first = unusable[0].min(unusable[1]);
            let last = unusable[0].max(unusable[1]);
            let lost = arrives(loss.first_lost_s);
            let left = kept.at([first.min(lost[0]), last.min(lost[1])], &camera, wait);
            if let Some(again_s) = loss.seen_again_s
                && arrives(again_s)[1] < first
            {
                // The filter bridges the whole gap.
                kept = Kept {
                    steps: left,
                    moves_since: arrives(again_s),
                };
                continue;
            }
            // A view that returns for less than `min_hold_s` does not end the hold.
            while let Some(next) = losses.peek()
                && loss.seen_again_s.is_some()
                && arrives(next.first_lost_s)[0] <= last + dwell
            {
                if arrives(next.first_lost_s)[1] > first + dwell {
                    return Err(
                        "Neither the time of the stop nor the path before it is judged: \
                                the view returns only for a moment.",
                    );
                }
                loss.seen_again_s = next.seen_again_s;
                losses.next();
            }
            let [least, most] = left;
            let stops = [first + wait - most, last + wait - least];
            if let Some(again_s) = loss.seen_again_s {
                let goes_on = arrives(again_s).map(|t| t.max(last + dwell));
                if goes_on[0] <= stops[1] + 1.0 {
                    if goes_on[1] >= stops[0] {
                        // Only a robot on hold is stopped.
                        events.push(event(&loss, last, [stops[0], stops[1].min(goes_on[1])]));
                    }
                    // With jitter the view can be back before the robot held at all.
                    let held = arrives(again_s)[0] > last;
                    let shortest = if held { least + goes_on[0] - last } else { 0.0 };
                    kept = Kept {
                        steps: [shortest.min(wait), (most + goes_on[1] - first).min(wait)],
                        moves_since: goes_on,
                    };
                    continue;
                }
            }
            events.push(event(&loss, last, stops));
            return Ok(events);
        }
        if !events.is_empty() {
            return Ok(events);
        }
        Err(
            "Neither the time of the stop nor the path before it is judged: the scenario does \
             not take the view away for long enough to stop the robot.",
        )
    }

    fn camera_period_s(&self) -> f64 {
        1.0 / self.timing.camera_fps.max(1.0)
    }

    /// Shortest and longest time from the exposure of a frame to its arrival (s).
    fn frame_delay_s(&self) -> [f64; 2] {
        let t = &self.timing;
        t.pipeline_latency.map_or_else(
            || [-t.jitter_s, t.jitter_s].map(|j| (t.delay_s + j).max(0.0)),
            |p| [-p.inference_jitter_s, p.inference_jitter_s].map(|j| p.stages(j).total_delay_s()),
        )
    }

    /// The settings of the controller that runs, when the safety monitor alone decides about a lost
    /// view.
    fn watch(&self) -> Option<Watch> {
        let plain = |safety| Watch {
            safety,
            bridges_s: None,
        };
        let law = |kind, pbvs: &PbvsConfig, ibvs: &IbvsConfig| match kind {
            GuidanceLawKind::Pbvs => Some(plain(pbvs.safety)),
            GuidanceLawKind::Ibvs => Some(plain(ibvs.safety)),
            GuidanceLawKind::LookThenMove | GuidanceLawKind::Hybrid25d => None,
        };
        match runner_kind(self) {
            RunnerKind::Analytical | RunnerKind::Image => {
                if let Some(spec) = self.set_point() {
                    return law(spec.controller.into(), &spec.pbvs, &spec.ibvs);
                }
                let c = &self.planar()?.contour;
                Some(Watch {
                    safety: c.safety,
                    bridges_s: c
                        .use_delay_filter
                        .then(|| c.delay_filter.max_predict_s.max(c.safety.max_stale_s)),
                })
            }
            RunnerKind::Laser => self
                .seam()
                .map(|seam| &seam.laser)
                .filter(|laser| {
                    !laser.control.search_enabled
                        && laser.sensor_mode != LaserSensorMode::OverheadGuided
                })
                .map(|laser| plain(laser.control.safety)),
            RunnerKind::PoseReach => self
                .pose_reach()
                .filter(|spec| !spec.estimator_applied())
                .and_then(|spec| law(spec.law, &spec.pbvs, &spec.ibvs)),
            RunnerKind::ObjectFollow => None,
        }
    }

    /// Commanded speed (m/s) along the path of a part that stands still.
    fn commanded_speed_m_s(&self) -> Option<f64> {
        let speed_m_s = match runner_kind(self) {
            RunnerKind::Analytical | RunnerKind::Image => {
                let run = self.planar()?;
                if run.controller.to_set_point().is_some() {
                    return None;
                }
                run.contour.nominal_speed_m_s
            }
            RunnerKind::Laser => {
                let control = &self.seam()?.laser.control;
                if control.adaptive_speed_enabled {
                    control.max_speed_m_s
                } else {
                    control.nominal_speed_m_s
                }
            }
            _ => return None,
        };
        (self.object_motion == ObjectMotion::Static).then_some(speed_m_s)
    }

    /// First and last time (s) of every gap in which the scenario takes the frames away.
    fn gaps_s(&self) -> Vec<[f64; 2]> {
        self.scheduled_events()
            .iter()
            .filter(|e| e.kind == ScenarioEventKind::Dropout)
            .map(|e| [e.t_start_s, e.t_end_s.unwrap_or(self.duration_s)])
            .collect()
    }

    /// See [`UnknownStop::not_before_s`].
    fn first_frame_without_view_s(&self) -> Option<f64> {
        if self.gate.view_lost_from_start {
            return Some(0.0);
        }
        if self.timing.random_dropout_prob > 0.0 || self.timing.burst_drop.is_some() {
            return None;
        }
        let gaps = self.gaps_s();
        let hidden = |t_s: &f64| gaps.iter().any(|&[a, b]| *t_s >= a && *t_s <= b);
        self.capture_times_s().into_iter().find(hidden)
    }

    /// Every loss of the view, in order. Only frames count: a gap between two frames hides nothing,
    /// and two gaps with no frame between them are one.
    fn losses(&self) -> Vec<Loss> {
        if self.gate.view_lost_from_start {
            return vec![Loss {
                last_seen_s: None,
                surely_seen_s: None,
                first_lost_s: 0.0,
                seen_again_s: None,
            }];
        }
        let gaps = self.gaps_s();
        // Until the first frame arrives the robot holds as for a lost one.
        let mut losses = Vec::new();
        if self.frame_delay_s()[1] > 0.0 {
            losses.push(Loss {
                last_seen_s: None,
                surely_seen_s: None,
                first_lost_s: 0.0,
                seen_again_s: None,
            });
        }
        let delays_s = self.frame_delay_s();
        let arrives = |t_s: f64, delay_s: f64| step_at(t_s + delay_s, self.dt_s);
        let mut seen_s: Vec<f64> = Vec::new();
        let mut lost = !losses.is_empty();
        for t_s in self.capture_times_s() {
            if gaps.iter().any(|&[a, b]| t_s >= a && t_s <= b) {
                if !lost {
                    let first_lost = arrives(t_s, delays_s[0]);
                    let surely = |s: &&f64| arrives(**s, delays_s[1]) < first_lost;
                    losses.push(Loss {
                        last_seen_s: seen_s.last().copied(),
                        surely_seen_s: seen_s.iter().rev().find(surely).or(seen_s.first()).copied(),
                        first_lost_s: t_s,
                        seen_again_s: None,
                    });
                }
                lost = true;
            } else {
                if lost && let Some(loss) = losses.last_mut() {
                    loss.seen_again_s = Some(t_s);
                }
                seen_s.push(t_s);
                lost = false;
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
    use vg_control::ContourControlConfig;
    use vg_core::{ControllerStatus, DeterministicRng, ExperimentLog, StepRecord};
    use vg_sim::TimingPerturbations;

    use super::super::{AcceptanceGate, ScenarioId};
    use super::*;
    use crate::metrics::summarize_scenario;
    use crate::run_scenario;

    fn lost_view(windows: &[(f64, f64)]) -> ScenarioConfig {
        lost_view_of(ScenarioId::E0LostObservationStop, windows)
    }

    fn lost_view_of(id: ScenarioId, windows: &[(f64, f64)]) -> ScenarioConfig {
        let mut cfg = ScenarioConfig::preset(id);
        cfg.duration_s = 4.0;
        cfg.gate = AcceptanceGate {
            expect_stopped: Some(StopCause::ObservationLost),
            ..AcceptanceGate::NONE
        };
        cfg.timing.dropout_windows = windows.to_vec();
        cfg
    }

    fn contour(cfg: &mut ScenarioConfig) -> &mut ContourControlConfig {
        &mut cfg.planar_mut().unwrap().contour
    }

    fn judged(cfg: &ScenarioConfig) -> StopEvent {
        *cfg.stop_events().unwrap().unwrap().last().unwrap()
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
        let safety = if slow.planar().is_some() {
            &mut contour(&mut slow).safety
        } else {
            &mut slow.set_point_mut().unwrap().pbvs.safety
        };
        safety.max_dropout_s += 3.0 * cfg.dt_s;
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
            let safety = &mut contour(&mut cfg).safety;
            safety.max_dropout_s = rng.uniform_range(0.2, 1.0);
            safety.max_stale_s = rng.uniform_range(0.1, 0.4);
            contour(&mut cfg).use_delay_filter = i % 4 == 0;
            contour(&mut cfg).delay_filter.max_predict_s = rng.uniform_range(0.05, 1.0);
            contour(&mut cfg).nominal_speed_m_s = rng.uniform_range(0.01, 0.08);
            cfg.actuator.accel_scale = rng.uniform_range(0.3, 1.0);
            cfg.actuator.tau_servo_s = [0.0, rng.uniform_range(0.0, 0.05)][i % 2];
            cfg.actuator.command_delay_steps = i % 3;
            if cfg.stop_events().unwrap().is_err() {
                continue;
            }
            let [from_s, to_s] = judged(&cfg).stop_window_s.unwrap();
            if to_s - from_s < 2.5 * cfg.dt_s {
                assert_exact(&cfg, &format!("case {i}"));
                n += 1;
                continue;
            }
            // The camera is so slow that the robot holds for each image, and what is left of that is
            // not known. No stop comes later, and an earlier one is not for the expected loss.
            let log = run_scenario(&cfg).unwrap();
            let stop_s = stop_s(&log);
            assert!(stop_s < to_s + 1e-6, "case {i}: {stop_s} {to_s}");
            let in_window = stop_s > from_s - 1e-6;
            let why = log.summary.failure_reasons;
            assert_eq!(why.is_empty(), in_window, "case {i}: {why:?}");
        }
        assert!(n > 250, "only {n} of 400 cases have an exact time");
    }

    /// Round values meet the limits exactly, where rounding decides about a step.
    #[test]
    fn a_correct_run_passes_with_round_values_and_any_time_of_the_loss() {
        for (i, fps) in [25.0, 30.0, 20.0].into_iter().enumerate() {
            for delay_s in [0.0, 0.015, 0.1] {
                for max_predict_s in [None, Some(0.25), Some(0.3)] {
                    for k in 0..60 {
                        let start_s = 0.6 + 0.01 * f64::from(k);
                        let mut cfg = lost_view(&[(start_s, 4.0)]);
                        cfg.duration_s = 2.5;
                        cfg.timing.camera_fps = fps;
                        cfg.timing.delay_s = delay_s;
                        contour(&mut cfg).use_delay_filter = max_predict_s.is_some();
                        contour(&mut cfg).delay_filter.max_predict_s =
                            max_predict_s.unwrap_or(0.25);
                        let s = run_scenario(&cfg).unwrap().summary;
                        let what = format!("{fps} {delay_s} {max_predict_s:?} {start_s} {i}");
                        assert!(s.success, "{what}: {:?}", s.failure_reasons);
                        assert_eq!(s.stop_not_judged, None, "{what}");
                    }
                }
            }
        }
    }

    /// Two gaps at any distance, with limits that make a short return of the view count or not.
    #[test]
    fn a_correct_run_with_two_gaps_passes_or_is_not_judged() {
        let mut rng = DeterministicRng::new(97);
        let mut n = 0;
        for i in 0..600 {
            let a_s = rng.uniform_range(0.3, 1.0);
            let b_s = a_s + rng.uniform_range(0.0, 0.7);
            let c_s = b_s + rng.uniform_range(0.0, 0.3);
            let mut cfg = lost_view(&[(a_s, b_s), (c_s, 4.0)]);
            cfg.timing.camera_fps = [25.0, 30.0, 120.0, 10.0][i % 4];
            cfg.timing.delay_s = [0.0, 0.015, 0.06][i % 3];
            contour(&mut cfg).safety.min_hold_s = [0.03, 0.173][i / 2 % 2];
            contour(&mut cfg).use_delay_filter = i % 5 == 0;
            contour(&mut cfg).delay_filter.max_predict_s = [0.25, 0.4, 0.7][i / 5 % 3];
            let s = run_scenario(&cfg).unwrap().summary;
            assert!(
                s.success,
                "case {i}: {:?} {:?} {:?}",
                s.failure_reasons,
                judged(&cfg),
                cfg.timing
            );
            n += u32::from(s.stop_not_judged.is_none());
        }
        assert!(n > 450, "only {n} of 600 cases are judged");
    }

    /// The time on hold that the first gap leaves is known only within the jitter of the frames.
    #[test]
    fn a_correct_run_with_two_gaps_and_jitter_passes_or_is_not_judged() {
        let mut rng = DeterministicRng::new(98);
        let mut n = 0;
        for i in 0..300 {
            let a_s = rng.uniform_range(0.3, 0.6);
            let b_s = a_s + rng.uniform_range(0.1, 0.5);
            let c_s = b_s + rng.uniform_range(0.05, 0.5);
            let mut cfg = lost_view(&[(a_s, b_s), (c_s, 4.0)]);
            cfg.seed = i;
            cfg.timing.camera_fps = [25.0, 40.0, 5.0][i as usize % 3];
            cfg.timing.delay_s = 0.05;
            cfg.timing.jitter_s = [0.002, 0.011][i as usize / 3 % 2];
            let s = run_scenario(&cfg).unwrap().summary;
            assert!(
                s.success,
                "case {i}: {:?} {:?} {:?}",
                s.failure_reasons,
                judged(&cfg),
                cfg.timing
            );
            n += u32::from(s.stop_not_judged.is_none());
        }
        assert!(n > 200, "only {n} of 300 cases are judged");
    }

    /// With jitter the last good frame and the first lost one can arrive in one control step. Then
    /// the good one is never used, and the delay filter counts from the frame before it.
    #[test]
    fn two_frames_in_one_control_step_widen_the_window() {
        for seed in 0..200 {
            let mut cfg = lost_view(&[(0.8, 4.0)]);
            cfg.seed = seed;
            cfg.timing.camera_fps = 60.0;
            cfg.timing.delay_s = 0.05;
            cfg.timing.jitter_s = 0.005;
            contour(&mut cfg).use_delay_filter = true;
            let s = run_scenario(&cfg).unwrap().summary;
            assert!(s.success, "seed {seed}: {:?}", s.failure_reasons);
            assert_eq!(s.stop_not_judged, None);
        }
    }

    /// Until the first good frame the monitor lets the robot go at once, also with a shortest hold
    /// that is longer than the time to a stop.
    #[test]
    fn the_shortest_hold_does_not_count_before_the_first_frame() {
        let mut cfg = lost_view(&[(0.8, 4.0)]);
        cfg.timing.delay_s = 0.06;
        contour(&mut cfg).safety.min_hold_s = 0.7;
        assert_eq!(judged(&cfg).lost_s, 0.8);
        assert_exact(&cfg, "long shortest hold");
    }

    /// A good frame does not end the hold before the hold has lasted `min_hold_s`.
    #[test]
    fn a_view_that_returns_for_less_than_the_shortest_hold_does_not_count() {
        for (fps, min_hold_s, second_s) in [(120.0, 0.03, 0.82), (25.0, 0.173, 0.88)] {
            let mut cfg = lost_view(&[(0.8, 0.801), (second_s, 4.0)]);
            cfg.timing.camera_fps = fps;
            contour(&mut cfg).safety.min_hold_s = min_hold_s;
            assert_eq!(judged(&cfg).lost_s, 0.8);
            assert!((stop_s(&run_scenario(&cfg).unwrap()) - 1.3).abs() < 1e-9);
            assert_exact(&cfg, "short return");
        }
    }

    /// Half of the exposure counts, as in the simulated camera: 47 ms in total.
    #[test]
    fn the_delay_is_that_of_the_simulated_camera() {
        let mut cfg = lost_view(&[(0.8, 4.0)]);
        cfg.timing.pipeline_latency = Some(vg_sim::PipelineLatencyModel {
            exposure_s: 0.020,
            readout_transfer_s: 0.004,
            inference_mean_s: 0.030,
            inference_jitter_s: 0.0,
            transport_s: 0.003,
        });
        assert!(
            cfg.frame_delay_s()
                .iter()
                .all(|d| (d - 0.047).abs() < 1e-12)
        );
        assert_exact(&cfg, "stages of the delay");
    }

    #[test]
    fn jitter_widens_the_window_and_the_stop_stays_in_it() {
        let mut cfg = lost_view(&[(0.8, 4.0)]);
        cfg.timing.delay_s = 0.05;
        cfg.timing.jitter_s = 0.015;
        let [from_s, to_s] = judged(&cfg).stop_window_s.unwrap();
        assert!(((to_s - from_s) - 0.05).abs() < 1e-9, "{from_s} {to_s}");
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

    /// The robot of `cfg` holds before the first lost image arrives, because the last good one is
    /// too old. It does not move again and stops 0.5 s after the hold began.
    fn assert_stays_on_hold(mut cfg: ScenarioConfig, what: &str) {
        cfg.timing.camera_fps = 3.0;
        cfg.timing.delay_s = 0.015;
        cfg.timing.dropout_windows = vec![(1.0, 4.0)];
        cfg.duration_s = 2.0;
        let steps = run_scenario(&cfg).unwrap().steps;
        let hold_s = 0.93;
        let status = |t: f64| steps[(t / cfg.dt_s).round() as usize].command.status;
        assert!(status(hold_s - 0.01).is_following(), "{what}");
        let moves: Vec<f64> = steps
            .iter()
            .filter(|s| s.sim_time_s > hold_s - 1e-6)
            .filter(|s| s.command.joint_vel_rad_s.iter().any(|v| *v != 0.0))
            .map(|s| s.sim_time_s)
            .collect();
        assert!(moves.is_empty(), "{what}: moves at {moves:.2?} s");
        let stopped = |s: &&vg_core::StepRecord| s.command.status == ControllerStatus::Stopped;
        let stop_s = steps.iter().find(stopped).unwrap().sim_time_s;
        assert!((stop_s - hold_s - 0.5).abs() < 1e-9, "{what}: {stop_s}");
    }

    /// 3 images/s, the last good one exposed at 0.67 s and too old from 0.93 s on. The first image
    /// without the edge arrives at 1.02 s. It must not wake the robot up, however long the filter
    /// may predict (s).
    #[test]
    fn an_image_without_the_edge_does_not_end_a_hold() {
        for max_predict_s in [None, Some(0.25), Some(0.4), Some(0.6), Some(1.0)] {
            for mut cfg in [
                lost_view(&[]),
                ScenarioConfig::preset(ScenarioId::E3DynamicConstantVelocity),
            ] {
                contour(&mut cfg).use_delay_filter = max_predict_s.is_some();
                contour(&mut cfg).delay_filter.max_predict_s = max_predict_s.unwrap_or(0.25);
                let what = format!("{:?}, {max_predict_s:?}", cfg.id);
                assert_stays_on_hold(cfg, &what);
            }
        }
    }

    #[test]
    fn the_filter_and_the_age_limit_count_from_the_same_frame() {
        let mut cfg = lost_view(&[(0.8, 4.0)]);
        contour(&mut cfg).use_delay_filter = true;
        // The last good frame is from 0.76 s; the filter bridges at least the age limit of 0.25 s.
        for (max_predict_s, stop) in [(0.1, 1.52), (0.25, 1.52), (0.4, 1.67)] {
            contour(&mut cfg).delay_filter.max_predict_s = max_predict_s;
            let [from_s, _] = judged(&cfg).stop_window_s.unwrap();
            assert!(
                (from_s + 0.01 - stop).abs() < 1e-9,
                "{max_predict_s}: {from_s}"
            );
            assert_exact(&cfg, "filter");
        }
    }

    #[test]
    fn a_set_point_law_is_judged_by_its_own_limits() {
        let mut cfg = lost_view_of(ScenarioId::E0PbvsConverge, &[(0.2, 3.0)]);
        cfg.set_point_mut().unwrap().pbvs.safety.max_dropout_s = 0.9;
        let event = judged(&cfg);
        assert!(
            (event.stop_window_s.unwrap()[0] - 1.09).abs() < 1e-9,
            "{event:?}"
        );
        assert_eq!(event.travel, None);
        assert_exact(&cfg, "PBVS");
    }

    /// What the configuration does not determine is said and not failed. The reason of the stop
    /// is judged all the same.
    #[test]
    fn an_unknown_time_is_not_a_failure() {
        type Change = fn(&mut TimingPerturbations);
        let changes: [(&str, Change); 7] = [
            ("at random", |t| t.random_dropout_prob = 0.1),
            ("clock", |t| t.clock_offset_s = -0.02),
            ("too late", |t| t.delay_s = 0.24),
            ("too late", |t| t.delay_s = 0.225),
            ("so slow", |t| t.camera_fps = 1.2),
            ("so slow", |t| (t.camera_fps, t.delay_s) = (1.5, 0.1)),
            ("long enough", |t| t.dropout_windows = vec![(0.8, 1.0)]),
        ];
        for (named, change) in changes {
            let mut cfg = lost_view(&[(0.8, 4.0)]);
            cfg.gate.max_cross_track_before_event_mm = Some(1.6);
            change(&mut cfg.timing);
            let log = run_scenario(&cfg).unwrap();
            let summary = |cause| {
                // The stop comes at 1.59 s, after the first image without the view of every camera.
                let mut steps = log.steps[..160].to_vec();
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
            assert!(why.contains("judged") && why.contains(named), "{why}");
            assert!(!summary(StopCause::ClockFault).success, "{named}");
        }
    }

    /// The view is lost at 4 s. The camera is so slow that the robot holds for longer than it moves,
    /// so it stops much earlier, for another loss than the expected one.
    #[test]
    fn a_stop_long_before_the_view_is_lost_fails() {
        for fps in [1.7, 1.9] {
            let mut cfg = ScenarioConfig::preset(ScenarioId::E0LostObservationStop);
            cfg.timing.camera_fps = fps;
            cfg.timing.delay_s = 0.015;
            cfg.timing.dropout_windows = vec![(4.0, 6.0)];
            cfg.duration_s = 5.0;
            let log = run_scenario(&cfg).unwrap();
            assert!(stop_s(&log) < 3.5, "{fps}");
            let why = log.summary.failure_reasons;
            assert!(
                why.iter().any(|w| w.contains("stopped unexpectedly")),
                "{fps}: {why:?}"
            );
        }
    }

    /// `cfg` with limits for the path and for the way after a loss, and the steps of its run, which
    /// passes and stops at `stop_s`.
    fn right_run(mut cfg: ScenarioConfig, stop_s: f64) -> (ScenarioConfig, Vec<StepRecord>) {
        cfg.gate.max_cross_track_before_event_mm = Some(1.6);
        cfg.duration_s = 4.5;
        let log = run_scenario(&cfg).unwrap();
        let why = &log.summary.failure_reasons;
        assert!(log.summary.success, "{why:?}");
        assert_eq!(log.summary.stop_not_judged, None);
        assert!((self::stop_s(&log) - stop_s).abs() < 1e-9);
        (cfg, log.steps)
    }

    /// `steps` with the stop at `stop_s` instead.
    fn stopped_at(steps: &[StepRecord], stop_s: f64) -> Vec<StepRecord> {
        let mut steps = steps.to_vec();
        for s in &mut steps {
            let stopped = s.sim_time_s > stop_s - 1e-6;
            s.command.stop_cause = stopped.then_some(StopCause::ObservationLost);
            if stopped {
                s.command.status = ControllerStatus::Stopped;
            } else if s.command.status == ControllerStatus::Stopped {
                s.command.status = ControllerStatus::Hold;
            }
        }
        steps
    }

    /// 10 images/s. The first three gaps bring the robot close to a stop, the third to the limit, and
    /// after a second of good images the view is lost for good at 3.32 s. An earlier gap that could
    /// have stopped the robot excuses nothing that happens at the last one.
    #[test]
    fn each_loss_that_can_stop_the_robot_has_its_own_limits() {
        let mut cfg = lost_view(&[(0.62, 1.02), (1.32, 1.72), (2.02, 2.32), (3.32, 5.0)]);
        cfg.timing.camera_fps = 10.0;
        let (cfg, steps) = right_run(cfg, 3.9);
        let reasons = |steps: &[StepRecord]| summarize_scenario(steps, 1.0, &cfg).failure_reasons;
        for stop_s in [3.42, 3.62, 3.72] {
            let why = reasons(&stopped_at(&steps, stop_s));
            assert!(
                why.iter().any(|w| w.contains("stopped unexpectedly")),
                "{stop_s}: {why:?}"
            );
        }
        let mut blind = steps.clone();
        for s in &mut blind {
            let share = ((s.sim_time_s - 3.4) / 0.4).clamp(0.0, 1.0);
            s.true_world_se3_tcp.translation.vector.x += 0.0717 * share;
        }
        let why = reasons(&blind);
        assert!(
            why.iter().any(|w| w.starts_with("stop_travel_mm")),
            "{why:?}"
        );
        let mut off = steps;
        for s in off
            .iter_mut()
            .filter(|s| (3.0..3.4).contains(&s.sim_time_s))
        {
            s.error.cross_track_mm = Some(5.0);
        }
        let why = reasons(&off);
        assert!(
            why.iter()
                .any(|w| w.starts_with("cross_track_before_event_mm")),
            "{why:?}"
        );
    }

    /// Four gaps with times on a grid of 0.1 s, where the view often returns in the step of the limit.
    /// The run passes, and with a stop four steps earlier or later it does not.
    #[test]
    fn a_correct_run_with_four_gaps_passes_and_a_shifted_stop_does_not() {
        let mut rng = DeterministicRng::new(99);
        let (mut n, mut ties) = (0, 0);
        for i in 0..300 {
            let mut t_s = 0.4;
            let gaps = [(); 4].map(|()| {
                let mut grid = |max: f64| (rng.uniform_range(1.0, max)).round() * 0.1;
                let from_s = t_s + grid(4.0);
                t_s = from_s + grid(5.0);
                (from_s - 0.005, t_s - 0.005)
            });
            let mut cfg = lost_view(&gaps);
            cfg.timing.dropout_windows[3].1 = 9.0;
            cfg.duration_s = 5.0;
            cfg.timing.camera_fps = [50.0, 20.0, 10.0][i % 3];
            contour(&mut cfg).use_delay_filter = i % 4 == 0;
            let log = run_scenario(&cfg).unwrap();
            let why = &log.summary.failure_reasons;
            let events = cfg.stop_events().unwrap();
            assert!(why.is_empty(), "case {i}: {why:?} {events:?}");
            let Ok(events) = events else { continue };
            n += 1;
            ties += u32::from(events.len() > 1);
            for shift_s in [-0.04, 0.04] {
                let steps = stopped_at(&log.steps, stop_s(&log) + shift_s);
                let s = summarize_scenario(&steps, 1.0, &cfg);
                assert!(!s.success, "case {i}: {shift_s} s, {events:?}");
            }
        }
        assert!(
            n > 250 && ties > 30,
            "{n} judged, {ties} with more than one loss"
        );
    }

    /// The robot stops for the second gap, in the step in which the view may just come back. It must
    /// not stop at 1.81 s, while the view is good.
    #[test]
    fn a_stop_while_the_view_is_good_fails() {
        let mut cfg = lost_view(&[(0.89, 1.06), (1.12, 1.52), (2.19, 5.0)]);
        cfg.timing.camera_fps = 30.0;
        let (cfg, steps) = right_run(cfg, 2.70);
        let late = summarize_scenario(&stopped_at(&steps, 1.81), 1.0, &cfg);
        assert!(!late.success);
    }

    /// Before the view is lost a slow camera can hold the robot for so long that it stops for an old
    /// image. That is not the stop that the scenario asks for.
    #[test]
    fn a_stop_for_an_old_image_is_not_one_for_the_lost_view() {
        let mut cfg = lost_view(&[(2.1, 4.0)]);
        cfg.timing.camera_fps = 1.8;
        cfg.timing.delay_s = 0.015;
        let log = run_scenario(&cfg).unwrap();
        let lost_s = judged(&cfg).lost_s;
        assert!(stop_s(&log) < lost_s, "{} {lost_s}", stop_s(&log));
        assert!(!log.summary.success);

        let mut cfg = lost_view(&[(3.0, 5.0)]);
        cfg.timing.camera_fps = 2.0;
        let steps = run_scenario(&cfg).unwrap().steps;
        let [from_s, _] = judged(&cfg).stop_window_s.unwrap();
        assert!((from_s - 3.0).abs() < 1e-9, "{from_s}");
        let early = summarize_scenario(&stopped_at(&steps, 2.76), 1.0, &cfg);
        assert!(!early.success);
    }

    /// Also where the time of the stop is not judged, no stop comes before the first image without a
    /// view, exposed at 0.8 s. Images that are lost at random can stop the robot at any time.
    #[test]
    fn an_unknown_time_does_not_excuse_a_stop_before_the_loss() {
        type Change = fn(&mut ScenarioConfig);
        let changes: [(&str, Change, bool); 5] = [
            ("random", |c| c.timing.random_dropout_prob = 0.1, true),
            ("clock", |c| c.timing.clock_offset_s = -0.02, false),
            ("too late", |c| c.timing.delay_s = 0.24, false),
            ("slow", |c| c.timing.camera_fps = 1.2, false),
            (
                "short",
                |c| c.timing.dropout_windows = vec![(0.8, 1.0)],
                false,
            ),
        ];
        for (what, change, passes) in changes {
            let mut cfg = lost_view(&[(0.8, 4.0)]);
            let mut steps = run_scenario(&cfg).unwrap().steps;
            change(&mut cfg);
            for (stop_s, passes) in [(0.7, passes), (0.9, true)] {
                for s in &mut steps {
                    let stopped = s.sim_time_s > stop_s - 1e-6;
                    s.command.status = [ControllerStatus::Tracking, ControllerStatus::Stopped]
                        [usize::from(stopped)];
                    s.command.stop_cause = stopped.then_some(StopCause::ObservationLost);
                }
                let s = summarize_scenario(&steps, 1.0, &cfg);
                assert!(s.stop_not_judged.is_some(), "{what}");
                assert_eq!(
                    s.success, passes,
                    "{what}, {stop_s} s: {:?}",
                    s.failure_reasons
                );
            }
        }
    }

    /// A wrong clock does not hide when the view is lost, so the path before that is judged.
    #[test]
    fn a_wrong_clock_does_not_excuse_a_wrong_path() {
        let mut cfg = ScenarioConfig::preset(ScenarioId::E0LostObservationStop);
        cfg.timing.clock_offset_s = -0.001;
        let mut log = run_scenario(&cfg).unwrap();
        assert!(log.summary.success, "{:?}", log.summary.failure_reasons);
        assert!(log.summary.stop_not_judged.is_some());
        for s in &mut log.steps {
            s.error.cross_track_mm = Some(50.0);
        }
        let s = summarize_scenario(&log.steps, 1.0, &cfg);
        assert!(s.failure_reasons[0].starts_with("cross_track_before_event_mm 50.000"));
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
            assert!(
                (event.stop_window_s.unwrap()[1] - 0.51).abs() < 1e-9,
                "{event:?}"
            );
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
