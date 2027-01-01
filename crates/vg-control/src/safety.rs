//! Conservative observation-loss and staleness safety monitor (`Hold` -> `Stopped`).

use serde::{Deserialize, Serialize};
use vg_core::{
    CameraId, ControllerStatus, ObservationEnvelope, ObservationStatus, RobotCommand, StopCause,
};

use crate::error;
use crate::jacobian::DlsVelocityResolver;

/// Tolerance of the comparisons of times (s), far above the rounding of a sum of control steps.
pub(crate) const STALE_EPS: f64 = 1e-9;

/// Default of `max_stale_s` (s): six images of a camera with 25 images/s. The follower of moving
/// parts has no such setting and takes this one for the age of a current view.
pub(crate) const DEFAULT_MAX_STALE_S: f64 = 0.25;

/// Largest lead of a capture time over the control clock that counts as clock jitter (s).
///
/// An exposure cannot be later than the control step that first reads it, so a lead shows that
/// the camera clock is ahead of the robot clock. The lead is the clock offset **minus the
/// latency** of the frame: an offset smaller than the latency plus this limit stays hidden, and
/// the frame then looks younger than it is by that offset. Time stamps alone cannot show it.
/// `max_stale_s` therefore limits the true age only when the clocks are synchronised.
/// 40 ms is one frame period of a 25 Hz camera and covers the 30 ms camera clock offset of the
/// simulated clock-error runs.
pub const MAX_CAPTURE_LEAD_S: f64 = 0.04;

/// Why an exposure stamped `capture_time_s` cannot be used at `t_now_s`, when its stamp lies
/// further in the future than [`MAX_CAPTURE_LEAD_S`]. A lead that is not a number is refused too.
pub(crate) fn future_stamp_reason(t_now_s: f64, capture_time_s: f64) -> Option<String> {
    let lead_s = capture_time_s - t_now_s;
    (lead_s.is_nan() || lead_s > MAX_CAPTURE_LEAD_S + STALE_EPS).then(|| {
        format!(
            "observation time stamp is {:.1} ms ahead of the control clock (limit {:.1} ms)",
            lead_s * 1000.0,
            MAX_CAPTURE_LEAD_S * 1000.0
        )
    })
}

/// A control clock that went back or gave no finite time. Ages, timers and predictions that span
/// the fault mean nothing.
#[derive(Clone, Debug)]
pub(crate) struct ClockFault {
    pub(crate) reason: String,
    /// Control time that has passed since the last good step (s), jumps back not subtracted. It
    /// stands still while no finite time arrives.
    pub(crate) lasted_s: f64,
}

impl ClockFault {
    /// `Hold`, and `Stopped` once the fault has lasted `max_dropout_s`.
    pub(crate) fn halt(&self, max_dropout_s: f64) -> Halt {
        if self.lasted_s >= max_dropout_s - STALE_EPS {
            Halt::stop(StopCause::ClockFault, self.reason.clone())
        } else {
            Halt::hold(self.reason.clone())
        }
    }
}

/// What a filter or controller needs to remember to judge time. All of them use this one, so
/// that they refuse the same frames.
#[derive(Clone, Debug)]
pub(crate) struct TimeGuard {
    /// The last finite control time.
    now_s: Option<f64>,
    clock_fault: Option<ClockFault>,
    /// The frame refused last, and why. Frames arrive in sequence, so one is enough.
    refused: Option<(CameraId, u64, String)>,
}

impl TimeGuard {
    pub(crate) const fn new() -> Self {
        Self {
            now_s: None,
            clock_fault: None,
            refused: None,
        }
    }

    /// Take note of the control time. Returns the fault while there is one: a clock that went
    /// back or gave no finite time stays a fault until [`Self::restart`].
    pub(crate) fn advance(&mut self, t_now_s: f64) -> Option<&ClockFault> {
        let finite = t_now_s.is_finite();
        let step_s = match self.now_s {
            Some(last_s) if finite => t_now_s - last_s,
            _ => 0.0,
        };
        if finite {
            self.now_s = Some(t_now_s);
        }
        if let Some(fault) = &mut self.clock_fault {
            fault.lasted_s += step_s.max(0.0);
        } else if !finite {
            self.clock_fault = Some(ClockFault {
                reason: format!("control clock gave no finite time ({t_now_s})"),
                lasted_s: 0.0,
            });
        } else if step_s < -STALE_EPS {
            self.clock_fault = Some(ClockFault {
                reason: format!("control clock jumped back by {:.1} ms", -step_s * 1000.0),
                lasted_s: 0.0,
            });
        }
        self.clock_fault.as_ref()
    }

    /// Whether the control clock is at fault since the last [`Self::restart`].
    pub(crate) const fn has_fault(&self) -> bool {
        self.clock_fault.is_some()
    }

    /// Start in a new time base. A refused frame stays refused.
    pub(crate) fn restart(&mut self) {
        self.now_s = None;
        self.clock_fault = None;
    }

    /// Why the stamp of `env` cannot be used at `t_now_s` ([`future_stamp_reason`]). The first
    /// look at a frame decides: its lead shrinks while it waits, but the clocks still disagree.
    /// Without a finite control time a new frame cannot be judged, and nothing is remembered.
    pub(crate) fn refusal<T>(
        &mut self,
        t_now_s: f64,
        env: &ObservationEnvelope<T>,
    ) -> Option<String> {
        if let Some((camera, seq, reason)) = &self.refused
            && *seq == env.seq
            && *camera == env.camera_id
        {
            return Some(reason.clone());
        }
        if !t_now_s.is_finite() {
            return None;
        }
        let reason = future_stamp_reason(t_now_s, env.capture_time_s)?;
        self.refused = Some((env.camera_id.clone(), env.seq, reason.clone()));
        Some(reason)
    }
}

/// How the time counts from one control step to the next.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Spent {
    /// On hold: bad time.
    Hold,
    /// In motion while the newest image shows the target and is used: takes bad time away.
    OnView,
    /// In motion without that, on a prediction or towards a goal seen before: changes nothing.
    Blind,
}

/// Counts the time on hold after the rule of [`SafetyConfig`]. [`SafetyMonitor`] and the follower
/// of moving objects use this one, so that they count alike.
#[derive(Clone, Debug)]
pub(crate) struct HoldTimer {
    /// Longest time for which one command to move counts as good (s).
    longest_good_s: f64,
    /// The last finite control time.
    now_s: Option<f64>,
    /// What the command of the last step was.
    spent: Spent,
    /// Start of the present hold, or of the last one until the robot has moved for a step.
    since_s: Option<f64>,
    /// Bad time that motion on a current view has not taken away (s).
    bad_s: f64,
    /// Kind, if known, and text of the reason of the last hold.
    last_hold: (Option<StopCause>, String),
}

impl HoldTimer {
    /// `longest_good_s` limits what one command to move takes away when the next step comes late:
    /// nobody looked in between.
    pub(crate) const fn new(longest_good_s: f64) -> Self {
        Self {
            longest_good_s,
            now_s: None,
            spent: Spent::Blind,
            since_s: None,
            bad_s: 0.0,
            last_hold: (None, String::new()),
        }
    }

    /// Take note of the `command` that goes out at `t_s`; `cause` is the kind of the reason if it
    /// is a hold, and `on_view` says whether the newest image shows the target and is used. Returns
    /// the bad time up to now (s). The time since the last step counts as that step did; a control
    /// time that went back or is not finite adds nothing. A second call at the same time replaces
    /// the first.
    pub(crate) fn advance(
        &mut self,
        t_s: f64,
        command: &RobotCommand,
        cause: Option<StopCause>,
        on_view: bool,
    ) -> f64 {
        if t_s.is_finite() && self.now_s != Some(t_s) {
            let step_s = self.now_s.map_or(0.0, |last_s| (t_s - last_s).max(0.0));
            match self.spent {
                Spent::Hold => self.bad_s += step_s,
                Spent::OnView => {
                    let good_s = step_s.min(self.longest_good_s).max(0.0);
                    self.bad_s = (self.bad_s - good_s).max(0.0);
                }
                Spent::Blind => {}
            }
            if self.spent != Spent::Hold {
                self.since_s = None;
            }
            self.now_s = Some(t_s);
        }
        self.spent = match command.status {
            ControllerStatus::Hold => Spent::Hold,
            _ if on_view => Spent::OnView,
            _ => Spent::Blind,
        };
        if self.spent == Spent::Hold {
            let reason = command.reason.as_deref().unwrap_or("no reason given");
            self.last_hold = (cause, reason.to_owned());
            if t_s.is_finite() {
                self.since_s.get_or_insert(t_s);
            }
        }
        self.bad_s
    }

    /// Start of the present hold (s); `None` while the robot moves.
    fn hold_since_s(&self) -> Option<f64> {
        self.since_s.filter(|_| self.spent == Spent::Hold)
    }

    /// Kind, if known, and text of the reason of the last hold.
    pub(crate) fn last_hold(&self) -> (Option<StopCause>, &str) {
        (self.last_hold.0, &self.last_hold.1)
    }
}

const fn default_stale_clear_margin_s() -> f64 {
    0.02
}

const fn default_min_hold_s() -> f64 {
    0.03
}

/// Thresholds governing conservative `Hold` and latched `Stopped` transitions.
///
/// The rule for the stop: the time on hold adds up as bad time, whatever the reason of the hold.
/// Motion while the newest observation shows the target and is used takes it away again at the same
/// rate, never below zero, so good time cannot be saved up. Motion on a prediction, or towards a goal
/// seen before, changes nothing. A robot on hold stops when the sum reaches `max_dropout_s`.
///
/// One continuous loss therefore stops the robot at most `max_dropout_s` after the hold began. A loss
/// that comes back again and again stops it as well, unless the view is current for at least as long
/// as the robot holds. Motion on predictions that never comes to a hold is not stopped by this rule;
/// the limits of the prediction end it.
///
/// `stale_clear_margin_s` and `min_hold_s` decide when the robot may move again, not when it stops.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct SafetyConfig {
    /// Maximum allowable age `t_sim - capture_time_s` before entering `Hold` (s).
    pub max_stale_s: f64,
    /// Time on hold, less the time in motion on a current view since, at which `Stopped` is latched
    /// (s). With 0 the robot stops in the first step on hold.
    pub max_dropout_s: f64,
    /// Staleness hysteresis margin below `max_stale_s` required before exiting stale `Hold` (s).
    #[serde(default = "default_stale_clear_margin_s")]
    pub stale_clear_margin_s: f64,
    /// Minimum dwell time in `Hold` before returning to healthy tracking (s).
    #[serde(default = "default_min_hold_s")]
    pub min_hold_s: f64,
}

impl Default for SafetyConfig {
    fn default() -> Self {
        Self {
            max_stale_s: DEFAULT_MAX_STALE_S,
            max_dropout_s: 0.50,
            stale_clear_margin_s: default_stale_clear_margin_s(),
            min_hold_s: default_min_hold_s(),
        }
    }
}

impl SafetyConfig {
    /// Largest `max_stale_s` of a guide (s). An arm at 100 mm/s goes 100 mm in this time on one image.
    pub const LONGEST_STALE_S: f64 = 1.0;
    /// Largest `max_dropout_s` of a guide (s). Somebody who sees the arm stand still for longer takes
    /// it for stopped, and it must not start again by itself then.
    pub const LONGEST_DROPOUT_S: f64 = 5.0;

    /// Refuse times with which the monitor would not hold or not stop. A comparison with a time that is
    /// not a number is always false, so such a limit is none.
    ///
    /// # Errors
    /// The name of the setting, and the range that it has to be in.
    pub fn check(&self) -> std::result::Result<(), (&'static str, String)> {
        let stale_s = self.max_stale_s;
        let longest_s = Self::LONGEST_STALE_S;
        if !(stale_s > 0.0 && stale_s <= longest_s) {
            let range = format!("must be above 0 s and at most {longest_s} s");
            return Err(("max_stale_s", range));
        }
        if !(0.0..=stale_s).contains(&self.stale_clear_margin_s) {
            let range = "must be at least 0 s and at most max_stale_s".to_owned();
            return Err(("stale_clear_margin_s", range));
        }
        for (name, value_s) in [
            ("max_dropout_s", self.max_dropout_s),
            ("min_hold_s", self.min_hold_s),
        ] {
            let longest_s = Self::LONGEST_DROPOUT_S;
            if !(0.0..=longest_s).contains(&value_s) {
                let range = format!("must be at least 0 s and at most {longest_s} s");
                return Err((name, range));
            }
        }
        Ok(())
    }
}

/// Why `env` cannot be used with the wrist camera's calibration (`wrist_camera` intrinsics and
/// hand-eye pose), when another camera took it. The eyes of a wrist stereo pair are other cameras
/// too: each has its own mount pose. A stereo measurement is used by re-expressing it in the
/// wrist camera first.
pub(crate) fn not_the_wrist_camera<T>(env: &ObservationEnvelope<T>) -> Option<String> {
    (env.camera_id != CameraId::EyeInHand).then(|| {
        format!(
            "observation from camera {:?}, but the law uses the wrist camera's calibration",
            env.camera_id
        )
    })
}

/// Why the robot must not move in this step.
#[derive(Clone, Debug, PartialEq)]
pub struct Halt {
    /// `Hold`, or `Stopped` when the stop is latched.
    pub status: ControllerStatus,
    /// Human-readable reason.
    pub reason: String,
    /// Kind of the reason of a latched stop; `None` for a hold.
    pub stop_cause: Option<StopCause>,
}

impl Halt {
    pub(crate) const fn hold(reason: String) -> Self {
        Self {
            status: ControllerStatus::Hold,
            reason,
            stop_cause: None,
        }
    }

    pub(crate) const fn stop(cause: StopCause, reason: String) -> Self {
        Self {
            status: ControllerStatus::Stopped,
            reason,
            stop_cause: Some(cause),
        }
    }

    /// The zero command for a robot with `dof` joints.
    #[must_use]
    pub fn into_command(self, dof: usize) -> RobotCommand {
        RobotCommand {
            stop_cause: self.stop_cause,
            ..DlsVelocityResolver::zero_command(dof, self.status, self.reason)
        }
    }
}

/// Decides whether an observation may move the robot, and latches `Stopped` when the robot was told
/// to hold for too long.
///
/// A controller asks [`Self::check_with`] whether it may use the observation, and passes every
/// command that it gives through [`Self::judge`]. Only the latter counts time. It sees what the
/// robot is told to do, so a hold that the controller decides on its own ends in a stop as well.
#[derive(Clone, Debug)]
pub struct SafetyMonitor {
    cfg: SafetyConfig,
    timer: HoldTimer,
    /// Why the check of this step refused the observation or the clock. `None` when it did not, so
    /// that a hold has another reason.
    refused_for: Option<StopCause>,
    /// Time of the last step that used an observation which shows the target (s).
    view_used_at_s: Option<f64>,
    latched: Option<Halt>,
    has_seen_healthy: bool,
    in_stale_hold: bool,
    ambiguity: Option<String>,
    time: TimeGuard,
}

impl SafetyMonitor {
    /// Create a new safety monitor.
    #[must_use]
    pub const fn new(cfg: SafetyConfig) -> Self {
        Self {
            cfg,
            timer: HoldTimer::new(cfg.max_stale_s),
            refused_for: None,
            view_used_at_s: None,
            latched: None,
            has_seen_healthy: false,
            in_stale_hold: false,
            ambiguity: None,
            time: TimeGuard::new(),
        }
    }

    /// Explicitly reset loss timers and any latched `Stopped` state.
    pub fn reset(&mut self) {
        self.timer = HoldTimer::new(self.cfg.max_stale_s);
        self.latched = None;
        self.has_seen_healthy = false;
        self.in_stale_hold = false;
        self.time.restart();
    }

    /// What an `Ambiguous` observation means for the caller's sensor. It is added to the reason of
    /// the hold and of the stop that such observations cause.
    pub fn explain_ambiguity(&mut self, why: &str) {
        self.ambiguity = Some(why.to_owned());
    }

    /// Clear any transient loss timer (used after acquiring initial seam lock-on).
    pub fn clear_loss_timer(&mut self) {
        self.timer = HoldTimer::new(self.cfg.max_stale_s);
        self.in_stale_hold = false;
    }

    /// Explicitly latch a non-recoverable `Stopped` safety state (e.g. search timeout or cross-sensor fault).
    pub fn latch_stop(&mut self, cause: StopCause, reason: String) {
        self.latched
            .get_or_insert_with(|| Halt::stop(cause, reason));
    }

    /// Return the latched stop reason if already stopped.
    #[must_use]
    pub fn latched_stop_reason(&self) -> Option<&str> {
        self.latched.as_ref().map(|halt| halt.reason.as_str())
    }

    /// Whether `env` is recent enough to act on at `t_sim` (`max_stale_s`, without hysteresis).
    /// `false` for a non-finite age and for a frame first seen more than [`MAX_CAPTURE_LEAD_S`]
    /// before its own capture time.
    pub fn is_fresh<T>(&mut self, t_sim: f64, env: &ObservationEnvelope<T>) -> bool {
        self.time.refusal(t_sim, env).is_none()
            && t_sim - env.capture_time_s <= self.cfg.max_stale_s + STALE_EPS
    }

    /// Whether the last command was a hold. Then only an observation that passes [`Self::check_with`]
    /// may end it, not a prediction from older ones.
    pub(crate) fn holds(&self) -> bool {
        self.timer.hold_since_s().is_some()
    }

    /// Say whether the motion of this step uses an observation that shows the target. A passed
    /// [`Self::check_with`] says yes. A controller corrects that when it moves on a prediction
    /// instead, or uses an observation that it checked itself.
    pub(crate) fn note_view(&mut self, t_sim: f64, used: bool) {
        self.view_used_at_s = used.then_some(t_sim);
    }

    /// Whether `env` was refused because its stamp was in the future when it was first seen.
    pub(crate) fn has_refused<T>(&mut self, t_sim: f64, env: &ObservationEnvelope<T>) -> bool {
        self.time.refusal(t_sim, env).is_some()
    }

    /// Check what does not depend on the quality of an observation: a latched stop, and a control
    /// clock that went back or gave no finite time, which holds and latches `Stopped` after
    /// `max_dropout_s`. The stamp of `latest` is judged first, also during a stop, so that a frame
    /// from the future stays refused after [`Self::reset`]. [`Self::check`] includes all this; a
    /// controller that moves without calling that must call this in every step.
    pub fn check_clock<T>(
        &mut self,
        t_sim: f64,
        latest: Option<&ObservationEnvelope<T>>,
    ) -> Result<(), Halt> {
        self.refused_for = None;
        if let Some(env) = latest {
            self.time.refusal(t_sim, env);
        }
        if let Some(halt) = &self.latched {
            return Err(halt.clone());
        }
        let Some(fault) = self.time.advance(t_sim) else {
            return Ok(());
        };
        self.refused_for = Some(StopCause::ClockFault);
        let halt = fault.halt(self.cfg.max_dropout_s);
        if halt.status == ControllerStatus::Stopped {
            self.latched = Some(halt.clone());
        }
        Err(halt)
    }

    /// The halt of a step that the caller cannot control in, for `reason`. A latched stop and a clock
    /// fault come first. `cause` is the kind of the reason, if it has one.
    pub(crate) fn hold_for<T>(
        &mut self,
        t_sim: f64,
        latest: Option<&ObservationEnvelope<T>>,
        cause: Option<StopCause>,
        reason: String,
    ) -> Halt {
        if let Err(halt) = self.check_clock(t_sim, latest) {
            return halt;
        }
        self.refused_for = cause;
        Halt::hold(reason)
    }

    /// End a step of a controller for a robot with `dof` joints: every step returns through here,
    /// with the command or the error that it came to. A command goes through [`Self::judge`]. With an
    /// error there is no command, so the arm stands still, and the time counts as a hold, whatever the
    /// error: after `max_dropout_s` of it the next good step finds a latched stop.
    pub(crate) fn finish_step<T>(
        &mut self,
        t_sim: f64,
        dof: usize,
        latest: Option<&ObservationEnvelope<T>>,
        result: error::Result<RobotCommand>,
    ) -> error::Result<RobotCommand> {
        let error = match result {
            Ok(command) => return Ok(self.judge(t_sim, command)),
            Err(error) => error,
        };
        // The clock and the stamp of the frame are judged in every step, as in a good one.
        let halt = match self.check_clock(t_sim, latest) {
            Err(halt) => halt,
            Ok(()) => Halt::hold(error.to_string()),
        };
        let _ = self.judge(t_sim, halt.into_command(dof));
        Err(error)
    }

    /// Evaluate observation health at `t_sim`.
    ///
    /// Returns `Ok(effective_status)` when motion is permitted (`Valid` / `Delayed`),
    /// or the [`Halt`] when motion must stop. A lasting loss becomes a stop in [`Self::judge`].
    pub fn check<T>(
        &mut self,
        t_sim: f64,
        latest: Option<&ObservationEnvelope<T>>,
    ) -> Result<ObservationStatus, Halt> {
        self.check_with(t_sim, latest, |_| None)
    }

    /// [`Self::check`] with a criterion of the caller: `defect` returns why an otherwise healthy
    /// observation cannot be used. Such an observation counts as lost.
    pub fn check_with<T>(
        &mut self,
        t_sim: f64,
        latest: Option<&ObservationEnvelope<T>>,
        defect: impl FnOnce(&ObservationEnvelope<T>) -> Option<String>,
    ) -> Result<ObservationStatus, Halt> {
        self.check_clock(t_sim, latest)?;
        let refused = latest.and_then(|env| self.time.refusal(t_sim, env));

        let (status, age_s, has_payload) = match latest {
            None => (ObservationStatus::Lost, 0.0, false),
            Some(env) => (
                env.status,
                (t_sim - env.capture_time_s).max(0.0),
                env.payload.is_some(),
            ),
        };

        let mut cause = StopCause::ObservationLost;
        let clear_thresh_s = (self.cfg.max_stale_s - self.cfg.stale_clear_margin_s).max(0.0);
        let unhealthy_reason = if !has_payload || !status.is_usable() {
            let why = self.ambiguity.as_ref();
            Some(
                why.filter(|_| status == ObservationStatus::Ambiguous)
                    .map_or_else(
                        || format!("observation {status:?}"),
                        |why| format!("observation {status:?}: {why}"),
                    ),
            )
        } else if latest.is_some_and(|env| !(t_sim - env.capture_time_s).is_finite()) {
            // `NaN.max(0.0)` is 0, so without this an unknown age would count as fresh.
            cause = StopCause::ClockFault;
            Some("observation has no finite capture time".to_owned())
        } else if let Some(reason) = refused {
            cause = StopCause::ClockFault;
            Some(reason)
        } else if age_s > self.cfg.max_stale_s + STALE_EPS {
            self.in_stale_hold = true;
            Some(format!(
                "observation stale ({:.1} ms > {:.1} ms)",
                age_s * 1000.0,
                self.cfg.max_stale_s * 1000.0
            ))
        } else if let Some(reason) = latest.and_then(defect) {
            Some(reason)
        } else if self.has_seen_healthy && self.in_stale_hold && age_s > clear_thresh_s + STALE_EPS
        {
            Some(format!(
                "observation stale hysteresis ({:.1} ms > {:.1} ms)",
                age_s * 1000.0,
                clear_thresh_s * 1000.0
            ))
        } else if self.has_seen_healthy
            && let Some(start) = self.timer.hold_since_s()
            && (t_sim - start) < self.cfg.min_hold_s - STALE_EPS
        {
            Some(format!(
                "minimum hold dwell ({:.1} ms < {:.1} ms)",
                (t_sim - start) * 1000.0,
                self.cfg.min_hold_s * 1000.0
            ))
        } else {
            None
        };

        if let Some(reason) = unhealthy_reason {
            self.refused_for = Some(cause);
            return Err(Halt::hold(reason));
        }

        self.has_seen_healthy = true;
        self.in_stale_hold = false;
        self.note_view(t_sim, true);
        Ok(status)
    }

    /// Judge the command that the robot gets at `t_sim`: the last thing that a controller does in
    /// every step. It counts the time on hold after the rule of [`SafetyConfig`]. When that reaches
    /// `max_dropout_s`, a hold becomes a latched stop, whose reason names the hold. A second call at
    /// the same time, for a command that was changed after the first, replaces the first.
    #[must_use]
    pub fn judge(&mut self, t_sim: f64, command: RobotCommand) -> RobotCommand {
        // Motion without a check in the same step is not on a view, so a new way to move cannot
        // take away bad time by mistake.
        let on_view = self.view_used_at_s == Some(t_sim);
        let bad_s = self
            .timer
            .advance(t_sim, &command, self.refused_for, on_view);
        if command.status == ControllerStatus::Hold && bad_s >= self.cfg.max_dropout_s - STALE_EPS {
            let (cause, reason) = self.timer.last_hold();
            let what = match cause {
                Some(_) => "without usable observation",
                None => "without a possible command",
            };
            let reason = format!("latched stop after {bad_s:.2} s {what} ({reason})");
            self.latch_stop(cause.unwrap_or(StopCause::ObservationLost), reason);
        }
        match &self.latched {
            Some(halt) => halt.clone().into_command(command.joint_vel_rad_s.len()),
            None => command,
        }
    }
}

#[cfg(test)]
mod tests {
    use nalgebra::Isometry3;
    use vg_core::CameraId;

    use super::*;

    fn obs(
        capture: f64,
        status: ObservationStatus,
        payload: Option<u8>,
    ) -> ObservationEnvelope<u8> {
        ObservationEnvelope {
            seq: 1,
            camera_id: CameraId::EyeInHand,
            capture_time_s: capture,
            arrival_time_s: capture,
            frame_id: "world".to_owned(),
            assumed_world_se3_camera_at_capture: Isometry3::identity(),
            quality: 1.0,
            status,
            timings: Default::default(),
            payload,
        }
    }

    /// One step of a controller that moves whenever the check of the observation allows it.
    fn step_with(
        mon: &mut SafetyMonitor,
        t_s: f64,
        latest: Option<&ObservationEnvelope<u8>>,
        defect: impl FnOnce(&ObservationEnvelope<u8>) -> Option<String>,
    ) -> Result<ObservationStatus, Halt> {
        let checked = mon.check_with(t_s, latest, defect);
        let command = match &checked {
            Ok(_) => DlsVelocityResolver::zero_command(6, ControllerStatus::Tracking, "test"),
            Err(halt) => halt.clone().into_command(6),
        };
        let command = mon.judge(t_s, command);
        if command.status == ControllerStatus::Tracking {
            return checked;
        }
        Err(Halt {
            status: command.status,
            reason: command.reason.unwrap(),
            stop_cause: command.stop_cause,
        })
    }

    fn step(
        mon: &mut SafetyMonitor,
        t_s: f64,
        latest: Option<&ObservationEnvelope<u8>>,
    ) -> Result<ObservationStatus, Halt> {
        step_with(mon, t_s, latest, |_| None)
    }

    #[test]
    fn transitions_hold_to_latched_stop_and_resets_cleanly() {
        let mut mon = SafetyMonitor::new(SafetyConfig {
            max_stale_s: 0.2,
            max_dropout_s: 0.3,
            ..SafetyConfig::default()
        });
        assert!(
            step(
                &mut mon,
                0.0,
                Some(&obs(0.0, ObservationStatus::Valid, Some(1)))
            )
            .is_ok()
        );

        let lost = obs(0.1, ObservationStatus::Lost, None);
        assert_eq!(
            step(&mut mon, 0.1, Some(&lost)).unwrap_err().status,
            ControllerStatus::Hold
        );
        assert_eq!(
            step(&mut mon, 0.3, Some(&lost)).unwrap_err().status,
            ControllerStatus::Hold
        );
        assert_eq!(
            step(&mut mon, 0.41, Some(&lost)).unwrap_err().status,
            ControllerStatus::Stopped
        );

        // Once latched Stopped, even a recovered observation stays Stopped until reset.
        assert_eq!(
            step(
                &mut mon,
                0.5,
                Some(&obs(0.5, ObservationStatus::Valid, Some(1)))
            )
            .unwrap_err()
            .status,
            ControllerStatus::Stopped
        );

        mon.reset();
        assert!(mon.latched_stop_reason().is_none());
        assert!(
            step(
                &mut mon,
                0.55,
                Some(&obs(0.55, ObservationStatus::Valid, Some(1)))
            )
            .is_ok()
        );
    }

    #[test]
    fn staleness_hysteresis_prevents_boundary_chatter() {
        let mut mon = SafetyMonitor::new(SafetyConfig::default());
        let mut latest = obs(0.0, ObservationStatus::Valid, Some(1));
        let mut statuses = Vec::new();
        for i in 0..85 {
            let t = f64::from(i) * 0.01;
            // 25 Hz frames arriving at 240 ms delay (e.g. t=0.24 has cap=0.00, t=0.28 has cap=0.04)
            if i >= 24 && (i - 24) % 4 == 0 {
                let cap = t - 0.24;
                latest = obs(cap, ObservationStatus::Delayed, Some(1));
            }
            let st = match step(&mut mon, t, Some(&latest)) {
                Ok(_) => ControllerStatus::Tracking,
                Err(halt) => halt.status,
            };
            statuses.push(st);
            if st == ControllerStatus::Stopped {
                break;
            }
        }
        // Count transitions between Tracking and Hold after first Hold onset.
        let first_hold = statuses
            .iter()
            .position(|&s| s == ControllerStatus::Hold)
            .expect("expected Hold under 240 ms delay + 40 ms period");
        let hold_to_track = statuses[first_hold..]
            .windows(2)
            .filter(|w| w[0] == ControllerStatus::Hold && w[1] == ControllerStatus::Tracking)
            .count();
        assert_eq!(
            hold_to_track, 0,
            "expected monotonic Hold -> Stopped without chatter, got transitions: {statuses:?}"
        );
        assert_eq!(statuses.last().copied(), Some(ControllerStatus::Stopped));
    }

    #[test]
    fn non_finite_capture_time_is_not_fresh() {
        let mut mon = SafetyMonitor::new(SafetyConfig::default());
        let bad = obs(f64::NAN, ObservationStatus::Valid, Some(1));
        assert_eq!(
            step(&mut mon, 0.1, Some(&bad)).unwrap_err().status,
            ControllerStatus::Hold
        );
    }

    #[test]
    fn a_capture_time_in_the_future_is_not_fresh() {
        let mut mon = SafetyMonitor::new(SafetyConfig::default());
        // The camera clock runs 10 s ahead of the robot clock: the true age is unknown.
        let ahead = |t: f64| obs(t + 10.0, ObservationStatus::Valid, Some(1));
        assert!(!mon.is_fresh(0.1, &ahead(0.1)));
        let Halt { status, reason, .. } = step(&mut mon, 0.1, Some(&ahead(0.1))).unwrap_err();
        assert_eq!(status, ControllerStatus::Hold);
        assert!(reason.contains("ahead"), "{reason}");
        // It escalates like any other loss.
        assert_eq!(
            step(&mut mon, 0.65, Some(&ahead(0.65))).unwrap_err().status,
            ControllerStatus::Stopped
        );
    }

    #[test]
    fn clock_jitter_within_the_tolerance_stays_healthy() {
        let mut mon = SafetyMonitor::new(SafetyConfig::default());
        // 30 ms is the camera-to-robot clock offset the simulated clock-error runs use.
        let early = obs(0.13, ObservationStatus::Valid, Some(1));
        assert!(mon.is_fresh(0.1, &early));
        assert!(step(&mut mon, 0.1, Some(&early)).is_ok());
    }

    /// Drive `mon` for 1 s at 100 Hz with a 20 Hz camera whose clock is `offset_s` ahead and whose
    /// frames arrive at once. Returns when it latched the stop, and how often it allowed motion.
    fn with_clock_offset(offset_s: f64) -> (Option<f64>, usize) {
        let mut mon = SafetyMonitor::new(SafetyConfig::default());
        let (mut stopped, mut allowed) = (None, 0);
        for i in 0..100_u32 {
            let t = f64::from(i) * 0.01;
            let mut env = obs(
                f64::from(i / 5) * 0.05 + offset_s,
                ObservationStatus::Valid,
                Some(1),
            );
            env.seq = u64::from(i / 5);
            match step(&mut mon, t, Some(&env)) {
                Ok(_) => allowed += 1,
                Err(halt) if halt.stop_cause.is_some() && stopped.is_none() => stopped = Some(t),
                Err(_) => {}
            }
        }
        (stopped, allowed)
    }

    #[test]
    fn a_refused_frame_is_refused_for_good() {
        // Each frame is seen five times, and its lead shrinks by 10 ms each time.
        for offset_s in [0.05, 0.06, 0.08, 0.10] {
            let (stopped, allowed) = with_clock_offset(offset_s);
            assert_eq!(allowed, 0, "offset {offset_s}");
            // The default dropout limit.
            assert_eq!(stopped, Some(0.5), "offset {offset_s}");
        }
        assert_eq!(with_clock_offset(0.03), (None, 100));
    }

    #[test]
    fn a_control_clock_that_jumps_back_holds_and_then_stops() {
        let mut mon = SafetyMonitor::new(SafetyConfig::default());
        let good = |seq: u64, t: f64| ObservationEnvelope {
            seq,
            ..obs(t, ObservationStatus::Valid, Some(1))
        };
        assert!(step(&mut mon, 5.0, Some(&good(1, 5.0))).is_ok());
        // Good frames in the new time base do not help: no age or timer can be trusted.
        for (i, expected) in [(0, "hold"), (10, "hold"), (49, "hold"), (50, "stop")] {
            let t = 4.0 + f64::from(i) * 0.01;
            let Halt { status, reason, .. } = step(&mut mon, t, Some(&good(2, t))).unwrap_err();
            let stop = status == ControllerStatus::Stopped;
            assert_eq!(if stop { "stop" } else { "hold" }, expected, "t = {t}");
            assert!(reason.contains("control clock"), "{reason}");
        }
        mon.reset();
        assert!(step(&mut mon, 1.0, Some(&good(3, 1.0))).is_ok());
    }

    #[test]
    fn a_control_clock_that_keeps_jumping_back_still_stops() {
        let mut mon = SafetyMonitor::new(SafetyConfig::default());
        let mut last = ControllerStatus::Tracking;
        for i in 0..200_u32 {
            // 10 ms forwards, then 10 ms back.
            let t = 1.0 + 0.01 * f64::from(i % 2);
            if let Err(halt) = step(
                &mut mon,
                t,
                Some(&obs(t, ObservationStatus::Valid, Some(1))),
            ) {
                last = halt.status;
            }
        }
        assert_eq!(last, ControllerStatus::Stopped);
    }

    #[test]
    fn a_control_time_that_is_not_finite_is_a_clock_fault() {
        for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            let mut mon = SafetyMonitor::new(SafetyConfig::default());
            let mut check = |t: f64, at: f64| {
                step(
                    &mut mon,
                    t,
                    Some(&obs(at, ObservationStatus::Valid, Some(1))),
                )
            };
            assert!(check(1.0, 1.0).is_ok());
            let Halt { status, reason, .. } = check(bad, 1.01).unwrap_err();
            assert_eq!(status, ControllerStatus::Hold, "{bad}");
            assert!(reason.contains("control clock"), "{reason}");
            // The fault is timed from the last finite time, and good frames do not clear it.
            assert_eq!(
                check(1.4, 1.4).unwrap_err().status,
                ControllerStatus::Hold,
                "{bad}"
            );
            assert_eq!(
                check(1.52, 1.5).unwrap_err().status,
                ControllerStatus::Stopped,
                "{bad}"
            );
            // The frames themselves were not to blame.
            mon.reset();
            assert!(
                step(
                    &mut mon,
                    1.53,
                    Some(&obs(1.01, ObservationStatus::Valid, Some(1)))
                )
                .unwrap_err()
                .reason
                .contains("stale")
            );
        }
    }

    #[test]
    fn a_frame_refused_during_a_stop_stays_refused_after_a_reset() {
        let mut mon = SafetyMonitor::new(SafetyConfig::default());
        mon.latch_stop(StopCause::CalibrationFault, "test".to_owned());
        let ahead = obs(1.06, ObservationStatus::Valid, Some(1));
        assert!(step(&mut mon, 1.0, Some(&ahead)).is_err());
        mon.reset();
        let Halt { status, reason, .. } = step(&mut mon, 1.04, Some(&ahead)).unwrap_err();
        assert_eq!(status, ControllerStatus::Hold);
        assert!(reason.contains("ahead of the control clock"), "{reason}");
    }

    #[test]
    fn an_ambiguous_observation_is_explained_in_the_hold_and_in_the_stop() {
        let mut mon = SafetyMonitor::new(SafetyConfig::default());
        mon.explain_ambiguity("two readings differ");
        let reason = |mon: &mut SafetyMonitor, t: f64, status| {
            step(mon, t, Some(&obs(t, status, Some(1))))
                .unwrap_err()
                .reason
        };
        assert!(!reason(&mut mon, 0.0, ObservationStatus::Lost).contains("differ"));
        assert!(reason(&mut mon, 0.1, ObservationStatus::Ambiguous).contains("differ"));
        assert!(reason(&mut mon, 0.6, ObservationStatus::Ambiguous).contains("differ"));
        assert!(mon.latched_stop_reason().unwrap().contains("differ"));
    }

    /// Every way to a stop names its cause, a hold names none, and the first stop keeps its cause.
    #[test]
    fn every_stop_names_its_cause() {
        type Frame = fn(f64) -> ObservationEnvelope<u8>;
        let cases: [(&str, Frame, StopCause); 5] = [
            (
                "lost",
                |t| obs(t, ObservationStatus::Lost, None),
                StopCause::ObservationLost,
            ),
            (
                "stale",
                |_| obs(-1.0, ObservationStatus::Valid, Some(1)),
                StopCause::ObservationLost,
            ),
            (
                "refused by the caller",
                |t| obs(t, ObservationStatus::Delayed, Some(1)),
                StopCause::ObservationLost,
            ),
            (
                "stamp in the future",
                |t| obs(t + 1.0, ObservationStatus::Valid, Some(1)),
                StopCause::ClockFault,
            ),
            (
                "stamp not a number",
                |_| obs(f64::NAN, ObservationStatus::Valid, Some(1)),
                StopCause::ClockFault,
            ),
        ];
        for (what, frame, cause) in cases {
            let mut mon = SafetyMonitor::new(SafetyConfig::default());
            let mut check = |t: f64| {
                let unusable = |env: &ObservationEnvelope<u8>| {
                    (env.status == ObservationStatus::Delayed).then(|| "test".to_owned())
                };
                step_with(&mut mon, t, Some(&frame(t)), unusable).unwrap_err()
            };
            let hold = check(0.0);
            assert_eq!(hold.status, ControllerStatus::Hold, "{what}");
            assert_eq!(hold.stop_cause, None, "{what}");
            assert_eq!(check(0.6).stop_cause, Some(cause), "{what}");
            let command = check(0.7).into_command(6);
            assert_eq!(command.status, ControllerStatus::Stopped, "{what}");
            assert_eq!(command.stop_cause, Some(cause), "{what}");
            assert_eq!(command.joint_vel_rad_s, [0.0; 6], "{what}");
        }

        let mut mon = SafetyMonitor::new(SafetyConfig::default());
        mon.latch_stop(StopCause::CalibrationFault, "first".to_owned());
        mon.latch_stop(StopCause::ClockFault, "second".to_owned());
        let lost = obs(9.0, ObservationStatus::Lost, None);
        let halt = step(&mut mon, 9.0, Some(&lost)).unwrap_err();
        assert_eq!(
            (halt.stop_cause, halt.reason.as_str()),
            (Some(StopCause::CalibrationFault), "first")
        );
    }

    /// Drive a monitor with the default limits at 100 Hz for `steps` steps. `good` says in which of
    /// them the image is fresh and shows the target; in the others it is lost. Returns the step of
    /// the stop.
    fn stops_at(steps: u32, good: impl Fn(u32) -> bool) -> Option<u32> {
        let mut mon = SafetyMonitor::new(SafetyConfig::default());
        (0..steps).find(|&i| {
            let t = f64::from(i) * 0.01;
            let status = match good(i) {
                true => ObservationStatus::Valid,
                false => ObservationStatus::Lost,
            };
            let halt = step(&mut mon, t, Some(&obs(t, status, Some(1)))).err();
            halt.is_some_and(|halt| halt.status == ControllerStatus::Stopped)
        })
    }

    #[test]
    fn a_continuous_loss_stops_the_robot_at_the_dropout_limit() {
        // 0.5 s after its start, and a long healthy time before it saves nothing up.
        for start in [0, 1, 100, 60_000] {
            assert_eq!(stops_at(start + 100, |i| i < start), Some(start + 50));
        }
        // The same with other control steps (s): the first step at or after the limit.
        for (dt_s, steps) in [(0.001, 500), (0.003, 167), (0.004, 125), (0.02, 25)] {
            let mut mon = SafetyMonitor::new(SafetyConfig::default());
            for i in 0..=steps {
                let t = 2.0 + f64::from(i) * dt_s;
                let halt = step(&mut mon, t, None).unwrap_err();
                let stopped = halt.status == ControllerStatus::Stopped;
                assert_eq!(stopped, i == steps, "step {i} of {dt_s} s");
            }
        }
    }

    /// 0.45 s without the target, then a good image for `n` control steps, again and again. After
    /// the first gap 0.05 s are left, and `n` steps of 0.01 s come back.
    #[test]
    fn single_good_frames_between_long_losses_do_not_prevent_the_stop() {
        for (n, stop) in [(1, 45 + 1 + 6), (4, 45 + 4 + 9), (20, 45 + 20 + 25)] {
            let good = |i: u32| i % (45 + n) >= 45;
            assert_eq!(stops_at(1000, good), Some(stop), "{n} good steps");
        }
    }

    /// As much good time as bad time never adds up to a stop. A little more bad time does: 0.26 s
    /// against 0.24 s leaves 0.02 s each time. The 13th gap ends exactly at 0.5 s, where a good image
    /// comes and the robot moves on. The 14th begins with 0.26 s and reaches the limit.
    #[test]
    fn alternating_halves_do_not_stop_the_robot_but_more_loss_than_view_does() {
        assert_eq!(stops_at(6000, |i| i % 50 >= 25), None);
        assert_eq!(stops_at(6000, |i| i % 50 >= 26), Some(13 * 50 + 24));
        assert_eq!(stops_at(6000, |i| i % 50 >= 24), None);
    }

    #[test]
    fn a_control_clock_that_jumps_forward_gives_no_credit() {
        let good = |t: f64| obs(t, ObservationStatus::Valid, Some(1));
        // 10 s pass in one step while the robot holds. That is a hold of 10 s. A good image lets the
        // robot move, but takes almost nothing away, so the next loss stops it at once.
        let mut mon = SafetyMonitor::new(SafetyConfig::default());
        assert!(step(&mut mon, 1.0, Some(&good(1.0))).is_ok());
        assert!(step(&mut mon, 1.01, None).is_err());
        assert!(step(&mut mon, 11.01, Some(&good(11.01))).is_ok());
        let halt = step(&mut mon, 11.02, None).unwrap_err();
        assert_eq!(halt.stop_cause, Some(StopCause::ObservationLost));
        assert!(halt.reason.contains("observation Lost"), "{}", halt.reason);

        // 0.45 s on hold, then 10 s in one step of motion. Nobody looked during these 10 s, and one
        // image vouches for 0.25 s at most: 0.2 s of the hold stay, and 0.3 s are left.
        let mut mon = SafetyMonitor::new(SafetyConfig::default());
        for i in 0..45 {
            assert!(step(&mut mon, 1.0 + f64::from(i) * 0.01, None).is_err());
        }
        for t in [1.45, 11.45] {
            assert!(step(&mut mon, t, Some(&good(t))).is_ok(), "t = {t} s");
        }
        let lost = |i: u32| 11.46 + f64::from(i) * 0.01;
        // One of the steps between was good as well: 0.01 s more.
        let stop = (0..100).find(|&i| {
            let halt = step(&mut mon, lost(i), None).unwrap_err();
            halt.status == ControllerStatus::Stopped
        });
        assert_eq!(stop, Some(31));
    }

    /// The robot holds for 0.3 s and then moves for 2 s, on good images or on a prediction, which does
    /// not ask for a check. Then it holds again. Only the images give back the full 0.5 s.
    #[test]
    fn motion_on_a_prediction_neither_adds_nor_takes_away() {
        for (on_images, stop) in [(true, 230 + 50), (false, 230 + 20)] {
            let mut mon = SafetyMonitor::new(SafetyConfig::default());
            let stopped = (0..400_u32).find(|&i| {
                let t = f64::from(i) * 0.01;
                let moves = (30..230).contains(&i);
                let halt = if moves && !on_images {
                    assert!(mon.check_clock::<u8>(t, None).is_ok());
                    let go = DlsVelocityResolver::zero_command(6, ControllerStatus::Tracking, "");
                    let status = mon.judge(t, go).status;
                    assert_eq!(status, ControllerStatus::Tracking);
                    None
                } else {
                    let good = obs(t, ObservationStatus::Valid, Some(1));
                    step(&mut mon, t, moves.then_some(&good)).err()
                };
                halt.is_some_and(|halt| halt.status == ControllerStatus::Stopped)
            });
            assert_eq!(stopped, Some(stop), "on images: {on_images}");
        }
    }

    /// With a limit of 0 s the robot stops in the first step on hold, and not before that.
    #[test]
    fn only_a_robot_on_hold_is_stopped() {
        let mut mon = SafetyMonitor::new(SafetyConfig {
            max_dropout_s: 0.0,
            ..SafetyConfig::default()
        });
        for i in 0..5 {
            let t = f64::from(i) * 0.01;
            let good = obs(t, ObservationStatus::Valid, Some(1));
            assert!(step(&mut mon, t, Some(&good)).is_ok(), "{t}");
        }
        let lost = obs(0.05, ObservationStatus::Lost, None);
        let halt = step(&mut mon, 0.05, Some(&lost)).unwrap_err();
        assert_eq!(halt.status, ControllerStatus::Stopped);
    }
}
