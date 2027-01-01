//! Robot states and observations of an edge in, commands out.

use etendue_kinematics::RobotModel;
use nalgebra::Isometry3;
use vg_control::{
    ContourControlConfig, ContourFollowerController, GuidedPoint, MAX_CAPTURE_LEAD_S,
};
use vg_core::{
    AssumedCalibration, ControllerStatus, LocalEdgeObservation, ObservationEnvelope,
    ObservationStatus, RobotCommand, StopCause,
};

use super::update::{ContourNotice, ContourUpdate};
use crate::error::{Result, RuntimeError};
use crate::newest::NewestObservation;
use crate::robot::{GuideCommand, JointHistory, MAX_EXTRAPOLATION_S, RobotState, TIME_EPS_S};

/// What is known of a loss, for the reason of a hold or a stop.
#[derive(Clone, Debug, Default)]
struct LossReport {
    latest: Option<String>,
    at_stop: Option<Option<String>>,
}

impl LossReport {
    /// Add the report to the reason of `command` if that holds or stops the robot. A stop keeps the
    /// report of the moment when it came.
    fn explain(&mut self, command: &mut RobotCommand) {
        let report = match command.status {
            ControllerStatus::Hold => &self.latest,
            ControllerStatus::Stopped => self.at_stop.get_or_insert_with(|| self.latest.clone()),
            _ => return,
        };
        if let (Some(reason), Some(report)) = (&mut command.reason, report) {
            *reason = format!("{reason}; {report}");
        }
    }
}

/// Brings a tool tip or the wrist camera along an edge. It owns what has to be known between two
/// control steps: the recent robot states, the newest observation, the filter and the stop rules.
///
/// Call [`Self::command`] at the rate of the robot. It takes no image and does not wait for one.
#[derive(Clone, Debug)]
pub struct ContourGuide {
    robot: RobotModel,
    assumed: AssumedCalibration,
    controller: ContourFollowerController,
    max_age_s: f64,
    command_validity_s: f64,
    joints: JointHistory,
    /// The clock of the robot states went back or gave no finite time.
    state_clock_fault: Option<String>,
    newest: NewestObservation<LocalEdgeObservation>,
    /// The number that `newest` came with.
    newest_number: u64,
    /// How many observations have arrived, also before a restart.
    arrived: u64,
    loss: LossReport,
}

impl ContourGuide {
    /// A guide for `robot` that holds `point` over the edge. Each of its commands is valid for
    /// `command_validity_s`; take a few control periods, so that one late call does not stop the arm.
    ///
    /// # Errors
    /// [`RuntimeError::MissingRole`] without a wrist camera if `point` is the camera, and
    /// [`RuntimeError::InvalidSetting`] for a validity that is not a positive time.
    pub fn new(
        robot: RobotModel,
        assumed: AssumedCalibration,
        point: GuidedPoint,
        control: ContourControlConfig,
        command_validity_s: f64,
    ) -> Result<Self> {
        if let GuidedPoint::Camera { .. } = point {
            assumed.wrist_camera()?;
        }
        if !(command_validity_s.is_finite() && command_validity_s > 0.0) {
            return Err(RuntimeError::InvalidSetting(format!(
                "a command cannot be valid for {command_validity_s} s"
            )));
        }
        Ok(Self {
            joints: JointHistory::new(robot.dof()),
            robot,
            assumed,
            controller: ContourFollowerController::new(control, point),
            max_age_s: control.safety.max_stale_s,
            command_validity_s,
            state_clock_fault: None,
            newest: NewestObservation::default(),
            newest_number: 0,
            arrived: 0,
            loss: LossReport::default(),
        })
    }

    /// Take a new robot state. One with the time of the newest state replaces it.
    ///
    /// # Errors
    /// [`RuntimeError::RobotState`] for a state that cannot be used; it is not stored. A wrong number of
    /// joints or an angle that is not finite changes nothing else. A time that goes back or is not
    /// finite is a fault of the clock: the following commands hold and then stop the arm, until
    /// [`Self::restart`].
    pub fn push_robot_state(&mut self, state: RobotState) -> Result<()> {
        let (t_s, newest_s) = (state.t_s, self.joints.newest().map(|s| s.t_s));
        let joints_are_good =
            state.q.len() == self.robot.dof() && state.q.iter().all(|q| q.is_finite());
        let clock_is_good = t_s.is_finite() && newest_s.is_none_or(|newest_s| t_s >= newest_s);
        let result = self.joints.push(state);
        if joints_are_good
            && !clock_is_good
            && let Err(why) = &result
        {
            self.state_clock_fault
                .get_or_insert_with(|| why.to_string());
        }
        result
    }

    /// Pose of the wrist camera in the world at `t_s`, the time stamp of an exposure, for
    /// [`ContourFrame`](crate::ContourFrame).
    ///
    /// # Errors
    /// [`RuntimeError::MissingRole`] without a wrist camera, and [`RuntimeError::RobotState`] for a time
    /// that the robot states do not cover. Without a pose the image cannot be used.
    pub fn camera_pose_at(&self, t_s: f64) -> Result<Isometry3<f64>> {
        let camera = self.assumed.wrist_camera()?;
        Ok(self.robot.tcp_pose(&self.joints.at(t_s)?) * camera.parent_se3_camera)
    }

    /// Poses of the left and the right eye of the wrist stereo pair, as [`Self::camera_pose_at`].
    ///
    /// # Errors
    /// As [`Self::camera_pose_at`], for the stereo pair.
    pub fn stereo_poses_at(&self, t_s: f64) -> Result<[Isometry3<f64>; 2]> {
        let rig = self.assumed.wrist_stereo()?;
        let world_se3_tool0 = self.robot.tcp_pose(&self.joints.at(t_s)?);
        Ok([&rig.left, &rig.right].map(|eye| world_se3_tool0 * eye.parent_se3_camera))
    }

    /// Take the result of an image. It arrives at `t_now_s` and takes the place of the one before.
    ///
    /// An observation from the future, or one that is too old, is taken as well: the commands say that
    /// it is refused, and why.
    ///
    /// # Errors
    /// [`RuntimeError::Frame`] for an arrival time that is not finite, and for an observation that is
    /// not newer than the one before: neither its number nor its time stamp is above. Nothing changes.
    pub fn push_update(&mut self, t_now_s: f64, mut update: ContourUpdate) -> Result<()> {
        if !t_now_s.is_finite() {
            return Err(RuntimeError::Frame(format!("it arrives at {t_now_s} s")));
        }
        let ObservationEnvelope {
            seq,
            capture_time_s,
            ..
        } = update.observation;
        let is_newer = |newest: &ObservationEnvelope<_>| {
            seq > self.newest_number || capture_time_s > newest.capture_time_s
        };
        if let Some(newest) = self.newest.latest()
            && !self.newest.came_from_future()
            && !is_newer(newest)
        {
            return Err(RuntimeError::Frame(format!(
                "observation {seq} of {capture_time_s} s arrives after observation {} of {} s",
                self.newest_number, newest.capture_time_s
            )));
        }
        for notice in &update.notices {
            match notice {
                ContourNotice::Ambiguity { why } => self.controller.explain_ambiguity(why),
                ContourNotice::CalibrationFault { detail, .. } => self
                    .controller
                    .latch_stop(StopCause::CalibrationFault, detail.clone()),
                ContourNotice::Relocalized { .. } => self.controller.reset_after_recovery(),
                ContourNotice::FoundAgain => {}
            }
        }
        self.loss.latest = update.loss;
        update.observation.arrival_time_s = t_now_s;
        // The controller tells observations apart by their number, and a new perceiver counts from 1.
        self.newest_number = seq;
        self.arrived += 1;
        update.observation.seq = self.arrived;
        self.controller.note_arrival(t_now_s, &update.observation);
        self.newest.put(t_now_s, update.observation);
        Ok(())
    }

    /// The command for `t_now_s`, from the newest robot state and the newest observation.
    ///
    /// A command always comes with a status. Without a usable observation, without a robot state that is
    /// at most [`MAX_EXTRAPOLATION_S`] old, and after a fault of a clock it is a hold, and a stop when
    /// that lasts for `max_dropout_s` of the control settings. The stop stays until [`Self::restart`].
    ///
    /// # Errors
    /// [`RuntimeError::Control`] if the controller finds no joint velocities. There is no command then,
    /// and the last one is not extended: the host stops the arm when its validity ends. The time counts
    /// as a hold.
    pub fn command(&mut self, t_now_s: f64) -> Result<GuideCommand> {
        let newest = self.newest.latest();
        let mut command = match joints_for(&self.joints, self.state_clock_fault.as_ref(), t_now_s) {
            Ok(q) => self
                .controller
                .step(t_now_s, &self.robot, q, &self.assumed, newest)?,
            Err((cause, why)) => {
                self.controller
                    .hold(t_now_s, self.robot.dof(), newest, cause, why)
            }
        };
        self.loss.explain(&mut command);
        Ok(GuideCommand {
            issued_at_s: t_now_s,
            valid_until_s: t_now_s + self.command_validity_s,
            command,
        })
    }

    /// The observation that arrived last, whatever its status and age.
    #[must_use]
    pub const fn newest_observation(&self) -> Option<&ObservationEnvelope<LocalEdgeObservation>> {
        self.newest.latest()
    }

    /// Status of the newest observation at `t_now_s` as the commands see it; `None` before the first.
    #[must_use]
    pub fn observation_status(&self, t_now_s: f64) -> Option<ObservationStatus> {
        self.newest.status(t_now_s, self.max_age_s)
    }

    /// Whether the last command moved on a prediction of the filter, because the newest image did not
    /// show the edge.
    #[must_use]
    pub const fn last_command_was_predicted(&self) -> bool {
        self.controller.last_step_was_predicted()
    }

    /// End a stop, and begin in a new time base: robot states, the newest observation, filter and timers
    /// are forgotten. An observation that was refused for its time stamp stays refused. Call it when
    /// somebody has removed the cause of the stop.
    pub fn restart(&mut self) {
        self.controller.reset_safety();
        self.joints.clear();
        self.state_clock_fault = None;
        self.newest = NewestObservation::default();
        self.loss = LossReport::default();
    }
}

/// The joint angles to control with at `t_now_s`, or the reason why there are none, with its kind if it
/// has one. `clock_fault` is that of the robot states.
fn joints_for<'a>(
    joints: &'a JointHistory,
    clock_fault: Option<&String>,
    t_now_s: f64,
) -> std::result::Result<&'a [f64], (Option<StopCause>, String)> {
    let clock = Some(StopCause::ClockFault);
    if let Some(why) = clock_fault {
        return Err((clock, why.clone()));
    }
    let lost = Some(StopCause::RobotStateLost);
    let Some(newest) = joints.newest() else {
        return Err((lost, "no robot state has arrived yet".to_owned()));
    };
    // The controller judges a control time that is not finite: with it, no comparison holds.
    let age_s = t_now_s - newest.t_s;
    let [age_ms, lead_ms] = [age_s, -age_s].map(|s| s * 1000.0);
    if -age_s > MAX_CAPTURE_LEAD_S + TIME_EPS_S {
        let limit_ms = MAX_CAPTURE_LEAD_S * 1000.0;
        return Err((
            clock,
            format!(
                "robot state is {lead_ms:.1} ms ahead of the control clock (limit {limit_ms:.1} ms)"
            ),
        ));
    }
    if age_s > MAX_EXTRAPOLATION_S + TIME_EPS_S {
        let limit_ms = MAX_EXTRAPOLATION_S * 1000.0;
        return Err((
            lost,
            format!("robot state stale ({age_ms:.1} ms > {limit_ms:.1} ms)"),
        ));
    }
    Ok(&newest.q)
}
