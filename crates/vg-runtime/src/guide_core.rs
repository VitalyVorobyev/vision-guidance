//! What every guide does around its controller, whatever it guides by.

use etendue_kinematics::RobotModel;
use nalgebra::Isometry3;
use vg_control::{ControlError, DlsConfig, MAX_CAPTURE_LEAD_S};
use vg_core::{
    AssumedCalibration, ControllerStatus, ObservationEnvelope, ObservationStatus, RobotCommand,
    StopCause,
};

use crate::error::{Result, RuntimeError};
use crate::newest::NewestObservation;
use crate::robot::{
    AtTime, GuideCommand, JointHistory, MAX_EXTRAPOLATION_S, RobotState, TIME_EPS_S,
};
use crate::settings::check_motion;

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

/// Robot states, the newest observation with payload `T`, and the rules for their times.
///
/// Every guide owns one beside its controller, and passes its calls on:
///
/// - [`Self::push_robot_state`], and [`Self::at`] or one of the camera poses for an exposure;
/// - [`Self::take`] for an observation. The guide then tells its controller what the [`Arrival`] says;
/// - [`Self::command`] with a closure that asks the controller, which has a step for known joint angles
///   and a hold for unknown ones;
/// - [`Self::restart`], beside the restart of the controller.
///
/// It knows no controller, so a guide keeps the concrete type of its own one.
#[derive(Clone, Debug)]
pub(crate) struct GuideCore<T> {
    robot: RobotModel,
    assumed: AssumedCalibration,
    command_validity_s: f64,
    joints: JointHistory,
    /// The clock of the robot states went back or gave no finite time.
    state_clock_fault: Option<String>,
    newest: NewestObservation<T>,
    /// Which start of the track the last observation belongs to.
    track: Option<u64>,
    /// How many observations have arrived, also before a restart.
    arrived: u64,
    loss: LossReport,
}

/// What a controller has to know of an observation that [`GuideCore::take`] accepted.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Arrival {
    /// The time at which its stamp is judged (s): that of the first arrival if it was refused before.
    pub judged_s: f64,
    /// It does not continue the track of the one before.
    pub is_new_track: bool,
    /// Its image was exposed at another time than that of the one before. A result may come more than
    /// once, and who counts images must count it once.
    pub is_new_exposure: bool,
}

/// What a controller has for the command of one control period.
#[derive(Debug)]
pub(crate) struct Tick<'a, T> {
    /// Time of the command (s). Not finite if the control clock is at fault; the answer is not sent
    /// then, but the controller has to hear of it.
    pub t_s: f64,
    pub robot: &'a RobotModel,
    pub assumed: &'a AssumedCalibration,
    /// The newest observation, whatever its status and age.
    pub newest: Option<&'a ObservationEnvelope<T>>,
    /// The joint angles to control with (rad).
    pub joints: std::result::Result<&'a [f64], NoJoints>,
}

/// Why there are no joint angles to control with.
#[derive(Clone, Debug)]
pub(crate) struct NoJoints {
    pub cause: StopCause,
    pub reason: String,
}

/// The answer to a step in which the controller failed with `why`, and then held with the command
/// `held`: the error, until the time on hold is over and `held` is a stop.
pub(crate) fn error_until_stop(
    held: RobotCommand,
    why: ControlError,
) -> vg_control::Result<RobotCommand> {
    match held.status {
        ControllerStatus::Stopped => Ok(held),
        _ => Err(why),
    }
}

impl<T> GuideCore<T> {
    /// `dls` is that of the controller, which every guide has. It is only checked here. The stop rules are
    /// for [`check_safety`](crate::settings::check_safety), because not every controller has the same ones.
    ///
    /// # Errors
    /// [`RuntimeError::InvalidSetting`] as [`check_motion`] has it.
    pub fn new(
        robot: RobotModel,
        assumed: AssumedCalibration,
        dls: &DlsConfig,
        command_validity_s: f64,
    ) -> Result<Self> {
        check_motion(dls, command_validity_s)?;
        Ok(Self {
            joints: JointHistory::new(robot.dof()),
            robot,
            assumed,
            command_validity_s,
            state_clock_fault: None,
            newest: NewestObservation::default(),
            track: None,
            arrived: 0,
            loss: LossReport::default(),
        })
    }

    pub const fn assumed(&self) -> &AssumedCalibration {
        &self.assumed
    }

    pub const fn robot(&self) -> &RobotModel {
        &self.robot
    }

    /// The joint angles of the newest robot state (rad), whatever its age.
    pub fn newest_joints(&self) -> Option<&[f64]> {
        self.joints.newest().map(|state| state.q.as_slice())
    }

    /// Take a new robot state, and remember a fault of its clock.
    ///
    /// # Errors
    /// As [`JointHistory::push`].
    pub fn push_robot_state(&mut self, state: RobotState) -> Result<()> {
        let joints_are_good =
            state.q.len() == self.robot.dof() && state.q.iter().all(|q| q.is_finite());
        let result = self.joints.push(state);
        // With good joints, only the time can be at fault.
        if let Err(why @ RuntimeError::RobotState(_)) = &result
            && joints_are_good
        {
            self.state_clock_fault
                .get_or_insert_with(|| why.to_string());
        }
        result
    }

    /// Something that follows from the joint angles (rad) at `t_s`: a pose of a camera or a tool, or
    /// where the arm is in the image of a fixed camera.
    ///
    /// # Errors
    /// As [`JointHistory::at`].
    pub fn at<U>(&self, t_s: f64, of: impl FnOnce(&RobotModel, &[f64]) -> U) -> Result<AtTime<U>> {
        let joints = self.joints.at(t_s)?;
        Ok(joints.map(|q| of(&self.robot, &q)))
    }

    /// Pose of the wrist camera in the world at `t_s`.
    ///
    /// # Errors
    /// [`RuntimeError::MissingRole`] without a wrist camera, and as [`Self::at`].
    pub fn camera_pose_at(&self, t_s: f64) -> Result<AtTime<Isometry3<f64>>> {
        let camera = self.assumed.wrist_camera()?;
        self.at(t_s, |robot, q| robot.tcp_pose(q) * camera.parent_se3_camera)
    }

    /// Poses of the left and the right eye of the wrist stereo pair in the world at `t_s`.
    ///
    /// # Errors
    /// [`RuntimeError::MissingRole`] without the pair, and as [`Self::at`].
    pub fn stereo_poses_at(&self, t_s: f64) -> Result<AtTime<[Isometry3<f64>; 2]>> {
        let rig = self.assumed.wrist_stereo()?;
        self.at(t_s, |robot, q| {
            let world_se3_tool0 = robot.tcp_pose(q);
            [&rig.left, &rig.right].map(|eye| world_se3_tool0 * eye.parent_se3_camera)
        })
    }

    /// Take an observation that arrives at `t_now_s`, in place of the one before. It gets the time of
    /// its arrival and its number. `loss` is what its status does not say, for the reason of a hold or a
    /// stop.
    ///
    /// One from the future, or one that is too old, is taken as well: the controller refuses it and says
    /// so.
    ///
    /// # Errors
    /// [`RuntimeError::Frame`] for an arrival time that is not finite, and for an observation that was
    /// exposed before the newest one whose time stamp was good. Nothing changes.
    pub fn take(
        &mut self,
        t_now_s: f64,
        mut observation: ObservationEnvelope<T>,
        track: u64,
        loss: Option<String>,
    ) -> Result<Arrival> {
        if !t_now_s.is_finite() {
            return Err(RuntimeError::Frame(format!("it arrives at {t_now_s} s")));
        }
        // A stamp from the future orders nothing: every later image would be refused.
        let stamp_s = observation.capture_time_s;
        if let Some(good_s) = self
            .newest
            .newest_good_s()
            .filter(|&good_s| stamp_s < good_s)
        {
            return Err(RuntimeError::Frame(format!(
                "its observation is {:.1} ms older than the newest one",
                (good_s - stamp_s) * 1000.0
            )));
        }
        let arrival = Arrival {
            judged_s: self.newest.judged_at(t_now_s, stamp_s),
            is_new_track: self.track.replace(track).is_some_and(|old| old != track),
            is_new_exposure: (self.newest.latest()).is_none_or(|old| old.capture_time_s != stamp_s),
        };
        self.loss.latest = loss;
        observation.arrival_time_s = t_now_s;
        // The controllers tell observations apart by their number, and a new perceiver counts from 1.
        self.arrived += 1;
        observation.seq = self.arrived;
        self.newest.put(t_now_s, observation);
        Ok(arrival)
    }

    /// The command for `t_now_s`: what `controller` answers, with the report of the loss and the time
    /// for which it holds.
    ///
    /// # Errors
    /// [`RuntimeError::Control`] if the controller finds no command, and [`RuntimeError::ControlTime`]
    /// for a time that is not finite, of which the controller hears too.
    pub fn command(
        &mut self,
        t_now_s: f64,
        controller: impl FnOnce(Tick<'_, T>) -> vg_control::Result<RobotCommand>,
    ) -> Result<GuideCommand> {
        let joints = if t_now_s.is_finite() {
            self.joints_for(t_now_s)
        } else {
            Err(NoJoints {
                cause: StopCause::ClockFault,
                reason: String::new(),
            })
        };
        let command = controller(Tick {
            t_s: t_now_s,
            robot: &self.robot,
            assumed: &self.assumed,
            newest: self.newest.latest(),
            joints,
        });
        if !t_now_s.is_finite() {
            return Err(RuntimeError::ControlTime(format!("it is {t_now_s} s")));
        }
        let mut command = command?;
        self.loss.explain(&mut command);
        Ok(GuideCommand {
            issued_at_s: t_now_s,
            valid_until_s: t_now_s + self.command_validity_s,
            command,
        })
    }

    /// The joint angles to control with at `t_now_s`, or the reason why there are none.
    fn joints_for(&self, t_now_s: f64) -> std::result::Result<&[f64], NoJoints> {
        let none = |cause, reason| Err(NoJoints { cause, reason });
        if let Some(why) = &self.state_clock_fault {
            return none(StopCause::ClockFault, why.clone());
        }
        let Some(newest) = self.joints.newest() else {
            let reason = "no robot state has arrived yet".to_owned();
            return none(StopCause::RobotStateLost, reason);
        };
        let age_s = t_now_s - newest.t_s;
        let [age_ms, lead_ms] = [age_s, -age_s].map(|s| s * 1000.0);
        if -age_s > MAX_CAPTURE_LEAD_S + TIME_EPS_S {
            let limit_ms = MAX_CAPTURE_LEAD_S * 1000.0;
            let reason = format!(
                "robot state is {lead_ms:.1} ms ahead of the control clock (limit {limit_ms:.1} ms)"
            );
            return none(StopCause::ClockFault, reason);
        }
        if age_s > MAX_EXTRAPOLATION_S + TIME_EPS_S {
            let limit_ms = MAX_EXTRAPOLATION_S * 1000.0;
            let reason = format!("robot state stale ({age_ms:.1} ms > {limit_ms:.1} ms)");
            return none(StopCause::RobotStateLost, reason);
        }
        Ok(&newest.q)
    }

    /// The start of the track that the newest observation belongs to; `None` before the first.
    pub const fn track(&self) -> Option<u64> {
        self.track
    }

    /// The observation that arrived last, whatever its status and age.
    pub const fn newest_observation(&self) -> Option<&ObservationEnvelope<T>> {
        self.newest.latest()
    }

    /// Status of the newest observation at `t_now_s` for a controller that takes none older than
    /// `max_age_s`; `None` before the first.
    pub fn observation_status(&self, t_now_s: f64, max_age_s: f64) -> Option<ObservationStatus> {
        self.newest.status(t_now_s, max_age_s)
    }

    /// Begin in a new time base. Only the count of the observations goes on.
    pub fn restart(&mut self) {
        self.joints.clear();
        self.state_clock_fault = None;
        self.newest = NewestObservation::default();
        self.track = None;
        self.loss = LossReport::default();
    }
}
