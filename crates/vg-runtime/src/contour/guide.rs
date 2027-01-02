//! Robot states and observations of an edge in, commands out.

use etendue_kinematics::RobotModel;
use nalgebra::Isometry3;
use vg_control::{ContourControlConfig, ContourFollowerController, GuidedPoint};
use vg_core::{
    AssumedCalibration, LocalEdgeObservation, ObservationEnvelope, ObservationStatus, StopCause,
};

use super::update::{ContourNotice, ContourUpdate};
use crate::error::Result;
use crate::guide_core::GuideCore;
use crate::robot::{AtTime, GuideCommand, RobotState};
use crate::settings::{check_contour_control, check_guided_point};

/// Brings a tool tip or the wrist camera along an edge. It owns what has to be known between two
/// control steps: the recent robot states, the newest observation, the filter and the stop rules.
///
/// Call [`Self::command`] at the rate of the robot. It takes no image and does not wait for one.
#[derive(Clone, Debug)]
pub struct ContourGuide {
    core: GuideCore<LocalEdgeObservation>,
    controller: ContourFollowerController,
    max_age_s: f64,
}

impl ContourGuide {
    /// A guide for `robot` that holds `point` over the edge. Each of its commands is valid for
    /// `command_validity_s`; take a few control periods, so that one late call does not stop the arm.
    ///
    /// # Errors
    /// [`RuntimeError::MissingRole`] without a wrist camera if `point` is the camera, and
    /// [`RuntimeError::InvalidSetting`] for a validity above 1 s or not above 0, for a time limit that
    /// [`SafetyConfig::check`](vg_control::SafetyConfig::check) refuses, for a stand-off of the
    /// camera that is not above 0 and finite, and for a gain or a limit with which a check would not work,
    /// such as one that is not a number.
    ///
    /// [`RuntimeError::MissingRole`]: crate::RuntimeError::MissingRole
    /// [`RuntimeError::InvalidSetting`]: crate::RuntimeError::InvalidSetting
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
        check_guided_point(&point)?;
        check_contour_control(&control)?;
        Ok(Self {
            core: GuideCore::new(
                robot,
                assumed,
                &control.safety,
                &control.dls,
                command_validity_s,
            )?,
            controller: ContourFollowerController::new(control, point),
            max_age_s: control.safety.max_stale_s,
        })
    }

    /// Take a new robot state. One with the time of the newest state replaces it.
    ///
    /// # Errors
    /// The state is not stored then.
    /// - [`RuntimeError::Overtaken`] if it is up to 10 ms older than the newest one. Report it and go on.
    /// - [`RuntimeError::RobotState`] for a wrong number of joints or an angle that is not finite.
    /// - [`RuntimeError::RobotState`] for a time that goes back further or is not finite. That is a fault
    ///   of the clock: the following commands hold and then stop the arm, until [`Self::restart`].
    ///
    /// [`RuntimeError::Overtaken`]: crate::RuntimeError::Overtaken
    /// [`RuntimeError::RobotState`]: crate::RuntimeError::RobotState
    pub fn push_robot_state(&mut self, state: RobotState) -> Result<()> {
        self.core.push_robot_state(state)
    }

    /// Pose of the wrist camera in the world at `t_s`, the time stamp of an exposure, for
    /// [`ContourFrame`](crate::ContourFrame).
    ///
    /// If [`AtTime::extrapolated_s`] is above 0, the arm was not yet heard of after the exposure. Where
    /// it can, a host waits for the next robot state and asks again. Both time stamps have to be made
    /// where the image and the angles are measured: one that is made on arrival has the delay of the way
    /// in it, and at 45 mm/s each 10 ms of it is an error of 0.45 mm that nothing here can see.
    ///
    /// # Errors
    /// [`RuntimeError::MissingRole`] without a wrist camera, and [`RuntimeError::RobotState`] as
    /// [`JointHistory::at`] has it. Without a pose the image cannot be used. A host that leaves such
    /// images out has to report it: if all are left out, for example because the clock of the camera is
    /// far ahead, the guide only knows that no observation comes, and stops because of that.
    ///
    /// [`RuntimeError::MissingRole`]: crate::RuntimeError::MissingRole
    /// [`RuntimeError::RobotState`]: crate::RuntimeError::RobotState
    /// [`JointHistory::at`]: crate::JointHistory::at
    pub fn camera_pose_at(&self, t_s: f64) -> Result<AtTime<Isometry3<f64>>> {
        self.core.camera_pose_at(t_s)
    }

    /// Poses of the left and the right eye of the wrist stereo pair, as [`Self::camera_pose_at`].
    ///
    /// # Errors
    /// As [`Self::camera_pose_at`], for the stereo pair.
    pub fn stereo_poses_at(&self, t_s: f64) -> Result<AtTime<[Isometry3<f64>; 2]>> {
        self.core.stereo_poses_at(t_s)
    }

    /// Take the result of an image. It arrives at `t_now_s` and takes the place of the one before, so a
    /// host may leave out all but the newest.
    ///
    /// An observation from the future, or one that is too old, is taken as well: the commands say that
    /// it is refused, and why. One from the future stays refused if it comes again. The guide gives the
    /// observation its number, the count of those that it has taken. A new [`ContourUpdate::track`]
    /// starts the filter of the controller afresh.
    ///
    /// # Errors
    /// [`RuntimeError::Frame`] for an arrival time that is not finite, and for an observation that was
    /// exposed before the newest one whose time stamp was good. Nothing changes.
    ///
    /// [`RuntimeError::Frame`]: crate::RuntimeError::Frame
    pub fn push_update(&mut self, t_now_s: f64, update: ContourUpdate) -> Result<()> {
        let arrival = self
            .core
            .take(t_now_s, update.observation, update.track, update.loss)?;
        if arrival.is_new_track {
            self.controller.reset_after_recovery();
        }
        for notice in &update.notices {
            match notice {
                ContourNotice::Ambiguity { why } => self.controller.explain_ambiguity(why),
                ContourNotice::CalibrationFault { detail, .. } => self
                    .controller
                    .latch_stop(StopCause::CalibrationFault, detail.clone()),
                ContourNotice::Relocalized { .. } | ContourNotice::FoundAgain => {}
            }
        }
        if let Some(observation) = self.core.newest_observation() {
            self.controller.note_arrival(arrival.judged_s, observation);
        }
        Ok(())
    }

    /// The command for `t_now_s`, from the newest robot state and the newest observation.
    ///
    /// The joint angles count as those of `t_now_s`. Their age is not made up for, so push the state
    /// of a period before asking for its command: at 45 mm/s, each 10 ms of age is 0.45 mm.
    ///
    /// A command always comes with a status. Without a usable observation, without a robot state that is
    /// at most [`MAX_EXTRAPOLATION_S`] old, and after a fault of a clock it is a hold, and a stop when
    /// that lasts for `max_dropout_s` of the control settings. The stop stays until [`Self::restart`].
    ///
    /// # Errors
    /// [`RuntimeError::Control`] if the controller finds no joint velocities. There is no command then,
    /// and the last one is not extended: the host stops the arm when its validity ends. The time counts
    /// as a hold. [`RuntimeError::ControlTime`] for a time that is not finite, because no validity could
    /// be given: that is a fault of the clock, and the following commands hold and then stop.
    ///
    /// [`RuntimeError::ControlTime`]: crate::RuntimeError::ControlTime
    /// [`RuntimeError::Control`]: crate::RuntimeError::Control
    /// [`MAX_EXTRAPOLATION_S`]: crate::MAX_EXTRAPOLATION_S
    pub fn command(&mut self, t_now_s: f64) -> Result<GuideCommand> {
        let controller = &mut self.controller;
        self.core.command(t_now_s, |now| match now.joints {
            Ok(q) => controller.step(now.t_s, now.robot, q, now.assumed, now.newest),
            Err(none) => {
                let dof = now.robot.dof();
                Ok(controller.hold(now.t_s, dof, now.newest, Some(none.cause), none.reason))
            }
        })
    }

    /// The observation that arrived last, whatever its status and age.
    #[must_use]
    pub const fn newest_observation(&self) -> Option<&ObservationEnvelope<LocalEdgeObservation>> {
        self.core.newest_observation()
    }

    /// Status of the newest observation at `t_now_s` as the commands see it; `None` before the first.
    #[must_use]
    pub fn observation_status(&self, t_now_s: f64) -> Option<ObservationStatus> {
        self.core.observation_status(t_now_s, self.max_age_s)
    }

    /// Whether the last command moved on a prediction of the filter, because the newest image did not
    /// show the edge.
    #[must_use]
    pub const fn last_command_was_predicted(&self) -> bool {
        self.controller.last_step_was_predicted()
    }

    /// End a stop, and begin in a new time base: robot states, the newest observation, filter and timers
    /// are forgotten, and which time stamps were refused. Updates that are still on their way have times
    /// of the old base, so drop them. Call it when somebody has removed the cause of the stop.
    pub fn restart(&mut self) {
        self.controller.reset_safety();
        self.core.restart();
    }
}
