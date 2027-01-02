//! Robot states and poses of a part in, commands out.

use etendue_kinematics::RobotModel;
use nalgebra::Isometry3;
use vg_control::{
    ObjectFollowConfig, ObjectFollowController, ObjectFollowStepInfo, ObjectFollowTask,
};
use vg_core::{
    AssumedCalibration, CameraId, ObjectModel, ObjectPoseObservation, ObservationEnvelope,
    ObservationStatus, WorkpieceRef,
};

use super::goal::{Arm, PartGoal, points_in_view};
use super::update::{ExpectedPart, PartFollowUpdate, PartView};
use crate::error::{Result, RuntimeError};
use crate::guide_core::GuideCore;
use crate::robot::{AtTime, GuideCommand, RobotState};
use crate::settings::check_part_follow_control;

/// Follows a part in space with the wrist camera, or brings a tool to a part that the fixed camera sees.
/// It owns what has to be known between two control steps: the recent robot states, the newest
/// measurement, the filter for the pose and the speed of the part, and the stop rules.
///
/// Call [`Self::command`] at the rate of the robot. It takes no image and does not wait for one.
///
/// # When it moves
///
/// The guide holds until the first measurement. That one starts the track, and the arm moves. Every later
/// one is compared with the pose at which the part is expected. One that does not fit is left out. Three
/// or more in a row that agree with each other, over at least 50 ms, start the track again from there,
/// because the part may have been moved. The longer ago the last good view, the larger the difference that
/// still fits: at 5 images per second a second view 20 mm aside already counts as a motion of the part.
///
/// If that many views are left out and do not agree with each other, the part is not where the guide has it,
/// and nothing says where it will be. The arm then holds, and the reason says how far from the expected
/// place the part is seen. This is so for a part that moves although the filter settings say that it stands
/// still. A view that fits, or a new start of the track, ends the hold.
///
/// Without a measurement the arm goes on with the speed of the part for `max_coast_s` of the control
/// settings. Then it holds, and after `max_dropout_s` it stops. The same for a measurement that comes too
/// late, so at 5 images per second and the default of 0.3 s the image and its evaluation may take up to
/// 0.1 s. One lost image makes the arm hold then.
///
/// With a part that is the same after a turn, the guide takes the turn that is nearest to where the arm
/// is, and keeps it until [`Self::restart`] or a new start of the track. A part that turns fast can have
/// changed to another of its equal turns when it is seen again after more than a second: nothing in the
/// image tells them apart.
///
/// # What it does not know
///
/// - **How well the pose is measured.** The arm moves on a pose however large its covariance is.
/// - **Obstacles.** The way to the goal is straight. Begin from a place from which that is free.
/// - **Whether the tool is where it should be.** See [`PartGoal::Tool`].
#[derive(Clone, Debug)]
pub struct PartFollowGuide {
    core: GuideCore<ObjectPoseObservation>,
    controller: ObjectFollowController,
    max_coast_s: f64,
    part: WorkpieceRef,
    place: Place,
}

/// The camera that watches the part, and what moves.
#[derive(Clone, Debug)]
enum Place {
    /// The wrist camera is both.
    WristCamera,
    FixedCamera {
        world_se3_camera: Isometry3<f64>,
        flange_se3_tool: Isometry3<f64>,
        arm: Option<Box<Arm>>,
    },
}

/// How far the arm is from the goal, by the joint angles, the assumed calibration and the pose of the part
/// that the last command used. No image shows that this is so.
#[derive(Clone, Copy, Debug, PartialEq)]
#[non_exhaustive]
pub struct GoalError {
    /// Distance (mm).
    pub pos_mm: f64,
    /// Turn (deg).
    pub rot_deg: f64,
    /// Time since the exposure of the last view that was used (s). The part may have been seen since, in
    /// views that did not fit and were left out.
    pub unseen_s: f64,
}

impl PartFollowGuide {
    /// A guide for `robot` that keeps to `goal` at the part `model`. Each of its commands is valid for
    /// `command_validity_s`; take a few control periods, so that one late call does not stop the arm.
    ///
    /// # Errors
    /// [`RuntimeError::MissingRole`] without the wrist camera for [`PartGoal::Camera`], and without the
    /// fixed camera for [`PartGoal::Tool`], which needs no wrist camera.
    /// [`RuntimeError::InvalidSetting`] for a validity above 1 s or not above 0, for a setting of
    /// `control` with which a check would not work, and for a goal
    ///
    /// - with a number that is not finite;
    /// - more than 1 m away from the part, or a tool more than 1 m away from the flange;
    /// - with the camera or the flange under the part, or the tool more than 10 mm under it;
    /// - from which the wrist camera does not see the middle of the part;
    /// - with an arm shape that names a link that the robot does not have, or is no shape.
    ///
    /// A wrong pose of the tool in the flange that keeps to these limits is not recognised. Given in the
    /// wrong direction, as the flange in the tool, it can bring the tip into the part. So compare
    /// [`Self::tool_pose_at`] with the real tool, for example with the pose that the robot itself shows for
    /// it, before the first motion.
    ///
    /// `max_coast_s` of `control` may be up to 1 s and `max_dropout_s` up to 5 s, and both up to 60 s with a
    /// fixed camera, because the arm can hide a part that it goes to. The tool then moves without a view of
    /// the part. So more than 1 s is refused unless the filter takes the part as standing still: by
    /// `init_vel_sigma_m_s` and `accel_psd` its predicted place must be good to 20 mm (one sigma) at the end
    /// of `max_coast_s`. A hold becomes a stop after 5 s at
    /// most.
    pub fn new(
        robot: RobotModel,
        assumed: AssumedCalibration,
        model: &ObjectModel,
        goal: PartGoal,
        control: ObjectFollowConfig,
        command_validity_s: f64,
    ) -> Result<Self> {
        goal.check(&assumed, model)?;
        let has_fixed_camera = matches!(goal, PartGoal::Tool { .. });
        check_part_follow_control(&control, has_fixed_camera)?;
        let mut task = ObjectFollowTask {
            object_se3_cam_goal: Isometry3::identity(),
            symmetry: model.symmetry_transforms(),
            fov_points_obj_m: points_in_view(model),
            tool0_se3_controlled: None,
        };
        let place = match goal {
            PartGoal::Camera { part_se3_camera } => {
                task.object_se3_cam_goal = part_se3_camera;
                Place::WristCamera
            }
            PartGoal::Tool {
                flange_se3_tool,
                part_se3_tool,
                arm,
            } => {
                task.object_se3_cam_goal = part_se3_tool;
                task.tool0_se3_controlled = Some(flange_se3_tool);
                Place::FixedCamera {
                    world_se3_camera: assumed.external_camera()?.parent_se3_camera,
                    flange_se3_tool,
                    arm: arm
                        .map(|arm| Arm::new(arm, &robot).map(Box::new))
                        .transpose()?,
                }
            }
        };
        Ok(Self {
            core: GuideCore::new(robot, assumed, &control.dls, command_validity_s)?,
            controller: ObjectFollowController::new(control, task),
            max_coast_s: control.max_coast_s,
            part: model.id.clone(),
            place,
        })
    }

    /// Take a new robot state. One with the time of the newest state replaces it.
    ///
    /// # Errors
    /// As [`ContourGuide::push_robot_state`](crate::ContourGuide::push_robot_state).
    pub fn push_robot_state(&mut self, state: RobotState) -> Result<()> {
        self.core.push_robot_state(state)
    }

    /// What the perceiver has to know of an exposure at `t_s`, its time stamp: the pose of the camera,
    /// where the arm was, and where the part should be. For a fixed camera too it follows from the robot
    /// states around `t_s`. What [`ContourGuide::camera_pose_at`](crate::ContourGuide::camera_pose_at)
    /// says of the time stamps and of images without a pose holds here too.
    ///
    /// # Errors
    /// [`RuntimeError::RobotState`] as [`JointHistory::at`](crate::JointHistory::at) has it.
    pub fn view_at(&self, t_s: f64) -> Result<AtTime<PartView>> {
        let expected = self.controller.filter().predict_to(t_s);
        let expected = expected.zip(self.core.track()).map(|(part, track)| {
            let world_se3_part = part.world_se3_object;
            ExpectedPart {
                world_se3_part,
                track,
            }
        });
        let view = |camera, world_se3_camera, arm| PartView {
            part: self.part.clone(),
            camera,
            world_se3_camera,
            arm,
            expected,
        };
        match &self.place {
            Place::WristCamera => Ok(self
                .core
                .camera_pose_at(t_s)?
                .map(|pose| view(CameraId::EyeInHand, pose, None))),
            Place::FixedCamera {
                world_se3_camera,
                arm,
                ..
            } => self.core.at(t_s, |robot, q| {
                let arm = arm
                    .as_ref()
                    .map(|arm| arm.seen_from(world_se3_camera, robot, q));
                view(CameraId::External, *world_se3_camera, arm)
            }),
        }
    }

    /// Pose of what the guide moves in the world at `t_s`, by the joint angles: of the wrist camera, or of
    /// the tool of [`PartGoal::Tool`].
    ///
    /// # Errors
    /// As [`Self::view_at`].
    pub fn tool_pose_at(&self, t_s: f64) -> Result<AtTime<Isometry3<f64>>> {
        match &self.place {
            Place::WristCamera => self.core.camera_pose_at(t_s),
            Place::FixedCamera {
                flange_se3_tool, ..
            } => (self.core).at(t_s, |robot, q| robot.tcp_pose(q) * flange_se3_tool),
        }
    }

    /// Take the result of an image. It arrives at `t_now_s` and takes the place of the one before, so a
    /// host may leave out all but the newest. Between two commands only the last one counts. The guide
    /// gives the observation its number.
    ///
    /// An observation from the future is taken as well: the commands say that it is refused, and why. It
    /// stays refused if it comes again. An exposure that comes again counts once. A new
    /// [`PartFollowUpdate::track`] makes the guide forget the track that it had.
    ///
    /// # Errors
    /// [`RuntimeError::Frame`] for an arrival time that is not finite, for an observation that was exposed
    /// before the newest one whose time stamp was good, for one of another camera or of another part than
    /// that of the guide, for one of the fixed camera at another place than the calibration has it, for a
    /// usable status without a pose, and for a pose that is not finite, lies behind the camera or has an
    /// impossible covariance. Nothing changes.
    pub fn push_update(&mut self, t_now_s: f64, update: PartFollowUpdate) -> Result<()> {
        let camera = match &self.place {
            Place::WristCamera => CameraId::EyeInHand,
            Place::FixedCamera { .. } => CameraId::External,
        };
        update.check(&self.part, &camera)?;
        let observation = update.observation;
        if let Place::FixedCamera {
            world_se3_camera, ..
        } = &self.place
            && observation.assumed_world_se3_camera_at_capture != *world_se3_camera
        {
            return Err(RuntimeError::Frame(
                "the fixed camera is not where the calibration of the guide has it".to_owned(),
            ));
        }
        let status = observation.status;
        let pose = observation.payload.as_ref();
        let is_open = status.is_usable() && pose.is_some_and(|pose| pose.covariance.is_none());
        let (refusal, loss) = match update.loss {
            Some(why) if status == ObservationStatus::Ambiguous => (Some(why), None),
            None if is_open => {
                let why = "the image does not fix the pose of the part in every direction";
                (None, Some(why.to_owned()))
            }
            loss => (None, loss),
        };
        let arrival = self.core.take(t_now_s, observation, update.track, loss)?;
        if arrival.is_new_track {
            self.controller.reset_track();
        }
        self.controller.explain_search(refusal);
        if let Some(observation) = self.core.newest_observation() {
            self.controller.note_arrival(arrival.judged_s, observation);
        }
        Ok(())
    }

    /// The command for `t_now_s`, from the newest robot state and the newest observation.
    ///
    /// The joint angles count as those of `t_now_s`. Their age is not made up for, so push the state of a
    /// period before asking for its command.
    ///
    /// A command always comes with a status. It is a hold before the first measurement, when the part was
    /// not seen for `max_coast_s`, when it is seen elsewhere than expected, when the goal is more than
    /// 1.5 m away, without a robot state that is at
    /// most [`MAX_EXTRAPOLATION_S`](crate::MAX_EXTRAPOLATION_S) old, and after a fault of a clock. A hold
    /// that lasts for `max_dropout_s`, or for 5 s if that is longer, becomes a stop, which stays until
    /// [`Self::restart`].
    ///
    /// # Errors
    /// [`RuntimeError::Control`] if the controller finds no joint velocities. There is no command then, and
    /// the last one is not extended: the host stops the arm when its validity ends. The time counts as a
    /// hold. [`RuntimeError::ControlTime`] for a time that is not finite: that is a fault of the clock, and
    /// the following commands hold and then stop.
    pub fn command(&mut self, t_now_s: f64) -> Result<GuideCommand> {
        let controller = &mut self.controller;
        self.core.command(t_now_s, |now| match now.joints {
            Ok(q) => controller.step(now.t_s, now.robot, q, now.assumed, now.newest),
            Err(none) => Ok(controller.hold(
                now.t_s,
                now.robot.dof(),
                now.newest,
                Some(none.cause),
                none.reason,
            )),
        })
    }

    /// How far the arm was from its goal at the last command, and the age of the last view that was used
    /// for it. `None` if that command did not go by a pose of the part, for example in a hold. A host ends
    /// its loop by this when a tool has arrived.
    #[must_use]
    pub fn goal_error(&self) -> Option<GoalError> {
        let step = self.controller.last_info();
        step.goal_world_se3_cam.map(|_| GoalError {
            pos_mm: step.pos_err_mm,
            rot_deg: step.rot_err_deg,
            unseen_s: step.coast_s,
        })
    }

    /// What the controller did at the last command, for a log.
    #[must_use]
    pub const fn last_step(&self) -> &ObjectFollowStepInfo {
        self.controller.last_info()
    }

    /// The observation that arrived last, whatever its status and age.
    #[must_use]
    pub const fn newest_observation(&self) -> Option<&ObservationEnvelope<ObjectPoseObservation>> {
        self.core.newest_observation()
    }

    /// Status of the newest observation at `t_now_s`; `None` before the first. One that is older than
    /// `max_coast_s` is stale.
    #[must_use]
    pub fn observation_status(&self, t_now_s: f64) -> Option<ObservationStatus> {
        self.core.observation_status(t_now_s, self.max_coast_s)
    }

    /// End a stop, and begin in a new time base: robot states, the newest observation, the track and the
    /// timers are forgotten, and every check applies anew. Updates that are still on their way have times
    /// of the old base, so drop them. Call it when somebody has removed the cause of the stop, and restart
    /// the perceiver with it ([`PartFollowPerceiver::restart`](crate::PartFollowPerceiver::restart)).
    ///
    /// The goal stays. The arm moves again as soon as the part is measured.
    pub fn restart(&mut self) {
        self.controller.reset();
        self.core.restart();
    }
}
