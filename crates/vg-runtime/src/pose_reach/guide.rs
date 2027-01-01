//! Robot states and points of a part in, commands out.

use etendue_kinematics::RobotModel;
use nalgebra::{Isometry3, Vector3};
use vg_control::{
    FovGovernorConfig, FovReferenceGovernor, GuidanceConfig, GuidanceLaw, GuidanceLawKind,
    PoseReachTask, TargetFilterConfig, TargetPoseFilter, build_guidance_law,
};
use vg_core::{
    AssumedCalibration, ControllerStatus, ObservationEnvelope, ObservationStatus,
    PointSetObservation, RobotCommand,
};

use super::update::PoseReachUpdate;
use crate::error::{Result, RuntimeError};
use crate::guide_core::{GuideCore, Tick};
use crate::robot::{AtTime, GuideCommand, RobotState};

/// Number of images in succession that have to agree before the goal counts as reached.
///
/// One image is not enough: its noise alone can put the error below the limit for one period, and with
/// the delay of the camera the arm can pass through the goal before the image of it arrives.
const REACHED_IMAGES: u32 = 3;

/// Largest speeds of the tool (m/s, rad/s) at which the goal counts as reached: 1 mm/s and 0.5 deg/s.
///
/// The limits of IBVS and of the hybrid law are in pixels, and there a shift and a tilt of the camera can
/// partly cancel out: the points within 0.5 px, and the camera 3 mm beside the goal and still on its
/// way. With a gain of 3 per second, 1 mm/s is what a law asks for when 0.33 mm are left.
const REACHED_SPEED: (f64, f64) = (1e-3, 0.5 * std::f64::consts::PI / 180.0);

/// Largest distance of a point from the plane `z = 0` of the part where a flat part is assumed (m). Seen
/// at 45 degrees, a point that is higher by this much seems to lie beside its place by as much. 0.05 mm
/// is a quarter of the distance at which PBVS calls a pose reached.
const MAX_OFF_PLANE_M: f64 = 5e-5;

/// How a [`PoseReachGuide`] brings the camera to the goal.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PoseReachControl {
    /// The law.
    pub law: GuidanceLawKind,
    /// The settings of all laws. Those of the others are not read. IBVS takes the distance to points
    /// without a measured one from the goal and not from here.
    pub laws: GuidanceConfig,
    /// Filter for the pose of a part that stands still. It carries the last measurement on to the time
    /// of each command, against the delay of the camera and across lost images. Not for look-then-move,
    /// which measures once.
    pub filter: Option<TargetFilterConfig>,
    /// Keeps the part in the image during the motion.
    pub fov_governor: FovGovernorConfig,
}

impl PoseReachControl {
    /// Age above which the law does not use an observation (s), from its own settings.
    #[must_use]
    pub const fn max_age_s(&self) -> f64 {
        let laws = &self.laws;
        match self.law {
            GuidanceLawKind::LookThenMove => laws.look_then_move.safety.max_stale_s,
            GuidanceLawKind::Pbvs => laws.pbvs.safety.max_stale_s,
            GuidanceLawKind::Ibvs => laws.ibvs.safety.max_stale_s,
            GuidanceLawKind::Hybrid25d => laws.hybrid.safety.max_stale_s,
        }
    }
}

/// By what a [`PoseReachGuide`] judges that the goal is reached.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Reached {
    /// The last three images or more, one after the other, show the camera within the limits of the law,
    /// and the arm is almost at rest.
    /// The judgement uses the assumed calibration, so an error of it stays in the result unseen.
    ByImages,
    /// The joint angles put the camera at the goal that look-then-move computed from its one image. No
    /// image has confirmed it.
    ByJointAngles,
}

/// Brings the wrist camera to a pose over a part. It owns what has to be known between two control
/// steps: the recent robot states, the newest measurement, the filter, the law and the stop rules.
///
/// Call [`Self::command`] at the rate of the robot. It takes no image and does not wait for one.
#[derive(Clone, Debug)]
pub struct PoseReachGuide {
    core: GuideCore<PointSetObservation>,
    task: PoseReachTask,
    goal_pixels: Vec<[f64; 2]>,
    law: Box<dyn GuidanceLaw>,
    filter: Option<TargetPoseFilter>,
    filter_cfg: Option<TargetFilterConfig>,
    governor: FovReferenceGovernor,
    max_age_s: f64,
    /// What the filter gave the law for the last command.
    filtered: Option<ObservationEnvelope<PointSetObservation>>,
    settling: Settling,
}

/// How long the law has had the camera within its limits.
#[derive(Clone, Copy, Debug, Default)]
struct Settling {
    /// Images in succession that say so.
    images: u32,
    /// Number of the last one.
    seq: Option<u64>,
    /// The joint angles say so, after a look.
    by_joints: bool,
}

impl Settling {
    /// Take note of a command, `None` if there was none. `newest` is the number of the observation that it
    /// follows; `None` if that is a prediction of the filter.
    fn note(&mut self, law: GuidanceLawKind, command: Option<&RobotCommand>, newest: Option<u64>) {
        let done = command.filter(|command| command.status == ControllerStatus::Converged);
        let Some(command) = done else {
            *self = Self::default();
            return;
        };
        if law == GuidanceLawKind::LookThenMove {
            self.by_joints = true;
        } else if newest.is_none() || !is_almost_at_rest(command) {
            *self = Self::default();
        } else if newest != self.seq {
            self.images += 1;
            self.seq = newest;
        }
    }
}

/// Whether the tool is told to go no faster than [`REACHED_SPEED`].
fn is_almost_at_rest(command: &RobotCommand) -> bool {
    let [x, y, z, rx, ry, rz] = command.tcp_twist_base;
    Vector3::new(x, y, z).norm() <= REACHED_SPEED.0
        && Vector3::new(rx, ry, rz).norm() <= REACHED_SPEED.1
}

impl PoseReachGuide {
    /// A guide for `robot` that brings the wrist camera to `task.part_se3_cam_goal`. Each of its commands
    /// is valid for `command_validity_s`; take a few control periods, so that one late call does not stop
    /// the arm.
    ///
    /// # Errors
    /// [`RuntimeError::MissingRole`] without a wrist camera. [`RuntimeError::InvalidSetting`] for a
    /// validity that is not a positive time, for a goal from which the camera does not see the points of
    /// the part, for a point off the plane `z = 0` of the part with the hybrid law, and for a filter with
    /// look-then-move. [`RuntimeError::Control`] for a lens that cannot be used.
    pub fn new(
        robot: RobotModel,
        assumed: AssumedCalibration,
        task: PoseReachTask,
        control: PoseReachControl,
        command_validity_s: f64,
    ) -> Result<Self> {
        assumed.wrist_camera()?;
        if control.filter.is_some() && !control.law.supports_estimator() {
            return Err(RuntimeError::InvalidSetting(
                "look-then-move measures once, so it has no use for a filter".to_owned(),
            ));
        }
        if control.law == GuidanceLawKind::Hybrid25d
            && let Some(why) = off_plane(&task.feature_points_m)
        {
            return Err(RuntimeError::InvalidSetting(why));
        }
        let goal_pixels = task.goal_pixels(&assumed)?.ok_or_else(|| {
            RuntimeError::InvalidSetting(
                "the camera does not see the part from the goal".to_owned(),
            )
        })?;
        Ok(Self {
            core: GuideCore::new(robot, assumed, command_validity_s)?,
            law: build_guidance_law(control.law, &task, &control.laws),
            task,
            goal_pixels,
            filter: control.filter.map(TargetPoseFilter::new),
            filter_cfg: control.filter,
            governor: FovReferenceGovernor::new(control.fov_governor),
            max_age_s: control.max_age_s(),
            filtered: None,
            settling: Settling::default(),
        })
    }

    /// Take a new robot state. One with the time of the newest state replaces it.
    ///
    /// # Errors
    /// As [`ContourGuide::push_robot_state`](crate::ContourGuide::push_robot_state).
    pub fn push_robot_state(&mut self, state: RobotState) -> Result<()> {
        self.core.push_robot_state(state)
    }

    /// Pose of the wrist camera in the world at `t_s`, the time stamp of an exposure, for
    /// [`PoseReachFrame`](crate::PoseReachFrame) and [`PoseReachUpdate`]. What
    /// [`ContourGuide::camera_pose_at`](crate::ContourGuide::camera_pose_at) says of the time stamps and
    /// of images without a pose holds here too.
    ///
    /// # Errors
    /// [`RuntimeError::RobotState`] as [`JointHistory::at`](crate::JointHistory::at) has it.
    pub fn camera_pose_at(&self, t_s: f64) -> Result<AtTime<Isometry3<f64>>> {
        self.core.camera_pose_at(t_s)
    }

    /// Poses of the left and the right eye of the wrist stereo pair, as [`Self::camera_pose_at`].
    ///
    /// # Errors
    /// As [`Self::camera_pose_at`], and [`RuntimeError::MissingRole`] without the pair.
    pub fn stereo_poses_at(&self, t_s: f64) -> Result<AtTime<[Isometry3<f64>; 2]>> {
        self.core.stereo_poses_at(t_s)
    }

    /// Take the result of an image. It arrives at `t_now_s` and takes the place of the one before, so a
    /// host may leave out all but the newest. The guide gives it its number and the goal pixels of its
    /// points.
    ///
    /// An observation from the future, or one that is too old, is taken as well: the commands say that
    /// it is refused, and why. One from the future stays refused if it comes again.
    ///
    /// # Errors
    /// [`RuntimeError::Frame`] for an arrival time that is not finite, for an observation that was exposed
    /// before the newest one whose time stamp was good, for a point that the camera does not see from the
    /// goal, and for points off the plane `z = 0` of the part where the guide has to take the part as
    /// flat: with the hybrid law, and without measured distances with every law but IBVS without a filter.
    /// Nothing changes.
    pub fn push_update(&mut self, t_now_s: f64, update: PoseReachUpdate) -> Result<()> {
        let mut observation = update.observation;
        if let Some(points) = &mut observation.payload {
            let law = self.law.kind();
            let needs_plane = match law {
                GuidanceLawKind::Hybrid25d => true,
                GuidanceLawKind::Ibvs if self.filter.is_none() => false,
                _ => points.feature_depths_m.is_none(),
            };
            if let Some(why) = off_plane(&points.object_points_m).filter(|_| needs_plane) {
                return Err(RuntimeError::Frame(why));
            }
            points.goal_pixels = self.goal_pixels_of(&points.object_points_m)?;
        }
        // Every image is measured on its own, so there is no track to take up anew.
        let arrival = self.core.take(t_now_s, observation, 0, update.loss)?;
        if let Some(observation) = self.core.newest_observation() {
            self.law.note_arrival(arrival.judged_s, observation);
        }
        Ok(())
    }

    fn goal_pixels_of(&self, points_m: &[[f64; 3]]) -> Result<Vec<[f64; 2]>> {
        if points_m == self.task.feature_points_m {
            return Ok(self.goal_pixels.clone());
        }
        let goal = PoseReachTask {
            feature_points_m: points_m.to_vec(),
            ..self.task
        };
        goal.goal_pixels(self.core.assumed())?.ok_or_else(|| {
            RuntimeError::Frame(
                "the camera does not see one of its points from the goal".to_owned(),
            )
        })
    }

    /// The command for `t_now_s`, from the newest robot state and the newest observation.
    ///
    /// The joint angles count as those of `t_now_s`. Their age is not made up for, so push the state
    /// of a period before asking for its command.
    ///
    /// A command always comes with a status. Without a usable observation, without a robot state that is
    /// at most [`MAX_EXTRAPOLATION_S`](crate::MAX_EXTRAPOLATION_S) old, and after a fault of a clock it is
    /// a hold, and a stop when that lasts for `max_dropout_s` of the settings of the law. The stop stays
    /// until [`Self::restart`]. Look-then-move needs an observation only until its look.
    ///
    /// The guide goes on holding the camera at the goal when it is there. The status `Converged` says
    /// that the last image was within the limits of the law; for the end of the motion ask
    /// [`Self::goal_reached`].
    ///
    /// # Errors
    /// [`RuntimeError::Control`] if the law finds no joint velocities. There is no command then, and the
    /// last one is not extended: the host stops the arm when its validity ends. The time counts as a
    /// hold. [`RuntimeError::ControlTime`] for a time that is not finite: that is a fault of the clock,
    /// and the following commands hold and then stop.
    pub fn command(&mut self, t_now_s: f64) -> Result<GuideCommand> {
        let Self {
            core,
            law,
            filter,
            governor,
            filtered,
            settling,
            ..
        } = self;
        *filtered = None;
        let mut follows = None;
        let answer = core.command(t_now_s, |now| {
            let q = match &now.joints {
                Ok(q) => *q,
                Err(none) => {
                    let (dof, cause) = (now.robot.dof(), Some(none.cause));
                    return Ok(law.hold(now.t_s, dof, now.newest, cause, none.reason.clone()));
                }
            };
            let steered = steer(law.as_mut(), filter.as_mut(), governor, filtered, &now, q);
            match steered {
                Ok((command, predicted)) => {
                    follows = now.newest.filter(|_| !predicted).map(|env| env.seq);
                    Ok(command)
                }
                Err(why) => {
                    // No command goes out, and the law may not know: the time counts as a hold.
                    let _ = law.hold(now.t_s, now.robot.dof(), now.newest, None, why.to_string());
                    Err(why)
                }
            }
        });
        let command = answer.as_ref().ok().map(|answer| &answer.command);
        settling.note(law.kind(), command, follows);
        answer
    }

    /// Whether the camera is at the goal, by the guide's own judgement at the last command; `None` while
    /// it is not, and always during a hold and after a stop.
    ///
    /// With a law that looks at every image, each of the last three images has to show an error within the
    /// limits of the law, with no command between them that says otherwise: 0.2 mm and 0.2 degrees for
    /// PBVS, 0.5 px for IBVS, 0.5 px and 0.2 degrees for the hybrid law, if the settings are not changed
    /// (pixels as the root mean square of the coordinates of all points).
    /// And the commands must ask for at most 1 mm/s and 0.5 degrees per second, because a camera beside the
    /// goal can show an error of less than 0.5 px. An image that was lost and bridged by the filter starts
    /// the count again. IBVS and the hybrid law without a filter pass the noise of the image on to the arm;
    /// with much of it they never come to rest, and the goal is never reached.
    ///
    /// This is no measurement of the true pose. What the guide cannot see stays: errors of the
    /// calibration and of the robot, the wrong height of a part that only one camera sees, and, with
    /// look-then-move, the error of its one image. IBVS looks at the points only. If they fill a small part
    /// of the image, a shift of the camera and a tilt cancel out there: with four points 80 mm apart, seen
    /// from 350 mm, 1.8 mm and 0.26 degrees can be left.
    #[must_use]
    pub const fn goal_reached(&self) -> Option<Reached> {
        if self.settling.by_joints {
            Some(Reached::ByJointAngles)
        } else if self.settling.images >= REACHED_IMAGES {
            Some(Reached::ByImages)
        } else {
            None
        }
    }

    /// Where the points of the task are in the image when the camera is at the goal (px), to draw them.
    #[must_use]
    pub fn goal_pixels(&self) -> &[[f64; 2]] {
        &self.goal_pixels
    }

    /// The observation that arrived last, whatever its status and age.
    #[must_use]
    pub const fn newest_observation(&self) -> Option<&ObservationEnvelope<PointSetObservation>> {
        self.core.newest_observation()
    }

    /// Status of the newest observation at `t_now_s` as the commands see it; `None` before the first.
    #[must_use]
    pub fn observation_status(&self, t_now_s: f64) -> Option<ObservationStatus> {
        self.core.observation_status(t_now_s, self.max_age_s)
    }

    /// What the law got from the filter for the last command: the last usable measurement, carried on to
    /// the time of the command. `None` without a filter, before its first measurement, and if the part
    /// would not be in front of the camera.
    #[must_use]
    pub const fn filtered_observation(&self) -> Option<&ObservationEnvelope<PointSetObservation>> {
        self.filtered.as_ref()
    }

    /// End a stop, and begin in a new time base: robot states, the newest observation, the filter, the
    /// goal of look-then-move and the timers are forgotten. Updates that are still on their way have times
    /// of the old base, so drop them. Call it when somebody has removed the cause of the stop, and for a
    /// new part.
    pub fn restart(&mut self) {
        self.law.restart();
        self.filter = self.filter_cfg.map(TargetPoseFilter::new);
        self.filtered = None;
        self.settling = Settling::default();
        self.core.restart();
    }
}

/// The command of `law` at the joint angles `q` (rad), and whether it follows a prediction because the
/// newest image does not show the part. `filtered` becomes what the filter gives the law.
fn steer(
    law: &mut dyn GuidanceLaw,
    mut filter: Option<&mut TargetPoseFilter>,
    governor: &FovReferenceGovernor,
    filtered: &mut Option<ObservationEnvelope<PointSetObservation>>,
    now: &Tick<'_, PointSetObservation>,
    q: &[f64],
) -> vg_control::Result<(RobotCommand, bool)> {
    let (t_s, robot, assumed, newest) = (now.t_s, now.robot, now.assumed, now.newest);
    if let Some(filter) = &mut filter {
        let world_se3_camera = robot.tcp_pose(q) * assumed.wrist_camera()?.parent_se3_camera;
        *filtered = filter.step(t_s, newest, assumed, &world_se3_camera)?;
    }
    let seen = filtered.as_ref().or(newest);
    let command = law.step(t_s, robot, q, assumed, seen)?;
    let command = governor.govern(robot, q, assumed, seen, command)?;
    let predicted = filter.is_some_and(|filter| filter.is_predicting(newest));
    // The governor can make a hold of a motion, and the law has not seen that. Nor can it see that the
    // filter bridges a lost image.
    Ok((law.judge(t_s, command, predicted), predicted))
}

/// Why `points_m` are not those of a flat part; `None` if they are.
fn off_plane(points_m: &[[f64; 3]]) -> Option<String> {
    let lies_off = |p: &&[f64; 3]| p[2].is_nan() || p[2].abs() > MAX_OFF_PLANE_M;
    points_m.iter().find(lies_off).map(|[_, _, z]| {
        format!(
            "a point lies {:.3} mm off the plane z = 0 of the part (limit {:.3} mm)",
            z * 1000.0,
            MAX_OFF_PLANE_M * 1000.0
        )
    })
}
