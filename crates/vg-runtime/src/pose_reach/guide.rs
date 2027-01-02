//! Robot states and points of a part in, commands out.

use etendue_kinematics::RobotModel;
use nalgebra::Isometry3;
use vg_control::{
    DlsConfig, FovGovernorConfig, FovReferenceGovernor, GuidanceConfig, GuidanceLaw,
    GuidanceLawKind, PoseReachTask, SafetyConfig, TargetFilterConfig, TargetPoseFilter,
    build_guidance_law, cartesian_pose_error_cam, estimate_world_se3_object, part_pose_from_pixels,
};
use vg_core::{
    AssumedCalibration, ControllerStatus, ObservationEnvelope, ObservationStatus,
    PointSetObservation, RobotCommand,
};

use super::update::PoseReachUpdate;
use crate::error::{Result, RuntimeError};
use crate::guide_core::{GuideCore, Tick, error_until_stop};
use crate::robot::{AtTime, GuideCommand, RobotState};
use crate::settings::{check_pose_reach_control, check_safety};

/// Number of exposures in succession that have to agree before the goal counts as reached.
///
/// One is not enough: its noise alone can put the error below the limit, and with the delay of the camera
/// the arm can pass through the goal before the image of it arrives.
const REACHED_IMAGES: u32 = 3;

/// Largest distance (m) and turn (rad) between the camera and its goal at which the goal counts as
/// reached: 0.5 mm and 0.2 degrees. PBVS ends within 0.2 mm and 0.2 degrees of the pose that it aims at.
/// The pose from pixels alone is less certain, and a limit for the other laws below its noise would never
/// be met.
const REACHED_WITHIN: (f64, f64) = (5e-4, 0.2 * std::f64::consts::PI / 180.0);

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
        self.motion().0.max_stale_s
    }

    /// The stop rules and the limits of the joint velocities of the law.
    const fn motion(&self) -> (&SafetyConfig, &DlsConfig) {
        let laws = &self.laws;
        match self.law {
            GuidanceLawKind::LookThenMove => {
                (&laws.look_then_move.safety, &laws.look_then_move.dls)
            }
            GuidanceLawKind::Pbvs => (&laws.pbvs.safety, &laws.pbvs.dls),
            GuidanceLawKind::Ibvs => (&laws.ibvs.safety, &laws.ibvs.dls),
            GuidanceLawKind::Hybrid25d => (&laws.hybrid.safety, &laws.hybrid.dls),
        }
    }
}

/// By what a [`PoseReachGuide`] judges that the goal is reached.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Reached {
    /// The last three exposures or more, one after the other, show the camera at the goal.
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
    /// How many exposures have arrived.
    exposures: u64,
    settling: Settling,
}

/// How long the law has had the camera within its limits.
#[derive(Clone, Copy, Debug, Default)]
struct Settling {
    /// Exposures in succession that say so.
    exposures: u32,
    /// Number of the last one.
    last: Option<u64>,
    /// The joint angles say so, after a look.
    by_joints: bool,
}

/// What the last command says of the goal.
#[derive(Clone, Copy, Debug)]
enum Verdict {
    NotThere,
    /// The exposure with this number shows the camera at the goal.
    Seen(u64),
    /// Look-then-move has gone where it wanted.
    ByJoints,
}

impl Settling {
    fn note(&mut self, verdict: Verdict) {
        match verdict {
            Verdict::NotThere => *self = Self::default(),
            Verdict::ByJoints => self.by_joints = true,
            Verdict::Seen(number) if self.last != Some(number) => {
                self.exposures += 1;
                self.last = Some(number);
            }
            Verdict::Seen(_) => {}
        }
    }
}

impl PoseReachGuide {
    /// A guide for `robot` that brings the wrist camera to `task.part_se3_cam_goal`. Each of its commands
    /// is valid for `command_validity_s`; take a few control periods, so that one late call does not stop
    /// the arm.
    ///
    /// # Errors
    /// [`RuntimeError::MissingRole`] without a wrist camera. [`RuntimeError::InvalidSetting`] for a
    /// validity above 1 s or not above 0, for a time limit of the chosen law that
    /// [`SafetyConfig::check`] refuses, for a gain or a limit with which a check would not work, such as
    /// one that is not a number, for a goal from which the camera does not see the points of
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
        check_pose_reach_control(&control)?;
        let (safety, dls) = control.motion();
        check_safety(safety)?;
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
        let out_of_view = |why: &str| {
            let text = format!("the camera does not see the part from the goal{why}");
            RuntimeError::InvalidSetting(text)
        };
        let goal_pixels = task.goal_pixels(&assumed)?.ok_or_else(|| out_of_view(""))?;
        let [w, h] = assumed.wrist_camera()?.resolution;
        let is_inside = |&[u, v]: &[f64; 2]| {
            (0.0..=f64::from(w) - 1.0).contains(&u) && (0.0..=f64::from(h) - 1.0).contains(&v)
        };
        if let Some([u, v]) = goal_pixels.iter().find(|pixel| !is_inside(pixel)) {
            let why = format!(": a point is at ({u:.0}, {v:.0}) px, outside {w} x {h}");
            return Err(out_of_view(&why));
        }
        Ok(Self {
            core: GuideCore::new(robot, assumed, dls, command_validity_s)?,
            law: build_guidance_law(control.law, &task, &control.laws),
            task,
            goal_pixels,
            filter: control.filter.map(TargetPoseFilter::new),
            filter_cfg: control.filter,
            governor: FovReferenceGovernor::new(control.fov_governor),
            max_age_s: safety.max_stale_s,
            filtered: None,
            exposures: 0,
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
    /// before the newest one whose time stamp was good, for different numbers of points, pixels and
    /// distances, for a pixel, a distance or a pose of the camera that is not finite, for a point that is
    /// behind the camera at the goal, and for points off the plane `z = 0` of the part where the guide has to take the part as
    /// flat: with the hybrid law, and without measured distances with every law but IBVS without a filter.
    /// Nothing changes.
    pub fn push_update(&mut self, t_now_s: f64, update: PoseReachUpdate) -> Result<()> {
        update.check()?;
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
        self.exposures += u64::from(arrival.is_new_exposure);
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
            RuntimeError::Frame("one of its points is behind the camera at the goal".to_owned())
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
        let (number, goal) = (self.exposures, self.task.part_se3_cam_goal);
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
        let mut verdict = Verdict::NotThere;
        let answer = core.command(t_now_s, |now| {
            let dof = now.robot.dof();
            let q = match &now.joints {
                Ok(q) => *q,
                Err(none) => {
                    let (cause, why) = (Some(none.cause), none.reason.clone());
                    return Ok(law.hold(now.t_s, dof, now.newest, cause, why));
                }
            };
            let steered = steer(law.as_mut(), filter.as_mut(), governor, filtered, &now, q);
            let (command, predicted) = match steered {
                Ok(steered) => steered,
                Err(why) => {
                    // The filter or the governor may have failed, and the law does not know of it.
                    let held = law.hold(now.t_s, dof, now.newest, None, why.to_string());
                    return error_until_stop(held, why);
                }
            };
            if command.status == ControllerStatus::Converged {
                let seen = filtered.as_ref().or(now.newest);
                if law.kind() == GuidanceLawKind::LookThenMove {
                    verdict = Verdict::ByJoints;
                } else if !predicted && is_at_goal(law.kind(), &goal, &now, q, seen)? {
                    verdict = Verdict::Seen(number);
                }
            }
            Ok(command)
        });
        settling.note(verdict);
        answer
    }

    /// Whether the camera is at the goal, by the guide's own judgement at the last command; `None` while
    /// it is not, and always during a hold and after a stop.
    ///
    /// With a law that looks at every image, the last three exposures have to show it, with no command
    /// between them that says otherwise. Each time the last command has the status `Converged`, and the
    /// camera is within 0.5 mm and 0.2 degrees of the goal, computed from the measured points for the joint
    /// angles of the command. PBVS takes the part to lie on the plane of the work for that, or at the
    /// measured distances. IBVS and the hybrid law take nothing but the pixels, if there are no distances.
    /// An exposure that comes again counts once, and an image that was lost and bridged by the filter
    /// starts the count again.
    ///
    /// The pixels of a small part hardly tell a shift of the camera from a tilt. Then the goal counts as
    /// reached late or never, because the guide does not know it. In the runs below IBVS took 6 s with
    /// points 120 mm apart, 20 s or more with 80 mm, and with 30 mm it was not there after 20 s. Without the
    /// filter, a noise of 0.1 px was enough that the hybrid law never got the answer, and IBVS hardly ever.
    ///
    /// The largest errors that were left in the runs of the test `what_is_left_when_the_goal_is_reached`.
    /// It starts up to 36 mm and 10 degrees from the goal, 350 mm above points that are 120, 80 and 30 mm
    /// apart, with a noise of 0, 0.1 and 0.3 px and a calibration without error:
    ///
    /// | Law | Distance | Turn |
    /// |---|---|---|
    /// | Look-then-move | 0.29 mm | 0.59 degrees |
    /// | PBVS | 0.17 mm | 0.15 degrees |
    /// | IBVS | 0.56 mm | 0.09 degrees |
    /// | Hybrid | 0.44 mm | 0.16 degrees |
    ///
    /// This is no measurement of the true pose. What the guide cannot see stays: errors of the
    /// calibration and of the robot, the wrong height of a part that PBVS or the filter takes to lie on the
    /// plane of the work, faults of a detector that [`PoseReachUpdate::measured`] names, and, with
    /// look-then-move, the error of its one image.
    ///
    /// The answer holds as long as the commands follow the newest image. Without a new one it ends when
    /// that is older than the law accepts, 0.25 s if the settings are not changed.
    #[must_use]
    pub const fn goal_reached(&self) -> Option<Reached> {
        if self.settling.by_joints {
            Some(Reached::ByJointAngles)
        } else if self.settling.exposures >= REACHED_IMAGES {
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

/// Whether the camera at the joint angles `q` (rad) is within [`REACHED_WITHIN`] of the goal, for the pose
/// of the part that `seen` gives. That pose comes from what the law takes as known: measured distances if
/// there are any, the plane of the work for PBVS, and only the pixels for the laws that control them.
///
/// The law cannot say this itself. IBVS and the hybrid law judge pixels, and a shift of the camera and a
/// tilt can cancel out there. The speed does not tell it either, because the damping makes the law slow
/// just in the directions that the pixels hardly show.
fn is_at_goal(
    law: GuidanceLawKind,
    part_se3_cam_goal: &Isometry3<f64>,
    now: &Tick<'_, PointSetObservation>,
    q: &[f64],
    seen: Option<&ObservationEnvelope<PointSetObservation>>,
) -> vg_control::Result<bool> {
    let Some((env, points)) = seen.and_then(|env| Some((env, env.payload.as_ref()?))) else {
        return Ok(false);
    };
    let world_se3_part = if law == GuidanceLawKind::Pbvs || points.feature_depths_m.is_some() {
        estimate_world_se3_object(env, points, now.assumed)?
    } else {
        let start = part_se3_cam_goal.inverse();
        part_pose_from_pixels(points, now.assumed, &start)?
            .map(|cam_se3_part| env.assumed_world_se3_camera_at_capture * cam_se3_part)
    };
    let Some(world_se3_part) = world_se3_part else {
        return Ok(false);
    };
    let goal = world_se3_part * part_se3_cam_goal;
    let error = cartesian_pose_error_cam(now.robot, q, now.assumed, &goal)?;
    Ok(error.p_err.norm() <= REACHED_WITHIN.0 && error.r_err.norm() <= REACHED_WITHIN.1)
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
