//! Swappable guidance laws for the pose-reach task (roadmap item G1, ADR 0009).
//!
//! The task: bring the eye-in-hand camera to a pose defined **relative to a detected planar
//! part**. Every law consumes the same input — the latest timestamped
//! [`PointSetObservation`] (model points of the part located in the image) plus the assumed
//! calibration and the joint state — and emits a [`RobotCommand`]. Nothing here sees ground
//! truth.
//!
//! Laws:
//!
//! | Kind | Method | Reference |
//! |---|---|---|
//! | [`GuidanceLawKind::LookThenMove`] | one measurement, then open-loop motion | Hutchinson, Hager & Corke, "A tutorial on visual servo control", IEEE Trans. Robotics and Automation 12(5), 1996 ("static look-and-move") |
//! | [`GuidanceLawKind::Pbvs`] | position-based visual servoing | Chaumette & Hutchinson, "Visual servo control. I. Basic approaches", IEEE Robotics & Automation Magazine 13(4), 2006 |
//! | [`GuidanceLawKind::Ibvs`] | image-based visual servoing on point features | same |
//! | [`GuidanceLawKind::Hybrid25d`] | 2-1/2-D visual servoing | Malis, Chaumette & Boudet, "2 1/2 D visual servoing", IEEE Trans. Robotics and Automation 15(2), 1999 |

use std::fmt::Debug;

use etendue_kinematics::RobotModel;
use nalgebra::{Isometry3, Point3};
use serde::{Deserialize, Serialize};
use vg_core::{
    AssumedCalibration, CalibrationBridge, ControllerStatus, ObservationEnvelope,
    PointSetObservation, RobotCommand, StopCause,
};

use crate::error::{Result, check_joints};
use crate::hybrid25d::{Hybrid25dConfig, Hybrid25dController};
use crate::ibvs::{IbvsConfig, IbvsController};
use crate::jacobian::{DlsConfig, DlsVelocityResolver};
use crate::pbvs::{
    PbvsConfig, PbvsController, cartesian_pose_twist, check_table, estimate_world_se3_object,
};
use crate::safety::{SafetyConfig, SafetyMonitor, not_the_wrist_camera};

/// Guidance law selected for a pose-reach run.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(rename_all = "snake_case")]
pub enum GuidanceLawKind {
    /// One measurement at the start, then open-loop motion to the computed goal.
    LookThenMove,
    /// Position-based visual servoing.
    Pbvs,
    /// Image-based visual servoing on point features.
    Ibvs,
    /// Hybrid 2-1/2-D visual servoing (image-space translation, Cartesian rotation).
    #[serde(rename = "hybrid_2_5d")]
    Hybrid25d,
}

impl GuidanceLawKind {
    /// All laws in comparison order.
    pub const ALL: [Self; 4] = [Self::LookThenMove, Self::Pbvs, Self::Ibvs, Self::Hybrid25d];

    /// Machine-readable identifier (identical to the serialised name).
    #[must_use]
    pub const fn slug(self) -> &'static str {
        match self {
            Self::LookThenMove => "look_then_move",
            Self::Pbvs => "pbvs",
            Self::Ibvs => "ibvs",
            Self::Hybrid25d => "hybrid_2_5d",
        }
    }

    /// Parse [`Self::slug`].
    #[must_use]
    pub fn from_slug(s: &str) -> Option<Self> {
        Self::ALL.into_iter().find(|k| k.slug() == s)
    }

    /// Short display name.
    #[must_use]
    pub const fn label(self) -> &'static str {
        match self {
            Self::LookThenMove => "Look-then-move",
            Self::Pbvs => "PBVS",
            Self::Ibvs => "IBVS",
            Self::Hybrid25d => "Hybrid 2.5D",
        }
    }

    /// One-sentence description of what the law does with the observation.
    #[must_use]
    pub const fn description(self) -> &'static str {
        match self {
            Self::LookThenMove => {
                "Measures the part pose once at the start, computes the goal camera pose from it and moves there on joint feedback alone; later images are ignored."
            }
            Self::Pbvs => {
                "Reconstructs the part pose from every image through the assumed calibration and servoes the camera pose error to zero in Cartesian space."
            }
            Self::Ibvs => {
                "Servoes the image positions of the part's model points to their goal pixels through the point interaction matrix; depth is the constant goal stand-off."
            }
            Self::Hybrid25d => {
                "Estimates the rotation and the depth ratio from the homography between the current and goal views; rotation is servoed in Cartesian space, translation in extended image coordinates."
            }
        }
    }

    /// Whether the target pose filter / delay compensation changes what this law consumes.
    ///
    /// It does not for look-then-move, which uses a single measurement by definition.
    #[must_use]
    pub const fn supports_estimator(self) -> bool {
        !matches!(self, Self::LookThenMove)
    }
}

/// The pose-reach task as known to the controller: the goal camera pose relative to the part
/// and the part's model points. Contains no ground truth about where the part is.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct PoseReachTask {
    /// Desired camera pose expressed in the part frame (`part_se3_cam_goal`, metres).
    pub part_se3_cam_goal: Isometry3<f64>,
    /// Model points of the part in the part frame (metres, on the `z = 0` face).
    pub feature_points_m: Vec<[f64; 3]>,
}

impl PoseReachTask {
    /// Pixels at which the model points appear from the goal pose, computed with the assumed
    /// intrinsics. `None` when a point is behind the camera or does not project.
    ///
    /// # Errors
    /// [`crate::ControlError::MissingRole`] without a wrist camera, or an error for a lens that
    /// cannot be used.
    pub fn goal_pixels(&self, assumed: &AssumedCalibration) -> Result<Option<Vec<[f64; 2]>>> {
        let cam = CalibrationBridge::to_calib_camera(&assumed.wrist_camera()?.params)?;
        let cam_se3_part = self.part_se3_cam_goal.inverse();
        Ok(self
            .feature_points_m
            .iter()
            .map(|&[x, y, z]| {
                let p = cam_se3_part * Point3::new(x, y, z);
                if p.z <= 1e-3 {
                    return None;
                }
                cam.project_point(&p).map(|px| [px.x, px.y])
            })
            .collect())
    }

    /// Depth of the part origin along the optical axis at the goal pose (metres).
    #[must_use]
    pub fn goal_depth_m(&self) -> f64 {
        (self.part_se3_cam_goal.inverse() * Point3::origin()).z
    }
}

/// Tuning parameters for [`LookThenMoveController`].
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct LookThenMoveConfig {
    /// Linear proportional gain of the open-loop move (1/s).
    pub gain_pos: f64,
    /// Angular proportional gain of the open-loop move (1/s).
    pub gain_rot: f64,
    /// Position threshold on the joint-feedback pose error for `Converged` (mm).
    pub converge_pos_mm: f64,
    /// Orientation threshold on the joint-feedback pose error for `Converged` (deg).
    pub converge_rot_deg: f64,
    /// Hold/stop thresholds while waiting for the single measurement.
    pub safety: SafetyConfig,
    /// DLS velocity resolution config.
    pub dls: DlsConfig,
}

impl Default for LookThenMoveConfig {
    fn default() -> Self {
        let pbvs = PbvsConfig::default();
        Self {
            gain_pos: pbvs.gain_pos,
            gain_rot: pbvs.gain_rot,
            converge_pos_mm: pbvs.converge_pos_mm,
            converge_rot_deg: pbvs.converge_rot_deg,
            safety: pbvs.safety,
            dls: pbvs.dls,
        }
    }
}

/// Look-then-move: the first usable observation fixes the goal camera pose in the assumed
/// world frame; the robot then moves there using forward kinematics only.
///
/// This is the "static look-and-move" structure of Hutchinson, Hager & Corke (1996): vision
/// provides one set-point and the loop is closed on joint feedback. It cannot correct a part
/// pose error, a hand-eye error or a part that moves after the look.
#[derive(Clone, Debug)]
pub struct LookThenMoveController {
    cfg: LookThenMoveConfig,
    part_se3_cam_goal: Isometry3<f64>,
    goal_world_se3_cam: Option<Isometry3<f64>>,
    resolver: DlsVelocityResolver,
    safety: SafetyMonitor,
}

impl LookThenMoveController {
    /// Create the controller for the goal camera pose `part_se3_cam_goal`.
    #[must_use]
    pub fn new(cfg: LookThenMoveConfig, part_se3_cam_goal: Isometry3<f64>) -> Self {
        Self {
            resolver: DlsVelocityResolver::new(cfg.dls),
            safety: SafetyMonitor::new(cfg.safety),
            cfg,
            part_se3_cam_goal,
            goal_world_se3_cam: None,
        }
    }

    /// The goal camera pose fixed by the look, in the assumed world frame (`None` before it).
    #[must_use]
    pub const fn goal_world_se3_cam(&self) -> Option<&Isometry3<f64>> {
        self.goal_world_se3_cam.as_ref()
    }

    /// Compute the joint velocity command; observations after the first usable one are ignored.
    pub fn step(
        &mut self,
        t_sim: f64,
        model: &RobotModel,
        q: &[f64],
        assumed: &AssumedCalibration,
        latest_obs: Option<&ObservationEnvelope<PointSetObservation>>,
    ) -> Result<RobotCommand> {
        let result = check_joints(model, q)
            .and_then(|()| self.command(t_sim, model, q, assumed, latest_obs));
        self.safety
            .finish_step(t_sim, model.dof(), latest_obs, result)
    }

    fn command(
        &mut self,
        t_sim: f64,
        model: &RobotModel,
        q: &[f64],
        assumed: &AssumedCalibration,
        latest_obs: Option<&ObservationEnvelope<PointSetObservation>>,
    ) -> Result<RobotCommand> {
        let dof = model.dof();
        // Before the look, which is taken only once.
        assumed.wrist_camera()?;
        if self.goal_world_se3_cam.is_none() {
            check_table(latest_obs.and_then(|env| env.payload.as_ref()), assumed)?;
            if let Err(halt) = self
                .safety
                .check_with(t_sim, latest_obs, not_the_wrist_camera)
            {
                return Ok(halt.into_command(dof));
            }
            let env = latest_obs.expect("safety verified payload exists");
            let obs = env.payload.as_ref().expect("safety verified payload");
            let Some(world_se3_part) = estimate_world_se3_object(env, obs, assumed)? else {
                return Ok(DlsVelocityResolver::zero_command(
                    dof,
                    ControllerStatus::Hold,
                    "look failed: part pose could not be reconstructed",
                ));
            };
            self.goal_world_se3_cam = Some(world_se3_part * self.part_se3_cam_goal);
        } else if let Err(halt) = self.safety.check_clock(t_sim, latest_obs) {
            // The goal needs no image any more, but a robot does not move by a clock that is at fault.
            return Ok(halt.into_command(dof));
        }
        let goal = self.goal_world_se3_cam.expect("goal fixed by the look");
        let (tcp_twist, pos_err_mm, rot_err_deg) = cartesian_pose_twist(
            model,
            q,
            assumed,
            &goal,
            self.cfg.gain_pos,
            self.cfg.gain_rot,
        )?;
        let status =
            if pos_err_mm <= self.cfg.converge_pos_mm && rot_err_deg <= self.cfg.converge_rot_deg {
                ControllerStatus::Converged
            } else {
                ControllerStatus::Tracking
            };
        self.resolver.resolve(model, q, tcp_twist, status, None)
    }
}

/// Tuning of all guidance laws for one pose-reach run.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct GuidanceConfig {
    /// Look-then-move parameters.
    pub look_then_move: LookThenMoveConfig,
    /// PBVS parameters.
    pub pbvs: PbvsConfig,
    /// IBVS parameters; `assumed_depth_m` is overwritten with the task's goal depth.
    pub ibvs: IbvsConfig,
    /// Hybrid 2.5D parameters.
    pub hybrid: Hybrid25dConfig,
}

/// A guidance law: maps the latest observation, the assumed calibration and the joint state
/// to a joint velocity command.
///
/// Implementations must use only their arguments (no ground truth) and must report loss of
/// the target through the returned [`ControllerStatus`] rather than keep moving. Joint angles that
/// do not fit the robot are [`crate::ControlError::InvalidInput`]. A calibration without a wrist
/// camera, or without a table where the pose of the part follows from pixels alone, is
/// [`crate::ControlError::MissingRole`]. The time of steps that return an
/// error, whichever it is, counts as a hold, so it ends in a latched stop.
pub trait GuidanceLaw: Debug + Send {
    /// Which law this is.
    fn kind(&self) -> GuidanceLawKind;

    /// Compute the command at simulation time `t_sim` for joint state `q`.
    fn step(
        &mut self,
        t_sim: f64,
        model: &RobotModel,
        q: &[f64],
        assumed: &AssumedCalibration,
        latest_obs: Option<&ObservationEnvelope<PointSetObservation>>,
    ) -> Result<RobotCommand>;

    /// Judge the command that the robot gets instead of the one that [`Self::step`] returned at the
    /// same time `t_sim`. Whoever changes a command of the law calls this in every step, so that a
    /// hold which the change caused ends in a stop too ([`SafetyMonitor::judge`]). If the change fails
    /// and the arm gets no command, that is a hold to judge as well. `predicted` says
    /// that the observation given to [`Self::step`] was a prediction because the newest image does not
    /// show the target ([`crate::TargetPoseFilter::is_predicting`]); motion on it takes no bad time
    /// away.
    fn judge(&mut self, t_sim: f64, command: RobotCommand, predicted: bool) -> RobotCommand;

    /// A step for a robot with `dof` joints in which [`Self::step`] cannot be asked, or the command
    /// cannot be used. `reason` says why, and `cause` is its kind, if it has one. The time counts as a
    /// hold, so the robot stops if it lasts. A latched stop and a fault of the control clock come first.
    fn hold(
        &mut self,
        t_sim: f64,
        dof: usize,
        latest_obs: Option<&ObservationEnvelope<PointSetObservation>>,
        cause: Option<StopCause>,
        reason: String,
    ) -> RobotCommand;

    /// Judge the time stamp of an observation when it arrives at `t_s`. One that is too far ahead stays
    /// refused, also if the next step comes so late that its lead is within the limit by then.
    fn note_arrival(&mut self, t_s: f64, obs: &ObservationEnvelope<PointSetObservation>);

    /// End a stop and start afresh, in a new time base. Look-then-move looks again.
    fn restart(&mut self);

    /// The same law in the same state.
    fn boxed_clone(&self) -> Box<dyn GuidanceLaw>;
}

impl Clone for Box<dyn GuidanceLaw> {
    fn clone(&self) -> Self {
        (**self).boxed_clone()
    }
}

macro_rules! impl_guidance_law {
    // `$forget` drops what the law remembers beside its safety monitor.
    ($ty:ty, $kind:expr, $forget:expr) => {
        impl GuidanceLaw for $ty {
            fn kind(&self) -> GuidanceLawKind {
                $kind
            }

            fn step(
                &mut self,
                t_sim: f64,
                model: &RobotModel,
                q: &[f64],
                assumed: &AssumedCalibration,
                latest_obs: Option<&ObservationEnvelope<PointSetObservation>>,
            ) -> Result<RobotCommand> {
                <$ty>::step(self, t_sim, model, q, assumed, latest_obs)
            }

            fn judge(
                &mut self,
                t_sim: f64,
                command: RobotCommand,
                predicted: bool,
            ) -> RobotCommand {
                if predicted {
                    self.safety.note_view(t_sim, false);
                }
                self.safety.judge(t_sim, command)
            }

            fn hold(
                &mut self,
                t_sim: f64,
                dof: usize,
                latest_obs: Option<&ObservationEnvelope<PointSetObservation>>,
                cause: Option<StopCause>,
                reason: String,
            ) -> RobotCommand {
                let halt = self.safety.hold_for(t_sim, latest_obs, cause, reason);
                self.safety.judge(t_sim, halt.into_command(dof))
            }

            fn note_arrival(&mut self, t_s: f64, obs: &ObservationEnvelope<PointSetObservation>) {
                self.safety.has_refused(t_s, obs);
            }

            fn restart(&mut self) {
                let forget: fn(&mut $ty) = $forget;
                forget(self);
                self.safety.reset();
            }

            fn boxed_clone(&self) -> Box<dyn GuidanceLaw> {
                Box::new(self.clone())
            }
        }
    };
}

impl_guidance_law!(
    LookThenMoveController,
    GuidanceLawKind::LookThenMove,
    |law| law.goal_world_se3_cam = None
);
impl_guidance_law!(PbvsController, GuidanceLawKind::Pbvs, |_| ());
impl_guidance_law!(IbvsController, GuidanceLawKind::Ibvs, |_| ());
impl_guidance_law!(Hybrid25dController, GuidanceLawKind::Hybrid25d, |_| ());

/// Construct the law `kind` for `task`.
#[must_use]
pub fn build_guidance_law(
    kind: GuidanceLawKind,
    task: &PoseReachTask,
    cfg: &GuidanceConfig,
) -> Box<dyn GuidanceLaw> {
    match kind {
        GuidanceLawKind::LookThenMove => Box::new(LookThenMoveController::new(
            cfg.look_then_move,
            task.part_se3_cam_goal,
        )),
        GuidanceLawKind::Pbvs => Box::new(PbvsController::new(cfg.pbvs, task.part_se3_cam_goal)),
        GuidanceLawKind::Ibvs => Box::new(IbvsController::new(IbvsConfig {
            assumed_depth_m: task.goal_depth_m(),
            ..cfg.ibvs
        })),
        GuidanceLawKind::Hybrid25d => Box::new(Hybrid25dController::new(cfg.hybrid, task)),
    }
}

#[cfg(test)]
mod tests {
    use etendue_core::calibration::{
        CameraParams, DistortionParams, FxFyCxCy, ProjectionParams, SensorParams,
    };
    use nalgebra::{Translation3, UnitQuaternion, Vector3};
    use vg_core::{
        CalibrationSet, CalibrationUncertainty, CameraCalibration, CameraId, ObservationStatus,
    };

    use super::*;
    use crate::error::ControlError;
    use crate::jacobian::tests::ur5e_model;
    use crate::target_estimator::{TargetFilterConfig, TargetPoseFilter};

    #[test]
    fn law_slugs_round_trip_and_match_serde() {
        for k in GuidanceLawKind::ALL {
            assert_eq!(GuidanceLawKind::from_slug(k.slug()), Some(k));
            assert_eq!(
                serde_json::to_string(&k).unwrap(),
                format!("\"{}\"", k.slug())
            );
        }
        assert!(!GuidanceLawKind::LookThenMove.supports_estimator());
        assert!(GuidanceLawKind::Ibvs.supports_estimator());
    }

    #[test]
    fn build_guidance_law_returns_the_requested_law() {
        // E0 set-point runs and G1 pose reach both select their law through this factory.
        let task = PoseReachTask {
            part_se3_cam_goal: Isometry3::translation(0.01, -0.02, -0.35),
            feature_points_m: vec![
                [-0.05, -0.03, 0.0],
                [0.05, -0.03, 0.0],
                [0.05, 0.03, 0.0],
                [-0.05, 0.03, 0.0],
            ],
        };
        assert!((task.goal_depth_m() - 0.35).abs() < 1e-12);
        for k in GuidanceLawKind::ALL {
            let law = build_guidance_law(k, &task, &GuidanceConfig::default());
            assert_eq!(law.kind(), k);
        }
    }

    const Q: [f64; 6] = [0.0, -1.57, 1.57, -1.57, -1.57, 0.0];

    /// A robot, its calibration, a task 0.35 m above the part, and the wrist camera's view of
    /// the part from 20 mm beside the goal.
    fn off_goal_setup() -> (
        RobotModel,
        AssumedCalibration,
        PoseReachTask,
        ObservationEnvelope<PointSetObservation>,
    ) {
        let cam_cal = CameraCalibration {
            params: CameraParams::new(
                ProjectionParams::Pinhole,
                DistortionParams::None,
                SensorParams::Identity,
                FxFyCxCy {
                    fx: 520.0,
                    fy: 520.0,
                    cx: 160.0,
                    cy: 120.0,
                },
            ),
            resolution: [320, 240],
            parent_se3_camera: Isometry3::translation(0.0, 0.0, 0.04),
        };
        let robot = ur5e_model();
        let world_se3_cam = robot.tcp_pose(&Q) * cam_cal.parent_se3_camera;
        let task = PoseReachTask {
            part_se3_cam_goal: Isometry3::from_parts(
                Translation3::new(0.0, 0.0, 0.35),
                UnitQuaternion::from_axis_angle(&Vector3::x_axis(), std::f64::consts::PI),
            ),
            feature_points_m: vec![
                [-0.04, -0.03, 0.0],
                [0.04, -0.03, 0.0],
                [0.04, 0.03, 0.0],
                [-0.04, 0.03, 0.0],
            ],
        };
        // Camera pose = part pose * goal, moved 20 mm sideways: solve for the part.
        let world_se3_part = world_se3_cam
            * Isometry3::translation(0.02, 0.0, 0.0)
            * task.part_se3_cam_goal.inverse();
        let assumed = AssumedCalibration::new(
            CalibrationSet::new("test", CalibrationUncertainty::default())
                .with_wrist_camera(cam_cal.clone())
                .with_table(world_se3_part),
        );
        let cam = CalibrationBridge::to_calib_camera(&cam_cal.params).unwrap();
        let cam_se3_part = world_se3_cam.inverse() * world_se3_part;
        let observed_pixels = task
            .feature_points_m
            .iter()
            .map(|&[x, y, z]| {
                let px = cam
                    .project_point(&(cam_se3_part * Point3::new(x, y, z)))
                    .unwrap();
                [px.x, px.y]
            })
            .collect();
        let env = ObservationEnvelope {
            seq: 1,
            camera_id: CameraId::EyeInHand,
            capture_time_s: 0.0,
            arrival_time_s: 0.0,
            frame_id: "cam".to_owned(),
            assumed_world_se3_camera_at_capture: world_se3_cam,
            quality: 1.0,
            status: ObservationStatus::Valid,
            timings: Default::default(),
            payload: Some(PointSetObservation {
                object_points_m: task.feature_points_m.clone(),
                observed_pixels,
                goal_pixels: task.goal_pixels(&assumed).unwrap().unwrap(),
                feature_depths_m: None,
                surface_normal_cam: None,
            }),
        };
        (robot, assumed, task, env)
    }

    #[test]
    fn an_observation_from_another_camera_holds_and_then_stops() {
        let (robot, assumed, task, wrist) = off_goal_setup();
        for kind in GuidanceLawKind::ALL {
            let new_law = || build_guidance_law(kind, &task, &GuidanceConfig::default());
            let cmd = new_law()
                .step(0.01, &robot, &Q, &assumed, Some(&wrist))
                .unwrap();
            assert_eq!(cmd.status, ControllerStatus::Tracking, "{kind:?}");
            // The left stereo eye is not the wrist camera either: it sits half a baseline away.
            for camera_id in [
                CameraId::External,
                CameraId::EyeInHandLeft,
                CameraId::Named("aux".to_owned()),
            ] {
                let mut law = new_law();
                let mut env = ObservationEnvelope {
                    camera_id,
                    ..wrist.clone()
                };
                let cmd = law.step(0.01, &robot, &Q, &assumed, Some(&env)).unwrap();
                assert_eq!(cmd.status, ControllerStatus::Hold, "{kind:?}");
                assert!(cmd.reason.unwrap().contains("camera"), "{kind:?}");
                env.capture_time_s = 0.6;
                let cmd = law.step(0.61, &robot, &Q, &assumed, Some(&env)).unwrap();
                assert_eq!(cmd.status, ControllerStatus::Stopped, "{kind:?}");
            }
        }
    }

    #[test]
    fn the_pose_filter_ignores_another_camera() {
        let (robot, assumed, _, wrist) = off_goal_setup();
        let cam_now = robot.tcp_pose(&Q) * assumed.wrist_camera().unwrap().parent_se3_camera;
        let mut filter = TargetPoseFilter::new(TargetFilterConfig::default());
        let external = ObservationEnvelope {
            camera_id: CameraId::External,
            ..wrist
        };
        assert!(
            filter
                .step(0.0, Some(&external), &assumed, &cam_now)
                .unwrap()
                .is_none()
        );
        assert!(filter.world_se3_part(&assumed).unwrap().is_none());
    }

    #[test]
    fn ibvs_holds_when_the_interaction_matrix_cannot_be_inverted() {
        let (robot, assumed, _, mut env) = off_goal_setup();
        // All points on the optical axis: the image says nothing about motion along or about it.
        let obs = env.payload.as_mut().unwrap();
        obs.observed_pixels = vec![[160.0, 120.0]; 4];
        let mut law = IbvsController::new(IbvsConfig {
            interaction_damping: 0.0,
            ..IbvsConfig::default()
        });
        let cmd = law.step(0.01, &robot, &Q, &assumed, Some(&env)).unwrap();
        assert_eq!(cmd.status, ControllerStatus::Hold, "{:?}", cmd.reason);
    }

    #[test]
    fn a_camera_clock_ahead_beyond_the_tolerance_never_moves_the_robot() {
        let (robot, assumed, task, wrist) = off_goal_setup();
        let cam_now = wrist.assumed_world_se3_camera_at_capture;
        for (kind, filtered) in GuidanceLawKind::ALL
            .map(|k| [(k, false), (k, true)])
            .concat()
        {
            let mut law = build_guidance_law(kind, &task, &GuidanceConfig::default());
            let mut filter = TargetPoseFilter::new(TargetFilterConfig::default());
            for i in 0..=50_u32 {
                let t = f64::from(i) * 0.01;
                let env = ObservationEnvelope {
                    seq: u64::from(i / 5),
                    capture_time_s: f64::from(i / 5) * 0.05 + 0.06,
                    ..wrist.clone()
                };
                let predicted = filter.step(t, Some(&env), &assumed, &cam_now).unwrap();
                assert!(predicted.is_none(), "t = {t}");
                // As the pose-reach runner does: the raw frame when the filter has nothing.
                let input = predicted.as_ref().filter(|_| filtered).or(Some(&env));
                let cmd = law.step(t, &robot, &Q, &assumed, input).unwrap();
                assert!(cmd.joint_vel_rad_s.iter().all(|v| *v == 0.0), "{kind:?}");
                let stopped = cmd.status == ControllerStatus::Stopped;
                assert_eq!(stopped, i == 50, "{kind:?} t = {t}");
            }
        }
    }

    #[test]
    fn the_pose_filter_forgets_the_part_when_the_control_clock_jumps_back() {
        let (_, assumed, _, wrist) = off_goal_setup();
        let cam_now = wrist.assumed_world_se3_camera_at_capture;
        let mut filter = TargetPoseFilter::new(TargetFilterConfig::default());
        let at = |seq: u64, capture_time_s: f64| ObservationEnvelope {
            seq,
            capture_time_s,
            ..wrist.clone()
        };
        let mut step = |t: f64, env: Option<&ObservationEnvelope<PointSetObservation>>| {
            filter.step(t, env, &assumed, &cam_now).unwrap()
        };
        assert!(step(5.0, Some(&at(1, 5.0))).is_some());
        assert!(step(4.0, None).is_none());
        assert!(step(4.02, Some(&at(2, 4.01))).is_some());
    }

    /// A law that holds in every step although a new, valid image arrives each 10 ms. Whatever the
    /// reason, the hold ends in a latched stop after the default dropout limit of 0.5 s.
    #[test]
    fn every_hold_of_a_law_ends_in_a_stop() {
        type Spoil = fn(&mut ObservationEnvelope<PointSetObservation>);
        let few: Spoil = |env| {
            let obs = env.payload.as_mut().unwrap();
            obs.object_points_m.truncate(2);
            obs.observed_pixels.truncate(2);
            obs.goal_pixels.truncate(2);
        };
        // The camera looks up, away from the table.
        let looks_up: Spoil = |env| {
            let pose = &mut env.assumed_world_se3_camera_at_capture;
            *pose *= UnitQuaternion::from_axis_angle(&Vector3::x_axis(), 3.0);
        };
        // All points on the optical axis.
        let one_pixel: Spoil = |env| {
            env.payload.as_mut().unwrap().observed_pixels = vec![[160.0, 120.0]; 4];
        };
        use GuidanceLawKind::{Hybrid25d, Ibvs, LookThenMove, Pbvs};
        let mut undamped = GuidanceConfig::default();
        undamped.ibvs.interaction_damping = 0.0;
        for (kind, spoil, named) in [
            (Pbvs, few, "correspondences"),
            (Pbvs, looks_up, "intersection failed"),
            (Ibvs, few, "features"),
            (Ibvs, one_pixel, "singular"),
            (Hybrid25d, few, "four point features"),
            (Hybrid25d, one_pixel, "degenerate"),
            (LookThenMove, few, "look failed"),
            (LookThenMove, looks_up, "look failed"),
        ] {
            let (robot, assumed, task, mut env) = off_goal_setup();
            let mut law = build_guidance_law(kind, &task, &undamped);
            spoil(&mut env);
            for i in 0..=60_u32 {
                let t = f64::from(i) * 0.01;
                (env.seq, env.capture_time_s) = (u64::from(i), t);
                let cmd = law.step(t, &robot, &Q, &assumed, Some(&env)).unwrap();
                let what = format!("{kind:?}, {named}, t = {t} s: {:?}", cmd.reason);
                assert!(cmd.joint_vel_rad_s.iter().all(|v| *v == 0.0), "{what}");
                let stopped = cmd.status == ControllerStatus::Stopped;
                assert_eq!(stopped, i >= 50, "{what}");
                let cause = stopped.then_some(StopCause::ObservationLost);
                assert_eq!(cmd.stop_cause, cause, "{what}");
                if i == 0 || stopped {
                    assert!(cmd.reason.as_ref().unwrap().contains(named), "{what}");
                }
            }
            // The stop stays when everything is good again.
            let (robot, assumed, _, mut env) = off_goal_setup();
            env.capture_time_s = 0.61;
            let cmd = law.step(0.61, &robot, &Q, &assumed, Some(&env)).unwrap();
            assert_eq!(cmd.status, ControllerStatus::Stopped, "{kind:?}, {named}");
        }
    }

    /// The control clock goes back by 0.5 s in the middle of the motion, and new images go on arriving.
    /// Nobody knows then how old anything is, so the arm holds, and it stops after the dropout limit of
    /// 0.5 s. Look-then-move needs no image after its look, but it needs the clock.
    #[test]
    fn a_law_does_not_move_after_its_clock_went_back() {
        let (robot, assumed, task, good) = off_goal_setup();
        for kind in GuidanceLawKind::ALL {
            let mut law = build_guidance_law(kind, &task, &GuidanceConfig::default());
            let mut step = |i: u32, t: f64| {
                let env = ObservationEnvelope {
                    seq: u64::from(i),
                    capture_time_s: t,
                    ..good.clone()
                };
                law.step(t, &robot, &Q, &assumed, Some(&env)).unwrap()
            };
            for i in 0..100 {
                let cmd = step(i, f64::from(i) * 0.01);
                assert_eq!(cmd.status, ControllerStatus::Tracking, "{kind:?}");
            }
            for i in 100..200 {
                let cmd = step(i, f64::from(i) * 0.01 - 0.5);
                let what = format!("{kind:?}, step {i}: {cmd:?}");
                assert_eq!(cmd.joint_vel_rad_s, [0.0; 6], "{what}");
                let stopped = cmd.status == ControllerStatus::Stopped;
                assert_eq!(stopped, i >= 150, "{what}");
                let cause = stopped.then_some(StopCause::ClockFault);
                assert_eq!(cmd.stop_cause, cause, "{what}");
            }
        }
    }

    /// The part lies 0.1 m further along x after the restart.
    #[test]
    fn a_restarted_law_moves_by_the_images_after_it() {
        let (robot, assumed, task, good) = off_goal_setup();
        let mut moved = good.clone();
        let shift = Isometry3::translation(0.1, 0.0, 0.0);
        let pose = &mut moved.assumed_world_se3_camera_at_capture;
        *pose = shift * *pose;
        for kind in GuidanceLawKind::ALL {
            let new_law = || build_guidance_law(kind, &task, &GuidanceConfig::default());
            let mut law = new_law();
            let _ = law.step(5.0, &robot, &Q, &assumed, Some(&good));
            for t in [5.1, 5.7] {
                let reason = "the guard is open".to_owned();
                let _ = law.hold(t, 6, None, Some(StopCause::RobotStateLost), reason);
            }
            let stopped = law.step(5.8, &robot, &Q, &assumed, Some(&good)).unwrap();
            assert_eq!(stopped.status, ControllerStatus::Stopped, "{kind:?}");
            assert_eq!(stopped.stop_cause, Some(StopCause::RobotStateLost));
            assert!(stopped.reason.unwrap().contains("the guard is open"));

            law.restart();
            let again = law.step(0.01, &robot, &Q, &assumed, Some(&moved)).unwrap();
            let fresh = new_law().step(0.01, &robot, &Q, &assumed, Some(&moved));
            assert_eq!(
                again.joint_vel_rad_s,
                fresh.unwrap().joint_vel_rad_s,
                "{kind:?}"
            );
        }
    }

    /// Joint angles that do not fit the robot give an error and no command, and the time counts as a
    /// hold. After less than the dropout limit of 0.5 s the law goes on, after that it has stopped.
    /// Look-then-move ignores the camera after its look (the image is 3 s old here), but not this.
    #[test]
    fn a_law_without_good_joint_angles_for_too_long_has_stopped() {
        let mut not_a_number = Q;
        not_a_number[0] = f64::NAN;
        for kind in GuidanceLawKind::ALL {
            for bad in [&not_a_number[..], &Q[..5]] {
                for (bad_steps, expected) in [
                    (40, ControllerStatus::Tracking),
                    (51, ControllerStatus::Stopped),
                ] {
                    let (robot, assumed, task, mut env) = off_goal_setup();
                    let mut law = build_guidance_law(kind, &task, &GuidanceConfig::default());
                    for i in 0..=300 + bad_steps {
                        let t = f64::from(i) * 0.01;
                        if kind != GuidanceLawKind::LookThenMove {
                            (env.seq, env.capture_time_s) = (i as u64, t);
                        }
                        let what = format!("{kind:?}, {} angles, t = {t} s", bad.len());
                        if (300..300 + bad_steps).contains(&i) {
                            let result = law.step(t, &robot, bad, &assumed, Some(&env));
                            let refused = matches!(result, Err(ControlError::InvalidInput(_)));
                            assert!(refused, "{what}: {result:?}");
                            continue;
                        }
                        let cmd = law.step(t, &robot, &Q, &assumed, Some(&env)).unwrap();
                        if i < 300 {
                            assert!(cmd.status.is_following(), "{what}: {cmd:?}");
                        } else if expected == ControllerStatus::Stopped {
                            assert_eq!(cmd.status, expected, "{what}");
                            assert_eq!(cmd.joint_vel_rad_s, [0.0; 6], "{what}");
                            assert!(cmd.reason.unwrap().contains("joint angles"), "{what}");
                        } else {
                            assert!(cmd.status.is_following(), "{what}: {cmd:?}");
                        }
                    }
                }
            }
        }
    }

    /// A step can also fail on what the camera or its calibration says: four pixels in one place, to
    /// which no rigid part fits, or a lens model that cannot be built. The law gives an error and no
    /// command, and the time counts as a hold: after the dropout limit of 0.5 s a good view finds a
    /// latched stop, after less the law goes on.
    #[test]
    fn a_law_whose_steps_fail_for_too_long_has_stopped() {
        use GuidanceLawKind::{Hybrid25d, Ibvs, LookThenMove, Pbvs};
        for (kind, bad_lens) in [
            (Pbvs, false),
            (Pbvs, true),
            (LookThenMove, false),
            (LookThenMove, true),
            (Ibvs, true),
            (Hybrid25d, true),
        ] {
            for (bad_steps, stops) in [(40, false), (51, true), (200, true)] {
                let (robot, assumed, task, good) = off_goal_setup();
                let mut law = build_guidance_law(kind, &task, &GuidanceConfig::default());
                let mut wrong = good.clone();
                let mut wrong_set = assumed.inner().clone();
                if bad_lens {
                    wrong_set.wrist_camera.as_mut().unwrap().params.sensor =
                        SensorParams::Homography { h: [[0.0; 3]; 3] };
                } else {
                    wrong.payload.as_mut().unwrap().observed_pixels = vec![[160.0, 120.0]; 4];
                }
                let wrong_set = AssumedCalibration::new(wrong_set);
                let what = format!("{kind:?}, bad lens {bad_lens}, {bad_steps} steps");
                for i in 0..=bad_steps {
                    let t = f64::from(i) * 0.01;
                    let (env, set) = if i < bad_steps {
                        (&mut wrong, &wrong_set)
                    } else {
                        (&mut good.clone(), &assumed)
                    };
                    (env.seq, env.capture_time_s) = (u64::from(i as u32), t);
                    let result = law.step(t, &robot, &Q, set, Some(env));
                    if i < bad_steps {
                        // An error, a hold of at least 30 ms after the first one, and then the stop.
                        let status = result.as_ref().ok().map(|cmd| cmd.status);
                        let expected = match i {
                            1 | 2 => Some(ControllerStatus::Hold),
                            51.. => Some(ControllerStatus::Stopped),
                            _ => None,
                        };
                        assert_eq!(status, expected, "{what}, step {i}: {result:?}");
                        continue;
                    }
                    let cmd = result.unwrap();
                    assert_eq!(
                        cmd.status == ControllerStatus::Stopped,
                        stops,
                        "{what}: {cmd:?}"
                    );
                    if stops {
                        assert_eq!(cmd.joint_vel_rad_s, [0.0; 6], "{what}");
                    }
                }
            }
        }
    }
}
