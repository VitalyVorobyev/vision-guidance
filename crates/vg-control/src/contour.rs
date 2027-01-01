//! Planar contour-following feedback controller and open-loop baseline.

use etendue_kinematics::RobotModel;
use nalgebra::{Isometry3, Matrix3, Point3, Rotation3, UnitQuaternion, Vector3};
use serde::{Deserialize, Serialize};
use vg_core::frames::mm_to_m;
use vg_core::{
    AssumedCalibration, ControllerStatus, LocalEdgeObservation, ObservationEnvelope, RobotCommand,
    StopCause,
};

use crate::error::{Result, check_joints};
use crate::estimator::{EdgeFilterConfig, EdgeStateEstimator};
use crate::governor::{BoundMpcConfig, BoundMpcGovernor};
use crate::jacobian::{DlsConfig, DlsVelocityResolver, camera_twist_to_tcp_base_twist};
use crate::safety::{Halt, SafetyConfig, SafetyMonitor};

/// Stand-off of the camera in a run that states none (m).
pub const DEFAULT_STANDOFF_M: f64 = 0.35;

/// What a contour controller brings over the edge. The point is held above the edge with its `+Z`
/// straight down and its `+X` along the edge, and the feed is the speed of this point.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum GuidedPoint {
    /// The wrist camera, for a cell that states no tool.
    Camera {
        /// Height of the camera above the edge (m).
        standoff_m: f64,
    },
    /// The tip of a tool.
    Tip {
        /// Pose of the tip in the robot's tool link, as the program knows it.
        tool0_se3_tip: Isometry3<f64>,
        /// Distance of the tip from the part (m).
        gap_m: f64,
    },
}

impl GuidedPoint {
    /// Pose of the point in the robot's tool link.
    ///
    /// # Errors
    /// [`crate::ControlError::MissingRole`] for [`Self::Camera`] without a wrist camera. A tip needs
    /// none.
    pub fn tool0_se3_point(&self, assumed: &AssumedCalibration) -> Result<Isometry3<f64>> {
        Ok(match self {
            Self::Camera { .. } => assumed.wrist_camera()?.parent_se3_camera,
            Self::Tip { tool0_se3_tip, .. } => *tool0_se3_tip,
        })
    }

    /// Where the robot program has the tip (world, m), if it has the wrist camera at
    /// `world_se3_cam`. `None` for [`Self::Camera`]: the camera measures the point under itself.
    ///
    /// # Errors
    /// [`crate::ControlError::MissingRole`] for a tip without a wrist camera.
    pub fn tip_seen_from(
        &self,
        world_se3_cam: &Isometry3<f64>,
        assumed: &AssumedCalibration,
    ) -> Result<Option<Point3<f64>>> {
        let Self::Tip { tool0_se3_tip, .. } = self else {
            return Ok(None);
        };
        let cam_se3_link = assumed.wrist_camera()?.parent_se3_camera.inverse();
        let tip = (world_se3_cam * cam_se3_link) * tool0_se3_tip;
        Ok(Some(Point3::from(tip.translation.vector)))
    }

    /// Height of the point above the edge (m).
    #[must_use]
    pub const fn height_m(&self) -> f64 {
        match self {
            Self::Camera { standoff_m } => *standoff_m,
            Self::Tip { gap_m, .. } => *gap_m,
        }
    }
}

/// Tuning parameters for [`ContourFollowerController`].
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct ContourControlConfig {
    /// Nominal tangential inspection speed along the edge (m/s).
    pub nominal_speed_m_s: f64,
    /// Distance from the edge that the arm holds (mm). Positive: to the left of the travel, seen
    /// from above. The arm goes clockwise around a closed part, so that is outside the part, and a
    /// negative value is inside. Give `contour_offset_mm` the same value.
    ///
    /// Counted along the normal of the observed edge.
    pub desired_lateral_offset_mm: f64,
    /// Desired height of the camera above the assumed worktable (m); with a wrist stereo pair, above
    /// the measured part. Absent: 0.35 m, or the height that the tool of the cell gives. A cell with
    /// a tool refuses a value here.
    ///
    /// The controllers do not read it: whoever starts them gives them a [`GuidedPoint`].
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub desired_standoff_m: Option<f64>,
    /// Lateral cross-track proportional gain (1/s).
    pub gain_lateral: f64,
    /// Vertical stand-off proportional gain (1/s).
    pub gain_standoff: f64,
    /// Orientation alignment gain (1/s).
    pub gain_yaw: f64,
    /// Slows the motion on curves: the speed is divided by 1 + this length × the curvature of the
    /// path (mm). 0 keeps the nominal speed. Not used in open loop.
    pub curvature_slowdown_mm: f64,
    /// Predict the edge to the present time with a Kalman filter, against the delay of the camera,
    /// and feed its velocity forward. Not used in open loop.
    #[serde(default, alias = "use_ekf_delay_comp")]
    pub use_delay_filter: bool,
    /// Settings of the filter that `use_delay_filter` switches on.
    #[serde(default, alias = "ekf")]
    pub delay_filter: EdgeFilterConfig,
    /// Governor that keeps the tool in a corridor around the path. Not used in open loop.
    #[serde(default)]
    pub bound_mpc: BoundMpcConfig,
    /// When the arm holds and stops because the edge or the seam is lost or its image is too old.
    /// Laser runs use this too. Not used in open loop.
    pub safety: SafetyConfig,
    /// How the motion of the camera becomes joint velocities. Laser runs use this too.
    pub dls: DlsConfig,
}

impl Default for ContourControlConfig {
    fn default() -> Self {
        Self {
            nominal_speed_m_s: 0.045,
            desired_lateral_offset_mm: 0.0,
            desired_standoff_m: None,
            gain_lateral: 4.0,
            gain_standoff: 3.0,
            gain_yaw: 3.5,
            curvature_slowdown_mm: 20.0,
            use_delay_filter: false,
            delay_filter: EdgeFilterConfig::default(),
            bound_mpc: BoundMpcConfig::default(),
            safety: SafetyConfig::default(),
            dls: DlsConfig::default(),
        }
    }
}

/// Desired downward-looking OpenCV camera orientation whose `+X` axis aligns
/// with planar tangent `(tx, ty, 0)` and `+Z` points along `-Z_world`.
#[must_use]
pub fn desired_downward_camera_rotation(tangent_world: [f64; 2]) -> UnitQuaternion<f64> {
    let norm = tangent_world[0].hypot(tangent_world[1]).max(1e-12);
    let cam_x = Vector3::new(tangent_world[0] / norm, tangent_world[1] / norm, 0.0);
    let cam_z = Vector3::new(0.0, 0.0, -1.0);
    let cam_y = cam_z.cross(&cam_x);
    let mat = Matrix3::from_columns(&[cam_x, cam_y, cam_z]);
    UnitQuaternion::from_rotation_matrix(&Rotation3::from_matrix_unchecked(mat))
}

/// Closed-loop planar contour follower combining tangential feedforward with
/// lateral cross-track, yaw, and stand-off feedback.
#[derive(Clone, Debug)]
pub struct ContourFollowerController {
    cfg: ContourControlConfig,
    point: GuidedPoint,
    resolver: DlsVelocityResolver,
    safety: SafetyMonitor,
    filter: EdgeStateEstimator,
    bound_mpc: BoundMpcGovernor,
    last_t_sim: Option<f64>,
    last_is_predicted: bool,
}

impl ContourFollowerController {
    /// Create a closed-loop follower that brings `point` over the edge.
    #[must_use]
    pub fn new(cfg: ContourControlConfig, point: GuidedPoint) -> Self {
        let mut filter_cfg = cfg.delay_filter;
        filter_cfg.max_predict_s = filter_cfg.max_predict_s.max(cfg.safety.max_stale_s);
        Self {
            resolver: DlsVelocityResolver::new(cfg.dls),
            safety: SafetyMonitor::new(cfg.safety),
            filter: EdgeStateEstimator::new(filter_cfg),
            bound_mpc: BoundMpcGovernor::new(cfg.bound_mpc),
            last_t_sim: None,
            last_is_predicted: false,
            cfg,
            point,
        }
    }

    /// Whether the most recent control step moved on a prediction of the filter, because the newest
    /// frame did not show the edge or was rejected as a jump.
    #[must_use]
    pub const fn last_step_was_predicted(&self) -> bool {
        self.last_is_predicted
    }

    /// Explicitly reset the safety monitor (loss timer and any latched `Stopped` state). The
    /// follower starts afresh from the next frame: an edge or an integral from before the stop may
    /// no longer be true.
    pub fn reset_safety(&mut self) {
        self.safety.reset();
        self.reset_after_recovery();
        self.last_t_sim = None;
    }

    /// Explicitly latch a non-recoverable `Stopped` safety state (e.g., cross-sensor epipolar fault).
    pub fn latch_stop(&mut self, cause: StopCause, reason: String) {
        self.safety.latch_stop(cause, reason);
    }

    /// See [`SafetyMonitor::explain_ambiguity`].
    pub fn explain_ambiguity(&mut self, why: &str) {
        self.safety.explain_ambiguity(why);
    }

    /// Judge the time stamp of a frame when it arrives at `t_s`. One that is too far ahead stays
    /// refused, also if the next step comes so late that its lead is within the limit by then.
    pub fn note_arrival(&mut self, t_s: f64, obs: &ObservationEnvelope<LocalEdgeObservation>) {
        self.safety.has_refused(t_s, obs);
    }

    /// A step for a robot with `dof` joints whose present angles the caller does not know. `reason`
    /// says why, and `cause` is its kind, if it has one. The time counts as a hold, so the robot stops
    /// if it lasts. A latched stop and a fault of the control clock come first, as in [`Self::step`].
    pub fn hold(
        &mut self,
        t_sim: f64,
        dof: usize,
        latest_obs: Option<&ObservationEnvelope<LocalEdgeObservation>>,
        cause: Option<StopCause>,
        reason: String,
    ) -> RobotCommand {
        self.last_is_predicted = false;
        let halt = self.safety.hold_for(t_sim, latest_obs, cause, reason);
        self.safety.judge(t_sim, halt.into_command(dof))
    }

    /// Reset estimator state after an externally verified Tier-3 global recovery.
    pub fn reset_after_recovery(&mut self) {
        self.filter.reinitialize();
        self.bound_mpc.reset();
    }

    /// Compute joint velocity command from the latest [`LocalEdgeObservation`].
    ///
    /// # Errors
    /// [`crate::ControlError::InvalidInput`] when `q` does not fit the robot, and
    /// [`crate::ControlError::MissingRole`] without a wrist camera if that is the guided point.
    /// Nothing else of the calibration is read.
    pub fn step(
        &mut self,
        t_sim: f64,
        model: &RobotModel,
        q: &[f64],
        assumed: &AssumedCalibration,
        latest_obs: Option<&ObservationEnvelope<LocalEdgeObservation>>,
    ) -> Result<RobotCommand> {
        self.last_is_predicted = false;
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
        latest_obs: Option<&ObservationEnvelope<LocalEdgeObservation>>,
    ) -> Result<RobotCommand> {
        let dof = model.dof();
        let base_se3_tool0 = model.tcp_pose(q);
        let tool0_se3_point = self.point.tool0_se3_point(assumed)?;
        let assumed_world_se3_point = base_se3_tool0 * tool0_se3_point;

        // A latched stop and a clock fault outrank everything, including the delay filter's
        // coasting, which skips `SafetyMonitor::check` while frames are lost.
        if let Err(halt) = self.safety.check_clock(t_sim, latest_obs) {
            return Ok(halt.into_command(dof));
        }
        let dt_s = self
            .last_t_sim
            .map_or(0.01, |prev| (t_sim - prev).clamp(1e-4, 0.2));
        self.last_t_sim = Some(t_sim);

        let mut obj_ff_vel_world = Vector3::zeros();
        let mut obj_omega_z = 0.0_f64;
        let mut reason = None;

        let active_obs: LocalEdgeObservation = if self.cfg.use_delay_filter {
            // The filter does not see the frames of a stop, so the monitor tells it which to skip.
            let accepted = latest_obs.filter(|env| !self.safety.has_refused(t_sim, env));
            let est = self.filter.step(t_sim, accepted, &assumed_world_se3_point);
            // Without an estimate there is nothing to follow: a frame that the filter did not
            // take is not used in its place.
            let unfiltered = est.is_none();
            let usable = latest_obs.is_some_and(|e| e.status.is_usable() && e.payload.is_some());
            // The filter bridges lost and rejected frames only while the robot moves. A robot on hold
            // waits for a frame that shows the edge where it can be.
            let holds = self.safety.holds();
            let rejected = usable && self.filter.last_update_was_rejected();
            if (usable || unfiltered || holds)
                && let Err(halt) = self.safety.check_with(t_sim, latest_obs, |_| {
                    if unfiltered {
                        Some("delay filter has no estimate".to_owned())
                    } else {
                        (holds && rejected).then(|| "delay filter rejects a jump".to_owned())
                    }
                })
            {
                return Ok(halt.into_command(dof));
            }
            let est = est.expect("the check refuses a step without an estimate");
            self.last_is_predicted = est.is_predicted;
            self.safety.note_view(t_sim, !est.is_predicted);
            obj_ff_vel_world = Vector3::new(
                est.object_normal_vel_world_m_s[0],
                est.object_normal_vel_world_m_s[1],
                0.0,
            );
            obj_omega_z = est.object_omega_rad_s;
            reason = est
                .velocity_limited
                .then(|| "speed of the part above the limit of the delay filter".to_owned());
            est.observation
        } else {
            if let Err(halt) = self.safety.check(t_sim, latest_obs) {
                return Ok(halt.into_command(dof));
            }
            let env = latest_obs.expect("safety verified payload exists");
            env.payload
                .as_ref()
                .expect("safety verified payload")
                .clone()
        };
        let obs = &active_obs;

        let curvature_inv_mm = obs.curvature_inv_mm;

        let t_w = Vector3::new(obs.tangent_world[0], obs.tangent_world[1], 0.0);
        let n_w = Vector3::new(obs.normal_world[0], obs.normal_world[1], 0.0);
        let edge_w = Vector3::new(
            obs.edge_point_world_m[0],
            obs.edge_point_world_m[1],
            obs.edge_point_world_m[2],
        );

        let point_w = assumed_world_se3_point.translation.vector;
        let desired_lat_m = mm_to_m(self.cfg.desired_lateral_offset_mm);
        let surface_z_m = edge_w.z;

        let r_desired = desired_downward_camera_rotation(obs.tangent_world);
        let r_err = assumed_world_se3_point.rotation.inverse() * r_desired;
        let raw_lat_err_m = (point_w - edge_w).dot(&n_w) - desired_lat_m;

        // Smoothly modulate tangential speed around high-curvature corners and uncertain segments.
        let speed_scale = 1.0 / (1.0 + self.cfg.curvature_slowdown_mm * curvature_inv_mm.abs());
        let v_tangent_nom = self.cfg.nominal_speed_m_s * speed_scale;
        let mpc_out = self.bound_mpc.govern(
            dt_s,
            raw_lat_err_m,
            r_err.scaled_axis().z,
            curvature_inv_mm,
            v_tangent_nom,
        );
        let v_tangent = mpc_out.v_tangent_m_s;
        let lat_err_m = mpc_out.effective_lat_err_m;

        let omega_ff_world = Vector3::new(
            0.0,
            0.0,
            v_tangent * curvature_inv_mm * 1000.0 + obj_omega_z,
        );
        let w_point = r_err.scaled_axis() * self.cfg.gain_yaw
            + assumed_world_se3_point.rotation.inverse() * omega_ff_world;

        let height_err_m = (point_w.z - surface_z_m) - self.point.height_m();
        let v_world = t_w * v_tangent + obj_ff_vel_world
            - n_w * (self.cfg.gain_lateral * lat_err_m)
            - Vector3::z() * (self.cfg.gain_standoff * height_err_m);
        let v_point = assumed_world_se3_point.rotation.inverse() * v_world;

        let twist_point = [
            v_point.x, v_point.y, v_point.z, w_point.x, w_point.y, w_point.z,
        ];
        let tcp_twist =
            camera_twist_to_tcp_base_twist(&base_se3_tool0, &tool0_se3_point, &twist_point);

        self.resolver
            .resolve(model, q, tcp_twist, ControllerStatus::Tracking, reason)
    }
}

/// Open-loop path-tracking baseline moving along an initial planned nominal path
/// without live eye-in-hand feedback.
#[derive(Clone, Debug)]
pub struct OpenLoopPathController {
    cfg: ContourControlConfig,
    point: GuidedPoint,
    waypoints_world_m: Vec<[f64; 3]>,
    tangents_world: Vec<[f64; 2]>,
    idx: usize,
    resolver: DlsVelocityResolver,
}

impl OpenLoopPathController {
    /// Construct a controller that moves `point` along ordered waypoints (world, m).
    #[must_use]
    pub fn new(
        cfg: ContourControlConfig,
        point: GuidedPoint,
        waypoints_world_m: Vec<[f64; 3]>,
        tangents_world: Vec<[f64; 2]>,
    ) -> Self {
        Self {
            resolver: DlsVelocityResolver::new(cfg.dls),
            cfg,
            point,
            waypoints_world_m,
            tangents_world,
            idx: 0,
        }
    }

    /// Advance open-loop path tracking without consuming live visual observations.
    ///
    /// # Errors
    /// [`crate::ControlError::InvalidInput`] when `q` does not fit the robot, and
    /// [`crate::ControlError::MissingRole`] without a table, or without a wrist camera if that is
    /// the guided point.
    pub fn step(
        &mut self,
        model: &RobotModel,
        q: &[f64],
        assumed: &AssumedCalibration,
    ) -> Result<RobotCommand> {
        check_joints(model, q)?;
        if self.waypoints_world_m.is_empty() {
            return Ok(
                Halt::stop(StopCause::NoPath, "open-loop path is empty".to_owned())
                    .into_command(model.dof()),
            );
        }

        let base_se3_tool0 = model.tcp_pose(q);
        let tool0_se3_point = self.point.tool0_se3_point(assumed)?;
        let table_z_m = assumed.world_se3_table()?.translation.vector.z;
        let assumed_world_se3_point = base_se3_tool0 * tool0_se3_point;
        let point_w = assumed_world_se3_point.translation.vector;

        // Advance waypoint index when within 4 mm in XY.
        while self.idx + 1 < self.waypoints_world_m.len() {
            let wp = self.waypoints_world_m[self.idx];
            let d = (point_w.x - wp[0]).hypot(point_w.y - wp[1]);
            if d < 0.004 {
                self.idx += 1;
            } else {
                break;
            }
        }

        let wp = self.waypoints_world_m[self.idx];
        let tan = self.tangents_world[self.idx];
        let t_w = Vector3::new(tan[0], tan[1], 0.0);
        let n_w = Vector3::new(-tan[1], tan[0], 0.0);
        let wp_vec = Vector3::new(wp[0], wp[1], wp[2]);
        let lat_err_m = (point_w - wp_vec).dot(&n_w);
        let height_err_m = (point_w.z - table_z_m) - self.point.height_m();

        let is_end = self.idx + 1 == self.waypoints_world_m.len()
            && (point_w.x - wp[0]).hypot(point_w.y - wp[1]) < 0.002;
        if is_end {
            return Ok(DlsVelocityResolver::zero_command(
                model.dof(),
                ControllerStatus::Converged,
                "open-loop path completed",
            ));
        }

        let v_world = t_w * self.cfg.nominal_speed_m_s
            - n_w * (self.cfg.gain_lateral * lat_err_m)
            - Vector3::z() * (self.cfg.gain_standoff * height_err_m);
        let r_desired = desired_downward_camera_rotation(tan);
        let r_err = assumed_world_se3_point.rotation.inverse() * r_desired;
        let w_point = r_err.scaled_axis() * self.cfg.gain_yaw;
        let v_point = assumed_world_se3_point.rotation.inverse() * v_world;

        let twist_point = [
            v_point.x, v_point.y, v_point.z, w_point.x, w_point.y, w_point.z,
        ];
        let tcp_twist =
            camera_twist_to_tcp_base_twist(&base_se3_tool0, &tool0_se3_point, &twist_point);

        self.resolver
            .resolve(model, q, tcp_twist, ControllerStatus::Tracking, None)
    }
}

#[cfg(test)]
mod tests {
    use etendue_core::calibration::{DistortionParams, FxFyCxCy, ProjectionParams, SensorParams};
    use nalgebra::Isometry3;
    use vg_core::{
        AssumedCalibration, CalibrationSet, CalibrationUncertainty, CameraCalibration, CameraId,
        ObservationStatus,
    };

    use super::*;
    use crate::jacobian::tests::ur5e_model;

    fn camera_follower(cfg: ContourControlConfig) -> ContourFollowerController {
        let standoff_m = DEFAULT_STANDOFF_M;
        ContourFollowerController::new(cfg, GuidedPoint::Camera { standoff_m })
    }

    fn test_assumed() -> AssumedCalibration {
        let cam_cal = CameraCalibration {
            params: etendue_core::calibration::CameraParams::new(
                ProjectionParams::Pinhole,
                DistortionParams::None,
                SensorParams::Identity,
                FxFyCxCy {
                    fx: 1000.0,
                    fy: 1000.0,
                    cx: 320.0,
                    cy: 240.0,
                },
            ),
            resolution: [640, 480],
            parent_se3_camera: Isometry3::identity(),
        };
        AssumedCalibration::new(
            CalibrationSet::new("test", CalibrationUncertainty::default())
                .with_wrist_camera(cam_cal)
                .with_table(Isometry3::identity()),
        )
    }

    #[test]
    fn delay_filter_prediction_horizon_covers_max_stale_s() {
        let mut ctrl = camera_follower(ContourControlConfig {
            use_delay_filter: true,
            ..ContourControlConfig::default()
        });
        let robot = ur5e_model();
        let assumed = test_assumed();
        let q = [0.0, -1.57, 1.57, -1.57, -1.57, 0.0];
        let env = ObservationEnvelope {
            seq: 1,
            camera_id: CameraId::EyeInHand,
            capture_time_s: 0.0,
            arrival_time_s: 0.01,
            frame_id: "world".to_owned(),
            assumed_world_se3_camera_at_capture: Isometry3::identity(),
            quality: 0.9,
            status: ObservationStatus::Valid,
            timings: Default::default(),
            payload: Some(LocalEdgeObservation {
                edge_point_world_m: [0.4, 0.0, 0.0],
                tangent_world: [1.0, 0.0],
                normal_world: [0.0, 1.0],
                lateral_error_mm: 0.0,
                curvature_inv_mm: 0.0,
                support: 0.95,
                residual_rms_px: 0.2,
                covariance: None,
                overlay: None,
                stereo: None,
            }),
        };
        let _ = ctrl.step(0.01, &robot, &q, &assumed, Some(&env)).unwrap();
        let lost = ObservationEnvelope {
            seq: 2,
            status: ObservationStatus::Lost,
            payload: None,
            ..env
        };
        let cmd = ctrl.step(0.20, &robot, &q, &assumed, Some(&lost)).unwrap();
        // The edge is far from the camera, so the correction runs at the speed limit.
        assert_eq!(cmd.status, ControllerStatus::LimitSaturated);
        assert!(ctrl.last_step_was_predicted());
    }

    fn edge_envelope(seq: u64, t: f64) -> ObservationEnvelope<LocalEdgeObservation> {
        ObservationEnvelope {
            seq,
            camera_id: CameraId::EyeInHand,
            capture_time_s: t,
            arrival_time_s: t + 0.01,
            frame_id: "world".to_owned(),
            assumed_world_se3_camera_at_capture: Isometry3::identity(),
            quality: 0.9,
            status: ObservationStatus::Valid,
            timings: Default::default(),
            payload: Some(LocalEdgeObservation {
                edge_point_world_m: [0.4, 0.0, 0.0],
                tangent_world: [1.0, 0.0],
                normal_world: [0.0, 1.0],
                lateral_error_mm: 0.0,
                curvature_inv_mm: 0.0,
                support: 0.95,
                residual_rms_px: 0.2,
                covariance: None,
                overlay: None,
                stereo: None,
            }),
        }
    }

    /// The tip stands over the edge, `offset_m` to its left and `lift_m` too high, and is turned by
    /// `yaw_rad` against it. Its lever to the tool link follows from the joint angles.
    fn tip_command(offset_m: f64, lift_m: f64, yaw_rad: f64) -> (RobotCommand, Vector3<f64>) {
        let (robot, assumed) = (ur5e_model(), test_assumed());
        let mut env = edge_envelope(1, 0.0);
        env.payload.as_mut().unwrap().curvature_inv_mm = 0.001;
        let gap_m = 0.005;
        let world_se3_tip = Isometry3::from_parts(
            nalgebra::Translation3::new(0.4, offset_m, gap_m + lift_m),
            desired_downward_camera_rotation([yaw_rad.cos(), yaw_rad.sin()]),
        );
        let world_se3_link = robot.tcp_pose(&Q);
        let point = GuidedPoint::Tip {
            tool0_se3_tip: world_se3_link.inverse() * world_se3_tip,
            gap_m,
        };
        let mut ctrl = ContourFollowerController::new(ContourControlConfig::default(), point);
        let cmd = ctrl.step(0.01, &robot, &Q, &assumed, Some(&env)).unwrap();
        let lever = world_se3_tip.translation.vector - world_se3_link.translation.vector;
        (cmd, lever)
    }

    /// Worked out by hand: the tip moves at 45 / (1 + 20 * 0.001) = 44.12 mm/s along `+X` and
    /// turns with the edge, 0.04412 rad/s. The tool link goes round the tip. The camera of this
    /// calibration sits in the tool link and must have no part in it.
    #[test]
    fn the_feed_is_the_speed_of_the_tip() {
        let feed = 0.045 / 1.02;
        for (offset_m, lift_m, yaw_rad, expected, turn) in [
            (0.0, 0.0, 0.0, [feed, 0.0, 0.0], feed),
            (0.002, 0.0, 0.0, [feed, -0.008, 0.0], feed),
            (0.0, 0.002, 0.0, [feed, 0.0, -0.006], feed),
            (0.0, 0.0, 0.01, [feed, 0.0, 0.0], feed - 0.035),
        ] {
            let (cmd, lever) = tip_command(offset_m, lift_m, yaw_rad);
            assert_eq!(cmd.status, ControllerStatus::Tracking, "{:?}", cmd.reason);
            let t = cmd.tcp_twist_base;
            let omega = Vector3::new(t[3], t[4], t[5]);
            let tip = Vector3::new(t[0], t[1], t[2]) + omega.cross(&lever);
            assert!((tip - Vector3::from(expected)).norm() < 1e-9, "{tip}");
            assert!((omega - Vector3::z() * turn).norm() < 1e-9, "{omega}");
        }
    }

    #[test]
    fn latched_stop_is_honoured_while_the_delay_filter_coasts() {
        let mut ctrl = camera_follower(ContourControlConfig {
            use_delay_filter: true,
            ..ContourControlConfig::default()
        });
        let robot = ur5e_model();
        let assumed = test_assumed();
        let q = [0.0, -1.57, 1.57, -1.57, -1.57, 0.0];
        let env = edge_envelope(1, 0.0);
        let moving = ctrl.step(0.01, &robot, &q, &assumed, Some(&env)).unwrap();
        assert_eq!(moving.status, ControllerStatus::LimitSaturated);

        // The stereo pitch check latches a stop and reports the frame as lost.
        ctrl.latch_stop(StopCause::CalibrationFault, "pitch fault".to_owned());
        let lost = ObservationEnvelope {
            seq: 2,
            status: ObservationStatus::Lost,
            payload: None,
            ..env
        };
        let cmd = ctrl.step(0.05, &robot, &q, &assumed, Some(&lost)).unwrap();
        assert_eq!(cmd.status, ControllerStatus::Stopped);
        assert!(cmd.joint_vel_rad_s.iter().all(|v| *v == 0.0));
    }

    #[test]
    fn non_finite_observation_never_reaches_the_joints() {
        for use_delay_filter in [false, true] {
            let mut ctrl = camera_follower(ContourControlConfig {
                use_delay_filter,
                ..ContourControlConfig::default()
            });
            let robot = ur5e_model();
            let assumed = test_assumed();
            let q = [0.0, -1.57, 1.57, -1.57, -1.57, 0.0];
            let mut env = edge_envelope(1, 0.0);
            env.payload.as_mut().unwrap().edge_point_world_m[1] = f64::NAN;
            let cmd = ctrl.step(0.01, &robot, &q, &assumed, Some(&env)).unwrap();
            assert_eq!(cmd.status, ControllerStatus::Hold);
            assert!(cmd.joint_vel_rad_s.iter().all(|v| *v == 0.0));
        }
    }

    #[test]
    fn a_frame_from_the_future_does_not_feed_the_delay_filter() {
        let mut ctrl = camera_follower(ContourControlConfig {
            use_delay_filter: true,
            ..ContourControlConfig::default()
        });
        let robot = ur5e_model();
        let assumed = test_assumed();
        let q = [0.0, -1.57, 1.57, -1.57, -1.57, 0.0];
        // Stamped 10 s ahead of the control clock, then every frame is lost.
        let env = edge_envelope(1, 10.0);
        let cmd = ctrl.step(0.01, &robot, &q, &assumed, Some(&env)).unwrap();
        assert_eq!(cmd.status, ControllerStatus::Hold);
        let lost = ObservationEnvelope {
            seq: 2,
            status: ObservationStatus::Lost,
            payload: None,
            ..env
        };
        let cmd = ctrl.step(1.0, &robot, &q, &assumed, Some(&lost)).unwrap();
        assert_eq!(cmd.status, ControllerStatus::Stopped, "{:?}", cmd.reason);
    }

    #[test]
    fn a_camera_clock_ahead_beyond_the_tolerance_latches_a_stop() {
        let (robot, assumed) = (ur5e_model(), test_assumed());
        let q = [0.0, -1.57, 1.57, -1.57, -1.57, 0.0];
        for (use_delay_filter, offset_s) in [false, true]
            .into_iter()
            .flat_map(|f| [0.05, 0.06, 0.08, 0.10].map(|o| (f, o)))
        {
            let mut ctrl = camera_follower(ContourControlConfig {
                use_delay_filter,
                ..ContourControlConfig::default()
            });
            for i in 0..=60_u32 {
                let env = edge_envelope(u64::from(i / 5), f64::from(i / 5) * 0.05 + offset_s);
                let t = f64::from(i) * 0.01;
                let cmd = ctrl.step(t, &robot, &q, &assumed, Some(&env)).unwrap();
                let what = format!("filter {use_delay_filter}, offset {offset_s}, t = {t}");
                assert!(cmd.joint_vel_rad_s.iter().all(|v| *v == 0.0), "{what}");
                let stopped = cmd.status == ControllerStatus::Stopped;
                assert_eq!(stopped, i >= 50, "{what}: {:?}", cmd.reason);
            }
        }
    }

    #[test]
    fn a_control_clock_that_jumps_back_stops_a_coasting_follower() {
        let (robot, assumed) = (ur5e_model(), test_assumed());
        let q = [0.0, -1.57, 1.57, -1.57, -1.57, 0.0];
        let mut ctrl = camera_follower(ContourControlConfig {
            use_delay_filter: true,
            ..ContourControlConfig::default()
        });
        let env = edge_envelope(1, 5.0);
        let cmd = ctrl.step(5.0, &robot, &q, &assumed, Some(&env)).unwrap();
        assert!(cmd.status.is_following());
        let lost = ObservationEnvelope {
            seq: 2,
            status: ObservationStatus::Lost,
            payload: None,
            ..env
        };
        // Coasting on the filter, then the clock goes back to a time after the last good frame.
        let cmd = ctrl.step(5.1, &robot, &q, &assumed, Some(&lost)).unwrap();
        assert!(cmd.status.is_following());
        for i in 0..=50_u32 {
            let t = 5.05 + f64::from(i) * 0.01;
            let cmd = ctrl.step(t, &robot, &q, &assumed, Some(&lost)).unwrap();
            let stopped = cmd.status == ControllerStatus::Stopped;
            assert!(stopped || cmd.status == ControllerStatus::Hold, "t = {t}");
            assert_eq!(stopped, i == 50, "t = {t}");
            assert!(cmd.reason.unwrap().contains("control clock"));
        }
    }

    fn lost_envelope(seq: u64, t: f64) -> ObservationEnvelope<LocalEdgeObservation> {
        ObservationEnvelope {
            status: ObservationStatus::Lost,
            payload: None,
            ..edge_envelope(seq, t)
        }
    }

    fn follower(use_delay_filter: bool, bound_mpc: bool) -> ContourFollowerController {
        let mut cfg = ContourControlConfig {
            use_delay_filter,
            ..ContourControlConfig::default()
        };
        cfg.bound_mpc.enabled = bound_mpc;
        camera_follower(cfg)
    }

    const Q: [f64; 6] = [0.0, -1.57, 1.57, -1.57, -1.57, 0.0];

    #[test]
    fn a_reset_does_not_accept_a_frame_that_came_from_the_future_during_the_stop() {
        let (robot, assumed) = (ur5e_model(), test_assumed());
        for (filter, offset_s) in [(false, 0.05), (false, 0.08), (true, 0.05), (true, 0.08)] {
            let mut ctrl = follower(filter, false);
            for i in 0..=80_u32 {
                // The reset comes when the lead of the waiting frame has shrunk.
                if i == 64 {
                    ctrl.reset_safety();
                }
                let frame = f64::from(i / 5);
                let env = edge_envelope(u64::from(i / 5), frame * 0.05 + offset_s);
                let t = f64::from(i) * 0.01;
                let cmd = ctrl.step(t, &robot, &Q, &assumed, Some(&env)).unwrap();
                assert!(
                    cmd.joint_vel_rad_s.iter().all(|v| *v == 0.0),
                    "filter {filter}, offset {offset_s}, step {i}: {:?}",
                    cmd.status
                );
            }
            // Frames that are lost now must not wake a refused one up.
            let cmd = ctrl.step(0.81, &robot, &Q, &assumed, Some(&lost_envelope(17, 0.81)));
            assert_eq!(cmd.unwrap().status, ControllerStatus::Hold);
        }
    }

    #[test]
    fn a_reset_forgets_the_edge_seen_before_a_clock_jump() {
        let (robot, assumed) = (ur5e_model(), test_assumed());
        for reset_s in [9.6, 9.97, 10.05, 10.15] {
            let mut ctrl = follower(true, false);
            let seen = edge_envelope(1, 9.99);
            ctrl.step(10.0, &robot, &Q, &assumed, Some(&seen)).unwrap();
            for t in [9.0, 9.3, reset_s - 0.01] {
                let lost = lost_envelope(2, t);
                ctrl.step(t, &robot, &Q, &assumed, Some(&lost)).unwrap();
            }
            ctrl.reset_safety();
            for i in 0..60_u32 {
                let t = reset_s + 0.01 * f64::from(i);
                let lost = lost_envelope(2, t);
                let cmd = ctrl.step(t, &robot, &Q, &assumed, Some(&lost)).unwrap();
                assert!(!cmd.status.is_following(), "reset {reset_s} s, step {i}");
            }
        }
    }

    #[test]
    fn a_control_time_that_is_not_a_number_stops_the_follower() {
        let (robot, assumed) = (ur5e_model(), test_assumed());
        for (filter, bound_mpc) in [(false, false), (true, false), (false, true), (true, true)] {
            let mut ctrl = follower(filter, bound_mpc);
            let mut statuses = Vec::new();
            for i in 0..300_u32 {
                let t = f64::from(i) * 0.01;
                let env = edge_envelope(u64::from(i / 5), f64::from(i / 5) * 0.05);
                if i == 200 {
                    ctrl.reset_safety();
                }
                let t = if i == 52 { f64::NAN } else { t };
                let cmd = ctrl.step(t, &robot, &Q, &assumed, Some(&env)).unwrap();
                assert!(
                    cmd.joint_vel_rad_s.iter().all(|v| v.is_finite()),
                    "step {i}"
                );
                statuses.push(cmd.status);
            }
            let case = format!("filter {filter}, governor {bound_mpc}");
            assert!(statuses[51].is_following(), "{case}");
            assert_eq!(statuses[52], ControllerStatus::Hold, "{case}");
            assert_eq!(statuses[99], ControllerStatus::Hold, "{case}");
            assert_eq!(statuses[102], ControllerStatus::Stopped, "{case}");
            assert!(statuses[200].is_following(), "{case}: {:?}", statuses[200]);
        }
    }

    #[test]
    fn a_missing_control_time_does_not_hide_a_jump_or_a_loss() {
        let (robot, assumed) = (ur5e_model(), test_assumed());
        // The clock before the bad time stamp and after it.
        for (filter, before_s, after_s) in [
            (false, 10.0, 5.0),
            (true, 10.0, 5.0),
            (false, 1.0, 1.02),
            (true, 1.0, 1.02),
        ] {
            let mut ctrl = follower(filter, false);
            let seen = edge_envelope(1, before_s - 0.01);
            for t in [before_s, f64::NAN] {
                ctrl.step(t, &robot, &Q, &assumed, Some(&seen)).unwrap();
            }
            let mut last = ControllerStatus::Hold;
            for i in 0..60_u32 {
                let t = after_s + 0.01 * f64::from(i);
                let lost = lost_envelope(2, t);
                last = ctrl
                    .step(t, &robot, &Q, &assumed, Some(&lost))
                    .unwrap()
                    .status;
                assert!(
                    !last.is_following(),
                    "filter {filter}, after {after_s} s, step {i}"
                );
            }
            assert_eq!(
                last,
                ControllerStatus::Stopped,
                "filter {filter}, after {after_s} s"
            );
        }
    }

    /// A new, valid frame arrives every 10 ms, but its edge point is not a number, so the follower
    /// has no command to give. It holds, and stops after 0.5 s.
    #[test]
    fn a_hold_without_a_finite_command_ends_in_a_stop() {
        let (robot, assumed) = (ur5e_model(), test_assumed());
        for filter in [false, true] {
            let mut ctrl = follower(filter, false);
            for i in 0..=50_u32 {
                let t = f64::from(i) * 0.01;
                let mut env = edge_envelope(u64::from(i), t);
                env.payload.as_mut().unwrap().edge_point_world_m[1] = f64::NAN;
                let cmd = ctrl.step(t, &robot, &Q, &assumed, Some(&env)).unwrap();
                let what = format!("filter {filter}, t = {t} s: {:?}", cmd.reason);
                let stopped = cmd.status == ControllerStatus::Stopped;
                assert!(stopped || cmd.status == ControllerStatus::Hold, "{what}");
                assert_eq!(stopped, i == 50, "{what}");
                if stopped {
                    assert_eq!(cmd.stop_cause, Some(StopCause::ObservationLost), "{what}");
                    // The filter takes no such frame, so it gives up before the controller does.
                    let named = if filter { "no estimate" } else { "non-finite" };
                    assert!(cmd.reason.as_ref().unwrap().contains(named), "{what}");
                }
            }
        }
    }

    /// Every 0.5 s good frames for 0.05 s, or a single one of 0.01 s, and otherwise frames without
    /// the edge. Without the filter 0.40 s of the first gap are left when the second begins at
    /// 0.55 s. The filter bridges 0.25 s of each gap. That motion neither adds nor takes away, so
    /// 0.20 s on hold and 0.05 s of good frames follow each other, or 0.24 s and 0.01 s.
    #[test]
    fn an_intermittent_view_ends_in_a_stop() {
        let (robot, assumed) = (ur5e_model(), test_assumed());
        for (filter, good, stop) in [(false, 5, 65), (true, 5, 185), (true, 1, 130)] {
            let mut ctrl = follower(filter, false);
            let stopped = (0..1000_u32).find(|&i| {
                let t = f64::from(i) * 0.01;
                let env = if i % 50 < good {
                    edge_envelope(u64::from(i), t)
                } else {
                    lost_envelope(u64::from(i), t)
                };
                let cmd = ctrl.step(t, &robot, &Q, &assumed, Some(&env)).unwrap();
                cmd.status == ControllerStatus::Stopped
            });
            assert_eq!(stopped, Some(stop), "filter {filter}, {good} good frames");
        }
    }

    /// The filter may predict for 1 s, the age limit is 0.25 s, and the last good frame is from
    /// 0 s. Lost frames that come before the robot holds are bridged. Once it holds because the good
    /// frame is too old, a lost frame does not wake it up, and the next good one does.
    #[test]
    fn only_a_frame_with_the_edge_ends_a_hold() {
        let (robot, assumed) = (ur5e_model(), test_assumed());
        // First lost frame, first step on hold and first step of the next good frame.
        for (lost, hold, seen) in [(30, 26, Some(40)), (30, 26, None), (10, 101, None)] {
            let mut ctrl = camera_follower(ContourControlConfig {
                use_delay_filter: true,
                delay_filter: EdgeFilterConfig {
                    max_predict_s: 1.0,
                    ..EdgeFilterConfig::default()
                },
                ..ContourControlConfig::default()
            });
            for i in 0..200_u32 {
                let t = f64::from(i) * 0.01;
                let env = match seen {
                    Some(seen) if i >= seen => edge_envelope(3, f64::from(seen) * 0.01),
                    _ if i >= lost => lost_envelope(2, f64::from(lost) * 0.01),
                    _ => edge_envelope(1, 0.0),
                };
                let cmd = ctrl.step(t, &robot, &Q, &assumed, Some(&env)).unwrap();
                let moves = i < hold || seen.is_some_and(|seen| i >= seen && i <= seen + 25);
                let what = format!("lost {lost}, step {i}: {:?}", cmd.reason);
                assert_eq!(cmd.status.is_following(), moves, "{what}");
                let stopped = cmd.status == ControllerStatus::Stopped;
                if seen.is_none() {
                    assert_eq!(stopped, i >= hold + 50, "{what}");
                }
            }
        }
    }

    /// The filter may predict for 1 s and has a frame from 0.08 s. A valid frame shows the edge
    /// 0.2 m away, which the filter rejects as a jump. A robot in motion goes on along the
    /// prediction and says so. One that holds since 0.34 s, for the age of the first frame, stays on
    /// hold until a frame agrees with the filter.
    #[test]
    fn a_rejected_frame_does_not_end_a_hold() {
        let (robot, assumed) = (ur5e_model(), test_assumed());
        for (jump, holds) in [(45, true), (20, false)] {
            let mut ctrl = camera_follower(ContourControlConfig {
                use_delay_filter: true,
                delay_filter: EdgeFilterConfig {
                    max_predict_s: 1.0,
                    ..EdgeFilterConfig::default()
                },
                ..ContourControlConfig::default()
            });
            for i in 8..60_u32 {
                let t = f64::from(i) * 0.01;
                let env = if i >= 50 {
                    edge_envelope(3, 0.5)
                } else if i >= jump {
                    let mut env = edge_envelope(2, f64::from(jump) * 0.01);
                    let edge = env.payload.as_mut().unwrap();
                    let n = edge.normal_world;
                    edge.edge_point_world_m[0] += 0.2 * n[0];
                    edge.edge_point_world_m[1] += 0.2 * n[1];
                    env
                } else {
                    edge_envelope(1, 0.08)
                };
                let cmd = ctrl.step(t, &robot, &Q, &assumed, Some(&env)).unwrap();
                let what = format!("jump at {jump}, step {i}: {:?}", cmd.reason);
                let on_hold = holds && (34..50).contains(&i);
                // The rejected frame of the robot in motion is too old from step 46 on.
                let on_hold = on_hold || (!holds && (46..50).contains(&i));
                assert_eq!(cmd.status == ControllerStatus::Hold, on_hold, "{what}");
                let predicted = !on_hold && (jump..50).contains(&i);
                assert_eq!(ctrl.last_step_was_predicted(), predicted, "{what}");
            }
        }
    }

    /// The part speeds up to 0.12 m/s across its edge, or to 1.5 rad/s, in 0.8 s. The delay filter
    /// believes at most 0.08 m/s and 0.35 rad/s, so the arm falls behind, and the command says why.
    /// Below these speeds there is nothing to say.
    #[test]
    fn a_limited_part_speed_is_named_in_the_command() {
        let (robot, assumed) = (ur5e_model(), test_assumed());
        for (v_m_s, turn_rad_s, limited) in [
            (0.12, 0.0, true),
            (-0.12, 0.0, true),
            (0.0, 1.5, true),
            (0.06, 0.0, false),
            (0.0, 0.3, false),
        ] {
            let mut ctrl = follower(true, false);
            let mut named = Vec::new();
            for i in 0..80_u32 {
                let t = f64::from(i) * 0.01;
                let frame = i / 2;
                let seen_s = f64::from(frame) * 0.02;
                // Constant acceleration up to the speed at 0.8 s.
                let path = 0.5 * seen_s * seen_s / 0.8;
                let mut env = edge_envelope(u64::from(frame), seen_s);
                let obs = env.payload.as_mut().unwrap();
                obs.edge_point_world_m[1] = v_m_s * path;
                let (sin, cos) = (turn_rad_s * path).sin_cos();
                (obs.tangent_world, obs.normal_world) = ([cos, sin], [-sin, cos]);
                let cmd = ctrl.step(t, &robot, &Q, &assumed, Some(&env)).unwrap();
                named.push(
                    cmd.reason
                        .is_some_and(|why| why.contains("speed of the part")),
                );
            }
            let what = format!("{v_m_s} m/s, {turn_rad_s} rad/s");
            assert!(!named[10], "{what}: still slow");
            assert_eq!(named[79], limited, "{what}: {named:?}");
        }
    }

    /// The filter bridges a lost frame, and then the joint angles of a step do not fit the robot. That
    /// step moved on nothing, so it did not move on a prediction either.
    #[test]
    fn a_step_that_failed_was_not_predicted() {
        let (robot, assumed) = (ur5e_model(), test_assumed());
        let mut ctrl = follower(true, false);
        let seen = edge_envelope(1, 0.0);
        ctrl.step(0.0, &robot, &Q, &assumed, Some(&seen)).unwrap();
        let lost = lost_envelope(2, 0.01);
        ctrl.step(0.01, &robot, &Q, &assumed, Some(&lost)).unwrap();
        assert!(ctrl.last_step_was_predicted());
        let result = ctrl.step(0.02, &robot, &Q[..5], &assumed, Some(&lost));
        assert!(result.is_err());
        assert!(!ctrl.last_step_was_predicted());
    }
}
