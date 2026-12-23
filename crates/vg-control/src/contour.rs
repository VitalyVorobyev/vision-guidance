//! Planar contour-following feedback controller and open-loop baseline.

use etendue_kinematics::RobotModel;
use nalgebra::{Matrix3, Rotation3, UnitQuaternion, Vector3};
use serde::{Deserialize, Serialize};
use vg_core::frames::mm_to_m;
use vg_core::{
    AssumedCalibration, ControllerStatus, LocalEdgeObservation, ObservationEnvelope, RobotCommand,
};

use crate::error::Result;
use crate::estimator::{EdgeFilterConfig, EdgeStateEstimator};
use crate::governor::{BoundMpcConfig, BoundMpcGovernor};
use crate::jacobian::{DlsConfig, DlsVelocityResolver, camera_twist_to_tcp_base_twist};
use crate::safety::{SafetyConfig, SafetyMonitor};

/// Stand-off of the camera in a run that states none (m).
pub(crate) const DEFAULT_STANDOFF_M: f64 = 0.35;

/// Tuning parameters for [`ContourFollowerController`].
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct ContourControlConfig {
    /// Nominal tangential inspection speed along the edge (m/s).
    pub nominal_speed_m_s: f64,
    /// Desired lateral offset on the `+normal` side of the observed contour (mm).
    pub desired_lateral_offset_mm: f64,
    /// Desired height of the camera above the assumed worktable (m). Absent: see
    /// [`Self::camera_standoff_m`].
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub desired_standoff_m: Option<f64>,
    /// Lateral cross-track proportional gain (1/s).
    pub gain_lateral: f64,
    /// Vertical stand-off proportional gain (1/s).
    pub gain_standoff: f64,
    /// Orientation alignment gain (1/s).
    pub gain_yaw: f64,
    /// Curvature-based tangential speed reduction factor (mm).
    pub curvature_slowdown_mm: f64,
    /// Enable timestamp-aware linear edge Kalman filter delay compensation and velocity feedforward.
    #[serde(default, alias = "use_ekf_delay_comp")]
    pub use_delay_filter: bool,
    /// Timestamp-aware linear edge filter parameters (used when `use_delay_filter` is `true`).
    #[serde(default, alias = "ekf")]
    pub delay_filter: EdgeFilterConfig,
    /// Corridor-bounded predictive tangential speed & anti-windup integral governor (`LIT-009`, `F7`).
    #[serde(default)]
    pub bound_mpc: BoundMpcConfig,
    /// Safety hold/stop thresholds.
    pub safety: SafetyConfig,
    /// DLS velocity resolution config.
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

impl ContourControlConfig {
    /// The stand-off that is used for the camera, 0.35 m if none is stated (m).
    #[must_use]
    pub fn camera_standoff_m(&self) -> f64 {
        self.desired_standoff_m.unwrap_or(DEFAULT_STANDOFF_M)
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
    resolver: DlsVelocityResolver,
    safety: SafetyMonitor,
    filter: EdgeStateEstimator,
    bound_mpc: BoundMpcGovernor,
    last_t_sim: Option<f64>,
    last_is_predicted: bool,
}

impl ContourFollowerController {
    /// Create a new closed-loop contour follower.
    #[must_use]
    pub fn new(cfg: ContourControlConfig) -> Self {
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
        }
    }

    /// Whether the most recent control step used filter forward prediction without a fresh frame.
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
    pub fn latch_stop(&mut self, reason: String) {
        self.safety.latch_stop(reason);
    }

    /// See [`SafetyMonitor::explain_ambiguity`].
    pub fn explain_ambiguity(&mut self, why: &str) {
        self.safety.explain_ambiguity(why);
    }

    /// Reset estimator state after an externally verified Tier-3 global recovery.
    pub fn reset_after_recovery(&mut self) {
        self.filter.reinitialize();
        self.bound_mpc.reset();
    }

    /// Compute joint velocity command from the latest [`LocalEdgeObservation`].
    pub fn step(
        &mut self,
        t_sim: f64,
        model: &RobotModel,
        q: &[f64],
        assumed: &AssumedCalibration,
        latest_obs: Option<&ObservationEnvelope<LocalEdgeObservation>>,
    ) -> Result<RobotCommand> {
        let dof = model.dof();
        let base_se3_tool0 = model.tcp_pose(q);
        let assumed_tool0_se3_cam = assumed.inner().eye_in_hand.parent_se3_camera;
        let assumed_world_se3_cam_now = base_se3_tool0 * assumed_tool0_se3_cam;
        self.last_is_predicted = false;

        // A latched stop and a clock fault outrank everything, including the delay filter's
        // coasting, which skips `SafetyMonitor::check` while frames are lost.
        if let Err((status, reason)) = self.safety.check_clock(t_sim, latest_obs) {
            return Ok(DlsVelocityResolver::zero_command(dof, status, reason));
        }
        let dt_s = self
            .last_t_sim
            .map_or(0.01, |prev| (t_sim - prev).clamp(1e-4, 0.2));
        self.last_t_sim = Some(t_sim);

        let mut obj_ff_vel_world = Vector3::zeros();
        let mut obj_omega_z = 0.0_f64;

        let active_obs: LocalEdgeObservation = if self.cfg.use_delay_filter {
            // The filter does not see the frames of a stop, so the monitor tells it which to skip.
            let accepted = latest_obs.filter(|env| !self.safety.has_refused(t_sim, env));
            let est = self
                .filter
                .step(t_sim, accepted, &assumed_world_se3_cam_now);
            // Without an estimate there is nothing to follow: a frame that the filter did not
            // take is not used in its place.
            let unfiltered = est.is_none();
            let usable = latest_obs.is_some_and(|e| e.status.is_usable() && e.payload.is_some());
            if (usable || unfiltered)
                && let Err((status, reason)) = self.safety.check_with(t_sim, latest_obs, |_| {
                    unfiltered.then(|| "delay filter has no estimate".to_owned())
                })
            {
                return Ok(DlsVelocityResolver::zero_command(dof, status, reason));
            }
            let est = est.expect("the check refuses a step without an estimate");
            self.last_is_predicted = !usable && est.is_predicted;
            obj_ff_vel_world = Vector3::new(
                est.object_normal_vel_world_m_s[0],
                est.object_normal_vel_world_m_s[1],
                0.0,
            );
            obj_omega_z = est.object_omega_rad_s;
            est.observation
        } else {
            if let Err((status, reason)) = self.safety.check(t_sim, latest_obs) {
                return Ok(DlsVelocityResolver::zero_command(dof, status, reason));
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

        let cam_pos_w = assumed_world_se3_cam_now.translation.vector;
        let desired_lat_m = mm_to_m(self.cfg.desired_lateral_offset_mm);
        let surface_z_m = edge_w.z;

        let r_desired = desired_downward_camera_rotation(obs.tangent_world);
        let r_err = assumed_world_se3_cam_now.rotation.inverse() * r_desired;
        let raw_lat_err_m = (cam_pos_w - edge_w).dot(&n_w) - desired_lat_m;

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
        let w_cam = r_err.scaled_axis() * self.cfg.gain_yaw
            + assumed_world_se3_cam_now.rotation.inverse() * omega_ff_world;

        let standoff_err_m = (cam_pos_w.z - surface_z_m) - self.cfg.camera_standoff_m();
        let v_world = t_w * v_tangent + obj_ff_vel_world
            - n_w * (self.cfg.gain_lateral * lat_err_m)
            - Vector3::z() * (self.cfg.gain_standoff * standoff_err_m);
        let v_cam = assumed_world_se3_cam_now.rotation.inverse() * v_world;

        let twist_cam = [v_cam.x, v_cam.y, v_cam.z, w_cam.x, w_cam.y, w_cam.z];
        let tcp_twist =
            camera_twist_to_tcp_base_twist(&base_se3_tool0, &assumed_tool0_se3_cam, &twist_cam);

        Ok(self
            .resolver
            .resolve(model, q, tcp_twist, ControllerStatus::Tracking, None))
    }
}

/// Open-loop path-tracking baseline moving along an initial planned nominal path
/// without live eye-in-hand feedback.
#[derive(Clone, Debug)]
pub struct OpenLoopPathController {
    cfg: ContourControlConfig,
    waypoints_world_m: Vec<[f64; 3]>,
    tangents_world: Vec<[f64; 2]>,
    idx: usize,
    resolver: DlsVelocityResolver,
}

impl OpenLoopPathController {
    /// Construct an open-loop controller over an ordered metric waypoint path in world metres.
    #[must_use]
    pub fn new(
        cfg: ContourControlConfig,
        waypoints_world_m: Vec<[f64; 3]>,
        tangents_world: Vec<[f64; 2]>,
    ) -> Self {
        Self {
            resolver: DlsVelocityResolver::new(cfg.dls),
            cfg,
            waypoints_world_m,
            tangents_world,
            idx: 0,
        }
    }

    /// Advance open-loop path tracking without consuming live visual observations.
    pub fn step(
        &mut self,
        model: &RobotModel,
        q: &[f64],
        assumed: &AssumedCalibration,
    ) -> RobotCommand {
        if self.waypoints_world_m.is_empty() {
            return DlsVelocityResolver::zero_command(
                model.dof(),
                ControllerStatus::Stopped,
                "open-loop path is empty",
            );
        }

        let base_se3_tool0 = model.tcp_pose(q);
        let assumed_tool0_se3_cam = assumed.inner().eye_in_hand.parent_se3_camera;
        let assumed_world_se3_cam_now = base_se3_tool0 * assumed_tool0_se3_cam;
        let cam_pos = assumed_world_se3_cam_now.translation.vector;

        // Advance waypoint index when within 4 mm in XY.
        while self.idx + 1 < self.waypoints_world_m.len() {
            let wp = self.waypoints_world_m[self.idx];
            let d = (cam_pos.x - wp[0]).hypot(cam_pos.y - wp[1]);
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
        let lat_err_m = (cam_pos - wp_vec).dot(&n_w);
        let table_z_m = assumed.inner().world_se3_table.translation.vector.z;
        let standoff_err_m = (cam_pos.z - table_z_m) - self.cfg.camera_standoff_m();

        let is_end = self.idx + 1 == self.waypoints_world_m.len()
            && (cam_pos.x - wp[0]).hypot(cam_pos.y - wp[1]) < 0.002;
        if is_end {
            return DlsVelocityResolver::zero_command(
                model.dof(),
                ControllerStatus::Converged,
                "open-loop path completed",
            );
        }

        let v_world = t_w * self.cfg.nominal_speed_m_s
            - n_w * (self.cfg.gain_lateral * lat_err_m)
            - Vector3::z() * (self.cfg.gain_standoff * standoff_err_m);
        let r_desired = desired_downward_camera_rotation(tan);
        let r_err = assumed_world_se3_cam_now.rotation.inverse() * r_desired;
        let w_cam = r_err.scaled_axis() * self.cfg.gain_yaw;
        let v_cam = assumed_world_se3_cam_now.rotation.inverse() * v_world;

        let twist_cam = [v_cam.x, v_cam.y, v_cam.z, w_cam.x, w_cam.y, w_cam.z];
        let tcp_twist =
            camera_twist_to_tcp_base_twist(&base_se3_tool0, &assumed_tool0_se3_cam, &twist_cam);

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
        AssumedCalibration::new(CalibrationSet {
            eye_in_hand: cam_cal.clone(),
            external: cam_cal,
            stereo_eih: None,
            stereo_ext: None,
            world_se3_table: Isometry3::identity(),
            uncertainty: CalibrationUncertainty::default(),
            calibration_covariance: None,
            robot_uncertainty: None,
            laser_plane: None,
            version: "test".to_owned(),
        })
    }

    #[test]
    fn delay_filter_prediction_horizon_covers_max_stale_s() {
        let mut ctrl = ContourFollowerController::new(ContourControlConfig {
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

    #[test]
    fn latched_stop_is_honoured_while_the_delay_filter_coasts() {
        let mut ctrl = ContourFollowerController::new(ContourControlConfig {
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
        ctrl.latch_stop("pitch fault".to_owned());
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
            let mut ctrl = ContourFollowerController::new(ContourControlConfig {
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
        let mut ctrl = ContourFollowerController::new(ContourControlConfig {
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
            let mut ctrl = ContourFollowerController::new(ContourControlConfig {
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
        let mut ctrl = ContourFollowerController::new(ContourControlConfig {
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
        ContourFollowerController::new(cfg)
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
}
