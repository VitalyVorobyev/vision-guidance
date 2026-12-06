//! Planar contour-following feedback controller and open-loop baseline.

use etendue_kinematics::RobotModel;
use nalgebra::{Matrix3, Rotation3, UnitQuaternion, Vector3};
use serde::{Deserialize, Serialize};
use vg_core::frames::mm_to_m;
use vg_core::{
    AssumedCalibration, ControllerStatus, LocalEdgeObservation, ObservationEnvelope, RobotCommand,
};

use crate::active_view::{ActiveViewpointConfig, ActiveViewpointOptimizer};
use crate::error::Result;
use crate::estimator::{EdgeStateEstimator, EkfConfig};
use crate::jacobian::{DlsConfig, DlsVelocityResolver, camera_twist_to_tcp_base_twist};
use crate::safety::{SafetyConfig, SafetyMonitor};
use crate::uncertainty::{InnovationGate, UncertaintyDecision, UncertaintyPolicy};

fn default_uncertainty_slowdown() -> f64 {
    1.2
}

fn default_max_sigma_lat() -> f64 {
    3.5
}

fn default_mahalanobis_gate_sq() -> f64 {
    11.34
}

fn default_prior_sigma_lat() -> f64 {
    1.5
}

/// Tuning parameters for [`ContourFollowerController`].
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct ContourControlConfig {
    /// Nominal tangential inspection speed along the edge (m/s).
    pub nominal_speed_m_s: f64,
    /// Desired lateral offset on the `+normal` side of the observed contour (mm).
    pub desired_lateral_offset_mm: f64,
    /// Desired stand-off height above the assumed worktable (m).
    pub desired_standoff_m: f64,
    /// Lateral cross-track proportional gain (1/s).
    pub gain_lateral: f64,
    /// Vertical stand-off proportional gain (1/s).
    pub gain_standoff: f64,
    /// Orientation alignment gain (1/s).
    pub gain_yaw: f64,
    /// Curvature-based tangential speed reduction factor (mm).
    pub curvature_slowdown_mm: f64,
    /// How propagated observation covariance modulates speed, gain, and gating.
    #[serde(default)]
    pub uncertainty_policy: UncertaintyPolicy,
    /// Tangential speed slowdown factor per mm of measurement 1-sigma uncertainty.
    #[serde(default = "default_uncertainty_slowdown")]
    pub uncertainty_slowdown_per_mm: f64,
    /// Maximum allowable total 1-sigma lateral uncertainty before holding (mm).
    #[serde(default = "default_max_sigma_lat")]
    pub max_sigma_lat_mm: f64,
    /// Squared Mahalanobis gate threshold on the frame-to-frame measurement change.
    /// The default 11.34 is the 99 % point of chi-square with 3 degrees of freedom
    /// (the 2-DOF value would be 9.21). See backlog item H11.
    #[serde(default = "default_mahalanobis_gate_sq")]
    pub mahalanobis_gate_sq: f64,
    /// Prior expected lateral disturbance 1-sigma for Kalman gain scaling (mm).
    #[serde(default = "default_prior_sigma_lat")]
    pub prior_sigma_lat_mm: f64,
    /// Enable timestamp-aware Darboux EKF delay compensation and velocity feedforward.
    #[serde(default)]
    pub use_ekf_delay_comp: bool,
    /// Timestamp-aware EKF parameters (used when `use_ekf_delay_comp` is `true`).
    #[serde(default)]
    pub ekf: EkfConfig,
    /// Redundant 2-DOF active optical viewpoint configuration (specular glare avoidance).
    #[serde(default)]
    pub active_view: ActiveViewpointConfig,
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
            desired_standoff_m: 0.35,
            gain_lateral: 4.0,
            gain_standoff: 3.0,
            gain_yaw: 3.5,
            curvature_slowdown_mm: 20.0,
            uncertainty_policy: UncertaintyPolicy::Nominal,
            uncertainty_slowdown_per_mm: default_uncertainty_slowdown(),
            max_sigma_lat_mm: default_max_sigma_lat(),
            mahalanobis_gate_sq: default_mahalanobis_gate_sq(),
            prior_sigma_lat_mm: default_prior_sigma_lat(),
            use_ekf_delay_comp: false,
            ekf: EkfConfig::default(),
            active_view: ActiveViewpointConfig::default(),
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
    resolver: DlsVelocityResolver,
    safety: SafetyMonitor,
    gate: InnovationGate,
    ekf: EdgeStateEstimator,
    active_view: ActiveViewpointOptimizer,
    last_t_sim: Option<f64>,
    last_is_predicted: bool,
}

impl ContourFollowerController {
    /// Create a new closed-loop contour follower.
    #[must_use]
    pub fn new(cfg: ContourControlConfig) -> Self {
        Self {
            resolver: DlsVelocityResolver::new(cfg.dls),
            safety: SafetyMonitor::new(cfg.safety),
            gate: InnovationGate::new(),
            ekf: EdgeStateEstimator::new(cfg.ekf),
            active_view: ActiveViewpointOptimizer::new(cfg.active_view),
            last_t_sim: None,
            last_is_predicted: false,
            cfg,
        }
    }

    /// Whether the most recent control step used EKF forward prediction without a fresh frame.
    #[must_use]
    pub const fn last_step_was_predicted(&self) -> bool {
        self.last_is_predicted
    }

    /// Reset estimator/safety loss state after an externally verified Tier-3 global recovery.
    pub fn reset_after_recovery(&mut self) {
        self.ekf.reinitialize();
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
        let dt_s = self
            .last_t_sim
            .map_or(0.01, |prev| (t_sim - prev).clamp(1e-4, 0.2));
        self.last_t_sim = Some(t_sim);
        let base_se3_tool0 = model.tcp_pose(q);
        let assumed_tool0_se3_cam = assumed.inner().eye_in_hand.parent_se3_camera;
        let assumed_world_se3_cam_now = base_se3_tool0 * assumed_tool0_se3_cam;
        self.ekf
            .record_camera_pose(t_sim, assumed_world_se3_cam_now);
        self.last_is_predicted = false;

        let mut obj_ff_vel_world = Vector3::zeros();
        let mut obj_omega_z = 0.0_f64;
        let obs_seq: u64;

        let active_obs: LocalEdgeObservation = if self.cfg.use_ekf_delay_comp {
            if let Some(est) = self.ekf.step(t_sim, latest_obs, &assumed_world_se3_cam_now) {
                // Keep SafetyMonitor synchronized when observation is healthy or short-predicted.
                if latest_obs.is_some_and(|e| e.status.is_usable() && e.payload.is_some()) {
                    if let Err((status, reason)) = self.safety.check(t_sim, latest_obs) {
                        return Ok(DlsVelocityResolver::zero_command(dof, status, reason));
                    }
                } else {
                    self.last_is_predicted = est.is_predicted;
                }
                obj_ff_vel_world = Vector3::new(
                    est.object_normal_vel_world_m_s[0],
                    est.object_normal_vel_world_m_s[1],
                    0.0,
                );
                obj_omega_z = est.object_omega_rad_s;
                obs_seq = latest_obs.map_or(0, |e| e.seq);
                est.observation
            } else {
                if let Err((status, reason)) = self.safety.check(t_sim, latest_obs) {
                    return Ok(DlsVelocityResolver::zero_command(dof, status, reason));
                }
                let env = latest_obs.expect("safety verified payload exists");
                obs_seq = env.seq;
                env.payload
                    .as_ref()
                    .expect("safety verified payload")
                    .clone()
            }
        } else {
            if let Err((status, reason)) = self.safety.check(t_sim, latest_obs) {
                return Ok(DlsVelocityResolver::zero_command(dof, status, reason));
            }
            let env = latest_obs.expect("safety verified payload exists");
            obs_seq = env.seq;
            env.payload
                .as_ref()
                .expect("safety verified payload")
                .clone()
        };
        let obs = &active_obs;

        let (curvature_inv_mm, speed_uncertainty_term, gain_scale) = match self.gate.evaluate(
            t_sim,
            obs_seq,
            obs,
            self.cfg.uncertainty_policy,
            self.cfg.uncertainty_slowdown_per_mm,
            self.cfg.max_sigma_lat_mm,
            self.cfg.mahalanobis_gate_sq,
            self.cfg.prior_sigma_lat_mm,
        ) {
            UncertaintyDecision::Accept {
                curvature_inv_mm,
                speed_uncertainty_term,
                gain_scale,
            } => (curvature_inv_mm, speed_uncertainty_term, gain_scale),
            UncertaintyDecision::Hold { status, reason } => {
                return Ok(DlsVelocityResolver::zero_command(dof, status, reason));
            }
        };

        let t_w = Vector3::new(obs.tangent_world[0], obs.tangent_world[1], 0.0);
        let n_w = Vector3::new(obs.normal_world[0], obs.normal_world[1], 0.0);
        let edge_w = Vector3::new(
            obs.edge_point_world_m[0],
            obs.edge_point_world_m[1],
            obs.edge_point_world_m[2],
        );

        let cam_pos_w = assumed_world_se3_cam_now.translation.vector;
        let desired_lat_m = mm_to_m(self.cfg.desired_lateral_offset_mm);
        let table_z_m = assumed.inner().world_se3_table.translation.vector.z;

        // Smoothly modulate tangential speed around high-curvature corners and uncertain segments.
        let speed_scale = 1.0
            / (1.0
                + self.cfg.curvature_slowdown_mm * curvature_inv_mm.abs()
                + speed_uncertainty_term);
        let v_tangent = self.cfg.nominal_speed_m_s * speed_scale;

        let [tilt_roll, tilt_pitch] = if self.cfg.active_view.enabled {
            self.active_view.update(dt_s, obs)
        } else {
            [0.0, 0.0]
        };
        let r_nom = desired_downward_camera_rotation(obs.tangent_world);
        let r_desired = if tilt_roll != 0.0 || tilt_pitch != 0.0 {
            r_nom * UnitQuaternion::from_euler_angles(tilt_roll, tilt_pitch, 0.0)
        } else {
            r_nom
        };

        let r_err = assumed_world_se3_cam_now.rotation.inverse() * r_desired;
        let omega_ff_world = Vector3::new(
            0.0,
            0.0,
            v_tangent * curvature_inv_mm * 1000.0 + obj_omega_z,
        );
        let w_cam = r_err.scaled_axis() * self.cfg.gain_yaw
            + assumed_world_se3_cam_now.rotation.inverse() * omega_ff_world;

        let v_world = if self.cfg.active_view.enabled {
            let lever_world = assumed_world_se3_cam_now.rotation
                * Vector3::new(0.0, 0.0, self.cfg.desired_standoff_m);
            let focus_now = cam_pos_w + lever_world;
            let lat_err_m = (focus_now - edge_w).dot(&n_w) - desired_lat_m;
            let z_err_m = focus_now.z - table_z_m;
            let v_focus = t_w * v_tangent + obj_ff_vel_world
                - n_w * (self.cfg.gain_lateral * gain_scale * lat_err_m)
                - Vector3::z() * (self.cfg.gain_standoff * z_err_m);
            let w_world = assumed_world_se3_cam_now.rotation * w_cam;
            v_focus - w_world.cross(&lever_world)
        } else {
            let signed_lat_m = (cam_pos_w - edge_w).dot(&n_w);
            let lat_err_m = signed_lat_m - desired_lat_m;
            let standoff_err_m = (cam_pos_w.z - table_z_m) - self.cfg.desired_standoff_m;
            t_w * v_tangent + obj_ff_vel_world
                - n_w * (self.cfg.gain_lateral * gain_scale * lat_err_m)
                - Vector3::z() * (self.cfg.gain_standoff * standoff_err_m)
        };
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
        let standoff_err_m = (cam_pos.z - table_z_m) - self.cfg.desired_standoff_m;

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
