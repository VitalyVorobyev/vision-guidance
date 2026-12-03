//! Planar contour-following feedback controller and open-loop baseline.

use etendue_kinematics::RobotModel;
use nalgebra::{Matrix3, Rotation3, UnitQuaternion, Vector3};
use serde::{Deserialize, Serialize};
use vg_core::frames::mm_to_m;
use vg_core::{
    AssumedCalibration, ControllerStatus, LocalEdgeObservation, ObservationEnvelope, RobotCommand,
};

use crate::error::Result;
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
    /// Squared Mahalanobis innovation gate threshold (chi-square, 2 DOF).
    #[serde(default = "default_mahalanobis_gate_sq")]
    pub mahalanobis_gate_sq: f64,
    /// Prior expected lateral disturbance 1-sigma for Kalman gain scaling (mm).
    #[serde(default = "default_prior_sigma_lat")]
    pub prior_sigma_lat_mm: f64,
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
}

impl ContourFollowerController {
    /// Create a new closed-loop contour follower.
    #[must_use]
    pub const fn new(cfg: ContourControlConfig) -> Self {
        Self {
            resolver: DlsVelocityResolver::new(cfg.dls),
            safety: SafetyMonitor::new(cfg.safety),
            gate: InnovationGate::new(),
            cfg,
        }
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
        if let Err((status, reason)) = self.safety.check(t_sim, latest_obs) {
            return Ok(DlsVelocityResolver::zero_command(dof, status, reason));
        }
        let env = latest_obs.expect("safety verified payload exists");
        let obs = env.payload.as_ref().expect("safety verified payload");

        let (curvature_inv_mm, speed_uncertainty_term, gain_scale) = match self.gate.evaluate(
            t_sim,
            env.seq,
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

        let base_se3_tool0 = model.tcp_pose(q);
        let assumed_tool0_se3_cam = assumed.inner().eye_in_hand.parent_se3_camera;
        let assumed_world_se3_cam_now = base_se3_tool0 * assumed_tool0_se3_cam;

        let t_w = Vector3::new(obs.tangent_world[0], obs.tangent_world[1], 0.0);
        let n_w = Vector3::new(obs.normal_world[0], obs.normal_world[1], 0.0);
        let edge_w = Vector3::new(
            obs.edge_point_world_m[0],
            obs.edge_point_world_m[1],
            obs.edge_point_world_m[2],
        );

        let cam_pos_w = assumed_world_se3_cam_now.translation.vector;
        let signed_lat_m = (cam_pos_w - edge_w).dot(&n_w);
        let desired_lat_m = mm_to_m(self.cfg.desired_lateral_offset_mm);
        let lat_err_m = signed_lat_m - desired_lat_m;

        let table_z_m = assumed.inner().world_se3_table.translation.vector.z;
        let standoff_err_m = (cam_pos_w.z - table_z_m) - self.cfg.desired_standoff_m;

        // Smoothly modulate tangential speed around high-curvature corners and uncertain segments.
        let speed_scale = 1.0
            / (1.0
                + self.cfg.curvature_slowdown_mm * curvature_inv_mm.abs()
                + speed_uncertainty_term);
        let v_tangent = self.cfg.nominal_speed_m_s * speed_scale;

        let v_world = t_w * v_tangent
            - n_w * (self.cfg.gain_lateral * gain_scale * lat_err_m)
            - Vector3::z() * (self.cfg.gain_standoff * standoff_err_m);

        let r_desired = desired_downward_camera_rotation(obs.tangent_world);
        let r_err = assumed_world_se3_cam_now.rotation.inverse() * r_desired;
        let omega_ff_world = Vector3::new(0.0, 0.0, v_tangent * curvature_inv_mm * 1000.0);
        let w_cam = r_err.scaled_axis() * self.cfg.gain_yaw
            + assumed_world_se3_cam_now.rotation.inverse() * omega_ff_world;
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
