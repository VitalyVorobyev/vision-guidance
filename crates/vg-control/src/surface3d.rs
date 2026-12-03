//! 6-DOF calibrated 3D surface & seam-following controller (`p_d(u) = r(u) + d * n(u)`).

use std::collections::VecDeque;

use etendue_kinematics::RobotModel;
use nalgebra::{Isometry3, Matrix3, Rotation3, UnitQuaternion, Vector3};
use serde::{Deserialize, Serialize};
use vg_core::{
    AssumedCalibration, ControllerStatus, LocalSurfaceSeamObservation, ObservationEnvelope,
    RobotCommand,
};

use crate::error::Result;
use crate::jacobian::{DlsConfig, DlsVelocityResolver, camera_twist_to_tcp_base_twist};
use crate::safety::{SafetyConfig, SafetyMonitor};

/// Tuning parameters for [`Surface3dController`].
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Surface3dControlConfig {
    /// Desired camera/tool stand-off distance along local outward surface normal (metres).
    pub desired_standoff_m: f64,
    /// Nominal tangential feed speed along the 3D seam (m/s).
    pub nominal_speed_m_s: f64,
    /// Proportional 3D cross-track + standoff gain (1/s).
    pub gain_pos: f64,
    /// 3D Darboux frame orientation alignment gain (1/s).
    pub gain_ori: f64,
    /// Maximum commanded linear velocity magnitude (m/s).
    pub max_linear_m_s: f64,
    /// Maximum commanded angular velocity magnitude (rad/s).
    pub max_angular_rad_s: f64,
    /// Safety hold/stop thresholds.
    pub safety: SafetyConfig,
    /// DLS velocity resolver parameters.
    pub dls: DlsConfig,
}

impl Default for Surface3dControlConfig {
    fn default() -> Self {
        Self {
            desired_standoff_m: 0.35,
            nominal_speed_m_s: 0.032,
            gain_pos: 5.0,
            gain_ori: 4.0,
            max_linear_m_s: 0.14,
            max_angular_rad_s: 0.75,
            safety: SafetyConfig::default(),
            dls: DlsConfig::default(),
        }
    }
}

/// Desired camera orientation aligning OpenCV `+Z` along `-normal` (looking straight
/// into the surface) and `+X` along `tangent`.
#[must_use]
pub fn desired_surface_camera_rotation(
    tangent_world: Vector3<f64>,
    normal_world: Vector3<f64>,
) -> UnitQuaternion<f64> {
    let cam_z = (-normal_world).normalize();
    let x_raw = tangent_world - cam_z * tangent_world.dot(&cam_z);
    let cam_x = if x_raw.norm_squared() > 1e-12 {
        x_raw.normalize()
    } else {
        Vector3::x()
    };
    let cam_y = cam_z.cross(&cam_x).normalize();
    let mat = Matrix3::from_columns(&[cam_x, cam_y, cam_z]);
    UnitQuaternion::from_rotation_matrix(&Rotation3::from_matrix_unchecked(mat))
}

#[derive(Clone, Copy, Debug)]
struct SeamSample3D {
    pt: Vector3<f64>,
    tangent: Vector3<f64>,
    normal: Vector3<f64>,
}

/// 6-DOF closed-loop 3D surface/seam follower with causal lookahead seam buffering.
#[derive(Clone, Debug)]
pub struct Surface3dController {
    cfg: Surface3dControlConfig,
    resolver: DlsVelocityResolver,
    safety: SafetyMonitor,
    last_seq: Option<u64>,
    history: VecDeque<SeamSample3D>,
}

impl Surface3dController {
    /// Construct a new 6-DOF surface seam controller.
    #[must_use]
    pub fn new(cfg: Surface3dControlConfig) -> Self {
        Self {
            resolver: DlsVelocityResolver::new(cfg.dls),
            safety: SafetyMonitor::new(cfg.safety),
            last_seq: None,
            history: VecDeque::with_capacity(80),
            cfg,
        }
    }

    /// Compute one control step from joint positions `q`, assumed eye-in-hand camera pose,
    /// and the latest [`LocalSurfaceSeamObservation`] envelope.
    pub fn step(
        &mut self,
        t_sim: f64,
        robot: &RobotModel,
        assumed: &AssumedCalibration,
        q: &[f64],
        assumed_world_se3_cam_now: &Isometry3<f64>,
        latest_obs: Option<&ObservationEnvelope<LocalSurfaceSeamObservation>>,
    ) -> Result<RobotCommand> {
        let dof = robot.dof();
        if let Err((status, reason)) = self.safety.check(t_sim, latest_obs) {
            return Ok(DlsVelocityResolver::zero_command(dof, status, reason));
        }
        let env = latest_obs.expect("safety verified payload exists");
        let obs = env
            .payload
            .as_ref()
            .expect("safety verified payload exists");

        if self.last_seq != Some(env.seq) {
            self.last_seq = Some(env.seq);
            let sample = SeamSample3D {
                pt: Vector3::new(
                    obs.seam_point_world_m[0],
                    obs.seam_point_world_m[1],
                    obs.seam_point_world_m[2],
                ),
                tangent: Vector3::new(
                    obs.tangent_world[0],
                    obs.tangent_world[1],
                    obs.tangent_world[2],
                )
                .normalize(),
                normal: Vector3::new(
                    obs.normal_world[0],
                    obs.normal_world[1],
                    obs.normal_world[2],
                )
                .normalize(),
            };
            self.history.push_back(sample);
            if self.history.len() > 80 {
                self.history.pop_front();
            }
        }

        // Look up the local seam Darboux frame closest to the projected TCP on the surface
        // so lookahead laser scans (~18 mm ahead) never induce corner cutting or height lag.
        let cam_pos_w = assumed_world_se3_cam_now.translation.vector;
        let cam_down_n = -(assumed_world_se3_cam_now.rotation * Vector3::z());
        let approx_surf_pt = cam_pos_w - cam_down_n * self.cfg.desired_standoff_m;
        let (ref_pt, t_ref, n_ref) = self.query_nearest_seam_frame(approx_surf_pt);

        let p_desired = ref_pt + n_ref * self.cfg.desired_standoff_m;
        let e_pos = p_desired - cam_pos_w;
        // Strip longitudinal component along `t_ref` so lookahead distance never surges speed.
        let e_perp = e_pos - t_ref * e_pos.dot(&t_ref);

        let mut v_world = t_ref * self.cfg.nominal_speed_m_s + e_perp * self.cfg.gain_pos;
        let v_norm = v_world.norm();
        if v_norm > self.cfg.max_linear_m_s {
            v_world *= self.cfg.max_linear_m_s / v_norm;
        }

        let r_desired = desired_surface_camera_rotation(t_ref, n_ref);
        let r_err = assumed_world_se3_cam_now.rotation.inverse() * r_desired;
        let mut w_cam = r_err.scaled_axis() * self.cfg.gain_ori;
        let w_norm = w_cam.norm();
        if w_norm > self.cfg.max_angular_rad_s {
            w_cam *= self.cfg.max_angular_rad_s / w_norm;
        }

        let v_cam = assumed_world_se3_cam_now.rotation.inverse() * v_world;
        let twist_cam = [v_cam.x, v_cam.y, v_cam.z, w_cam.x, w_cam.y, w_cam.z];
        let assumed_tool0_se3_cam = assumed.inner().eye_in_hand.parent_se3_camera;
        let base_se3_tool0 = assumed_world_se3_cam_now * assumed_tool0_se3_cam.inverse();
        let tcp_twist =
            camera_twist_to_tcp_base_twist(&base_se3_tool0, &assumed_tool0_se3_cam, &twist_cam);

        Ok(self
            .resolver
            .resolve(robot, q, tcp_twist, ControllerStatus::Tracking, None))
    }

    fn query_nearest_seam_frame(
        &self,
        surf_query: Vector3<f64>,
    ) -> (Vector3<f64>, Vector3<f64>, Vector3<f64>) {
        if self.history.is_empty() {
            return (surf_query, Vector3::x(), Vector3::z());
        }
        let mut best_i = self.history.len() - 1;
        let mut best_d2 = f64::INFINITY;
        for (i, s) in self.history.iter().enumerate() {
            let d2 = (s.pt - surf_query).norm_squared();
            if d2 < best_d2 {
                best_d2 = d2;
                best_i = i;
            }
        }
        // Project onto segment around `best_i` for smooth interpolation.
        let s_curr = self.history[best_i];
        let seg = s_curr.pt - surf_query;
        let proj = s_curr.pt - s_curr.tangent * seg.dot(&s_curr.tangent);
        (proj, s_curr.tangent, s_curr.normal)
    }
}
