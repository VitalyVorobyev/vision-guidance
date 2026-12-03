//! Image-Based Visual Servoing (IBVS) baseline using normalized image coordinates
//! (`CameraModel::backproject_pixel`) and the 2N×6 analytical interaction matrix.

use etendue_kinematics::RobotModel;
use nalgebra::{DMatrix, DVector, Point2, SMatrix};
use serde::{Deserialize, Serialize};
use vg_core::{
    AssumedCalibration, CalibrationBridge, ControllerStatus, ObservationEnvelope,
    PointSetObservation, RobotCommand,
};

use crate::error::Result;
use crate::jacobian::{DlsConfig, DlsVelocityResolver, camera_twist_to_tcp_base_twist};
use crate::safety::{SafetyConfig, SafetyMonitor};

/// Tuning parameters for [`IbvsController`].
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct IbvsConfig {
    /// Visual servoing gain `lambda` (1/s).
    pub gain: f64,
    /// Assumed constant target depth `Z_hat` in camera frame (metres).
    pub assumed_depth_m: f64,
    /// Damping factor for the interaction matrix pseudoinverse.
    pub interaction_damping: f64,
    /// Convergence norm threshold in pixels.
    pub converge_pixel_rms: f64,
    /// Safety hold/stop thresholds.
    pub safety: SafetyConfig,
    /// DLS velocity resolution config.
    pub dls: DlsConfig,
}

impl Default for IbvsConfig {
    fn default() -> Self {
        Self {
            gain: 2.2,
            assumed_depth_m: 0.35,
            interaction_damping: 0.06,
            converge_pixel_rms: 0.5,
            safety: SafetyConfig::default(),
            dls: DlsConfig::default(),
        }
    }
}

/// Compute the 2×6 interaction matrix `L_x(x, y, Z)` for normalized image point `(x, y)`
/// in an OpenCV camera frame (`+X` right, `+Y` down, `+Z` forward).
#[must_use]
pub fn point_interaction_matrix(x: f64, y: f64, z_m: f64) -> SMatrix<f64, 2, 6> {
    let inv_z = 1.0 / z_m.max(1e-3);
    SMatrix::<f64, 2, 6>::new(
        -inv_z,
        0.0,
        x * inv_z,
        x * y,
        -(1.0 + x * x),
        y,
        0.0,
        -inv_z,
        y * inv_z,
        1.0 + y * y,
        -x * y,
        -x,
    )
}

/// 4-point IBVS controller driving observed pixel features toward `goal_pixels`.
#[derive(Clone, Debug)]
pub struct IbvsController {
    cfg: IbvsConfig,
    resolver: DlsVelocityResolver,
    safety: SafetyMonitor,
}

impl IbvsController {
    /// Create a new IBVS controller.
    #[must_use]
    pub const fn new(cfg: IbvsConfig) -> Self {
        Self {
            resolver: DlsVelocityResolver::new(cfg.dls),
            safety: SafetyMonitor::new(cfg.safety),
            cfg,
        }
    }

    /// Compute joint velocity command from the latest point-set observation and
    /// `AssumedCalibration`.
    pub fn step(
        &mut self,
        t_sim: f64,
        model: &RobotModel,
        q: &[f64],
        assumed: &AssumedCalibration,
        latest_obs: Option<&ObservationEnvelope<PointSetObservation>>,
    ) -> Result<RobotCommand> {
        let dof = model.dof();
        if let Err((status, reason)) = self.safety.check(t_sim, latest_obs) {
            return Ok(DlsVelocityResolver::zero_command(dof, status, reason));
        }
        let env = latest_obs.expect("safety verified payload exists");
        let obs = env.payload.as_ref().expect("safety verified payload");

        let n = obs.observed_pixels.len();
        if n < 3 || obs.goal_pixels.len() != n {
            return Ok(DlsVelocityResolver::zero_command(
                dof,
                ControllerStatus::Hold,
                "insufficient point features for IBVS",
            ));
        }

        let cam_model = CalibrationBridge::to_calib_camera(&assumed.inner().eye_in_hand.params)?;
        let mut l_mat = DMatrix::<f64>::zeros(2 * n, 6);
        let mut err_vec = DVector::<f64>::zeros(2 * n);
        let mut px_sq_sum = 0.0_f64;

        for (i, (&[u, v], &[ug, vg])) in
            obs.observed_pixels.iter().zip(&obs.goal_pixels).enumerate()
        {
            px_sq_sum += (u - ug).powi(2) + (v - vg).powi(2);

            let ray_cur = cam_model.backproject_pixel(&Point2::new(u, v));
            let ray_goal = cam_model.backproject_pixel(&Point2::new(ug, vg));
            let dir_cur = ray_cur.direction;
            let dir_goal = ray_goal.direction;
            let (x, y) = (dir_cur.x / dir_cur.z, dir_cur.y / dir_cur.z);
            let (xg, yg) = (dir_goal.x / dir_goal.z, dir_goal.y / dir_goal.z);

            let l_pt = point_interaction_matrix(x, y, self.cfg.assumed_depth_m);
            for r in 0..2 {
                for c in 0..6 {
                    l_mat[(2 * i + r, c)] = l_pt[(r, c)];
                }
            }
            err_vec[2 * i] = x - xg;
            err_vec[2 * i + 1] = y - yg;
        }

        // Damped pseudoinverse: v_cam = -gain * (L^T L + mu^2 I)^-1 L^T (s - s*)
        let ltl = l_mat.transpose() * &l_mat;
        let damped = ltl + DMatrix::<f64>::identity(6, 6) * self.cfg.interaction_damping.powi(2);
        let rhs = l_mat.transpose() * &err_vec * (-self.cfg.gain);
        let v_cam_vec = damped.lu().solve(&rhs).unwrap_or_else(|| DVector::zeros(6));

        let px_rms = (px_sq_sum / (2 * n) as f64).sqrt();
        let status = if px_rms <= self.cfg.converge_pixel_rms {
            ControllerStatus::Converged
        } else {
            ControllerStatus::Tracking
        };

        let twist_cam = [
            v_cam_vec[0],
            v_cam_vec[1],
            v_cam_vec[2],
            v_cam_vec[3],
            v_cam_vec[4],
            v_cam_vec[5],
        ];
        let base_se3_tool0 = model.tcp_pose(q);
        let assumed_tool0_se3_cam = assumed.inner().eye_in_hand.parent_se3_camera;
        let tcp_twist =
            camera_twist_to_tcp_base_twist(&base_se3_tool0, &assumed_tool0_se3_cam, &twist_cam);

        Ok(self.resolver.resolve(model, q, tcp_twist, status, None))
    }
}

#[cfg(test)]
mod tests {
    use approx::assert_relative_eq;
    use nalgebra::{Isometry3, Point3, Translation3, UnitQuaternion, Vector3};

    use super::*;

    #[test]
    fn interaction_matrix_matches_finite_difference_projection() {
        let p_world = Point3::new(0.05, -0.04, 0.35);
        let z = p_world.z;
        let x = p_world.x / z;
        let y = p_world.y / z;
        let l = point_interaction_matrix(x, y, z);

        let twist = [0.04, -0.03, 0.05, 0.12, -0.08, 0.15];
        let dt = 1e-6;
        let v = Vector3::new(twist[0], twist[1], twist[2]);
        let w = Vector3::new(twist[3], twist[4], twist[5]);
        let cam_step = Isometry3::from_parts(
            Translation3::from(v * dt),
            UnitQuaternion::from_scaled_axis(w * dt),
        );
        let p_after = cam_step.inverse() * p_world;
        let x_dot_fd = (p_after.x / p_after.z - x) / dt;
        let y_dot_fd = (p_after.y / p_after.z - y) / dt;

        let twist_vec = nalgebra::Vector6::from_row_slice(&twist);
        let predicted = l * twist_vec;
        assert_relative_eq!(predicted[0], x_dot_fd, epsilon = 1e-4);
        assert_relative_eq!(predicted[1], y_dot_fd, epsilon = 1e-4);
    }
}
