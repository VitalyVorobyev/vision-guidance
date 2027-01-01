//! Image-Based Visual Servoing (IBVS) baseline using normalized image coordinates
//! (`CameraModel::backproject_pixel`) and the 2N×6 analytical interaction matrix.

use etendue_kinematics::RobotModel;
use nalgebra::{DMatrix, DVector, Point2, SMatrix};
use serde::{Deserialize, Serialize};
use vg_core::{
    AssumedCalibration, CalibrationBridge, ControllerStatus, ObservationEnvelope,
    PointSetObservation, RobotCommand,
};

use crate::error::{Result, check_joints};
use crate::jacobian::{DlsConfig, DlsVelocityResolver, camera_twist_to_tcp_base_twist};
use crate::safety::{SafetyConfig, SafetyMonitor, not_the_wrist_camera};

/// Tuning parameters for [`IbvsController`].
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct IbvsConfig {
    /// Visual servoing gain `lambda` (1/s).
    pub gain: f64,
    /// Has no effect in a run, which uses the height of the goal above the target (m).
    ///
    /// Depth of the points of an observation that has none.
    pub assumed_depth_m: f64,
    /// Damping `d` of the interaction matrix when it is inverted (`LᵀL + d²·I`). The matrix mixes
    /// metres and radians, so it has no single unit.
    pub interaction_damping: f64,
    /// RMS of the image error below which the target counts as reached (px).
    pub converge_pixel_rms: f64,
    /// Safety hold/stop thresholds.
    pub safety: SafetyConfig,
    /// How the motion of the camera becomes joint velocities.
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
    pub(crate) safety: SafetyMonitor,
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
        let unusable = |env: &ObservationEnvelope<PointSetObservation>| {
            let obs = env.payload.as_ref()?;
            let n = obs.observed_pixels.len();
            not_the_wrist_camera(env).or_else(|| {
                (n < 3 || obs.goal_pixels.len() != n)
                    .then(|| "insufficient point features for IBVS".to_owned())
            })
        };
        if let Err(halt) = self.safety.check_with(t_sim, latest_obs, unusable) {
            return Ok(halt.into_command(dof));
        }
        let env = latest_obs.expect("safety verified payload exists");
        let obs = env.payload.as_ref().expect("safety verified payload");
        let n = obs.observed_pixels.len();

        let cam_model = CalibrationBridge::to_calib_camera(&assumed.inner().eye_in_hand.params)?;
        let depths_m = obs
            .feature_depths_m
            .as_ref()
            .filter(|d| d.len() == n && d.iter().all(|z| z.is_finite() && *z > 0.05));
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

            let depth_m = depths_m.map_or(self.cfg.assumed_depth_m, |d| d[i]);
            let l_pt = point_interaction_matrix(x, y, depth_m);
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
        let Some(v_cam_vec) = damped.lu().solve(&rhs) else {
            return Ok(DlsVelocityResolver::zero_command(
                dof,
                ControllerStatus::Hold,
                "interaction matrix is singular",
            ));
        };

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

        self.resolver.resolve(model, q, tcp_twist, status, None)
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

    #[test]
    fn ibvs_uses_online_feature_depths_when_provided() {
        use etendue_core::calibration::{
            CameraParams, DistortionParams, FxFyCxCy, ProjectionParams, SensorParams,
        };
        use etendue_kinematics::RobotModel;
        use vg_core::{
            CalibrationSet, CalibrationUncertainty, CameraCalibration, CameraId, ObservationStatus,
        };

        let manifest: etendue_scene::RobotManifest =
            serde_json::from_str(include_str!("../../../assets/robots/ur5e/robot.json")).unwrap();
        let robot = RobotModel::from_urdf_str(
            include_str!("../../../assets/robots/ur5e/robot.urdf"),
            &manifest,
        )
        .unwrap();
        let q = [0.0, -1.57, 1.57, -1.57, -1.57, 0.0];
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
        let assumed = AssumedCalibration::new(CalibrationSet {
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
        });
        let obs_pts = vec![
            [170.0, 120.0],
            [170.0, 140.0],
            [150.0, 140.0],
            [150.0, 120.0],
        ];
        let goal_pts = vec![
            [180.0, 110.0],
            [180.0, 130.0],
            [160.0, 130.0],
            [160.0, 110.0],
        ];
        let obj_pts = vec![[0.0; 3]; 4];
        let make_env = |depths: Option<Vec<f64>>| ObservationEnvelope {
            seq: 1,
            camera_id: CameraId::EyeInHand,
            capture_time_s: 0.0,
            arrival_time_s: 0.0,
            frame_id: "cam".to_owned(),
            assumed_world_se3_camera_at_capture: Isometry3::identity(),
            quality: 1.0,
            status: ObservationStatus::Valid,
            timings: Default::default(),
            payload: Some(PointSetObservation {
                object_points_m: obj_pts.clone(),
                observed_pixels: obs_pts.clone(),
                goal_pixels: goal_pts.clone(),
                feature_depths_m: depths,
                surface_normal_cam: None,
            }),
        };

        let mut c_nom = IbvsController::new(IbvsConfig {
            assumed_depth_m: 0.35,
            ..IbvsConfig::default()
        });
        let mut c_far = c_nom.clone();
        let cmd_nom = c_nom
            .step(0.01, &robot, &q, &assumed, Some(&make_env(None)))
            .unwrap();
        let cmd_far = c_far
            .step(
                0.01,
                &robot,
                &q,
                &assumed,
                Some(&make_env(Some(vec![0.70; 4]))),
            )
            .unwrap();
        let norm_nom = cmd_nom.tcp_twist_base[..3]
            .iter()
            .map(|v| v * v)
            .sum::<f64>()
            .sqrt();
        let norm_far = cmd_far.tcp_twist_base[..3]
            .iter()
            .map(|v| v * v)
            .sum::<f64>()
            .sqrt();
        // Doubling target depth from 0.35 m -> 0.70 m scales linear Cartesian velocity proportionally (~2x).
        assert!(
            norm_far > norm_nom * 1.4,
            "expected larger Cartesian step at 2x depth ({norm_far:.4} vs {norm_nom:.4})"
        );
    }
}
