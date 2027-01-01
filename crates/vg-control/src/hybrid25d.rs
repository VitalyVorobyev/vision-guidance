//! Hybrid 2-1/2-D visual servoing on a planar target.
//!
//! Follows E. Malis, F. Chaumette and S. Boudet, "2 1/2 D visual servoing", IEEE
//! Transactions on Robotics and Automation 15(2):238–250, 1999, in the form summarised by
//! F. Chaumette and S. Hutchinson, "Visual servo control. II. Advanced approaches", IEEE
//! Robotics & Automation Magazine 14(1), 2007:
//!
//! - the Euclidean homography `H` between the goal view and the current view is estimated
//!   from the point features (normalised image coordinates, `m ∝ H m*`);
//! - the rotation `c_R_c*` and the depth ratio `ρ = Z / Z*` of a reference point come from
//!   `H`, not from a reconstructed pose;
//! - rotation is servoed in Cartesian space (`ω = λ θu`), translation in the extended image
//!   coordinates `(x, y, ln Z)` of the reference point, with the rotational coupling
//!   compensated.
//!
//! One simplification relative to the paper is declared: the plane normal `n*` and distance
//! `d*` in the goal camera frame are taken from the task definition (the goal pose relative
//! to a planar part fixes both) instead of being estimated from the homography
//! decomposition. That removes the two-solution ambiguity of the decomposition. The control
//! law itself is the 2-1/2-D law.

use etendue_kinematics::RobotModel;
use nalgebra::{DMatrix, Matrix3, Point2, Point3, Rotation3, Vector3};
use serde::{Deserialize, Serialize};
use vg_core::{
    AssumedCalibration, CalibrationBridge, ControllerStatus, ObservationEnvelope,
    PointSetObservation, RobotCommand,
};

use crate::error::{Result, check_joints};
use crate::guidance::PoseReachTask;
use crate::jacobian::{DlsConfig, DlsVelocityResolver, camera_twist_to_tcp_base_twist};
use crate::safety::{SafetyConfig, SafetyMonitor, not_the_wrist_camera};

/// Tuning parameters for [`Hybrid25dController`].
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct Hybrid25dConfig {
    /// Gain on the extended image coordinates of the reference point (1/s).
    pub gain_pos: f64,
    /// Gain on the rotation error `θu` (1/s).
    pub gain_rot: f64,
    /// Convergence threshold on the feature pixel RMS (px).
    pub converge_pixel_rms: f64,
    /// Convergence threshold on the rotation error (deg).
    pub converge_rot_deg: f64,
    /// Safety hold/stop thresholds.
    pub safety: SafetyConfig,
    /// DLS velocity resolution config.
    pub dls: DlsConfig,
}

impl Default for Hybrid25dConfig {
    fn default() -> Self {
        Self {
            gain_pos: 2.5,
            gain_rot: 2.5,
            converge_pixel_rms: 0.5,
            converge_rot_deg: 0.2,
            safety: SafetyConfig::default(),
            dls: DlsConfig::default(),
        }
    }
}

/// Rotation, depth ratio and reference-point coordinates recovered from the homography
/// between the goal view and the current view.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct HomographyState {
    /// Rotation `c_R_c*` taking goal-camera coordinates to current-camera coordinates.
    pub cur_rot_goal: Rotation3<f64>,
    /// Depth ratio `Z / Z*` of the reference point.
    pub depth_ratio: f64,
    /// Normalised image coordinates `(x, y)` of the reference point in the current view.
    pub ref_xy: [f64; 2],
}

/// Estimate the homography `G` with `m_i ∝ G m_i*` from at least four correspondences in
/// normalised image coordinates (direct linear transform on isotropically scaled points).
#[must_use]
pub fn estimate_homography(goal: &[[f64; 2]], current: &[[f64; 2]]) -> Option<Matrix3<f64>> {
    let n = goal.len();
    if n < 4 || current.len() != n {
        return None;
    }
    let normaliser = |pts: &[[f64; 2]]| -> Option<Matrix3<f64>> {
        let inv_n = 1.0 / n as f64;
        let cx = pts.iter().map(|p| p[0]).sum::<f64>() * inv_n;
        let cy = pts.iter().map(|p| p[1]).sum::<f64>() * inv_n;
        let mean_d = pts
            .iter()
            .map(|p| (p[0] - cx).hypot(p[1] - cy))
            .sum::<f64>()
            * inv_n;
        if mean_d.is_nan() || mean_d <= 1e-9 {
            return None;
        }
        let s = std::f64::consts::SQRT_2 / mean_d;
        Some(Matrix3::new(
            s,
            0.0,
            -s * cx,
            0.0,
            s,
            -s * cy,
            0.0,
            0.0,
            1.0,
        ))
    };
    let t_goal = normaliser(goal)?;
    let t_cur = normaliser(current)?;

    let mut a = DMatrix::<f64>::zeros(2 * n, 9);
    for i in 0..n {
        let g = t_goal * Vector3::new(goal[i][0], goal[i][1], 1.0);
        let c = t_cur * Vector3::new(current[i][0], current[i][1], 1.0);
        let (x, y) = (g.x, g.y);
        let (u, v) = (c.x, c.y);
        let r0 = [-x, -y, -1.0, 0.0, 0.0, 0.0, u * x, u * y, u];
        let r1 = [0.0, 0.0, 0.0, -x, -y, -1.0, v * x, v * y, v];
        for k in 0..9 {
            a[(2 * i, k)] = r0[k];
            a[(2 * i + 1, k)] = r1[k];
        }
    }
    let ata = a.transpose() * &a;
    let eig = ata.symmetric_eigen();
    let (min_idx, _) = eig
        .eigenvalues
        .iter()
        .enumerate()
        .min_by(|a, b| a.1.total_cmp(b.1))?;
    let h = eig.eigenvectors.column(min_idx);
    let g_norm = Matrix3::new(h[0], h[1], h[2], h[3], h[4], h[5], h[6], h[7], h[8]);
    let g = t_cur.try_inverse()? * g_norm * t_goal;
    g.iter().all(|v| v.is_finite()).then_some(g)
}

/// Recover rotation, depth ratio and reference-point coordinates from the homography `g`
/// (`m ∝ g m*`), given the plane normal `n_goal` in the goal camera frame and the
/// normalised goal coordinates `ref_goal_xy` of the reference point.
///
/// With `X = R X* + t` and the plane `n*·X* = d*`, the Euclidean homography is
/// `H = R + t n*ᵀ / d*`. For any `a ⟂ n*`, `H a = R a`, which fixes both the scale of `g`
/// and the rotation; and `Z m = Z* H m*`, so the third component of `H m*` is `Z / Z*`.
#[must_use]
pub fn decompose_with_known_normal(
    g: &Matrix3<f64>,
    n_goal: &Vector3<f64>,
    ref_goal_xy: [f64; 2],
) -> Option<HomographyState> {
    let n = n_goal.try_normalize(1e-12)?;
    let seed = if n.x.abs() < 0.9 {
        Vector3::x()
    } else {
        Vector3::y()
    };
    let a = (seed - n * seed.dot(&n)).try_normalize(1e-12)?;
    let b = n.cross(&a);

    let scale = 0.5 * ((g * a).norm() + (g * b).norm());
    if scale.is_nan() || scale <= 1e-12 {
        return None;
    }
    let m_ref = Vector3::new(ref_goal_xy[0], ref_goal_xy[1], 1.0);
    // Fix the sign so that the reference point has positive depth in the current view.
    let sign = if (g * m_ref).z < 0.0 { -1.0 } else { 1.0 };
    let h = g * (sign / scale);

    let ha = h * a;
    let hb = h * b;
    let hn = ha.cross(&hb);
    // R maps (a, b, n) to (Ha, Hb, Ha × Hb); project onto SO(3).
    let m = Matrix3::from_columns(&[ha, hb, hn]) * Matrix3::from_columns(&[a, b, n]).transpose();
    let svd = m.svd(true, true);
    let (u, v_t) = (svd.u?, svd.v_t?);
    let mut r = u * v_t;
    if r.determinant() < 0.0 {
        let mut u_fix = u;
        u_fix.column_mut(2).neg_mut();
        r = u_fix * v_t;
    }

    let hm = h * m_ref;
    if hm.z.is_nan() || hm.z <= 1e-6 {
        return None;
    }
    Some(HomographyState {
        cur_rot_goal: Rotation3::from_matrix_unchecked(r),
        depth_ratio: hm.z,
        ref_xy: [hm.x / hm.z, hm.y / hm.z],
    })
}

/// Rotation vector `θu` of `r`, from the skew part and the trace through `atan2`.
///
/// Unlike an `acos` of the trace this stays finite when rounding leaves the trace of a
/// near-identity matrix marginally above 3. It degenerates only at `θ = π`, where the skew
/// part vanishes and the axis is not recoverable from it.
fn rotation_vector(r: &Rotation3<f64>) -> Vector3<f64> {
    let m = r.matrix();
    let v = 0.5
        * Vector3::new(
            m[(2, 1)] - m[(1, 2)],
            m[(0, 2)] - m[(2, 0)],
            m[(1, 0)] - m[(0, 1)],
        );
    let sin_theta = v.norm();
    let cos_theta = 0.5 * (m.trace() - 1.0);
    if sin_theta < 1e-9 {
        // Small angle: θu ≈ sin(θ) u.
        return v;
    }
    v * (sin_theta.atan2(cos_theta) / sin_theta)
}

/// Hybrid 2-1/2-D controller for a planar part (see the module documentation).
#[derive(Clone, Debug)]
pub struct Hybrid25dController {
    cfg: Hybrid25dConfig,
    /// Plane normal of the part face in the goal camera frame.
    n_goal: Vector3<f64>,
    /// Normalised goal image coordinates of the reference point (the part origin).
    ref_goal_xy: [f64; 2],
    /// Depth of the reference point at the goal pose (m), from the task definition.
    ref_goal_depth_m: f64,
    resolver: DlsVelocityResolver,
    pub(crate) safety: SafetyMonitor,
}

impl Hybrid25dController {
    /// Create the controller for `task`. The reference point is the part origin.
    #[must_use]
    pub fn new(cfg: Hybrid25dConfig, task: &PoseReachTask) -> Self {
        let cam_goal_se3_part = task.part_se3_cam_goal.inverse();
        let n_goal = cam_goal_se3_part.rotation * Vector3::z();
        let ref_cam = cam_goal_se3_part * Point3::origin();
        let depth = ref_cam.z.max(1e-3);
        Self {
            resolver: DlsVelocityResolver::new(cfg.dls),
            safety: SafetyMonitor::new(cfg.safety),
            cfg,
            n_goal,
            ref_goal_xy: [ref_cam.x / depth, ref_cam.y / depth],
            ref_goal_depth_m: depth,
        }
    }

    /// Compute the joint velocity command from the latest point-set observation.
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
                (n < 4 || obs.goal_pixels.len() != n)
                    .then(|| "hybrid 2.5D needs at least four point features".to_owned())
            })
        };
        if let Err(halt) = self.safety.check_with(t_sim, latest_obs, unusable) {
            return Ok(halt.into_command(dof));
        }
        let env = latest_obs.expect("safety verified payload exists");
        let obs = env.payload.as_ref().expect("safety verified payload");
        let n = obs.observed_pixels.len();

        let cam_model = CalibrationBridge::to_calib_camera(&assumed.inner().eye_in_hand.params)?;
        let normalise = |px: &[f64; 2]| -> [f64; 2] {
            let d = cam_model
                .backproject_pixel(&Point2::new(px[0], px[1]))
                .direction;
            [d.x / d.z, d.y / d.z]
        };
        let cur: Vec<[f64; 2]> = obs.observed_pixels.iter().map(normalise).collect();
        let goal: Vec<[f64; 2]> = obs.goal_pixels.iter().map(normalise).collect();
        let px_rms = (obs
            .observed_pixels
            .iter()
            .zip(&obs.goal_pixels)
            .map(|(a, b)| (a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2))
            .sum::<f64>()
            / (2 * n) as f64)
            .sqrt();

        let Some(state) = estimate_homography(&goal, &cur)
            .and_then(|g| decompose_with_known_normal(&g, &self.n_goal, self.ref_goal_xy))
        else {
            return Ok(DlsVelocityResolver::zero_command(
                dof,
                ControllerStatus::Hold,
                "homography between goal and current view is degenerate",
            ));
        };

        // Rotation: ω = λ θu with θu from c_R_c*, expressed in the current camera frame.
        let theta_u = rotation_vector(&state.cur_rot_goal);
        let omega = theta_u * self.cfg.gain_rot;

        // Translation: extended image coordinates (x, y, ln Z) of the reference point.
        let [x, y] = state.ref_xy;
        let e_t = Vector3::new(
            x - self.ref_goal_xy[0],
            y - self.ref_goal_xy[1],
            state.depth_ratio.ln(),
        );
        let online_depth_m = obs
            .feature_depths_m
            .as_ref()
            .filter(|d| d.len() == n && d.iter().all(|z| z.is_finite() && *z > 0.05))
            .map(|d| d.iter().sum::<f64>() / n as f64);
        let inv_z = match online_depth_m {
            Some(z_m) => 1.0 / z_m.max(1e-3),
            None => 1.0 / (state.depth_ratio * self.ref_goal_depth_m).max(1e-3),
        };
        let l_v = Matrix3::new(-1.0, 0.0, x, 0.0, -1.0, y, 0.0, 0.0, -1.0) * inv_z;
        let l_w = Matrix3::new(
            x * y,
            -(1.0 + x * x),
            y,
            1.0 + y * y,
            -x * y,
            -x,
            -y,
            x,
            0.0,
        );
        let rhs = -(e_t * self.cfg.gain_pos) - l_w * omega;
        let v = l_v
            .try_inverse()
            .map_or_else(Vector3::zeros, |inv| inv * rhs);

        let status = if px_rms <= self.cfg.converge_pixel_rms
            && theta_u.norm().to_degrees() <= self.cfg.converge_rot_deg
        {
            ControllerStatus::Converged
        } else {
            ControllerStatus::Tracking
        };

        let twist_cam = [v.x, v.y, v.z, omega.x, omega.y, omega.z];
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
    use nalgebra::{Isometry3, Translation3, UnitQuaternion};

    use super::*;

    fn project(cam_se3_part: &Isometry3<f64>, pts: &[[f64; 3]]) -> Vec<[f64; 2]> {
        pts.iter()
            .map(|p| {
                let c = cam_se3_part * Point3::new(p[0], p[1], p[2]);
                [c.x / c.z, c.y / c.z]
            })
            .collect()
    }

    #[test]
    fn homography_recovers_rotation_and_depth_ratio_of_a_planar_target() {
        let pts = [
            [-0.04, -0.03, 0.0],
            [0.04, -0.03, 0.0],
            [0.04, -0.004, 0.0],
            [-0.014, -0.004, 0.0],
            [-0.014, 0.03, 0.0],
            [-0.04, 0.03, 0.0],
        ];
        // Goal: camera 0.30 m above the part, looking straight down.
        let part_se3_goal = Isometry3::from_parts(
            Translation3::new(0.0, 0.0, 0.30),
            UnitQuaternion::from_axis_angle(&Vector3::x_axis(), std::f64::consts::PI),
        );
        // Current camera: displaced and rotated relative to the goal camera.
        let goal_se3_cur = Isometry3::from_parts(
            Translation3::new(0.03, -0.02, -0.05),
            UnitQuaternion::from_euler_angles(0.08, -0.06, 0.4),
        );
        let part_se3_cur = part_se3_goal * goal_se3_cur;
        let goal_px = project(&part_se3_goal.inverse(), &pts);
        let cur_px = project(&part_se3_cur.inverse(), &pts);

        let g = estimate_homography(&goal_px, &cur_px).unwrap();
        let n_goal = part_se3_goal.inverse().rotation * Vector3::z();
        let st = decompose_with_known_normal(&g, &n_goal, [0.0, 0.0]).unwrap();

        let expected_rot = goal_se3_cur.rotation.inverse();
        let err = rotation_vector(&(st.cur_rot_goal.inverse() * expected_rot.to_rotation_matrix()))
            .norm();
        assert!(err < 1e-8, "rotation error {err}");

        let ref_cur = part_se3_cur.inverse() * Point3::origin();
        assert_relative_eq!(st.depth_ratio, ref_cur.z / 0.30, epsilon = 1e-8);
        assert_relative_eq!(st.ref_xy[0], ref_cur.x / ref_cur.z, epsilon = 1e-8);
        assert_relative_eq!(st.ref_xy[1], ref_cur.y / ref_cur.z, epsilon = 1e-8);
    }

    #[test]
    fn hybrid25d_accepts_online_stereo_depths_and_normal() {
        use etendue_core::calibration::{
            CameraParams, DistortionParams, FxFyCxCy, ProjectionParams, SensorParams,
        };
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
        let goal_px = task.goal_pixels(&assumed).unwrap();
        let obs_px = vec![
            [goal_px[0][0] + 12.0, goal_px[0][1]],
            [goal_px[1][0] + 12.0, goal_px[1][1]],
            [goal_px[2][0] + 12.0, goal_px[2][1]],
            [goal_px[3][0] + 12.0, goal_px[3][1]],
        ];
        let env_stereo = ObservationEnvelope {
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
                object_points_m: task.feature_points_m.clone(),
                observed_pixels: obs_px,
                goal_pixels: goal_px,
                feature_depths_m: Some(vec![0.70; 4]),
                surface_normal_cam: Some([0.0, 0.0, -1.0]),
            }),
        };
        let mut ctrl = Hybrid25dController::new(Hybrid25dConfig::default(), &task);
        let cmd = ctrl
            .step(0.01, &robot, &q, &assumed, Some(&env_stereo))
            .unwrap();
        assert_eq!(cmd.status, ControllerStatus::Tracking);
        assert!(cmd.tcp_twist_base.iter().any(|v| v.abs() > 1e-4));
    }
}
