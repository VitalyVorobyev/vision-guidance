//! Position-Based Visual Servoing (PBVS) baseline using `vision-metrology` planar
//! backprojection + rigid pose fitting and exposure-time pose association.

use etendue_kinematics::RobotModel;
use nalgebra::{
    Isometry3, Matrix3, Point2, Point3, Rotation3, Translation3, UnitQuaternion, Vector3,
};
use serde::{Deserialize, Serialize};
use vg_core::frames::{m_to_mm, mm_to_m};
use vg_core::{
    AssumedCalibration, CalibrationBridge, ControllerStatus, ObservationEnvelope,
    PointSetObservation, RobotCommand,
};
use vision_metrology::Point2f;
use vision_metrology::fit::{FitConfig, fit_rigid};
use vision_metrology::metric::{Plane3, pixel_to_plane};

use crate::error::Result;
use crate::jacobian::{DlsConfig, DlsVelocityResolver, camera_twist_to_tcp_base_twist};
use crate::safety::{SafetyConfig, SafetyMonitor, not_the_wrist_camera};

/// Tuning parameters for [`PbvsController`].
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct PbvsConfig {
    /// Linear proportional gain (1/s).
    pub gain_pos: f64,
    /// Angular proportional gain (1/s).
    pub gain_rot: f64,
    /// Position convergence threshold (mm).
    pub converge_pos_mm: f64,
    /// Orientation convergence threshold (deg).
    pub converge_rot_deg: f64,
    /// Safety hold/stop thresholds.
    pub safety: SafetyConfig,
    /// DLS velocity resolution config.
    pub dls: DlsConfig,
}

impl Default for PbvsConfig {
    fn default() -> Self {
        Self {
            gain_pos: 2.5,
            gain_rot: 2.5,
            converge_pos_mm: 0.2,
            converge_rot_deg: 0.2,
            safety: SafetyConfig::default(),
            dls: DlsConfig::default(),
        }
    }
}

/// 6-DOF PBVS controller driving `cam_eih` to `object_se3_cam_goal` relative to
/// an estimated planar target pose.
#[derive(Clone, Debug)]
pub struct PbvsController {
    cfg: PbvsConfig,
    object_se3_cam_goal: Isometry3<f64>,
    resolver: DlsVelocityResolver,
    pub(crate) safety: SafetyMonitor,
}

impl PbvsController {
    /// Create a new PBVS controller with desired camera pose `object_se3_cam_goal`
    /// in the object's planar frame.
    #[must_use]
    pub fn new(cfg: PbvsConfig, object_se3_cam_goal: Isometry3<f64>) -> Self {
        Self {
            resolver: DlsVelocityResolver::new(cfg.dls),
            safety: SafetyMonitor::new(cfg.safety),
            cfg,
            object_se3_cam_goal,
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
        let command = self.command(t_sim, model, q, assumed, latest_obs)?;
        Ok(self.safety.judge(t_sim, command))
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
            let n = obs.object_points_m.len();
            not_the_wrist_camera(env).or_else(|| {
                (n < 3 || obs.observed_pixels.len() != n)
                    .then(|| "insufficient point correspondences for PBVS".to_owned())
            })
        };
        if let Err(halt) = self.safety.check_with(t_sim, latest_obs, unusable) {
            return Ok(halt.into_command(dof));
        }
        let env = latest_obs.expect("safety verified payload exists");
        let obs = env.payload.as_ref().expect("safety verified payload");

        let Some(est_world_se3_obj) = estimate_world_se3_object(env, obs, assumed)? else {
            return Ok(DlsVelocityResolver::zero_command(
                dof,
                ControllerStatus::Hold,
                "ray-plane intersection failed for PBVS points",
            ));
        };
        let desired_world_se3_cam = est_world_se3_obj * self.object_se3_cam_goal;

        let (tcp_twist, pos_err_mm, rot_err_deg) = cartesian_pose_twist(
            model,
            q,
            assumed,
            &desired_world_se3_cam,
            self.cfg.gain_pos,
            self.cfg.gain_rot,
        );
        let status =
            if pos_err_mm <= self.cfg.converge_pos_mm && rot_err_deg <= self.cfg.converge_rot_deg {
                ControllerStatus::Converged
            } else {
                ControllerStatus::Tracking
            };

        Ok(self.resolver.resolve(model, q, tcp_twist, status, None))
    }
}

/// Estimate the target pose `world_se3_object` (in the *assumed* world frame) from a
/// point-set observation.
///
/// When `obs.feature_depths_m` is provided (calibrated stereo metrology), each pixel ray is
/// lifted to its measured 3D depth and fitted by 6-DOF Kabsch SVD without any `z_table = 0`
/// assumption. Otherwise, observed pixels are back-projected onto the assumed worktable plane
/// through the assumed camera pose at exposure time (`env.assumed_world_se3_camera_at_capture`).
/// Shared by [`PbvsController`], the look-then-move law, and the target pose filter.
pub fn estimate_world_se3_object(
    env: &ObservationEnvelope<PointSetObservation>,
    obs: &PointSetObservation,
    assumed: &AssumedCalibration,
) -> Result<Option<Isometry3<f64>>> {
    if let Some(depths_m) = obs.feature_depths_m.as_ref()
        && depths_m.len() == obs.object_points_m.len()
        && depths_m.len() == obs.observed_pixels.len()
        && depths_m.len() >= 3
        && depths_m.iter().all(|z| z.is_finite() && *z > 0.02)
    {
        return estimate_world_se3_object_3d(env, obs, depths_m, assumed);
    }

    // Monocular planar fallback: backproject observed pixels onto assumed worktable.
    let vm_cam = CalibrationBridge::to_vm_camera(&assumed.inner().eye_in_hand.params)?;
    let vm_pose = CalibrationBridge::world_poses_to_vm_pose3(
        &env.assumed_world_se3_camera_at_capture,
        &assumed.inner().world_se3_table,
    );
    let plane = Plane3::xy();

    let mut src_obj_mm = Vec::with_capacity(obs.object_points_m.len());
    let mut dst_table_mm = Vec::with_capacity(obs.observed_pixels.len());
    for (&[ox, oy, _], &[u, v]) in obs.object_points_m.iter().zip(&obs.observed_pixels) {
        if let Some(p_table) =
            pixel_to_plane(&vm_cam, &vm_pose, &plane, Point2f::new(u as f32, v as f32))
        {
            src_obj_mm.push(Point2f::new(m_to_mm(ox) as f32, m_to_mm(oy) as f32));
            dst_table_mm.push(p_table);
        }
    }
    if src_obj_mm.len() < 3 {
        return Ok(None);
    }

    let rigid = fit_rigid(&src_obj_mm, &dst_table_mm, None, &FitConfig::default())?;
    let table_se3_obj = Isometry3::from_parts(
        Translation3::new(
            mm_to_m(f64::from(rigid.fit.model.translation.vector.x)),
            mm_to_m(f64::from(rigid.fit.model.translation.vector.y)),
            0.0,
        ),
        UnitQuaternion::from_axis_angle(
            &Vector3::z_axis(),
            f64::from(rigid.fit.model.rotation.angle()),
        ),
    );

    Ok(Some(assumed.inner().world_se3_table * table_se3_obj))
}

/// Full 6-DOF Kabsch SE(3) registration from pixel rays lifted by measured `feature_depths_m`.
fn estimate_world_se3_object_3d(
    env: &ObservationEnvelope<PointSetObservation>,
    obs: &PointSetObservation,
    depths_m: &[f64],
    assumed: &AssumedCalibration,
) -> Result<Option<Isometry3<f64>>> {
    let cam = CalibrationBridge::to_calib_camera(&assumed.inner().eye_in_hand.params)?;
    let n = obs.object_points_m.len();
    let mut src = Vec::with_capacity(n);
    let mut dst = Vec::with_capacity(n);
    for ((&obj, &[u, v]), &depth_m) in obs
        .object_points_m
        .iter()
        .zip(&obs.observed_pixels)
        .zip(depths_m)
    {
        let dir = cam.backproject_pixel(&Point2::new(u, v)).direction;
        if dir.z.abs() <= 1e-6 {
            return Ok(None);
        }
        let p_cam = Point3::from((dir / dir.z) * depth_m);
        let p_world = env.assumed_world_se3_camera_at_capture * p_cam;
        src.push(Vector3::from_row_slice(&obj));
        dst.push(p_world.coords);
    }
    let inv_n = 1.0 / src.len() as f64;
    let c_src = src.iter().copied().sum::<Vector3<f64>>() * inv_n;
    let c_dst = dst.iter().copied().sum::<Vector3<f64>>() * inv_n;

    let mut h_mat = Matrix3::<f64>::zeros();
    for (p_s, p_d) in src.iter().zip(&dst) {
        h_mat += (p_d - c_dst) * (p_s - c_src).transpose();
    }
    let svd = h_mat.svd(true, true);
    let (Some(u), Some(v_t)) = (svd.u, svd.v_t) else {
        return Ok(None);
    };
    let d_sign = if (u * v_t).determinant() < 0.0 {
        -1.0
    } else {
        1.0
    };
    let mut rot_mat = u * Matrix3::from_diagonal(&Vector3::new(1.0, 1.0, d_sign)) * v_t;
    // If coplanar points had exact zero third singular value with opposite-signed normal vs camera,
    // verify consistency with camera viewing half-space (`obs.surface_normal_cam` or camera `-Z`).
    if let Some(n_cam) = obs.surface_normal_cam {
        let expected_n_w =
            env.assumed_world_se3_camera_at_capture.rotation * Vector3::from_row_slice(&n_cam);
        if (rot_mat * Vector3::z()).dot(&expected_n_w) < 0.0 {
            let mut u_corr = u;
            u_corr.set_column(2, &(-u.column(2)));
            rot_mat = u_corr * Matrix3::from_diagonal(&Vector3::new(1.0, 1.0, d_sign)) * v_t;
        }
    }
    let rot = UnitQuaternion::from_rotation_matrix(&Rotation3::from_matrix_unchecked(rot_mat));
    let trans = c_dst - rot * c_src;
    Ok(Some(Isometry3::from_parts(Translation3::from(trans), rot)))
}

/// Pose error of the assumed current camera with respect to a desired camera pose.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CameraPoseError {
    /// Forward kinematics `base_se3_tool0` at `q`.
    pub base_se3_tool0: Isometry3<f64>,
    /// Assumed hand-eye transform `tool0_se3_cam`.
    pub assumed_tool0_se3_cam: Isometry3<f64>,
    /// Assumed current camera pose `world_se3_cam`.
    pub assumed_world_se3_cam_now: Isometry3<f64>,
    /// Translation of `cam_se3_cam_goal` (current camera frame, m).
    pub p_err: Vector3<f64>,
    /// Rotation vector of `cam_se3_cam_goal` (current camera frame, rad).
    pub r_err: Vector3<f64>,
}

/// Error `cam_se3_cam_goal` of the assumed camera pose (forward kinematics through the assumed
/// hand-eye transform) with respect to `desired_world_se3_cam`.
#[must_use]
pub fn cartesian_pose_error_cam(
    model: &RobotModel,
    q: &[f64],
    assumed: &AssumedCalibration,
    desired_world_se3_cam: &Isometry3<f64>,
) -> CameraPoseError {
    cartesian_pose_error_frame(
        model,
        q,
        &assumed.inner().eye_in_hand.parent_se3_camera,
        desired_world_se3_cam,
    )
}

/// [`cartesian_pose_error_cam`] for an arbitrary controlled frame rigidly attached to the tool link
/// (`assumed_tool0_se3_frame`): the wrist camera, the tool tip, or anything else. The
/// `*_cam` fields of the result then refer to that frame.
#[must_use]
pub fn cartesian_pose_error_frame(
    model: &RobotModel,
    q: &[f64],
    assumed_tool0_se3_frame: &Isometry3<f64>,
    desired_world_se3_frame: &Isometry3<f64>,
) -> CameraPoseError {
    let base_se3_tool0 = model.tcp_pose(q);
    let assumed_tool0_se3_cam = *assumed_tool0_se3_frame;
    let desired_world_se3_cam = desired_world_se3_frame;
    let assumed_world_se3_cam_now = base_se3_tool0 * assumed_tool0_se3_cam;

    let cam_se3_cam_goal = assumed_world_se3_cam_now.inverse() * desired_world_se3_cam;
    CameraPoseError {
        base_se3_tool0,
        assumed_tool0_se3_cam,
        assumed_world_se3_cam_now,
        p_err: cam_se3_cam_goal.translation.vector,
        r_err: cam_se3_cam_goal.rotation.scaled_axis(),
    }
}

/// Proportional Cartesian law driving the assumed camera pose (forward kinematics through
/// the assumed hand-eye transform) toward `desired_world_se3_cam`.
///
/// Returns the TCP twist in the robot base frame and the remaining position (mm) and
/// orientation (deg) error as seen through the assumed calibration.
#[must_use]
pub fn cartesian_pose_twist(
    model: &RobotModel,
    q: &[f64],
    assumed: &AssumedCalibration,
    desired_world_se3_cam: &Isometry3<f64>,
    gain_pos: f64,
    gain_rot: f64,
) -> ([f64; 6], f64, f64) {
    let CameraPoseError {
        base_se3_tool0,
        assumed_tool0_se3_cam,
        p_err,
        r_err,
        ..
    } = cartesian_pose_error_cam(model, q, assumed, desired_world_se3_cam);

    let pos_err_mm = m_to_mm(p_err.norm());
    let rot_err_deg = r_err.norm().to_degrees();

    let twist_cam = [
        gain_pos * p_err.x,
        gain_pos * p_err.y,
        gain_pos * p_err.z,
        gain_rot * r_err.x,
        gain_rot * r_err.y,
        gain_rot * r_err.z,
    ];
    let tcp_twist =
        camera_twist_to_tcp_base_twist(&base_se3_tool0, &assumed_tool0_se3_cam, &twist_cam);
    (tcp_twist, pos_err_mm, rot_err_deg)
}

#[cfg(test)]
mod tests {
    use etendue_core::calibration::{
        CameraParams, DistortionParams, FxFyCxCy, ProjectionParams, SensorParams,
    };
    use vg_core::{
        CalibrationSet, CalibrationUncertainty, CameraCalibration, CameraId, ObservationStatus,
    };

    use super::*;

    #[test]
    fn estimate_world_se3_object_recovers_elevated_tilted_6dof_from_stereo_depths() {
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
            parent_se3_camera: Isometry3::identity(),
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
        let world_se3_cam = Isometry3::from_parts(
            Translation3::new(0.45, 0.0, 0.40),
            UnitQuaternion::from_axis_angle(&Vector3::x_axis(), std::f64::consts::PI),
        );
        let true_world_se3_obj = Isometry3::from_parts(
            Translation3::new(0.465, -0.012, 0.025),
            UnitQuaternion::from_euler_angles(
                10.0_f64.to_radians(),
                -8.0_f64.to_radians(),
                35.0_f64.to_radians(),
            ),
        );
        let obj_pts = [
            [-0.04, -0.03, 0.0],
            [0.04, -0.03, 0.0],
            [0.04, 0.03, 0.0],
            [-0.04, 0.03, 0.0],
        ];
        let cam_model =
            CalibrationBridge::to_calib_camera(&assumed.inner().eye_in_hand.params).unwrap();
        let cam_se3_obj = world_se3_cam.inverse() * true_world_se3_obj;
        let mut pixels = Vec::new();
        let mut depths = Vec::new();
        for &p in &obj_pts {
            let pc = cam_se3_obj * Point3::from_slice(&p);
            let px = cam_model.project_point(&pc).unwrap();
            pixels.push([px.x, px.y]);
            depths.push(pc.z);
        }
        let n_cam = cam_se3_obj.rotation * Vector3::z();
        let env = ObservationEnvelope {
            seq: 1,
            camera_id: CameraId::EyeInHandLeft,
            capture_time_s: 0.0,
            arrival_time_s: 0.0,
            frame_id: "cam".to_owned(),
            assumed_world_se3_camera_at_capture: world_se3_cam,
            quality: 1.0,
            status: ObservationStatus::Valid,
            timings: Default::default(),
            payload: None,
        };
        let obs = PointSetObservation {
            object_points_m: obj_pts.to_vec(),
            observed_pixels: pixels.clone(),
            goal_pixels: pixels,
            feature_depths_m: Some(depths),
            surface_normal_cam: Some([n_cam.x, n_cam.y, n_cam.z]),
        };
        let recovered = estimate_world_se3_object(&env, &obs, &assumed)
            .unwrap()
            .expect("3D rigid fit");
        let pos_err = (recovered.translation.vector - true_world_se3_obj.translation.vector).norm();
        let rot_err_deg = recovered
            .rotation
            .angle_to(&true_world_se3_obj.rotation)
            .to_degrees();
        assert!(pos_err < 1e-6, "6-DOF pos err {pos_err:.3e} m");
        assert!(rot_err_deg < 1e-4, "6-DOF rot err {rot_err_deg:.3e} deg");
    }
}
