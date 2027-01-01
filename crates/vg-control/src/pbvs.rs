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

use crate::error::{Result, check_joints};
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
        assumed.wrist_camera()?;
        check_table(latest_obs.and_then(|env| env.payload.as_ref()), assumed)?;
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
                "no part pose: ray-plane intersection failed, a pixel or measured depth is invalid, or the normal of the part contradicts its points",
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

/// Smallest depth of a feature that counts as a measurement (m). A wrist camera keeps a greater
/// distance from the part, so a smaller value is an error.
const MIN_DEPTH_M: f64 = 0.02;

/// Whether the points, the pixels and the camera pose of a frame are finite. Of these one wrong number
/// makes the whole pose wrong.
fn is_finite(env: &ObservationEnvelope<PointSetObservation>, obs: &PointSetObservation) -> bool {
    let camera = &env.assumed_world_se3_camera_at_capture;
    obs.object_points_m.iter().flatten().all(|v| v.is_finite())
        && obs.observed_pixels.iter().flatten().all(|v| v.is_finite())
        && camera.translation.vector.iter().all(|v| v.is_finite())
        && camera.rotation.coords.iter().all(|v| v.is_finite())
}

/// Whether the measured normal of the face, if there is one, lies within 90 degrees of
/// `normal_world`, the normal of the face in the estimated pose. A normal that is not a number
/// confirms nothing.
fn normal_agrees(
    env: &ObservationEnvelope<PointSetObservation>,
    obs: &PointSetObservation,
    normal_world: &Vector3<f64>,
) -> bool {
    obs.surface_normal_cam.is_none_or(|n_cam| {
        let measured =
            env.assumed_world_se3_camera_at_capture.rotation * Vector3::from_row_slice(&n_cam);
        normal_world.dot(&measured) > 0.0
    })
}

/// A table, if the pose of the part in `obs` rests on one because it has no measured depths.
///
/// Checked before the frame counts as used and before the safety monitor holds after an error, so
/// that every step names the missing table and not only the first one.
pub(crate) fn check_table(
    obs: Option<&PointSetObservation>,
    assumed: &AssumedCalibration,
) -> Result<()> {
    if obs.is_some_and(|obs| obs.feature_depths_m.is_none()) {
        assumed.world_se3_table()?;
    }
    Ok(())
}

/// Estimate the target pose `world_se3_object` (in the *assumed* world frame) from a
/// point-set observation.
///
/// When `obs.feature_depths_m` is provided (calibrated stereo metrology), each pixel ray is
/// lifted to its measured 3D depth and fitted by 6-DOF Kabsch SVD without any `z_table = 0`
/// assumption. Otherwise, observed pixels are back-projected onto the assumed worktable plane
/// through the assumed camera pose at exposure time (`env.assumed_world_se3_camera_at_capture`).
///
/// Returns `None` when there is no pose: a point, a pixel or the camera pose is not finite, fewer
/// than three rays meet the plane, the depths are not
/// one valid number above 20 mm for each point, or the measured `surface_normal_cam` is turned by
/// more than 90 degrees from the normal of the estimated pose.
/// Shared by [`PbvsController`], the look-then-move law, and the target pose filter.
pub fn estimate_world_se3_object(
    env: &ObservationEnvelope<PointSetObservation>,
    obs: &PointSetObservation,
    assumed: &AssumedCalibration,
) -> Result<Option<Isometry3<f64>>> {
    if !is_finite(env, obs) {
        return Ok(None);
    }
    if let Some(depths_m) = obs.feature_depths_m.as_ref() {
        // The table is no substitute for a wrong depth: the caller says that the part was measured.
        let valid = depths_m.len() == obs.object_points_m.len()
            && depths_m.len() == obs.observed_pixels.len()
            && depths_m.len() >= 3
            && depths_m.iter().all(|z| z.is_finite() && *z > MIN_DEPTH_M);
        if !valid {
            return Ok(None);
        }
        return estimate_world_se3_object_3d(env, obs, depths_m, assumed);
    }

    // Without depths: backproject the observed pixels onto the assumed worktable.
    let vm_cam = CalibrationBridge::to_vm_camera(&assumed.wrist_camera()?.params)?;
    let vm_pose = CalibrationBridge::world_poses_to_vm_pose3(
        &env.assumed_world_se3_camera_at_capture,
        assumed.world_se3_table()?,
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

    let world_se3_obj = assumed.world_se3_table()? * table_se3_obj;
    let agrees = normal_agrees(env, obs, &(world_se3_obj.rotation * Vector3::z()));
    Ok(agrees.then_some(world_se3_obj))
}

/// Full 6-DOF Kabsch SE(3) registration from pixel rays lifted by measured `feature_depths_m`.
fn estimate_world_se3_object_3d(
    env: &ObservationEnvelope<PointSetObservation>,
    obs: &PointSetObservation,
    depths_m: &[f64],
    assumed: &AssumedCalibration,
) -> Result<Option<Isometry3<f64>>> {
    let cam = CalibrationBridge::to_calib_camera(&assumed.wrist_camera()?.params)?;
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
    let rot_mat = u * Matrix3::from_diagonal(&Vector3::new(1.0, 1.0, d_sign)) * v_t;
    // Coplanar points fix one proper rotation, and with it the side of the face that the camera sees.
    // If the measured normal points to the other side, only a reflection would agree with both, so
    // the points or the normal are wrong and there is no pose.
    if !normal_agrees(env, obs, &(rot_mat * Vector3::z())) {
        return Ok(None);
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
///
/// # Errors
/// [`crate::ControlError::InvalidInput`] when `q` does not fit the robot.
pub fn cartesian_pose_error_cam(
    model: &RobotModel,
    q: &[f64],
    assumed: &AssumedCalibration,
    desired_world_se3_cam: &Isometry3<f64>,
) -> Result<CameraPoseError> {
    cartesian_pose_error_frame(
        model,
        q,
        &assumed.wrist_camera()?.parent_se3_camera,
        desired_world_se3_cam,
    )
}

/// [`cartesian_pose_error_cam`] for an arbitrary controlled frame rigidly attached to the tool link
/// (`assumed_tool0_se3_frame`): the wrist camera, the tool tip, or anything else. The
/// `*_cam` fields of the result then refer to that frame.
///
/// # Errors
/// [`crate::ControlError::InvalidInput`] when `q` does not fit the robot.
pub fn cartesian_pose_error_frame(
    model: &RobotModel,
    q: &[f64],
    assumed_tool0_se3_frame: &Isometry3<f64>,
    desired_world_se3_frame: &Isometry3<f64>,
) -> Result<CameraPoseError> {
    check_joints(model, q)?;
    let base_se3_tool0 = model.tcp_pose(q);
    let assumed_tool0_se3_cam = *assumed_tool0_se3_frame;
    let desired_world_se3_cam = desired_world_se3_frame;
    let assumed_world_se3_cam_now = base_se3_tool0 * assumed_tool0_se3_cam;

    let cam_se3_cam_goal = assumed_world_se3_cam_now.inverse() * desired_world_se3_cam;
    Ok(CameraPoseError {
        base_se3_tool0,
        assumed_tool0_se3_cam,
        assumed_world_se3_cam_now,
        p_err: cam_se3_cam_goal.translation.vector,
        r_err: cam_se3_cam_goal.rotation.scaled_axis(),
    })
}

/// Proportional Cartesian law driving the assumed camera pose (forward kinematics through
/// the assumed hand-eye transform) toward `desired_world_se3_cam`.
///
/// Returns the TCP twist in the robot base frame and the remaining position (mm) and
/// orientation (deg) error as seen through the assumed calibration.
///
/// # Errors
/// [`crate::ControlError::InvalidInput`] when `q` does not fit the robot.
pub fn cartesian_pose_twist(
    model: &RobotModel,
    q: &[f64],
    assumed: &AssumedCalibration,
    desired_world_se3_cam: &Isometry3<f64>,
    gain_pos: f64,
    gain_rot: f64,
) -> Result<([f64; 6], f64, f64)> {
    let CameraPoseError {
        base_se3_tool0,
        assumed_tool0_se3_cam,
        p_err,
        r_err,
        ..
    } = cartesian_pose_error_cam(model, q, assumed, desired_world_se3_cam)?;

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
    Ok((tcp_twist, pos_err_mm, rot_err_deg))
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

    /// Four corners of a tilted part 25 mm above the table, as a stereo pair reports them: the true
    /// pose of the part, and an observation with the measured depths (m) and the normal of the face.
    fn tilted_part() -> (
        AssumedCalibration,
        Isometry3<f64>,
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
            parent_se3_camera: Isometry3::identity(),
        };
        let assumed = AssumedCalibration::new(
            CalibrationSet::new("test", CalibrationUncertainty::default())
                .with_wrist_camera(cam_cal)
                .with_table(Isometry3::identity()),
        );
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
            CalibrationBridge::to_calib_camera(&assumed.wrist_camera().unwrap().params).unwrap();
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
            camera_id: CameraId::EyeInHand,
            capture_time_s: 0.0,
            arrival_time_s: 0.0,
            frame_id: "cam".to_owned(),
            assumed_world_se3_camera_at_capture: world_se3_cam,
            quality: 1.0,
            status: ObservationStatus::Valid,
            timings: Default::default(),
            payload: Some(PointSetObservation {
                object_points_m: obj_pts.to_vec(),
                observed_pixels: pixels.clone(),
                goal_pixels: pixels,
                feature_depths_m: Some(depths),
                surface_normal_cam: Some([n_cam.x, n_cam.y, n_cam.z]),
            }),
        };
        (assumed, true_world_se3_obj, env)
    }

    #[test]
    fn estimate_world_se3_object_recovers_elevated_tilted_6dof_from_stereo_depths() {
        let (assumed, true_world_se3_obj, env) = tilted_part();
        let recovered = estimate_world_se3_object(&env, env.payload.as_ref().unwrap(), &assumed)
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
    /// The corners are coplanar, so exactly one rotation brings them onto the measured points, and it
    /// turns the face of the part to the camera. Two inputs contradict that: a normal that points away
    /// from the camera, and the corners of the mirrored part (x and -x swapped), which fit only with
    /// the face turned away. No pose agrees with all of the data, so there is none to return.
    #[test]
    fn a_normal_that_no_rotation_agrees_with_gives_no_pose() {
        let (assumed, _, env) = tilted_part();
        let mut turned_normal = env.payload.clone().unwrap();
        turned_normal.surface_normal_cam = turned_normal.surface_normal_cam.map(|n| n.map(|v| -v));
        let mut mirrored_part = env.payload.clone().unwrap();
        for p in &mut mirrored_part.object_points_m {
            p[0] = -p[0];
        }
        let mut unknown_normal = env.payload.clone().unwrap();
        unknown_normal.surface_normal_cam = Some([f64::NAN; 3]);
        for (what, obs) in [
            ("turned normal", turned_normal),
            ("mirrored part", mirrored_part),
            ("normal that is not a number", unknown_normal),
        ] {
            let pose = estimate_world_se3_object(&env, &obs, &assumed).unwrap();
            // The distance (mm) between each measured corner and the corner of the returned pose.
            let miss_mm = pose.map(|world_se3_obj| {
                let cam =
                    CalibrationBridge::to_calib_camera(&assumed.wrist_camera().unwrap().params)
                        .unwrap();
                let depths = obs.feature_depths_m.as_ref().unwrap();
                (obs.object_points_m.iter().zip(&obs.observed_pixels))
                    .zip(depths)
                    .map(|((p, px), z)| {
                        let d = cam.backproject_pixel(&Point2::new(px[0], px[1])).direction;
                        let seen =
                            env.assumed_world_se3_camera_at_capture * Point3::from(d / d.z * *z);
                        m_to_mm((world_se3_obj * Point3::from_slice(p) - seen).norm())
                    })
                    .fold(0.0, f64::max)
            });
            assert!(
                pose.is_none(),
                "{what}: a pose that misses by {miss_mm:?} mm"
            );
        }
    }

    /// Without a pose the arm holds, and a hold that lasts becomes a stop.
    #[test]
    fn a_contradicted_normal_holds_the_arm_and_then_stops_it() {
        let model = crate::jacobian::tests::ur5e_model();
        let (assumed, _, mut env) = tilted_part();
        let obs = env.payload.as_mut().unwrap();
        obs.surface_normal_cam = obs.surface_normal_cam.map(|n| n.map(|v| -v));
        let cfg = PbvsConfig::default();
        let mut law = PbvsController::new(cfg, Isometry3::translation(0.0, 0.0, 0.35));
        let q = [0.1, -1.5, 1.5, -1.5, -1.5, 0.2];
        let mut status_at = |t_sim: f64| {
            env.seq += 1;
            env.capture_time_s = t_sim;
            let cmd = law.step(t_sim, &model, &q, &assumed, Some(&env)).unwrap();
            assert!(cmd.joint_vel_rad_s.iter().all(|v| *v == 0.0), "{cmd:?}");
            if t_sim == 0.0 {
                let reason = cmd.reason.unwrap();
                assert!(reason.contains("normal of the part"), "{reason}");
            }
            cmd.status
        };
        assert_eq!(status_at(0.0), ControllerStatus::Hold);
        let steps = (cfg.safety.max_dropout_s / 0.01).ceil() as usize + 1;
        let last = (1..=steps).map(|i| status_at(i as f64 * 0.01)).last();
        assert_eq!(last, Some(ControllerStatus::Stopped));
    }

    /// One wrong depth of four, or one too few. The table plane is no substitute: the part lies 25 mm
    /// above it and is tilted, and the plane cannot contradict a turned normal. So there is no pose,
    /// whatever the normal says, and the arm holds.
    #[test]
    fn an_invalid_depth_gives_no_pose() {
        let model = crate::jacobian::tests::ur5e_model();
        let (assumed, _, good) = tilted_part();
        let q = [0.1, -1.5, 1.5, -1.5, -1.5, 0.2];
        let wrong = [
            Some(f64::NAN),
            Some(0.0),
            Some(-0.4),
            Some(f64::INFINITY),
            None,
        ];
        for (depth_m, side) in wrong.into_iter().flat_map(|d| [(d, 1.0), (d, -1.0)]) {
            let mut env = good.clone();
            let obs = env.payload.as_mut().unwrap();
            let depths = obs.feature_depths_m.as_mut().unwrap();
            match depth_m {
                Some(z) => depths[2] = z,
                None => drop(depths.pop()),
            }
            obs.surface_normal_cam = obs.surface_normal_cam.map(|n| n.map(|v| v * side));
            let what = format!("depth {depth_m:?} m, normal times {side}");
            let mut law = PbvsController::new(
                PbvsConfig::default(),
                Isometry3::translation(0.0, 0.0, 0.35),
            );
            let cmd = law.step(0.0, &model, &q, &assumed, Some(&env)).unwrap();
            assert_eq!(cmd.status, ControllerStatus::Hold, "{what}: {cmd:?}");
            assert!(cmd.reason.unwrap().contains("depth"), "{what}");
            let pose = estimate_world_se3_object(&env, env.payload.as_ref().unwrap(), &assumed);
            assert_eq!(pose.unwrap(), None, "{what}");
        }
    }

    /// Without depths the part is taken to lie on the table. A measured normal is compared with that
    /// pose too: the one of the face (13 degrees off the table normal) agrees, a turned one does not.
    #[test]
    fn a_normal_without_depths_is_compared_with_the_table() {
        let (assumed, _, env) = tilted_part();
        let mut obs = env.payload.clone().unwrap();
        obs.feature_depths_m = None;
        let pose =
            |obs: &PointSetObservation| estimate_world_se3_object(&env, obs, &assumed).unwrap();
        let agreed = pose(&obs);
        assert!(agreed.is_some());
        for side in [-1.0, f64::NAN] {
            let mut turned = obs.clone();
            turned.surface_normal_cam = obs.surface_normal_cam.map(|n| n.map(|v| v * side));
            assert_eq!(pose(&turned), None, "normal times {side}");
        }
        obs.surface_normal_cam = None;
        assert_eq!(pose(&obs), agreed);
    }
}
