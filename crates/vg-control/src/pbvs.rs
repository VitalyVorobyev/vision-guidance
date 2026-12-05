//! Position-Based Visual Servoing (PBVS) baseline using `vision-metrology` planar
//! backprojection + rigid pose fitting and exposure-time pose association.

use etendue_kinematics::RobotModel;
use nalgebra::{Isometry3, Translation3, UnitQuaternion, Vector3};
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
use crate::safety::{SafetyConfig, SafetyMonitor};

/// Tuning parameters for [`PbvsController`].
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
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
    safety: SafetyMonitor,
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
        let dof = model.dof();
        if let Err((status, reason)) = self.safety.check(t_sim, latest_obs) {
            return Ok(DlsVelocityResolver::zero_command(dof, status, reason));
        }
        let env = latest_obs.expect("safety verified payload exists");
        let obs = env.payload.as_ref().expect("safety verified payload");

        if obs.object_points_m.len() < 3 || obs.observed_pixels.len() != obs.object_points_m.len() {
            return Ok(DlsVelocityResolver::zero_command(
                dof,
                ControllerStatus::Hold,
                "insufficient point correspondences for PBVS",
            ));
        }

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

/// Estimate the planar target pose `world_se3_object` (in the *assumed* world frame) from a
/// point-set observation.
///
/// The observed pixels are back-projected onto the assumed worktable plane through the
/// assumed camera pose at exposure time (`env.assumed_world_se3_camera_at_capture`), and a
/// planar rigid transform is fitted to the known object-frame points. Returns `Ok(None)`
/// when fewer than three points intersect the plane. Shared by [`PbvsController`], the
/// look-then-move law and the target pose filter so that all of them reconstruct the pose
/// identically.
pub fn estimate_world_se3_object(
    env: &ObservationEnvelope<PointSetObservation>,
    obs: &PointSetObservation,
    assumed: &AssumedCalibration,
) -> Result<Option<Isometry3<f64>>> {
    // Backproject observed pixels onto the assumed worktable using exposure-time assumed camera pose.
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
    let base_se3_tool0 = model.tcp_pose(q);
    let assumed_tool0_se3_cam = assumed.inner().eye_in_hand.parent_se3_camera;
    let assumed_world_se3_cam_now = base_se3_tool0 * assumed_tool0_se3_cam;

    let cam_se3_cam_goal = assumed_world_se3_cam_now.inverse() * desired_world_se3_cam;
    let p_err = cam_se3_cam_goal.translation.vector;
    let r_err = cam_se3_cam_goal.rotation.scaled_axis();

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
