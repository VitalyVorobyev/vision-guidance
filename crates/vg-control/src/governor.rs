//! Corridor-bounded predictive governors (`LIT-009` BoundMPC + `LIT-010` FOV Reference Governor).

use etendue_kinematics::RobotModel;
use nalgebra::{DVector, Point2, Point3};
use serde::{Deserialize, Serialize};
use vg_core::frames::mm_to_m;
use vg_core::{
    AssumedCalibration, CalibrationBridge, ControllerStatus, ObservationEnvelope,
    PointSetObservation, RobotCommand,
};

use crate::error::{Result, check_joints, check_per_joint};
use crate::ibvs::point_interaction_matrix;
use crate::jacobian::{DlsConfig, DlsVelocityResolver, camera_twist_to_tcp_base_twist};

/// Configuration for the planar contour corridor governor [`BoundMpcGovernor`] (`LIT-009`, `F7`).
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(default)]
pub struct BoundMpcConfig {
    /// Slow down near the edge of a corridor around the path, and correct a lasting lateral error
    /// with an integral. Off by default.
    pub enabled: bool,
    /// Half width of the corridor for the lateral error (mm). At least 0.1 mm is used.
    pub corridor_lat_mm: f64,
    /// Half width of the corridor for the yaw error (deg). At least 0.5 deg is used.
    pub corridor_yaw_deg: f64,
    /// How far ahead the lateral error and the yaw error are predicted (s). At least 0.02 s is
    /// used.
    pub horizon_s: f64,
    /// Lowest speed that the governor chooses, as a fraction of the speed without it. Limited to
    /// 0.05 to 1.
    pub min_speed_scale: f64,
    /// Gain on the integral of the lateral error (1/s). The result is added to the lateral error
    /// before `gain_lateral`.
    pub integral_gain: f64,
    /// Largest integral of the lateral error (mm·s).
    pub integral_clamp_mm: f64,
    /// Factor on the lateral error while the governor is on (no unit, 1 = unchanged).
    pub lat_damping_weight: f64,
}

impl Default for BoundMpcConfig {
    fn default() -> Self {
        Self {
            enabled: false,
            corridor_lat_mm: 1.2,
            corridor_yaw_deg: 5.0,
            horizon_s: 0.20,
            min_speed_scale: 0.35,
            integral_gain: 0.5,
            integral_clamp_mm: 1.5,
            lat_damping_weight: 1.0,
        }
    }
}

/// Output of [`BoundMpcGovernor::govern`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BoundMpcOutput {
    /// Governed tangential feed speed (m/s).
    pub v_tangent_m_s: f64,
    /// Effective lateral error including bounded integral action (m).
    pub effective_lat_err_m: f64,
    /// Speed scale factor applied in `[min_speed_scale, 1.0]`.
    pub speed_scale: f64,
}

/// Tangential speed governor: takes the fastest of a fixed list of speed scales whose predicted
/// lateral and yaw errors stay in the corridor, else the slowest. Also applies a bounded integral
/// action on the lateral error.
#[derive(Clone, Debug)]
pub struct BoundMpcGovernor {
    cfg: BoundMpcConfig,
    integral_lat_m_s: f64,
}

impl BoundMpcGovernor {
    /// Construct a new [`BoundMpcGovernor`].
    #[must_use]
    pub const fn new(cfg: BoundMpcConfig) -> Self {
        Self {
            cfg,
            integral_lat_m_s: 0.0,
        }
    }

    /// Reset internal integral state.
    pub fn reset(&mut self) {
        self.integral_lat_m_s = 0.0;
    }

    /// Govern tangential feed speed inside the lateral + yaw corridor and update bounded integral state.
    pub fn govern(
        &mut self,
        dt_s: f64,
        lat_err_m: f64,
        yaw_err_rad: f64,
        curvature_inv_mm: f64,
        v_tangent_nom_m_s: f64,
    ) -> BoundMpcOutput {
        if !self.cfg.enabled {
            return BoundMpcOutput {
                v_tangent_m_s: v_tangent_nom_m_s,
                effective_lat_err_m: lat_err_m,
                speed_scale: 1.0,
            };
        }

        let kappa_m_inv = (curvature_inv_mm * 1000.0).abs();
        let corridor_lat_m = mm_to_m(self.cfg.corridor_lat_mm.max(0.1));
        let corridor_yaw_rad = self.cfg.corridor_yaw_deg.max(0.5).to_radians();
        let horizon = self.cfg.horizon_s.max(0.02);
        let min_scale = self.cfg.min_speed_scale.clamp(0.05, 1.0);

        let candidates = [1.0_f64, 0.85, 0.70, 0.55, 0.40, 0.28, min_scale];
        let mut chosen_scale = min_scale;
        for &s in &candidates {
            let s = s.max(min_scale);
            let v = v_tangent_nom_m_s * s;
            let pred_lat_m = lat_err_m.abs() + 0.5 * v * v * kappa_m_inv * horizon * horizon;
            // Account only for residual yaw lag above omega_ff_world rather than double-counting feedforward.
            let pred_yaw_rad = yaw_err_rad.abs() + 0.25 * v * kappa_m_inv * horizon;
            if pred_lat_m <= corridor_lat_m && pred_yaw_rad <= corridor_yaw_rad {
                chosen_scale = s;
                break;
            }
        }

        // Conditional anti-windup integration: accumulate only strictly inside the corridor, bleed outside.
        let dt = dt_s.clamp(1e-4, 0.2);
        let clamp_m = mm_to_m(self.cfg.integral_clamp_mm.max(0.0));
        if lat_err_m.abs() <= corridor_lat_m {
            self.integral_lat_m_s =
                (self.integral_lat_m_s + lat_err_m * dt).clamp(-clamp_m, clamp_m);
        } else {
            self.integral_lat_m_s *= (1.0 - 2.0 * dt).clamp(0.0, 1.0);
        }

        let effective_lat_err_m = lat_err_m * self.cfg.lat_damping_weight
            + self.cfg.integral_gain * self.integral_lat_m_s;

        BoundMpcOutput {
            v_tangent_m_s: v_tangent_nom_m_s * chosen_scale,
            effective_lat_err_m,
            speed_scale: chosen_scale,
        }
    }
}

/// Configuration for the outer FOV-safe reference governor [`FovReferenceGovernor`] (`LIT-010`).
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(default)]
pub struct FovGovernorConfig {
    /// Change a motion that would take the features out of the image. Off by default.
    pub enabled: bool,
    /// Smallest distance from the features to the border of the image (px).
    pub margin_px: f64,
    /// How far ahead the positions of the features in the image are predicted (s).
    pub horizon_s: f64,
    /// How fast the camera turns the features back to the centre of the image when they come too
    /// near to the border (1/s).
    pub centering_gain: f64,
    /// Speed of the retreat along the optical axis when the features reach the border of the image
    /// (m/s).
    pub retreat_z_gain: f64,
    /// Distance to the features that is assumed when none is measured (m).
    pub fallback_depth_m: f64,
    /// How the motion of the camera becomes joint velocities.
    pub dls: DlsConfig,
}

impl Default for FovGovernorConfig {
    fn default() -> Self {
        Self {
            enabled: false,
            margin_px: 18.0,
            horizon_s: 0.25,
            centering_gain: 0.35,
            retreat_z_gain: 0.12,
            fallback_depth_m: 0.35,
            dls: DlsConfig::default(),
        }
    }
}

/// Outer FOV-safe predictive reference governor wrapping 6-DOF pose-reach laws.
#[derive(Clone, Debug)]
pub struct FovReferenceGovernor {
    cfg: FovGovernorConfig,
    resolver: DlsVelocityResolver,
}

/// Statuses under which the arm is moving on visual feedback. The resolver reports saturation
/// and singularity damping instead of `Tracking`, and those motions need governing too.
const fn is_servoing(status: ControllerStatus) -> bool {
    status.is_following() || matches!(status, ControllerStatus::SingularityGuard)
}

impl FovReferenceGovernor {
    /// Construct a new [`FovReferenceGovernor`].
    #[must_use]
    pub fn new(cfg: FovGovernorConfig) -> Self {
        Self {
            resolver: DlsVelocityResolver::new(cfg.dls),
            cfg,
        }
    }

    /// Inspect `cmd_in` and backtrack / blend centering+retreat motion if predicted feature
    /// pixels over `horizon_s` would breach `margin_px`.
    ///
    /// # Errors
    /// [`crate::ControlError::InvalidInput`] when `q` or the joint velocities of `cmd_in` do not fit
    /// the robot, also when the governor is off or has nothing to do.
    pub fn govern(
        &self,
        model: &RobotModel,
        q: &[f64],
        assumed: &AssumedCalibration,
        latest_obs: Option<&ObservationEnvelope<PointSetObservation>>,
        cmd_in: RobotCommand,
    ) -> Result<RobotCommand> {
        check_joints(model, q)?;
        check_per_joint(model, &cmd_in.joint_vel_rad_s, "joint velocities")?;
        if !self.cfg.enabled || !is_servoing(cmd_in.status) {
            return Ok(cmd_in);
        }
        let Some(env) = latest_obs else {
            return Ok(cmd_in);
        };
        if !env.status.is_usable() {
            return Ok(cmd_in);
        }
        let Some(obs) = env.payload.as_ref() else {
            return Ok(cmd_in);
        };
        self.govern_pixels(
            model,
            q,
            assumed,
            &obs.observed_pixels,
            obs.feature_depths_m.as_deref(),
            cmd_in,
        )
    }

    /// Core of [`Self::govern`] on explicit feature pixels (and optional depths), for laws
    /// whose observation is not a point set (for example a model-based object pose, G7).
    ///
    /// # Errors
    /// As [`Self::govern`].
    pub fn govern_pixels(
        &self,
        model: &RobotModel,
        q: &[f64],
        assumed: &AssumedCalibration,
        observed_pixels: &[[f64; 2]],
        feature_depths_m: Option<&[f64]>,
        cmd_in: RobotCommand,
    ) -> Result<RobotCommand> {
        check_joints(model, q)?;
        check_per_joint(model, &cmd_in.joint_vel_rad_s, "joint velocities")?;
        if !self.cfg.enabled || !is_servoing(cmd_in.status) {
            return Ok(cmd_in);
        }
        if observed_pixels.is_empty() {
            return Ok(cmd_in);
        }
        let Ok(cam_model) = CalibrationBridge::to_calib_camera(&assumed.inner().eye_in_hand.params)
        else {
            return Ok(cmd_in);
        };

        let [w_px, h_px] = assumed.inner().eye_in_hand.resolution;
        let w = f64::from(w_px);
        let h = f64::from(h_px);

        let base_se3_tool0 = model.tcp_pose(q);
        let assumed_tool0_se3_cam = assumed.inner().eye_in_hand.parent_se3_camera;
        let r_b_t = base_se3_tool0.rotation;
        let r_b_c = r_b_t * assumed_tool0_se3_cam.rotation;
        let r_tcp_to_cam_b = r_b_t * assumed_tool0_se3_cam.translation.vector;

        let (_, jac) = model.tcp_jacobian(q);
        let q_dot = DVector::from_column_slice(&cmd_in.joint_vel_rad_s);
        let tcp_twist_b = jac * q_dot;
        let v_tcp_b = nalgebra::Vector3::new(tcp_twist_b[0], tcp_twist_b[1], tcp_twist_b[2]);
        let w_b = nalgebra::Vector3::new(tcp_twist_b[3], tcp_twist_b[4], tcp_twist_b[5]);
        let w_cam = r_b_c.inverse() * w_b;
        let v_cam = r_b_c.inverse() * (v_tcp_b + w_b.cross(&r_tcp_to_cam_b));
        let twist_nom =
            nalgebra::Vector6::new(v_cam.x, v_cam.y, v_cam.z, w_cam.x, w_cam.y, w_cam.z);

        let n = observed_pixels.len();
        let depths = feature_depths_m;
        let mut jac_features = Vec::with_capacity(n);
        let mut cur_margin = f64::INFINITY;
        let mut mean_x = 0.0_f64;
        let mut mean_y = 0.0_f64;

        for (i, &[u, v]) in observed_pixels.iter().enumerate() {
            let m = u.min(w - u).min(v.min(h - v));
            cur_margin = cur_margin.min(m);
            let ray = cam_model.backproject_pixel(&Point2::new(u, v));
            let (x, y) = (
                ray.direction.x / ray.direction.z,
                ray.direction.y / ray.direction.z,
            );
            mean_x += x;
            mean_y += y;
            let depth = depths
                .and_then(|d| d.get(i).copied())
                .unwrap_or(self.cfg.fallback_depth_m);
            jac_features.push((x, y, point_interaction_matrix(x, y, depth)));
        }
        mean_x /= n as f64;
        mean_y /= n as f64;

        let predict_margin = |twist: &nalgebra::Vector6<f64>| -> f64 {
            let mut min_m = f64::INFINITY;
            for &(x, y, l_pt) in &jac_features {
                let s_dot = l_pt * twist;
                let xp = x + s_dot[0] * self.cfg.horizon_s;
                let yp = y + s_dot[1] * self.cfg.horizon_s;
                if let Some(px) = cam_model.project_point(&Point3::new(xp, yp, 1.0)) {
                    let m = px.x.min(w - px.x).min(px.y.min(h - px.y));
                    min_m = min_m.min(m);
                } else {
                    return -f64::INFINITY;
                }
            }
            min_m
        };

        let nom_pred_margin = predict_margin(&twist_nom);
        if nom_pred_margin >= self.cfg.margin_px && cur_margin >= self.cfg.margin_px {
            return Ok(cmd_in);
        }

        // Construct centering + slight `-Z` retreat camera twist to keep features inside the FOV.
        let severity = ((self.cfg.margin_px - nom_pred_margin.min(cur_margin))
            / self.cfg.margin_px.max(1.0))
        .clamp(0.0, 1.5);
        let c_gain = self.cfg.centering_gain * severity;
        let twist_center = nalgebra::Vector6::new(
            c_gain * mean_x * self.cfg.fallback_depth_m,
            c_gain * mean_y * self.cfg.fallback_depth_m,
            -self.cfg.retreat_z_gain * severity,
            -c_gain * mean_y * 0.5,
            c_gain * mean_x * 0.5,
            0.0,
        );

        let betas = [1.0_f64, 0.75, 0.50, 0.25, 0.10, 0.0];
        let mut best_twist = twist_center;
        let mut best_margin = predict_margin(&twist_center);
        for beta in betas {
            let blend = ((1.0 - beta) + severity).clamp(0.0, 1.0);
            let candidate = twist_nom * beta + twist_center * blend;
            let pm = predict_margin(&candidate);
            if pm >= self.cfg.margin_px {
                best_twist = candidate;
                break;
            }
            if pm > best_margin {
                best_margin = pm;
                best_twist = candidate;
            }
        }

        let twist_arr = [
            best_twist[0],
            best_twist[1],
            best_twist[2],
            best_twist[3],
            best_twist[4],
            best_twist[5],
        ];
        let tcp_twist =
            camera_twist_to_tcp_base_twist(&base_se3_tool0, &assumed_tool0_se3_cam, &twist_arr);
        self.resolver
            .resolve(model, q, tcp_twist, cmd_in.status, cmd_in.reason)
    }
}

#[cfg(test)]
mod tests {
    use etendue_core::calibration::{
        CameraParams, DistortionParams, FxFyCxCy, ProjectionParams, SensorParams,
    };
    use nalgebra::Isometry3;
    use vg_core::{
        CalibrationSet, CalibrationUncertainty, CameraCalibration, CameraId, ObservationStatus,
    };

    use super::*;

    #[test]
    fn bound_mpc_slows_at_sharp_curvature_and_clamps_integral() {
        let mut gov = BoundMpcGovernor::new(BoundMpcConfig {
            enabled: true,
            corridor_lat_mm: 1.5,
            corridor_yaw_deg: 6.0,
            horizon_s: 0.25,
            min_speed_scale: 0.2,
            integral_gain: 0.5,
            integral_clamp_mm: 2.0,
            lat_damping_weight: 1.2,
        });

        let straight = gov.govern(0.01, 0.0, 0.0, 0.0, 0.05);
        assert!((straight.speed_scale - 1.0).abs() < 1e-12);

        // Sharp R=5 mm corner (`kappa = 0.2 mm^-1 = 200 m^-1`): must throttle speed cleanly.
        let corner = gov.govern(0.01, 0.001, 0.08, 0.2, 0.05);
        assert!(
            corner.speed_scale < 0.7,
            "expected throttle, got {}",
            corner.speed_scale
        );

        // Many steps of bias inside corridor must clamp integral cleanly.
        for _ in 0..500 {
            let _ = gov.govern(0.05, 0.001, 0.0, 0.0, 0.05);
        }
        assert!(gov.integral_lat_m_s <= mm_to_m(2.0) + 1e-12);
    }

    /// A feature near the right image border and a command that pushes it further out.
    #[allow(clippy::type_complexity)]
    fn edge_case() -> (
        RobotModel,
        [f64; 6],
        AssumedCalibration,
        ObservationEnvelope<PointSetObservation>,
        RobotCommand,
        FovReferenceGovernor,
    ) {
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

        // Feature near right edge (u=310 out of 320), nominal twist pushing it further right.
        let resolver = DlsVelocityResolver::new(DlsConfig::default());
        let base_se3_tool0 = robot.tcp_pose(&q);
        let tcp_twist = camera_twist_to_tcp_base_twist(
            &base_se3_tool0,
            &assumed.inner().eye_in_hand.parent_se3_camera,
            &[-0.12, 0.0, 0.0, 0.0, 0.0, 0.0],
        );
        let cmd_in = resolver
            .resolve(&robot, &q, tcp_twist, ControllerStatus::Tracking, None)
            .unwrap();

        let env = ObservationEnvelope {
            seq: 1,
            camera_id: CameraId::EyeInHandLeft,
            capture_time_s: 0.0,
            arrival_time_s: 0.0,
            frame_id: "cam".to_owned(),
            assumed_world_se3_camera_at_capture: Isometry3::identity(),
            quality: 1.0,
            status: ObservationStatus::Valid,
            timings: Default::default(),
            payload: Some(PointSetObservation {
                object_points_m: vec![[0.0; 3]],
                observed_pixels: vec![[310.0, 120.0]],
                goal_pixels: vec![[160.0, 120.0]],
                feature_depths_m: Some(vec![0.35]),
                surface_normal_cam: None,
            }),
        };

        let gov = FovReferenceGovernor::new(FovGovernorConfig {
            enabled: true,
            margin_px: 20.0,
            horizon_s: 0.25,
            ..FovGovernorConfig::default()
        });
        (robot, q, assumed, env, cmd_in, gov)
    }

    #[test]
    fn fov_governor_backtracks_velocity_approaching_border() {
        let (robot, q, assumed, env, cmd_in, gov) = edge_case();
        let governed = gov
            .govern(&robot, &q, &assumed, Some(&env), cmd_in.clone())
            .unwrap();
        assert_ne!(governed.joint_vel_rad_s, cmd_in.joint_vel_rad_s);
    }

    #[test]
    fn saturated_and_singular_commands_are_governed_too() {
        let (robot, q, assumed, env, cmd_in, gov) = edge_case();
        for status in [
            ControllerStatus::LimitSaturated,
            ControllerStatus::SingularityGuard,
        ] {
            let cmd = RobotCommand {
                status,
                ..cmd_in.clone()
            };
            let governed = gov
                .govern(&robot, &q, &assumed, Some(&env), cmd.clone())
                .unwrap();
            assert_ne!(governed.joint_vel_rad_s, cmd.joint_vel_rad_s, "{status:?}");
        }
        let held = DlsVelocityResolver::zero_command(q.len(), ControllerStatus::Hold, "lost");
        let governed = gov.govern(&robot, &q, &assumed, Some(&env), held).unwrap();
        assert!(governed.joint_vel_rad_s.iter().all(|v| *v == 0.0));
    }
}
