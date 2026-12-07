//! Online Composite Jacobian Adaptive IBVS (`LIT-008`).
//!
//! Learns a right-multiplicative `6 x 6` camera-twist calibration correction `M_cal`
//! (`L_hat(s) = L_ana(s) * M_cal`) from sequential image-coordinate changes
//! `dx_obs = L_mid^+ ds` and assumed camera increments `dx` under persistent excitation,
//! guarded by SO(3)/SE(3) positive-orientation determinant checks.

use etendue_kinematics::RobotModel;
use nalgebra::{DMatrix, DVector, Isometry3, Matrix6, Point2, Vector6};
use serde::{Deserialize, Serialize};
use vg_core::{
    AssumedCalibration, CalibrationBridge, ControllerStatus, ObservationEnvelope,
    PointSetObservation, RobotCommand,
};

use crate::error::{ControlError, Result};
use crate::guidance::{GuidanceLaw, GuidanceLawKind};
use crate::ibvs::point_interaction_matrix;
use crate::jacobian::{DlsConfig, DlsVelocityResolver, camera_twist_to_tcp_base_twist};
use crate::safety::{SafetyConfig, SafetyMonitor};

/// Configuration for [`AdaptiveIbvsController`] (`LIT-008`).
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct AdaptiveIbvsConfig {
    /// Enable the online composite Jacobian adaptive IBVS controller (opt-in; default `false`).
    pub enabled: bool,
    /// Proportional visual servo gain (1/s).
    pub gain: f64,
    /// Fallback target depth used when online feature depths are absent (m).
    pub assumed_depth_m: f64,
    /// Damping added to `L^T L + mu^2 I` before inversion.
    pub interaction_damping: f64,
    /// Pixel RMS threshold for `Converged` status (px).
    pub converge_pixel_rms: f64,
    /// EMA smoothing factor on normalized image coordinates used for finite differences.
    pub feature_ema_alpha: f64,
    /// Broyden step size in `[0, 1]`.
    pub adaptation_rate: f64,
    /// Anchor pull factor keeping `M_cal` gently regularized toward `I_6`.
    pub anchor_pull: f64,
    /// Minimum SE(3) camera displacement norm between frames to trigger an adaptation update.
    pub min_excitation_norm: f64,
    /// Regularization term added to `||dx||^2` in Broyden denominator.
    pub broyden_reg: f64,
    /// Maximum allowed Frobenius norm of `M_cal - I_6`.
    pub max_delta_norm: f64,
    /// Loss-of-tracking safety monitor parameters.
    pub safety: SafetyConfig,
    /// DLS joint velocity resolution config.
    pub dls: DlsConfig,
}

impl Default for AdaptiveIbvsConfig {
    fn default() -> Self {
        Self {
            enabled: false,
            gain: 1.2,
            assumed_depth_m: 0.40,
            interaction_damping: 0.05,
            converge_pixel_rms: 1.0,
            feature_ema_alpha: 0.90,
            adaptation_rate: 0.45,
            anchor_pull: 0.0,
            min_excitation_norm: 1e-4,
            broyden_reg: 1e-4,
            max_delta_norm: 4.0,
            safety: SafetyConfig::default(),
            dls: DlsConfig::default(),
        }
    }
}

/// Online composite Jacobian adaptive IBVS controller (`L_hat(s) = L_ana(s) * M_cal`).
#[derive(Clone, Debug)]
pub struct AdaptiveIbvsController {
    cfg: AdaptiveIbvsConfig,
    resolver: DlsVelocityResolver,
    safety: SafetyMonitor,
    m_cal: Matrix6<f64>,
    prev_obs_seq: Option<u64>,
    prev_s: Option<DVector<f64>>,
    prev_cam_pose: Option<Isometry3<f64>>,
    update_count: usize,
}

impl AdaptiveIbvsController {
    /// Construct a new composite Jacobian adaptive IBVS controller.
    #[must_use]
    pub fn new(cfg: AdaptiveIbvsConfig) -> Self {
        Self {
            resolver: DlsVelocityResolver::new(cfg.dls),
            safety: SafetyMonitor::new(cfg.safety),
            m_cal: Matrix6::identity(),
            prev_obs_seq: None,
            prev_s: None,
            prev_cam_pose: None,
            update_count: 0,
            cfg,
        }
    }

    /// Current learned `6 x 6` right-multiplicative camera-twist correction `M_cal`.
    #[must_use]
    pub const fn calibration_matrix(&self) -> &Matrix6<f64> {
        &self.m_cal
    }

    /// Number of Broyden updates accepted under persistent excitation.
    #[must_use]
    pub const fn update_count(&self) -> usize {
        self.update_count
    }

    /// Compute joint velocity command from the latest [`PointSetObservation`].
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
        if n == 0 || obs.goal_pixels.len() != n {
            return Err(ControlError::InvalidInput(format!(
                "Adaptive IBVS requires matching non-empty observed/goal point sets ({} vs {})",
                n,
                obs.goal_pixels.len()
            )));
        }
        let depths_m = match obs.feature_depths_m.as_ref() {
            Some(d) if d.len() == n => Some(d.as_slice()),
            Some(d) => {
                return Err(ControlError::InvalidInput(format!(
                    "Adaptive IBVS feature_depths_m length {} does not match {} features",
                    d.len(),
                    n
                )));
            }
            None => None,
        };

        let cam_model = CalibrationBridge::to_calib_camera(&assumed.inner().eye_in_hand.params)
            .map_err(|e| ControlError::InvalidInput(e.to_string()))?;

        let mut l_ana = DMatrix::<f64>::zeros(2 * n, 6);
        let mut s_raw = DVector::<f64>::zeros(2 * n);
        let mut err_raw = DVector::<f64>::zeros(2 * n);
        let mut px_sq_sum = 0.0_f64;

        for (i, (&[u, v], &[ug, vg])) in
            obs.observed_pixels.iter().zip(&obs.goal_pixels).enumerate()
        {
            px_sq_sum += (u - ug).powi(2) + (v - vg).powi(2);
            let ray_cur = cam_model.backproject_pixel(&Point2::new(u, v));
            let ray_goal = cam_model.backproject_pixel(&Point2::new(ug, vg));
            let (x, y) = (
                ray_cur.direction.x / ray_cur.direction.z,
                ray_cur.direction.y / ray_cur.direction.z,
            );
            let (xg, yg) = (
                ray_goal.direction.x / ray_goal.direction.z,
                ray_goal.direction.y / ray_goal.direction.z,
            );

            let depth_m = depths_m.map_or(self.cfg.assumed_depth_m, |d| d[i]);
            let l_pt = point_interaction_matrix(x, y, depth_m);
            for r in 0..2 {
                for c in 0..6 {
                    l_ana[(2 * i + r, c)] = l_pt[(r, c)];
                }
            }
            s_raw[2 * i] = x;
            s_raw[2 * i + 1] = y;
            err_raw[2 * i] = x - xg;
            err_raw[2 * i + 1] = y - yg;
        }

        let cam_pose_cap = env.assumed_world_se3_camera_at_capture;
        let alpha = self.cfg.feature_ema_alpha.clamp(0.05, 1.0);

        let needs_reset = self.prev_s.as_ref().is_none_or(|p| p.len() != 2 * n);
        if needs_reset {
            self.m_cal = Matrix6::identity();
            self.prev_s = Some(s_raw.clone());
            self.prev_cam_pose = Some(cam_pose_cap);
            self.prev_obs_seq = Some(env.seq);
        } else if self.prev_obs_seq != Some(env.seq) {
            if let (Some(prev_s), Some(prev_pose)) =
                (self.prev_s.as_ref(), self.prev_cam_pose.as_ref())
            {
                let s_filt = &s_raw * alpha + prev_s * (1.0 - alpha);
                let ds = &s_filt - prev_s;
                let s_mid = (&s_filt + prev_s) * 0.5;
                let mut l_mid = DMatrix::<f64>::zeros(2 * n, 6);
                for i in 0..n {
                    let depth_m = depths_m.map_or(self.cfg.assumed_depth_m, |d| d[i]);
                    let l_pt = point_interaction_matrix(s_mid[2 * i], s_mid[2 * i + 1], depth_m);
                    for r in 0..2 {
                        for c in 0..6 {
                            l_mid[(2 * i + r, c)] = l_pt[(r, c)];
                        }
                    }
                }
                let mu_id_sq = 0.02_f64 * 0.02_f64;
                let ltl_mid =
                    l_mid.transpose() * &l_mid + DMatrix::<f64>::identity(6, 6) * mu_id_sq;
                let rhs_mid = l_mid.transpose() * &ds;
                let dx_obs_dyn = ltl_mid
                    .lu()
                    .solve(&rhs_mid)
                    .unwrap_or_else(|| DVector::zeros(6));
                let dx_obs = Vector6::from_iterator(dx_obs_dyn.iter().copied());

                let rel = prev_pose.inverse() * cam_pose_cap;
                let t = rel.translation.vector;
                let r = rel.rotation.scaled_axis();
                let dx = Vector6::new(t.x, t.y, t.z, r.x, r.y, r.z);
                let dx_norm = dx.norm();
                let dx_obs_norm = dx_obs.norm();
                if dx_norm > self.cfg.min_excitation_norm && dx_norm < 0.25 && dx_obs_norm < 0.25 {
                    let mut err_x = dx_obs - self.m_cal * dx;
                    let err_norm = err_x.norm();
                    if err_norm > 0.06 {
                        err_x *= 0.06 / err_norm;
                    }
                    let denom = dx.norm_squared() + self.cfg.broyden_reg.max(1e-12);
                    let step = self.cfg.adaptation_rate / denom;
                    let pull = self.cfg.anchor_pull.clamp(0.0, 1.0);
                    let mut m_cand = self.m_cal * (1.0 - pull)
                        + Matrix6::identity() * pull
                        + (err_x * dx.transpose()) * step;

                    let diff = m_cand - Matrix6::identity();
                    let diff_norm = diff.norm();
                    if diff_norm > self.cfg.max_delta_norm && diff_norm > 1e-12 {
                        m_cand = Matrix6::identity() + diff * (self.cfg.max_delta_norm / diff_norm);
                    }
                    if m_cand.determinant().abs() > 0.25
                        && m_cand.fixed_view::<3, 3>(0, 0).determinant() > 0.25
                    {
                        self.m_cal = m_cand;
                        self.update_count += 1;
                    }
                }
                self.prev_s = Some(s_filt);
            } else {
                self.prev_s = Some(s_raw.clone());
            }
            self.prev_cam_pose = Some(cam_pose_cap);
            self.prev_obs_seq = Some(env.seq);
        }

        let m_cal_dyn = DMatrix::from_iterator(6, 6, self.m_cal.iter().copied());
        let l_hat = &l_ana * m_cal_dyn;
        let ltl = l_hat.transpose() * &l_hat;
        let damped = ltl + DMatrix::<f64>::identity(6, 6) * self.cfg.interaction_damping.powi(2);
        let rhs = l_hat.transpose() * &err_raw * (-self.cfg.gain);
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

impl GuidanceLaw for AdaptiveIbvsController {
    fn kind(&self) -> GuidanceLawKind {
        GuidanceLawKind::Ibvs
    }

    fn step(
        &mut self,
        t_sim: f64,
        model: &RobotModel,
        q: &[f64],
        assumed: &AssumedCalibration,
        latest_obs: Option<&ObservationEnvelope<PointSetObservation>>,
    ) -> Result<RobotCommand> {
        AdaptiveIbvsController::step(self, t_sim, model, q, assumed, latest_obs)
    }
}

#[cfg(test)]
mod tests {
    use etendue_core::calibration::{
        CameraParams, DistortionParams, FxFyCxCy, ProjectionParams, SensorParams,
    };
    use nalgebra::{Point3, Translation3, UnitQuaternion, Vector3};
    use vg_core::{
        CalibrationSet, CalibrationUncertainty, CameraCalibration, CameraId, LaserPlaneCalibration,
        ObservationStatus,
    };

    use super::*;

    fn test_robot() -> RobotModel {
        let manifest: etendue_scene::RobotManifest =
            serde_json::from_str(include_str!("../../../assets/robots/ur5e/robot.json")).unwrap();
        RobotModel::from_urdf_str(
            include_str!("../../../assets/robots/ur5e/robot.urdf"),
            &manifest,
        )
        .unwrap()
    }

    fn test_assumed() -> AssumedCalibration {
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
        AssumedCalibration::new(CalibrationSet {
            eye_in_hand: cam_cal.clone(),
            external: cam_cal,
            stereo_eih: None,
            stereo_ext: None,
            world_se3_table: Isometry3::identity(),
            uncertainty: CalibrationUncertainty::default(),
            laser_plane: LaserPlaneCalibration::default(),
            version: "test".to_owned(),
        })
    }

    fn project_points(
        assumed: &AssumedCalibration,
        true_cam_se3_part: &Isometry3<f64>,
        pts_part: &[Point3<f64>],
    ) -> Vec<[f64; 2]> {
        let cam = CalibrationBridge::to_calib_camera(&assumed.inner().eye_in_hand.params).unwrap();
        pts_part
            .iter()
            .map(|p| {
                let pc = true_cam_se3_part * p;
                let px = cam.project_point(&pc).unwrap();
                [px.x, px.y]
            })
            .collect()
    }

    #[test]
    fn zero_excitation_leaves_calibration_at_identity() {
        let robot = test_robot();
        let assumed = test_assumed();
        let q = [0.0, -1.57, 1.57, -1.57, -1.57, 0.0];
        let mut ctrl = AdaptiveIbvsController::new(AdaptiveIbvsConfig {
            enabled: true,
            ..AdaptiveIbvsConfig::default()
        });
        let make_env = |seq: u64| ObservationEnvelope {
            seq,
            camera_id: CameraId::EyeInHandLeft,
            capture_time_s: seq as f64 * 0.05,
            arrival_time_s: seq as f64 * 0.05,
            frame_id: "cam".to_owned(),
            assumed_world_se3_camera_at_capture: Isometry3::identity(),
            quality: 1.0,
            status: ObservationStatus::Valid,
            timings: Default::default(),
            payload: Some(PointSetObservation {
                object_points_m: vec![[0.0; 3]; 4],
                observed_pixels: vec![
                    [170.0, 120.0],
                    [170.0, 140.0],
                    [150.0, 140.0],
                    [150.0, 120.0],
                ],
                goal_pixels: vec![
                    [160.0, 110.0],
                    [160.0, 130.0],
                    [140.0, 130.0],
                    [140.0, 110.0],
                ],
                feature_depths_m: Some(vec![0.40; 4]),
                surface_normal_cam: None,
            }),
        };

        for seq in 1..=5 {
            ctrl.step(
                seq as f64 * 0.05,
                &robot,
                &q,
                &assumed,
                Some(&make_env(seq)),
            )
            .unwrap();
        }
        assert_eq!(ctrl.update_count(), 0);
        assert!((*ctrl.calibration_matrix() - Matrix6::identity()).norm() < 1e-12);
    }

    #[test]
    fn broyden_update_adapts_under_persistent_excitation_and_yaw_mismatch() {
        let robot = test_robot();
        let assumed = test_assumed();
        let q = [0.0, -1.57, 1.57, -1.57, -1.57, 0.0];
        let mut ctrl = AdaptiveIbvsController::new(AdaptiveIbvsConfig {
            enabled: true,
            feature_ema_alpha: 1.0,
            adaptation_rate: 0.7,
            anchor_pull: 0.0,
            broyden_reg: 1e-6,
            ..AdaptiveIbvsConfig::default()
        });

        let pts_part = vec![
            Point3::new(0.03, -0.02, 0.0),
            Point3::new(0.03, 0.02, 0.0),
            Point3::new(-0.03, 0.02, 0.0),
            Point3::new(-0.03, -0.02, 0.0),
        ];
        // Uncalibrated camera roll/yaw mismatch of 12 deg between assumed & true camera motion.
        let cam_mismatch =
            UnitQuaternion::from_axis_angle(&Vector3::z_axis(), 12.0_f64.to_radians());
        let world_se3_part = Isometry3::translation(0.0, 0.0, 0.40);
        let goal_px = project_points(&assumed, &world_se3_part, &pts_part);

        let cam_model =
            CalibrationBridge::to_calib_camera(&assumed.inner().eye_in_hand.params).unwrap();
        let mut pred_err_norms = Vec::new();
        let mut prev_s: Option<DVector<f64>> = None;
        let mut prev_pose: Option<Isometry3<f64>> = None;

        for seq in 1..=10 {
            let s = seq as f64;
            let assumed_cam = Isometry3::from_parts(
                Translation3::new(0.005 * s, 0.004 * (s * 0.7).sin(), 0.0),
                UnitQuaternion::identity(),
            );
            let true_cam = Isometry3::from_parts(assumed_cam.translation, cam_mismatch);
            let obs_px =
                project_points(&assumed, &(true_cam.inverse() * world_se3_part), &pts_part);

            let mut s_cur = DVector::zeros(8);
            for (i, &[u, v]) in obs_px.iter().enumerate() {
                let ray = cam_model.backproject_pixel(&Point2::new(u, v));
                s_cur[2 * i] = ray.direction.x / ray.direction.z;
                s_cur[2 * i + 1] = ray.direction.y / ray.direction.z;
            }
            if let (Some(ps), Some(pp)) = (&prev_s, &prev_pose) {
                let rel = pp.inverse() * assumed_cam;
                let t = rel.translation.vector;
                let r = rel.rotation.scaled_axis();
                let dx = Vector6::new(t.x, t.y, t.z, r.x, r.y, r.z);
                let mut l_ana = DMatrix::zeros(8, 6);
                for i in 0..4 {
                    let lp = point_interaction_matrix(s_cur[2 * i], s_cur[2 * i + 1], 0.40);
                    for rr in 0..2 {
                        for cc in 0..6 {
                            l_ana[(2 * i + rr, cc)] = lp[(rr, cc)];
                        }
                    }
                }
                let m_dyn = DMatrix::from_iterator(6, 6, ctrl.calibration_matrix().iter().copied());
                let dx_dyn = DVector::from_column_slice(dx.as_slice());
                pred_err_norms.push(((&s_cur - ps) - (&l_ana * m_dyn * dx_dyn)).norm());
            }

            let env = ObservationEnvelope {
                seq,
                camera_id: CameraId::EyeInHandLeft,
                capture_time_s: seq as f64 * 0.05,
                arrival_time_s: seq as f64 * 0.05,
                frame_id: "cam".to_owned(),
                assumed_world_se3_camera_at_capture: assumed_cam,
                quality: 1.0,
                status: ObservationStatus::Valid,
                timings: Default::default(),
                payload: Some(PointSetObservation {
                    object_points_m: pts_part.iter().map(|p| [p.x, p.y, p.z]).collect(),
                    observed_pixels: obs_px,
                    goal_pixels: goal_px.clone(),
                    feature_depths_m: Some(vec![0.40; 4]),
                    surface_normal_cam: None,
                }),
            };
            ctrl.step(seq as f64 * 0.05, &robot, &q, &assumed, Some(&env))
                .unwrap();
            prev_s = Some(s_cur);
            prev_pose = Some(assumed_cam);
        }

        assert!(ctrl.update_count() >= 5);
        assert!((*ctrl.calibration_matrix() - Matrix6::identity()).norm() > 1e-3);
        let first_err = pred_err_norms[0];
        let last_err = *pred_err_norms.last().unwrap();
        assert!(
            last_err < first_err * 0.35,
            "expected right-multiplicative M_cal to reduce prediction error ({last_err:.6} vs {first_err:.6})"
        );
    }
}
