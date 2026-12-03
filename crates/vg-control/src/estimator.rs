//! Timestamp-aware Darboux-frame EKF for delay compensation, dynamic workpiece
//! motion feedforward, and bounded short-horizon prediction across brief dropouts.

use std::collections::VecDeque;

use nalgebra::{Isometry3, SMatrix, SVector, Vector2};
use serde::{Deserialize, Serialize};
use vg_core::frames::wrap_angle_rad;
use vg_core::{LocalEdgeObservation, ObservationEnvelope, TaskCovariance2D};

/// Tuning parameters for [`EdgeStateEstimator`].
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct EkfConfig {
    /// Maximum horizon (s) for predicting state across brief frame dropouts before holding.
    pub max_predict_s: f64,
    /// Process acceleration std dev on workpiece normal velocity (mm/s^2).
    pub sigma_accel_mm_s2: f64,
    /// Process angular acceleration std dev on workpiece yaw rate (deg/s^2).
    pub sigma_alpha_deg_s2: f64,
    /// Normalized Mahalanobis gate threshold (`chi2`) against predicted normal jump.
    pub chi2_gate: f64,
}

impl Default for EkfConfig {
    fn default() -> Self {
        Self {
            max_predict_s: 0.16,
            sigma_accel_mm_s2: 180.0,
            sigma_alpha_deg_s2: 90.0,
            chi2_gate: 36.0,
        }
    }
}

/// Output produced by [`EdgeStateEstimator::predict_state`] at current `t_sim`.
#[derive(Clone, Debug)]
pub struct EstimatedEdgeState {
    /// Delay-compensated edge observation propagated to `t_sim`.
    pub observation: LocalEdgeObservation,
    /// Estimated workpiece translational velocity perpendicular to edge in world XY (m/s).
    pub object_normal_vel_world_m_s: [f64; 2],
    /// Estimated workpiece yaw angular velocity in world Z (rad/s).
    pub object_omega_rad_s: f64,
    /// Whether this output was predicted without a fresh observation at the current tick.
    pub is_predicted: bool,
}

/// 4-state `[n_disp_m, v_n_m_s, yaw_rad, omega_rad_s]` constant-velocity EKF
/// anchored at the latest valid observation capture timestamp `t_cap`.
#[derive(Clone, Debug)]
pub struct EdgeStateEstimator {
    cfg: EkfConfig,
    pose_history: VecDeque<(f64, Isometry3<f64>)>,
    last_seq: Option<u64>,
    last_cap_s: Option<f64>,
    anchor_edge_world_m: [f64; 3],
    last_tangent_world: [f64; 2],
    last_normal_world: [f64; 2],
    last_curvature_inv_mm: f64,
    last_cov: Option<TaskCovariance2D>,
    // State: [normal_displacement_m, normal_vel_m_s, yaw_rad, yaw_rate_rad_s]
    x: SVector<f64, 4>,
    p: SMatrix<f64, 4, 4>,
}

impl EdgeStateEstimator {
    /// Construct an empty [`EdgeStateEstimator`].
    #[must_use]
    pub fn new(cfg: EkfConfig) -> Self {
        Self {
            cfg,
            pose_history: VecDeque::with_capacity(128),
            last_seq: None,
            last_cap_s: None,
            anchor_edge_world_m: [0.0; 3],
            last_tangent_world: [1.0, 0.0],
            last_normal_world: [0.0, 1.0],
            last_curvature_inv_mm: 0.0,
            last_cov: None,
            x: SVector::zeros(),
            p: SMatrix::from_diagonal(&SVector::from([1e-6, 1e-4, 1e-4, 1e-3])),
        }
    }

    /// Record assumed eye-in-hand camera pose at `t_sim` for exposure-time association.
    pub fn record_camera_pose(&mut self, t_sim: f64, assumed_world_se3_cam: Isometry3<f64>) {
        self.pose_history.push_back((t_sim, assumed_world_se3_cam));
        while self.pose_history.len() > 150 {
            self.pose_history.pop_front();
        }
    }

    /// Reinitialize estimator anchor cleanly after a Tier-3 global relocalization reset.
    pub fn reinitialize(&mut self) {
        self.last_seq = None;
        self.last_cap_s = None;
        self.x = SVector::zeros();
        self.p = SMatrix::from_diagonal(&SVector::from([1e-6, 1e-4, 1e-4, 1e-3]));
    }

    /// Incorporate a fresh `ObservationEnvelope<LocalEdgeObservation>` (if `seq` is unseen
    /// and usable) and predict the compensated state forward to `t_sim`.
    ///
    /// Returns `None` if no observation has ever arrived or the prediction horizon
    /// exceeds `cfg.max_predict_s` (signaling `SafetyMonitor` / caller to hold).
    pub fn step(
        &mut self,
        t_sim: f64,
        latest_obs: Option<&ObservationEnvelope<LocalEdgeObservation>>,
        assumed_world_se3_cam_now: &Isometry3<f64>,
    ) -> Option<EstimatedEdgeState> {
        if let Some(env) = latest_obs
            && env.status.is_usable()
            && let Some(obs) = env.payload.as_ref()
            && self.last_seq != Some(env.seq)
        {
            self.update_with_measurement(env, obs);
        }

        let t_cap = self.last_cap_s?;
        let dt_pred = (t_sim - t_cap).max(0.0);
        if dt_pred > self.cfg.max_predict_s {
            return None;
        }

        // Propagate object motion over `dt_pred = t_sim - t_cap`.
        let n_shift_m = self.x[0] + self.x[1] * dt_pred;
        let yaw_pred = wrap_angle_rad(self.x[2] + self.x[3] * dt_pred);
        let (sy, cy) = yaw_pred.sin_cos();
        let t_pred = [cy, sy];
        let n_pred = [-sy, cy];

        let p_pred_m = [
            self.anchor_edge_world_m[0] + n_shift_m * self.last_normal_world[0],
            self.anchor_edge_world_m[1] + n_shift_m * self.last_normal_world[1],
            self.anchor_edge_world_m[2],
        ];

        let cam_pos = assumed_world_se3_cam_now.translation.vector;
        let lat_err_mm = ((cam_pos.x - p_pred_m[0]) * n_pred[0]
            + (cam_pos.y - p_pred_m[1]) * n_pred[1])
            * 1000.0;

        // Grow covariance modestly over the prediction horizon.
        let proc_n_mm = 0.5 * self.cfg.sigma_accel_mm_s2 * dt_pred * dt_pred
            + 1e3 * self.p[(1, 1)].sqrt() * dt_pred;
        let cov = self.last_cov.map(|mut c| {
            c.var_lat_mm2 += proc_n_mm * proc_n_mm;
            c
        });

        let is_predicted = latest_obs.is_none_or(|e| !e.status.is_usable() || e.payload.is_none());

        let obs_out = LocalEdgeObservation {
            edge_point_world_m: p_pred_m,
            tangent_world: t_pred,
            normal_world: n_pred,
            lateral_error_mm: lat_err_mm,
            curvature_inv_mm: self.last_curvature_inv_mm,
            support: 1.0,
            residual_rms_px: 0.0,
            covariance: cov,
            overlay: None,
        };

        Some(EstimatedEdgeState {
            observation: obs_out,
            object_normal_vel_world_m_s: [
                self.x[1] * self.last_normal_world[0],
                self.x[1] * self.last_normal_world[1],
            ],
            object_omega_rad_s: self.x[3],
            is_predicted,
        })
    }

    fn update_with_measurement(
        &mut self,
        env: &ObservationEnvelope<LocalEdgeObservation>,
        obs: &LocalEdgeObservation,
    ) {
        let obs_yaw = obs.tangent_world[1].atan2(obs.tangent_world[0]);
        let cov = obs.covariance.unwrap_or(TaskCovariance2D {
            var_lat_mm2: 0.09,
            var_yaw_deg2: 0.5,
            cov_lat_yaw: 0.0,
            measurement_sigma_lat_mm: 0.25,
            calibration_sigma_lat_mm: 0.15,
            saturated_station_frac: 0.0,
        });

        if let Some(t_prev) = self.last_cap_s {
            let dt = (env.capture_time_s - t_prev).max(1e-3);

            // Second-order midpoint tangent cancels curve sagitta cleanly for displacement normal to curve.
            let t0 = Vector2::new(self.last_tangent_world[0], self.last_tangent_world[1]);
            let t1 = Vector2::new(obs.tangent_world[0], obs.tangent_world[1]);
            let t_mid = t0 + t1;
            let t_mid_norm = t_mid.norm().max(1e-12);
            let t_mid_u = t_mid / t_mid_norm;
            let n_mid_u = Vector2::new(-t_mid_u.y, t_mid_u.x);

            let dp = Vector2::new(
                obs.edge_point_world_m[0] - self.anchor_edge_world_m[0],
                obs.edge_point_world_m[1] - self.anchor_edge_world_m[1],
            );
            let ds = dp.dot(&t_mid_u);
            let dn_meas = dp.dot(&n_mid_u);

            // Subtract curve traversal turn `kappa * ds` so `yaw` measures rigid object rotation rate.
            let curv_avg_per_m = 0.5 * (self.last_curvature_inv_mm + obs.curvature_inv_mm) * 1000.0;
            let curve_turn_rad = (curv_avg_per_m * ds).clamp(-0.35, 0.35);
            let raw_dyaw = wrap_angle_rad(obs_yaw - self.x[2]);
            let d_yaw_rigid = wrap_angle_rad(raw_dyaw - curve_turn_rad);

            // Prediction step over `dt`.
            #[rustfmt::skip]
            let f_mat = SMatrix::<f64, 4, 4>::new(
                1.0, dt,  0.0, 0.0,
                0.0, 1.0, 0.0, 0.0,
                0.0, 0.0, 1.0, dt,
                0.0, 0.0, 0.0, 1.0,
            );
            let qa = (self.cfg.sigma_accel_mm_s2 * 1e-3).powi(2);
            let qw = self.cfg.sigma_alpha_deg_s2.to_radians().powi(2);
            let dt2 = dt * dt;
            let dt3 = dt2 * dt;
            let dt4 = dt2 * dt2;
            #[rustfmt::skip]
            let q_mat = SMatrix::<f64, 4, 4>::new(
                0.25 * dt4 * qa, 0.5 * dt3 * qa, 0.0,             0.0,
                0.5 * dt3 * qa,  dt2 * qa,       0.0,             0.0,
                0.0,             0.0,            0.25 * dt4 * qw, 0.5 * dt3 * qw,
                0.0,             0.0,            0.5 * dt3 * qw,  dt2 * qw,
            );

            // Reset relative normal anchor before measuring `dn_meas` since anchor moves with `obs`.
            self.x[0] = 0.0;
            let x_pred = f_mat * self.x;
            let p_pred = f_mat * self.p * f_mat.transpose() + q_mat;

            // Measurement z = [dn_meas, x_pred[2] + (d_yaw_rigid - x_pred[3]*dt)] -> measure velocity/pose consistently.
            let z = Vector2::new(dn_meas, wrap_angle_rad(self.x[2] + d_yaw_rigid));
            let y_innov = Vector2::new(z[0] - x_pred[0], wrap_angle_rad(z[1] - x_pred[2]));

            let r_n = (cov.measurement_sigma_lat_mm.max(0.15) * 1e-3).powi(2);
            let r_yaw = cov.var_yaw_deg2.max(0.25).to_radians().powi(2);
            let r_mat = SMatrix::<f64, 2, 2>::new(r_n, 0.0, 0.0, r_yaw);

            #[rustfmt::skip]
            let h_mat = SMatrix::<f64, 2, 4>::new(
                1.0, 0.0, 0.0, 0.0,
                0.0, 0.0, 1.0, 0.0,
            );
            let s_mat = h_mat * p_pred * h_mat.transpose() + r_mat;
            if let Some(s_inv) = s_mat.try_inverse() {
                let dm_sq = (y_innov.transpose() * s_inv * y_innov)[(0, 0)];
                if dm_sq <= self.cfg.chi2_gate {
                    let k_mat = p_pred * h_mat.transpose() * s_inv;
                    let mut x_upd = x_pred + k_mat * y_innov;
                    // Re-anchor normal coordinate to `obs.edge_point_world_m` and clamp object velocity to safe bounds.
                    x_upd[0] = 0.0;
                    x_upd[1] = x_upd[1].clamp(-0.08, 0.08);
                    x_upd[2] = obs_yaw;
                    x_upd[3] = x_upd[3].clamp(-0.35, 0.35);

                    let eye = SMatrix::<f64, 4, 4>::identity();
                    let ikh = eye - k_mat * h_mat;
                    self.x = x_upd;
                    self.p = ikh * p_pred * ikh.transpose() + k_mat * r_mat * k_mat.transpose();
                } else {
                    self.x = SVector::from([0.0, 0.0, obs_yaw, 0.0]);
                    self.p = SMatrix::from_diagonal(&SVector::from([1e-6, 1e-4, 1e-4, 1e-3]));
                }
            }
        } else {
            self.x = SVector::from([0.0, 0.0, obs_yaw, 0.0]);
        }

        self.last_seq = Some(env.seq);
        self.last_cap_s = Some(env.capture_time_s);
        self.anchor_edge_world_m = obs.edge_point_world_m;
        self.last_tangent_world = obs.tangent_world;
        self.last_normal_world = obs.normal_world;
        self.last_curvature_inv_mm = obs.curvature_inv_mm;
        self.last_cov = Some(cov);
    }
}

#[cfg(test)]
mod tests {
    use vg_core::{CameraId, ObservationStatus};

    use super::*;

    fn make_env(
        seq: u64,
        cap_s: f64,
        pos_m: [f64; 3],
        yaw_rad: f64,
    ) -> ObservationEnvelope<LocalEdgeObservation> {
        let (sy, cy) = yaw_rad.sin_cos();
        ObservationEnvelope {
            seq,
            camera_id: CameraId::EyeInHand,
            capture_time_s: cap_s,
            arrival_time_s: cap_s + 0.04,
            frame_id: "world".to_owned(),
            assumed_world_se3_camera_at_capture: Isometry3::identity(),
            quality: 1.0,
            status: ObservationStatus::Delayed,
            timings: Default::default(),
            payload: Some(LocalEdgeObservation {
                edge_point_world_m: pos_m,
                tangent_world: [cy, sy],
                normal_world: [-sy, cy],
                lateral_error_mm: 0.0,
                curvature_inv_mm: 0.0,
                support: 1.0,
                residual_rms_px: 0.2,
                covariance: None,
                overlay: None,
            }),
        }
    }

    #[test]
    fn ekf_estimates_moving_edge_velocity_and_compensates_delay() {
        let mut ekf = EdgeStateEstimator::new(EkfConfig::default());
        let vy_true = -0.008; // -8 mm/s along +Y normal
        let cam_pose = Isometry3::identity();

        for i in 0..12 {
            let t_cap = f64::from(i) * 0.05;
            let env = make_env(
                i as u64 + 1,
                t_cap,
                [0.04 * t_cap, vy_true * t_cap, 0.0],
                0.0,
            );
            let _ = ekf.step(t_cap + 0.04, Some(&env), &cam_pose);
        }

        // At t_cap = 0.55, t_sim = 0.59 (40 ms delay), predicted Y should lead anchor toward vy_true * 0.59.
        let latest = make_env(12, 0.55, [0.022, vy_true * 0.55, 0.0], 0.0);
        let est = ekf.step(0.59, Some(&latest), &cam_pose).unwrap();
        assert!(
            (est.object_normal_vel_world_m_s[1] - vy_true).abs() < 0.0025,
            "estimated vy={:.5} vs true {:.5}",
            est.object_normal_vel_world_m_s[1],
            vy_true
        );
        let true_y_now = vy_true * 0.59;
        assert!(
            (est.observation.edge_point_world_m[1] - true_y_now).abs() < 0.0002,
            "predicted y={:.5} vs true {:.5}",
            est.observation.edge_point_world_m[1],
            true_y_now
        );
    }

    #[test]
    fn ekf_expires_after_max_predict_horizon() {
        let mut ekf = EdgeStateEstimator::new(EkfConfig {
            max_predict_s: 0.12,
            ..EkfConfig::default()
        });
        let cam_pose = Isometry3::identity();
        let env = make_env(1, 0.0, [0.0, 0.0, 0.0], 0.0);
        assert!(ekf.step(0.02, Some(&env), &cam_pose).is_some());
        let lost = ObservationEnvelope {
            seq: 2,
            status: ObservationStatus::Lost,
            payload: None,
            ..env
        };
        assert!(ekf.step(0.08, Some(&lost), &cam_pose).unwrap().is_predicted);
        assert!(ekf.step(0.15, Some(&lost), &cam_pose).is_none());
    }
}
