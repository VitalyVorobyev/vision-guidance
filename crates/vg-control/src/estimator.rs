//! Timestamp-aware linear workpiece-velocity Kalman filter for delay compensation,
//! dynamic workpiece motion feedforward, and bounded short-horizon prediction across brief dropouts.

use nalgebra::{SMatrix, SVector, Vector2};
use serde::{Deserialize, Serialize};
use vg_core::frames::wrap_angle_rad;
use vg_core::{LocalEdgeObservation, ObservationEnvelope, TaskCovariance2D};

use crate::safety::{STALE_EPS, TimeGuard};

const DEG2_TO_RAD2: f64 = (std::f64::consts::PI / 180.0) * (std::f64::consts::PI / 180.0);

fn default_max_predict_s() -> f64 {
    0.25
}

const fn default_max_part_speed_m_s() -> f64 {
    0.08
}

const fn default_max_part_turn_rate_rad_s() -> f64 {
    0.35
}

// A limit at its default is not written, so a configuration file without it stays as it is.
#[allow(clippy::trivially_copy_pass_by_ref)]
const fn is_default_part_speed(v: &f64) -> bool {
    v.to_bits() == default_max_part_speed_m_s().to_bits()
}

#[allow(clippy::trivially_copy_pass_by_ref)]
const fn is_default_part_turn_rate(v: &f64) -> bool {
    v.to_bits() == default_max_part_turn_rate_rad_s().to_bits()
}

/// Tuning parameters for [`EdgeStateEstimator`].
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct EdgeFilterConfig {
    /// Longest time that the filter predicts without a frame before the robot holds (s). At least
    /// `max_stale_s` of the safety limits is used. A robot that holds already waits for a good frame.
    #[serde(default = "default_max_predict_s")]
    pub max_predict_s: f64,
    /// Process acceleration std dev on workpiece normal velocity (mm/s^2).
    pub sigma_accel_mm_s2: f64,
    /// Process angular acceleration std dev on workpiece yaw rate (deg/s^2).
    pub sigma_alpha_deg_s2: f64,
    /// Largest squared Mahalanobis distance at which a measured displacement is still accepted (no
    /// unit, 2 degrees of freedom).
    pub chi2_gate: f64,
    /// Largest speed of the part across its edge that the filter believes (m/s). It bounds the
    /// feedforward and the prediction after a wrong measurement. Behind a faster part the arm falls
    /// back, and the command says that the limit is active.
    #[serde(
        default = "default_max_part_speed_m_s",
        skip_serializing_if = "is_default_part_speed"
    )]
    #[cfg_attr(feature = "schema", schemars(extend("default" = default_max_part_speed_m_s())))]
    pub max_part_speed_m_s: f64,
    /// Largest turning speed of the part that the filter believes (rad/s), as above.
    #[serde(
        default = "default_max_part_turn_rate_rad_s",
        skip_serializing_if = "is_default_part_turn_rate"
    )]
    #[cfg_attr(feature = "schema", schemars(extend("default" = default_max_part_turn_rate_rad_s())))]
    pub max_part_turn_rate_rad_s: f64,
}

impl Default for EdgeFilterConfig {
    fn default() -> Self {
        Self {
            max_predict_s: default_max_predict_s(),
            sigma_accel_mm_s2: 180.0,
            sigma_alpha_deg_s2: 90.0,
            chi2_gate: 36.0,
            max_part_speed_m_s: default_max_part_speed_m_s(),
            max_part_turn_rate_rad_s: default_max_part_turn_rate_rad_s(),
        }
    }
}

/// Output produced by [`EdgeStateEstimator::step`] at current `t_sim`.
#[derive(Clone, Debug)]
pub struct EstimatedEdgeState {
    /// Delay-compensated edge observation propagated to `t_sim`.
    pub observation: LocalEdgeObservation,
    /// Estimated workpiece translational velocity perpendicular to edge in world XY (m/s).
    pub object_normal_vel_world_m_s: [f64; 2],
    /// Estimated workpiece yaw angular velocity in world Z (rad/s).
    pub object_omega_rad_s: f64,
    /// Whether the newest observation does not show the edge, or was rejected as a jump, so that
    /// this output is a prediction from an older one.
    pub is_predicted: bool,
    /// Whether the last accepted measurement gave a faster part than [`EdgeFilterConfig`] allows, so
    /// that the two velocities above are limited and too small.
    pub velocity_limited: bool,
}

/// Whether the numbers of `obs` that the filter uses are finite.
fn is_finite(obs: &LocalEdgeObservation) -> bool {
    let cov = obs.covariance.map_or([0.0; 4], |c| {
        [
            c.var_lat_mm2,
            c.var_yaw_deg2,
            c.measurement_sigma_lat_mm,
            c.measurement_sigma_yaw_deg,
        ]
    });
    (obs.edge_point_world_m.iter())
        .chain(&obs.tangent_world)
        .chain(&obs.normal_world)
        .chain(&[obs.curvature_inv_mm])
        .chain(&cov)
        .all(|v| v.is_finite())
}

/// `v` within `±limit`, and whether the limit changed it. A limit that is negative or not a number
/// allows no motion.
fn limited(v: f64, limit: f64) -> (f64, bool) {
    let limit = limit.max(0.0);
    (v.clamp(-limit, limit), v.abs() > limit)
}

/// Linear 2-state `[v_n_m_s, omega_rad_s]` constant-velocity workpiece Kalman filter
/// anchored at the latest accepted observation `(anchor_edge_world_m, anchor_yaw_rad, last_cap_s)`.
///
/// The filter estimates rigid workpiece normal velocity and yaw rate from incremental
/// inter-frame anchor displacements without overwriting filter states with raw measurements.
#[derive(Clone, Debug)]
pub struct EdgeStateEstimator {
    cfg: EdgeFilterConfig,
    last_seq: Option<u64>,
    last_cap_s: Option<f64>,
    anchor_edge_world_m: [f64; 3],
    anchor_yaw_rad: f64,
    last_tangent_world: [f64; 2],
    last_normal_world: [f64; 2],
    last_curvature_inv_mm: f64,
    last_support: f64,
    last_residual_rms_px: f64,
    last_cov: Option<TaskCovariance2D>,
    last_rejected: bool,
    velocity_limited: bool,
    time: TimeGuard,
    // State: [normal_vel_m_s, omega_rad_s]
    x: SVector<f64, 2>,
    p: SMatrix<f64, 2, 2>,
}

impl EdgeStateEstimator {
    /// Construct an empty [`EdgeStateEstimator`].
    #[must_use]
    pub fn new(cfg: EdgeFilterConfig) -> Self {
        Self {
            cfg,
            last_seq: None,
            last_cap_s: None,
            anchor_edge_world_m: [0.0; 3],
            anchor_yaw_rad: 0.0,
            last_tangent_world: [1.0, 0.0],
            last_normal_world: [0.0, 1.0],
            last_curvature_inv_mm: 0.0,
            last_support: 1.0,
            last_residual_rms_px: 0.0,
            last_cov: None,
            last_rejected: false,
            velocity_limited: false,
            time: TimeGuard::new(),
            x: SVector::zeros(),
            p: SMatrix::from_diagonal(&SVector::from([1e-4, 1e-3])),
        }
    }

    /// Reinitialize estimator anchor cleanly after a Tier-3 global relocalization reset.
    pub fn reinitialize(&mut self) {
        self.last_seq = None;
        self.last_cap_s = None;
        self.last_support = 1.0;
        self.last_residual_rms_px = 0.0;
        self.last_rejected = false;
        self.velocity_limited = false;
        self.time.restart();
        self.x = SVector::zeros();
        self.p = SMatrix::from_diagonal(&SVector::from([1e-4, 1e-3]));
    }

    /// Whether the newest frame with an edge was rejected: by the innovation gate, or because one of
    /// its numbers is not finite.
    #[must_use]
    pub const fn last_update_was_rejected(&self) -> bool {
        self.last_rejected
    }

    /// Current diagonal entries of the 2x2 velocity covariance `[var(v_n), var(omega)]`.
    #[must_use]
    pub fn covariance_diag(&self) -> [f64; 2] {
        [self.p[(0, 0)], self.p[(1, 1)]]
    }

    /// Incorporate a fresh `ObservationEnvelope<LocalEdgeObservation>` (if `seq` is unseen
    /// and usable) and predict the compensated state forward to `t_sim`. A frame stamped further
    /// in the future than [`crate::MAX_CAPTURE_LEAD_S`] is skipped for good: as the anchor it would
    /// never grow old. When `t_sim` goes back the anchor is dropped, since it belongs to another
    /// time base. The same holds for a `t_sim` that is not finite, for which there is no estimate.
    ///
    /// Returns `None` if no observation has ever arrived or the prediction horizon
    /// exceeds `cfg.max_predict_s` (signaling `SafetyMonitor` / caller to hold).
    pub fn step(
        &mut self,
        t_sim: f64,
        latest_obs: Option<&ObservationEnvelope<LocalEdgeObservation>>,
        assumed_world_se3_cam_now: &nalgebra::Isometry3<f64>,
    ) -> Option<EstimatedEdgeState> {
        if self.time.advance(t_sim).is_some() {
            self.reinitialize();
            if !t_sim.is_finite() {
                return None;
            }
            self.time.advance(t_sim);
        }
        if let Some(env) = latest_obs
            && env.status.is_usable()
            && let Some(obs) = env.payload.as_ref()
            && self.last_seq != Some(env.seq)
            && self.time.refusal(t_sim, env).is_none()
        {
            self.update_with_measurement(env, obs);
        }

        let t_cap = self.last_cap_s?;
        let dt_pred = (t_sim - t_cap).max(0.0);
        if dt_pred > self.cfg.max_predict_s + STALE_EPS {
            return None;
        }

        // Propagate latest accepted anchor over `dt_pred = t_sim - t_cap`.
        let n_shift_m = self.x[0] * dt_pred;
        let yaw_pred = wrap_angle_rad(self.anchor_yaw_rad + self.x[1] * dt_pred);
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

        // Grow covariance over the prediction horizon from acceleration + velocity uncertainty.
        let proc_n_mm = 0.5 * self.cfg.sigma_accel_mm_s2 * dt_pred * dt_pred
            + 1e3 * self.p[(0, 0)].sqrt() * dt_pred;
        let cov = self.last_cov.map(|mut c| {
            c.var_lat_mm2 += proc_n_mm * proc_n_mm;
            c
        });

        let is_predicted = self.last_rejected
            || latest_obs.is_none_or(|e| !e.status.is_usable() || e.payload.is_none());

        let obs_out = LocalEdgeObservation {
            edge_point_world_m: p_pred_m,
            tangent_world: t_pred,
            normal_world: n_pred,
            lateral_error_mm: lat_err_mm,
            curvature_inv_mm: self.last_curvature_inv_mm,
            support: self.last_support,
            residual_rms_px: self.last_residual_rms_px,
            covariance: cov,
            overlay: None,
            stereo: None,
        };

        Some(EstimatedEdgeState {
            observation: obs_out,
            object_normal_vel_world_m_s: [
                self.x[0] * self.last_normal_world[0],
                self.x[0] * self.last_normal_world[1],
            ],
            object_omega_rad_s: self.x[1],
            is_predicted,
            velocity_limited: self.velocity_limited,
        })
    }

    fn update_with_measurement(
        &mut self,
        env: &ObservationEnvelope<LocalEdgeObservation>,
        obs: &LocalEdgeObservation,
    ) {
        // As the anchor, a number that is not finite would make the gate reject every later frame.
        if !is_finite(obs) {
            self.last_rejected = true;
            self.last_seq = Some(env.seq);
            return;
        }
        let obs_yaw = obs.tangent_world[1].atan2(obs.tangent_world[0]);
        let cov = obs.covariance.unwrap_or(TaskCovariance2D {
            var_lat_mm2: 0.09,
            var_yaw_deg2: 0.5,
            cov_lat_yaw: 0.0,
            measurement_sigma_lat_mm: 0.25,
            calibration_sigma_lat_mm: 0.15,
            measurement_sigma_yaw_deg: 0.7,
            calibration_sigma_yaw_deg: 0.05,
            saturated_station_frac: 0.0,
        });

        if let Some(t_prev) = self.last_cap_s {
            let dt = (env.capture_time_s - t_prev).max(1e-3);

            // Second-order midpoint tangent cancels curve sagitta for normal displacement.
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

            // Subtract curve traversal turn `kappa * ds` so `d_yaw_rigid` isolates rigid object rotation.
            let curv_avg_per_m = 0.5 * (self.last_curvature_inv_mm + obs.curvature_inv_mm) * 1000.0;
            let curve_turn_rad = (curv_avg_per_m * ds).clamp(-0.35, 0.35);
            let raw_dyaw = wrap_angle_rad(obs_yaw - self.anchor_yaw_rad);
            let d_yaw_rigid = wrap_angle_rad(raw_dyaw - curve_turn_rad);

            // Random-walk velocity prediction over `dt`.
            let qa = (self.cfg.sigma_accel_mm_s2 * 1e-3).powi(2);
            let qw = self.cfg.sigma_alpha_deg_s2.to_radians().powi(2);
            let dt2 = dt * dt;
            let q_mat = SMatrix::<f64, 2, 2>::new(dt2 * qa, 0.0, 0.0, dt2 * qw);
            let x_pred = self.x;
            let p_pred = self.p + q_mat;

            // Measurement model z = [dn_meas, d_yaw_rigid] = H * x + noise, H = diag(dt, dt).
            let h_mat = SMatrix::<f64, 2, 2>::new(dt, 0.0, 0.0, dt);
            let y_innov = Vector2::new(
                dn_meas - dt * x_pred[0],
                wrap_angle_rad(d_yaw_rigid - dt * x_pred[1]),
            );

            let r_n = 2.0 * (cov.measurement_sigma_lat_mm.max(0.15) * 1e-3).powi(2);
            let meas_var_yaw_deg2 = if cov.measurement_sigma_yaw_deg > 0.0 {
                cov.measurement_sigma_yaw_deg.powi(2)
            } else {
                cov.var_yaw_deg2
            };
            // Convert variance deg^2 -> rad^2 linearly via (pi/180)^2; add curve-turn uncertainty.
            let r_yaw =
                2.0 * meas_var_yaw_deg2.max(0.25) * DEG2_TO_RAD2 + (0.25 * curve_turn_rad).powi(2);
            let r_mat = SMatrix::<f64, 2, 2>::new(r_n, 0.0, 0.0, r_yaw);

            let s_mat = h_mat * p_pred * h_mat.transpose() + r_mat;
            if let Some(s_inv) = s_mat.try_inverse() {
                let dm_sq = (y_innov.transpose() * s_inv * y_innov)[(0, 0)];
                if dm_sq <= self.cfg.chi2_gate {
                    let k_mat = p_pred * h_mat.transpose() * s_inv;
                    let mut x_upd = x_pred + k_mat * y_innov;
                    let (speed_limited, turn_limited);
                    (x_upd[0], speed_limited) = limited(x_upd[0], self.cfg.max_part_speed_m_s);
                    (x_upd[1], turn_limited) = limited(x_upd[1], self.cfg.max_part_turn_rate_rad_s);
                    self.velocity_limited = speed_limited || turn_limited;

                    let eye = SMatrix::<f64, 2, 2>::identity();
                    let ikh = eye - k_mat * h_mat;
                    self.x = x_upd;
                    self.p = ikh * p_pred * ikh.transpose() + k_mat * r_mat * k_mat.transpose();
                    self.last_rejected = false;
                } else {
                    // Reject outlier innovation: preserve velocity states & anchor, inflate covariance.
                    self.last_rejected = true;
                    self.last_seq = Some(env.seq);
                    self.p = (self.p + q_mat) * 1.5;
                    self.p[(0, 0)] = self.p[(0, 0)].min(0.1);
                    self.p[(1, 1)] = self.p[(1, 1)].min(1.0);
                    return;
                }
            }
        } else {
            self.x = SVector::zeros();
            self.last_rejected = false;
        }

        self.last_seq = Some(env.seq);
        self.last_cap_s = Some(env.capture_time_s);
        self.anchor_edge_world_m = obs.edge_point_world_m;
        self.anchor_yaw_rad = obs_yaw;
        self.last_tangent_world = obs.tangent_world;
        self.last_normal_world = obs.normal_world;
        self.last_curvature_inv_mm = obs.curvature_inv_mm;
        self.last_support = obs.support;
        self.last_residual_rms_px = obs.residual_rms_px;
        self.last_cov = Some(cov);
    }
}

#[cfg(test)]
mod tests {
    use nalgebra::Isometry3;
    use vg_core::{CameraId, ObservationStatus};

    use super::*;

    fn make_env(
        seq: u64,
        cap_s: f64,
        pos_m: [f64; 3],
        yaw_rad: f64,
    ) -> ObservationEnvelope<LocalEdgeObservation> {
        make_env_with_quality(seq, cap_s, pos_m, yaw_rad, 1.0, 0.2, None)
    }

    fn make_env_with_quality(
        seq: u64,
        cap_s: f64,
        pos_m: [f64; 3],
        yaw_rad: f64,
        support: f64,
        residual_rms_px: f64,
        cov: Option<TaskCovariance2D>,
    ) -> ObservationEnvelope<LocalEdgeObservation> {
        let (sy, cy) = yaw_rad.sin_cos();
        ObservationEnvelope {
            seq,
            camera_id: CameraId::EyeInHand,
            capture_time_s: cap_s,
            arrival_time_s: cap_s + 0.04,
            frame_id: "world".to_owned(),
            assumed_world_se3_camera_at_capture: Isometry3::identity(),
            quality: support,
            status: ObservationStatus::Delayed,
            timings: Default::default(),
            payload: Some(LocalEdgeObservation {
                edge_point_world_m: pos_m,
                tangent_world: [cy, sy],
                normal_world: [-sy, cy],
                lateral_error_mm: 0.0,
                curvature_inv_mm: 0.0,
                support,
                residual_rms_px,
                covariance: cov,
                overlay: None,
                stereo: None,
            }),
        }
    }

    #[test]
    fn filter_estimates_moving_edge_velocity_and_compensates_delay() {
        let mut filter = EdgeStateEstimator::new(EdgeFilterConfig::default());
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
            let _ = filter.step(t_cap + 0.04, Some(&env), &cam_pose);
        }

        // At t_cap = 0.55, t_sim = 0.59 (40 ms delay), predicted Y should lead anchor toward vy_true * 0.59.
        let latest = make_env(12, 0.55, [0.022, vy_true * 0.55, 0.0], 0.0);
        let est = filter.step(0.59, Some(&latest), &cam_pose).unwrap();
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

    /// The frame is from 0.3 s and the filter may predict for 0.4 s. At step 70 of 0.01 s it still
    /// does, although the age is a little more than 0.4 s in floating point. At step 71 it does not.
    #[test]
    fn rounding_does_not_end_the_prediction_early() {
        let mut filter = EdgeStateEstimator::new(EdgeFilterConfig {
            max_predict_s: 0.4,
            ..EdgeFilterConfig::default()
        });
        let cam_pose = Isometry3::identity();
        let env = make_env(1, 0.3, [0.0, 0.0, 0.0], 0.0);
        assert!(filter.step(0.31, Some(&env), &cam_pose).is_some());
        assert!(filter.step(70.0 * 0.01, None, &cam_pose).is_some());
        assert!(filter.step(71.0 * 0.01, None, &cam_pose).is_none());
    }

    #[test]
    fn filter_expires_after_max_predict_horizon() {
        let mut filter = EdgeStateEstimator::new(EdgeFilterConfig {
            max_predict_s: 0.12,
            ..EdgeFilterConfig::default()
        });
        let cam_pose = Isometry3::identity();
        let env = make_env(1, 0.0, [0.0, 0.0, 0.0], 0.0);
        assert!(filter.step(0.02, Some(&env), &cam_pose).is_some());
        let lost = ObservationEnvelope {
            seq: 2,
            status: ObservationStatus::Lost,
            payload: None,
            ..env
        };
        assert!(
            filter
                .step(0.08, Some(&lost), &cam_pose)
                .unwrap()
                .is_predicted
        );
        assert!(filter.step(0.15, Some(&lost), &cam_pose).is_none());
    }

    #[test]
    fn yaw_noise_conversion_scales_linearly_in_variance() {
        let mut f_low = EdgeStateEstimator::new(EdgeFilterConfig {
            chi2_gate: 100.0,
            ..EdgeFilterConfig::default()
        });
        let mut f_high = EdgeStateEstimator::new(EdgeFilterConfig {
            chi2_gate: 100.0,
            ..EdgeFilterConfig::default()
        });
        let cam_pose = Isometry3::identity();
        let init = make_env(1, 0.0, [0.0, 0.0, 0.0], 0.0);
        let _ = f_low.step(0.0, Some(&init), &cam_pose);
        let _ = f_high.step(0.0, Some(&init), &cam_pose);

        let dt = 0.05;
        let omega_step = 4.0_f64.to_radians() * dt;
        let cov_low = TaskCovariance2D {
            var_lat_mm2: 0.04,
            var_yaw_deg2: 0.25,
            cov_lat_yaw: 0.0,
            measurement_sigma_lat_mm: 0.2,
            calibration_sigma_lat_mm: 0.0,
            measurement_sigma_yaw_deg: 0.5,
            calibration_sigma_yaw_deg: 0.0,
            saturated_station_frac: 0.0,
        };
        let cov_high = TaskCovariance2D {
            var_yaw_deg2: 4.0,
            measurement_sigma_yaw_deg: 2.0,
            ..cov_low
        };
        let e_low = make_env_with_quality(
            2,
            dt,
            [0.002, 0.0, 0.0],
            omega_step,
            1.0,
            0.2,
            Some(cov_low),
        );
        let e_high = make_env_with_quality(
            2,
            dt,
            [0.002, 0.0, 0.0],
            omega_step,
            1.0,
            0.2,
            Some(cov_high),
        );

        let out_low = f_low.step(dt, Some(&e_low), &cam_pose).unwrap();
        let out_high = f_high.step(dt, Some(&e_high), &cam_pose).unwrap();
        assert!(
            out_low.object_omega_rad_s > out_high.object_omega_rad_s
                && out_high.object_omega_rad_s > 0.0,
            "higher yaw variance must reduce omega Kalman gain: low={:.5} high={:.5}",
            out_low.object_omega_rad_s,
            out_high.object_omega_rad_s
        );
    }

    #[test]
    fn omega_state_is_filtered_for_rotating_workpiece() {
        let mut filter = EdgeStateEstimator::new(EdgeFilterConfig::default());
        let cam_pose = Isometry3::identity();
        let true_omega = 3.0_f64.to_radians();
        for i in 0..15 {
            let t = f64::from(i) * 0.05;
            let env = make_env(i as u64 + 1, t, [0.03 * t, 0.0, 0.0], true_omega * t);
            let _ = filter.step(t, Some(&env), &cam_pose);
        }
        let latest = make_env(15, 0.70, [0.021, 0.0, 0.0], true_omega * 0.70);
        let est = filter.step(0.74, Some(&latest), &cam_pose).unwrap();
        assert!(
            (est.object_omega_rad_s - true_omega).abs() < 0.02,
            "estimated omega={:.5} vs true {:.5}",
            est.object_omega_rad_s,
            true_omega
        );
        let pred_yaw = est.observation.tangent_world[1].atan2(est.observation.tangent_world[0]);
        assert!(
            (pred_yaw - true_omega * 0.74).abs() < 0.002,
            "delay-compensated yaw={pred_yaw:.5} vs true {:.5}",
            true_omega * 0.74
        );
    }

    #[test]
    fn innovation_rejection_preserves_velocity_and_inflates_covariance() {
        let mut filter = EdgeStateEstimator::new(EdgeFilterConfig::default());
        let cam_pose = Isometry3::identity();
        let vy_true = -0.008;
        for i in 0..10 {
            let t_cap = f64::from(i) * 0.05;
            let env = make_env(
                i as u64 + 1,
                t_cap,
                [0.04 * t_cap, vy_true * t_cap, 0.0],
                0.0,
            );
            let _ = filter.step(t_cap, Some(&env), &cam_pose);
        }
        let cov_before = filter.covariance_diag();

        // Inject huge 25 mm / 20 deg outlier jump that exceeds chi2_gate = 36.
        let outlier = make_env(20, 0.50, [0.020, 0.025, 0.0], 20.0_f64.to_radians());
        let est = filter.step(0.50, Some(&outlier), &cam_pose).unwrap();
        let cov_after = filter.covariance_diag();

        assert!(filter.last_update_was_rejected());
        assert!(
            (est.object_normal_vel_world_m_s[1] - vy_true).abs() < 0.0025,
            "velocity must be preserved across outlier rejection: {:.5} vs {:.5}",
            est.object_normal_vel_world_m_s[1],
            vy_true
        );
        assert!(
            cov_after[0] > cov_before[0] && cov_after[1] > cov_before[1],
            "covariance must inflate on rejection: before={cov_before:?} after={cov_after:?}"
        );
    }

    /// An edge that moves at 0.03 m/s, with limits below and above that. A limit that is no number
    /// allows no motion and is reported, and does not panic.
    #[test]
    fn the_largest_speed_of_the_part_is_a_setting() {
        for (limit_m_s, seen_m_s, limited) in [
            (0.01, 0.01, true),
            (0.2, 0.03, false),
            (-1.0, 0.0, true),
            (f64::NAN, 0.0, true),
        ] {
            let mut filter = EdgeStateEstimator::new(EdgeFilterConfig {
                max_part_speed_m_s: limit_m_s,
                chi2_gate: 1e9,
                ..EdgeFilterConfig::default()
            });
            let cam = Isometry3::identity();
            let mut last = None;
            for i in 0..30_u32 {
                let t = f64::from(i) * 0.05;
                let env = make_env(u64::from(i), t, [0.0, 0.03 * t, 0.0], 0.0);
                last = filter.step(t, Some(&env), &cam);
            }
            let est = last.unwrap();
            let v = est.object_normal_vel_world_m_s[1];
            assert!((v - seen_m_s).abs() < 1e-3, "limit {limit_m_s}: {v} m/s");
            assert_eq!(est.velocity_limited, limited, "limit {limit_m_s}");
        }
    }

    #[test]
    fn support_and_residual_pass_through_estimator() {
        let mut filter = EdgeStateEstimator::new(EdgeFilterConfig::default());
        let cam_pose = Isometry3::identity();
        let env = make_env_with_quality(1, 0.0, [0.0, 0.0, 0.0], 0.0, 0.58, 2.35, None);
        let est = filter.step(0.02, Some(&env), &cam_pose).unwrap();
        assert!((est.observation.support - 0.58).abs() < 1e-9);
        assert!((est.observation.residual_rms_px - 2.35).abs() < 1e-9);
    }

    #[test]
    fn a_refused_frame_never_becomes_the_anchor() {
        let mut filter = EdgeStateEstimator::new(EdgeFilterConfig::default());
        let cam = Isometry3::identity();
        let ahead = make_env(1, 0.05, [0.0; 3], 0.0);
        for t in [0.0, 0.01, 0.02, 0.05, 0.1] {
            assert!(filter.step(t, Some(&ahead), &cam).is_none(), "t = {t}");
        }
    }

    #[test]
    fn a_clock_that_jumps_back_drops_the_anchor() {
        let mut filter = EdgeStateEstimator::new(EdgeFilterConfig::default());
        let cam = Isometry3::identity();
        let env = make_env(1, 5.0, [0.0; 3], 0.0);
        assert!(filter.step(5.02, Some(&env), &cam).is_some());
        // No backward extrapolation, neither far back nor within the horizon.
        assert!(filter.step(4.0, None, &cam).is_none());
        assert!(filter.step(4.01, None, &cam).is_none());
        // It starts again from a frame of the new time base.
        let env = make_env(2, 4.02, [0.0; 3], 0.0);
        assert!(filter.step(4.03, Some(&env), &cam).is_some());
    }

    #[test]
    fn a_time_that_is_not_a_number_gives_no_estimate_and_hides_no_jump() {
        let mut filter = EdgeStateEstimator::new(EdgeFilterConfig::default());
        let cam_pose = Isometry3::identity();
        let env = make_env(1, 10.0, [0.0; 3], 0.0);
        assert!(filter.step(10.0, Some(&env), &cam_pose).is_some());
        assert!(filter.step(f64::NAN, Some(&env), &cam_pose).is_none());
        // The clock went back by 5 s meanwhile: the old edge is no anchor for it.
        assert!(filter.step(5.0, None, &cam_pose).is_none());
    }

    /// One number of a frame that is not finite, in the first frame or in a later one. The filter
    /// takes no such frame, and the good frames before and after it give the edge at y = 0.02 m.
    #[test]
    fn a_frame_with_a_number_that_is_not_finite_leaves_the_filter_alone() {
        type Spoil = fn(&mut LocalEdgeObservation, f64);
        let spoils: [(&str, Spoil); 5] = [
            ("edge point", |obs, x| obs.edge_point_world_m[1] = x),
            ("tangent", |obs, x| obs.tangent_world[0] = x),
            ("normal", |obs, x| obs.normal_world[1] = x),
            ("curvature", |obs, x| obs.curvature_inv_mm = x),
            ("variance", |obs, x| {
                obs.covariance = Some(TaskCovariance2D {
                    var_lat_mm2: x,
                    var_yaw_deg2: 0.5,
                    cov_lat_yaw: 0.0,
                    measurement_sigma_lat_mm: 0.25,
                    calibration_sigma_lat_mm: 0.15,
                    measurement_sigma_yaw_deg: 0.7,
                    calibration_sigma_yaw_deg: 0.05,
                    saturated_station_frac: 0.0,
                });
            }),
        ];
        let cam = Isometry3::identity();
        for (what, spoil) in spoils {
            for x in [f64::NAN, f64::INFINITY] {
                for bad_seq in [0, 2] {
                    let mut filter = EdgeStateEstimator::new(EdgeFilterConfig::default());
                    for seq in 0..5_u64 {
                        let t = seq as f64 * 0.05;
                        let mut env = make_env(seq, t, [0.0, 0.02, 0.0], 0.0);
                        if seq == bad_seq {
                            spoil(env.payload.as_mut().unwrap(), x);
                        }
                        let what = format!("{what} {x}, frame {seq}, bad frame {bad_seq}");
                        let Some(est) = filter.step(t, Some(&env), &cam) else {
                            assert!(seq == 0 && bad_seq == 0, "{what}: no estimate");
                            continue;
                        };
                        let y = est.observation.edge_point_world_m[1];
                        assert!((y - 0.02).abs() < 1e-9, "{what}: y = {y} m");
                        assert_eq!(est.is_predicted, seq == bad_seq, "{what}");
                        let variance = est.observation.covariance.unwrap().var_lat_mm2;
                        assert!(variance.is_finite(), "{what}: {variance} mm2");
                    }
                }
            }
        }
    }
}
