//! Uncertainty-aware gating, curvature/speed smoothing, and Kalman gain scaling.

use serde::{Deserialize, Serialize};
use vg_core::frames::wrap_angle_rad;
use vg_core::{ControllerStatus, LocalEdgeObservation};

/// Policy governing how propagated [`TaskCovariance2D`] modulates control commands.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum UncertaintyPolicy {
    /// Fixed gains & curvature-only slowdown (Phase 1 baseline).
    #[default]
    Nominal,
    /// Threshold heuristic gating on raw `support` and `residual_rms_px`.
    HeuristicConfidenceGate,
    /// Full covariance-aware speed modulation, curvature/speed smoothing,
    /// Kalman lateral gain weighting, Huber Mahalanobis outlier attenuation,
    /// and `max_sigma_lat_mm` observability guard.
    CovarianceAware,
}

/// Action returned by [`MeasurementConsistencyGate::evaluate`] for one control cycle.
#[derive(Clone, Debug)]
pub enum UncertaintyDecision {
    /// Proceed with tracking using smoothed curvature & uncertainty-scaled gains/speed.
    Accept {
        /// Smoothed signed curvature (1/mm).
        curvature_inv_mm: f64,
        /// Additive speed slowdown term from uncertainty in `1 / (1 + k*k + term)`.
        speed_uncertainty_term: f64,
        /// Lateral proportional gain scale factor in `(0, 1]`.
        gain_scale: f64,
    },
    /// Hold due to genuine loss of observability (`total_sigma_lat > max_sigma_lat_mm`).
    Hold {
        /// Controller status (`ControllerStatus::Hold`).
        status: ControllerStatus,
        /// Diagnostic reason string.
        reason: String,
    },
}

/// Stateful sequence-deduplicated Mahalanobis gate on consecutive frame-to-frame
/// measurement changes (not a Kalman filter innovation) and covariance modulator.
#[derive(Clone, Debug)]
pub struct MeasurementConsistencyGate {
    last_seq: Option<u64>,
    last_time_s: Option<f64>,
    last_lat_mm: Option<f64>,
    last_yaw_rad: Option<f64>,
    filtered_curvature_inv_mm: f64,
    filtered_speed_term: f64,
    consecutive_outlier_frames: usize,
    last_decision: Option<UncertaintyDecision>,
}

impl Default for MeasurementConsistencyGate {
    fn default() -> Self {
        Self::new()
    }
}

impl MeasurementConsistencyGate {
    /// Create a fresh measurement consistency gate.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            last_seq: None,
            last_time_s: None,
            last_lat_mm: None,
            last_yaw_rad: None,
            filtered_curvature_inv_mm: 0.0,
            filtered_speed_term: 0.0,
            consecutive_outlier_frames: 0,
            last_decision: None,
        }
    }

    /// Evaluate the observation at sequence `obs_seq` under `policy`.
    #[allow(clippy::too_many_arguments)]
    pub fn evaluate(
        &mut self,
        t_sim: f64,
        obs_seq: u64,
        obs: &LocalEdgeObservation,
        policy: UncertaintyPolicy,
        uncertainty_slowdown_per_mm: f64,
        max_sigma_lat_mm: f64,
        mahalanobis_gate_sq: f64,
        prior_sigma_lat_mm: f64,
    ) -> UncertaintyDecision {
        match policy {
            UncertaintyPolicy::Nominal => UncertaintyDecision::Accept {
                curvature_inv_mm: obs.curvature_inv_mm,
                speed_uncertainty_term: 0.0,
                gain_scale: 1.0,
            },
            UncertaintyPolicy::HeuristicConfidenceGate => {
                if obs.support < 0.72 || obs.residual_rms_px > 1.8 {
                    UncertaintyDecision::Hold {
                        status: ControllerStatus::Hold,
                        reason: format!(
                            "heuristic confidence gate hold (support={:.2}, rms={:.2}px)",
                            obs.support, obs.residual_rms_px
                        ),
                    }
                } else {
                    UncertaintyDecision::Accept {
                        curvature_inv_mm: obs.curvature_inv_mm,
                        speed_uncertainty_term: 0.0,
                        gain_scale: 1.0,
                    }
                }
            }
            UncertaintyPolicy::CovarianceAware => {
                let cov = obs.covariance.unwrap_or_default();
                let total_sigma_lat = cov.var_lat_mm2.sqrt();
                if total_sigma_lat > max_sigma_lat_mm {
                    let hold = UncertaintyDecision::Hold {
                        status: ControllerStatus::Hold,
                        reason: format!(
                            "uncertainty exceeds safety bound (sigma_lat={:.2}mm > {:.2}mm)",
                            total_sigma_lat, max_sigma_lat_mm
                        ),
                    };
                    self.last_seq = Some(obs_seq);
                    self.last_decision = Some(hold.clone());
                    return hold;
                }

                // Only update filter/gating state once per new camera frame sequence.
                if self.last_seq == Some(obs_seq)
                    && let Some(prev) = &self.last_decision
                {
                    return prev.clone();
                }

                let obs_yaw_rad = obs.tangent_world[1].atan2(obs.tangent_world[0]);
                let dt = self.last_time_s.map_or(0.05, |tp| (t_sim - tp).max(0.01));

                let mut huber_scale = 1.0_f64;
                if let (Some(prev_lat), Some(prev_yaw)) = (self.last_lat_mm, self.last_yaw_rad) {
                    let d_lat_mm = obs.lateral_error_mm - prev_lat;
                    let d_yaw_deg = wrap_angle_rad(obs_yaw_rad - prev_yaw).to_degrees();

                    let motion_allowance_mm = 30.0 * dt + 0.5;
                    let motion_allowance_deg = 25.0 * dt + 1.0;
                    // Static calibration bias cancels between consecutive frames, so gate against random
                    // measurement variance plus expected motion step.
                    let meas_var_lat = cov.measurement_sigma_lat_mm.powi(2).max(1e-4);
                    let meas_var_yaw = if cov.measurement_sigma_yaw_deg > 0.0 {
                        cov.measurement_sigma_yaw_deg.powi(2)
                    } else {
                        cov.var_yaw_deg2
                    };
                    let s_lat = meas_var_lat + motion_allowance_mm * motion_allowance_mm;
                    let s_yaw = meas_var_yaw + motion_allowance_deg * motion_allowance_deg;

                    let dm_sq = (d_lat_mm * d_lat_mm) / s_lat.max(1e-6)
                        + (d_yaw_deg * d_yaw_deg) / s_yaw.max(1e-6);

                    if dm_sq > mahalanobis_gate_sq && self.consecutive_outlier_frames < 2 {
                        huber_scale = (mahalanobis_gate_sq / dm_sq).sqrt().clamp(0.20, 1.0);
                        self.consecutive_outlier_frames += 1;
                    } else {
                        self.consecutive_outlier_frames = 0;
                    }
                }

                // Anchor accepted reference unless outlier attenuation fired.
                if huber_scale > 0.5 || self.last_lat_mm.is_none() {
                    self.last_lat_mm = Some(obs.lateral_error_mm);
                    self.last_yaw_rad = Some(obs_yaw_rad);
                }

                // Keep unlagged curvature on clean observations; only blend during outlier attenuation.
                self.filtered_curvature_inv_mm = if self.last_seq.is_some() && huber_scale < 0.99 {
                    0.75 * obs.curvature_inv_mm + 0.25 * self.filtered_curvature_inv_mm
                } else {
                    obs.curvature_inv_mm
                };

                let glare_boost = 1.0 + 3.0 * cov.saturated_station_frac;
                let eff_meas_var = (cov.measurement_sigma_lat_mm * glare_boost).powi(2);
                let prior_var = prior_sigma_lat_mm.max(0.2).powi(2);
                let kalman_scale = (prior_var / (prior_var + eff_meas_var)).clamp(0.75, 1.0);
                let gain_scale = (kalman_scale * huber_scale).clamp(0.20, 1.0);

                let raw_speed_term =
                    uncertainty_slowdown_per_mm * cov.measurement_sigma_lat_mm * glare_boost;
                self.filtered_speed_term = if self.last_seq.is_some() {
                    0.75 * self.filtered_speed_term + 0.25 * raw_speed_term
                } else {
                    raw_speed_term
                };

                self.last_seq = Some(obs_seq);
                self.last_time_s = Some(t_sim);

                let dec = UncertaintyDecision::Accept {
                    curvature_inv_mm: self.filtered_curvature_inv_mm,
                    speed_uncertainty_term: self.filtered_speed_term,
                    gain_scale,
                };
                self.last_decision = Some(dec.clone());
                dec
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use vg_core::TaskCovariance2D;

    use super::*;

    fn sample_obs(sigma_lat_mm: f64, lateral_error_mm: f64) -> LocalEdgeObservation {
        LocalEdgeObservation {
            edge_point_world_m: [0.0, lateral_error_mm * 1e-3, 0.0],
            tangent_world: [1.0, 0.0],
            normal_world: [0.0, 1.0],
            lateral_error_mm,
            curvature_inv_mm: 0.0,
            support: 0.9,
            residual_rms_px: 0.4,
            covariance: Some(TaskCovariance2D {
                var_lat_mm2: sigma_lat_mm * sigma_lat_mm,
                var_yaw_deg2: 0.25,
                cov_lat_yaw: 0.0,
                measurement_sigma_lat_mm: sigma_lat_mm * 0.8,
                calibration_sigma_lat_mm: sigma_lat_mm * 0.6,
                measurement_sigma_yaw_deg: 0.45,
                calibration_sigma_yaw_deg: 0.22,
                saturated_station_frac: 0.0,
            }),
            overlay: None,
            stereo: None,
        }
    }

    #[test]
    fn max_sigma_lat_triggers_observability_hold() {
        let mut gate = MeasurementConsistencyGate::new();
        let obs = sample_obs(4.2, 0.2);
        let dec = gate.evaluate(
            0.1,
            1,
            &obs,
            UncertaintyPolicy::CovarianceAware,
            1.2,
            3.5,
            11.34,
            0.65,
        );
        assert!(matches!(
            dec,
            UncertaintyDecision::Hold {
                status: ControllerStatus::Hold,
                ..
            }
        ));
    }

    #[test]
    fn mahalanobis_outlier_soft_attenuates_gain() {
        let mut gate = MeasurementConsistencyGate::new();
        let clean = sample_obs(0.3, 0.1);
        let _ = gate.evaluate(
            0.0,
            1,
            &clean,
            UncertaintyPolicy::CovarianceAware,
            1.2,
            3.5,
            11.34,
            0.65,
        );

        // Single-frame 15 mm outlier jump triggers Huber attenuation without slamming to Hold.
        let spike = sample_obs(0.3, 15.1);
        let dec = gate.evaluate(
            0.05,
            2,
            &spike,
            UncertaintyPolicy::CovarianceAware,
            1.2,
            3.5,
            11.34,
            0.65,
        );
        match dec {
            UncertaintyDecision::Accept { gain_scale, .. } => {
                assert!(
                    gain_scale < 0.5,
                    "expected gain_scale < 0.5, got {gain_scale}"
                );
            }
            UncertaintyDecision::Hold { reason, .. } => panic!("unexpected Hold: {reason}"),
        }
    }
}
