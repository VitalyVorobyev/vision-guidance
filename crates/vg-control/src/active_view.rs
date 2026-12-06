//! Heuristic 2-DOF active optical glare-tilt rule within the allowed incidence cone
//! to steer away from specular glare lobes and relax back to perpendicular when clear.

use serde::{Deserialize, Serialize};
use vg_core::LocalEdgeObservation;

fn default_max_tilt_rad() -> f64 {
    14.0_f64.to_radians()
}

fn default_target_tilt_rad() -> f64 {
    6.5_f64.to_radians()
}

fn default_max_tilt_rate() -> f64 {
    0.22
}

fn default_glare_trigger() -> f64 {
    0.02
}

fn default_relax_decay() -> f64 {
    0.12
}

/// Configuration for [`GlareTiltController`].
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct ActiveViewpointConfig {
    /// Enable active 2-DOF optical-axis pitch/roll modulation.
    #[serde(default)]
    pub enabled: bool,
    /// Maximum incidence-cone radius around surface normal (rad, `<= 15 deg`).
    #[serde(default = "default_max_tilt_rad")]
    pub max_tilt_rad: f64,
    /// Nominal glare-dodging tilt magnitude within `max_tilt_rad` (rad).
    #[serde(default = "default_target_tilt_rad")]
    pub target_tilt_rad: f64,
    /// Maximum angular slew rate of the viewpoint tilt command (rad/s).
    #[serde(default = "default_max_tilt_rate")]
    pub max_tilt_rate_rad_s: f64,
    /// Glare saturation fraction threshold above which tilt engages.
    #[serde(default = "default_glare_trigger")]
    pub glare_trigger_frac: f64,
    /// Slow decay rate back toward nominal perpendicular view when unobstructed (rad/s).
    #[serde(default = "default_relax_decay")]
    pub relax_rate_rad_s: f64,
}

impl Default for ActiveViewpointConfig {
    fn default() -> Self {
        Self {
            enabled: false,
            max_tilt_rad: default_max_tilt_rad(),
            target_tilt_rad: default_target_tilt_rad(),
            max_tilt_rate_rad_s: default_max_tilt_rate(),
            glare_trigger_frac: default_glare_trigger(),
            relax_rate_rad_s: default_relax_decay(),
        }
    }
}

/// Heuristic cone-clamped 2-DOF glare-dodging tilt rule `[roll_rad, pitch_rad]` in camera frame.
/// This is a fixed-azimuth polarity-flipping rule, not an information-theoretic optimizer.
#[derive(Clone, Debug)]
pub struct GlareTiltController {
    cfg: ActiveViewpointConfig,
    roll_rad: f64,
    pitch_rad: f64,
    target_roll_rad: f64,
    target_pitch_rad: f64,
    last_sat_frac: f64,
    sign_flip_cooldown_s: f64,
    active_sign: f64,
}

impl GlareTiltController {
    /// Construct a new glare tilt controller initialized at zero tilt (`[0, 0]`).
    #[must_use]
    pub const fn new(cfg: ActiveViewpointConfig) -> Self {
        Self {
            cfg,
            roll_rad: 0.0,
            pitch_rad: 0.0,
            target_roll_rad: 0.0,
            target_pitch_rad: 0.0,
            last_sat_frac: 0.0,
            sign_flip_cooldown_s: 0.0,
            active_sign: 1.0,
        }
    }

    /// Current clamped `[roll_rad, pitch_rad]` optical axis tilt offset.
    #[must_use]
    pub const fn current_tilt_rad(&self) -> [f64; 2] {
        [self.roll_rad, self.pitch_rad]
    }

    /// Update the rate-limited optical tilt offset based on propagated glare saturation
    /// and localization variance in `obs`, enforcing `hypot(roll, pitch) <= max_tilt_rad`.
    pub fn update(&mut self, dt_s: f64, obs: &LocalEdgeObservation) -> [f64; 2] {
        if !self.cfg.enabled {
            self.roll_rad = 0.0;
            self.pitch_rad = 0.0;
            return [0.0, 0.0];
        }

        let dt = dt_s.clamp(1e-4, 0.2);
        self.sign_flip_cooldown_s = (self.sign_flip_cooldown_s - dt).max(0.0);

        let (sat_frac, var_lat) = obs
            .covariance
            .map_or((0.0, 0.1), |c| (c.saturated_station_frac, c.var_lat_mm2));

        let cone = self.cfg.max_tilt_rad.min(15.0_f64.to_radians());
        let desired_mag = self.cfg.target_tilt_rad.min(cone);

        if sat_frac >= self.cfg.glare_trigger_frac || var_lat > 0.65 {
            // If glare persisted or worsened despite nonzero tilt, probe the opposite cone azimuth.
            if self.roll_rad.hypot(self.pitch_rad) > 0.06
                && sat_frac > self.last_sat_frac + 0.04
                && self.sign_flip_cooldown_s <= 0.0
            {
                self.active_sign = -self.active_sign;
                self.sign_flip_cooldown_s = 0.35;
            }
            // Split desired tilt across cross-seam roll (major) and slight pitch lookahead skew.
            self.target_roll_rad = self.active_sign * desired_mag * 0.92;
            self.target_pitch_rad = self.active_sign * desired_mag * 0.38;
        } else if sat_frac < self.cfg.glare_trigger_frac * 0.25 {
            // Relax toward nominal perpendicular view at `relax_rate_rad_s` when glare stays clear.
            self.target_roll_rad =
                approach(self.target_roll_rad, 0.0, self.cfg.relax_rate_rad_s * dt);
            self.target_pitch_rad =
                approach(self.target_pitch_rad, 0.0, self.cfg.relax_rate_rad_s * dt);
        }
        self.last_sat_frac = sat_frac;

        let max_step = self.cfg.max_tilt_rate_rad_s * dt;
        self.roll_rad = approach(self.roll_rad, self.target_roll_rad, max_step);
        self.pitch_rad = approach(self.pitch_rad, self.target_pitch_rad, max_step);

        // Hard cone projection: `hypot(roll, pitch) <= max_tilt_rad`.
        let mag = self.roll_rad.hypot(self.pitch_rad);
        if mag > cone && mag > 1e-12 {
            let s = cone / mag;
            self.roll_rad *= s;
            self.pitch_rad *= s;
        }

        [self.roll_rad, self.pitch_rad]
    }
}

fn approach(curr: f64, target: f64, max_delta: f64) -> f64 {
    let diff = target - curr;
    if diff.abs() <= max_delta {
        target
    } else {
        curr + diff.signum() * max_delta
    }
}

#[cfg(test)]
mod tests {
    use vg_core::TaskCovariance2D;

    use super::*;

    fn obs_with_sat(sat_frac: f64) -> LocalEdgeObservation {
        LocalEdgeObservation {
            edge_point_world_m: [0.0, 0.0, 0.0],
            tangent_world: [1.0, 0.0],
            normal_world: [0.0, 1.0],
            lateral_error_mm: 0.0,
            curvature_inv_mm: 0.0,
            support: 0.9,
            residual_rms_px: 0.2,
            covariance: Some(TaskCovariance2D {
                var_lat_mm2: 0.09,
                var_yaw_deg2: 0.25,
                cov_lat_yaw: 0.0,
                measurement_sigma_lat_mm: 0.2,
                calibration_sigma_lat_mm: 0.2,
                measurement_sigma_yaw_deg: 0.4,
                calibration_sigma_yaw_deg: 0.1,
                saturated_station_frac: sat_frac,
            }),
            overlay: None,
            stereo: None,
        }
    }

    #[test]
    fn glare_triggers_tilt_within_cone_and_relaxes_when_clear() {
        let mut ctrl = GlareTiltController::new(ActiveViewpointConfig {
            enabled: true,
            ..ActiveViewpointConfig::default()
        });
        let obs_glare = obs_with_sat(0.15);
        for _ in 0..40 {
            let [r, p] = ctrl.update(0.02, &obs_glare);
            assert!(r.hypot(p) <= ctrl.cfg.max_tilt_rad + 1e-9);
        }
        let mag_glare = ctrl.current_tilt_rad()[0].hypot(ctrl.current_tilt_rad()[1]);
        assert!(mag_glare > 0.05, "expected nonzero tilt under glare");

        let obs_clear = obs_with_sat(0.0);
        for _ in 0..80 {
            let _ = ctrl.update(0.02, &obs_clear);
        }
        let mag_clear = ctrl.current_tilt_rad()[0].hypot(ctrl.current_tilt_rad()[1]);
        assert!(
            mag_clear < 1e-4,
            "expected tilt to relax back to perpendicular view, got {mag_clear:.5}"
        );
    }
}
