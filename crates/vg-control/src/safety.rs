//! Conservative observation-loss and staleness safety monitor (`Hold` -> `Stopped`).

use serde::{Deserialize, Serialize};
use vg_core::{ControllerStatus, ObservationEnvelope, ObservationStatus};

/// Thresholds governing conservative `Hold` and latched `Stopped` transitions.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct SafetyConfig {
    /// Maximum allowable age `t_sim - capture_time_s` before entering `Hold` (s).
    pub max_stale_s: f64,
    /// Continuous loss/staleness duration before latching `Stopped` (s).
    pub max_dropout_s: f64,
}

impl Default for SafetyConfig {
    fn default() -> Self {
        Self {
            max_stale_s: 0.25,
            max_dropout_s: 0.50,
        }
    }
}

/// Stateful monitor tracking observation freshness and latching `Stopped` on prolonged loss.
#[derive(Clone, Debug)]
pub struct SafetyMonitor {
    cfg: SafetyConfig,
    lost_since_s: Option<f64>,
    latched_stop_reason: Option<String>,
}

impl SafetyMonitor {
    /// Create a new safety monitor.
    #[must_use]
    pub const fn new(cfg: SafetyConfig) -> Self {
        Self {
            cfg,
            lost_since_s: None,
            latched_stop_reason: None,
        }
    }

    /// Clear any transient loss timer (used after acquiring initial seam lock-on).
    pub fn clear_loss_timer(&mut self) {
        self.lost_since_s = None;
    }

    /// Explicitly latch a non-recoverable `Stopped` safety state (e.g. search timeout or cross-sensor fault).
    pub fn latch_stop(&mut self, reason: String) {
        if self.latched_stop_reason.is_none() {
            self.latched_stop_reason = Some(reason);
        }
    }

    /// Return the latched stop reason if already stopped.
    #[must_use]
    pub fn latched_stop_reason(&self) -> Option<&str> {
        self.latched_stop_reason.as_deref()
    }

    /// Evaluate observation health at `t_sim`.
    ///
    /// Returns `Ok(effective_status)` when motion is permitted (`Valid` / `Delayed`),
    /// or `Err((ControllerStatus::Hold | Stopped, reason))` when motion must stop.
    pub fn check<T>(
        &mut self,
        t_sim: f64,
        latest: Option<&ObservationEnvelope<T>>,
    ) -> Result<ObservationStatus, (ControllerStatus, String)> {
        if let Some(reason) = &self.latched_stop_reason {
            return Err((ControllerStatus::Stopped, reason.clone()));
        }

        let (status, age_s, has_payload) = match latest {
            None => (ObservationStatus::Lost, 0.0, false),
            Some(env) => (
                env.status,
                (t_sim - env.capture_time_s).max(0.0),
                env.payload.is_some(),
            ),
        };

        let unhealthy_reason = if !has_payload || !status.is_usable() {
            Some(format!("observation {status:?}"))
        } else if age_s > self.cfg.max_stale_s {
            Some(format!(
                "observation stale ({:.1} ms > {:.1} ms)",
                age_s * 1000.0,
                self.cfg.max_stale_s * 1000.0
            ))
        } else {
            None
        };

        if let Some(reason) = unhealthy_reason {
            let start = *self.lost_since_s.get_or_insert(t_sim);
            let lost_dur = t_sim - start;
            if lost_dur >= self.cfg.max_dropout_s {
                let stop_msg = format!(
                    "latched stop after {:.2} s without usable observation ({reason})",
                    lost_dur
                );
                self.latched_stop_reason = Some(stop_msg.clone());
                return Err((ControllerStatus::Stopped, stop_msg));
            }
            return Err((ControllerStatus::Hold, reason));
        }

        self.lost_since_s = None;
        Ok(status)
    }
}

#[cfg(test)]
mod tests {
    use nalgebra::Isometry3;
    use vg_core::CameraId;

    use super::*;

    fn obs(
        capture: f64,
        status: ObservationStatus,
        payload: Option<u8>,
    ) -> ObservationEnvelope<u8> {
        ObservationEnvelope {
            seq: 1,
            camera_id: CameraId::EyeInHand,
            capture_time_s: capture,
            arrival_time_s: capture,
            frame_id: "world".to_owned(),
            assumed_world_se3_camera_at_capture: Isometry3::identity(),
            quality: 1.0,
            status,
            timings: Default::default(),
            payload,
        }
    }

    #[test]
    fn transitions_hold_to_latched_stop() {
        let mut mon = SafetyMonitor::new(SafetyConfig {
            max_stale_s: 0.2,
            max_dropout_s: 0.3,
        });
        assert!(
            mon.check(0.0, Some(&obs(0.0, ObservationStatus::Valid, Some(1))))
                .is_ok()
        );

        let lost = obs(0.1, ObservationStatus::Lost, None);
        assert_eq!(
            mon.check(0.1, Some(&lost)).unwrap_err().0,
            ControllerStatus::Hold
        );
        assert_eq!(
            mon.check(0.3, Some(&lost)).unwrap_err().0,
            ControllerStatus::Hold
        );
        assert_eq!(
            mon.check(0.41, Some(&lost)).unwrap_err().0,
            ControllerStatus::Stopped
        );

        // Once latched Stopped, even a recovered observation stays Stopped.
        assert_eq!(
            mon.check(0.5, Some(&obs(0.5, ObservationStatus::Valid, Some(1))))
                .unwrap_err()
                .0,
            ControllerStatus::Stopped
        );
    }
}
