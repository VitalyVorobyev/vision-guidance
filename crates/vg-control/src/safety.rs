//! Conservative observation-loss and staleness safety monitor (`Hold` -> `Stopped`).

use serde::{Deserialize, Serialize};
use vg_core::{ControllerStatus, ObservationEnvelope, ObservationStatus};

const STALE_EPS: f64 = 1e-9;

const fn default_stale_clear_margin_s() -> f64 {
    0.02
}

const fn default_min_hold_s() -> f64 {
    0.03
}

/// Thresholds governing conservative `Hold` and latched `Stopped` transitions.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct SafetyConfig {
    /// Maximum allowable age `t_sim - capture_time_s` before entering `Hold` (s).
    pub max_stale_s: f64,
    /// Continuous loss/staleness duration before latching `Stopped` (s).
    pub max_dropout_s: f64,
    /// Staleness hysteresis margin below `max_stale_s` required before exiting stale `Hold` (s).
    #[serde(default = "default_stale_clear_margin_s")]
    pub stale_clear_margin_s: f64,
    /// Minimum dwell time in `Hold` before returning to healthy tracking (s).
    #[serde(default = "default_min_hold_s")]
    pub min_hold_s: f64,
}

impl Default for SafetyConfig {
    fn default() -> Self {
        Self {
            max_stale_s: 0.25,
            max_dropout_s: 0.50,
            stale_clear_margin_s: default_stale_clear_margin_s(),
            min_hold_s: default_min_hold_s(),
        }
    }
}

/// Stateful monitor tracking observation freshness and latching `Stopped` on prolonged loss.
#[derive(Clone, Debug)]
pub struct SafetyMonitor {
    cfg: SafetyConfig,
    lost_since_s: Option<f64>,
    latched_stop_reason: Option<String>,
    has_seen_healthy: bool,
    in_stale_hold: bool,
}

impl SafetyMonitor {
    /// Create a new safety monitor.
    #[must_use]
    pub const fn new(cfg: SafetyConfig) -> Self {
        Self {
            cfg,
            lost_since_s: None,
            latched_stop_reason: None,
            has_seen_healthy: false,
            in_stale_hold: false,
        }
    }

    /// Explicitly reset loss timers and any latched `Stopped` state.
    pub fn reset(&mut self) {
        self.lost_since_s = None;
        self.latched_stop_reason = None;
        self.has_seen_healthy = false;
        self.in_stale_hold = false;
    }

    /// Clear any transient loss timer (used after acquiring initial seam lock-on).
    pub fn clear_loss_timer(&mut self) {
        self.lost_since_s = None;
        self.in_stale_hold = false;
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

    /// Whether an exposure at `capture_time_s` is recent enough to act on at `t_sim`
    /// (`max_stale_s`, without hysteresis). `false` for a non-finite age.
    #[must_use]
    pub fn is_fresh(&self, t_sim: f64, capture_time_s: f64) -> bool {
        t_sim - capture_time_s <= self.cfg.max_stale_s + STALE_EPS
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

        let clear_thresh_s = (self.cfg.max_stale_s - self.cfg.stale_clear_margin_s).max(0.0);
        let unhealthy_reason = if !has_payload || !status.is_usable() {
            Some(format!("observation {status:?}"))
        } else if latest.is_some_and(|env| !(t_sim - env.capture_time_s).is_finite()) {
            // `NaN.max(0.0)` is 0, so without this an unknown age would count as fresh.
            Some("observation has no finite capture time".to_owned())
        } else if age_s > self.cfg.max_stale_s + STALE_EPS {
            self.in_stale_hold = true;
            Some(format!(
                "observation stale ({:.1} ms > {:.1} ms)",
                age_s * 1000.0,
                self.cfg.max_stale_s * 1000.0
            ))
        } else if self.has_seen_healthy && self.in_stale_hold && age_s > clear_thresh_s + STALE_EPS
        {
            Some(format!(
                "observation stale hysteresis ({:.1} ms > {:.1} ms)",
                age_s * 1000.0,
                clear_thresh_s * 1000.0
            ))
        } else if self.has_seen_healthy
            && let Some(start) = self.lost_since_s
            && (t_sim - start) < self.cfg.min_hold_s - STALE_EPS
        {
            Some(format!(
                "minimum hold dwell ({:.1} ms < {:.1} ms)",
                (t_sim - start) * 1000.0,
                self.cfg.min_hold_s * 1000.0
            ))
        } else {
            None
        };

        if let Some(reason) = unhealthy_reason {
            let start = *self.lost_since_s.get_or_insert(t_sim);
            let lost_dur = t_sim - start;
            if lost_dur >= self.cfg.max_dropout_s - STALE_EPS {
                let stop_msg = format!(
                    "latched stop after {:.2} s without usable observation ({reason})",
                    lost_dur
                );
                self.latched_stop_reason = Some(stop_msg.clone());
                return Err((ControllerStatus::Stopped, stop_msg));
            }
            return Err((ControllerStatus::Hold, reason));
        }

        self.has_seen_healthy = true;
        self.in_stale_hold = false;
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
    fn transitions_hold_to_latched_stop_and_resets_cleanly() {
        let mut mon = SafetyMonitor::new(SafetyConfig {
            max_stale_s: 0.2,
            max_dropout_s: 0.3,
            ..SafetyConfig::default()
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

        // Once latched Stopped, even a recovered observation stays Stopped until reset.
        assert_eq!(
            mon.check(0.5, Some(&obs(0.5, ObservationStatus::Valid, Some(1))))
                .unwrap_err()
                .0,
            ControllerStatus::Stopped
        );

        mon.reset();
        assert!(mon.latched_stop_reason().is_none());
        assert!(
            mon.check(0.55, Some(&obs(0.55, ObservationStatus::Valid, Some(1))))
                .is_ok()
        );
    }

    #[test]
    fn staleness_hysteresis_prevents_boundary_chatter() {
        let mut mon = SafetyMonitor::new(SafetyConfig::default());
        let mut latest = obs(0.0, ObservationStatus::Valid, Some(1));
        let mut statuses = Vec::new();
        for step in 0..85 {
            let t = f64::from(step) * 0.01;
            // 25 Hz frames arriving at 240 ms delay (e.g. t=0.24 has cap=0.00, t=0.28 has cap=0.04)
            if step >= 24 && (step - 24) % 4 == 0 {
                let cap = t - 0.24;
                latest = obs(cap, ObservationStatus::Delayed, Some(1));
            }
            let st = match mon.check(t, Some(&latest)) {
                Ok(_) => ControllerStatus::Tracking,
                Err((s, _)) => s,
            };
            statuses.push(st);
            if st == ControllerStatus::Stopped {
                break;
            }
        }
        // Count transitions between Tracking and Hold after first Hold onset.
        let first_hold = statuses
            .iter()
            .position(|&s| s == ControllerStatus::Hold)
            .expect("expected Hold under 240 ms delay + 40 ms period");
        let hold_to_track = statuses[first_hold..]
            .windows(2)
            .filter(|w| w[0] == ControllerStatus::Hold && w[1] == ControllerStatus::Tracking)
            .count();
        assert_eq!(
            hold_to_track, 0,
            "expected monotonic Hold -> Stopped without chatter, got transitions: {statuses:?}"
        );
        assert_eq!(statuses.last().copied(), Some(ControllerStatus::Stopped));
    }

    #[test]
    fn non_finite_capture_time_is_not_fresh() {
        let mut mon = SafetyMonitor::new(SafetyConfig::default());
        let bad = obs(f64::NAN, ObservationStatus::Valid, Some(1));
        assert_eq!(
            mon.check(0.1, Some(&bad)).unwrap_err().0,
            ControllerStatus::Hold
        );
    }
}
