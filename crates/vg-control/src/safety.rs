//! Conservative observation-loss and staleness safety monitor (`Hold` -> `Stopped`).

use serde::{Deserialize, Serialize};
use vg_core::{CameraId, ControllerStatus, ObservationEnvelope, ObservationStatus};

const STALE_EPS: f64 = 1e-9;

/// Largest lead of a capture time over the control clock that counts as clock jitter (s).
///
/// An exposure cannot be later than the control step that reads it, so a lead means that the
/// camera and robot clocks disagree, by at least that much. The age of such a frame is
/// understated by the disagreement, so the limit also bounds how far a frame can exceed
/// `max_stale_s` unnoticed. 40 ms is one frame period of a 25 Hz camera and covers the 30 ms
/// camera clock offset of the simulated clock-error runs.
pub const MAX_CAPTURE_LEAD_S: f64 = 0.04;

/// Why an exposure stamped `capture_time_s` cannot be used at `t_now_s`, when its stamp lies
/// further in the future than [`MAX_CAPTURE_LEAD_S`]. A lead that is not a number is refused too.
pub(crate) fn future_stamp_reason(t_now_s: f64, capture_time_s: f64) -> Option<String> {
    let lead_s = capture_time_s - t_now_s;
    (lead_s.is_nan() || lead_s > MAX_CAPTURE_LEAD_S + STALE_EPS).then(|| {
        format!(
            "observation time stamp is {:.1} ms ahead of the control clock (limit {:.1} ms)",
            lead_s * 1000.0,
            MAX_CAPTURE_LEAD_S * 1000.0
        )
    })
}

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

/// Why `env` cannot be used with the wrist camera's calibration (`eye_in_hand` intrinsics and
/// hand-eye pose), when another camera took it. The eyes of a wrist stereo pair are other cameras
/// too: each has its own mount pose. A stereo measurement is used by re-expressing it in the
/// wrist camera first.
pub(crate) fn not_the_wrist_camera<T>(env: &ObservationEnvelope<T>) -> Option<String> {
    (env.camera_id != CameraId::EyeInHand).then(|| {
        format!(
            "observation from camera {:?}, but the law uses the wrist camera's calibration",
            env.camera_id
        )
    })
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
    /// (`max_stale_s`, without hysteresis). `false` for a non-finite age and for a capture time
    /// further in the future than [`MAX_CAPTURE_LEAD_S`].
    #[must_use]
    pub fn is_fresh(&self, t_sim: f64, capture_time_s: f64) -> bool {
        t_sim - capture_time_s <= self.cfg.max_stale_s + STALE_EPS
            && future_stamp_reason(t_sim, capture_time_s).is_none()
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
        self.check_with(t_sim, latest, |_| None)
    }

    /// [`Self::check`] with a criterion of the caller: `defect` returns why an otherwise healthy
    /// observation cannot be used. Such an observation counts as lost, so it holds and then
    /// latches `Stopped` after `max_dropout_s` like any other loss.
    pub fn check_with<T>(
        &mut self,
        t_sim: f64,
        latest: Option<&ObservationEnvelope<T>>,
        defect: impl FnOnce(&ObservationEnvelope<T>) -> Option<String>,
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
        } else if let Some(reason) =
            latest.and_then(|env| future_stamp_reason(t_sim, env.capture_time_s))
        {
            Some(reason)
        } else if age_s > self.cfg.max_stale_s + STALE_EPS {
            self.in_stale_hold = true;
            Some(format!(
                "observation stale ({:.1} ms > {:.1} ms)",
                age_s * 1000.0,
                self.cfg.max_stale_s * 1000.0
            ))
        } else if let Some(reason) = latest.and_then(defect) {
            Some(reason)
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

    #[test]
    fn a_capture_time_in_the_future_is_not_fresh() {
        let mut mon = SafetyMonitor::new(SafetyConfig::default());
        // The camera clock runs 10 s ahead of the robot clock: the true age is unknown.
        let ahead = |t: f64| obs(t + 10.0, ObservationStatus::Valid, Some(1));
        assert!(!mon.is_fresh(0.1, 10.1));
        let (status, reason) = mon.check(0.1, Some(&ahead(0.1))).unwrap_err();
        assert_eq!(status, ControllerStatus::Hold);
        assert!(reason.contains("ahead"), "{reason}");
        // It escalates like any other loss.
        assert_eq!(
            mon.check(0.65, Some(&ahead(0.65))).unwrap_err().0,
            ControllerStatus::Stopped
        );
    }

    #[test]
    fn clock_jitter_within_the_tolerance_stays_healthy() {
        let mut mon = SafetyMonitor::new(SafetyConfig::default());
        // 30 ms is the camera-to-robot clock offset the simulated clock-error runs use.
        let early = obs(0.13, ObservationStatus::Valid, Some(1));
        assert!(mon.is_fresh(0.1, 0.13));
        assert!(mon.check(0.1, Some(&early)).is_ok());
    }
}
