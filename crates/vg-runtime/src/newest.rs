//! The newest observation that has arrived.

use vg_control::MAX_CAPTURE_LEAD_S;
use vg_core::{ObservationEnvelope, ObservationStatus};

use crate::robot::TIME_EPS_S;

/// Whether a stamp at `capture_time_s` lies further ahead of `t_now_s` than the controllers accept.
fn is_from_future(t_now_s: f64, capture_time_s: f64) -> bool {
    let lead_s = capture_time_s - t_now_s;
    lead_s.is_nan() || lead_s > MAX_CAPTURE_LEAD_S + TIME_EPS_S
}

/// Status of `observation` at `t_now_s` as a controller sees it: a usable one that is older than
/// `max_age_s`, or stamped more than [`MAX_CAPTURE_LEAD_S`] ahead, is [`ObservationStatus::Stale`].
#[must_use]
pub fn status_at<T>(
    t_now_s: f64,
    observation: &ObservationEnvelope<T>,
    max_age_s: f64,
) -> ObservationStatus {
    let too_old = t_now_s - observation.capture_time_s > max_age_s + TIME_EPS_S;
    if observation.status.is_usable()
        && (too_old || is_from_future(t_now_s, observation.capture_time_s))
    {
        ObservationStatus::Stale
    } else {
        observation.status
    }
}

/// Holds the observation that arrived last. A controller works from it until the next one comes.
#[derive(Clone, Debug)]
pub struct NewestObservation<T> {
    latest: Option<ObservationEnvelope<T>>,
    /// The stamp of `latest` was too far ahead when it was put in. The controllers refuse such a
    /// frame for good, also when its lead has shrunk.
    from_future: bool,
}

impl<T> Default for NewestObservation<T> {
    fn default() -> Self {
        Self {
            latest: None,
            from_future: false,
        }
    }
}

impl<T> NewestObservation<T> {
    /// Take the place of the one before, with `t_now_s` as the time of arrival. Its stamp is judged now.
    pub fn put(&mut self, t_now_s: f64, observation: ObservationEnvelope<T>) {
        self.from_future = is_from_future(t_now_s, observation.capture_time_s);
        self.latest = Some(observation);
    }

    /// The newest observation, whatever its status and age.
    #[must_use]
    pub const fn latest(&self) -> Option<&ObservationEnvelope<T>> {
        self.latest.as_ref()
    }

    /// Whether the time stamp of the newest observation was too far ahead when it arrived.
    pub(crate) const fn came_from_future(&self) -> bool {
        self.from_future
    }

    /// [`status_at`] of the newest observation; `None` before the first. One that arrived with a stamp
    /// from the future stays [`ObservationStatus::Stale`].
    #[must_use]
    pub fn status(&self, t_now_s: f64, max_age_s: f64) -> Option<ObservationStatus> {
        let status = status_at(t_now_s, self.latest.as_ref()?, max_age_s);
        Some(if self.from_future && status.is_usable() {
            ObservationStatus::Stale
        } else {
            status
        })
    }
}
