//! The way from the perception of a simulated run to its guide.

use std::collections::VecDeque;

use vg_core::{DeterministicRng, ObservationEnvelope};
use vg_sim::{ObservationQueue, TimingPerturbations};

/// Updates of perception that are on their way, late and sometimes lost as the scenario says. `T` is
/// what an observation measures, and `U` the update that it belongs to.
pub(crate) struct Delivery<T, U> {
    queue: ObservationQueue<T>,
    /// The updates of the observations in `queue`, in the same order.
    updates: VecDeque<U>,
}

impl<T: Clone, U> Delivery<T, U> {
    pub(crate) fn new() -> Self {
        Self {
            queue: ObservationQueue::new(),
            updates: VecDeque::new(),
        }
    }

    /// Send `update` with the observation `seen` on its way. The image was really exposed at
    /// `exposed_at_s`, whatever its time stamp says.
    pub(crate) fn send(
        &mut self,
        exposed_at_s: f64,
        timing: &TimingPerturbations,
        rng: &mut DeterministicRng,
        seen: &ObservationEnvelope<T>,
        update: U,
    ) {
        self.queue.push_capture(
            seen.camera_id.clone(),
            exposed_at_s,
            seen.assumed_world_se3_camera_at_capture,
            timing,
            rng,
            seen.status,
            seen.quality,
            seen.payload.clone(),
        );
        self.queue.restamp_latest(seen.capture_time_s);
        self.updates.push_back(update);
    }

    /// The next update that has arrived by `t_sim`, and its observation as it arrives: later, and lost
    /// if the scenario drops it.
    pub(crate) fn next(&mut self, t_sim: f64) -> Option<(U, ObservationEnvelope<T>)> {
        let observation = self.queue.pop_ready(t_sim)?;
        Some((self.updates.pop_front()?, observation))
    }
}
