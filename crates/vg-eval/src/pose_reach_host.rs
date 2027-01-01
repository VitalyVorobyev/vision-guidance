//! The pose-reach task of `vg-runtime` inside a simulated run. It passes the calls on, and the results
//! of the images reach the guide as late as the scenario says.

use anyhow::Result;
use vg_control::PoseReachTask;
use vg_core::{DeterministicRng, ObservationSummary, PointSetObservation, RobotCommand};
use vg_runtime::{
    PoseReachControl, PoseReachFrame, PoseReachGuide, PoseReachPerceiver, PoseReachUpdate,
    RobotState,
};
use vg_sim::{TimingPerturbations, Workcell};

use crate::delivery::Delivery;
use crate::sim_loop::{COMMAND_STEPS, base_summary, times_at_rest};

#[cfg(test)]
mod tape;

/// Perceiver and guide with the way between them.
pub(crate) struct PoseReachHost {
    guide: PoseReachGuide,
    /// `None` if the run has no images.
    perceiver: Option<PoseReachPerceiver>,
    max_age_s: f64,
    on_the_way: Delivery<PointSetObservation, PoseReachUpdate>,
}

impl PoseReachHost {
    /// The arm stands at `q0` and has done so for a while.
    pub(crate) fn new(
        cell: &Workcell,
        dt_s: f64,
        q0: &[f64],
        task: PoseReachTask,
        control: PoseReachControl,
        perceiver: Option<PoseReachPerceiver>,
    ) -> Result<Self> {
        let guide = PoseReachGuide::new(
            cell.robot().clone(),
            cell.assumed_calibration().clone(),
            task,
            control,
            COMMAND_STEPS * dt_s,
        )?;
        #[cfg(test)]
        tape::start(&guide, perceiver.as_ref());
        let mut host = Self {
            guide,
            perceiver,
            max_age_s: control.max_age_s(),
            on_the_way: Delivery::new(),
        };
        for t_s in times_at_rest(0.0) {
            host.push_robot_state(t_s, q0)?;
        }
        Ok(host)
    }

    pub(crate) const fn guide(&self) -> &PoseReachGuide {
        &self.guide
    }

    /// The robot reports the angles `q` at `t_s`.
    pub(crate) fn push_robot_state(&mut self, t_s: f64, q: &[f64]) -> Result<()> {
        let state = RobotState { t_s, q: q.to_vec() };
        #[cfg(test)]
        let call = tape::prepare(|| tape::Call::State(state.clone()));
        let answer = self.guide.push_robot_state(state);
        #[cfg(test)]
        tape::record(call, &answer);
        Ok(answer?)
    }

    /// See [`PoseReachPerceiver::perceive`]; `None` without a perceiver. Only runs on images call it, so
    /// a program without them contains no image processing.
    pub(crate) fn perceive(&self, frame: &PoseReachFrame<'_>) -> Result<Option<PoseReachUpdate>> {
        let Some(perceiver) = &self.perceiver else {
            return Ok(None);
        };
        let answer = perceiver.perceive(frame);
        #[cfg(test)]
        tape::record(tape::prepare(|| tape::Call::perceive(frame)), &answer);
        Ok(Some(answer?))
    }

    /// Send the result of an image that was really exposed at `exposed_at_s` on its way to the guide.
    pub(crate) fn send(
        &mut self,
        exposed_at_s: f64,
        timing: &TimingPerturbations,
        rng: &mut DeterministicRng,
        update: PoseReachUpdate,
    ) {
        let seen = update.observation.clone();
        self.on_the_way
            .send(exposed_at_s, timing, rng, &seen, update);
    }

    /// Hand over to the guide what has arrived by `t_sim`.
    pub(crate) fn deliver(&mut self, t_sim: f64) -> Result<()> {
        while let Some((mut update, observation)) = self.on_the_way.next(t_sim) {
            update.observation = observation;
            #[cfg(test)]
            let call = tape::prepare(|| tape::Call::Update(t_sim, Box::new(update.clone())));
            let answer = self.guide.push_update(t_sim, update);
            #[cfg(test)]
            tape::record(call, &answer);
            answer?;
        }
        Ok(())
    }

    /// The command for `t_sim`.
    pub(crate) fn command(&mut self, t_sim: f64) -> Result<RobotCommand> {
        let answer = self.guide.command(t_sim);
        #[cfg(test)]
        tape::record(tape::prepare(|| tape::Call::Command(t_sim)), &answer);
        Ok(answer?.command)
    }

    /// The observation that the last command followed, for the log.
    pub(crate) fn summary(&self, t_sim: f64) -> ObservationSummary {
        if let Some(filtered) = self.guide.filtered_observation() {
            return ObservationSummary {
                is_predicted: true,
                ..base_summary(t_sim, Some(filtered), self.max_age_s)
            };
        }
        let mut summary = base_summary(t_sim, self.guide.newest_observation(), self.max_age_s);
        if let Some(status) = self.guide.observation_status(t_sim) {
            summary.status = status;
        }
        summary
    }
}
