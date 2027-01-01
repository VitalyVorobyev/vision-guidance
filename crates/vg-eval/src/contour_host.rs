//! The contour task of `vg-runtime` inside a simulated run. It passes the calls on, and the results of
//! the images reach the guide as late as the scenario says.

use std::collections::VecDeque;

use anyhow::Result;
use vg_control::{ContourControlConfig, GuidedPoint};
use vg_core::{DeterministicRng, LocalEdgeObservation, ObservationSummary, RobotCommand};
use vg_perception::GlobalPoseProposal;
use vg_runtime::{
    ContourFrame, ContourGuide, ContourPerceiver, ContourUpdate, ProposalOutcome, RobotState,
};
use vg_sim::{ObservationQueue, TimingPerturbations, Workcell};

use crate::sim_loop::{base_summary, times_at_rest};

#[cfg(test)]
mod tape;

/// Number of control steps for which a command holds. The simulated arm takes one in every step.
const COMMAND_STEPS: f64 = 3.0;

/// Perceiver and guide with the way between them.
pub(crate) struct ContourHost {
    guide: ContourGuide,
    /// `None` if the observations of the run do not come from images.
    perceiver: Option<ContourPerceiver>,
    max_stale_s: f64,
    queue: ObservationQueue<LocalEdgeObservation>,
    /// The updates of the observations in `queue`, in the same order.
    on_the_way: VecDeque<ContourUpdate>,
}

impl ContourHost {
    /// The arm stands at `q0` and has done so for a while.
    pub(crate) fn new(
        cell: &Workcell,
        dt_s: f64,
        q0: &[f64],
        point: GuidedPoint,
        control: ContourControlConfig,
        perceiver: Option<ContourPerceiver>,
    ) -> Result<Self> {
        let guide = ContourGuide::new(
            cell.robot().clone(),
            cell.assumed_calibration().clone(),
            point,
            control,
            COMMAND_STEPS * dt_s,
        )?;
        #[cfg(test)]
        tape::start(&guide, perceiver.as_ref());
        let mut host = Self {
            guide,
            perceiver,
            max_stale_s: control.safety.max_stale_s,
            queue: ObservationQueue::new(),
            on_the_way: VecDeque::new(),
        };
        for t_s in times_at_rest(0.0) {
            host.push_robot_state(t_s, q0)?;
        }
        Ok(host)
    }

    pub(crate) const fn guide(&self) -> &ContourGuide {
        &self.guide
    }

    pub(crate) const fn perceiver(&self) -> Option<&ContourPerceiver> {
        self.perceiver.as_ref()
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

    /// See [`ContourPerceiver::perceive`]; `None` without a perceiver.
    pub(crate) fn perceive(&mut self, frame: &ContourFrame<'_>) -> Result<Option<ContourUpdate>> {
        let Some(perceiver) = &mut self.perceiver else {
            return Ok(None);
        };
        let answer = perceiver.perceive(frame);
        #[cfg(test)]
        tape::record(tape::prepare(|| tape::Call::perceive(frame)), &answer);
        Ok(Some(answer?))
    }

    /// See [`ContourPerceiver::check_proposal`].
    pub(crate) fn check_proposal(
        &mut self,
        t_now_s: f64,
        proposed_at_s: f64,
        proposal: &GlobalPoseProposal,
    ) -> Result<ProposalOutcome> {
        let Some(perceiver) = &mut self.perceiver else {
            return Ok(ProposalOutcome::NotChecked);
        };
        let answer = perceiver.check_proposal(t_now_s, proposed_at_s, proposal);
        #[cfg(test)]
        {
            let call = || tape::Call::Check(t_now_s, proposed_at_s, Box::new(proposal.clone()));
            tape::record(tape::prepare(call), &answer);
        }
        Ok(answer?)
    }

    /// Send the result of an image that was really exposed at `exposed_at_s` on its way to the guide.
    pub(crate) fn send(
        &mut self,
        exposed_at_s: f64,
        timing: &TimingPerturbations,
        rng: &mut DeterministicRng,
        update: ContourUpdate,
    ) {
        let seen = &update.observation;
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
        self.on_the_way.push_back(update);
    }

    /// Hand over to the guide what has arrived by `t_sim`.
    pub(crate) fn deliver(&mut self, t_sim: f64) -> Result<()> {
        while let Some(observation) = self.queue.pop_ready(t_sim) {
            let Some(mut update) = self.on_the_way.pop_front() else {
                break;
            };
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

    /// The newest observation that the guide has, for the log.
    pub(crate) fn summary(&self, t_sim: f64) -> ObservationSummary {
        let newest = self.guide.newest_observation();
        let mut summary = base_summary(t_sim, newest, self.max_stale_s);
        if let Some(status) = self.guide.observation_status(t_sim) {
            summary.status = status;
        }
        summary
    }
}
