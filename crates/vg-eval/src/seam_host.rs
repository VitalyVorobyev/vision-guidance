//! The seam task of `vg-runtime` inside a simulated run. It passes the calls on, and the results of the
//! images reach the guide as late as the scenario says.

use anyhow::Result;
use vg_control::Surface3dControlConfig;
use vg_core::{DeterministicRng, LocalSurfaceSeamObservation, ObservationSummary, RobotCommand};
use vg_runtime::{RobotState, SeamFrame, SeamGuide, SeamPerceiver, SeamStart, SeamUpdate};
use vg_sim::{TimingPerturbations, Workcell};
use vision_metrology::Image;

use crate::delivery::Delivery;
use crate::sim_loop::{COMMAND_STEPS, base_summary, times_at_rest};

#[cfg(test)]
mod tape;

/// Perceiver and guide with the way between them.
pub(crate) struct SeamHost {
    guide: SeamGuide,
    perceiver: SeamPerceiver,
    max_stale_s: f64,
    on_the_way: Delivery<LocalSurfaceSeamObservation, SeamUpdate>,
}

impl SeamHost {
    /// The arm stands at `q0` and has done so for a while.
    pub(crate) fn new(
        cell: &Workcell,
        dt_s: f64,
        q0: &[f64],
        control: Surface3dControlConfig,
        perceiver: SeamPerceiver,
    ) -> Result<Self> {
        let guide = SeamGuide::new(
            cell.robot().clone(),
            cell.assumed_calibration().clone(),
            control,
            COMMAND_STEPS * dt_s,
        )?;
        #[cfg(test)]
        tape::start(&guide, &perceiver);
        let mut host = Self {
            guide,
            perceiver,
            max_stale_s: control.safety.max_stale_s,
            on_the_way: Delivery::new(),
        };
        for t_s in times_at_rest(0.0) {
            host.push_robot_state(t_s, q0)?;
        }
        Ok(host)
    }

    pub(crate) const fn guide(&self) -> &SeamGuide {
        &self.guide
    }

    /// See [`SeamGuide::approach`].
    pub(crate) fn approach(&mut self, start: &SeamStart) -> Result<()> {
        let answer = self.guide.approach(start);
        #[cfg(test)]
        tape::record(tape::prepare(|| tape::Call::Approach(*start)), &answer);
        Ok(answer?)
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

    /// See [`SeamPerceiver::perceive`].
    pub(crate) fn perceive(&mut self, frame: &SeamFrame<'_>) -> Result<SeamUpdate> {
        let answer = self.perceiver.perceive(frame);
        #[cfg(test)]
        tape::record(tape::prepare(|| tape::Call::perceive(frame)), &answer);
        Ok(answer?)
    }

    /// See [`SeamPerceiver::check_overhead`].
    pub(crate) fn check_overhead(
        &mut self,
        update: &mut SeamUpdate,
        capture_time_s: f64,
        image: &Image<u8>,
    ) -> Result<()> {
        #[cfg(test)]
        let call = tape::prepare(|| tape::Call::overhead(update, capture_time_s, image));
        let answer = self.perceiver.check_overhead(update, capture_time_s, image);
        #[cfg(test)]
        tape::record(call, &(&answer, &*update));
        Ok(answer?)
    }

    /// Send the result of an image that was really exposed at `exposed_at_s` on its way to the guide.
    pub(crate) fn send(
        &mut self,
        exposed_at_s: f64,
        timing: &TimingPerturbations,
        rng: &mut DeterministicRng,
        update: SeamUpdate,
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
