//! The part-following task of `vg-runtime` inside a simulated run. It passes the calls on, and the results
//! of the images reach the guide as late as the scenario says.

use anyhow::Result;
use nalgebra::Isometry3;
use vg_control::ObjectFollowConfig;
use vg_core::{
    DeterministicRng, ObjectModel, ObjectPoseObservation, ObservationStatus, ObservationSummary,
    RobotCommand,
};
use vg_runtime::{
    PartFollowFrame, PartFollowGuide, PartFollowPerceiver, PartFollowUpdate, PartGoal, RobotState,
};
use vg_sim::{TimingPerturbations, Workcell};

use crate::delivery::Delivery;
use crate::sim_loop::{COMMAND_STEPS, base_summary, times_at_rest};

#[cfg(test)]
mod tape;

/// Perceiver and guide with the way between them.
pub(crate) struct PartFollowHost {
    guide: PartFollowGuide,
    perceiver: PartFollowPerceiver,
    max_coast_s: f64,
    on_the_way: Delivery<ObjectPoseObservation, PartFollowUpdate>,
}

impl PartFollowHost {
    /// The arm stands at `q0` and has done so for a while.
    pub(crate) fn new(
        cell: &Workcell,
        dt_s: f64,
        q0: &[f64],
        model: &ObjectModel,
        goal: PartGoal,
        control: ObjectFollowConfig,
        perceiver: PartFollowPerceiver,
    ) -> Result<Self> {
        let guide = PartFollowGuide::new(
            cell.robot().clone(),
            cell.assumed_calibration().clone(),
            model,
            goal,
            control,
            COMMAND_STEPS * dt_s,
        )?;
        #[cfg(test)]
        tape::start(&guide, &perceiver);
        let mut host = Self {
            guide,
            perceiver,
            max_coast_s: control.max_coast_s,
            on_the_way: Delivery::new(),
        };
        for t_s in times_at_rest(0.0) {
            host.push_robot_state(t_s, q0)?;
        }
        Ok(host)
    }

    pub(crate) const fn guide(&self) -> &PartFollowGuide {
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

    /// See [`PartFollowPerceiver::perceive`].
    pub(crate) fn perceive(&mut self, frame: &PartFollowFrame<'_>) -> Result<PartFollowUpdate> {
        let answer = self.perceiver.perceive(frame);
        #[cfg(test)]
        tape::record(tape::prepare(|| tape::Call::perceive(frame, None)), &answer);
        Ok(answer?)
    }

    /// See [`PartFollowPerceiver::perceive_from`].
    pub(crate) fn perceive_from(
        &mut self,
        frame: &PartFollowFrame<'_>,
        camera_se3_part: &Isometry3<f64>,
    ) -> Result<PartFollowUpdate> {
        let answer = self.perceiver.perceive_from(frame, camera_se3_part);
        #[cfg(test)]
        tape::record(
            tape::prepare(|| tape::Call::perceive(frame, Some(*camera_se3_part))),
            &answer,
        );
        Ok(answer?)
    }

    /// See [`PartFollowPerceiver::not_found`].
    pub(crate) fn not_found(
        &mut self,
        frame: &PartFollowFrame<'_>,
        status: ObservationStatus,
        why: Option<String>,
    ) -> Result<PartFollowUpdate> {
        #[cfg(test)]
        let call = tape::prepare(|| {
            let taken = Box::new(tape::Taken::of(frame, None));
            tape::Call::NotFound(taken, status, why.clone())
        });
        let answer = self.perceiver.not_found(frame, status, why);
        #[cfg(test)]
        tape::record(call, &answer);
        Ok(answer?)
    }

    /// Send the result of an image that was really exposed at `exposed_at_s` on its way to the guide.
    pub(crate) fn send(
        &mut self,
        exposed_at_s: f64,
        timing: &TimingPerturbations,
        rng: &mut DeterministicRng,
        update: PartFollowUpdate,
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
        let mut summary = base_summary(t_sim, newest, self.max_coast_s);
        if let Some(status) = self.guide.observation_status(t_sim) {
            summary.status = status;
        }
        summary
    }
}
