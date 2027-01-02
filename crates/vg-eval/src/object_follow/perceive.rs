//! One captured frame on its way through the perceiver, with what the log and the scoring need of it.

use anyhow::Result;
use vg_core::{ObjectTrackState, StaticViewStep};
use vg_runtime::{PartFollowFrame, PartFollowUpdate, PartView};
use vision_metrology::Image;

use crate::sim_loop::{LoopKernel, Stage as TimedStage, StepCtx};

use super::ObjectFollowMode;

impl ObjectFollowMode<'_> {
    pub(super) fn perceive(
        &mut self,
        k: &LoopKernel<'_>,
        s: &StepCtx,
        view: &PartView,
        img: &Image<u8>,
    ) -> Result<PartFollowUpdate> {
        let clock = k.stages.start();
        let mut update = self.host.perceive(&PartFollowFrame {
            capture_time_s: s.cap_stamp_s,
            view,
            image: img,
        })?;
        // The tracking that refines the result of a search counts as a part of the search.
        let stage = match &update.search {
            Some(_) => TimedStage::Detect,
            None => TimedStage::Track,
        };
        k.stages.stop(stage, clock);
        self.overlay = update.overlay.take();
        self.count(&update);
        let seen = update.observation.payload.as_ref();
        let seen = seen.map(|part| part.camera_se3_object);
        if let Some(st) = self.stat.as_mut() {
            if let Some(search) = &update.search
                && st.first_detection.is_none()
            {
                let best = search.candidates.first();
                let best = best.map(|c| c.est_world_se3_object);
                st.first_detection = Some((search.ambiguous || best.is_none(), best));
            }
            let blind = update.hidden_by_arm;
            st.view = Some(StaticViewStep {
                captured: true,
                visible_fraction: update.visible_fraction,
                n_masked: update.masked_samples,
                blind,
                blind_reason: blind.then(|| "occluded by robot".to_owned()),
                ..StaticViewStep::default()
            });
        }
        self.score_static_occlusion(k, s, view.arm.as_ref(), seen.as_ref());
        Ok(update)
    }

    /// Count the frame by what came of it, and keep what a search weighed for the step record.
    fn count(&mut self, update: &PartFollowUpdate) {
        if let Some(search) = &update.search {
            self.frames.detections += 1;
            self.detection_this_step = true;
            if search.ambiguous {
                self.frames.ambiguous += 1;
            }
            self.detect_evidence = Some(search.clone());
        }
        let seen = update.observation.payload.as_ref();
        match seen.map(|part| part.track_state) {
            Some(ObjectTrackState::Tracked) => self.frames.tracked += 1,
            Some(ObjectTrackState::Degraded) => self.frames.degraded += 1,
            _ => self.frames.lost += 1,
        }
    }
}
