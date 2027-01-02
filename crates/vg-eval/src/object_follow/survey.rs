//! The G9 scene stage: survey attempts through the understand stage and its latency model,
//! and the truth-side scene report.

use anyhow::Result;
use nalgebra::Isometry3;
use vg_core::{ObjectDetectEvidence, ObservationStatus, OverlayPolyline2D, OverlaySnapshot2D};
use vg_perception::ObjectDetectOutcome;
use vg_runtime::{PartFollowFrame, PartView};
use vg_sim::Workcell;

use crate::frame_sink::EihFrameSink;
use crate::object_scene::{
    SceneRunReport, SceneScore, proposal_rng, proposals_for_frame, scene_instances,
    score_understanding, survey_hint, understand_survey_frame, understand_timing,
    understanding_record,
};
use crate::scenarios::ScenarioConfig;
use crate::sim_loop::{LoopKernel, Stage as TimedStage, StepCtx};

use super::{ObjectFollowMode, Stage};

impl ObjectFollowMode<'_> {
    /// Survey attempt `attempt`: render the survey frame, run the understand stage and send
    /// its result through the pipeline latency model (ADR 0017).
    pub(super) fn survey(
        &mut self,
        k: &mut LoopKernel<'_>,
        s: &StepCtx,
        view: &PartView,
        sink: Option<&mut dyn EihFrameSink>,
        attempt: usize,
    ) -> Result<()> {
        self.frames.total += 1;
        self.frames.detections += 1;
        self.detection_this_step = true;
        let img = self.render(k, s);
        if let Some(sink) = sink {
            sink.on_eih_frame(s.step_idx, s.t_sim, &img);
        }
        let assumed = k.cell.assumed_calibration();
        let hint = survey_hint(k.cfg, assumed)?;
        let Some(sc) = self.scene.as_ref() else {
            return Ok(());
        };
        let source = sc.spec.proposals.clone();
        let teach = sc.teach.clone();
        // Proposals: simulated ones come from the truth here, on the simulation side; only
        // their image regions reach perception.
        let instances = scene_instances(&self.model, s.true_world_se3_object, &sc.distractors);
        let mut prng = proposal_rng(k.cfg.seed, attempt);
        let clock = k.stages.start();
        let (proposals, proposer_latency_s) = proposals_for_frame(
            &source,
            &k.files,
            &img,
            &instances,
            &s.poses.world_se3_cam_eih,
            &self.true_eih,
            &mut prng,
        )?;
        let result = understand_survey_frame(
            &img,
            assumed,
            &self.model,
            &view.world_se3_camera,
            &hint,
            &sc.spec,
            proposals.as_deref(),
            proposer_latency_s,
            &self.spec.tracker,
            teach.as_ref(),
        )?;
        k.stages.stop(TimedStage::Understand, clock);
        let u = &result.understanding;
        let detection = u.detection.as_ref();
        self.detect_evidence =
            detection.map(|det| det.evidence(&view.world_se3_camera, &self.spec.tracker));
        let frame = PartFollowFrame {
            capture_time_s: s.cap_stamp_s,
            view,
            image: &img,
        };
        let mut update = if let Some(chosen) = u.chosen_camera_se3_object() {
            // Refine to a tracked state and covariance, as the cold start does.
            let clock = k.stages.start();
            let update = self.host.perceive_from(&frame, &chosen)?;
            k.stages.stop(TimedStage::Track, clock);
            update
        } else {
            let status = if u.outcome == vg_core::UnderstandOutcome::Ambiguous {
                self.frames.ambiguous += 1;
                ObservationStatus::Ambiguous
            } else {
                ObservationStatus::Lost
            };
            let search = self
                .detect_evidence
                .as_ref()
                .filter(|search| status == ObservationStatus::Ambiguous && search.ambiguous);
            let why = search.and_then(ObjectDetectEvidence::describe_refusal);
            self.host.not_found(&frame, status, why)?
        };
        if update.observation.status.is_usable() {
            self.frames.tracked += 1;
        } else {
            self.frames.lost += 1;
        }
        let resolution = assumed.wrist_camera()?.resolution;
        let mut overlay = update.overlay.take().unwrap_or_else(|| OverlaySnapshot2D {
            width: resolution[0],
            height: resolution[1],
            polylines: Vec::new(),
            points: Vec::new(),
        });
        let outlines = detection.map(ObjectDetectOutcome::candidate_outlines);
        overlay.polylines.extend(outlines.unwrap_or_default());
        for r in &u.proposals {
            let [u0, v0, u1, v1] = r.proposal.box_px;
            overlay.polylines.push(OverlayPolyline2D {
                label: match r.verdict {
                    vg_core::ProposalVerdict::Chosen => "proposal_chosen",
                    _ => "proposal_rejected",
                }
                .to_owned(),
                points: vec![[u0, v0], [u1, v0], [u1, v1], [u0, v1]],
                closed: true,
            });
        }
        self.overlay = Some(overlay);
        let timing = understand_timing(&k.cfg.timing, result.modelled_latency_s);
        self.host.send(s.t_sim, &timing, &mut k.rng, update);
        let record = understanding_record(
            &source,
            attempt,
            s.t_sim,
            &view.world_se3_camera,
            &result,
            self.detect_evidence.clone(),
        );
        if let Some(sc) = self.scene.as_mut() {
            sc.last_est = record.est_world_se3_object;
            sc.last_outcome = Some(record.outcome);
            sc.last_latency_s = record.modelled_latency_s;
            sc.capture_s = s.t_sim;
            sc.record = Some(Box::new(record));
            sc.stage = Stage::Understanding(attempt, s.cap_stamp_s);
            sc.attempts = attempt + 1;
        }
        Ok(())
    }

    /// Truth-side summary of the scene stage (cluttered runs).
    pub(super) fn scene_report(
        &self,
        cell: &Workcell,
        cfg: &ScenarioConfig,
    ) -> Option<SceneRunReport> {
        let sc = self.scene.as_ref()?;
        let truth = self.true_object(cell, cfg, sc.capture_s);
        let distractors: Vec<Isometry3<f64>> =
            sc.distractors.iter().map(|d| d.world_se3_object).collect();
        let (score, error_mm_deg) = match sc.last_outcome {
            Some(o) => {
                let (score, err) =
                    score_understanding(o, sc.last_est.as_ref(), &self.model, &truth, &distractors);
                (Some(score), err)
            }
            None => (None::<SceneScore>, None),
        };
        Some(SceneRunReport {
            source: sc.spec.proposals.kind().to_owned(),
            layout: sc.layout.clone(),
            attempts: sc.attempts,
            score,
            error_mm_deg,
            result_arrival_s: sc.result_arrival_s,
            modelled_latency_s: sc.last_latency_s,
        })
    }
}
