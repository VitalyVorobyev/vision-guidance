//! The G9 scene stage: survey attempts through the understand stage and its latency model,
//! and the truth-side scene report.

use anyhow::Result;
use nalgebra::Isometry3;
use vg_core::{ObjectPoseObservation, ObservationStatus, OverlayPolyline2D, OverlaySnapshot2D};
use vg_perception::track_object_pose;
use vg_sim::Workcell;

use crate::frame_sink::EihFrameSink;
use crate::object_scene::{
    SceneRunReport, SceneScore, proposal_rng, proposals_for_frame, scene_instances,
    score_understanding, survey_hint, understand_survey_frame, understand_timing,
    understanding_record,
};
use crate::scenarios::ScenarioConfig;
use crate::sim_loop::{Capture, LoopKernel, Stage as TimedStage, StepCtx};

use super::perceive::overlay_of;
use super::{ObjectFollowMode, Stage};

impl ObjectFollowMode<'_> {
    /// Survey attempt `attempt`: render the survey frame, run the understand stage and send
    /// its result through the pipeline latency model (ADR 0017).
    pub(super) fn survey(
        &mut self,
        k: &mut LoopKernel<'_>,
        s: &StepCtx,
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
            &s.assumed_cam_cap,
            &hint,
            &sc.spec,
            proposals.as_deref(),
            proposer_latency_s,
            &self.spec.tracker,
            teach.as_ref(),
        )?;
        k.stages.stop(TimedStage::Understand, clock);
        let u = &result.understanding;
        if let Some(det) = &u.detection {
            self.record_detection(det, s, None);
        }
        let mut status = match u.outcome {
            vg_core::UnderstandOutcome::Found => ObservationStatus::Valid,
            vg_core::UnderstandOutcome::Ambiguous => ObservationStatus::Ambiguous,
            vg_core::UnderstandOutcome::NotFound => ObservationStatus::Lost,
        };
        let (mut quality, mut payload) = (0.0, None);
        let resolution = assumed.inner().eye_in_hand.resolution;
        let mut overlay = OverlaySnapshot2D {
            width: resolution[0],
            height: resolution[1],
            polylines: std::mem::take(&mut self.candidate_outlines),
            points: Vec::new(),
        };
        if let Some(chosen) = u.chosen_camera_se3_object() {
            // Refine to a tracked state and covariance, as the cold start does.
            let clock = k.stages.start();
            let out = track_object_pose(&img, assumed, &self.model, &chosen, &self.spec.tracker)?;
            k.stages.stop(TimedStage::Track, clock);
            if out.state.is_usable() {
                quality = out.inlier_ratio;
                let fit = overlay_of(&out, resolution);
                overlay.polylines.splice(0..0, fit.polylines);
                overlay.points = fit.points;
                payload = Some(ObjectPoseObservation {
                    object_id: self.model.id.clone(),
                    camera_se3_object: out.camera_se3_object,
                    covariance: out.covariance,
                    inlier_ratio: out.inlier_ratio,
                    residual_px: out.residual_px,
                    n_samples: out.n_samples,
                    symmetry_index: 0,
                    track_state: out.state,
                });
                self.frames.tracked += 1;
            } else {
                status = ObservationStatus::Lost;
                self.frames.lost += 1;
            }
        } else {
            if u.outcome == vg_core::UnderstandOutcome::Ambiguous {
                self.frames.ambiguous += 1;
            }
            self.frames.lost += 1;
        }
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
        self.channel.push_with(
            &timing,
            &mut k.rng,
            Capture::eih(s, status, quality, payload),
        );
        let record = understanding_record(
            &source,
            attempt,
            s.t_sim,
            &s.assumed_cam_cap,
            &result,
            self.detect_evidence.clone(),
        );
        if let Some(sc) = self.scene.as_mut() {
            sc.last_est = record.est_world_se3_object;
            sc.last_outcome = Some(record.outcome);
            sc.last_latency_s = record.modelled_latency_s;
            sc.capture_s = s.t_sim;
            sc.record = Some(Box::new(record));
            sc.stage = Stage::Understanding(attempt, s.t_sim);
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
