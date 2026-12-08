//! Survey-frame scene understanding for G7 ([ADR 0017]): find *which* instance on a cluttered
//! support plane is the target, and where, before metric tracking starts.
//!
//! Two entry points, both truth-free and both ending in the same classical refinement, dense
//! verification and ambiguity verdict as [`crate::detect_object_pose`]:
//!
//! * [`understand_without_proposals`] — the classical baseline: an oriented chamfer search for
//!   the target model over the whole survey region, with more hypotheses refined than the
//!   local cold start (the region holds several objects, each of which can take a top-k
//!   slot);
//! * [`understand_with_proposals`] — image-space [`ObjectProposal`]s (from a learned model, a
//!   frozen file or a simulation) narrow the search: proposals whose label names another part
//!   are skipped, the rest are searched in confidence order, and the first one whose refined
//!   pose verifies unambiguously is chosen. A proposal that does not verify is rejected; it
//!   never becomes a pose.
//!
//! [ADR 0017]: ../../../docs/dev/adr/0017-scene-understanding-before-metric-tracking.md

use nalgebra::Isometry3;
use vg_core::{
    AssumedCalibration, ObjectModel, ObjectProposal, ProposalRecord, ProposalVerdict,
    UnderstandOutcome,
};
use vision_metrology::Image;

use crate::error::Result;
use crate::object_pose::{
    ObjectDetectOutcome, ObjectTrackerConfig, SupportPlaneHint, refine_and_verify_object_pose,
    search_object_hypotheses,
};

/// Result of one understand pass on a survey frame.
#[derive(Clone, Debug, PartialEq)]
pub struct SceneUnderstanding {
    /// Result class.
    pub outcome: UnderstandOutcome,
    /// The detection that decided: the chosen proposal's, the classical search's, or (when
    /// nothing was chosen) the best rejected one's.
    pub detection: Option<ObjectDetectOutcome>,
    /// Proposals in the order they were considered, with their verdicts.
    pub proposals: Vec<ProposalRecord>,
    /// Chamfer hypotheses searched over all tried regions.
    pub hypotheses: usize,
    /// Hypotheses refined by the tracker over all tried regions.
    pub refined: usize,
}

impl SceneUnderstanding {
    /// The chosen `camera_se3_object` when the outcome is [`UnderstandOutcome::Found`].
    #[must_use]
    pub fn chosen_camera_se3_object(&self) -> Option<Isometry3<f64>> {
        (self.outcome == UnderstandOutcome::Found)
            .then(|| self.detection.as_ref()?.best.as_ref())
            .flatten()
            .map(|b| b.camera_se3_object)
    }
}

fn classify(det: &ObjectDetectOutcome) -> UnderstandOutcome {
    match (&det.best, det.ambiguous) {
        (Some(_), false) => UnderstandOutcome::Found,
        (Some(_), true) => UnderstandOutcome::Ambiguous,
        (None, _) => UnderstandOutcome::NotFound,
    }
}

/// Classical scene understanding: search the whole `hint` area for `model`, refining the best
/// `refine_top` distinct chamfer hypotheses, then verify as [`crate::detect_object_pose`]
/// does.
///
/// # Errors
/// Propagates camera-model construction errors.
pub fn understand_without_proposals(
    img: &Image<u8>,
    assumed: &AssumedCalibration,
    model: &ObjectModel,
    world_se3_camera: &Isometry3<f64>,
    hint: &SupportPlaneHint,
    refine_top: usize,
    cfg: &ObjectTrackerConfig,
) -> Result<SceneUnderstanding> {
    let wide = ObjectTrackerConfig {
        detect_refine_top: refine_top.max(1),
        ..*cfg
    };
    let search =
        search_object_hypotheses(img, assumed, model, world_se3_camera, hint, None, &wide)?;
    let det = refine_and_verify_object_pose(img, assumed, model, world_se3_camera, &search, cfg)?;
    Ok(SceneUnderstanding {
        outcome: classify(&det),
        hypotheses: det.hypotheses,
        refined: det.refined,
        detection: Some(det),
        proposals: Vec::new(),
    })
}

/// Proposal-guided scene understanding (see the module docs). `target_label` is the label a
/// proposal for the target carries (the workpiece slug); proposals without a label are
/// searched too. A box spans the whole part, so the model centre is searched only within
/// `centre_fraction` of each box (or polygon) about its centre (`1` = anywhere inside).
///
/// # Errors
/// Propagates camera-model construction errors.
#[allow(clippy::too_many_arguments)]
pub fn understand_with_proposals(
    img: &Image<u8>,
    assumed: &AssumedCalibration,
    model: &ObjectModel,
    world_se3_camera: &Isometry3<f64>,
    hint: &SupportPlaneHint,
    proposals: &[ObjectProposal],
    target_label: &str,
    centre_fraction: f64,
    cfg: &ObjectTrackerConfig,
) -> Result<SceneUnderstanding> {
    // Highest confidence first; ties keep the given order.
    let mut order: Vec<usize> = (0..proposals.len()).collect();
    order.sort_by(|&a, &b| proposals[b].confidence.total_cmp(&proposals[a].confidence));

    let mut records = Vec::with_capacity(proposals.len());
    let (mut hypotheses, mut refined) = (0, 0);
    let mut chosen: Option<ObjectDetectOutcome> = None;
    // The best rejected detection (fewest misses), kept as evidence.
    let mut best_rejected: Option<ObjectDetectOutcome> = None;
    for &i in &order {
        let p = &proposals[i];
        if chosen.is_some() {
            records.push(ProposalRecord {
                proposal: p.clone(),
                verdict: ProposalVerdict::NotTried,
                misses: None,
            });
            continue;
        }
        if p.label.as_deref().is_some_and(|l| l != target_label) {
            records.push(ProposalRecord {
                proposal: p.clone(),
                verdict: ProposalVerdict::RejectedLabel,
                misses: None,
            });
            continue;
        }
        let region = p.shrunk(centre_fraction);
        let search = search_object_hypotheses(
            img,
            assumed,
            model,
            world_se3_camera,
            hint,
            Some(&region),
            cfg,
        )?;
        let det =
            refine_and_verify_object_pose(img, assumed, model, world_se3_camera, &search, cfg)?;
        hypotheses += det.hypotheses;
        refined += det.refined;
        let misses = det.best.as_ref().map(|_| det.best_misses);
        if classify(&det) == UnderstandOutcome::Found {
            records.push(ProposalRecord {
                proposal: p.clone(),
                verdict: ProposalVerdict::Chosen,
                misses,
            });
            chosen = Some(det);
        } else {
            records.push(ProposalRecord {
                proposal: p.clone(),
                verdict: ProposalVerdict::RejectedVerification,
                misses,
            });
            let better = det.best.is_some()
                && best_rejected
                    .as_ref()
                    .is_none_or(|b| b.best.is_none() || det.best_misses < b.best_misses);
            if better || best_rejected.is_none() {
                best_rejected = Some(det);
            }
        }
    }
    let (outcome, detection) = match chosen {
        Some(det) => (UnderstandOutcome::Found, Some(det)),
        None => {
            let outcome = best_rejected
                .as_ref()
                .map_or(UnderstandOutcome::NotFound, classify);
            (outcome, best_rejected)
        }
    };
    Ok(SceneUnderstanding {
        outcome,
        detection,
        proposals: records,
        hypotheses,
        refined,
    })
}
