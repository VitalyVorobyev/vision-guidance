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
//! Both take an optional [`AppearanceGate`]: every refined pose is then compared with a teach
//! image of the target ([`crate::appearance`]) before ranking, so a same-geometry lookalike
//! with another finish is dropped instead of winning or making the target ambiguous.
//!
//! [ADR 0017]: ../../../docs/dev/adr/0017-scene-understanding-before-metric-tracking.md

use nalgebra::Isometry3;
use vg_core::{
    AppearanceRecord, AppearanceScores, AssumedCalibration, ObjectModel, ObjectProposal,
    ProposalRecord, ProposalVerdict, UnderstandOutcome,
};
use vision_metrology::Image;

use crate::appearance::{AppearanceGate, appearance_signature, compare_appearance};
use crate::error::Result;
use crate::object_pose::{
    ObjectDetectOutcome, ObjectSearchResult, ObjectTrackerConfig, SupportPlaneHint,
    refine_and_verify_object_pose, refine_and_verify_object_pose_filtered,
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
    /// Appearance identity check over all tried regions, when it is on.
    pub appearance: Option<AppearanceRecord>,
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
    match (&det.best, det.ambiguous()) {
        (Some(_), false) => UnderstandOutcome::Found,
        (Some(_), true) => UnderstandOutcome::Ambiguous,
        (None, _) => UnderstandOutcome::NotFound,
    }
}

/// Appearance bookkeeping of one understand pass.
#[derive(Default)]
struct AppearanceLog {
    checked: usize,
    rejected: usize,
    /// Every checked pose with its scores.
    poses: Vec<(Isometry3<f64>, AppearanceScores)>,
}

/// Refine and verify `search`; with a gate, drop every refined pose whose appearance does not
/// match the teach signature before ranking.
#[allow(clippy::too_many_arguments)]
fn refine_checked(
    img: &Image<u8>,
    assumed: &AssumedCalibration,
    model: &ObjectModel,
    world_se3_camera: &Isometry3<f64>,
    search: &ObjectSearchResult,
    cfg: &ObjectTrackerConfig,
    gate: Option<&AppearanceGate>,
    log: &mut AppearanceLog,
) -> Result<ObjectDetectOutcome> {
    let Some(gate) = gate else {
        return refine_and_verify_object_pose(img, assumed, model, world_se3_camera, search, cfg);
    };
    let mut error = None;
    let det = refine_and_verify_object_pose_filtered(
        img,
        assumed,
        model,
        world_se3_camera,
        search,
        cfg,
        &mut |o| {
            log.checked += 1;
            match appearance_signature(img, assumed, model, &o.camera_se3_object, gate.cfg.erode_px)
            {
                Ok(sig) => {
                    let v = compare_appearance(&sig, &gate.teach, &gate.cfg);
                    log.poses.push((o.camera_se3_object, v.scores));
                    if !v.pass {
                        log.rejected += 1;
                    }
                    v.pass
                }
                Err(e) => {
                    error.get_or_insert(e);
                    log.rejected += 1;
                    false
                }
            }
        },
    )?;
    match error {
        Some(e) => Err(e),
        None => Ok(det),
    }
}

fn appearance_record(
    gate: Option<&AppearanceGate>,
    log: &AppearanceLog,
    chosen: Option<&Isometry3<f64>>,
) -> Option<AppearanceRecord> {
    gate.map(|g| AppearanceRecord {
        mode: g.cfg.mode.as_str().to_owned(),
        checked: log.checked,
        rejected: log.rejected,
        chosen: chosen.and_then(|c| log.poses.iter().find(|(p, _)| p == c).map(|(_, s)| *s)),
    })
}

/// Classical scene understanding: search the whole `hint` area for `model`, refining the best
/// `refine_top` distinct chamfer hypotheses, then verify as [`crate::detect_object_pose`]
/// does. With an appearance `gate`, refined poses that do not look like the teach image are
/// dropped before ranking.
///
/// # Errors
/// [`PerceptionError::MissingRole`](crate::PerceptionError::MissingRole) without a
/// wrist camera, and camera-model construction errors.
#[allow(clippy::too_many_arguments)]
pub fn understand_without_proposals(
    img: &Image<u8>,
    assumed: &AssumedCalibration,
    model: &ObjectModel,
    world_se3_camera: &Isometry3<f64>,
    hint: &SupportPlaneHint,
    refine_top: usize,
    cfg: &ObjectTrackerConfig,
    appearance: Option<&AppearanceGate>,
) -> Result<SceneUnderstanding> {
    let wide = ObjectTrackerConfig {
        detect_refine_top: refine_top.max(1),
        ..*cfg
    };
    let search =
        search_object_hypotheses(img, assumed, model, world_se3_camera, hint, None, &wide)?;
    let mut log = AppearanceLog::default();
    let det = refine_checked(
        img,
        assumed,
        model,
        world_se3_camera,
        &search,
        cfg,
        appearance,
        &mut log,
    )?;
    let outcome = classify(&det);
    let chosen = (outcome == UnderstandOutcome::Found)
        .then(|| det.best.as_ref().map(|b| b.camera_se3_object))
        .flatten();
    Ok(SceneUnderstanding {
        outcome,
        hypotheses: det.hypotheses,
        refined: det.refined,
        detection: Some(det),
        proposals: Vec::new(),
        appearance: appearance_record(appearance, &log, chosen.as_ref()),
    })
}

/// Proposal-guided scene understanding (see the module docs). `target_label` is the label a
/// proposal for the target carries (the workpiece slug); proposals without a label are
/// searched too. A box spans the whole part, so the model centre is searched only within
/// `centre_fraction` of each box (or polygon) about its centre (`1` = anywhere inside). With
/// an appearance `gate`, refined poses inside a proposal that do not look like the teach image
/// are dropped before that proposal's verdict.
///
/// # Errors
/// [`PerceptionError::MissingRole`](crate::PerceptionError::MissingRole) without a
/// wrist camera, and camera-model construction errors.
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
    appearance: Option<&AppearanceGate>,
) -> Result<SceneUnderstanding> {
    assumed.wrist_camera()?;
    let mut log = AppearanceLog::default();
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
                appearance_rejected: None,
            });
            continue;
        }
        if p.label.as_deref().is_some_and(|l| l != target_label) {
            records.push(ProposalRecord {
                proposal: p.clone(),
                verdict: ProposalVerdict::RejectedLabel,
                misses: None,
                appearance_rejected: None,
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
        let rejected_before = log.rejected;
        let det = refine_checked(
            img,
            assumed,
            model,
            world_se3_camera,
            &search,
            cfg,
            appearance,
            &mut log,
        )?;
        let appearance_rejected = appearance.map(|_| log.rejected - rejected_before);
        hypotheses += det.hypotheses;
        refined += det.refined;
        let misses = det.best.as_ref().map(|_| det.best_misses);
        if classify(&det) == UnderstandOutcome::Found {
            records.push(ProposalRecord {
                proposal: p.clone(),
                verdict: ProposalVerdict::Chosen,
                misses,
                appearance_rejected,
            });
            chosen = Some(det);
        } else {
            records.push(ProposalRecord {
                proposal: p.clone(),
                verdict: ProposalVerdict::RejectedVerification,
                misses,
                appearance_rejected,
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
    let chosen = (outcome == UnderstandOutcome::Found)
        .then(|| {
            detection
                .as_ref()
                .and_then(|d| d.best.as_ref())
                .map(|b| b.camera_se3_object)
        })
        .flatten();
    Ok(SceneUnderstanding {
        outcome,
        detection,
        proposals: records,
        hypotheses,
        refined,
        appearance: appearance_record(appearance, &log, chosen.as_ref()),
    })
}
