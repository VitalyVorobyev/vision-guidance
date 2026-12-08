//! Scene-understanding proposals ([ADR 0017]): where in an image an object instance may be.
//!
//! A proposal only **narrows a classical search**. It is an image region (a box and an
//! optional outline), an optional identity label, a confidence and the provenance of whatever
//! produced it. It is never a measurement: the classical detector searches inside it, refines
//! and verifies against the image, and a proposal that does not verify leads to "not found",
//! never to a guessed pose.
//!
//! [ADR 0017]: ../../../docs/dev/adr/0017-scene-understanding-before-metric-tracking.md

use nalgebra::Isometry3;
use serde::{Deserialize, Serialize};

use crate::types::ObjectDetectEvidence;

/// Image-space proposal of one object instance.
///
/// Pixel coordinates use integer pixel centres (pixel `(0, 0)` covers `[-0.5, 0.5]²`), like
/// every other pixel coordinate in the logs. The provenance fields follow
/// `vg_perception::PriorProposal`: a learned-model name is valid only on output that model
/// produced, and a simulated proposal is labelled as a simulation (ADR 0008 rule 4).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ObjectProposal {
    /// Axis-aligned box `[u_min, v_min, u_max, v_max]` (px).
    pub box_px: [f32; 4],
    /// Outline polygon `[u, v]` (px). When present, the search keeps only hypotheses whose
    /// projected model centre lies inside it; otherwise the box is used.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub polygon_px: Vec<[f32; 2]>,
    /// Identity label (a workpiece slug, or the class the proposer names), if any.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub label: Option<String>,
    /// Confidence in `[0, 1]`.
    pub confidence: f32,
    /// What produced the proposal (e.g. `truth_perturbed_sim`, or a model method name).
    pub provider: String,
    /// Model / algorithm version tag (`n/a` for a simulation).
    pub model_version: String,
    /// Licence of the model or algorithm (`n/a` for a simulation).
    pub license: String,
    /// Measured inference time of the call that produced this proposal (ms; `0` for a
    /// simulation, whose latency is modelled separately).
    pub wall_ms: f64,
}

impl ObjectProposal {
    /// Whether pixel `(u, v)` lies inside the proposal: inside the polygon when it has at
    /// least three vertices, else inside the box.
    #[must_use]
    pub fn contains(&self, u: f64, v: f64) -> bool {
        if self.polygon_px.len() >= 3 {
            point_in_polygon(&self.polygon_px, u, v)
        } else {
            let [u0, v0, u1, v1] = self.box_px.map(f64::from);
            u >= u0 && u <= u1 && v >= v0 && v <= v1
        }
    }

    /// The box corners and polygon vertices (px), the outline the search back-projects.
    #[must_use]
    pub fn outline_px(&self) -> Vec<[f64; 2]> {
        if self.polygon_px.len() >= 3 {
            self.polygon_px
                .iter()
                .map(|p| [f64::from(p[0]), f64::from(p[1])])
                .collect()
        } else {
            let [u0, v0, u1, v1] = self.box_px.map(f64::from);
            vec![[u0, v0], [u1, v0], [u1, v1], [u0, v1]]
        }
    }

    /// The proposal with its box (and polygon) scaled by `fraction` about the box centre (the
    /// polygon's vertex mean), clamped to `(0, 1]`.
    #[must_use]
    pub fn shrunk(&self, fraction: f64) -> Self {
        let f = if fraction > 0.0 {
            fraction.min(1.0)
        } else {
            1.0
        };
        let [u0, v0, u1, v1] = self.box_px.map(f64::from);
        let (cu, cv) = (0.5 * (u0 + u1), 0.5 * (v0 + v1));
        #[allow(clippy::cast_possible_truncation)]
        let scale = |c: f64, x: f64| (c + (x - c) * f) as f32;
        let polygon_px = if self.polygon_px.is_empty() {
            Vec::new()
        } else {
            #[allow(clippy::cast_precision_loss)]
            let n = self.polygon_px.len() as f64;
            let pu = self.polygon_px.iter().map(|p| f64::from(p[0])).sum::<f64>() / n;
            let pv = self.polygon_px.iter().map(|p| f64::from(p[1])).sum::<f64>() / n;
            self.polygon_px
                .iter()
                .map(|p| [scale(pu, f64::from(p[0])), scale(pv, f64::from(p[1]))])
                .collect()
        };
        Self {
            box_px: [scale(cu, u0), scale(cv, v0), scale(cu, u1), scale(cv, v1)],
            polygon_px,
            ..self.clone()
        }
    }

    /// Deterministic provenance badge (`provider · model_version · license`).
    #[must_use]
    pub fn provenance_label(&self) -> String {
        format!(
            "{} · {} · {}",
            self.provider, self.model_version, self.license
        )
    }
}

fn point_in_polygon(poly: &[[f32; 2]], u: f64, v: f64) -> bool {
    let mut inside = false;
    let n = poly.len();
    let mut j = n - 1;
    for i in 0..n {
        let (ui, vi) = (f64::from(poly[i][0]), f64::from(poly[i][1]));
        let (uj, vj) = (f64::from(poly[j][0]), f64::from(poly[j][1]));
        if (vi > v) != (vj > v) && u < (uj - ui) * (v - vi) / (vj - vi) + ui {
            inside = !inside;
        }
        j = i;
    }
    inside
}

/// What the understand stage did with one proposal.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ProposalVerdict {
    /// Searched, refined and verified: the chosen instance.
    Chosen,
    /// Its label names another part: not searched.
    RejectedLabel,
    /// Searched, but the refined pose did not verify (ambiguous or nothing converged).
    RejectedVerification,
    /// Not searched: an earlier proposal was chosen.
    NotTried,
}

/// One proposal and its verdict, as logged.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ProposalRecord {
    /// The proposal as received.
    pub proposal: ObjectProposal,
    /// What the understand stage did with it.
    pub verdict: ProposalVerdict,
    /// Dense verification misses of the best refined pose inside it (searched proposals).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub misses: Option<usize>,
    /// Refined poses inside it that the appearance identity check rejected (searched
    /// proposals, when the check is on).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub appearance_rejected: Option<usize>,
}

/// How far the appearance of a found instance is from the teach image (natural-log ratios,
/// worst material; `0` = identical). Estimate side: computed from the image, the model, the
/// assumed calibration and the found pose only.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct AppearanceScores {
    /// `ln` of the mean-intensity ratio (candidate / teach): the finish's brightness.
    pub log_gain: f64,
    /// `ln` of the interquartile-spread ratio: a two-tone finish or a marking widens it.
    pub log_spread: f64,
    /// `ln` of the mean-gradient ratio inside the part: printed markings and texture.
    pub log_texture: f64,
}

/// Appearance identity check of one understand pass (ADR 0017 addendum): every refined pose
/// is compared with a teach image of the target before ranking.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct AppearanceRecord {
    /// `full` (per material: brightness, spread, texture) or `brightness` (pooled mean only).
    pub mode: String,
    /// Refined poses checked.
    pub checked: usize,
    /// Refined poses rejected.
    pub rejected: usize,
    /// Scores of the chosen pose, if one was chosen.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub chosen: Option<AppearanceScores>,
}

/// Result class of one scene-understanding pass (estimate side; no truth).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum UnderstandOutcome {
    /// A verified, unambiguous instance of the target was found.
    Found,
    /// Hypotheses converged but none was a clear winner.
    Ambiguous,
    /// Nothing verified (no proposal for the target, or no hypothesis converged).
    NotFound,
}

/// Scene-level record of one Survey → Understand pass of a G7 run (ADR 0017). Logged once,
/// on the step whose survey frame it processed; estimate side only.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct SceneUnderstandingRecord {
    /// Proposal source: `none` (classical search over the survey region), `simulated` or
    /// `frozen`.
    pub source: String,
    /// Survey attempt (`0` = first).
    pub attempt: usize,
    /// Capture time of the survey frame (s).
    pub capture_time_s: f64,
    /// Result class.
    pub outcome: UnderstandOutcome,
    /// Proposals received (empty for the classical source), in the order they were tried.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub proposals: Vec<ProposalRecord>,
    /// Estimated `world_se3_object` of the chosen instance (assumed world).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub est_world_se3_object: Option<Isometry3<f64>>,
    /// Evidence of the detection that decided (the chosen proposal's, or the classical
    /// search's).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub detect: Option<ObjectDetectEvidence>,
    /// Chamfer hypotheses searched over all tried regions.
    pub hypotheses: usize,
    /// Hypotheses refined by the tracker over all tried regions.
    pub refined: usize,
    /// Modelled latency of the stage, which delays its result through the pipeline latency
    /// model (s): proposer latency plus the modelled search and refinement cost.
    pub modelled_latency_s: f64,
    /// Host wall time of the stage (ms; not deterministic).
    pub wall_time_ms: f64,
    /// Appearance identity check, when it is on.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub appearance: Option<AppearanceRecord>,
}

#[cfg(test)]
mod tests {
    use super::*;

    fn proposal() -> ObjectProposal {
        ObjectProposal {
            box_px: [10.0, 20.0, 50.0, 60.0],
            polygon_px: Vec::new(),
            label: Some("dome_fixture".to_owned()),
            confidence: 0.9,
            provider: "truth_perturbed_sim".to_owned(),
            model_version: "n/a".to_owned(),
            license: "n/a".to_owned(),
            wall_ms: 0.0,
        }
    }

    #[test]
    fn box_and_polygon_containment() {
        let mut p = proposal();
        assert!(p.contains(30.0, 40.0));
        assert!(!p.contains(5.0, 40.0));
        p.polygon_px = vec![[10.0, 20.0], [50.0, 20.0], [10.0, 60.0]];
        assert!(p.contains(15.0, 25.0));
        assert!(
            !p.contains(45.0, 55.0),
            "outside the triangle, inside the box"
        );
        assert_eq!(p.outline_px().len(), 3);
    }

    #[test]
    fn json_omits_empty_optionals() {
        let mut p = proposal();
        p.label = None;
        let json = serde_json::to_string(&p).unwrap();
        assert!(!json.contains("polygon_px") && !json.contains("label"));
        let back: ObjectProposal = serde_json::from_str(&json).unwrap();
        assert_eq!(back, p);
    }
}
