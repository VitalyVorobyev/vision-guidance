//! Model-based 6-DoF pose detection and tracking of a known 3D workpiece (G7, ADR 0016).
//!
//! Classical and truth-free: the only inputs are an image, the *assumed* camera calibration
//! and pose, the nominal [`ObjectModel`] and task knowledge about where the object rests.
//!
//! * [`track_object_pose`] is a RAPID / Drummond–Cipolla edge tracker: visible model edges
//!   (creases, rims, albedo boundaries and the analytic silhouette of a spherical cap) are
//!   sampled every few pixels at a prior pose; each sample searches the image along its
//!   projected normal for gradient extrema; an IRLS Gauss–Newton solve on SE(3) (Huber, then
//!   Tukey weights with a MAD scale) moves the pose so the projected samples land on their
//!   nearest candidate edges. The covariance is `κ·σ̂²·(JᵀWJ)⁻¹` in the camera frame (left
//!   perturbation, as [`vg_core::ObjectPoseObservation`] documents).
//! * [`detect_object_pose`] is the cold start: an oriented chamfer search over `(x, y, yaw)`
//!   on the task-known support plane, the best few hypotheses refined by the tracker, and an
//!   explicit ambiguity verdict: every refined pose is re-checked with dense edge samples, and
//!   the result is ambiguous unless the edges that tell the best pose from each other one are
//!   there in the image and those of the other one are not.
//! * A model with a measured tolerance ([`ObjectModel::tolerance_m`], mesh-derived models)
//!   is not held to an exact-model fit: projected at the object's range, the tolerance is
//!   added in quadrature to the `Degraded` residual threshold and to the verification
//!   tolerance, and in the covariance floor (position, and orientation over the model's
//!   radius). A model whose edges pin its yaw only weakly ([`ObjectModel::yaw_edge_fraction`]
//!   below [`WEAK_YAW_EDGE_FRACTION`]) is turned through the whole circle at its best detection,
//!   the best places are refined and verified, and it gets a 2° instead of 10° distinctness rule for the ambiguity verdict. Models
//!   without these fields are handled exactly as before.

use nalgebra::{Isometry3, Matrix6, Rotation2, Vector2};
use serde::{Deserialize, Serialize};
use vg_core::{
    CameraCalibration, ObjectDetectCandidate, ObjectDetectEvidence, ObjectDetectRefusal,
    ObjectModel, ObjectTrackState, Occluders, OverlayPolyline2D,
};
use vision_metrology::Image;

use crate::error::Result;

mod covariance;
mod detect;
mod edges;
mod occluders;
mod search;
mod tracker;
mod verify;

pub use covariance::covariance_about_object_origin;
pub use detect::{
    detect_object_pose, detect_object_pose_in, detect_object_pose_in_proposal,
    detect_object_pose_masked_in,
};
pub use occluders::occluder_outlines_px;
pub use search::{ObjectSearchResult, search_object_hypotheses, search_object_hypotheses_in};
pub use tracker::{track_object_pose, track_object_pose_in, track_object_pose_masked_in};
pub use verify::{
    refine_and_verify_object_pose, refine_and_verify_object_pose_filtered,
    refine_and_verify_object_pose_filtered_in, refine_and_verify_object_pose_in,
};

/// Tuning of the edge tracker and detector.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(default)]
pub struct ObjectTrackerConfig {
    /// Image spacing of edge samples (px).
    pub sample_spacing_px: f64,
    /// Upper bound on edge samples per solve.
    pub max_samples: usize,
    /// Half length of the first normal search (px).
    pub search_radius_px: f64,
    /// Smallest half length of the search across an edge (px). Each pass halves the length,
    /// starting at `search_radius_px`, but not below this.
    pub refine_radius_px: f64,
    /// Search passes (each re-samples the visible edges at the current pose). At least one runs,
    /// also when this is 0.
    pub passes: usize,
    /// Minimum gradient magnitude of an edge candidate (DN/px). The detection uses 1.5 times this
    /// value.
    pub min_gradient: f64,
    /// Gauss–Newton iterations per search pass.
    pub iterations: usize,
    /// Residual from which the first iteration gives an edge less weight, in units of the robust
    /// scale of the residuals (no unit).
    pub huber_k: f64,
    /// Residual from which the later iterations ignore an edge, in units of the robust scale of the
    /// residuals (no unit).
    pub tukey_c: f64,
    /// Smallest robust scale of the residuals (px).
    pub min_scale_px: f64,
    /// Factor on the covariance of the pose, because neighbouring edge samples are not independent
    /// (no unit).
    pub covariance_scale: f64,
    /// Model-and-scene accuracy floor on the object position (m, per axis), added to the
    /// covariance: CAD dimensions, cast shadows and blur bias edge positions by amounts
    /// image noise does not reveal.
    pub floor_pos_m: f64,
    /// Accuracy floor on the object orientation about its own origin (rad, per axis).
    pub floor_rot_rad: f64,
    /// Fraction of edge samples that fit, below which the track is `Degraded`.
    pub degraded_inlier_ratio: f64,
    /// RMS of the residuals above which the track is `Degraded` (px).
    pub degraded_residual_px: f64,
    /// Fraction of edge samples that fit, below which the track is `Lost`.
    pub lost_inlier_ratio: f64,
    /// Fraction of the visible model edges inside the image, below which the track is `Degraded`:
    /// the edges that are left can all fit while the pose is wrong.
    ///
    /// Measured on renders of the dome that passed the other limits: none of 108 with at least 0.75
    /// in the image was more than 1.5 mm or 1° off, but 16 of 59 with 0.6 to 0.7 were. See
    /// [`ObjectTrackOutcome::in_view_ratio`].
    pub degraded_in_view_ratio: f64,
    /// Fraction of the visible model edges inside the image, below which the track is `Lost`.
    ///
    /// Measured: poses with 0.4 to 0.5 in the image were up to 27 mm off.
    pub lost_in_view_ratio: f64,
    /// Number of visible edge samples below which the track is `Lost`.
    pub min_samples: usize,
    /// Detection: translation grid step on the support plane (m).
    pub detect_step_m: f64,
    /// Detection: yaw hypotheses per symmetry period.
    pub detect_yaw_steps: usize,
    /// Detection: hypotheses refined by the tracker. A scene has `search_refine_top` for this.
    pub detect_refine_top: usize,
    /// Detection: image spacing of the dense verification samples (px).
    pub verify_spacing_px: f64,
    /// Detection: a model edge sample is explained when an image edge lies within this
    /// distance of it (px).
    pub verify_tolerance_px: f64,
    /// Detection: log10 of the odds with which the best pose must beat every other one, or the
    /// result is ambiguous.
    pub min_choice_log10_odds: f64,
    /// Detection: leave out the edges that the object itself hides from the camera. Always on with
    /// a fixed camera, otherwise off by default.
    ///
    /// Hidden-line removal of the chamfer samples at the search centre, for each yaw hypothesis.
    /// The wrist camera looks down at the object, where the top-surface samples are all visible; a
    /// static camera at an angle needs it (ADR 0018).
    #[serde(default, skip_serializing_if = "is_false")]
    pub detect_hidden_lines: bool,
}

#[allow(clippy::trivially_copy_pass_by_ref)]
const fn is_false(b: &bool) -> bool {
    !*b
}

/// Image scale (px per mm at the object) the default [`ObjectTrackerConfig`] was tuned at: the
/// G7 wrist camera (640 × 480, `fx = 1040`) at its 0.32 m stand-off.
pub const REFERENCE_PX_PER_MM: f64 = 1040.0 / 320.0;

impl ObjectTrackerConfig {
    /// Places along each axis that a search `half_m` around its centre tries.
    pub(crate) fn search_grid(&self, half_m: [f64; 2]) -> [usize; 2] {
        half_m.map(|half| ((2.0 * half / self.detect_step_m).floor() as usize).saturating_add(1))
    }

    /// Positions (places times yaw hypotheses) that a search `half_m` around its centre tries.
    #[must_use]
    pub fn search_positions(&self, half_m: [f64; 2]) -> usize {
        let [nx, ny] = self.search_grid(half_m);
        nx.saturating_mul(ny).saturating_mul(self.detect_yaw_steps)
    }

    /// This configuration with its metric-meaning thresholds moved to an image of
    /// `px_per_mm` pixels per millimetre at the object (ADR 0018). The normal-search radii
    /// stand for a prior pose error and the chamfer grid step for a placement step, both of a
    /// physical size: they scale with the image scale relative to [`REFERENCE_PX_PER_MM`]
    /// (radii in px grow with it, the metric grid step shrinks so one step keeps its pixel
    /// footprint). The sampling and noise thresholds (sample spacing, gradient, residual scale,
    /// verification tolerance) are pixel quantities and stay. At the reference scale this is
    /// the identity, bit for bit.
    #[must_use]
    pub fn for_image_scale(&self, px_per_mm: f64) -> Self {
        if !(px_per_mm.is_finite() && px_per_mm > 0.0) {
            return *self;
        }
        let s = px_per_mm / REFERENCE_PX_PER_MM;
        if (s - 1.0).abs() < 1e-12 {
            return *self;
        }
        Self {
            search_radius_px: (self.search_radius_px * s).max(4.0),
            refine_radius_px: (self.refine_radius_px * s).max(2.0),
            detect_step_m: (self.detect_step_m / s).clamp(0.001, 0.010),
            ..*self
        }
    }
}

/// Predicted occluders of the camera's view and how generously to mask them (G8, ADR 0018).
#[derive(Clone, Debug, PartialEq)]
pub struct OcclusionMask {
    /// Predicted occluders in the camera frame (from measured joints, the nominal robot model
    /// and the assumed calibration; never the true robot pose).
    pub occluders: Occluders,
    /// Metric growth of every occluder (m): camera-position and kinematic error.
    pub margin_m: f64,
    /// Image-space growth (px): the normal-search radius plus a camera-orientation error. It
    /// is applied as an angle (`margin_px / f`) times the distance to the occluder.
    pub margin_px: f64,
    /// Below this share of unmasked visible samples the measurement is `Lost` (occluded).
    pub min_visible_fraction: f64,
}

impl Default for ObjectTrackerConfig {
    fn default() -> Self {
        Self {
            sample_spacing_px: 6.0,
            max_samples: 400,
            search_radius_px: 20.0,
            refine_radius_px: 4.0,
            passes: 3,
            min_gradient: 6.0,
            iterations: 6,
            huber_k: 1.5,
            tukey_c: 4.685,
            min_scale_px: 0.35,
            covariance_scale: 4.0,
            floor_pos_m: 0.25e-3,
            floor_rot_rad: 0.1_f64.to_radians(),
            degraded_inlier_ratio: 0.6,
            degraded_residual_px: 0.5,
            lost_inlier_ratio: 0.35,
            degraded_in_view_ratio: 0.75,
            lost_in_view_ratio: 0.5,
            min_samples: 40,
            detect_step_m: 0.004,
            detect_yaw_steps: 24,
            detect_refine_top: 5,
            verify_spacing_px: 2.0,
            verify_tolerance_px: 1.5,
            min_choice_log10_odds: 2.0,
            detect_hidden_lines: false,
        }
    }
}

/// Image-space diagnostics of one solve, for the Studio (bounded size).
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct ObjectPoseOverlay {
    /// Projected visible model edge segments at the solved pose (px).
    pub model_segments: Vec<[[f32; 2]; 2]>,
    /// Matched edge points with a positive final weight (px).
    pub inliers: Vec<[f32; 2]>,
    /// Samples whose best candidate was rejected (projected model point, px).
    pub outliers: Vec<[f32; 2]>,
    /// Samples dropped because a predicted occluder hides them (projected model point, px).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub masked: Vec<[f32; 2]>,
}

/// Result of one tracking solve.
#[derive(Clone, Debug, PartialEq)]
pub struct ObjectTrackOutcome {
    /// Solved `camera_se3_object`.
    pub camera_se3_object: Isometry3<f64>,
    /// 6×6 covariance `[δp; δθ]` (camera frame, left perturbation about the camera origin; m and
    /// rad). `None`: unknown, because the matched edges leave a direction of the pose open. The
    /// state is then `Lost`.
    pub covariance: Option<Matrix6<f64>>,
    /// Inliers over visible samples inside the image.
    pub inlier_ratio: f64,
    /// Weighted RMS of inlier residuals (px).
    pub residual_px: f64,
    /// Visible samples inside the image in the last pass.
    pub n_samples: usize,
    /// Samples with a positive final weight.
    pub n_inliers: usize,
    /// Share of visible samples that project inside the image.
    pub in_view_ratio: f64,
    /// Samples a predicted occluder hid in the last pass (0 without an [`OcclusionMask`]).
    pub n_masked: usize,
    /// Unmasked share of the model-visible samples in the last pass (1 without a mask).
    pub visible_fraction: f64,
    /// `Lost` because the predicted occluders hid too much of the object.
    pub occluded: bool,
    /// Track state from the thresholds in [`ObjectTrackerConfig`].
    pub state: ObjectTrackState,
    /// Studio overlay.
    pub overlay: ObjectPoseOverlay,
}

impl ObjectTrackOutcome {
    /// Detection/refinement score: inliers discounted by the residual.
    #[must_use]
    pub fn score(&self) -> f64 {
        let n = self.n_inliers as f64;
        n / (1.0 + self.residual_px)
    }
}

/// Where the object rests, as task knowledge (for example the conveyor carrier height).
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct SupportPlaneHint {
    /// Height of the object underside in the (assumed) world (m).
    pub world_z_m: f64,
    /// Centre of the search area on the support plane (world x, y; m).
    pub search_center_m: [f64; 2],
    /// Half extents of the search area along its own axes (m).
    pub search_half_extent_m: [f64; 2],
    /// Direction of the area's first axis from the world's `+X` (rad), for example that of the
    /// table. The yaw hypotheses start there, too.
    pub axes_yaw_rad: f64,
}

impl SupportPlaneHint {
    /// Whether the world point `(x, y)` (m) lies in the search area.
    #[must_use]
    pub fn contains(&self, x: f64, y: f64) -> bool {
        let axes = Rotation2::new(self.axes_yaw_rad);
        let from_centre = Vector2::new(x, y) - Vector2::from(self.search_center_m);
        let d = axes.inverse_transform_vector(&from_centre);
        d.x.abs() <= self.search_half_extent_m[0] && d.y.abs() <= self.search_half_extent_m[1]
    }
}

/// Most edges of one pose in [`ObjectDetectOutcome::candidate_outlines`].
const MAX_CANDIDATE_SEGMENTS: usize = 120;

/// Most hypotheses a detection reports in [`ObjectDetectOutcome::candidates`].
pub const DETECT_CANDIDATES: usize = 4;

/// A model whose [`ObjectModel::yaw_edge_fraction`] is below this has a weakly pinned yaw:
/// the detector turns its best pose through the whole circle and counts poses more than
/// `WEAK_YAW_DISTINCT_DEG` apart as distinct.
pub const WEAK_YAW_EDGE_FRACTION: f64 = 0.35;
/// Second start near the support plane: half width and step of the grid (m) on which the model's
/// edges are laid over the image's edges. Sideways it covers the error of a pose that the tracker
/// pulled off the plane, and in height a wrong plane height.
const PLANE_START_HALF_M: f64 = 3e-3;
const PLANE_START_STEP_M: f64 = 1e-3;
const PLANE_START_HALF_HEIGHT_M: f64 = 6e-3;
const PLANE_START_HEIGHT_STEP_M: f64 = 1e-3;
/// Steps of the whole turn of a weak-yaw model (2° each), and how many of its best places the
/// tracker refines.
const WEAK_YAW_TURN_STEPS: u32 = 180;
const WEAK_YAW_TURN_REFINED: usize = 8;
/// Rotation (deg) beyond which two detections of a weak-yaw model are distinct.
const WEAK_YAW_DISTINCT_DEG: f64 = 2.0;

/// One refined detection hypothesis as the detector ranked it.
#[derive(Clone, Debug, PartialEq)]
pub struct DetectHypothesis {
    /// The tracker's refinement of the hypothesis.
    pub outcome: ObjectTrackOutcome,
    /// Dense verification samples without an image edge nearby (lower ranks first).
    pub misses: usize,
}

/// Result of a cold-start detection.
#[derive(Clone, Debug, PartialEq)]
pub struct ObjectDetectOutcome {
    /// Best refined hypothesis, if any converged.
    pub best: Option<ObjectTrackOutcome>,
    /// Up to [`DETECT_CANDIDATES`] mutually distinct refined hypotheses (modulo the model
    /// symmetry), best first, for diagnostics. The first is `best` before its state is set
    /// to `Detecting`.
    pub candidates: Vec<DetectHypothesis>,
    /// Tracker score of the best distinct runner-up (0 when none).
    pub runner_up_score: f64,
    /// Dense verification samples of the best pose without an image edge nearby.
    pub best_misses: usize,
    /// The same count for the best distinct runner-up.
    pub runner_up_misses: Option<usize>,
    /// log10 of the odds of the best pose against its closest rival, from the edges that tell the
    /// two apart. `None` without a rival.
    pub choice_log10_odds: Option<f64>,
    /// Highest share of supported edges of a pose far enough from the best one for a part of its
    /// own, among the edges that the best pose does not have. `None` without such a pose.
    pub other_place_support: Option<f64>,
    /// Why the best pose is not accepted. `None` if it is, or if there is none.
    pub refusal: Option<ObjectDetectRefusal>,
    /// The refusal comes from what lies outside the image: too much of the part for a clear fit, or
    /// the edges that could tell the poses apart.
    pub needs_more_in_view: bool,
    /// Chamfer hypotheses evaluated.
    pub hypotheses: usize,
    /// Hypotheses refined by the tracker (search seeds plus near-symmetric copies).
    pub refined: usize,
    /// Refined hypotheses dropped because the predicted occluders left them blind (`occluded`;
    /// G8 masked search, always 0 without a mask). When it equals `refined` (and that is not 0)
    /// the search found no pose it could see: the part is hidden by the robot, not absent.
    pub occluded_refinements: usize,
}

/// How close the origins of two equal parts on one plane can come: the width of a part that lies
/// lengthwise beside the other, or the radius where outlines reach into each other, as the arms of
/// two snowflakes do.
fn least_distance_of_two_parts_m(model: &ObjectModel) -> f64 {
    let (lo, hi) = model.bounds();
    let size = hi - lo;
    model.bounding_radius_m().min(size.x).min(size.y)
}

impl ObjectDetectOutcome {
    /// There is a best pose, but it is not accepted.
    #[must_use]
    pub const fn ambiguous(&self) -> bool {
        self.refusal.is_some()
    }

    /// Every refined hypothesis was blind behind the predicted occluders (see
    /// [`Self::occluded_refinements`]).
    #[must_use]
    pub fn all_refinements_occluded(&self) -> bool {
        self.refined > 0 && self.occluded_refinements == self.refined
    }

    /// What the search with the settings `cfg` weighed, for a log. `world_se3_camera` is the assumed pose
    /// of the camera that it ran with.
    #[must_use]
    pub fn evidence(
        &self,
        world_se3_camera: &Isometry3<f64>,
        cfg: &ObjectTrackerConfig,
    ) -> ObjectDetectEvidence {
        let candidates = self.candidates.iter();
        ObjectDetectEvidence {
            candidates: candidates
                .map(|c| ObjectDetectCandidate {
                    est_world_se3_object: world_se3_camera * c.outcome.camera_se3_object,
                    score: c.outcome.score(),
                    inlier_ratio: c.outcome.inlier_ratio,
                    misses: c.misses,
                })
                .collect(),
            choice_log10_odds: self.choice_log10_odds,
            min_choice_log10_odds: cfg.min_choice_log10_odds,
            ambiguous: self.ambiguous(),
            other_place_support: self.other_place_support,
            refusal: self.refusal,
            needs_more_in_view: self.needs_more_in_view,
            in_view_ratio: self.best.as_ref().map(|best| best.in_view_ratio),
            hypotheses: self.hypotheses,
        }
    }

    /// The edges of the poses that the search weighed, for display: `candidate_0` is the best one. Of each
    /// pose at most 120 edges are given.
    #[must_use]
    pub fn candidate_outlines(&self) -> Vec<OverlayPolyline2D> {
        let ranked = self.candidates.iter().enumerate();
        ranked
            .flat_map(|(rank, candidate)| {
                let segments = &candidate.outcome.overlay.model_segments;
                let stride = segments.len().div_ceil(MAX_CANDIDATE_SEGMENTS).max(1);
                let chosen = segments.iter().step_by(stride);
                chosen.map(move |segment| OverlayPolyline2D {
                    label: format!("candidate_{rank}"),
                    points: segment.to_vec(),
                    closed: false,
                })
            })
            .collect()
    }
}

// ------------------------------------------------------------------------------------------
// Camera helpers

/// The camera projection the tracker and detector work with (`vg_core`, shared with the
/// evaluation's truth-side scoring).
pub(crate) use vg_core::CameraProjection as Cam;

/// What every stage of a cold-start detection works on: the image, the projection of the
/// camera that took it and its assumed pose at capture, the model, the tuning, and the
/// predicted occluders of a static camera (G8, ADR 0018; `None` elsewhere).
struct DetectFrame<'a> {
    img: &'a Image<u8>,
    cam: Cam,
    model: &'a ObjectModel,
    world_se3_camera: &'a Isometry3<f64>,
    cfg: &'a ObjectTrackerConfig,
    mask: Option<&'a OcclusionMask>,
}

impl<'a> DetectFrame<'a> {
    fn new(
        img: &'a Image<u8>,
        camera: &CameraCalibration,
        model: &'a ObjectModel,
        world_se3_camera: &'a Isometry3<f64>,
        cfg: &'a ObjectTrackerConfig,
        mask: Option<&'a OcclusionMask>,
    ) -> Result<Self> {
        Ok(Self {
            img,
            cam: Cam::new(camera)?,
            model,
            world_se3_camera,
            cfg,
            mask,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn image_scale_is_the_identity_at_the_reference_and_scales_metric_thresholds() {
        let cfg = ObjectTrackerConfig::default();
        assert_eq!(cfg.for_image_scale(REFERENCE_PX_PER_MM), cfg);
        let half = cfg.for_image_scale(0.5 * REFERENCE_PX_PER_MM);
        assert!((half.search_radius_px - 10.0).abs() < 1e-12);
        assert!((half.refine_radius_px - 2.0).abs() < 1e-12);
        assert!((half.detect_step_m - 0.008).abs() < 1e-12);
        assert_eq!(half.sample_spacing_px, cfg.sample_spacing_px);
        assert_eq!(half.verify_tolerance_px, cfg.verify_tolerance_px);
    }
}
