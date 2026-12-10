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
//!   the result is ambiguous unless the best distinct runner-up leaves clearly more model
//!   edges unexplained.
//! * A model with a measured tolerance ([`ObjectModel::tolerance_m`], mesh-derived models)
//!   is not held to an exact-model fit: projected at the object's range, the tolerance is
//!   added in quadrature to the `Degraded` residual threshold and to the verification
//!   tolerance, and in the covariance floor (position, and orientation over the model's
//!   radius). A model whose edges pin its yaw only weakly ([`ObjectModel::yaw_edge_fraction`]
//!   below [`WEAK_YAW_EDGE_FRACTION`]) gets yaw-turned copies of its best detection refined
//!   and verified, and a 2° instead of 10° distinctness rule for the ambiguity verdict. Models
//!   without these fields are handled exactly as before.

use nalgebra::{Isometry3, Matrix6, Point3, Translation3, UnitQuaternion, Vector3, Vector6};
use serde::{Deserialize, Serialize};
use vg_core::{
    AssumedCalibration, CameraCalibration, DepthRaster, LINE_OF_SIGHT_END_CLEARANCE_M,
    ModelEdgeSample, ObjectModel, ObjectProposal, ObjectTrackState, Occluders,
    visible_model_edge_samples,
};
use vision_metrology::Image;

use crate::error::Result;
use crate::util::upper_median_in_place;

/// Tuning of the edge tracker and detector.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct ObjectTrackerConfig {
    /// Image spacing of edge samples (px).
    pub sample_spacing_px: f64,
    /// Upper bound on edge samples per solve.
    pub max_samples: usize,
    /// Half length of the first normal search (px).
    pub search_radius_px: f64,
    /// Half length of the last (re-sampled) normal search (px); passes in between halve the
    /// radius from `search_radius_px` down to this.
    pub refine_radius_px: f64,
    /// Search passes (each re-samples the visible edges at the current pose).
    pub passes: usize,
    /// Minimum gradient magnitude of an edge candidate (DN/px).
    pub min_gradient: f64,
    /// Gauss–Newton iterations per search pass.
    pub iterations: usize,
    /// Huber threshold in units of the robust scale (first iteration).
    pub huber_k: f64,
    /// Tukey threshold in units of the robust scale.
    pub tukey_c: f64,
    /// Floor of the robust residual scale (px).
    pub min_scale_px: f64,
    /// Covariance calibration factor `κ` (accounts for correlated edge samples).
    pub covariance_scale: f64,
    /// Model-and-scene accuracy floor on the object position (m, per axis), added to the
    /// covariance: CAD dimensions, cast shadows and blur bias edge positions by amounts
    /// image noise does not reveal.
    pub floor_pos_m: f64,
    /// Accuracy floor on the object orientation about its own origin (rad, per axis).
    pub floor_rot_rad: f64,
    /// Below this inlier ratio the track is `Degraded`.
    pub degraded_inlier_ratio: f64,
    /// Above this residual RMS the track is `Degraded` (px).
    pub degraded_residual_px: f64,
    /// Below this inlier ratio the track is `Lost`.
    pub lost_inlier_ratio: f64,
    /// Fewer visible samples than this: `Lost`.
    pub min_samples: usize,
    /// Detection: translation grid step on the support plane (m).
    pub detect_step_m: f64,
    /// Detection: yaw hypotheses per symmetry period.
    pub detect_yaw_steps: usize,
    /// Detection: hypotheses refined by the tracker.
    pub detect_refine_top: usize,
    /// Detection: image spacing of the dense verification samples (px).
    pub verify_spacing_px: f64,
    /// Detection: a model edge sample is explained when an image edge lies within this
    /// distance of it (px).
    pub verify_tolerance_px: f64,
    /// Detection: the runner-up must miss at least this many more verification samples than
    /// the best hypothesis, or the result is ambiguous.
    pub ambiguity_min_miss_gap: usize,
    /// Detection: drop the chamfer samples that the model hides from the camera at each yaw
    /// hypothesis (hidden-line removal at the search centre). Off by default (the wrist presets
    /// look down at the object, where the top-surface samples are all visible); the static
    /// camera of G8 turns it on (ADR 0018).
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
            min_samples: 40,
            detect_step_m: 0.004,
            detect_yaw_steps: 24,
            detect_refine_top: 5,
            verify_spacing_px: 2.0,
            verify_tolerance_px: 1.5,
            ambiguity_min_miss_gap: 6,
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
    /// 6×6 covariance `[δp; δθ]` (camera frame, left perturbation).
    pub covariance: Matrix6<f64>,
    /// Inliers over visible samples.
    pub inlier_ratio: f64,
    /// Weighted RMS of inlier residuals (px).
    pub residual_px: f64,
    /// Visible samples in the last pass.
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
        #[allow(clippy::cast_precision_loss)]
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
    /// Half extents of the search area (m).
    pub search_half_extent_m: [f64; 2],
}

/// Most hypotheses a detection reports in [`ObjectDetectOutcome::candidates`].
pub const DETECT_CANDIDATES: usize = 4;

/// A model whose [`ObjectModel::yaw_edge_fraction`] is below this has a weakly pinned yaw:
/// the detector tests yaw-turned copies of its best pose and counts poses more than
/// [`WEAK_YAW_DISTINCT_DEG`] apart as distinct.
pub const WEAK_YAW_EDGE_FRACTION: f64 = 0.35;
/// Yaw step of the weak-yaw sweep (deg); [`WEAK_YAW_SWEEP_STEPS`] steps each way reach ±12°,
/// beyond half the chamfer search's default yaw step (15°).
const WEAK_YAW_SWEEP_STEP_DEG: f64 = 3.0;
const WEAK_YAW_SWEEP_STEPS: u32 = 4;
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
    /// Best and runner-up are too close to call.
    pub ambiguous: bool,
    /// Chamfer hypotheses evaluated.
    pub hypotheses: usize,
    /// Hypotheses refined by the tracker (search seeds plus near-symmetric copies).
    pub refined: usize,
    /// Refined hypotheses dropped because the predicted occluders left them blind (`occluded`;
    /// G8 masked search, always 0 without a mask). When it equals `refined` (and that is not 0)
    /// the search found no pose it could see: the part is hidden by the robot, not absent.
    pub occluded_refinements: usize,
}

impl ObjectDetectOutcome {
    /// Every refined hypothesis was blind behind the predicted occluders (see
    /// [`Self::occluded_refinements`]).
    #[must_use]
    pub fn all_refinements_occluded(&self) -> bool {
        self.refined > 0 && self.occluded_refinements == self.refined
    }
}

// ------------------------------------------------------------------------------------------
// Camera helpers

/// The camera projection the tracker and detector work with (`vg_core`, shared with the
/// evaluation's truth-side scoring).
pub(crate) use vg_core::CameraProjection as Cam;

/// Pixel Jacobian `∂u/∂X_c` (2×3) of `cam` at the camera-frame point `p`, by central
/// differences.
fn pixel_jacobian(cam: &Cam, p: &Vector3<f64>) -> Option<[[f64; 3]; 2]> {
    let h = 1e-6 * p.z.max(0.05);
    let mut j = [[0.0; 3]; 2];
    for k in 0..3 {
        let mut e = Vector3::zeros();
        e[k] = h;
        let a = cam.project(&(p + e))?;
        let b = cam.project(&(p - e))?;
        j[0][k] = (a[0] - b[0]) / (2.0 * h);
        j[1][k] = (a[1] - b[1]) / (2.0 * h);
    }
    Some(j)
}

// ------------------------------------------------------------------------------------------
// Image helpers

fn bilinear(img: &Image<u8>, x: f64, y: f64) -> Option<f64> {
    let (w, h) = (img.width(), img.height());
    #[allow(clippy::cast_precision_loss)]
    if x < 0.0 || y < 0.0 || x > (w - 1) as f64 || y > (h - 1) as f64 {
        return None;
    }
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    let (x0, y0) = (x.floor() as usize, y.floor() as usize);
    let (x1, y1) = ((x0 + 1).min(w - 1), (y0 + 1).min(h - 1));
    #[allow(clippy::cast_precision_loss)]
    let (fx, fy) = (x - x0 as f64, y - y0 as f64);
    let d = img.data();
    let p = |xx: usize, yy: usize| f64::from(d[yy * w + xx]);
    Some(
        (p(x0, y0) * (1.0 - fx) + p(x1, y0) * fx) * (1.0 - fy)
            + (p(x0, y1) * (1.0 - fx) + p(x1, y1) * fx) * fy,
    )
}

/// Gradient extrema along `n` through `u0`: up to three `(offset_px, strength)` candidates.
fn search_normal(
    img: &Image<u8>,
    u0: [f64; 2],
    n: [f64; 2],
    radius: f64,
    min_grad: f64,
) -> Vec<(f64, f64)> {
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    let r = radius.ceil() as usize + 1;
    let t = [-n[1], n[0]];
    let mut prof = Vec::with_capacity(2 * r + 1);
    for i in 0..=(2 * r) {
        #[allow(clippy::cast_precision_loss)]
        let s = i as f64 - r as f64;
        let mut acc = 0.0;
        for k in [-1.0, 0.0, 1.0] {
            match bilinear(
                img,
                u0[0] + s * n[0] + k * t[0],
                u0[1] + s * n[1] + k * t[1],
            ) {
                Some(v) => acc += v,
                None => return Vec::new(),
            }
        }
        prof.push(acc / 3.0);
    }
    let g: Vec<f64> = (1..prof.len() - 1)
        .map(|i| 0.5 * (prof[i + 1] - prof[i - 1]))
        .collect();
    let mut cands = Vec::new();
    for i in 1..g.len().saturating_sub(1) {
        let (a, b, c) = (g[i - 1].abs(), g[i].abs(), g[i + 1].abs());
        if b >= min_grad && b >= a && b > c {
            let denom = a - 2.0 * b + c;
            let delta = if denom.abs() > 1e-12 {
                (0.5 * (a - c) / denom).clamp(-0.5, 0.5)
            } else {
                0.0
            };
            // g[i] sits at profile index i + 1, i.e. offset (i + 1) − r.
            #[allow(clippy::cast_precision_loss)]
            let off = (i + 1) as f64 - r as f64 + delta;
            if off.abs() <= radius {
                cands.push((off, g[i]));
            }
        }
    }
    cands.sort_by(|x, y| y.1.abs().total_cmp(&x.1.abs()));
    cands.truncate(3);
    cands
}

// ------------------------------------------------------------------------------------------
// Edge sampling

/// A model-edge sample (object frame; `vg_core::model_edges`).
type Sample = ModelEdgeSample;

/// Expected sign of the intensity derivative along the image normal `n` at `xc` (`+1` when
/// the bright side lies along `+n`), or `None` for edges without a known polarity.
fn expected_polarity(
    cam: &Cam,
    xc: &Vector3<f64>,
    bright_c: Option<Vector3<f64>>,
    u: [f64; 2],
    n: [f64; 2],
) -> Option<f64> {
    let b = bright_c?;
    let v = cam.project(&(xc + b * 0.5e-3))?;
    let d = n[0] * (v[0] - u[0]) + n[1] * (v[1] - u[1]);
    (d.abs() > 1e-6).then_some(d.signum())
}

/// Keep only candidates whose gradient sign matches the expected polarity.
fn with_polarity(cands: Vec<(f64, f64)>, polarity: Option<f64>) -> Vec<(f64, f64)> {
    match polarity {
        Some(sign) => cands.into_iter().filter(|c| c.1 * sign > 0.0).collect(),
        None => cands,
    }
}

fn skew_mul(v: &Vector3<f64>, row: &[f64; 3]) -> [f64; 3] {
    // row · (−[v]×) = (v × row)ᵀ … returned as the coefficients on δθ.
    let r = Vector3::new(row[0], row[1], row[2]);
    let c = v.cross(&r);
    [c.x, c.y, c.z]
}

/// Visible edge samples of `model` at `cam_se3_obj` (at most about `cfg.max_samples`, see
/// [`visible_model_edge_samples`]) without the samples a predicted occluder of `mask` hides,
/// the count of kept samples inside the image, and the projections of the masked samples
/// (`mask = None`: nothing is masked).
fn visible_samples_masked(
    model: &ObjectModel,
    cam: &Cam,
    cam_se3_obj: &Isometry3<f64>,
    cfg: &ObjectTrackerConfig,
    mask: Option<&OcclusionMask>,
) -> (Vec<Sample>, usize, Vec<[f64; 2]>) {
    let mask_rad = mask.map_or(0.0, |m| m.margin_px / cam.focal_px());
    let to_cam =
        |p: &Vector3<f64>| cam_se3_obj.transform_vector(p) + cam_se3_obj.translation.vector;
    let mut masked = Vec::new();
    let mut in_image = 0;
    let mut out = visible_model_edge_samples(
        model,
        cam,
        cam_se3_obj,
        cfg.sample_spacing_px,
        cfg.max_samples,
    );
    out.retain(|s| {
        let xc = to_cam(&s.x_obj);
        if let Some(m) = mask
            && m.occluders.blocks_line_of_sight(
                &Point3::origin(),
                &Point3::from(xc),
                m.margin_m,
                mask_rad,
                LINE_OF_SIGHT_END_CLEARANCE_M,
            )
        {
            if let Some(u) = cam.project(&xc) {
                masked.push(u);
            }
            return false;
        }
        if cam.project(&xc).is_some_and(|u| cam.inside(u, 2.0)) {
            in_image += 1;
        }
        true
    });
    (out, in_image, masked)
}

// ------------------------------------------------------------------------------------------
// Tracker

struct Measured {
    sample: Sample,
    u0: [f64; 2],
    normal: [f64; 2],
    cands: Vec<(f64, f64)>,
}

fn image_normal(
    cam: &Cam,
    xc: &Vector3<f64>,
    tangent_c: &Vector3<f64>,
) -> Option<([f64; 2], [f64; 2])> {
    let u = cam.project(xc)?;
    let step = 1e-3 / tangent_c.norm().max(1e-12);
    let v = cam.project(&(xc + tangent_c * step))?;
    let (tx, ty) = (v[0] - u[0], v[1] - u[1]);
    let l = tx.hypot(ty);
    if l < 1e-9 {
        return None;
    }
    Some((u, [-ty / l, tx / l]))
}

fn apply_left(t: &Isometry3<f64>, d: &Vector6<f64>) -> Isometry3<f64> {
    let rot = UnitQuaternion::from_scaled_axis(Vector3::new(d[3], d[4], d[5]));
    let trans = rot * t.translation.vector + Vector3::new(d[0], d[1], d[2]);
    Isometry3::from_parts(Translation3::from(trans), rot * t.rotation)
}

/// Refine `prior_cam_se3_obj` against edges in the eye-in-hand image `img` (see the module
/// docs). Uses only the `assumed` eye-in-hand camera calibration.
///
/// # Errors
/// Propagates camera-model construction errors.
pub fn track_object_pose(
    img: &Image<u8>,
    assumed: &AssumedCalibration,
    model: &ObjectModel,
    prior_cam_se3_obj: &Isometry3<f64>,
    cfg: &ObjectTrackerConfig,
) -> Result<ObjectTrackOutcome> {
    track_object_pose_in(
        img,
        &assumed.inner().eye_in_hand,
        model,
        prior_cam_se3_obj,
        cfg,
    )
}

/// [`track_object_pose`] for an arbitrary camera: `camera` is the *assumed* calibration of
/// whichever camera produced `img` (wrist or static); `prior_cam_se3_obj` and the result
/// are in that camera's frame.
///
/// # Errors
/// Propagates camera-model construction errors.
pub fn track_object_pose_in(
    img: &Image<u8>,
    camera: &CameraCalibration,
    model: &ObjectModel,
    prior_cam_se3_obj: &Isometry3<f64>,
    cfg: &ObjectTrackerConfig,
) -> Result<ObjectTrackOutcome> {
    let cam = Cam::new(camera)?;
    Ok(track_with_cam(
        img,
        &cam,
        model,
        prior_cam_se3_obj,
        cfg,
        cfg.passes,
    ))
}

/// [`track_object_pose_in`] with predicted occluders (G8, ADR 0018): model-edge samples whose
/// line of sight passes through an occluder of `mask` (grown by its margins) are dropped
/// before the normal search. The inlier ratio is over the unmasked samples, the covariance
/// comes from the reduced normal equations, and the outcome reports the masked count and the
/// visible fraction. Below `mask.min_visible_fraction` (or `cfg.min_samples` unmasked samples
/// after masking) the outcome is `Lost` with [`ObjectTrackOutcome::occluded`] set.
///
/// # Errors
/// Propagates camera-model construction errors.
pub fn track_object_pose_masked_in(
    img: &Image<u8>,
    camera: &CameraCalibration,
    model: &ObjectModel,
    prior_cam_se3_obj: &Isometry3<f64>,
    cfg: &ObjectTrackerConfig,
    mask: &OcclusionMask,
) -> Result<ObjectTrackOutcome> {
    let cam = Cam::new(camera)?;
    Ok(track_with_cam_masked(
        img,
        &cam,
        model,
        prior_cam_se3_obj,
        cfg,
        cfg.passes,
        Some(mask),
    ))
}

/// Image outlines of predicted occluders (camera frame) for display: one closed polygon per
/// capsule (its projected axis widened by the projected radius, with rounded ends) and the
/// convex hull of each box's projected corners. Parts behind the camera are skipped.
///
/// # Errors
/// The camera calibration cannot be converted.
pub fn occluder_outlines_px(
    camera: &CameraCalibration,
    occluders: &vg_core::Occluders,
) -> Result<Vec<Vec<[f32; 2]>>> {
    let cam = Cam::new(camera)?;
    let mut out = Vec::new();
    for c in &occluders.capsules {
        let (Some(a), Some(b)) = (cam.project(&c.a.coords), cam.project(&c.b.coords)) else {
            continue;
        };
        let ra = cam.focal_px() * c.radius_m / c.a.z;
        let rb = cam.focal_px() * c.radius_m / c.b.z;
        let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
        let len = dx.hypot(dy);
        let base = if len > 1e-9 { dy.atan2(dx) } else { 0.0 };
        let mut poly = Vec::with_capacity(18);
        // Cap around b from -90° to +90° of the axis direction, then around a.
        for (p, r, off) in [(b, rb, -0.5), (a, ra, 0.5)] {
            for i in 0..=8 {
                let t = base + std::f64::consts::PI * (off + f64::from(i) / 8.0);
                poly.push([(p[0] + r * t.cos()) as f32, (p[1] + r * t.sin()) as f32]);
            }
        }
        out.push(poly);
    }
    for b in &occluders.boxes {
        let h = b.half_extents_m;
        let mut pts: Vec<[f64; 2]> = Vec::with_capacity(8);
        for sx in [-1.0, 1.0] {
            for sy in [-1.0, 1.0] {
                for sz in [-1.0, 1.0] {
                    let p = b.frame_se3_box * Point3::new(sx * h[0], sy * h[1], sz * h[2]);
                    if let Some(px) = cam.project(&p.coords) {
                        pts.push(px);
                    }
                }
            }
        }
        if pts.len() >= 3 {
            out.push(
                convex_hull(pts)
                    .into_iter()
                    .map(|p| [p[0] as f32, p[1] as f32])
                    .collect(),
            );
        }
    }
    Ok(out)
}

/// Convex hull (Andrew's monotone chain), counter-clockwise.
fn convex_hull(mut p: Vec<[f64; 2]>) -> Vec<[f64; 2]> {
    p.sort_by(|a, b| a[0].total_cmp(&b[0]).then(a[1].total_cmp(&b[1])));
    let cross = |o: [f64; 2], a: [f64; 2], b: [f64; 2]| {
        (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    };
    let mut h: Vec<[f64; 2]> = Vec::with_capacity(p.len() * 2);
    for pass in 0..2 {
        let start = h.len();
        let iter: Box<dyn Iterator<Item = &[f64; 2]>> = if pass == 0 {
            Box::new(p.iter())
        } else {
            Box::new(p.iter().rev())
        };
        for &q in iter {
            while h.len() >= start + 2 && cross(h[h.len() - 2], h[h.len() - 1], q) <= 0.0 {
                h.pop();
            }
            h.push(q);
        }
        h.pop();
    }
    h
}

fn track_with_cam(
    img: &Image<u8>,
    cam: &Cam,
    model: &ObjectModel,
    prior: &Isometry3<f64>,
    cfg: &ObjectTrackerConfig,
    passes: usize,
) -> ObjectTrackOutcome {
    track_with_cam_masked(img, cam, model, prior, cfg, passes, None)
}

#[allow(clippy::too_many_lines)]
fn track_with_cam_masked(
    img: &Image<u8>,
    cam: &Cam,
    model: &ObjectModel,
    prior: &Isometry3<f64>,
    cfg: &ObjectTrackerConfig,
    passes: usize,
    mask: Option<&OcclusionMask>,
) -> ObjectTrackOutcome {
    let mut pose = *prior;
    let mut last = None;
    for pass in 0..passes {
        #[allow(clippy::cast_possible_wrap, clippy::cast_possible_truncation)]
        let radius = (cfg.search_radius_px * 0.5_f64.powi(pass as i32)).max(cfg.refine_radius_px);
        let (samples, in_image, masked_px) = visible_samples_masked(model, cam, &pose, cfg, mask);
        let n_masked = masked_px.len();
        let to_cam =
            |t: &Isometry3<f64>, p: &Vector3<f64>| t.transform_vector(p) + t.translation.vector;
        let measured: Vec<Measured> = samples
            .iter()
            .filter_map(|s| {
                let xc = to_cam(&pose, &s.x_obj);
                let tc = pose.transform_vector(&s.tangent_obj);
                let (u0, normal) = image_normal(cam, &xc, &tc)?;
                if !cam.inside(u0, 2.0) {
                    return None;
                }
                let bright_c = s.bright_obj.map(|b| pose.transform_vector(&b));
                let polarity = expected_polarity(cam, &xc, bright_c, u0, normal);
                let cands = with_polarity(
                    search_normal(img, u0, normal, radius, cfg.min_gradient),
                    polarity,
                );
                Some(Measured {
                    sample: *s,
                    u0,
                    normal,
                    cands,
                })
            })
            .collect();

        let n_samples = samples.len();
        let mut weights = vec![0.0; measured.len()];
        let mut residuals = vec![0.0; measured.len()];
        let mut scale = cfg.min_scale_px;
        let mut info = Matrix6::<f64>::zeros();
        for it in 0..cfg.iterations {
            // Associate and linearise.
            let mut rows: Vec<([f64; 6], f64, usize)> = Vec::with_capacity(measured.len());
            for (i, m) in measured.iter().enumerate() {
                residuals[i] = f64::INFINITY;
                if m.cands.is_empty() {
                    continue;
                }
                let xc = to_cam(&pose, &m.sample.x_obj);
                let Some(u) = cam.project(&xc) else { continue };
                let Some(j) = pixel_jacobian(cam, &xc) else {
                    continue;
                };
                let best = m
                    .cands
                    .iter()
                    .map(|&(off, _)| {
                        let mx = m.u0[0] + off * m.normal[0];
                        let my = m.u0[1] + off * m.normal[1];
                        m.normal[0] * (mx - u[0]) + m.normal[1] * (my - u[1])
                    })
                    .min_by(|a, b| a.abs().total_cmp(&b.abs()))
                    .unwrap_or(f64::INFINITY);
                residuals[i] = best;
                let g = [
                    m.normal[0] * j[0][0] + m.normal[1] * j[1][0],
                    m.normal[0] * j[0][1] + m.normal[1] * j[1][1],
                    m.normal[0] * j[0][2] + m.normal[1] * j[1][2],
                ];
                let rot = skew_mul(&xc, &g);
                rows.push(([g[0], g[1], g[2], rot[0], rot[1], rot[2]], best, i));
            }
            let mut abs: Vec<f64> = rows.iter().map(|r| r.1.abs()).collect();
            let med = if abs.is_empty() {
                0.0
            } else {
                upper_median_in_place(&mut abs)
            };
            scale = (1.4826 * med).max(cfg.min_scale_px);
            let mut h = Matrix6::<f64>::zeros();
            let mut b = Vector6::<f64>::zeros();
            weights.fill(0.0);
            for (a, r, i) in &rows {
                let x = r.abs() / scale;
                let w = if it == 0 {
                    if x <= cfg.huber_k {
                        1.0
                    } else {
                        cfg.huber_k / x
                    }
                } else if x < cfg.tukey_c {
                    let q = 1.0 - (x / cfg.tukey_c).powi(2);
                    q * q
                } else {
                    0.0
                };
                weights[*i] = w;
                if w <= 0.0 {
                    continue;
                }
                let av = Vector6::from_row_slice(a);
                h += av * av.transpose() * w;
                b += av * (w * r);
            }
            info = h;
            let damped = h + Matrix6::identity() * (1e-9 + 1e-6 * h.trace() / 6.0);
            let Some(delta) = damped.lu().solve(&b) else {
                break;
            };
            let mut d = delta;
            let dp = Vector3::new(d[0], d[1], d[2]).norm();
            let dr = Vector3::new(d[3], d[4], d[5]).norm();
            let shrink = (0.02 / dp.max(1e-12)).min(0.17 / dr.max(1e-12)).min(1.0);
            d *= shrink;
            pose = apply_left(&pose, &d);
            if dp < 1e-6 && dr < 1e-6 {
                break;
            }
        }

        // Statistics at the final pose of this pass.
        let mut wsum = 0.0;
        let mut wr2 = 0.0;
        let mut n_in = 0;
        let mut overlay = ObjectPoseOverlay::default();
        for (i, m) in measured.iter().enumerate() {
            let xc = to_cam(&pose, &m.sample.x_obj);
            let u = cam.project(&xc).unwrap_or(m.u0);
            if weights[i] > 0.0 && residuals[i].is_finite() {
                n_in += 1;
                wsum += weights[i];
                wr2 += weights[i] * residuals[i] * residuals[i];
                if overlay.inliers.len() < 200 {
                    #[allow(clippy::cast_possible_truncation)]
                    overlay.inliers.push([
                        (u[0] + residuals[i] * m.normal[0]) as f32,
                        (u[1] + residuals[i] * m.normal[1]) as f32,
                    ]);
                }
            } else if overlay.outliers.len() < 200 {
                #[allow(clippy::cast_possible_truncation)]
                overlay.outliers.push([u[0] as f32, u[1] as f32]);
            }
        }
        let dof = 6.0;
        let sigma2 = if wsum > dof {
            (wr2 / (wsum - dof)).max(cfg.min_scale_px.powi(2) * 0.25)
        } else {
            scale * scale
        };
        let tol = ModelTolerance::of(model, cam.focal_px(), &pose);
        let floor = floor_covariance(
            &pose,
            widen(cfg.floor_pos_m, tol.pos_m),
            widen(cfg.floor_rot_rad, tol.rot_rad),
        );
        let cov = info.try_inverse().map_or_else(
            || Matrix6::repeat(1.0),
            |inv| inv * (cfg.covariance_scale * sigma2) + floor,
        );
        #[allow(clippy::cast_precision_loss)]
        let inlier_ratio = if n_samples > 0 {
            n_in as f64 / n_samples as f64
        } else {
            0.0
        };
        let residual_px = if wsum > 0.0 {
            (wr2 / wsum).sqrt()
        } else {
            f64::INFINITY
        };
        #[allow(clippy::cast_precision_loss)]
        let in_view_ratio = if n_samples > 0 {
            in_image as f64 / n_samples as f64
        } else {
            0.0
        };
        #[allow(clippy::cast_precision_loss)]
        let visible_fraction = if n_samples + n_masked > 0 {
            n_samples as f64 / (n_samples + n_masked) as f64
        } else {
            1.0
        };
        let occluded = mask.is_some_and(|m| {
            n_masked > 0
                && (visible_fraction < m.min_visible_fraction || n_samples < cfg.min_samples)
        });
        let state =
            if occluded || n_samples < cfg.min_samples || inlier_ratio < cfg.lost_inlier_ratio {
                ObjectTrackState::Lost
            } else if inlier_ratio < cfg.degraded_inlier_ratio
                || residual_px > widen(cfg.degraded_residual_px, tol.px)
            {
                ObjectTrackState::Degraded
            } else {
                ObjectTrackState::Tracked
            };
        // Only the last pass's outcome is returned.
        if pass + 1 == passes {
            overlay.model_segments = model_segments(model, cam, &pose);
            #[allow(clippy::cast_possible_truncation)]
            overlay.masked.extend(
                masked_px
                    .iter()
                    .take(200)
                    .map(|u| [u[0] as f32, u[1] as f32]),
            );
        }
        last = Some(ObjectTrackOutcome {
            camera_se3_object: pose,
            covariance: cov,
            inlier_ratio,
            residual_px,
            n_samples,
            n_inliers: n_in,
            in_view_ratio,
            n_masked,
            visible_fraction,
            occluded,
            state,
            overlay,
        });
    }
    last.expect("at least one pass")
}

/// Dense check of a solved pose: `(visible samples, samples without an image edge within
/// `verify_tolerance_px`, samples inside the image that a predicted occluder of `mask` hides
/// and that are therefore not checked)`.
fn verify_misses_masked(
    img: &Image<u8>,
    cam: &Cam,
    model: &ObjectModel,
    pose: &Isometry3<f64>,
    cfg: &ObjectTrackerConfig,
    mask: Option<&OcclusionMask>,
) -> (usize, usize, usize) {
    let dense = ObjectTrackerConfig {
        sample_spacing_px: cfg.verify_spacing_px,
        max_samples: 4000,
        ..*cfg
    };
    let (samples, _, masked) = visible_samples_masked(model, cam, pose, &dense, mask);
    let n_masked = masked.iter().filter(|&&u| cam.inside(u, 3.0)).count();
    let tol = ModelTolerance::of(model, cam.focal_px(), pose);
    let tolerance_px = widen(cfg.verify_tolerance_px, tol.px);
    let mut misses = 0;
    let mut n = 0;
    for smp in &samples {
        let xc = pose.transform_vector(&smp.x_obj) + pose.translation.vector;
        let tc = pose.transform_vector(&smp.tangent_obj);
        let Some((u, normal)) = image_normal(cam, &xc, &tc) else {
            continue;
        };
        if !cam.inside(u, 3.0) {
            continue;
        }
        n += 1;
        let bright_c = smp.bright_obj.map(|b| pose.transform_vector(&b));
        let polarity = expected_polarity(cam, &xc, bright_c, u, normal);
        let cands = with_polarity(
            search_normal(img, u, normal, tolerance_px + 1.0, cfg.min_gradient),
            polarity,
        );
        if !cands.iter().any(|c| c.0.abs() <= tolerance_px) {
            misses += 1;
        }
    }
    (n, misses, n_masked)
}

/// A model's tolerance ([`ObjectModel::tolerance_m`]) at a pose: as an image distance at the
/// object's range (px), an object position (m) and an orientation over the model's radius
/// (rad). Every field is `None` for a model without a tolerance.
#[derive(Clone, Copy, Debug)]
struct ModelTolerance {
    px: Option<f64>,
    pos_m: Option<f64>,
    rot_rad: Option<f64>,
}

impl ModelTolerance {
    fn of(model: &ObjectModel, focal_px: f64, cam_se3_obj: &Isometry3<f64>) -> Self {
        let Some(t) = model.tolerance_m else {
            return Self {
                px: None,
                pos_m: None,
                rot_rad: None,
            };
        };
        let range = cam_se3_obj.translation.vector.z.max(0.05);
        let radius = model
            .positions_obj_m
            .iter()
            .map(|p| p.norm())
            .fold(0.0_f64, f64::max)
            .max(0.01);
        Self {
            px: Some(focal_px * t / range),
            pos_m: Some(t),
            rot_rad: Some(t / radius),
        }
    }
}

/// `base` widened by a tolerance term in quadrature (`base` itself without one).
fn widen(base: f64, term: Option<f64>) -> f64 {
    term.map_or(base, |t| base.hypot(t))
}

/// The tracker's covariance re-expressed about the object origin (G8, ADR 0018).
///
/// The tracker solves for a left perturbation about the *camera* origin
/// (`x_c ← Exp(δθ)·x_c + δp`, see `apply_left`), so the position block of
/// [`ObjectTrackOutcome::covariance`] is not the covariance of the object position: a rotation
/// about the camera centre moves the object by `δθ × t`, and the solver trades the two. The
/// [`vg_core::ObjectPoseObservation`] contract and the SE(3) filter use the object-origin
/// position error `δp' = δp + δθ × t = δp − [t]×·δθ`. This returns `A·Σ·Aᵀ` with
/// `A = [[I, −[t]×], [0, I]]`, `t` the object position in the camera frame; it is the inverse of
/// the mapping [`floor_covariance`] applies. At a 0.32 m wrist stand-off the difference is a
/// fraction of a millimetre; at a 0.85 m static camera it is the dominant term. The G7 wrist
/// runs keep the tracker's covariance as it was (their logged results do not move); the G8
/// static-camera runs convert.
#[must_use]
pub fn covariance_about_object_origin(
    camera_se3_object: &Isometry3<f64>,
    cov: &Matrix6<f64>,
) -> Matrix6<f64> {
    let t = camera_se3_object.translation.vector;
    let mut a = Matrix6::<f64>::identity();
    a.fixed_view_mut::<3, 3>(0, 3)
        .copy_from(&(-t.cross_matrix()));
    a * cov * a.transpose()
}

/// Object-centred accuracy floor (`σ_p` per axis at the object origin, `σ_r` about it) as a
/// camera-frame left-perturbation covariance: `δθ = b`, `δp = a + [t]×·b`.
fn floor_covariance(cam_se3_obj: &Isometry3<f64>, sigma_p: f64, sigma_r: f64) -> Matrix6<f64> {
    let t = cam_se3_obj.translation.vector;
    let mut m = Matrix6::<f64>::identity();
    m.fixed_view_mut::<3, 3>(0, 3).copy_from(&t.cross_matrix());
    let (vp, vr) = (sigma_p * sigma_p, sigma_r * sigma_r);
    let d = Matrix6::from_diagonal(&Vector6::new(vp, vp, vp, vr, vr, vr));
    m * d * m.transpose()
}

fn model_segments(model: &ObjectModel, cam: &Cam, pose: &Isometry3<f64>) -> Vec<[[f32; 2]; 2]> {
    let to_cam = |p: &Vector3<f64>| pose.transform_vector(p) + pose.translation.vector;
    let mut raster = DepthRaster::new(cam.raster(0.5));
    raster.rasterize(pose, &model.positions_obj_m, &model.triangles, 0.02);
    let mut out = Vec::new();
    for chain in &model.edges {
        for (a, b) in chain.segments() {
            let mid = to_cam(&((a + b) * 0.5));
            if !raster.is_visible(&mid, 1.5e-3 + 0.004 * mid.z) {
                continue;
            }
            if let (Some(ua), Some(ub)) = (cam.project(&to_cam(&a)), cam.project(&to_cam(&b))) {
                #[allow(clippy::cast_possible_truncation)]
                out.push([[ua[0] as f32, ua[1] as f32], [ub[0] as f32, ub[1] as f32]]);
            }
            if out.len() >= 800 {
                return out;
            }
        }
    }
    out
}

// ------------------------------------------------------------------------------------------
// Detector

struct OrientedDistance {
    width: usize,
    height: usize,
    /// Truncated distance to the nearest edge pixel, per orientation bin (4 bins over 180°).
    bins: [Vec<f32>; 4],
}

const DT_CAP: f32 = 10.0;

/// Where predicted occluders begin along each pixel ray, on a coarse pinhole grid, for the
/// cold-start search (G8, ADR 0018). A chamfer sample at depth `z` projecting into a cell is
/// hidden when an occluder (grown by the mask's margins) starts in front of it along that
/// cell's ray. The search projects with the pinhole model, so the grid does too. Built once per
/// masked search: about 6 ms for a 1920 × 1200 image (480 × 300 cells, release, 12-core M4 Pro,
/// 2026-12-10, machine shared with other builds), about 1 % of the cold start; it is part of
/// the detect stage's wall time.
struct OccluderDepthMap {
    cell_px: f64,
    w: usize,
    h: usize,
    /// Camera-frame depth at which the cell's ray enters an occluder (`INFINITY`: never).
    entry_z: Vec<f64>,
}

impl OccluderDepthMap {
    /// Cell size (px) of the grid.
    const CELL_PX: f64 = 4.0;
    /// Far end of the tested ray segment (m of depth).
    const FAR_Z_M: f64 = 4.0;

    fn build(cam: &Cam, mask: &OcclusionMask) -> Self {
        let rad = mask.margin_px / cam.focal_px();
        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
        let (w, h) = (
            (cam.width / Self::CELL_PX).ceil() as usize,
            (cam.height / Self::CELL_PX).ceil() as usize,
        );
        let eye = Point3::origin();
        let blocked = |p: &Point3<f64>| {
            mask.occluders
                .blocks_line_of_sight(&eye, p, mask.margin_m, rad, 0.0)
        };
        let mut entry_z = vec![f64::INFINITY; w * h];
        for j in 0..h {
            for i in 0..w {
                #[allow(clippy::cast_precision_loss)]
                let (u, v) = (
                    (i as f64 + 0.5) * Self::CELL_PX,
                    (j as f64 + 0.5) * Self::CELL_PX,
                );
                let dir = Vector3::new((u - cam.cx) / cam.fx, (v - cam.cy) / cam.fy, 1.0);
                if !blocked(&Point3::from(dir * Self::FAR_Z_M)) {
                    continue;
                }
                // The segment from the eye is blocked from some depth on: bisect for it.
                let (mut lo, mut hi) = (0.0, Self::FAR_Z_M);
                for _ in 0..14 {
                    let mid = 0.5 * (lo + hi);
                    if blocked(&Point3::from(dir * mid)) {
                        hi = mid;
                    } else {
                        lo = mid;
                    }
                }
                entry_z[j * w + i] = hi;
            }
        }
        Self {
            cell_px: Self::CELL_PX,
            w,
            h,
            entry_z,
        }
    }

    /// A point at depth `z` projecting to pinhole pixel `u` is behind an occluder.
    fn hides(&self, u: [f64; 2], z: f64) -> bool {
        if !(u[0] >= 0.0 && u[1] >= 0.0) {
            return false;
        }
        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
        let (i, j) = (
            (u[0] / self.cell_px) as usize,
            (u[1] / self.cell_px) as usize,
        );
        i < self.w && j < self.h && z - LINE_OF_SIGHT_END_CLEARANCE_M > self.entry_z[j * self.w + i]
    }
}

fn orientation_bin(angle: f64) -> usize {
    let a = angle.rem_euclid(std::f64::consts::PI);
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    let b = ((a / (std::f64::consts::PI / 4.0)) + 0.5).floor() as usize;
    b % 4
}

fn distance_transform(edges: &[bool], w: usize, h: usize) -> Vec<f32> {
    let mut d: Vec<f32> = edges
        .iter()
        .map(|&e| if e { 0.0 } else { DT_CAP })
        .collect();
    let (a, b) = (1.0_f32, std::f32::consts::SQRT_2);
    for y in 0..h {
        for x in 0..w {
            let i = y * w + x;
            let mut v = d[i];
            if x > 0 {
                v = v.min(d[i - 1] + a);
            }
            if y > 0 {
                v = v.min(d[i - w] + a);
                if x > 0 {
                    v = v.min(d[i - w - 1] + b);
                }
                if x + 1 < w {
                    v = v.min(d[i - w + 1] + b);
                }
            }
            d[i] = v;
        }
    }
    for y in (0..h).rev() {
        for x in (0..w).rev() {
            let i = y * w + x;
            let mut v = d[i];
            if x + 1 < w {
                v = v.min(d[i + 1] + a);
            }
            if y + 1 < h {
                v = v.min(d[i + w] + a);
                if x + 1 < w {
                    v = v.min(d[i + w + 1] + b);
                }
                if x > 0 {
                    v = v.min(d[i + w - 1] + b);
                }
            }
            d[i] = v.min(DT_CAP);
        }
    }
    d
}

fn oriented_distance(img: &Image<u8>, min_grad: f64) -> OrientedDistance {
    let (w, h) = (img.width(), img.height());
    let d = img.data();
    let p = |x: usize, y: usize| f64::from(d[y * w + x]);
    let mut gx = vec![0.0; w * h];
    let mut gy = vec![0.0; w * h];
    for y in 1..h - 1 {
        for x in 1..w - 1 {
            gx[y * w + x] = (p(x + 1, y - 1) + 2.0 * p(x + 1, y) + p(x + 1, y + 1)
                - p(x - 1, y - 1)
                - 2.0 * p(x - 1, y)
                - p(x - 1, y + 1))
                / 8.0;
            gy[y * w + x] = (p(x - 1, y + 1) + 2.0 * p(x, y + 1) + p(x + 1, y + 1)
                - p(x - 1, y - 1)
                - 2.0 * p(x, y - 1)
                - p(x + 1, y - 1))
                / 8.0;
        }
    }
    let mag = |i: usize| gx[i].hypot(gy[i]);
    let mut edge_bins: [Vec<bool>; 4] = std::array::from_fn(|_| vec![false; w * h]);
    for y in 1..h - 1 {
        for x in 1..w - 1 {
            let i = y * w + x;
            let m = mag(i);
            if m < min_grad {
                continue;
            }
            // Non-maximum suppression along the quantised gradient direction.
            let g_angle = gy[i].atan2(gx[i]);
            let (dx, dy): (isize, isize) = match orientation_bin(g_angle) {
                0 => (1, 0),
                1 => (1, 1),
                2 => (0, 1),
                _ => (-1, 1),
            };
            let j1 = i.wrapping_add_signed(dy * w.cast_signed() + dx);
            let j2 = i.wrapping_add_signed(-(dy * w.cast_signed() + dx));
            if m < mag(j1) || m < mag(j2) {
                continue;
            }
            // Edge direction is perpendicular to the gradient.
            let bin = orientation_bin(g_angle + std::f64::consts::FRAC_PI_2);
            edge_bins[bin][i] = true;
        }
    }
    OrientedDistance {
        width: w,
        height: h,
        bins: edge_bins.map(|e| distance_transform(&e, w, h)),
    }
}

impl OrientedDistance {
    fn cost(&self, u: [f64; 2], edge_angle: f64) -> f32 {
        #[allow(clippy::cast_precision_loss)]
        if u[0] < 0.0
            || u[1] < 0.0
            || u[0] > (self.width - 1) as f64
            || u[1] > (self.height - 1) as f64
        {
            return DT_CAP;
        }
        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
        let i = (u[1].round() as usize) * self.width + u[0].round() as usize;
        let b = orientation_bin(edge_angle);
        self.bins[b][i]
            .min(self.bins[(b + 1) % 4][i] + 2.0)
            .min(self.bins[(b + 3) % 4][i] + 2.0)
    }
}

/// Top-surface edge samples (object frame) with their tangents, for chamfer scoring.
fn detection_samples(model: &ObjectModel, spacing_m: f64) -> Vec<Sample> {
    let mut out = Vec::new();
    for chain in &model.edges {
        for (a, b) in chain.segments() {
            if a.z < 0.5e-3 && b.z < 0.5e-3 {
                continue;
            }
            push_segment_samples(&mut out, a, b, spacing_m);
        }
    }
    out
}

/// Occluding-contour samples (object frame) of a mesh-derived model for the chamfer scoring
/// of one yaw hypothesis: contours depend on the view, so they are those seen from the camera
/// with the object at the centre of the search area, turned by `rot`. Empty for models
/// without contours.
fn detection_view_samples(
    model: &ObjectModel,
    hint: &SupportPlaneHint,
    world_se3_camera: &Isometry3<f64>,
    rot: &UnitQuaternion<f64>,
    spacing_m: f64,
) -> Vec<Sample> {
    let mut out = Vec::new();
    if let Some(contours) = &model.occluding_contours {
        let world_se3_hypothesis = Isometry3::from_parts(
            Translation3::new(
                hint.search_center_m[0],
                hint.search_center_m[1],
                hint.world_z_m,
            ),
            *rot,
        );
        let eye_obj = world_se3_hypothesis
            .inverse_transform_point(&Point3::from(world_se3_camera.translation.vector))
            .coords;
        for (a, b) in contours.segments_seen_from(&eye_obj) {
            push_segment_samples(&mut out, a, b, spacing_m);
        }
    }
    out
}

/// Depth raster of the model at the search-centre hypothesis of one yaw, and that
/// hypothesis as `camera_se3_object`, for hidden-line removal of the chamfer samples.
fn hidden_line_raster(
    model: &ObjectModel,
    cam: &Cam,
    cam_se3_world: &Isometry3<f64>,
    hint: &SupportPlaneHint,
    rot: &UnitQuaternion<f64>,
) -> (DepthRaster, Isometry3<f64>) {
    let cam_se3_hyp = cam_se3_world
        * Isometry3::from_parts(
            Translation3::new(
                hint.search_center_m[0],
                hint.search_center_m[1],
                hint.world_z_m,
            ),
            *rot,
        );
    let mut raster = DepthRaster::new(cam.raster(0.5));
    raster.rasterize(&cam_se3_hyp, &model.positions_obj_m, &model.triangles, 0.02);
    (raster, cam_se3_hyp)
}

fn push_segment_samples(out: &mut Vec<Sample>, a: Vector3<f64>, b: Vector3<f64>, spacing_m: f64) {
    let t = b - a;
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    let n = ((t.norm() / spacing_m).floor() as usize).max(1);
    for i in 0..n {
        #[allow(clippy::cast_precision_loss)]
        let f = (i as f64 + 0.5) / n as f64;
        out.push(Sample {
            x_obj: a + t * f,
            tangent_obj: t,
            bright_obj: None,
        });
    }
}

/// Cold-start pose search in the eye-in-hand image `img` (see the module docs). Uses only
/// the `assumed` eye-in-hand camera calibration.
///
/// `world_se3_camera` is the *assumed* camera pose at capture; the returned pose is
/// `camera_se3_object`. Equivalent to [`search_object_hypotheses`] over the whole hint area
/// followed by [`refine_and_verify_object_pose`].
///
/// # Errors
/// Propagates camera-model construction errors.
pub fn detect_object_pose(
    img: &Image<u8>,
    assumed: &AssumedCalibration,
    model: &ObjectModel,
    world_se3_camera: &Isometry3<f64>,
    hint: &SupportPlaneHint,
    cfg: &ObjectTrackerConfig,
) -> Result<ObjectDetectOutcome> {
    detect_object_pose_in(
        img,
        &assumed.inner().eye_in_hand,
        model,
        world_se3_camera,
        hint,
        cfg,
    )
}

/// [`detect_object_pose`] for an arbitrary camera (see [`track_object_pose_in`]).
/// `world_se3_camera` is the assumed pose of that camera at capture.
///
/// # Errors
/// Propagates camera-model construction errors.
pub fn detect_object_pose_in(
    img: &Image<u8>,
    camera: &CameraCalibration,
    model: &ObjectModel,
    world_se3_camera: &Isometry3<f64>,
    hint: &SupportPlaneHint,
    cfg: &ObjectTrackerConfig,
) -> Result<ObjectDetectOutcome> {
    let search =
        search_object_hypotheses_in(img, camera, model, world_se3_camera, hint, None, cfg)?;
    refine_and_verify_object_pose_in(img, camera, model, world_se3_camera, &search, cfg)
}

/// [`detect_object_pose_in`] with predicted occluders (G8, ADR 0018): the chamfer search skips
/// the samples the occluders hide at each hypothesis, every seed is refined by the masked
/// tracker and verified on its unmasked samples, and a refined pose the occluders make blind is
/// dropped. A cold re-search therefore neither scores nor verifies against the edges of the
/// predicted arm or the plate it holds. With no occluder in `mask` it equals
/// [`detect_object_pose_in`].
///
/// # Errors
/// Propagates camera-model construction errors.
pub fn detect_object_pose_masked_in(
    img: &Image<u8>,
    camera: &CameraCalibration,
    model: &ObjectModel,
    world_se3_camera: &Isometry3<f64>,
    hint: &SupportPlaneHint,
    cfg: &ObjectTrackerConfig,
    mask: &OcclusionMask,
) -> Result<ObjectDetectOutcome> {
    let frame = DetectFrame::new(img, camera, model, world_se3_camera, cfg, Some(mask))?;
    let search = search_hypotheses(&frame, hint, None);
    Ok(refine_and_verify(&frame, &search, &mut |_| true))
}

/// Cold start restricted to an externally supplied image region (ADR 0017): the chamfer
/// search runs only over support-plane positions whose projected model centre lies inside
/// `proposal` (and inside the hint area), then goes through the same refinement, dense
/// verification and ambiguity verdict as [`detect_object_pose`]. A proposal never yields a
/// pose by itself: if nothing in it verifies, the outcome has no winner.
///
/// # Errors
/// Propagates camera-model construction errors.
pub fn detect_object_pose_in_proposal(
    img: &Image<u8>,
    assumed: &AssumedCalibration,
    model: &ObjectModel,
    world_se3_camera: &Isometry3<f64>,
    hint: &SupportPlaneHint,
    proposal: &ObjectProposal,
    cfg: &ObjectTrackerConfig,
) -> Result<ObjectDetectOutcome> {
    let camera = &assumed.inner().eye_in_hand;
    let search = search_object_hypotheses_in(
        img,
        camera,
        model,
        world_se3_camera,
        hint,
        Some(proposal),
        cfg,
    )?;
    refine_and_verify_object_pose_in(img, camera, model, world_se3_camera, &search, cfg)
}

/// Pose hypotheses of the oriented chamfer search on the support plane.
#[derive(Clone, Debug, PartialEq)]
pub struct ObjectSearchResult {
    /// Hypotheses kept after non-maximum suppression (`world_se3_object` on the support
    /// plane, assumed world), best chamfer score first, at most
    /// [`ObjectTrackerConfig::detect_refine_top`].
    pub seeds_world_se3_object: Vec<Isometry3<f64>>,
    /// Chamfer hypotheses evaluated.
    pub hypotheses: usize,
}

/// The search half of [`detect_object_pose`]: an oriented chamfer search over `(x, y, yaw)` on
/// the support plane of `hint`, optionally restricted to an image-space `region`.
///
/// With a region, the hint area is first clipped to the back-projection of the region's
/// outline onto the support plane, and only positions whose projected model centre lies
/// inside the region are scored. Without one, the search is exactly the one
/// [`detect_object_pose`] has always run.
///
/// # Errors
/// Propagates camera-model construction errors.
pub fn search_object_hypotheses(
    img: &Image<u8>,
    assumed: &AssumedCalibration,
    model: &ObjectModel,
    world_se3_camera: &Isometry3<f64>,
    hint: &SupportPlaneHint,
    region: Option<&ObjectProposal>,
    cfg: &ObjectTrackerConfig,
) -> Result<ObjectSearchResult> {
    search_object_hypotheses_in(
        img,
        &assumed.inner().eye_in_hand,
        model,
        world_se3_camera,
        hint,
        region,
        cfg,
    )
}

/// [`search_object_hypotheses`] for an arbitrary camera (see [`track_object_pose_in`]).
///
/// # Errors
/// Propagates camera-model construction errors.
pub fn search_object_hypotheses_in(
    img: &Image<u8>,
    camera: &CameraCalibration,
    model: &ObjectModel,
    world_se3_camera: &Isometry3<f64>,
    hint: &SupportPlaneHint,
    region: Option<&ObjectProposal>,
    cfg: &ObjectTrackerConfig,
) -> Result<ObjectSearchResult> {
    let frame = DetectFrame::new(img, camera, model, world_se3_camera, cfg, None)?;
    Ok(search_hypotheses(&frame, hint, region))
}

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

/// The oriented chamfer search of [`search_object_hypotheses_in`]. With predicted occluders
/// (`frame.mask`, G8) it skips, at every hypothesis, the chamfer samples they hide: those are
/// neither scored against an image edge nor counted in the hypothesis' mean cost, so the edges
/// of the arm or a held plate cannot pull a hypothesis onto them, and a hypothesis with less
/// than `mask.min_visible_fraction` of its samples unmasked gets the worst cost. Without a mask
/// this is exactly the unmasked search.
#[allow(clippy::too_many_lines)]
fn search_hypotheses(
    frame: &DetectFrame<'_>,
    hint: &SupportPlaneHint,
    region: Option<&ObjectProposal>,
) -> ObjectSearchResult {
    let &DetectFrame {
        img,
        ref cam,
        model,
        world_se3_camera,
        cfg,
        mask,
    } = frame;
    let depth_map = mask
        .filter(|m| !m.occluders.is_empty())
        .map(|m| OccluderDepthMap::build(cam, m));
    let cam_se3_world = world_se3_camera.inverse();
    let period = std::f64::consts::TAU / f64::from(model.symmetry.order());

    let pinhole = |p: &Vector3<f64>| -> Option<[f64; 2]> {
        (p.z > 1e-3).then(|| [cam.fx * p.x / p.z + cam.cx, cam.fy * p.y / p.z + cam.cy])
    };

    // The search box on the support plane: the hint area, clipped to the region's footprint.
    let (center, half) = match region {
        None => (hint.search_center_m, hint.search_half_extent_m),
        Some(r) => match region_footprint(cam, world_se3_camera, hint, r) {
            Some(b) => b,
            // The region does not meet the support plane inside the hint area.
            None => {
                return ObjectSearchResult {
                    seeds_world_se3_object: Vec::new(),
                    hypotheses: 0,
                };
            }
        },
    };
    let dt = oriented_distance(img, cfg.min_gradient * 1.5);
    let samples = detection_samples(model, 3e-3);
    let centre_obj = model.center_obj_m().coords;

    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    let nx = ((2.0 * half[0] / cfg.detect_step_m).floor() as usize) + 1;
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    let ny = ((2.0 * half[1] / cfg.detect_step_m).floor() as usize) + 1;
    let mut scored: Vec<(f32, f64, f64, f64)> = Vec::with_capacity(nx * ny * cfg.detect_yaw_steps);
    for k in 0..cfg.detect_yaw_steps {
        #[allow(clippy::cast_precision_loss)]
        let yaw = period * k as f64 / cfg.detect_yaw_steps as f64;
        let rot = UnitQuaternion::from_axis_angle(&Vector3::z_axis(), yaw);
        let view = detection_view_samples(model, hint, world_se3_camera, &rot, 3e-3);
        let hidden = cfg
            .detect_hidden_lines
            .then(|| hidden_line_raster(model, cam, &cam_se3_world, hint, &rot));
        let rotated: Vec<(Vector3<f64>, Vector3<f64>)> = samples
            .iter()
            .chain(&view)
            .filter(|s| {
                hidden.as_ref().is_none_or(|(raster, cam_se3_hyp)| {
                    let xc = cam_se3_hyp.transform_point(&Point3::from(s.x_obj)).coords;
                    raster.is_unoccluded(&xc, 1.5e-3 + 0.004 * xc.z)
                })
            })
            .map(|s| (rot * s.x_obj, rot * s.tangent_obj))
            .collect();
        let centre_rot = rot * centre_obj;
        for iy in 0..ny {
            #[allow(clippy::cast_precision_loss)]
            let y = center[1] - half[1] + iy as f64 * cfg.detect_step_m;
            for ix in 0..nx {
                #[allow(clippy::cast_precision_loss)]
                let x = center[0] - half[0] + ix as f64 * cfg.detect_step_m;
                let origin = Vector3::new(x, y, hint.world_z_m);
                if let Some(r) = region {
                    let pc = cam_se3_world * Point3::from(origin + centre_rot);
                    if !cam
                        .project(&pc.coords)
                        .is_some_and(|u| r.contains(u[0], u[1]))
                    {
                        continue;
                    }
                }
                let mut cost = 0.0_f32;
                let mut used = 0_usize;
                for (p, t) in &rotated {
                    let pw = origin + p;
                    let pc = cam_se3_world * Point3::from(pw);
                    let tc = cam_se3_world.rotation * t;
                    let u = pinhole(&pc.coords);
                    if let (Some(map), Some(u)) = (&depth_map, u)
                        && map.hides(u, pc.z)
                    {
                        continue;
                    }
                    let c = match (u, pinhole(&(pc.coords + tc * (1e-3 / t.norm().max(1e-12))))) {
                        (Some(u), Some(v)) => dt.cost(u, (v[1] - u[1]).atan2(v[0] - u[0])),
                        _ => DT_CAP,
                    };
                    cost += c;
                    used += 1;
                }
                let mean = hypothesis_mean_cost(
                    cost,
                    used,
                    rotated.len(),
                    mask.map(|m| m.min_visible_fraction),
                );
                scored.push((mean, x, y, yaw));
            }
        }
    }
    let hypotheses = scored.len();
    scored.sort_by(|a, b| a.0.total_cmp(&b.0));

    // Non-maximum suppression in (x, y, yaw mod period).
    let mut picked: Vec<(f64, f64, f64)> = Vec::new();
    for &(_, x, y, yaw) in &scored {
        let far = picked.iter().all(|&(px, py, pyaw)| {
            let dyaw = (yaw - pyaw).rem_euclid(period);
            let dyaw = dyaw.min(period - dyaw);
            (x - px).hypot(y - py) > 0.010 || dyaw > 20f64.to_radians()
        });
        if far {
            picked.push((x, y, yaw));
            if picked.len() >= cfg.detect_refine_top {
                break;
            }
        }
    }
    ObjectSearchResult {
        seeds_world_se3_object: picked
            .iter()
            .map(|&(x, y, yaw)| {
                Isometry3::from_parts(
                    Translation3::new(x, y, hint.world_z_m),
                    UnitQuaternion::from_axis_angle(&Vector3::z_axis(), yaw),
                )
            })
            .collect(),
        hypotheses,
    }
}

/// Axis-aligned support-plane box (centre, half extents) of `region`'s outline back-projected
/// through the assumed camera onto the plane `z = hint.world_z_m`, clipped to the hint area.
/// `None` when the outline misses the plane or the hint area.
fn region_footprint(
    cam: &Cam,
    world_se3_camera: &Isometry3<f64>,
    hint: &SupportPlaneHint,
    region: &ObjectProposal,
) -> Option<([f64; 2], [f64; 2])> {
    let (mut lo, mut hi) = ([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]);
    for [u, v] in region.outline_px() {
        let ray = cam
            .model
            .backproject_pixel(&nalgebra::Point2::new(u, v))
            .direction;
        let d = world_se3_camera.rotation * ray;
        let o = world_se3_camera.translation.vector;
        if d.z.abs() < 1e-9 {
            return None;
        }
        let t = (hint.world_z_m - o.z) / d.z;
        if t <= 0.0 {
            return None;
        }
        let p = o + d * t;
        for i in 0..2 {
            lo[i] = lo[i].min(p[i]);
            hi[i] = hi[i].max(p[i]);
        }
    }
    let mut center = [0.0; 2];
    let mut half = [0.0; 2];
    for i in 0..2 {
        let a = lo[i].max(hint.search_center_m[i] - hint.search_half_extent_m[i]);
        let b = hi[i].min(hint.search_center_m[i] + hint.search_half_extent_m[i]);
        if b < a || a.is_nan() || b.is_nan() {
            return None;
        }
        center[i] = 0.5 * (a + b);
        half[i] = 0.5 * (b - a);
    }
    Some((center, half))
}

/// The verification half of [`detect_object_pose`]: refine every seed with the tracker,
/// re-check each refined pose against dense model-edge samples, test the near-symmetric
/// copies of the best pose of a near-cyclic model, rank, and decide whether the best is a
/// clear winner (see the module docs).
///
/// # Errors
/// Propagates camera-model construction errors.
pub fn refine_and_verify_object_pose(
    img: &Image<u8>,
    assumed: &AssumedCalibration,
    model: &ObjectModel,
    world_se3_camera: &Isometry3<f64>,
    search: &ObjectSearchResult,
    cfg: &ObjectTrackerConfig,
) -> Result<ObjectDetectOutcome> {
    refine_and_verify_object_pose_in(
        img,
        &assumed.inner().eye_in_hand,
        model,
        world_se3_camera,
        search,
        cfg,
    )
}

/// [`refine_and_verify_object_pose`] for an arbitrary camera (see [`track_object_pose_in`]).
///
/// # Errors
/// Propagates camera-model construction errors.
pub fn refine_and_verify_object_pose_in(
    img: &Image<u8>,
    camera: &CameraCalibration,
    model: &ObjectModel,
    world_se3_camera: &Isometry3<f64>,
    search: &ObjectSearchResult,
    cfg: &ObjectTrackerConfig,
) -> Result<ObjectDetectOutcome> {
    refine_and_verify_object_pose_filtered_in(
        img,
        camera,
        model,
        world_se3_camera,
        search,
        cfg,
        &mut |_| true,
    )
}

/// [`refine_and_verify_object_pose`] with an extra acceptance test on every refined pose
/// (for example an appearance identity check): refined hypotheses that `accept` rejects are
/// dropped *before* ranking, the runner-up and the ambiguity verdict, so a rejected
/// lookalike neither wins nor makes the accepted best ambiguous. With an `accept` that
/// returns `true` for everything it is exactly [`refine_and_verify_object_pose`].
///
/// # Errors
/// Propagates camera-model construction errors.
pub fn refine_and_verify_object_pose_filtered(
    img: &Image<u8>,
    assumed: &AssumedCalibration,
    model: &ObjectModel,
    world_se3_camera: &Isometry3<f64>,
    search: &ObjectSearchResult,
    cfg: &ObjectTrackerConfig,
    accept: &mut dyn FnMut(&ObjectTrackOutcome) -> bool,
) -> Result<ObjectDetectOutcome> {
    refine_and_verify_object_pose_filtered_in(
        img,
        &assumed.inner().eye_in_hand,
        model,
        world_se3_camera,
        search,
        cfg,
        accept,
    )
}

/// [`refine_and_verify_object_pose_filtered`] for an arbitrary camera (see
/// [`track_object_pose_in`]).
///
/// # Errors
/// Propagates camera-model construction errors.
pub fn refine_and_verify_object_pose_filtered_in(
    img: &Image<u8>,
    camera: &CameraCalibration,
    model: &ObjectModel,
    world_se3_camera: &Isometry3<f64>,
    search: &ObjectSearchResult,
    cfg: &ObjectTrackerConfig,
    accept: &mut dyn FnMut(&ObjectTrackOutcome) -> bool,
) -> Result<ObjectDetectOutcome> {
    let frame = DetectFrame::new(img, camera, model, world_se3_camera, cfg, None)?;
    Ok(refine_and_verify(&frame, search, accept))
}

/// The refinement and verification of [`refine_and_verify_object_pose_filtered_in`]. With
/// predicted occluders (`frame.mask`, G8) each seed is refined by the masked tracker and
/// verified on the unmasked dense samples only: a refined pose the occluders make blind
/// (`occluded`) cannot be verified and is dropped (and counted in
/// [`ObjectDetectOutcome::occluded_refinements`]), and the hidden samples of a partly masked
/// pose are charged a pessimistic miss rate ([`masked_rank_misses`]) so a hypothesis does not
/// win by hiding behind the robot. Without a mask this is exactly the unmasked refinement.
#[allow(clippy::too_many_lines)]
fn refine_and_verify(
    frame: &DetectFrame<'_>,
    search: &ObjectSearchResult,
    accept: &mut dyn FnMut(&ObjectTrackOutcome) -> bool,
) -> ObjectDetectOutcome {
    let &DetectFrame {
        img,
        ref cam,
        model,
        world_se3_camera,
        cfg,
        mask,
    } = frame;
    let cam_se3_world = world_se3_camera.inverse();
    let hypotheses = search.hypotheses;
    let track = |prior: &Isometry3<f64>, cfg: &ObjectTrackerConfig, passes: usize| {
        track_with_cam_masked(img, cam, model, prior, cfg, passes, mask)
    };
    let misses_of = |pose: &Isometry3<f64>| -> usize {
        let (n, misses, n_masked) = verify_misses_masked(img, cam, model, pose, cfg, mask);
        masked_rank_misses(n, misses, n_masked)
    };
    // A refinement the occluders leave blind cannot be verified: it is counted and dropped
    // before the (dense, costly) verification.
    let mut n_occluded = 0_usize;
    let mut refined: Vec<(ObjectTrackOutcome, usize)> = Vec::new();
    for world_se3_obj in &search.seeds_world_se3_object {
        let prior = cam_se3_world * world_se3_obj;
        let out = track(&prior, cfg, cfg.passes);
        if out.occluded {
            n_occluded += 1;
        } else {
            let misses = misses_of(&out.camera_se3_object);
            refined.push((out, misses));
        }
    }
    let mut n_refined = search.seeds_world_se3_object.len();
    // Rank by unexplained model edges (dense), then by the tracker score.
    let rank = |v: &mut Vec<(ObjectTrackOutcome, usize)>| {
        v.sort_by(|a, b| a.1.cmp(&b.1).then(b.0.score().total_cmp(&a.0.score())));
    };
    rank(&mut refined);
    // A near-symmetric model (the snowflake's six arms) must have every near-symmetric copy of
    // the best pose tested explicitly: only the small symmetry-breaking feature tells them
    // apart, and the chamfer top-k need not contain the right one.
    if let vg_core::ObjectSymmetry::None {
        near_cyclic: Some(n),
    } = model.symmetry
        && n > 1
        && let Some((best, _)) = refined.first().cloned()
    {
        let tight = ObjectTrackerConfig {
            search_radius_px: cfg.refine_radius_px * 2.0,
            ..*cfg
        };
        for k in 1..n {
            let rot = UnitQuaternion::from_axis_angle(
                &Vector3::z_axis(),
                std::f64::consts::TAU * f64::from(k) / f64::from(n),
            );
            let prior =
                best.camera_se3_object * Isometry3::from_parts(Translation3::identity(), rot);
            let out = track(&prior, &tight, 2);
            if out.occluded {
                n_occluded += 1;
            } else {
                let misses = misses_of(&out.camera_se3_object);
                refined.push((out, misses));
            }
            n_refined += 1;
        }
        rank(&mut refined);
    }
    // A part whose yaw only a few details pin (a near body of revolution: most edges slide
    // along themselves when it turns) converges to a wrong yaw a few degrees off as readily
    // as to the right one, and the tracker's search radius does not reach the details. Test
    // yaw-turned copies of the best pose explicitly, as for the near-symmetric copies above.
    let weak_yaw = model
        .yaw_edge_fraction
        .is_some_and(|f| f < WEAK_YAW_EDGE_FRACTION);
    if weak_yaw && let Some((best, _)) = refined.first().cloned() {
        let tight = ObjectTrackerConfig {
            search_radius_px: cfg.refine_radius_px * 2.0,
            ..*cfg
        };
        for k in 1..=WEAK_YAW_SWEEP_STEPS {
            for sign in [1.0, -1.0] {
                let rot = UnitQuaternion::from_axis_angle(
                    &Vector3::z_axis(),
                    sign * f64::from(k) * WEAK_YAW_SWEEP_STEP_DEG.to_radians(),
                );
                let prior =
                    best.camera_se3_object * Isometry3::from_parts(Translation3::identity(), rot);
                let out = track(&prior, &tight, 2);
                if out.occluded {
                    n_occluded += 1;
                } else {
                    let misses = misses_of(&out.camera_se3_object);
                    refined.push((out, misses));
                }
                n_refined += 1;
            }
        }
        rank(&mut refined);
    }
    refined.retain(|(o, _)| accept(o));

    let Some((mut best, best_misses)) = refined.first().cloned() else {
        return ObjectDetectOutcome {
            best: None,
            candidates: Vec::new(),
            runner_up_score: 0.0,
            best_misses: 0,
            runner_up_misses: None,
            ambiguous: false,
            hypotheses,
            refined: n_refined,
            occluded_refinements: n_occluded,
        };
    };
    let sym = model.symmetry_transforms();
    // Two poses a few degrees apart are the same detection, unless the yaw is weakly pinned:
    // then a competing yaw is exactly the alternative the verdict must weigh.
    let distinct_deg = if weak_yaw {
        WEAK_YAW_DISTINCT_DEG
    } else {
        10.0
    };
    let distinct_from = |a: &ObjectTrackOutcome, o: &ObjectTrackOutcome| {
        sym.iter().all(|s| {
            let d = (a.camera_se3_object * s).inverse() * o.camera_se3_object;
            d.translation.vector.norm() > 0.005 || d.rotation.angle() > distinct_deg.to_radians()
        })
    };
    let distinct = |o: &ObjectTrackOutcome| distinct_from(&best, o);
    let mut candidates: Vec<DetectHypothesis> = Vec::with_capacity(DETECT_CANDIDATES);
    for (o, misses) in &refined {
        if candidates.len() < DETECT_CANDIDATES
            && candidates.iter().all(|c| distinct_from(&c.outcome, o))
        {
            candidates.push(DetectHypothesis {
                outcome: o.clone(),
                misses: *misses,
            });
        }
    }
    let runner = refined.iter().skip(1).find(|(o, _)| distinct(o));
    let runner_up_score = runner.map_or(0.0, |(o, _)| o.score());
    let runner_up_misses = runner.map(|(_, m)| *m);
    // Paired evidence: the hypotheses share most samples (and their misses), so the gap in
    // unexplained edges is what separates them.
    // A best fit that does not track cleanly (few inliers, high residual) sits in a local
    // minimum near the object: not a confident detection either.
    let ambiguous = best.state != ObjectTrackState::Tracked
        || runner_up_misses.is_some_and(|rm| rm < best_misses + cfg.ambiguity_min_miss_gap);
    best.state = ObjectTrackState::Detecting;
    ObjectDetectOutcome {
        best: Some(best),
        candidates,
        runner_up_score,
        best_misses,
        runner_up_misses,
        ambiguous,
        hypotheses,
        refined: n_refined,
        occluded_refinements: n_occluded,
    }
}

/// Two-sided 95 % normal quantile of the Wilson bound in [`masked_rank_misses`].
const MASKED_MISS_RATE_Z: f64 = 1.96;

/// Upper end of the Wilson score interval (`z` = [`MASKED_MISS_RATE_Z`]) of a miss rate with
/// `misses` of `n` samples (`n > 0`).
#[allow(clippy::cast_precision_loss)]
fn wilson_upper(misses: usize, n: usize) -> f64 {
    let (k, n) = (misses as f64, n as f64);
    let z2 = MASKED_MISS_RATE_Z * MASKED_MISS_RATE_Z;
    let p = k / n;
    let centre = p + z2 / (2.0 * n);
    let half = MASKED_MISS_RATE_Z * (p * (1.0 - p) / n + z2 / (4.0 * n * n)).sqrt();
    ((centre + half) / (1.0 + z2 / n)).min(1.0)
}

/// Rank key of a verified pose with `n` checked samples, `misses` of them without an image
/// edge, and `n_masked` samples a predicted occluder hid (not checked):
///
/// `key = misses + ⌈n_masked · p⁺⌉`, with `p⁺` the upper end of the 95 % Wilson interval of
/// the visible miss rate `misses / n`.
///
/// Every hidden sample is charged a *pessimistic* miss rate: what the visible samples allow
/// at most, not their point estimate. Scaling the misses to the full count at the point
/// estimate (`misses · (n + n_masked) / n`) turns the key into a noisy rate and favours the
/// least visible hypothesis: a true pose with 1000 visible samples and 30 misses scores 30,
/// a wrong pose with 450 visible (550 hidden) and 10 clutter misses scores 23 and would win.
/// With the bound it scores 10 + ⌈550 · 0.040⌉ = 33 and the true pose ranks first; the fewer
/// samples a hypothesis shows, the wider its bound and the more its hidden part costs.
/// Without masked samples the key is exactly `misses` (the unmasked ranking); a pose with
/// nothing visible ranks last.
fn masked_rank_misses(n: usize, misses: usize, n_masked: usize) -> usize {
    if n_masked == 0 {
        misses
    } else if n == 0 {
        usize::MAX / 2
    } else {
        #[allow(
            clippy::cast_precision_loss,
            clippy::cast_possible_truncation,
            clippy::cast_sign_loss
        )]
        let charge = (n_masked as f64 * wilson_upper(misses, n)).ceil() as usize;
        misses + charge
    }
}

/// Mean chamfer cost of one search hypothesis: `cost` summed over the `used` (unmasked)
/// samples of `total`. With a mask (`min_visible_fraction` set) a hypothesis that shows fewer
/// than that share of its samples gets the worst cost ([`DT_CAP`]), so a pose cannot win the
/// search by hiding behind the predicted robot.
#[allow(clippy::cast_precision_loss)]
fn hypothesis_mean_cost(
    cost: f32,
    used: usize,
    total: usize,
    min_visible_fraction: Option<f64>,
) -> f32 {
    let too_hidden = min_visible_fraction.is_some_and(|f| (used as f64) < f * total as f64);
    if too_hidden {
        DT_CAP
    } else {
        cost / used.max(1) as f32
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The review's example: a true pose with 1000 visible samples and 30 misses against a
    /// wrong one with 450 visible, 550 hidden behind the predicted robot and 10 clutter misses.
    /// Scaling the misses at the point estimate ranked the wrong one first (23 < 30); the
    /// Wilson-bound charge ranks the true one first.
    #[test]
    fn a_mostly_hidden_hypothesis_does_not_outrank_a_visible_one() {
        let truth = masked_rank_misses(1000, 30, 0);
        let wrong = masked_rank_misses(450, 10, 550);
        assert_eq!(truth, 30);
        let point_estimate = (10_usize * (450 + 550)).div_ceil(450);
        assert_eq!(point_estimate, 23, "the old key");
        assert!(wrong > truth, "{wrong} vs {truth}");
        assert_eq!(wrong, 10 + 23, "10 + ⌈550 · 0.0404⌉");
        // Without masked samples the key is the plain count (the unmasked ranking).
        for (n, m) in [(0, 0), (1, 0), (100, 7), (4000, 4000)] {
            assert_eq!(masked_rank_misses(n, m, 0), m);
        }
        // Nothing visible: last.
        assert_eq!(masked_rank_misses(0, 0, 100), usize::MAX / 2);
        // The fewer samples a pose shows, the more each hidden one costs.
        assert!(masked_rank_misses(100, 0, 900) > masked_rank_misses(900, 0, 100));
    }

    #[test]
    fn wilson_upper_bound_of_a_miss_rate() {
        // 10 of 450: 2.2 % observed, 4.0 % at most.
        let u = wilson_upper(10, 450);
        assert!((u - 0.0404).abs() < 5e-4, "{u}");
        assert!(wilson_upper(0, 50) > 0.05 && wilson_upper(0, 50) < 0.08);
        assert!((wilson_upper(50, 50) - 1.0).abs() < 1e-12);
        assert!(wilson_upper(30, 1000) > 0.03);
    }

    #[test]
    fn a_hypothesis_showing_too_little_gets_the_worst_chamfer_cost() {
        // 39 of 100 samples unmasked with a 40 % floor: the worst cost, however good they fit.
        assert_eq!(hypothesis_mean_cost(0.0, 39, 100, Some(0.4)), DT_CAP);
        assert!((hypothesis_mean_cost(4.0, 40, 100, Some(0.4)) - 0.1).abs() < 1e-6);
        // Without a mask there is no floor; the mean is over the samples used.
        assert!((hypothesis_mean_cost(3.9, 39, 100, None) - 0.1).abs() < 1e-6);
        assert!((hypothesis_mean_cost(0.0, 0, 0, None)).abs() < 1e-9);
    }

    /// The cold search's occluder depth map agrees with the exact line-of-sight test the
    /// tracker uses, on seeded random pixels and depths, except where the 4 px cell straddles
    /// an occluder's outline or the depth is within the bisection and end-clearance tolerance
    /// of where the ray enters the occluder.
    #[test]
    fn occluder_depth_map_agrees_with_the_line_of_sight_test() {
        use etendue_core::calibration::{
            CameraParams, DistortionParams, FxFyCxCy, ProjectionParams, SensorParams,
        };
        let cam = Cam::new(&CameraCalibration {
            params: CameraParams::new(
                ProjectionParams::Pinhole,
                DistortionParams::None,
                SensorParams::Identity,
                FxFyCxCy {
                    fx: 2730.0,
                    fy: 2730.0,
                    cx: 959.5,
                    cy: 599.5,
                },
            ),
            resolution: [1920, 1200],
            parent_se3_camera: Isometry3::identity(),
        })
        .unwrap();
        let mask = OcclusionMask {
            occluders: Occluders {
                capsules: vec![vg_core::OccluderCapsule {
                    a: Point3::new(-0.15, -0.10, 0.55),
                    b: Point3::new(0.05, 0.12, 0.70),
                    radius_m: 0.04,
                }],
                boxes: vec![vg_core::OccluderBox {
                    frame_se3_box: Isometry3::from_parts(
                        Translation3::new(0.06, 0.02, 0.45),
                        UnitQuaternion::from_euler_angles(0.3, -0.2, 0.5),
                    ),
                    half_extents_m: [0.10, 0.08, 0.003],
                }],
            },
            margin_m: 0.005,
            margin_px: 24.0,
            min_visible_fraction: 0.4,
        };
        let rad = mask.margin_px / cam.focal_px();
        let map = OccluderDepthMap::build(&cam, &mask);
        let eye = Point3::origin();
        let ray =
            |u: [f64; 2]| Vector3::new((u[0] - cam.cx) / cam.fx, (u[1] - cam.cy) / cam.fy, 1.0);
        let exact = |u: [f64; 2], z: f64| {
            mask.occluders.blocks_line_of_sight(
                &eye,
                &Point3::from(ray(u) * z),
                mask.margin_m,
                rad,
                LINE_OF_SIGHT_END_CLEARANCE_M,
            )
        };
        let mut rng = vg_core::DeterministicRng::new(20_261_210);
        let (mut hidden, mut boundary, mut near_entry) = (0, 0, 0);
        let n = 20_000;
        for _ in 0..n {
            let u = [
                rng.uniform_range(0.0, 1919.999),
                rng.uniform_range(0.0, 1199.999),
            ];
            let z = rng.uniform_range(0.2, 1.2);
            let truth = exact(u, z);
            hidden += usize::from(truth);
            if map.hides(u, z) == truth {
                continue;
            }
            // Where they disagree, the cell must straddle an outline at this depth, or the
            // depth must be at the ray's entry into the occluder.
            let c = OccluderDepthMap::CELL_PX;
            let (i, j) = ((u[0] / c).floor(), (u[1] / c).floor());
            let corners = [[0.0, 0.0], [1.0, 0.0], [0.0, 1.0], [1.0, 1.0], [0.5, 0.5]]
                .map(|[a, b]| exact([(i + a) * c, (j + b) * c], z));
            if corners.iter().any(|&b| b != truth) {
                boundary += 1;
                continue;
            }
            #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
            let entry = map.entry_z[j as usize * map.w + i as usize];
            assert!(
                (z - LINE_OF_SIGHT_END_CLEARANCE_M - entry).abs() < 1.5e-3,
                "u {u:?} z {z}: map {} exact {truth}, entry {entry}",
                map.hides(u, z)
            );
            near_entry += 1;
        }
        // The occluders cover a good share of the rays, and the tolerances are rare (measured:
        // 10401 of 20000 hidden, 28 disagreements, all in outline cells, none at an entry).
        assert!(hidden > n / 4, "{hidden} of {n} hidden");
        assert!(
            boundary + near_entry < n / 200,
            "{boundary} + {near_entry} of {n}"
        );
        // No occluder: nothing is hidden.
        let none = OccluderDepthMap::build(
            &cam,
            &OcclusionMask {
                occluders: Occluders::default(),
                ..mask
            },
        );
        assert!(none.entry_z.iter().all(|z| z.is_infinite()));
    }

    #[test]
    fn normal_search_finds_a_step_edge_with_subpixel_accuracy() {
        // Vertical step at x = 20.3 (smoothed by a 1-px linear ramp).
        let img = Image::from_fn(40, 20, |x, _| {
            #[allow(clippy::cast_precision_loss)]
            let t = (x as f64 - 19.8).clamp(0.0, 1.0);
            #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
            let v = (40.0 + 150.0 * t).round() as u8;
            v
        });
        let c = search_normal(&img, [18.0, 10.0], [1.0, 0.0], 8.0, 5.0);
        assert!(!c.is_empty());
        assert!((18.0 + c[0].0 - 20.3).abs() < 0.3, "{c:?}");
        assert!(c[0].1 > 0.0, "dark-to-bright polarity");
    }

    #[test]
    fn model_tolerance_widens_thresholds_in_quadrature_only_when_present() {
        assert_eq!(widen(0.5, None).to_bits(), 0.5_f64.to_bits());
        assert!((widen(0.5, Some(1.2)) - 1.3).abs() < 1e-12);
        let (f, pose) = (1040.0, Isometry3::translation(0.0, 0.0, 0.45));
        let dome = ObjectModel::builtin(vg_core::WorkpieceAssetId::DomeFixture);
        let t = ModelTolerance::of(dome, f, &pose);
        assert!(t.px.is_none() && t.pos_m.is_none() && t.rot_rad.is_none());
        let housing = ObjectModel::builtin(vg_core::WorkpieceAssetId::TurnedHousing);
        let tol = housing.tolerance_m.unwrap();
        let t = ModelTolerance::of(housing, f, &pose);
        assert!((t.px.unwrap() - f * tol / 0.45).abs() < 1e-12);
        assert_eq!(t.pos_m, Some(tol));
        assert!(t.rot_rad.unwrap() > 0.0 && t.rot_rad.unwrap() < tol / 0.05);
    }

    #[test]
    fn object_origin_covariance_undoes_the_floor_mapping() {
        let pose = Isometry3::from_parts(
            Translation3::new(0.05, -0.12, 0.85),
            UnitQuaternion::from_euler_angles(0.3, -0.2, 1.0),
        );
        let (sp, sr) = (0.25e-3, 0.1_f64.to_radians());
        let back = covariance_about_object_origin(&pose, &floor_covariance(&pose, sp, sr));
        let want = Matrix6::from_diagonal(&Vector6::new(
            sp * sp,
            sp * sp,
            sp * sp,
            sr * sr,
            sr * sr,
            sr * sr,
        ));
        assert!((back - want).abs().max() < 1e-18, "{back}");
        // The camera-origin form inflates the position block by the lever arm.
        let floor = floor_covariance(&pose, sp, sr);
        assert!(floor[(0, 0)].sqrt() > 5.0 * sp);
    }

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

    #[test]
    fn distance_transform_is_zero_on_edges_and_grows_away() {
        let w = 9;
        let mut e = vec![false; w * w];
        e[4 * w + 4] = true;
        let d = distance_transform(&e, w, w);
        assert!(d[4 * w + 4].abs() < 1e-6);
        assert!((d[4 * w + 6] - 2.0).abs() < 1e-6);
        assert!(d[0] > 5.0);
    }
}
