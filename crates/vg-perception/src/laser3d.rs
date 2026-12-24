//! Calibrated 3D laser-stripe extraction, multi-joint Darboux surface-seam frame estimation (E5),
//! overhead surface localization, and cross-sensor calibration consistency checking.

use nalgebra::{Isometry3, Point3, Vector2, Vector3};
use serde::{Deserialize, Serialize};
use vg_core::frames::{m_to_mm, mm_to_m};
use vg_core::{
    AssumedCalibration, CalibrationBridge, LaserJointKind, LocalSurfaceSeamObservation,
    ObservationStatus, OverlayPoint2D, OverlayPolyline2D, OverlaySnapshot2D, SeamDirection,
    SeamFrame, SeamPoint, SeamPointBasis,
};
use vision_metrology::laser::{LaserExtractConfig, LaserExtractor, ScanAxis};
use vision_metrology::metric::{
    LaserProfileConfig, LaserProfilePoint, LaserProfileReject, Plane3, laser_line_to_profile,
    pixel_to_plane,
};
use vision_metrology::{Image, Point2f};

use crate::error::Result;
use crate::segment::{largest_unclipped_outer, otsu_boundary_loops};
use crate::util::upper_median_in_place;

const fn default_max_profile_jump_m() -> f64 {
    0.012
}

const fn default_min_seam_prominence_m() -> f64 {
    0.0012
}

/// Configuration for [`LaserSeamTracker`].
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct LaserSeamTrackerConfig {
    /// Minimum edge-pair detection score in `LaserExtractor`.
    pub min_score: f32,
    /// Minimum laser stripe width in pixels.
    pub min_width: f32,
    /// Maximum laser stripe width in pixels.
    pub max_width: f32,
    /// Minimum accepted ray/light-sheet incidence angle in degrees (`[0, 90)`).
    pub min_incidence_deg: f32,
    /// Minimum triangulated 3D points required for a valid profile.
    pub min_valid_points: usize,
    /// Maximum allowable fraction of `GrazingRay` rejections before holding/stopping.
    pub max_grazing_fraction: f64,
    /// Pixel stripe-center noise floor (px) used for 3D covariance propagation.
    pub pixel_sigma_px: f64,
    /// Joint profile geometry expected on the laser stripe.
    #[serde(default)]
    pub joint_kind: LaserJointKind,
    /// Maximum allowable 3D jump relative to the local 15-point median before rejecting spatter/glare (m).
    #[serde(default = "default_max_profile_jump_m")]
    pub max_profile_jump_m: f64,
    /// Minimum geometric prominence (V-groove depth or lap step height, m) to accept lock.
    #[serde(default = "default_min_seam_prominence_m")]
    pub min_seam_prominence_m: f64,
}

impl Default for LaserSeamTrackerConfig {
    fn default() -> Self {
        Self {
            min_score: 6.0,
            min_width: 1.0,
            max_width: 12.0,
            min_incidence_deg: 5.0,
            min_valid_points: 24,
            max_grazing_fraction: 0.40,
            pixel_sigma_px: 0.15,
            joint_kind: LaserJointKind::default(),
            max_profile_jump_m: default_max_profile_jump_m(),
            min_seam_prominence_m: default_min_seam_prominence_m(),
        }
    }
}

/// Measures the joint and the surface in one laser profile. It keeps no measurement from one image
/// to the next; the history belongs to the follower.
#[derive(Clone, Debug)]
pub struct LaserSeamTracker {
    cfg: LaserSeamTrackerConfig,
    extractor: LaserExtractor,
}

/// Output bundle returned by [`LaserSeamTracker::extract`].
#[derive(Clone, Debug)]
pub struct LaserTrackOutcome {
    /// Explicit observation validity status (`Valid` or `Lost` on grazing/insufficient/flat stripe).
    pub status: ObservationStatus,
    /// Scalar quality score in `[0.0, 1.0]`.
    pub quality: f64,
    /// 3D surface seam observation when valid.
    pub observation: Option<LocalSurfaceSeamObservation>,
    /// Why there is no observation although the profile shows something like a groove.
    pub groove_cut: Option<GrooveCut>,
    /// Pixel-space 2D overlay (`"laser_stripe"` + seam marker).
    pub overlay: OverlaySnapshot2D,
    /// Number of scan samples rejected due to grazing incidence.
    pub grazing_rejected: usize,
}

/// Truth-free 3D coarse seam localization prior extracted from an overhead external camera image.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct OverheadSeamPrior {
    /// Suggested seam approach start point on the assumed workplane (world metres).
    pub start_world_m: [f64; 3],
    /// Suggested seam far endpoint on the assumed workplane (world metres).
    pub end_world_m: [f64; 3],
    /// Unit seam travel tangent in world frame along major workpiece axis.
    pub tangent_world: [f64; 3],
    /// Estimated workpiece length along major axis (metres).
    pub panel_length_m: f64,
    /// Scalar localization confidence in `[0.0, 1.0]`.
    pub confidence: f64,
    /// Pixel-space overlay showing detected panel boundary and coarse axis.
    pub overlay: OverlaySnapshot2D,
}

/// Result of comparing the wrist-triangulated 3D laser stripe against its projection in the
/// overhead external camera.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct CrossSensorWatchdogReading {
    /// Median pixel residual between projected 3D stripe and observed overhead stripe (px).
    pub residual_px: f64,
    /// Number of triangulated points matched against overhead stripe pixels.
    pub matched_points: usize,
    /// Whether `residual_px` exceeded the configured fault threshold with sufficient support.
    pub fault: bool,
    /// Whether enough stripe and profile pixels were seen to judge at all. `false` means "no
    /// evidence", not "healthy": the caller must not clear a pending fault on it.
    pub evaluated: bool,
}

fn filter_spatter_outliers<'a>(
    pts: &[Vector3<f64>],
    samples: &[&'a LaserProfilePoint],
    max_jump_m: f64,
    min_keep: usize,
    joint_kind: LaserJointKind,
) -> (Vec<Vector3<f64>>, Vec<&'a LaserProfilePoint>, usize) {
    let n = pts.len();
    if n < 7 {
        return (pts.to_vec(), samples.to_vec(), 0);
    }

    // 1. Segment into 2D contiguous stripe runs (`|dy| <= 3.5 px`); discard short disconnected
    //    islands caused by off-stripe spatter blobs when enough main-stripe points exist.
    let max_col_step = if joint_kind == LaserJointKind::LapStep {
        5.0
    } else {
        2.5
    };
    let mut keep_island = vec![true; n];
    if n >= min_keep {
        let mut runs: Vec<(usize, usize)> = Vec::new();
        let mut run_start = 0usize;
        for i in 1..n {
            let p0 = samples[i - 1].pixel;
            let p1 = samples[i].pixel;
            if (p1.y - p0.y).abs() > 3.5 || (p1.x - p0.x).abs() > max_col_step {
                runs.push((run_start, i));
                run_start = i;
            }
        }
        runs.push((run_start, n));
        let main_count: usize = runs
            .iter()
            .filter(|(a, b)| b - a >= 16)
            .map(|(a, b)| b - a)
            .sum();
        if main_count >= min_keep {
            for (a, b) in runs {
                if b - a < 16 {
                    for slot in &mut keep_island[a..b] {
                        *slot = false;
                    }
                }
            }
        }
    }

    let mut stage1_pts = Vec::with_capacity(n);
    let mut stage1_samples = Vec::with_capacity(n);
    let mut rejected = 0usize;
    for i in 0..n {
        if keep_island[i] {
            stage1_pts.push(pts[i]);
            stage1_samples.push(samples[i]);
        } else {
            rejected += 1;
        }
    }

    if max_jump_m <= 0.0 || stage1_pts.len() < 15 {
        return (stage1_pts, stage1_samples, rejected);
    }

    // 2. Local 15-point coordinate-wise 3D median filter to suppress residual wide spatter blobs.
    let m = stage1_pts.len();
    let mut kept_pts = Vec::with_capacity(m);
    let mut kept_samples = Vec::with_capacity(m);
    let mut xs = [0.0_f64; 15];
    let mut ys = [0.0_f64; 15];
    let mut zs = [0.0_f64; 15];

    for i in 0..m {
        let lo = i.saturating_sub(7);
        let hi = (i + 8).min(m);
        let len = hi - lo;
        for (k, j) in (lo..hi).enumerate() {
            xs[k] = stage1_pts[j].x;
            ys[k] = stage1_pts[j].y;
            zs[k] = stage1_pts[j].z;
        }
        let med = Vector3::new(
            upper_median_in_place(&mut xs[..len]),
            upper_median_in_place(&mut ys[..len]),
            upper_median_in_place(&mut zs[..len]),
        );
        if (stage1_pts[i] - med).norm() <= max_jump_m {
            kept_pts.push(stage1_pts[i]);
            kept_samples.push(stage1_samples[i]);
        } else {
            rejected += 1;
        }
    }
    (kept_pts, kept_samples, rejected)
}

/// Smallest sine of the angle between the lit line and the seam at which a point can be moved along
/// the line to the seam (30 degrees).
const MIN_LINE_SINE: f64 = 0.5;

/// The seam point beside a lit groove bottom, at the height of the surface (world, m).
///
/// `surface_point` is the place on the lit line beside `lit_point`, `across` the unit direction of
/// that line, `direction` the unit direction of the seam. The point stays on the lit line and so on
/// the surface, also where that slopes along the seam. `None` when line and seam are less than 30
/// degrees apart.
fn seam_point_beside(
    lit_point: &Vector3<f64>,
    surface_point: &Vector3<f64>,
    across: &Vector3<f64>,
    direction: &Vector3<f64>,
) -> Option<Vector3<f64>> {
    // The part of the lit line that is square to the seam.
    let square = across - direction * direction.dot(across);
    let sine = square.norm();
    if sine.is_nan() || sine < MIN_LINE_SINE {
        return None;
    }
    let to_side = (surface_point - lit_point).dot(&square) / (sine * sine);
    Some(surface_point - across * to_side)
}

/// The joint as one profile shows it (world, m).
struct SeamProfileFit {
    /// The lit place on the joint: groove bottom, fillet corner, step root.
    lit_pt: Vector3<f64>,
    /// The place on the surface beside it, on the lit line.
    surface_pt: Vector3<f64>,
    /// Whether the lit place is itself a point of the seam at the height of the surface.
    on_seam: bool,
    seam_px: Point2f,
    cross_dir: Vector3<f64>,
    norm_ref_dir: Vector3<f64>,
    groove_width_mm: f64,
    groove_area_mm2: f64,
}

impl SeamProfileFit {
    /// The seam point and how it was found. `None` for a groove without a direction of the seam.
    fn seam(&self, direction: Option<&Vector3<f64>>) -> Option<(Vector3<f64>, SeamPointBasis)> {
        if self.on_seam {
            return Some((self.lit_pt, SeamPointBasis::Measured));
        }
        let point = seam_point_beside(&self.lit_pt, &self.surface_pt, &self.cross_dir, direction?)?;
        Some((point, SeamPointBasis::WithDirection))
    }
}

/// A profile in the plane of the light sheet: `s` along a line in it, `h` above that line.
struct LaserProfileProjection<'a> {
    pts_w: &'a [Vector3<f64>],
    samples: &'a [&'a LaserProfilePoint],
    /// Unit direction from the surface to the camera.
    toward: Vector3<f64>,
    /// Unit normal of the light sheet.
    sheet_normal: Vector3<f64>,
    /// Unit direction of the line, across the seam.
    e1: Vector3<f64>,
    /// Unit direction square to the line, away from the surface.
    e2: Vector3<f64>,
    /// Point of the line at `s` = 0.
    origin: Vector3<f64>,
    s_vals: Vec<f64>,
    h_vals: Vec<f64>,
    /// From [`sheet_lean`].
    lean: Vector3<f64>,
}

impl<'a> LaserProfileProjection<'a> {
    /// `None` when `direction` has no length or the light sheet gives no place for a height.
    fn new(
        pts_w: &'a [Vector3<f64>],
        samples: &'a [&'a LaserProfilePoint],
        toward: Vector3<f64>,
        sheet_normal: Vector3<f64>,
        origin: Vector3<f64>,
        direction: &Vector3<f64>,
    ) -> Option<Self> {
        let e1 = direction.try_normalize(1e-5)?;
        let e2 = (toward - e1 * toward.dot(&e1))
            .try_normalize(1e-6)
            .unwrap_or(toward);
        let lean = sheet_lean(&sheet_normal, &e1, &e2)?;
        let along = |axis: Vector3<f64>| pts_w.iter().map(|p| (p - origin).dot(&axis)).collect();
        Some(Self {
            pts_w,
            samples,
            toward,
            sheet_normal,
            e1,
            e2,
            origin,
            s_vals: along(e1),
            h_vals: along(e2),
            lean,
        })
    }

    /// The profile between its two ends.
    fn between_the_ends(
        pts_w: &'a [Vector3<f64>],
        samples: &'a [&'a LaserProfilePoint],
        toward: Vector3<f64>,
        sheet_normal: Vector3<f64>,
    ) -> Option<Self> {
        let k = (pts_w.len() / 5).max(3).min(pts_w.len());
        let mean = |p: &[Vector3<f64>]| p.iter().sum::<Vector3<f64>>() / p.len().max(1) as f64;
        let left = mean(&pts_w[..k]);
        let chord = mean(&pts_w[pts_w.len() - k..]) - left;
        Self::new(pts_w, samples, toward, sheet_normal, left, &chord)
    }

    /// The same profile along the best line through the points `on_line`.
    fn along(&self, on_line: &[usize]) -> Option<Self> {
        let n = on_line.len() as f64;
        let mean_s = on_line.iter().map(|&k| self.s_vals[k]).sum::<f64>() / n;
        let mean = on_line.iter().map(|&k| self.pts_w[k]).sum::<Vector3<f64>>() / n;
        let direction: Vector3<f64> = on_line
            .iter()
            .map(|&k| (self.pts_w[k] - mean) * (self.s_vals[k] - mean_s))
            .sum();
        let spread: f64 = on_line
            .iter()
            .map(|&k| (self.s_vals[k] - mean_s).powi(2))
            .sum();
        Self::new(
            self.pts_w,
            self.samples,
            self.toward,
            self.sheet_normal,
            mean,
            &(direction / spread),
        )
    }
}

/// Smallest part of the unit normal of the light sheet that points out of the plane of `e1` and
/// `e2`. Below it the sheet is within 6 degrees of perpendicular to `e2`, and a height error of
/// 0.1 mm moves the point by 1 mm.
const MIN_SHEET_ACROSS: f64 = 0.1;

/// Step along the light sheet, out of the plane of `e1` (across the seam) and `e2` (up), for each
/// metre of height. The sheet is inclined, so the bottom of a groove is lit further along the
/// camera's x axis than its edges. That is along the seam only while the tool is not turned.
///
/// `None` when the sheet is too close to perpendicular to `e2` for a height to give a place on it.
fn sheet_lean(
    sheet_normal: &Vector3<f64>,
    e1: &Vector3<f64>,
    e2: &Vector3<f64>,
) -> Option<Vector3<f64>> {
    let out = e1.cross(e2);
    let normal = sheet_normal.try_normalize(1e-9)?;
    let across = normal.dot(&out);
    (across.abs() >= MIN_SHEET_ACROSS).then(|| out * (-normal.dot(e2) / across))
}

/// Why a profile with something like a groove gives no point of the seam.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum GrooveCut {
    /// The groove reaches over one end of the laser line, or the panel is bent or has a step beside
    /// it. The profile does not tell these apart.
    AtOneEnd,
    /// The groove reaches over both ends of the laser line, or the panel is hollow across it.
    AtBothEnds,
    /// The deepest place does not have the two straight flanks of a V. Spatter leaves such notches,
    /// and a groove with too few points on a flank looks the same.
    NoFlanks,
}

impl GrooveCut {
    /// The reason for a log or a user.
    #[must_use]
    pub const fn reason(self) -> &'static str {
        match self {
            Self::AtOneEnd => {
                "no straight surface beside the groove: it is only partly in the laser line, or the panel is bent or has a step there"
            }
            Self::AtBothEnds => {
                "the groove is wider than the laser line, or the panel is hollow across it"
            }
            Self::NoFlanks => {
                "no groove with two straight flanks: spatter covers it, or it is too narrow for this camera"
            }
        }
    }
}

/// A point belongs to the surface beside a groove when it is within this many sigma of its line.
const SURFACE_SIGMAS: f64 = 3.0;

/// Shortest surface that has to be seen on each side of a groove (m), and the same in units of the
/// distance within which a point belongs to it. On this length a flank steeper than 1:6 against the
/// surface differs from it by more than that distance.
const MIN_SURFACE_M: f64 = 0.003;
const MIN_SURFACE_TOLERANCES: f64 = 6.0;

/// Longest surface that is used on each side of a groove (m). On this length a panel with a radius
/// of 180 mm, seen by a tool that is turned by 15 degrees, is straight to 0.05 mm.
const MAX_SURFACE_M: f64 = 0.015;

/// Smallest share of the points beside a groove that have to lie on the line of the surface. The
/// others may be spatter.
const MIN_SURFACE_SHARE: f64 = 0.7;

/// Largest step between the surfaces on the two sides of a groove (m), and the same in sigma of the
/// step where that is more. Two plates to be welded can be this far out of line, and the point then
/// lies half of the step from either surface. Behind a higher step is a plate that lies on the
/// surface, or beside a lower one.
const MAX_SIDE_STEP_M: f64 = 0.0008;
const MAX_SIDE_STEP_SIGMAS: f64 = 2.0;

/// Largest sigma of that step (m). With more, a plate of 2 mm would not show.
const MAX_SIDE_STEP_SIGMA_M: f64 = 0.000_67;

/// Smallest distance of two points that give a slope, as a share of the length of their side.
const MIN_SLOPE_BASE: f64 = 0.3;

/// Step between the surfaces on the two sides of a groove (m), and its sigma, for points with a
/// noise of `noise_m`. Medians, because a side can hold some points of a flank, of the edge of a
/// plate or of spatter. Both sides have the same slope, so that a panel that is curved across the
/// groove shows no step.
fn side_step(s: &[f64], h: &[f64], sides: [&[usize]; 2], noise_m: f64) -> (f64, f64) {
    let mut slopes = Vec::new();
    let (mut of_means, mut spread) = (0.0, 0.0);
    for on in sides {
        let (Some(&first), Some(&last)) = (on.first(), on.last()) else {
            return (f64::INFINITY, 0.0);
        };
        let base_m = MIN_SLOPE_BASE * (s[last] - s[first]).abs();
        for (i, &a) in on.iter().enumerate() {
            let far = on[i + 1..]
                .iter()
                .filter(|&&b| (s[b] - s[a]).abs() >= base_m);
            slopes.extend(far.map(|&b| (h[b] - h[a]) / (s[b] - s[a])));
        }
        let centre = mean_of(s, on);
        of_means += 1.0 / on.len() as f64;
        spread += on.iter().map(|&k| (s[k] - centre).powi(2)).sum::<f64>();
    }
    if slopes.is_empty() {
        return (f64::INFINITY, 0.0);
    }
    let slope = upper_median_in_place(&mut slopes);
    let [left, right] = sides.map(|on| {
        let mut heights: Vec<f64> = on.iter().map(|&k| h[k] - slope * s[k]).collect();
        upper_median_in_place(&mut heights)
    });
    let apart = mean_of(s, sides[1]) - mean_of(s, sides[0]);
    (
        right - left,
        noise_m * (of_means + apart * apart / spread).sqrt(),
    )
}

fn mean_of(v: &[f64], places: &[usize]) -> f64 {
    places.iter().map(|&k| v[k]).sum::<f64>() / places.len() as f64
}

/// Most places of a profile that are tried as ends of the line of the surface.
const MAX_LINE_ENDS: usize = 60;

/// Noise of the heights of a profile (m, 1 sigma), from the bends between neighbouring points.
fn height_noise(h_vals: &[f64]) -> f64 {
    let mut bends: Vec<f64> = h_vals
        .windows(3)
        .map(|h| (h[0] - 2.0 * h[1] + h[2]).abs())
        .collect();
    if bends.is_empty() {
        return 0.0;
    }
    // The median of the sizes as a sigma, and the variance 1 + 4 + 1 of a bend.
    1.4826 * upper_median_in_place(&mut bends) / 6.0_f64.sqrt()
}

/// The deepest place of a profile. A single point deeper than both neighbours does not count.
fn deepest(depth: impl Fn(usize) -> f64, places: std::ops::Range<usize>) -> Option<usize> {
    let shared = |k: usize| depth(k).min(depth(k - 1).max(depth(k + 1)));
    (places.start + 1..places.end.saturating_sub(1)).max_by(|&i, &k| {
        let by_depth = depth(i).total_cmp(&depth(k));
        shared(i).total_cmp(&shared(k)).then(by_depth)
    })
}

/// The points of the surface on both sides of a groove at least `min_depth_m` deep, in order. The
/// line through them passes the points of both sides within `tolerance_m`.
///
/// `None` when no line has surface on both sides of a groove. `Some(GrooveCut)` in the error says
/// that a part of a groove is seen.
fn surface_beside_groove(
    proj: &LaserProfileProjection<'_>,
    tolerance_m: f64,
    min_depth_m: f64,
) -> std::result::Result<Vec<usize>, Option<GrooveCut>> {
    let (s, h) = (&proj.s_vals, &proj.h_vals);
    let m = s.len();
    let min_length_m = MIN_SURFACE_M.max(MIN_SURFACE_TOLERANCES * tolerance_m);
    let max_length_m = MAX_SURFACE_M.max(2.0 * min_length_m);
    let mut best = (0.0, Vec::new());
    let ends: Vec<usize> = (0..m).step_by(m / MAX_LINE_ENDS + 1).collect();
    for (i, &a) in ends.iter().enumerate() {
        for &b in &ends[i + 1..] {
            let slope = (h[b] - h[a]) / (s[b] - s[a]);
            if !slope.is_finite() {
                continue;
            }
            let depth = |k: usize| h[a] + slope * (s[k] - s[a]) - h[k];
            let Some(bottom) = deepest(depth, 0..m) else {
                continue;
            };
            if depth(bottom) < min_depth_m || bottom <= a || bottom >= b {
                continue;
            }
            // The surface from the edge of the groove outwards.
            let side = |outwards: &mut dyn Iterator<Item = usize>| {
                let mut outwards = outwards.skip_while(|&k| depth(k) > tolerance_m).peekable();
                let edge_s = s[*outwards.peek()?];
                let mut near: Vec<usize> = outwards
                    .take_while(|&k| (s[k] - edge_s).abs() <= max_length_m)
                    .collect();
                // The surface can end before that, at a plate. The profile then breaks away from the
                // line, while a line with a wrong slope leaves the surface little by little.
                let end = 1 + near.iter().rposition(|&k| depth(k).abs() <= tolerance_m)?;
                if near
                    .get(end + 1)
                    .is_some_and(|&k| (depth(k) - depth(near[end - 1])).abs() > tolerance_m)
                {
                    near.truncate(end);
                }
                let on_line: Vec<usize> = near
                    .iter()
                    .copied()
                    .filter(|&k| depth(k).abs() <= tolerance_m)
                    .collect();
                let length_m = (s[*on_line.last()?] - s[*on_line.first()?]).abs();
                let share = on_line.len() as f64 / near.len() as f64;
                // A flank that crosses the line gets from one side of it to the other.
                let mean = |part: &[usize]| {
                    part.iter().map(|&k| depth(k)).sum::<f64>() / part.len().max(1) as f64
                };
                let (inner, outer) = on_line.split_at(on_line.len() / 2);
                (length_m >= min_length_m
                    && share >= MIN_SURFACE_SHARE
                    && (mean(outer) - mean(inner)).abs() <= 0.5 * tolerance_m)
                    .then_some((on_line, near))
            };
            let Some((left, near_left)) = side(&mut (0..bottom).rev()) else {
                continue;
            };
            let Some((right, near_right)) = side(&mut (bottom + 1..m)) else {
                continue;
            };
            // Many points close to the line.
            let score: f64 = left
                .iter()
                .chain(&right)
                .map(|&k| 1.0 - (depth(k) / tolerance_m).powi(2))
                .sum();
            if score <= best.0 {
                continue;
            }
            // A slanted line can join two surfaces of different height. The strip between groove and
            // plate would then count as a part of the groove.
            let (step_m, sigma_m) = side_step(
                s,
                h,
                [&near_left, &near_right],
                tolerance_m / SURFACE_SIGMAS,
            );
            let most_m = MAX_SIDE_STEP_M.max(MAX_SIDE_STEP_SIGMAS * sigma_m);
            if step_m.abs() <= most_m && sigma_m <= MAX_SIDE_STEP_SIGMA_M {
                best = (score, left.into_iter().rev().chain(right).collect());
            }
        }
    }
    if best.1.is_empty() {
        Err(groove_cut(proj, tolerance_m, min_depth_m))
    } else {
        Ok(best.1)
    }
}

/// How the ends of the laser line cut a groove that has no surface on both sides. `None` when the
/// profile shows no groove.
fn groove_cut(
    proj: &LaserProfileProjection<'_>,
    tolerance_m: f64,
    min_depth_m: f64,
) -> Option<GrooveCut> {
    let (s, h) = (&proj.s_vals, &proj.h_vals);
    let m = s.len();
    // The line between the ends of the profile themselves.
    let k = 5.min(m);
    let mean = |v: &[f64]| v.iter().sum::<f64>() / k as f64;
    let (s0, h0) = (mean(&s[..k]), mean(&h[..k]));
    let slope = (mean(&h[m - k..]) - h0) / (mean(&s[m - k..]) - s0);
    let depth = |k: usize| h0 + slope * (s[k] - s0) - h[k];
    let (mut deepest, mut highest) = (0.0_f64, 0.0_f64);
    for k in 0..m {
        deepest = deepest.max(depth(k));
        highest = highest.max(-depth(k));
    }
    (deepest >= min_depth_m).then_some(if highest > tolerance_m {
        // The edge between surface and flank stands out.
        GrooveCut::AtOneEnd
    } else {
        GrooveCut::AtBothEnds
    })
}

/// Part of its depth between which a flank of a groove is used: not its edge and not the bottom,
/// which the width of the line rounds off.
const FLANK_DEPTHS: std::ops::Range<f64> = 0.1..0.95;

/// Fewest points of a flank that give a line.
const MIN_FLANK_POINTS: usize = 4;

/// The flanks of a V meet at its deepest point, to this share of its width and of its depth. The
/// sides of a notch that spatter leaves do not, and a flat or a crooked bottom does not either.
const MAX_BOTTOM_SHIFT: f64 = 0.15;
const MAX_DEPTH_CHANGE: f64 = 0.25;

/// Farthest that the line through a flank may reach the surface from the edge of the groove (m).
/// It is farther where a part of the panel lies between the groove and a raised plate, unless that
/// part is about as wide as the plate is high.
const MAX_EDGE_SHIFT_M: f64 = 0.0025;

/// Where the lines through the two flanks of a groove meet (`s` and depth, m).
fn flanks_meet(
    s: &[f64],
    deps: &[f64],
    flanks: &[std::ops::Range<usize>; 2],
    edges_s: [f64; 2],
    noise_m: f64,
) -> Option<(f64, f64)> {
    let line = |flank: &std::ops::Range<usize>, edge_s: f64| {
        let deepest_m = deps[flank.clone()].iter().copied().fold(0.0, f64::max);
        let used = |k: &usize| FLANK_DEPTHS.contains(&(deps[*k] / deepest_m));
        let (s, h): (Vec<f64>, Vec<f64>) =
            flank.clone().filter(used).map(|k| (s[k], deps[k])).unzip();
        if s.len() < MIN_FLANK_POINTS {
            return None;
        }
        let (slope, [at_0, _]) = parallel_lines(&s, &h, s.len(), noise_m)?;
        let reaches_edge = (-at_0 / slope - edge_s).abs() <= MAX_EDGE_SHIFT_M;
        reaches_edge.then_some((slope, at_0))
    };
    let (slope_a, at_a) = line(&flanks[0], edges_s[0])?;
    let (slope_b, at_b) = line(&flanks[1], edges_s[1])?;
    let s = (at_b - at_a) / (slope_a - slope_b);
    let depth = at_a + slope_a * s;
    (s.is_finite() && depth.is_finite()).then_some((s, depth))
}

/// The V-groove in a profile whose points have a noise of at least `noise_m` (m, 1 sigma). It needs
/// surface on both sides, since without it neither the bottom nor the depth is sure, and two
/// straight flanks, since a notch between pieces of spatter has surface beside it as well.
fn fit_v_groove_seam(
    proj: &LaserProfileProjection<'_>,
    noise_m: f64,
    min_prominence_m: f64,
) -> std::result::Result<SeamProfileFit, Option<GrooveCut>> {
    let noise_m = noise_m.max(height_noise(&proj.h_vals)).max(MIN_NOISE_M);
    let tolerance_m = SURFACE_SIGMAS * noise_m;
    let surface = surface_beside_groove(proj, tolerance_m, min_prominence_m)?;
    let proj = proj.along(&surface).ok_or(None)?;
    let (Some(&first), Some(&last)) = (surface.first(), surface.last()) else {
        return Err(None);
    };
    // Downward from the surface.
    let deps: Vec<f64> = proj.h_vals.iter().map(|h| -h).collect();
    let best_idx = deepest(|k| deps[k], first..last + 1).ok_or(None)?;
    let deepest_m = deps[best_idx];
    if deepest_m.is_nan() || deepest_m < min_prominence_m {
        return Err(None);
    }

    let thresh = 0.25 * deepest_m;
    let mut w_left = best_idx;
    while w_left > 0 && deps[w_left] >= thresh {
        w_left -= 1;
    }
    let mut w_right = best_idx;
    while w_right + 1 < deps.len() && deps[w_right] >= thresh {
        w_right += 1;
    }
    let groove_width_mm = m_to_mm((proj.s_vals[w_right] - proj.s_vals[w_left]).abs());
    let mut area_m2 = 0.0_f64;
    for k in w_left..w_right {
        let d0 = deps[k].max(0.0);
        let d1 = deps[k + 1].max(0.0);
        area_m2 += 0.5 * (d0 + d1) * (proj.s_vals[k + 1] - proj.s_vals[k]).abs();
    }

    // The deepest point has the noise of one point. The flanks have many.
    let flanks = [w_left..best_idx + 1, best_idx..w_right + 1];
    let edge_s = |on: Option<&usize>| on.map_or(f64::NAN, |&k| proj.s_vals[k]);
    let edges_s = [
        edge_s(surface.iter().rfind(|&&k| k < best_idx)),
        edge_s(surface.iter().find(|&&k| k > best_idx)),
    ];
    let (seam_s, depth_m) = flanks_meet(&proj.s_vals, &deps, &flanks, edges_s, noise_m)
        .filter(|(s, depth_m)| {
            let off = (s - proj.s_vals[best_idx]).abs() / mm_to_m(groove_width_mm);
            off < MAX_BOTTOM_SHIFT && (depth_m / deepest_m - 1.0).abs() < MAX_DEPTH_CHANGE
        })
        .ok_or(Some(GrooveCut::NoFlanks))?;

    let surface_pt = proj.origin + proj.e1 * seam_s;
    Ok(SeamProfileFit {
        lit_pt: surface_pt - (proj.e2 + proj.lean) * depth_m,
        surface_pt,
        on_seam: false,
        seam_px: proj.samples[best_idx].pixel,
        cross_dir: proj.e1,
        norm_ref_dir: proj.e2,
        groove_width_mm,
        groove_area_mm2: area_m2 * 1e6,
    })
}

/// Smallest noise (m) of a point in a fit. It keeps the weights finite for exact points.
const MIN_NOISE_M: f64 = 1e-6;

/// A point with a residual of this many sigma counts half in a fit (Cauchy weights).
const HALF_WEIGHT_SIGMA: f64 = 2.385;

/// Two parallel lines, one through the points before `k` and one through the others, if there are
/// any: their slope and their heights at `s` = 0. Points far from their line, such as spatter, hardly count.
fn parallel_lines(s: &[f64], h: &[f64], k: usize, noise_m: f64) -> Option<(f64, [f64; 2])> {
    let sides = [0..k, k..s.len()];
    let mut weights = vec![1.0; s.len()];
    let mut lines = None;
    for _ in 0..8 {
        // Each side about its own mean, so that the step does not turn the lines.
        let mut means = [(0.0, 0.0); 2];
        let (mut num, mut den) = (0.0, 0.0);
        for (side, mean) in sides.iter().zip(&mut means) {
            if side.is_empty() {
                continue;
            }
            let total: f64 = weights[side.clone()].iter().sum();
            let average = |v: &[f64]| side.clone().map(|i| weights[i] * v[i]).sum::<f64>() / total;
            *mean = (average(s), average(h));
            for i in side.clone() {
                let ds = s[i] - mean.0;
                num += weights[i] * ds * (h[i] - mean.1);
                den += weights[i] * ds * ds;
            }
        }
        let slope = num / den;
        let heights = means.map(|(s, h)| h - slope * s);
        if !slope.is_finite() || heights.iter().any(|h| !h.is_finite()) {
            return None;
        }
        lines = Some((slope, heights));
        let residual = |i: usize| (h[i] - slope * s[i] - heights[usize::from(i >= k)]).abs();
        let mut sizes: Vec<f64> = (0..s.len()).map(residual).collect();
        let typical = (1.4826 * upper_median_in_place(&mut sizes)).max(noise_m);
        for (i, w) in weights.iter_mut().enumerate() {
            *w = 1.0 / (1.0 + (residual(i) / (HALF_WEIGHT_SIGMA * typical)).powi(2));
        }
    }
    lines
}

/// The step between two parallel sheets in a profile whose points have a noise of at least `noise_m`
/// (m, 1 sigma).
fn fit_lap_step_seam(
    proj: &LaserProfileProjection<'_>,
    noise_m: f64,
    min_prominence_m: f64,
) -> Option<SeamProfileFit> {
    let (s, h) = (&proj.s_vals, &proj.h_vals);
    let m = s.len();
    let noise_m = noise_m.max(height_noise(h)).max(MIN_NOISE_M);
    // The slope of the sheets, from the outer parts of the profile, and with it the first guess of
    // the step.
    let flank_k = (m / 5).max(4);
    if m < 2 * flank_k + 2 {
        return None;
    }
    let outer = |v: &[f64]| [&v[..flank_k], &v[m - flank_k..]].concat();
    let (mut slope, mut heights) = parallel_lines(&outer(s), &outer(h), flank_k, noise_m)?;
    let mut step_k = m / 2;
    for _ in 0..2 {
        // Where the points change from one line to the other. No point counts for more than half a
        // step, so that spatter does not decide.
        let most = 0.5 * (heights[1] - heights[0]).abs();
        let off = |k: usize, side: usize| (h[k] - slope * s[k] - heights[side]).abs().min(most);
        let mut sum: f64 = (0..flank_k).map(|k| off(k, 0)).sum::<f64>()
            + (flank_k..m).map(|k| off(k, 1)).sum::<f64>();
        let mut best = f64::INFINITY;
        for k in flank_k..=m - flank_k {
            if sum < best {
                (best, step_k) = (sum, k);
            }
            sum += off(k, 0) - off(k, 1);
        }
        (slope, heights) = parallel_lines(s, h, step_k, noise_m)?;
    }

    let e1_sheet = (proj.e1 + proj.e2 * slope).normalize();
    let e2_sheet = (proj.e2 - proj.e1 * slope).normalize();
    // Distance of the sheets, square to them.
    let square = 1.0 / slope.hypot(1.0);
    let step_height = (heights[1] - heights[0]).abs() * square;
    if step_height < min_prominence_m {
        return None;
    }

    // The place where the profile passes half of the step.
    let middle = 0.5 * (heights[0] + heights[1]);
    let above = |k: usize| h[k] - slope * s[k] - middle;
    let mut s_step = s[step_k];
    for k in step_k.saturating_sub(4)..(step_k + 4).min(m - 1) {
        let (a, b) = (above(k), above(k + 1));
        if a * b <= 0.0 && (b - a).abs() > 1e-9 {
            s_step = s[k] + a / (a - b) * (s[k + 1] - s[k]);
            break;
        }
    }

    // The step is a wall along the seam: its middle and its root have the same place across the seam,
    // turned tool or not, so the lean of the sheet does not enter.
    let on_middle = proj.origin + proj.e1 * s_step + proj.e2 * (slope * s_step + middle);
    let seam_pt = on_middle - e2_sheet * (0.5 * step_height);
    let step_mm = m_to_mm(step_height);
    Some(SeamProfileFit {
        lit_pt: seam_pt,
        surface_pt: seam_pt,
        on_seam: true,
        seam_px: proj.samples[step_k.min(m - 1)].pixel,
        cross_dir: e1_sheet,
        norm_ref_dir: e2_sheet,
        groove_width_mm: step_mm,
        groove_area_mm2: 0.5 * step_mm * step_mm,
    })
}

fn fit_line_ols_stats(
    n: f64,
    sum_s: f64,
    sum_s2: f64,
    sum_h: f64,
    sum_sh: f64,
    sum_h2: f64,
) -> Option<(f64, f64, f64)> {
    let denom = n * sum_s2 - sum_s * sum_s;
    if denom.abs() < 1e-12 || n < 3.0 {
        return None;
    }
    let a = (n * sum_sh - sum_s * sum_h) / denom;
    let b = (sum_h - a * sum_s) / n;
    let sse = (sum_h2 - 2.0 * a * sum_sh - 2.0 * b * sum_h
        + a * a * sum_s2
        + 2.0 * a * b * sum_s
        + n * b * b)
        .max(0.0);
    Some((a, b, sse))
}

fn fit_fillet_corner_seam(proj: &LaserProfileProjection<'_>) -> Option<SeamProfileFit> {
    let (s_vals, h_vals) = (&proj.s_vals, &proj.h_vals);
    let m = s_vals.len();
    let k_lo = m / 4;
    let k_hi = (3 * m) / 4;
    if k_hi <= k_lo + 1 {
        return None;
    }

    let mut ps = vec![0.0_f64; m + 1];
    let mut ps2 = vec![0.0_f64; m + 1];
    let mut ph = vec![0.0_f64; m + 1];
    let mut psh = vec![0.0_f64; m + 1];
    let mut ph2 = vec![0.0_f64; m + 1];
    for i in 0..m {
        let s = s_vals[i];
        let h = h_vals[i];
        ps[i + 1] = ps[i] + s;
        ps2[i + 1] = ps2[i] + s * s;
        ph[i + 1] = ph[i] + h;
        psh[i + 1] = psh[i] + s * h;
        ph2[i + 1] = ph2[i] + h * h;
    }

    let mut best = None::<(usize, f64, f64, f64, f64, f64)>;
    for k in k_lo..=k_hi {
        let Some((a1, b1, sse1)) =
            fit_line_ols_stats(k as f64, ps[k], ps2[k], ph[k], psh[k], ph2[k])
        else {
            continue;
        };
        let nr = (m - k) as f64;
        let Some((a2, b2, sse2)) = fit_line_ols_stats(
            nr,
            ps[m] - ps[k],
            ps2[m] - ps2[k],
            ph[m] - ph[k],
            psh[m] - psh[k],
            ph2[m] - ph2[k],
        ) else {
            continue;
        };
        let total = sse1 + sse2;
        if best.is_none_or(|b| total < b.5) {
            best = Some((k, a1, b1, a2, b2, total));
        }
    }

    let (best_k, a1, b1, a2, b2, _) = best?;
    let slope_diff = a1 - a2;
    if slope_diff.abs() < 0.08 {
        return None;
    }

    let s_int = (b2 - b1) / slope_diff;
    let h_int = a1 * s_int + b1;
    // Reject intersection way outside profile segment span.
    let s_min = s_vals.first().copied().unwrap_or(0.0);
    let s_max = s_vals.last().copied().unwrap_or(0.0);
    if s_int < s_min - 0.015 || s_int > s_max + 0.015 {
        return None;
    }

    // Two rays radiating away from the root vertex: left flank toward -s, right flank toward +s.
    let d1 = Vector2::new(-1.0, -a1).normalize();
    let d2 = Vector2::new(1.0, a2).normalize();
    let cos_phi = d1.dot(&d2).clamp(-1.0, 1.0);
    let dihedral_deg = cos_phi.acos().to_degrees();
    if dihedral_deg > 165.0 {
        return None;
    }

    let mut bis = d1 + d2;
    if bis.norm_squared() < 1e-12 {
        bis = Vector2::new(0.0, 1.0);
    } else {
        bis = bis.normalize();
    }
    if bis.y < 0.0 {
        bis = -bis;
    }

    let norm_ref_dir = (proj.e1 * bis.x + proj.e2 * bis.y).normalize();
    // Cross direction in laser plane perpendicular to bisector (`cross_2d = (bis.y, -bis.x)`).
    let cross_dir = (proj.e1 * bis.y - proj.e2 * bis.x).normalize();

    let seam_pt = proj.origin + proj.e1 * s_int + (proj.e2 + proj.lean) * h_int;
    let half_rad = (180.0 - dihedral_deg).clamp(10.0, 120.0).to_radians() * 0.5;
    Some(SeamProfileFit {
        lit_pt: seam_pt,
        surface_pt: seam_pt,
        on_seam: true,
        seam_px: proj.samples[best_k.min(m - 1)].pixel,
        cross_dir,
        norm_ref_dir,
        groove_width_mm: 8.0,
        groove_area_mm2: 0.5 * 8.0 * 8.0 * half_rad.tan(),
    })
}

impl LaserSeamTracker {
    /// Create a new tracker.
    #[must_use]
    pub fn new(cfg: LaserSeamTrackerConfig) -> Self {
        let mut extractor = LaserExtractor::new();
        extractor.set_sigma(1.2);
        Self { cfg, extractor }
    }

    /// Extract 2D subpixel laser stripe, lift via `laser_line_to_profile`, reject spatter outliers,
    /// and measure the joint, using **only** `AssumedCalibration`.
    ///
    /// `seam_direction` is the measured direction of the seam, or `None` while it is not known. It
    /// places the seam point of a groove and gives the frame. The lit point, the surface point and
    /// the lit line do not depend on it.
    pub fn extract(
        &mut self,
        image: &Image<u8>,
        assumed: &AssumedCalibration,
        assumed_world_se3_cam_at_capture: &Isometry3<f64>,
        seam_direction: Option<&SeamDirection>,
    ) -> Result<LaserTrackOutcome> {
        let w = image.width() as u32;
        let h = image.height();
        let eih = &assumed.inner().eye_in_hand;
        let vm_cam = CalibrationBridge::to_vm_camera(&eih.params)?;
        let laser_plane = assumed.inner().laser_plane.as_ref().ok_or_else(|| {
            vg_core::CoreError::Calibration("the cell has no calibrated laser plane".to_owned())
        })?;
        let vm_plane = CalibrationBridge::to_vm_laser_plane(laser_plane)?;
        let cam_se3_world_mm =
            CalibrationBridge::iso_m_to_vm_pose3_mm(&assumed_world_se3_cam_at_capture.inverse());

        let extract_cfg = LaserExtractConfig {
            axis: ScanAxis::Rows,
            min_score: self.cfg.min_score,
            min_width: self.cfg.min_width,
            max_width: self.cfg.max_width,
            ..LaserExtractConfig::default()
        };
        let line = self
            .extractor
            .extract_line(image.as_view(), 0..h, &extract_cfg, None)?;

        let prof_cfg = LaserProfileConfig {
            min_incidence_deg: self.cfg.min_incidence_deg,
        };
        let profile = laser_line_to_profile(
            &vm_cam,
            &vm_plane,
            &line,
            Some(&cam_se3_world_mm),
            &prof_cfg,
        )?;

        let mut grazing_rejected = 0usize;
        let mut valid_samples: Vec<&LaserProfilePoint> = Vec::new();
        let mut stripe_px: Vec<[f32; 2]> = Vec::new();
        for s in profile.samples() {
            match &s.outcome {
                Ok(pt) => {
                    valid_samples.push(pt);
                    stripe_px.push([pt.pixel.x, pt.pixel.y]);
                }
                Err(LaserProfileReject::GrazingRay) => {
                    grazing_rejected += 1;
                }
                Err(_) => {}
            }
        }

        let total_detected = valid_samples.len() + grazing_rejected;
        let grazing_frac = if total_detected > 0 {
            grazing_rejected as f64 / total_detected as f64
        } else if !line.points.is_empty() {
            1.0
        } else {
            0.0
        };

        let mut overlay = OverlaySnapshot2D {
            width: w,
            height: h as u32,
            polylines: if stripe_px.len() >= 2 {
                vec![OverlayPolyline2D {
                    label: "laser_stripe".to_owned(),
                    points: stripe_px,
                    closed: false,
                }]
            } else {
                Vec::new()
            },
            points: Vec::new(),
        };

        if valid_samples.len() < self.cfg.min_valid_points
            || grazing_frac > self.cfg.max_grazing_fraction
        {
            return Ok(LaserTrackOutcome {
                status: ObservationStatus::Lost,
                quality: 0.0,
                observation: None,
                groove_cut: None,
                overlay,
                grazing_rejected,
            });
        }

        let raw_pts_w: Vec<Vector3<f64>> = valid_samples
            .iter()
            .map(|p| {
                Vector3::new(
                    mm_to_m(f64::from(p.point.x)),
                    mm_to_m(f64::from(p.point.y)),
                    mm_to_m(f64::from(p.point.z)),
                )
            })
            .collect();

        let (pts_w, clean_samples, spatter_rejected) = filter_spatter_outliers(
            &raw_pts_w,
            &valid_samples,
            self.cfg.max_profile_jump_m,
            self.cfg.min_valid_points,
            self.cfg.joint_kind,
        );
        if pts_w.len() < self.cfg.min_valid_points {
            return Ok(LaserTrackOutcome {
                status: ObservationStatus::Lost,
                quality: 0.0,
                observation: None,
                groove_cut: None,
                overlay,
                grazing_rejected,
            });
        }

        // The side of the camera decides which way the normal points.
        let toward = -(assumed_world_se3_cam_at_capture.rotation * Vector3::z());
        let sheet_normal = assumed_world_se3_cam_at_capture.rotation
            * Vector3::from_row_slice(&laser_plane.normal_cam);
        let Some(proj) =
            LaserProfileProjection::between_the_ends(&pts_w, &clean_samples, toward, sheet_normal)
        else {
            return Ok(LaserTrackOutcome {
                status: ObservationStatus::Lost,
                quality: 0.0,
                observation: None,
                groove_cut: None,
                overlay,
                grazing_rejected,
            });
        };
        let mean_mm_per_px = clean_samples
            .iter()
            .map(|s| f64::from(s.mm_per_px))
            .sum::<f64>()
            / clean_samples.len() as f64;
        let sigma_meas_mm = mean_mm_per_px * self.cfg.pixel_sigma_px;
        let mut groove_cut = None;
        let fit_opt = match self.cfg.joint_kind {
            LaserJointKind::VGroove => {
                let min_prominence_m = self.cfg.min_seam_prominence_m;
                fit_v_groove_seam(&proj, mm_to_m(sigma_meas_mm), min_prominence_m)
                    .map_err(|cut| groove_cut = cut)
                    .ok()
            }
            LaserJointKind::LapStep => fit_lap_step_seam(
                &proj,
                mm_to_m(sigma_meas_mm),
                self.cfg.min_seam_prominence_m,
            ),
            LaserJointKind::FilletCorner => fit_fillet_corner_seam(&proj),
        };

        let Some(fit) = fit_opt else {
            return Ok(LaserTrackOutcome {
                status: ObservationStatus::Lost,
                quality: 0.0,
                observation: None,
                groove_cut,
                overlay,
                grazing_rejected,
            });
        };

        overlay.points.push(OverlayPoint2D {
            u: fit.seam_px.x,
            v: fit.seam_px.y,
            valid: true,
        });

        let unc = &assumed.inner().uncertainty;
        // A hand-eye rotation error moves the point by its lever arm, the camera distance.
        let lever_mm =
            m_to_mm((fit.surface_pt - assumed_world_se3_cam_at_capture.translation.vector).norm());
        let surface_sigma = sigma_meas_mm
            .hypot(unc.eih_pos_sigma_mm)
            .hypot(lever_mm * unc.eih_rot_sigma_deg.to_radians());
        let sigma_3d = |sigma_mm: f64| [sigma_mm, sigma_mm, sigma_mm * 1.25];

        let direction = seam_direction.map(|d| Vector3::from(d.direction_world));
        let seam = fit.seam(direction.as_ref()).map(|(point, basis)| {
            // A wrong direction moves a groove point by at most its distance from the lit bottom,
            // times the angle.
            let direction_sigma_mm = match (basis, seam_direction) {
                (SeamPointBasis::WithDirection, Some(d)) => {
                    m_to_mm((fit.surface_pt - fit.lit_pt).norm()) * d.sigma_deg.to_radians()
                }
                _ => 0.0,
            };
            SeamPoint {
                point_world_m: point.into(),
                pos_sigma_mm: sigma_3d(surface_sigma.hypot(direction_sigma_mm)),
                basis,
            }
        });
        let frame = direction
            .and_then(|d| SeamFrame::from_directions(&d, &fit.cross_dir, &fit.norm_ref_dir));

        let max_keep = 40usize;
        let step = (pts_w.len() / max_keep).max(1);
        let mut profile_points_world_m: Vec<[f64; 3]> = pts_w
            .iter()
            .step_by(step)
            .map(|p| [p.x, p.y, p.z])
            .collect();
        if let Some(last) = pts_w.last() {
            let last_arr = [last.x, last.y, last.z];
            if profile_points_world_m.last() != Some(&last_arr) {
                profile_points_world_m.push(last_arr);
            }
        }

        let quality = (clean_samples.len() as f64 / (h as f64 * 0.65)).clamp(0.0, 1.0);

        Ok(LaserTrackOutcome {
            status: ObservationStatus::Valid,
            quality,
            observation: Some(LocalSurfaceSeamObservation {
                lit_point_world_m: fit.lit_pt.into(),
                surface_point_world_m: fit.surface_pt.into(),
                surface_sigma_mm: sigma_3d(surface_sigma),
                across_world: fit.cross_dir.into(),
                seam,
                frame,
                mean_mm_per_px,
                valid_points: clean_samples.len(),
                grazing_rejected,
                profile_points_world_m,
                joint_kind: self.cfg.joint_kind,
                groove_area_mm2: fit.groove_area_mm2,
                groove_width_mm: fit.groove_width_mm,
                spatter_rejected,
            }),
            groove_cut: None,
            overlay,
            grazing_rejected,
        })
    }
}

/// Truth-free overhead localization of a 3D panel workpiece from a single external grayscale
/// image using Otsu segmentation + PCA major axis in the assumed workplane.
pub fn localize_surface_from_overhead(
    image: &Image<u8>,
    assumed: &AssumedCalibration,
    nominal_panel_z_offset_m: f64,
) -> Result<Option<OverheadSeamPrior>> {
    let loops = otsu_boundary_loops(image, 70);
    let Some(best_loop) = largest_unclipped_outer(&loops, 200.0) else {
        return Ok(None);
    };

    let ext = &assumed.inner().external;
    let vm_cam = CalibrationBridge::to_vm_camera(&ext.params)?;
    let world_se3_panel = assumed.inner().world_se3_table
        * Isometry3::translation(0.0, 0.0, nominal_panel_z_offset_m);
    let vm_pose =
        CalibrationBridge::world_poses_to_vm_pose3(&ext.parent_se3_camera, &world_se3_panel);
    let plane = Plane3::xy();

    let mut pts_world: Vec<Vector3<f64>> = Vec::with_capacity(best_loop.points.len());
    for &px in &best_loop.points {
        if let Some(p_mm) = pixel_to_plane(&vm_cam, &vm_pose, &plane, px) {
            let pw = world_se3_panel
                * Point3::new(mm_to_m(f64::from(p_mm.x)), mm_to_m(f64::from(p_mm.y)), 0.0);
            pts_world.push(pw.coords);
        }
    }
    if pts_world.len() < 8 {
        return Ok(None);
    }

    let n = pts_world.len() as f64;
    let mean = pts_world.iter().sum::<Vector3<f64>>() / n;
    let mut cxx = 0.0_f64;
    let mut cxy = 0.0_f64;
    let mut cyy = 0.0_f64;
    for p in &pts_world {
        let dx = p.x - mean.x;
        let dy = p.y - mean.y;
        cxx += dx * dx;
        cxy += dx * dy;
        cyy += dy * dy;
    }
    cxx /= n;
    cxy /= n;
    cyy /= n;

    // Principal axis of the 2x2 XY covariance matrix.
    let diff = cxx - cyy;
    let disc = (diff * diff + 4.0 * cxy * cxy).sqrt();
    let lambda_max = 0.5 * (cxx + cyy + disc);
    let mut axis = if cxy.abs() > 1e-12 {
        Vector3::new(lambda_max - cyy, cxy, 0.0)
    } else if cxx >= cyy {
        Vector3::new(1.0, 0.0, 0.0)
    } else {
        Vector3::new(0.0, 1.0, 0.0)
    };
    if axis.norm_squared() < 1e-12 {
        axis = Vector3::x();
    } else {
        axis = axis.normalize();
    }
    // The seam runs towards the table's +X.
    if axis.dot(&(world_se3_panel.rotation * Vector3::x())) < 0.0 {
        axis = -axis;
    }

    let mut u_min = f64::INFINITY;
    let mut u_max = f64::NEG_INFINITY;
    for p in &pts_world {
        let u = (p - mean).dot(&axis);
        u_min = u_min.min(u);
        u_max = u_max.max(u);
    }
    let panel_length_m = (u_max - u_min).max(0.02);
    let inset_m = (0.16 * panel_length_m).clamp(0.025, 0.055);
    let start_w = mean + axis * (u_min + inset_m);
    let end_w = mean + axis * (u_max - inset_m);

    // Project detected contour + coarse seam axis into overlay.
    let calib_cam = CalibrationBridge::to_calib_camera(&ext.params)?;
    let cam_se3_world = ext.parent_se3_camera.inverse();
    let proj_px = |pw: Vector3<f64>| -> Option<[f32; 2]> {
        let pc = cam_se3_world * Point3::from(pw);
        if pc.z <= 0.05 {
            return None;
        }
        calib_cam
            .project_point(&pc)
            .map(|p| [p.x as f32, p.y as f32])
    };
    let contour_px: Vec<[f32; 2]> = best_loop
        .points
        .iter()
        .step_by((best_loop.points.len() / 64).max(1))
        .map(|p| [p.x, p.y])
        .collect();
    let mut polylines = vec![OverlayPolyline2D {
        label: "overhead_panel".to_owned(),
        points: contour_px,
        closed: true,
    }];
    if let (Some(p0), Some(p1)) = (proj_px(start_w), proj_px(end_w)) {
        polylines.push(OverlayPolyline2D {
            label: "overhead_seam_prior".to_owned(),
            points: vec![p0, p1],
            closed: false,
        });
    }
    let overlay = OverlaySnapshot2D {
        width: ext.resolution[0],
        height: ext.resolution[1],
        polylines,
        points: proj_px(start_w)
            .map(|p| {
                vec![OverlayPoint2D {
                    u: p[0],
                    v: p[1],
                    valid: true,
                }]
            })
            .unwrap_or_default(),
    };

    Ok(Some(OverheadSeamPrior {
        start_world_m: [start_w.x, start_w.y, start_w.z],
        end_world_m: [end_w.x, end_w.y, end_w.z],
        tangent_world: [axis.x, axis.y, axis.z],
        panel_length_m,
        confidence: (best_loop.signed_area().abs() / 4000.0).clamp(0.4, 1.0),
        overlay,
    }))
}

/// Grey level (DN, 8-bit image) from which an overhead pixel counts as lit by the laser.
const STRIPE_MIN_DN: u8 = 215;
/// Widest bright section (px) across the projected profile that can be a laser stripe. A stripe is
/// a few pixels wide in the overhead view; a bright panel and most highlights are wider.
const STRIPE_MAX_WIDTH_PX: i64 = 8;
/// Fewest profile points that must each see the stripe before the reading is judged.
const STRIPE_MIN_POINTS: usize = 8;

/// Truth-free cross-sensor consistency check comparing wrist-triangulated 3D stripe points
/// (projected through `assumed.external`) against the laser stripe observed by the overhead
/// external camera.
///
/// The image is searched across the projected profile, and the nearest bright section must be
/// thin. When fewer than half of the projected points, or fewer than 8, see such a stripe (it is
/// out of view, or lies on a surface as bright as itself), the reading is not evaluated.
///
/// The check knows the stripe only by its brightness and width. It takes another thin bright line
/// that runs along the profile, such as a highlight on an edge, for the stripe, and then misses a
/// calibration error or reports one that does not exist. An error along the stripe is invisible
/// as well, as long as half of the profile still lies beside it.
pub fn check_overhead_stripe_consistency(
    overhead_image: &Image<u8>,
    assumed: &AssumedCalibration,
    assumed_profile_world_m: &[[f64; 3]],
    threshold_px: f64,
) -> Result<CrossSensorWatchdogReading> {
    let ext = &assumed.inner().external;
    let calib_cam = CalibrationBridge::to_calib_camera(&ext.params)?;
    let cam_se3_world = ext.parent_se3_camera.inverse();
    let w = overhead_image.width();
    let h = overhead_image.height();

    let mut proj_pts: Vec<[f64; 2]> = Vec::with_capacity(assumed_profile_world_m.len());
    for pw in assumed_profile_world_m {
        let pc = cam_se3_world * Point3::new(pw[0], pw[1], pw[2]);
        if pc.z <= 0.05 {
            continue;
        }
        if let Some(px) = calib_cam.project_point(&pc)
            && px.x >= 0.0
            && px.x < w as f64
            && px.y >= 0.0
            && px.y < h as f64
        {
            proj_pts.push([px.x, px.y]);
        }
    }

    let across = across_direction(&proj_pts);
    let mut dists: Vec<f64> = proj_pts
        .iter()
        .filter_map(|p| distance_to_stripe_px(overhead_image, *p, across))
        .collect();
    if dists.len() < STRIPE_MIN_POINTS || 2 * dists.len() < proj_pts.len() {
        return Ok(CrossSensorWatchdogReading::default());
    }
    dists.sort_by(f64::total_cmp);
    let residual_px = dists[dists.len() / 2];

    Ok(CrossSensorWatchdogReading {
        residual_px,
        matched_points: dists.len(),
        fault: residual_px > threshold_px,
        evaluated: true,
    })
}

/// Unit vector perpendicular to the principal direction of `pts`.
fn across_direction(pts: &[[f64; 2]]) -> [f64; 2] {
    let n = pts.len().max(1) as f64;
    let mean = [0, 1].map(|i| pts.iter().map(|p| p[i]).sum::<f64>() / n);
    let (mut xx, mut xy, mut yy) = (0.0, 0.0, 0.0);
    for p in pts {
        let (dx, dy) = (p[0] - mean[0], p[1] - mean[1]);
        xx += dx * dx;
        xy += dx * dy;
        yy += dy * dy;
    }
    let along = 0.5 * (2.0 * xy).atan2(xx - yy);
    [-along.sin(), along.cos()]
}

/// Distance (px) from `p` along `±across` to the middle of the nearest bright section, or `None`
/// when there is none or it is too wide for a stripe.
fn distance_to_stripe_px(img: &Image<u8>, p: [f64; 2], across: [f64; 2]) -> Option<f64> {
    let (w, h) = (img.width() as i64, img.height() as i64);
    // `None` outside the image.
    let bright = |k: i64| -> Option<bool> {
        let x = (p[0] + k as f64 * across[0]).round() as i64;
        let y = (p[1] + k as f64 * across[1]).round() as i64;
        (x >= 0 && x < w && y >= 0 && y < h)
            .then(|| img.data()[(y * w + x) as usize] >= STRIPE_MIN_DN)
    };
    let first_bright = |sign: i64| {
        (0..)
            .map(|k| (k, bright(sign * k)))
            .take_while(|(_, b)| b.is_some())
            .find(|(_, b)| *b == Some(true))
            .map(|(k, _)| sign * k)
    };
    let start = match (first_bright(1), first_bright(-1)) {
        (Some(a), Some(b)) => Some(if a <= -b { a } else { b }),
        (a, b) => a.or(b),
    }?;
    let end = |sign: i64| {
        let mut k = start;
        while bright(k + sign) == Some(true) {
            k += sign;
        }
        k
    };
    let (lo, hi) = (end(-1), end(1));
    (hi - lo < STRIPE_MAX_WIDTH_PX).then(|| (0.5 * (lo + hi) as f64).abs())
}

#[cfg(test)]
mod tests {
    use etendue_core::calibration::{
        BrownConrady5, CameraParams, DistortionParams, FxFyCxCy, ProjectionParams, SensorParams,
    };
    use nalgebra::{Rotation3, Translation3, UnitQuaternion};
    use vg_core::{
        CalibrationSet, CalibrationUncertainty, CameraCalibration, LaserPlaneCalibration,
    };

    use super::*;
    use vision_metrology::Point3f;

    fn test_calibration() -> AssumedCalibration {
        let eih_res = [320, 240];
        let ext_res = [640, 480];
        let make_cam = |fx: f64, res: [u32; 2], pose: Isometry3<f64>| CameraCalibration {
            params: CameraParams::new(
                ProjectionParams::Pinhole,
                DistortionParams::BrownConrady5 {
                    params: BrownConrady5 {
                        k1: -0.06,
                        k2: 0.015,
                        k3: 0.0,
                        p1: 0.0,
                        p2: 0.0,
                        iters: 8,
                    },
                },
                SensorParams::Identity,
                FxFyCxCy {
                    fx,
                    fy: fx,
                    cx: f64::from(res[0]) * 0.5,
                    cy: f64::from(res[1]) * 0.5,
                },
            ),
            resolution: res,
            parent_se3_camera: pose,
        };
        let ext_pose = Isometry3::from_parts(
            Translation3::new(0.45, 0.0, 0.72),
            UnitQuaternion::from_axis_angle(&Vector3::x_axis(), std::f64::consts::PI),
        );
        AssumedCalibration::new(CalibrationSet {
            eye_in_hand: make_cam(520.0, eih_res, Isometry3::translation(0.0, 0.0, 0.04)),
            external: make_cam(950.0, ext_res, ext_pose),
            stereo_eih: None,
            stereo_ext: None,
            world_se3_table: Isometry3::translation(0.45, 0.0, 0.0),
            uncertainty: CalibrationUncertainty::default(),
            calibration_covariance: None,
            robot_uncertainty: None,
            laser_plane: Some(LaserPlaneCalibration::default()),
            version: "test-v1".to_owned(),
        })
    }

    fn render_synthetic_profile_image(
        assumed: &AssumedCalibration,
        cam_pose: &Isometry3<f64>,
        height_fn: impl Fn(f64) -> f64,
        spatter: &[(usize, usize)],
    ) -> Image<u8> {
        let eih = &assumed.inner().eye_in_hand;
        let w = eih.resolution[0] as usize;
        let h = eih.resolution[1] as usize;
        let mut data = vec![20u8; w * h];
        let calib_cam = CalibrationBridge::to_calib_camera(&eih.params).expect("cam");
        let laser = assumed.inner().laser_plane.unwrap();
        let n_cam = Vector3::from_row_slice(&laser.normal_cam).normalize();
        let cam_se3_world = cam_pose.inverse();

        let mut uv = Vec::new();
        for i in 0..200 {
            let v = -0.06 + 0.12 * (i as f64 / 199.0);
            let z = height_fn(v);
            // Solve for u along X so point falls onto laser plane.
            let p0 = cam_se3_world * Point3::new(0.45, v, z);
            let du = Vector3::new(1.0, 0.0, 0.0);
            let du_cam = cam_se3_world.rotation * du;
            let u = -(n_cam.dot(&p0.coords) + laser.offset_m) / n_cam.dot(&du_cam);
            let pw = Point3::new(0.45 + u, v, z);
            let pc = cam_se3_world * pw;
            if let Some(px) = calib_cam.project_point(&pc) {
                uv.push([px.x, px.y]);
            }
        }
        uv.sort_by(|a, b| a[1].total_cmp(&b[1]));
        for r in 0..h {
            let vf = r as f64;
            for win in uv.windows(2) {
                let (u0, v0) = (win[0][0], win[0][1]);
                let (u1, v1) = (win[1][0], win[1][1]);
                if (v0 <= vf && vf <= v1) || (v1 <= vf && vf <= v0) {
                    let denom = (v1 - v0).abs();
                    let t = if denom > 1e-6 {
                        (vf - v0) / (v1 - v0)
                    } else {
                        0.5
                    };
                    let uc = u0 + t * (u1 - u0);
                    for c in 0..w {
                        let du = c as f64 - uc;
                        if du.abs() <= 5.0 {
                            let val = 20.0 + 210.0 * (-0.5 * (du / 1.2).powi(2)).exp();
                            data[r * w + c] = val.round().clamp(0.0, 255.0) as u8;
                        }
                    }
                    break;
                }
            }
        }
        for &(cx, cy) in spatter {
            for ry in cy.saturating_sub(3)..=(cy + 3).min(h - 1) {
                for rx in cx.saturating_sub(3)..=(cx + 3).min(w - 1) {
                    data[ry * w + rx] = 240;
                }
            }
        }
        Image::from_vec(w, h, data).expect("dims")
    }

    #[test]
    fn tracker_detects_lap_fillet_flat_rejection_and_spatter_filtering() {
        let assumed = test_calibration();
        let cam_pose = Isometry3::from_parts(
            Translation3::new(0.45, 0.0, 0.35),
            UnitQuaternion::from_axis_angle(&Vector3::x_axis(), std::f64::consts::PI),
        );

        // 1. Flat plate -> rejected as Lost due to insufficient seam prominence.
        let flat_img = render_synthetic_profile_image(&assumed, &cam_pose, |_| 0.0, &[]);
        let mut v_tracker = LaserSeamTracker::new(LaserSeamTrackerConfig::default());
        let flat_out = v_tracker
            .extract(&flat_img, &assumed, &cam_pose, None)
            .unwrap();
        assert_eq!(flat_out.status, ObservationStatus::Lost);

        // 2. Lap step (4 mm) -> detects root near v=0 and width ~4 mm.
        let lap_img = render_synthetic_profile_image(
            &assumed,
            &cam_pose,
            |v| if v < 0.0 { 0.0 } else { 0.004 },
            &[],
        );
        let mut lap_tracker = LaserSeamTracker::new(LaserSeamTrackerConfig {
            joint_kind: LaserJointKind::LapStep,
            ..LaserSeamTrackerConfig::default()
        });
        let lap_out = lap_tracker
            .extract(&lap_img, &assumed, &cam_pose, None)
            .unwrap();
        let lap_obs = lap_out.observation.expect("valid lap");
        // The root of the step is on the seam, whatever its direction. The frame is not known.
        let lap_seam = lap_obs.seam.expect("a seam point");
        assert_eq!(lap_seam.basis, SeamPointBasis::Measured);
        assert!(lap_obs.frame.is_none());
        // The reported sigma carries the hand-eye rotation over the camera distance (0.35 m).
        let unc = assumed.inner().uncertainty;
        let lever_mm = 350.0 * unc.eih_rot_sigma_deg.to_radians();
        assert!(lever_mm > 0.0);
        assert!(lap_seam.pos_sigma_mm[0] >= 0.95 * unc.eih_pos_sigma_mm.hypot(lever_mm));
        assert!(lap_seam.point_world_m[1].abs() < 0.002);
        assert!((lap_obs.groove_width_mm - 4.0).abs() < 0.6);

        // 3. Fillet corner (100 deg dihedral -> 40 deg flank slope) + spatter outliers.
        let slope = 40.0_f64.to_radians().tan();
        let fillet_img = render_synthetic_profile_image(
            &assumed,
            &cam_pose,
            |v| v.abs() * slope,
            &[(220, 90), (220, 145)],
        );
        let mut fillet_tracker = LaserSeamTracker::new(LaserSeamTrackerConfig {
            joint_kind: LaserJointKind::FilletCorner,
            ..LaserSeamTrackerConfig::default()
        });
        let fillet_out = fillet_tracker
            .extract(&fillet_img, &assumed, &cam_pose, Some(&ALONG_X))
            .unwrap();
        let fillet_obs = fillet_out.observation.expect("valid fillet");
        assert!(fillet_obs.seam.expect("a seam point").point_world_m[1].abs() < 0.002);
        assert!(fillet_obs.frame.expect("a frame").normal_world[2] > 0.9);
    }

    const ALONG_X: SeamDirection = SeamDirection {
        direction_world: [1.0, 0.0, 0.0],
        sigma_deg: 0.5,
        samples: 12,
        dropped: 0,
    };

    /// Camera 350 mm above the plate, looking down, turned by `turn_deg` about the vertical against
    /// a seam along the world x axis.
    fn camera_over_the_seam(turn_deg: f64) -> Isometry3<f64> {
        let down = UnitQuaternion::from_axis_angle(&Vector3::x_axis(), std::f64::consts::PI);
        let turn = UnitQuaternion::from_axis_angle(&Vector3::z_axis(), turn_deg.to_radians());
        Isometry3::from_parts(Translation3::new(0.45, 0.0, 0.35), turn * down)
    }

    const GROOVE: fn(f64) -> f64 = |v| -0.0035 * (1.0 - v.abs() / 0.0055).max(0.0);
    const FILLET: fn(f64) -> f64 = |v| v.abs() * 40.0_f64.to_radians().tan();
    /// 4 mm high, over a bevel of 0.8 mm as in the simulator.
    const LAP: fn(f64) -> f64 = |v| 0.004 * (v / 0.0008 + 0.5).clamp(0.0, 1.0);

    /// The seam point (mm) that `fit` finds on exact points of the light sheet, one every 0.05 mm
    /// across the seam. The seam lies along the world x axis at y = z = 0, under a tool that is
    /// turned by `turn_deg` against the seam and then pitched by `pitch_deg` along its own x axis.
    fn seam_from_exact_points(
        turn_deg: f64,
        pitch_deg: f64,
        height_m: fn(f64) -> f64,
        fit: impl Fn(&LaserProfileProjection<'_>) -> Option<SeamProfileFit>,
    ) -> [f64; 2] {
        let sheet = LaserPlaneCalibration::default();
        let pitch = UnitQuaternion::from_axis_angle(&Vector3::y_axis(), pitch_deg.to_radians());
        let cam = camera_over_the_seam(turn_deg) * pitch;
        let normal = cam.rotation * Vector3::from_row_slice(&sheet.normal_cam);
        let pts_w: Vec<_> = (-600..=600)
            .map(|i| {
                let y_m = 0.000_05 * f64::from(i);
                let p = Vector3::new(0.0, y_m, height_m(y_m));
                let gap_m = normal.dot(&(p - cam.translation.vector)) + sheet.offset_m;
                p - Vector3::x() * (gap_m / normal.x)
            })
            .collect();
        let point = LaserProfilePoint {
            point: Point3f::new(0.0, 0.0, 0.0),
            pixel: Point2f::new(0.0, 0.0),
            score: 1.0,
            width: 3.0,
            mm_per_px: 0.7,
        };
        let samples = vec![&point; pts_w.len()];
        let toward = cam.rotation * -Vector3::z();
        let proj = LaserProfileProjection::between_the_ends(&pts_w, &samples, toward, normal);
        let seam = fit(&proj.expect("an inclined sheet"))
            .expect("a seam")
            .seam(Some(&Vector3::x()))
            .expect("a direction gives a point")
            .0;
        [m_to_mm(seam.y), m_to_mm(seam.z)]
    }

    /// Largest distance (mm) from the seam over turns of the tool up to 15 degrees.
    fn worst_of_all_turns(
        pitches_deg: &[f64],
        height_m: fn(f64) -> f64,
        fit: impl Fn(&LaserProfileProjection<'_>) -> Option<SeamProfileFit>,
    ) -> f64 {
        let mut worst_mm = 0.0_f64;
        for turn_deg in [-15.0, -6.0, 0.0, 6.0, 15.0] {
            for &pitch_deg in pitches_deg {
                let [side, height] = seam_from_exact_points(turn_deg, pitch_deg, height_m, &fit);
                worst_mm = worst_mm.max(side.hypot(height));
            }
        }
        worst_mm
    }

    #[test]
    fn a_turned_tool_measures_the_groove_on_the_seam() {
        // The pitch makes the plate slope along the seam, as a curved one does ahead of the tool.
        let off_mm = worst_of_all_turns(&[-4.0, 0.0, 4.0], GROOVE, |proj| {
            fit_v_groove_seam(proj, 0.000_1, 0.0005).ok()
        });
        assert!(off_mm < 0.02, "{off_mm:.3} mm from the seam");
    }

    #[test]
    fn a_groove_point_lies_on_the_seam_of_a_turned_tool() {
        // The seam runs along x at y = z = 0. The lit bottom is 3.5 mm deep and 2.45 mm further
        // along the axis of the turned tool; the place beside it is off to the side.
        for turn_deg in [-45.0_f64, -6.0, 0.0, 6.0, 45.0] {
            let (sin, cos) = turn_deg.to_radians().sin_cos();
            let across = Vector3::new(-sin, cos, 0.0);
            let lit = Vector3::new(0.1, 0.0, -0.0035);
            let surface = lit + Vector3::new(-cos, -sin, 0.0) * 0.00245 + Vector3::z() * 0.0035;
            let p = seam_point_beside(&lit, &surface, &across, &Vector3::x()).unwrap();
            assert!(p.y.abs() < 1e-12 && p.z.abs() < 1e-12, "{turn_deg}: {p:?}");
        }
        // A line along the seam never meets it.
        let (o, x, z) = (Vector3::zeros(), Vector3::x(), Vector3::z());
        assert!(seam_point_beside(&o, &z, &x, &x).is_none());
        for (angle_deg, found) in [(31.0_f64, true), (29.0, false)] {
            let (sin, cos) = angle_deg.to_radians().sin_cos();
            let line = Vector3::new(cos, sin, 0.0);
            assert_eq!(seam_point_beside(&o, &z, &line, &x).is_some(), found);
        }
    }

    #[test]
    fn a_groove_has_a_seam_point_only_with_a_direction() {
        // Turned by 6 degrees the place on the surface is 3.5 mm * tan(35 degrees) * sin(6 degrees)
        // = 0.256 mm beside the seam. That is no seam point.
        let assumed = test_calibration();
        let cam = camera_over_the_seam(6.0);
        let img = render_synthetic_profile_image(&assumed, &cam, GROOVE, &[]);
        let measure = |direction: Option<&SeamDirection>| {
            LaserSeamTracker::new(LaserSeamTrackerConfig::default())
                .extract(&img, &assumed, &cam, direction)
                .expect("a laser plane")
                .observation
                .expect("a groove")
        };
        let without = measure(None);
        assert_eq!((without.seam, without.frame), (None, None));
        let beside_mm = m_to_mm(without.surface_point_world_m[1] - without.lit_point_world_m[1]);
        assert!((beside_mm.abs() - 0.256).abs() < 0.05, "{beside_mm:.3} mm");

        let with = measure(Some(&ALONG_X));
        let seam = with.seam.expect("a seam point");
        assert_eq!(seam.basis, SeamPointBasis::WithDirection);
        assert!((seam.point_world_m[1] - with.lit_point_world_m[1]).abs() < 0.01e-3);
        // 10 degrees (1 sigma) turn the 4.3 mm from the lit bottom to the place beside it.
        let unsure = measure(Some(&SeamDirection {
            sigma_deg: 10.0,
            ..ALONG_X
        }));
        let sigma_mm = |o: &LocalSurfaceSeamObservation| o.seam.expect("a point").pos_sigma_mm[0];
        let [lit, surface] =
            [unsure.lit_point_world_m, unsure.surface_point_world_m].map(Vector3::from);
        let turned_mm = m_to_mm((surface - lit).norm()) * 10.0_f64.to_radians();
        let expected_mm = unsure.surface_sigma_mm[0].hypot(turned_mm);
        assert!((sigma_mm(&unsure) - expected_mm).abs() < 1e-9);
        assert!(sigma_mm(&unsure) > sigma_mm(&with));
        assert_eq!(unsure.surface_sigma_mm, without.surface_sigma_mm);
    }

    #[test]
    fn what_the_profile_shows_does_not_depend_on_the_direction() {
        // The direction is fitted to the lit points and comes back to the tracker. If they moved
        // with it, the fit would follow itself.
        let assumed = test_calibration();
        let cam = camera_over_the_seam(6.0);
        for (joint_kind, height_m) in [
            (LaserJointKind::VGroove, GROOVE),
            (LaserJointKind::LapStep, LAP),
            (LaserJointKind::FilletCorner, FILLET),
        ] {
            let img = render_synthetic_profile_image(&assumed, &cam, height_m, &[]);
            let mut tracker = LaserSeamTracker::new(LaserSeamTrackerConfig {
                joint_kind,
                ..LaserSeamTrackerConfig::default()
            });
            let turned = SeamDirection {
                direction_world: [0.8, 0.6, 0.0],
                ..ALONG_X
            };
            // The same tracker, so that nothing it was told before may matter either.
            let shown = [Some(&ALONG_X), Some(&turned), None].map(|direction| {
                let o = tracker
                    .extract(&img, &assumed, &cam, direction)
                    .expect("a laser plane")
                    .observation
                    .expect("a seam");
                [o.lit_point_world_m, o.surface_point_world_m, o.across_world]
                    .map(|v| v.map(f64::to_bits))
            });
            assert!(
                shown[0] == shown[1] && shown[1] == shown[2],
                "{joint_kind:?}"
            );
        }
    }

    #[test]
    fn a_turned_tool_measures_the_fillet_on_the_seam() {
        let off_mm = worst_of_all_turns(&[-4.0, 0.0, 4.0], FILLET, fit_fillet_corner_seam);
        assert!(off_mm < 0.05, "{off_mm:.3} mm from the seam");
    }

    #[test]
    fn a_turned_tool_measures_the_lap_joint_on_the_seam_without_the_lean() {
        // The lean of the sheet must stay out of this fit: with it the point is 0.3 to 0.4 mm off
        // at 15 degrees.
        let off_mm =
            worst_of_all_turns(&[0.0], LAP, |proj| fit_lap_step_seam(proj, 0.000_1, 0.0005));
        assert!(off_mm < 0.05, "{off_mm:.3} mm from the seam");
    }

    /// Farthest seen place of the groove (mm) from the true one, over grooves of `depth_m` at
    /// `centres_mm` across the lit line, which is 120 mm long; and the centres that gave a place.
    fn grooves_along_the_line(
        depth_m: f64,
        centres_mm: std::ops::RangeInclusive<i32>,
    ) -> (f64, Vec<i32>) {
        let assumed = test_calibration();
        let cam = camera_over_the_seam(0.0);
        let half_width_m = 0.0055 + 1.1 * (depth_m - 0.0035);
        let (mut worst_mm, mut seen) = (0.0_f64, Vec::new());
        for centre_mm in centres_mm.step_by(2) {
            let centre_m = mm_to_m(f64::from(centre_mm));
            let height_m = |v: f64| -depth_m * (1.0 - (v - centre_m).abs() / half_width_m).max(0.0);
            let img = render_synthetic_profile_image(&assumed, &cam, height_m, &[]);
            let out = LaserSeamTracker::new(LaserSeamTrackerConfig::default())
                .extract(&img, &assumed, &cam, Some(&ALONG_X))
                .unwrap();
            let Some(obs) = out.observation else { continue };
            seen.push(centre_mm);
            for (place, z_m) in [
                (obs.lit_point_world_m, -depth_m),
                (obs.surface_point_world_m, 0.0),
            ] {
                worst_mm = worst_mm.max(m_to_mm((place[1] - centre_m).hypot(place[2] - z_m)));
            }
        }
        (worst_mm, seen)
    }

    /// `height_m` with a piece of 3 mm around `at_m` that spatter shows `off_m` higher.
    fn with_spatter(height_m: f64, v_m: f64, at_m: f64, off_m: f64) -> f64 {
        if (v_m - at_m).abs() < 0.0015 {
            height_m + off_m
        } else {
            height_m
        }
    }

    #[test]
    fn a_dip_from_spatter_is_not_the_groove() {
        // A groove 24 mm deep and 56 mm wide. A dip in the surface beside it or in a flank looks like
        // a small groove in a plane.
        let assumed = test_calibration();
        let cam = camera_over_the_seam(0.0);
        let (mut seen, mut all, mut wrong) = (0, 0, Vec::new());
        for at_mm in (-52..=52).step_by(2).filter(|at: &i32| at.abs() > 4) {
            for dip_mm in [1.5, 2.0, 3.0] {
                // Spatter on the surface too, and a panel that leans to the side by 5.7 degrees.
                let height_m = |v: f64| {
                    let groove = 0.1 * v - 0.024 * (1.0 - v.abs() / 0.028).max(0.0);
                    let flank =
                        with_spatter(groove, v, mm_to_m(f64::from(at_mm)), -mm_to_m(dip_mm));
                    with_spatter(flank, v, 0.032, 0.004)
                };
                let img = render_synthetic_profile_image(&assumed, &cam, height_m, &[]);
                let out = LaserSeamTracker::new(LaserSeamTrackerConfig::default())
                    .extract(&img, &assumed, &cam, Some(&ALONG_X))
                    .unwrap();
                all += 1;
                let Some(obs) = out.observation else { continue };
                seen += 1;
                let [_, y, z] = obs.lit_point_world_m;
                let off_mm = m_to_mm(y.hypot(z + 0.024));
                if off_mm > 0.6 {
                    wrong.push((at_mm, dip_mm, off_mm));
                }
            }
        }
        assert!(wrong.is_empty(), "place, dip, error (mm): {wrong:.1?}");
        assert!(
            10 * seen >= 9 * all,
            "{seen} of {all} profiles give the groove"
        );
    }

    #[test]
    fn a_narrow_notch_from_spatter_is_not_a_groove() {
        // A panel without a groove in the laser line. Spatter leaves notches of 2 to 5 mm.
        let assumed = test_calibration();
        let cam = camera_over_the_seam(0.0);
        for (at_mm, width_mm, depth_mm) in [
            (0.0, 2.0, 2.0),
            (-12.0, 3.0, 2.5),
            (20.0, 4.0, 2.0),
            (8.0, 5.0, 3.0),
        ] {
            let height_m = |v: f64| {
                if (m_to_mm(v) - at_mm).abs() < 0.5 * width_mm {
                    -mm_to_m(depth_mm)
                } else {
                    0.0
                }
            };
            let img = render_synthetic_profile_image(&assumed, &cam, height_m, &[]);
            let out = LaserSeamTracker::new(LaserSeamTrackerConfig::default())
                .extract(&img, &assumed, &cam, Some(&ALONG_X))
                .unwrap();
            let point = out.observation.map(|o| o.lit_point_world_m);
            assert_eq!(point, None, "{width_mm} mm wide, {depth_mm} mm deep");
            assert_eq!(out.groove_cut, Some(GrooveCut::NoFlanks));
        }
    }

    #[test]
    fn a_raised_plate_beside_a_groove_does_not_hide_it() {
        // A groove 8 mm deep and 20 mm wide. The plate starts 10 mm beside its edge.
        let assumed = test_calibration();
        let cam = camera_over_the_seam(0.0);
        for (sign, plate_m) in [(1.0, 0.002), (1.0, 0.01), (-1.0, 0.01)] {
            let height_m = |v: f64| {
                let groove = -0.008 * (1.0 - v.abs() / 0.01).max(0.0);
                if sign * v > 0.02 { plate_m } else { groove }
            };
            let img = render_synthetic_profile_image(&assumed, &cam, height_m, &[]);
            let out = LaserSeamTracker::new(LaserSeamTrackerConfig::default())
                .extract(&img, &assumed, &cam, Some(&ALONG_X))
                .unwrap();
            let [_, y, z] = out.observation.expect("a groove").lit_point_world_m;
            let off_mm = m_to_mm(y.hypot(z + 0.008));
            assert!(off_mm < 0.3, "plate {plate_m} m: {off_mm:.2} mm");
        }
    }

    /// The error of the point of the seam (mm) for grooves with a plate beside them, and how many
    /// profiles gave no point. A plate starts `gap` beside the edge of the groove, over a bevel of
    /// 0.8 mm, and is higher or lower than the surface on the other side.
    fn grooves_beside_a_plate(
        plates_mm: &[f64],
        gaps_mm: &[f64],
        turns_deg: &[f64],
        noise_dn: f64,
    ) -> (Vec<(String, f64)>, usize) {
        let assumed = test_calibration();
        let (mut errors, mut none) = (Vec::new(), 0);
        let mut rng = vg_core::DeterministicRng::new(7);
        for &turn_deg in turns_deg {
            let cam = camera_over_the_seam(turn_deg);
            for depth_mm in [3.5, 5.0, 8.0, 12.0] {
                let half_width_mm = 5.5 + 1.1 * (depth_mm - 3.5);
                for (&plate_mm, &gap_mm, side) in plates_mm
                    .iter()
                    .flat_map(|p| gaps_mm.iter().map(move |g| (p, g)))
                    .flat_map(|(p, g)| [(p, g, 1.0), (p, g, -1.0)])
                {
                    let height_m = |v: f64| {
                        let v_mm = m_to_mm(v);
                        let groove = -depth_mm * (1.0 - v_mm.abs() / half_width_mm).max(0.0);
                        let onto = (side * v_mm - half_width_mm - gap_mm) / 0.8;
                        mm_to_m(groove + plate_mm * onto.clamp(0.0, 1.0))
                    };
                    let clean = render_synthetic_profile_image(&assumed, &cam, height_m, &[]);
                    let noisy = clean.data().iter().map(|&dn| {
                        (f64::from(dn) + rng.normal(0.0, noise_dn))
                            .round()
                            .clamp(0.0, 255.0) as u8
                    });
                    let img =
                        Image::from_vec(clean.width(), clean.height(), noisy.collect()).unwrap();
                    let out = LaserSeamTracker::new(LaserSeamTrackerConfig::default())
                        .extract(&img, &assumed, &cam, Some(&ALONG_X))
                        .unwrap();
                    let Some(seam) = out.observation.and_then(|o| o.seam) else {
                        none += 1;
                        continue;
                    };
                    let [_, y, z] = seam.point_world_m;
                    let case = format!(
                        "depth {depth_mm}, plate {plate_mm}, gap {gap_mm}, side {side}, \
                         turn {turn_deg}"
                    );
                    errors.push((case, m_to_mm(y.hypot(z))));
                }
            }
        }
        (errors, none)
    }

    /// Every point is right, or half of a step of 2 mm away at most, as the middle of two surfaces is.
    fn assert_right_or_none(plates_mm: &[f64], gaps_mm: &[f64], turns_deg: &[f64]) {
        for (noise_dn, limit_mm) in [(0.0, 0.6), (25.0, 1.25)] {
            let (mut errors, none) =
                grooves_beside_a_plate(plates_mm, gaps_mm, turns_deg, noise_dn);
            errors.sort_by(|a, b| b.1.total_cmp(&a.1));
            let above = |mm: f64| errors.iter().filter(|(_, off)| *off > mm).count();
            println!(
                "noise {noise_dn} DN: {} points, {none} profiles without, {} points more than 0.6 mm \
                 and {} more than 1 mm off, worst {:?}",
                errors.len(),
                above(0.6),
                above(1.0),
                errors.first()
            );
            assert!(above(limit_mm) == 0, "worst (mm): {:?}", errors.first());
            assert!(!errors.is_empty(), "no point at all");
        }
    }

    #[test]
    fn a_plate_close_to_a_groove_gives_the_right_point_or_none() {
        assert_right_or_none(&[2.0, 3.0, -2.0], &[0.0, 3.0, 8.0], &[4.0]);
    }

    /// The surface line then lies on the plates. The point would be as wrong in height as they are
    /// high. It still is where the strip between groove and plate is about as wide as the plate is
    /// high, because the line of the flank then reaches the edge of the plate.
    #[test]
    fn two_raised_plates_beside_a_groove_give_no_wrong_point() {
        let assumed = test_calibration();
        let cam = camera_over_the_seam(0.0);
        let mut wrong = Vec::new();
        for depth_mm in [3.5, 8.0, 12.0] {
            let half_width_mm = 5.5 + 1.1 * (depth_mm - 3.5);
            for plate_mm in [0.0, 2.0, 3.0, 5.0] {
                for gaps_mm in [[8.0, 12.0], [12.0, 8.0], [12.0, 12.0]] {
                    let height_m = |v: f64| {
                        let v_mm = m_to_mm(v);
                        let groove = -depth_mm * (1.0 - v_mm.abs() / half_width_mm).max(0.0);
                        let gap_mm = gaps_mm[usize::from(v > 0.0)];
                        let onto = (v_mm.abs() - half_width_mm - gap_mm) / 0.8;
                        mm_to_m(groove + plate_mm * onto.clamp(0.0, 1.0))
                    };
                    let img = render_synthetic_profile_image(&assumed, &cam, height_m, &[]);
                    let out = LaserSeamTracker::new(LaserSeamTrackerConfig::default())
                        .extract(&img, &assumed, &cam, Some(&ALONG_X))
                        .unwrap();
                    let seam = out.observation.and_then(|o| o.seam);
                    assert!(
                        plate_mm > 0.0 || seam.is_some(),
                        "depth {depth_mm}, no plate"
                    );
                    let off_mm = seam.map_or(0.0, |p| {
                        let [_, y, z] = p.point_world_m;
                        m_to_mm(y.hypot(z))
                    });
                    if off_mm > 0.6 {
                        wrong.push((depth_mm, plate_mm, gaps_mm, off_mm));
                    }
                }
            }
        }
        assert!(
            wrong.is_empty(),
            "depth, plate, gaps, error (mm): {wrong:.1?}"
        );
    }

    #[test]
    #[ignore = "3,840 images; use --release"]
    fn plates_of_every_height_and_place_give_the_right_point_or_none() {
        let gaps_mm = [
            0.0, 1.0, 2.0, 3.0, 4.0, 6.0, 8.0, 9.0, 10.0, 11.0, 12.0, 15.0,
        ];
        assert_right_or_none(
            &[1.0, 1.5, 2.0, 2.5, 3.0, 5.0, 10.0, -1.0, -2.0, -3.0],
            &gaps_mm,
            &[0.0, 4.0],
        );
    }

    #[test]
    fn spatter_beside_a_lap_joint_does_not_change_the_step() {
        let assumed = test_calibration();
        let cam = camera_over_the_seam(0.0);
        for (left_m, right_m) in [
            (0.004, -0.0035),
            (-0.004, 0.0),
            (0.0, 0.005),
            (0.004, 0.004),
        ] {
            let height_m = |v: f64| {
                let step = with_spatter(LAP(v), v, -0.04, left_m);
                with_spatter(step, v, 0.05, right_m)
            };
            let img = render_synthetic_profile_image(&assumed, &cam, height_m, &[]);
            let obs = LaserSeamTracker::new(LaserSeamTrackerConfig {
                joint_kind: LaserJointKind::LapStep,
                ..LaserSeamTrackerConfig::default()
            })
            .extract(&img, &assumed, &cam, None)
            .unwrap()
            .observation
            .expect("the joint");
            let [_, y, z] = obs.lit_point_world_m.map(m_to_mm);
            let step_mm = obs.groove_width_mm;
            assert!(
                y.abs() < 0.3 && z.abs() < 0.15 && (step_mm - 4.0).abs() < 0.15,
                "{left_m} m, {right_m} m: step of {step_mm:.2} mm at {y:.2} mm, {z:.2} mm high"
            );
        }
    }

    #[test]
    fn noise_in_the_image_hardly_moves_the_bottom_of_a_groove() {
        // Noise of 25 DN moves a point of the stripe by about 0.35 px, 0.24 mm on the surface.
        let assumed = test_calibration();
        let cam = camera_over_the_seam(0.0);
        for (depth_m, limit_mm) in [(0.0035, 0.22), (0.008, 0.2), (0.016, 0.2)] {
            let half_width_m = 0.0055 + 1.1 * (depth_m - 0.0035);
            let height_m = |v: f64| -depth_m * (1.0 - v.abs() / half_width_m).max(0.0);
            let clean = render_synthetic_profile_image(&assumed, &cam, height_m, &[]);
            let (mut squares, mut seen) = (0.0, 0);
            for seed in 0..40 {
                let mut rng = vg_core::DeterministicRng::new(seed);
                let noisy = clean.data().iter().map(|&dn| {
                    (f64::from(dn) + rng.normal(0.0, 25.0))
                        .round()
                        .clamp(0.0, 255.0) as u8
                });
                let img = Image::from_vec(clean.width(), clean.height(), noisy.collect()).unwrap();
                let out = LaserSeamTracker::new(LaserSeamTrackerConfig::default())
                    .extract(&img, &assumed, &cam, None)
                    .unwrap();
                let Some(obs) = out.observation else { continue };
                seen += 1;
                squares += m_to_mm(obs.lit_point_world_m[1]).powi(2);
            }
            let rms_mm = (squares / f64::from(seen)).sqrt();
            println!("{depth_m} m deep: {rms_mm:.3} mm to the side, {seen} of 40 seen");
            assert!(seen >= 36, "{depth_m} m deep: {seen} of 40 seen");
            assert!(
                rms_mm < limit_mm,
                "{depth_m} m deep: {rms_mm:.3} mm to the side"
            );
        }
    }

    #[test]
    fn a_groove_that_the_line_cuts_says_so() {
        let assumed = test_calibration();
        let cam = camera_over_the_seam(0.0);
        // Centre and half width of a groove 16 mm deep, under a line from -60 to 60 mm.
        for (centre_m, half_width_m, cut) in [
            (0.0, 0.02, None),
            (0.055, 0.02, Some(GrooveCut::AtOneEnd)),
            (-0.055, 0.02, Some(GrooveCut::AtOneEnd)),
            (0.0, 0.08, Some(GrooveCut::AtBothEnds)),
        ] {
            let height_m = |v: f64| -0.016 * (1.0 - (v - centre_m).abs() / half_width_m).max(0.0);
            let img = render_synthetic_profile_image(&assumed, &cam, height_m, &[]);
            let out = LaserSeamTracker::new(LaserSeamTrackerConfig::default())
                .extract(&img, &assumed, &cam, Some(&ALONG_X))
                .unwrap();
            assert_eq!(out.groove_cut, cut, "{centre_m} m, {half_width_m} m");
            assert_eq!(out.observation.is_some(), cut.is_none());
        }
    }

    #[test]
    fn a_groove_at_the_end_of_the_line_is_measured_right_or_not_at_all() {
        for depth_mm in [3.5, 8.0, 12.0, 16.0] {
            let (worst_mm, seen) = grooves_along_the_line(mm_to_m(depth_mm), -60..=60);
            assert!(
                worst_mm < 0.5,
                "{depth_mm} mm deep: {worst_mm:.2} mm off, seen at {seen:?} mm"
            );
            // The middle of the line shows even the widest of these with 30 mm of surface beside it.
            for centre_mm in [-10, 0, 10] {
                assert!(seen.contains(&centre_mm), "{depth_mm} mm deep: {seen:?}");
            }
        }
    }

    #[test]
    fn a_turned_tool_measures_every_joint_on_the_seam_in_the_image() {
        // Relative to a tool that is not turned, without noise. A lap joint at +15 degrees folds the
        // stripe back by one image row, where one point hides the other.
        let assumed = test_calibration();
        let side_mm = |joint_kind, height_m: fn(f64) -> f64, turn_deg: f64| {
            let mut tracker = LaserSeamTracker::new(LaserSeamTrackerConfig {
                joint_kind,
                ..LaserSeamTrackerConfig::default()
            });
            let cam = camera_over_the_seam(turn_deg);
            let img = render_synthetic_profile_image(&assumed, &cam, height_m, &[]);
            let out = tracker
                .extract(&img, &assumed, &cam, Some(&ALONG_X))
                .expect("a laser plane");
            let seam = out.observation.and_then(|o| o.seam);
            m_to_mm(seam.expect("a seam point").point_world_m[1])
        };
        let mut wrong = String::new();
        for (kind, height_m, turns_deg) in [
            (
                LaserJointKind::VGroove,
                GROOVE,
                &[-15.0, -6.0, 6.0, 15.0][..],
            ),
            (LaserJointKind::LapStep, LAP, &[-6.0, 6.0]),
            (
                LaserJointKind::FilletCorner,
                FILLET,
                &[-15.0, -6.0, 6.0, 15.0],
            ),
        ] {
            let straight_mm = side_mm(kind, height_m, 0.0);
            for &turn_deg in turns_deg {
                let moved_mm = side_mm(kind, height_m, turn_deg) - straight_mm;
                if moved_mm.abs() > 0.1 {
                    wrong += &format!("{kind:?} at {turn_deg} degrees: {moved_mm:.2} mm\n");
                }
            }
        }
        assert!(wrong.is_empty(), "moves to the side:\n{wrong}");
    }

    #[test]
    fn overhead_localization_and_watchdog_detect_shift_and_stripe_residual() {
        let assumed = test_calibration();
        let ext = &assumed.inner().external;
        let w = ext.resolution[0] as usize;
        let h = ext.resolution[1] as usize;
        let mut fb = vec![42u8; w * h];
        let calib_ext = CalibrationBridge::to_calib_camera(&ext.params).unwrap();
        let cam_se3_world = ext.parent_se3_camera.inverse();

        // Draw shifted/rotated rectangle panel (280x130 mm) centered at (0.50, -0.05) yaw 15 deg.
        let panel_rot = Rotation3::from_euler_angles(0.0, 0.0, 15.0_f64.to_radians());
        let panel_center = Vector3::new(0.50, -0.05, 0.015);
        for y in 0..h {
            for x in 0..w {
                // Simple backproject to z=0.015 plane to test inside panel box.
                let ray = calib_ext.backproject_pixel(&nalgebra::Point2::new(x as f64, y as f64));
                let ray_w = ext.parent_se3_camera.rotation * ray.direction;
                let t = (0.015 - ext.parent_se3_camera.translation.vector.z) / ray_w.z;
                let pw = ext.parent_se3_camera.translation.vector + ray_w * t;
                let local = panel_rot.inverse() * (pw - panel_center);
                if local.x.abs() <= 0.14 && local.y.abs() <= 0.065 {
                    fb[y * w + x] = 140;
                }
            }
        }
        // Draw bright overhead stripe along X=0 in panel local frame rotated.
        let mut profile_true = Vec::new();
        let mut profile_bad = Vec::new();
        for i in 0..40 {
            let v = -0.05 + 0.10 * (i as f64 / 39.0);
            let pw = panel_center + panel_rot * Vector3::new(0.0, v, 0.0);
            profile_true.push([pw.x, pw.y, pw.z]);
            profile_bad.push([pw.x + 0.010, pw.y + 0.008, pw.z]);
            let pc = cam_se3_world * Point3::from(pw);
            if let Some(px) = calib_ext.project_point(&pc) {
                let cx = px.x.round() as usize;
                let cy = px.y.round() as usize;
                if cx < w && cy < h {
                    fb[cy * w + cx] = 248;
                }
            }
        }
        let ov_img = Image::from_vec(w, h, fb).unwrap();
        let prior = localize_surface_from_overhead(&ov_img, &assumed, 0.015)
            .unwrap()
            .expect("overhead prior");
        assert!(prior.panel_length_m > 0.24 && prior.panel_length_m < 0.32);
        let t_true = panel_rot * Vector3::x();
        let t_est = Vector3::from_row_slice(&prior.tangent_world);
        assert!(t_true.dot(&t_est).abs() > 0.96);

        let good_w =
            check_overhead_stripe_consistency(&ov_img, &assumed, &profile_true, 3.0).unwrap();
        assert!(!good_w.fault && good_w.residual_px < 1.5);

        let bad_w =
            check_overhead_stripe_consistency(&ov_img, &assumed, &profile_bad, 3.0).unwrap();
        assert!(bad_w.fault && bad_w.residual_px > 5.0);

        // No stripe in view is missing evidence, not a healthy reading.
        let dark = Image::from_vec(w, h, vec![42u8; w * h]).unwrap();
        let none = check_overhead_stripe_consistency(&dark, &assumed, &profile_bad, 3.0).unwrap();
        assert!(!none.evaluated && !none.fault);
        assert!(good_w.evaluated && bad_w.evaluated);
    }

    /// Overhead image with a panel of brightness `panel_dn` and, if asked, a stripe along the
    /// panel's Y axis, plus the wrist profile of that stripe displaced by `error_x_m`.
    fn overhead_scene(
        assumed: &AssumedCalibration,
        panel_dn: u8,
        stripe: bool,
        error_x_m: f64,
    ) -> (Image<u8>, Vec<[f64; 3]>) {
        let ext = &assumed.inner().external;
        let [w, h] = ext.resolution.map(|n| n as usize);
        let cam = CalibrationBridge::to_calib_camera(&ext.params).unwrap();
        let mut fb = vec![42u8; w * h];
        for y in 0..h {
            for x in 0..w {
                let ray = cam.backproject_pixel(&nalgebra::Point2::new(x as f64, y as f64));
                let dir = ext.parent_se3_camera.rotation * ray.direction;
                let from = ext.parent_se3_camera.translation.vector;
                let p = from + dir * ((0.015 - from.z) / dir.z);
                let (dx, dy) = (p.x - 0.50, p.y + 0.05);
                if dx.abs() <= 0.14 && dy.abs() <= 0.065 {
                    // 4 mm wide, about 5 pixels.
                    let on_stripe = stripe && dx.abs() <= 0.002 && dy.abs() <= 0.055;
                    fb[y * w + x] = if on_stripe { 248 } else { panel_dn };
                }
            }
        }
        let profile = (0..40)
            .map(|i| [0.50 + error_x_m, -0.10 + 0.10 * f64::from(i) / 39.0, 0.015])
            .collect();
        (Image::from_vec(w, h, fb).unwrap(), profile)
    }

    #[test]
    fn a_bright_panel_under_the_stripe_is_not_evidence_of_a_good_calibration() {
        let assumed = test_calibration();
        for error_x_m in [0.0, 0.03] {
            let (img, profile) = overhead_scene(&assumed, 230, true, error_x_m);
            let r = check_overhead_stripe_consistency(&img, &assumed, &profile, 3.0).unwrap();
            assert!(!r.evaluated && !r.fault, "error {error_x_m} m: {r:?}");
        }
    }

    #[test]
    fn the_stripe_residual_is_the_distance_across_the_stripe() {
        let assumed = test_calibration();
        let read = |error_x_m| {
            let (img, profile) = overhead_scene(&assumed, 140, true, error_x_m);
            check_overhead_stripe_consistency(&img, &assumed, &profile, 3.0).unwrap()
        };
        let good = read(0.0);
        assert!(
            good.evaluated && !good.fault && good.residual_px < 1.0,
            "{good:?}"
        );
        // A large error is a fault, not a stripe that was not found.
        let bad = read(0.06);
        assert!(
            bad.evaluated && bad.fault && bad.residual_px > 15.0,
            "{bad:?}"
        );
    }

    #[test]
    fn a_cell_without_a_laser_plane_gives_an_error_and_no_measurement() {
        let with_plane = test_calibration();
        let cam_pose = Isometry3::from_parts(
            Translation3::new(0.45, 0.0, 0.35),
            UnitQuaternion::from_axis_angle(&Vector3::x_axis(), std::f64::consts::PI),
        );
        let step = |v: f64| if v < 0.0 { 0.0 } else { 0.004 };
        let image = render_synthetic_profile_image(&with_plane, &cam_pose, step, &[]);
        let mut set = with_plane.inner().clone();
        set.laser_plane = None;
        let err = LaserSeamTracker::new(LaserSeamTrackerConfig::default())
            .extract(&image, &AssumedCalibration::new(set), &cam_pose, None)
            .expect_err("no plane, no measurement");
        assert!(
            err.to_string().contains("no calibrated laser plane"),
            "{err}"
        );
    }
}
