//! Calibrated 3D laser-stripe extraction, multi-joint Darboux surface-seam frame estimation (E5),
//! overhead surface localization, and cross-sensor calibration consistency checking.

use std::collections::VecDeque;

use nalgebra::{Isometry3, Point3, Vector2, Vector3};
use serde::{Deserialize, Serialize};
use vg_core::frames::{m_to_mm, mm_to_m};
use vg_core::{
    AssumedCalibration, CalibrationBridge, CalibrationUncertainty, LaserJointKind,
    LocalSurfaceSeamObservation, ObservationStatus, OverlayPoint2D, OverlayPolyline2D,
    OverlaySnapshot2D,
};
use vision_metrology::Image;
use vision_metrology::laser::{LaserExtractConfig, LaserExtractTuning, LaserExtractor, ScanAxis};
use vision_metrology::metric::{
    LaserProfileConfig, LaserProfilePoint, LaserProfileReject, Plane3, laser_line_to_profile,
    pixel_to_plane,
};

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
    /// EMA smoothing weight `alpha` in `(0, 1]` applied to estimated outward surface normal.
    pub normal_ema_alpha: f64,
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
            normal_ema_alpha: 0.45,
            joint_kind: LaserJointKind::default(),
            max_profile_jump_m: default_max_profile_jump_m(),
            min_seam_prominence_m: default_min_seam_prominence_m(),
        }
    }
}

/// How far the camera may turn before its heading at an earlier image no longer stands for the direction
/// of travel (rad, 5 degrees). Only until the tracker has seen enough of the seam to measure it.
const MAX_OLD_HEADING_RAD: f64 = 0.087;

/// Stateful 3D laser-stripe surface & seam tracker maintaining camera-facing,
/// sign-continuous surface normals and multi-frame travel tangents.
///
/// Until the points of the seam span 14 mm, the tangent is the heading of the camera: its +x axis. It is
/// smoothed from image to image, but taken anew when the camera has turned by more than 5 degrees from it.
/// This holds for every run, with and without a start of the seam.
#[derive(Clone, Debug)]
pub struct LaserSeamTracker {
    cfg: LaserSeamTrackerConfig,
    extractor: LaserExtractor,
    prev_normal_world: Option<Vector3<f64>>,
    prev_tangent_world: Option<Vector3<f64>>,
    /// The tangent comes from points of the seam, and no longer from the heading of the camera.
    tangent_is_measured: bool,
    seam_history: VecDeque<Vector3<f64>>,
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
    /// Pixel-space 2D overlay (`"laser_stripe"` + seam marker); `None` for a profile sensor.
    pub overlay: Option<OverlaySnapshot2D>,
    /// Number of scan samples rejected due to grazing incidence.
    pub grazing_rejected: usize,
    /// Why there is no observation; `None` if there is one.
    pub loss: Option<String>,
}

impl LaserTrackOutcome {
    fn lost(loss: String, overlay: Option<OverlaySnapshot2D>, grazing_rejected: usize) -> Self {
        Self {
            status: ObservationStatus::Lost,
            quality: 0.0,
            observation: None,
            overlay,
            grazing_rejected,
            loss: Some(loss),
        }
    }
}

/// How a measured laser line lies, and what is known of its points beside their place.
struct LineFrame<'a> {
    world_se3_cam: &'a Isometry3<f64>,
    /// Normal of the light sheet in the camera frame, if the joint needs it.
    sheet_normal_cam: Option<[f64; 3]>,
    /// Direction of travel in the world.
    travel_hint_world: [f64; 3],
    uncertainty: &'a CalibrationUncertainty,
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

/// The line of a profile sensor is interrupted where two neighbours are further apart than this many of
/// its usual steps. In an image it is the same number of rows.
const MAX_GAP_STEPS: f64 = 3.5;
/// Smallest distance of two neighbours that counts as an interruption (m). In a dense profile the noise
/// alone takes neighbours several steps apart.
const MIN_GAP_M: f64 = 5e-4;

/// Fewest points of a run that is not taken for spatter beside the line.
const MIN_RUN_POINTS: usize = 16;

/// Indices of the points of a laser line that are no spatter: those of long runs, and close to the
/// median of their neighbours. `breaks(i)` says whether the line is interrupted between the points
/// `i - 1` and `i`.
fn without_spatter(
    pts: &[Vector3<f64>],
    breaks: impl Fn(usize) -> bool,
    max_jump_m: f64,
    min_keep: usize,
) -> Vec<usize> {
    let n = pts.len();
    if n < 7 {
        return (0..n).collect();
    }

    // 1. Discard short disconnected islands caused by off-stripe spatter blobs when enough
    //    main-stripe points exist.
    let mut kept: Vec<usize> = (0..n).collect();
    if n >= min_keep {
        let mut runs: Vec<(usize, usize)> = Vec::new();
        let mut run_start = 0usize;
        for i in 1..n {
            if breaks(i) {
                runs.push((run_start, i));
                run_start = i;
            }
        }
        runs.push((run_start, n));
        runs.retain(|(a, b)| b - a >= MIN_RUN_POINTS);
        if runs.iter().map(|(a, b)| b - a).sum::<usize>() >= min_keep {
            kept = runs.into_iter().flat_map(|(a, b)| a..b).collect();
        }
    }

    if max_jump_m <= 0.0 || kept.len() < 15 {
        return kept;
    }

    // 2. Local 15-point coordinate-wise 3D median filter to suppress residual wide spatter blobs.
    let m = kept.len();
    let mut xs = [0.0_f64; 15];
    let mut ys = [0.0_f64; 15];
    let mut zs = [0.0_f64; 15];
    let is_near = |i: usize| {
        let lo = i.saturating_sub(7);
        let hi = (i + 8).min(m);
        let len = hi - lo;
        for (k, j) in (lo..hi).enumerate() {
            let p = pts[kept[j]];
            (xs[k], ys[k], zs[k]) = (p.x, p.y, p.z);
        }
        let med = Vector3::new(
            upper_median_in_place(&mut xs[..len]),
            upper_median_in_place(&mut ys[..len]),
            upper_median_in_place(&mut zs[..len]),
        );
        (pts[kept[i]] - med).norm() <= max_jump_m
    };
    let near: Vec<bool> = (0..m).map(is_near).collect();
    kept.into_iter()
        .zip(near)
        .filter_map(|(i, near)| near.then_some(i))
        .collect()
}

struct SeamProfileFit {
    seam_pt: Vector3<f64>,
    /// Index of the point of the line nearest to the seam.
    seam_idx: usize,
    cross_dir: Vector3<f64>,
    norm_ref_dir: Vector3<f64>,
    groove_width_mm: f64,
    groove_area_mm2: f64,
}

struct LaserProfileProjection<'a> {
    pts_w: &'a [Vector3<f64>],
    e1: Vector3<f64>,
    e2: Vector3<f64>,
    p_left: Vector3<f64>,
    s_vals: &'a [f64],
    h_vals: &'a [f64],
}

/// Smallest part of the unit normal of the light sheet that points out of the plane of `e1` and
/// `e2`. Below it the sheet is within 6 degrees of perpendicular to `e2`, and a height error of
/// 0.1 mm moves the point by 1 mm.
const MIN_SHEET_ACROSS: f64 = 0.1;

/// Step along the light sheet, out of the plane of `e1` (across the seam) and `e2` (up), for each
/// metre of height. The sheet is inclined, so a low point of a joint is lit further along the
/// camera's x axis than a high one. That is along the seam only while the tool is not turned.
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

fn fit_v_groove_seam(
    proj: &LaserProfileProjection<'_>,
    min_prominence_m: f64,
) -> Option<SeamProfileFit> {
    let m = proj.pts_w.len();
    let flank_k = (m / 5).max(3);
    let h_left = proj.h_vals[..flank_k].iter().sum::<f64>() / flank_k as f64;
    let h_right = proj.h_vals[(m - flank_k)..].iter().sum::<f64>() / flank_k as f64;
    let s_left = proj.s_vals[..flank_k].iter().sum::<f64>() / flank_k as f64;
    let s_right = proj.s_vals[(m - flank_k)..].iter().sum::<f64>() / flank_k as f64;
    let s_span = (s_right - s_left).max(1e-6);

    let h_base = |s: f64| -> f64 { h_left + (h_right - h_left) * ((s - s_left) / s_span) };

    // Downward depression into the V-groove (opposite camera-facing e2).
    let mut deps = vec![0.0_f64; m];
    for i in 0..m {
        deps[i] = h_base(proj.s_vals[i]) - proj.h_vals[i];
    }

    let i_start = m / 5;
    let i_end = (4 * m) / 5;
    let mut best_idx = m / 2;
    let mut best_dep = f64::NEG_INFINITY;
    for (i, &d) in deps.iter().enumerate().take(i_end).skip(i_start) {
        if d > best_dep {
            best_dep = d;
            best_idx = i;
        }
    }

    if !best_dep.is_finite() || best_dep < min_prominence_m {
        return None;
    }

    let mut best_s = proj.s_vals[best_idx];
    if best_idx > i_start && best_idx + 1 < i_end {
        let y0 = deps[best_idx - 1];
        let y1 = deps[best_idx];
        let y2 = deps[best_idx + 1];
        let denom = y0 - 2.0 * y1 + y2;
        if denom.abs() > 1e-12 {
            let delta = (0.5 * (y0 - y2) / denom).clamp(-0.5, 0.5);
            let ds = if delta >= 0.0 {
                delta * (proj.s_vals[best_idx + 1] - proj.s_vals[best_idx])
            } else {
                delta * (proj.s_vals[best_idx] - proj.s_vals[best_idx - 1])
            };
            best_s += ds;
        }
    }

    let thresh = 0.25 * best_dep;
    let mut w_left = best_idx;
    while w_left > 0 && deps[w_left] >= thresh {
        w_left -= 1;
    }
    let mut w_right = best_idx;
    while w_right + 1 < m && deps[w_right] >= thresh {
        w_right += 1;
    }
    let groove_width_mm = m_to_mm((proj.s_vals[w_right] - proj.s_vals[w_left]).abs());
    let mut area_m2 = 0.0_f64;
    for k in w_left..w_right {
        let d0 = deps[k].max(0.0);
        let d1 = deps[k + 1].max(0.0);
        area_m2 += 0.5 * (d0 + d1) * (proj.s_vals[k + 1] - proj.s_vals[k]).abs();
    }

    let seam_pt = proj.p_left + proj.e1 * best_s + proj.e2 * h_base(best_s);
    Some(SeamProfileFit {
        seam_pt,
        seam_idx: best_idx,
        cross_dir: proj.e1,
        norm_ref_dir: proj.e2,
        groove_width_mm,
        groove_area_mm2: area_m2 * 1e6,
    })
}

fn fit_lap_step_seam(
    proj: &LaserProfileProjection<'_>,
    min_prominence_m: f64,
) -> Option<SeamProfileFit> {
    let m = proj.h_vals.len();
    let flank_k = (m / 5).max(4);
    let i_start = m / 5;
    let i_end = (4 * m) / 5;
    if i_end <= i_start + 1 || m < 2 * flank_k {
        return None;
    }

    // Estimate the shared plateau slope from both outer flanks (each demeaned independently so
    // the vertical step between sheets does not bias the sheet orientation).
    let mean_sh = |range: std::ops::Range<usize>| -> (f64, f64) {
        let n = range.len() as f64;
        let ms = proj.s_vals[range.clone()].iter().sum::<f64>() / n;
        let mh = proj.h_vals[range].iter().sum::<f64>() / n;
        (ms, mh)
    };
    let (ms_l, mh_l) = mean_sh(0..flank_k);
    let (ms_r, mh_r) = mean_sh((m - flank_k)..m);
    let mut num = 0.0_f64;
    let mut den = 0.0_f64;
    for i in 0..flank_k {
        let ds = proj.s_vals[i] - ms_l;
        num += ds * (proj.h_vals[i] - mh_l);
        den += ds * ds;
    }
    for i in (m - flank_k)..m {
        let ds = proj.s_vals[i] - ms_r;
        num += ds * (proj.h_vals[i] - mh_r);
        den += ds * ds;
    }
    let sheet_slope = if den > 1e-12 {
        (num / den).clamp(-1.0, 1.0)
    } else {
        0.0
    };
    let mut e1_sheet = (proj.e1 + proj.e2 * sheet_slope).normalize();
    let mut e2_sheet = (proj.e2 - proj.e1 * sheet_slope).normalize();
    if e2_sheet.dot(&proj.e2) < 0.0 {
        e2_sheet = -e2_sheet;
        e1_sheet = -e1_sheet;
    }
    let s_sheet: Vec<f64> = proj
        .pts_w
        .iter()
        .map(|p| (p - proj.p_left).dot(&e1_sheet))
        .collect();
    let h_sheet: Vec<f64> = proj
        .pts_w
        .iter()
        .map(|p| (p - proj.p_left).dot(&e2_sheet))
        .collect();

    let mut pref_h = vec![0.0_f64; m + 1];
    let mut pref_h2 = vec![0.0_f64; m + 1];
    for i in 0..m {
        pref_h[i + 1] = pref_h[i] + h_sheet[i];
        pref_h2[i + 1] = pref_h2[i] + h_sheet[i] * h_sheet[i];
    }
    let total_h = pref_h[m];
    let total_h2 = pref_h2[m];

    let mut best_k = m / 2;
    let mut best_sse = f64::INFINITY;
    let mut best_hl = 0.0_f64;
    let mut best_hr = 0.0_f64;
    for k in i_start..=i_end {
        let nl = k as f64;
        let nr = (m - k) as f64;
        let sl = pref_h[k];
        let sr = total_h - sl;
        let sse_l = pref_h2[k] - (sl * sl) / nl;
        let sse_r = (total_h2 - pref_h2[k]) - (sr * sr) / nr;
        let sse = sse_l + sse_r;
        if sse < best_sse {
            best_sse = sse;
            best_k = k;
            best_hl = sl / nl;
            best_hr = sr / nr;
        }
    }

    let step_height = (best_hr - best_hl).abs();
    if step_height < min_prominence_m {
        return None;
    }

    // Refine step transition coordinate around `best_k` via linear interpolation at mid-height.
    let h_mid = 0.5 * (best_hl + best_hr);
    let win_lo = best_k.saturating_sub(4);
    let win_hi = (best_k + 4).min(m - 1);
    let mut s_step = s_sheet[best_k.min(m - 1)];
    for k in win_lo..win_hi {
        let a = h_sheet[k] - h_mid;
        let b = h_sheet[k + 1] - h_mid;
        if a * b <= 0.0 && (h_sheet[k + 1] - h_sheet[k]).abs() > 1e-9 {
            let t = ((h_mid - h_sheet[k]) / (h_sheet[k + 1] - h_sheet[k])).clamp(0.0, 1.0);
            s_step = s_sheet[k] + t * (s_sheet[k + 1] - s_sheet[k]);
            break;
        }
    }

    // The step is a wall along the seam: its middle and its root have the same place across the seam,
    // turned tool or not, so the lean of the sheet does not enter.
    let h_root = best_hl.min(best_hr);
    let seam_pt = proj.p_left + e1_sheet * s_step + e2_sheet * h_root;
    let step_mm = m_to_mm(step_height);
    Some(SeamProfileFit {
        seam_pt,
        seam_idx: best_k.min(m - 1),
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

fn fit_fillet_corner_seam(
    proj: &LaserProfileProjection<'_>,
    lean: Vector3<f64>,
) -> Option<SeamProfileFit> {
    let &LaserProfileProjection {
        e1,
        e2,
        p_left,
        s_vals,
        h_vals,
        ..
    } = proj;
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

    let norm_ref_dir = (e1 * bis.x + e2 * bis.y).normalize();
    // Cross direction in laser plane perpendicular to bisector (`cross_2d = (bis.y, -bis.x)`).
    let cross_dir = (e1 * bis.y - e2 * bis.x).normalize();

    let seam_pt = p_left + e1 * s_int + (e2 + lean) * h_int;
    let half_rad = (180.0 - dihedral_deg).clamp(10.0, 120.0).to_radians() * 0.5;
    Some(SeamProfileFit {
        seam_pt,
        seam_idx: best_k.min(m - 1),
        cross_dir,
        norm_ref_dir,
        groove_width_mm: 8.0,
        groove_area_mm2: 0.5 * 8.0 * 8.0 * half_rad.tan(),
    })
}

impl LaserSeamTracker {
    /// Create a new tracker maintaining camera-facing surface normal continuity.
    #[must_use]
    pub fn new(cfg: LaserSeamTrackerConfig) -> Self {
        Self {
            cfg,
            extractor: LaserExtractor::new(),
            prev_normal_world: None,
            prev_tangent_world: None,
            tangent_is_measured: false,
            seam_history: VecDeque::with_capacity(40),
        }
    }

    /// Clear previous tangent/normal/seam history (used when transitioning from blind search to lock).
    pub fn reset_history(&mut self) {
        self.prev_normal_world = None;
        self.prev_tangent_world = None;
        self.tangent_is_measured = false;
        self.seam_history.clear();
    }

    /// Extract 2D subpixel laser stripe, lift via `laser_line_to_profile`, reject spatter outliers,
    /// detect joint seam, and estimate camera-facing Darboux frame `(t, n, b)` using **only**
    /// `AssumedCalibration`.
    ///
    /// # Errors
    /// Among others [`PerceptionError::MissingRole`](crate::PerceptionError::MissingRole) without a
    /// wrist camera or a laser plane.
    pub fn extract(
        &mut self,
        image: &Image<u8>,
        assumed: &AssumedCalibration,
        assumed_world_se3_cam_at_capture: &Isometry3<f64>,
        travel_hint_world: [f64; 3],
    ) -> Result<LaserTrackOutcome> {
        let w = image.width() as u32;
        let h = image.height();
        let eih = assumed.wrist_camera()?;
        let vm_cam = CalibrationBridge::to_vm_camera(&eih.params)?;
        let laser_plane = assumed.laser_plane()?;
        let vm_plane = CalibrationBridge::to_vm_laser_plane(laser_plane)?;
        let cam_se3_world_mm =
            CalibrationBridge::iso_m_to_vm_pose3_mm(&assumed_world_se3_cam_at_capture.inverse());

        let extract_cfg = LaserExtractConfig {
            axis: ScanAxis::Rows,
            min_score: self.cfg.min_score,
            min_width: self.cfg.min_width,
            max_width: self.cfg.max_width,
            tuning: LaserExtractTuning {
                // The search window. With the default of 8 px the extractor follows a reflection
                // beside the stripe and does not come back.
                max_jump_px: LaserExtractTuning::default().roi_half_width as f32,
                // Keeps rows without a stripe empty in a dark image, where noise makes many pairs of
                // edges of similar strength. Against spatter it does nothing.
                min_lead: 3.0,
                ..LaserExtractTuning::default()
            },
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
        } else if !line.points().is_empty() {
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

        // Without a grazing ray no point is valid, and the count says it.
        let loss = if grazing_rejected > 0 && grazing_frac > self.cfg.max_grazing_fraction {
            Some(format!(
                "the camera looks along the light sheet: {:.0} % of the laser line cannot be measured",
                100.0 * grazing_frac
            ))
        } else {
            self.too_few(valid_samples.len())
        };
        if let Some(loss) = loss {
            let overlay = Some(overlay);
            return Ok(LaserTrackOutcome::lost(loss, overlay, grazing_rejected));
        }

        let pts_w: Vec<Vector3<f64>> = valid_samples
            .iter()
            .map(|p| {
                Vector3::new(
                    mm_to_m(f64::from(p.point.x)),
                    mm_to_m(f64::from(p.point.y)),
                    mm_to_m(f64::from(p.point.z)),
                )
            })
            .collect();
        // Contiguous stripe runs (`|dy| <= 3.5 px`).
        let max_col_step = if self.cfg.joint_kind == LaserJointKind::LapStep {
            5.0
        } else {
            2.5
        };
        let breaks = |i: usize| {
            let p0 = valid_samples[i - 1].pixel;
            let p1 = valid_samples[i].pixel;
            (p1.y - p0.y).abs() > 3.5 || (p1.x - p0.x).abs() > max_col_step
        };
        let pixel_sigma_px = self.cfg.pixel_sigma_px;
        let point_error = |kept: &[usize]| {
            let sum: f64 = kept
                .iter()
                .map(|&i| f64::from(valid_samples[i].mm_per_px))
                .sum();
            let mean_mm_per_px = sum / kept.len() as f64;
            (mean_mm_per_px, mean_mm_per_px * pixel_sigma_px)
        };
        let frame = LineFrame {
            world_se3_cam: assumed_world_se3_cam_at_capture,
            sheet_normal_cam: Some(laser_plane.normal_cam),
            travel_hint_world,
            uncertainty: &assumed.inner().uncertainty,
        };
        let (mut seam, nearest) = match self.locate(&pts_w, breaks, point_error, &frame) {
            Ok(found) => found,
            Err(loss) => {
                let overlay = Some(overlay);
                return Ok(LaserTrackOutcome::lost(loss, overlay, grazing_rejected));
            }
        };
        seam.grazing_rejected = grazing_rejected;
        let seam_px = valid_samples[nearest].pixel;
        overlay.points.push(OverlayPoint2D {
            u: seam_px.x,
            v: seam_px.y,
            valid: true,
        });
        Ok(LaserTrackOutcome {
            status: ObservationStatus::Valid,
            quality: (seam.valid_points as f64 / (h as f64 * 0.65)).clamp(0.0, 1.0),
            observation: Some(seam),
            overlay: Some(overlay),
            grazing_rejected,
            loss: None,
        })
    }

    /// As [`Self::extract`] from the points of a profile sensor: `points_cam_m` in the frame of the wrist
    /// camera (m), one after the other along the line, each with the uncertainty `point_sigma_mm` (1σ).
    /// No image, lens or threshold for the stripe enters. The quality is the share of the points that
    /// are no spatter.
    ///
    /// # Errors
    /// [`PerceptionError::MissingRole`](crate::PerceptionError::MissingRole) for a fillet without a laser
    /// plane, whose normal says how the line leans.
    pub fn extract_from_profile(
        &mut self,
        points_cam_m: &[[f64; 3]],
        point_sigma_mm: f64,
        assumed: &AssumedCalibration,
        assumed_world_se3_cam_at_capture: &Isometry3<f64>,
        travel_hint_world: [f64; 3],
    ) -> Result<LaserTrackOutcome> {
        let sheet_normal_cam = match self.cfg.joint_kind {
            LaserJointKind::FilletCorner => Some(assumed.laser_plane()?.normal_cam),
            LaserJointKind::VGroove | LaserJointKind::LapStep => None,
        };
        if let Some(loss) = self.too_few(points_cam_m.len()) {
            return Ok(LaserTrackOutcome::lost(loss, None, 0));
        }
        let pts_w: Vec<Vector3<f64>> = points_cam_m
            .iter()
            .map(|p| (assumed_world_se3_cam_at_capture * Point3::from(*p)).coords)
            .collect();
        let step_m = |i: usize| (pts_w[i] - pts_w[i - 1]).norm();
        let mut steps_m: Vec<f64> = (1..pts_w.len()).map(step_m).collect();
        let max_step_m = (MAX_GAP_STEPS * upper_median_in_place(&mut steps_m)).max(MIN_GAP_M);
        let frame = LineFrame {
            world_se3_cam: assumed_world_se3_cam_at_capture,
            sheet_normal_cam,
            travel_hint_world,
            uncertainty: &assumed.inner().uncertainty,
        };
        let breaks = |i: usize| step_m(i) > max_step_m;
        let seam = match self.locate(&pts_w, breaks, |_| (0.0, point_sigma_mm), &frame) {
            Ok((seam, _)) => seam,
            Err(loss) => return Ok(LaserTrackOutcome::lost(loss, None, 0)),
        };
        Ok(LaserTrackOutcome {
            status: ObservationStatus::Valid,
            quality: seam.valid_points as f64 / pts_w.len() as f64,
            observation: Some(seam),
            overlay: None,
            grazing_rejected: 0,
            loss: None,
        })
    }

    /// The seam in the points `line_w` of a laser line (world, m), and the index of the point nearest to
    /// it. `breaks` is that of [`without_spatter`]. `point_error` gives, for the points that are kept, the
    /// millimetres per pixel (0 without pixels) and the uncertainty of one of them (1σ, mm).
    ///
    /// If the line does not show the joint, the error says why, and nothing is remembered.
    fn locate(
        &mut self,
        line_w: &[Vector3<f64>],
        breaks: impl Fn(usize) -> bool,
        point_error: impl FnOnce(&[usize]) -> (f64, f64),
        frame: &LineFrame<'_>,
    ) -> std::result::Result<(LocalSurfaceSeamObservation, usize), String> {
        let (max_jump_m, min_keep) = (self.cfg.max_profile_jump_m, self.cfg.min_valid_points);
        let kept = without_spatter(line_w, breaks, max_jump_m, min_keep);
        if let Some(loss) = self.too_few(kept.len()) {
            return Err(loss);
        }
        let pts_w: Vec<Vector3<f64>> = kept.iter().map(|&i| line_w[i]).collect();

        let m = pts_w.len();
        let flank_k = (m / 5).max(3);
        let p_left = pts_w[..flank_k].iter().sum::<Vector3<f64>>() / flank_k as f64;
        let p_right = pts_w[(m - flank_k)..].iter().sum::<Vector3<f64>>() / flank_k as f64;
        let chord = p_right - p_left;
        if chord.norm_squared() < 1e-10 {
            return Err("the ends of the laser line lie on one place".to_owned());
        }

        // Camera-facing outward direction (-Z_cam in world) determines intrinsic normal polarity.
        let cam_forward = frame.world_se3_cam.rotation * Vector3::z();
        let cam_toward = -cam_forward;
        let e1 = chord.normalize();
        let n_proj = cam_toward - e1 * cam_toward.dot(&e1);
        let e2 = if n_proj.norm_squared() > 1e-12 {
            n_proj.normalize()
        } else {
            cam_toward
        };
        let s_vals: Vec<f64> = pts_w.iter().map(|p| (p - p_left).dot(&e1)).collect();
        let h_vals: Vec<f64> = pts_w.iter().map(|p| (p - p_left).dot(&e2)).collect();

        let proj = LaserProfileProjection {
            pts_w: &pts_w,
            e1,
            e2,
            p_left,
            s_vals: &s_vals,
            h_vals: &h_vals,
        };
        let fit = match self.cfg.joint_kind {
            LaserJointKind::VGroove => fit_v_groove_seam(&proj, self.cfg.min_seam_prominence_m),
            LaserJointKind::LapStep => fit_lap_step_seam(&proj, self.cfg.min_seam_prominence_m),
            LaserJointKind::FilletCorner => frame.sheet_normal_cam.and_then(|normal_cam| {
                let sheet_normal = frame.world_se3_cam.rotation * Vector3::from(normal_cam);
                let lean = sheet_lean(&sheet_normal, &e1, &e2)?;
                fit_fillet_corner_seam(&proj, lean)
            }),
        };
        let Some(fit) = fit else {
            return Err(format!("the laser line shows no {:?}", self.cfg.joint_kind));
        };
        let seam_pt = fit.seam_pt;

        self.seam_history.push_back(seam_pt);
        if self.seam_history.len() > 40 {
            self.seam_history.pop_front();
        }
        let hint_t = Vector3::from(frame.travel_hint_world).normalize();
        let chord_t = self
            .seam_history
            .iter()
            .rfind(|prev| (seam_pt - *prev).norm() >= 0.014)
            .map(|prev| {
                let mut d = (seam_pt - *prev).normalize();
                if d.dot(&hint_t) < 0.0 {
                    d = -d;
                }
                d
            });
        self.tangent_is_measured |= chord_t.is_some();
        // Without a chord so far, the last tangent is the heading of the camera at an earlier image.
        if !self.tangent_is_measured
            && let Some(prev_t) = self.prev_tangent_world
            && prev_t.angle(&hint_t) > MAX_OLD_HEADING_RAD
        {
            self.prev_tangent_world = None;
        }
        let raw_t = chord_t.unwrap_or_else(|| self.prev_tangent_world.unwrap_or(hint_t));

        let tangent_world = if let Some(prev_t) = self.prev_tangent_world {
            (prev_t * (1.0 - self.cfg.normal_ema_alpha) + raw_t * self.cfg.normal_ema_alpha)
                .normalize()
        } else {
            raw_t
        };
        self.prev_tangent_world = Some(tangent_world);

        let mut raw_n = tangent_world.cross(&fit.cross_dir);
        if raw_n.norm_squared() < 1e-12 {
            raw_n = self.prev_normal_world.unwrap_or(fit.norm_ref_dir);
        } else {
            raw_n = raw_n.normalize();
        }
        // First orient against intrinsic camera-facing normal, then enforce temporal continuity.
        if raw_n.dot(&fit.norm_ref_dir) < 0.0 {
            raw_n = -raw_n;
        }
        if let Some(prev_n) = self.prev_normal_world
            && raw_n.dot(&prev_n) < 0.0
        {
            raw_n = -raw_n;
        }
        let raw_n_orth = (raw_n - tangent_world * raw_n.dot(&tangent_world)).normalize();
        let normal_world = if let Some(prev_n) = self.prev_normal_world {
            let blended = (prev_n * (1.0 - self.cfg.normal_ema_alpha)
                + raw_n_orth * self.cfg.normal_ema_alpha)
                .normalize();
            (blended - tangent_world * blended.dot(&tangent_world)).normalize()
        } else {
            raw_n_orth
        };
        self.prev_normal_world = Some(normal_world);
        let binormal_world = tangent_world.cross(&normal_world).normalize();

        let (mean_mm_per_px, sigma_meas_mm) = point_error(&kept);
        let unc = frame.uncertainty;
        // A hand-eye rotation error moves the seam point by its lever arm, the camera distance.
        let lever_mm = m_to_mm((seam_pt - frame.world_se3_cam.translation.vector).norm());
        let sigma_total_mm = sigma_meas_mm
            .hypot(unc.eih_pos_sigma_mm)
            .hypot(lever_mm * unc.eih_rot_sigma_deg.to_radians());
        let pos_sigma_mm = [sigma_total_mm, sigma_total_mm, sigma_total_mm * 1.25];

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

        let seam = LocalSurfaceSeamObservation {
            seam_point_world_m: [seam_pt.x, seam_pt.y, seam_pt.z],
            tangent_world: [tangent_world.x, tangent_world.y, tangent_world.z],
            normal_world: [normal_world.x, normal_world.y, normal_world.z],
            binormal_world: [binormal_world.x, binormal_world.y, binormal_world.z],
            mean_mm_per_px,
            valid_points: kept.len(),
            grazing_rejected: 0,
            pos_sigma_mm,
            profile_points_world_m,
            joint_kind: self.cfg.joint_kind,
            groove_area_mm2: fit.groove_area_mm2,
            groove_width_mm: fit.groove_width_mm,
            spatter_rejected: line_w.len() - kept.len(),
        };
        Ok((seam, kept[fit.seam_idx]))
    }

    /// The loss of a laser line with `n` usable points, if that is not enough.
    fn too_few(&self, n: usize) -> Option<String> {
        // The direction of the line needs two.
        let needed = self.cfg.min_valid_points.max(2);
        (n < needed)
            .then(|| format!("the laser line has {n} usable points, and {needed} are needed"))
    }
}

/// Truth-free overhead localization of a 3D panel workpiece from a single external grayscale
/// image using Otsu segmentation + PCA major axis in the assumed workplane.
///
/// # Errors
/// Among others [`PerceptionError::MissingRole`](crate::PerceptionError::MissingRole) without an external camera or a table.
pub fn localize_surface_from_overhead(
    image: &Image<u8>,
    assumed: &AssumedCalibration,
    nominal_panel_z_offset_m: f64,
) -> Result<Option<OverheadSeamPrior>> {
    let (ext, world_se3_table) = (assumed.external_camera()?, assumed.world_se3_table()?);
    let loops = otsu_boundary_loops(image, 70);
    let Some(best_loop) = largest_unclipped_outer(&loops, 200.0) else {
        return Ok(None);
    };

    let vm_cam = CalibrationBridge::to_vm_camera(&ext.params)?;
    let world_se3_panel =
        world_se3_table * Isometry3::translation(0.0, 0.0, nominal_panel_z_offset_m);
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
/// (projected through `assumed.external_camera`) against the laser stripe observed by the overhead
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
///
/// # Errors
/// Among others [`PerceptionError::MissingRole`](crate::PerceptionError::MissingRole) without an external camera.
pub fn check_overhead_stripe_consistency(
    overhead_image: &Image<u8>,
    assumed: &AssumedCalibration,
    assumed_profile_world_m: &[[f64; 3]],
    threshold_px: f64,
) -> Result<CrossSensorWatchdogReading> {
    let ext = assumed.external_camera()?;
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
        AssumedCalibration::new(
            CalibrationSet::new("test-v1", CalibrationUncertainty::default())
                .with_wrist_camera(make_cam(
                    520.0,
                    eih_res,
                    Isometry3::translation(0.0, 0.0, 0.04),
                ))
                .with_external_camera(make_cam(950.0, ext_res, ext_pose))
                .with_laser_plane(LaserPlaneCalibration::default())
                .with_table(Isometry3::translation(0.45, 0.0, 0.0)),
        )
    }

    fn render_synthetic_profile_image(
        assumed: &AssumedCalibration,
        cam_pose: &Isometry3<f64>,
        height_fn: impl Fn(f64) -> f64,
        spatter: &[(usize, usize)],
    ) -> Image<u8> {
        let eih = assumed.wrist_camera().unwrap();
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
            .extract(&flat_img, &assumed, &cam_pose, [1.0, 0.0, 0.0])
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
            .extract(&lap_img, &assumed, &cam_pose, [1.0, 0.0, 0.0])
            .unwrap();
        let lap_obs = lap_out.observation.expect("valid lap");
        // The reported sigma carries the hand-eye rotation over the camera distance (0.35 m).
        let unc = assumed.inner().uncertainty;
        let lever_mm = 350.0 * unc.eih_rot_sigma_deg.to_radians();
        assert!(lever_mm > 0.0);
        assert!(lap_obs.pos_sigma_mm[0] >= 0.95 * unc.eih_pos_sigma_mm.hypot(lever_mm));
        assert!(lap_obs.seam_point_world_m[1].abs() < 0.002);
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
            .extract(&fillet_img, &assumed, &cam_pose, [1.0, 0.0, 0.0])
            .unwrap();
        let fillet_obs = fillet_out.observation.expect("valid fillet");
        assert!(fillet_obs.seam_point_world_m[1].abs() < 0.002);
        assert!(fillet_obs.normal_world[2] > 0.9);
    }

    /// Camera 350 mm above the plate, looking down, turned by `turn_deg` about the vertical against
    /// a seam along the world x axis.
    fn camera_over_the_seam(turn_deg: f64) -> Isometry3<f64> {
        let down = UnitQuaternion::from_axis_angle(&Vector3::x_axis(), std::f64::consts::PI);
        let turn = UnitQuaternion::from_axis_angle(&Vector3::z_axis(), turn_deg.to_radians());
        Isometry3::from_parts(Translation3::new(0.45, 0.0, 0.35), turn * down)
    }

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
        fit: impl Fn(&LaserProfileProjection<'_>, Vector3<f64>) -> Option<SeamProfileFit>,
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
        let flank = pts_w.len() / 5;
        let mean = |p: &[Vector3<f64>]| p.iter().sum::<Vector3<f64>>() / p.len() as f64;
        let p_left = mean(&pts_w[..flank]);
        let e1 = (mean(&pts_w[pts_w.len() - flank..]) - p_left).normalize();
        let toward = cam.rotation * -Vector3::z();
        let e2 = (toward - e1 * toward.dot(&e1)).normalize();
        let along = |axis: Vector3<f64>| -> Vec<f64> {
            pts_w.iter().map(|p| (p - p_left).dot(&axis)).collect()
        };
        let proj = LaserProfileProjection {
            pts_w: &pts_w,
            e1,
            e2,
            p_left,
            s_vals: &along(e1),
            h_vals: &along(e2),
        };
        let lean = sheet_lean(&normal, &e1, &e2).expect("an inclined sheet");
        let seam = fit(&proj, lean).expect("a seam").seam_pt;
        [m_to_mm(seam.y), m_to_mm(seam.z)]
    }

    /// Largest distance (mm) from the seam over turns of the tool up to 15 degrees.
    fn worst_of_all_turns(
        pitches_deg: &[f64],
        height_m: fn(f64) -> f64,
        fit: impl Fn(&LaserProfileProjection<'_>, Vector3<f64>) -> Option<SeamProfileFit>,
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
    fn a_turned_tool_measures_the_fillet_on_the_seam() {
        let off_mm = worst_of_all_turns(&[-4.0, 0.0, 4.0], FILLET, fit_fillet_corner_seam);
        assert!(off_mm < 0.05, "{off_mm:.3} mm from the seam");
    }

    #[test]
    fn a_turned_tool_measures_the_lap_joint_on_the_seam_without_the_lean() {
        // The lean of the sheet must stay out of this fit: with it the point is 0.3 to 0.4 mm off
        // at 15 degrees.
        let off_mm = worst_of_all_turns(&[0.0], LAP, |proj, _| fit_lap_step_seam(proj, 0.0005));
        assert!(off_mm < 0.05, "{off_mm:.3} mm from the seam");
    }

    #[test]
    fn a_turned_tool_measures_fillet_and_lap_joint_on_the_seam_in_the_image() {
        // The first frame, relative to a tool that is not turned, without noise. A lap joint at +15
        // degrees folds the stripe back by one image row, where one point hides the other.
        let assumed = test_calibration();
        let side_mm = |joint_kind, height_m: fn(f64) -> f64, turn_deg: f64| {
            let mut tracker = LaserSeamTracker::new(LaserSeamTrackerConfig {
                joint_kind,
                ..LaserSeamTrackerConfig::default()
            });
            let cam = camera_over_the_seam(turn_deg);
            let img = render_synthetic_profile_image(&assumed, &cam, height_m, &[]);
            let hint = cam.rotation * Vector3::x();
            let out = tracker
                .extract(&img, &assumed, &cam, [hint.x, hint.y, hint.z])
                .expect("a laser plane");
            m_to_mm(out.observation.expect("a seam").seam_point_world_m[1])
        };
        let mut wrong = String::new();
        for (kind, height_m, turns_deg) in [
            (LaserJointKind::LapStep, LAP, &[-6.0, 6.0][..]),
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

    /// 1201 points of a profile sensor, 0.05 mm apart, in the frame of the camera (m).
    fn sensor_profile(cam: &Isometry3<f64>, height_m: fn(f64) -> f64) -> Vec<[f64; 3]> {
        let sheet = LaserPlaneCalibration::default();
        let normal = cam.rotation * Vector3::from(sheet.normal_cam);
        (-600..=600)
            .map(|i| {
                let y_m = 0.000_05 * f64::from(i);
                let p = Vector3::new(0.0, y_m, height_m(y_m));
                let gap_m = normal.dot(&(p - cam.translation.vector)) + sheet.offset_m;
                let p = Point3::from(p - Vector3::x() * (gap_m / normal.x));
                cam.inverse_transform_point(&p).coords.into()
            })
            .collect()
    }

    /// The points of a sensor give the seam of every joint, also with a blob of 15 points that lie 8 mm
    /// too high, and in the other order along the line. The uncertainty is that of the stated point and of
    /// the hand-eye calibration at the distance of the seam, and nothing of an image.
    #[test]
    fn the_points_of_a_profile_sensor_give_the_seam() {
        const GROOVE: fn(f64) -> f64 = |v| -0.0035 * (1.0 - v.abs() / 0.0055).max(0.0);
        let assumed = test_calibration();
        // The fit of the groove takes the tool as not turned against the seam.
        for (joint_kind, height_m, turn_deg) in [
            (LaserJointKind::VGroove, GROOVE, 0.0),
            (LaserJointKind::LapStep, LAP, 6.0),
            (LaserJointKind::FilletCorner, FILLET, 6.0),
        ] {
            let cam = camera_over_the_seam(turn_deg);
            let clean = sensor_profile(&cam, height_m);
            let mut with_blob = clean.clone();
            for p in &mut with_blob[250..265] {
                p[2] -= 0.008;
            }
            let mut reversed = clean.clone();
            reversed.reverse();
            for (points_m, rejected) in [(clean, 0), (with_blob, 15), (reversed, 0)] {
                let mut tracker = LaserSeamTracker::new(LaserSeamTrackerConfig {
                    joint_kind,
                    ..LaserSeamTrackerConfig::default()
                });
                let hint = [1.0, 0.0, 0.0];
                let found = tracker.extract_from_profile(&points_m, 0.03, &assumed, &cam, hint);
                let seam = found.unwrap().observation.expect("a seam");
                let [_, y, z] = seam.seam_point_world_m;
                let off_mm = m_to_mm(y.hypot(z));
                assert!(
                    off_mm < 0.05,
                    "{joint_kind:?}: {off_mm:.3} mm from the seam"
                );
                assert!(seam.normal_world[2] > 0.99, "{joint_kind:?}");
                assert_eq!(seam.spatter_rejected, rejected, "{joint_kind:?}");
                assert_eq!(seam.valid_points, 1201 - rejected);
                let unc = assumed.inner().uncertainty;
                let lever_mm = m_to_mm(
                    (Vector3::from(seam.seam_point_world_m) - cam.translation.vector).norm(),
                );
                let sigma_mm = 0.03_f64
                    .hypot(unc.eih_pos_sigma_mm)
                    .hypot(lever_mm * unc.eih_rot_sigma_deg.to_radians());
                assert!((seam.pos_sigma_mm[1] - sigma_mm).abs() < 1e-12);
            }
        }
    }

    #[test]
    fn overhead_localization_and_watchdog_detect_shift_and_stripe_residual() {
        let assumed = test_calibration();
        let ext = assumed.external_camera().unwrap();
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
        let ext = assumed.external_camera().unwrap();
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
            .extract(
                &image,
                &AssumedCalibration::new(set),
                &cam_pose,
                [1.0, 0.0, 0.0],
            )
            .expect_err("no plane, no measurement");
        assert!(
            err.to_string()
                .contains("the calibration has no laser plane"),
            "{err}"
        );
    }
}
