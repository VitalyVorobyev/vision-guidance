//! Exchangeable coarse region-prior providers separated from deterministic
//! subpixel metrology (`vision-metrology::measure::EdgeTracker`).
//!
//! A [`RegionPriorProvider`] takes an image and a [`TaskPrompt`] and returns a coarse
//! [`PriorProposal`] in pixel coordinates with explicit provenance metadata.
//! [`extract_contour_from_prior`] then refines that coarse proposal on image gradients
//! via two-pass subpixel [`EdgeTracker`] and lifts both curves onto the workplane.
//!
//! # What is and is not implemented
//!
//! No learned model runs in this crate or anywhere in the Rust workspace. Real models run
//! offline in the Python sidecar and reach Rust only as frozen files (ADR 0010). The
//! providers in this module are:
//!
//! - [`ClassicalOtsuProvider`] — classical thresholding, computed from the image;
//!   [`ShapeSelectOtsuProvider`] adds component selection by a taught shape descriptor.
//! - [`JsonFilePriorProvider`] — replays a stored [`PriorProposal`]. The files directly
//!   under `assets/priors/` were written from `vg_eval`'s truth-perturbed simulation;
//!   the files under `assets/priors/learned/` were written offline by real models named in
//!   their `provider` / `model_version` fields and in the accompanying manifest.
//! - `HttpPriorClient` (feature `ml-bridge`) — transport to the Python sidecar. No scenario
//!   or test uses it.
//!
//! Results obtained with the simulated or frozen-simulated prior measure the classical
//! refinement stage given a coarse boundary of a chosen error level. They are not evidence
//! about any learned model. See `docs/dev/adr/0008-fidelity-vocabulary.md`.

use std::num::NonZeroUsize;
use std::path::Path;
use std::time::Instant;

use nalgebra::{Isometry3, Point3};
use serde::{Deserialize, Serialize};
use vg_core::frames::mm_to_m;
use vg_core::{
    AssumedCalibration, CalibrationBridge, OverlayPoint2D, OverlayPolyline2D, OverlaySnapshot2D,
};
use vision_metrology::contour::{Connectivity, simplify_polyline_rdp};
use vision_metrology::curve::{Curve, OffsetConfig, OffsetCurve, OffsetDefectKind};
use vision_metrology::matching::{
    Contrast, Refinement, ShapeMatcher, ShapeModel, ShapeModelBuilder, ShapeModelConfig,
    ShapeSearchConfig,
};
use vision_metrology::measure::{
    EdgeCaliper, EdgeTrackConfig, EdgeTrackTuning, EdgeTracker, PolaritySelect,
};
use vision_metrology::metric::Plane3;
use vision_metrology::segment::{LoopKind, boundaries_of_mask, otsu_threshold, threshold_binary};
use vision_metrology::{Image, Point2f, Rect2f};

use crate::error::{PerceptionError, Result};
use crate::external::ContourDiagnostics;

fn default_true() -> bool {
    true
}

/// High-level task prompt passed to a [`RegionPriorProvider`].
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct TaskPrompt {
    /// Human/semantic target description (e.g. `"primary metallic bracket edge"`).
    pub label: String,
    /// Optional `[u, v]` pixel hint inside or near the target region.
    #[serde(default)]
    pub reference_hint_px: Option<[f32; 2]>,
    /// Whether a closed boundary contour is expected.
    #[serde(default = "default_true")]
    pub target_closed: bool,
}

impl Default for TaskPrompt {
    fn default() -> Self {
        Self {
            label: "primary_workpiece".to_owned(),
            reference_hint_px: None,
            target_closed: true,
        }
    }
}

/// Coarse pixel-space boundary proposal emitted by a learned, simulated or classical provider.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct PriorProposal {
    /// Provider identifier (e.g. `"classical_otsu"`, `"truth_perturbed_sim"`). Must name
    /// what actually produced the boundary; a learned-model name is only valid on output
    /// that a learned model produced.
    pub provider: String,
    /// Model / algorithm version tag.
    pub model_version: String,
    /// License identifier of the model or algorithm for auditability (`"n/a"` for the
    /// simulated provider, which uses no model).
    pub license: String,
    /// Wall-clock inference time in milliseconds.
    pub wall_ms: f64,
    /// Confidence score in `[0.0, 1.0]`.
    pub confidence: f32,
    /// Ordered coarse polygon vertices `[u, v]` in image pixel coordinates.
    pub boundary_px: Vec<[f32; 2]>,
    /// Whether `boundary_px` represents a closed loop.
    pub closed: bool,
}

impl PriorProposal {
    /// Human-readable deterministic provenance badge string (excludes wall-clock timing).
    #[must_use]
    pub fn provenance_label(&self) -> String {
        format!(
            "{} · {} · {}",
            self.provider, self.model_version, self.license
        )
    }
}

/// Pluggable interface for coarse boundary prior providers.
pub trait RegionPriorProvider {
    /// Unique provider name.
    fn name(&self) -> &str;
    /// Propose a coarse pixel boundary for `image` given `prompt`.
    fn propose(&self, image: &Image<u8>, prompt: &TaskPrompt) -> Result<PriorProposal>;
}

fn point_in_poly_f32(p: [f32; 2], poly: &[Point2f]) -> bool {
    let mut inside = false;
    let n = poly.len();
    for i in 0..n {
        let a = poly[i];
        let b = poly[(i + 1) % n];
        if ((a.y > p[1]) != (b.y > p[1]))
            && (p[0] < (b.x - a.x) * (p[1] - a.y) / (b.y - a.y + 1e-12) + a.x)
        {
            inside = !inside;
        }
    }
    inside
}

/// Classical illumination flattening applied before thresholding: a box blur that
/// suppresses fine surface texture, and subtraction of a first-order (planar) background
/// fitted to block-wise low percentiles of the blurred image.
///
/// This is the standard cheap remedy for a global threshold under an illumination tilt.
/// It uses only the image.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct FlattenConfig {
    /// Box-blur radius in pixels (window `2r + 1`); `0` disables the blur.
    pub smooth_radius_px: usize,
    /// Side of the square blocks whose low percentile samples the background (px).
    pub block_px: usize,
    /// Percentile in `[0, 1]` taken in each block as the local background level.
    pub percentile: f64,
}

impl Default for FlattenConfig {
    fn default() -> Self {
        Self {
            smooth_radius_px: 3,
            block_px: 160,
            percentile: 0.2,
        }
    }
}

/// Apply [`FlattenConfig`] to `image`: blur, fit a background plane, subtract it and
/// re-centre on the mean background level.
#[must_use]
pub fn flatten_illumination(image: &Image<u8>, cfg: &FlattenConfig) -> Image<u8> {
    let (w, h) = (image.width(), image.height());
    if w == 0 || h == 0 {
        return image.clone();
    }
    // Box blur through an integral image, clamped at the border.
    let mut ii = vec![0.0_f64; (w + 1) * (h + 1)];
    for y in 0..h {
        let mut row = 0.0;
        for x in 0..w {
            row += f64::from(image.data()[y * w + x]);
            ii[(y + 1) * (w + 1) + x + 1] = ii[y * (w + 1) + x + 1] + row;
        }
    }
    let r = cfg.smooth_radius_px;
    let mut blurred = vec![0.0_f64; w * h];
    for y in 0..h {
        let (y0, y1) = (y.saturating_sub(r), (y + r + 1).min(h));
        for x in 0..w {
            let (x0, x1) = (x.saturating_sub(r), (x + r + 1).min(w));
            let sum = ii[y1 * (w + 1) + x1] - ii[y0 * (w + 1) + x1] - ii[y1 * (w + 1) + x0]
                + ii[y0 * (w + 1) + x0];
            blurred[y * w + x] = sum / ((x1 - x0) * (y1 - y0)) as f64;
        }
    }
    // Background samples: a low percentile per block, at the block centre.
    let block = cfg.block_px.max(8);
    let mut samples: Vec<[f64; 3]> = Vec::new();
    let mut buf = Vec::with_capacity(block * block);
    let mut y0 = 0;
    while y0 < h {
        let y1 = (y0 + block).min(h);
        let mut x0 = 0;
        while x0 < w {
            let x1 = (x0 + block).min(w);
            buf.clear();
            for y in y0..y1 {
                buf.extend_from_slice(&blurred[y * w + x0..y * w + x1]);
            }
            buf.sort_by(f64::total_cmp);
            let k =
                ((buf.len() as f64 * cfg.percentile.clamp(0.0, 1.0)) as usize).min(buf.len() - 1);
            samples.push([0.5 * (x0 + x1) as f64, 0.5 * (y0 + y1) as f64, buf[k]]);
            x0 = x1;
        }
        y0 = y1;
    }
    // Least-squares plane z = a + b x + c y; one pass of outlier rejection (blocks that
    // are mostly covered by a part sit far above the plane).
    let fit = |pts: &[[f64; 3]]| -> Option<[f64; 3]> {
        let n = pts.len() as f64;
        if pts.len() < 3 {
            return None;
        }
        let (mx, my, mz) = pts.iter().fold((0.0, 0.0, 0.0), |a, p| {
            (a.0 + p[0] / n, a.1 + p[1] / n, a.2 + p[2] / n)
        });
        let (mut sxx, mut sxy, mut syy, mut sxz, mut syz) = (0.0, 0.0, 0.0, 0.0, 0.0);
        for p in pts {
            let (dx, dy, dz) = (p[0] - mx, p[1] - my, p[2] - mz);
            sxx += dx * dx;
            sxy += dx * dy;
            syy += dy * dy;
            sxz += dx * dz;
            syz += dy * dz;
        }
        let det = sxx * syy - sxy * sxy;
        if det.abs() < 1e-9 {
            return Some([mz, 0.0, 0.0]);
        }
        let b = (sxz * syy - syz * sxy) / det;
        let c = (syz * sxx - sxz * sxy) / det;
        Some([mz - b * mx - c * my, b, c])
    };
    let plane = fit(&samples).map_or([0.0, 0.0, 0.0], |first| {
        let mut res: Vec<f64> = samples
            .iter()
            .map(|p| (p[2] - (first[0] + first[1] * p[0] + first[2] * p[1])).abs())
            .collect();
        let mut sorted = res.clone();
        sorted.sort_by(f64::total_cmp);
        let mad = sorted[sorted.len() / 2].max(1.0);
        let kept: Vec<[f64; 3]> = samples
            .iter()
            .zip(res.drain(..))
            .filter(|(_, r)| *r <= 2.5 * mad)
            .map(|(p, _)| *p)
            .collect();
        fit(&kept).unwrap_or(first)
    });
    let centre = plane[0] + plane[1] * 0.5 * w as f64 + plane[2] * 0.5 * h as f64;
    let mut out = Vec::with_capacity(w * h);
    for y in 0..h {
        for x in 0..w {
            let bg = plane[0] + plane[1] * x as f64 + plane[2] * y as f64;
            out.push((blurred[y * w + x] - bg + centre).round().clamp(0.0, 255.0) as u8);
        }
    }
    Image::from_vec(w, h, out).expect("matching buffer size")
}

/// Classical glare-suppression and saturation-aware thresholding configuration (`Q1a`).
///
/// Excludes near-saturated glare pixels from Otsu threshold estimation, trims bright glare
/// halos above a robust foreground MAD fence, fills enclosed interior glare holes so the
/// silhouette stays solid, and applies optional binary morphological closing to bridge
/// minor boundary notches.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct GlareSuppressConfig {
    /// Pixels at or above this grey level (DN) are treated as glare-saturated and excluded
    /// from the Otsu histogram.
    pub glare_cap_dn: u8,
    /// Upper foreground acceptance fence in units of non-glare foreground MAD above median.
    pub fg_upper_mad_scale: f64,
    /// Morphological closing radius (px) applied to the glare-suppressed binary mask.
    pub close_radius_px: usize,
}

impl Default for GlareSuppressConfig {
    fn default() -> Self {
        Self {
            glare_cap_dn: 225,
            fg_upper_mad_scale: 4.5,
            close_radius_px: 2,
        }
    }
}

/// Otsu threshold computed strictly on histogram bins `< glare_cap_dn` so saturated
/// specular glare pixels cannot pull the threshold above normal part intensity.
#[must_use]
pub fn otsu_threshold_below(image: &Image<u8>, glare_cap_dn: u8) -> u8 {
    let cap = usize::from(glare_cap_dn.max(2));
    let mut hist = [0_u64; 256];
    let mut total = 0_u64;
    let mut sum_all = 0.0_f64;
    for &px in image.data() {
        if px < glare_cap_dn {
            let b = usize::from(px);
            hist[b] += 1;
            total += 1;
            sum_all += f64::from(px);
        }
    }
    if total == 0 {
        return otsu_threshold(image);
    }

    let mut w_bg = 0_u64;
    let mut sum_bg = 0.0_f64;
    let mut best_var = -1.0_f64;
    let mut best_t = (cap / 2) as u8;
    for (t, &count) in hist.iter().enumerate().take(cap) {
        w_bg += count;
        if w_bg == 0 {
            continue;
        }
        let w_fg = total - w_bg;
        if w_fg == 0 {
            break;
        }
        sum_bg += (t as f64) * (count as f64);
        let mean_bg = sum_bg / (w_bg as f64);
        let mean_fg = (sum_all - sum_bg) / (w_fg as f64);
        let diff = mean_bg - mean_fg;
        let between = (w_bg as f64) * (w_fg as f64) * diff * diff;
        if between > best_var {
            best_var = between;
            best_t = t as u8;
        }
    }
    best_t
}

fn fill_interior_holes(mask: &mut [u8], w: usize, h: usize) {
    if w == 0 || h == 0 {
        return;
    }
    let mut visited = vec![false; w * h];
    let mut queue = std::collections::VecDeque::new();
    let push_if_bg = |x: usize,
                      y: usize,
                      visited: &mut [bool],
                      queue: &mut std::collections::VecDeque<(usize, usize)>,
                      mask: &[u8]| {
        let idx = y * w + x;
        if mask[idx] == 0 && !visited[idx] {
            visited[idx] = true;
            queue.push_back((x, y));
        }
    };
    for x in 0..w {
        push_if_bg(x, 0, &mut visited, &mut queue, mask);
        push_if_bg(x, h - 1, &mut visited, &mut queue, mask);
    }
    for y in 0..h {
        push_if_bg(0, y, &mut visited, &mut queue, mask);
        push_if_bg(w - 1, y, &mut visited, &mut queue, mask);
    }
    while let Some((x, y)) = queue.pop_front() {
        if x > 0 {
            push_if_bg(x - 1, y, &mut visited, &mut queue, mask);
        }
        if x + 1 < w {
            push_if_bg(x + 1, y, &mut visited, &mut queue, mask);
        }
        if y > 0 {
            push_if_bg(x, y - 1, &mut visited, &mut queue, mask);
        }
        if y + 1 < h {
            push_if_bg(x, y + 1, &mut visited, &mut queue, mask);
        }
    }
    for (idx, cell) in mask.iter_mut().enumerate() {
        if *cell == 0 && !visited[idx] {
            *cell = 255;
        }
    }
}

fn morph_step(
    src: &[u8],
    w: usize,
    h: usize,
    radius: usize,
    target_val: u8,
    fill_val: u8,
) -> Vec<u8> {
    if radius == 0 || w == 0 || h == 0 {
        return src.to_vec();
    }
    let mut dst = src.to_vec();
    for y in 0..h {
        let y0 = y.saturating_sub(radius);
        let y1 = (y + radius).min(h - 1);
        for x in 0..w {
            let x0 = x.saturating_sub(radius);
            let x1 = (x + radius).min(w - 1);
            let mut hit = false;
            'search: for yy in y0..=y1 {
                let row = yy * w;
                for &val in &src[row + x0..=row + x1] {
                    if val == target_val {
                        hit = true;
                        break 'search;
                    }
                }
            }
            if hit {
                dst[y * w + x] = fill_val;
            }
        }
    }
    dst
}

fn morph_dilate(mask: &[u8], w: usize, h: usize, radius: usize) -> Vec<u8> {
    morph_step(mask, w, h, radius, 255, 255)
}

fn morph_close(mask: &[u8], w: usize, h: usize, radius: usize) -> Vec<u8> {
    let dilated = morph_dilate(mask, w, h, radius);
    morph_step(&dilated, w, h, radius, 0, 0)
}

fn threshold_mask_with_optional_glare(
    image: &Image<u8>,
    threshold_override: Option<u8>,
    glare_suppress: Option<GlareSuppressConfig>,
) -> Image<u8> {
    let Some(gc) = glare_suppress else {
        let thresh = threshold_override.unwrap_or_else(|| otsu_threshold(image));
        return threshold_binary(image, thresh);
    };

    let thresh = threshold_override.unwrap_or_else(|| otsu_threshold_below(image, gc.glare_cap_dn));
    let mut fg_vals: Vec<f64> = image
        .data()
        .iter()
        .copied()
        .filter(|&v| v > thresh && v < gc.glare_cap_dn)
        .map(f64::from)
        .collect();
    let upper_fence = if fg_vals.len() >= 16 {
        fg_vals.sort_by(f64::total_cmp);
        let med = fg_vals[fg_vals.len() / 2];
        let mut devs: Vec<f64> = fg_vals.iter().map(|v| (v - med).abs()).collect();
        devs.sort_by(f64::total_cmp);
        let mad = devs[devs.len() / 2].max(3.0);
        (med + gc.fg_upper_mad_scale * mad).min(f64::from(gc.glare_cap_dn) - 1.0)
    } else {
        f64::from(gc.glare_cap_dn) - 1.0
    };

    let (w, h) = (image.width(), image.height());
    let mut mask: Vec<u8> = image
        .data()
        .iter()
        .map(|&v| {
            let vf = f64::from(v);
            if v > thresh && vf <= upper_fence {
                255
            } else {
                0
            }
        })
        .collect();
    fill_interior_holes(&mut mask, w, h);
    let closed = morph_close(&mask, w, h, gc.close_radius_px);
    Image::from_vec(w, h, closed).expect("matching buffer size")
}

/// Pure-Rust classical Otsu + connected-components prior baseline.
#[derive(Clone, Debug)]
pub struct ClassicalOtsuProvider {
    /// Minimum outer-loop area in pixels.
    pub min_area_px: f64,
    /// RDP simplification tolerance in pixels.
    pub rdp_eps_px: f32,
    /// Optional fixed threshold instead of Otsu.
    pub threshold_override: Option<u8>,
    /// When `true` (default) and the prompt carries a pixel hint, fail unless a component
    /// contains the hint. When `false`, fall back to the largest component.
    pub strict_hint: bool,
    /// Optional illumination flattening applied to a copy of the image before the
    /// threshold (`None`, the default, thresholds the image as is).
    pub flatten: Option<FlattenConfig>,
    /// Optional saturation-aware glare suppression (`None` keeps plain binary Otsu).
    pub glare_suppress: Option<GlareSuppressConfig>,
}

impl Default for ClassicalOtsuProvider {
    fn default() -> Self {
        Self {
            min_area_px: 150.0,
            rdp_eps_px: 0.9,
            threshold_override: None,
            strict_hint: true,
            flatten: None,
            glare_suppress: None,
        }
    }
}

impl RegionPriorProvider for ClassicalOtsuProvider {
    fn name(&self) -> &str {
        "classical_otsu"
    }

    fn propose(&self, image: &Image<u8>, prompt: &TaskPrompt) -> Result<PriorProposal> {
        let t0 = Instant::now();
        let flattened = self.flatten.map(|cfg| flatten_illumination(image, &cfg));
        let image = flattened.as_ref().unwrap_or(image);
        let mask =
            threshold_mask_with_optional_glare(image, self.threshold_override, self.glare_suppress);
        let loops = boundaries_of_mask(&mask, Connectivity::C8);
        let candidates: Vec<_> = loops
            .iter()
            .filter(|l| {
                l.kind == LoopKind::Outer
                    && !l.is_clipped()
                    && l.signed_area().abs() >= self.min_area_px
            })
            .collect();

        if candidates.is_empty() {
            return Err(PerceptionError::NoValidFeature(
                "ClassicalOtsuProvider found no unclipped outer loop".to_owned(),
            ));
        }

        let selected = if let Some(hint) = prompt.reference_hint_px {
            let containing = candidates
                .iter()
                .copied()
                .find(|l| point_in_poly_f32(hint, &l.points));
            if self.strict_hint && containing.is_none() {
                return Err(PerceptionError::NoValidFeature(format!(
                    "ClassicalOtsuProvider: no component contains the hint [{:.1}, {:.1}]",
                    hint[0], hint[1]
                )));
            }
            containing.unwrap_or_else(|| {
                candidates
                    .iter()
                    .copied()
                    .max_by(|a, b| a.signed_area().abs().total_cmp(&b.signed_area().abs()))
                    .expect("non-empty")
            })
        } else {
            candidates
                .iter()
                .copied()
                .max_by(|a, b| a.signed_area().abs().total_cmp(&b.signed_area().abs()))
                .expect("non-empty")
        };

        let mut staircase = Curve::closed(selected.points.clone())?;
        if staircase.signed_area().unwrap_or(0.0) < 0.0 {
            staircase = staircase.reversed();
        }
        let kept = simplify_polyline_rdp(staircase.points(), self.rdp_eps_px);
        let boundary_px: Vec<[f32; 2]> = kept
            .iter()
            .map(|&i| {
                let p = staircase.points()[i];
                [p.x, p.y]
            })
            .collect();
        Ok(PriorProposal {
            provider: self.name().to_owned(),
            model_version: if self.flatten.is_some() {
                "flatten-otsu-c8-v1"
            } else {
                "otsu-c8-v1"
            }
            .to_owned(),
            license: "MIT-OR-Apache-2.0".to_owned(),
            wall_ms: t0.elapsed().as_secs_f64() * 1000.0,
            confidence: 0.85,
            boundary_px,
            closed: prompt.target_closed,
        })
    }
}

/// Rotation- and translation-invariant descriptor of a closed pixel polygon, used by
/// [`ShapeSelectOtsuProvider`] to pick one connected component among several.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct ShapeDescriptor {
    /// Enclosed area (px²).
    pub area_px: f64,
    /// Isoperimetric compactness `4πA / P²` of the RDP-simplified polygon (1 for a disc).
    pub compactness: f64,
    /// First Hu moment invariant `(μ20 + μ02) / A²` of the polygon region.
    pub hu1: f64,
}

impl ShapeDescriptor {
    /// Compute the descriptor of a closed polygon given as ordered vertices.
    /// Returns `None` for a degenerate polygon.
    #[must_use]
    pub fn of_polygon(points: &[Point2f]) -> Option<Self> {
        let n = points.len();
        if n < 3 {
            return None;
        }
        // Green's theorem polygon moments about the origin, then shifted to the centroid.
        let (mut a2, mut cx6, mut cy6, mut ixx12, mut iyy12, mut perim) =
            (0.0_f64, 0.0_f64, 0.0_f64, 0.0_f64, 0.0_f64, 0.0_f64);
        let x0 = f64::from(points[0].x);
        let y0 = f64::from(points[0].y);
        for i in 0..n {
            let (ax, ay) = (f64::from(points[i].x) - x0, f64::from(points[i].y) - y0);
            let j = (i + 1) % n;
            let (bx, by) = (f64::from(points[j].x) - x0, f64::from(points[j].y) - y0);
            let cross = ax * by - bx * ay;
            a2 += cross;
            cx6 += (ax + bx) * cross;
            cy6 += (ay + by) * cross;
            ixx12 += (ay * ay + ay * by + by * by) * cross;
            iyy12 += (ax * ax + ax * bx + bx * bx) * cross;
            perim += (bx - ax).hypot(by - ay);
        }
        let area = 0.5 * a2;
        if area.abs() < 1e-9 || perim < 1e-9 {
            return None;
        }
        let cx = cx6 / (6.0 * area);
        let cy = cy6 / (6.0 * area);
        // Second moments about the centroid (signs follow the winding; divide by signed area).
        let mu02 = ixx12 / 12.0 - area * cy * cy;
        let mu20 = iyy12 / 12.0 - area * cx * cx;
        let hu1 = (mu20 + mu02) / (area * area) * area.signum();
        Some(Self {
            area_px: area.abs(),
            compactness: 4.0 * std::f64::consts::PI * area.abs() / (perim * perim),
            hu1,
        })
    }

    /// Dissimilarity to `reference`: sum of absolute log-ratios of area, compactness and
    /// first Hu invariant. Zero for identical shapes at identical scale.
    #[must_use]
    pub fn distance(&self, reference: &Self) -> f64 {
        (self.area_px / reference.area_px).ln().abs()
            + (self.compactness / reference.compactness).ln().abs()
            + (self.hu1 / reference.hu1).ln().abs()
    }
}

/// Classical shape-prior component selection: Otsu threshold, connected components, then
/// the unclipped outer loop whose [`ShapeDescriptor`] is closest to one taught from a single
/// reference image of the part.
///
/// This is the strongest cheap classical alternative to a learned "which object is the
/// part?" step. It uses no learned model, no CAD template and no truth: the reference
/// descriptor is measured from a teach image by the same threshold operator.
#[derive(Clone, Debug)]
pub struct ShapeSelectOtsuProvider {
    /// Descriptor taught from the reference image.
    pub reference: ShapeDescriptor,
    /// Minimum outer-loop area in pixels.
    pub min_area_px: f64,
    /// RDP simplification tolerance in pixels (also used before measuring the perimeter).
    pub rdp_eps_px: f32,
    /// Reject the best candidate when its descriptor distance exceeds this bound.
    pub max_distance: f64,
    /// Optional illumination flattening applied before the threshold, in teaching and in use.
    pub flatten: Option<FlattenConfig>,
    /// Optional saturation-aware glare suppression during inference (`None` keeps plain Otsu).
    pub glare_suppress: Option<GlareSuppressConfig>,
}

fn simplified_loop(points: &[Point2f], eps: f32) -> Result<Vec<Point2f>> {
    let mut staircase = Curve::closed(points.to_vec())?;
    if staircase.signed_area().unwrap_or(0.0) < 0.0 {
        staircase = staircase.reversed();
    }
    let kept = simplify_polyline_rdp(staircase.points(), eps);
    Ok(kept.iter().map(|&i| staircase.points()[i]).collect())
}

impl ShapeSelectOtsuProvider {
    /// Default RDP tolerance (px).
    pub const DEFAULT_RDP_EPS_PX: f32 = 0.9;
    /// Default acceptance bound on the descriptor distance.
    pub const DEFAULT_MAX_DISTANCE: f64 = 0.45;

    /// Teach the reference descriptor from an image that shows the part alone: the largest
    /// unclipped Otsu component is taken as the part.
    pub fn teach(reference_image: &Image<u8>, flatten: Option<FlattenConfig>) -> Result<Self> {
        let flattened = flatten.map(|cfg| flatten_illumination(reference_image, &cfg));
        let reference_image = flattened.as_ref().unwrap_or(reference_image);
        let mask = threshold_binary(reference_image, otsu_threshold(reference_image));
        let loops = boundaries_of_mask(&mask, Connectivity::C8);
        let best = loops
            .iter()
            .filter(|l| l.kind == LoopKind::Outer && !l.is_clipped())
            .max_by(|a, b| a.signed_area().abs().total_cmp(&b.signed_area().abs()))
            .ok_or_else(|| {
                PerceptionError::NoValidFeature(
                    "ShapeSelectOtsuProvider::teach found no unclipped outer loop".to_owned(),
                )
            })?;
        let poly = simplified_loop(&best.points, Self::DEFAULT_RDP_EPS_PX)?;
        let reference = ShapeDescriptor::of_polygon(&poly).ok_or_else(|| {
            PerceptionError::NoValidFeature("degenerate reference polygon".to_owned())
        })?;
        Ok(Self {
            reference,
            min_area_px: 150.0,
            rdp_eps_px: Self::DEFAULT_RDP_EPS_PX,
            max_distance: Self::DEFAULT_MAX_DISTANCE,
            flatten,
            glare_suppress: None,
        })
    }
}

impl RegionPriorProvider for ShapeSelectOtsuProvider {
    fn name(&self) -> &str {
        "classical_otsu_shape_select"
    }

    fn propose(&self, image: &Image<u8>, prompt: &TaskPrompt) -> Result<PriorProposal> {
        let t0 = Instant::now();
        let flattened = self.flatten.map(|cfg| flatten_illumination(image, &cfg));
        let image = flattened.as_ref().unwrap_or(image);
        let mask = threshold_mask_with_optional_glare(image, None, self.glare_suppress);
        let loops = boundaries_of_mask(&mask, Connectivity::C8);
        let mut best: Option<(f64, Vec<Point2f>)> = None;
        for l in &loops {
            if l.kind != LoopKind::Outer
                || l.is_clipped()
                || l.signed_area().abs() < self.min_area_px
            {
                continue;
            }
            let poly = simplified_loop(&l.points, self.rdp_eps_px)?;
            let Some(desc) = ShapeDescriptor::of_polygon(&poly) else {
                continue;
            };
            let d = desc.distance(&self.reference);
            if d.is_finite() && best.as_ref().is_none_or(|(bd, _)| d < *bd) {
                best = Some((d, poly));
            }
        }
        let (distance, poly) = best.ok_or_else(|| {
            PerceptionError::NoValidFeature(
                "ShapeSelectOtsuProvider found no unclipped outer loop".to_owned(),
            )
        })?;
        if distance > self.max_distance {
            return Err(PerceptionError::NoValidFeature(format!(
                "ShapeSelectOtsuProvider: best component is too unlike the reference \
                 (distance {distance:.3} > {:.3})",
                self.max_distance
            )));
        }
        Ok(PriorProposal {
            provider: self.name().to_owned(),
            model_version: match (self.flatten.is_some(), self.glare_suppress.is_some()) {
                (true, true) => "flatten-otsu-glare-c8-area-compactness-hu1-v1",
                (true, false) => "flatten-otsu-c8-area-compactness-hu1-v1",
                (false, true) => "otsu-glare-c8-area-compactness-hu1-v1",
                (false, false) => "otsu-c8-area-compactness-hu1-v1",
            }
            .to_owned(),
            license: "MIT-OR-Apache-2.0".to_owned(),
            wall_ms: t0.elapsed().as_secs_f64() * 1000.0,
            confidence: (1.0 - distance / self.max_distance).clamp(0.0, 1.0) as f32,
            boundary_px: poly.iter().map(|p| [p.x, p.y]).collect(),
            closed: prompt.target_closed,
        })
    }
}

/// Classical glare-robust outline matching taught from one clean reference image (`Q1a`).
///
/// Builds a full 360-degree `ShapeModel` masked to the taught Otsu component so background
/// texture cannot dilute model points, and searches illumination-flattened scenes whose
/// glare-saturated pixels are soft-clamped so glare highlights neither inflate contrast
/// thresholds nor dominate normalized edge dot products.
#[derive(Clone, Debug)]
pub struct OutlineMatchPriorProvider {
    shape_model: ShapeModel,
    ref_contour_px: Vec<Point2f>,
    /// Optional illumination flattening applied before edge extraction.
    pub flatten: Option<FlattenConfig>,
    /// Optional pixel clamp applied before `ShapeMatcher` search so glare saturates softly.
    pub glare_cap_dn: Option<u8>,
    /// Minimum similarity score required to accept a match (`[0, 1]`).
    pub min_score: f32,
    /// Minimum normalized gradient contrast as a fraction of the search image dynamic range.
    pub search_min_contrast_frac: f32,
    /// When `true` and a click hint is provided, require a match containing the hint.
    pub strict_hint: bool,
}

fn clamp_image_above(image: &Image<u8>, cap: u8) -> Image<u8> {
    let data: Vec<u8> = image.data().iter().map(|&v| v.min(cap)).collect();
    Image::from_vec(image.width(), image.height(), data).expect("matching buffer size")
}

impl OutlineMatchPriorProvider {
    /// Default RDP simplification tolerance (px) for the taught outline contour.
    pub const DEFAULT_RDP_EPS_PX: f32 = 0.9;

    /// Teach a 360-degree `ShapeModel` from one clean reference image showing the part alone.
    pub fn teach(
        reference_image: &Image<u8>,
        flatten: Option<FlattenConfig>,
        glare_cap_dn: Option<u8>,
    ) -> Result<Self> {
        let flattened = flatten.map(|cfg| flatten_illumination(reference_image, &cfg));
        let ref_img = flattened.as_ref().unwrap_or(reference_image);
        let mask = threshold_binary(ref_img, otsu_threshold(ref_img));
        let loops = boundaries_of_mask(&mask, Connectivity::C8);
        let best = loops
            .iter()
            .filter(|l| l.kind == LoopKind::Outer && !l.is_clipped())
            .max_by(|a, b| a.signed_area().abs().total_cmp(&b.signed_area().abs()))
            .ok_or_else(|| {
                PerceptionError::NoValidFeature(
                    "OutlineMatchPriorProvider::teach found no unclipped outer loop".to_owned(),
                )
            })?;
        let poly = simplified_loop(&best.points, Self::DEFAULT_RDP_EPS_PX)?;

        let (mut min_u, mut min_v) = (f32::INFINITY, f32::INFINITY);
        let (mut max_u, mut max_v) = (f32::NEG_INFINITY, f32::NEG_INFINITY);
        for p in &poly {
            min_u = min_u.min(p.x);
            min_v = min_v.min(p.y);
            max_u = max_u.max(p.x);
            max_v = max_v.max(p.y);
        }
        let w = ref_img.width();
        let h = ref_img.height();
        let pad = 8.0_f32;
        let x0 = (min_u - pad).max(2.0);
        let y0 = (min_v - pad).max(2.0);
        let x1 = (max_u + pad).min(w as f32 - 2.0);
        let y1 = (max_v + pad).min(h as f32 - 2.0);
        let roi = Rect2f {
            x: x0,
            y: y0,
            width: (x1 - x0).max(16.0),
            height: (y1 - y0).max(16.0),
        };

        // Dilate the Otsu foreground mask by 5 px so all boundary edgels stay inside the mask
        // while any distant tabletop texture stays outside.
        let dilated_mask = morph_dilate(mask.data(), w, h, 5);
        let inclusion = Image::from_vec(w, h, dilated_mask).expect("matching buffer size");

        let mut cfg = ShapeModelConfig {
            min_contrast: Contrast::FractionOfRange(0.10),
            angle_range: (-std::f32::consts::PI, std::f32::consts::PI),
            ..ShapeModelConfig::default()
        };
        cfg.tuning.num_levels = NonZeroUsize::new(3);
        let mut builder = ShapeModelBuilder::new();
        let inclusion_view = inclusion.as_view();
        let shape_model =
            builder.build_with_mask(ref_img.as_view(), roi, Some(&inclusion_view), &cfg)?;

        Ok(Self {
            shape_model,
            ref_contour_px: poly,
            flatten,
            glare_cap_dn,
            min_score: 0.45,
            search_min_contrast_frac: 0.05,
            strict_hint: true,
        })
    }
}

impl RegionPriorProvider for OutlineMatchPriorProvider {
    fn name(&self) -> &str {
        "classical_outline_match"
    }

    fn propose(&self, image: &Image<u8>, prompt: &TaskPrompt) -> Result<PriorProposal> {
        let t0 = Instant::now();
        let flattened = self.flatten.map(|cfg| flatten_illumination(image, &cfg));
        let img = flattened.as_ref().unwrap_or(image);
        let clamped = self.glare_cap_dn.map(|cap| clamp_image_above(img, cap));
        let search_img = clamped.as_ref().unwrap_or(img);

        let mut search_cfg = ShapeSearchConfig {
            min_score: self.min_score,
            max_matches: NonZeroUsize::new(6),
            max_overlap: 0.5,
            min_contrast: Contrast::FractionOfRange(self.search_min_contrast_frac),
            refinement: Refinement::LeastSquares,
            ..ShapeSearchConfig::default()
        };
        search_cfg.tuning.greediness = 0.45;
        let mut matcher = ShapeMatcher::new();
        let matches = matcher.find(search_img.as_view(), &self.shape_model, &search_cfg);
        if matches.is_empty() {
            return Err(PerceptionError::NoValidFeature(
                "OutlineMatchPriorProvider found no shape match above min_score".to_owned(),
            ));
        }

        let candidates: Vec<(f32, Vec<Point2f>)> = matches
            .iter()
            .map(|m| {
                let pts = self
                    .ref_contour_px
                    .iter()
                    .map(|&p| m.pose * p)
                    .collect::<Vec<_>>();
                (m.score, pts)
            })
            .collect();

        let (score, chosen) = if let Some(hint) = prompt.reference_hint_px {
            let containing = candidates
                .iter()
                .find(|(_, pts)| point_in_poly_f32(hint, pts));
            if let Some((s, pts)) = containing {
                (*s, pts.clone())
            } else if self.strict_hint {
                return Err(PerceptionError::NoValidFeature(format!(
                    "OutlineMatchPriorProvider: no match contains hint [{:.1}, {:.1}]",
                    hint[0], hint[1]
                )));
            } else {
                candidates[0].clone()
            }
        } else {
            candidates[0].clone()
        };

        Ok(PriorProposal {
            provider: self.name().to_owned(),
            model_version: "flatten-shapematcher-360-v1".to_owned(),
            license: "MIT-OR-Apache-2.0".to_owned(),
            wall_ms: t0.elapsed().as_secs_f64() * 1000.0,
            confidence: score.clamp(0.0, 1.0),
            boundary_px: chosen.iter().map(|p| [p.x, p.y]).collect(),
            closed: prompt.target_closed,
        })
    }
}

/// Offline frozen JSON prior provider for deterministic CI & regression playback without Python.
///
/// The provenance fields are whatever the file declares. Unknown JSON fields are ignored, so
/// files written before `semantic_anchor_px` was removed from [`PriorProposal`] still load.
#[derive(Clone, Debug)]
pub struct JsonFilePriorProvider {
    proposal: PriorProposal,
}

impl JsonFilePriorProvider {
    /// Load a frozen [`PriorProposal`] from a JSON file path.
    pub fn from_path(path: impl AsRef<Path>) -> Result<Self> {
        let text = std::fs::read_to_string(path.as_ref()).map_err(|e| {
            PerceptionError::NoValidFeature(format!(
                "failed to read frozen prior JSON {}: {e}",
                path.as_ref().display()
            ))
        })?;
        Self::from_json_str(&text)
    }

    /// Parse a frozen [`PriorProposal`] from a JSON string.
    pub fn from_json_str(json: &str) -> Result<Self> {
        let proposal: PriorProposal = serde_json::from_str(json).map_err(|e| {
            PerceptionError::NoValidFeature(format!("invalid frozen prior JSON: {e}"))
        })?;
        Ok(Self { proposal })
    }
}

impl RegionPriorProvider for JsonFilePriorProvider {
    fn name(&self) -> &str {
        &self.proposal.provider
    }

    fn propose(&self, _image: &Image<u8>, _prompt: &TaskPrompt) -> Result<PriorProposal> {
        Ok(self.proposal.clone())
    }
}

/// Optional HTTP client communicating with the Python `uv` sidecar (`/propose`).
/// The sidecar's default backend is a NumPy threshold baseline; learned backends need its
/// `learned` extra. No scenario or test uses this client.
#[cfg(feature = "ml-bridge")]
#[derive(Clone, Debug)]
pub struct HttpPriorClient {
    /// Host and port, e.g. `"127.0.0.1:8765"`.
    pub addr: String,
}

#[cfg(feature = "ml-bridge")]
impl HttpPriorClient {
    /// Create a new HTTP client targeting `addr` (e.g. `"127.0.0.1:8765"`).
    #[must_use]
    pub fn new(addr: impl Into<String>) -> Self {
        Self { addr: addr.into() }
    }
}

#[cfg(feature = "ml-bridge")]
#[derive(Serialize)]
struct HttpProposeRequest<'a> {
    width: usize,
    height: usize,
    image_u8_b64: String,
    prompt: &'a TaskPrompt,
}

#[cfg(feature = "ml-bridge")]
impl RegionPriorProvider for HttpPriorClient {
    fn name(&self) -> &str {
        "http_python_sidecar"
    }

    fn propose(&self, image: &Image<u8>, prompt: &TaskPrompt) -> Result<PriorProposal> {
        use std::io::{Read, Write};
        use std::net::TcpStream;

        use base64::Engine as _;

        let req = HttpProposeRequest {
            width: image.width(),
            height: image.height(),
            image_u8_b64: base64::engine::general_purpose::STANDARD.encode(image.data()),
            prompt,
        };
        let body = serde_json::to_string(&req)
            .map_err(|e| PerceptionError::NoValidFeature(format!("serialize error: {e}")))?;

        let mut stream = TcpStream::connect(&self.addr).map_err(|e| {
            PerceptionError::NoValidFeature(format!(
                "ml-bridge connection to {} failed: {e}",
                self.addr
            ))
        })?;
        let http_req = format!(
            "POST /propose HTTP/1.1\r\nHost: {}\r\nContent-Type: application/json\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{}",
            self.addr,
            body.len(),
            body
        );
        stream
            .write_all(http_req.as_bytes())
            .map_err(|e| PerceptionError::NoValidFeature(format!("ml-bridge write error: {e}")))?;

        let mut raw = String::new();
        stream
            .read_to_string(&mut raw)
            .map_err(|e| PerceptionError::NoValidFeature(format!("ml-bridge read error: {e}")))?;
        let (_, json_body) = raw.split_once("\r\n\r\n").ok_or_else(|| {
            PerceptionError::NoValidFeature("malformed HTTP response from ml-bridge".to_owned())
        })?;
        serde_json::from_str::<PriorProposal>(json_body.trim()).map_err(|e| {
            PerceptionError::NoValidFeature(format!("invalid PriorProposal from ml-bridge: {e}"))
        })
    }
}

/// Configuration for deterministic two-pass subpixel refinement over a [`PriorProposal`].
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct HybridPriorConfig {
    /// Coarse pass `EdgeTracker` normal search half-width (pixels).
    pub coarse_search_px: f32,
    /// Fine pass `EdgeTracker` normal search half-width (pixels).
    pub fine_search_px: f32,
    /// Station spacing along the contour (pixels).
    pub spacing_px: f32,
    /// Minimum station support fraction in `[0, 1]`.
    pub min_support: f32,
    /// Curve tension regularization length (pixels).
    pub tension_px: f32,
    /// Curve bending regularization length (pixels).
    pub bending_px: f32,
    /// Caliper averaging strip half-width (pixels).
    pub caliper_half_width: f32,
    /// Caliper minimum derivative threshold (intensity units/px).
    pub caliper_threshold: f32,
    /// When `true`, enforce rising intensity gradient (bright workpiece inside CCW loop).
    pub rising_polarity: bool,
}

impl Default for HybridPriorConfig {
    fn default() -> Self {
        Self {
            coarse_search_px: 15.0,
            fine_search_px: 4.5,
            spacing_px: 4.0,
            min_support: 0.55,
            tension_px: 2.5,
            bending_px: 2.0,
            caliper_half_width: 2.0,
            caliper_threshold: 4.0,
            rising_polarity: true,
        }
    }
}

/// Output of [`extract_contour_from_prior`], containing both coarse prior and subpixel curves.
#[derive(Clone, Debug)]
pub struct HybridAcquisitionOutcome {
    /// Coarse proposal received from the provider.
    pub prior: PriorProposal,
    /// Unrefined coarse prior projected onto the assumed workplane (mm).
    pub prior_table_mm: Curve,
    /// Subpixel-refined contour projected onto the assumed workplane (mm).
    pub refined_table_mm: Curve,
    /// Metric offset inspection curve on the assumed workplane (mm).
    pub offset_table_mm: OffsetCurve,
    /// Diagnostics compatible with E2 evaluation.
    pub diagnostics: ContourDiagnostics,
    /// Mean pixel displacement between coarse prior and subpixel-refined stations.
    pub mean_refinement_shift_px: f64,
    /// Layered Studio overlay (`"semantic_prior"`, `"refined_edge"`, `"offset_contour"`, calipers).
    /// `"semantic_prior"` is a legacy wire label for the coarse prior polygon, whatever its source.
    pub overlay: OverlaySnapshot2D,
}

fn canonical_curve_from_proposal(prior: &PriorProposal) -> Result<Curve> {
    let pts: Vec<Point2f> = prior
        .boundary_px
        .iter()
        .map(|&[x, y]| Point2f::new(x, y))
        .collect();
    if pts.len() < 3 {
        return Err(PerceptionError::NoValidFeature(
            "PriorProposal has fewer than 3 points".to_owned(),
        ));
    }
    if prior.closed {
        let mut c = Curve::closed(pts)?;
        if c.signed_area().unwrap_or(0.0) < 0.0 {
            c = c.reversed();
        }
        Ok(c)
    } else {
        Curve::open(pts).map_err(Into::into)
    }
}

fn project_table_points_to_overlay_px(
    pts_table_mm: &[Point2f],
    assumed: &AssumedCalibration,
    assumed_world_se3_cam: &Isometry3<f64>,
) -> Result<Vec<[f32; 2]>> {
    let calib_cam = CalibrationBridge::to_calib_camera(&assumed.inner().external.params)?;
    let cam_se3_table = assumed_world_se3_cam.inverse() * assumed.inner().world_se3_table;
    let mut out = Vec::with_capacity(pts_table_mm.len());
    for p in pts_table_mm {
        let p_tbl = Point3::new(mm_to_m(f64::from(p.x)), mm_to_m(f64::from(p.y)), 0.0);
        let p_cam = cam_se3_table * p_tbl;
        if let Some(uv) = calib_cam.project_point(&p_cam) {
            out.push([uv.x as f32, uv.y as f32]);
        }
    }
    Ok(out)
}

/// Evaluate the unrefined coarse [`PriorProposal`] directly on the assumed workplane (ablation baseline).
pub fn lift_coarse_prior_only(
    image: &Image<u8>,
    assumed: &AssumedCalibration,
    assumed_world_se3_ext_cam: &Isometry3<f64>,
    prior: &PriorProposal,
    offset_mm: f32,
) -> Result<HybridAcquisitionOutcome> {
    let prior_px = canonical_curve_from_proposal(prior)?;
    let ext = &assumed.inner().external;
    let vm_cam = CalibrationBridge::to_vm_camera(&ext.params)?;
    let vm_pose = CalibrationBridge::world_poses_to_vm_pose3(
        assumed_world_se3_ext_cam,
        &assumed.inner().world_se3_table,
    );
    let plane = Plane3::xy();

    let prior_table_mm = prior_px.to_plane(&vm_cam, &vm_pose, &plane)?;
    let offset_table_mm = prior_table_mm.offset(offset_mm, &OffsetConfig::default())?;
    let offset_px = project_table_points_to_overlay_px(
        &offset_table_mm.points,
        assumed,
        assumed_world_se3_ext_cam,
    )?;

    let overlay = OverlaySnapshot2D {
        width: image.width() as u32,
        height: image.height() as u32,
        polylines: vec![
            OverlayPolyline2D {
                label: "semantic_prior".to_owned(),
                points: prior_px.points().iter().map(|p| [p.x, p.y]).collect(),
                closed: prior.closed,
            },
            OverlayPolyline2D {
                label: "offset_contour".to_owned(),
                points: offset_px,
                closed: offset_table_mm.closed,
            },
        ],
        points: Vec::new(),
    };

    Ok(HybridAcquisitionOutcome {
        prior: prior.clone(),
        prior_table_mm: prior_table_mm.clone(),
        refined_table_mm: prior_table_mm,
        offset_table_mm,
        diagnostics: ContourDiagnostics {
            threshold_used: 0,
            outer_loops: 1,
            holes_detected: 0,
            clipped_loops: 0,
            distractors_ignored: 0,
            hint_missed_fallback: false,
            staircase_vertices: prior.boundary_px.len(),
            refined_stations: prior.boundary_px.len(),
            support: prior.confidence,
            residual_rms_px: 0.0,
            offset_valid: true,
            offset_defects: Vec::new(),
        },
        mean_refinement_shift_px: 0.0,
        overlay,
    })
}

/// Deterministic two-pass subpixel edge extraction seeded by an exchangeable [`PriorProposal`].
///
/// The provider supplies only coarse pixel vertices; this function locks them onto subpixel
/// intensity gradients using [`EdgeTracker`] and lifts both coarse and refined curves to the table plane.
pub fn extract_contour_from_prior(
    image: &Image<u8>,
    assumed: &AssumedCalibration,
    assumed_world_se3_ext_cam: &Isometry3<f64>,
    prior: &PriorProposal,
    offset_mm: f32,
    cfg: &HybridPriorConfig,
) -> Result<HybridAcquisitionOutcome> {
    let prior_px = canonical_curve_from_proposal(prior)?;

    let base_caliper = EdgeCaliper {
        half_width: cfg.caliper_half_width,
        threshold: cfg.caliper_threshold,
        ..EdgeCaliper::default()
    };

    let polarity = if cfg.rising_polarity {
        PolaritySelect::Rising
    } else {
        PolaritySelect::Any
    };
    let base_cfg = EdgeTrackConfig::new(polarity);
    let pass1_cfg = EdgeTrackConfig {
        spacing: cfg.spacing_px.max(2.0),
        max_offset: cfg.coarse_search_px,
        caliper: base_caliper,
        tuning: EdgeTrackTuning {
            tension_px: 1.5,
            bending_px: 1.5,
            min_support: 0.35,
            ..base_cfg.tuning
        },
        ..base_cfg
    };
    let pass2_cfg = EdgeTrackConfig {
        spacing: (cfg.spacing_px * 0.75).max(2.0),
        max_offset: cfg.fine_search_px,
        caliper: base_caliper,
        tuning: EdgeTrackTuning {
            tension_px: cfg.tension_px,
            bending_px: cfg.bending_px,
            min_support: cfg.min_support,
            ..base_cfg.tuning
        },
        ..base_cfg
    };

    let mut tracker = EdgeTracker::new(pass1_cfg)?;
    let pass1 = tracker.track(image, &prior_px, None)?;
    tracker.set_config(pass2_cfg)?;
    let pass2 = tracker.track(image, &pass1.curve, None)?;

    if pass2.summary.reject.is_some() || pass2.summary.support < cfg.min_support {
        return Err(PerceptionError::NoValidFeature(format!(
            "Hybrid EdgeTracker rejected contour (provider={}, support={:.2}, reject={:?})",
            prior.provider, pass2.summary.support, pass2.summary.reject
        )));
    }

    // Measure average refinement correction relative to initial coarse prior vertices.
    let shift_sum: f64 = pass2
        .stations
        .iter()
        .filter_map(|st| st.hit.ok())
        .map(|h| {
            prior_px
                .points()
                .iter()
                .map(|p| f64::from((h.edge.p.x - p.x).hypot(h.edge.p.y - p.y)))
                .fold(f64::INFINITY, f64::min)
        })
        .sum();
    let hit_cnt = pass2
        .stations
        .iter()
        .filter(|st| st.hit.is_ok())
        .count()
        .max(1) as f64;
    let mean_refinement_shift_px = shift_sum / hit_cnt;

    let ext = &assumed.inner().external;
    let vm_cam = CalibrationBridge::to_vm_camera(&ext.params)?;
    let vm_pose = CalibrationBridge::world_poses_to_vm_pose3(
        assumed_world_se3_ext_cam,
        &assumed.inner().world_se3_table,
    );
    let plane = Plane3::xy();

    let prior_table_mm = prior_px.to_plane(&vm_cam, &vm_pose, &plane)?;
    let refined_table_mm = pass2.curve.to_plane(&vm_cam, &vm_pose, &plane)?;
    let offset_table_mm = refined_table_mm.offset(offset_mm, &OffsetConfig::default())?;
    let offset_px = project_table_points_to_overlay_px(
        &offset_table_mm.points,
        assumed,
        assumed_world_se3_ext_cam,
    )?;

    let offset_defects = offset_table_mm
        .defects
        .iter()
        .map(|d| match d.kind {
            OffsetDefectKind::Fold => "fold".to_owned(),
            OffsetDefectKind::SelfIntersection => "self_intersection".to_owned(),
            OffsetDefectKind::Collapse => "collapse".to_owned(),
            _ => "unknown".to_owned(),
        })
        .collect::<Vec<_>>();

    let overlay = OverlaySnapshot2D {
        width: image.width() as u32,
        height: image.height() as u32,
        polylines: vec![
            OverlayPolyline2D {
                label: "semantic_prior".to_owned(),
                points: prior_px.points().iter().map(|p| [p.x, p.y]).collect(),
                closed: prior.closed,
            },
            OverlayPolyline2D {
                label: "refined_edge".to_owned(),
                points: pass2.curve.points().iter().map(|p| [p.x, p.y]).collect(),
                closed: prior.closed,
            },
            OverlayPolyline2D {
                label: "offset_contour".to_owned(),
                points: offset_px,
                closed: offset_table_mm.closed,
            },
        ],
        points: pass2
            .stations
            .iter()
            .map(|st| match st.hit {
                Ok(h) => OverlayPoint2D {
                    u: h.edge.p.x,
                    v: h.edge.p.y,
                    valid: true,
                },
                Err(_) => OverlayPoint2D {
                    u: st.point.x,
                    v: st.point.y,
                    valid: false,
                },
            })
            .collect(),
    };

    Ok(HybridAcquisitionOutcome {
        prior: prior.clone(),
        prior_table_mm,
        refined_table_mm,
        diagnostics: ContourDiagnostics {
            threshold_used: 0,
            outer_loops: 1,
            holes_detected: 0,
            clipped_loops: 0,
            distractors_ignored: 0,
            hint_missed_fallback: false,
            staircase_vertices: prior.boundary_px.len(),
            refined_stations: pass2.stations.len(),
            support: pass2.summary.support,
            residual_rms_px: pass2.summary.residual_rms,
            offset_valid: offset_table_mm.is_valid(),
            offset_defects,
        },
        offset_table_mm,
        mean_refinement_shift_px,
        overlay,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn flattening_removes_a_linear_illumination_tilt() {
        let (w, h) = (320usize, 240usize);
        let mut data = Vec::with_capacity(w * h);
        for y in 0..h {
            for x in 0..w {
                let bg = 60.0 + 0.25 * x as f64;
                let part = (100..180).contains(&x) && (80..150).contains(&y);
                data.push((bg + if part { 45.0 } else { 0.0 }) as u8);
            }
        }
        let img = Image::from_vec(w, h, data).unwrap();
        let flat = flatten_illumination(&img, &FlattenConfig::default());
        let at = |x: usize, y: usize| i32::from(flat.data()[y * w + x]);
        // Background is level across the field; the part stands 45 DN above it.
        assert!(
            (at(10, 20) - at(300, 220)).abs() <= 2,
            "{} {}",
            at(10, 20),
            at(300, 220)
        );
        assert!((at(140, 115) - at(140, 200) - 45).abs() <= 2);
    }

    #[test]
    fn shape_descriptor_is_rotation_invariant_and_separates_square_from_bar() {
        let rect = |w: f32, h: f32, deg: f32| -> Vec<Point2f> {
            let (s, c) = deg.to_radians().sin_cos();
            [(-w, -h), (w, -h), (w, h), (-w, h)]
                .iter()
                .map(|&(x, y)| {
                    Point2f::new(50.0 + 0.5 * (c * x - s * y), 70.0 + 0.5 * (s * x + c * y))
                })
                .collect()
        };
        let sq = ShapeDescriptor::of_polygon(&rect(40.0, 40.0, 0.0)).unwrap();
        assert!((sq.area_px - 1600.0).abs() < 1e-2);
        assert!((sq.compactness - std::f64::consts::PI / 4.0).abs() < 1e-4);
        assert!((sq.hu1 - 1.0 / 6.0).abs() < 1e-4);
        let sq_rot = ShapeDescriptor::of_polygon(&rect(40.0, 40.0, 33.0)).unwrap();
        assert!(sq.distance(&sq_rot) < 1e-3);
        // Reversed winding gives the same descriptor.
        let mut rev = rect(40.0, 40.0, 33.0);
        rev.reverse();
        assert!(sq.distance(&ShapeDescriptor::of_polygon(&rev).unwrap()) < 1e-3);
        // Same area, different shape.
        let bar = ShapeDescriptor::of_polygon(&rect(160.0, 10.0, 0.0)).unwrap();
        assert!((bar.area_px - sq.area_px).abs() < 1e-2);
        assert!(bar.distance(&sq) > 1.0);
    }

    #[test]
    fn prior_json_written_before_the_anchor_field_was_removed_still_loads() {
        let json = r#"{
            "provider": "legacy", "model_version": "v0", "license": "n/a",
            "wall_ms": 0.0, "confidence": 0.5,
            "boundary_px": [[0.0, 0.0], [1.0, 0.0], [1.0, 1.0]],
            "closed": true, "semantic_anchor_px": [0.5, 0.5]
        }"#;
        let provider = JsonFilePriorProvider::from_json_str(json).unwrap();
        assert_eq!(provider.name(), "legacy");
    }

    #[test]
    fn glare_suppress_recovers_part_with_boundary_glare_spot() {
        let (w, h) = (240usize, 180usize);
        let draw_scene = |with_glare: bool| -> Image<u8> {
            let mut data = Vec::with_capacity(w * h);
            for y in 0..h {
                for x in 0..w {
                    let in_part = (70..150).contains(&x) && (50..120).contains(&y);
                    let mut v = if in_part { 155.0 } else { 70.0 };
                    if with_glare {
                        let dx = x as f64 - 110.0;
                        let dy = y as f64 - 50.0;
                        v += 170.0 * (-(dx * dx + dy * dy) / (2.0 * 14.0 * 14.0)).exp();
                    }
                    data.push(v.clamp(0.0, 255.0) as u8);
                }
            }
            Image::from_vec(w, h, data).unwrap()
        };

        let ref_img = draw_scene(false);
        let glare_img = draw_scene(true);

        let otsu = ClassicalOtsuProvider {
            strict_hint: true,
            flatten: Some(FlattenConfig::default()),
            glare_suppress: Some(GlareSuppressConfig::default()),
            ..ClassicalOtsuProvider::default()
        };
        let prop = otsu
            .propose(
                &glare_img,
                &TaskPrompt {
                    reference_hint_px: Some([110.0, 90.0]),
                    ..TaskPrompt::default()
                },
            )
            .expect("glare-suppressed Otsu finds part");
        assert!(prop.boundary_px.len() >= 4);

        let matcher =
            OutlineMatchPriorProvider::teach(&ref_img, Some(FlattenConfig::default()), Some(225))
                .expect("teach outline matcher");
        let matched = matcher
            .propose(&glare_img, &TaskPrompt::default())
            .expect("outline matcher locates part under glare");
        assert!(matched.confidence >= 0.45);
        assert!(matched.boundary_px.len() >= 4);
    }
}
