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
//! No learned model is integrated. The providers in this module are:
//!
//! - [`ClassicalOtsuProvider`] — classical thresholding, computed from the image.
//! - [`PerturbedMaskPriorProvider`] — a **simulation** of a coarse segmenter: it perturbs a
//!   polygon handed to it by the evaluation harness, which derives that polygon from ground
//!   truth. It never looks at the image.
//! - [`JsonFilePriorProvider`] — replays a stored [`PriorProposal`]; the files bundled under
//!   `assets/priors/` were written from the simulated provider above.
//! - `HttpPriorClient` (feature `ml-bridge`) — transport to the Python sidecar, whose only
//!   implemented backend is a NumPy threshold baseline.
//!
//! Results obtained with the simulated or frozen-simulated prior measure the classical
//! refinement stage given a coarse boundary of a chosen error level. They are not evidence
//! about any learned model. See `docs/dev/adr/0008-fidelity-vocabulary.md`.

use std::path::Path;
use std::time::Instant;

use nalgebra::{Isometry3, Point3};
use serde::{Deserialize, Serialize};
use vg_core::frames::mm_to_m;
use vg_core::{
    AssumedCalibration, CalibrationBridge, DeterministicRng, OverlayPoint2D, OverlayPolyline2D,
    OverlaySnapshot2D,
};
use vision_metrology::contour::{Connectivity, simplify_polyline_rdp};
use vision_metrology::curve::{Curve, OffsetConfig, OffsetCurve, OffsetDefectKind};
use vision_metrology::measure::{
    EdgeCaliper, EdgeTrackConfig, EdgeTrackTuning, EdgeTracker, PolaritySelect,
};
use vision_metrology::metric::Plane3;
use vision_metrology::segment::{LoopKind, boundaries_of_mask, otsu_threshold, threshold_binary};
use vision_metrology::{Image, Point2f};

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
    /// Human-readable provenance badge string.
    #[must_use]
    pub fn provenance_label(&self) -> String {
        format!(
            "{} · {} · {} ({:.1} ms)",
            self.provider, self.model_version, self.license, self.wall_ms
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

/// Pure-Rust classical Otsu + connected-components prior baseline.
#[derive(Clone, Debug)]
pub struct ClassicalOtsuProvider {
    /// Minimum outer-loop area in pixels.
    pub min_area_px: f64,
    /// RDP simplification tolerance in pixels.
    pub rdp_eps_px: f32,
    /// Optional fixed threshold instead of Otsu.
    pub threshold_override: Option<u8>,
}

impl Default for ClassicalOtsuProvider {
    fn default() -> Self {
        Self {
            min_area_px: 150.0,
            rdp_eps_px: 0.9,
            threshold_override: None,
        }
    }
}

impl RegionPriorProvider for ClassicalOtsuProvider {
    fn name(&self) -> &str {
        "classical_otsu"
    }

    fn propose(&self, image: &Image<u8>, prompt: &TaskPrompt) -> Result<PriorProposal> {
        let t0 = Instant::now();
        let thresh = self
            .threshold_override
            .unwrap_or_else(|| otsu_threshold(image));
        let mask = threshold_binary(image, thresh);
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
            candidates
                .iter()
                .copied()
                .find(|l| point_in_poly_f32(hint, &l.points))
                .unwrap_or_else(|| {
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
            model_version: "otsu-c8-v1".to_owned(),
            license: "MIT-OR-Apache-2.0".to_owned(),
            wall_ms: t0.elapsed().as_secs_f64() * 1000.0,
            confidence: 0.85,
            boundary_px,
            closed: prompt.target_closed,
        })
    }
}

/// Provider label emitted by [`PerturbedMaskPriorProvider`].
pub const TRUTH_PERTURBED_SIM_PROVIDER: &str = "truth_perturbed_sim";
/// Algorithm version tag emitted by [`PerturbedMaskPriorProvider`]; it names no real model.
pub const TRUTH_PERTURBED_SIM_VERSION: &str = "normal-jitter-bias-wobble-v1";
/// License field emitted by [`PerturbedMaskPriorProvider`]: there is no model to license.
pub const TRUTH_PERTURBED_SIM_LICENSE: &str = "n/a";

/// Deterministic **simulation** of a coarse segmenter: perturbs a supplied polygon along
/// its local normals with a constant bias, Gaussian jitter and a low-frequency wobble.
///
/// This is not a learned model and does not look at the image. The evaluation harness
/// (`vg-eval`) builds `base_boundary_px` by projecting the true workpiece boundary through
/// the true calibration, so the output is derived from ground truth and then degraded.
/// The subpixel refinement that follows receives only the degraded polygon and the image.
/// Results that use this provider characterise the refinement stage under a coarse prior of
/// this error level; they must not be reported as learned-perception evidence.
#[derive(Clone, Debug)]
pub struct PerturbedMaskPriorProvider {
    /// Unperturbed pixel polygon supplied by the caller (truth-derived in `vg-eval`).
    pub base_boundary_px: Vec<[f32; 2]>,
    /// Whether the contour is closed.
    pub closed: bool,
    /// Deterministic RNG seed.
    pub seed: u64,
    /// Zero-mean normal jitter standard deviation (px).
    pub jitter_std_px: f32,
    /// Constant outward dilation/erosion bias (px).
    pub radial_bias_px: f32,
    /// Optional smooth low-frequency harmonic wobble amplitude (px).
    pub wobble_amp_px: f32,
    /// Provenance provider label.
    pub provider_label: String,
}

impl PerturbedMaskPriorProvider {
    /// Construct the simulator with its default error level: 3.6 px constant normal bias,
    /// 3.0 px Gaussian normal jitter (1 sigma) and a 2.2 px three-lobe wobble.
    #[must_use]
    pub fn new(base_boundary_px: Vec<[f32; 2]>, closed: bool, seed: u64) -> Self {
        Self {
            base_boundary_px,
            closed,
            seed,
            jitter_std_px: 3.0,
            radial_bias_px: 3.6,
            wobble_amp_px: 2.2,
            provider_label: TRUTH_PERTURBED_SIM_PROVIDER.to_owned(),
        }
    }
}

impl RegionPriorProvider for PerturbedMaskPriorProvider {
    fn name(&self) -> &str {
        &self.provider_label
    }

    fn propose(&self, _image: &Image<u8>, _prompt: &TaskPrompt) -> Result<PriorProposal> {
        let t0 = Instant::now();
        let n = self.base_boundary_px.len();
        if n < 3 {
            return Err(PerceptionError::NoValidFeature(
                "PerturbedMaskPriorProvider requires at least 3 points".to_owned(),
            ));
        }

        let mut rng = DeterministicRng::new(self.seed);
        let phase = rng.uniform_range(0.0, std::f64::consts::TAU);
        let mut boundary_px = Vec::with_capacity(n);

        for i in 0..n {
            let p_prev = self.base_boundary_px[(i + n - 1) % n];
            let p_curr = self.base_boundary_px[i];
            let p_next = self.base_boundary_px[(i + 1) % n];
            let tx = p_next[0] - p_prev[0];
            let ty = p_next[1] - p_prev[1];
            let tlen = tx.hypot(ty).max(1e-6);
            // Right/left unit normal in image pixels
            let nx = -ty / tlen;
            let ny = tx / tlen;
            let angle = 2.0 * std::f64::consts::PI * (i as f64 / n as f64);
            let wobble = f64::from(self.wobble_amp_px) * (3.0 * angle + phase).sin();
            let noise = rng.normal(
                f64::from(self.radial_bias_px),
                f64::from(self.jitter_std_px),
            );
            let offset = (noise + wobble) as f32;
            boundary_px.push([p_curr[0] + offset * nx, p_curr[1] + offset * ny]);
        }

        Ok(PriorProposal {
            provider: self.provider_label.clone(),
            model_version: TRUTH_PERTURBED_SIM_VERSION.to_owned(),
            license: TRUTH_PERTURBED_SIM_LICENSE.to_owned(),
            wall_ms: t0.elapsed().as_secs_f64() * 1000.0,
            confidence: 0.91,
            boundary_px,
            closed: self.closed,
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
/// The sidecar currently implements only a NumPy threshold backend (no learned model).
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
    fn simulated_provider_declares_itself_as_simulation_and_names_no_model() {
        let base = vec![[10.0, 10.0], [40.0, 10.0], [40.0, 30.0], [10.0, 30.0]];
        let provider = PerturbedMaskPriorProvider::new(base, true, 7);
        let img = Image::from_vec(4, 4, vec![0u8; 16]).unwrap();
        let p = provider.propose(&img, &TaskPrompt::default()).unwrap();
        assert_eq!(p.provider, TRUTH_PERTURBED_SIM_PROVIDER);
        assert_eq!(p.model_version, TRUTH_PERTURBED_SIM_VERSION);
        assert_eq!(p.license, TRUTH_PERTURBED_SIM_LICENSE);
        let label = p.provenance_label().to_lowercase();
        for model in ["sam", "dino", "neural", "apache"] {
            assert!(!label.contains(model), "label `{label}` mentions `{model}`");
        }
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
}
