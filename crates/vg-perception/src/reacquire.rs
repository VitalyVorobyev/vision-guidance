//! Hierarchical 3-tier perception tracking and recovery:
//! - Tier 1: Fast local eye-in-hand `EdgeTracker`
//! - Tier 2: Local inter-frame cross-correlation shift + widened local `EdgeTracker`
//! - Tier 3: Slow asynchronous global `ShapeMatcher` relocalization behind a
//!   geometric consistency gate on native eye-in-hand pixels.

use std::num::NonZeroUsize;

use nalgebra::{Isometry3, Point3};
use serde::{Deserialize, Serialize};
use vg_core::frames::{m_to_mm, mm_to_m};
use vg_core::{AssumedCalibration, CalibrationBridge, ObservationStatus};
use vision_metrology::corr::{DisplacementConfig, displacement};
use vision_metrology::curve::Curve;
use vision_metrology::matching::{
    Contrast, Refinement, ShapeMatcher, ShapeModel, ShapeModelBuilder, ShapeModelConfig,
    ShapeSearchConfig,
};
use vision_metrology::metric::{Plane3, pixel_to_plane};
use vision_metrology::{Image, Point2f, Rect2f};

use crate::error::{PerceptionError, Result};
use crate::eye_in_hand::{LocalTrackOutcome, LocalTrackerConfig, track_local_edge};

/// Global appearance model constructed from initial external acquisition.
#[derive(Clone, Debug)]
pub struct GlobalContourModel {
    shape_model: ShapeModel,
    ref_contour_px: Vec<Point2f>,
}

/// Asynchronous slow global relocalization proposal emitted by Tier-3 `ShapeMatcher`.
#[derive(Clone, Debug)]
pub struct GlobalPoseProposal {
    /// Gradient-orientation similarity score in `[0, 1]`.
    pub score: f32,
    /// Candidate contour transformed into current table coordinates (mm).
    pub proposed_contour_table_mm: Curve,
    /// Mean shift relative to the reference contour in table XY (mm).
    pub shift_table_mm: [f64; 2],
    /// Marker used strictly in evaluation to score false-proposal rejection vs acceptance.
    pub is_synthetic_false: bool,
}

/// Outcome of the Tier-3 geometric consistency gate on native eye-in-hand pixels.
#[derive(Clone, Debug)]
pub enum GlobalVerifyOutcome {
    /// Verified on native eye-in-hand image; update active contour prior and reset EKF.
    Accepted {
        /// Verified updated prior curve in table coordinates (mm).
        updated_prior_table_mm: Curve,
        /// Native local edge tracking result from the verified prior.
        track: Box<LocalTrackOutcome>,
    },
    /// Proposal rejected (does not match native eye-in-hand image geometry).
    Rejected {
        /// Diagnostic rejection reason.
        reason: String,
    },
}

/// Configuration for [`verify_global_proposal`].
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct ReacquireConfig {
    /// Minimum gradient-orientation `ShapeMatcher` score to forward a proposal.
    pub min_shape_score: f32,
    /// Minimum native `EdgeTracker` support required by the geometric gate.
    pub gate_min_support: f32,
    /// Maximum native `EdgeTracker` residual RMS (px) allowed by the geometric gate.
    pub gate_max_residual_rms_px: f32,
    /// Maximum plausible distance from camera XY to proposed contour (mm).
    pub gate_max_jump_mm: f64,
}

impl Default for ReacquireConfig {
    fn default() -> Self {
        Self {
            min_shape_score: 0.55,
            gate_min_support: 0.62,
            gate_max_residual_rms_px: 2.0,
            gate_max_jump_mm: 24.0,
        }
    }
}

/// Result from Tier 1 / Tier 2 hierarchical local tracking.
#[derive(Clone, Debug)]
pub struct HierarchicalTrackOutcome {
    /// Local edge tracking result.
    pub track: LocalTrackOutcome,
    /// Updated prior curve if Tier-2 registration shifted the active curve.
    pub shifted_prior_table_mm: Option<Curve>,
    /// True if Tier-2 registration/widened search recovered tracking after Tier-1 failed.
    pub tier2_recovered: bool,
}

/// Build a `ShapeModel` on the reference external camera image around `prior_table_mm`.
pub fn build_global_contour_model(
    ext_image: &Image<u8>,
    prior_table_mm: &Curve,
    assumed: &AssumedCalibration,
    assumed_world_se3_ext_cam: &Isometry3<f64>,
) -> Result<GlobalContourModel> {
    let ext_spec = &assumed.inner().external;
    let calib_cam = CalibrationBridge::to_calib_camera(&ext_spec.params)?;
    let cam_se3_table = assumed_world_se3_ext_cam.inverse() * assumed.inner().world_se3_table;

    let mut min_u = f32::INFINITY;
    let mut min_v = f32::INFINITY;
    let mut max_u = f32::NEG_INFINITY;
    let mut max_v = f32::NEG_INFINITY;
    let mut ref_contour_px = Vec::with_capacity(prior_table_mm.points().len());

    for p in prior_table_mm.points() {
        let p_cam =
            cam_se3_table * Point3::new(mm_to_m(f64::from(p.x)), mm_to_m(f64::from(p.y)), 0.0);
        if let Some(px) = calib_cam.project_point(&p_cam) {
            let pf = Point2f::new(px.x as f32, px.y as f32);
            min_u = min_u.min(pf.x);
            min_v = min_v.min(pf.y);
            max_u = max_u.max(pf.x);
            max_v = max_v.max(pf.y);
            ref_contour_px.push(pf);
        }
    }
    if ref_contour_px.len() < 8 {
        return Err(PerceptionError::NoValidFeature(
            "reference contour projects with too few points in external image".to_owned(),
        ));
    }

    let pad = 16.0_f32;
    let w = ext_image.width() as f32;
    let h = ext_image.height() as f32;
    let x0 = (min_u - pad).max(2.0);
    let y0 = (min_v - pad).max(2.0);
    let x1 = (max_u + pad).min(w - 2.0);
    let y1 = (max_v + pad).min(h - 2.0);
    let roi = Rect2f {
        x: x0,
        y: y0,
        width: (x1 - x0).max(16.0),
        height: (y1 - y0).max(16.0),
    };

    let cfg = ShapeModelConfig {
        min_contrast: Contrast::FractionOfRange(0.08),
        angle_range: (
            -std::f32::consts::FRAC_PI_4 * 2.0,
            std::f32::consts::FRAC_PI_4 * 2.0,
        ),
        ..ShapeModelConfig::default()
    };
    let mut builder = ShapeModelBuilder::new();
    let shape_model = builder.build(ext_image.as_view(), roi, &cfg)?;

    Ok(GlobalContourModel {
        shape_model,
        ref_contour_px,
    })
}

/// Run slow Tier-3 global relocalization on `ext_image` via `ShapeMatcher`.
pub fn find_global_proposal(
    ext_image: &Image<u8>,
    model: &GlobalContourModel,
    assumed: &AssumedCalibration,
    assumed_world_se3_ext_cam: &Isometry3<f64>,
    cfg: &ReacquireConfig,
) -> Result<Option<GlobalPoseProposal>> {
    let ext_spec = &assumed.inner().external;
    let vm_cam = CalibrationBridge::to_vm_camera(&ext_spec.params)?;
    let vm_pose = CalibrationBridge::world_poses_to_vm_pose3(
        assumed_world_se3_ext_cam,
        &assumed.inner().world_se3_table,
    );

    let search_cfg = ShapeSearchConfig {
        min_score: cfg.min_shape_score,
        max_matches: NonZeroUsize::new(1),
        min_contrast: Contrast::FractionOfRange(0.08),
        refinement: Refinement::Interpolate,
        ..ShapeSearchConfig::default()
    };
    let mut matcher = ShapeMatcher::new();
    let matches = matcher.find(ext_image.as_view(), &model.shape_model, &search_cfg);
    let Some(best) = matches.first() else {
        return Ok(None);
    };

    let mut table_pts = Vec::with_capacity(model.ref_contour_px.len());
    let mut ref_table_pts = Vec::with_capacity(model.ref_contour_px.len());
    for &p_ref in &model.ref_contour_px {
        let p_scene = best.pose * p_ref;
        if let (Some(pt_new), Some(pt_old)) = (
            pixel_to_plane(&vm_cam, &vm_pose, &Plane3::xy(), p_scene),
            pixel_to_plane(&vm_cam, &vm_pose, &Plane3::xy(), p_ref),
        ) {
            table_pts.push(pt_new);
            ref_table_pts.push(pt_old);
        }
    }
    if table_pts.len() < 8 {
        return Ok(None);
    }

    let n = table_pts.len() as f64;
    let mean_dx = table_pts
        .iter()
        .zip(&ref_table_pts)
        .map(|(a, b)| f64::from(a.x - b.x))
        .sum::<f64>()
        / n;
    let mean_dy = table_pts
        .iter()
        .zip(&ref_table_pts)
        .map(|(a, b)| f64::from(a.y - b.y))
        .sum::<f64>()
        / n;

    let proposed = Curve::closed(table_pts)?;
    Ok(Some(GlobalPoseProposal {
        score: best.score,
        proposed_contour_table_mm: proposed,
        shift_table_mm: [mean_dx, mean_dy],
        is_synthetic_false: false,
    }))
}

/// Synthesize a deliberately offset false global proposal (for adversarial gate tests).
pub fn make_adversarial_false_proposal(
    prior_table_mm: &Curve,
    shift_mm: [f64; 2],
    rot_deg: f64,
) -> Result<GlobalPoseProposal> {
    let pts = prior_table_mm.points();
    let n = pts.len().max(1) as f32;
    let cx = pts.iter().map(|p| p.x).sum::<f32>() / n;
    let cy = pts.iter().map(|p| p.y).sum::<f32>() / n;
    let (s, c) = (rot_deg.to_radians() as f32).sin_cos();

    let shifted: Vec<Point2f> = pts
        .iter()
        .map(|p| {
            let rx = p.x - cx;
            let ry = p.y - cy;
            Point2f::new(
                cx + rx * c - ry * s + shift_mm[0] as f32,
                cy + rx * s + ry * c + shift_mm[1] as f32,
            )
        })
        .collect();

    let curve = if prior_table_mm.is_closed() {
        Curve::closed(shifted)?
    } else {
        Curve::open(shifted)?
    };
    Ok(GlobalPoseProposal {
        score: 0.91,
        proposed_contour_table_mm: curve,
        shift_table_mm: shift_mm,
        is_synthetic_false: true,
    })
}

/// Shift every point of `curve` by `delta_mm` in table XY.
pub fn shift_curve_table_mm(curve: &Curve, delta_mm: [f32; 2]) -> Result<Curve> {
    let pts: Vec<Point2f> = curve
        .points()
        .iter()
        .map(|p| Point2f::new(p.x + delta_mm[0], p.y + delta_mm[1]))
        .collect();
    if curve.is_closed() {
        Curve::closed(pts).map_err(Into::into)
    } else {
        Curve::open(pts).map_err(Into::into)
    }
}

/// Hierarchical Tier 1 (`track_local_edge`) -> Tier 2 (`corr::displacement` + wide search).
#[allow(clippy::too_many_arguments)]
pub fn track_hierarchical_edge(
    curr_image: &Image<u8>,
    prev_image: Option<&Image<u8>>,
    assumed: &AssumedCalibration,
    assumed_world_se3_cam_at_capture: &Isometry3<f64>,
    active_prior_table_mm: &Curve,
    hint_s_mm: f64,
    cfg: &LocalTrackerConfig,
) -> Result<HierarchicalTrackOutcome> {
    let tier1 = track_local_edge(
        curr_image,
        assumed,
        assumed_world_se3_cam_at_capture,
        active_prior_table_mm,
        hint_s_mm,
        cfg,
    )?;
    if tier1.status.is_usable() {
        return Ok(HierarchicalTrackOutcome {
            track: tier1,
            shifted_prior_table_mm: None,
            tier2_recovered: false,
        });
    }

    // Tier 2: estimate local pixel displacement against `prev_image` + widen EdgeTracker search.
    let mut candidate_prior = None;
    if let Some(prev) = prev_image {
        let w = curr_image.width() as f32;
        let h = curr_image.height() as f32;
        let disp_cfg = DisplacementConfig {
            window: Rect2f {
                x: w * 0.25,
                y: h * 0.25,
                width: w * 0.5,
                height: h * 0.5,
            },
            search: (24, 24),
            min_score: 0.45,
            ..DisplacementConfig::default()
        };
        if let Ok(disp) = displacement(prev.as_view(), curr_image.as_view(), &disp_cfg) {
            let eih_spec = &assumed.inner().eye_in_hand;
            if let (Ok(vm_cam), cx, cy) = (
                CalibrationBridge::to_vm_camera(&eih_spec.params),
                w * 0.5,
                h * 0.5,
            ) {
                let vm_pose = CalibrationBridge::world_poses_to_vm_pose3(
                    assumed_world_se3_cam_at_capture,
                    &assumed.inner().world_se3_table,
                );
                if let (Some(p0), Some(p1)) = (
                    pixel_to_plane(&vm_cam, &vm_pose, &Plane3::xy(), Point2f::new(cx, cy)),
                    pixel_to_plane(
                        &vm_cam,
                        &vm_pose,
                        &Plane3::xy(),
                        Point2f::new(cx + disp.shift.x, cy + disp.shift.y),
                    ),
                ) {
                    // If image feature shifted by `+disp`, contour on table moved by `-table_shift` (or +table_shift).
                    if let Ok(shifted) =
                        shift_curve_table_mm(active_prior_table_mm, [p1.x - p0.x, p1.y - p0.y])
                    {
                        candidate_prior = Some(shifted);
                    }
                }
            }
        }
    }

    let wide_cfg = LocalTrackerConfig {
        window_half_len_mm: (cfg.window_half_len_mm * 1.35).min(64.0),
        max_offset_px: (cfg.max_offset_px * 1.8).min(48.0),
        min_support: (cfg.min_support * 0.85).max(0.42),
        ..*cfg
    };
    let test_curve = candidate_prior.as_ref().unwrap_or(active_prior_table_mm);
    let tier2 = track_local_edge(
        curr_image,
        assumed,
        assumed_world_se3_cam_at_capture,
        test_curve,
        hint_s_mm,
        &wide_cfg,
    )?;

    if tier2.status.is_usable() {
        Ok(HierarchicalTrackOutcome {
            track: tier2,
            shifted_prior_table_mm: candidate_prior,
            tier2_recovered: true,
        })
    } else {
        Ok(HierarchicalTrackOutcome {
            track: tier1,
            shifted_prior_table_mm: None,
            tier2_recovered: false,
        })
    }
}

/// Geometric Consistency Gate verifying a slow Tier-3 `GlobalPoseProposal`
/// against the live eye-in-hand camera image before updating tracker state.
pub fn verify_global_proposal(
    eih_image: &Image<u8>,
    assumed: &AssumedCalibration,
    assumed_world_se3_cam_at_capture: &Isometry3<f64>,
    proposal: &GlobalPoseProposal,
    cfg: &ReacquireConfig,
) -> Result<GlobalVerifyOutcome> {
    if proposal.score < cfg.min_shape_score {
        return Ok(GlobalVerifyOutcome::Rejected {
            reason: format!(
                "global ShapeMatcher score {:.2} < {:.2}",
                proposal.score, cfg.min_shape_score
            ),
        });
    }

    let cam_in_table = assumed.inner().world_se3_table.inverse() * assumed_world_se3_cam_at_capture;
    let cam_xy_mm = Point2f::new(
        m_to_mm(cam_in_table.translation.vector.x) as f32,
        m_to_mm(cam_in_table.translation.vector.y) as f32,
    );
    let nearest = proposal.proposed_contour_table_mm.nearest(cam_xy_mm, 2.0)?;
    let jump_mm = f64::from((cam_xy_mm - nearest.point).norm());
    if jump_mm > cfg.gate_max_jump_mm {
        return Ok(GlobalVerifyOutcome::Rejected {
            reason: format!(
                "proposed contour {:.1} mm from camera exceeds gate_max_jump {:.1} mm",
                jump_mm, cfg.gate_max_jump_mm
            ),
        });
    }

    let gate_cfg = LocalTrackerConfig {
        window_half_len_mm: 40.0,
        min_support: cfg.gate_min_support,
        max_residual_rms_px: cfg.gate_max_residual_rms_px,
        max_offset_px: 18.0,
        ..LocalTrackerConfig::default()
    };
    let track = track_local_edge(
        eih_image,
        assumed,
        assumed_world_se3_cam_at_capture,
        &proposal.proposed_contour_table_mm,
        f64::from(nearest.s),
        &gate_cfg,
    )?;

    if track.status == ObservationStatus::Valid
        && track
            .observation
            .as_ref()
            .is_some_and(|o| o.support >= f64::from(cfg.gate_min_support))
    {
        Ok(GlobalVerifyOutcome::Accepted {
            updated_prior_table_mm: proposal.proposed_contour_table_mm.clone(),
            track: Box::new(track),
        })
    } else {
        Ok(GlobalVerifyOutcome::Rejected {
            reason: format!(
                "native EdgeTracker consistency check failed (status={:?}, quality={:.2})",
                track.status, track.quality
            ),
        })
    }
}
