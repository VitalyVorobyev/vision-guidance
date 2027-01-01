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
//!   their `provider` / `model_version` fields and in the accompanying manifest. The
//!   interactive transport to the Python sidecar lives in `vg-server` (`ml_bridge`).
//!
//! Results obtained with the simulated or frozen-simulated prior measure the classical
//! refinement stage given a coarse boundary of a chosen error level. They are not evidence
//! about any learned model. See `docs/dev/adr/0008-fidelity-vocabulary.md`.

mod classical;
mod file;
mod preprocess;
mod provider;

pub use classical::{
    ClassicalOtsuProvider, OutlineMatchPriorProvider, ShapeDescriptor, ShapeSelectOtsuProvider,
};
pub use file::JsonFilePriorProvider;
pub use preprocess::{
    FlattenConfig, GlareSuppressConfig, flatten_illumination, otsu_threshold_below,
};
pub use provider::{PriorProposal, RegionPriorProvider, TaskPrompt};

use nalgebra::{Isometry3, Point3};
use serde::{Deserialize, Serialize};
use vg_core::frames::mm_to_m;
use vg_core::{
    AssumedCalibration, CalibrationBridge, OverlayPoint2D, OverlayPolyline2D, OverlaySnapshot2D,
};
use vision_metrology::curve::{Curve, OffsetConfig, OffsetCurve, OffsetDefectKind};
use vision_metrology::measure::{
    EdgeCaliper, EdgeTrackConfig, EdgeTrackTuning, EdgeTracker, PolaritySelect,
};
use vision_metrology::metric::Plane3;
use vision_metrology::{Image, Point2f};

use crate::error::{PerceptionError, Result};
use crate::external::ContourDiagnostics;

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
    let calib_cam = CalibrationBridge::to_calib_camera(&assumed.external_camera()?.params)?;
    let cam_se3_table = assumed_world_se3_cam.inverse() * assumed.world_se3_table()?;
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

fn defect_labels(offset: &OffsetCurve) -> Vec<String> {
    let label = |kind| match kind {
        OffsetDefectKind::Fold => "fold",
        OffsetDefectKind::SelfIntersection => "self_intersection",
        OffsetDefectKind::Collapse => "collapse",
        _ => "unknown",
    };
    offset
        .defects
        .iter()
        .map(|d| label(d.kind).to_owned())
        .collect()
}

/// Evaluate the unrefined coarse [`PriorProposal`] directly on the assumed workplane (ablation baseline).
///
/// # Errors
/// Among others [`PerceptionError::MissingRole`](crate::PerceptionError::MissingRole) without an external camera or a table.
pub fn lift_coarse_prior_only(
    image: &Image<u8>,
    assumed: &AssumedCalibration,
    assumed_world_se3_ext_cam: &Isometry3<f64>,
    prior: &PriorProposal,
    offset_mm: f32,
) -> Result<HybridAcquisitionOutcome> {
    let (ext, world_se3_table) = (assumed.external_camera()?, assumed.world_se3_table()?);
    let prior_px = canonical_curve_from_proposal(prior)?;
    let vm_cam = CalibrationBridge::to_vm_camera(&ext.params)?;
    let vm_pose =
        CalibrationBridge::world_poses_to_vm_pose3(assumed_world_se3_ext_cam, world_se3_table);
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
            offset_valid: offset_table_mm.is_valid(),
            offset_defects: defect_labels(&offset_table_mm),
        },
        offset_table_mm,
        mean_refinement_shift_px: 0.0,
        overlay,
    })
}

/// Deterministic two-pass subpixel edge extraction seeded by an exchangeable [`PriorProposal`].
///
/// The provider supplies only coarse pixel vertices; this function locks them onto subpixel
/// intensity gradients using [`EdgeTracker`] and lifts both coarse and refined curves to the table plane.
///
/// # Errors
/// Among others [`PerceptionError::MissingRole`](crate::PerceptionError::MissingRole) without an external camera or a table.
pub fn extract_contour_from_prior(
    image: &Image<u8>,
    assumed: &AssumedCalibration,
    assumed_world_se3_ext_cam: &Isometry3<f64>,
    prior: &PriorProposal,
    offset_mm: f32,
    cfg: &HybridPriorConfig,
) -> Result<HybridAcquisitionOutcome> {
    let (ext, world_se3_table) = (assumed.external_camera()?, assumed.world_se3_table()?);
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

    let vm_cam = CalibrationBridge::to_vm_camera(&ext.params)?;
    let vm_pose =
        CalibrationBridge::world_poses_to_vm_pose3(assumed_world_se3_ext_cam, world_se3_table);
    let plane = Plane3::xy();

    let prior_table_mm = prior_px.to_plane(&vm_cam, &vm_pose, &plane)?;
    let refined_table_mm = pass2.curve.to_plane(&vm_cam, &vm_pose, &plane)?;
    let offset_table_mm = refined_table_mm.offset(offset_mm, &OffsetConfig::default())?;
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
            offset_defects: defect_labels(&offset_table_mm),
        },
        offset_table_mm,
        mean_refinement_shift_px,
        overlay,
    })
}

#[cfg(test)]
mod tests {
    use etendue_core::calibration::{
        CameraParams, DistortionParams, FxFyCxCy, ProjectionParams, SensorParams,
    };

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

    #[test]
    fn a_collapsed_offset_of_a_coarse_prior_is_not_reported_as_valid() {
        use vg_core::{CalibrationSet, CalibrationUncertainty, CameraCalibration};
        let pose = Isometry3::from_parts(
            nalgebra::Translation3::new(0.0, 0.0, 0.8),
            nalgebra::UnitQuaternion::from_axis_angle(
                &nalgebra::Vector3::x_axis(),
                std::f64::consts::PI,
            ),
        );
        let cam = CameraCalibration {
            params: CameraParams::new(
                ProjectionParams::Pinhole,
                DistortionParams::None,
                SensorParams::Identity,
                FxFyCxCy {
                    fx: 400.0,
                    fy: 400.0,
                    cx: 160.0,
                    cy: 120.0,
                },
            ),
            resolution: [320, 240],
            parent_se3_camera: pose,
        };
        let assumed = AssumedCalibration::new(
            CalibrationSet::new("test", CalibrationUncertainty::default())
                .with_wrist_camera(cam.clone())
                .with_external_camera(cam)
                .with_table(Isometry3::identity()),
        );
        // 40 px at 0.5 px/mm: a square of 80 mm.
        let prior = PriorProposal {
            provider: "test".to_owned(),
            model_version: "v0".to_owned(),
            license: "n/a".to_owned(),
            wall_ms: 0.0,
            confidence: 1.0,
            boundary_px: vec![
                [140.0, 100.0],
                [180.0, 100.0],
                [180.0, 140.0],
                [140.0, 140.0],
            ],
            closed: true,
        };
        let image = Image::from_vec(320, 240, vec![0_u8; 320 * 240]).unwrap();
        let mut collapsed = 0;
        for offset_mm in [-60.0, -5.0, 5.0, 60.0] {
            let Ok(out) = lift_coarse_prior_only(&image, &assumed, &pose, &prior, offset_mm) else {
                continue;
            };
            let valid = out.offset_table_mm.is_valid();
            assert_eq!(out.diagnostics.offset_valid, valid, "{offset_mm} mm");
            assert_eq!(out.diagnostics.offset_defects.is_empty(), valid);
            collapsed += usize::from(!valid);
        }
        assert_eq!(collapsed, 1);
    }
}
