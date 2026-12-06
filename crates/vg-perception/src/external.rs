//! External-camera localization: LSD-like gradient-region straight-line extraction (E1)
//! and unknown planar contour extraction + metric offsetting (E2 / E4 initialization).

use nalgebra::{Isometry3, Point3};
use serde::{Deserialize, Serialize};
use vg_core::frames::mm_to_m;
use vg_core::{
    AssumedCalibration, CalibrationBridge, OverlayPoint2D, OverlayPolyline2D, OverlaySnapshot2D,
};
use vision_metrology::contour::{Connectivity, simplify_polyline_rdp};
use vision_metrology::curve::{Curve, OffsetConfig, OffsetCurve, OffsetDefectKind};
use vision_metrology::lsd::{LsdConfig, LsdDetector};
use vision_metrology::measure::{EdgeTrackConfig, EdgeTrackTuning, EdgeTracker, PolaritySelect};
use vision_metrology::metric::{Plane3, pixel_to_plane};
use vision_metrology::segment::{LoopKind, boundaries_of_mask, otsu_threshold, threshold_binary};
use vision_metrology::{Image, Point2f};

use crate::error::{PerceptionError, Result};

/// Metric straight-line segment extracted from an external camera image (E1) via
/// `vision_metrology::lsd::LsdDetector` (an LSD-like gradient-region detector).
#[derive(Clone, Debug)]
pub struct ExtractedLine {
    /// Start point in world metres on the assumed table plane.
    pub start_world_m: [f64; 3],
    /// End point in world metres on the assumed table plane.
    pub end_world_m: [f64; 3],
    /// Unit tangent in world XY.
    pub tangent_world: [f64; 2],
    /// Segment length on the assumed plane (mm).
    pub length_mm: f64,
    /// `log10(NFA)` significance from LSD.
    pub log10_nfa: f32,
    /// Pixel overlay for inspection.
    pub overlay: OverlaySnapshot2D,
}

/// Extract the dominant straight line segment from an external image using `LsdDetector`
/// (an LSD-like gradient-region line segment detector) and lift its endpoints onto the
/// assumed workplane via `CalibrationBridge`.
pub fn extract_line_lsd(
    image: &Image<u8>,
    assumed: &AssumedCalibration,
    assumed_world_se3_ext_cam: &Isometry3<f64>,
) -> Result<ExtractedLine> {
    let mut detector = LsdDetector::new();
    let cfg = LsdConfig {
        min_length: 30.0,
        ..LsdConfig::default()
    };
    let segments = detector.detect(image.as_view(), &cfg);
    let best = segments
        .into_iter()
        .max_by(|a, b| a.length.total_cmp(&b.length))
        .ok_or_else(|| PerceptionError::NoValidFeature("LSD found no line segment".to_owned()))?;

    let ext = &assumed.inner().external;
    let vm_cam = CalibrationBridge::to_vm_camera(&ext.params)?;
    let vm_pose = CalibrationBridge::world_poses_to_vm_pose3(
        assumed_world_se3_ext_cam,
        &assumed.inner().world_se3_table,
    );
    let plane = Plane3::xy();

    let p1_mm = pixel_to_plane(&vm_cam, &vm_pose, &plane, best.p1)
        .ok_or_else(|| PerceptionError::NoValidFeature("p1 does not intersect plane".to_owned()))?;
    let p2_mm = pixel_to_plane(&vm_cam, &vm_pose, &plane, best.p2)
        .ok_or_else(|| PerceptionError::NoValidFeature("p2 does not intersect plane".to_owned()))?;

    let mut start_world_m = assumed.inner().world_se3_table
        * Point3::new(
            mm_to_m(f64::from(p1_mm.x)),
            mm_to_m(f64::from(p1_mm.y)),
            0.0,
        );
    let mut end_world_m = assumed.inner().world_se3_table
        * Point3::new(
            mm_to_m(f64::from(p2_mm.x)),
            mm_to_m(f64::from(p2_mm.y)),
            0.0,
        );
    // Canonicalize travel direction along +X_world when horizontal.
    if end_world_m.x < start_world_m.x {
        std::mem::swap(&mut start_world_m, &mut end_world_m);
    }

    let dx = end_world_m.x - start_world_m.x;
    let dy = end_world_m.y - start_world_m.y;
    let len_m = dx.hypot(dy).max(1e-9);
    let tangent_world = [dx / len_m, dy / len_m];

    let overlay = OverlaySnapshot2D {
        width: image.width() as u32,
        height: image.height() as u32,
        polylines: vec![OverlayPolyline2D {
            label: "lsd_line".to_owned(),
            points: vec![[best.p1.x, best.p1.y], [best.p2.x, best.p2.y]],
            closed: false,
        }],
        points: vec![
            OverlayPoint2D {
                u: best.p1.x,
                v: best.p1.y,
                valid: true,
            },
            OverlayPoint2D {
                u: best.p2.x,
                v: best.p2.y,
                valid: true,
            },
        ],
    };

    Ok(ExtractedLine {
        start_world_m: [start_world_m.x, start_world_m.y, start_world_m.z],
        end_world_m: [end_world_m.x, end_world_m.y, end_world_m.z],
        tangent_world,
        length_mm: vg_core::m_to_mm(len_m),
        log10_nfa: best.nfa,
        overlay,
    })
}

const fn default_true() -> bool {
    true
}

/// Configuration for [`extract_unknown_contour`].
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct ContourExtractConfig {
    /// Minimum outer-loop area in pixels to qualify as a target part.
    pub min_area_px: f64,
    /// RDP simplification tolerance in pixels before two-pass `EdgeTracker`.
    pub rdp_eps_px: f32,
    /// Minimum station support fraction in `[0, 1]` required for acceptance.
    pub min_support: f32,
    /// Optional binary threshold override (`None` uses Otsu thresholding).
    pub threshold_override: Option<u8>,
    /// When `true` (default) and `prompt_px` is supplied, return an error if no component
    /// contains the prompt rather than silently falling back to the largest loop.
    #[serde(default = "default_true")]
    pub strict_hint: bool,
}

impl Default for ContourExtractConfig {
    fn default() -> Self {
        Self {
            min_area_px: 150.0,
            rdp_eps_px: 0.75,
            min_support: 0.70,
            threshold_override: None,
            strict_hint: true,
        }
    }
}

/// Explicit topology, refinement, and offset-validity diagnostics (E2).
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct ContourDiagnostics {
    /// Otsu or configured threshold used for initial mask.
    pub threshold_used: u8,
    /// Number of unclipped outer loops detected.
    pub outer_loops: usize,
    /// Number of internal hole loops detected inside outer loops.
    pub holes_detected: usize,
    /// Number of loops clipped by image border.
    pub clipped_loops: usize,
    /// Number of smaller/unselected outer loops ignored as distractors.
    pub distractors_ignored: usize,
    /// True if `prompt_px` missed every component and fell back to largest (`strict_hint = false`).
    #[serde(default)]
    pub hint_missed_fallback: bool,
    /// Raw staircase vertex count.
    pub staircase_vertices: usize,
    /// Refined `EdgeTracker` station count.
    pub refined_stations: usize,
    /// Station support fraction from pass 2 of `EdgeTracker`.
    pub support: f32,
    /// Residual RMS (pixels) from pass 2 of `EdgeTracker`.
    pub residual_rms_px: f32,
    /// Whether the metric offset curve had zero folds/self-intersections.
    pub offset_valid: bool,
    /// Recorded offset defect kinds (`"fold"`, `"self_intersection"`, `"collapse"`).
    pub offset_defects: Vec<String>,
}

/// Extracted unknown planar contour and metric offset path on the assumed table plane.
#[derive(Clone, Debug)]
pub struct ExtractedContour {
    /// Raw mask staircase mapped onto the assumed workplane (mm).
    pub staircase_table_mm: Curve,
    /// Subpixel-refined closed boundary on the assumed workplane (mm).
    pub refined_table_mm: Curve,
    /// Signed offset inspection path on the assumed workplane (mm).
    pub offset_table_mm: OffsetCurve,
    /// Topology and metrology diagnostics.
    pub diagnostics: ContourDiagnostics,
    /// Pixel-space overlay snapshot for replay/Studio.
    pub overlay: OverlaySnapshot2D,
}

fn point_in_poly(p: [f32; 2], poly: &[Point2f]) -> bool {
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

/// Extract an unknown planar contour from an external camera grayscale image using
/// Otsu segmentation -> `boundaries_of_mask` -> RDP simplification -> two-pass
/// `EdgeTracker` -> `Curve::to_plane` -> `Curve::offset`.
pub fn extract_unknown_contour(
    image: &Image<u8>,
    assumed: &AssumedCalibration,
    assumed_world_se3_ext_cam: &Isometry3<f64>,
    prompt_px: Option<[f32; 2]>,
    offset_mm: f32,
    cfg: &ContourExtractConfig,
) -> Result<ExtractedContour> {
    let thresh = cfg
        .threshold_override
        .unwrap_or_else(|| otsu_threshold(image));
    let mask = threshold_binary(image, thresh);
    let loops = boundaries_of_mask(&mask, Connectivity::C8);

    let holes_detected = loops.iter().filter(|l| l.kind == LoopKind::Hole).count();
    let clipped_loops = loops.iter().filter(|l| l.is_clipped()).count();
    let candidates: Vec<_> = loops
        .iter()
        .filter(|l| {
            l.kind == LoopKind::Outer && !l.is_clipped() && l.signed_area().abs() >= cfg.min_area_px
        })
        .collect();

    if candidates.is_empty() {
        return Err(PerceptionError::NoValidFeature(format!(
            "no unclipped outer loop with area >= {} px (clipped={clipped_loops})",
            cfg.min_area_px
        )));
    }

    let mut hint_missed_fallback = false;
    let selected = if let Some(prompt) = prompt_px {
        if let Some(found) = candidates
            .iter()
            .copied()
            .find(|l| point_in_poly(prompt, &l.points))
        {
            found
        } else if cfg.strict_hint {
            return Err(PerceptionError::NoValidFeature(format!(
                "extract_unknown_contour: no component contains prompt [{:.1}, {:.1}]",
                prompt[0], prompt[1]
            )));
        } else {
            hint_missed_fallback = true;
            candidates
                .iter()
                .copied()
                .max_by(|a, b| a.signed_area().abs().total_cmp(&b.signed_area().abs()))
                .expect("non-empty")
        }
    } else {
        candidates
            .iter()
            .copied()
            .max_by(|a, b| a.signed_area().abs().total_cmp(&b.signed_area().abs()))
            .expect("non-empty")
    };

    let distractors_ignored = candidates.len().saturating_sub(1);
    let staircase_px = Curve::closed(selected.points.clone())?;
    let staircase_px = if staircase_px.signed_area().unwrap_or(0.0) < 0.0 {
        staircase_px.reversed()
    } else {
        staircase_px
    };

    let kept_idx = simplify_polyline_rdp(staircase_px.points(), cfg.rdp_eps_px);
    let mut prior = Curve::closed(kept_idx.iter().map(|&i| staircase_px.points()[i]).collect())?;
    if prior.signed_area().unwrap_or(0.0) < 0.0 {
        prior = prior.reversed();
    }

    // Two-pass closed EdgeTracker: free pass removes staircase polygon corners, second pass smooths.
    let base_cfg = EdgeTrackConfig::new(PolaritySelect::Rising);
    let rough_cfg = EdgeTrackConfig {
        tuning: EdgeTrackTuning {
            bending_px: 1.0,
            ..base_cfg.tuning
        },
        ..base_cfg
    };
    let mut tracker = EdgeTracker::new(rough_cfg)?;
    let pass1 = tracker.track(image, &prior, None)?;
    tracker.set_config(base_cfg)?;
    let pass2 = tracker.track(image, &pass1.curve, None)?;

    if pass2.summary.reject.is_some() || pass2.summary.support < cfg.min_support {
        return Err(PerceptionError::NoValidFeature(format!(
            "EdgeTracker rejected contour (support={:.2}, reject={:?})",
            pass2.summary.support, pass2.summary.reject
        )));
    }

    let ext = &assumed.inner().external;
    let vm_cam = CalibrationBridge::to_vm_camera(&ext.params)?;
    let vm_pose = CalibrationBridge::world_poses_to_vm_pose3(
        assumed_world_se3_ext_cam,
        &assumed.inner().world_se3_table,
    );
    let plane = Plane3::xy();

    let staircase_table_mm = staircase_px.to_plane(&vm_cam, &vm_pose, &plane)?;
    let refined_table_mm = pass2.curve.to_plane(&vm_cam, &vm_pose, &plane)?;
    let offset_table_mm = refined_table_mm.offset(offset_mm, &OffsetConfig::default())?;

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
                label: "raw_mask".to_owned(),
                points: staircase_px.points().iter().map(|p| [p.x, p.y]).collect(),
                closed: true,
            },
            OverlayPolyline2D {
                label: "refined_contour".to_owned(),
                points: pass2.curve.points().iter().map(|p| [p.x, p.y]).collect(),
                closed: true,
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

    Ok(ExtractedContour {
        staircase_table_mm,
        refined_table_mm,
        diagnostics: ContourDiagnostics {
            threshold_used: thresh,
            outer_loops: candidates.len(),
            holes_detected,
            clipped_loops,
            distractors_ignored,
            hint_missed_fallback,
            staircase_vertices: staircase_px.points().len(),
            refined_stations: pass2.stations.len(),
            support: pass2.summary.support,
            residual_rms_px: pass2.summary.residual_rms,
            offset_valid: offset_table_mm.is_valid(),
            offset_defects,
        },
        offset_table_mm,
        overlay,
    })
}

#[cfg(test)]
mod tests {
    use etendue_core::calibration::{DistortionParams, FxFyCxCy, ProjectionParams, SensorParams};
    use nalgebra::Translation3;
    use vg_core::{
        CalibrationSet, CalibrationUncertainty, CameraCalibration, LaserPlaneCalibration,
    };

    use super::*;

    fn flat_plate_image() -> (Image<u8>, AssumedCalibration, Isometry3<f64>) {
        let cam_cal = CameraCalibration {
            params: etendue_core::calibration::CameraParams::new(
                ProjectionParams::Pinhole,
                DistortionParams::None,
                SensorParams::Identity,
                FxFyCxCy {
                    fx: 800.0,
                    fy: 800.0,
                    cx: 160.0,
                    cy: 120.0,
                },
            ),
            resolution: [320, 240],
            parent_se3_camera: Isometry3::from_parts(
                Translation3::new(0.0, 0.0, 0.8),
                nalgebra::UnitQuaternion::from_axis_angle(
                    &nalgebra::Vector3::x_axis(),
                    std::f64::consts::PI,
                ),
            ),
        };
        let ext_pose = cam_cal.parent_se3_camera;
        let assumed = AssumedCalibration::new(CalibrationSet {
            eye_in_hand: cam_cal.clone(),
            external: cam_cal,
            stereo_eih: None,
            stereo_ext: None,
            world_se3_table: Isometry3::identity(),
            uncertainty: CalibrationUncertainty::default(),
            laser_plane: LaserPlaneCalibration::default(),
            version: "test".to_owned(),
        });
        let (w, h) = (320usize, 240usize);
        let mut data = vec![30u8; w * h];
        for y in 70..170 {
            for x in 90..230 {
                data[y * w + x] = 200;
            }
        }
        (Image::from_vec(w, h, data).unwrap(), assumed, ext_pose)
    }

    #[test]
    fn strict_hint_rejects_miss_while_nonstrict_flags_fallback() {
        let (img, assumed, ext_pose) = flat_plate_image();
        let miss_prompt = Some([15.0_f32, 15.0_f32]);

        let strict_res = extract_unknown_contour(
            &img,
            &assumed,
            &ext_pose,
            miss_prompt,
            -2.0,
            &ContourExtractConfig::default(),
        );
        assert!(
            strict_res.is_err(),
            "strict hint should fail on missed component"
        );

        let fallback_cfg = ContourExtractConfig {
            strict_hint: false,
            ..ContourExtractConfig::default()
        };
        let fallback_res =
            extract_unknown_contour(&img, &assumed, &ext_pose, miss_prompt, -2.0, &fallback_cfg)
                .unwrap();
        assert!(fallback_res.diagnostics.hint_missed_fallback);
    }
}
