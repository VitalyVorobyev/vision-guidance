//! Planar pose of a part of known shape from one eye-in-hand image (roadmap item G1).
//!
//! Pipeline, built from `vision-metrology` operators:
//!
//! 1. Otsu threshold → mask boundaries → largest outer loop that is not clipped by the
//!    image border.
//! 2. Two-pass closed `EdgeTracker` refinement of that loop to a subpixel contour.
//! 3. The contour is lifted onto the assumed worktable plane through the assumed intrinsics
//!    and the assumed camera pose at exposure time (`Curve::to_plane`).
//! 4. The metric contour is registered to the part's nominal outline: a set of yaw
//!    hypotheses around the centroid alignment is refined by point-to-polyline ICP
//!    (`Curve::nearest` + `fit::fit_rigid`); the hypothesis with the lowest residual wins.
//! 5. A similarity (rigid + scale) overlay is refined from the rigid pose, and the part's
//!    model points are carried by it back into the image through the same assumed camera.
//!    These are the image-space point features for the image-based guidance laws: they
//!    keep the apparent size of the part, which a rigid overlay would discard.
//!
//! The rigid pose answers "where does the nominal part lie on the assumed table plane"
//! (used by look-then-move and PBVS). The similarity features answer "where do the model
//! points appear in this image" (used by IBVS and the hybrid law).
//!
//! The part model is the nominal (CAD) outline declared by the task. Where the part lies is
//! never given to this module; it is measured. A contour that touches the image border is
//! reported as [`PerceptionError::OutOfView`] rather than registered partially.

use nalgebra::{Isometry3, Point3, Translation3, UnitQuaternion, Vector3};
use serde::{Deserialize, Serialize};
use vg_core::frames::{m_to_mm, mm_to_m};
use vg_core::{
    AssumedCalibration, CalibrationBridge, OverlayPoint2D, OverlayPolyline2D, OverlaySnapshot2D,
};
use vision_metrology::contour::{Connectivity, simplify_polyline_rdp};
use vision_metrology::curve::Curve;
use vision_metrology::fit::{FitConfig, fit_rigid, fit_similarity};
use vision_metrology::measure::{EdgeTrackConfig, EdgeTrackTuning, EdgeTracker, PolaritySelect};
use vision_metrology::metric::Plane3;
use vision_metrology::segment::{LoopKind, boundaries_of_mask, otsu_threshold, threshold_binary};
use vision_metrology::{Image, Point2f};

use crate::error::{PerceptionError, Result};

/// Nominal model of a planar part: its outline and the model points used as features.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct PartModel {
    /// Closed outline polygon in the part frame (mm), without repeating the first vertex.
    pub outline_mm: Vec<[f64; 2]>,
    /// Model points in the part frame (metres, `z = 0`) reported as image features.
    pub feature_points_m: Vec<[f64; 3]>,
}

/// Configuration for [`measure_part_pose`].
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct PartPoseConfig {
    /// Minimum outer-loop area (px²) for a blob to be considered the part.
    pub min_area_px: f64,
    /// Minimum image contrast between the Otsu classes (DN); below it no part is reported.
    pub min_contrast_dn: f64,
    /// RDP simplification tolerance (px) before subpixel refinement.
    pub rdp_eps_px: f32,
    /// Minimum `EdgeTracker` station support in `[0, 1]`.
    pub min_support: f32,
    /// Number of yaw hypotheses spread over a full turn.
    pub yaw_hypotheses: usize,
    /// ICP iterations spent on every hypothesis before the best one is refined.
    pub coarse_iters: usize,
    /// Maximum ICP iterations refining the best hypothesis.
    pub refine_iters: usize,
    /// Arc-length spacing of the measured contour samples used for registration (mm).
    pub sample_spacing_mm: f32,
    /// Registration residual RMS (mm) above which the measurement is rejected.
    pub max_residual_rms_mm: f64,
    /// Largest accepted relative deviation of the apparent part size from nominal.
    pub max_scale_deviation: f64,
}

impl Default for PartPoseConfig {
    fn default() -> Self {
        Self {
            min_area_px: 400.0,
            min_contrast_dn: 40.0,
            rdp_eps_px: 0.75,
            min_support: 0.70,
            yaw_hypotheses: 12,
            coarse_iters: 6,
            refine_iters: 30,
            sample_spacing_mm: 1.5,
            max_residual_rms_mm: 0.6,
            max_scale_deviation: 0.06,
        }
    }
}

/// Planar part pose measured from one image.
#[derive(Clone, Debug)]
pub struct PartPoseMeasurement {
    /// Part pose in the assumed world frame (on the assumed table plane).
    pub world_se3_part: Isometry3<f64>,
    /// Part pose in the assumed table frame as `[x_mm, y_mm, yaw_deg]`.
    pub table_pose_mm_deg: [f64; 3],
    /// Model points re-projected into the image (px), in the order of
    /// [`PartModel::feature_points_m`].
    pub feature_pixels: Vec<[f64; 2]>,
    /// Apparent size of the part relative to its nominal size when the contour is lifted
    /// onto the assumed plane. A value away from 1 means the true camera-to-part distance
    /// differs from the assumed one (stand-off or table-height calibration error).
    pub scale: f64,
    /// RMS distance of the measured contour to the rigidly registered model outline (mm).
    pub residual_rms_mm: f64,
    /// Residual RMS of the best rejected yaw hypothesis (mm); close to
    /// `residual_rms_mm` means the shape is ambiguous under rotation.
    pub runner_up_rms_mm: f64,
    /// `EdgeTracker` station support in `[0, 1]`.
    pub support: f64,
    /// Number of contour samples used for registration.
    pub contour_points: usize,
    /// Propagated 1-sigma diagonal covariance `[var_x_mm2, var_y_mm2, var_yaw_deg2]` in table frame (`F9`).
    pub covariance_xy_yaw: Option<[f64; 3]>,
    /// Pixel overlay: refined contour, registered model outline and feature points.
    pub overlay: OverlaySnapshot2D,
}

/// Planar similarity `p_table = scale · R(yaw) · p_part + t` in millimetres
/// (`scale = 1` for a rigid transform).
#[derive(Clone, Copy, Debug)]
pub(crate) struct Pose2 {
    pub(crate) x: f64,
    pub(crate) y: f64,
    pub(crate) yaw: f64,
    pub(crate) scale: f64,
}

impl Pose2 {
    pub(crate) fn apply(&self, p: [f64; 2]) -> [f64; 2] {
        let (s, c) = self.yaw.sin_cos();
        [
            self.scale * (c * p[0] - s * p[1]) + self.x,
            self.scale * (s * p[0] + c * p[1]) + self.y,
        ]
    }

    fn apply_inverse(&self, p: [f64; 2]) -> [f64; 2] {
        let (s, c) = self.yaw.sin_cos();
        let (dx, dy) = (p[0] - self.x, p[1] - self.y);
        [
            (c * dx + s * dy) / self.scale,
            (-s * dx + c * dy) / self.scale,
        ]
    }
}

fn centroid(points: &[Point2f]) -> [f64; 2] {
    let inv = 1.0 / points.len().max(1) as f64;
    let (sx, sy) = points.iter().fold((0.0, 0.0), |(sx, sy), p| {
        (sx + f64::from(p.x), sy + f64::from(p.y))
    });
    [sx * inv, sy * inv]
}

/// Run `iters` ICP iterations from `pose`; returns the pose and its residual RMS (mm).
/// With `fit_scale` the transform is a similarity, otherwise it is rigid.
fn icp(
    model: &Curve,
    measured: &[Point2f],
    mut pose: Pose2,
    iters: usize,
    fit_scale: bool,
) -> Result<(Pose2, f64)> {
    let mut src = Vec::with_capacity(measured.len());
    let mut rms = f64::INFINITY;
    for _ in 0..iters.max(1) {
        src.clear();
        let mut sum_sq = 0.0;
        for p in measured {
            let q = pose.apply_inverse([f64::from(p.x), f64::from(p.y)]);
            let near = model.nearest(Point2f::new(q[0] as f32, q[1] as f32), 0.0)?;
            sum_sq += f64::from(near.distance).powi(2);
            src.push(near.point);
        }
        let new_rms = (sum_sq / measured.len() as f64).sqrt();
        let next = if fit_scale {
            let fit = fit_similarity(&src, measured, None, &FitConfig::default())?;
            let m = fit.fit.model;
            Pose2 {
                x: f64::from(m.isometry.translation.vector.x),
                y: f64::from(m.isometry.translation.vector.y),
                yaw: f64::from(m.isometry.rotation.angle()),
                scale: f64::from(m.scaling()),
            }
        } else {
            let fit = fit_rigid(&src, measured, None, &FitConfig::default())?;
            Pose2 {
                x: f64::from(fit.fit.model.translation.vector.x),
                y: f64::from(fit.fit.model.translation.vector.y),
                yaw: f64::from(fit.fit.model.rotation.angle()),
                scale: 1.0,
            }
        };
        let step = (next.x - pose.x).hypot(next.y - pose.y) + (next.yaw - pose.yaw).abs() * 50.0;
        pose = next;
        let stalled = (rms - new_rms).abs() < 1e-5 && step < 1e-4;
        rms = new_rms;
        if stalled {
            break;
        }
    }
    // Residual of the final pose (measured in the table plane, hence the scale factor).
    let mut sum_sq = 0.0;
    for p in measured {
        let q = pose.apply_inverse([f64::from(p.x), f64::from(p.y)]);
        let near = model.nearest(Point2f::new(q[0] as f32, q[1] as f32), 0.0)?;
        sum_sq += (f64::from(near.distance) * pose.scale).powi(2);
    }
    Ok((pose, (sum_sq / measured.len() as f64).sqrt()))
}

/// Result of registering a metric contour to the nominal outline.
pub(crate) struct Registration {
    /// Rigid pose (`scale = 1`): where the nominal-size part lies on the plane.
    pub(crate) rigid: Pose2,
    /// Residual RMS of the rigid pose (mm).
    pub(crate) rigid_rms_mm: f64,
    /// Similarity refined from the rigid pose: the nominal outline as it best overlays the
    /// measured contour when its size is free.
    pub(crate) similarity: Pose2,
    /// Residual RMS of the best rejected yaw hypothesis (mm).
    pub(crate) runner_up_rms_mm: f64,
    /// Number of contour samples used.
    pub(crate) samples: usize,
}

/// Register a closed metric contour (plane frame, mm) to the part's nominal outline.
pub(crate) fn register_contour(
    contour_table_mm: &Curve,
    model: &PartModel,
    cfg: &PartPoseConfig,
) -> Result<Registration> {
    if model.outline_mm.len() < 3 {
        return Err(PerceptionError::NoValidFeature(
            "part model outline has fewer than three vertices".to_owned(),
        ));
    }
    let model_curve = Curve::closed(
        model
            .outline_mm
            .iter()
            .map(|p| Point2f::new(p[0] as f32, p[1] as f32))
            .collect(),
    )?;
    let model_uniform = model_curve.resample(cfg.sample_spacing_mm.max(0.1))?;
    let measured = contour_table_mm.resample(cfg.sample_spacing_mm.max(0.1))?;
    let c_model = centroid(model_uniform.points());
    let c_meas = centroid(measured.points());

    // The yaw hypotheses are ranked on a thinned copy of the contour; only the winner is
    // refined on all samples.
    let thinned: Vec<Point2f> = measured.points().iter().copied().step_by(4).collect();
    let k = cfg.yaw_hypotheses.max(1);
    let mut coarse: Vec<(Pose2, f64)> = Vec::with_capacity(k);
    for i in 0..k {
        let yaw = std::f64::consts::TAU * i as f64 / k as f64;
        let (s, c) = yaw.sin_cos();
        let init = Pose2 {
            x: c_meas[0] - (c * c_model[0] - s * c_model[1]),
            y: c_meas[1] - (s * c_model[0] + c * c_model[1]),
            yaw,
            scale: 1.0,
        };
        coarse.push(icp(&model_curve, &thinned, init, cfg.coarse_iters, false)?);
    }
    coarse.sort_by(|a, b| a.1.total_cmp(&b.1));
    let (best_pose, best_rms) = icp(
        &model_curve,
        measured.points(),
        coarse[0].0,
        cfg.refine_iters,
        false,
    )?;
    let (similarity, _) = icp(
        &model_curve,
        measured.points(),
        best_pose,
        cfg.refine_iters,
        true,
    )?;
    // Runner-up: best coarse hypothesis that ended at a clearly different yaw.
    let runner_up = coarse
        .iter()
        .skip(1)
        .find(|(p, _)| {
            let d = (p.yaw - best_pose.yaw).rem_euclid(std::f64::consts::TAU);
            d.min(std::f64::consts::TAU - d) > 0.2
        })
        .map_or(f64::INFINITY, |(_, r)| *r);

    Ok(Registration {
        rigid: Pose2 {
            yaw: best_pose.yaw.sin().atan2(best_pose.yaw.cos()),
            ..best_pose
        },
        rigid_rms_mm: best_rms,
        similarity,
        runner_up_rms_mm: runner_up,
        samples: measured.points().len(),
    })
}

/// Refined closed outer pixel contour extracted via Otsu + two-pass `EdgeTracker`.
pub(crate) struct ExtractedPixelContour {
    pub(crate) curve: Curve,
    pub(crate) support: f64,
}

/// Extract and subpixel-refine the largest unclipped outer bright contour from `image`.
pub(crate) fn extract_refined_pixel_contour(
    image: &Image<u8>,
    cfg: &PartPoseConfig,
) -> Result<ExtractedPixelContour> {
    let thresh = otsu_threshold(image);
    let (mut lo_sum, mut lo_n, mut hi_sum, mut hi_n) = (0.0_f64, 0_u64, 0.0_f64, 0_u64);
    for &v in image.data() {
        if v > thresh {
            hi_sum += f64::from(v);
            hi_n += 1;
        } else {
            lo_sum += f64::from(v);
            lo_n += 1;
        }
    }
    let contrast_dn = if lo_n > 0 && hi_n > 0 {
        hi_sum / (hi_n as f64) - lo_sum / (lo_n as f64)
    } else {
        0.0
    };
    if lo_n == 0 || hi_n == 0 || contrast_dn < cfg.min_contrast_dn {
        return Err(PerceptionError::NoValidFeature(
            "image has no bright part against the background".to_owned(),
        ));
    }

    let mask = threshold_binary(image, thresh);
    let loops = boundaries_of_mask(&mask, Connectivity::C8);
    let part_sized = |l: &&vision_metrology::segment::BoundaryLoop| {
        l.kind == LoopKind::Outer && l.signed_area().abs() >= cfg.min_area_px
    };
    let selected = loops
        .iter()
        .filter(part_sized)
        .filter(|l| !l.is_clipped())
        .max_by(|a, b| a.signed_area().abs().total_cmp(&b.signed_area().abs()));
    let Some(selected) = selected else {
        return Err(if loops.iter().filter(part_sized).any(|l| l.is_clipped()) {
            PerceptionError::OutOfView("part contour is clipped by the image border".to_owned())
        } else {
            PerceptionError::NoValidFeature(format!(
                "no outer loop with area >= {} px",
                cfg.min_area_px
            ))
        });
    };

    let staircase = Curve::closed(selected.points.clone())?;
    let staircase = if staircase.signed_area().unwrap_or(0.0) < 0.0 {
        staircase.reversed()
    } else {
        staircase
    };
    let kept = simplify_polyline_rdp(staircase.points(), cfg.rdp_eps_px);
    let mut prior = Curve::closed(kept.iter().map(|&i| staircase.points()[i]).collect())?;
    if prior.signed_area().unwrap_or(0.0) < 0.0 {
        prior = prior.reversed();
    }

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
            "EdgeTracker rejected the part contour (support={:.2}, reject={:?})",
            pass2.summary.support, pass2.summary.reject
        )));
    }
    Ok(ExtractedPixelContour {
        curve: pass2.curve,
        support: f64::from(pass2.summary.support),
    })
}

/// Measure the planar pose of the part described by `model` in `image`.
///
/// `assumed_world_se3_cam` is the assumed camera pose at the exposure time of `image`.
/// Only the assumed calibration is used.
///
/// # Errors
/// - [`PerceptionError::OutOfView`] when the only part-sized blob is clipped by the image
///   border.
/// - [`PerceptionError::NoValidFeature`] when no part-sized blob exists, the edge refinement
///   is rejected, or the registration residual exceeds `cfg.max_residual_rms_mm`.
pub fn measure_part_pose(
    image: &Image<u8>,
    model: &PartModel,
    assumed: &AssumedCalibration,
    assumed_world_se3_cam: &Isometry3<f64>,
    cfg: &PartPoseConfig,
) -> Result<PartPoseMeasurement> {
    let extracted = extract_refined_pixel_contour(image, cfg)?;

    let eih = &assumed.inner().eye_in_hand;
    let vm_cam = CalibrationBridge::to_vm_camera(&eih.params)?;
    let vm_pose = CalibrationBridge::world_poses_to_vm_pose3(
        assumed_world_se3_cam,
        &assumed.inner().world_se3_table,
    );
    let contour_table_mm = extracted.curve.to_plane(&vm_cam, &vm_pose, &Plane3::xy())?;

    let reg = register_contour(&contour_table_mm, model, cfg)?;
    let (residual_rms_mm, runner_up_rms_mm, contour_points) =
        (reg.rigid_rms_mm, reg.runner_up_rms_mm, reg.samples);
    let pose = [reg.rigid.x, reg.rigid.y, reg.rigid.yaw];
    if (reg.similarity.scale - 1.0).abs() > cfg.max_scale_deviation {
        return Err(PerceptionError::NoValidFeature(format!(
            "contour size differs from the part model by {:.1}% (limit {:.1}%)",
            (reg.similarity.scale - 1.0) * 100.0,
            cfg.max_scale_deviation * 100.0
        )));
    }
    if residual_rms_mm > cfg.max_residual_rms_mm {
        return Err(PerceptionError::NoValidFeature(format!(
            "contour does not match the part model (residual {residual_rms_mm:.3} mm > {:.3} mm)",
            cfg.max_residual_rms_mm
        )));
    }

    let table_se3_part = Isometry3::from_parts(
        Translation3::new(mm_to_m(pose[0]), mm_to_m(pose[1]), 0.0),
        UnitQuaternion::from_axis_angle(&Vector3::z_axis(), pose[2]),
    );
    let world_se3_part = assumed.inner().world_se3_table * table_se3_part;

    // Image features: the model points carried by the *similarity* overlay back into the
    // image through the same assumed camera that lifted the contour. Lifting and
    // re-projecting cancel, so the features sit where the size-free overlay puts them in the
    // image and keep the apparent size of the part (the image-scale cue for stand-off).
    let cam = CalibrationBridge::to_calib_camera(&eih.params)?;
    let cam_se3_table = assumed_world_se3_cam.inverse() * assumed.inner().world_se3_table;
    let project = |p_part_mm: [f64; 2]| -> Option<[f64; 2]> {
        let t = reg.similarity.apply(p_part_mm);
        let p = cam_se3_table * Point3::new(mm_to_m(t[0]), mm_to_m(t[1]), 0.0);
        if p.z <= 1e-3 {
            return None;
        }
        cam.project_point(&p).map(|px| [px.x, px.y])
    };
    let feature_pixels = model
        .feature_points_m
        .iter()
        .map(|&[x, y, _]| project([x * 1e3, y * 1e3]))
        .collect::<Option<Vec<_>>>()
        .ok_or_else(|| {
            PerceptionError::NoValidFeature("a model point does not project".to_owned())
        })?;

    let model_px: Vec<[f32; 2]> = model
        .outline_mm
        .iter()
        .filter_map(|p| project(*p))
        .map(|p| [p[0] as f32, p[1] as f32])
        .collect();
    let overlay = OverlaySnapshot2D {
        width: image.width() as u32,
        height: image.height() as u32,
        polylines: vec![
            OverlayPolyline2D {
                label: "refined_contour".to_owned(),
                points: extracted
                    .curve
                    .points()
                    .iter()
                    .map(|p| [p.x, p.y])
                    .collect(),
                closed: true,
            },
            OverlayPolyline2D {
                label: "registered_model".to_owned(),
                points: model_px,
                closed: true,
            },
        ],
        points: feature_pixels
            .iter()
            .map(|p| OverlayPoint2D {
                u: p[0] as f32,
                v: p[1] as f32,
                valid: true,
            })
            .collect(),
    };

    // Propagate contour residual, sample count N, and ray/intrinsics/hand-eye uncertainties (`F9`).
    let unc = &assumed.inner().uncertainty;
    let cam_in_tbl = assumed_world_se3_cam.inverse() * assumed.inner().world_se3_table;
    let standoff_mm = m_to_mm(cam_in_tbl.translation.vector.z).abs();
    let fx_px = f64::from(vm_cam.intrinsics.fx).max(1.0);
    let mm_per_px = (standoff_mm / fx_px).max(0.1);
    let part_cam = cam_se3_table * Point3::new(mm_to_m(pose[0]), mm_to_m(pose[1]), 0.0);
    let tan_ray = part_cam.coords.x.hypot(part_cam.coords.y) / part_cam.coords.z.abs().max(0.05);
    let n_pts = (contour_points as f64).max(1.0);
    let meas_sigma_mm = residual_rms_mm.max(unc.pixel_noise_floor_px * mm_per_px);
    let meas_var_xy_mm2 = (meas_sigma_mm * meas_sigma_mm) / n_pts;
    let cal_var_xy_mm2 = unc.eih_pos_sigma_mm.powi(2)
        + (standoff_mm * unc.eih_rot_sigma_deg.to_radians()).powi(2)
        + (unc.table_z_sigma_mm * tan_ray).powi(2)
        + (tan_ray * standoff_mm * (unc.focal_sigma_px / fx_px)).powi(2)
        + (unc.principal_sigma_px * mm_per_px).powi(2);
    let radius_mm = (model
        .outline_mm
        .iter()
        .map(|p| p[0].hypot(p[1]))
        .fold(0.0_f64, f64::max))
    .max(20.0);
    let meas_var_yaw_deg2 =
        ((meas_sigma_mm / radius_mm).powi(2) / n_pts) * (180.0 / std::f64::consts::PI).powi(2);
    let cal_var_yaw_deg2 = unc.eih_rot_sigma_deg.powi(2);
    let covariance_xy_yaw = Some([
        meas_var_xy_mm2 + cal_var_xy_mm2,
        meas_var_xy_mm2 + cal_var_xy_mm2,
        meas_var_yaw_deg2 + cal_var_yaw_deg2,
    ]);

    Ok(PartPoseMeasurement {
        world_se3_part,
        table_pose_mm_deg: [pose[0], pose[1], pose[2].to_degrees()],
        feature_pixels,
        scale: reg.similarity.scale,
        residual_rms_mm,
        runner_up_rms_mm,
        support: extracted.support,
        contour_points,
        covariance_xy_yaw,
        overlay,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn l_outline() -> Vec<[f64; 2]> {
        vec![
            [-40.0, -30.0],
            [40.0, -30.0],
            [40.0, -4.0],
            [-14.0, -4.0],
            [-14.0, 30.0],
            [-40.0, 30.0],
        ]
    }

    #[test]
    fn registration_recovers_a_planar_pose_from_any_yaw() {
        let model = PartModel {
            outline_mm: l_outline(),
            feature_points_m: Vec::new(),
        };
        for &(x, y, yaw_deg) in &[
            (12.0_f64, -7.0_f64, 25.0_f64),
            (-20.0, 15.0, -140.0),
            (3.0, 4.0, 179.0),
        ] {
            let pose = Pose2 {
                x,
                y,
                yaw: yaw_deg.to_radians(),
                scale: 1.0,
            };
            let pts: Vec<Point2f> = l_outline()
                .iter()
                .map(|&p| {
                    let q = pose.apply(p);
                    Point2f::new(q[0] as f32, q[1] as f32)
                })
                .collect();
            let contour = Curve::closed(pts).unwrap();
            let reg = register_contour(&contour, &model, &PartPoseConfig::default()).unwrap();
            let est = reg.rigid;
            assert!((est.x - x).abs() < 0.01, "x {} vs {x}", est.x);
            assert!((est.y - y).abs() < 0.01, "y {} vs {y}", est.y);
            let dyaw = (est.yaw - yaw_deg.to_radians()).sin().abs().to_degrees();
            assert!(dyaw < 0.02, "yaw err {dyaw} deg at {yaw_deg}");
            assert!(reg.rigid_rms_mm < 0.01, "rms {}", reg.rigid_rms_mm);
            assert!(
                reg.runner_up_rms_mm > 20.0 * reg.rigid_rms_mm.max(0.01),
                "runner-up {}",
                reg.runner_up_rms_mm
            );
            assert!((reg.similarity.scale - 1.0).abs() < 1e-3);
        }
    }

    #[test]
    fn similarity_overlay_recovers_the_apparent_size() {
        let model = PartModel {
            outline_mm: l_outline(),
            feature_points_m: Vec::new(),
        };
        let pose = Pose2 {
            x: 5.0,
            y: -3.0,
            yaw: 0.6,
            scale: 1.02,
        };
        let pts: Vec<Point2f> = l_outline()
            .iter()
            .map(|&p| {
                let q = pose.apply(p);
                Point2f::new(q[0] as f32, q[1] as f32)
            })
            .collect();
        let reg = register_contour(
            &Curve::closed(pts).unwrap(),
            &model,
            &PartPoseConfig::default(),
        )
        .unwrap();
        assert!(
            (reg.similarity.scale - 1.02).abs() < 1e-3,
            "scale {}",
            reg.similarity.scale
        );
        for p in l_outline() {
            let a = pose.apply(p);
            let b = reg.similarity.apply(p);
            assert!((a[0] - b[0]).hypot(a[1] - b[1]) < 0.02);
        }
    }

    #[test]
    fn part_pose_covariance_propagates_intrinsics_uncertainty() {
        use etendue_core::calibration::{
            CameraParams, DistortionParams, FxFyCxCy, ProjectionParams, SensorParams,
        };
        use vg_core::{
            CalibrationSet, CalibrationUncertainty, CameraCalibration, LaserPlaneCalibration,
        };

        let w = 240u32;
        let h = 180u32;
        let cam_cal = CameraCalibration {
            params: CameraParams::new(
                ProjectionParams::Pinhole,
                DistortionParams::None,
                SensorParams::Identity,
                FxFyCxCy {
                    fx: 500.0,
                    fy: 500.0,
                    cx: 120.0,
                    cy: 90.0,
                },
            ),
            resolution: [w, h],
            parent_se3_camera: Isometry3::identity(),
        };
        let make_assumed = |focal_sigma_px: f64, principal_sigma_px: f64| {
            AssumedCalibration::new(CalibrationSet {
                eye_in_hand: cam_cal.clone(),
                external: cam_cal.clone(),
                stereo_eih: None,
                stereo_ext: None,
                laser_plane: LaserPlaneCalibration::default(),
                world_se3_table: Isometry3::identity(),
                uncertainty: CalibrationUncertainty {
                    focal_sigma_px,
                    principal_sigma_px,
                    ..CalibrationUncertainty::default()
                },
                version: "test".to_owned(),
            })
        };

        // Camera looking down (-Z) from Z = 0.45 m, shifted off-center so tan_ray > 0.
        let cam_rot =
            nalgebra::UnitQuaternion::from_axis_angle(&Vector3::x_axis(), std::f64::consts::PI);
        let world_se3_cam = Isometry3::from_parts(Translation3::new(0.05, -0.02, 0.45), cam_rot);

        // Render L-shape white polygon onto dark background by backprojecting to Z = 0 plane.
        let mut data = vec![20u8; (w * h) as usize];
        let assumed_zero = make_assumed(0.0, 0.0);
        let calib_cam = CalibrationBridge::to_calib_camera(&cam_cal.params).unwrap();
        let outline = l_outline();
        let poly_mm = &outline;
        let point_in_poly = |px_mm: f64, py_mm: f64| {
            let mut inside = false;
            let n = poly_mm.len();
            let mut j = n - 1;
            for i in 0..n {
                let (xi, yi) = (poly_mm[i][0], poly_mm[i][1]);
                let (xj, yj) = (poly_mm[j][0], poly_mm[j][1]);
                if ((yi > py_mm) != (yj > py_mm))
                    && (px_mm < (xj - xi) * (py_mm - yi) / (yj - yi) + xi)
                {
                    inside = !inside;
                }
                j = i;
            }
            inside
        };
        for py in 0..h {
            for px in 0..w {
                let ray_cam = calib_cam
                    .backproject_pixel(&nalgebra::Point2::new(px as f64 + 0.5, py as f64 + 0.5));
                let dir_w = world_se3_cam.rotation * ray_cam.direction;
                let t = -world_se3_cam.translation.vector.z / dir_w.z;
                if t > 0.0 {
                    let hit = world_se3_cam.translation.vector + dir_w * t;
                    if point_in_poly(m_to_mm(hit.x), m_to_mm(hit.y)) {
                        data[(py * w + px) as usize] = 220;
                    }
                }
            }
        }
        let img = Image::from_vec(w as usize, h as usize, data).unwrap();
        let model = PartModel {
            outline_mm: outline,
            feature_points_m: Vec::new(),
        };
        let cfg = PartPoseConfig::default();

        let m_zero = measure_part_pose(&img, &model, &assumed_zero, &world_se3_cam, &cfg).unwrap();
        let cov_zero = m_zero.covariance_xy_yaw.expect("covariance populated");
        assert!(cov_zero.iter().all(|v| v.is_finite() && *v > 0.0));

        let assumed_unc = make_assumed(15.0, 2.0);
        let m_unc = measure_part_pose(&img, &model, &assumed_unc, &world_se3_cam, &cfg).unwrap();
        let cov_unc = m_unc.covariance_xy_yaw.expect("covariance populated");
        assert!(cov_unc[0] > cov_zero[0], "{cov_unc:?} vs {cov_zero:?}");
        assert!(cov_unc[1] > cov_zero[1], "{cov_unc:?} vs {cov_zero:?}");
    }
}
