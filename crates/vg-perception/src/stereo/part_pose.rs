//! Stereo part pose without `z_table = 0` assumptions, stereo contour acquisition, and
//! passive overhead seam localisation.

use nalgebra::{Isometry3, Point3, Translation3, UnitQuaternion, Vector3};
use serde::{Deserialize, Serialize};
use vg_core::frames::mm_to_m;
use vg_core::{
    OverlayPoint2D, OverlayPolyline2D, OverlaySnapshot2D, StereoDiagnostics, StereoPlaneEstimate,
    StereoRigCalibration,
};
use vision_metrology::Image;
use vision_metrology::curve::{Curve, OffsetConfig};

use crate::error::{PerceptionError, Result};
use crate::part_pose::{PartModel, PartPoseConfig, register_contour};
use crate::segment::largest_outer_loop;

use super::matching::{fit_contour_plane_from_stereo, fit_curves_to_plane};
use super::pair::{CalibratedStereoPair, MIN_DEPTH_M};

/// Configuration for [`measure_stereo_part_pose`].
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct StereoPartPoseConfig {
    /// Underlying monocular contour extraction and ICP registration tuning.
    pub part_pose: PartPoseConfig,
    /// Minimum search depth along epipolar rays (metres).
    pub z_min_m: f64,
    /// Maximum search depth along epipolar rays (metres).
    pub z_max_m: f64,
    /// Number of inverse-depth samples along each epipolar curve.
    pub epipolar_samples: usize,
    /// Number of evenly spaced left contour stations tested for epipolar correspondence.
    pub contour_match_samples: usize,
    /// Maximum `|t_left · e_left|` cosine above which edges run too parallel to epipolar lines.
    pub max_epipolar_dir_cos: f64,
    /// Maximum joint distorted reprojection error accepted for a match (pixels).
    pub max_epipolar_err_px: f64,
    /// Orthogonal RANSAC plane inlier tolerance (mm).
    pub plane_inlier_tol_mm: f64,
    /// Minimum distinct 3D contour inliers required to fit the plane.
    pub min_stereo_inliers: usize,
    /// Maximum orthogonal plane fit RMS residual accepted (mm).
    pub max_plane_rms_mm: f64,
    /// Assumed 1-sigma pixel localization noise used in covariance propagation (px).
    pub pixel_sigma_px: f64,
    /// Deterministic RANSAC RNG seed.
    pub ransac_seed: u64,
}

impl Default for StereoPartPoseConfig {
    fn default() -> Self {
        Self {
            part_pose: PartPoseConfig {
                // Allow true elevated parts up to +150 mm above nominal table without false scale reject.
                max_scale_deviation: 0.35,
                ..PartPoseConfig::default()
            },
            z_min_m: 0.12,
            z_max_m: 1.40,
            epipolar_samples: 20,
            contour_match_samples: 72,
            max_epipolar_dir_cos: 0.90,
            max_epipolar_err_px: 2.5,
            plane_inlier_tol_mm: 1.5,
            min_stereo_inliers: 12,
            max_plane_rms_mm: 1.5,
            pixel_sigma_px: 0.15,
            ransac_seed: 0x57E2_E001,
        }
    }
}

/// Full 6-DOF part pose, measured 3D plane, per-feature depths, and diagnostics from one stereo pair.
#[derive(Clone, Debug)]
pub struct StereoPartPoseMeasurement {
    /// Measured full 6-DOF part pose in the assumed world frame.
    pub world_se3_part: Isometry3<f64>,
    /// Measured full 6-DOF part pose in the left camera frame.
    pub left_se3_part: Isometry3<f64>,
    /// Fitted 3D local plane in the left camera frame.
    pub plane: StereoPlaneEstimate,
    /// Model feature points reprojected into the left image (pixels).
    pub feature_pixels: Vec<[f64; 2]>,
    /// Measured 3D depth `Z_i` of each model feature point in the left camera frame (metres).
    pub feature_depths_m: Vec<f64>,
    /// Outward surface unit normal expressed in the left camera frame (`z < 0`).
    pub surface_normal_cam: [f64; 3],
    /// Inlier triangulated 3D contour points in the assumed world frame (metres).
    pub triangulated_points_world_m: Vec<[f64; 3]>,
    /// Rigid ICP registration residual RMS in the measured 3D part plane (mm).
    pub residual_rms_mm: f64,
    /// Runner-up coarse yaw hypothesis residual RMS (mm).
    pub runner_up_rms_mm: f64,
    /// Left eye `EdgeTracker` station support in `[0, 1]`.
    pub support_left: f64,
    /// Right eye `EdgeTracker` station support in `[0, 1]`.
    pub support_right: f64,
    /// Stereo matching & plane uncertainty diagnostics.
    pub diagnostics: StereoDiagnostics,
    /// Pixel overlay for the left camera frame.
    pub overlay_left: OverlaySnapshot2D,
    /// Pixel overlay for the right camera frame.
    pub overlay_right: OverlaySnapshot2D,
}

/// Recover full 6-DOF part pose, 3D plane/normal, and per-feature depths from a calibrated
/// stereo image pair without assuming `z_table = 0`.
pub fn measure_stereo_part_pose(
    img_left: &Image<u8>,
    img_right: &Image<u8>,
    model: &PartModel,
    rig: &StereoRigCalibration,
    assumed_world_se3_left: &Isometry3<f64>,
    cfg: &StereoPartPoseConfig,
) -> Result<StereoPartPoseMeasurement> {
    let fit = fit_contour_plane_from_stereo(img_left, img_right, rig, cfg)?;
    let reg = register_contour(&fit.contour_plane_mm, model, &cfg.part_pose)?;
    if reg.rigid_rms_mm > cfg.part_pose.max_residual_rms_mm {
        return Err(PerceptionError::NoValidFeature(format!(
            "stereo contour does not match model (residual {:.3} mm > {:.3} mm)",
            reg.rigid_rms_mm, cfg.part_pose.max_residual_rms_mm
        )));
    }

    let plane_se3_part = Isometry3::from_parts(
        Translation3::new(mm_to_m(reg.rigid.x), mm_to_m(reg.rigid.y), 0.0),
        UnitQuaternion::from_axis_angle(&Vector3::z_axis(), reg.rigid.yaw),
    );
    let left_se3_part = fit.left_se3_plane * plane_se3_part;
    let world_se3_part = assumed_world_se3_left * left_se3_part;

    let mut feature_pixels = Vec::with_capacity(model.feature_points_m.len());
    let mut feature_depths_m = Vec::with_capacity(model.feature_points_m.len());
    for &[fx, fy, fz] in &model.feature_points_m {
        let p_cam = left_se3_part * Point3::new(fx, fy, fz);
        if p_cam.z <= MIN_DEPTH_M {
            return Err(PerceptionError::NoValidFeature(
                "registered stereo feature point behind left camera".to_owned(),
            ));
        }
        let px = fit.pair.cam_left.project_point(&p_cam).ok_or_else(|| {
            PerceptionError::NoValidFeature("feature outside left camera".to_owned())
        })?;
        feature_pixels.push([px.x, px.y]);
        feature_depths_m.push(p_cam.z);
    }

    let triangulated_points_world_m: Vec<[f64; 3]> = fit
        .inliers
        .iter()
        .map(|c| {
            let p_w = assumed_world_se3_left * Point3::from_slice(&c.stereo_pt.point_cam_m);
            [p_w.x, p_w.y, p_w.z]
        })
        .collect();

    let model_px_l: Vec<[f32; 2]> = model
        .outline_mm
        .iter()
        .filter_map(|&[mx, my]| {
            let p_cam = left_se3_part * Point3::new(mm_to_m(mx), mm_to_m(my), 0.0);
            fit.pair
                .cam_left
                .project_point(&p_cam)
                .map(|px| [px.x as f32, px.y as f32])
        })
        .collect();
    let right_se3_part = rig.left_se3_right.inverse() * left_se3_part;
    let model_px_r: Vec<[f32; 2]> = model
        .outline_mm
        .iter()
        .filter_map(|&[mx, my]| {
            let p_cam = right_se3_part * Point3::new(mm_to_m(mx), mm_to_m(my), 0.0);
            fit.pair
                .cam_right
                .project_point(&p_cam)
                .map(|px| [px.x as f32, px.y as f32])
        })
        .collect();

    let overlay_left = OverlaySnapshot2D {
        width: img_left.width() as u32,
        height: img_left.height() as u32,
        polylines: vec![
            OverlayPolyline2D {
                label: "refined_contour".to_owned(),
                points: fit
                    .curve_left_px
                    .points()
                    .iter()
                    .map(|p| [p.x, p.y])
                    .collect(),
                closed: true,
            },
            OverlayPolyline2D {
                label: "registered_model".to_owned(),
                points: model_px_l,
                closed: true,
            },
        ],
        points: fit
            .inliers
            .iter()
            .map(|c| OverlayPoint2D {
                u: c.px_left[0] as f32,
                v: c.px_left[1] as f32,
                valid: true,
            })
            .collect(),
    };
    let overlay_right = OverlaySnapshot2D {
        width: img_right.width() as u32,
        height: img_right.height() as u32,
        polylines: vec![
            OverlayPolyline2D {
                label: "refined_contour".to_owned(),
                points: fit
                    .curve_right_px
                    .points()
                    .iter()
                    .map(|p| [p.x, p.y])
                    .collect(),
                closed: true,
            },
            OverlayPolyline2D {
                label: "registered_model".to_owned(),
                points: model_px_r,
                closed: true,
            },
        ],
        points: fit
            .inliers
            .iter()
            .map(|c| OverlayPoint2D {
                u: c.px_right[0] as f32,
                v: c.px_right[1] as f32,
                valid: true,
            })
            .collect(),
    };

    Ok(StereoPartPoseMeasurement {
        world_se3_part,
        left_se3_part,
        plane: fit.plane,
        feature_pixels,
        feature_depths_m,
        surface_normal_cam: fit.plane.normal_cam,
        triangulated_points_world_m,
        residual_rms_mm: reg.rigid_rms_mm,
        runner_up_rms_mm: reg.runner_up_rms_mm,
        support_left: fit.support_left,
        support_right: fit.support_right,
        diagnostics: fit.diagnostics,
        overlay_left,
        overlay_right,
    })
}

/// Unknown-shape 3D contour acquisition result from a calibrated overhead stereo pair (G2).
#[derive(Clone, Debug)]
pub struct StereoContourAcquisition {
    /// Measured 3D workpiece plane in assumed world frame (`world_se3_plane`, SI metres).
    pub world_se3_plane: Isometry3<f64>,
    /// Refined closed contour expressed in `world_se3_plane` XY (mm).
    pub prior_plane_mm: Curve,
    /// Offset follower path expressed in `world_se3_plane` XY (mm).
    pub offset_plane_mm: Curve,
    /// Fitted 3D local plane in the left camera frame.
    pub plane: StereoPlaneEstimate,
    /// Stereo matching & uncertainty diagnostics.
    pub diagnostics: StereoDiagnostics,
    /// Left camera acquisition overlay.
    pub overlay_left: OverlaySnapshot2D,
    /// Right camera acquisition overlay.
    pub overlay_right: OverlaySnapshot2D,
}

/// Acquire an unknown closed contour and its true 3D supporting plane from an overhead
/// calibrated stereo pair (`G2`, no CAD model and no `z_table = 0` assumption).
pub fn acquire_stereo_contour(
    img_left: &Image<u8>,
    img_right: &Image<u8>,
    rig: &StereoRigCalibration,
    assumed_world_se3_left: &Isometry3<f64>,
    contour_offset_mm: f32,
    cfg: &StereoPartPoseConfig,
) -> Result<StereoContourAcquisition> {
    let fit = fit_contour_plane_from_stereo(img_left, img_right, rig, cfg)?;
    let world_se3_plane = assumed_world_se3_left * fit.left_se3_plane;
    let offset_plane_mm = if contour_offset_mm.abs() > 1e-6 {
        let off = fit
            .contour_plane_mm
            .offset(contour_offset_mm, &OffsetConfig::default())?;
        Curve::closed(off.points)?
    } else {
        fit.contour_plane_mm.clone()
    };

    let overlay_left = OverlaySnapshot2D {
        width: img_left.width() as u32,
        height: img_left.height() as u32,
        polylines: vec![OverlayPolyline2D {
            label: "stereo_contour".to_owned(),
            points: fit
                .curve_left_px
                .points()
                .iter()
                .map(|p| [p.x, p.y])
                .collect(),
            closed: true,
        }],
        points: fit
            .inliers
            .iter()
            .map(|c| OverlayPoint2D {
                u: c.px_left[0] as f32,
                v: c.px_left[1] as f32,
                valid: true,
            })
            .collect(),
    };
    let overlay_right = OverlaySnapshot2D {
        width: img_right.width() as u32,
        height: img_right.height() as u32,
        polylines: vec![OverlayPolyline2D {
            label: "stereo_contour".to_owned(),
            points: fit
                .curve_right_px
                .points()
                .iter()
                .map(|p| [p.x, p.y])
                .collect(),
            closed: true,
        }],
        points: fit
            .inliers
            .iter()
            .map(|c| OverlayPoint2D {
                u: c.px_right[0] as f32,
                v: c.px_right[1] as f32,
                valid: true,
            })
            .collect(),
    };

    Ok(StereoContourAcquisition {
        world_se3_plane,
        prior_plane_mm: fit.contour_plane_mm,
        offset_plane_mm,
        plane: fit.plane,
        diagnostics: fit.diagnostics,
        overlay_left,
        overlay_right,
    })
}

/// 3D panel/seam coarse prior localized by an overhead calibrated stereo pair (G3).
#[derive(Clone, Debug)]
pub struct StereoOverheadSeamPrior {
    /// Entry seam point `[x, y, z]` on the measured 3D panel in assumed world frame (metres).
    pub start_world_m: [f64; 3],
    /// Exit seam point `[x, y, z]` on the measured 3D panel in assumed world frame (metres).
    pub end_world_m: [f64; 3],
    /// Unit seam travel tangent `[tx, ty, tz]` in world frame.
    pub tangent_world: [f64; 3],
    /// Outward surface unit normal `[nx, ny, nz]` in world frame.
    pub normal_world: [f64; 3],
    /// Estimated panel length along `tangent_world` (metres).
    pub panel_length_m: f64,
    /// Fitted 3D panel plane in the left camera frame.
    pub plane: StereoPlaneEstimate,
    /// Stereo triangulation & epipolar diagnostics.
    pub diagnostics: StereoDiagnostics,
}

pub(super) fn extract_panel_boundary_curve(image: &Image<u8>) -> Option<Curve> {
    largest_outer_loop(image, 65, 200.0, 0.75)
}

/// Localize a shifted/elevated/tilted 3D panel seam from passive overhead stereo images
/// (`G3`, without hardcoded nominal panel elevation). The seam runs towards the `+X` of
/// `assumed_world_se3_table`.
pub fn localize_surface_from_stereo_overhead(
    img_left: &Image<u8>,
    img_right: &Image<u8>,
    rig: &StereoRigCalibration,
    assumed_world_se3_left: &Isometry3<f64>,
    assumed_world_se3_table: &Isometry3<f64>,
) -> Result<Option<StereoOverheadSeamPrior>> {
    let Some(curve_l) = extract_panel_boundary_curve(img_left) else {
        return Ok(None);
    };
    let Some(curve_r) = extract_panel_boundary_curve(img_right) else {
        return Ok(None);
    };
    let pair = CalibratedStereoPair::from_rig(rig, 0.25)?;
    let cfg = StereoPartPoseConfig {
        plane_inlier_tol_mm: 2.5,
        max_plane_rms_mm: 3.0,
        max_epipolar_err_px: 3.5,
        min_stereo_inliers: 8,
        ..StereoPartPoseConfig::default()
    };
    let Ok(fit) = fit_curves_to_plane(pair, curve_l, curve_r, 1.0, 1.0, &cfg) else {
        return Ok(None);
    };

    let pts = fit.contour_plane_mm.points();
    if pts.len() < 8 {
        return Ok(None);
    }
    let n = pts.len() as f64;
    let mut mean = [0.0_f64; 2];
    for p in pts {
        mean[0] += mm_to_m(f64::from(p.x));
        mean[1] += mm_to_m(f64::from(p.y));
    }
    mean[0] /= n;
    mean[1] /= n;

    let (mut cxx, mut cxy, mut cyy) = (0.0_f64, 0.0_f64, 0.0_f64);
    for p in pts {
        let dx = mm_to_m(f64::from(p.x)) - mean[0];
        let dy = mm_to_m(f64::from(p.y)) - mean[1];
        cxx += dx * dx;
        cxy += dx * dy;
        cyy += dy * dy;
    }
    cxx /= n;
    cxy /= n;
    cyy /= n;

    let diff = cxx - cyy;
    let disc = (diff * diff + 4.0 * cxy * cxy).sqrt();
    let lambda_max = 0.5 * (cxx + cyy + disc);
    let mut axis_plane = if cxy.abs() > 1e-12 {
        [lambda_max - cyy, cxy]
    } else if cxx >= cyy {
        [1.0, 0.0]
    } else {
        [0.0, 1.0]
    };
    let a_len = axis_plane[0].hypot(axis_plane[1]).max(1e-12);
    axis_plane[0] /= a_len;
    axis_plane[1] /= a_len;

    let world_se3_plane = assumed_world_se3_left * fit.left_se3_plane;
    let mut tangent_w = world_se3_plane.rotation * Vector3::new(axis_plane[0], axis_plane[1], 0.0);
    if tangent_w.dot(&(assumed_world_se3_table.rotation * Vector3::x())) < 0.0 {
        tangent_w = -tangent_w;
        axis_plane[0] = -axis_plane[0];
        axis_plane[1] = -axis_plane[1];
    }
    tangent_w = tangent_w.normalize();

    let (mut u_min, mut u_max) = (f64::INFINITY, f64::NEG_INFINITY);
    for p in pts {
        let dx = mm_to_m(f64::from(p.x)) - mean[0];
        let dy = mm_to_m(f64::from(p.y)) - mean[1];
        let u = dx * axis_plane[0] + dy * axis_plane[1];
        u_min = u_min.min(u);
        u_max = u_max.max(u);
    }
    let panel_length_m = (u_max - u_min).max(0.02);
    let inset_m = (0.16 * panel_length_m).clamp(0.025, 0.055);
    let start_p = Point3::new(
        mean[0] + axis_plane[0] * (u_min + inset_m),
        mean[1] + axis_plane[1] * (u_min + inset_m),
        0.0,
    );
    let end_p = Point3::new(
        mean[0] + axis_plane[0] * (u_max - inset_m),
        mean[1] + axis_plane[1] * (u_max - inset_m),
        0.0,
    );
    let start_w = world_se3_plane * start_p;
    let end_w = world_se3_plane * end_p;
    let mut normal_w = (world_se3_plane.rotation * Vector3::z()).normalize();
    if normal_w.z < 0.0 {
        normal_w = -normal_w;
    }

    Ok(Some(StereoOverheadSeamPrior {
        start_world_m: [start_w.x, start_w.y, start_w.z],
        end_world_m: [end_w.x, end_w.y, end_w.z],
        tangent_world: [tangent_w.x, tangent_w.y, tangent_w.z],
        normal_world: [normal_w.x, normal_w.y, normal_w.z],
        panel_length_m,
        plane: fit.plane,
        diagnostics: fit.diagnostics,
    }))
}
