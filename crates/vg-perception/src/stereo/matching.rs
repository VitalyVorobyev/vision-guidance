//! Epipolar curve matching between the two views and plane fitting (RANSAC + weighted
//! refinement) of the triangulated matches.

use etendue_core::calibration::CameraModel as CalibCameraModel;
use nalgebra::{
    Isometry3, Matrix3, Point2, Point3, Rotation3, SymmetricEigen, Translation3, UnitQuaternion,
    Vector3,
};
use vg_core::frames::{m_to_mm, mm_to_m};
use vg_core::{
    DeterministicRng, StereoDiagnostics, StereoEyeMode, StereoPlaneEstimate, StereoPoint3D,
    StereoRigCalibration,
};
use vision_metrology::curve::Curve;
use vision_metrology::{Image, Point2f};

use crate::error::{PerceptionError, Result};
use crate::part_pose::extract_refined_pixel_contour;
use crate::util::median_finite;

use super::pair::{CalibratedStereoPair, MIN_DEPTH_M};
use super::part_pose::StereoPartPoseConfig;

/// Segment-segment intersection returning `(t_a, t_b, intersection_xy)`.
pub(super) fn segment_intersection(
    a0: [f64; 2],
    a1: [f64; 2],
    b0: [f64; 2],
    b1: [f64; 2],
) -> Option<(f64, f64, [f64; 2])> {
    let r = [a1[0] - a0[0], a1[1] - a0[1]];
    let s = [b1[0] - b0[0], b1[1] - b0[1]];
    let denom = r[0] * s[1] - r[1] * s[0];
    if denom.abs() < 1e-9 {
        return None;
    }
    let qp = [b0[0] - a0[0], b0[1] - a0[1]];
    let t = (qp[0] * s[1] - qp[1] * s[0]) / denom;
    let u = (qp[0] * r[1] - qp[1] * r[0]) / denom;
    if (-1e-5..=1.0 + 1e-5).contains(&t) && (-1e-5..=1.0 + 1e-5).contains(&u) {
        let tc = t.clamp(0.0, 1.0);
        Some((
            tc,
            u.clamp(0.0, 1.0),
            [a0[0] + tc * r[0], a0[1] + tc * r[1]],
        ))
    } else {
        None
    }
}

/// Outward/inward unit normal of segment `(b0 -> b1)` matching `vision_metrology::Curve` right-hand normal
/// (`(-t_y, t_x)` when traversed with CCW orientation).
pub(super) fn segment_normal_and_len(b0: [f64; 2], b1: [f64; 2]) -> ([f64; 2], f64) {
    let dx = b1[0] - b0[0];
    let dy = b1[1] - b0[1];
    let len = dx.hypot(dy);
    if len < 1e-9 {
        ([0.0, 0.0], 0.0)
    } else {
        ([-dy / len, dx / len], len)
    }
}

#[derive(Clone, Debug)]
pub(super) struct EpipolarCandidate {
    pub(super) sample_idx: usize,
    pub(super) px_left: [f64; 2],
    pub(super) px_right: [f64; 2],
    pub(super) stereo_pt: StereoPoint3D,
}

/// Compute local baseline-aligned image directions `(e_left, e_right)` at `px_left` so
/// contour normal polarity along the baseline direction matches between left and right images.
pub(super) fn epipolar_directions_at_pixel(
    pair: &CalibratedStereoPair,
    px_left: [f64; 2],
    z_mid_m: f64,
) -> Option<([f64; 2], [f64; 2])> {
    let ray_l = pair
        .cam_left
        .backproject_pixel(&Point2::new(px_left[0], px_left[1]));
    let d_l = ray_l.direction;
    if d_l.z.abs() <= 1e-6 {
        return None;
    }
    let p_mid_l = Point3::from((d_l / d_l.z) * z_mid_m);
    let b_dir = pair.left_se3_right.translation.vector.normalize();
    let p_shift_l = p_mid_l + b_dir * 0.015;
    let right_se3_left = pair.left_se3_right.inverse();

    let pl0 = pair.cam_left.project_point(&p_mid_l)?;
    let pl1 = pair.cam_left.project_point(&p_shift_l)?;
    let el_vec = [pl1.x - pl0.x, pl1.y - pl0.y];
    let el_len = el_vec[0].hypot(el_vec[1]);
    if el_len < 1e-6 {
        return None;
    }

    let pr0 = pair.cam_right.project_point(&(right_se3_left * p_mid_l))?;
    let pr1 = pair
        .cam_right
        .project_point(&(right_se3_left * p_shift_l))?;
    let er_vec = [pr1.x - pr0.x, pr1.y - pr0.y];
    let er_len = er_vec[0].hypot(er_vec[1]);
    if er_len < 1e-6 {
        return None;
    }
    Some((
        [el_vec[0] / el_len, el_vec[1] / el_len],
        [er_vec[0] / er_len, er_vec[1] / er_len],
    ))
}

/// Find all epipolar curve intersections against `right_curve` for `px_left`.
#[allow(clippy::too_many_arguments)]
pub(super) fn find_epipolar_curve_matches(
    pair: &CalibratedStereoPair,
    sample_idx: usize,
    px_left: [f64; 2],
    left_tangent: [f64; 2],
    left_normal: [f64; 2],
    right_curve: &Curve,
    z_min_m: f64,
    z_max_m: f64,
    epipolar_steps: usize,
    max_epipolar_dir_cos: f64,
    max_epipolar_err_px: f64,
    out: &mut Vec<EpipolarCandidate>,
) {
    let z_mid = 0.5 * (z_min_m + z_max_m);
    let Some((e_l, e_r)) = epipolar_directions_at_pixel(pair, px_left, z_mid) else {
        return;
    };
    let align_cos = (left_tangent[0] * e_l[0] + left_tangent[1] * e_l[1]).abs();
    if align_cos > max_epipolar_dir_cos {
        return;
    }
    let pol_left = left_normal[0] * e_l[0] + left_normal[1] * e_l[1];
    if pol_left.abs() < 0.08 {
        return;
    }

    let epi_pts = pair.project_epipolar_curve(px_left, z_min_m, z_max_m, epipolar_steps);
    if epi_pts.len() < 2 {
        return;
    }
    let r_pts = right_curve.points();
    if r_pts.len() < 2 {
        return;
    }
    let n_seg = if right_curve.is_closed() {
        r_pts.len()
    } else {
        r_pts.len() - 1
    };

    for seg_i in 0..n_seg {
        let p0 = r_pts[seg_i];
        let p1 = r_pts[(seg_i + 1) % r_pts.len()];
        let b0 = [f64::from(p0.x), f64::from(p0.y)];
        let b1 = [f64::from(p1.x), f64::from(p1.y)];
        let (n_r, seg_len) = segment_normal_and_len(b0, b1);
        if seg_len < 1e-6 {
            continue;
        }
        let pol_right = n_r[0] * e_r[0] + n_r[1] * e_r[1];
        if pol_left * pol_right <= 0.0 {
            continue;
        }

        for epi_win in epi_pts.windows(2) {
            let a0 = epi_win[0].0;
            let a1 = epi_win[1].0;
            if let Some((_, _, hit_r)) = segment_intersection(a0, a1, b0, b1)
                && let Ok(st) = pair.triangulate_pixel_pair(px_left, hit_r)
                && st.epipolar_err_px <= max_epipolar_err_px
            {
                // Avoid near-duplicate hits from adjacent epipolar polyline vertices.
                let dup = out.iter().any(|prev| {
                    prev.sample_idx == sample_idx
                        && (prev.px_right[0] - hit_r[0]).hypot(prev.px_right[1] - hit_r[1]) < 0.5
                });
                if !dup {
                    out.push(EpipolarCandidate {
                        sample_idx,
                        px_left,
                        px_right: hit_r,
                        stereo_pt: st,
                    });
                }
            }
        }
    }
}

pub(super) fn fit_plane_ransac(
    candidates: &[EpipolarCandidate],
    inlier_tol_m: f64,
    seed: u64,
    min_inliers: usize,
) -> Result<(Vec<EpipolarCandidate>, StereoPlaneEstimate)> {
    let mut distinct_samples: Vec<usize> = candidates.iter().map(|c| c.sample_idx).collect();
    distinct_samples.sort_unstable();
    distinct_samples.dedup();
    if distinct_samples.len() < 3 || candidates.len() < min_inliers {
        return Err(PerceptionError::NoValidFeature(format!(
            "insufficient stereo correspondence candidates ({} across {} samples)",
            candidates.len(),
            distinct_samples.len()
        )));
    }

    let mut rng = DeterministicRng::new(seed);
    let n = candidates.len();
    let mut best_model: Option<(Vector3<f64>, Vector3<f64>)> = None;
    let mut best_score = (0usize, f64::NEG_INFINITY);

    for _ in 0..160 {
        let i0 = ((rng.uniform01() * n as f64) as usize).min(n - 1);
        let i1 = ((rng.uniform01() * n as f64) as usize).min(n - 1);
        let i2 = ((rng.uniform01() * n as f64) as usize).min(n - 1);
        let c0 = &candidates[i0];
        let c1 = &candidates[i1];
        let c2 = &candidates[i2];
        if c0.sample_idx == c1.sample_idx
            || c1.sample_idx == c2.sample_idx
            || c0.sample_idx == c2.sample_idx
        {
            continue;
        }
        let p0 = Vector3::from_row_slice(&c0.stereo_pt.point_cam_m);
        let p1 = Vector3::from_row_slice(&c1.stereo_pt.point_cam_m);
        let p2 = Vector3::from_row_slice(&c2.stereo_pt.point_cam_m);
        let cross = (p1 - p0).cross(&(p2 - p0));
        let norm = cross.norm();
        if norm < 1e-6 {
            continue;
        }
        let mut normal = cross / norm;
        if normal.z > 0.0 {
            normal = -normal;
        }

        // Count at most one best-fitting candidate per sample index.
        let mut count = 0usize;
        let mut score_sum = 0.0_f64;
        for &s_idx in &distinct_samples {
            let best_dist = candidates
                .iter()
                .filter(|c| c.sample_idx == s_idx)
                .map(|c| {
                    let p = Vector3::from_row_slice(&c.stereo_pt.point_cam_m);
                    normal.dot(&(p - p0)).abs()
                })
                .fold(f64::INFINITY, f64::min);
            if best_dist <= inlier_tol_m {
                count += 1;
                score_sum += (inlier_tol_m - best_dist).max(0.0);
            }
        }
        if count > best_score.0 || (count == best_score.0 && score_sum > best_score.1) {
            best_score = (count, score_sum);
            best_model = Some((p0, normal));
        }
    }

    let (p_ref, n_init) = best_model.ok_or_else(|| {
        PerceptionError::NoValidFeature("RANSAC could not find a valid 3D stereo plane".to_owned())
    })?;

    let mut inliers = Vec::with_capacity(distinct_samples.len());
    for &s_idx in &distinct_samples {
        let best_cand = candidates
            .iter()
            .filter(|c| c.sample_idx == s_idx)
            .min_by(|a, b| {
                let da = n_init
                    .dot(&(Vector3::from_row_slice(&a.stereo_pt.point_cam_m) - p_ref))
                    .abs();
                let db = n_init
                    .dot(&(Vector3::from_row_slice(&b.stereo_pt.point_cam_m) - p_ref))
                    .abs();
                da.total_cmp(&db)
            });
        if let Some(c) = best_cand {
            let d = n_init
                .dot(&(Vector3::from_row_slice(&c.stereo_pt.point_cam_m) - p_ref))
                .abs();
            if d <= inlier_tol_m {
                inliers.push(c.clone());
            }
        }
    }

    if inliers.len() < min_inliers {
        return Err(PerceptionError::NoValidFeature(format!(
            "stereo plane inliers ({}) below minimum ({min_inliers})",
            inliers.len()
        )));
    }

    let plane = refine_plane_weighted(&inliers)?;
    Ok((inliers, plane))
}

pub(super) fn refine_plane_weighted(inliers: &[EpipolarCandidate]) -> Result<StereoPlaneEstimate> {
    let mut w_sum = 0.0_f64;
    let mut centroid = Vector3::<f64>::zeros();
    let weights: Vec<f64> = inliers
        .iter()
        .map(|c| 1.0 / c.stereo_pt.cov_meas_m2[2][2].max(1e-10))
        .collect();
    for (c, &w) in inliers.iter().zip(&weights) {
        let p = Vector3::from_row_slice(&c.stereo_pt.point_cam_m);
        centroid += p * w;
        w_sum += w;
    }
    if w_sum <= 1e-12 {
        return Err(PerceptionError::NoValidFeature(
            "degenerate stereo weights in plane fit".to_owned(),
        ));
    }
    centroid /= w_sum;

    let mut cov = Matrix3::<f64>::zeros();
    for (c, &w) in inliers.iter().zip(&weights) {
        let dp = Vector3::from_row_slice(&c.stereo_pt.point_cam_m) - centroid;
        cov += (dp * dp.transpose()) * (w / w_sum);
    }
    let eig = SymmetricEigen::new(cov);
    let mut min_idx = 0usize;
    for k in 1..3 {
        if eig.eigenvalues[k] < eig.eigenvalues[min_idx] {
            min_idx = k;
        }
    }
    let mut normal = eig.eigenvectors.column(min_idx).into_owned().normalize();
    if normal.z > 0.0 {
        normal = -normal;
    }

    let mut sq_err = 0.0_f64;
    let mut z_var_inv_sum = 0.0_f64;
    let mut span_sq_sum = 0.0_f64;
    for c in inliers {
        let dp = Vector3::from_row_slice(&c.stereo_pt.point_cam_m) - centroid;
        let dist = normal.dot(&dp);
        sq_err += dist * dist;
        z_var_inv_sum += 1.0 / c.stereo_pt.cov_meas_m2[2][2].max(1e-10);
        span_sq_sum += (dp - normal * dist).norm_squared();
    }
    let rms_m = (sq_err / inliers.len() as f64).sqrt();
    let depth_sigma_m = (1.0 / z_var_inv_sum.max(1.0)).sqrt();
    let span_rms_m = (span_sq_sum / inliers.len() as f64).sqrt().max(0.01);
    let normal_sigma_rad = rms_m / ((inliers.len() as f64).sqrt() * span_rms_m);

    Ok(StereoPlaneEstimate {
        origin_cam_m: [centroid.x, centroid.y, centroid.z],
        normal_cam: [normal.x, normal.y, normal.z],
        inlier_count: inliers.len(),
        rms_mm: m_to_mm(rms_m),
        depth_sigma_mm: m_to_mm(depth_sigma_m),
        normal_sigma_deg: normal_sigma_rad.to_degrees(),
    })
}

/// Build an orthonormal plane frame `left_se3_plane` whose `+Z` points toward the camera
/// (`normal_cam`) and `+X/+Y` preserve camera right/up handedness (identical to `table`).
pub(super) fn plane_frame_in_left_cam(plane: &StereoPlaneEstimate) -> Isometry3<f64> {
    let origin = Vector3::from_row_slice(&plane.origin_cam_m);
    let mut z_axis = Vector3::from_row_slice(&plane.normal_cam).normalize();
    if z_axis.z > 0.0 {
        z_axis = -z_axis;
    }
    let x_proj = Vector3::x() - z_axis * z_axis.x;
    let x_axis = if x_proj.norm() > 1e-6 {
        x_proj.normalize()
    } else {
        Vector3::y().cross(&z_axis).normalize()
    };
    let y_axis = z_axis.cross(&x_axis).normalize();
    let rot = UnitQuaternion::from_rotation_matrix(&Rotation3::from_basis_unchecked(&[
        x_axis, y_axis, z_axis,
    ]));
    Isometry3::from_parts(Translation3::from(origin), rot)
}

pub(super) fn lift_pixel_curve_to_plane_mm(
    cam_left: &CalibCameraModel,
    left_se3_plane: &Isometry3<f64>,
    curve_px: &Curve,
) -> Result<Curve> {
    let plane_se3_left = left_se3_plane.inverse();
    let origin_plane = plane_se3_left.translation.vector;
    let mut pts_mm = Vec::with_capacity(curve_px.points().len());
    for p in curve_px.points() {
        let ray = cam_left.backproject_pixel(&Point2::new(f64::from(p.x), f64::from(p.y)));
        let d_plane = plane_se3_left.rotation * ray.direction;
        if d_plane.z.abs() < 1e-6 {
            return Err(PerceptionError::NoValidFeature(
                "viewing ray parallel to measured stereo plane".to_owned(),
            ));
        }
        let t = -origin_plane.z / d_plane.z;
        if t <= MIN_DEPTH_M {
            return Err(PerceptionError::NoValidFeature(
                "ray intersects measured stereo plane behind camera".to_owned(),
            ));
        }
        let hit_m = origin_plane + d_plane * t;
        pts_mm.push(Point2f::new(
            m_to_mm(hit_m.x) as f32,
            m_to_mm(hit_m.y) as f32,
        ));
    }
    if curve_px.is_closed() {
        Ok(Curve::closed(pts_mm)?)
    } else {
        Ok(Curve::open(pts_mm)?)
    }
}

/// Shared stereo contour plane fit across left/right subpixel contours.
pub(super) struct StereoContourPlaneFit {
    pub(super) pair: CalibratedStereoPair,
    pub(super) curve_left_px: Curve,
    pub(super) curve_right_px: Curve,
    pub(super) support_left: f64,
    pub(super) support_right: f64,
    pub(super) inliers: Vec<EpipolarCandidate>,
    pub(super) plane: StereoPlaneEstimate,
    pub(super) left_se3_plane: Isometry3<f64>,
    pub(super) contour_plane_mm: Curve,
    pub(super) diagnostics: StereoDiagnostics,
}

pub(super) fn fit_contour_plane_from_stereo(
    img_left: &Image<u8>,
    img_right: &Image<u8>,
    rig: &StereoRigCalibration,
    cfg: &StereoPartPoseConfig,
) -> Result<StereoContourPlaneFit> {
    let pair = CalibratedStereoPair::from_rig(rig, cfg.pixel_sigma_px)?;
    let ext_l = extract_refined_pixel_contour(img_left, &cfg.part_pose)?;
    let ext_r = extract_refined_pixel_contour(img_right, &cfg.part_pose)?;
    fit_curves_to_plane(
        pair,
        ext_l.curve,
        ext_r.curve,
        ext_l.support,
        ext_r.support,
        cfg,
    )
}

pub(super) fn fit_curves_to_plane(
    pair: CalibratedStereoPair,
    curve_left_px: Curve,
    curve_right_px: Curve,
    support_left: f64,
    support_right: f64,
    cfg: &StereoPartPoseConfig,
) -> Result<StereoContourPlaneFit> {
    let len_l = f64::from(curve_left_px.length());
    let n_samples = cfg.contour_match_samples.max(12);
    let mut candidates = Vec::new();
    for i in 0..n_samples {
        let s = (i as f64 / n_samples as f64) * len_l;
        let Some(cp) = curve_left_px.at(s as f32) else {
            continue;
        };
        find_epipolar_curve_matches(
            &pair,
            i,
            [f64::from(cp.point.x), f64::from(cp.point.y)],
            [f64::from(cp.tangent.x), f64::from(cp.tangent.y)],
            [f64::from(cp.normal.x), f64::from(cp.normal.y)],
            &curve_right_px,
            cfg.z_min_m,
            cfg.z_max_m,
            cfg.epipolar_samples,
            cfg.max_epipolar_dir_cos,
            cfg.max_epipolar_err_px,
            &mut candidates,
        );
    }

    let (inliers, plane) = fit_plane_ransac(
        &candidates,
        mm_to_m(cfg.plane_inlier_tol_mm),
        cfg.ransac_seed,
        cfg.min_stereo_inliers,
    )?;
    if plane.rms_mm > cfg.max_plane_rms_mm {
        return Err(PerceptionError::NoValidFeature(format!(
            "stereo plane fit residual ({:.3} mm) exceeds limit ({:.3} mm)",
            plane.rms_mm, cfg.max_plane_rms_mm
        )));
    }

    let left_se3_plane = plane_frame_in_left_cam(&plane);
    let contour_plane_mm =
        lift_pixel_curve_to_plane_mm(&pair.cam_left, &left_se3_plane, &curve_left_px)?;

    let epi_errs: Vec<f64> = inliers
        .iter()
        .map(|c| c.stereo_pt.epipolar_err_px)
        .collect();
    let median_epipolar_err_px = median_finite(epi_errs.iter().copied()).unwrap_or(0.0);
    let max_epipolar_err_px = epi_errs.iter().copied().fold(0.0_f64, f64::max);

    let mut var_sum = [0.0_f64; 3];
    for c in &inliers {
        var_sum[0] += c.stereo_pt.cov_total_m2[0][0];
        var_sum[1] += c.stereo_pt.cov_total_m2[1][1];
        var_sum[2] += c.stereo_pt.cov_total_m2[2][2];
    }
    let n_inl = inliers.len() as f64;
    let pos_sigma_mm = [
        m_to_mm((var_sum[0] / n_inl).sqrt()),
        m_to_mm((var_sum[1] / n_inl).sqrt()),
        plane.depth_sigma_mm,
    ];
    let diagnostics = StereoDiagnostics {
        eye_mode: StereoEyeMode::Binocular,
        valid_matches: inliers.len(),
        median_epipolar_err_px,
        max_epipolar_err_px,
        plane_rms_mm: Some(plane.rms_mm),
        pos_sigma_mm: Some(pos_sigma_mm),
        watchdog_fault: false,
    };

    Ok(StereoContourPlaneFit {
        pair,
        curve_left_px,
        curve_right_px,
        support_left,
        support_right,
        inliers,
        plane,
        left_se3_plane,
        contour_plane_mm,
        diagnostics,
    })
}

pub(super) fn collect_epipolar_curve_matches(
    pair: &CalibratedStereoPair,
    clean_points_px: &[Point2f],
    curve_l: &Curve,
    curve_r: &Curve,
    z_min_m: f64,
    z_max_m: f64,
    max_epipolar_err_px: f64,
) -> Vec<EpipolarCandidate> {
    let mut matched = Vec::new();
    for (idx, pt_l) in clean_points_px.iter().enumerate() {
        let Some(cp) = curve_l.at(curve_l.nearest(*pt_l, 0.0).map_or(0.0, |n| n.s)) else {
            continue;
        };
        find_epipolar_curve_matches(
            pair,
            idx,
            [f64::from(pt_l.x), f64::from(pt_l.y)],
            [f64::from(cp.tangent.x), f64::from(cp.tangent.y)],
            [f64::from(cp.normal.x), f64::from(cp.normal.y)],
            curve_r,
            z_min_m,
            z_max_m,
            16,
            0.92,
            max_epipolar_err_px,
            &mut matched,
        );
    }
    matched
}
