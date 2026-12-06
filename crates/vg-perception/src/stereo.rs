//! Calibrated stereo metrology: distorted two-ray triangulation, 3x3 covariance
//! propagation, epipolar self-check watchdog, 6-DOF elevated/tilted part pose without
//! `z_table = 0` assumptions, and glare-aware binocular/single-eye edge tracking.

use std::collections::VecDeque;

use etendue_core::calibration::CameraModel as CalibCameraModel;
use nalgebra::{
    Isometry3, Matrix3, Point2, Point3, Rotation3, SymmetricEigen, Translation3, UnitQuaternion,
    Vector3,
};
use serde::{Deserialize, Serialize};
use vg_core::frames::{m_to_mm, mm_to_m};
use vg_core::{
    CalibrationBridge, CalibrationUncertainty, DeterministicRng, LocalEdgeObservation,
    ObservationStatus, OverlayPoint2D, OverlayPolyline2D, OverlaySnapshot2D, StereoDiagnostics,
    StereoEyeMode, StereoPlaneEstimate, StereoPoint3D, StereoRigCalibration, TaskCovariance2D,
};
use vision_metrology::contour::{Connectivity, simplify_polyline_rdp};
use vision_metrology::curve::{Curve, OffsetConfig};
use vision_metrology::segment::{LoopKind, boundaries_of_mask, otsu_threshold, threshold_binary};
use vision_metrology::{Image, Point2f};

use crate::error::{PerceptionError, Result};
use crate::eye_in_hand::{CameraEdgeTrack, LocalTrackerConfig, track_edge_on_plane};
use crate::part_pose::{
    PartModel, PartPoseConfig, extract_refined_pixel_contour, register_contour,
};

/// Default finite-difference step for triangulation Jacobians (pixels).
const JACOBIAN_STEP_PX: f64 = 1e-3;
/// Minimum valid camera-frame depth for triangulated points (metres).
const MIN_DEPTH_M: f64 = 0.02;

/// Prepared calibrated stereo camera pair sharing `CalibrationBridge::to_calib_camera`.
#[derive(Clone, Debug)]
pub struct CalibratedStereoPair {
    cam_left: CalibCameraModel,
    cam_right: CalibCameraModel,
    left_se3_right: Isometry3<f64>,
    baseline_m: f64,
    baseline_sigma_m: f64,
    vergence_sigma_rad: f64,
    pixel_sigma_px: f64,
    left_resolution: [u32; 2],
    right_resolution: [u32; 2],
}

impl CalibratedStereoPair {
    /// Construct a calibrated stereo solver from assumed [`StereoRigCalibration`].
    pub fn from_rig(rig: &StereoRigCalibration, pixel_sigma_px: f64) -> Result<Self> {
        let cam_left = CalibrationBridge::to_calib_camera(&rig.left.params)?;
        let cam_right = CalibrationBridge::to_calib_camera(&rig.right.params)?;
        let baseline_m = rig.baseline_m();
        if baseline_m < 1e-6 {
            return Err(PerceptionError::NoValidFeature(
                "stereo baseline must be positive".to_owned(),
            ));
        }
        Ok(Self {
            cam_left,
            cam_right,
            left_se3_right: rig.left_se3_right,
            baseline_m,
            baseline_sigma_m: mm_to_m(rig.baseline_sigma_mm.max(0.0)),
            vergence_sigma_rad: rig.vergence_sigma_deg.max(0.0).to_radians(),
            pixel_sigma_px: pixel_sigma_px.max(0.01),
            left_resolution: rig.left.resolution,
            right_resolution: rig.right.resolution,
        })
    }

    /// Borrow the underlying left camera projection model.
    #[must_use]
    pub const fn cam_left(&self) -> &CalibCameraModel {
        &self.cam_left
    }

    /// Borrow the underlying right camera projection model.
    #[must_use]
    pub const fn cam_right(&self) -> &CalibCameraModel {
        &self.cam_right
    }

    /// Calibrated relative extrinsics `left_se3_right`.
    #[must_use]
    pub const fn left_se3_right(&self) -> &Isometry3<f64> {
        &self.left_se3_right
    }

    /// Left camera image resolution `[width, height]`.
    #[must_use]
    pub const fn left_resolution(&self) -> [u32; 2] {
        self.left_resolution
    }

    /// Right camera image resolution `[width, height]`.
    #[must_use]
    pub const fn right_resolution(&self) -> [u32; 2] {
        self.right_resolution
    }

    fn triangulate_raw(
        &self,
        left_se3_right: &Isometry3<f64>,
        px_left: [f64; 2],
        px_right: [f64; 2],
    ) -> Result<(Point3<f64>, f64, f64)> {
        let ray_l = self
            .cam_left
            .backproject_pixel(&Point2::new(px_left[0], px_left[1]));
        let ray_r = self
            .cam_right
            .backproject_pixel(&Point2::new(px_right[0], px_right[1]));
        let d_l = ray_l.direction.normalize();
        let d_r_local = ray_r.direction.normalize();

        let o_r = left_se3_right.translation.vector;
        let d_r = left_se3_right.rotation * d_r_local;

        let b = d_l.dot(&d_r).clamp(-1.0, 1.0);
        let denom = 1.0 - b * b;
        if denom < 1e-6 {
            return Err(PerceptionError::NoValidFeature(
                "stereo rays are nearly parallel".to_owned(),
            ));
        }

        let d_l_or = d_l.dot(&o_r);
        let d_r_or = d_r.dot(&o_r);
        let s_l = (d_l_or - b * d_r_or) / denom;
        let s_r = b * s_l - d_r_or;
        if s_l <= MIN_DEPTH_M || s_r <= MIN_DEPTH_M {
            return Err(PerceptionError::NoValidFeature(
                "triangulated point falls behind stereo camera".to_owned(),
            ));
        }

        let p_l = d_l * s_l;
        let p_r = o_r + d_r * s_r;
        let p_mid = Point3::from(0.5 * (p_l + p_r));
        let p_in_r = left_se3_right.inverse() * p_mid;
        if p_mid.z <= MIN_DEPTH_M || p_in_r.z <= MIN_DEPTH_M {
            return Err(PerceptionError::NoValidFeature(
                "triangulated depth below minimum range".to_owned(),
            ));
        }

        let proj_l = self.cam_left.project_point(&p_mid).ok_or_else(|| {
            PerceptionError::NoValidFeature("point outside left projection".to_owned())
        })?;
        let proj_r = self.cam_right.project_point(&p_in_r).ok_or_else(|| {
            PerceptionError::NoValidFeature("point outside right projection".to_owned())
        })?;
        let e_epi = ((proj_l.x - px_left[0]).powi(2)
            + (proj_l.y - px_left[1]).powi(2)
            + (proj_r.x - px_right[0]).powi(2)
            + (proj_r.y - px_right[1]).powi(2))
        .sqrt();
        let tri_angle_deg = b.abs().clamp(0.0, 1.0).acos().to_degrees();
        Ok((p_mid, e_epi, tri_angle_deg))
    }

    /// Triangulate a distorted left/right pixel pair with joint reprojection residual and
    /// propagated 3x3 measurement + calibration covariance in the left camera frame.
    pub fn triangulate_pixel_pair(
        &self,
        px_left: [f64; 2],
        px_right: [f64; 2],
    ) -> Result<StereoPoint3D> {
        let (p_mid, epipolar_err_px, triangulation_angle_deg) =
            self.triangulate_raw(&self.left_se3_right, px_left, px_right)?;

        let mut cov_meas = Matrix3::<f64>::zeros();
        let var_px = self.pixel_sigma_px * self.pixel_sigma_px;
        let perturbations = [
            ([JACOBIAN_STEP_PX, 0.0], [0.0, 0.0]),
            ([0.0, JACOBIAN_STEP_PX], [0.0, 0.0]),
            ([0.0, 0.0], [JACOBIAN_STEP_PX, 0.0]),
            ([0.0, 0.0], [0.0, JACOBIAN_STEP_PX]),
        ];
        for (dl, dr) in perturbations {
            let p_plus = self
                .triangulate_raw(
                    &self.left_se3_right,
                    [px_left[0] + dl[0], px_left[1] + dl[1]],
                    [px_right[0] + dr[0], px_right[1] + dr[1]],
                )
                .map(|v| v.0)
                .unwrap_or(p_mid);
            let p_minus = self
                .triangulate_raw(
                    &self.left_se3_right,
                    [px_left[0] - dl[0], px_left[1] - dl[1]],
                    [px_right[0] - dr[0], px_right[1] - dr[1]],
                )
                .map(|v| v.0)
                .unwrap_or(p_mid);
            let col = (p_plus - p_minus) / (2.0 * JACOBIAN_STEP_PX);
            cov_meas += (col * col.transpose()) * var_px;
        }

        // Propagate baseline and vergence calibration priors into cov_total_m2.
        let mut cov_cal = Matrix3::<f64>::zeros();
        if self.baseline_sigma_m > 0.0 {
            let scale = self.baseline_sigma_m / self.baseline_m;
            let t = self.left_se3_right.translation.vector;
            let iso_p = Isometry3::from_parts(
                Translation3::from(t * (1.0 + scale)),
                self.left_se3_right.rotation,
            );
            let iso_m = Isometry3::from_parts(
                Translation3::from(t * (1.0 - scale)),
                self.left_se3_right.rotation,
            );
            if let (Ok(pp), Ok(pm)) = (
                self.triangulate_raw(&iso_p, px_left, px_right),
                self.triangulate_raw(&iso_m, px_left, px_right),
            ) {
                let d_b = 0.5 * (pp.0 - pm.0);
                cov_cal += d_b * d_b.transpose();
            }
        }
        if self.vergence_sigma_rad > 0.0 {
            let rot_p =
                UnitQuaternion::from_axis_angle(&Vector3::y_axis(), self.vergence_sigma_rad);
            let rot_m =
                UnitQuaternion::from_axis_angle(&Vector3::y_axis(), -self.vergence_sigma_rad);
            let iso_p = Isometry3::from_parts(
                self.left_se3_right.translation,
                self.left_se3_right.rotation * rot_p,
            );
            let iso_m = Isometry3::from_parts(
                self.left_se3_right.translation,
                self.left_se3_right.rotation * rot_m,
            );
            if let (Ok(pp), Ok(pm)) = (
                self.triangulate_raw(&iso_p, px_left, px_right),
                self.triangulate_raw(&iso_m, px_left, px_right),
            ) {
                let d_v = 0.5 * (pp.0 - pm.0);
                cov_cal += d_v * d_v.transpose();
            }
        }
        let cov_total = cov_meas + cov_cal;

        Ok(StereoPoint3D {
            point_cam_m: [p_mid.x, p_mid.y, p_mid.z],
            epipolar_err_px,
            triangulation_angle_deg,
            cov_meas_m2: mat3_to_array(&cov_meas),
            cov_total_m2: mat3_to_array(&cov_total),
        })
    }

    /// Sample the distorted right-image epipolar curve corresponding to `px_left`
    /// uniformly in inverse depth across `[z_min_m, z_max_m]`, returning `(px_right, depth_m)`.
    #[must_use]
    pub fn project_epipolar_curve(
        &self,
        px_left: [f64; 2],
        z_min_m: f64,
        z_max_m: f64,
        steps: usize,
    ) -> Vec<([f64; 2], f64)> {
        let ray_l = self
            .cam_left
            .backproject_pixel(&Point2::new(px_left[0], px_left[1]));
        let d_l = ray_l.direction;
        let inv_z_dir = if d_l.z.abs() > 1e-6 {
            d_l / d_l.z
        } else {
            return Vec::new();
        };
        let z_lo = z_min_m.max(0.05);
        let z_hi = z_max_m.max(z_lo + 0.05);
        let inv_lo = 1.0 / z_hi;
        let inv_hi = 1.0 / z_lo;
        let n = steps.max(4);
        let right_se3_left = self.left_se3_right.inverse();
        let rw = f64::from(self.right_resolution[0]);
        let rh = f64::from(self.right_resolution[1]);

        let mut pts = Vec::with_capacity(n + 1);
        for k in 0..=n {
            let frac = k as f64 / n as f64;
            let z = 1.0 / (inv_lo + frac * (inv_hi - inv_lo));
            let p_l = Point3::from(inv_z_dir * z);
            let p_r = right_se3_left * p_l;
            if p_r.z <= MIN_DEPTH_M {
                continue;
            }
            if let Some(px_r) = self.cam_right.project_point(&p_r)
                && px_r.x >= -8.0
                && px_r.x <= rw + 8.0
                && px_r.y >= -8.0
                && px_r.y <= rh + 8.0
            {
                pts.push(([px_r.x, px_r.y], z));
            }
        }
        pts
    }
}

fn mat3_to_array(m: &Matrix3<f64>) -> [[f64; 3]; 3] {
    [
        [m[(0, 0)], m[(0, 1)], m[(0, 2)]],
        [m[(1, 0)], m[(1, 1)], m[(1, 2)]],
        [m[(2, 0)], m[(2, 1)], m[(2, 2)]],
    ]
}

/// Triangulate a single distorted left/right pixel pair using calibrated rig extrinsics.
pub fn triangulate_pixel_pair(
    rig: &StereoRigCalibration,
    px_left: [f64; 2],
    px_right: [f64; 2],
    pixel_sigma_px: f64,
) -> Result<StereoPoint3D> {
    let pair = CalibratedStereoPair::from_rig(rig, pixel_sigma_px)?;
    pair.triangulate_pixel_pair(px_left, px_right)
}

/// Configuration for the rolling stereo epipolar calibration watchdog.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct StereoWatchdogConfig {
    /// Sliding frame history length used for the rolling median epipolar error.
    pub window_size: usize,
    /// Minimum frames required before triggering a calibration fault.
    pub min_frames: usize,
    /// Epipolar residual threshold above which frames count toward a fault (pixels).
    pub epipolar_threshold_px: f64,
    /// Consecutive frames exceeding the rolling threshold before latching `faulted = true`.
    pub consecutive_exceed_limit: usize,
}

impl Default for StereoWatchdogConfig {
    fn default() -> Self {
        Self {
            window_size: 15,
            min_frames: 5,
            epipolar_threshold_px: 0.60,
            consecutive_exceed_limit: 3,
        }
    }
}

/// Rolling epipolar residual monitor that flags unmodeled stereo roll/pitch/vergence drift.
#[derive(Clone, Debug)]
pub struct StereoCalibrationWatchdog {
    cfg: StereoWatchdogConfig,
    history: VecDeque<f64>,
    consecutive_exceed: usize,
    faulted: bool,
}

impl StereoCalibrationWatchdog {
    /// Create a fresh epipolar watchdog with `cfg`.
    #[must_use]
    pub fn new(cfg: StereoWatchdogConfig) -> Self {
        Self {
            cfg,
            history: VecDeque::with_capacity(cfg.window_size.max(1)),
            consecutive_exceed: 0,
            faulted: false,
        }
    }

    /// Record the frame's median epipolar residual (px) and return whether the watchdog is faulted.
    pub fn update(&mut self, median_epipolar_err_px: f64) -> bool {
        if !median_epipolar_err_px.is_finite() {
            return self.faulted;
        }
        let max_len = self.cfg.window_size.max(1);
        if self.history.len() >= max_len {
            self.history.pop_front();
        }
        self.history.push_back(median_epipolar_err_px);
        if self.history.len() >= self.cfg.min_frames
            && let Some(med) = self.rolling_median_px()
        {
            if med > self.cfg.epipolar_threshold_px {
                self.consecutive_exceed += 1;
                if self.consecutive_exceed >= self.cfg.consecutive_exceed_limit.max(1) {
                    self.faulted = true;
                }
            } else {
                self.consecutive_exceed = 0;
            }
        }
        self.faulted
    }

    /// Rolling median epipolar error over the active frame window (pixels).
    #[must_use]
    pub fn rolling_median_px(&self) -> Option<f64> {
        median_slice_iter(self.history.iter().copied())
    }

    /// Whether the watchdog has latched a calibration fault.
    #[must_use]
    pub const fn is_faulted(&self) -> bool {
        self.faulted
    }

    /// Clear fault latch and sliding history.
    pub fn reset(&mut self) {
        self.history.clear();
        self.consecutive_exceed = 0;
        self.faulted = false;
    }
}

fn median_slice_iter(iter: impl Iterator<Item = f64>) -> Option<f64> {
    let mut vals: Vec<f64> = iter.filter(|v| v.is_finite()).collect();
    if vals.is_empty() {
        return None;
    }
    vals.sort_by(f64::total_cmp);
    let mid = vals.len() / 2;
    Some(if vals.len().is_multiple_of(2) {
        0.5 * (vals[mid - 1] + vals[mid])
    } else {
        vals[mid]
    })
}

/// Segment-segment intersection returning `(t_a, t_b, intersection_xy)`.
fn segment_intersection(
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
fn segment_normal_and_len(b0: [f64; 2], b1: [f64; 2]) -> ([f64; 2], f64) {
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
struct EpipolarCandidate {
    sample_idx: usize,
    px_left: [f64; 2],
    px_right: [f64; 2],
    stereo_pt: StereoPoint3D,
}

/// Compute local baseline-aligned image directions `(e_left, e_right)` at `px_left` so
/// contour normal polarity along the baseline direction matches between left and right images.
fn epipolar_directions_at_pixel(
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
fn find_epipolar_curve_matches(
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

fn fit_plane_ransac(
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

fn refine_plane_weighted(inliers: &[EpipolarCandidate]) -> Result<StereoPlaneEstimate> {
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
fn plane_frame_in_left_cam(plane: &StereoPlaneEstimate) -> Isometry3<f64> {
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

fn lift_pixel_curve_to_plane_mm(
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

/// Shared stereo contour plane fit across left/right subpixel contours.
struct StereoContourPlaneFit {
    pair: CalibratedStereoPair,
    curve_left_px: Curve,
    curve_right_px: Curve,
    support_left: f64,
    support_right: f64,
    inliers: Vec<EpipolarCandidate>,
    plane: StereoPlaneEstimate,
    left_se3_plane: Isometry3<f64>,
    contour_plane_mm: Curve,
    diagnostics: StereoDiagnostics,
}

fn fit_contour_plane_from_stereo(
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

fn fit_curves_to_plane(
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
    let median_epipolar_err_px = median_slice_iter(epi_errs.iter().copied()).unwrap_or(0.0);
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
        pos_sigma_mm,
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

fn extract_panel_boundary_curve(image: &Image<u8>) -> Option<Curve> {
    let thresh = otsu_threshold(image).max(65);
    let mask = threshold_binary(image, thresh);
    let loops = boundaries_of_mask(&mask, Connectivity::C8);
    let best = loops
        .iter()
        .filter(|l| l.kind == LoopKind::Outer && !l.is_clipped() && l.signed_area().abs() >= 200.0)
        .max_by(|a, b| a.signed_area().abs().total_cmp(&b.signed_area().abs()))?;
    let mut curve = Curve::closed(best.points.clone()).ok()?;
    if curve.signed_area().unwrap_or(0.0) < 0.0 {
        curve = curve.reversed();
    }
    let kept = simplify_polyline_rdp(curve.points(), 0.75);
    let mut simp = Curve::closed(kept.iter().map(|&i| curve.points()[i]).collect()).ok()?;
    if simp.signed_area().unwrap_or(0.0) < 0.0 {
        simp = simp.reversed();
    }
    Some(simp)
}

/// Localize a shifted/elevated/tilted 3D panel seam from passive overhead stereo images
/// (`G3`, without hardcoded nominal panel elevation).
pub fn localize_surface_from_stereo_overhead(
    img_left: &Image<u8>,
    img_right: &Image<u8>,
    rig: &StereoRigCalibration,
    assumed_world_se3_left: &Isometry3<f64>,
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
    // Canonicalize travel direction along +X_world.
    if tangent_w.x < 0.0 {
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

/// Configuration for [`StereoEdgeTracker`].
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct StereoEdgeConfig {
    /// Per-eye subpixel edge tracker tuning.
    pub local: LocalTrackerConfig,
    /// Rolling epipolar residual watchdog tuning.
    pub watchdog: StereoWatchdogConfig,
    /// Assumed 1-sigma pixel localization noise (px).
    pub pixel_sigma_px: f64,
    /// Saturation fraction above which one eye triggers asymmetric clean-eye fallback.
    pub max_eye_sat_frac: f64,
    /// Minimum clean (unsaturated) edge stations required for an eye to count as clean.
    pub min_clean_stations: usize,
    /// Minimum stereo epipolar search depth (m).
    pub z_min_m: f64,
    /// Maximum stereo epipolar search depth (m).
    pub z_max_m: f64,
}

impl Default for StereoEdgeConfig {
    fn default() -> Self {
        Self {
            local: LocalTrackerConfig::default(),
            watchdog: StereoWatchdogConfig::default(),
            pixel_sigma_px: 0.15,
            max_eye_sat_frac: 0.45,
            min_clean_stations: 6,
            z_min_m: 0.12,
            z_max_m: 1.20,
        }
    }
}

/// Result from one [`StereoEdgeTracker::track`] update.
#[derive(Clone, Debug)]
pub struct StereoEdgeTrackOutcome {
    /// Explicit observation status (`Valid`, `Lost`, or `OutOfView`).
    pub status: ObservationStatus,
    /// Scalar quality score in `[0, 1]`.
    pub quality: f64,
    /// Stereo-fused or fallback single-eye local edge observation.
    pub observation: Option<LocalEdgeObservation>,
    /// Updated arc length along the prior curve (mm).
    pub updated_s_mm: f64,
    /// Stereo matching, glare-fallback, and epipolar watchdog diagnostics.
    pub diagnostics: StereoDiagnostics,
    /// Left eye pixel overlay.
    pub overlay_left: OverlaySnapshot2D,
    /// Right eye pixel overlay.
    pub overlay_right: OverlaySnapshot2D,
}

/// Stateful eye-in-hand stereo edge tracker with glare-aware asymmetric single-eye
/// fallback and epipolar calibration monitoring.
#[derive(Clone, Debug)]
pub struct StereoEdgeTracker {
    cfg: StereoEdgeConfig,
    watchdog: StereoCalibrationWatchdog,
    last_plane_world: Option<Isometry3<f64>>,
}

impl StereoEdgeTracker {
    /// Create a new [`StereoEdgeTracker`] with optional initial verified 3D plane (`world_se3_plane`).
    #[must_use]
    pub fn new(cfg: StereoEdgeConfig, initial_plane_world: Option<Isometry3<f64>>) -> Self {
        Self {
            watchdog: StereoCalibrationWatchdog::new(cfg.watchdog),
            cfg,
            last_plane_world: initial_plane_world,
        }
    }

    /// Borrow the epipolar calibration watchdog.
    #[must_use]
    pub const fn watchdog(&self) -> &StereoCalibrationWatchdog {
        &self.watchdog
    }

    /// Borrow the latest verified 3D tracking plane in world coordinates.
    #[must_use]
    pub const fn last_plane_world(&self) -> Option<&Isometry3<f64>> {
        self.last_plane_world.as_ref()
    }

    /// Track the local boundary in synchronized `img_left` / `img_right` wrist stereo images.
    #[allow(clippy::too_many_arguments)]
    pub fn track(
        &mut self,
        img_left: &Image<u8>,
        img_right: &Image<u8>,
        rig: &StereoRigCalibration,
        assumed_world_se3_left: &Isometry3<f64>,
        world_se3_table: &Isometry3<f64>,
        prior_plane_mm: &Curve,
        hint_s_mm: f64,
        uncertainty: &CalibrationUncertainty,
    ) -> Result<StereoEdgeTrackOutcome> {
        let active_plane = self.last_plane_world.unwrap_or(*world_se3_table);
        let assumed_world_se3_right = assumed_world_se3_left * rig.left_se3_right;

        let track_l = track_edge_on_plane(
            img_left,
            &rig.left,
            assumed_world_se3_left,
            &active_plane,
            uncertainty,
            prior_plane_mm,
            hint_s_mm,
            &self.cfg.local,
        )?;
        let track_r = track_edge_on_plane(
            img_right,
            &rig.right,
            &assumed_world_se3_right,
            &active_plane,
            uncertainty,
            prior_plane_mm,
            hint_s_mm,
            &self.cfg.local,
        )?;

        let clean_l = is_eye_clean(&track_l, &self.cfg);
        let clean_r = is_eye_clean(&track_r, &self.cfg);

        match (clean_l, clean_r) {
            (true, true) => {
                self.fuse_binocular(rig, assumed_world_se3_left, &active_plane, track_l, track_r)
            }
            (true, false) => {
                if track_r.saturated_station_frac < 0.05
                    && track_r.outcome.status != ObservationStatus::OutOfView
                {
                    // Right eye had negligible glare and stayed in view yet lost the edge that the left
                    // eye tracked cleanly: report an epipolar/extrinsic disagreement to the watchdog.
                    self.watchdog
                        .update(self.cfg.watchdog.epipolar_threshold_px + 5.0);
                }
                Ok(self.fallback_single_eye(
                    StereoEyeMode::LeftOnly,
                    track_l,
                    track_r.outcome.overlay,
                    true,
                ))
            }
            (false, true) => {
                if track_l.saturated_station_frac < 0.05
                    && track_l.outcome.status != ObservationStatus::OutOfView
                {
                    self.watchdog
                        .update(self.cfg.watchdog.epipolar_threshold_px + 5.0);
                }
                Ok(self.fallback_single_eye(
                    StereoEyeMode::RightOnly,
                    track_r,
                    track_l.outcome.overlay,
                    false,
                ))
            }
            (false, false) => {
                let both_oov = track_l.outcome.status == ObservationStatus::OutOfView
                    && track_r.outcome.status == ObservationStatus::OutOfView;
                Ok(StereoEdgeTrackOutcome {
                    status: if both_oov {
                        ObservationStatus::OutOfView
                    } else {
                        ObservationStatus::Lost
                    },
                    quality: 0.0,
                    observation: None,
                    updated_s_mm: hint_s_mm,
                    diagnostics: StereoDiagnostics {
                        eye_mode: StereoEyeMode::Binocular,
                        watchdog_fault: self.watchdog.is_faulted(),
                        ..StereoDiagnostics::default()
                    },
                    overlay_left: track_l.outcome.overlay,
                    overlay_right: track_r.outcome.overlay,
                })
            }
        }
    }

    fn fuse_binocular(
        &mut self,
        rig: &StereoRigCalibration,
        assumed_world_se3_left: &Isometry3<f64>,
        active_plane: &Isometry3<f64>,
        track_l: CameraEdgeTrack,
        track_r: CameraEdgeTrack,
    ) -> Result<StereoEdgeTrackOutcome> {
        let pair = CalibratedStereoPair::from_rig(rig, self.cfg.pixel_sigma_px)?;
        let mut epi_errs = Vec::new();
        let mut z_offsets_m = Vec::new();
        let mut var_sum = [0.0_f64; 3];
        if let (Some(curve_l), Some(curve_r)) = (&track_l.active_curve_px, &track_r.active_curve_px)
        {
            let matched = collect_epipolar_curve_matches(
                &pair,
                &track_l.clean_points_px,
                curve_l,
                curve_r,
                self.cfg.z_min_m,
                self.cfg.z_max_m,
                2.5,
            );
            for c in &matched {
                epi_errs.push(c.stereo_pt.epipolar_err_px);
                var_sum[0] += c.stereo_pt.cov_total_m2[0][0];
                var_sum[1] += c.stereo_pt.cov_total_m2[1][1];
                var_sum[2] += c.stereo_pt.cov_total_m2[2][2];
                let p_w = assumed_world_se3_left * Point3::from_slice(&c.stereo_pt.point_cam_m);
                let p_plane = active_plane.inverse() * p_w;
                z_offsets_m.push(p_plane.z);
            }
            if matched.len() < 4 {
                // Probe wider epipolar residuals so large unmodeled pitch/roll drift (>2.5 px)
                // still reaches the watchdog without contaminating `z_offsets_m`.
                let wide_matched = collect_epipolar_curve_matches(
                    &pair,
                    &track_l.clean_points_px,
                    curve_l,
                    curve_r,
                    self.cfg.z_min_m,
                    self.cfg.z_max_m,
                    35.0,
                );
                if wide_matched.len() >= 4 {
                    epi_errs.clear();
                    for c in &wide_matched {
                        epi_errs.push(c.stereo_pt.epipolar_err_px);
                    }
                }
            }
        }

        let valid_matches = epi_errs.len();
        let median_epi = median_slice_iter(epi_errs.iter().copied()).unwrap_or(0.0);
        let max_epi = epi_errs.iter().copied().fold(0.0_f64, f64::max);
        if valid_matches >= 4 {
            self.watchdog.update(median_epi);
            // Smoothly anchor tracked plane Z height from stereo median without drifting wildly.
            if let Some(med_dz) = median_slice_iter(z_offsets_m.iter().copied())
                && med_dz.abs() < 0.05
            {
                let mut updated = *active_plane;
                updated.translation.vector +=
                    active_plane.rotation * Vector3::new(0.0, 0.0, 0.5 * med_dz);
                self.last_plane_world = Some(updated);
            }
        }

        let obs_l = track_l
            .outcome
            .observation
            .expect("clean left track has observation");
        let obs_r = track_r
            .outcome
            .observation
            .expect("clean right track has observation");
        let edge_pt = [
            0.5 * (obs_l.edge_point_world_m[0] + obs_r.edge_point_world_m[0]),
            0.5 * (obs_l.edge_point_world_m[1] + obs_r.edge_point_world_m[1]),
            0.5 * (obs_l.edge_point_world_m[2] + obs_r.edge_point_world_m[2]),
        ];
        let tx = obs_l.tangent_world[0] + obs_r.tangent_world[0];
        let ty = obs_l.tangent_world[1] + obs_r.tangent_world[1];
        let t_norm = tx.hypot(ty).max(1e-12);
        let tangent_world = [tx / t_norm, ty / t_norm];
        let normal_world = [-tangent_world[1], tangent_world[0]];
        let lateral_error_mm = 0.5 * (obs_l.lateral_error_mm + obs_r.lateral_error_mm);
        let cov_l = obs_l.covariance.unwrap_or_default();
        let cov_r = obs_r.covariance.unwrap_or_default();
        let meas_lat = std::f64::consts::FRAC_1_SQRT_2
            * 0.5
            * (cov_l.measurement_sigma_lat_mm + cov_r.measurement_sigma_lat_mm);
        let cal_lat = 0.5 * (cov_l.calibration_sigma_lat_mm + cov_r.calibration_sigma_lat_mm);
        let meas_yaw = std::f64::consts::FRAC_1_SQRT_2
            * 0.5
            * (cov_l.measurement_sigma_yaw_deg + cov_r.measurement_sigma_yaw_deg);
        let cal_yaw = 0.5 * (cov_l.calibration_sigma_yaw_deg + cov_r.calibration_sigma_yaw_deg);
        let fused_cov = TaskCovariance2D {
            var_lat_mm2: meas_lat.powi(2) + cal_lat.powi(2),
            var_yaw_deg2: meas_yaw.powi(2) + cal_yaw.powi(2),
            cov_lat_yaw: 0.5 * (cov_l.cov_lat_yaw + cov_r.cov_lat_yaw),
            measurement_sigma_lat_mm: meas_lat,
            calibration_sigma_lat_mm: cal_lat,
            measurement_sigma_yaw_deg: meas_yaw,
            calibration_sigma_yaw_deg: cal_yaw,
            saturated_station_frac: 0.5
                * (cov_l.saturated_station_frac + cov_r.saturated_station_frac),
        };
        let n_m = (valid_matches.max(1)) as f64;
        let diagnostics = StereoDiagnostics {
            eye_mode: StereoEyeMode::Binocular,
            valid_matches,
            median_epipolar_err_px: median_epi,
            max_epipolar_err_px: max_epi,
            plane_rms_mm: None,
            pos_sigma_mm: [
                m_to_mm((var_sum[0] / n_m).sqrt()),
                m_to_mm((var_sum[1] / n_m).sqrt()),
                m_to_mm((var_sum[2] / n_m).sqrt()),
            ],
            watchdog_fault: self.watchdog.is_faulted(),
        };

        Ok(StereoEdgeTrackOutcome {
            status: ObservationStatus::Valid,
            quality: 0.5 * (track_l.outcome.quality + track_r.outcome.quality),
            observation: Some(LocalEdgeObservation {
                edge_point_world_m: edge_pt,
                tangent_world,
                normal_world,
                lateral_error_mm,
                curvature_inv_mm: 0.5 * (obs_l.curvature_inv_mm + obs_r.curvature_inv_mm),
                support: 0.5 * (obs_l.support + obs_r.support),
                residual_rms_px: 0.5 * (obs_l.residual_rms_px + obs_r.residual_rms_px),
                covariance: Some(fused_cov),
                overlay: obs_l.overlay,
                stereo: Some(diagnostics),
            }),
            updated_s_mm: 0.5 * (track_l.outcome.updated_s_mm + track_r.outcome.updated_s_mm),
            diagnostics,
            overlay_left: track_l.outcome.overlay,
            overlay_right: track_r.outcome.overlay,
        })
    }

    fn fallback_single_eye(
        &self,
        mode: StereoEyeMode,
        clean_track: CameraEdgeTrack,
        other_overlay: OverlaySnapshot2D,
        clean_is_left: bool,
    ) -> StereoEdgeTrackOutcome {
        let mut obs = clean_track
            .outcome
            .observation
            .expect("clean track has observation");
        if let Some(ref mut cov) = obs.covariance {
            cov.calibration_sigma_lat_mm *= 1.35;
            cov.var_lat_mm2 =
                cov.measurement_sigma_lat_mm.powi(2) + cov.calibration_sigma_lat_mm.powi(2);
        }
        let diagnostics = StereoDiagnostics {
            eye_mode: mode,
            valid_matches: 0,
            median_epipolar_err_px: 0.0,
            max_epipolar_err_px: 0.0,
            plane_rms_mm: None,
            pos_sigma_mm: [
                obs.covariance.map_or(0.5, |c| c.var_lat_mm2.sqrt()),
                obs.covariance.map_or(0.5, |c| c.var_lat_mm2.sqrt()),
                obs.covariance
                    .map_or(1.0, |c| 2.0 * c.calibration_sigma_lat_mm),
            ],
            watchdog_fault: self.watchdog.is_faulted(),
        };
        obs.stereo = Some(diagnostics);
        let (overlay_left, overlay_right) = if clean_is_left {
            (clean_track.outcome.overlay, other_overlay)
        } else {
            (other_overlay, clean_track.outcome.overlay)
        };
        StereoEdgeTrackOutcome {
            status: ObservationStatus::Valid,
            quality: clean_track.outcome.quality * 0.9,
            observation: Some(obs),
            updated_s_mm: clean_track.outcome.updated_s_mm,
            diagnostics,
            overlay_left,
            overlay_right,
        }
    }
}

fn collect_epipolar_curve_matches(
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

fn is_eye_clean(track: &CameraEdgeTrack, cfg: &StereoEdgeConfig) -> bool {
    track.outcome.status == ObservationStatus::Valid
        && track.outcome.observation.is_some()
        && track.saturated_station_frac <= cfg.max_eye_sat_frac
        && track.clean_points_px.len() >= cfg.min_clean_stations
}

#[cfg(test)]
mod tests {
    use etendue_core::calibration::{
        BrownConrady5, CameraParams, DistortionParams, FxFyCxCy, ProjectionParams, SensorParams,
    };
    use vg_core::CameraCalibration;

    use super::*;

    fn test_stereo_rig(
        baseline_m: f64,
        working_dist_m: f64,
        fx: f64,
        res: [u32; 2],
    ) -> StereoRigCalibration {
        let params = CameraParams::new(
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
        );
        let half_b = 0.5 * baseline_m;
        let tilt = half_b.atan2(working_dist_m);
        let left_pose = Isometry3::from_parts(
            Translation3::new(-half_b, 0.0, 0.0),
            UnitQuaternion::from_axis_angle(&Vector3::y_axis(), tilt),
        );
        let right_pose = Isometry3::from_parts(
            Translation3::new(half_b, 0.0, 0.0),
            UnitQuaternion::from_axis_angle(&Vector3::y_axis(), -tilt),
        );
        StereoRigCalibration {
            left: CameraCalibration {
                params: params.clone(),
                resolution: res,
                parent_se3_camera: left_pose,
            },
            right: CameraCalibration {
                params,
                resolution: res,
                parent_se3_camera: right_pose,
            },
            left_se3_right: left_pose.inverse() * right_pose,
            baseline_sigma_mm: 0.05,
            vergence_sigma_deg: 0.02,
        }
    }

    #[test]
    fn distorted_triangulation_round_trip_within_10um() {
        for (baseline_m, wd_m, fx, res) in [
            (0.080, 0.35, 520.0, [320, 240]),
            (0.240, 0.72, 950.0, [640, 480]),
        ] {
            let rig = test_stereo_rig(baseline_m, wd_m, fx, res);
            let pair = CalibratedStereoPair::from_rig(&rig, 0.15).unwrap();
            let right_se3_left = rig.left_se3_right.inverse();
            for dx in [-0.04, 0.0, 0.04] {
                for dy in [-0.03, 0.0, 0.03] {
                    for dz in [-0.04, 0.0, 0.05] {
                        let p_true = Point3::new(dx, dy, wd_m + dz);
                        let p_r = right_se3_left * p_true;
                        let px_l = pair.cam_left().project_point(&p_true).unwrap();
                        let px_r = pair.cam_right().project_point(&p_r).unwrap();
                        let res = pair
                            .triangulate_pixel_pair([px_l.x, px_l.y], [px_r.x, px_r.y])
                            .unwrap();
                        let p_rec =
                            Point3::new(res.point_cam_m[0], res.point_cam_m[1], res.point_cam_m[2]);
                        let err_m = (p_rec - p_true).norm();
                        assert!(
                            err_m < 1e-5,
                            "distorted triangulation round-trip error {err_m:.3e} m >= 10 um"
                        );
                        assert!(res.epipolar_err_px < 1e-9);
                    }
                }
            }
        }
    }

    #[test]
    fn monte_carlo_3d_nees_is_calibrated() {
        let rig = test_stereo_rig(0.080, 0.35, 520.0, [320, 240]);
        let pixel_sigma = 0.15;
        let pair = CalibratedStereoPair::from_rig(&rig, pixel_sigma).unwrap();
        let p_true = Point3::new(0.015, -0.012, 0.36);
        let px_l = pair.cam_left().project_point(&p_true).unwrap();
        let px_r = pair
            .cam_right()
            .project_point(&(rig.left_se3_right.inverse() * p_true))
            .unwrap();

        let mut rng = DeterministicRng::new(20_261_206);
        let mut nees_sum = 0.0;
        let n_trials = 500;
        for _ in 0..n_trials {
            let ul = px_l.x + rng.normal(0.0, pixel_sigma);
            let vl = px_l.y + rng.normal(0.0, pixel_sigma);
            let ur = px_r.x + rng.normal(0.0, pixel_sigma);
            let vr = px_r.y + rng.normal(0.0, pixel_sigma);
            let st = pair.triangulate_pixel_pair([ul, vl], [ur, vr]).unwrap();
            let err = Vector3::from_row_slice(&st.point_cam_m) - p_true.coords;
            let cov = Matrix3::from_row_slice(&[
                st.cov_meas_m2[0][0],
                st.cov_meas_m2[0][1],
                st.cov_meas_m2[0][2],
                st.cov_meas_m2[1][0],
                st.cov_meas_m2[1][1],
                st.cov_meas_m2[1][2],
                st.cov_meas_m2[2][0],
                st.cov_meas_m2[2][1],
                st.cov_meas_m2[2][2],
            ]);
            let inv = cov.try_inverse().expect("invertible 3x3 covariance");
            let nees = (err.transpose() * inv * err)[(0, 0)];
            nees_sum += nees;
        }
        let mean_nees = nees_sum / f64::from(n_trials);
        assert!(
            (2.65..=3.35).contains(&mean_nees),
            "expected 3D NEES near 3.0, got {mean_nees:.3}"
        );
    }

    #[test]
    fn epipolar_watchdog_catches_pitch_drift_with_zero_nominal_false_alarms() {
        let assumed_rig = test_stereo_rig(0.080, 0.35, 520.0, [320, 240]);
        let mut drifted_rig = assumed_rig.clone();
        drifted_rig.left_se3_right = Isometry3::from_parts(
            assumed_rig.left_se3_right.translation,
            assumed_rig.left_se3_right.rotation
                * UnitQuaternion::from_axis_angle(&Vector3::x_axis(), 0.25_f64.to_radians()),
        );

        let pair_assumed = CalibratedStereoPair::from_rig(&assumed_rig, 0.15).unwrap();
        let cam_r_drifted = CalibrationBridge::to_calib_camera(&drifted_rig.right.params).unwrap();
        let p_true = Point3::new(0.01, 0.01, 0.35);
        let px_l = pair_assumed.cam_left().project_point(&p_true).unwrap();
        let px_r_nom = pair_assumed
            .cam_right()
            .project_point(&(assumed_rig.left_se3_right.inverse() * p_true))
            .unwrap();
        let px_r_drift = cam_r_drifted
            .project_point(&(drifted_rig.left_se3_right.inverse() * p_true))
            .unwrap();

        let mut wd = StereoCalibrationWatchdog::new(StereoWatchdogConfig::default());
        let mut rng = DeterministicRng::new(99);
        for _ in 0..30 {
            let st = pair_assumed
                .triangulate_pixel_pair(
                    [
                        px_l.x + rng.normal(0.0, 0.15),
                        px_l.y + rng.normal(0.0, 0.15),
                    ],
                    [
                        px_r_nom.x + rng.normal(0.0, 0.15),
                        px_r_nom.y + rng.normal(0.0, 0.15),
                    ],
                )
                .unwrap();
            assert!(
                !wd.update(st.epipolar_err_px),
                "false alarm during nominal frames"
            );
        }
        for _ in 0..20 {
            let st = pair_assumed
                .triangulate_pixel_pair(
                    [
                        px_l.x + rng.normal(0.0, 0.15),
                        px_l.y + rng.normal(0.0, 0.15),
                    ],
                    [
                        px_r_drift.x + rng.normal(0.0, 0.15),
                        px_r_drift.y + rng.normal(0.0, 0.15),
                    ],
                )
                .unwrap();
            wd.update(st.epipolar_err_px);
        }
        assert!(
            wd.is_faulted(),
            "watchdog should flag 0.25 deg stereo pitch drift"
        );
    }
}
