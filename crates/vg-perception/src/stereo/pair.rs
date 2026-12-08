//! The calibrated stereo pair: distorted two-ray triangulation with 3×3 covariance
//! propagation and epipolar-curve projection.

use etendue_core::calibration::CameraModel as CalibCameraModel;
use nalgebra::{Isometry3, Matrix3, Point2, Point3, Translation3, UnitQuaternion, Vector3};
use vg_core::frames::mm_to_m;
use vg_core::{CalibrationBridge, StereoPoint3D, StereoRigCalibration};

use crate::error::{PerceptionError, Result};

/// Default finite-difference step for triangulation Jacobians (pixels).
pub(super) const JACOBIAN_STEP_PX: f64 = 1e-3;
/// Minimum valid camera-frame depth for triangulated points (metres).
pub(super) const MIN_DEPTH_M: f64 = 0.02;

/// Prepared calibrated stereo camera pair sharing `CalibrationBridge::to_calib_camera`.
#[derive(Clone, Debug)]
pub struct CalibratedStereoPair {
    pub(super) cam_left: CalibCameraModel,
    pub(super) cam_right: CalibCameraModel,
    pub(super) left_se3_right: Isometry3<f64>,
    pub(super) baseline_m: f64,
    pub(super) baseline_sigma_m: f64,
    pub(super) vergence_sigma_rad: f64,
    pub(super) pixel_sigma_px: f64,
    pub(super) left_resolution: [u32; 2],
    pub(super) right_resolution: [u32; 2],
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

pub(super) fn mat3_to_array(m: &Matrix3<f64>) -> [[f64; 3]; 3] {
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
