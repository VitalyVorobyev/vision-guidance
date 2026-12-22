//! Explicit, lossless-checked bridges between `etendue` / `vision-calibration-core`
//! (SI metres, `f64`) and `vision-metrology::metric` (millimetres, `f32`).

pub use etendue_core::calibration::CameraModel as CalibCameraModel;
use etendue_core::calibration::{CameraParams, DistortionParams, ProjectionParams, SensorParams};
use nalgebra::Isometry3;
use vision_metrology::{
    Vec3f,
    metric::{
        BrownConrady5 as VmBrownConrady5, CameraModel as VmCameraModel, LaserPlane as VmLaserPlane,
        PinholeIntrinsics as VmPinholeIntrinsics, Pose3 as VmPose3,
    },
};

use crate::error::{CoreError, Result};
use crate::frames::{MM_PER_M, m_to_mm};
use crate::types::LaserPlaneCalibration;

/// Bridge between `vision-calibration-core` / `etendue` and `vision-metrology::metric`.
pub struct CalibrationBridge;

impl CalibrationBridge {
    /// Convert `vision-calibration-core` [`CameraParams`] to `vision-metrology`'s
    /// [`VmCameraModel`].
    ///
    /// Rejects sensor tilt (`Scheimpflug`), homography sensors, non-pinhole
    /// projections (e.g. `Equidistant`), and distortion families outside
    /// `None` / `BrownConrady5` rather than silently discarding parameters.
    pub fn to_vm_camera(params: &CameraParams) -> Result<VmCameraModel> {
        match params.projection {
            ProjectionParams::Pinhole => {}
            ref other => {
                return Err(CoreError::UnsupportedCameraModel(format!(
                    "projection {other:?} is not supported by vision-metrology::metric (pinhole only)"
                )));
            }
        }

        match params.sensor {
            SensorParams::Identity => {}
            ref other => {
                return Err(CoreError::UnsupportedCameraModel(format!(
                    "sensor model {other:?} (e.g. Scheimpflug tilt) is not supported by vision-metrology::metric"
                )));
            }
        }

        let distortion = match &params.distortion {
            DistortionParams::None => VmBrownConrady5::default(),
            DistortionParams::BrownConrady5 { params: bc } => VmBrownConrady5 {
                k1: bc.k1 as f32,
                k2: bc.k2 as f32,
                k3: bc.k3 as f32,
                p1: bc.p1 as f32,
                p2: bc.p2 as f32,
            },
            other => {
                return Err(CoreError::UnsupportedCameraModel(format!(
                    "distortion model {other:?} is not supported by vision-metrology::metric"
                )));
            }
        };

        Ok(VmCameraModel {
            intrinsics: VmPinholeIntrinsics {
                fx: params.intrinsics.fx as f32,
                fy: params.intrinsics.fy as f32,
                cx: params.intrinsics.cx as f32,
                cy: params.intrinsics.cy as f32,
                skew: 0.0,
            },
            distortion,
        })
    }

    /// Build the concrete `vision-calibration-core` camera model from [`CameraParams`].
    pub fn to_calib_camera(params: &CameraParams) -> Result<CalibCameraModel> {
        Ok(params.build()?)
    }

    /// Convert `world_se3_camera` and `world_se3_plane` (both in SI metres, `f64`)
    /// into a `vision-metrology::metric::Pose3` (`cam_se3_plane` in **millimetres**, `f32`).
    ///
    /// For a point `p_plane` in the plane/reference frame (in mm),
    /// `pose * p_plane` yields the point in the camera frame (in mm).
    #[must_use]
    pub fn world_poses_to_vm_pose3(
        world_se3_camera: &Isometry3<f64>,
        world_se3_plane: &Isometry3<f64>,
    ) -> VmPose3 {
        let cam_se3_plane = world_se3_camera.inverse() * world_se3_plane;
        Self::iso_m_to_vm_pose3_mm(&cam_se3_plane)
    }

    /// Convert an `Isometry3<f64>` in metres to `VmPose3` (`Isometry3<f32>`) in millimetres.
    #[must_use]
    pub fn iso_m_to_vm_pose3_mm(iso_m: &Isometry3<f64>) -> VmPose3 {
        let t_mm = iso_m.translation.vector * MM_PER_M;
        let axis_angle = iso_m.rotation.scaled_axis();
        VmPose3::new(
            Vec3f::new(t_mm.x as f32, t_mm.y as f32, t_mm.z as f32),
            Vec3f::new(
                axis_angle.x as f32,
                axis_angle.y as f32,
                axis_angle.z as f32,
            ),
        )
    }

    /// Convert [`LaserPlaneCalibration`] (SI metres, `f64`) to `vision-metrology::metric::LaserPlane` (mm, `f32`).
    pub fn to_vm_laser_plane(cal: &LaserPlaneCalibration) -> Result<VmLaserPlane> {
        let n = Vec3f::new(
            cal.normal_cam[0] as f32,
            cal.normal_cam[1] as f32,
            cal.normal_cam[2] as f32,
        );
        let d_mm = m_to_mm(cal.offset_m) as f32;
        VmLaserPlane::new(n, d_mm)
            .map_err(|e| CoreError::UnsupportedCameraModel(format!("invalid laser plane: {e}")))
    }
}

#[cfg(test)]
mod tests {
    use etendue_core::calibration::{BrownConrady5, FxFyCxCy, ScheimpflugParams};
    use nalgebra::{Point3, Translation3, UnitQuaternion, Vector3};
    use vision_metrology::{
        Point2f,
        metric::{Plane3, pixel_to_plane},
    };

    use super::*;
    use crate::frames::mm_to_m;

    fn sample_camera_params() -> CameraParams {
        CameraParams::new(
            ProjectionParams::Pinhole,
            DistortionParams::BrownConrady5 {
                params: BrownConrady5 {
                    k1: -0.12,
                    k2: 0.04,
                    k3: 0.0,
                    p1: 0.001,
                    p2: -0.0005,
                    iters: 8,
                },
            },
            SensorParams::Identity,
            FxFyCxCy {
                fx: 1800.0,
                fy: 1805.0,
                cx: 640.0,
                cy: 512.0,
            },
        )
    }

    #[test]
    fn tilted_plane_projection_matches_pixel_to_plane_within_10um() {
        let params = sample_camera_params();
        let calib_cam = CalibrationBridge::to_calib_camera(&params).unwrap();
        let vm_cam = CalibrationBridge::to_vm_camera(&params).unwrap();

        // Camera looking down at a tilted plane ~450 mm away.
        let world_se3_camera = Isometry3::from_parts(
            Translation3::new(0.15, -0.05, 0.50),
            UnitQuaternion::from_axis_angle(&Vector3::x_axis(), std::f64::consts::PI),
        );
        let world_se3_plane = Isometry3::from_parts(
            Translation3::new(0.16, -0.04, 0.05),
            UnitQuaternion::from_euler_angles(0.22, -0.15, 0.4),
        );
        let vm_pose =
            CalibrationBridge::world_poses_to_vm_pose3(&world_se3_camera, &world_se3_plane);
        let cam_se3_plane = world_se3_camera.inverse() * world_se3_plane;
        let plane = Plane3::xy();

        for ix in -2..=2 {
            for iy in -2..=2 {
                let p_plane_m = Point3::new(ix as f64 * 0.025, iy as f64 * 0.020, 0.0);
                let p_cam_m = cam_se3_plane * p_plane_m;
                let px = calib_cam.project_point(&p_cam_m).expect("point visible");
                let recovered_mm = pixel_to_plane(
                    &vm_cam,
                    &vm_pose,
                    &plane,
                    Point2f::new(px.x as f32, px.y as f32),
                )
                .expect("ray hits plane");

                let err_m = ((mm_to_m(f64::from(recovered_mm.x)) - p_plane_m.x).powi(2)
                    + (mm_to_m(f64::from(recovered_mm.y)) - p_plane_m.y).powi(2))
                .sqrt();
                assert!(err_m < 1e-5, "round-trip error {err_m} m exceeded 10 um");
            }
        }
    }

    #[test]
    fn scheimpflug_tilt_is_explicitly_rejected() {
        let params = CameraParams::new(
            ProjectionParams::Pinhole,
            DistortionParams::None,
            SensorParams::Scheimpflug {
                params: ScheimpflugParams {
                    tilt_x: 0.05,
                    tilt_y: 0.0,
                },
            },
            FxFyCxCy {
                fx: 1800.0,
                fy: 1800.0,
                cx: 640.0,
                cy: 512.0,
            },
        );
        let err = CalibrationBridge::to_vm_camera(&params).unwrap_err();
        assert!(matches!(err, CoreError::UnsupportedCameraModel(_)));
    }

    #[test]
    fn laser_plane_bridge_preserves_normal_and_mm_offset() {
        let cal = LaserPlaneCalibration::default();
        let vm_plane = CalibrationBridge::to_vm_laser_plane(&cal).expect("valid default sheet");
        let n = vm_plane.normal();
        let dot = f64::from(n.x) * cal.normal_cam[0]
            + f64::from(n.y) * cal.normal_cam[1]
            + f64::from(n.z) * cal.normal_cam[2];
        assert!(dot.abs() > 0.99999, "unit normal altered: dot={dot}");
        assert!(
            (f64::from(vm_plane.offset()) - m_to_mm(cal.offset_m)).abs() < 1e-2,
            "offset mismatch"
        );
    }
}
