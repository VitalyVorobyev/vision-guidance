//! A calibrated camera as a projection: the `etendue` camera model of a [`CameraCalibration`]
//! with its image size and pinhole intrinsics at hand.
//!
//! Pure geometry, shared by perception (the G7 / G8 edge tracker and detector, with the
//! **assumed** calibration) and by evaluation (truth-side scoring, with the **true** one). It
//! holds no pose and no truth of its own: which calibration it is built from is the caller's
//! business.

use etendue_core::calibration::{CameraModel, CameraParams};
use nalgebra::{Point3, Vector3};

use crate::bridge::CalibrationBridge;
use crate::error::Result;
use crate::mesh_raster::RasterIntrinsics;
use crate::types::CameraCalibration;

/// A camera model ready to project camera-frame points to pixels.
#[derive(Clone, Debug)]
pub struct CameraProjection {
    /// The camera model (projection, distortion, sensor).
    pub model: CameraModel,
    /// Image width (px).
    pub width: f64,
    /// Image height (px).
    pub height: f64,
    /// Focal length along x (px).
    pub fx: f64,
    /// Focal length along y (px).
    pub fy: f64,
    /// Principal point x (px).
    pub cx: f64,
    /// Principal point y (px).
    pub cy: f64,
}

impl CameraProjection {
    /// The projection of `cal` (its parent pose is not used).
    ///
    /// # Errors
    /// The calibration cannot be converted to a camera model.
    pub fn new(cal: &CameraCalibration) -> Result<Self> {
        let model = CalibrationBridge::to_calib_camera(&cal.params)?;
        let k = cal.params.intrinsics;
        Ok(Self {
            model,
            width: f64::from(cal.resolution[0]),
            height: f64::from(cal.resolution[1]),
            fx: k.fx,
            fy: k.fy,
            cx: k.cx,
            cy: k.cy,
        })
    }

    /// Mean focal length (px): turns an image distance into an angle (`px / f`).
    #[must_use]
    pub fn focal_px(&self) -> f64 {
        0.5 * (self.fx + self.fy)
    }

    /// Pixel of the camera-frame point `p` (`None` behind or at the camera, or outside the
    /// model's domain).
    #[must_use]
    pub fn project(&self, p: &Vector3<f64>) -> Option<[f64; 2]> {
        if p.z <= 1e-4 {
            return None;
        }
        self.model
            .project_point(&Point3::from(*p))
            .map(|px| [px.x, px.y])
    }

    /// `u` lies inside the image, at least `margin` px from its border pixels.
    #[must_use]
    pub fn inside(&self, u: [f64; 2], margin: f64) -> bool {
        u[0] >= margin
            && u[1] >= margin
            && u[0] <= self.width - 1.0 - margin
            && u[1] <= self.height - 1.0 - margin
    }

    /// Pinhole intrinsics of the image, scaled by `scale`, for a [`crate::DepthRaster`].
    #[must_use]
    pub fn raster(&self, scale: f64) -> RasterIntrinsics {
        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
        RasterIntrinsics {
            width: self.width as usize,
            height: self.height as usize,
            fx: self.fx,
            fy: self.fy,
            cx: self.cx,
            cy: self.cy,
        }
        .scaled(scale)
    }
}

/// The pixel at which a camera sees `point`, given in its own frame. The pixel must be at least
/// `margin_px` from the edge of the image.
///
/// # Errors
/// Why the camera does not see the point there.
pub fn pixel_in_view(
    params: &CameraParams,
    [w, h]: [u32; 2],
    point: &Point3<f64>,
    margin_px: f64,
) -> std::result::Result<[f64; 2], String> {
    let model = params.build().map_err(|e| e.to_string())?;
    let px = model
        .project_point(point)
        .ok_or_else(|| "it is behind the camera".to_owned())?;
    let inside = |at: f64, size: u32| (margin_px..=f64::from(size - 1) - margin_px).contains(&at);
    if !inside(px.x, w) || !inside(px.y, h) {
        let mut text = format!("it is at ({:.0}, {:.0}) px, outside {w} x {h}", px.x, px.y);
        if margin_px > 0.0 {
            text += &format!(" less {margin_px:.0} px on each side");
        }
        return Err(text);
    }
    if model.backproject_pixel(&px).direction.angle(&point.coords) > 1e-3 {
        // Strong distortion folds points from outside the view into the image.
        let angle = point.coords.angle(&Vector3::z()).to_degrees();
        return Err(format!(
            "it is {angle:.0} deg off its axis, where the distortion model no longer holds"
        ));
    }
    Ok([px.x, px.y])
}

#[cfg(test)]
pub(crate) mod tests {
    use etendue_core::calibration::CameraParams;
    use etendue_core::calibration::{DistortionParams, FxFyCxCy, ProjectionParams, SensorParams};
    use nalgebra::{Isometry3, Vector3};

    use super::CameraProjection;
    use crate::types::CameraCalibration;

    /// A distortion-free 640 × 480 pinhole camera (`fx` 600, `fy` 610).
    pub(crate) fn pinhole() -> CameraProjection {
        CameraProjection::new(&CameraCalibration {
            params: CameraParams::new(
                ProjectionParams::Pinhole,
                DistortionParams::None,
                SensorParams::Identity,
                FxFyCxCy {
                    fx: 600.0,
                    fy: 610.0,
                    cx: 319.5,
                    cy: 239.5,
                },
            ),
            resolution: [640, 480],
            parent_se3_camera: Isometry3::translation(1.0, 2.0, 3.0),
        })
        .unwrap()
    }

    #[test]
    fn a_pinhole_projects_like_the_intrinsics_say() {
        let cam = pinhole();
        assert_eq!((cam.width, cam.height), (640.0, 480.0));
        assert!((cam.focal_px() - 605.0).abs() < 1e-12);
        let u = cam.project(&Vector3::new(0.0, 0.0, 1.0)).unwrap();
        assert!(
            (u[0] - 319.5).abs() < 1e-9 && (u[1] - 239.5).abs() < 1e-9,
            "{u:?}"
        );
        let u = cam.project(&Vector3::new(0.1, -0.05, 0.5)).unwrap();
        assert!((u[0] - (319.5 + 600.0 * 0.2)).abs() < 1e-9, "{u:?}");
        assert!((u[1] - (239.5 - 610.0 * 0.1)).abs() < 1e-9, "{u:?}");
        // The parent pose plays no part; behind or at the camera there is no pixel.
        assert!(cam.project(&Vector3::new(0.0, 0.0, 1e-5)).is_none());
        assert!(cam.project(&Vector3::new(0.0, 0.0, -1.0)).is_none());
        // A clone projects the same.
        let copy = cam.clone();
        assert_eq!(copy.project(&Vector3::new(0.1, -0.05, 0.5)), Some(u));
        assert!(format!("{copy:?}").contains("CameraProjection"));
    }

    #[test]
    fn inside_counts_the_margin_from_the_border_pixels() {
        let cam = pinhole();
        assert!(cam.inside([0.0, 0.0], 0.0));
        assert!(cam.inside([639.0, 479.0], 0.0));
        assert!(!cam.inside([639.5, 10.0], 0.0));
        assert!(!cam.inside([-0.1, 10.0], 0.0));
        assert!(cam.inside([2.0, 477.0], 2.0));
        assert!(!cam.inside([1.9, 100.0], 2.0));
        assert!(!cam.inside([100.0, 477.1], 2.0));
    }

    #[test]
    fn raster_intrinsics_scale_about_pixel_centres() {
        let cam = pinhole();
        let full = cam.raster(1.0);
        assert_eq!((full.width, full.height), (640, 480));
        assert_eq!(
            (full.fx, full.fy, full.cx, full.cy),
            (600.0, 610.0, 319.5, 239.5)
        );
        let half = cam.raster(0.5);
        assert_eq!((half.width, half.height), (320, 240));
        assert!((half.fx - 300.0).abs() < 1e-12 && (half.fy - 305.0).abs() < 1e-12);
        // The image centre stays the image centre.
        assert!((half.cx - 159.5).abs() < 1e-12 && (half.cy - 119.5).abs() < 1e-12);
    }
}
