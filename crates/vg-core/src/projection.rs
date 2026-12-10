//! A calibrated camera as a projection: the `etendue` camera model of a [`CameraCalibration`]
//! with its image size and pinhole intrinsics at hand.
//!
//! Pure geometry, shared by perception (the G7 / G8 edge tracker and detector, with the
//! **assumed** calibration) and by evaluation (truth-side scoring, with the **true** one). It
//! holds no pose and no truth of its own: which calibration it is built from is the caller's
//! business.

use etendue_core::calibration::CameraModel;
use nalgebra::{Point3, Vector3};

use crate::bridge::CalibrationBridge;
use crate::error::Result;
use crate::mesh_raster::RasterIntrinsics;
use crate::types::CameraCalibration;

/// A camera model ready to project camera-frame points to pixels.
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
