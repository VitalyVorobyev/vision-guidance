//! The images of the wrist, and what every perceiver checks before it looks at one.

use nalgebra::Isometry3;
use vg_core::CameraCalibration;
use vision_metrology::Image;

use crate::error::{Result, RuntimeError};

/// The images of one exposure.
#[derive(Clone, Copy, Debug)]
pub enum WristImages<'a> {
    /// The image of the wrist camera.
    One(&'a Image<u8>),
    /// The images of a wrist stereo pair, taken at the same time.
    Pair {
        /// Image of the left eye.
        left: &'a Image<u8>,
        /// Image of the right eye.
        right: &'a Image<u8>,
        /// Poses of the left and the right eye in the world at the time of the exposure, from
        /// [`ContourGuide::stereo_poses_at`](crate::ContourGuide::stereo_poses_at) or that of another
        /// guide.
        world_se3_eyes: [Isometry3<f64>; 2],
    },
}

/// Refuse a time stamp that is not a time.
pub(crate) fn check_stamp(capture_time_s: f64) -> Result<()> {
    if capture_time_s.is_finite() {
        Ok(())
    } else {
        Err(RuntimeError::Frame(format!(
            "its time stamp is {capture_time_s}"
        )))
    }
}

/// Refuse a time stamp that is not after `last_s`: an exposure counts once, and in its order.
pub(crate) fn check_newer(capture_time_s: f64, last_s: Option<f64>) -> Result<()> {
    match last_s.filter(|&last_s| capture_time_s <= last_s) {
        None => Ok(()),
        Some(last_s) => Err(RuntimeError::Frame(format!(
            "its exposure is not newer than the last one ({capture_time_s} s, {last_s} s)"
        ))),
    }
}

/// Refuse images of another size than that of their cameras, and poses that are not finite.
pub(crate) fn check_images(
    images: &[(&Image<u8>, &CameraCalibration)],
    poses: &[&Isometry3<f64>],
) -> Result<()> {
    for (image, camera) in images {
        let [w, h] = camera.resolution;
        if [image.width(), image.height()] != [w as usize, h as usize] {
            return Err(RuntimeError::Frame(format!(
                "{} x {} px, and the calibration is for {w} x {h} px",
                image.width(),
                image.height()
            )));
        }
    }
    let finite = |pose: &&Isometry3<f64>| pose.to_matrix().iter().all(|v| v.is_finite());
    if !poses.iter().all(finite) {
        return Err(RuntimeError::Frame(
            "a camera pose is not finite".to_owned(),
        ));
    }
    Ok(())
}
