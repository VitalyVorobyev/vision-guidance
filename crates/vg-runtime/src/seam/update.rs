//! What a measurement of the seam tells the guide.

use nalgebra::{Point3, Vector3};
use vg_core::{CameraId, LocalSurfaceSeamObservation, ObservationEnvelope, OverlaySnapshot2D};
use vg_perception::CrossSensorWatchdogReading;

use crate::error::{Result, RuntimeError};
use crate::frame::check_stamp;

/// How far the length of a direction may be from 1, and the cosine between the direction of the seam
/// and the normal from 0. 0.01 is 0.6 degrees. Rounding to 32 bits stays far below it.
const DIRECTION_TOLERANCE: f64 = 0.01;

/// The result of one exposure, to be handed to [`SeamGuide::push_update`].
///
/// A [`SeamPerceiver`] makes it, from an image or from the points of a profile sensor.
///
/// [`SeamGuide::push_update`]: crate::SeamGuide::push_update
/// [`SeamPerceiver`]: crate::SeamPerceiver
#[derive(Clone, Debug)]
#[non_exhaustive]
pub struct SeamUpdate {
    /// The measured seam, with a status and without a payload if it was not measured. Its arrival time
    /// is the time stamp of the exposure until the guide gets it.
    pub observation: ObservationEnvelope<LocalSurfaceSeamObservation>,
    /// Which start of the track the observation belongs to. It changes at every
    /// [`SeamPerceiver::restart`](crate::SeamPerceiver::restart), and every update says it, so the guide
    /// learns of it also if the host left some updates out. The first number of a perceiver is made from
    /// its first time stamp, so two perceivers have the same one only if they began with the same
    /// exposure.
    pub track: u64,
    /// If the overhead camera has found that the calibration must be wrong: what was measured. Every
    /// update says it until an overhead image shows the line where it belongs. The guide stops the arm.
    pub calibration_fault: Option<String>,
    /// If the seam was not measured, what the status does not say. The guide adds it to the reason of the
    /// hold or the stop that the loss causes.
    pub loss: Option<String>,
    /// The image with the line and the seam point; `None` for a profile sensor.
    pub overlay: Option<OverlaySnapshot2D>,
    /// Number of points of the line that were left out because the camera looks along the light there.
    pub grazing_rejected: usize,
    /// What the overhead image showed, if it was asked with
    /// [`SeamPerceiver::check_overhead`](crate::SeamPerceiver::check_overhead).
    pub overhead: Option<CrossSensorWatchdogReading>,
}

impl SeamUpdate {
    /// An update with nothing but an observation, for a host that finds the seam itself. If it only has
    /// the points of the line, let a [`SeamPerceiver`](crate::SeamPerceiver) find the seam in them.
    ///
    /// The observation is one of the wrist camera: its pose at the exposure, and everything else in the
    /// world. The host may give any number (`seq`), because the guide numbers the observations itself.
    /// It changes [`Self::track`] when its next seam has nothing to do with the one before.
    #[must_use]
    pub const fn new(observation: ObservationEnvelope<LocalSurfaceSeamObservation>) -> Self {
        Self {
            observation,
            track: 0,
            calibration_fault: None,
            loss: None,
            overlay: None,
            grazing_rejected: 0,
            overhead: None,
        }
    }

    /// Whether the observation is one that the controller can follow, or says that there is none.
    ///
    /// # Errors
    /// [`RuntimeError::Frame`] if not.
    pub(super) fn check(&self) -> Result<()> {
        let refuse = |why: String| Err(RuntimeError::Frame(why));
        let env = &self.observation;
        check_stamp(env.capture_time_s)?;
        if env.camera_id != CameraId::EyeInHand {
            return refuse(format!(
                "its observation is from camera {:?}, and the guide follows the wrist camera",
                env.camera_id
            ));
        }
        let camera = &env.assumed_world_se3_camera_at_capture;
        if !camera.to_matrix().iter().all(|v| v.is_finite()) {
            return refuse("the pose of the camera is not finite".to_owned());
        }
        let Some(seam) = &env.payload else {
            return if env.status.is_usable() {
                refuse(format!("its status is {:?}, without a seam", env.status))
            } else {
                Ok(())
            };
        };
        let directions = [seam.tangent_world, seam.normal_world];
        let point = [seam.seam_point_world_m];
        let vectors = point.iter().chain(&directions);
        if !vectors
            .chain(&seam.profile_points_world_m)
            .flatten()
            .all(|v| v.is_finite())
        {
            return refuse("a coordinate of its seam is not finite".to_owned());
        }
        let is_size = |v: &f64| v.is_finite() && *v >= 0.0;
        if !seam.pos_sigma_mm.iter().all(is_size) || !is_size(&seam.groove_area_mm2) {
            return refuse(
                "an uncertainty or the groove area of its seam is not a size".to_owned(),
            );
        }
        let [tangent, normal] = directions.map(Vector3::from);
        let is_unit = |v: &Vector3<f64>| (v.norm() - 1.0).abs() <= DIRECTION_TOLERANCE;
        if !is_unit(&tangent) || !is_unit(&normal) {
            return refuse("a direction of its seam is not a unit vector".to_owned());
        }
        if tangent.dot(&normal).abs() > DIRECTION_TOLERANCE {
            return refuse("the normal is not at a right angle to its seam".to_owned());
        }
        let seen = camera.inverse_transform_point(&Point3::from(seam.seam_point_world_m));
        if seen.z <= 0.0 {
            return refuse("its seam lies behind the camera".to_owned());
        }
        Ok(())
    }
}
