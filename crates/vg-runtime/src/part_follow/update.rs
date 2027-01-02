//! What an image needs of the guide, and what its measurement tells the guide.

use nalgebra::{Isometry3, Matrix6};
use vg_core::{
    CameraId, ObjectDetectEvidence, ObjectPoseObservation, ObjectTrackState, ObservationEnvelope,
    ObservationStatus, ObservationTimings, OverlaySnapshot2D, WorkpieceRef,
};
use vg_perception::OcclusionMask;

use crate::error::{Result, RuntimeError};
use crate::frame::check_stamp;

/// By how much a covariance may be off a symmetric matrix without a negative variance, as a share of its
/// largest entry. Rounding to 32 bits stays far below it.
const COVARIANCE_TOLERANCE: f64 = 1e-6;

/// What the guide knows of an exposure: where its camera was, what the arm hid, and where the part should
/// be. [`PartFollowGuide::view_at`](crate::PartFollowGuide::view_at) gives it, and the perceiver needs it
/// with the image.
#[derive(Clone, Debug)]
#[non_exhaustive]
pub struct PartView {
    /// The part that the guide follows.
    pub part: WorkpieceRef,
    /// The camera that watches it.
    pub camera: CameraId,
    /// Pose of that camera in the world at the exposure.
    pub world_se3_camera: Isometry3<f64>,
    /// For a fixed camera: the arm at the exposure in the frame of the camera, if the guide has its shape.
    pub arm: Option<OcclusionMask>,
    /// Where the part is by what was measured before; `None` without a track.
    pub expected: Option<ExpectedPart>,
}

/// The pose at which a part is expected.
#[derive(Clone, Copy, Debug, PartialEq)]
#[non_exhaustive]
pub struct ExpectedPart {
    /// Pose of the part in the world.
    pub world_se3_part: Isometry3<f64>,
    /// The start of the track from which it follows ([`PartFollowUpdate::track`]). A perceiver that has
    /// begun anew does not look there.
    pub track: u64,
}

/// The result of one image, to be handed to [`PartFollowGuide::push_update`].
///
/// A [`PartFollowPerceiver`] makes it. So does a host with a perception of its own: [`Self::measured`] and
/// [`Self::not_measured`].
///
/// Use one of the two for a part, not both in turn: their updates have different numbers in
/// [`Self::track`]. At every change the guide forgets its track, and it takes the next view without a check,
/// whatever that says. A host that only finds the part itself leaves the measurement to the perceiver:
/// [`PartFollowPerceiver::perceive_from`](crate::PartFollowPerceiver::perceive_from) and
/// [`PartFollowPerceiver::not_found`](crate::PartFollowPerceiver::not_found).
///
/// [`PartFollowGuide::push_update`]: crate::PartFollowGuide::push_update
/// [`PartFollowPerceiver`]: crate::PartFollowPerceiver
#[derive(Clone, Debug)]
#[non_exhaustive]
pub struct PartFollowUpdate {
    /// Pose of the part in the camera, with a status. The payload of an image with a status that is not
    /// usable is for display only. Its arrival time is the time stamp of the exposure until the guide
    /// gets it, and the guide gives it its number.
    pub observation: ObservationEnvelope<ObjectPoseObservation>,
    /// Which start of the track the observation belongs to. It changes at every
    /// [`PartFollowPerceiver::restart`](crate::PartFollowPerceiver::restart), and every update says it, so
    /// the guide learns of it also if the host left some updates out. The first number of a perceiver is
    /// made from its first time stamp, so two perceivers have the same one only if they began with the
    /// same exposure. A host that measures the part itself changes it when it goes on with another part.
    pub track: u64,
    /// If the part was not measured, what the status does not say. The guide adds it to the reason of the
    /// hold or the stop that the loss causes.
    pub loss: Option<String>,
    /// The image with what was found in it.
    pub overlay: Option<OverlaySnapshot2D>,
    /// If the part was searched for instead of tracked: what the search weighed.
    pub search: Option<ObjectDetectEvidence>,
    /// Share of the edges of the part that the arm does not hide (0 to 1); `None` without a pose.
    pub visible_fraction: Option<f64>,
    /// Number of points on these edges that were left out because the arm hides them.
    pub masked_samples: Option<usize>,
    /// The arm hides so much of the part that it was not measured.
    pub hidden_by_arm: bool,
}

impl PartFollowUpdate {
    /// A pose that the host measured itself in the camera of `view`.
    ///
    /// `covariance` is that of `[δp; δθ]` (m², rad²): a shift of the origin of the part, and a small turn
    /// about it, both along the axes of the camera. Count in everything that changes from image to image.
    /// Errors of the calibration do not belong in it, because they do not average out.
    ///
    /// # What the host has to check
    ///
    /// - **Every direction that the image does not fix needs a large variance or no covariance at all.** A
    ///   round part has no measurable turn about its axis. The guide moves the arm on a pose however large
    ///   its covariance is. With `None` it does not use the pose, and holds.
    /// - **The first pose decides.** There is nothing yet to compare it with, and the arm moves on it. Give
    ///   nothing rather than a guess.
    #[must_use]
    pub fn measured(
        capture_time_s: f64,
        view: &PartView,
        camera_se3_part: Isometry3<f64>,
        covariance: Option<Matrix6<f64>>,
    ) -> Self {
        let measured = ObjectPoseObservation {
            object_id: view.part.clone(),
            camera_se3_object: camera_se3_part,
            covariance,
            inlier_ratio: 1.0,
            residual_px: 0.0,
            n_samples: 0,
            symmetry_index: 0,
            track_state: ObjectTrackState::Tracked,
        };
        let status = (ObservationStatus::Valid, 1.0);
        Self::of(capture_time_s, view, status, Some(measured))
    }

    /// An image in which the part was not measured. `why` is for the operator.
    #[must_use]
    pub fn not_measured(
        capture_time_s: f64,
        view: &PartView,
        status: ObservationStatus,
        why: String,
    ) -> Self {
        Self {
            loss: Some(why),
            ..Self::of(capture_time_s, view, (status, 0.0), None)
        }
    }

    pub(super) fn of(
        capture_time_s: f64,
        view: &PartView,
        (status, quality): (ObservationStatus, f64),
        payload: Option<ObjectPoseObservation>,
    ) -> Self {
        Self {
            observation: ObservationEnvelope {
                seq: 0,
                camera_id: view.camera.clone(),
                capture_time_s,
                arrival_time_s: capture_time_s,
                frame_id: "world".to_owned(),
                assumed_world_se3_camera_at_capture: view.world_se3_camera,
                quality,
                status,
                timings: ObservationTimings::default(),
                payload,
            },
            track: 0,
            loss: None,
            overlay: None,
            search: None,
            visible_fraction: None,
            masked_samples: None,
            hidden_by_arm: false,
        }
    }

    /// Whether the observation is one of `part` that the controller can follow, or says that there is none.
    ///
    /// # Errors
    /// [`RuntimeError::Frame`] if not.
    pub(super) fn check(&self, part: &WorkpieceRef, camera: &CameraId) -> Result<()> {
        let refuse = |why: String| Err(RuntimeError::Frame(why));
        let env = &self.observation;
        check_stamp(env.capture_time_s)?;
        if env.camera_id != *camera {
            return refuse(format!(
                "its observation is from camera {:?}, and the guide goes by camera {camera:?}",
                env.camera_id
            ));
        }
        let finite = |pose: &Isometry3<f64>| pose.to_matrix().iter().all(|v| v.is_finite());
        if !finite(&env.assumed_world_se3_camera_at_capture) {
            return refuse("the pose of the camera is not finite".to_owned());
        }
        if !env.status.is_usable() {
            return Ok(());
        }
        let Some(seen) = &env.payload else {
            return refuse(format!("its status is {:?}, without a pose", env.status));
        };
        if seen.object_id != *part {
            return refuse(format!(
                "it shows the part {:?}, and the guide follows {part:?}",
                seen.object_id
            ));
        }
        if !finite(&seen.camera_se3_object) {
            return refuse("the pose of the part is not finite".to_owned());
        }
        if seen.camera_se3_object.translation.z <= 0.0 {
            return refuse("the part lies behind the camera".to_owned());
        }
        match &seen.covariance {
            Some(covariance) if !is_covariance(covariance) => {
                refuse("the covariance of the pose is not one".to_owned())
            }
            _ => Ok(()),
        }
    }
}

/// Finite, symmetric and without a negative variance in any direction.
fn is_covariance(covariance: &Matrix6<f64>) -> bool {
    if !covariance.iter().all(|v| v.is_finite()) {
        return false;
    }
    let tolerance = COVARIANCE_TOLERANCE * covariance.amax();
    (covariance - covariance.transpose()).amax() <= tolerance
        && covariance.symmetric_eigenvalues().min() >= -tolerance
}
