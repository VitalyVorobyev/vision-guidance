//! What a measurement of the part tells the guide.

use nalgebra::Isometry3;
use vg_core::{
    CameraId, ObservationEnvelope, ObservationStatus, ObservationTimings, OverlaySnapshot2D,
    PointSetObservation, StereoDiagnostics,
};

use crate::error::{Result, RuntimeError};

/// The result of one image or image pair, to be handed to [`PoseReachGuide::push_update`].
///
/// A [`PoseReachPerceiver`] makes it. So does a host with a perception of its own, for example one that
/// finds printed markers: [`Self::measured`] and [`Self::not_measured`].
///
/// [`PoseReachGuide::push_update`]: crate::PoseReachGuide::push_update
/// [`PoseReachPerceiver`]: crate::PoseReachPerceiver
#[derive(Clone, Debug)]
#[non_exhaustive]
pub struct PoseReachUpdate {
    /// Points of the part and where the wrist camera has them in its image, with a status and without a
    /// payload if they were not measured. The guide fills in the goal pixels and the number, and sets the
    /// time of arrival.
    pub observation: ObservationEnvelope<PointSetObservation>,
    /// If the part was not measured, why. The guide adds it to the reason of the hold or the stop that
    /// the loss causes.
    pub loss: Option<String>,
    /// The image with what was found in it. For a stereo pair, the points as the wrist camera would see
    /// them.
    pub overlay: Option<OverlaySnapshot2D>,
    /// How the two eyes agree, for an image pair.
    pub stereo: Option<StereoDiagnostics>,
}

impl PoseReachUpdate {
    /// Points of the part that were found in an image of the wrist camera: `points_m` in the frame of the
    /// part (m), and for each of them its place in `pixels`, in the image as the camera took it, with the
    /// distortion of the lens. `world_se3_camera` is the pose of the camera at the exposure, from
    /// [`PoseReachGuide::camera_pose_at`](crate::PoseReachGuide::camera_pose_at).
    ///
    /// The points may be others in every image, for example the markers that are in view. Three are
    /// needed, and four for the hybrid law. From pixels alone the pose of the part follows only if the
    /// points lie in its plane `z = 0` and that lies on the plane of the work. If the distances are
    /// measured too, set `feature_depths_m` of the payload, and the part may be anywhere.
    ///
    /// # What the host has to check
    ///
    /// The guide compares no point with the others. These faults look like a good measurement to it, and
    /// it can take a wrong pose as the goal:
    ///
    /// - **Which pixel belongs to which point.** With the corners of a square shifted by one the camera
    ///   ends turned by 90 degrees. Take points that can be told apart, such as the corners of a marker
    ///   with a number.
    /// - **The scale of `points_m`.** With points given 1.25 times too far apart, 350 mm of distance
    ///   become 280 mm: 70 mm of error, and the pixels fit exactly. Measure the printed marker.
    /// - **The distances.** They are taken as they are. Compare them with the size of the part in the
    ///   image.
    ///
    /// A detector should also give nothing rather than a bad guess: one wrong point moves the whole pose.
    #[must_use]
    pub fn measured(
        capture_time_s: f64,
        world_se3_camera: Isometry3<f64>,
        points_m: Vec<[f64; 3]>,
        pixels: Vec<[f64; 2]>,
    ) -> Self {
        Self::of(
            capture_time_s,
            world_se3_camera,
            (ObservationStatus::Valid, 1.0),
            Some(PointSetObservation {
                object_points_m: points_m,
                observed_pixels: pixels,
                goal_pixels: Vec::new(),
                feature_depths_m: None,
                surface_normal_cam: None,
            }),
        )
    }

    /// An image in which the part was not measured. `why` is for the operator.
    ///
    /// Say so instead of leaving the image out: the guide then holds at once, and not when the last
    /// measurement is too old.
    #[must_use]
    pub fn not_measured(
        capture_time_s: f64,
        world_se3_camera: Isometry3<f64>,
        status: ObservationStatus,
        why: String,
    ) -> Self {
        Self {
            loss: Some(why),
            ..Self::of(capture_time_s, world_se3_camera, (status, 0.0), None)
        }
    }

    /// Whether the numbers belong together and are numbers. A law would drop a point without a pixel, and
    /// move.
    ///
    /// # Errors
    /// [`RuntimeError::Frame`] if not.
    pub(super) fn check(&self) -> Result<()> {
        let refuse = |why: String| Err(RuntimeError::Frame(why));
        let camera = &self.observation.assumed_world_se3_camera_at_capture;
        let mut pose = camera
            .translation
            .vector
            .iter()
            .chain(camera.rotation.coords.iter());
        if !pose.all(|v| v.is_finite()) {
            return refuse("the pose of the camera is not finite".to_owned());
        }
        let Some(points) = &self.observation.payload else {
            return Ok(());
        };
        let (n, pixels) = (points.object_points_m.len(), &points.observed_pixels);
        if pixels.len() != n {
            return refuse(format!("it has {} pixels for {n} points", pixels.len()));
        }
        if !pixels.iter().flatten().all(|v| v.is_finite()) {
            return refuse("a pixel is not finite".to_owned());
        }
        if let Some(depths_m) = &points.feature_depths_m {
            if depths_m.len() != n {
                return refuse(format!(
                    "it has {} distances for {n} points",
                    depths_m.len()
                ));
            }
            if !depths_m.iter().all(|z| z.is_finite()) {
                return refuse("a distance is not finite".to_owned());
            }
        }
        Ok(())
    }

    pub(super) fn of(
        capture_time_s: f64,
        world_se3_camera: Isometry3<f64>,
        (status, quality): (ObservationStatus, f64),
        payload: Option<PointSetObservation>,
    ) -> Self {
        Self {
            observation: ObservationEnvelope {
                seq: 0,
                camera_id: CameraId::EyeInHand,
                capture_time_s,
                arrival_time_s: capture_time_s,
                frame_id: "cam_eih".to_owned(),
                assumed_world_se3_camera_at_capture: world_se3_camera,
                quality,
                status,
                timings: ObservationTimings::default(),
                payload,
            },
            loss: None,
            overlay: None,
            stereo: None,
        }
    }
}
