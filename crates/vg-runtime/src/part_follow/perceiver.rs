//! Images of a part in, its pose out.

use std::sync::Arc;

use nalgebra::Isometry3;
use vg_core::{
    AssumedCalibration, CameraCalibration, CameraId, ObjectDetectEvidence, ObjectModel,
    ObjectPoseObservation, ObservationStatus, OverlaySnapshot2D,
};
use vg_perception::{
    ObjectDetectOutcome, ObjectTrackOutcome, ObjectTrackerConfig, SupportPlaneHint,
    covariance_about_object_origin, detect_object_pose_in, detect_object_pose_masked_in,
    occluder_outlines_px, track_object_pose_in, track_object_pose_masked_in,
};
use vision_metrology::Image;

use super::overlay;
use super::update::{PartFollowUpdate, PartView};
use crate::error::{Result, RuntimeError};
use crate::frame::{check_images, check_newer, check_stamp};
use crate::settings::{check_part_tracker, check_search_area};

/// The camera whose images a [`PartFollowPerceiver`] gets.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PartCamera {
    /// The wrist camera, for [`PartGoal::Camera`](crate::PartGoal::Camera).
    Wrist,
    /// The fixed camera, for [`PartGoal::Tool`](crate::PartGoal::Tool).
    Fixed,
}

/// Settings of a [`PartFollowPerceiver`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PartFollowConfig {
    /// The camera.
    pub camera: PartCamera,
    /// Where the part is at the beginning, and how high it rests, in the world. The wrist camera looks
    /// again around the place where the part was seen last, and the fixed one always here. The height
    /// counts for every search: a part that is raised while it is lost is not found again.
    pub search: SupportPlaneHint,
    /// The search for the part and the tracking of its edges. The lengths in pixels are for an image with
    /// 3.25 px per mm of the part
    /// ([`REFERENCE_PX_PER_MM`](vg_perception::REFERENCE_PX_PER_MM)). For another scale take
    /// [`ObjectTrackerConfig::for_image_scale`] with the focal length (px) divided by the distance (mm).
    ///
    /// `detect_hidden_lines` is always on with a fixed camera.
    pub tracker: ObjectTrackerConfig,
    /// Number of images in a row without the part after which it is searched for again. An image in which
    /// the arm hides it does not count.
    pub redetect_after_lost: usize,
}

/// One image of the part, and what the guide knew of its exposure.
#[derive(Clone, Copy, Debug)]
pub struct PartFollowFrame<'a> {
    /// Middle of the exposure on the clock of the robot states (s).
    pub capture_time_s: f64,
    /// From [`PartFollowGuide::view_at`](crate::PartFollowGuide::view_at) for that time.
    pub view: &'a PartView,
    /// The image.
    pub image: &'a Image<u8>,
}

/// Measures the pose of a part of known shape in an image. It searches for the part until it is found, and
/// then tracks its edges from the place where the guide expects it.
///
/// It can run on another thread than the guide. Hand the images over in their order. Some may be left out.
///
/// # Time
///
/// A search takes much longer than the tracking: up to a second against some ten milliseconds, by the size
/// of the area and of the image. A search whose result comes later than `max_dropout_s` of the guide ends
/// in a stop.
///
/// # Uncertainty
///
/// The covariance covers the noise of the edges and the accuracy of the model, but no error of the
/// calibration. With a fixed camera its position part is that of the origin of the part. With the wrist
/// camera it also has the effect of a turn about the camera, so it is too large rather than too small.
/// Where the edges leave a direction open, there is no measurement. The edges of a round part that is
/// modelled with corners seem to fix its turn although nothing does.
#[derive(Clone, Debug)]
pub struct PartFollowPerceiver {
    cfg: PartFollowConfig,
    camera: CameraCalibration,
    model: Arc<ObjectModel>,
    /// [`PartFollowUpdate::track`]; `None` before the first image.
    track: Option<u64>,
    /// Time stamp of the last image (s).
    last_s: Option<f64>,
    /// The part was found and not lost since.
    is_locked: bool,
    /// Images in a row without the part.
    lost_images: usize,
}

/// What came of an image.
struct Found {
    pose: Option<ObjectTrackOutcome>,
    search: Option<ObjectDetectOutcome>,
}

impl PartFollowPerceiver {
    /// A perceiver that looks for `model`.
    ///
    /// # Errors
    /// [`RuntimeError::MissingRole`] without the camera of `cfg`. [`RuntimeError::InvalidSetting`] for a
    /// limit with which a check would not work, for a search area that is not finite, more than 5 m away or
    /// more than 1 m wide, for one that the fixed camera does not see, and for a search with more than a
    /// million positions.
    pub fn new(
        assumed: &AssumedCalibration,
        model: Arc<ObjectModel>,
        mut cfg: PartFollowConfig,
    ) -> Result<Self> {
        let camera = match cfg.camera {
            PartCamera::Wrist => assumed.wrist_camera()?.clone(),
            PartCamera::Fixed => {
                cfg.tracker.detect_hidden_lines = true;
                assumed.external_camera()?.clone()
            }
        };
        check_part_tracker(&cfg.tracker)?;
        let fixed = (cfg.camera == PartCamera::Fixed).then_some(&camera);
        check_search_area(&cfg.search, &cfg.tracker, fixed)?;
        Ok(Self {
            cfg,
            camera,
            model,
            track: None,
            last_s: None,
            is_locked: false,
            lost_images: 0,
        })
    }

    /// Measure the part in `frame`. An image that does not show it gives an update with the status `Lost`,
    /// `OutOfView` or `Ambiguous`, not an error.
    ///
    /// # Errors
    /// [`RuntimeError::Frame`] for an image that is not newer than the last one, of a wrong size, or with a
    /// view for another camera or another part, and for a time or a pose that is not finite. Nothing changes
    /// then. [`RuntimeError::Perception`] if the measurement cannot run with the calibration.
    pub fn perceive(&mut self, frame: &PartFollowFrame<'_>) -> Result<PartFollowUpdate> {
        self.check(frame)?;
        let found = match self.place_to_track_from(frame.view) {
            Some(camera_se3_part) => Found {
                pose: Some(self.track(frame, &camera_se3_part)?),
                search: None,
            },
            None => self.search(frame)?,
        };
        self.update(frame, found)
    }

    /// Measure the part in `frame` from `camera_se3_part`, about the pose at which the host has found it
    /// itself in this image, for example among other parts. If that is so, it is tracked from there on.
    /// The pose may be wrong by as much as the edges move by `search_radius_px` of the tracker.
    ///
    /// # Errors
    /// As [`Self::perceive`], and [`RuntimeError::Frame`] for a pose that is not finite.
    pub fn perceive_from(
        &mut self,
        frame: &PartFollowFrame<'_>,
        camera_se3_part: &Isometry3<f64>,
    ) -> Result<PartFollowUpdate> {
        self.check(frame)?;
        check_images(&[], &[camera_se3_part])?;
        let found = Found {
            pose: Some(self.track(frame, camera_se3_part)?),
            search: None,
        };
        self.update(frame, found)
    }

    /// Say that the host has searched `frame` itself and has not found the part. It belongs to the same
    /// track as the images of [`Self::perceive_from`]. `why` is for the operator.
    ///
    /// # Errors
    /// [`RuntimeError::Frame`] as [`Self::perceive`] has it.
    pub fn not_found(
        &mut self,
        frame: &PartFollowFrame<'_>,
        status: ObservationStatus,
        why: Option<String>,
    ) -> Result<PartFollowUpdate> {
        self.check(frame)?;
        let track = self.begin(frame.capture_time_s);
        self.count_loss();
        Ok(PartFollowUpdate {
            track,
            loss: why,
            ..PartFollowUpdate::of(frame.capture_time_s, frame.view, (status, 0.0), None)
        })
    }

    /// Forget the part that was tracked, and which time stamps came. The next image begins a new track with
    /// a search in the area of the settings, and the guide hears of it through
    /// [`PartFollowUpdate::track`].
    ///
    /// Call it for the next part, and together with
    /// [`PartFollowGuide::restart`](crate::PartFollowGuide::restart).
    pub fn restart(&mut self) {
        self.track = self.track.map(|track| track.wrapping_add(1));
        self.last_s = None;
        self.is_locked = false;
        self.lost_images = 0;
    }

    fn check(&self, frame: &PartFollowFrame<'_>) -> Result<()> {
        let refuse = |why: String| Err(RuntimeError::Frame(why));
        check_stamp(frame.capture_time_s)?;
        check_newer(frame.capture_time_s, self.last_s)?;
        let view = frame.view;
        let camera = match self.cfg.camera {
            PartCamera::Wrist => CameraId::EyeInHand,
            PartCamera::Fixed => CameraId::External,
        };
        if view.camera != camera {
            return refuse(format!(
                "its view is for camera {:?}, and the perceiver works with camera {camera:?}",
                view.camera
            ));
        }
        if view.part != self.model.id {
            return refuse(format!(
                "the guide follows the part {:?}, and the perceiver looks for {:?}",
                view.part, self.model.id
            ));
        }
        check_images(&[(frame.image, &self.camera)], &[&view.world_se3_camera])?;
        if self.cfg.camera == PartCamera::Fixed
            && view.world_se3_camera != self.camera.parent_se3_camera
        {
            return refuse(
                "the fixed camera is not where the calibration of the perceiver has it".to_owned(),
            );
        }
        Ok(())
    }

    /// Where the guide expects the part in the camera, if it is the part that this perceiver tracks.
    fn place_to_track_from(&self, view: &PartView) -> Option<Isometry3<f64>> {
        if !self.is_locked || self.lost_images >= self.cfg.redetect_after_lost {
            return None;
        }
        let world_se3_part = self.expected(view)?;
        Some(view.world_se3_camera.inverse() * world_se3_part)
    }

    fn expected(&self, view: &PartView) -> Option<Isometry3<f64>> {
        let expected = view.expected.filter(|part| Some(part.track) == self.track);
        expected.map(|part| part.world_se3_part)
    }

    fn track(
        &self,
        frame: &PartFollowFrame<'_>,
        camera_se3_part: &Isometry3<f64>,
    ) -> Result<ObjectTrackOutcome> {
        let (image, cfg) = (frame.image, &self.cfg.tracker);
        let (camera, model) = (&self.camera, &self.model);
        Ok(match &frame.view.arm {
            Some(arm) => {
                track_object_pose_masked_in(image, camera, model, camera_se3_part, cfg, arm)?
            }
            None => track_object_pose_in(image, camera, model, camera_se3_part, cfg)?,
        })
    }

    fn search(&self, frame: &PartFollowFrame<'_>) -> Result<Found> {
        let (image, view, cfg) = (frame.image, frame.view, &self.cfg.tracker);
        let (camera, model) = (&self.camera, &self.model);
        let mut area = self.cfg.search;
        if self.cfg.camera == PartCamera::Wrist
            && let Some(last) = self.expected(view)
        {
            area.search_center_m = [last.translation.x, last.translation.y];
        }
        let world_se3_camera = &view.world_se3_camera;
        let found = match &view.arm {
            Some(arm) => detect_object_pose_masked_in(
                image,
                camera,
                model,
                world_se3_camera,
                &area,
                cfg,
                arm,
            )?,
            None => detect_object_pose_in(image, camera, model, world_se3_camera, &area, cfg)?,
        };
        // The tracker gives the winner its state and its covariance.
        let pose = match &found.best {
            Some(best) if !found.ambiguous() => Some(self.track(frame, &best.camera_se3_object)?),
            _ => None,
        };
        Ok(Found {
            pose,
            search: Some(found),
        })
    }

    /// Count `found`, and say it to the guide.
    fn update(&mut self, frame: &PartFollowFrame<'_>, found: Found) -> Result<PartFollowUpdate> {
        let (t_s, view) = (frame.capture_time_s, frame.view);
        let mut overlay = found
            .pose
            .as_ref()
            .map(|pose| overlay::fit(pose, self.camera.resolution));
        if let Some(search) = &found.search {
            let weighed = search.candidate_outlines();
            if !weighed.is_empty() {
                let [width, height] = self.camera.resolution;
                let empty = || OverlaySnapshot2D {
                    width,
                    height,
                    polylines: Vec::new(),
                    points: Vec::new(),
                };
                (overlay.get_or_insert_with(empty).polylines).extend(weighed);
            }
        }
        if let (Some(pose), Some(overlay)) = (&found.pose, &mut overlay)
            && let Some(arm) = &view.arm
        {
            let masked = &pose.overlay.masked;
            if !masked.is_empty() {
                let points = overlay::line("masked_samples", masked.clone(), false);
                overlay.polylines.push(points);
            }
            let outlines = occluder_outlines_px(&self.camera, &arm.occluders)?;
            let outlines = outlines.into_iter();
            (overlay.polylines)
                .extend(outlines.map(|points| overlay::line("predicted_robot", points, true)));
        }

        let track = self.begin(t_s);
        let search = found.search.as_ref();
        let search = search.map(|s| s.evidence(&view.world_se3_camera, &self.cfg.tracker));
        let status = self.count(found.pose.as_ref(), search.as_ref());
        let quality = found.pose.as_ref().map_or(0.0, |pose| pose.inlier_ratio);
        let hidden_by_arm = match (&found.pose, &found.search) {
            (Some(pose), _) => pose.occluded,
            (None, Some(search)) => search.all_refinements_occluded(),
            (None, None) => false,
        };
        let (visible_fraction, masked_samples) = match &found.pose {
            Some(pose) => (Some(pose.visible_fraction), Some(pose.n_masked)),
            None => (None, None),
        };
        let refusal = search
            .as_ref()
            .filter(|_| status == ObservationStatus::Ambiguous)
            .and_then(ObjectDetectEvidence::describe_refusal);
        let seen = found.pose.map(|pose| self.observation(pose));
        Ok(PartFollowUpdate {
            track,
            loss: refusal,
            overlay,
            search,
            visible_fraction,
            masked_samples,
            hidden_by_arm,
            ..PartFollowUpdate::of(t_s, view, (status, quality), seen)
        })
    }

    /// Take note of an exposure that is used, and name its track.
    fn begin(&mut self, t_s: f64) -> u64 {
        self.last_s = Some(t_s);
        *self.track.get_or_insert(t_s.to_bits())
    }

    /// Count an image without the part.
    const fn count_loss(&mut self) {
        self.lost_images += 1;
        if self.lost_images >= self.cfg.redetect_after_lost {
            self.is_locked = false;
        }
    }

    /// The status of an image, and what it changes for the next one.
    fn count(
        &mut self,
        pose: Option<&ObjectTrackOutcome>,
        search: Option<&ObjectDetectEvidence>,
    ) -> ObservationStatus {
        let Some(pose) = pose else {
            self.count_loss();
            return if search.is_some_and(|search| search.ambiguous) {
                ObservationStatus::Ambiguous
            } else {
                ObservationStatus::Lost
            };
        };
        if pose.state.is_usable() {
            (self.is_locked, self.lost_images) = (true, 0);
            return ObservationStatus::Valid;
        }
        // Where the arm hides the part, a search would not find it either.
        if pose.occluded && self.is_locked {
            return ObservationStatus::Lost;
        }
        self.count_loss();
        if pose.in_view_ratio < self.cfg.tracker.lost_in_view_ratio {
            ObservationStatus::OutOfView
        } else {
            ObservationStatus::Lost
        }
    }

    fn observation(&self, pose: ObjectTrackOutcome) -> ObjectPoseObservation {
        ObjectPoseObservation {
            object_id: self.model.id.clone(),
            camera_se3_object: pose.camera_se3_object,
            // The tracker states it for a turn about the camera. A fixed camera is so far away that the
            // position would then seem far less certain than it is.
            covariance: match self.cfg.camera {
                PartCamera::Wrist => pose.covariance,
                PartCamera::Fixed => (pose.covariance)
                    .map(|of| covariance_about_object_origin(&pose.camera_se3_object, &of)),
            },
            inlier_ratio: pose.inlier_ratio,
            residual_px: pose.residual_px,
            n_samples: pose.n_samples,
            symmetry_index: 0,
            track_state: pose.state,
        }
    }
}
