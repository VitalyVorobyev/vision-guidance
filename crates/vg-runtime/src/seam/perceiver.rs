//! Images of the laser line or points of a profile sensor in, observations of the seam out.

use nalgebra::{Isometry3, Vector3};
use vg_core::{
    AssumedCalibration, CameraId, LaserJointKind, ObservationEnvelope, ObservationStatus,
    ObservationTimings,
};
use vg_perception::{
    LaserSeamTracker, LaserSeamTrackerConfig, LaserTrackOutcome, check_overhead_stripe_consistency,
};
use vision_metrology::Image;

use super::update::SeamUpdate;
use crate::error::{Result, RuntimeError};
use crate::frame::{check_images, check_stamp};
use crate::robot::TIME_EPS_S;
use crate::settings::check_seam_tracker;

/// Longest time between the exposures of the wrist and of the overhead camera that
/// [`SeamPerceiver::check_overhead`] compares (s). The line moves with the arm: at 55 mm/s, the highest
/// feed by default, 10 ms are 0.55 mm.
pub const MAX_OVERHEAD_GAP_S: f64 = 0.01;

/// Largest distance of a point of a profile sensor from its frame (m). No sensor on a wrist measures
/// that far; points in millimetres do not pass.
const MAX_POINT_DISTANCE_M: f64 = 2.0;

/// The laser line of one exposure.
#[derive(Clone, Copy, Debug)]
pub enum Stripe<'a> {
    /// The image of the wrist camera, with the line across the travel: from the top of the image to the
    /// bottom.
    Image(&'a Image<u8>),
    /// The points of a profile sensor, one after the other along the line, in the frame that the role
    /// `wrist_camera` of the calibration has on the flange (m). See [`StripeSensor::Profile`]. Leave out
    /// what the sensor did not measure; an empty list says that it saw nothing.
    Points(&'a [[f64; 3]]),
}

/// One exposure: when, from where, and what was seen.
#[derive(Clone, Copy, Debug)]
pub struct SeamFrame<'a> {
    /// Middle of the exposure on the clock of the robot states (s).
    pub capture_time_s: f64,
    /// Pose of the wrist camera in the world at that time, from
    /// [`SeamGuide::camera_pose_at`](crate::SeamGuide::camera_pose_at).
    pub world_se3_camera: Isometry3<f64>,
    /// What the sensor on the wrist saw.
    pub stripe: Stripe<'a>,
}

/// What measures the laser line.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum StripeSensor {
    /// The wrist camera. It needs the roles `wrist_camera` and `laser_plane` of the calibration.
    Camera,
    /// A sensor that delivers finished profiles: points in metres.
    ///
    /// # Calibration
    ///
    /// The calibration has no role for such a sensor. The role `wrist_camera` stands in for it, and needs:
    ///
    /// - `parent_se3_camera`: the pose on the flange of the frame in which the points are given. An error
    ///   here moves the tool off the seam;
    /// - `params` and `resolution`: the type demands them, but the lens is **not used** for a profile. Any
    ///   values do.
    ///
    /// The uncertainties `eih_pos_sigma_mm` and `eih_rot_sigma_deg` of the calibration are those of this
    /// pose.
    ///
    /// The frame is guided like a camera: +z looks at the work, +x is the direction of travel, and the line
    /// lies along y. The seam comes to y = 0, and the stand-off of the control settings is measured along z
    /// from the origin. Most sensors name their axes differently, so turn the points and the pose alike.
    ///
    /// A fillet needs the role `laser_plane` too, for the plane of the light in the same frame.
    ///
    /// # Before the first motion
    ///
    /// Nothing here can see that one of these is wrong:
    ///
    /// - **The frame has to be right-handed.** Many profile sensors are easily read with y mirrored. The
    ///   arm then moves away from the seam: in a test from 0.5 mm beside it to 26 mm in 2.4 s, where the
    ///   profile did not show the seam any more and the arm held.
    /// - **The origin of z has to be that of the calibrated pose.** Many sensors give z from the middle of
    ///   their range, and not from the housing.
    /// - **The stand-off has to lie within the range of the sensor.** The default of 0.35 m is made for a
    ///   camera and is often outside it. Set `desired_standoff_m`.
    ///
    /// So compute the commands first without sending them, and compare them with a seam whose place you
    /// know: beside it, the arm has to go towards it. Then send them at a low speed.
    ///
    /// The motion of the seam in the first exposures could show a mirrored frame: while the arm moves
    /// sideways over a part at rest, the seam keeps its place in the world, and in a mirrored frame it
    /// moves by twice the way of the arm. No such check exists.
    ///
    /// # Settings of the tracker
    ///
    /// `min_score`, `min_width`, `max_width`, `min_incidence_deg`, `max_grazing_fraction` and
    /// `pixel_sigma_px` are not read: the sensor has judged its points. The filter against spatter counts
    /// points, and was set for the 240 rows of an image, about 0.7 mm apart. Of a dense profile, pass
    /// every second or fifth point.
    Profile {
        /// Uncertainty of one point (1σ, mm), from the data sheet or a measurement. Errors of the pose
        /// on the flange come from the uncertainty of the calibration.
        point_sigma_mm: f64,
    },
}

/// Limits for the check of the laser line by the overhead camera.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct OverheadCheck {
    /// Difference between the line in the overhead image and where the wrist sees it, above which the
    /// calibration counts as wrong (px).
    pub max_residual_px: f64,
    /// Number of overhead images in a row above that, before it is a fault. An image that shows too
    /// little of the line does not start the count again.
    pub fault_images: usize,
}

/// Settings of a [`SeamPerceiver`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SeamPerceptionConfig {
    /// What measures the line.
    pub sensor: StripeSensor,
    /// The search for the seam in the line. Its `joint_kind` has to be set to the joint of the part: it
    /// is not recognized.
    pub tracker: LaserSeamTrackerConfig,
    /// The check by the overhead camera; `None` if there is none.
    pub overhead_check: Option<OverheadCheck>,
}

/// Measures the seam in the laser line. It owns what has to be known between two exposures: the last
/// points of the seam, from which its direction follows, the smoothed normal, and the count of the check
/// by the overhead camera.
///
/// It can run on another thread than the guide. Hand the exposures over in their order. Some may be left
/// out.
#[derive(Clone, Debug)]
pub struct SeamPerceiver {
    cfg: SeamPerceptionConfig,
    assumed: AssumedCalibration,
    tracker: LaserSeamTracker,
    seq: u64,
    /// [`SeamUpdate::track`]; `None` before the first exposure.
    track: Option<u64>,
    /// Time stamp of the last exposure (s).
    last_s: Option<f64>,
    /// Time stamp of the last overhead image that was checked (s).
    last_overhead_s: Option<f64>,
    /// Overhead images in a row with a difference above the limit.
    bad_overhead_images: usize,
    /// [`SeamUpdate::calibration_fault`] of the present fault.
    fault: Option<String>,
}

impl SeamPerceiver {
    /// A perceiver for the sensor and the joint that `cfg` names.
    ///
    /// # Errors
    /// [`RuntimeError::MissingRole`] without the wrist camera, without the laser plane if the sensor is
    /// the camera or the joint a fillet, and without the fixed camera for the overhead check.
    /// [`RuntimeError::InvalidSetting`] for a setting out of range.
    pub fn new(assumed: AssumedCalibration, cfg: SeamPerceptionConfig) -> Result<Self> {
        assumed.wrist_camera()?;
        if cfg.sensor == StripeSensor::Camera
            || cfg.tracker.joint_kind == LaserJointKind::FilletCorner
        {
            assumed.laser_plane()?;
        }
        if cfg.overhead_check.is_some() {
            assumed.external_camera()?;
        }
        cfg.check()?;
        Ok(Self {
            tracker: LaserSeamTracker::new(cfg.tracker),
            cfg,
            assumed,
            seq: 0,
            track: None,
            last_s: None,
            last_overhead_s: None,
            bad_overhead_images: 0,
            fault: None,
        })
    }

    /// Measure the seam in `frame`. An exposure that shows no usable seam gives an update with the status
    /// `Lost`, not an error.
    ///
    /// The +x axis of the camera says in which of its two directions the seam is followed.
    ///
    /// # Errors
    /// [`RuntimeError::Frame`] for an exposure that is not newer than the last one, for a time or a pose
    /// that is not finite, for an image of a perceiver that was made for a profile sensor and the other
    /// way round, for an image of a wrong size, and for points that are not finite, not in front of the
    /// sensor, more than 2 m away or not in order along the line. Nothing changes then.
    /// [`RuntimeError::Perception`] if the measurement cannot run with the calibration or the settings,
    /// whatever the exposure shows.
    pub fn perceive(&mut self, frame: &SeamFrame<'_>) -> Result<SeamUpdate> {
        self.check(frame)?;
        let (t_s, camera) = (frame.capture_time_s, &frame.world_se3_camera);
        self.last_s = Some(t_s);
        self.track.get_or_insert(t_s.to_bits());
        let travel = (camera.rotation * Vector3::x()).into();
        let found = match (frame.stripe, self.cfg.sensor) {
            (Stripe::Points(points_m), StripeSensor::Profile { point_sigma_mm }) => self
                .tracker
                .extract_from_profile(points_m, point_sigma_mm, &self.assumed, camera, travel),
            (Stripe::Image(image), _) => self.tracker.extract(image, &self.assumed, camera, travel),
            (Stripe::Points(_), StripeSensor::Camera) => return Err(wrong_sensor()),
        };
        let (found, loss) = match found {
            Ok(mut found) => {
                let loss = found.loss.take();
                (Some(found), loss)
            }
            Err(why) if why.is_wrong_setup() => return Err(why.into()),
            Err(why) => (None, Some(why.to_string())),
        };
        Ok(self.update(t_s, *camera, found, loss))
    }

    fn check(&self, frame: &SeamFrame<'_>) -> Result<()> {
        check_stamp(frame.capture_time_s)?;
        check_newer(frame.capture_time_s, self.last_s)?;
        let images = match (frame.stripe, self.cfg.sensor) {
            (Stripe::Image(image), StripeSensor::Camera) => {
                vec![(image, self.assumed.wrist_camera()?)]
            }
            (Stripe::Points(points_m), StripeSensor::Profile { .. }) => {
                check_points(points_m)?;
                Vec::new()
            }
            _ => return Err(wrong_sensor()),
        };
        check_images(&images, &[&frame.world_se3_camera])
    }

    fn update(
        &mut self,
        capture_time_s: f64,
        world_se3_camera: Isometry3<f64>,
        found: Option<LaserTrackOutcome>,
        loss: Option<String>,
    ) -> SeamUpdate {
        self.seq += 1;
        let mut update = SeamUpdate::new(ObservationEnvelope {
            seq: self.seq,
            camera_id: CameraId::EyeInHand,
            capture_time_s,
            arrival_time_s: capture_time_s,
            frame_id: "world".to_owned(),
            assumed_world_se3_camera_at_capture: world_se3_camera,
            quality: 0.0,
            status: ObservationStatus::Lost,
            timings: ObservationTimings::default(),
            payload: None,
        });
        update.track = self.track.unwrap_or_default();
        update.calibration_fault.clone_from(&self.fault);
        update.loss = loss;
        if let Some(found) = found {
            update.observation.status = found.status;
            update.observation.quality = found.quality;
            update.observation.payload = found.observation;
            update.overlay = found.overlay;
            update.grazing_rejected = found.grazing_rejected;
        }
        update
    }

    /// Compare the line that the wrist measured for `update` with `image`, the one of the overhead camera
    /// of the same time: `capture_time_s` may differ by [`MAX_OVERHEAD_GAP_S`]. The result goes into
    /// `update`, so call this before the update goes to the guide. An update without a seam has nothing
    /// to compare, and stays as it is.
    ///
    /// The check sees a wrong calibration of the wrist sensor, of the laser plane, of the robot or of the
    /// overhead camera only as far as it moves the line across itself in the overhead image, and it cannot
    /// tell which of them is wrong.
    ///
    /// # Errors
    /// [`RuntimeError::InvalidSetting`] if the perceiver has no limits for this check.
    /// [`RuntimeError::Frame`] for an overhead image that is not newer than the last one, of another time
    /// than the update, or of a wrong size. Nothing changes then. [`RuntimeError::Perception`] if the
    /// check cannot run with the calibration.
    pub fn check_overhead(
        &mut self,
        update: &mut SeamUpdate,
        capture_time_s: f64,
        image: &Image<u8>,
    ) -> Result<()> {
        let Some(limits) = self.cfg.overhead_check else {
            return Err(RuntimeError::InvalidSetting(
                "the perceiver was made without limits for the overhead check".to_owned(),
            ));
        };
        check_stamp(capture_time_s)?;
        check_newer(capture_time_s, self.last_overhead_s)?;
        let gap_s = (capture_time_s - update.observation.capture_time_s).abs();
        // `>` alone would accept a gap that is not a number.
        if gap_s.is_nan() || gap_s > MAX_OVERHEAD_GAP_S + TIME_EPS_S {
            return Err(RuntimeError::Frame(format!(
                "the overhead image was taken {:.1} ms apart from the laser line (limit {:.1} ms)",
                gap_s * 1000.0,
                MAX_OVERHEAD_GAP_S * 1000.0
            )));
        }
        check_images(&[(image, self.assumed.external_camera()?)], &[])?;
        let Some(seam) = &update.observation.payload else {
            return Ok(());
        };
        let reading = check_overhead_stripe_consistency(
            image,
            &self.assumed,
            &seam.profile_points_world_m,
            limits.max_residual_px,
        )?;
        self.last_overhead_s = Some(capture_time_s);
        // Too little of the line in view is no evidence, neither for a fault nor against it.
        if reading.fault {
            self.bad_overhead_images += 1;
            if self.bad_overhead_images >= limits.fault_images {
                self.fault = Some(format!(
                    "cross-sensor stripe residual {:.2} px > {:.2} px",
                    reading.residual_px, limits.max_residual_px
                ));
            }
        } else if reading.evaluated {
            self.bad_overhead_images = 0;
            self.fault = None;
        }
        update.overhead = Some(reading);
        update.calibration_fault.clone_from(&self.fault);
        Ok(())
    }

    /// Forget the seam that was followed, the count of the overhead check, and which time stamps came.
    /// The next exposure begins a new track, of which the guide hears through [`SeamUpdate::track`].
    ///
    /// Call it when the part or the arm was moved without the guide, and together with
    /// [`SeamGuide::restart`](crate::SeamGuide::restart). Otherwise the direction of the seam is taken
    /// from points on both sides of the jump.
    pub fn restart(&mut self) {
        self.tracker.reset_history();
        self.track = self.track.map(|track| track.wrapping_add(1));
        self.last_s = None;
        self.last_overhead_s = None;
        self.bad_overhead_images = 0;
        self.fault = None;
    }
}

impl SeamPerceptionConfig {
    /// Whether every setting is in its range.
    fn check(&self) -> Result<()> {
        let refuse = |why: String| Err(RuntimeError::InvalidSetting(why));
        let positive = |v: f64| v.is_finite() && v > 0.0;
        if let StripeSensor::Profile { point_sigma_mm } = self.sensor
            && !positive(point_sigma_mm)
        {
            return refuse(format!(
                "a point of a profile cannot have an uncertainty of {point_sigma_mm} mm"
            ));
        }
        check_seam_tracker(&self.tracker)?;
        if let Some(limits) = self.overhead_check
            && (!positive(limits.max_residual_px) || limits.fault_images == 0)
        {
            return refuse(format!(
                "the overhead check needs a limit above 0 px and at least one image, not {} px and {}",
                limits.max_residual_px, limits.fault_images
            ));
        }
        Ok(())
    }
}

fn wrong_sensor() -> RuntimeError {
    RuntimeError::Frame(
        "an image for a profile sensor, or points for a camera: not the sensor that the perceiver \
         was made for"
            .to_owned(),
    )
}

/// Refuse a time stamp that is not after `last_s`: an exposure counts once, and in its order.
fn check_newer(capture_time_s: f64, last_s: Option<f64>) -> Result<()> {
    match last_s.filter(|&last_s| capture_time_s <= last_s) {
        None => Ok(()),
        Some(last_s) => Err(RuntimeError::Frame(format!(
            "its exposure is not newer than the last one ({capture_time_s} s, {last_s} s)"
        ))),
    }
}

/// Refuse points of a profile sensor that cannot be a laser line in front of it.
fn check_points(points_m: &[[f64; 3]]) -> Result<()> {
    let refuse = |why: String| Err(RuntimeError::Frame(why));
    for &[x, y, z] in points_m {
        if ![x, y, z].iter().all(|v| v.is_finite()) {
            return refuse("a point of the line is not finite".to_owned());
        }
        if z <= 0.0 {
            return refuse(format!(
                "a point of the line is not in front of the sensor (z = {z} m)"
            ));
        }
        let distance_m = Vector3::new(x, y, z).norm();
        if distance_m > MAX_POINT_DISTANCE_M {
            return refuse(format!(
                "a point of the line is {distance_m:.1} m away (limit {MAX_POINT_DISTANCE_M} m); the \
                 points have to be in metres"
            ));
        }
    }
    // A step in height or an undercut may turn the line back for a few points. If a quarter of all
    // steps go back, the points are mixed up.
    let n = points_m.len();
    let fifth = n / 5;
    if fifth == 0 {
        return Ok(());
    }
    let sum = |points: &[[f64; 3]]| {
        points
            .iter()
            .map(|p| Vector3::from(*p))
            .sum::<Vector3<f64>>()
    };
    let along = sum(&points_m[n - fifth..]) - sum(&points_m[..fifth]);
    let steps = points_m.windows(2);
    let goes_back = |w: &&[[f64; 3]]| (Vector3::from(w[1]) - Vector3::from(w[0])).dot(&along) < 0.0;
    if 4 * steps.filter(goes_back).count() > n {
        return refuse("the points are not in order along the line".to_owned());
    }
    Ok(())
}
