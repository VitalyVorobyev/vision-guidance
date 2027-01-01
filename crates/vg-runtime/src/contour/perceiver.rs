//! Images of the wrist camera in, observations of the edge out.

use nalgebra::{Isometry3, Point3};
use vg_control::{GuidedPoint, MAX_CAPTURE_LEAD_S};
use vg_core::frames::{m_to_mm, mm_to_m};
use vg_core::{
    AssumedCalibration, CameraId, LocalEdgeObservation, ObservationEnvelope, ObservationStatus,
    ObservationTimings,
};
use vg_perception::{
    GlobalContourModel, GlobalPoseProposal, GlobalVerifyOutcome, LocalTrackOutcome,
    LocalTrackerConfig, PerceptionError, ReacquireConfig, StereoEdgeConfig, StereoEdgeTracker,
    build_global_contour_model, find_global_proposal, shift_curve_table_mm,
    track_hierarchical_edge, verify_global_proposal,
};
use vision_metrology::curve::Curve;
use vision_metrology::{Image, Point2f};

use super::update::{ContourNotice, ContourUpdate};
use crate::error::{Result, RuntimeError};
use crate::robot::TIME_EPS_S;

/// Share of a measured offset by which the stored contour follows a part that moves.
const ANCHOR_GAIN: f32 = 0.6;
/// Offsets of the edge from the stored contour that move it (mm): below is noise, above is another
/// edge.
const ANCHOR_RANGE_MM: std::ops::Range<f32> = 0.25..12.0;
/// An accepted proposal replaces the contour of a tracker that sees the edge only if it is further
/// away than this (mm).
const MIN_RELOCALIZATION_MM: f64 = 2.5;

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
        /// [`ContourGuide::stereo_poses_at`](crate::ContourGuide::stereo_poses_at).
        world_se3_eyes: [Isometry3<f64>; 2],
    },
}

/// One exposure: when, from where, and what was seen.
#[derive(Clone, Copy, Debug)]
pub struct ContourFrame<'a> {
    /// Middle of the exposure on the clock of the robot states (s).
    pub capture_time_s: f64,
    /// Pose of the wrist camera in the world at that time, from
    /// [`ContourGuide::camera_pose_at`](crate::ContourGuide::camera_pose_at).
    pub world_se3_camera: Isometry3<f64>,
    /// What the camera or the pair saw.
    pub images: WristImages<'a>,
}

/// Which camera or cameras look for the edge.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum WristEyes {
    /// The wrist camera. The edge is taken to lie on the plane of the work of the calibration.
    One,
    /// The wrist stereo pair, which measures the plane of the edge as well.
    Pair {
        /// The plane of the contour at the start, from a [`FoundContour`](crate::FoundContour).
        world_se3_plane: Isometry3<f64>,
    },
}

/// Limits for a proposal of the fixed camera. A proposal lies on the plane of the work, so with
/// [`WristEyes::Pair`] use it only for a part whose outline is on that plane.
#[derive(Clone, Copy, Debug)]
pub struct ProposalCheck {
    /// Time between two images of the wrist camera (s). The newest one may be older than the
    /// proposal by this much.
    pub frame_period_s: f64,
    /// Largest age of the wrist image in which a proposal is checked (s).
    pub max_frame_age_s: f64,
    /// What the edge in the wrist image must look like.
    pub gate: ReacquireConfig,
}

/// Settings of a [`ContourPerceiver`].
#[derive(Clone, Copy, Debug)]
pub struct ContourPerceptionConfig {
    /// What looks for the edge.
    pub eyes: WristEyes,
    /// What is brought over the edge, as for the guide. With a tool, the point of the edge nearest to
    /// its tip is measured.
    pub point: GuidedPoint,
    /// The stored contour follows a part that moves slowly. Set it when the guide predicts the motion
    /// of the part ([`use_delay_filter`](vg_control::ContourControlConfig::use_delay_filter)).
    pub follow_part: bool,
    /// The search for the edge in one image.
    pub tracker: LocalTrackerConfig,
    /// Limits for proposals of a fixed camera; `None` if there are none.
    pub proposals: Option<ProposalCheck>,
}

/// The image in which a proposal is checked.
#[derive(Clone, Debug)]
struct LiveFrame {
    capture_time_s: f64,
    image: Image<u8>,
    /// Wrist camera at the exposure.
    world_se3_camera: Isometry3<f64>,
    /// The camera that took `image`: the wrist camera or the left eye.
    world_se3_image: Isometry3<f64>,
}

/// What came of a proposal of the fixed camera.
#[derive(Clone, Debug)]
#[non_exhaustive]
pub enum ProposalOutcome {
    /// The wrist image shows the edge there, and the perceiver continues from it. Hand the update to
    /// the guide.
    Accepted(Box<ContourUpdate>),
    /// The wrist image shows the edge there, but the tracker follows it already.
    Known,
    /// The wrist image does not show the edge there.
    Rejected {
        /// Which limit was not met.
        reason: String,
    },
    /// There is no wrist image that is recent enough to check it. Nothing changed.
    NotChecked,
}

/// Looks for the contour in the images of the fixed camera, also where the wrist camera does not see
/// it. It is separate from [`ContourPerceiver`] because a search is slow: it can run on a thread of its
/// own. It changes nothing between two calls.
#[derive(Clone, Debug)]
pub struct ContourSearch {
    assumed: AssumedCalibration,
    world_se3_camera: Isometry3<f64>,
    model: GlobalContourModel,
    gate: ReacquireConfig,
}

impl ContourSearch {
    /// Learn what the part looks like: `image` is the one of the fixed camera in which `prior`, on the
    /// plane of the work (mm), was found.
    ///
    /// # Errors
    /// [`RuntimeError::MissingRole`] without a fixed camera or the plane of the work, and
    /// [`RuntimeError::Perception`] if the image gives no model.
    pub fn new(
        assumed: AssumedCalibration,
        image: &Image<u8>,
        prior: &Curve,
        gate: ReacquireConfig,
    ) -> Result<Self> {
        let world_se3_camera = assumed.external_camera()?.parent_se3_camera;
        assumed.world_se3_table()?;
        let model = build_global_contour_model(image, prior, &assumed, &world_se3_camera)?;
        Ok(Self {
            assumed,
            world_se3_camera,
            model,
            gate,
        })
    }

    /// Look for the part in `image`. Keep the time stamp of the image for
    /// [`ContourPerceiver::check_proposal`]. `None` if the part is not found there.
    ///
    /// # Errors
    /// [`RuntimeError::Perception`] if the search cannot run with its settings, whatever the image
    /// shows.
    pub fn find(&self, image: &Image<u8>) -> Result<Option<GlobalPoseProposal>> {
        match find_global_proposal(
            image,
            &self.model,
            &self.assumed,
            &self.world_se3_camera,
            &self.gate,
        ) {
            Err(why) if why.is_wrong_setup() => Err(why.into()),
            found => Ok(found.ok().flatten()),
        }
    }
}

/// Measures the edge in the images of the wrist. It owns what has to be known between two images: the
/// stored contour and the place on it, the last image with the edge, and the state of the stereo pair.
///
/// It can run on another thread than the guide. One image takes a few milliseconds, more with a pair.
///
/// Keep it when the guide is restarted. A new one can take its place at any time, also behind a running
/// guide, which starts its filter afresh then ([`ContourUpdate::track`]). The new one begins at the first
/// point of the contour that it gets, so the camera has to see that point.
#[derive(Clone, Debug)]
pub struct ContourPerceiver {
    cfg: ContourPerceptionConfig,
    assumed: AssumedCalibration,
    /// The calibration with the camera that takes the image for the check of a proposal.
    check_calibration: AssumedCalibration,
    prior: Curve,
    place_mm: f64,
    /// Plane of `prior`.
    world_se3_plane: Isometry3<f64>,
    stereo: Option<StereoEdgeTracker>,
    /// The last image in which the edge was measured. A shift of the image since then is a shift of the
    /// part since `prior` was right, which no later image can show.
    last_with_edge: Option<Image<u8>>,
    live: Option<LiveFrame>,
    edge_seen: bool,
    seq: u64,
    /// [`ContourUpdate::track`]; `None` before the first image.
    track: Option<u64>,
}

impl ContourPerceiver {
    /// A perceiver that looks for `contour_mm`, the outline of a part, and begins at its first point.
    ///
    /// # Errors
    /// [`RuntimeError::MissingRole`] without the camera or the pair that `cfg` names, without the plane
    /// of the work, and without the wrist camera, whose pose goes with every frame.
    pub fn new(
        assumed: AssumedCalibration,
        contour_mm: Curve,
        cfg: ContourPerceptionConfig,
    ) -> Result<Self> {
        assumed.wrist_camera()?;
        let world_se3_table = *assumed.world_se3_table()?;
        let (stereo, world_se3_plane, check_calibration) = match cfg.eyes {
            WristEyes::One => (None, world_se3_table, assumed.clone()),
            WristEyes::Pair { world_se3_plane } => {
                let left = assumed.wrist_stereo()?.left.clone();
                let tracker = StereoEdgeTracker::new(
                    StereoEdgeConfig {
                        local: cfg.tracker,
                        pixel_sigma_px: assumed.inner().uncertainty.pixel_noise_floor_px,
                        ..StereoEdgeConfig::default()
                    },
                    Some(world_se3_plane),
                );
                let mut of_left_eye = assumed.inner().clone();
                of_left_eye.wrist_camera = Some(left);
                let check = AssumedCalibration::new(of_left_eye);
                (Some(tracker), world_se3_plane, check)
            }
        };
        Ok(Self {
            cfg,
            assumed,
            check_calibration,
            prior: contour_mm,
            place_mm: 0.0,
            world_se3_plane,
            stereo,
            last_with_edge: None,
            live: None,
            edge_seen: true,
            seq: 0,
            track: None,
        })
    }

    /// The stored contour (mm), on the plane of the work or on the plane that the pair measures.
    #[must_use]
    pub const fn contour_mm(&self) -> &Curve {
        &self.prior
    }

    /// Place on the stored contour where the edge was measured last: the length from its first point
    /// (mm).
    #[must_use]
    pub const fn place_mm(&self) -> f64 {
        self.place_mm
    }

    /// Measure the edge in `frame`. An image that shows no usable edge gives an update with the status
    /// `Lost`, `OutOfView` or `Ambiguous`, not an error.
    ///
    /// # Errors
    /// [`RuntimeError::Frame`] for the images of other cameras than the perceiver was made for, a wrong
    /// size, and a time or a pose that is not finite. Nothing changes then.
    /// [`RuntimeError::Perception`] if the measurement cannot run with the calibration or the settings,
    /// whatever the image shows.
    pub fn perceive(&mut self, frame: &ContourFrame<'_>) -> Result<ContourUpdate> {
        self.check(frame)?;
        self.track.get_or_insert(frame.capture_time_s.to_bits());
        let near = self
            .cfg
            .point
            .tip_seen_from(&frame.world_se3_camera, &self.assumed)?;
        let measured = match frame.images {
            WristImages::One(image) => self.perceive_one(frame, image, near.as_ref()),
            WristImages::Pair {
                left,
                right,
                world_se3_eyes,
            } => self.perceive_pair(frame, [left, right], &world_se3_eyes, near.as_ref()),
        };
        match measured {
            Err(RuntimeError::Perception(why)) if !why.is_wrong_setup() => {
                self.edge_seen = false;
                let status = match why {
                    PerceptionError::OutOfView(_) => ObservationStatus::OutOfView,
                    _ => ObservationStatus::Lost,
                };
                let (t_s, pose) = (frame.capture_time_s, frame.world_se3_camera);
                let nothing = self.observation(t_s, pose, (status, 0.0, None));
                let mut update = self.update_of(nothing);
                update.loss = Some(why.to_string());
                Ok(update)
            }
            measured => measured,
        }
    }

    fn check(&self, frame: &ContourFrame<'_>) -> Result<()> {
        let refuse = |why: String| Err(RuntimeError::Frame(why));
        if !frame.capture_time_s.is_finite() {
            return refuse(format!("its time stamp is {}", frame.capture_time_s));
        }
        let mut poses = vec![&frame.world_se3_camera];
        let images = match (&frame.images, self.cfg.eyes) {
            (WristImages::One(image), WristEyes::One) => {
                vec![(*image, self.assumed.wrist_camera()?)]
            }
            (
                WristImages::Pair {
                    left,
                    right,
                    world_se3_eyes,
                },
                WristEyes::Pair { .. },
            ) => {
                let rig = self.assumed.wrist_stereo()?;
                poses.extend(world_se3_eyes);
                vec![(*left, &rig.left), (*right, &rig.right)]
            }
            (WristImages::One(_), WristEyes::Pair { .. }) => {
                return refuse("one image, and the perceiver was made for a pair".to_owned());
            }
            (WristImages::Pair { .. }, WristEyes::One) => {
                return refuse("a pair, and the perceiver was made for one camera".to_owned());
            }
        };
        for (image, camera) in images {
            let [w, h] = camera.resolution;
            if [image.width(), image.height()] != [w as usize, h as usize] {
                return refuse(format!(
                    "{} x {} px, and the calibration is for {w} x {h} px",
                    image.width(),
                    image.height()
                ));
            }
        }
        let finite = |pose: &Isometry3<f64>| pose.to_matrix().iter().all(|v| v.is_finite());
        if !poses.into_iter().all(finite) {
            return refuse("a camera pose is not finite".to_owned());
        }
        Ok(())
    }

    fn perceive_one(
        &mut self,
        frame: &ContourFrame<'_>,
        image: &Image<u8>,
        near: Option<&Point3<f64>>,
    ) -> Result<ContourUpdate> {
        self.keep_live(frame, image, frame.world_se3_camera);
        let mut notices = Vec::new();
        let found = track_hierarchical_edge(
            image,
            self.last_with_edge.as_ref(),
            &self.assumed,
            &frame.world_se3_camera,
            &self.prior,
            self.place_mm,
            near,
            &self.cfg.tracker,
        )?;
        if found.tier2_recovered {
            if let Some(shifted) = found.shifted_prior_table_mm {
                self.prior = shifted;
            }
            notices.push(ContourNotice::FoundAgain);
        }
        let tracked = found.track;
        if tracked.status.is_usable() {
            self.last_with_edge = Some(image.clone());
        }
        self.place_mm = tracked.updated_s_mm;
        self.edge_seen = tracked.status.is_usable();
        let edge = self.expected_edge(near)?;
        self.follow_part(tracked.observation.as_ref());
        let mut update = self.update(frame.capture_time_s, frame.world_se3_camera, tracked);
        update.notices = notices;
        if let Some(edge) = edge {
            let camera = self.assumed.wrist_camera()?;
            update = update.expecting(&edge, &[(camera, frame.world_se3_camera)]);
        }
        Ok(update)
    }

    fn perceive_pair(
        &mut self,
        frame: &ContourFrame<'_>,
        [left, right]: [&Image<u8>; 2],
        world_se3_eyes: &[Isometry3<f64>; 2],
        near: Option<&Point3<f64>>,
    ) -> Result<ContourUpdate> {
        self.keep_live(frame, left, world_se3_eyes[0]);
        let rig = self.assumed.wrist_stereo()?;
        let Some(tracker) = self.stereo.as_mut() else {
            return Err(RuntimeError::Frame(
                "the perceiver was made for one camera".to_owned(),
            ));
        };
        let tracked = tracker.track(
            left,
            right,
            rig,
            &world_se3_eyes[0],
            &self.world_se3_plane,
            &self.prior,
            self.place_mm,
            near,
            &self.assumed.inner().uncertainty,
        )?;
        if let Some(plane) = tracker.last_plane_world() {
            self.world_se3_plane = *plane;
        }
        self.place_mm = tracked.updated_s_mm;
        let mut notices = Vec::new();
        if let Some(why) = tracked.ambiguity {
            let why = why.to_owned();
            notices.push(ContourNotice::Ambiguity { why });
        }
        let stereo = tracked.diagnostics;
        let limit_px = tracker.pitch_monitor().limit_px();
        let mut tracked = LocalTrackOutcome {
            status: tracked.status,
            quality: tracked.quality,
            observation: tracked.observation,
            updated_s_mm: tracked.updated_s_mm,
            overlay: tracked.overlay_left,
        };
        let mut edge = None;
        if stereo.pitch_fault {
            self.edge_seen = false;
            notices.push(ContourNotice::CalibrationFault {
                detail: format!(
                    "stereo pitch check: the eyes' edges differ by {:.2} px as after a pitch error \
                     between the two cameras, limit {limit_px:.2} px",
                    stereo.pitch_residual_px.unwrap_or(f64::NAN),
                ),
                limit_px,
            });
            tracked.status = ObservationStatus::Lost;
            tracked.quality = 0.0;
            tracked.observation = None;
        } else {
            self.edge_seen = tracked.status.is_usable();
            edge = self.expected_edge(near)?;
            self.follow_part(tracked.observation.as_ref());
        }
        let mut update = self.update(frame.capture_time_s, frame.world_se3_camera, tracked);
        update.notices = notices;
        update.stereo = Some(stereo);
        if let Some(edge) = edge {
            let rig = self.assumed.wrist_stereo()?;
            let [left, right] = *world_se3_eyes;
            update = update.expecting(&edge, &[(&rig.left, left), (&rig.right, right)]);
        }
        Ok(update)
    }

    /// Keep the image for the check of a proposal, whether it shows the edge or not.
    fn keep_live(
        &mut self,
        frame: &ContourFrame<'_>,
        image: &Image<u8>,
        world_se3_image: Isometry3<f64>,
    ) {
        if self.cfg.proposals.is_some() {
            self.live = Some(LiveFrame {
                capture_time_s: frame.capture_time_s,
                image: image.clone(),
                world_se3_camera: frame.world_se3_camera,
                world_se3_image,
            });
        }
    }

    /// The point of the stored contour nearest to the tip (world, m), if the edge is not seen.
    fn expected_edge(&self, near: Option<&Point3<f64>>) -> Result<Option<Point3<f64>>> {
        let Some(near) = near.filter(|_| !self.edge_seen) else {
            return Ok(None);
        };
        let tip = self.world_se3_plane.inverse() * near;
        let tip_mm = Point2f::new(m_to_mm(tip.x) as f32, m_to_mm(tip.y) as f32);
        let edge = self
            .prior
            .nearest(tip_mm, 2.0)
            .map_err(PerceptionError::from)?
            .point;
        let [x, y] = [edge.x, edge.y].map(|mm| mm_to_m(f64::from(mm)));
        Ok(Some(self.world_se3_plane * Point3::new(x, y, 0.0)))
    }

    /// Move the stored contour slowly after a part that moves.
    fn follow_part(&mut self, edge: Option<&LocalEdgeObservation>) {
        if let Some(edge) = edge.filter(|_| self.cfg.follow_part && self.edge_seen)
            && let Some(stored) = self.prior.at(self.place_mm as f32)
        {
            let seen = self.world_se3_plane.inverse() * Point3::from(edge.edge_point_world_m);
            let seen_mm = [m_to_mm(seen.x) as f32, m_to_mm(seen.y) as f32];
            let off_mm = (seen_mm[0] - stored.point.x) * stored.normal.x
                + (seen_mm[1] - stored.point.y) * stored.normal.y;
            if off_mm.abs() > ANCHOR_RANGE_MM.start && off_mm.abs() < ANCHOR_RANGE_MM.end {
                let shift = [
                    ANCHOR_GAIN * off_mm * stored.normal.x,
                    ANCHOR_GAIN * off_mm * stored.normal.y,
                ];
                if let Ok(shifted) = shift_curve_table_mm(&self.prior, shift) {
                    self.prior = shifted;
                }
            }
        }
    }

    /// An update with the next number for what was `tracked` at `capture_time_s`.
    fn update(
        &mut self,
        capture_time_s: f64,
        world_se3_camera: Isometry3<f64>,
        tracked: LocalTrackOutcome,
    ) -> ContourUpdate {
        let LocalTrackOutcome {
            status,
            quality,
            observation,
            overlay,
            ..
        } = tracked;
        let seen = (status, quality, observation);
        let observation = self.observation(capture_time_s, world_se3_camera, seen);
        let mut update = self.update_of(observation);
        update.overlay = Some(overlay);
        update
    }

    /// An update of the present track.
    fn update_of(&self, observation: ObservationEnvelope<LocalEdgeObservation>) -> ContourUpdate {
        let mut update = ContourUpdate::new(observation);
        update.track = self.track.unwrap_or_default();
        update
    }

    /// The observation with the next number: status, quality and the measured edge.
    fn observation(
        &mut self,
        capture_time_s: f64,
        world_se3_camera: Isometry3<f64>,
        (status, quality, payload): (ObservationStatus, f64, Option<LocalEdgeObservation>),
    ) -> ObservationEnvelope<LocalEdgeObservation> {
        self.seq += 1;
        ObservationEnvelope {
            seq: self.seq,
            camera_id: CameraId::EyeInHand,
            capture_time_s,
            arrival_time_s: capture_time_s,
            frame_id: "world".to_owned(),
            assumed_world_se3_camera_at_capture: world_se3_camera,
            quality,
            status,
            timings: ObservationTimings::default(),
            payload,
        }
    }

    /// Check a proposal of the fixed camera in the newest wrist image, at `t_now_s`. `proposed_at_s` is
    /// the time stamp of the image of the fixed camera. Only if the wrist image shows the edge there
    /// does the perceiver believe it.
    ///
    /// # Errors
    /// [`RuntimeError::InvalidSetting`] if the perceiver has no limits for proposals, and
    /// [`RuntimeError::Perception`] if the check cannot run with the calibration or the settings.
    pub fn check_proposal(
        &mut self,
        t_now_s: f64,
        proposed_at_s: f64,
        proposal: &GlobalPoseProposal,
    ) -> Result<ProposalOutcome> {
        let Some(limits) = self.cfg.proposals else {
            return Err(RuntimeError::InvalidSetting(
                "the perceiver was made without limits for proposals".to_owned(),
            ));
        };
        let checkable = |live: &&LiveFrame| {
            let age_s = t_now_s - live.capture_time_s;
            live.capture_time_s >= proposed_at_s - limits.frame_period_s
                && age_s <= limits.max_frame_age_s + TIME_EPS_S
                && -age_s <= MAX_CAPTURE_LEAD_S + TIME_EPS_S
        };
        let Some(live) = self.live.as_ref().filter(checkable) else {
            return Ok(ProposalOutcome::NotChecked);
        };
        let near = self
            .cfg
            .point
            .tip_seen_from(&live.world_se3_camera, &self.assumed)?;
        let verdict = verify_global_proposal(
            &live.image,
            &self.check_calibration,
            &live.world_se3_image,
            proposal,
            near.as_ref(),
            &limits.gate,
        );
        let (contour, track) = match verdict {
            Ok(GlobalVerifyOutcome::Accepted {
                updated_prior_table_mm,
                track,
            }) => (updated_prior_table_mm, *track),
            Ok(GlobalVerifyOutcome::Rejected { reason }) => {
                return Ok(ProposalOutcome::Rejected { reason });
            }
            Err(why) if why.is_wrong_setup() => return Err(why.into()),
            Err(why) => {
                let reason = why.to_string();
                return Ok(ProposalOutcome::Rejected { reason });
            }
        };
        let first_points = self.prior.points().first().zip(contour.points().first());
        let shift_mm = first_points.map_or_else(
            || proposal.shift_table_mm[0].hypot(proposal.shift_table_mm[1]),
            |(a, b)| f64::from((b.x - a.x).hypot(b.y - a.y)),
        );
        if self.edge_seen && shift_mm <= MIN_RELOCALIZATION_MM {
            return Ok(ProposalOutcome::Known);
        }
        let (capture_time_s, world_se3_camera) = (live.capture_time_s, live.world_se3_camera);
        // The image that fits to the new contour. An older one would show the shift a second time.
        self.last_with_edge = Some(live.image.clone());
        self.prior = contour;
        self.place_mm = track.updated_s_mm;
        self.edge_seen = true;
        self.track = self.track.map(|track| track.wrapping_add(1));
        let mut update = self.update(capture_time_s, world_se3_camera, track);
        update.notices.push(ContourNotice::Relocalized {
            score: f64::from(proposal.score),
            shift_mm,
        });
        Ok(ProposalOutcome::Accepted(Box::new(update)))
    }
}
