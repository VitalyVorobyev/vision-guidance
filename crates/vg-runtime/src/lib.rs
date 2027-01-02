//! The online part of guidance: images, time stamps and robot states go in, commands come out.
//!
//! The crate does no input or output. It opens no device and no file, starts no thread, reads no clock
//! and draws no random number. The program that owns the camera and the robot is the host: it passes
//! everything as an argument. The simulator and the replay of recorded images are hosts of the same
//! objects, and the same calls with the same arguments give the same commands, bit for bit.
//!
//! A task has two objects that share nothing, so the host can run them on two threads:
//!
//! - the perceiver turns an image and the pose of its camera into an observation. Call it once for each
//!   image;
//! - the guide turns robot states and observations into commands. Call it at the rate of the robot. It
//!   never waits for an image.
//!
//! | Task | Perceiver | Guide |
//! |---|---|---|
//! | Follow the edge of a flat part | [`ContourPerceiver`] | [`ContourGuide`] |
//! | Bring the wrist camera to a pose over a part | [`PoseReachPerceiver`] | [`PoseReachGuide`] |
//! | Follow a seam in space with a laser line | [`SeamPerceiver`] | [`SeamGuide`] |
//! | Follow a part in space, or bring a tool to a part that a fixed camera sees | [`PartFollowPerceiver`] | [`PartFollowGuide`] |
//!
//! All times are seconds on one clock, the one of the robot states. The host maps the clock of the
//! camera to it.
//!
//! # A host
//!
//! An image takes longer to measure than a command is valid, so the perceiver has a thread of its own.
//! The thread of the robot passes the image and the pose in and takes the update out. `Machine` stands
//! for the devices of the host; the crate knows no such trait.
//!
//! ```no_run
//! use std::sync::mpsc::{channel, sync_channel};
//!
//! use etendue_kinematics::RobotModel;
//! use vg_control::{ContourControlConfig, GuidedPoint};
//! use vg_core::AssumedCalibration;
//! use vg_perception::LocalTrackerConfig;
//! use vg_runtime::{
//!     ContourFrame, ContourGuide, ContourPerceiver, ContourPerceptionConfig, GuideCommand,
//!     PlannedPath, RobotState, RuntimeError, WristEyes, WristImages, find_contour,
//! };
//! use vision_metrology::Image;
//!
//! trait Machine {
//!     fn now_s(&self) -> f64;
//!     /// Waits for the next period of the robot, and gives its state.
//!     fn next_state(&mut self) -> RobotState;
//!     /// A new image of the wrist camera with the time of its exposure, if there is one.
//!     fn wrist_image(&mut self) -> Option<(f64, Image<u8>)>;
//!     fn overhead_image(&mut self) -> Image<u8>;
//!     /// Brings the camera over the first point of the path.
//!     fn move_to_start(&mut self, path: &PlannedPath);
//!     /// Sends joint velocities. The machine stops when `valid_until_s` has passed.
//!     fn send(&mut self, command: &GuideCommand);
//!     fn report(&mut self, problem: &str);
//! }
//!
//! fn follow_contour(
//!     machine: &mut impl Machine,
//!     robot: RobotModel,
//!     assumed: AssumedCalibration,
//! ) -> vg_runtime::Result<()> {
//!     let point = GuidedPoint::Camera { standoff_m: 0.35 };
//!     let control = ContourControlConfig::default();
//!
//!     // Before the motion: where is the part?
//!     let found = find_contour(&machine.overhead_image(), &assumed, None, 0.0)?;
//!     let plane = &found.world_se3_plane;
//!     let path = PlannedPath::along_contour(&found.outline_mm, plane, point.height_m())?;
//!     machine.move_to_start(&path);
//!
//!     let perception = ContourPerceptionConfig {
//!         eyes: WristEyes::One,
//!         point,
//!         follow_part: control.use_delay_filter,
//!         tracker: LocalTrackerConfig::default(),
//!         proposals: None,
//!     };
//!     let mut perceiver = ContourPerceiver::new(assumed.clone(), found.outline_mm, perception)?;
//!     // A command holds for 20 ms: five periods of a robot that takes one every 4 ms.
//!     let mut guide = ContourGuide::new(robot, assumed, point, control, 0.02)?;
//!
//!     std::thread::scope(|scope| {
//!         // No image waits in the channel: it would be old when its turn comes. The perceiver gets the
//!         // next one that is taken after it is ready. The channels are made in the scope, so that they
//!         // close and the thread ends when the loop ends with an error.
//!         let (frames, next_frame) = sync_channel(0);
//!         let (updates, new_updates) = channel();
//!         scope.spawn(move || {
//!             for (capture_time_s, world_se3_camera, image) in next_frame {
//!                 let images = WristImages::One(&image);
//!                 let frame = ContourFrame { capture_time_s, world_se3_camera, images };
//!                 if updates.send(perceiver.perceive(&frame)).is_err() {
//!                     break;
//!                 }
//!             }
//!         });
//!         let mut waiting = None;
//!         loop {
//!             match guide.push_robot_state(machine.next_state()) {
//!                 Err(why @ RuntimeError::Overtaken(_)) => machine.report(&why.to_string()),
//!                 // A wrong robot or a fault of the clock ends the loop.
//!                 result => result?,
//!             }
//!             for update in new_updates.try_iter() {
//!                 guide.push_update(machine.now_s(), update?)?;
//!             }
//!             if let Some((stamp_s, image)) = waiting.take().or_else(|| machine.wrist_image()) {
//!                 match guide.camera_pose_at(stamp_s) {
//!                     // The next robot state tells better where the arm was.
//!                     Ok(pose) if pose.extrapolated_s > 0.0 => waiting = Some((stamp_s, image)),
//!                     Ok(pose) => drop(frames.try_send((stamp_s, pose.value, image))),
//!                     Err(why) => machine.report(&why.to_string()),
//!                 }
//!             }
//!             machine.send(&guide.command(machine.now_s())?);
//!         }
//!     })
//! }
//! ```
//!
//! An error of [`ContourGuide::command`] is not a command and does not extend the last one. The `?`
//! ends this loop, and the machine must then stop by itself when `valid_until_s` has passed. A host may
//! also go on and ask again in the next period. If the errors last for `max_dropout_s`, the next
//! command is a stop.
//!
//! The loop has no end. A guide follows the edge as long as it is asked and does not know where the
//! path ends, so the host decides when to stop asking. It can compare [`ContourPerceiver::place_mm`]
//! with the length of an open contour, or the camera's pose with the last point of the [`PlannedPath`].
//!
//! # Pose reach
//!
//! The loop is the same with [`PoseReachGuide`], and it has an end: [`PoseReachGuide::goal_reached`] says
//! when the guide itself takes the goal as reached. That is another thing than a hold, in which the
//! guide does not know. A program that finds the points of the part itself, for example the corners of
//! printed markers, needs no perceiver:
//!
//! ```no_run
//! # use vg_runtime::{GuideCommand, PoseReachGuide, PoseReachUpdate, Reached};
//! /// `corners` are points of the part (m, in its frame) with their pixels in the image of `stamp_s`.
//! fn period(
//!     guide: &mut PoseReachGuide,
//!     now_s: f64,
//!     stamp_s: f64,
//!     corners: (Vec<[f64; 3]>, Vec<[f64; 2]>),
//! ) -> vg_runtime::Result<(GuideCommand, Option<Reached>)> {
//!     let camera = guide.camera_pose_at(stamp_s)?.value;
//!     let (points_m, pixels) = corners;
//!     let update = PoseReachUpdate::measured(stamp_s, camera, points_m, pixels);
//!     guide.push_update(now_s, update)?;
//!     Ok((guide.command(now_s)?, guide.goal_reached()))
//! }
//! ```
//!
//! # Seam
//!
//! The loop is the same with [`SeamPerceiver`] and [`SeamGuide`]. [`find_seam`] gives the start from an
//! image of a fixed camera; a drawing can give it too. A sensor that delivers finished profiles takes the
//! place of the camera ([`StripeSensor::Profile`] says in which frame its points have to be):
//!
//! ```no_run
//! # use vg_runtime::{GuideCommand, SeamFrame, SeamGuide, SeamPerceiver, Stripe};
//! /// `points_m` is the newest profile, taken at `stamp_s`, in the frame of the sensor (m).
//! fn period(
//!     perceiver: &mut SeamPerceiver,
//!     guide: &mut SeamGuide,
//!     now_s: f64,
//!     stamp_s: f64,
//!     points_m: &[[f64; 3]],
//! ) -> vg_runtime::Result<GuideCommand> {
//!     let frame = SeamFrame {
//!         capture_time_s: stamp_s,
//!         world_se3_camera: guide.camera_pose_at(stamp_s)?.value,
//!         stripe: Stripe::Points(points_m),
//!     };
//!     guide.push_update(now_s, perceiver.perceive(&frame)?)?;
//!     guide.command(now_s)
//! }
//! ```
//!
//! Push every exposure once. The guide does not know where the seam ends: see [`SeamGuide`].
//!
//! # Following a part
//!
//! [`PartFollowGuide`] keeps the wrist camera at a pose over a moving part, or brings a tool or a held part
//! to a part that a fixed camera sees ([`PartGoal`]). The fixed camera stands still, but the guide still
//! has to know where the arm was at the exposure, because the arm can hide the part. So every image needs a
//! [`PartView`] from the guide, and the loop is the same for both cameras. The model of the part,
//! [`ObjectModel`](vg_core::ObjectModel), can be read from a file with `ObjectModel::from_json`.
//!
//! ```no_run
//! use std::sync::Arc;
//!
//! use etendue_kinematics::RobotModel;
//! use nalgebra::Isometry3;
//! use vg_control::ObjectFollowConfig;
//! use vg_core::{AssumedCalibration, ObjectModel};
//! use vg_perception::{ObjectTrackerConfig, SupportPlaneHint};
//! use vg_runtime::{
//!     GuideCommand, PartCamera, PartFollowConfig, PartFollowFrame, PartFollowGuide,
//!     PartFollowPerceiver, PartGoal, RobotState,
//! };
//! use vision_metrology::Image;
//!
//! /// Brings a tool to a part that lies within 50 mm of (0.45 m, 0.10 m) on a table at 0.02 m. The fixed
//! /// camera is about `distance_mm` away from it and has a focal length of `focal_px`.
//! fn start(
//!     robot: RobotModel,
//!     assumed: AssumedCalibration,
//!     model: Arc<ObjectModel>,
//!     (flange_se3_tool, part_se3_tool): (Isometry3<f64>, Isometry3<f64>),
//!     (focal_px, distance_mm): (f64, f64),
//! ) -> vg_runtime::Result<(PartFollowPerceiver, PartFollowGuide)> {
//!     let goal = PartGoal::Tool { flange_se3_tool, part_se3_tool, arm: None };
//!     let config = PartFollowConfig {
//!         camera: PartCamera::Fixed,
//!         search: SupportPlaneHint {
//!             world_z_m: 0.02,
//!             search_center_m: [0.45, 0.10],
//!             search_half_extent_m: [0.05, 0.05],
//!             axes_yaw_rad: 0.0,
//!         },
//!         tracker: ObjectTrackerConfig::default().for_image_scale(focal_px / distance_mm),
//!         redetect_after_lost: 3,
//!     };
//!     let perceiver = PartFollowPerceiver::new(&assumed, Arc::clone(&model), config)?;
//!     let control = ObjectFollowConfig::default();
//!     let guide = PartFollowGuide::new(robot, assumed, &model, goal, control, 0.02)?;
//!     Ok((perceiver, guide))
//! }
//!
//! /// One period of the robot, with an image that was exposed at `stamp_s`. Gives no command when the tool
//! /// has arrived.
//! fn period(
//!     (perceiver, guide): (&mut PartFollowPerceiver, &mut PartFollowGuide),
//!     state: RobotState,
//!     image: Option<(f64, &Image<u8>)>,
//! ) -> vg_runtime::Result<Option<GuideCommand>> {
//!     let now_s = state.t_s;
//!     guide.push_robot_state(state)?;
//!     if let Some((stamp_s, image)) = image {
//!         let view = guide.view_at(stamp_s)?.value;
//!         let frame = PartFollowFrame { capture_time_s: stamp_s, view: &view, image };
//!         guide.push_update(now_s, perceiver.perceive(&frame)?)?;
//!     }
//!     let command = guide.command(now_s)?;
//!     let error = guide.goal_error();
//!     let has_arrived = error.is_some_and(|e| e.pos_mm < 0.5 && e.rot_deg < 0.2 && e.unseen_s < 0.2);
//!     Ok((!has_arrived).then_some(command))
//! }
//! ```
//!
//! This example measures in the thread of the robot, to be short. A search takes much longer than a command
//! is valid, so give the perceiver a thread of its own as in the first example. A program with a detector
//! of its own makes the update with [`PartFollowUpdate::measured`] and needs no perceiver.
//!
//! # Limits
//!
//! A command is a velocity of the joints without limits on position, acceleration and jerk, so the host
//! has to limit what it sends. The stop of a guide is not a safety function.

#![deny(missing_docs)]

mod contour;
mod error;
mod frame;
mod guide_core;
mod newest;
mod part_follow;
mod pose_reach;
mod robot;
mod seam;
mod settings;

pub use contour::{
    ContourFrame, ContourGuide, ContourNotice, ContourPerceiver, ContourPerceptionConfig,
    ContourSearch, ContourUpdate, FoundContour, LINE_PATH_SHARE, PlannedPath, ProposalCheck,
    ProposalOutcome, WristEyes, find_contour, find_contour_in_pair,
};
pub use error::{Result, RuntimeError};
pub use frame::WristImages;
pub use newest::{NewestObservation, status_at};
pub use part_follow::{
    ArmMask, ExpectedPart, GoalError, HeldBox, LinkCapsule, PartCamera, PartFollowConfig,
    PartFollowFrame, PartFollowGuide, PartFollowPerceiver, PartFollowUpdate, PartGoal, PartView,
};
pub use pose_reach::{
    PartImages, PoseReachControl, PoseReachFrame, PoseReachGuide, PoseReachPerceiver,
    PoseReachUpdate, Reached,
};
pub use robot::{
    AtTime, GuideCommand, JointHistory, MAX_EXTRAPOLATION_S, MAX_STATE_GAP_S, RobotState,
};
pub use seam::{
    FoundSeam, MAX_OVERHEAD_GAP_S, OverheadCheck, SeamFrame, SeamGuide, SeamPerceiver,
    SeamPerceptionConfig, SeamStart, SeamUpdate, Stripe, StripeSensor, find_seam,
    find_seam_in_pair,
};
