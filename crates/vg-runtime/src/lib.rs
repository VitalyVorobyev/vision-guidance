//! The online part of guidance: images, time stamps and robot states go in, commands come out.
//!
//! The crate does no input or output. It opens no device and no file, starts no thread, reads no clock
//! and draws no random number. The program that owns the camera and the robot is the host: it passes
//! everything as an argument. The simulator and the replay of recorded images are hosts of the same
//! objects, and the same calls with the same arguments give the same commands, bit for bit.
//!
//! A task has two objects that share nothing, so the host can run them on two threads:
//!
//! - the perceiver, here [`ContourPerceiver`], turns an image and the pose of its camera into an
//!   observation. Call it once for each image;
//! - the guide, here [`ContourGuide`], turns robot states and observations into commands. Call it at the
//!   rate of the robot. It never waits for an image.
//!
//! All times are seconds on one clock, the one of the robot states. The host maps the clock of the
//! camera to it.
//!
//! # A host
//!
//! `Machine` stands for the devices of the host; the crate knows no such trait.
//!
//! ```no_run
//! use etendue_kinematics::RobotModel;
//! use vg_control::{ContourControlConfig, GuidedPoint};
//! use vg_core::AssumedCalibration;
//! use vg_perception::LocalTrackerConfig;
//! use vg_runtime::{
//!     ContourFrame, ContourGuide, ContourPerceiver, ContourPerceptionConfig, GuideCommand,
//!     PlannedPath, RobotState, WristEyes, WristImages, find_contour,
//! };
//! use vision_metrology::Image;
//!
//! trait Machine {
//!     fn now_s(&self) -> f64;
//!     fn robot_state(&mut self) -> RobotState;
//!     /// A new image of the wrist camera and its time stamp, if there is one.
//!     fn wrist_image(&mut self) -> Option<(f64, Image<u8>)>;
//!     fn overhead_image(&mut self) -> Image<u8>;
//!     /// Brings the camera over the first point of the path.
//!     fn move_to_start(&mut self, path: &PlannedPath);
//!     /// Sends joint velocities. The machine stops when `valid_until_s` has passed.
//!     fn send(&mut self, command: &GuideCommand);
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
//!     loop {
//!         guide.push_robot_state(machine.robot_state())?;
//!         // An image from before the first robot state has no pose and is left out.
//!         if let Some((stamp_s, image)) = machine.wrist_image()
//!             && let Ok(world_se3_camera) = guide.camera_pose_at(stamp_s)
//!         {
//!             let frame = ContourFrame {
//!                 capture_time_s: stamp_s,
//!                 world_se3_camera,
//!                 images: WristImages::One(&image),
//!             };
//!             let update = perceiver.perceive(&frame)?;
//!             guide.push_update(machine.now_s(), update)?;
//!         }
//!         machine.send(&guide.command(machine.now_s())?);
//!     }
//! }
//! ```
//!
//! This host runs in one thread to stay short. A host with slow images puts the perceiver on a thread
//! of its own and passes the pose in and the update out: it calls [`ContourGuide::camera_pose_at`]
//! before it hands the image over, and [`ContourGuide::push_update`] when the update comes back.
//!
//! An error of [`ContourGuide::command`] is not a command and does not extend the last one. The `?`
//! ends this loop, and the machine must then stop by itself when `valid_until_s` has passed. A host may
//! also go on and ask again in the next period. If the errors last for `max_dropout_s`, the next
//! command is a stop.
//!
//! # Limits
//!
//! A command is a velocity of the joints without limits on position, acceleration and jerk, so the host
//! has to limit what it sends. The stop of a guide is not a safety function.

#![deny(missing_docs)]

mod contour;
mod error;
mod newest;
mod robot;

pub use contour::{
    ContourFrame, ContourGuide, ContourNotice, ContourPerceiver, ContourPerceptionConfig,
    ContourSearch, ContourUpdate, FoundContour, LINE_PATH_SHARE, PlannedPath, ProposalCheck,
    ProposalOutcome, WristEyes, WristImages, find_contour, find_contour_in_pair,
};
pub use error::{Result, RuntimeError};
pub use newest::{NewestObservation, status_at};
pub use robot::{GuideCommand, JointHistory, MAX_EXTRAPOLATION_S, RobotState};
