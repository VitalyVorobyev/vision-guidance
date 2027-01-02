//! Robot states and observations of a seam in, commands out.

use etendue_kinematics::RobotModel;
use nalgebra::Isometry3;
use vg_control::{ControlError, LaserGuidancePhase, Surface3dControlConfig, Surface3dController};
use vg_core::{
    AssumedCalibration, LocalSurfaceSeamObservation, ObservationEnvelope, ObservationStatus,
};

use super::start::{SeamStart, Way};
use super::update::SeamUpdate;
use crate::error::{Result, RuntimeError};
use crate::guide_core::{GuideCore, error_until_stop};
use crate::robot::{AtTime, GuideCommand, RobotState};
use crate::settings::{check_safety, check_seam_control};

/// Brings a tool along a seam in space, at a stand-off and at a right angle to the surface. It owns what
/// has to be known between two control steps: the recent robot states, the newest observation, the
/// points of the seam that the tool has yet to reach, and the stop rules.
///
/// Call [`Self::command`] at the rate of the robot. It takes no image and does not wait for one.
///
/// # How it begins
///
/// [`Self::phase`] says what the guide does:
///
/// - after [`Self::approach`] it moves to the start that the host gives, and searches from there;
/// - with `search_enabled` of the control settings it searches from where the arm is: it sweeps to both
///   sides and slowly forwards;
/// - otherwise it follows the first seam that it sees, so bring the arm over the seam before.
///
/// During the approach and the search the arm moves without seeing the seam, for up to
/// `search_timeout_s` each. As soon as the seam is seen it is pulled over it, and after
/// `lock_frames_required` exposures in a row with less than 5 mm of error the guide follows the seam.
///
/// The lock counts exposures and not time, so every exposure that the host leaves out makes it longer.
/// With the default of three exposures and a control period of 10 ms it takes, from the first exposure
/// with the camera over the seam:
///
/// | Exposures per second that reach the guide | Time until the lock |
/// |---:|---:|
/// | 60 | 0.04 s |
/// | 25 | 0.08 s |
/// | 10 | 0.20 s |
///
/// That is two periods of the exposures, up to the next control period. The time from an exposure to its
/// [`Self::push_update`] comes on top.
///
/// # Direction of travel
///
/// A laser line alone does not tell in which direction to go along the seam.
///
/// - **After [`Self::approach`] it is the one of the start.** The approach ends when the camera is within
///   8 mm and 3 degrees of its place. Before the camera has turned to within 5 degrees of that direction,
///   a seam does not pull it in and does not lock. At the lock up to 10 degrees can be left, which the arm
///   turns while it follows the seam. A seam that runs at more than 30 degrees to the start
///   is not locked; the reason of the commands says so. Where the camera comes from the side, the
///   direction of the seam shows only after the lock, when 14 mm of it were seen. The arm then holds with
///   the same reason, and stops. A restart begins this comparison again, so the arm can go as far again.
///   After it the direction follows the seam: a seam that bends by more than 30 degrees goes on after a
///   restart too. The sign of the tangents in the observations does not matter.
/// - **That comparison can also stop the arm at a good seam.** In simulation it did so for a part that
///   moved across the seam at 20 mm/s (15 mm/s is followed), for a restart inside a bend of 50 mm radius
///   at one of three places tried (bends of 80 and 120 mm go on), and for 5 mm of noise on the points of
///   the seam with some of them lost, or a single point that was 20 mm off within the first 14 mm. The arm
///   does not move wrongly then: it holds, and stops with the reason.
/// - **Without a start it is the +x axis of the camera,** as the arm stands when it begins. Nothing
///   compares it with the seam, so turn the camera before.
///
/// # Where it ends
///
/// The guide does not know where the seam ends. When the laser line leaves the part, there is no seam in
/// the exposure: the arm holds, and the hold becomes a stop with the cause `ObservationLost`, just as if
/// the line was covered. The tool is then still `tool_lookahead_m` behind the line, and so much of the
/// seam is left. A host that knows the end, from a drawing or roughly from
/// [`FoundSeam::end_world_m`](crate::FoundSeam::end_world_m), compares it with the seam points in
/// [`Self::newest_observation`] and ends its loop before.
#[derive(Clone, Debug)]
pub struct SeamGuide {
    core: GuideCore<LocalSurfaceSeamObservation>,
    controller: Surface3dController,
    control: Surface3dControlConfig,
    /// The way to the start that the host gave last, and whether it was judged from the place where the
    /// arm stood at the first command of the approach.
    way: Option<Way>,
    way_is_checked: bool,
}

impl SeamGuide {
    /// A guide for `robot` that follows the seam with the settings `control`. Each of its commands is
    /// valid for `command_validity_s`; take a few control periods, so that one late call does not stop
    /// the arm.
    ///
    /// `watchdog_max_residual_px` and `watchdog_fault_frames` of `control` are not read here: they are
    /// limits of the perceiver ([`OverheadCheck`](crate::OverheadCheck)).
    ///
    /// # Errors
    /// [`RuntimeError::MissingRole`] without a wrist camera, whose place the frame of a profile sensor
    /// takes ([`StripeSensor::Profile`](crate::StripeSensor::Profile)). [`RuntimeError::InvalidSetting`]
    /// for a validity above 1 s or not above 0, for a time limit that
    /// [`SafetyConfig::check`](vg_control::SafetyConfig::check) refuses, for a search of more than 60 s,
    /// and for a length, a speed, a gain or a limit of `control` that is not a number or is negative.
    pub fn new(
        robot: RobotModel,
        assumed: AssumedCalibration,
        control: Surface3dControlConfig,
        command_validity_s: f64,
    ) -> Result<Self> {
        assumed.wrist_camera()?;
        check_seam_control(&control)?;
        check_safety(&control.safety)?;
        Ok(Self {
            core: GuideCore::new(robot, assumed, &control.dls, command_validity_s)?,
            controller: Surface3dController::new(control),
            control,
            way: None,
            way_is_checked: false,
        })
    }

    /// Move to `start` first, and search for the seam from there. The camera comes to the stand-off over
    /// it, ahead of it by the look-ahead of the tool.
    ///
    /// The way there is straight, without a look at obstacles or at the seam. It has to be done within
    /// `search_timeout_s`, and so has the turn: with the default settings a turn by 160 degrees fits in,
    /// and half a turn does not. Call this before the first command, or after [`Self::restart`]; in between it
    /// breaks off what the guide does.
    ///
    /// # Errors
    /// [`RuntimeError::InvalidSetting`], and nothing changes, for a start
    ///
    /// - with a number that is not finite, or without two directions;
    /// - more than 1 m away from the camera;
    /// - whose normal points away from the camera, or from the side to which it looks;
    /// - on the way to which the tip of the tool comes more than 10 mm under the surface. The surface is
    ///   the plane through the start, and the tip is at the stand-off and the look-ahead of the control
    ///   settings. A tip that is under it from the beginning may come up. This refuses a level camera at
    ///   the stand-off of 350 mm over a panel that is tilted by more than about 20 degrees. Raise the arm
    ///   first: from 50 mm farther up a tilt of 30 degrees is accepted.
    ///
    /// The last three need a robot state. They are judged again at the first command, where the arm may
    /// stand elsewhere, and after a [`Self::restart`]. If the start is wrong then, the arm does not move:
    /// the commands are errors with the reason, and then a stop.
    pub fn approach(&mut self, start: &SeamStart) -> Result<()> {
        let way = Way::new(start, &self.control)?;
        if let Some(q) = self.core.newest_joints() {
            let flange_se3_camera = self.core.assumed().wrist_camera()?.parent_se3_camera;
            let world_se3_camera = self.core.robot().tcp_pose(q) * flange_se3_camera;
            way.check(&world_se3_camera, &self.control)
                .map_err(RuntimeError::InvalidSetting)?;
        }
        self.controller.set_approach_target(way.goal);
        (self.way, self.way_is_checked) = (Some(way), false);
        Ok(())
    }

    /// Take a new robot state. One with the time of the newest state replaces it.
    ///
    /// # Errors
    /// As [`ContourGuide::push_robot_state`](crate::ContourGuide::push_robot_state).
    pub fn push_robot_state(&mut self, state: RobotState) -> Result<()> {
        self.core.push_robot_state(state)
    }

    /// Pose of the wrist camera in the world at `t_s`, the time stamp of an exposure, for
    /// [`SeamFrame`](crate::SeamFrame). What
    /// [`ContourGuide::camera_pose_at`](crate::ContourGuide::camera_pose_at) says of the time stamps and
    /// of images without a pose holds here too.
    ///
    /// # Errors
    /// [`RuntimeError::RobotState`] as [`JointHistory::at`](crate::JointHistory::at) has it.
    pub fn camera_pose_at(&self, t_s: f64) -> Result<AtTime<Isometry3<f64>>> {
        self.core.camera_pose_at(t_s)
    }

    /// Take the result of an exposure. It arrives at `t_now_s` and takes the place of the one before, so
    /// a host may leave out all but the newest. The guide gives the observation its number.
    ///
    /// An observation from the future, or one that is too old, is taken as well: the commands say that it
    /// is refused, and why. One from the future stays refused if it comes again. An exposure that comes
    /// again counts once, for the lock and for the points of the seam. A new [`SeamUpdate::track`] makes
    /// the guide forget the points that it had. A [`SeamUpdate::calibration_fault`] stops the arm.
    ///
    /// # Errors
    /// [`RuntimeError::Frame`] for an arrival time that is not finite, for an observation that was exposed
    /// before the newest one whose time stamp was good, for one that is not of the wrist camera, for a
    /// usable status without a seam, and for a seam with a number that is not finite, with directions that
    /// are not unit vectors at a right angle, or behind the camera. Nothing changes.
    pub fn push_update(&mut self, t_now_s: f64, update: SeamUpdate) -> Result<()> {
        update.check()?;
        let arrival = self
            .core
            .take(t_now_s, update.observation, update.track, update.loss)?;
        if arrival.is_new_track {
            self.controller.reset_track();
        }
        if let Some(detail) = update.calibration_fault {
            self.controller.report_watchdog_fault(detail);
        }
        if let Some(observation) = self.core.newest_observation() {
            self.controller.note_arrival(arrival.judged_s, observation);
        }
        Ok(())
    }

    /// The command for `t_now_s`, from the newest robot state and the newest observation.
    ///
    /// The joint angles count as those of `t_now_s`. Their age is not made up for, so push the state of a
    /// period before asking for its command.
    ///
    /// A command always comes with a status. While the seam is followed, it is a hold without a usable
    /// observation, and if the seam is less certain than `max_pos_sigma_mm`. In every phase it is a hold
    /// without a robot state that is at most [`MAX_EXTRAPOLATION_S`](crate::MAX_EXTRAPOLATION_S) old, and
    /// after a fault of a clock. A hold that lasts for `max_dropout_s` of the safety settings becomes a
    /// stop, and so does an approach or a search that lasts for `search_timeout_s`. The stop stays until
    /// [`Self::restart`].
    ///
    /// # Errors
    /// [`RuntimeError::Control`] if the controller finds no joint velocities. There is no command then,
    /// and the last one is not extended: the host stops the arm when its validity ends. The time counts
    /// as a hold. The same for a start that is wrong ([`Self::approach`]), before the arm moves.
    /// [`RuntimeError::ControlTime`] for a time that is not finite: that is a fault of the
    /// clock, and the following commands hold and then stop.
    pub fn command(&mut self, t_now_s: f64) -> Result<GuideCommand> {
        let (controller, control) = (&mut self.controller, &self.control);
        let way_is_checked = &mut self.way_is_checked;
        let way = self.way.as_ref();
        self.core.command(t_now_s, |now| {
            let (t_s, robot, newest) = (now.t_s, now.robot, now.newest);
            match now.joints {
                Ok(q) => {
                    let flange_se3_camera = now.assumed.wrist_camera()?.parent_se3_camera;
                    let world_se3_camera = robot.tcp_pose(q) * flange_se3_camera;
                    if let Some(way) = way
                        && !*way_is_checked
                        && controller.phase() == LaserGuidancePhase::Approaching
                    {
                        if let Err(why) = way.check(&world_se3_camera, control) {
                            let held = controller.hold(t_s, robot.dof(), newest, None, why.clone());
                            return error_until_stop(held, ControlError::InvalidInput(why));
                        }
                        *way_is_checked = true;
                    }
                    controller.step(t_s, robot, q, now.assumed, &world_se3_camera, newest)
                }
                Err(none) => {
                    Ok(controller.hold(t_s, robot.dof(), newest, Some(none.cause), none.reason))
                }
            }
        })
    }

    /// What the guide did at the last command: it approaches, searches or follows the seam. A hold or a
    /// stop does not change it.
    #[must_use]
    pub const fn phase(&self) -> LaserGuidancePhase {
        self.controller.phase()
    }

    /// Feed along the seam of the last command, or the speed of the approach (m/s). 0 during a search, a
    /// hold and a stop.
    #[must_use]
    pub const fn feed_m_s(&self) -> f64 {
        self.controller.last_commanded_speed_m_s()
    }

    /// The observation that arrived last, whatever its status and age.
    #[must_use]
    pub const fn newest_observation(
        &self,
    ) -> Option<&ObservationEnvelope<LocalSurfaceSeamObservation>> {
        self.core.newest_observation()
    }

    /// Status of the newest observation at `t_now_s` as the commands see it; `None` before the first.
    #[must_use]
    pub fn observation_status(&self, t_now_s: f64) -> Option<ObservationStatus> {
        self.core
            .observation_status(t_now_s, self.control.safety.max_stale_s)
    }

    /// End a stop, and begin in a new time base: robot states, the newest observation, the points of the
    /// seam, the count of the lock and the timers are forgotten. Updates that are still on their way have
    /// times of the old base, so drop them. Call it when somebody has removed the cause of the stop, and
    /// restart the perceiver with it ([`SeamPerceiver::restart`](crate::SeamPerceiver::restart)).
    ///
    /// The phase stays. An approach moves to the same start again, and a search begins anew where the arm
    /// is. A guide that followed the seam follows the next one that it sees, without a search and a lock:
    /// if the arm is not over the seam any more, call [`Self::approach`]. After a start the direction of
    /// travel stays too, and the seam is compared with it again. Call [`Self::approach`] also if the camera
    /// was turned far from that direction meanwhile: on the way back it loses the line where the light lies
    /// along the seam, and the arm stops.
    pub fn restart(&mut self) {
        self.controller.reset_safety();
        self.core.restart();
        self.way_is_checked = false;
    }
}
