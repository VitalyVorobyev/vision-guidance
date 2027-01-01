//! Robot states and observations of a seam in, commands out.

use etendue_kinematics::RobotModel;
use nalgebra::{Isometry3, Translation3};
use vg_control::{
    LaserGuidancePhase, Surface3dControlConfig, Surface3dController,
    desired_surface_camera_rotation,
};
use vg_core::{
    AssumedCalibration, LocalSurfaceSeamObservation, ObservationEnvelope, ObservationStatus,
};

use super::start::SeamStart;
use super::update::SeamUpdate;
use crate::error::{Result, RuntimeError};
use crate::guide_core::GuideCore;
use crate::robot::{AtTime, GuideCommand, RobotState};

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
    /// for a validity that is not a positive time, and for a length, a speed, a gain or a limit of
    /// `control` that is not a number or is negative.
    pub fn new(
        robot: RobotModel,
        assumed: AssumedCalibration,
        control: Surface3dControlConfig,
        command_validity_s: f64,
    ) -> Result<Self> {
        assumed.wrist_camera()?;
        check_control(&control)?;
        Ok(Self {
            core: GuideCore::new(robot, assumed, command_validity_s)?,
            controller: Surface3dController::new(control),
            control,
        })
    }

    /// Move to `start` first, and search for the seam from there. The camera comes to the stand-off over
    /// it, ahead of it by the look-ahead of the tool.
    ///
    /// The way there is straight, without a look at obstacles or at the seam. It has to be done within
    /// `search_timeout_s`. Call this before the first command, or after [`Self::restart`]; in between it
    /// breaks off what the guide does.
    ///
    /// # Errors
    /// [`RuntimeError::InvalidSetting`] for a start with a number that is not finite, or without two
    /// directions. Nothing changes.
    pub fn approach(&mut self, start: &SeamStart) -> Result<()> {
        let [point, tangent, normal] = start.checked()?;
        let camera = point
            + normal * self.control.camera_standoff_m()
            + tangent * self.control.lookahead_m();
        self.controller.set_approach_target(Isometry3::from_parts(
            Translation3::from(camera),
            desired_surface_camera_rotation(tangent, normal),
        ));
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
    /// as a hold. [`RuntimeError::ControlTime`] for a time that is not finite: that is a fault of the
    /// clock, and the following commands hold and then stop.
    pub fn command(&mut self, t_now_s: f64) -> Result<GuideCommand> {
        let controller = &mut self.controller;
        self.core.command(t_now_s, |now| {
            let (t_s, robot, newest) = (now.t_s, now.robot, now.newest);
            match now.joints {
                Ok(q) => {
                    let flange_se3_camera = now.assumed.wrist_camera()?.parent_se3_camera;
                    let world_se3_camera = robot.tcp_pose(q) * flange_se3_camera;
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
    /// if the arm is not over the seam any more, call [`Self::approach`].
    pub fn restart(&mut self) {
        self.controller.reset_safety();
        self.core.restart();
    }
}

/// Refuse settings with which a speed would not be a number or have no limit.
fn check_control(control: &Surface3dControlConfig) -> Result<()> {
    let refuse = |why: String| Err(RuntimeError::InvalidSetting(why));
    for (name, value) in [
        ("desired_standoff_m", control.camera_standoff_m()),
        ("max_linear_m_s", control.max_linear_m_s),
        ("max_angular_rad_s", control.max_angular_rad_s),
        ("max_pos_sigma_mm", control.max_pos_sigma_mm),
    ] {
        if !(value.is_finite() && value > 0.0) {
            return refuse(format!("{name} is {value}, not a positive number"));
        }
    }
    for (name, value) in [
        ("nominal_speed_m_s", control.nominal_speed_m_s),
        ("gain_pos", control.gain_pos),
        ("gain_ori", control.gain_ori),
        ("tool_lookahead_m", control.lookahead_m()),
        ("nominal_groove_area_mm2", control.nominal_groove_area_mm2),
        ("min_speed_m_s", control.min_speed_m_s),
        ("max_speed_m_s", control.max_speed_m_s),
        ("search_sweep_amp_m", control.search_sweep_amp_m),
        ("search_sweep_speed_m_s", control.search_sweep_speed_m_s),
        ("search_timeout_s", control.search_timeout_s),
    ] {
        if !(value.is_finite() && value >= 0.0) {
            return refuse(format!("{name} is {value}, not a size"));
        }
    }
    // `clamp` panics then.
    if control.adaptive_speed_enabled && control.min_speed_m_s > control.max_speed_m_s {
        return refuse("min_speed_m_s is above max_speed_m_s".to_owned());
    }
    Ok(())
}
