//! 6-DOF calibrated 3D surface & seam-following controller (`p_d(u) = r(u) + d * n(u)`),
//! supporting look-ahead tool offset buffering, adaptive welding speed, wrist blind search,
//! and overhead-guided coarse approach.

use std::collections::VecDeque;

use etendue_kinematics::RobotModel;
use nalgebra::{Isometry3, Matrix3, Point3, Rotation3, UnitQuaternion, Vector3};
use serde::{Deserialize, Serialize};
use vg_core::frames::m_to_mm;
use vg_core::{
    AssumedCalibration, ControllerStatus, LocalSurfaceSeamObservation, ObservationEnvelope,
    RobotCommand, SeamDirection, SeamDirectionSource, SeamFrame, StopCause,
};

use crate::contour::DEFAULT_STANDOFF_M;
use crate::error::Result;
use crate::jacobian::{
    DlsConfig, DlsVelocityResolver, camera_twist_to_tcp_base_twist, limit_joint_change,
    rated_accelerations,
};
use crate::safety::{Halt, SafetyConfig, SafetyMonitor};
use crate::seam_fit::{KNOWN_DIRECTION_SIGMA_DEG, SeamPlace, SeamSample, seam_at};

const fn default_nominal_groove_area_mm2() -> f64 {
    19.25
}

const fn default_min_speed_m_s() -> f64 {
    0.012
}

const fn default_max_speed_m_s() -> f64 {
    0.055
}

const fn default_search_sweep_amp_m() -> f64 {
    0.042
}

const fn default_search_sweep_speed_m_s() -> f64 {
    0.055
}

const fn default_search_timeout_s() -> f64 {
    4.0
}

const fn default_lock_frames_required() -> usize {
    3
}

const fn default_watchdog_max_residual_px() -> f64 {
    3.0
}

const fn default_watchdog_fault_frames() -> usize {
    3
}

const fn default_max_pos_sigma_mm() -> f64 {
    5.0
}

/// High-level phase of [`Surface3dController`].
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum LaserGuidancePhase {
    /// Moving toward an overhead-localized coarse seam start pose.
    Approaching,
    /// Sweeping laterally to lock onto the 3D seam with wrist laser only.
    Searching,
    /// Locked onto and following the 3D seam in all 6 DOF.
    Tracking,
}

/// Tuning parameters for [`Surface3dController`].
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct Surface3dControlConfig {
    /// Desired distance of the camera from the surface, along its normal (m). Absent: 0.35 m.
    ///
    /// The value that is used comes from [`Self::camera_standoff_m`].
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub desired_standoff_m: Option<f64>,
    /// Nominal tangential feed speed along the 3D seam (m/s).
    pub nominal_speed_m_s: f64,
    /// Proportional 3D cross-track + standoff gain (1/s).
    pub gain_pos: f64,
    /// 3D Darboux frame orientation alignment gain (1/s).
    pub gain_ori: f64,
    /// Maximum commanded linear velocity magnitude (m/s).
    pub max_linear_m_s: f64,
    /// Maximum commanded angular velocity magnitude (rad/s).
    pub max_angular_rad_s: f64,
    /// Has no effect: a laser run uses `safety` of `contour`.
    pub safety: SafetyConfig,
    /// Has no effect: a laser run uses `dls` of `contour`.
    pub dls: DlsConfig,
    /// Distance by which the tool trails the optical axis of the wrist camera along the seam (m).
    /// Absent: 0.
    ///
    /// The value that is used comes from [`Self::lookahead_m`].
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tool_lookahead_m: Option<f64>,
    /// Feed slower in a wide groove and faster in a narrow one, by a factor of 0.45 to 2.2.
    #[serde(default)]
    pub adaptive_speed_enabled: bool,
    /// Cross-section of the groove at which the feed has the speed `nominal_speed_m_s` (mm²). Only
    /// with `adaptive_speed_enabled`.
    #[serde(default = "default_nominal_groove_area_mm2")]
    pub nominal_groove_area_mm2: f64,
    /// Lowest feed speed (m/s). Only with `adaptive_speed_enabled`.
    #[serde(default = "default_min_speed_m_s")]
    pub min_speed_m_s: f64,
    /// Highest feed speed (m/s). Only with `adaptive_speed_enabled`.
    #[serde(default = "default_max_speed_m_s")]
    pub max_speed_m_s: f64,
    /// Search for the seam with the wrist camera and the laser at the start, instead of following
    /// it at once. Not used when the overhead view guides the arm.
    #[serde(default)]
    pub search_enabled: bool,
    /// How far the search sweeps to each side (m). At least 0.01 m is used.
    #[serde(default = "default_search_sweep_amp_m")]
    pub search_sweep_amp_m: f64,
    /// Highest sideways speed of the sweep during the search (m/s). At least 0.01 m/s sets the
    /// period of the sweep.
    #[serde(default = "default_search_sweep_speed_m_s")]
    pub search_sweep_speed_m_s: f64,
    /// Maximum time each acquisition phase (overhead approach, then wrist search) may take before
    /// latching `Stopped`, counted from the start of that phase (s).
    #[serde(default = "default_search_timeout_s")]
    pub search_timeout_s: f64,
    /// Number of measurements in a row, with the camera within 5 mm of its place, before the arm
    /// follows the seam (at least 1).
    #[serde(default = "default_lock_frames_required")]
    pub lock_frames_required: usize,
    /// Difference between the laser stripe in the overhead image and where it is expected, above
    /// which the calibration counts as faulty (px). Only when the overhead camera checks the laser.
    #[serde(default = "default_watchdog_max_residual_px")]
    pub watchdog_max_residual_px: f64,
    /// Number of overhead images in a row above `watchdog_max_residual_px` that stop the arm. An
    /// image that cannot be judged does not start the count again. Only when the overhead camera
    /// checks the laser.
    #[serde(default = "default_watchdog_fault_frames")]
    pub watchdog_fault_frames: usize,
    /// Largest uncertainty (1σ, three axes together) of the seam position at which the arm still
    /// moves (mm). Checked only while it follows the seam.
    #[serde(default = "default_max_pos_sigma_mm")]
    pub max_pos_sigma_mm: f64,
}

impl Default for Surface3dControlConfig {
    fn default() -> Self {
        Self {
            desired_standoff_m: None,
            nominal_speed_m_s: 0.032,
            gain_pos: 5.0,
            gain_ori: 4.0,
            max_linear_m_s: 0.14,
            max_angular_rad_s: 0.75,
            safety: SafetyConfig::default(),
            dls: DlsConfig::default(),
            tool_lookahead_m: None,
            adaptive_speed_enabled: false,
            nominal_groove_area_mm2: default_nominal_groove_area_mm2(),
            min_speed_m_s: default_min_speed_m_s(),
            max_speed_m_s: default_max_speed_m_s(),
            search_enabled: false,
            search_sweep_amp_m: default_search_sweep_amp_m(),
            search_sweep_speed_m_s: default_search_sweep_speed_m_s(),
            search_timeout_s: default_search_timeout_s(),
            lock_frames_required: default_lock_frames_required(),
            watchdog_max_residual_px: default_watchdog_max_residual_px(),
            watchdog_fault_frames: default_watchdog_fault_frames(),
            max_pos_sigma_mm: default_max_pos_sigma_mm(),
        }
    }
}

impl Surface3dControlConfig {
    /// The stand-off that is used for the camera, 0.35 m if none is stated (m).
    #[must_use]
    pub fn camera_standoff_m(&self) -> f64 {
        self.desired_standoff_m.unwrap_or(DEFAULT_STANDOFF_M)
    }

    /// The tool offset behind the laser line that is used, 0 if none is stated (m).
    #[must_use]
    pub fn lookahead_m(&self) -> f64 {
        self.tool_lookahead_m.unwrap_or(0.0)
    }
}

/// Desired camera orientation aligning OpenCV `+Z` along `-normal` (looking straight
/// into the surface) and `+X` along `tangent`.
#[must_use]
pub fn desired_surface_camera_rotation(
    tangent_world: Vector3<f64>,
    normal_world: Vector3<f64>,
) -> UnitQuaternion<f64> {
    let cam_z = (-normal_world).normalize();
    let x_raw = tangent_world - cam_z * tangent_world.dot(&cam_z);
    let cam_x = if x_raw.norm_squared() > 1e-12 {
        x_raw.normalize()
    } else {
        Vector3::x()
    };
    let cam_y = cam_z.cross(&cam_x).normalize();
    let mat = Matrix3::from_columns(&[cam_x, cam_y, cam_z]);
    UnitQuaternion::from_rotation_matrix(&Rotation3::from_matrix_unchecked(mat))
}

/// Shortest approach (s) before the search may start, so that a camera that begins at the approach
/// target first waits for a frame that may already show the seam.
const APPROACH_DWELL_S: f64 = 0.3;

/// Most profiles that the follower keeps. They cover at least 36 mm, the way from the process point
/// to the stripe and the window of the fit behind it.
const MAX_SAMPLES: usize = 120;

/// Least distance (m) between the profiles that the follower keeps, except for the newest. At the
/// lowest feed of 12 mm/s and 20 Hz they are 0.6 mm apart, and all are kept.
const SAMPLE_SPACING_M: f64 = 0.0003;

/// Longest way (m) along the stated direction. It is the distance from the tool to the stripe
/// without a look-ahead: after it the tool would pass places that it has seen but not understood.
const MAX_STATED_TRAVEL_M: f64 = 0.018;

/// Way (m) along the stated direction after which the tool goes on slowly, if the direction is still
/// too uncertain, and the share of the feed that is left. In a clean image it is known after 9 mm.
/// The last 6 mm then give 15 samples at 20 Hz and 32 mm/s instead of 4, at the end of the way,
/// where they count most for a direction: its sigma gets smaller by a quarter.
const SLOW_AFTER_M: f64 = 0.012;
const SLOW_FEED_SHARE: f64 = 0.25;

/// Largest error (deg) of the stated direction. Beyond it the seam is probably not the one that the
/// task means. The run stops when the measured direction is further off by more than two of its
/// sigmas, so that an error of up to this value does not stop it.
const MAX_STATED_ERROR_DEG: f64 = 30.0;

/// 1-sigma error (deg) of the stated direction: the largest error that is accepted is three sigma.
/// It only aims the tool, together with the slope of the first samples, each weighted by its sigma.
/// It never makes the direction known.
const STATED_SIGMA_DEG: f64 = MAX_STATED_ERROR_DEG / 3.0;

/// Reason of a command that brings the tool to the seam while the direction is only stated.
const ADVANCE: &str = "advances along the stated direction to measure the seam's";

/// Reason of a command while the direction is only stated.
const STATED_DIRECTION: &str = "along the stated direction, the seam's is not measured yet";

/// Why there is no motion along the seam.
enum NoMotion {
    /// The samples around the tool are too few just now.
    Hold,
    /// The reason to stop.
    Stop(String),
}

/// Where the tool was at the first sample of the seam, on the way to it or at the start of tracking.
#[derive(Clone, Copy, Debug)]
struct TrackingStart {
    /// Process point (world, m).
    tool_pt: Vector3<f64>,
    /// Height (m) over the surface above which the tool stays until the direction is known. `None`
    /// for a tool that starts at its place.
    stay_above_m: Option<f64>,
    /// The camera's x axis (world): the direction of travel that the task states.
    stated: Vector3<f64>,
}

/// 6-DOF closed-loop 3D surface/seam follower with causal lookahead seam buffering,
/// adaptive feed speed, blind search sweep, and overhead approach state machine.
#[derive(Clone, Debug)]
pub struct Surface3dController {
    cfg: Surface3dControlConfig,
    resolver: DlsVelocityResolver,
    safety: SafetyMonitor,
    phase: LaserGuidancePhase,
    approach_target: Option<Isometry3<f64>>,
    search_origin_cam: Option<Isometry3<f64>>,
    search_started_s: Option<f64>,
    /// When the current acquisition phase (`Approaching` or `Searching`) began.
    acquisition_started_s: Option<f64>,
    consecutive_lock_frames: usize,
    last_lock_seq: Option<u64>,
    last_seq: Option<u64>,
    /// When the newest sample was taken over (s).
    last_sample_s: f64,
    last_commanded_speed_m_s: f64,
    history: VecDeque<SeamSample>,
    /// `None` until the seam is seen, and after everything that makes the samples worthless.
    start: Option<TrackingStart>,
    /// Way (m) along the stated direction since the direction was last known or the task began. A
    /// loss of the stripe does not end it.
    stated_travel_m: f64,
    /// The part of it before `start`.
    earlier_travel_m: f64,
    /// Whether the direction has been measured since `start`.
    direction_known: bool,
    /// Whether the samples cover enough of the seam and only their noise hides its direction.
    direction_noisy: bool,
    /// Since when there have been too few samples around the tool (s).
    no_place_since_s: Option<f64>,
    /// Direction at the newest sample.
    direction: Option<SeamDirection>,
    /// Time (s) and joint speeds (rad/s) of the last command.
    last_joint_vel: Option<(f64, Vec<f64>)>,
    /// Time between the last two commands (s).
    last_period_s: Option<f64>,
    /// Joint speeds (rad/s) that the feed alone needs in the present step of tracking.
    feed_joint_vel: Vec<f64>,
}

impl Surface3dController {
    /// Construct a new 6-DOF surface seam controller.
    #[must_use]
    pub fn new(cfg: Surface3dControlConfig) -> Self {
        let phase = if cfg.search_enabled {
            LaserGuidancePhase::Searching
        } else {
            LaserGuidancePhase::Tracking
        };
        Self {
            resolver: DlsVelocityResolver::new(cfg.dls),
            safety: SafetyMonitor::new(cfg.safety),
            phase,
            approach_target: None,
            search_origin_cam: None,
            search_started_s: None,
            acquisition_started_s: None,
            consecutive_lock_frames: 0,
            last_lock_seq: None,
            last_seq: None,
            last_sample_s: 0.0,
            last_commanded_speed_m_s: cfg.nominal_speed_m_s,
            history: VecDeque::with_capacity(MAX_SAMPLES),
            start: None,
            stated_travel_m: 0.0,
            earlier_travel_m: 0.0,
            direction_known: false,
            direction_noisy: false,
            no_place_since_s: None,
            direction: None,
            last_joint_vel: None,
            last_period_s: None,
            feed_joint_vel: Vec::new(),
            cfg,
        }
    }

    /// Switch into overhead-guided coarse approach toward `target_cam_pose` in world frame.
    pub fn set_approach_target(&mut self, target_cam_pose: Isometry3<f64>) {
        self.approach_target = Some(target_cam_pose);
        self.phase = LaserGuidancePhase::Approaching;
        self.consecutive_lock_frames = 0;
        self.last_lock_seq = None;
        self.search_origin_cam = None;
        self.search_started_s = None;
        self.acquisition_started_s = None;
        self.forget_seam();
        self.earlier_travel_m = 0.0;
        self.stated_travel_m = 0.0;
    }

    /// Drop everything measured on the seam. The start begins again, but the way that it has used up
    /// along the stated direction stays used up.
    fn forget_seam(&mut self) {
        self.earlier_travel_m = self.stated_travel_m;
        self.no_place_since_s = None;
        self.history.clear();
        self.last_seq = None;
        self.start = None;
        self.direction_known = false;
        self.direction_noisy = false;
        self.direction = None;
    }

    /// Measured direction of the seam at the newest profile, for the tracker. `None` while it is
    /// not known, and after a stop, a reset or a new approach.
    #[must_use]
    pub const fn seam_direction(&self) -> Option<&SeamDirection> {
        self.direction.as_ref()
    }

    /// Where the direction of travel comes from. `None` while no seam has been seen.
    #[must_use]
    pub fn seam_direction_source(&self) -> Option<SeamDirectionSource> {
        self.start.map(|_| {
            if self.direction_known {
                SeamDirectionSource::Measured
            } else {
                SeamDirectionSource::StatedDirection
            }
        })
    }

    /// Explicitly reset the safety monitor (loss timer and any latched `Stopped` state). An
    /// unfinished search restarts from the camera pose of the next step, and its lock count from 0.
    /// The seam samples from before the stop are dropped, since the part may have moved.
    pub fn reset_safety(&mut self) {
        self.safety.reset();
        self.consecutive_lock_frames = 0;
        self.acquisition_started_s = None;
        self.search_started_s = None;
        self.search_origin_cam = None;
        self.forget_seam();
        self.earlier_travel_m = 0.0;
        self.stated_travel_m = 0.0;
    }

    /// Latch a non-recoverable stop when the cross-sensor calibration watchdog flags a fault.
    pub fn report_watchdog_fault(&mut self, reason: String) {
        self.safety.latch_stop(StopCause::CalibrationFault, reason);
        self.forget_seam();
    }

    /// Current acquisition/tracking phase.
    #[must_use]
    pub const fn phase(&self) -> LaserGuidancePhase {
        self.phase
    }

    /// Tangential feed speed commanded on the latest step (m/s).
    #[must_use]
    pub const fn last_commanded_speed_m_s(&self) -> f64 {
        self.last_commanded_speed_m_s
    }

    /// Compute one control step from joint positions `q` (argument order `(model, q, assumed, …)`
    /// as for every controller), the assumed eye-in-hand camera pose
    /// and the latest [`LocalSurfaceSeamObservation`] envelope.
    pub fn step(
        &mut self,
        t_sim: f64,
        robot: &RobotModel,
        q: &[f64],
        assumed: &AssumedCalibration,
        assumed_world_se3_cam_now: &Isometry3<f64>,
        latest_obs: Option<&ObservationEnvelope<LocalSurfaceSeamObservation>>,
    ) -> Result<RobotCommand> {
        // Checked in every phase, so that such a robot does not even start.
        let accelerations = rated_accelerations(robot)?;
        let mut cmd = self.command(
            t_sim,
            robot,
            q,
            assumed,
            assumed_world_se3_cam_now,
            latest_obs,
        )?;
        let feed = std::mem::take(&mut self.feed_joint_vel);
        let at_rest = vec![0.0; robot.dof()];
        let (last_s, last) = self
            .last_joint_vel
            .take()
            .unwrap_or_else(|| (t_sim, at_rest.clone()));
        // After a pause of the control loop the joints get the time of one period, not of the pause,
        // and after a long one the robot stands.
        let since_s = t_sim - last_s;
        let last = if since_s > self.cfg.safety.max_dropout_s {
            at_rest
        } else {
            last
        };
        let period_s = self.last_period_s.map_or(since_s, |p| p.min(since_s));
        if since_s > 0.0 {
            self.last_period_s = Some(since_s);
        }
        // On the way to the seam no point has to stay on a path.
        // A stop or a hold is never slowed down.
        let halted = matches!(
            cmd.status,
            ControllerStatus::Hold | ControllerStatus::Stopped
        );
        if self.phase == LaserGuidancePhase::Tracking && !halted {
            limit_joint_change(
                &accelerations,
                &last,
                &mut cmd.joint_vel_rad_s,
                &feed,
                period_s,
            );
        }
        self.last_joint_vel = Some((t_sim, cmd.joint_vel_rad_s.clone()));
        Ok(cmd)
    }

    /// The command of [`Self::step`] before the limit on the acceleration of the joints.
    fn command(
        &mut self,
        t_sim: f64,
        robot: &RobotModel,
        q: &[f64],
        assumed: &AssumedCalibration,
        assumed_world_se3_cam_now: &Isometry3<f64>,
        latest_obs: Option<&ObservationEnvelope<LocalSurfaceSeamObservation>>,
    ) -> Result<RobotCommand> {
        let dof = robot.dof();
        if let Err(halt) = self.safety.check_clock(t_sim, latest_obs) {
            if halt.stop_cause.is_some() {
                self.forget_seam();
            }
            self.last_commanded_speed_m_s = 0.0;
            return Ok(halt.into_command(dof));
        }

        // Handle acquisition phase transitions (`Approaching` / `Searching` -> `Tracking`).
        // Stay in acquisition while a valid observation pulls the camera within 4 mm of the seam.
        let mut centering: Option<ToolMotion> = None;
        if self.phase != LaserGuidancePhase::Tracking {
            if let Some(env) = latest_obs {
                if env.status.is_usable()
                    && self.safety.is_fresh(t_sim, env)
                    && let Some(ref obs) = env.payload
                    && let Some(frame) = stated_frame(assumed_world_se3_cam_now, obs)
                {
                    let motion = self.motion_to_seam(
                        t_sim,
                        assumed,
                        assumed_world_se3_cam_now,
                        env.seq,
                        obs,
                        &frame,
                    );
                    let motion = match motion {
                        Ok(motion) => motion,
                        Err(why) => return Ok(self.no_motion(t_sim, dof, why)),
                    };
                    let (frame, raw_err) = if self.direction_known {
                        // What the motion leaves to do. It does not turn the tool by less than the
                        // error of the direction.
                        let way = self.way_of_the_camera(assumed_world_se3_cam_now, &motion);
                        (motion.frame, way)
                    } else {
                        let goal = self.camera_goal(obs, &frame);
                        (frame, goal - assumed_world_se3_cam_now.translation.vector)
                    };
                    centering = Some(motion);
                    let obs_t = Vector3::from(frame.tangent_world);
                    // Strip longitudinal component along `obs_t` because the laser sheet sits ~18 mm ahead of optical center.
                    let align_err = (raw_err - obs_t * raw_err.dot(&obs_t)).norm();
                    if self.last_lock_seq != Some(env.seq) {
                        self.last_lock_seq = Some(env.seq);
                        if align_err <= 0.005 {
                            self.consecutive_lock_frames += 1;
                        } else {
                            self.consecutive_lock_frames = 0;
                        }
                    }
                } else if self.last_lock_seq != Some(env.seq) {
                    self.last_lock_seq = Some(env.seq);
                    self.consecutive_lock_frames = 0;
                }
            }
            if self.consecutive_lock_frames >= self.cfg.lock_frames_required.max(1) {
                self.phase = LaserGuidancePhase::Tracking;
                self.safety.clear_loss_timer();
            }
        }

        if self.phase != LaserGuidancePhase::Tracking {
            let started = *self.acquisition_started_s.get_or_insert(t_sim);
            if t_sim - started >= self.cfg.search_timeout_s {
                let what = match self.phase {
                    LaserGuidancePhase::Approaching => "seam approach",
                    _ => "seam search",
                };
                let msg = format!(
                    "{what} timed out after {:.2} s without lock-on",
                    self.cfg.search_timeout_s
                );
                let cause = StopCause::AcquisitionTimeout;
                self.safety.latch_stop(cause, msg.clone());
                self.last_commanded_speed_m_s = 0.0;
                return Ok(Halt::stop(cause, msg).into_command(dof));
            }
        }

        match self.phase {
            LaserGuidancePhase::Approaching => {
                if let Some(motion) = centering {
                    return self.step_pull_in(
                        robot,
                        q,
                        assumed,
                        assumed_world_se3_cam_now,
                        &motion,
                        ControllerStatus::Approaching,
                    );
                } else if let Some(tgt) = self.approach_target {
                    let p_now = assumed_world_se3_cam_now.translation.vector;
                    let e_pos = tgt.translation.vector - p_now;
                    let started = self.acquisition_started_s.unwrap_or(t_sim);
                    if e_pos.norm() <= 0.008 && t_sim - started > APPROACH_DWELL_S {
                        self.phase = LaserGuidancePhase::Searching;
                        self.search_origin_cam = Some(*assumed_world_se3_cam_now);
                        self.search_started_s = Some(t_sim);
                        self.acquisition_started_s = Some(t_sim);
                    } else {
                        let mut v_world = e_pos * self.cfg.gain_pos;
                        let r_err = assumed_world_se3_cam_now.rotation.inverse() * tgt.rotation;
                        let mut w_cam = r_err.scaled_axis() * self.cfg.gain_ori;
                        let limited = self.limit_speed(&mut v_world, &mut w_cam);
                        self.last_commanded_speed_m_s = v_world.norm();
                        let v_cam = assumed_world_se3_cam_now.rotation.inverse() * v_world;
                        let twist_cam = [v_cam.x, v_cam.y, v_cam.z, w_cam.x, w_cam.y, w_cam.z];
                        let assumed_tool0_se3_cam = assumed.inner().eye_in_hand.parent_se3_camera;
                        let base_se3_tool0 =
                            assumed_world_se3_cam_now * assumed_tool0_se3_cam.inverse();
                        let tcp_twist = camera_twist_to_tcp_base_twist(
                            &base_se3_tool0,
                            &assumed_tool0_se3_cam,
                            &twist_cam,
                        );
                        return Ok(self.resolver.resolve(
                            robot,
                            q,
                            tcp_twist,
                            ControllerStatus::Approaching,
                            limited,
                        ));
                    }
                } else {
                    self.phase = LaserGuidancePhase::Searching;
                }
            }
            LaserGuidancePhase::Searching => {
                if let Some(motion) = centering {
                    return self.step_pull_in(
                        robot,
                        q,
                        assumed,
                        assumed_world_se3_cam_now,
                        &motion,
                        ControllerStatus::Searching,
                    );
                }
            }
            LaserGuidancePhase::Tracking => {
                return self.step_tracking(
                    t_sim,
                    robot,
                    q,
                    assumed,
                    assumed_world_se3_cam_now,
                    latest_obs,
                );
            }
        }

        // `Searching` raster sweep (also handles transition from `Approaching` at target).
        let search_t0 = *self.search_started_s.get_or_insert(t_sim);
        let t_elapsed = (t_sim - search_t0).max(0.0);

        let origin = *self
            .search_origin_cam
            .get_or_insert(*assumed_world_se3_cam_now);
        let lat_dir = (origin.rotation * Vector3::y()).normalize();
        let fwd_dir = (origin.rotation * Vector3::x()).normalize();
        let amp = self.cfg.search_sweep_amp_m.max(0.01);
        let omega = self.cfg.search_sweep_speed_m_s.max(0.01) / amp;
        let lateral_offset = amp * (omega * t_elapsed).sin();
        let fwd_creep = 0.008 * t_elapsed;
        let p_desired = origin.translation.vector + lat_dir * lateral_offset + fwd_dir * fwd_creep;

        let mut v_world = (p_desired - assumed_world_se3_cam_now.translation.vector)
            * self.cfg.gain_pos
            + lat_dir * (self.cfg.search_sweep_speed_m_s * (omega * t_elapsed).cos());
        let r_err = assumed_world_se3_cam_now.rotation.inverse() * origin.rotation;
        let mut w_cam = r_err.scaled_axis() * self.cfg.gain_ori;
        let limited = self.limit_speed(&mut v_world, &mut w_cam);
        self.last_commanded_speed_m_s = 0.0;
        let v_cam = assumed_world_se3_cam_now.rotation.inverse() * v_world;
        let twist_cam = [v_cam.x, v_cam.y, v_cam.z, w_cam.x, w_cam.y, w_cam.z];
        let assumed_tool0_se3_cam = assumed.inner().eye_in_hand.parent_se3_camera;
        let base_se3_tool0 = assumed_world_se3_cam_now * assumed_tool0_se3_cam.inverse();
        let tcp_twist =
            camera_twist_to_tcp_base_twist(&base_se3_tool0, &assumed_tool0_se3_cam, &twist_cam);

        Ok(self
            .resolver
            .resolve(robot, q, tcp_twist, ControllerStatus::Searching, limited))
    }

    /// Slow the camera down to this controller's own speed limits, keeping both directions.
    /// Returns the reason to report when a limit acted.
    fn limit_speed(&self, v_world: &mut Vector3<f64>, w_cam: &mut Vector3<f64>) -> Option<String> {
        let (v_norm, w_norm) = (v_world.norm(), w_cam.norm());
        let (v_max, w_max) = (self.cfg.max_linear_m_s, self.cfg.max_angular_rad_s);
        if v_norm > v_max {
            *v_world *= v_max / v_norm;
        }
        if w_norm > w_max {
            *w_cam *= w_max / w_norm;
        }
        (v_norm > v_max || w_norm > w_max).then(|| "seam controller speed limit".to_owned())
    }

    /// Camera position (world, m) from which the tool works at the seen place of the seam.
    fn camera_goal(&self, obs: &LocalSurfaceSeamObservation, frame: &SeamFrame) -> Vector3<f64> {
        Vector3::from(obs.surface_point_world_m)
            + Vector3::from(frame.normal_world) * self.cfg.camera_standoff_m()
            + Vector3::from(frame.tangent_world) * self.cfg.lookahead_m()
    }

    /// Way (world, m) of the camera to the place where `motion` ends, without the feed.
    fn way_of_the_camera(
        &self,
        world_se3_cam: &Isometry3<f64>,
        motion: &ToolMotion,
    ) -> Vector3<f64> {
        let lever = world_se3_cam.translation.vector - self.process_point(world_se3_cam);
        let turn = world_se3_cam.rotation * motion.w_cam / self.cfg.gain_ori;
        motion.to_seam / self.cfg.gain_pos + turn.cross(&lever)
    }

    /// The motion that brings the tool to the seam. While the direction is not known, the tool also
    /// advances to measure it. An error is the reason to stop.
    fn motion_to_seam(
        &mut self,
        t_sim: f64,
        assumed: &AssumedCalibration,
        world_se3_cam: &Isometry3<f64>,
        seq: u64,
        obs: &LocalSurfaceSeamObservation,
        stated_frame: &SeamFrame,
    ) -> std::result::Result<ToolMotion, NoMotion> {
        let mut motion = self.follow_samples(t_sim, assumed, world_se3_cam, seq, obs, true)?;
        if self.direction_known {
            // The rest of the seam is for the process.
            motion.feed_m_s = 0.0;
        } else {
            // The lit line shows how the panel leans to the side.
            motion.w_cam = self.turn_to(world_se3_cam, stated_frame);
        }
        Ok(motion)
    }

    fn step_pull_in(
        &mut self,
        robot: &RobotModel,
        q: &[f64],
        assumed: &AssumedCalibration,
        world_se3_cam: &Isometry3<f64>,
        motion: &ToolMotion,
        status: ControllerStatus,
    ) -> Result<RobotCommand> {
        // The advance keeps its speed, so that the direction is known soon. The way to the seam and
        // the turn share what is left.
        let lever = world_se3_cam.translation.vector - self.process_point(world_se3_cam);
        let v_turn = (world_se3_cam.rotation * motion.w_cam).cross(&lever);
        let to_seam = motion.to_seam + v_turn;
        let advance = motion.tangent * motion.feed_m_s;
        let max_turn = self.cfg.max_angular_rad_s / motion.w_cam.norm();
        let scale =
            share_within(&advance, &to_seam, self.cfg.max_linear_m_s).min(max_turn.min(1.0));
        let reason = if scale < 1.0 {
            Some("seam controller speed limit")
        } else {
            (!self.direction_known).then_some(ADVANCE)
        };
        self.last_commanded_speed_m_s = motion.feed_m_s;
        let v_world = advance + to_seam * scale;
        let tcp_twist = tcp_twist(assumed, world_se3_cam, &v_world, &(motion.w_cam * scale));
        Ok(self
            .resolver
            .resolve(robot, q, tcp_twist, status, reason.map(str::to_owned)))
    }

    /// The command without a motion along the seam. Too few samples stop the tool only when they
    /// last as long as a loss of the stripe may.
    fn no_motion(&mut self, t_sim: f64, dof: usize, why: NoMotion) -> RobotCommand {
        let since_s = *self.no_place_since_s.get_or_insert(t_sim);
        match why {
            NoMotion::Stop(reason) => self.stop(dof, reason),
            NoMotion::Hold if t_sim - since_s > self.cfg.safety.max_dropout_s => {
                self.stop(dof, NO_SEAM.to_owned())
            }
            NoMotion::Hold => {
                self.last_commanded_speed_m_s = 0.0;
                Halt::hold(NO_SEAM.to_owned()).into_command(dof)
            }
        }
    }

    /// Latch a stop because the tool cannot be moved along the seam.
    fn stop(&mut self, dof: usize, reason: String) -> RobotCommand {
        let cause = StopCause::DirectionUnknown;
        self.safety.latch_stop(cause, reason.clone());
        self.forget_seam();
        self.last_commanded_speed_m_s = 0.0;
        Halt::stop(cause, reason).into_command(dof)
    }

    /// The point where the tool works (world, m).
    fn process_point(&self, world_se3_cam: &Isometry3<f64>) -> Vector3<f64> {
        let in_cam = Point3::new(-self.cfg.lookahead_m(), 0.0, self.cfg.camera_standoff_m());
        (world_se3_cam * in_cam).coords
    }

    fn step_tracking(
        &mut self,
        t_sim: f64,
        robot: &RobotModel,
        q: &[f64],
        assumed: &AssumedCalibration,
        assumed_world_se3_cam_now: &Isometry3<f64>,
        latest_obs: Option<&ObservationEnvelope<LocalSurfaceSeamObservation>>,
    ) -> Result<RobotCommand> {
        let dof = robot.dof();
        let max_sigma_mm = self.cfg.max_pos_sigma_mm;
        let too_uncertain = |env: &ObservationEnvelope<LocalSurfaceSeamObservation>| {
            let obs = env.payload.as_ref()?;
            let [x, y, z] = obs.seam.map_or(obs.surface_sigma_mm, |s| s.pos_sigma_mm);
            let sigma_mm = x.hypot(y).hypot(z);
            (sigma_mm.is_nan() || sigma_mm > max_sigma_mm).then(|| {
                format!(
                    "laser 3D position uncertainty exceeds safety bound ({sigma_mm:.2} mm > {max_sigma_mm:.2} mm)"
                )
            })
        };
        if let Err(halt) = self.safety.check_with(t_sim, latest_obs, too_uncertain) {
            self.last_commanded_speed_m_s = 0.0;
            if halt.stop_cause.is_some() {
                self.forget_seam();
            }
            return Ok(halt.into_command(dof));
        }
        let env = latest_obs.expect("safety verified payload exists");
        let obs = env
            .payload
            .as_ref()
            .expect("safety verified payload exists");

        let world_se3_cam = assumed_world_se3_cam_now;
        let motion = match self.follow_samples(t_sim, assumed, world_se3_cam, env.seq, obs, false) {
            Ok(motion) => motion,
            Err(why) => return Ok(self.no_motion(t_sim, dof, why)),
        };
        self.last_commanded_speed_m_s = motion.feed_m_s;

        // The tool turns about the process point, not about the camera.
        let lever = world_se3_cam.translation.vector - self.process_point(world_se3_cam);
        let v_world = motion.tangent * motion.feed_m_s
            + motion.to_seam
            + (world_se3_cam.rotation * motion.w_cam).cross(&lever);
        // One factor for both, so that the process point stays on its way.
        let over = (v_world.norm() / self.cfg.max_linear_m_s)
            .max(motion.w_cam.norm() / self.cfg.max_angular_rad_s);
        let scale = 1.0 / over.max(1.0);
        let (status, reason) = if over > 1.0 {
            let reason = "seam controller speed limit".to_owned();
            (ControllerStatus::LimitSaturated, Some(reason))
        } else {
            let stated = (!self.direction_known).then(|| STATED_DIRECTION.to_owned());
            (ControllerStatus::Tracking, stated)
        };
        let tcp_twist = tcp_twist(
            assumed,
            world_se3_cam,
            &(v_world * scale),
            &(motion.w_cam * scale),
        );
        let along = motion.tangent * (motion.feed_m_s * scale);
        let along = self::tcp_twist(assumed, world_se3_cam, &along, &Vector3::zeros());
        let feed = self.resolver.resolve(robot, q, along, status, None);
        self.feed_joint_vel = feed.joint_vel_rad_s;
        Ok(self.resolver.resolve(robot, q, tcp_twist, status, reason))
    }

    /// Take over the newest sample and find the motion of the tool along the seam. An error is the
    /// reason to stop.
    fn follow_samples(
        &mut self,
        t_sim: f64,
        assumed: &AssumedCalibration,
        world_se3_cam: &Isometry3<f64>,
        seq: u64,
        obs: &LocalSurfaceSeamObservation,
        approach: bool,
    ) -> std::result::Result<ToolMotion, NoMotion> {
        // After a loss of this length the part may have moved. A tracked seam is stopped by then.
        if t_sim - self.last_sample_s > self.cfg.safety.max_dropout_s {
            self.forget_seam();
        }
        let new_sample = self.last_seq != Some(seq);
        if new_sample {
            self.last_seq = Some(seq);
            self.last_sample_s = t_sim;
            // Across the seam a pixel is the distance over the focal length.
            let surface = Vector3::from(obs.surface_point_world_m);
            let distance_m = (surface - world_se3_cam.translation.vector).norm();
            let noise_px = assumed.inner().uncertainty.pixel_noise_floor_px;
            let focal_px = assumed.inner().eye_in_hand.params.intrinsics.fy;
            // The newest sample goes when the one before it is at nearly the same place.
            let n = self.history.len();
            if n >= 2
                && (self.history[n - 1].surface - self.history[n - 2].surface).norm()
                    < SAMPLE_SPACING_M
            {
                self.history.pop_back();
            }
            self.history.push_back(SeamSample {
                lit: obs.lit_point_world_m.into(),
                surface,
                across: obs.across_world.into(),
                outward: -(world_se3_cam.rotation * Vector3::z()),
                groove_area_mm2: obs.groove_area_mm2,
                noise_m: distance_m * noise_px / focal_px,
            });
            if self.history.len() > MAX_SAMPLES {
                self.history.pop_front();
            }
        }
        let tool_pt = self.process_point(world_se3_cam);
        let start = match self.start {
            Some(start) => start,
            None => {
                let stated = world_se3_cam.rotation * Vector3::x();
                let place = seam_at(
                    self.history.iter(),
                    &tool_pt,
                    &stated,
                    Some(STATED_SIGMA_DEG),
                )
                .ok_or(NoMotion::Hold)?;
                let normal = Vector3::from(place.frame.normal_world);
                let above_m = (tool_pt - place.point).dot(&normal);
                let start = TrackingStart {
                    tool_pt,
                    stay_above_m: approach.then_some(above_m.max(0.0)),
                    stated,
                };
                self.start = Some(start);
                start
            }
        };
        self.find_direction(&start, tool_pt)
            .map_err(NoMotion::Stop)?;
        if new_sample {
            self.measure_direction_at_stripe(&start);
        }
        let motion = self
            .tool_motion(world_se3_cam, &start, tool_pt)
            .ok_or(NoMotion::Hold)?;
        self.no_place_since_s = None;
        Ok(motion)
    }

    /// Decide whether the direction of the seam is known. An error is the reason to stop: the way
    /// along the stated direction is used up, or the measured direction is too far from it.
    fn find_direction(
        &mut self,
        start: &TrackingStart,
        tool_pt: Vector3<f64>,
    ) -> std::result::Result<(), String> {
        if self.direction_known {
            return Ok(());
        }
        let place = self
            .history
            .front()
            .zip(self.history.back())
            .and_then(|(a, b)| {
                let middle = (a.surface + b.surface) * 0.5;
                seam_at(self.history.iter(), &middle, &start.stated, None)
            });
        let sigma_deg = place.as_ref().map(|p| p.middle_sigma_deg);
        if let Some(place) = place.filter(SeamPlace::is_known) {
            let tangent = Vector3::from(place.frame.tangent_world);
            let angle_deg = tangent.angle(&start.stated).to_degrees();
            if angle_deg - 2.0 * place.sigma_deg > MAX_STATED_ERROR_DEG {
                let [x, y, z] = place.frame.tangent_world;
                let s = start.stated;
                return Err(format!(
                    "the seam runs along [{x:.2}, {y:.2}, {z:.2}], {angle_deg:.1} deg from the \
                     stated direction [{:.2}, {:.2}, {:.2}] (limit {MAX_STATED_ERROR_DEG} deg)",
                    s.x, s.y, s.z
                ));
            }
            self.direction_known = true;
            self.earlier_travel_m = 0.0;
            self.stated_travel_m = 0.0;
            return Ok(());
        }
        self.direction_noisy = sigma_deg.is_some();
        let travel_m = self.earlier_travel_m + (tool_pt - start.tool_pt).dot(&start.stated);
        self.stated_travel_m = travel_m.max(0.0);
        if travel_m > MAX_STATED_TRAVEL_M {
            let measured = sigma_deg.map_or_else(
                || "too few points along the seam to measure it".to_owned(),
                |s| format!("sigma {s:.1} deg, limit {KNOWN_DIRECTION_SIGMA_DEG:.1} deg"),
            );
            return Err(format!(
                "the direction of the seam is not known after {:.1} mm along the stated direction \
                 ({measured})",
                m_to_mm(travel_m)
            ));
        }
        Ok(())
    }

    /// Store the direction at the newest sample.
    fn measure_direction_at_stripe(&mut self, start: &TrackingStart) {
        self.direction = self
            .history
            .back()
            .filter(|_| self.direction_known)
            .and_then(|s| seam_at(self.history.iter(), &s.surface, &start.stated, None))
            .map(|place| SeamDirection {
                direction_world: place.frame.tangent_world,
                sigma_deg: place.sigma_deg,
                samples: place.samples,
                dropped: place.dropped,
            });
    }

    /// Motion of the process point `tool_pt` and turn of the tool. `None` with too few samples
    /// around the tool.
    fn tool_motion(
        &self,
        world_se3_cam: &Isometry3<f64>,
        start: &TrackingStart,
        tool_pt: Vector3<f64>,
    ) -> Option<ToolMotion> {
        // Until the tool has reached the first sample, this is the line that the samples give, taken
        // back to the tool.
        let stated_sigma_deg = (!self.direction_known).then_some(STATED_SIGMA_DEG);
        let place = seam_at(
            self.history.iter(),
            &tool_pt,
            &start.stated,
            stated_sigma_deg,
        )?;
        let error = place.point - tool_pt;
        let side = Vector3::from(place.frame.binormal_world);
        let normal = Vector3::from(place.frame.normal_world);
        let aside_m = error.dot(&side);
        let mut up_m = error.dot(&normal);
        let mut w_cam = Vector3::zeros();
        let mut feed_m_s = self.feed(place.groove_area_mm2);
        if !self.direction_known && self.direction_noisy && self.stated_travel_m > SLOW_AFTER_M {
            // More samples on the way that is left. They do not help while the stripe has not moved
            // far enough along the seam.
            feed_m_s *= SLOW_FEED_SHARE;
        }
        if self.direction_known {
            w_cam = self.turn_to(world_se3_cam, &place.frame);
            if place.before_first {
                // The direction is taken back to the tool over up to 18 mm, and its error grows on
                // the way. The tool does not turn after that error.
                let missing_deg = w_cam.norm().to_degrees() / self.cfg.gain_ori;
                w_cam *= certain_share(missing_deg, place.sigma_deg);
            }
        } else {
            if let Some(least_m) = start.stay_above_m {
                up_m = (up_m + least_m).max(0.0);
            }
        }
        Some(ToolMotion {
            tangent: place.frame.tangent_world.into(),
            feed_m_s,
            to_seam: (side * aside_m + normal * up_m) * self.cfg.gain_pos,
            w_cam,
            frame: place.frame,
        })
    }

    /// Turn rate (camera axes, rad/s) towards the pose in which the camera looks along the normal
    /// of `frame`. The tool turns to nothing that is not measured.
    fn turn_to(&self, world_se3_cam: &Isometry3<f64>, frame: &SeamFrame) -> Vector3<f64> {
        let goal =
            desired_surface_camera_rotation(frame.tangent_world.into(), frame.normal_world.into());
        (world_se3_cam.rotation.inverse() * goal).scaled_axis() * self.cfg.gain_ori
    }

    /// Feed along the seam (m/s) for a joint of `groove_area_mm2`.
    fn feed(&self, groove_area_mm2: f64) -> f64 {
        if self.cfg.adaptive_speed_enabled && groove_area_mm2 > 0.5 {
            let ratio = (self.cfg.nominal_groove_area_mm2 / groove_area_mm2).clamp(0.45, 2.2);
            (self.cfg.nominal_speed_m_s * ratio)
                .clamp(self.cfg.min_speed_m_s, self.cfg.max_speed_m_s)
        } else {
            self.cfg.nominal_speed_m_s
        }
    }
}

/// Why the follower stops when it cannot place the seam beside the tool.
const NO_SEAM: &str = "too few profiles of the seam around the tool";

/// The largest share (0 to 1) of `rest` with which `first + share * rest` is not faster than `max`.
fn share_within(first: &Vector3<f64>, rest: &Vector3<f64>, max: f64) -> f64 {
    let (a, b) = (rest.norm_squared(), first.dot(rest));
    let c = first.norm_squared() - max * max;
    if (first + rest).norm_squared() <= max * max {
        1.0
    } else if a > 0.0 && c < 0.0 {
        ((b * b - a * c).sqrt() - b) / a
    } else {
        0.0
    }
}

/// The share of a value that its 1-sigma error does not explain: 0 for a value of up to one sigma,
/// and nearly 1 for a value of several sigma.
fn certain_share(value: f64, sigma: f64) -> f64 {
    let explained = (sigma / value).powi(2);
    // Also 0 for a value of 0.
    if explained < 1.0 {
        1.0 - explained
    } else {
        0.0
    }
}

/// The twist of the tool flange (robot base axes) that moves the camera with `v_world` (m/s) and
/// turns it with `w_cam` (camera axes, rad/s).
fn tcp_twist(
    assumed: &AssumedCalibration,
    world_se3_cam: &Isometry3<f64>,
    v_world: &Vector3<f64>,
    w_cam: &Vector3<f64>,
) -> [f64; 6] {
    let v_cam = world_se3_cam.rotation.inverse() * v_world;
    let tool0_se3_cam = assumed.inner().eye_in_hand.parent_se3_camera;
    camera_twist_to_tcp_base_twist(
        &(world_se3_cam * tool0_se3_cam.inverse()),
        &tool0_se3_cam,
        &[v_cam.x, v_cam.y, v_cam.z, w_cam.x, w_cam.y, w_cam.z],
    )
}

/// Motion of the tool before the speed limits.
struct ToolMotion {
    /// Direction of the seam at the tool (world, unit).
    tangent: Vector3<f64>,
    /// Feed along the seam (m/s).
    feed_m_s: f64,
    /// Velocity of the process point towards the seam (world, m/s).
    to_seam: Vector3<f64>,
    /// Turn rate about the process point (camera axes, rad/s).
    w_cam: Vector3<f64>,
    /// Frame of the seam at the tool.
    frame: SeamFrame,
}

/// The frame at a profile if the seam runs along the camera's x axis, as the task states. Only the
/// tilt about that axis is measured. `None` when the lit line runs along the axis too.
fn stated_frame(
    world_se3_cam: &Isometry3<f64>,
    obs: &LocalSurfaceSeamObservation,
) -> Option<SeamFrame> {
    let across = obs.across_world.into();
    let outward = -(world_se3_cam.rotation * Vector3::z());
    SeamFrame::from_directions(&(world_se3_cam.rotation * Vector3::x()), &across, &outward)
}

#[cfg(test)]
mod tests {
    use etendue_core::calibration::{DistortionParams, FxFyCxCy, ProjectionParams, SensorParams};
    use nalgebra::Isometry3;
    use vg_core::{
        AssumedCalibration, CalibrationSet, CalibrationUncertainty, CameraCalibration, CameraId,
        LaserJointKind, LaserPlaneCalibration, ObservationStatus,
    };

    use vg_core::frames::mm_to_m;

    use super::*;
    use crate::jacobian::tests::ur5e_model;

    #[test]
    fn high_laser_pos_sigma_triggers_observability_hold() {
        let robot = ur5e_model();
        let cam_cal = CameraCalibration {
            params: etendue_core::calibration::CameraParams::new(
                ProjectionParams::Pinhole,
                DistortionParams::None,
                SensorParams::Identity,
                FxFyCxCy {
                    fx: 1000.0,
                    fy: 1000.0,
                    cx: 320.0,
                    cy: 240.0,
                },
            ),
            resolution: [640, 480],
            parent_se3_camera: Isometry3::identity(),
        };
        let assumed = AssumedCalibration::new(CalibrationSet {
            eye_in_hand: cam_cal.clone(),
            external: cam_cal,
            stereo_eih: None,
            stereo_ext: None,
            world_se3_table: Isometry3::identity(),
            uncertainty: CalibrationUncertainty::default(),
            calibration_covariance: None,
            robot_uncertainty: None,
            laser_plane: Some(LaserPlaneCalibration::default()),
            version: "test".to_owned(),
        });
        let mut ctrl = Surface3dController::new(Surface3dControlConfig::default());
        let q = [0.0, -1.57, 1.57, -1.57, -1.57, 0.0];
        let env = ObservationEnvelope {
            seq: 1,
            camera_id: CameraId::EyeInHand,
            capture_time_s: 0.0,
            arrival_time_s: 0.01,
            frame_id: "world".to_owned(),
            assumed_world_se3_camera_at_capture: Isometry3::identity(),
            quality: 0.9,
            status: ObservationStatus::Valid,
            timings: Default::default(),
            payload: Some(LocalSurfaceSeamObservation {
                lit_point_world_m: [0.4, 0.0, 0.0],
                surface_point_world_m: [0.4, 0.0, 0.0],
                surface_sigma_mm: [4.5; 3],
                across_world: [0.0, 1.0, 0.0],
                seam: None,
                frame: None,
                mean_mm_per_px: 0.1,
                valid_points: 50,
                grazing_rejected: 0,
                profile_points_world_m: Vec::new(),
                joint_kind: LaserJointKind::VGroove,
                groove_area_mm2: 19.25,
                groove_width_mm: 5.0,
                spatter_rejected: 0,
            }),
        };
        let cmd = ctrl
            .step(
                0.01,
                &robot,
                &q,
                &assumed,
                &Isometry3::identity(),
                Some(&env),
            )
            .unwrap();
        assert_eq!(cmd.status, ControllerStatus::Hold);
    }

    fn seam_setup() -> (
        RobotModel,
        AssumedCalibration,
        ObservationEnvelope<LocalSurfaceSeamObservation>,
    ) {
        let cam_cal = CameraCalibration {
            params: etendue_core::calibration::CameraParams::new(
                ProjectionParams::Pinhole,
                DistortionParams::None,
                SensorParams::Identity,
                FxFyCxCy {
                    fx: 1000.0,
                    fy: 1000.0,
                    cx: 320.0,
                    cy: 240.0,
                },
            ),
            resolution: [640, 480],
            parent_se3_camera: Isometry3::identity(),
        };
        let assumed = AssumedCalibration::new(CalibrationSet {
            eye_in_hand: cam_cal.clone(),
            external: cam_cal,
            stereo_eih: None,
            stereo_ext: None,
            world_se3_table: Isometry3::identity(),
            uncertainty: CalibrationUncertainty::default(),
            calibration_covariance: None,
            robot_uncertainty: None,
            laser_plane: Some(LaserPlaneCalibration::default()),
            version: "test".to_owned(),
        });
        let env = ObservationEnvelope {
            seq: 1,
            camera_id: CameraId::EyeInHand,
            capture_time_s: 0.0,
            arrival_time_s: 0.01,
            frame_id: "world".to_owned(),
            assumed_world_se3_camera_at_capture: Isometry3::identity(),
            quality: 0.9,
            status: ObservationStatus::Valid,
            timings: Default::default(),
            payload: Some(LocalSurfaceSeamObservation {
                lit_point_world_m: [0.4, 0.0, 0.0],
                surface_point_world_m: [0.4, 0.0, 0.0],
                surface_sigma_mm: [0.1; 3],
                across_world: [0.0, 1.0, 0.0],
                seam: None,
                frame: None,
                mean_mm_per_px: 0.1,
                valid_points: 50,
                grazing_rejected: 0,
                profile_points_world_m: Vec::new(),
                joint_kind: LaserJointKind::VGroove,
                groove_area_mm2: 19.25,
                groove_width_mm: 5.0,
                spatter_rejected: 0,
            }),
        };
        (ur5e_model(), assumed, env)
    }

    const Q: [f64; 6] = [0.0, -1.57, 1.57, -1.57, -1.57, 0.0];

    fn searching(timeout_s: f64) -> Surface3dController {
        Surface3dController::new(Surface3dControlConfig {
            search_enabled: true,
            search_timeout_s: timeout_s,
            ..Surface3dControlConfig::default()
        })
    }

    #[test]
    fn search_timeout_counts_from_the_start_of_the_search() {
        let (robot, assumed, _) = seam_setup();
        let mut ctrl = searching(1.0);
        let pose = Isometry3::identity();
        // The clock does not start at zero (a cell that has been running for a while).
        for (t, expected) in [
            (100.0, ControllerStatus::Searching),
            (100.9, ControllerStatus::Searching),
            (101.1, ControllerStatus::Stopped),
        ] {
            let cmd = ctrl.step(t, &robot, &Q, &assumed, &pose, None).unwrap();
            assert_eq!(cmd.status, expected, "t = {t}");
        }
    }

    #[test]
    fn pulling_in_to_a_frozen_frame_times_out() {
        let (robot, assumed, env) = seam_setup();
        let mut ctrl = searching(1.0);
        let pose = Isometry3::identity();
        let mut last = ControllerStatus::Searching;
        // The camera repeats one valid frame forever; the arm never reaches lock-on.
        for i in 0..200 {
            let t = f64::from(i) * 0.01;
            last = ctrl
                .step(t, &robot, &Q, &assumed, &pose, Some(&env))
                .unwrap()
                .status;
        }
        assert_eq!(last, ControllerStatus::Stopped);
    }

    #[test]
    fn approach_times_out() {
        let (robot, assumed, _) = seam_setup();
        let mut ctrl = searching(1.0);
        ctrl.set_approach_target(Isometry3::translation(0.3, 0.0, 0.0));
        let pose = Isometry3::identity();
        let mut last = ControllerStatus::Approaching;
        for i in 0..200 {
            let t = f64::from(i) * 0.01;
            last = ctrl
                .step(t, &robot, &Q, &assumed, &pose, None)
                .unwrap()
                .status;
        }
        assert_eq!(last, ControllerStatus::Stopped);
    }

    #[test]
    fn reset_restarts_the_search_from_the_current_pose() {
        let (robot, assumed, _) = seam_setup();
        let mut ctrl = searching(1.0);
        let start = Isometry3::identity();
        let mut t = 0.0;
        while ctrl
            .step(t, &robot, &Q, &assumed, &start, None)
            .unwrap()
            .status
            != ControllerStatus::Stopped
        {
            t += 0.01;
        }
        // The operator moves the arm 200 mm away and resets a minute later.
        ctrl.reset_safety();
        let moved = Isometry3::translation(0.2, 0.0, 0.0);
        let resumed = ctrl
            .step(t + 60.0, &robot, &Q, &assumed, &moved, None)
            .unwrap();
        // The command must equal that of a new controller started at the same pose.
        let fresh = searching(1.0)
            .step(t + 60.0, &robot, &Q, &assumed, &moved, None)
            .unwrap();
        assert_eq!(resumed.status, ControllerStatus::Searching);
        for (a, b) in resumed.tcp_twist_base.iter().zip(&fresh.tcp_twist_base) {
            assert!(
                (a - b).abs() < 1e-12,
                "resumed {:?} fresh {:?}",
                resumed.tcp_twist_base,
                fresh.tcp_twist_base
            );
        }
    }

    #[test]
    fn a_lasting_position_uncertainty_latches_a_stop() {
        let (robot, assumed, mut env) = seam_setup();
        // 7.8 mm (3D) against the 5 mm bound, then an uncertainty that is not a number.
        for sigma_mm in [4.5, f64::NAN] {
            let mut ctrl = Surface3dController::new(Surface3dControlConfig::default());
            env.payload.as_mut().unwrap().surface_sigma_mm = [sigma_mm; 3];
            let mut statuses = Vec::new();
            for i in 0..=60_u32 {
                let t = f64::from(i) * 0.01;
                env.seq = u64::from(i);
                env.capture_time_s = t;
                let cmd = ctrl
                    .step(t, &robot, &Q, &assumed, &Isometry3::identity(), Some(&env))
                    .unwrap();
                statuses.push(cmd.status);
            }
            // The default dropout limit is 0.5 s.
            assert_eq!(statuses[49], ControllerStatus::Hold, "sigma {sigma_mm}");
            assert_eq!(statuses[51], ControllerStatus::Stopped, "sigma {sigma_mm}");
        }
    }

    #[test]
    fn a_camera_clock_ahead_beyond_the_tolerance_neither_locks_nor_tracks() {
        let (robot, assumed, env) = seam_setup();
        // On the lock goal, so that every accepted frame counts towards the lock.
        let obs = env.payload.as_ref().unwrap();
        let on_goal = Isometry3::from_parts(
            Vector3::from(obs.surface_point_world_m).into(),
            desired_surface_camera_rotation(Vector3::x(), Vector3::z()),
        ) * Isometry3::translation(0.0, 0.0, -0.35);
        let mut search = searching(10.0);
        let mut track = Surface3dController::new(Surface3dControlConfig::default());
        for i in 0..=60_u32 {
            let t = f64::from(i) * 0.01;
            let env = ObservationEnvelope {
                seq: u64::from(i / 5),
                capture_time_s: f64::from(i / 5) * 0.05 + 0.06,
                ..env.clone()
            };
            let step = |c: &mut Surface3dController| {
                c.step(t, &robot, &Q, &assumed, &on_goal, Some(&env))
                    .unwrap()
            };
            assert_eq!(step(&mut search).status, ControllerStatus::Searching);
            assert_eq!(search.consecutive_lock_frames, 0, "t = {t}");
            let cmd = step(&mut track);
            assert_eq!(cmd.status == ControllerStatus::Stopped, i >= 50, "t = {t}");
            assert!(cmd.joint_vel_rad_s.iter().all(|v| *v == 0.0), "t = {t}");
        }
    }

    #[test]
    fn a_control_clock_that_jumps_back_stops_a_search() {
        let (robot, assumed, _) = seam_setup();
        let mut ctrl = searching(8.0);
        let pose = Isometry3::identity();
        let mut step = |t: f64| ctrl.step(t, &robot, &Q, &assumed, &pose, None).unwrap();
        assert_eq!(step(5.0).status, ControllerStatus::Searching);
        assert_eq!(step(4.0).status, ControllerStatus::Hold);
        assert_eq!(step(4.4).status, ControllerStatus::Hold);
        // The default dropout limit is 0.5 s.
        assert_eq!(step(4.6).status, ControllerStatus::Stopped);
    }

    #[test]
    fn the_controllers_own_speed_limits_are_reported() {
        let (robot, assumed, env) = seam_setup();
        let far = Isometry3::translation(0.0, 0.3, 0.0);
        let step = |mut c: Surface3dController, obs| {
            c.step(0.01, &robot, &Q, &assumed, &far, obs).unwrap()
        };
        // A phase of its own keeps its status, and the reason names the limit.
        let cmd = step(searching(1.0), Some(&env));
        assert_eq!(cmd.status, ControllerStatus::Searching);
        assert!(cmd.reason.unwrap().contains("speed limit"));
        let mut approach = searching(1.0);
        approach.set_approach_target(Isometry3::identity());
        let cmd = step(approach, None);
        assert_eq!(cmd.status, ControllerStatus::Approaching);
        assert!(cmd.reason.unwrap().contains("speed limit"));
        // Tracking, with a tool that stands 100 mm beside a known seam.
        let mut follower = Follower::new();
        follower.show(&seam_along_x(13));
        follower.camera.translation.vector += Vector3::new(0.012, 0.1, 0.0);
        let cmd = follower.show(&[[0.421, 0.0, 0.0]]);
        assert_eq!(cmd.status, ControllerStatus::LimitSaturated);
        assert!(cmd.reason.unwrap().contains("speed limit"));
    }

    #[test]
    fn reset_starts_the_lock_count_again() {
        let (robot, assumed, env) = seam_setup();
        let mut ctrl = searching(8.0);
        let obs = env.payload.as_ref().unwrap();
        let on_goal = Isometry3::from_parts(
            (Vector3::from(obs.surface_point_world_m) + Vector3::z() * 0.35).into(),
            desired_surface_camera_rotation(Vector3::x(), Vector3::z()),
        );
        let _ = ctrl
            .step(0.0, &robot, &Q, &assumed, &on_goal, Some(&env))
            .unwrap();
        assert_eq!(ctrl.consecutive_lock_frames, 1);
        ctrl.reset_safety();
        assert_eq!(ctrl.consecutive_lock_frames, 0);
    }

    /// Straight seam along the world's x axis from x = 0.4 m, one point every 1.6 mm.
    fn seam_along_x(n: u32) -> Vec<[f64; 3]> {
        (0..n)
            .map(|i| [0.4 + 0.0016 * f64::from(i), 0.0, 0.0])
            .collect()
    }

    /// A follower whose tool stands still at x = 0.4 m, at the desired stand-off and aligned with
    /// the world's x axis, while the profiles come in at 20 Hz.
    struct Follower {
        ctrl: Surface3dController,
        camera: Isometry3<f64>,
        /// Direction of the lit line.
        across: [f64; 3],
        frame: u32,
    }

    impl Follower {
        fn new() -> Self {
            Self {
                ctrl: Surface3dController::new(Surface3dControlConfig::default()),
                camera: Isometry3::from_parts(
                    Vector3::new(0.4, 0.0, 0.35).into(),
                    desired_surface_camera_rotation(Vector3::x(), Vector3::z()),
                ),
                across: [0.0, 1.0, 0.0],
                frame: 0,
            }
        }

        /// The command after the seam points `points_m`, one per frame.
        fn show(&mut self, points_m: &[[f64; 3]]) -> RobotCommand {
            let (robot, assumed, mut env) = seam_setup();
            let mut last = None;
            for p in points_m {
                self.frame += 1;
                let t = 0.05 * f64::from(self.frame);
                env.seq = u64::from(self.frame);
                env.capture_time_s = t;
                let obs = env.payload.as_mut().unwrap();
                obs.lit_point_world_m = *p;
                obs.surface_point_world_m = *p;
                obs.across_world = self.across;
                last = Some(
                    self.ctrl
                        .step(t, &robot, &Q, &assumed, &self.camera, Some(&env))
                        .unwrap(),
                );
            }
            last.unwrap()
        }
    }

    fn turn_rate(cmd: &RobotCommand) -> f64 {
        let [_, _, _, x, y, z] = cmd.tcp_twist_base;
        Vector3::new(x, y, z).norm()
    }

    #[test]
    fn no_direction_survives_a_stop_a_reset_or_a_new_approach() {
        let measured = Some(SeamDirectionSource::Measured);
        let stated = Some(SeamDirectionSource::StatedDirection);
        // The part was moved by 50 mm, and one frame of it is seen afterwards.
        let moved = [[0.4, 0.05, 0.0]];
        let fresh = Follower::new().show(&moved).tcp_twist_base;
        for watchdog in [true, false] {
            let mut follower = Follower::new();
            follower.show(&seam_along_x(13));
            assert_eq!(follower.ctrl.seam_direction_source(), measured);
            assert!(follower.ctrl.seam_direction().is_some());
            if watchdog {
                follower.ctrl.report_watchdog_fault("test".to_owned());
                assert_eq!(follower.ctrl.seam_direction(), None);
            }
            follower.ctrl.reset_safety();
            assert_eq!(follower.ctrl.seam_direction(), None);
            assert_eq!(follower.ctrl.seam_direction_source(), None);
            let cmd = follower.show(&moved);
            assert_eq!(cmd.tcp_twist_base, fresh);
            assert_eq!(follower.ctrl.seam_direction_source(), stated);
            assert_eq!(follower.ctrl.seam_direction(), None);
        }
        let mut follower = Follower::new();
        follower.show(&seam_along_x(13));
        let pose = follower.camera;
        follower.ctrl.set_approach_target(pose);
        assert_eq!(follower.ctrl.seam_direction(), None);
        assert_eq!(follower.ctrl.seam_direction_source(), None);
    }

    #[test]
    fn the_tracker_gets_only_a_measured_direction() {
        let points = &seam_along_x(30)[11..23];
        // Tools that are turned to either side show the same places, but state another direction.
        // With its sigma of 10 degrees it would pull a measured one.
        let [left, ahead, right] = [-20.0_f64, 0.0, 20.0].map(|turn_deg| {
            let mut follower = Follower::new();
            let turn = UnitQuaternion::from_axis_angle(&Vector3::z_axis(), turn_deg.to_radians());
            follower.camera.rotation = turn * follower.camera.rotation;
            follower.across = (turn * Vector3::y()).into();
            for p in points {
                follower.show(&[*p]);
                // Before it is known there is none, although a line fits through the samples.
                let known =
                    follower.ctrl.seam_direction_source() == Some(SeamDirectionSource::Measured);
                assert_eq!(follower.ctrl.seam_direction().is_some(), known);
            }
            assert!(follower.ctrl.history.len() > 6);
            Vector3::from(follower.ctrl.seam_direction().unwrap().direction_world)
        });
        for turned in [left, right] {
            let apart_deg = turned.angle(&ahead).to_degrees();
            assert!(apart_deg < 0.05, "{apart_deg} degrees");
        }
    }

    #[test]
    fn a_long_loss_on_the_way_to_the_seam_forgets_its_samples() {
        let measured = Some(SeamDirectionSource::Measured);
        let stated = Some(SeamDirectionSource::StatedDirection);
        // The default dropout limit is 0.5 s, 10 frames.
        for (lost_frames, source) in [(8, measured), (12, stated)] {
            let mut follower = Follower::new();
            let camera = follower.camera;
            follower.ctrl.set_approach_target(camera);
            // 10 mm to the side, so that the tool does not lock on the seam.
            let aside: Vec<_> = seam_along_x(13).iter().map(|p| [p[0], 0.01, 0.0]).collect();
            follower.show(&aside);
            assert_eq!(follower.ctrl.seam_direction_source(), measured);
            follower.frame += lost_frames;
            follower.show(&[[0.4, 0.02, 0.0]]);
            assert_ne!(follower.ctrl.phase(), LaserGuidancePhase::Tracking);
            assert_eq!(
                follower.ctrl.seam_direction_source(),
                source,
                "{lost_frames} frames"
            );
        }
    }

    #[test]
    fn a_loss_that_stops_the_arm_forgets_the_direction() {
        let (robot, assumed, _) = seam_setup();
        let mut follower = Follower::new();
        follower.show(&seam_along_x(13));
        // The default dropout limit is 0.5 s.
        for (t, status) in [
            (0.7, ControllerStatus::Hold),
            (1.3, ControllerStatus::Stopped),
        ] {
            let cmd = follower
                .ctrl
                .step(t, &robot, &Q, &assumed, &follower.camera, None)
                .unwrap();
            assert_eq!(cmd.status, status);
        }
        assert_eq!(follower.ctrl.seam_direction(), None);
    }

    #[test]
    fn until_the_direction_is_known_the_tool_only_advances_and_says_so() {
        // The stripe is 18 mm ahead and 1 mm to the side.
        let points: Vec<[f64; 3]> = (0..12)
            .map(|i| [0.418 + 0.0016 * f64::from(i), 1e-3, 0.0])
            .collect();
        let mut follower = Follower::new();
        let cmd = follower.show(&points[..5]);
        assert_eq!(cmd.status, ControllerStatus::Tracking);
        assert!(cmd.reason.unwrap().contains("stated direction"));
        let [vx, vy, vz, ..] = cmd.tcp_twist_base;
        assert!(turn_rate(&Follower::new().show(&points[..5])) < 1e-9);
        // Along the seam at the feed of 32 mm/s, and towards it with the gain of 5/s.
        assert!((vx - 0.032).abs() < 1e-6 && (vy - 0.005).abs() < 1e-6 && vz.abs() < 1e-9);
        let cmd = follower.show(&points[5..]);
        assert_eq!(cmd.reason, None);
        let direction = follower.ctrl.seam_direction().unwrap();
        assert!(direction.sigma_deg < 1.5 && direction.direction_world[0] > 0.9999);
    }

    #[test]
    fn the_way_along_the_stated_direction_ends_after_18_mm() {
        // The stripe shows the same place in every frame, so that no direction comes.
        let place = [[0.43, 0.0, 0.0]];
        for (travel_mm, status) in [
            (17.9, ControllerStatus::Tracking),
            (18.1, ControllerStatus::Stopped),
        ] {
            let mut follower = Follower::new();
            follower.show(&place);
            follower.camera.translation.vector.x += mm_to_m(travel_mm);
            let cmd = follower.show(&place);
            assert_eq!(cmd.status, status, "{travel_mm} mm");
            let stopped = status == ControllerStatus::Stopped;
            assert_eq!(
                cmd.stop_cause,
                stopped.then_some(StopCause::DirectionUnknown)
            );
            let reason = cmd.reason.unwrap();
            assert!(reason.contains("stated direction"), "{reason}");
            assert_eq!(reason.contains("too few points"), stopped, "{reason}");
        }
    }

    #[test]
    fn a_tool_without_enough_samples_around_it_holds_before_it_stops() {
        let mut follower = Follower::new();
        follower.show(&seam_along_x(13));
        follower.ctrl.history.truncate(2);
        // The default dropout limit is 0.5 s, 10 frames.
        let here = [[0.4, 0.0, 0.0]];
        for _ in 0..10 {
            let cmd = follower.show(&here);
            assert_eq!(cmd.status, ControllerStatus::Hold, "{:?}", cmd.reason);
            assert!(cmd.reason.unwrap().contains("too few profiles"));
            assert!(cmd.joint_vel_rad_s.iter().all(|v| *v == 0.0));
        }
        let cmd = follower.show(&[here[0], here[0]]);
        assert_eq!(cmd.stop_cause, Some(StopCause::DirectionUnknown));

        // The time counts from the last place that was found.
        let mut follower = Follower::new();
        follower.show(&seam_along_x(13));
        for _ in 0..3 {
            let samples = follower.ctrl.history.clone();
            follower.ctrl.history.truncate(2);
            assert_eq!(follower.show(&[here[0]; 6]).status, ControllerStatus::Hold);
            follower.ctrl.history = samples;
            assert_eq!(follower.show(&here).status, ControllerStatus::Tracking);
        }
    }

    #[test]
    fn a_loss_of_the_stripe_does_not_start_the_way_again() {
        // The same place in every frame, so that no direction comes, and a loss of 0.6 s after every
        // 0.3 s. That is longer than the 0.5 s after which the samples are dropped.
        let (robot, assumed, mut env) = seam_setup();
        let mut ctrl = searching(20.0);
        let mut camera = Isometry3::from_parts(
            Vector3::new(0.4, 0.0, 0.358).into(),
            desired_surface_camera_rotation(Vector3::x(), Vector3::z()),
        );
        ctrl.set_approach_target(camera);
        let mut seen_way_m = 0.0;
        let mut stop = None;
        for i in 0..1900_u32 {
            let seen = i % 90 < 30;
            env.seq = u64::from(i / 5);
            env.capture_time_s = 0.05 * f64::from(i / 5);
            env.arrival_time_s = env.capture_time_s;
            env.status = if seen {
                ObservationStatus::Valid
            } else {
                ObservationStatus::Lost
            };
            let t = 0.01 * f64::from(i);
            let cmd = ctrl
                .step(t, &robot, &Q, &assumed, &camera, Some(&env))
                .unwrap();
            if cmd.status == ControllerStatus::Stopped {
                stop = cmd.stop_cause;
                break;
            }
            let way = Vector3::from_row_slice(&cmd.tcp_twist_base[..3]) * 0.01;
            if seen {
                seen_way_m += way.x;
            }
            camera.translation.vector += way;
        }
        assert_eq!(stop, Some(StopCause::DirectionUnknown));
        assert!(seen_way_m < 0.019, "{:.1} mm", m_to_mm(seen_way_m));
    }

    #[test]
    fn a_slow_tool_measures_the_direction_too() {
        // 1 mm/s at 20 Hz: 0.05 mm per frame.
        let mut follower = Follower::new();
        let mut travel_mm = 0.0;
        while follower.ctrl.seam_direction_source() != Some(SeamDirectionSource::Measured) {
            travel_mm += 0.05;
            follower.camera.translation.vector.x = 0.4 + mm_to_m(travel_mm);
            let cmd = follower.show(&[[0.418 + mm_to_m(travel_mm), 0.0, 0.0]]);
            assert_eq!(cmd.status, ControllerStatus::Tracking, "{:?}", cmd.reason);
        }
        assert!(travel_mm < 12.0, "{travel_mm} mm");
    }

    #[test]
    fn after_a_pause_the_joints_speed_up_as_from_rest() {
        let (robot, assumed, mut env) = seam_setup();
        let most = rated_accelerations(&robot).unwrap();
        let mut follower = Follower::new();
        follower.show(&seam_along_x(13));
        let last_s = 0.05 * f64::from(follower.frame);
        let obs = env.payload.as_mut().unwrap();
        // 5 mm beside the tool, which asks for 25 mm/s to the side.
        obs.lit_point_world_m = [0.42, 0.005, 0.0];
        obs.surface_point_world_m = obs.lit_point_world_m;
        // One period of 10 ms, and then a pause of 5 s.
        let mut speeds = Vec::new();
        for t in [last_s + 0.01, last_s + 5.01] {
            env.seq += 100;
            env.capture_time_s = t;
            let camera = follower.camera;
            let cmd = follower
                .ctrl
                .step(t, &robot, &Q, &assumed, &camera, Some(&env))
                .unwrap();
            speeds = cmd.joint_vel_rad_s;
        }
        assert!(speeds.iter().any(|v| v.abs() > 0.0));
        for (v, a) in speeds.iter().zip(&most) {
            assert!(v.abs() <= 0.5 * a * 0.01 * 1.001, "{speeds:?} rad/s");
        }
    }

    #[test]
    fn a_tilt_within_the_error_of_the_direction_does_not_prevent_the_lock() {
        // The samples scatter by 0.25 mm, which leaves about 1 degree in the direction. The camera is
        // 0.9 degrees off, so 5.5 mm beside its place over a tool that is on the seam.
        let mut follower = Follower::new();
        let camera = follower.camera;
        follower.ctrl.set_approach_target(camera);
        let points: Vec<[f64; 3]> = (0..12_i32)
            .map(|i| {
                let off_m = if i % 2 == 0 { 0.25e-3 } else { -0.25e-3 };
                [0.418 + 0.0016 * f64::from(i), off_m, 0.0]
            })
            .collect();
        follower.show(&points);
        assert_eq!(
            follower.ctrl.seam_direction_source(),
            Some(SeamDirectionSource::Measured)
        );
        follower.ctrl.phase = LaserGuidancePhase::Approaching;
        follower.ctrl.consecutive_lock_frames = 0;
        let tool = follower.ctrl.process_point(&follower.camera);
        let tilt = UnitQuaternion::from_axis_angle(&Vector3::x_axis(), 0.9_f64.to_radians());
        follower.camera.rotation = tilt * follower.camera.rotation;
        let moved = follower.ctrl.process_point(&follower.camera) - tool;
        follower.camera.translation.vector -= moved;
        let cmd = follower.show(&[*points.last().unwrap(); 4]);
        assert_eq!(follower.ctrl.phase(), LaserGuidancePhase::Tracking);
        // The tool does not turn after an error of the direction.
        assert!(turn_rate(&cmd) < 1e-9, "{cmd:?}");
    }

    #[test]
    fn a_direction_that_noise_hides_slows_the_tool_down() {
        // Twelve places that scatter by 0.5 mm, or the same one twelve times.
        let off_mm = [
            0.6, -0.4, 0.1, -0.7, 0.5, 0.2, -0.6, 0.7, -0.1, -0.5, 0.4, -0.2,
        ];
        let noisy: Vec<[f64; 3]> = (0..12_u32)
            .zip(off_mm)
            .map(|(i, off_mm)| [0.418 + 0.0014 * f64::from(i), 1e-3 * off_mm, 0.0])
            .collect();
        let one = vec![[0.43, 0.0, 0.0]; 12];
        for (points, travel_mm, feed_mm_s) in [
            (&noisy, 11.9, 32.0),
            (&noisy, 12.1, 8.0),
            (&one, 12.1, 32.0),
        ] {
            let mut follower = Follower::new();
            follower.show(&points[..11]);
            follower.camera.translation.vector.x += mm_to_m(travel_mm);
            follower.show(&points[11..]);
            let feed = m_to_mm(follower.ctrl.last_commanded_speed_m_s());
            assert!(
                (feed - feed_mm_s).abs() < 1e-9,
                "{travel_mm} mm: {feed} mm/s"
            );
        }
    }

    #[test]
    fn a_stated_direction_may_be_wrong_by_30_degrees() {
        for (angle_deg, status) in [
            (30.0_f64, ControllerStatus::Tracking),
            (-30.0, ControllerStatus::Tracking),
            // The direction becomes known with a sigma of at most 1 degree.
            (32.1, ControllerStatus::Stopped),
            (-32.1, ControllerStatus::Stopped),
        ] {
            let (sin, cos) = angle_deg.to_radians().sin_cos();
            let points: Vec<[f64; 3]> = (0..13)
                .map(|i| {
                    let s = 0.0016 * f64::from(i);
                    [0.418 + s * cos, s * sin, 0.0]
                })
                .collect();
            let mut follower = Follower::new();
            // A stop is latched, so that the last command shows it.
            let cmd = follower.show(&points);
            let stopped = cmd.status == ControllerStatus::Stopped;
            assert_eq!(stopped, status == ControllerStatus::Stopped, "{angle_deg}");
            if stopped {
                let reason = cmd.reason.unwrap();
                assert!(reason.contains("32.1 deg from the stated"), "{reason}");
            }
        }
    }

    #[test]
    fn the_approach_dwell_counts_from_the_start_of_the_approach() {
        let (robot, assumed, _) = seam_setup();
        let mut ctrl = searching(5.0);
        let pose = Isometry3::identity();
        ctrl.set_approach_target(pose);
        // The clock of a cell that has been running for a while.
        for (t, phase) in [
            (100.0, LaserGuidancePhase::Approaching),
            (100.25, LaserGuidancePhase::Approaching),
            (100.35, LaserGuidancePhase::Searching),
        ] {
            ctrl.step(t, &robot, &Q, &assumed, &pose, None).unwrap();
            assert_eq!(ctrl.phase(), phase, "t = {t}");
        }
    }

    /// What the tool does at the start: the largest values on the way.
    #[derive(Debug, Default)]
    struct Start {
        turn_rad_s: f64,
        /// Largest acceleration of a joint that a command asks for.
        joint_rad_s2: f64,
        stripe_back_mm: f64,
        tilt_deg: f64,
        /// Distance beside the seam before its direction is known, and after.
        beside_before_mm: f64,
        beside_after_mm: f64,
        /// Way of the tool when the direction becomes known, and its distance beside the seam then.
        known_after_mm: Option<f64>,
        beside_when_known_mm: Option<f64>,
        /// Lowest height of the tool over the panel before the direction is known.
        lowest_before_mm: Option<f64>,
        /// Way of the tool along the stated direction until the measured one is known.
        advance_mm: f64,
        /// Whether the direction was known at the lock.
        known_at_lock: Option<bool>,
        /// Frames in which the seam was outside the image.
        unseen: u32,
        stopped: Option<String>,
    }

    /// Where the tool of [`follow`] starts.
    #[derive(Clone, Copy)]
    struct From {
        beside_m: f64,
        above_m: f64,
        /// Whether the tool first has to approach the seam and lock on it.
        approach: bool,
    }

    /// Follows a groove 3.5 mm deep along the world's x axis, on a panel that curves down with
    /// `radius_m` along it, for `way_m`. The tool starts on the seam and looks along the normal,
    /// but the task states a direction that is `stated_error_deg` off. The samples have no noise.
    fn start_on_a_panel(radius_m: f64, stated_error_deg: f64, way_m: f64) -> Start {
        let at_the_seam = From {
            beside_m: 0.0,
            above_m: 0.0,
            approach: false,
        };
        let start = follow(at_the_seam, radius_m, stated_error_deg, way_m);
        assert_eq!(start.stopped, None);
        start
    }

    /// The same from another place, until the tool stops.
    fn follow(from: From, radius_m: f64, stated_error_deg: f64, way_m: f64) -> Start {
        const DT_S: f64 = 0.01;
        let (robot, assumed, mut env) = seam_setup();
        let cfg = Surface3dControlConfig {
            search_enabled: from.approach,
            search_timeout_s: 5.0,
            ..Surface3dControlConfig::default()
        };
        let normal_at = |s_m: f64| {
            let (sin, cos) = (s_m / radius_m).sin_cos();
            Vector3::new(sin, 0.0, cos)
        };
        let place = |s_m: f64, depth_m: f64| {
            normal_at(s_m) * (radius_m - depth_m) - Vector3::z() * radius_m
        };
        let sheet = LaserPlaneCalibration::default();
        let sheet_normal = Vector3::from_row_slice(&sheet.normal_cam);
        let (sin, cos) = stated_error_deg.to_radians().sin_cos();
        let stated = Vector3::new(cos, sin, 0.0);
        let mut camera = Isometry3::from_parts(
            Vector3::new(0.0, from.beside_m, cfg.camera_standoff_m() + from.above_m).into(),
            desired_surface_camera_rotation(stated, Vector3::z()),
        );
        let mut ctrl = Surface3dController::new(cfg);
        if from.approach {
            ctrl.set_approach_target(camera);
        }
        let first_tool = Vector3::new(0.0, from.beside_m, from.above_m);
        let mut start = Start::default();
        let mut last_joints = vec![0.0; Q.len()];
        let (_, jacobian) = robot.tcp_jacobian(&Q);
        let mut stripe_m = f64::NEG_INFINITY;
        let steps = (way_m / (cfg.nominal_speed_m_s * DT_S)) as u32;
        for i in 0..steps {
            let t = f64::from(i) * DT_S;
            if i % 5 == 0 {
                // Where the light sheet cuts the line `depth_m` below the seam, by bisection.
                let cut = |depth_m: f64| {
                    let side = |s_m: f64| {
                        let p = camera.inverse_transform_point(&place(s_m, depth_m).into());
                        sheet_normal.dot(&p.coords) + sheet.offset_m
                    };
                    let (mut lo, mut hi) = (-0.02, 0.10);
                    assert!(side(lo) * side(hi) < 0.0, "the sheet misses the seam");
                    for _ in 0..50 {
                        let mid = 0.5 * (lo + hi);
                        if side(mid) * side(lo) > 0.0 {
                            lo = mid;
                        } else {
                            hi = mid;
                        }
                    }
                    lo
                };
                let s_m = cut(0.0);
                start.stripe_back_mm = start.stripe_back_mm.max(1e3 * (stripe_m - s_m));
                stripe_m = stripe_m.max(s_m);
                let on_seam = place(s_m, 0.0);
                let lit = place(cut(0.0035), 0.0035);
                let across = (camera.rotation * sheet_normal)
                    .cross(&normal_at(s_m))
                    .normalize();
                env.seq = u64::from(i);
                env.capture_time_s = t;
                env.arrival_time_s = t;
                let obs = env.payload.as_mut().unwrap();
                obs.lit_point_world_m = lit.into();
                obs.surface_point_world_m =
                    (on_seam + across * (lit - on_seam).dot(&across)).into();
                obs.across_world = across.into();
                let seen = camera.inverse_transform_point(&lit.into());
                let half_height = 240.0 / 1000.0;
                if (seen.y / seen.z).abs() < half_height {
                    env.status = ObservationStatus::Valid;
                } else {
                    env.status = ObservationStatus::Lost;
                    start.unseen += 1;
                }
            }
            let cmd = ctrl
                .step(t, &robot, &Q, &assumed, &camera, Some(&env))
                .unwrap();
            if cmd.status == ControllerStatus::Stopped {
                start.stopped = cmd.reason;
                break;
            }
            // The motion that the joints make.
            let twist = &jacobian * nalgebra::DVector::from_vec(cmd.joint_vel_rad_s.clone());
            let (velocity, turn) = (twist.fixed_rows::<3>(0), twist.fixed_rows::<3>(3));
            let turn = turn.into_owned();
            start.turn_rad_s = start.turn_rad_s.max(turn.norm());
            if !from.approach {
                for (now, last) in cmd.joint_vel_rad_s.iter().zip(&last_joints) {
                    start.joint_rad_s2 = start.joint_rad_s2.max((now - last).abs() / DT_S);
                }
            }
            last_joints = cmd.joint_vel_rad_s;
            // The camera sits at the tool flange in this set-up.
            camera.translation.vector += velocity * DT_S;
            camera.rotation = UnitQuaternion::from_scaled_axis(turn * DT_S) * camera.rotation;
            let axis = camera.rotation * -Vector3::z();
            let tool = camera.translation.vector - axis * cfg.camera_standoff_m();
            let normal = (tool + Vector3::z() * radius_m).normalize();
            start.tilt_deg = start.tilt_deg.max(axis.angle(&normal).to_degrees());
            let beside_mm = m_to_mm(tool.y.abs());
            let known = ctrl.seam_direction_source() == Some(SeamDirectionSource::Measured);
            if ctrl.phase() == LaserGuidancePhase::Tracking {
                start.known_at_lock.get_or_insert(known);
            }
            if !known {
                start.advance_mm = m_to_mm((tool - first_tool).dot(&stated));
                let height_mm = m_to_mm((tool + Vector3::z() * radius_m).norm() - radius_m);
                let lowest = start.lowest_before_mm.get_or_insert(height_mm);
                *lowest = lowest.min(height_mm);
            }
            if known {
                start.known_after_mm.get_or_insert(m_to_mm(tool.x));
                start.beside_when_known_mm.get_or_insert(beside_mm);
                start.beside_after_mm = start.beside_after_mm.max(beside_mm);
            } else {
                start.beside_before_mm = start.beside_before_mm.max(beside_mm);
            }
        }
        start
    }

    #[test]
    fn on_the_way_to_the_first_sample_the_tool_does_not_lean_away_from_a_curved_panel() {
        // The first sample is 18 mm ahead, where a panel with a radius of 280 mm is inclined by
        // 3.7 degrees. A tool that takes over the frame of the sample at once leans away from the
        // panel, and its stripe runs back over the panel. Until the direction is known the tool
        // keeps its orientation, and the panel turns by 1.6 degrees under it in the first 8 mm.
        let start = start_on_a_panel(0.28, 0.0, 0.018);
        assert!(
            start.tilt_deg <= 2.0 && start.stripe_back_mm <= 1.0,
            "{start:?}"
        );
    }

    #[test]
    fn a_tool_beside_the_seam_closes_the_gap_before_the_direction_is_known() {
        // The gain of 5/s leaves 3 mm * exp(-5 * 0.28) = 0.74 mm after 0.28 s, and a little more
        // because the joints have to speed up. A tool that only aims at the first place that it
        // sees, 18 mm ahead, is still 1.5 mm beside the seam.
        for beside_m in [0.003, -0.003] {
            let from = From {
                beside_m,
                above_m: 0.0,
                approach: false,
            };
            let start = follow(from, 1e3, 0.0, 0.05);
            assert!(
                start.beside_when_known_mm.is_some_and(|mm| mm < 1.0),
                "{start:?}"
            );
        }
    }

    #[test]
    fn on_the_way_to_the_seam_the_tool_measures_its_direction() {
        // 40 mm beside the seam and 8 mm above it, as after a look from overhead. The tool may use
        // up 18 mm of the seam for the direction, before and after the lock together, and does not
        // come down before it knows it.
        for error_deg in [0.0, 10.0, 30.0, -30.0] {
            for beside_m in [0.04, -0.04] {
                let from = From {
                    beside_m,
                    above_m: 0.008,
                    approach: true,
                };
                let start = follow(from, 1e3, error_deg, 0.08);
                println!("approach, {error_deg} degrees off, {beside_m} m beside: {start:?}");
                assert_eq!(start.stopped, None);
                assert_eq!(start.known_at_lock, Some(true), "{start:?}");
                assert!(start.advance_mm < 18.0, "{start:?}");
                assert!(start.lowest_before_mm.unwrap() > 7.9, "{start:?}");
                assert_eq!(start.unseen, 0, "{start:?}");
            }
        }
    }

    #[test]
    fn the_advance_does_not_slow_the_way_to_the_seam_down() {
        // Across each other, 32 mm/s leave 136 mm/s of the limit of 140.
        let (first, rest) = (Vector3::new(0.032, 0.0, 0.0), Vector3::new(0.0, 0.2, 0.0));
        let share = share_within(&first, &rest, 0.14);
        assert!((share * 0.2 - 0.1363).abs() < 1e-4, "{share}");
        assert!(((first + rest * share).norm() - 0.14).abs() < 1e-12);
        let small = Vector3::new(0.0, 0.01, 0.0);
        assert!((share_within(&first, &small, 0.14) - 1.0).abs() < 1e-12);
        assert!(share_within(&(first * 10.0), &rest, 0.14).abs() < 1e-12);
    }

    #[test]
    fn the_way_without_a_direction_is_counted_over_approach_and_tracking_together() {
        // Every sample is at the same place, so there is never a direction.
        let (robot, assumed, mut env) = seam_setup();
        let mut ctrl = searching(5.0);
        let mut camera = Isometry3::from_parts(
            Vector3::new(0.4, 0.0, 0.35).into(),
            desired_surface_camera_rotation(Vector3::x(), Vector3::z()),
        );
        ctrl.set_approach_target(camera);
        let mut locked_at_m = None;
        for i in 0..200_u32 {
            let t = 0.01 * f64::from(i);
            env.seq = u64::from(i / 5);
            env.capture_time_s = 0.05 * f64::from(i / 5);
            env.arrival_time_s = env.capture_time_s;
            let cmd = ctrl
                .step(t, &robot, &Q, &assumed, &camera, Some(&env))
                .unwrap();
            if cmd.status == ControllerStatus::Stopped {
                break;
            }
            let v = Vector3::from_row_slice(&cmd.tcp_twist_base[..3]);
            camera.translation.vector += v * 0.01;
            if ctrl.phase() == LaserGuidancePhase::Tracking {
                locked_at_m.get_or_insert(camera.translation.x - 0.4);
            }
        }
        let way_m = camera.translation.x - 0.4;
        assert!(locked_at_m.is_some_and(|m| m > 0.002), "{locked_at_m:?}");
        assert!((0.018..0.0185).contains(&way_m), "stopped after {way_m} m");
    }

    #[test]
    fn a_hold_or_a_stop_is_not_slowed_down_by_the_limit_of_the_joints() {
        for (wait_s, status) in [
            (0.30, ControllerStatus::Hold),
            (0.90, ControllerStatus::Stopped),
        ] {
            let mut follower = Follower::new();
            // The seam is 20 mm to the side, so that a joint moves faster than the limit would let it
            // stop within one period of 10 ms.
            let aside = seam_along_x(13).into_iter().map(|[x, _, z]| [x, 0.02, z]);
            let moving = follower.show(&aside.collect::<Vec<_>>());
            let most = rated_accelerations(&ur5e_model()).unwrap();
            let fast = |(v, a): (&f64, &f64)| v.abs() > 0.5 * a * 0.01;
            assert!(
                moving.joint_vel_rad_s.iter().zip(&most).any(fast),
                "{moving:?}"
            );
            // No new frame arrives.
            let (robot, assumed, mut env) = seam_setup();
            env.seq = u64::from(follower.frame);
            env.capture_time_s = 0.05 * f64::from(follower.frame);
            env.arrival_time_s = env.capture_time_s;
            let seen_s = env.capture_time_s;
            let mut last = moving;
            for i in 1..=(wait_s / 0.01) as u32 {
                let t = seen_s + 0.01 * f64::from(i);
                last = follower
                    .ctrl
                    .step(t, &robot, &Q, &assumed, &follower.camera, Some(&env))
                    .unwrap();
                if last.status == ControllerStatus::Hold {
                    assert_eq!(last.joint_vel_rad_s, vec![0.0; 6]);
                }
            }
            assert_eq!(last.status, status, "{:?}", last.reason);
            assert_eq!(last.joint_vel_rad_s, vec![0.0; 6]);
        }
    }

    #[test]
    fn no_command_asks_a_joint_for_more_than_it_can_do() {
        // The joints cannot jump to a speed. While each of them speeds up in its own time, the
        // process point leaves the seam. The arm accelerates its joints with 5 rad/s² at most.
        let start = start_on_a_panel(1e3, 10.0, 0.03);
        assert!(start.turn_rad_s > 0.2, "{start:?}");
        assert!(start.joint_rad_s2 < 2.6, "{start:?}");
    }

    #[test]
    fn a_wrong_stated_direction_moves_the_tool_by_less_than_the_width_of_a_groove() {
        // The tool goes to the first place that it sees, and that is beside the seam by
        // 3.5 mm * tan(35 degrees) * sin(error): 0.43 mm at 10 degrees and 1.23 mm at 30. Along the
        // stated direction itself it would be 1.4 and 4 mm beside the seam after 8 mm. The next
        // places are allowed 5 percent more.
        for (error_deg, limit_mm) in [(0.0, 0.01), (10.0, 0.45), (30.0, 1.29), (-30.0, 1.29)] {
            let start = start_on_a_panel(1e3, error_deg, 0.05);
            println!("stated direction {error_deg} degrees off: {start:?}");
            assert!(start.known_after_mm.is_some_and(|mm| mm < 18.0));
            assert!(
                start.beside_before_mm <= limit_mm && start.beside_after_mm <= limit_mm,
                "{error_deg} degrees: {start:?}"
            );
        }
    }

    #[test]
    fn frames_of_a_tool_at_rest_do_not_give_the_seam_direction() {
        // Before the arm moves, the frames differ by noise only: 0.05 mm across the seam.
        let points: Vec<[f64; 3]> = (0..40)
            .map(|i| [0.418, if i % 2 == 0 { 0.05e-3 } else { -0.05e-3 }, 0.0])
            .collect();
        let mut follower = Follower::new();
        assert!(turn_rate(&follower.show(&points)) < 1e-9);
        assert_eq!(
            follower.ctrl.seam_direction_source(),
            Some(SeamDirectionSource::StatedDirection)
        );
    }

    #[test]
    fn the_noise_of_neighbouring_samples_does_not_turn_the_tool() {
        // 1.6 mm of travel between two frames, and 0.05 mm of noise across the seam: the line
        // through two neighbours is up to 3.6 degrees off. The tool works at 0.41 m.
        let points: Vec<[f64; 3]> = (0..13)
            .map(|i| {
                let y_mm = if i % 2 == 0 { 0.05 } else { -0.05 };
                [0.4 + 0.0016 * f64::from(i), y_mm * 1e-3, 0.0]
            })
            .collect();
        let mut follower = Follower::new();
        follower.camera.translation.vector.x = 0.41;
        let turn_rad_s = turn_rate(&follower.show(&points));
        let gain_ori = Surface3dControlConfig::default().gain_ori;
        assert!(
            turn_rad_s <= gain_ori * 0.41_f64.to_radians(),
            "turns at {turn_rad_s:.3} rad/s"
        );
    }

    #[test]
    fn a_turn_keeps_the_process_point_on_the_seam() {
        // The tool is on the seam and turned by 5 degrees about the normal and 3 about its own x
        // axis. Its camera has to move, but the process point only advances.
        let mut follower = Follower::new();
        follower.show(&seam_along_x(13));
        let tool = Vector3::new(0.41, 0.0, 0.0);
        let turn = UnitQuaternion::from_scaled_axis(Vector3::new(
            3.0_f64.to_radians(),
            0.0,
            5.0_f64.to_radians(),
        ));
        let aligned = desired_surface_camera_rotation(Vector3::x(), Vector3::z());
        let rotation = turn * aligned;
        let axis = rotation * Vector3::z();
        follower.camera = Isometry3::from_parts((tool - axis * 0.35).into(), rotation);
        let cmd = follower.show(&[[0.421, 0.0, 0.0]]);
        // The camera sits at the tool flange in this set-up.
        let [vx, vy, vz, wx, wy, wz] = cmd.tcp_twist_base;
        let turn_rate = Vector3::new(wx, wy, wz);
        let v_tool = Vector3::new(vx, vy, vz) + turn_rate.cross(&(axis * 0.35));
        assert!(turn_rate.norm() > 0.1, "{turn_rate:?}");
        assert!((v_tool - Vector3::x() * 0.032).norm() < 1e-4, "{v_tool:?}");
    }
}
