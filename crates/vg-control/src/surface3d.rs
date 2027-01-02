//! 6-DOF calibrated 3D surface & seam-following controller (`p_d(u) = r(u) + d * n(u)`),
//! supporting look-ahead tool offset buffering, adaptive welding speed, wrist blind search,
//! and overhead-guided coarse approach.

use std::collections::VecDeque;

use etendue_kinematics::RobotModel;
use nalgebra::{Isometry3, Matrix3, Rotation3, UnitQuaternion, Vector3};
use serde::{Deserialize, Serialize};
use vg_core::{
    AssumedCalibration, ControllerStatus, LocalSurfaceSeamObservation, ObservationEnvelope,
    RobotCommand, StopCause,
};

use crate::contour::DEFAULT_STANDOFF_M;
use crate::error::{Result, check_joints};
use crate::jacobian::{DlsConfig, DlsVelocityResolver, camera_twist_to_tcp_base_twist};
use crate::safety::{Halt, SafetyConfig, SafetyMonitor};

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
    /// When the arm holds and when it stops: limits on the age of an observation and on the time without
    /// one.
    pub safety: SafetyConfig,
    /// From a camera velocity to joint velocities.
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
    /// moves (mm). A seam that is less certain counts as not seen, also in the search and the approach.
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

/// Why a seam along `seam` is not the one that is meant by the direction `travel`, both unit vectors.
/// Its sign says nothing.
fn runs_elsewhere(seam: &Vector3<f64>, travel: &Vector3<f64>) -> Option<String> {
    let turn_rad = seam.dot(travel).abs().min(1.0).acos();
    (turn_rad > MAX_SEAM_TURN_RAD).then(|| {
        format!(
            "the direction of the seam differs by {:.0} deg from the direction of travel (limit {:.0} deg)",
            turn_rad.to_degrees(),
            MAX_SEAM_TURN_RAD.to_degrees()
        )
    })
}

#[derive(Clone, Copy, Debug)]
struct SeamSample3D {
    pt: Vector3<f64>,
    tangent: Vector3<f64>,
    normal: Vector3<f64>,
    groove_area_mm2: f64,
}

/// Shortest approach (s) before the search may start, so that a camera that begins at the approach
/// target first waits for a frame that may already show the seam.
const APPROACH_DWELL_S: f64 = 0.3;
/// How near the camera has to be to the approach target for the search to start (m, rad). The turn is
/// that of 3 degrees.
const ARRIVAL_M: f64 = 0.008;
const ARRIVAL_RAD: f64 = 0.052;
/// How near the heading of the camera has to come to the direction of the approach target before an
/// observation may pull the camera in or lock (rad, 5 degrees). It is a little more than the turn that
/// may be left at the arrival, so that a search after it can lock.
const MAX_HEADING_RAD: f64 = 0.087;
/// Largest angle between a seam and the direction of the approach target at which the seam counts as the
/// one that is meant (rad, 30 degrees). The target may come from the long axis of a level panel. The seam
/// of the simulated curved panel leaves that by 10 degrees, and a panel may be bent more.
const MAX_SEAM_TURN_RAD: f64 = 0.524;

/// Shortest chord through two seam samples whose direction counts as measured (m).
///
/// The same span as the chord of the profile tracker, so that both have a measured direction after
/// the same travel; it is not tuned. On a clean image a sample is up to 0.07 mm off across the seam
/// (1 sigma), which turns the chord by sqrt(2) * 0.07 / 14 = 0.4 degrees (1 sigma, so 1.1 degrees
/// in the worst of 300 chords). With spatter it is 0.26 mm and 1.5 degrees. The neighbour of a
/// sample is 1.6 mm away at 20 Hz and 32 mm/s, where 0.07 mm gives 3.5 degrees, and next to it
/// while the arm is at rest.
const DIRECTION_BASELINE_M: f64 = 0.014;

/// The direction in which the arm is to go along the seam, and what is known of the seam in it.
#[derive(Clone, Debug)]
struct Travel {
    /// Unit vector in the world: the direction of the approach target, and once the seam was found to run
    /// along it, the one that was measured last. Only a new target sets it anew; no reset clears it.
    reference: Vector3<f64>,
    seam: SeamCheck,
}

/// Comparison of the seam with [`Travel::reference`]. A reset begins it again.
#[derive(Clone, Debug)]
enum SeamCheck {
    /// The camera has not looked along the reference yet, so the tangents say nothing.
    Turning,
    /// Not compared yet: the seam was seen over less than [`DIRECTION_BASELINE_M`] from this point on,
    /// the first one after the reset.
    Open(Option<Vector3<f64>>),
    /// The seam is the one that is meant. The point is the one at which its direction was measured last.
    Passed(Vector3<f64>),
    /// Why the seam is not the one that is meant.
    Other(String),
}

impl Travel {
    /// `tangent` or its opposite, whichever is on the side of the reference.
    fn along(&self, tangent: Vector3<f64>) -> Vector3<f64> {
        if tangent.dot(&self.reference) < 0.0 {
            -tangent
        } else {
            tangent
        }
    }

    /// Take a point of the seam that is followed, with the tangent that came with it. The seam can only
    /// be compared after the lock: a camera that is pulled sideways over a seam that runs at an angle has
    /// the light on the same point all the time.
    fn take_point(&mut self, pt: Vector3<f64>, tangent: &Vector3<f64>) {
        let (from, is_open) = match self.seam {
            SeamCheck::Open(Some(from)) => (from, true),
            SeamCheck::Passed(from) => (from, false),
            SeamCheck::Open(None) | SeamCheck::Turning => {
                self.seam = SeamCheck::Open(Some(pt));
                return;
            }
            SeamCheck::Other(_) => return,
        };
        let chord = pt - from;
        if chord.norm() < DIRECTION_BASELINE_M {
            return;
        }
        let chord = self.along(chord.normalize());
        if is_open && let Some(why) = runs_elsewhere(&chord, &self.reference) {
            self.seam = SeamCheck::Other(why);
            return;
        }
        // A chord across the tangents is a wrong point and not a bend.
        if runs_elsewhere(&chord, tangent).is_none() {
            self.reference = chord;
        }
        self.seam = SeamCheck::Passed(pt);
    }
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
    /// Time stamps of the last exposure that was judged for the lock, and of the last one in
    /// `history` (s). The result of an exposure may come more than once, and under another number.
    last_lock_s: Option<f64>,
    last_sample_s: Option<f64>,
    last_commanded_speed_m_s: f64,
    history: VecDeque<SeamSample3D>,
    /// Given by the approach target. Without one the tangents of the observations are taken as they are.
    travel: Option<Travel>,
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
            last_lock_s: None,
            last_sample_s: None,
            last_commanded_speed_m_s: 0.0,
            history: VecDeque::with_capacity(120),
            travel: None,
            cfg,
        }
    }

    /// Switch into overhead-guided coarse approach toward `target_cam_pose` in world frame.
    pub fn set_approach_target(&mut self, target_cam_pose: Isometry3<f64>) {
        self.approach_target = Some(target_cam_pose);
        self.phase = LaserGuidancePhase::Approaching;
        self.search_origin_cam = None;
        self.search_started_s = None;
        self.acquisition_started_s = None;
        self.travel = Some(Travel {
            reference: target_cam_pose.rotation * Vector3::x(),
            seam: SeamCheck::Turning,
        });
        self.reset_track();
    }

    /// Explicitly reset the safety monitor (loss timer and any latched `Stopped` state). An
    /// unfinished search restarts from the camera pose of the next step, and its lock count from 0.
    /// The seam samples from before the stop are dropped, since the part may have moved. The direction of
    /// travel stays, and the next seam is compared with it again.
    pub fn reset_safety(&mut self) {
        self.safety.reset();
        self.acquisition_started_s = None;
        self.search_started_s = None;
        self.search_origin_cam = None;
        self.last_commanded_speed_m_s = 0.0;
        self.reset_track();
    }

    /// Forget the samples of the seam and the count of the lock: the next observation has nothing to do
    /// with those before. The phase, the timers and the direction of travel stay, and the seam is compared
    /// with that direction again.
    pub fn reset_track(&mut self) {
        self.consecutive_lock_frames = 0;
        self.last_lock_s = None;
        self.last_sample_s = None;
        self.history.clear();
        if let Some(travel) = &mut self.travel {
            travel.seam = match self.phase {
                LaserGuidancePhase::Tracking => SeamCheck::Open(None),
                _ => SeamCheck::Turning,
            };
        }
    }

    /// Judge the time stamp of an observation when it arrives at `t_s`. One that is too far ahead stays
    /// refused, also if the next step comes so late that its lead is within the limit by then.
    pub fn note_arrival(
        &mut self,
        t_s: f64,
        obs: &ObservationEnvelope<LocalSurfaceSeamObservation>,
    ) {
        self.safety.has_refused(t_s, obs);
    }

    /// A step for a robot with `dof` joints whose present angles the caller does not know. `reason`
    /// says why, and `cause` is its kind, if it has one. The time counts as a hold, so the robot stops
    /// if it lasts. A latched stop and a fault of the control clock come first, as in [`Self::step`].
    pub fn hold(
        &mut self,
        t_sim: f64,
        dof: usize,
        latest_obs: Option<&ObservationEnvelope<LocalSurfaceSeamObservation>>,
        cause: Option<StopCause>,
        reason: String,
    ) -> RobotCommand {
        self.last_commanded_speed_m_s = 0.0;
        let halt = self.safety.hold_for(t_sim, latest_obs, cause, reason);
        self.safety.judge(t_sim, halt.into_command(dof))
    }

    /// Latch a non-recoverable stop when the cross-sensor calibration watchdog flags a fault.
    pub fn report_watchdog_fault(&mut self, reason: String) {
        self.safety.latch_stop(StopCause::CalibrationFault, reason);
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
    ///
    /// # Errors
    /// [`crate::ControlError::InvalidInput`] when `q` does not fit the robot, and
    /// [`crate::ControlError::MissingRole`] without a wrist camera.
    pub fn step(
        &mut self,
        t_sim: f64,
        robot: &RobotModel,
        q: &[f64],
        assumed: &AssumedCalibration,
        assumed_world_se3_cam_now: &Isometry3<f64>,
        latest_obs: Option<&ObservationEnvelope<LocalSurfaceSeamObservation>>,
    ) -> Result<RobotCommand> {
        let result = check_joints(robot, q).and_then(|()| {
            self.command(
                t_sim,
                robot,
                q,
                assumed,
                assumed_world_se3_cam_now,
                latest_obs,
            )
        });
        let result = self
            .safety
            .finish_step(t_sim, robot.dof(), latest_obs, result);
        let moves = |command: &RobotCommand| {
            !matches!(
                command.status,
                ControllerStatus::Hold | ControllerStatus::Stopped
            )
        };
        if !result.as_ref().is_ok_and(moves) {
            self.last_commanded_speed_m_s = 0.0;
        }
        result
    }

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
        // Before the phase can change.
        assumed.wrist_camera()?;
        if let Err(halt) = self.safety.check_clock(t_sim, latest_obs) {
            return Ok(halt.into_command(dof));
        }

        // Handle acquisition phase transitions (`Approaching` / `Searching` -> `Tracking`).
        // Stay in acquisition while a valid observation pulls the camera within 4 mm of the seam.
        let mut centering_obs: Option<(&LocalSurfaceSeamObservation, Vector3<f64>)> = None;
        let mut other_direction: Option<String> = None;
        if self.phase != LaserGuidancePhase::Tracking {
            if let Some(env) = latest_obs {
                if env.status.is_usable()
                    && self.too_uncertain(env).is_none()
                    && self.safety.is_fresh(t_sim, env)
                    && let Some(ref obs) = env.payload
                {
                    self.safety.note_view(t_sim, true);
                    let align_err = match self.travel_direction(obs, assumed_world_se3_cam_now) {
                        Ok(travel) => {
                            centering_obs = Some((obs, travel));
                            let obs_pt = Vector3::from_row_slice(&obs.seam_point_world_m);
                            let obs_n = Vector3::from_row_slice(&obs.normal_world).normalize();
                            let lock_goal = obs_pt
                                + obs_n * self.cfg.camera_standoff_m()
                                + travel * self.cfg.lookahead_m();
                            let raw_err = lock_goal - assumed_world_se3_cam_now.translation.vector;
                            // Strip longitudinal component along `travel` because the laser sheet sits ~18 mm ahead of optical center.
                            Some((raw_err - travel * raw_err.dot(&travel)).norm())
                        }
                        Err(why) => {
                            other_direction = Some(why);
                            None
                        }
                    };
                    if self.last_lock_s != Some(env.capture_time_s) {
                        self.last_lock_s = Some(env.capture_time_s);
                        if align_err.is_some_and(|err_m| err_m <= 0.005) {
                            self.consecutive_lock_frames += 1;
                        } else {
                            self.consecutive_lock_frames = 0;
                        }
                    }
                } else if self.last_lock_s != Some(env.capture_time_s) {
                    self.last_lock_s = Some(env.capture_time_s);
                    self.consecutive_lock_frames = 0;
                }
            }
            if self.consecutive_lock_frames >= self.cfg.lock_frames_required.max(1) {
                self.phase = LaserGuidancePhase::Tracking;
                self.safety.clear_loss_timer();
                self.history.clear();
                self.last_sample_s = None;
                if let Some(travel) = &mut self.travel {
                    travel.seam = SeamCheck::Open(None);
                }
            }
        }

        if self.phase != LaserGuidancePhase::Tracking {
            let started = *self.acquisition_started_s.get_or_insert(t_sim);
            if t_sim - started >= self.cfg.search_timeout_s {
                let what = match self.phase {
                    LaserGuidancePhase::Approaching => "seam approach",
                    _ => "seam search",
                };
                let mut msg = format!(
                    "{what} timed out after {:.2} s without lock-on",
                    self.cfg.search_timeout_s
                );
                if let Some(why) = other_direction {
                    msg = format!("{msg}; {why}");
                }
                let cause = StopCause::AcquisitionTimeout;
                self.safety.latch_stop(cause, msg.clone());
                return Ok(Halt::stop(cause, msg).into_command(dof));
            }
        }

        match self.phase {
            LaserGuidancePhase::Approaching => {
                if let Some(seam) = centering_obs {
                    return self.step_pull_in(
                        robot,
                        q,
                        assumed,
                        assumed_world_se3_cam_now,
                        seam,
                        ControllerStatus::Approaching,
                    );
                } else if let Some(tgt) = self.approach_target {
                    let p_now = assumed_world_se3_cam_now.translation.vector;
                    let e_pos = tgt.translation.vector - p_now;
                    let started = self.acquisition_started_s.unwrap_or(t_sim);
                    let r_err = assumed_world_se3_cam_now.rotation.inverse() * tgt.rotation;
                    if e_pos.norm() <= ARRIVAL_M
                        && r_err.angle() <= ARRIVAL_RAD
                        && t_sim - started > APPROACH_DWELL_S
                    {
                        self.phase = LaserGuidancePhase::Searching;
                        // The rest of the turn is made during the search.
                        self.search_origin_cam =
                            Some(Isometry3::from_parts(p_now.into(), tgt.rotation));
                        self.search_started_s = Some(t_sim);
                        self.acquisition_started_s = Some(t_sim);
                    } else {
                        let mut v_world = e_pos * self.cfg.gain_pos;
                        let mut w_cam = r_err.scaled_axis() * self.cfg.gain_ori;
                        let limited = self.limit_speed(&mut v_world, &mut w_cam);
                        self.last_commanded_speed_m_s = v_world.norm();
                        let v_cam = assumed_world_se3_cam_now.rotation.inverse() * v_world;
                        let twist_cam = [v_cam.x, v_cam.y, v_cam.z, w_cam.x, w_cam.y, w_cam.z];
                        let assumed_tool0_se3_cam = assumed.wrist_camera()?.parent_se3_camera;
                        let base_se3_tool0 =
                            assumed_world_se3_cam_now * assumed_tool0_se3_cam.inverse();
                        let tcp_twist = camera_twist_to_tcp_base_twist(
                            &base_se3_tool0,
                            &assumed_tool0_se3_cam,
                            &twist_cam,
                        );
                        return self.resolver.resolve(
                            robot,
                            q,
                            tcp_twist,
                            ControllerStatus::Approaching,
                            other_direction.or(limited),
                        );
                    }
                } else {
                    self.phase = LaserGuidancePhase::Searching;
                }
            }
            LaserGuidancePhase::Searching => {
                if let Some(seam) = centering_obs {
                    return self.step_pull_in(
                        robot,
                        q,
                        assumed,
                        assumed_world_se3_cam_now,
                        seam,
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
        let assumed_tool0_se3_cam = assumed.wrist_camera()?.parent_se3_camera;
        let base_se3_tool0 = assumed_world_se3_cam_now * assumed_tool0_se3_cam.inverse();
        let tcp_twist =
            camera_twist_to_tcp_base_twist(&base_se3_tool0, &assumed_tool0_se3_cam, &twist_cam);

        self.resolver.resolve(
            robot,
            q,
            tcp_twist,
            ControllerStatus::Searching,
            other_direction.or(limited),
        )
    }

    /// The direction in which to go along the seam in `obs` during the approach and the search. Without
    /// an approach target that is the tangent of the observation, which begins as the +x axis of the
    /// camera. With one it is the same tangent on the side of the target, but the camera has to be
    /// turned to the target first: until 14 mm of the seam were seen, the tangent is only the heading of
    /// the camera.
    ///
    /// # Errors
    /// Why the observation must not pull the camera or lock: the camera was not turned to the target
    /// yet, or the seam runs in another direction.
    fn travel_direction(
        &mut self,
        obs: &LocalSurfaceSeamObservation,
        assumed_world_se3_cam_now: &Isometry3<f64>,
    ) -> std::result::Result<Vector3<f64>, String> {
        let obs_t = Vector3::from_row_slice(&obs.tangent_world).normalize();
        let Some(travel) = &mut self.travel else {
            return Ok(obs_t);
        };
        if matches!(travel.seam, SeamCheck::Turning) {
            // About the normal, because the target may not know the tilt of the surface.
            let obs_n = Vector3::from_row_slice(&obs.normal_world).normalize();
            let flat = |v: Vector3<f64>| v - obs_n * v.dot(&obs_n);
            let heading = flat(assumed_world_se3_cam_now.rotation * Vector3::x());
            let left_rad = heading.angle(&flat(travel.reference));
            if left_rad > MAX_HEADING_RAD {
                return Err(format!(
                    "the camera is turned by {:.0} deg from the direction of the start",
                    left_rad.to_degrees()
                ));
            }
            travel.seam = SeamCheck::Open(None);
        }
        match runs_elsewhere(&obs_t, &travel.reference) {
            Some(why) => Err(why),
            None => Ok(travel.along(obs_t)),
        }
    }

    /// Why the seam position in `env` is too uncertain to move by (`max_pos_sigma_mm`).
    fn too_uncertain(
        &self,
        env: &ObservationEnvelope<LocalSurfaceSeamObservation>,
    ) -> Option<String> {
        let [x, y, z] = env.payload.as_ref()?.pos_sigma_mm;
        let sigma_mm = x.hypot(y).hypot(z);
        let max_sigma_mm = self.cfg.max_pos_sigma_mm;
        (sigma_mm.is_nan() || sigma_mm > max_sigma_mm).then(|| {
            format!(
                "laser 3D position uncertainty exceeds safety bound ({sigma_mm:.2} mm > {max_sigma_mm:.2} mm)"
            )
        })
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

    fn step_pull_in(
        &mut self,
        robot: &RobotModel,
        q: &[f64],
        assumed: &AssumedCalibration,
        assumed_world_se3_cam_now: &Isometry3<f64>,
        (obs, travel): (&LocalSurfaceSeamObservation, Vector3<f64>),
        status: ControllerStatus,
    ) -> Result<RobotCommand> {
        let obs_pt = Vector3::from_row_slice(&obs.seam_point_world_m);
        let obs_n = Vector3::from_row_slice(&obs.normal_world).normalize();
        let cam_pos_w = assumed_world_se3_cam_now.translation.vector;
        let p_goal =
            obs_pt + obs_n * self.cfg.camera_standoff_m() + travel * self.cfg.lookahead_m();
        let e_pos = p_goal - cam_pos_w;
        let e_perp = e_pos - travel * e_pos.dot(&travel);
        let mut v_world = e_perp * self.cfg.gain_pos;
        let r_desired = desired_surface_camera_rotation(travel, obs_n);
        let r_err = assumed_world_se3_cam_now.rotation.inverse() * r_desired;
        let mut w_cam = r_err.scaled_axis() * self.cfg.gain_ori;
        let limited = self.limit_speed(&mut v_world, &mut w_cam);
        self.last_commanded_speed_m_s = 0.0;
        let v_cam = assumed_world_se3_cam_now.rotation.inverse() * v_world;
        let twist_cam = [v_cam.x, v_cam.y, v_cam.z, w_cam.x, w_cam.y, w_cam.z];
        let assumed_tool0_se3_cam = assumed.wrist_camera()?.parent_se3_camera;
        let base_se3_tool0 = assumed_world_se3_cam_now * assumed_tool0_se3_cam.inverse();
        let tcp_twist =
            camera_twist_to_tcp_base_twist(&base_se3_tool0, &assumed_tool0_se3_cam, &twist_cam);
        self.resolver.resolve(robot, q, tcp_twist, status, limited)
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
        let too_uncertain = latest_obs.and_then(|env| self.too_uncertain(env));
        let other_seam = match &self.travel {
            Some(Travel {
                seam: SeamCheck::Other(why),
                ..
            }) => Some(why.clone()),
            _ => None,
        };
        let defect = other_seam.or(too_uncertain);
        if let Err(halt) = self.safety.check_with(t_sim, latest_obs, |_| defect) {
            return Ok(halt.into_command(dof));
        }
        let seen = latest_obs.and_then(|env| Some((env.capture_time_s, env.payload.as_ref()?)));
        let Some((capture_time_s, obs)) = seen else {
            return Ok(Halt::hold("observation without a seam".to_owned()).into_command(dof));
        };

        if self.last_sample_s != Some(capture_time_s) {
            self.last_sample_s = Some(capture_time_s);
            let mut sample = SeamSample3D {
                pt: Vector3::new(
                    obs.seam_point_world_m[0],
                    obs.seam_point_world_m[1],
                    obs.seam_point_world_m[2],
                ),
                tangent: Vector3::new(
                    obs.tangent_world[0],
                    obs.tangent_world[1],
                    obs.tangent_world[2],
                )
                .normalize(),
                normal: Vector3::new(
                    obs.normal_world[0],
                    obs.normal_world[1],
                    obs.normal_world[2],
                )
                .normalize(),
                groove_area_mm2: obs.groove_area_mm2,
            };
            if let Some(travel) = &mut self.travel {
                travel.take_point(sample.pt, &sample.tangent);
                sample.tangent = travel.along(sample.tangent);
            }
            self.history.push_back(sample);
            if self.history.len() > 120 {
                self.history.pop_front();
            }
        }

        // Control the physical torch point trailing `tool_lookahead_m` behind the laser line.
        let cam_pos_w = assumed_world_se3_cam_now.translation.vector;
        let cam_x_world = assumed_world_se3_cam_now.rotation * Vector3::x();
        let ctrl_pos_w = cam_pos_w - cam_x_world * self.cfg.lookahead_m();
        let cam_down_n = -(assumed_world_se3_cam_now.rotation * Vector3::z());
        let approx_surf_pt = ctrl_pos_w - cam_down_n * self.cfg.camera_standoff_m();
        let (ref_pt, t_ref, n_ref, area_ref) = self.query_nearest_seam_frame(approx_surf_pt);

        let feed_speed = if self.cfg.adaptive_speed_enabled && area_ref > 0.5 {
            let ratio = (self.cfg.nominal_groove_area_mm2 / area_ref).clamp(0.45, 2.2);
            (self.cfg.nominal_speed_m_s * ratio)
                .clamp(self.cfg.min_speed_m_s, self.cfg.max_speed_m_s)
        } else {
            self.cfg.nominal_speed_m_s
        };
        self.last_commanded_speed_m_s = feed_speed;

        // Place camera `tool_lookahead_m` ahead of `ref_pt` so trailing torch sits on `ref_pt`.
        let p_desired =
            ref_pt + n_ref * self.cfg.camera_standoff_m() + t_ref * self.cfg.lookahead_m();
        let e_pos = p_desired - cam_pos_w;
        // Strip longitudinal component along `t_ref` so lookahead distance never surges speed.
        let e_perp = e_pos - t_ref * e_pos.dot(&t_ref);

        let mut v_world = t_ref * feed_speed + e_perp * self.cfg.gain_pos;

        let r_desired = desired_surface_camera_rotation(t_ref, n_ref);
        let r_err = assumed_world_se3_cam_now.rotation.inverse() * r_desired;
        let mut w_cam = r_err.scaled_axis() * self.cfg.gain_ori;
        let limited = self.limit_speed(&mut v_world, &mut w_cam);
        let status = if limited.is_some() {
            ControllerStatus::LimitSaturated
        } else {
            ControllerStatus::Tracking
        };

        let v_cam = assumed_world_se3_cam_now.rotation.inverse() * v_world;
        let twist_cam = [v_cam.x, v_cam.y, v_cam.z, w_cam.x, w_cam.y, w_cam.z];
        let assumed_tool0_se3_cam = assumed.wrist_camera()?.parent_se3_camera;
        let base_se3_tool0 = assumed_world_se3_cam_now * assumed_tool0_se3_cam.inverse();
        let tcp_twist =
            camera_twist_to_tcp_base_twist(&base_se3_tool0, &assumed_tool0_se3_cam, &twist_cam);

        self.resolver.resolve(robot, q, tcp_twist, status, limited)
    }

    fn query_nearest_seam_frame(
        &self,
        surf_query: Vector3<f64>,
    ) -> (Vector3<f64>, Vector3<f64>, Vector3<f64>, f64) {
        if self.history.is_empty() {
            return (
                surf_query,
                Vector3::x(),
                Vector3::z(),
                self.cfg.nominal_groove_area_mm2,
            );
        }
        if self.history.len() == 1 {
            let s_curr = self.history[0];
            let seg = s_curr.pt - surf_query;
            let proj = s_curr.pt - s_curr.tangent * seg.dot(&s_curr.tangent);
            return (proj, s_curr.tangent, s_curr.normal, s_curr.groove_area_mm2);
        }
        // Project onto the closest polyline segment inside `history` when in bounds, or
        // tangent-project linearly beyond endpoints.
        let mut best_seg = 0usize;
        let mut best_t = 0.0_f64;
        let mut best_d2 = f64::INFINITY;
        for i in 0..(self.history.len() - 1) {
            let a = self.history[i].pt;
            let b = self.history[i + 1].pt;
            let ab = b - a;
            let ab2 = ab.norm_squared();
            let t = if ab2 > 1e-12 {
                ((surf_query - a).dot(&ab) / ab2).clamp(0.0, 1.0)
            } else {
                0.0
            };
            let q = a + ab * t;
            let d2 = (q - surf_query).norm_squared();
            if d2 < best_d2 {
                best_d2 = d2;
                best_seg = i;
                best_t = t;
            }
        }
        let s0 = self.history[best_seg];
        let s1 = self.history[best_seg + 1];
        if best_seg == 0 && best_t == 0.0 {
            let seg = s0.pt - surf_query;
            let proj = s0.pt - s0.tangent * seg.dot(&s0.tangent);
            return (proj, s0.tangent, s0.normal, s0.groove_area_mm2);
        }
        if best_seg + 2 == self.history.len() && best_t == 1.0 {
            let seg = s1.pt - surf_query;
            let proj = s1.pt - s1.tangent * seg.dot(&s1.tangent);
            return (proj, s1.tangent, s1.normal, s1.groove_area_mm2);
        }
        let pt = s0.pt * (1.0 - best_t) + s1.pt * best_t;
        let supplied = (s0.tangent * (1.0 - best_t) + s1.tangent * best_t)
            .try_normalize(1e-6)
            .unwrap_or(s0.tangent);
        let tangent = self.measured_direction(best_seg, pt, supplied);
        let nrm = (s0.normal * (1.0 - best_t) + s1.normal * best_t).normalize();
        let area = s0.groove_area_mm2 * (1.0 - best_t) + s1.groove_area_mm2 * best_t;
        (pt, tangent, nrm, area)
    }

    /// Direction of the seam at `pt`, a point between the samples `seg` and `seg + 1`: that of
    /// the chord over at least [`DIRECTION_BASELINE_M`] of samples around it, on the side of
    /// `supplied`.
    ///
    /// Returns `supplied` itself while there are too few samples for such a chord, and also where
    /// `pt` is within 5 to 7 mm of the newest sample, because the chord starts at most one sample
    /// more than half its length behind `pt`. Before the first sample this is not called: there the
    /// follower steers by the direction supplied with that sample.
    fn measured_direction(
        &self,
        seg: usize,
        pt: Vector3<f64>,
        supplied: Vector3<f64>,
    ) -> Vector3<f64> {
        let apart = |i: usize, p: Vector3<f64>, m: f64| (self.history[i].pt - p).norm() >= m;
        let first = (0..=seg)
            .rev()
            .find(|&i| apart(i, pt, 0.5 * DIRECTION_BASELINE_M))
            .unwrap_or(0);
        let start = self.history[first].pt;
        let Some(last) =
            (seg + 1..self.history.len()).find(|&i| apart(i, start, DIRECTION_BASELINE_M))
        else {
            return supplied;
        };
        let chord = (self.history[last].pt - start).normalize();
        if chord.dot(&supplied) < 0.0 {
            -chord
        } else {
            chord
        }
    }
}

#[cfg(test)]
mod tests {
    use etendue_core::calibration::{DistortionParams, FxFyCxCy, ProjectionParams, SensorParams};
    use nalgebra::Isometry3;
    use vg_core::{
        AssumedCalibration, CalibrationSet, CalibrationUncertainty, CameraCalibration, CameraId,
        LaserJointKind, LaserPlaneCalibration, ObservationStatus,
    };

    use super::*;
    use crate::error::ControlError;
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
        let assumed = AssumedCalibration::new(
            CalibrationSet::new("test", CalibrationUncertainty::default())
                .with_wrist_camera(cam_cal)
                .with_laser_plane(LaserPlaneCalibration::default())
                .with_table(Isometry3::identity()),
        );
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
                seam_point_world_m: [0.4, 0.0, 0.0],
                tangent_world: [1.0, 0.0, 0.0],
                normal_world: [0.0, 0.0, 1.0],
                binormal_world: [0.0, -1.0, 0.0],
                mean_mm_per_px: 0.1,
                valid_points: 50,
                grazing_rejected: 0,
                pos_sigma_mm: [4.5, 4.5, 4.5],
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
        let assumed = AssumedCalibration::new(
            CalibrationSet::new("test", CalibrationUncertainty::default())
                .with_wrist_camera(cam_cal)
                .with_laser_plane(LaserPlaneCalibration::default())
                .with_table(Isometry3::identity()),
        );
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
                seam_point_world_m: [0.4, 0.0, 0.0],
                tangent_world: [1.0, 0.0, 0.0],
                normal_world: [0.0, 0.0, 1.0],
                binormal_world: [0.0, -1.0, 0.0],
                mean_mm_per_px: 0.1,
                valid_points: 50,
                grazing_rejected: 0,
                pos_sigma_mm: [0.1, 0.1, 0.1],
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

    /// Valid frames with the camera at the lock-on point. They must not end the search for a law
    /// that cannot run.
    #[test]
    fn without_a_wrist_camera_the_search_does_not_become_tracking() {
        let (robot, assumed, mut env) = seam_setup();
        let mut ctrl = searching(10.0);
        let cfg = Surface3dControlConfig::default();
        let pose = Isometry3::translation(0.4 + cfg.lookahead_m(), 0.0, cfg.camera_standoff_m());
        let mut blind = assumed.inner().clone();
        blind.wrist_camera = None;
        let blind = AssumedCalibration::new(blind);
        let before = ctrl.phase();
        let frames = cfg.lock_frames_required as u64;
        for seq in 1..=frames + 1 {
            (env.seq, env.capture_time_s) = (seq, 1e-3 * seq as f64);
            let result = ctrl.step(0.01, &robot, &Q, &blind, &pose, Some(&env));
            assert!(
                matches!(result, Err(ControlError::MissingRole(_))),
                "frame {seq}: {result:?}"
            );
            assert_eq!(ctrl.phase(), before, "frame {seq}");
        }
        // With the camera the same frames do end it.
        for seq in frames + 2..=2 * frames + 2 {
            (env.seq, env.capture_time_s) = (seq, 1e-3 * seq as f64);
            ctrl.step(0.01, &robot, &Q, &assumed, &pose, Some(&env))
                .unwrap();
        }
        assert_eq!(ctrl.phase(), LaserGuidancePhase::Tracking);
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

    /// The seam runs along +x and the approach target says 45 degrees to it, with the camera in place.
    #[test]
    fn a_seam_in_another_direction_does_not_lock() {
        let (robot, assumed, env) = seam_setup();
        let mut ctrl = searching(1.0);
        let start = desired_surface_camera_rotation(Vector3::new(1.0, 1.0, 0.0), Vector3::z());
        let payload = env.payload.as_ref().unwrap();
        let above = Vector3::from(payload.seam_point_world_m)
            + Vector3::z() * Surface3dControlConfig::default().camera_standoff_m();
        let pose = Isometry3::from_parts(above.into(), start);
        ctrl.set_approach_target(pose);
        for i in 0..90 {
            let t = f64::from(i) * 0.01;
            let mut env = env.clone();
            (env.capture_time_s, env.arrival_time_s) = (t, t);
            let command = ctrl
                .step(t, &robot, &Q, &assumed, &pose, Some(&env))
                .unwrap();
            assert_ne!(ctrl.phase(), LaserGuidancePhase::Tracking);
            let why = command.reason.unwrap_or_default();
            assert!(why.contains("differs by 45 deg"), "{t} s: {why}");
        }
    }

    /// Points every 2 mm along `heading_rad`, which is a function of the way (m), with good tangents.
    fn along_a_seam(heading_rad: fn(f64) -> f64, way_m: f64) -> Travel {
        let mut travel = Travel {
            reference: Vector3::x(),
            seam: SeamCheck::Open(None),
        };
        let mut pt = Vector3::zeros();
        for i in 0..(way_m / 0.002) as usize {
            let (sin, cos) = heading_rad(i as f64 * 0.002).sin_cos();
            let tangent = Vector3::new(cos, sin, 0.0);
            travel.take_point(pt, &tangent);
            pt += tangent * 0.002;
        }
        travel
    }

    /// A seam on a circle of 100 mm, and one with a corner of 60 degrees: after 200 mm the direction of
    /// travel is the present one, but for the bend over the last two chords (0.2 rad at 100 mm).
    #[test]
    fn the_direction_of_travel_follows_the_seam() {
        let corner = |way_m| if way_m < 0.05 { 0.0 } else { 1.047 };
        for heading_rad in [|way_m| way_m / 0.1, corner] {
            let travel = along_a_seam(heading_rad, 0.2);
            let (sin, cos) = heading_rad(0.2).sin_cos();
            let off_rad = travel.reference.angle(&Vector3::new(cos, sin, 0.0));
            assert!(off_rad < 0.2, "{off_rad} rad");
            assert!(matches!(travel.seam, SeamCheck::Passed(_)));
        }
    }

    /// One point 20 mm beside the seam.
    #[test]
    fn a_wrong_point_does_not_turn_the_direction_of_travel() {
        let mut travel = along_a_seam(|_| 0.0, 0.05);
        for y_m in [0.02, 0.0] {
            travel.take_point(Vector3::new(0.05, y_m, 0.0), &Vector3::x());
            assert!(travel.reference.angle(&Vector3::x()) < 1e-9);
        }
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
            env.payload.as_mut().unwrap().pos_sigma_mm = [sigma_mm; 3];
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
            Vector3::from(obs.seam_point_world_m).into(),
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
        let cmd = step(
            Surface3dController::new(Surface3dControlConfig::default()),
            Some(&env),
        );
        assert_eq!(cmd.status, ControllerStatus::LimitSaturated);
        assert!(cmd.reason.unwrap().contains("speed limit"));
        // A phase of its own keeps its status, and the reason names the limit.
        let cmd = step(searching(1.0), Some(&env));
        assert_eq!(cmd.status, ControllerStatus::Searching);
        assert!(cmd.reason.unwrap().contains("speed limit"));
        let mut approach = searching(1.0);
        approach.set_approach_target(Isometry3::identity());
        let cmd = step(approach, None);
        assert_eq!(cmd.status, ControllerStatus::Approaching);
        assert!(cmd.reason.unwrap().contains("speed limit"));
    }

    #[test]
    fn reset_starts_the_lock_count_again() {
        let (robot, assumed, env) = seam_setup();
        let mut ctrl = searching(8.0);
        let obs = env.payload.as_ref().unwrap();
        let on_goal = Isometry3::translation(
            obs.seam_point_world_m[0],
            obs.seam_point_world_m[1],
            obs.seam_point_world_m[2] + 0.35,
        );
        let _ = ctrl
            .step(0.0, &robot, &Q, &assumed, &on_goal, Some(&env))
            .unwrap();
        assert_eq!(ctrl.consecutive_lock_frames, 1);
        ctrl.reset_safety();
        assert_eq!(ctrl.consecutive_lock_frames, 0);
    }

    #[test]
    fn a_reset_forgets_the_seam_samples_from_before_the_stop() {
        let (robot, assumed, env) = seam_setup();
        let pose = Isometry3::identity();
        let frame = |i: u32, t: f64, y_m: f64| {
            let mut env = ObservationEnvelope {
                seq: u64::from(i),
                capture_time_s: t,
                ..env.clone()
            };
            env.payload.as_mut().unwrap().seam_point_world_m[1] += y_m;
            env
        };
        let mut ctrl = Surface3dController::new(Surface3dControlConfig::default());
        for i in 1..=5_u32 {
            let t = f64::from(i) * 0.01;
            let obs = frame(i, t, 0.0);
            ctrl.step(t, &robot, &Q, &assumed, &pose, Some(&obs))
                .unwrap();
        }
        ctrl.report_watchdog_fault("test".to_owned());
        ctrl.reset_safety();
        // The part was moved by 50 mm during the stop.
        let moved = frame(6, 60.0, 0.05);
        let step = |c: &mut Surface3dController| {
            c.step(60.0, &robot, &Q, &assumed, &pose, Some(&moved))
                .unwrap()
                .tcp_twist_base
        };
        let fresh = step(&mut Surface3dController::new(
            Surface3dControlConfig::default(),
        ));
        assert_eq!(step(&mut ctrl), fresh);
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

    /// Turn rate (rad/s) that the follower commands after it has seen the seam points `points_m`,
    /// each with the world's x axis as its direction. The tool works at `tool_m`, at the desired
    /// stand-off, and is aligned with that axis, so there is nothing to turn.
    fn turn_rate_after(points_m: &[[f64; 3]], tool_m: [f64; 3]) -> f64 {
        let (robot, assumed, env) = seam_setup();
        let camera = Isometry3::from_parts(
            (Vector3::from(tool_m) + Vector3::z() * 0.35).into(),
            desired_surface_camera_rotation(Vector3::x(), Vector3::z()),
        );
        let mut ctrl = Surface3dController::new(Surface3dControlConfig::default());
        let mut twist = [0.0; 6];
        for (i, p) in (0_u32..).zip(points_m) {
            let t = f64::from(i) * 0.05;
            let mut env = ObservationEnvelope {
                seq: u64::from(i),
                capture_time_s: t,
                ..env.clone()
            };
            let obs = env.payload.as_mut().unwrap();
            obs.seam_point_world_m = *p;
            twist = ctrl
                .step(t, &robot, &Q, &assumed, &camera, Some(&env))
                .unwrap()
                .tcp_twist_base;
        }
        Vector3::new(twist[3], twist[4], twist[5]).norm()
    }

    #[test]
    fn two_samples_of_a_tool_at_rest_do_not_give_the_seam_direction() {
        // Before the arm moves, two frames differ by noise only: 0.05 mm across the seam. The
        // third frame is 2 mm further along it. The tool is 18 mm behind and 1 mm to the side.
        let points = [[0.4, 0.0, 0.0], [0.4, 0.05e-3, 0.0], [0.402, 0.0, 0.0]];
        let turn_rad_s = turn_rate_after(&points, [0.382, 1e-3, 0.0]);
        assert!(turn_rad_s < 1e-6, "turns at {turn_rad_s:.3} rad/s");
    }

    #[test]
    fn the_noise_of_neighbouring_samples_does_not_turn_the_tool() {
        // 1.6 mm of travel between two frames, and 0.05 mm of noise across the seam: the line
        // through two neighbours is up to 3.6 degrees off, the line over 14.4 mm up to 0.4.
        let points: Vec<[f64; 3]> = (0..13)
            .map(|i| {
                let y_mm = if i % 2 == 0 { 0.05 } else { -0.05 };
                [0.4 + 0.0016 * f64::from(i), y_mm * 1e-3, 0.0]
            })
            .collect();
        let turn_rad_s = turn_rate_after(&points, [0.409, 0.0, 0.0]);
        let gain_ori = Surface3dControlConfig::default().gain_ori;
        assert!(
            turn_rad_s <= gain_ori * 0.41_f64.to_radians(),
            "turns at {turn_rad_s:.3} rad/s"
        );
    }

    #[test]
    fn on_a_curved_seam_the_direction_does_not_lag() {
        // Guards against following the supplied direction alone. A seam with a radius of 180 mm,
        // seen every 1.6 mm. The direction that comes with each sample is that of the seam 9 mm
        // earlier (2.9 degrees), as from a tracker that looks back.
        let (radius_m, step_m) = (0.18, 0.0016);
        let heading = |s_m: f64| {
            let (sin, cos) = (s_m / radius_m).sin_cos();
            Vector3::new(cos, sin, 0.0)
        };
        let point = |s_m: f64| {
            let (sin, cos) = (s_m / radius_m).sin_cos();
            Vector3::new(sin, 1.0 - cos, 0.0) * radius_m
        };
        let mut ctrl = Surface3dController::new(Surface3dControlConfig::default());
        for i in 0..25 {
            let s_m = f64::from(i) * step_m;
            ctrl.history.push_back(SeamSample3D {
                pt: point(s_m),
                tangent: heading(s_m - 0.009),
                normal: Vector3::z(),
                groove_area_mm2: 19.25,
            });
        }
        let (_, t, _, _) = ctrl.query_nearest_seam_frame(point(0.02));
        let error_deg = t.angle(&heading(0.02)).to_degrees();
        assert!(error_deg < 0.5, "{error_deg:.2} degrees");
    }

    #[test]
    fn between_two_samples_the_direction_turns_from_one_to_the_other() {
        // Too little seam to measure a direction. The supplied ones are 0 and 10 degrees; the
        // tool is half way between the two samples.
        let mut ctrl = Surface3dController::new(Surface3dControlConfig::default());
        for (x_m, yaw_deg) in [(0.0, 0.0_f64), (0.002, 10.0)] {
            let (sin, cos) = yaw_deg.to_radians().sin_cos();
            ctrl.history.push_back(SeamSample3D {
                pt: Vector3::new(x_m, 0.0, 0.0),
                tangent: Vector3::new(cos, sin, 0.0),
                normal: Vector3::z(),
                groove_area_mm2: 19.25,
            });
        }
        let (_, t, n, _) = ctrl.query_nearest_seam_frame(Vector3::new(0.001, 0.0, 0.0));
        assert!((t.y.atan2(t.x).to_degrees() - 5.0).abs() < 1e-9, "{t:?}");
        assert!((n - Vector3::z()).norm() < 1e-12);
    }

    /// Good images of the seam arrive every 10 ms, but one joint angle is not a number or missing, so
    /// there is no command to give. The stop is latched after 0.5 s, also in a search that may take
    /// 10 s, and good joint angles then find it.
    #[test]
    fn a_time_without_good_joint_angles_ends_in_a_stop() {
        let (robot, assumed, env) = seam_setup();
        let mut not_a_number = Q;
        not_a_number[0] = f64::NAN;
        for bad in [&not_a_number[..], &Q[..5]] {
            for mut ctrl in [
                Surface3dController::new(Surface3dControlConfig::default()),
                searching(10.0),
            ] {
                for i in 0..=51_u32 {
                    let t = f64::from(i) * 0.01;
                    let env = ObservationEnvelope {
                        seq: u64::from(i),
                        capture_time_s: t,
                        ..env.clone()
                    };
                    let q = if i <= 50 { bad } else { &Q[..] };
                    let here = Isometry3::identity();
                    let result = ctrl.step(t, &robot, q, &assumed, &here, Some(&env));
                    let what = format!("{:?}, t = {t} s: {result:?}", ctrl.phase());
                    let latched = ctrl.safety.latched_stop_reason();
                    assert_eq!(latched.is_some(), i >= 50, "{what}");
                    assert_eq!(ctrl.last_commanded_speed_m_s(), 0.0, "{what}");
                    match result {
                        Err(ControlError::InvalidInput(_)) => assert!(i <= 50, "{what}"),
                        Ok(cmd) => {
                            assert_eq!(i, 51, "{what}");
                            assert_eq!(cmd.status, ControllerStatus::Stopped, "{what}");
                            assert!(cmd.reason.unwrap().contains("joint angles"), "{what}");
                        }
                        Err(_) => panic!("{what}"),
                    }
                }
            }
        }
    }

    /// In a search the robot holds for 0.3 s, because a joint angle is not a number, then lets good
    /// images 30 mm beside the lock goal pull it in for 0.3 s, and holds again. The pull-in takes the
    /// first hold away, so the stop comes after the full 0.5 s. A sweep without images does not.
    #[test]
    fn a_pull_in_takes_time_on_hold_away() {
        let (robot, assumed, env) = seam_setup();
        let obs = env.payload.as_ref().unwrap();
        let beside = Isometry3::from_parts(
            (Vector3::from(obs.seam_point_world_m) + Vector3::new(0.0, 0.03, 0.35)).into(),
            desired_surface_camera_rotation(Vector3::x(), Vector3::z()),
        );
        for (sees, stop) in [(true, 60 + 50), (false, 60 + 20)] {
            let mut ctrl = searching(10.0);
            let stopped = (0..200_u32).find(|&i| {
                let t = f64::from(i) * 0.01;
                let moves = (30..60).contains(&i);
                let mut q = Q;
                if !moves {
                    q[0] = f64::NAN;
                }
                let env = ObservationEnvelope {
                    seq: u64::from(i),
                    capture_time_s: t,
                    ..env.clone()
                };
                let seen = sees.then_some(&env);
                let result = ctrl.step(t, &robot, &q, &assumed, &beside, seen);
                assert_eq!(ctrl.phase(), LaserGuidancePhase::Searching);
                let searches = result.is_ok_and(|cmd| cmd.status == ControllerStatus::Searching);
                assert_eq!(searches, moves, "step {i}");
                ctrl.safety.latched_stop_reason().is_some()
            });
            assert_eq!(stopped, Some(stop), "sees the seam: {sees}");
        }
    }

    /// Images every 10 ms from the lock goal or 30 mm beside it, during a search or an approach.
    /// The position of the seam is uncertain by 7.8 mm (three axes together) against a limit of
    /// 5 mm, or its uncertainty is not a number. The robot then moves as if there were no image.
    #[test]
    fn an_uncertain_seam_neither_pulls_in_nor_locks() {
        let (robot, assumed, env) = seam_setup();
        let obs = env.payload.as_ref().unwrap();
        let on_goal = Isometry3::from_parts(
            Vector3::from(obs.seam_point_world_m).into(),
            desired_surface_camera_rotation(Vector3::x(), Vector3::z()),
        ) * Isometry3::translation(0.0, 0.0, -0.35);
        let beside = Isometry3::translation(0.0, 0.03, 0.0) * on_goal;
        for (approach, pose) in [
            (false, on_goal),
            (true, on_goal),
            (false, beside),
            (true, beside),
        ] {
            // The twists of six steps; no uncertainty means no image.
            let run = |sigma_mm: Option<f64>| {
                let mut ctrl = searching(10.0);
                if approach {
                    ctrl.set_approach_target(Isometry3::translation(0.1, 0.0, 0.0) * pose);
                }
                [0, 1, 2, 3, 4, 5_u32].map(|i| {
                    let t = f64::from(i) * 0.01;
                    let env = sigma_mm.map(|sigma_mm| {
                        let mut env = env.clone();
                        (env.seq, env.capture_time_s) = (u64::from(i), t);
                        env.payload.as_mut().unwrap().pos_sigma_mm = [sigma_mm; 3];
                        env
                    });
                    let cmd = ctrl.step(t, &robot, &Q, &assumed, &pose, env.as_ref());
                    (cmd.unwrap().tcp_twist_base, ctrl.phase())
                })
            };
            let what = format!("approach {approach}, camera at {}", pose.translation);
            assert_ne!(run(Some(0.1)), run(None), "{what}: a good seam");
            for sigma_mm in [4.5, f64::NAN] {
                assert_eq!(run(Some(sigma_mm)), run(None), "{what}: {sigma_mm} mm");
            }
        }
    }

    /// The camera is at the lock goal. One exposure that a host hands over three times, each time with a
    /// new number, is one measurement: the lock needs three. Three exposures do lock.
    #[test]
    fn an_exposure_that_comes_again_counts_once() {
        let (robot, assumed, env) = seam_setup();
        let obs = env.payload.as_ref().unwrap();
        let on_goal = Isometry3::from_parts(
            Vector3::from(obs.seam_point_world_m).into(),
            desired_surface_camera_rotation(Vector3::x(), Vector3::z()),
        ) * Isometry3::translation(0.0, 0.0, -0.35);
        for (period_s, phase, samples) in [
            (0.0, LaserGuidancePhase::Searching, 1),
            (0.01, LaserGuidancePhase::Tracking, 3),
        ] {
            let mut search = searching(10.0);
            let mut track = Surface3dController::new(Surface3dControlConfig::default());
            for i in 0..3_u32 {
                let t = f64::from(i) * 0.01;
                let mut env = env.clone();
                (env.seq, env.capture_time_s) = (u64::from(i), f64::from(i) * period_s);
                for ctrl in [&mut search, &mut track] {
                    ctrl.step(t, &robot, &Q, &assumed, &on_goal, Some(&env))
                        .unwrap();
                }
            }
            assert_eq!(search.phase(), phase, "an exposure every {period_s} s");
            assert_eq!(
                track.history.len(),
                samples,
                "an exposure every {period_s} s"
            );
        }
    }

    /// Two good images count towards the lock of three. An uncertain one starts the count again.
    #[test]
    fn an_uncertain_seam_starts_the_lock_count_again() {
        let (robot, assumed, env) = seam_setup();
        let obs = env.payload.as_ref().unwrap();
        let on_goal = Isometry3::from_parts(
            Vector3::from(obs.seam_point_world_m).into(),
            desired_surface_camera_rotation(Vector3::x(), Vector3::z()),
        ) * Isometry3::translation(0.0, 0.0, -0.35);
        let mut ctrl = searching(10.0);
        let mut counts = Vec::new();
        for (i, sigma_mm) in [0.1, 0.1, 4.5, 0.1, 0.1].into_iter().enumerate() {
            let t = i as f64 * 0.01;
            let mut env = env.clone();
            (env.seq, env.capture_time_s) = (i as u64, t);
            env.payload.as_mut().unwrap().pos_sigma_mm = [sigma_mm; 3];
            let cmd = ctrl.step(t, &robot, &Q, &assumed, &on_goal, Some(&env));
            assert_eq!(cmd.unwrap().status, ControllerStatus::Searching);
            counts.push(ctrl.consecutive_lock_frames);
        }
        assert_eq!(counts, [1, 2, 0, 1, 2]);
    }
}
