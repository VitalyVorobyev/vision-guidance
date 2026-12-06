//! Target-independent demo API: plain Rust in, plain `serde` data out.
//!
//! Everything here runs the workspace's own code — `vg_eval::run_pose_reach`,
//! `vg_control::DlsVelocityResolver`, the `etendue` kinematics behind `vg_sim::Workcell` —
//! and only selects, renames and copies values for display. No control law, kinematics or
//! simulation step is implemented in this crate (ADR 0011).

use nalgebra::DVector;
use serde::{Deserialize, Serialize};
use vg_control::{DlsConfig, DlsVelocityResolver, GuidanceLawKind};
use vg_core::ControllerStatus;
use vg_eval::{
    PoseReachDraw, PoseReachMetrics, PoseReachOutcome, PoseTolerance, ScenarioConfig, ScenarioId,
    StartPoseBox, run_pose_reach,
};
use vg_sim::workcell::DEFAULT_INITIAL_Q;
use vg_sim::{CalibrationMismatch, Workcell};

/// Slug of the scenario every pose-reach demo run starts from.
pub const POSE_REACH_BASE_SCENARIO: &str = "g1_pose_reach_reference";

/// Conditions of one pose-reach run. Missing fields take the values of the tier A preset
/// `g1_pose_reach_reference`, so `PoseReachOptions::default()` is exactly that preset.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct PoseReachOptions {
    /// RNG seed: fixes the part pose, the start pose and every noise stream.
    pub seed: u64,
    /// Guidance law (`look_then_move`, `pbvs`, `ibvs`, `hybrid_2_5d`).
    pub law: GuidanceLawKind,
    /// Feed the law through the target pose filter (ignored by look-then-move).
    pub use_filter: bool,
    /// Standard deviation of the pixel noise on every feature coordinate (px).
    pub pixel_noise_px: f64,
    /// True minus assumed hand-eye translation `[x, y, z]` in the flange frame (mm);
    /// `z` is along the optical axis (the stand-off error).
    pub handeye_error_mm: [f64; 3],
    /// True minus assumed hand-eye rotation about the optical axis (deg).
    pub handeye_yaw_deg: f64,
    /// Delay from image capture to arrival at the controller (ms).
    pub delay_ms: f64,
    /// Start box: half-range of the lateral offset from the goal (mm).
    pub start_xy_mm: f64,
    /// Start box: `[min, max]` offset along the optical axis (mm, positive = farther).
    pub start_z_mm: [f64; 2],
    /// Start box: half-range of the rotation about the optical axis (deg).
    pub start_yaw_deg: f64,
    /// Start box: half-range of each camera tilt angle (deg).
    pub start_tilt_deg: f64,
    /// Simulated duration (s).
    pub duration_s: f64,
}

fn base_config() -> ScenarioConfig {
    ScenarioConfig::preset(ScenarioId::G1PoseReachReference)
}

impl Default for PoseReachOptions {
    fn default() -> Self {
        let cfg = base_config();
        let spec = cfg
            .pose_reach
            .as_ref()
            .expect("G1 preset has a pose-reach spec");
        let m = cfg.calibration_mismatch;
        Self {
            seed: cfg.seed,
            law: spec.law,
            use_filter: spec.use_estimator,
            pixel_noise_px: cfg.timing.pixel_noise_std_px,
            handeye_error_mm: [m.eih_dx_mm, m.eih_dy_mm, m.eih_dz_mm],
            handeye_yaw_deg: m.eih_dyaw_deg,
            delay_ms: cfg.timing.delay_s * 1e3,
            start_xy_mm: spec.start_box.xy_mm,
            start_z_mm: spec.start_box.z_mm,
            start_yaw_deg: spec.start_box.yaw_deg,
            start_tilt_deg: spec.start_box.tilt_deg,
            duration_s: cfg.duration_s,
        }
    }
}

impl PoseReachOptions {
    /// The full scenario configuration these options select.
    pub fn to_config(&self) -> Result<ScenarioConfig, String> {
        let finite = [
            self.pixel_noise_px,
            self.handeye_error_mm[0],
            self.handeye_error_mm[1],
            self.handeye_error_mm[2],
            self.handeye_yaw_deg,
            self.delay_ms,
            self.start_xy_mm,
            self.start_z_mm[0],
            self.start_z_mm[1],
            self.start_yaw_deg,
            self.start_tilt_deg,
            self.duration_s,
        ];
        if finite.iter().any(|v| !v.is_finite()) {
            return Err("all options must be finite numbers".to_owned());
        }
        if self.pixel_noise_px < 0.0 || self.delay_ms < 0.0 {
            return Err("pixel_noise_px and delay_ms must not be negative".to_owned());
        }
        if !(0.1..=20.0).contains(&self.duration_s) {
            return Err("duration_s must be between 0.1 and 20 s".to_owned());
        }
        if self.start_z_mm[0] > self.start_z_mm[1] {
            return Err("start_z_mm must be [min, max]".to_owned());
        }
        let mut cfg = base_config();
        cfg.seed = self.seed;
        cfg.duration_s = self.duration_s;
        cfg.timing.pixel_noise_std_px = self.pixel_noise_px;
        cfg.timing.delay_s = self.delay_ms * 1e-3;
        cfg.calibration_mismatch = CalibrationMismatch {
            eih_dx_mm: self.handeye_error_mm[0],
            eih_dy_mm: self.handeye_error_mm[1],
            eih_dz_mm: self.handeye_error_mm[2],
            eih_dyaw_deg: self.handeye_yaw_deg,
        };
        let spec = cfg
            .pose_reach
            .as_mut()
            .expect("G1 preset has a pose-reach spec");
        spec.law = self.law;
        spec.use_estimator = self.use_filter;
        spec.start_box = StartPoseBox {
            xy_mm: self.start_xy_mm.abs(),
            z_mm: self.start_z_mm,
            yaw_deg: self.start_yaw_deg.abs(),
            tilt_deg: self.start_tilt_deg.abs(),
        };
        Ok(cfg)
    }
}

/// Feature positions measured in one camera frame.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ImageFrame {
    /// Capture time (s).
    pub time_s: f64,
    /// Measured pixel position `[u, v]` of every model point, in model order.
    pub pixels: Vec<[f32; 2]>,
}

/// One pose-reach run, reduced to what the chapter 5 demo draws.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct PoseReachRun {
    /// Scenario the run was derived from.
    pub base_scenario: String,
    /// Evidence tier code (`A`: analytical observations).
    pub fidelity: String,
    /// Seed.
    pub seed: u64,
    /// Law slug.
    pub law: GuidanceLawKind,
    /// Display name of the law.
    pub law_label: String,
    /// Whether the target pose filter was actually in the loop.
    pub filter_applied: bool,
    /// Declared final-pose tolerance.
    pub tolerance: PoseTolerance,
    /// The seeded draw of part pose and start pose.
    pub draw: PoseReachDraw,
    /// Truth-side metrics of the run.
    pub metrics: PoseReachMetrics,
    /// Smallest manipulability along the run.
    pub min_manipulability: f64,
    /// Simulation time of every step (s).
    pub time_s: Vec<f64>,
    /// True position error of the camera to the goal at every step (mm).
    pub pos_err_mm: Vec<f64>,
    /// True orientation error of the camera to the goal at every step (deg).
    pub rot_err_deg: Vec<f64>,
    /// True stand-off error at every step (mm, positive = farther from the part than the goal).
    pub standoff_err_mm: Vec<f64>,
    /// True lateral error along the goal camera's X and Y axes at every step (mm).
    pub lateral_err_mm: Vec<[f64; 2]>,
    /// Image size `[width, height]` (px).
    pub image_size: [u32; 2],
    /// Goal pixel of every model point.
    pub goal_pixels: Vec<[f64; 2]>,
    /// Measured feature positions of every frame that produced a usable observation.
    pub frames: Vec<ImageFrame>,
}

fn reduce_run(outcome: PoseReachOutcome) -> PoseReachRun {
    let PoseReachOutcome { log, report } = outcome;
    let frames = log
        .steps
        .iter()
        .filter_map(|s| {
            s.overlay.as_ref().map(|o| ImageFrame {
                time_s: s.sim_time_s,
                pixels: o.points.iter().map(|p| [p.u, p.v]).collect(),
            })
        })
        .collect();
    let image_size = log
        .steps
        .iter()
        .find_map(|s| s.overlay.as_ref().map(|o| [o.width, o.height]))
        .unwrap_or([0, 0]);
    PoseReachRun {
        base_scenario: POSE_REACH_BASE_SCENARIO.to_owned(),
        fidelity: report.fidelity.code().to_string(),
        seed: report.seed,
        law: report.law,
        law_label: report.law_label,
        filter_applied: report.estimator_applied,
        tolerance: report.tolerance,
        draw: report.draw,
        metrics: report.metrics,
        min_manipulability: log.summary.min_manipulability,
        standoff_err_mm: log.steps.iter().map(|s| s.error.standoff_mm).collect(),
        lateral_err_mm: log
            .steps
            .iter()
            .map(|s| [s.error.along_track_mm, s.error.cross_track_mm])
            .collect(),
        time_s: report.time_s,
        pos_err_mm: report.pos_err_mm,
        rot_err_deg: report.rot_err_deg,
        image_size,
        goal_pixels: report.goal_pixels,
        frames,
    }
}

/// Run one analytical (tier A) pose-reach simulation with `vg_eval::run_pose_reach`.
pub fn pose_reach_run(opts: &PoseReachOptions) -> Result<PoseReachRun, String> {
    let cfg = opts.to_config()?;
    run_pose_reach(&cfg)
        .map(reduce_run)
        .map_err(|e| format!("{e:#}"))
}

/// Outcome of one trial without the time series (for convergence-basin scatters).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct PoseReachTrial {
    /// Seed of the trial.
    pub seed: u64,
    /// Law slug.
    pub law: GuidanceLawKind,
    /// Whether the target pose filter was in the loop.
    pub filter_applied: bool,
    /// Magnitude of the start position offset (mm).
    pub start_offset_pos_mm: f64,
    /// Magnitude of the start orientation offset (deg).
    pub start_offset_rot_deg: f64,
    /// Final pose within tolerance.
    pub success: bool,
    /// Final position error (mm).
    pub final_pos_err_mm: f64,
    /// Final orientation error (deg).
    pub final_rot_err_deg: f64,
    /// Time to converge (s), absent if the run did not converge.
    pub time_to_converge_s: Option<f64>,
    /// A model point left the image during the run.
    pub fov_exit: bool,
    /// The law latched a safe stop.
    pub stopped: bool,
    /// Steps with the singularity guard active.
    pub singularity_guard_steps: usize,
}

/// Run one pose-reach simulation and keep only its outcome.
pub fn pose_reach_trial(opts: &PoseReachOptions) -> Result<PoseReachTrial, String> {
    let cfg = opts.to_config()?;
    let report = run_pose_reach(&cfg).map_err(|e| format!("{e:#}"))?.report;
    let m = report.metrics;
    Ok(PoseReachTrial {
        seed: report.seed,
        law: report.law,
        filter_applied: report.estimator_applied,
        start_offset_pos_mm: report.draw.start_offset_pos_mm,
        start_offset_rot_deg: report.draw.start_offset_rot_deg,
        success: m.success,
        final_pos_err_mm: m.final_pos_err_mm,
        final_rot_err_deg: m.final_rot_err_deg,
        time_to_converge_s: m.time_to_converge_s,
        fov_exit: m.fov_exit,
        stopped: m.stopped,
        singularity_guard_steps: m.singularity_guard_steps,
    })
}

/// A guidance law as offered by the demo's selector.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct LawInfo {
    /// Law slug (the value of [`PoseReachOptions::law`] and of `vg-cli --law`).
    pub slug: GuidanceLawKind,
    /// Display name.
    pub label: String,
    /// One-sentence description.
    pub description: String,
    /// Whether the target pose filter changes what the law consumes.
    pub supports_filter: bool,
}

/// The four guidance laws, in comparison order.
#[must_use]
pub fn guidance_laws() -> Vec<LawInfo> {
    GuidanceLawKind::ALL
        .into_iter()
        .map(|k| LawInfo {
            slug: k,
            label: k.label().to_owned(),
            description: k.description().to_owned(),
            supports_filter: k.supports_estimator(),
        })
        .collect()
}

/// A joint sweep of the UR5e with one Cartesian velocity request resolved at every sample.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct DlsSweepOptions {
    /// Joint configuration at the start of the sweep (rad).
    pub q_start: [f64; 6],
    /// Joint configuration at the end of the sweep (rad).
    pub q_end: [f64; 6],
    /// Number of samples along the sweep (2..=2000).
    pub samples: usize,
    /// Requested flange twist `[vx, vy, vz, wx, wy, wz]` in the robot base frame (m/s, rad/s).
    pub twist: [f64; 6],
    /// Baseline damping `lambda_min`.
    pub lambda_min: f64,
    /// Additional damping at zero manipulability `lambda_max`.
    pub lambda_max: f64,
    /// Manipulability threshold `w0` of the schedule and of the singularity guard.
    pub manipulability_threshold: f64,
    /// Fraction of the rated joint speed the resolver allows.
    pub velocity_scale: f64,
}

impl Default for DlsSweepOptions {
    fn default() -> Self {
        let cfg = DlsConfig::default();
        let mut q_end = DEFAULT_INITIAL_Q;
        q_end[2] = 0.0;
        Self {
            q_start: DEFAULT_INITIAL_Q,
            q_end,
            samples: 200,
            twist: [0.0, 0.0, 0.05, 0.0, 0.0, 0.0],
            lambda_min: cfg.lambda_min,
            lambda_max: cfg.lambda_max,
            manipulability_threshold: cfg.manipulability_threshold,
            velocity_scale: cfg.velocity_scale,
        }
    }
}

/// Result of [`dls_sweep`]; every vector has one entry per sample.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct DlsSweep {
    /// Joint configuration (rad).
    pub q: Vec<[f64; 6]>,
    /// Yoshikawa manipulability `w`.
    pub manipulability: Vec<f64>,
    /// Damping factor `lambda(w)` from `DlsConfig::damping`.
    pub lambda: Vec<f64>,
    /// Twist the resolver accepted after its Cartesian speed clamp (m/s, rad/s).
    pub commanded_twist: Vec<[f64; 6]>,
    /// Joint velocities returned by `DlsVelocityResolver::resolve` (rad/s).
    pub joint_rates: Vec<[f64; 6]>,
    /// Flange twist those joint velocities produce, `J(q) * q_dot` (m/s, rad/s).
    pub achieved_twist: Vec<[f64; 6]>,
    /// Resolver status (`tracking`, `singularity_guard`, `limit_saturated`).
    pub status: Vec<ControllerStatus>,
    /// Joint velocities of the same resolver with damping 1e-6 and no joint speed limit.
    pub undamped_joint_rates: Vec<[f64; 6]>,
    /// Joint speed limit enforced by the resolver for each joint (rad/s).
    pub joint_speed_limit: [f64; 6],
    /// URDF names of the robot's link frames.
    pub link_names: Vec<String>,
    /// World position of every link frame origin at every sample (m), for drawing the arm.
    pub link_positions_m: Vec<Vec<[f64; 3]>>,
}

fn arr6(v: &[f64]) -> [f64; 6] {
    let mut out = [0.0; 6];
    for (o, x) in out.iter_mut().zip(v) {
        *o = *x;
    }
    out
}

/// Resolve one twist with the project's damped-least-squares resolver along a joint sweep.
pub fn dls_sweep(opts: &DlsSweepOptions) -> Result<DlsSweep, String> {
    if !(2..=2000).contains(&opts.samples) {
        return Err("samples must be between 2 and 2000".to_owned());
    }
    let numbers = opts
        .q_start
        .iter()
        .chain(&opts.q_end)
        .chain(&opts.twist)
        .chain(&[
            opts.lambda_min,
            opts.lambda_max,
            opts.manipulability_threshold,
            opts.velocity_scale,
        ])
        .all(|v| v.is_finite());
    if !numbers {
        return Err("all options must be finite numbers".to_owned());
    }
    if opts.lambda_min < 0.0 || opts.lambda_max < 0.0 || opts.velocity_scale <= 0.0 {
        return Err("damping must not be negative and velocity_scale must be positive".to_owned());
    }
    let cell = Workcell::new(&CalibrationMismatch::default()).map_err(|e| e.to_string())?;
    let model = cell.robot();
    if model.dof() != 6 {
        return Err(format!("expected a 6-joint arm, got {}", model.dof()));
    }
    let cfg = DlsConfig {
        lambda_min: opts.lambda_min,
        lambda_max: opts.lambda_max,
        manipulability_threshold: opts.manipulability_threshold,
        velocity_scale: opts.velocity_scale,
        ..DlsConfig::default()
    };
    let resolver = DlsVelocityResolver::new(cfg);
    let undamped = DlsVelocityResolver::new(DlsConfig {
        lambda_min: 1e-6,
        lambda_max: 0.0,
        velocity_scale: 1e12,
        ..cfg
    });
    let mut joint_speed_limit = [0.0; 6];
    for (l, j) in joint_speed_limit.iter_mut().zip(model.active_joints()) {
        *l = j.max_velocity * cfg.velocity_scale;
    }

    let n = opts.samples;
    let mut out = DlsSweep {
        q: Vec::with_capacity(n),
        manipulability: Vec::with_capacity(n),
        lambda: Vec::with_capacity(n),
        commanded_twist: Vec::with_capacity(n),
        joint_rates: Vec::with_capacity(n),
        achieved_twist: Vec::with_capacity(n),
        status: Vec::with_capacity(n),
        undamped_joint_rates: Vec::with_capacity(n),
        joint_speed_limit,
        link_names: model.links().to_vec(),
        link_positions_m: Vec::with_capacity(n),
    };
    for i in 0..n {
        let s = i as f64 / (n - 1) as f64;
        let mut q = [0.0; 6];
        for (k, qk) in q.iter_mut().enumerate() {
            *qk = opts.q_start[k] + s * (opts.q_end[k] - opts.q_start[k]);
        }
        let manip = model.manipulability(&q);
        let cmd = resolver.resolve(model, &q, opts.twist, ControllerStatus::Tracking, None);
        let free = undamped.resolve(model, &q, opts.twist, ControllerStatus::Tracking, None);
        let (_, jac) = model.tcp_jacobian(&q);
        let achieved = &jac * DVector::from_column_slice(&cmd.joint_vel_rad_s);

        out.q.push(q);
        out.manipulability.push(manip);
        out.lambda.push(cfg.damping(manip));
        out.commanded_twist.push(cmd.tcp_twist_base);
        out.joint_rates.push(arr6(&cmd.joint_vel_rad_s));
        out.achieved_twist.push(arr6(achieved.as_slice()));
        out.status.push(cmd.status);
        out.undamped_joint_rates.push(arr6(&free.joint_vel_rad_s));
        out.link_positions_m.push(
            cell.link_poses_world(&q)
                .iter()
                .map(|l| {
                    let t = l.world_se3_link.translation.vector;
                    [t.x, t.y, t.z]
                })
                .collect(),
        );
    }
    Ok(out)
}

/// Defaults of the damping schedule and the reference posture, for the demo's controls.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct DlsDefaults {
    /// `DlsSweepOptions::default()`.
    pub options: DlsSweepOptions,
    /// The reference posture `DEFAULT_INITIAL_Q` (rad).
    pub reference_q: [f64; 6],
    /// Names of the six active joints.
    pub joint_names: Vec<String>,
}

/// Defaults for the chapter 3 demo.
pub fn dls_defaults() -> Result<DlsDefaults, String> {
    let cell = Workcell::new(&CalibrationMismatch::default()).map_err(|e| e.to_string())?;
    Ok(DlsDefaults {
        options: DlsSweepOptions::default(),
        reference_q: DEFAULT_INITIAL_Q,
        joint_names: cell
            .robot()
            .active_joints()
            .iter()
            .map(|j| j.name.clone())
            .collect(),
    })
}
