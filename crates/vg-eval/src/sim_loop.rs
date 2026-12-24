//! Shared closed-loop simulation core ([ADR 0015](../../../docs/dev/adr/0015-simulation-loop-core.md)).
//!
//! Every runner (analytical E0, tier B image, E5 laser, G1 pose reach) is a [`LoopMode`]
//! driven by [`run_loop`] over one [`LoopKernel`]. The kernel owns what every loop shares —
//! the encoder/true joint state with hidden bias, the stateful actuator, the eye-in-hand
//! camera timer, the seeded noise stream, wall-clock bookkeeping, [`StepRecord`] assembly
//! and the [`ExperimentLog`] builder. A mode owns its observation channels (any payload
//! type), its perception and control, and its truth-side scoring.
//!
//! # RNG-order contract
//!
//! Results are byte-identical for a seed only if the order of draws from the shared
//! [`DeterministicRng`] never changes. Per step, [`run_loop`] calls, in this order:
//!
//! 1. resolve true poses, [`LoopMode::true_world_se3_object`], the assumed camera pose;
//! 2. [`LoopMode::begin_step`] (auxiliary sensors that run on their own timers);
//! 3. if [`LoopMode::capture_due`]: advance the camera timer, then [`LoopMode::capture`]
//!    (render noise, then the observation-queue latency / drop draws);
//! 4. [`LoopMode::deliver`] (poll the mode's queues, gates that may re-inject observations);
//! 5. [`LoopMode::control`] (perception-free controller step on assumed data only);
//! 6. [`LoopMode::score`] (ground truth, never fed back);
//! 7. the actuator step (servo-lag / repeatability draws), then the [`StepRecord`].
//!
//! A mode must draw from `k.rng` only inside the hook where the runner it replaces drew.
//! The golden-log guard (`crates/vg-eval/tests/golden_logs.rs`) checks this for every preset.

use std::cell::Cell;
use std::collections::VecDeque;

use anyhow::{Context, Result, ensure};
use etendue_kinematics::IkOptions;
use nalgebra::Isometry3;
use vg_control::MAX_CAPTURE_LEAD_S;
use vg_core::{
    CalibrationSet, CameraId, CellId, DeterministicRng, ExperimentLog, FidelityTier, FileContent,
    JointLimitsStep, LaserStepExt, NeesScale, ObservationEnvelope, ObservationStatus,
    ObservationSummary, OverlaySnapshot2D, RecoveryEvent, RobotCommand, RunSummary, StageWallMs,
    StepRecord, StereoStepExt, TaskError, TimingStepExt,
};
use vg_sim::workcell::ResolvedCellPoses;
use vg_sim::{ActuatorLimits, ActuatorState, ObservationQueue, TimingPerturbations, Workcell};
use vision_metrology::Image;

use crate::frame_sink::{EihFrameSink, RunCancelled, StepSink};
use crate::golden::GoldenHashes;
use crate::run_files::RunFiles;
use crate::runner::UPSTREAM_PINS;
use crate::scenarios::ScenarioConfig;
use crate::wall_clock::WallClock;

/// A pipeline stage whose host wall time is logged ([`StageWallMs`]).
#[derive(Clone, Copy, Debug)]
pub(crate) enum Stage {
    /// Simulated camera render.
    Render,
    /// Survey-frame scene understanding.
    Understand,
    /// Cold-start detection.
    Detect,
    /// Pose tracking.
    Track,
    /// Whole capture hook of a runner that does not split it.
    Capture,
    /// Controller step.
    Control,
}

/// Per-step wall-time accumulator. Modes bracket a stage with [`Self::start`] and
/// [`Self::stop`]; [`run_loop`] drains it into the step record. Wall time is only logged:
/// it never enters simulated time or any control decision (invariant 7). Interior
/// mutability lets stages inside `&LoopKernel` hooks report.
#[derive(Debug, Default)]
pub(crate) struct StageTimer {
    ms: Cell<[Option<f64>; 6]>,
}

impl StageTimer {
    /// Start a stopwatch for one stage.
    #[must_use]
    pub(crate) fn start(&self) -> WallClock {
        WallClock::start()
    }

    /// Add the time since `clock` to `stage` (a stage hit twice in a step accumulates).
    pub(crate) fn stop(&self, stage: Stage, clock: WallClock) {
        let mut a = self.ms.get();
        let slot = &mut a[stage as usize];
        *slot = Some(slot.unwrap_or(0.0) + clock.elapsed_ms());
        self.ms.set(a);
    }

    /// Drain the stages of this step. `None` when nothing was measured or on wasm, where
    /// the clock reads zero.
    fn take(&self) -> Option<StageWallMs> {
        let a = self.ms.replace([None; 6]);
        if !WallClock::MEASURES || a.iter().all(Option::is_none) {
            return None;
        }
        Some(StageWallMs {
            render: a[Stage::Render as usize],
            understand: a[Stage::Understand as usize],
            detect: a[Stage::Detect as usize],
            track: a[Stage::Track as usize],
            capture: a[Stage::Capture as usize],
            control: a[Stage::Control as usize],
        })
    }
}

/// Encoder angles plus the hidden per-joint bias of `limits`: the true joint state at start.
pub(crate) fn apply_joint_bias(q: &[f64], limits: &ActuatorLimits) -> Vec<f64> {
    if limits.joint_bias_rad.is_empty() {
        q.to_vec()
    } else {
        q.iter()
            .enumerate()
            .map(|(i, &qi)| qi + limits.joint_bias_rad.get(i).copied().unwrap_or(0.0))
            .collect()
    }
}

/// A robot stated without error must not have a simulated one.
fn check_exact_robot(
    assumed: &CalibrationSet,
    limits: &ActuatorLimits,
    dof: usize,
) -> vg_core::Result<()> {
    assumed.robot_uncertainty.as_ref().map_or(Ok(()), |r| {
        let error = apply_joint_bias(&vec![0.0; dof], limits);
        r.check_exact_against(&error, limits.repeatability_std_rad)
    })
}

fn interpolate_q_history(
    history: &VecDeque<(f64, Vec<f64>)>,
    t_query: f64,
    fallback: &[f64],
) -> Vec<f64> {
    if history.is_empty() {
        return fallback.to_vec();
    }
    if t_query <= history.front().expect("non-empty").0 {
        return history.front().expect("non-empty").1.clone();
    }
    let last = history.back().expect("non-empty");
    if t_query >= last.0 {
        if history.len() >= 2 {
            let prev = &history[history.len() - 2];
            let dt = (last.0 - prev.0).max(1e-6);
            let extra = (t_query - last.0).min(0.15);
            return last
                .1
                .iter()
                .zip(&prev.1)
                .map(|(ql, qp)| ql + ((ql - qp) / dt) * extra)
                .collect();
        }
        return last.1.clone();
    }
    for ((t0, q0), (t1, q1)) in history.iter().zip(history.iter().skip(1)) {
        if t_query >= *t0 && t_query <= *t1 {
            let alpha = ((t_query - t0) / (t1 - t0).max(1e-9)).clamp(0.0, 1.0);
            return q0
                .iter()
                .zip(q1)
                .map(|(a, b)| a + alpha * (b - a))
                .collect();
        }
    }
    fallback.to_vec()
}

/// Whether a frame stamped `stamp_s` and first seen at `t_sim` is one that the controllers
/// refuse: its stamp is more than [`MAX_CAPTURE_LEAD_S`] ahead of the control clock.
pub(crate) fn is_from_future(t_sim: f64, stamp_s: f64) -> bool {
    stamp_s - t_sim > MAX_CAPTURE_LEAD_S + 1e-9
}

/// Observation status as the controller sees it at `t_sim`: a usable observation older than
/// `max_stale_s` or from the future ([`is_from_future`]) is reported [`ObservationStatus::Stale`].
pub(crate) fn effective_obs_status<T>(
    t_sim: f64,
    env: &ObservationEnvelope<T>,
    max_stale_s: f64,
) -> ObservationStatus {
    if !env.status.is_usable() {
        env.status
    } else if (t_sim - env.capture_time_s) > max_stale_s + 1e-9
        || is_from_future(t_sim, env.capture_time_s)
    {
        ObservationStatus::Stale
    } else {
        env.status
    }
}

/// Joint configuration that puts the eye-in-hand camera at `world_se3_cam`, given the
/// flange-to-camera transform `tool0_se3_cam` (true or assumed, as the runner declares).
pub(crate) fn solve_camera_ik(
    cell: &Workcell,
    world_se3_cam: &Isometry3<f64>,
    tool0_se3_cam: &Isometry3<f64>,
    seed_q: &[f64],
    what: &'static str,
) -> Result<Vec<f64>> {
    let base_se3_tool0 = world_se3_cam * tool0_se3_cam.inverse();
    let sol = cell
        .robot()
        .ik(&base_se3_tool0, seed_q, &IkOptions::default())
        .context(what)?;
    Ok(sol.q)
}

/// Refuse a start pose where the actuator holds no joint, because it is outside the joint limits
/// or within the margin that `limits` keeps from them; the error names the joint.
pub(crate) fn check_start_pose(cell: &Workcell, limits: &ActuatorLimits, q: &[f64]) -> Result<()> {
    let margin = limits.position_margin_rad;
    for (i, (&q, joint)) in q.iter().zip(cell.robot().active_joints()).enumerate() {
        let (lo, hi) = (joint.lower + margin, joint.upper - margin);
        ensure!(
            (lo..=hi).contains(&q),
            "start pose: joint {} (`{}`) at {q:.4} rad is outside its limits, {lo:.4} to {hi:.4} rad \
             with the margin of {margin} rad",
            i + 1,
            joint.name
        );
    }
    Ok(())
}

/// The summary logged when no observation has arrived yet.
#[must_use]
pub(crate) fn lost_summary() -> ObservationSummary {
    ObservationSummary {
        seq: None,
        status: ObservationStatus::Lost,
        age_ms: 0.0,
        quality: 0.0,
        observed_lateral_mm: None,
        sigma_lat_mm: None,
        sigma_yaw_deg: None,
        tip_sigma_lat_mm: None,
        tip_sigma_yaw_deg: None,
        perception_lat_err_mm: None,
        perception_yaw_err_deg: None,
        is_predicted: false,
    }
}

/// Sequence, effective status, age (negative for a frame stamped ahead of the control clock)
/// and quality of `env` at `t_sim`; the payload-specific
/// fields are left empty for the mode to fill. `None` gives [`lost_summary`].
#[must_use]
pub(crate) fn base_summary<T>(
    t_sim: f64,
    env: Option<&ObservationEnvelope<T>>,
    max_stale_s: f64,
) -> ObservationSummary {
    match env {
        Some(env) => ObservationSummary {
            seq: Some(env.seq),
            status: effective_obs_status(t_sim, env, max_stale_s),
            age_ms: (t_sim - env.capture_time_s) * 1000.0,
            quality: env.quality,
            ..lost_summary()
        },
        None => lost_summary(),
    }
}

/// One captured observation on its way into an [`ObsChannel`].
pub(crate) struct Capture<T> {
    /// Sensor that captured it.
    pub camera: CameraId,
    /// True exposure time (s): decides dropouts and arrival.
    pub capture_time_s: f64,
    /// Exposure time stamp as the camera clock reports it (s).
    pub stamp_s: f64,
    /// Assumed camera pose at the stamped time.
    pub assumed_world_se3_camera: Isometry3<f64>,
    /// Status reported by perception.
    pub status: ObservationStatus,
    /// Quality reported by perception.
    pub quality: f64,
    /// Measurement, if any.
    pub payload: Option<T>,
}

impl<T> Capture<T> {
    /// An eye-in-hand capture of this step.
    pub(crate) const fn eih(
        s: &StepCtx,
        status: ObservationStatus,
        quality: f64,
        payload: Option<T>,
    ) -> Self {
        Self {
            camera: CameraId::EyeInHand,
            capture_time_s: s.t_sim,
            stamp_s: s.cap_stamp_s,
            assumed_world_se3_camera: s.assumed_cam_cap,
            status,
            quality,
            payload,
        }
    }
}

/// A delayed, lossy observation stream of any payload type plus the latest delivered
/// envelope. Modes own one channel per sensor stream.
pub(crate) struct ObsChannel<T> {
    queue: ObservationQueue<T>,
    latest: Option<ObservationEnvelope<T>>,
    /// `latest` was delivered with a time stamp too far ahead of the control clock. The
    /// controllers refuse such a frame for good, also when its lead has shrunk.
    latest_from_future: bool,
}

impl<T: Clone> ObsChannel<T> {
    /// Empty channel.
    pub(crate) fn new() -> Self {
        Self {
            queue: ObservationQueue::new(),
            latest: None,
            latest_from_future: false,
        }
    }

    /// Enqueue `cap` with the staged latency / jitter / drops of `timing` (draws from `rng`).
    pub(crate) fn push_with(
        &mut self,
        timing: &TimingPerturbations,
        rng: &mut DeterministicRng,
        cap: Capture<T>,
    ) {
        self.queue.push_capture(
            cap.camera,
            cap.capture_time_s,
            cap.assumed_world_se3_camera,
            timing,
            rng,
            cap.status,
            cap.quality,
            cap.payload,
        );
        self.queue.restamp_latest(cap.stamp_s);
    }

    /// Hand over the next observation that has arrived by `t_sim` without storing it.
    pub(crate) fn take_ready(&mut self, t_sim: f64) -> Option<ObservationEnvelope<T>> {
        self.queue.poll_ready(t_sim)
    }

    /// Deliver the next observation that has arrived by `t_sim` into [`Self::latest`].
    pub(crate) fn poll(&mut self, t_sim: f64) {
        if let Some(env) = self.queue.poll_ready(t_sim) {
            self.latest_from_future = is_from_future(t_sim, env.capture_time_s);
            self.latest = Some(env);
        }
    }

    /// The latest delivered observation.
    pub(crate) const fn latest(&self) -> Option<&ObservationEnvelope<T>> {
        self.latest.as_ref()
    }

    /// [`base_summary`] of the latest delivered observation.
    pub(crate) fn summary(&self, t_sim: f64, max_stale_s: f64) -> ObservationSummary {
        let mut summary = base_summary(t_sim, self.latest(), max_stale_s);
        if self.latest_from_future && summary.status.is_usable() {
            summary.status = ObservationStatus::Stale;
        }
        summary
    }
}

/// State every closed loop shares: configuration, cell, seeded noise stream, joint state,
/// actuator and the eye-in-hand camera timer.
pub(crate) struct LoopKernel<'a> {
    /// Scenario configuration.
    pub cfg: &'a ScenarioConfig,
    /// Simulated workcell (true and assumed calibration).
    pub cell: &'a Workcell,
    /// Sensor/actuator noise stream (see the RNG-order contract in the module docs).
    pub rng: DeterministicRng,
    /// Stateful actuator (servo lag, command delay).
    pub act_state: ActuatorState,
    /// Encoder joint angles visible to the controller (rad).
    pub q: Vec<f64>,
    /// True joint angles including the hidden bias (rad).
    pub true_q: Vec<f64>,
    /// Joint velocities (rad/s).
    pub q_dot: Vec<f64>,
    /// Next eye-in-hand capture time (s).
    pub next_capture_s: f64,
    /// Eye-in-hand camera period (s).
    pub cam_period_s: f64,
    /// Number of simulation steps.
    pub n_steps: usize,
    /// The files that the configuration names.
    pub files: RunFiles,
    /// Per-stage wall time of the current step.
    pub stages: StageTimer,
    /// Recent encoder angles by robot time; filled only when the camera clock is off (`F10`).
    q_history: VecDeque<(f64, Vec<f64>)>,
    run_clock: WallClock,
    /// Wall time spent inside the [`StepSink`] (pacing, encoding): not part of the run.
    sink_wall_ms: f64,
}

/// Number of steps of a run, at least one.
pub(crate) fn step_count(cfg: &ScenarioConfig) -> usize {
    (cfg.duration_s / cfg.dt_s).round().max(1.0) as usize
}

impl<'a> LoopKernel<'a> {
    /// Start a loop at encoder angles `q0`, applying the hidden joint bias of `cfg.actuator`.
    /// `run_clock` is the wall-clock stopwatch started when the run began.
    pub(crate) fn new(
        cfg: &'a ScenarioConfig,
        cell: &'a Workcell,
        files: RunFiles,
        rng: DeterministicRng,
        q0: Vec<f64>,
        run_clock: WallClock,
    ) -> Self {
        let dof = cell.robot().dof();
        let true_q = apply_joint_bias(&q0, &cfg.actuator);
        Self {
            cfg,
            cell,
            rng,
            act_state: ActuatorState::new(dof),
            q: q0,
            true_q,
            q_dot: vec![0.0_f64; dof],
            next_capture_s: 0.0,
            cam_period_s: 1.0 / cfg.timing.camera_fps.max(1.0),
            n_steps: step_count(cfg),
            files,
            stages: StageTimer::default(),
            q_history: VecDeque::new(),
            run_clock,
            sink_wall_ms: 0.0,
        }
    }

    /// The camera's time stamp for an exposure at `t_sim`, and the encoder angles a consumer
    /// that trusts the stamp looks up for it (unmodelled camera-to-robot clock error, `F10`).
    fn capture_clock(&mut self, t_sim: f64) -> (f64, Vec<f64>) {
        let t = &self.cfg.timing;
        if t.clock_offset_s == 0.0 && t.clock_drift_ppm == 0.0 {
            return (t_sim, self.q.clone());
        }
        if self.q_history.len() >= 256 {
            self.q_history.pop_front();
        }
        self.q_history.push_back((t_sim, self.q.clone()));
        let stamp_s = t_sim + t.clock_offset_s + 1e-6 * t.clock_drift_ppm * t_sim;
        let q = interpolate_q_history(&self.q_history, stamp_s, &self.q);
        (stamp_s, q)
    }

    /// The eye-in-hand camera timer has elapsed at `t_sim`.
    #[must_use]
    pub(crate) fn camera_due(&self, t_sim: f64) -> bool {
        t_sim + 1e-12 >= self.next_capture_s
    }

    /// Enqueue `cap` on `ch` with the scenario's eye-in-hand timing perturbations.
    pub(crate) fn push<T: Clone>(&mut self, ch: &mut ObsChannel<T>, cap: Capture<T>) {
        ch.push_with(&self.cfg.timing, &mut self.rng, cap);
    }

    /// Wall-clock time since the run started (ms), without the time the step sink took.
    #[must_use]
    pub(crate) fn total_wall_ms(&self) -> f64 {
        (self.run_clock.elapsed_ms() - self.sink_wall_ms).max(0.0)
    }

    /// [`ExperimentLog`] of this scenario run.
    pub(crate) fn experiment_log(
        &self,
        steps: Vec<StepRecord>,
        summary: RunSummary,
        planned_path_world_m: Vec<[f64; 3]>,
    ) -> Result<ExperimentLog> {
        scenario_log(
            self.cell.cell(),
            self.cfg,
            self.files.contents(),
            steps,
            summary,
            planned_path_world_m,
        )
    }
}

/// Per-step context resolved by the kernel before any mode hook runs.
pub(crate) struct StepCtx {
    /// Step index.
    pub step_idx: usize,
    /// Simulation time (s).
    pub t_sim: f64,
    /// True cell poses at the true joint state.
    pub poses: ResolvedCellPoses,
    /// True object pose from [`LoopMode::true_world_se3_object`].
    pub true_world_se3_object: Isometry3<f64>,
    /// Assumed eye-in-hand camera pose from the encoder angles.
    pub assumed_cam_now: Isometry3<f64>,
    /// Time stamp the camera puts on an exposure taken now (`t_sim` plus any clock error).
    pub cap_stamp_s: f64,
    /// Encoder angles looked up for [`Self::cap_stamp_s`].
    pub cap_q: Vec<f64>,
    /// Assumed eye-in-hand camera pose at [`Self::cap_q`]. Perception of a capture uses this;
    /// [`Self::assumed_cam_now`] is for control, which reads the robot directly.
    pub assumed_cam_cap: Isometry3<f64>,
}

/// The mode-specific part of a [`StepRecord`].
pub(crate) struct StepExtras {
    /// Observation summary.
    pub observation: ObservationSummary,
    /// Ground-truth task error.
    pub error: TaskError,
    /// Normalised estimation error squared, if scored.
    pub nees: Option<f64>,
    /// Scale of `nees`.
    pub nees_scale: NeesScale,
    /// Recovery event of this step.
    pub recovery_event: Option<RecoveryEvent>,
    /// Image overlay of this step.
    pub overlay: Option<OverlaySnapshot2D>,
    /// Laser profile points (world, m).
    pub profile_3d_world_m: Vec<[f64; 3]>,
    /// Estimated surface normal (world).
    pub estimated_normal_world: Option<[f64; 3]>,
    /// Where the laser follower's direction of travel comes from.
    pub seam_direction_source: Option<vg_core::SeamDirectionSource>,
    /// Measured direction of the seam.
    pub seam_direction: Option<vg_core::SeamDirection>,
    /// How the seam point of this step's frame was found.
    pub seam_point_basis: Option<vg_core::SeamPointBasis>,
    /// Groove cross-section area (mm²).
    pub groove_area_mm2: Option<f64>,
    /// Commanded feed speed (mm/s).
    pub commanded_feed_mm_s: Option<f64>,
    /// Cross-sensor watchdog residual (px).
    pub cross_sensor_residual_px: Option<f64>,
    /// The cross-sensor watchdog could not judge this frame.
    pub cross_sensor_unevaluated: bool,
    /// Angle between the tool axis and the true surface normal (deg).
    pub normal_err_deg: Option<f64>,
    /// Pitch check of the stereo pair.
    pub stereo: StereoStepExt,
    /// G7 object-follow record.
    pub object_pose: Option<vg_core::ObjectPoseStep>,
}

impl StepExtras {
    /// Extras with only the observation summary and task error set.
    pub(crate) const fn new(observation: ObservationSummary, error: TaskError) -> Self {
        Self {
            observation,
            error,
            nees: None,
            nees_scale: NeesScale::HalfChi2Dof2,
            recovery_event: None,
            overlay: None,
            profile_3d_world_m: Vec::new(),
            estimated_normal_world: None,
            seam_direction_source: None,
            seam_direction: None,
            seam_point_basis: None,
            groove_area_mm2: None,
            commanded_feed_mm_s: None,
            cross_sensor_residual_px: None,
            cross_sensor_unevaluated: false,
            normal_err_deg: None,
            stereo: StereoStepExt {
                stereo_pitch_check: None,
                stereo_pitch_residual_px: None,
            },
            object_pose: None,
        }
    }
}

/// The kernel-owned part of a [`StepRecord`].
pub(crate) struct StepCommon {
    /// Step index.
    pub step: usize,
    /// Simulation time (s).
    pub sim_time_s: f64,
    /// Host wall time of the step (ms).
    pub wall_step_ms: f64,
    /// Encoder joint angles (rad).
    pub q: Vec<f64>,
    /// Joint velocities (rad/s).
    pub q_dot: Vec<f64>,
    /// True TCP pose.
    pub true_world_se3_tcp: Isometry3<f64>,
    /// True camera pose.
    pub true_world_se3_cam: Isometry3<f64>,
    /// True object pose.
    pub true_world_se3_object: Isometry3<f64>,
    /// Assumed TCP pose.
    pub assumed_world_se3_tcp: Option<Isometry3<f64>>,
    /// Assumed camera pose.
    pub assumed_world_se3_cam: Option<Isometry3<f64>>,
    /// Whether the true poses are ground truth.
    pub has_ground_truth_poses: bool,
    /// Assumed calibration version.
    pub assumed_calibration_version: String,
    /// Controller command.
    pub command: RobotCommand,
    /// Actuator saturated this step.
    pub actuator_saturated: bool,
    /// Manipulability at the encoder angles.
    pub manipulability: f64,
    /// Minimum joint-limit margin (rad).
    pub min_joint_margin_rad: Option<f64>,
    /// Joint limits that acted in the step.
    pub joint_limits: Option<JointLimitsStep>,
    /// Per-stage wall time of the step, if measured.
    pub stage_wall_ms: Option<StageWallMs>,
}

/// The one place a [`StepRecord`] is put together.
#[must_use]
pub(crate) fn assemble_step_record(c: StepCommon, e: StepExtras) -> StepRecord {
    StepRecord {
        step: c.step,
        sim_time_s: c.sim_time_s,
        wall_step_ms: c.wall_step_ms,
        q: c.q,
        q_dot: c.q_dot,
        true_world_se3_tcp: c.true_world_se3_tcp,
        true_world_se3_cam: c.true_world_se3_cam,
        true_world_se3_object: c.true_world_se3_object,
        assumed_world_se3_tcp: c.assumed_world_se3_tcp,
        assumed_world_se3_cam: c.assumed_world_se3_cam,
        has_ground_truth_poses: c.has_ground_truth_poses,
        observation: e.observation,
        assumed_calibration_version: c.assumed_calibration_version,
        command: c.command,
        actuator_saturated: c.actuator_saturated,
        manipulability: c.manipulability,
        min_joint_margin_rad: c.min_joint_margin_rad,
        joint_limits: c.joint_limits,
        error: e.error,
        nees: e.nees,
        nees_scale: e.nees_scale,
        recovery_event: e.recovery_event,
        overlay: e.overlay,
        laser: LaserStepExt {
            profile_3d_world_m: e.profile_3d_world_m,
            estimated_normal_world: e.estimated_normal_world,
            seam_direction_source: e.seam_direction_source,
            seam_direction: e.seam_direction,
            seam_point_basis: e.seam_point_basis,
            groove_area_mm2: e.groove_area_mm2,
            commanded_feed_mm_s: e.commanded_feed_mm_s,
            cross_sensor_residual_px: e.cross_sensor_residual_px,
            cross_sensor_unevaluated: e.cross_sensor_unevaluated,
            normal_err_deg: e.normal_err_deg,
        },
        stereo: e.stereo,
        object_pose: e.object_pose,
        timing: TimingStepExt {
            stage_wall_ms: c.stage_wall_ms,
        },
    }
}

/// The one place an [`ExperimentLog`] is put together. It has no planned path, and the program
/// that asked for the run adds its own name.
#[must_use]
pub(crate) fn build_experiment_log(
    scenario_id: String,
    fidelity: FidelityTier,
    seed: u64,
    cell: CellId,
    config: serde_json::Value,
    steps: Vec<StepRecord>,
    summary: RunSummary,
) -> ExperimentLog {
    ExperimentLog {
        schema_version: ExperimentLog::SCHEMA_VERSION,
        scenario_id,
        fidelity,
        seed,
        upstream_pins: UPSTREAM_PINS.to_owned(),
        program: None,
        host_platform: Some(GoldenHashes::platform_key()),
        cell: Some(cell),
        tool: None,
        config,
        files: Vec::new(),
        steps,
        summary,
        planned_path_world_m: Vec::new(),
    }
}

/// [`ExperimentLog`] of a scenario run in `cell`, echoing `cfg`.
pub(crate) fn scenario_log(
    cell: &vg_sim::Cell,
    cfg: &ScenarioConfig,
    files: &[FileContent],
    steps: Vec<StepRecord>,
    summary: RunSummary,
    planned_path_world_m: Vec<[f64; 3]>,
) -> Result<ExperimentLog> {
    let log = build_experiment_log(
        cfg.id.slug().to_owned(),
        cfg.fidelity,
        cfg.seed,
        cell.id().clone(),
        serde_json::to_value(cfg)?,
        steps,
        summary,
    );
    Ok(ExperimentLog {
        planned_path_world_m,
        tool: cell.tool().map(|t| t.id.clone()),
        files: files.to_vec(),
        ..log
    })
}

/// One runner's part of the closed loop. See the module docs for the call order.
pub(crate) trait LoopMode {
    /// What the run returns.
    type Outcome;

    /// True object pose at `t_sim` (truth; used for rendering and scoring only).
    fn true_world_se3_object(
        &self,
        k: &LoopKernel<'_>,
        poses: &ResolvedCellPoses,
        t_sim: f64,
    ) -> Isometry3<f64>;

    /// Called every step before the eye-in-hand capture check (auxiliary sensors on their
    /// own timers, per-step histories).
    fn begin_step(&mut self, _k: &mut LoopKernel<'_>, _s: &StepCtx) -> Result<()> {
        Ok(())
    }

    /// Whether the eye-in-hand camera captures this step. The kernel advances its camera
    /// timer whenever this returns `true`. Default: the camera timer.
    fn capture_due(&self, k: &LoopKernel<'_>, s: &StepCtx) -> bool {
        k.camera_due(s.t_sim)
    }

    /// The mode times its own stages inside [`Self::capture`] through
    /// [`LoopKernel::stages`]. Otherwise the kernel reports the whole hook as
    /// [`Stage::Capture`].
    fn splits_capture_stages(&self) -> bool {
        false
    }

    /// Capture, perceive and enqueue an eye-in-hand observation.
    fn capture(
        &mut self,
        k: &mut LoopKernel<'_>,
        s: &StepCtx,
        sink: Option<&mut dyn EihFrameSink>,
    ) -> Result<()>;

    /// Deliver arrived observations from the mode's channels.
    fn deliver(&mut self, k: &mut LoopKernel<'_>, s: &StepCtx) -> Result<()>;

    /// Controller step on assumed data only.
    fn control(&mut self, k: &mut LoopKernel<'_>, s: &StepCtx) -> Result<RobotCommand>;

    /// Observation summary and ground-truth scoring of this step (never fed back).
    fn score(
        &mut self,
        k: &LoopKernel<'_>,
        s: &StepCtx,
        command: &RobotCommand,
    ) -> Result<StepExtras>;

    /// Build the outcome from the recorded steps.
    fn finish(self, k: LoopKernel<'_>, steps: Vec<StepRecord>) -> Result<Self::Outcome>;
}

/// Forwards frames to the run's own frame sink and keeps the newest one for the step sink.
struct ImageTee<'s> {
    inner: Option<&'s mut dyn EihFrameSink>,
    last: Option<Image<u8>>,
}

impl EihFrameSink for ImageTee<'_> {
    fn on_eih_frame(&mut self, step_index: usize, sim_time_s: f64, image: &Image<u8>) {
        if let Some(inner) = self.inner.as_mut() {
            inner.on_eih_frame(step_index, sim_time_s, image);
        }
        self.last = Some(image.clone());
    }
}

/// Run `mode` over `k` for `k.n_steps` steps, handing captured eye-in-hand frames to `sink`
/// and every finished step to `step_sink`, which may cancel the run ([`RunCancelled`]).
pub(crate) fn run_loop<M: LoopMode>(
    mut k: LoopKernel<'_>,
    mut mode: M,
    sink: Option<&mut dyn EihFrameSink>,
    mut step_sink: Option<&mut dyn StepSink>,
) -> Result<M::Outcome> {
    check_start_pose(k.cell, &k.cfg.actuator, &k.q)?;
    let live = step_sink.as_ref().is_some_and(|s| s.wants_images());
    let mut tee = ImageTee {
        inner: sink,
        last: None,
    };
    let cell = k.cell;
    let robot = cell.robot();
    check_exact_robot(
        cell.assumed_calibration().inner(),
        &k.cfg.actuator,
        robot.dof(),
    )?;
    let mut steps = Vec::with_capacity(k.n_steps);
    for step_idx in 0..k.n_steps {
        let step_wall_start = WallClock::start();
        let t_sim = step_idx as f64 * k.cfg.dt_s;

        let poses = cell.resolve_true_poses(&k.true_q);
        let true_world_se3_object = mode.true_world_se3_object(&k, &poses, t_sim);
        let assumed_cam_now = cell.assumed_world_se3_cam_eih(&k.q);
        let (cap_stamp_s, cap_q) = k.capture_clock(t_sim);
        let assumed_cam_cap = cell.assumed_world_se3_cam_eih(&cap_q);
        let s = StepCtx {
            step_idx,
            t_sim,
            poses,
            true_world_se3_object,
            assumed_cam_now,
            cap_stamp_s,
            cap_q,
            assumed_cam_cap,
        };

        mode.begin_step(&mut k, &s)?;
        if mode.capture_due(&k, &s) {
            k.next_capture_s += k.cam_period_s;
            // Only a live run pays for keeping the image; otherwise the sink is passed through.
            let frame_sink: Option<&mut dyn EihFrameSink> = if live {
                Some(&mut tee)
            } else {
                tee.inner
                    .as_mut()
                    .map(|x| &mut **x as &mut dyn EihFrameSink)
            };
            let clock = k.stages.start();
            mode.capture(&mut k, &s, frame_sink)?;
            if !mode.splits_capture_stages() {
                k.stages.stop(Stage::Capture, clock);
            }
        }
        mode.deliver(&mut k, &s)?;
        let clock = k.stages.start();
        let command = mode.control(&mut k, &s)?;
        k.stages.stop(Stage::Control, clock);
        let extras = mode.score(&k, &s, &command)?;

        let manipulability = robot.manipulability(&k.q);
        let act = k.act_state.step(
            robot,
            &k.cfg.actuator,
            &k.q,
            &k.q_dot,
            &command.joint_vel_rad_s,
            k.cfg.dt_s,
            &mut k.rng,
        );
        let assumed_tcp_now = robot.tcp_pose(&k.q);
        let stage_wall_ms = k.stages.take();
        let common = StepCommon {
            step: step_idx,
            sim_time_s: t_sim,
            wall_step_ms: step_wall_start.elapsed_ms(),
            q: std::mem::replace(&mut k.q, act.q),
            q_dot: std::mem::replace(&mut k.q_dot, act.q_dot),
            true_world_se3_tcp: s.poses.world_se3_tcp,
            true_world_se3_cam: s.poses.world_se3_cam_eih,
            true_world_se3_object: s.true_world_se3_object,
            assumed_world_se3_tcp: Some(assumed_tcp_now),
            assumed_world_se3_cam: Some(s.assumed_cam_now),
            has_ground_truth_poses: true,
            assumed_calibration_version: cell.assumed_calibration().inner().version.clone(),
            command,
            actuator_saturated: act.saturated,
            manipulability,
            min_joint_margin_rad: Some(act.min_joint_margin_rad),
            joint_limits: (act.limits != JointLimitsStep::default()).then_some(act.limits),
            stage_wall_ms,
        };
        k.true_q = act.true_q;
        let record = assemble_step_record(common, extras);
        if let Some(observer) = step_sink.as_mut() {
            let image = tee.last.take();
            let clock = WallClock::start();
            let flow = observer.on_step(&record, image.as_ref());
            k.sink_wall_ms += clock.elapsed_ms();
            if flow.is_break() {
                return Err(RunCancelled.into());
            }
        }
        steps.push(record);
    }
    mode.finish(k, steps)
}

#[cfg(test)]
mod tests {
    use vg_core::{RobotError, RobotUncertainty};

    use super::*;

    /// One simulated joint error is given and the other five joints have none.
    #[test]
    fn a_run_refuses_a_joint_error_that_the_cell_states_as_zero() {
        let cell = Workcell::nominal(vg_sim::Cell::built_in()).unwrap();
        let mut assumed = cell.assumed_calibration().inner().clone();
        let limits = ActuatorLimits {
            joint_bias_rad: vec![1e-3],
            ..ActuatorLimits::default()
        };
        let mut check = |sigma_rad: Vec<f64>| {
            let error = RobotError::Joints { sigma_rad };
            assumed.robot_uncertainty = Some(RobotUncertainty::new(Some(error), None).unwrap());
            check_exact_robot(&assumed, &limits, 6)
        };
        check(vec![1e-3, 0.0, 0.0, 0.0, 0.0, 0.0]).unwrap();
        assert!(check(vec![0.0; 6]).is_err());
        assert!(check(vec![1e-3; 7]).is_err());
        check_exact_robot(cell.assumed_calibration().inner(), &limits, 6).unwrap();

        // The noise that the cell states as zero.
        assumed.robot_uncertainty = Some(RobotUncertainty::new(None, Some(0.0)).unwrap());
        let noisy = ActuatorLimits {
            repeatability_std_rad: 1.5e-4,
            ..ActuatorLimits::default()
        };
        assert!(check_exact_robot(&assumed, &noisy, 6).is_err());
        check_exact_robot(&assumed, &ActuatorLimits::default(), 6).unwrap();
    }

    #[test]
    fn a_frame_from_the_future_is_logged_as_such() {
        let env = |capture_time_s| ObservationEnvelope {
            seq: 1,
            camera_id: CameraId::EyeInHand,
            capture_time_s,
            arrival_time_s: capture_time_s,
            frame_id: "world".to_owned(),
            assumed_world_se3_camera_at_capture: Isometry3::identity(),
            quality: 1.0,
            status: ObservationStatus::Valid,
            timings: vg_core::ObservationTimings::default(),
            payload: Some(()),
        };
        let at_1s = |capture_time_s| base_summary(1.0, Some(&env(capture_time_s)), 0.25);
        // Within the clock tolerance of the controllers: usable, 30 ms ahead.
        let ahead = at_1s(1.03);
        assert_eq!(ahead.status, ObservationStatus::Valid);
        assert!((ahead.age_ms + 30.0).abs() < 1e-9, "{}", ahead.age_ms);
        // Beyond it the controllers refuse the frame, and the log says so.
        assert_eq!(at_1s(1.5).status, ObservationStatus::Stale);
        assert_eq!(at_1s(0.9).status, ObservationStatus::Valid);
        assert_eq!(at_1s(0.7).status, ObservationStatus::Stale);
    }
}

#[cfg(test)]
mod deviation_tests {
    use nalgebra::Point3;
    use vg_sim::{CalibrationMismatch, Cell, LaserCalibrationMismatch, StereoCalibrationMismatch};

    use super::*;
    use crate::scenarios::ScenarioId;

    /// Joint and camera clock errors act in the loop, the others in the cell. None of them
    /// reaches the cell file, the assumed calibration or the encoder angles. The clock error is
    /// seen only in the time stamp of a frame, as from a real camera.
    #[test]
    fn every_deviation_of_a_scenario_stays_on_the_true_side() {
        let nominal = ScenarioConfig::preset(ScenarioId::E4EyeInHandContourFollow);
        let mut cfg = nominal.clone();
        cfg.calibration_mismatch = CalibrationMismatch {
            eih_dx_mm: 2.0,
            eih_dyaw_deg: 1.0,
            ext_d_mm: [1.0, 2.0, 3.0],
            ..Default::default()
        };
        cfg.laser_mismatch = LaserCalibrationMismatch {
            normal_tilt_deg: 1.0,
            offset_mm: 2.0,
            ..Default::default()
        };
        cfg.stereo_mismatch = StereoCalibrationMismatch {
            eih_baseline_mm: 1.0,
            ext_pitch_deg: 0.5,
            ..Default::default()
        };
        cfg.actuator.joint_bias_rad = vec![0.01, -0.02, 0.015, 0.01, -0.01, 0.02];
        cfg.timing.clock_offset_s = 0.02;
        cfg.timing.clock_drift_ppm = 50.0;

        let file = Cell::built_in();
        let build = |cfg: &ScenarioConfig| crate::scenario_workcell(file, cfg).unwrap();
        let (cell, cell_nominal) = (build(&cfg), build(&nominal));
        let q0 = file.home_q().to_vec();
        let kernel = |cfg, cell| {
            LoopKernel::new(
                cfg,
                cell,
                RunFiles::default(),
                DeterministicRng::new(1),
                q0.clone(),
                WallClock::start(),
            )
        };
        let (mut k, mut k_nominal) = (kernel(&cfg, &cell), kernel(&nominal, &cell_nominal));

        // The clocks: 20 ms and 50 ppm of the time, and exact without the deviation.
        let t_sim = 2.0;
        assert_eq!(k_nominal.capture_clock(t_sim).0, t_sim);
        let stamp_error = k.capture_clock(t_sim).0 - t_sim;
        assert!(
            (stamp_error - (0.02 + 50e-6 * t_sim)).abs() < 1e-12,
            "{stamp_error}"
        );

        // What the controller may know.
        let known = |k: &LoopKernel<'_>| {
            let set = k.cell.assumed_calibration().inner();
            let spec = k.cell.cell().spec();
            (
                serde_json::to_string(spec).unwrap(),
                serde_json::to_string(set).unwrap(),
                k.q.clone(),
                k.cell.assumed_world_se3_cam_eih(&k.q),
            )
        };
        assert_eq!(known(&k), known(&k_nominal));
        assert_eq!(known(&k).0, serde_json::to_string(file.spec()).unwrap());

        // What is true: the joint errors alone move the tool by millimetres.
        assert_ne!(k.true_q, k_nominal.true_q);
        let tool = |k: &LoopKernel<'_>| {
            let pose = k.cell.resolve_true_poses(&k.true_q).world_se3_tcp;
            pose * Point3::origin()
        };
        assert!((tool(&k) - tool(&k_nominal)).norm() > 5e-3);
    }
}
