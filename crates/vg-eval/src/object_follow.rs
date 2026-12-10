//! G7: detect, track and follow a moving 3D workpiece ([ADR 0016]).
//!
//! [`ObjectFollowMode`] runs on the shared loop core ([`crate::sim_loop`]). Each camera frame
//! is a Tier B mesh render (`vg_sim::render_mesh_scene`) of the posed workpiece and its carrier
//! platform at the wrist camera's **true** pose. Perception sees only the image, the nominal
//! [`ObjectModel`], the assumed calibration and task knowledge (the nominal support height
//! and search area). It runs cold-start detection until it locks, then frame-to-frame edge
//! tracking seeded by the follower's own filter prediction. The follower
//! ([`ObjectFollowController`]) holds the camera at a fixed pose relative to the object.
//! Truth (the object motion, the true camera) is used for rendering and scoring only.
//!
//! [ADR 0016]: ../../../docs/dev/adr/0016-3d-object-model-tracking-and-following.md

use std::sync::Arc;

use anyhow::{Context, Result, bail};
use nalgebra::{Isometry3, Point3, Translation3, UnitQuaternion, Vector3};
use serde::{Deserialize, Serialize};
use vg_control::{
    ObjectFollowConfig, ObjectFollowController, ObjectFollowTask, Se3Estimate, Se3UpdateOutcome,
};
use vg_core::{
    CalibrationBridge, CameraCalibration, CameraId, CameraProjection, ControllerStatus,
    DeterministicRng, FidelityTier, ObjectDetectCandidate, ObjectDetectEvidence, ObjectModel,
    ObjectPoseObservation, ObjectPoseStep, ObjectTrackState, ObservationStatus, OverlayPoint2D,
    OverlayPolyline2D, OverlaySnapshot2D, RobotCommand, StaticViewStep, StepRecord, TaskError,
    WorkpieceAssetId, WorkpieceLibrary, WorkpieceRef,
};
use vg_perception::{
    ObjectDetectOutcome, ObjectTrackOutcome, ObjectTrackerConfig, OcclusionMask, SupportPlaneHint,
    covariance_about_object_origin, detect_object_pose, detect_object_pose_in,
    detect_object_pose_masked_in, occluder_outlines_px, track_object_pose, track_object_pose_in,
    track_object_pose_masked_in,
};
use vg_sim::workcell::{DEFAULT_INITIAL_Q, ResolvedCellPoses};
use vg_sim::{
    HeldPlateSpec, MeshRenderConfig, Motion6Dof, ObjectMotion, PlatformSpec, RayCache, Workcell,
    look_at, render_mesh_scene, robot_occluders,
};
use vision_metrology::Image;

use crate::frame_sink::{EihFrameSink, RunOptions};
use crate::metrics::summarize_run;
use crate::object_scene::{
    LOOP_SALT, PlacedDistractor, SceneLayout, SceneRunReport, SceneScore, SceneSpec, mesh_scene,
    object_scene_layout, object_start_pose, placed_distractors, proposal_rng, proposals_for_frame,
    scene_instances, score_understanding, survey_hint, survey_start_q, understand_survey_frame,
    understand_timing, understanding_record,
};
use crate::scenarios::ScenarioConfig;
use crate::sim_loop::{
    Capture, LoopKernel, LoopMode, ObsChannel, Stage as TimedStage, StepCtx, StepExtras,
    base_summary, run_loop, solve_camera_ik,
};
use crate::static_camera::{
    MaskAtEstimate, ObjectFrameError, OcclusionScore, StaticCameraSpec, StaticColdStart,
    StaticGuideReport, object_frame_error, predicted_occluders, score_occlusion, true_edge_samples,
    true_occluders,
};
use crate::wall_clock::WallClock;

/// χ²₆ 95 % quantile, for the 6-DoF covariance coverage.
const CHI2_6_95: f64 = 12.591_587;
/// Most overlay segments / points stored per frame.
const MAX_OVERLAY_SEGMENTS: usize = 400;
const MAX_OVERLAY_POINTS: usize = 200;
/// Most overlay segments stored per detection candidate outline.
const MAX_CANDIDATE_SEGMENTS: usize = 120;
/// Share of the model footprint the FOV governor keeps in view.
const FOV_FOOTPRINT_FRACTION: f64 = 0.6;

/// Desired camera pose relative to the object: looking at the model centre from `standoff_m`
/// away, `elevation_deg` above the object's XY plane, at `azimuth_deg` about its `+Z`.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct FollowGoal {
    /// Distance from the camera to the model centre (m).
    pub standoff_m: f64,
    /// Viewing elevation above the object XY plane (deg, 90 = straight down).
    pub elevation_deg: f64,
    /// Viewing azimuth about the object `+Z` (deg).
    pub azimuth_deg: f64,
}

impl Default for FollowGoal {
    fn default() -> Self {
        Self {
            standoff_m: 0.32,
            elevation_deg: 80.0,
            azimuth_deg: -120.0,
        }
    }
}

impl FollowGoal {
    /// `object_se3_cam_goal` for `model`.
    #[must_use]
    pub fn object_se3_cam(&self, model: &ObjectModel) -> Isometry3<f64> {
        let c = model.center_obj_m();
        let (e, a) = (
            self.elevation_deg.to_radians(),
            self.azimuth_deg.to_radians(),
        );
        let dir = Vector3::new(e.cos() * a.cos(), e.cos() * a.sin(), e.sin());
        // Image rows run "down the object" away from the camera's side: right = +Z × dir.
        let right = Vector3::z()
            .cross(&dir)
            .try_normalize(1e-9)
            .unwrap_or(Vector3::x());
        look_at(&(c + dir * self.standoff_m), &c, &right)
    }
}

/// A pixel-space occluder (a hand or a tool passing in front of the wrist camera).
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct FollowOccluder {
    /// Start of the occlusion (s).
    pub start_s: f64,
    /// End of the occlusion (s).
    pub end_s: f64,
    /// Occluded rectangle as fractions of the image `[u0, v0, u1, v1]`.
    pub rect_frac: [f64; 4],
    /// Grey level of the occluder (DN).
    pub dn: u8,
}

/// Pre-registered gates of an object-follow run (all optional).
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct ObjectFollowGates {
    /// Steady-state follow position RMS (mm).
    pub max_follow_rms_mm: Option<f64>,
    /// Steady-state follow rotation RMS (deg).
    pub max_follow_rms_deg: Option<f64>,
    /// Steady-state follow position p95 (mm).
    pub max_follow_p95_mm: Option<f64>,
    /// Steady-state follow rotation p95 (deg).
    pub max_follow_p95_deg: Option<f64>,
    /// Steady-state estimate position RMS (mm).
    pub max_est_rms_mm: Option<f64>,
    /// Steady-state estimate rotation RMS (deg).
    pub max_est_rms_deg: Option<f64>,
    /// Lock-on (first fused measurement) no later than this (s).
    pub max_lock_time_s: Option<f64>,
    /// Lost or ambiguous frames over all frames after lock.
    pub max_lost_frame_frac: Option<f64>,
    /// Symmetry flips of the estimate after lock.
    pub max_symmetry_flips: Option<usize>,
    /// Re-acquisition after the occluder leaves (s).
    pub max_reacquire_s: Option<f64>,
    /// The controller must never latch `Stopped`.
    pub forbid_stop: bool,
    /// Steps with the object out of the true view while the controller is tracking.
    pub max_fov_exit_steps: Option<usize>,
    /// Minimum 95 % coverage of the 6-DoF estimate covariance (%).
    pub min_coverage_95_pct: Option<f64>,
}

/// Configuration of a G7 object-follow scenario. The object motion is
/// `ScenarioConfig::object_motion` (must be [`ObjectMotion::Rigid6Dof`]) from
/// `ScenarioConfig::initial_object_pose` on the table.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct ObjectFollowSpec {
    /// Workpiece: a built-in asset or a local slug, resolved through the run's
    /// [`WorkpieceLibrary`] ([`RunOptions::workpieces`]).
    pub asset: WorkpieceRef,
    /// Carrier platform under the workpiece.
    pub platform: PlatformSpec,
    /// Desired camera pose relative to the object.
    pub goal: FollowGoal,
    /// Start camera offset from the goal (camera frame: x, y, z mm; roll about the optical
    /// axis, deg).
    pub start_offset_mm_deg: [f64; 4],
    /// Wrist-camera resolution scale over the cell's 320 × 240 (2 = 640 × 480, same FOV).
    pub eih_scale: f64,
    /// Cast panel shadows in the render.
    pub shadows: bool,
    /// Worker threads of the mesh renderer (`0` = all cores; frames do not depend on it).
    pub render_threads: usize,
    /// Half extent of the detection search box around the expected position (mm).
    pub detect_half_extent_mm: f64,
    /// Consecutive lost frames before perception falls back to cold-start detection.
    pub redetect_after_lost: usize,
    /// Tracker and detector tuning.
    pub tracker: ObjectTrackerConfig,
    /// Follower tuning.
    pub follow: ObjectFollowConfig,
    /// Optional occluder.
    pub occluder: Option<FollowOccluder>,
    /// Scoring starts this long after lock-on (s).
    pub steady_after_lock_s: f64,
    /// Gates.
    pub gates: ObjectFollowGates,
    /// Cluttered scene with a survey step before detection (ADR 0017). Absent: one part at
    /// the nominal station, detected from the start pose.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub scene: Option<SceneSpec>,
    /// G8: a static (eye-to-hand) camera measures the part and guides a tool frame to a goal
    /// relative to it (ADR 0018). Absent: the wrist camera follows the part (G7).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub static_camera: Option<StaticCameraSpec>,
}

impl Default for ObjectFollowSpec {
    fn default() -> Self {
        Self {
            asset: WorkpieceAssetId::DomeFixture.into(),
            platform: PlatformSpec::default(),
            goal: FollowGoal::default(),
            start_offset_mm_deg: [12.0, -8.0, 25.0, 6.0],
            eih_scale: 2.0,
            shadows: true,
            render_threads: 0,
            detect_half_extent_mm: 40.0,
            redetect_after_lost: 3,
            tracker: ObjectTrackerConfig::default(),
            follow: ObjectFollowConfig::default(),
            occluder: None,
            steady_after_lock_s: 2.0,
            gates: ObjectFollowGates::default(),
            scene: None,
            static_camera: None,
        }
    }
}

/// RMS, p95 and max of position (mm) and rotation (deg) errors.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct PoseErrorStats {
    /// Samples.
    pub n: usize,
    /// Position RMS (mm).
    pub rms_mm: f64,
    /// Rotation RMS (deg).
    pub rms_deg: f64,
    /// Position 95th percentile (nearest rank, mm).
    pub p95_mm: f64,
    /// Rotation 95th percentile (deg).
    pub p95_deg: f64,
    /// Largest position error (mm).
    pub max_mm: f64,
    /// Largest rotation error (deg).
    pub max_deg: f64,
}

impl PoseErrorStats {
    fn of(pos_mm: &[f64], rot_deg: &[f64]) -> Self {
        let rms = |v: &[f64]| (v.iter().map(|x| x * x).sum::<f64>() / v.len() as f64).sqrt();
        let p95 = |v: &[f64]| {
            let mut s = v.to_vec();
            s.sort_by(f64::total_cmp);
            let idx = ((0.95 * s.len() as f64).ceil() as usize).clamp(1, s.len()) - 1;
            s[idx]
        };
        if pos_mm.is_empty() {
            return Self::default();
        }
        Self {
            n: pos_mm.len(),
            rms_mm: rms(pos_mm),
            rms_deg: rms(rot_deg),
            p95_mm: p95(pos_mm),
            p95_deg: p95(rot_deg),
            max_mm: pos_mm.iter().copied().fold(0.0, f64::max),
            max_deg: rot_deg.iter().copied().fold(0.0, f64::max),
        }
    }
}

/// Frame counts of an object-follow run.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct FollowFrameCounts {
    /// Captured frames.
    pub total: usize,
    /// Frames tracked healthily.
    pub tracked: usize,
    /// Frames tracked with few inliers or a high residual.
    pub degraded: usize,
    /// Frames where tracking or detection found nothing.
    pub lost: usize,
    /// Frames whose detection was ambiguous.
    pub ambiguous: usize,
    /// Cold-start detections run.
    pub detections: usize,
    /// Lost or ambiguous frames after lock-on.
    pub lost_after_lock: usize,
    /// Frames after lock-on.
    pub after_lock: usize,
}

/// Report of one object-follow run.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ObjectFollowReport {
    /// Scenario slug.
    pub scenario: String,
    /// Seed.
    pub seed: u64,
    /// Workpiece.
    pub asset: WorkpieceRef,
    /// Velocity feedforward on.
    pub feedforward: bool,
    /// Desired camera pose in the object frame.
    pub object_se3_cam_goal: Isometry3<f64>,
    /// Carrier platform.
    pub platform: PlatformSpec,
    /// First fused measurement (s).
    pub lock_time_s: Option<f64>,
    /// Start of the steady-state scoring window (s).
    pub steady_from_s: Option<f64>,
    /// Steady-state follow error at the workpiece: the object centre as the true camera
    /// sees it vs as the true goal camera would (modulo symmetry), and the relative rotation.
    pub follow: PoseErrorStats,
    /// Steady-state follow error at the camera: true camera vs true goal camera position.
    pub follow_camera: PoseErrorStats,
    /// Steady-state estimate error: filter estimate vs the true object (modulo symmetry).
    pub estimate: PoseErrorStats,
    /// Mean 6-DoF NEES of the filter estimate over the steady window.
    pub nees_mean: Option<f64>,
    /// Share of steady steps with NEES under the χ²₆ 95 % quantile (%).
    pub coverage_95_pct: Option<f64>,
    /// Frame counts.
    pub frames: FollowFrameCounts,
    /// Changes of the estimate's symmetric copy after lock-on.
    pub symmetry_flips: usize,
    /// Time from the occluder leaving to the next fused measurement (s).
    pub reacquire_s: Option<f64>,
    /// Longest coast without a fused measurement after lock-on (s).
    pub max_coast_s: f64,
    /// Steps with the object out of the true view while the controller was tracking.
    pub fov_exit_steps: usize,
    /// The controller latched `Stopped`.
    pub stopped: bool,
    /// Gate failures (empty = pass).
    pub failure_reasons: Vec<String>,
    /// Time of each step (s).
    pub time_s: Vec<f64>,
    /// Follow position error at the workpiece per step (mm).
    pub follow_pos_mm: Vec<f64>,
    /// Follow rotation error per step (deg).
    pub follow_rot_deg: Vec<f64>,
    /// Estimate position error per step (mm; `NaN` before lock-on).
    pub est_pos_mm: Vec<f64>,
    /// Estimate rotation error per step (deg; `NaN` before lock-on).
    pub est_rot_deg: Vec<f64>,
    /// Scene understanding of a cluttered run: layout (truth) and the scored result.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub scene: Option<SceneRunReport>,
    /// Static-camera guidance (G8): measured object pose, blind fraction, final tool error.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub static_guide: Option<StaticGuideReport>,
}

/// Log plus report of an object-follow run.
#[derive(Clone, Debug)]
pub struct ObjectFollowOutcome {
    /// Experiment log.
    pub log: vg_core::ExperimentLog,
    /// Report.
    pub report: ObjectFollowReport,
}

/// Run one object-follow scenario. `cfg.object_follow` must be set.
///
/// # Errors
/// Invalid configuration, start pose out of reach, or a perception setup error.
pub fn run_object_follow(cfg: &ScenarioConfig) -> Result<ObjectFollowOutcome> {
    run_object_follow_with(cfg, RunOptions::default())
}

/// Same as [`run_object_follow`] with [`RunOptions`] (e.g. a passive frame sink for every
/// wrist image the tracker processes, or a [`WorkpieceLibrary`] with local workpieces).
///
/// # Errors
/// As [`run_object_follow`], plus an unknown or unreadable workpiece.
pub fn run_object_follow_with(
    cfg: &ScenarioConfig,
    opts: RunOptions<'_>,
) -> Result<ObjectFollowOutcome> {
    let frame_sink = opts.frame_sink;
    let builtins;
    let workpieces = match opts.workpieces {
        Some(library) => library,
        None => {
            builtins = WorkpieceLibrary::builtin_only();
            &builtins
        }
    };
    let spec = cfg
        .object_follow
        .as_ref()
        .context("scenario has no object-follow specification")?;
    let model = workpieces.model(&spec.asset)?;
    if cfg.fidelity != FidelityTier::SyntheticImage {
        bail!("object following renders Tier B images only");
    }
    let ObjectMotion::Rigid6Dof(motion) = cfg.object_motion else {
        bail!("object following needs a rigid6_dof object motion");
    };
    motion
        .validate(&spec.platform)
        .map_err(|e| anyhow::anyhow!("object motion: {e}"))?;
    let run_clock = WallClock::start();
    let cell = object_follow_workcell(cfg)?;
    let layout = object_scene_layout(cfg)?;
    let distractors = match &layout {
        Some(l) => placed_distractors(cfg, &cell, workpieces, l)?,
        None => Vec::new(),
    };
    let mode = ObjectFollowMode::new(cfg, spec, &cell, motion, model, layout, distractors)?;
    let q0 = mode.initial_q(&cell, cfg)?;
    let rng = DeterministicRng::new(cfg.seed).fork(LOOP_SALT);
    let kernel = LoopKernel::new(cfg, &cell, rng, q0, run_clock);
    run_loop(kernel, mode, frame_sink, opts.step_sink)
}

/// The workcell an object-follow run uses: the scenario calibration with the wrist camera
/// scaled to the spec's resolution. Viewers that re-render or draw the run's camera must use
/// this cell, not the default one.
///
/// # Errors
/// `cfg.object_follow` is unset, or the calibration or scale is invalid.
pub fn object_follow_workcell(cfg: &ScenarioConfig) -> Result<Workcell> {
    let spec = cfg
        .object_follow
        .as_ref()
        .context("scenario has no object-follow specification")?;
    let cell = match &spec.static_camera {
        None => Workcell::new_with_calibration(
            &cfg.calibration_mismatch,
            &cfg.laser_mismatch,
            &cfg.stereo_mismatch,
        )?,
        Some(sc) => Workcell::new_with_external(
            &sc.calibration_mismatch(&cfg.calibration_mismatch),
            &cfg.laser_mismatch,
            &cfg.stereo_mismatch,
            Some(&sc.external_override()),
        )?,
    };
    Ok(cell.with_eye_in_hand_scale(spec.eih_scale)?)
}

/// The workpiece model of an object-follow scenario, resolved through `workpieces`.
///
/// # Errors
/// `cfg.object_follow` is unset, or its workpiece is unknown or unreadable.
pub fn object_follow_model(
    cfg: &ScenarioConfig,
    workpieces: &WorkpieceLibrary,
) -> Result<Arc<ObjectModel>> {
    let spec = cfg
        .object_follow
        .as_ref()
        .context("scenario has no object-follow specification")?;
    Ok(workpieces.model(&spec.asset)?)
}

/// Render one view of an object-follow scene (workpiece on its platform, lit, no occluder)
/// for display: frames the run did not capture, the external camera, or a preview. The
/// workpiece is resolved through `workpieces`.
///
/// # Errors
/// `cfg.object_follow` is unset, its workpiece is unknown, or the render settings are not
/// supported by the mesh renderer.
pub fn render_object_follow_view(
    cfg: &ScenarioConfig,
    cell: &Workcell,
    workpieces: &WorkpieceLibrary,
    cache: &RayCache,
    world_se3_cam: &Isometry3<f64>,
    world_se3_object: &Isometry3<f64>,
    rng: &mut DeterministicRng,
) -> Result<Image<u8>> {
    render_object_follow_view_with_robot(
        cfg,
        cell,
        workpieces,
        cache,
        world_se3_cam,
        world_se3_object,
        None,
        rng,
    )
}

/// [`render_object_follow_view`] with the robot arm at joints `robot_q` in the image (and,
/// on a static-camera run, the plate it holds). Used to re-render G8 static-camera frames
/// for display; the logged joints are the encoder angles, so the arm can differ from the
/// tracker's input by the encoder error.
///
/// # Errors
/// As [`render_object_follow_view`].
#[allow(clippy::too_many_arguments)]
pub fn render_object_follow_view_with_robot(
    cfg: &ScenarioConfig,
    cell: &Workcell,
    workpieces: &WorkpieceLibrary,
    cache: &RayCache,
    world_se3_cam: &Isometry3<f64>,
    world_se3_object: &Isometry3<f64>,
    robot_q: Option<&[f64]>,
    rng: &mut DeterministicRng,
) -> Result<Image<u8>> {
    let spec = cfg
        .object_follow
        .as_ref()
        .context("scenario has no object-follow specification")?;
    let model = workpieces.model(&spec.asset)?;
    let distractors = match object_scene_layout(cfg)? {
        Some(l) => placed_distractors(cfg, cell, workpieces, &l)?,
        None => Vec::new(),
    };
    let mut scene = mesh_scene(spec, &model, *world_se3_object, &distractors);
    if let Some(q) = robot_q {
        let plate = spec
            .static_camera
            .as_ref()
            .and_then(StaticCameraSpec::plate);
        scene.robot = robot_occluders(cell, q, plate.as_ref());
    }
    let render_cfg = MeshRenderConfig {
        threads: spec.render_threads,
        ..MeshRenderConfig::from_render_config(&cfg.render, 0.0)?
    };
    Ok(render_mesh_scene(
        cache,
        cell.render_context(),
        world_se3_cam,
        &scene,
        &render_cfg,
        rng,
    ))
}

/// The true object pose of an object-follow scenario at time `t` (world frame): what the
/// simulator moves. For display and scoring only.
///
/// # Errors
/// `cfg.object_motion` is not a rigid 6-DoF motion.
pub fn object_follow_true_pose(
    cfg: &ScenarioConfig,
    cell: &Workcell,
    t: f64,
) -> Result<Isometry3<f64>> {
    let ObjectMotion::Rigid6Dof(motion) = cfg.object_motion else {
        bail!("object following needs a rigid6_dof object motion");
    };
    Ok(cell.true_calibration().inner().world_se3_table
        * motion.table_se3_object(&object_start_pose(cfg)?, t))
}

/// Start joints of an object-follow run: the goal camera over the object at `t = 0`, offset
/// by the spec's start offset. The simulator chooses the start from truth; the controller
/// never sees it. A cluttered scene (ADR 0017) starts at its survey pose instead.
///
/// # Errors
/// `cfg` is not an object-follow scenario, its workpiece is unknown, or the start pose is
/// out of reach.
pub fn object_follow_start_q(
    cfg: &ScenarioConfig,
    cell: &Workcell,
    workpieces: &WorkpieceLibrary,
) -> Result<Vec<f64>> {
    let model = object_follow_model(cfg, workpieces)?;
    start_q_for_model(cfg, cell, &model)
}

fn start_q_for_model(
    cfg: &ScenarioConfig,
    cell: &Workcell,
    model: &ObjectModel,
) -> Result<Vec<f64>> {
    let spec = cfg
        .object_follow
        .as_ref()
        .context("scenario has no object-follow specification")?;
    if spec.scene.is_some() {
        return survey_start_q(cfg, cell);
    }
    if let Some(sc) = &spec.static_camera {
        return Ok(sc.start_joints());
    }
    let [dx, dy, dz, roll] = spec.start_offset_mm_deg;
    let offset = Isometry3::from_parts(
        Translation3::new(dx * 1e-3, dy * 1e-3, -dz * 1e-3),
        UnitQuaternion::from_axis_angle(&Vector3::z_axis(), roll.to_radians()),
    );
    let goal = spec.goal.object_se3_cam(model);
    let start_cam = object_follow_true_pose(cfg, cell, 0.0)? * goal * offset;
    solve_camera_ik(
        cell,
        &start_cam,
        &cell
            .true_calibration()
            .inner()
            .eye_in_hand
            .parent_se3_camera,
        &DEFAULT_INITIAL_Q,
        "object-follow start pose out of reach",
    )
}

/// Perception bookkeeping kept by the mode (estimate side).
#[derive(Clone, Copy, Debug, Default)]
struct PerceptionState {
    consecutive_lost: usize,
    locked: bool,
}

/// Stage of a run with a survey step (ADR 0017). Runs without a scene start in `Following`.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Stage {
    /// The next frame is a survey frame (attempt index).
    Survey(usize),
    /// The understand stage of attempt `.0` is running on the frame captured at `.1`; frames
    /// are not processed until its result arrives.
    Understanding(usize, f64),
    /// No survey attempt left: hold for good.
    GaveUp,
    /// Detect → track → follow.
    Following,
}

/// Truth and bookkeeping of the scene stage (cluttered runs only).
struct SceneState {
    spec: SceneSpec,
    layout: SceneLayout,
    distractors: Vec<PlacedDistractor>,
    /// Taught appearance signature, when the appearance check is on (estimate side).
    teach: Option<vg_perception::AppearanceGate>,
    stage: Stage,
    attempts: usize,
    last_est: Option<Isometry3<f64>>,
    last_outcome: Option<vg_core::UnderstandOutcome>,
    last_latency_s: f64,
    capture_s: f64,
    result_arrival_s: Option<f64>,
    record: Option<Box<vg_core::SceneUnderstandingRecord>>,
}

/// The static camera of a G8 run (ADR 0018): its render cache, true and assumed poses, the
/// tracker scaled to its image, the held plate, and the run's static-view bookkeeping.
struct StaticState {
    spec: StaticCameraSpec,
    cache: RayCache,
    /// True camera pose: renders the image, never reaches perception or control.
    true_world_se3_cam: Isometry3<f64>,
    true_cal: CameraCalibration,
    /// Projection of the true camera (truth-side occlusion scoring only).
    true_proj: CameraProjection,
    /// Assumed camera pose and calibration: what perception and control use.
    assumed_world_se3_cam: Isometry3<f64>,
    assumed_cal: CameraCalibration,
    plate: Option<HeldPlateSpec>,
    tracker: ObjectTrackerConfig,
    /// The mask's angular margin (rad): `margin_px` over the assumed camera's focal length, as
    /// the tracker applies it.
    mask_margin_rad: f64,
    tool0_se3_tool: Isometry3<f64>,
    object_se3_tool: Isometry3<f64>,
    // Per-step scratch (estimate side).
    view: Option<StaticViewStep>,
    first_detection: Option<(bool, Option<Isometry3<f64>>)>,
    // Per-step scratch (truth side, scoring only).
    capture_score: Option<OcclusionScore>,
    // Accumulators.
    cold_start: Option<StaticColdStart>,
    measured: Option<ObjectFrameError>,
    last_visible_s: Option<f64>,
    captures_after_lock: usize,
    blind_after_lock: usize,
    last_capture_blind: bool,
    true_blind_after_lock: usize,
    last_capture_true_blind: bool,
    last_hidden: (Option<f64>, Option<f64>),
    mask_score: OcclusionScore,
    final_tool: (f64, f64),
}

struct ObjectFollowMode<'a> {
    spec: &'a ObjectFollowSpec,
    motion: Motion6Dof,
    model: Arc<ObjectModel>,
    scene: Option<SceneState>,
    stat: Option<StaticState>,
    start_pose: vg_core::Pose2D,
    symmetry: Vec<Isometry3<f64>>,
    object_se3_cam_goal: Isometry3<f64>,
    cache: RayCache,
    true_eih: CameraCalibration,
    render_cfg: MeshRenderConfig,
    controller: ObjectFollowController,
    channel: ObsChannel<ObjectPoseObservation>,
    perception: PerceptionState,
    max_stale_s: f64,
    // Per-step scratch.
    overlay: Option<OverlaySnapshot2D>,
    detection_this_step: bool,
    /// G8: this step's (re-)search found the part only behind the predicted robot (every
    /// refinement occluded, [`ObjectDetectOutcome::all_refinements_occluded`]).
    search_blind: bool,
    detect_evidence: Option<ObjectDetectEvidence>,
    candidate_outlines: Vec<OverlayPolyline2D>,
    // Accumulators.
    frames: FollowFrameCounts,
    lock_time_s: Option<f64>,
    est_symmetry: Option<usize>,
    symmetry_flips: usize,
    fov_exit_steps: usize,
    max_coast_s: f64,
    reacquire_s: Option<f64>,
    nees: Vec<(f64, f64)>,
    follow_cam_mm: Vec<f64>,
    stopped: bool,
}

impl<'a> ObjectFollowMode<'a> {
    fn new(
        cfg: &'a ScenarioConfig,
        spec: &'a ObjectFollowSpec,
        cell: &Workcell,
        motion: Motion6Dof,
        model: Arc<ObjectModel>,
        layout: Option<SceneLayout>,
        distractors: Vec<PlacedDistractor>,
    ) -> Result<Self> {
        let symmetry = model.symmetry_transforms();
        let object_se3_cam_goal = spec.goal.object_se3_cam(&model);
        let true_eih = cell.true_calibration().inner().eye_in_hand.clone();
        let cache = RayCache::build(&true_eih.params, true_eih.resolution)?;
        let render_cfg = MeshRenderConfig {
            threads: spec.render_threads,
            ..MeshRenderConfig::from_render_config(&cfg.render, 0.0)?
        };
        // Points that must stay in view: the model's central area (60 % of its footprint at
        // mid height) and its centre. The full footprint corners would keep the governor
        // retreating from a goal framed tightly around the object.
        let (lo, hi) = model.bounds();
        let c = model.center_obj_m().coords;
        let half = (hi - lo) * 0.5 * FOV_FOOTPRINT_FRACTION;
        let fov_points_obj_m = vec![
            Vector3::new(c.x - half.x, c.y - half.y, c.z),
            Vector3::new(c.x + half.x, c.y - half.y, c.z),
            Vector3::new(c.x + half.x, c.y + half.y, c.z),
            Vector3::new(c.x - half.x, c.y + half.y, c.z),
            c,
        ];
        let stat = match &spec.static_camera {
            None => None,
            Some(sc) => {
                let true_cal = cell.true_calibration().inner().external.clone();
                let assumed_cal = cell.assumed_calibration().inner().external.clone();
                let mut tracker = if sc.scale_thresholds {
                    spec.tracker.for_image_scale(sc.px_per_mm())
                } else {
                    spec.tracker
                };
                tracker.detect_hidden_lines = true;
                let mask_margin_rad =
                    sc.mask.margin_px / CameraProjection::new(&assumed_cal)?.focal_px();
                Some(StaticState {
                    cache: RayCache::build(&true_cal.params, true_cal.resolution)?,
                    true_world_se3_cam: true_cal.parent_se3_camera,
                    assumed_world_se3_cam: assumed_cal.parent_se3_camera,
                    true_proj: CameraProjection::new(&true_cal)?,
                    true_cal,
                    assumed_cal,
                    plate: sc.plate(),
                    tracker,
                    mask_margin_rad,
                    tool0_se3_tool: sc.tool0_se3_tool.isometry(),
                    object_se3_tool: sc.object_se3_tool.isometry(),
                    spec: sc.clone(),
                    view: None,
                    first_detection: None,
                    capture_score: None,
                    cold_start: None,
                    measured: None,
                    last_visible_s: None,
                    captures_after_lock: 0,
                    blind_after_lock: 0,
                    last_capture_blind: false,
                    true_blind_after_lock: 0,
                    last_capture_true_blind: false,
                    last_hidden: (None, None),
                    mask_score: OcclusionScore::default(),
                    final_tool: (f64::NAN, f64::NAN),
                })
            }
        };
        let task = match &stat {
            None => ObjectFollowTask {
                object_se3_cam_goal,
                symmetry: symmetry.clone(),
                fov_points_obj_m,
                tool0_se3_controlled: None,
            },
            Some(st) => ObjectFollowTask {
                object_se3_cam_goal: st.object_se3_tool,
                symmetry: symmetry.clone(),
                fov_points_obj_m,
                tool0_se3_controlled: Some(st.tool0_se3_tool),
            },
        };
        let start_pose = layout
            .as_ref()
            .map_or(cfg.initial_object_pose, |l| l.target_start);
        let scene = match (spec.scene.as_ref(), layout) {
            (Some(s), Some(layout)) => Some(SceneState {
                spec: s.clone(),
                layout,
                distractors,
                teach: s
                    .appearance
                    .as_ref()
                    .map(|a| crate::object_scene::teach_appearance(cfg, cell, &model, a))
                    .transpose()?,
                stage: Stage::Survey(0),
                attempts: 0,
                last_est: None,
                last_outcome: None,
                last_latency_s: 0.0,
                capture_s: 0.0,
                result_arrival_s: None,
                record: None,
            }),
            _ => None,
        };
        Ok(Self {
            spec,
            motion,
            model,
            scene,
            stat,
            start_pose,
            symmetry,
            object_se3_cam_goal,
            cache,
            true_eih,
            render_cfg,
            controller: ObjectFollowController::new(spec.follow, task),
            channel: ObsChannel::new(),
            perception: PerceptionState::default(),
            max_stale_s: spec.follow.max_coast_s,
            overlay: None,
            detection_this_step: false,
            search_blind: false,
            detect_evidence: None,
            candidate_outlines: Vec::new(),
            frames: FollowFrameCounts::default(),
            lock_time_s: None,
            est_symmetry: None,
            symmetry_flips: 0,
            fov_exit_steps: 0,
            max_coast_s: 0.0,
            reacquire_s: None,
            nees: Vec::new(),
            follow_cam_mm: Vec::new(),
            stopped: false,
        })
    }

    fn true_object(&self, cell: &Workcell, cfg: &ScenarioConfig, t: f64) -> Isometry3<f64> {
        let _ = cfg;
        cell.true_calibration().inner().world_se3_table
            * self.motion.table_se3_object(&self.start_pose, t)
    }

    fn initial_q(&self, cell: &Workcell, cfg: &ScenarioConfig) -> Result<Vec<f64>> {
        start_q_for_model(cfg, cell, &self.model)
    }

    fn render(&self, k: &mut LoopKernel<'_>, s: &StepCtx) -> Image<u8> {
        let clock = k.stages.start();
        let distractors = self
            .scene
            .as_ref()
            .map_or(&[][..], |sc| &sc.distractors[..]);
        let mut scene = mesh_scene(self.spec, &self.model, s.true_world_se3_object, distractors);
        let (cache, world_se3_cam) = match &self.stat {
            // The static camera sees the robot at its true joints, with the held plate.
            Some(st) => {
                scene.robot = robot_occluders(k.cell, &k.true_q, st.plate.as_ref());
                (&st.cache, st.true_world_se3_cam)
            }
            None => (&self.cache, s.poses.world_se3_cam_eih),
        };
        let mut img = render_mesh_scene(
            cache,
            k.cell.render_context(),
            &world_se3_cam,
            &scene,
            &self.render_cfg,
            &mut k.rng,
        );
        // The scenario-wide dropout window blanks the whole frame, as in the image runner.
        let full = k
            .cfg
            .render_occlusion_window
            .filter(|(a, b)| s.t_sim >= *a && s.t_sim <= *b)
            .map(|_| FollowOccluder {
                start_s: s.t_sim,
                end_s: s.t_sim,
                rect_frac: [0.0, 0.0, 1.0, 1.0],
                #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
                dn: k.cfg.render.bg_dn.round().clamp(0.0, 255.0) as u8,
            });
        if let Some(o) = full.or(self.spec.occluder)
            && s.t_sim >= o.start_s
            && s.t_sim <= o.end_s
        {
            paint_occluder(&mut img, &o);
        }
        k.stages.stop(TimedStage::Render, clock);
        img
    }

    /// Prior for frame-to-frame tracking: the follower's filter predicted to the capture time,
    /// through the assumed camera pose. `None` sends perception back to detection.
    fn tracking_prior(&self, s: &StepCtx) -> Option<Isometry3<f64>> {
        if !self.perception.locked
            || self.perception.consecutive_lost >= self.spec.redetect_after_lost
        {
            return None;
        }
        let est = self.controller.filter().predict_to(s.t_sim)?;
        Some(self.perception_cam(s).inverse() * est.world_se3_object)
    }

    /// Assumed pose of the camera perception works in: the static camera of a G8 run, else
    /// the wrist camera at the encoder angles.
    fn perception_cam(&self, s: &StepCtx) -> Isometry3<f64> {
        self.stat
            .as_ref()
            .map_or(s.assumed_cam_now, |st| st.assumed_world_se3_cam)
    }

    /// The tracker of this run's camera, with the predicted robot of this capture (`mask`, see
    /// [`static_mask`]) masked out on a static camera.
    fn track(
        &self,
        k: &LoopKernel<'_>,
        img: &Image<u8>,
        prior: &Isometry3<f64>,
        mask: Option<&OcclusionMask>,
    ) -> Result<ObjectTrackOutcome> {
        let Some(st) = &self.stat else {
            return Ok(track_object_pose(
                img,
                k.cell.assumed_calibration(),
                &self.model,
                prior,
                &self.spec.tracker,
            )?);
        };
        let Some(mask) = mask else {
            return Ok(track_object_pose_in(
                img,
                &st.assumed_cal,
                &self.model,
                prior,
                &st.tracker,
            )?);
        };
        Ok(track_object_pose_masked_in(
            img,
            &st.assumed_cal,
            &self.model,
            prior,
            &st.tracker,
            mask,
        )?)
    }

    fn detect(
        &mut self,
        k: &LoopKernel<'_>,
        s: &StepCtx,
        img: &Image<u8>,
        mask: Option<&OcclusionMask>,
    ) -> Result<Option<ObjectTrackOutcome>> {
        self.frames.detections += 1;
        self.detection_this_step = true;
        // Task knowledge: the nominal support height on the assumed table and where the
        // object should be (the last estimate, else the nominal station).
        let assumed = k.cell.assumed_calibration().inner();
        let station = assumed.world_se3_table
            * Translation3::new(
                k.cfg.initial_object_pose.x_m,
                k.cfg.initial_object_pose.y_m,
                self.motion.base_height_mm * 1e-3,
            );
        let center = self
            .controller
            .filter()
            .predict_to(s.t_sim)
            .map_or(station.translation.vector, |e| {
                e.world_se3_object.translation.vector
            });
        let half = self.spec.detect_half_extent_mm * 1e-3;
        let mut hint = SupportPlaneHint {
            world_z_m: station.translation.vector.z,
            search_center_m: [center.x, center.y],
            search_half_extent_m: [half, half],
        };
        let clock = k.stages.start();
        let det = match &self.stat {
            None => detect_object_pose(
                img,
                k.cell.assumed_calibration(),
                &self.model,
                &s.assumed_cam_now,
                &hint,
                &self.spec.tracker,
            )?,
            Some(st) => {
                // Task knowledge of a static camera: the part lies somewhere in the camera's
                // working area around the aim point (not where the simulator put it).
                let aim = assumed.world_se3_table
                    * nalgebra::Point3::new(
                        st.spec.aim_mm[0] * 1e-3,
                        st.spec.aim_mm[1] * 1e-3,
                        0.0,
                    );
                let half = st.spec.search_half_extent_mm * 1e-3;
                hint.search_center_m = [aim.x, aim.y];
                hint.search_half_extent_m = [half, half];
                // A (re-)search must not match the robot's edges either: the predicted arm and
                // plate are masked in the chamfer search, the refinement and the verification.
                match mask {
                    Some(mask) => detect_object_pose_masked_in(
                        img,
                        &st.assumed_cal,
                        &self.model,
                        &st.assumed_world_se3_cam,
                        &hint,
                        &st.tracker,
                        mask,
                    )?,
                    None => detect_object_pose_in(
                        img,
                        &st.assumed_cal,
                        &self.model,
                        &st.assumed_world_se3_cam,
                        &hint,
                        &st.tracker,
                    )?,
                }
            }
        };
        k.stages.stop(TimedStage::Detect, clock);
        self.search_blind = det.all_refinements_occluded();
        self.record_detection(&det, s);
        if let Some(st) = self.stat.as_mut()
            && st.first_detection.is_none()
        {
            st.first_detection = Some((
                det.ambiguous || det.best.is_none(),
                det.best
                    .as_ref()
                    .map(|b| st.assumed_world_se3_cam * b.camera_se3_object),
            ));
        }
        if det.ambiguous {
            self.frames.ambiguous += 1;
            return Ok(None);
        }
        let Some(best) = det.best else {
            return Ok(None);
        };
        // Refine to a tracked state and covariance.
        let clock = k.stages.start();
        let refined = self.track(k, img, &best.camera_se3_object, mask)?;
        k.stages.stop(TimedStage::Track, clock);
        Ok(Some(refined))
    }

    /// Keep what a detection weighed for the step record and the camera overlay: its ranked
    /// hypotheses (assumed world), the decision margin and their projected outlines.
    fn record_detection(&mut self, det: &ObjectDetectOutcome, s: &StepCtx) {
        let cam = self.perception_cam(s);
        let candidates = det
            .candidates
            .iter()
            .map(|c| ObjectDetectCandidate {
                est_world_se3_object: cam * c.outcome.camera_se3_object,
                score: c.outcome.score(),
                inlier_ratio: c.outcome.inlier_ratio,
                misses: c.misses,
            })
            .collect();
        self.detect_evidence = Some(ObjectDetectEvidence {
            candidates,
            margin_misses: det
                .runner_up_misses
                .map(|m| m.saturating_sub(det.best_misses)),
            min_margin_misses: self.spec.tracker.ambiguity_min_miss_gap,
            ambiguous: det.ambiguous,
            hypotheses: det.hypotheses,
        });
        self.candidate_outlines = det
            .candidates
            .iter()
            .enumerate()
            .flat_map(|(rank, c)| {
                let segs = &c.outcome.overlay.model_segments;
                let stride = segs.len().div_ceil(MAX_CANDIDATE_SEGMENTS).max(1);
                segs.iter()
                    .step_by(stride)
                    .map(move |seg| OverlayPolyline2D {
                        label: format!("candidate_{rank}"),
                        points: seg.to_vec(),
                        closed: false,
                    })
            })
            .collect();
    }

    fn perceive(
        &mut self,
        k: &LoopKernel<'_>,
        s: &StepCtx,
        img: &Image<u8>,
    ) -> Result<(ObservationStatus, f64, Option<ObjectPoseObservation>)> {
        // G8: the predicted robot of this capture, built once for tracking or detection, the
        // overlay and the scoring.
        let mask = self.stat.as_ref().and_then(|st| static_mask(st, k));
        self.search_blind = false;
        let outcome = match self.tracking_prior(s) {
            Some(prior) => {
                let clock = k.stages.start();
                let tracked = self.track(k, img, &prior, mask.as_ref())?;
                k.stages.stop(TimedStage::Track, clock);
                Some(tracked)
            }
            None => self.detect(k, s, img, mask.as_ref())?,
        };
        let resolution = self.stat.as_ref().map_or(
            k.cell.assumed_calibration().inner().eye_in_hand.resolution,
            |st| st.assumed_cal.resolution,
        );
        let blind = capture_blind(outcome.as_ref(), self.search_blind);
        if let Some(st) = self.stat.as_mut() {
            st.view = Some(StaticViewStep {
                captured: true,
                visible_fraction: outcome.as_ref().map(|o| o.visible_fraction),
                n_masked: outcome.as_ref().map(|o| o.n_masked),
                blind,
                blind_reason: blind.then(|| "occluded by robot".to_owned()),
                ..StaticViewStep::default()
            });
        }
        self.score_static_occlusion(k, s, mask.as_ref(), outcome.as_ref());
        let candidates = std::mem::take(&mut self.candidate_outlines);
        let Some(out) = outcome else {
            if !candidates.is_empty() {
                self.overlay = Some(OverlaySnapshot2D {
                    width: resolution[0],
                    height: resolution[1],
                    polylines: candidates,
                    points: Vec::new(),
                });
            }
            self.perception.consecutive_lost += 1;
            self.frames.lost += 1;
            let status = if self.detection_this_step && self.frames.ambiguous > 0 {
                ObservationStatus::Ambiguous
            } else {
                ObservationStatus::Lost
            };
            return Ok((status, 0.0, None));
        };
        let mut overlay = overlay_of(&out, resolution);
        overlay.polylines.extend(candidates);
        if let Some(st) = &self.stat {
            // G8: the samples masked as hidden by the robot (one point set) and the predicted
            // robot outline the mask came from (measured joints, assumed calibration).
            if !out.overlay.masked.is_empty() {
                overlay.polylines.push(OverlayPolyline2D {
                    label: "masked_samples".to_owned(),
                    points: out.overlay.masked.clone(),
                    closed: false,
                });
            }
            if let Some(m) = &mask {
                for poly in occluder_outlines_px(&st.assumed_cal, &m.occluders)? {
                    overlay.polylines.push(OverlayPolyline2D {
                        label: "predicted_robot".to_owned(),
                        points: poly,
                        closed: true,
                    });
                }
            }
        }
        self.overlay = Some(overlay);
        match out.state {
            ObjectTrackState::Tracked => self.frames.tracked += 1,
            ObjectTrackState::Degraded => self.frames.degraded += 1,
            ObjectTrackState::Lost | ObjectTrackState::Detecting => self.frames.lost += 1,
        }
        let status = if out.state.is_usable() {
            self.perception.consecutive_lost = 0;
            self.perception.locked = true;
            ObservationStatus::Valid
        } else if out.occluded && self.perception.locked {
            // Hidden by the predicted robot: no measurement, but no reason to search the image
            // again either. The filter coasts on the held estimate (ADR 0018).
            ObservationStatus::Lost
        } else {
            self.perception.consecutive_lost += 1;
            if out.in_view_ratio < 0.5 {
                ObservationStatus::OutOfView
            } else {
                ObservationStatus::Lost
            }
        };
        if self.perception.consecutive_lost >= self.spec.redetect_after_lost {
            self.perception.locked = false;
        }
        let obs = ObjectPoseObservation {
            object_id: self.model.id.clone(),
            camera_se3_object: out.camera_se3_object,
            // G8 converts the tracker's camera-origin covariance to the observation contract
            // (object-origin position); G7 keeps it as it was (ADR 0018).
            covariance: if self.stat.is_some() {
                covariance_about_object_origin(&out.camera_se3_object, &out.covariance)
            } else {
                out.covariance
            },
            inlier_ratio: out.inlier_ratio,
            residual_px: out.residual_px,
            n_samples: out.n_samples,
            symmetry_index: 0,
            track_state: out.state,
        };
        Ok((status, out.inlier_ratio, Some(obs)))
    }

    /// Index of the symmetric copy of the truth nearest `est`, and the error to it
    /// `(mm, deg, 6-vector [δp; δθ] in the world frame)`.
    fn error_to_truth(
        &self,
        est: &Isometry3<f64>,
        truth: &Isometry3<f64>,
    ) -> (usize, f64, f64, [f64; 6]) {
        let mut best = (0, f64::INFINITY, f64::INFINITY, [0.0; 6]);
        for (i, sym) in self.symmetry.iter().enumerate() {
            let t = truth * sym;
            let dp = t.translation.vector - est.translation.vector;
            let dth = (t.rotation * est.rotation.inverse()).scaled_axis();
            let deg = dth.norm().to_degrees();
            if deg < best.2 {
                best = (
                    i,
                    dp.norm() * 1e3,
                    deg,
                    [dp.x, dp.y, dp.z, dth.x, dth.y, dth.z],
                );
            }
        }
        best
    }
}

/// Paint `o.rect_frac` of the image at `o.dn`.
fn paint_occluder(img: &mut Image<u8>, o: &FollowOccluder) {
    let (w, h) = (img.width(), img.height());
    let data = img.data_mut();
    #[allow(
        clippy::cast_possible_truncation,
        clippy::cast_sign_loss,
        clippy::cast_precision_loss
    )]
    let px = |f: f64, n: usize| ((f.clamp(0.0, 1.0) * n as f64).round() as usize).min(n);
    let (u0, v0, u1, v1) = (
        px(o.rect_frac[0], w),
        px(o.rect_frac[1], h),
        px(o.rect_frac[2], w),
        px(o.rect_frac[3], h),
    );
    for v in v0..v1 {
        data[v * w + u0..v * w + u1].fill(o.dn);
    }
}

/// Camera-inset overlay: the fitted model edges and the matched / rejected edge samples.
fn overlay_of(out: &ObjectTrackOutcome, resolution: [u32; 2]) -> OverlaySnapshot2D {
    let ov = &out.overlay;
    let polylines = ov
        .model_segments
        .iter()
        .take(MAX_OVERLAY_SEGMENTS)
        .map(|seg| OverlayPolyline2D {
            label: "model_fit".to_owned(),
            points: seg.to_vec(),
            closed: false,
        })
        .collect();
    let stride = |n: usize| n.div_ceil(MAX_OVERLAY_POINTS / 2).max(1);
    let points = ov
        .inliers
        .iter()
        .step_by(stride(ov.inliers.len()))
        .map(|p| OverlayPoint2D {
            u: p[0],
            v: p[1],
            valid: true,
        })
        .chain(
            ov.outliers
                .iter()
                .step_by(stride(ov.outliers.len()))
                .map(|p| OverlayPoint2D {
                    u: p[0],
                    v: p[1],
                    valid: false,
                }),
        )
        .collect();
    OverlaySnapshot2D {
        width: resolution[0],
        height: resolution[1],
        polylines,
        points,
    }
}

fn sigma_mm_deg(est: &Se3Estimate) -> [f64; 6] {
    let c = est.pose_covariance();
    std::array::from_fn(|i| {
        let s = c[(i, i)].max(0.0).sqrt();
        if i < 3 { s * 1e3 } else { s.to_degrees() }
    })
}

fn nees_of(est: &Se3Estimate, err: &[f64; 6]) -> Option<f64> {
    let inv = est.pose_covariance().try_inverse()?;
    let e = nalgebra::Vector6::from_column_slice(err);
    Some((e.transpose() * inv * e)[(0, 0)])
}

impl LoopMode for ObjectFollowMode<'_> {
    type Outcome = ObjectFollowOutcome;

    fn true_world_se3_object(
        &self,
        k: &LoopKernel<'_>,
        _poses: &ResolvedCellPoses,
        t_sim: f64,
    ) -> Isometry3<f64> {
        self.true_object(k.cell, k.cfg, t_sim)
    }

    fn splits_capture_stages(&self) -> bool {
        true
    }

    fn capture(
        &mut self,
        k: &mut LoopKernel<'_>,
        s: &StepCtx,
        sink: Option<&mut dyn EihFrameSink>,
    ) -> Result<()> {
        match self.scene.as_ref().map(|sc| sc.stage) {
            // The understand stage is busy, or there is nothing left to try: the frame is not
            // processed and the robot holds.
            Some(Stage::Understanding(..) | Stage::GaveUp) => return Ok(()),
            Some(Stage::Survey(attempt)) => return self.survey(k, s, sink, attempt),
            Some(Stage::Following) | None => {}
        }
        self.frames.total += 1;
        if self.lock_time_s.is_some() {
            self.frames.after_lock += 1;
        }
        let img = self.render(k, s);
        // The frame sink holds wrist-camera frames; a G8 static-camera frame (1920 × 1200) is
        // re-rendered on demand instead of kept for every capture.
        if let Some(sink) = sink
            && self.stat.is_none()
        {
            sink.on_eih_frame(s.step_idx, s.t_sim, &img);
        }
        let (status, quality, payload) = self.perceive(k, s, &img)?;
        let capture = match &self.stat {
            None => Capture::eih(s.t_sim, s.assumed_cam_now, status, quality, payload),
            Some(st) => Capture {
                camera: CameraId::External,
                capture_time_s: s.t_sim,
                assumed_world_se3_camera: st.assumed_world_se3_cam,
                status,
                quality,
                payload,
            },
        };
        k.push(&mut self.channel, capture);
        Ok(())
    }

    fn deliver(&mut self, _k: &mut LoopKernel<'_>, s: &StepCtx) -> Result<()> {
        self.channel.poll(s.t_sim);
        // The understand result arrives like any observation; its arrival ends the stage.
        if let Some(sc) = self.scene.as_mut()
            && let Stage::Understanding(attempt, t_cap) = sc.stage
            && let Some(env) = self.channel.latest()
            && (env.capture_time_s - t_cap).abs() < 1e-9
        {
            sc.result_arrival_s = Some(s.t_sim);
            if env.payload.is_some() && env.status.is_usable() {
                sc.stage = Stage::Following;
                self.perception.locked = true;
                self.perception.consecutive_lost = 0;
            } else if attempt + 1 < sc.spec.survey_attempts {
                sc.stage = Stage::Survey(attempt + 1);
            } else {
                sc.stage = Stage::GaveUp;
            }
        }
        Ok(())
    }

    fn control(&mut self, k: &mut LoopKernel<'_>, s: &StepCtx) -> Result<RobotCommand> {
        let cmd = self.controller.step(
            s.t_sim,
            k.cell.robot(),
            &k.q,
            k.cell.assumed_calibration(),
            self.channel.latest(),
        );
        if self.stat.as_ref().is_some_and(|st| !st.spec.guide) {
            // Measurement only: the filter fused the frame above; the robot stays parked.
            return Ok(vg_control::DlsVelocityResolver::zero_command(
                k.cell.robot().dof(),
                ControllerStatus::Hold,
                "measuring (robot parked)",
            ));
        }
        Ok(cmd)
    }

    fn score(
        &mut self,
        k: &LoopKernel<'_>,
        s: &StepCtx,
        command: &RobotCommand,
    ) -> Result<StepExtras> {
        let info = *self.controller.last_info();
        let latest = self.channel.latest();
        let observation = base_summary(s.t_sim, latest, self.max_stale_s);

        // Follow error: the achieved true camera against the nearest symmetric true goal.
        // Follow error, measured at the workpiece: where the true camera sees the object
        // centre against where the nearest symmetric true goal would see it (goal camera
        // axes), plus the relative rotation. The camera-side position error is kept too.
        let true_cam = s.poses.world_se3_cam_eih;
        let centre_w = s.true_world_se3_object * self.model.center_obj_m();
        let (mut rot_deg, mut d_goal, mut cam_mm) = (f64::INFINITY, Vector3::zeros(), 0.0);
        if let Some(st) = &self.stat {
            // G8: the controlled tool frame (true joints, nominal mount) against the true goal,
            // in the goal frame's axes.
            let true_tool = s.poses.world_se3_tcp * st.tool0_se3_tool;
            for sym in &self.symmetry {
                let goal = s.true_world_se3_object * sym * st.object_se3_tool;
                let e = goal.inverse() * true_tool;
                let d = e.rotation.angle().to_degrees();
                if d < rot_deg {
                    rot_deg = d;
                    d_goal = e.translation.vector;
                    cam_mm = d_goal.norm() * 1e3;
                }
            }
        } else {
            for sym in &self.symmetry {
                let goal = s.true_world_se3_object * sym * self.object_se3_cam_goal;
                let e = goal.inverse() * true_cam;
                let d = e.rotation.angle().to_degrees();
                if d < rot_deg {
                    rot_deg = d;
                    d_goal = (goal.inverse() * centre_w) - (true_cam.inverse() * centre_w);
                    cam_mm = e.translation.vector.norm() * 1e3;
                }
            }
        }
        self.follow_cam_mm.push(cam_mm);
        let error = TaskError {
            cross_track_mm: d_goal.y * 1e3,
            along_track_mm: d_goal.x * 1e3,
            standoff_mm: d_goal.z * 1e3,
            yaw_deg: 0.0,
            pose_pos_mm: d_goal.norm() * 1e3,
            pose_rot_deg: rot_deg,
            progress_frac: s.t_sim / k.cfg.duration_s.max(1e-9),
        };

        if self.lock_time_s.is_none()
            && matches!(
                info.update,
                Some(Se3UpdateOutcome::Initialized | Se3UpdateOutcome::Reinitialized { .. })
            )
        {
            self.lock_time_s = Some(s.t_sim);
        }
        let locked = self.lock_time_s.is_some();
        if locked {
            self.max_coast_s = self.max_coast_s.max(info.coast_s);
        }
        if command.status == ControllerStatus::Stopped {
            self.stopped = true;
        }

        // Re-acquisition after the occluder leaves: first fused update after its end.
        if let Some(o) = self.spec.occluder
            && self.reacquire_s.is_none()
            && s.t_sim > o.end_s
            && matches!(
                info.update,
                Some(
                    Se3UpdateOutcome::Accepted { .. }
                        | Se3UpdateOutcome::Initialized
                        | Se3UpdateOutcome::Reinitialized { .. }
                )
            )
        {
            self.reacquire_s = Some(s.t_sim - o.end_s);
        }

        // Is the object in the true view? (Model FOV points through the true camera.)
        let in_view = match &self.stat {
            None => object_in_view(
                &self.true_eih,
                &(true_cam.inverse() * s.true_world_se3_object),
                &self.model,
            ),
            Some(st) => object_in_view(
                &st.true_cal,
                &(st.true_world_se3_cam.inverse() * s.true_world_se3_object),
                &self.model,
            ),
        };
        if !in_view && command.status == ControllerStatus::Tracking {
            self.fov_exit_steps += 1;
        }

        let mut rec = ObjectPoseStep {
            track_state: latest
                .and_then(|e| e.payload.as_ref())
                .map(|o| o.track_state),
            detection: std::mem::take(&mut self.detection_this_step),
            detect: self.detect_evidence.take(),
            goal_world_se3_cam: info.goal_world_se3_cam,
            coast_s: info.coast_s,
            inlier_ratio: latest
                .and_then(|e| e.payload.as_ref())
                .map(|o| o.inlier_ratio),
            residual_px: latest
                .and_then(|e| e.payload.as_ref())
                .map(|o| o.residual_px),
            object_in_view: in_view,
            scene: self.scene.as_mut().and_then(|sc| sc.record.take()),
            static_view: self.static_step(k, s, &info, error.pose_pos_mm, rot_deg, locked),
            ..ObjectPoseStep::default()
        };
        if let Some(u) = info.update {
            rec.update = Some(u.kind());
            rec.nis = u.nis();
        }
        let mut nees = None;
        if let Some(est) = info.estimate {
            let truth = self.true_object(k.cell, k.cfg, est.t_s);
            let (sym_idx, ep, er, err6) = self.error_to_truth(&est.world_se3_object, &truth);
            rec.est_world_se3_object = Some(est.world_se3_object);
            rec.est_sigma_mm_deg = Some(sigma_mm_deg(&est));
            rec.est_pos_err_mm = Some(ep);
            rec.est_rot_err_deg = Some(er);
            if locked {
                if self.est_symmetry.is_some_and(|k0| k0 != sym_idx) {
                    self.symmetry_flips += 1;
                }
                self.est_symmetry = Some(sym_idx);
            }
            nees = nees_of(&est, &err6);
            if let Some(n) = nees {
                self.nees.push((s.t_sim, n));
            }
        }
        Ok(StepExtras {
            nees,
            overlay: self.overlay.take(),
            object_pose: Some(rec),
            ..StepExtras::new(observation, error)
        })
    }

    fn finish(self, k: LoopKernel<'_>, steps: Vec<StepRecord>) -> Result<ObjectFollowOutcome> {
        let cfg = k.cfg;
        let spec = self.spec;
        let steady_from = self.lock_time_s.map(|t| t + spec.steady_after_lock_s);
        let occluded = |t: f64| {
            spec.occluder
                .is_some_and(|o| t >= o.start_s && t <= o.end_s + 0.5)
        };
        let in_window = |t: f64| steady_from.is_some_and(|t0| t >= t0) && !occluded(t);
        let (mut fp, mut fr, mut ep, mut er, mut cp) = (vec![], vec![], vec![], vec![], vec![]);
        for (st, cam_mm) in steps.iter().zip(&self.follow_cam_mm) {
            if !in_window(st.sim_time_s) {
                continue;
            }
            cp.push(*cam_mm);
            fp.push(st.error.pose_pos_mm);
            fr.push(st.error.pose_rot_deg);
            if let Some(op) = &st.object_pose
                && let (Some(a), Some(b)) = (op.est_pos_err_mm, op.est_rot_err_deg)
            {
                ep.push(a);
                er.push(b);
            }
        }
        let steady_nees: Vec<f64> = self
            .nees
            .iter()
            .filter(|(t, _)| in_window(*t))
            .map(|(_, n)| *n)
            .collect();
        let (nees_mean, coverage_95_pct) = if steady_nees.is_empty() {
            (None, None)
        } else {
            let n = steady_nees.len() as f64;
            (
                Some(steady_nees.iter().sum::<f64>() / n),
                Some(100.0 * steady_nees.iter().filter(|&&x| x <= CHI2_6_95).count() as f64 / n),
            )
        };
        let frames = FollowFrameCounts {
            lost_after_lock: self.lost_after_lock(&steps),
            ..self.frames
        };
        let mut report = ObjectFollowReport {
            scenario: cfg.id.slug().to_owned(),
            seed: cfg.seed,
            asset: spec.asset.clone(),
            feedforward: spec.follow.feedforward,
            object_se3_cam_goal: self.object_se3_cam_goal,
            platform: spec.platform,
            lock_time_s: self.lock_time_s,
            steady_from_s: steady_from,
            follow: PoseErrorStats::of(&fp, &fr),
            follow_camera: PoseErrorStats::of(&cp, &fr),
            estimate: PoseErrorStats::of(&ep, &er),
            nees_mean,
            coverage_95_pct,
            frames,
            symmetry_flips: self.symmetry_flips,
            reacquire_s: self.reacquire_s,
            max_coast_s: self.max_coast_s,
            fov_exit_steps: self.fov_exit_steps,
            stopped: self.stopped,
            failure_reasons: Vec::new(),
            time_s: steps.iter().map(|s| s.sim_time_s).collect(),
            follow_pos_mm: steps.iter().map(|s| s.error.pose_pos_mm).collect(),
            follow_rot_deg: steps.iter().map(|s| s.error.pose_rot_deg).collect(),
            est_pos_mm: steps
                .iter()
                .map(|s| {
                    s.object_pose
                        .as_ref()
                        .and_then(|o| o.est_pos_err_mm)
                        .unwrap_or(f64::NAN)
                })
                .collect(),
            est_rot_deg: steps
                .iter()
                .map(|s| {
                    s.object_pose
                        .as_ref()
                        .and_then(|o| o.est_rot_err_deg)
                        .unwrap_or(f64::NAN)
                })
                .collect(),
            scene: None,
            static_guide: None,
        };
        report.scene = self.scene_report(k.cell, cfg);
        report.failure_reasons = gate_failures(&report, &spec.gates);
        if let Some(st) = &self.stat {
            let sg = static_report(st);
            report
                .failure_reasons
                .extend(sg.failure_reasons.iter().cloned());
            report.static_guide = Some(sg);
        }

        let mut summary = summarize_run(&steps, k.total_wall_ms(), &cfg.gate);
        for r in &report.failure_reasons {
            if !summary.failure_reasons.contains(r) {
                summary.failure_reasons.push(r.clone());
            }
        }
        summary.success = summary.failure_reasons.is_empty();
        summary.laser.lock_time_s = report.lock_time_s;
        summary.nees_mean = report.nees_mean;
        let log = k.experiment_log(steps, summary, Vec::new())?;
        Ok(ObjectFollowOutcome { log, report })
    }
}

impl ObjectFollowMode<'_> {
    /// Survey attempt `attempt`: render the survey frame, run the understand stage and send
    /// its result through the pipeline latency model (ADR 0017).
    fn survey(
        &mut self,
        k: &mut LoopKernel<'_>,
        s: &StepCtx,
        sink: Option<&mut dyn EihFrameSink>,
        attempt: usize,
    ) -> Result<()> {
        self.frames.total += 1;
        self.frames.detections += 1;
        self.detection_this_step = true;
        let img = self.render(k, s);
        if let Some(sink) = sink {
            sink.on_eih_frame(s.step_idx, s.t_sim, &img);
        }
        let assumed = k.cell.assumed_calibration();
        let hint = survey_hint(k.cfg, assumed)?;
        let Some(sc) = self.scene.as_ref() else {
            return Ok(());
        };
        let source = sc.spec.proposals.clone();
        let teach = sc.teach.clone();
        // Proposals: simulated ones come from the truth here, on the simulation side; only
        // their image regions reach perception.
        let instances = scene_instances(&self.model, s.true_world_se3_object, &sc.distractors);
        let mut prng = proposal_rng(k.cfg.seed, attempt);
        let clock = k.stages.start();
        let (proposals, proposer_latency_s) = proposals_for_frame(
            &source,
            &img,
            &instances,
            &s.poses.world_se3_cam_eih,
            &self.true_eih,
            &mut prng,
        )?;
        let result = understand_survey_frame(
            &img,
            assumed,
            &self.model,
            &s.assumed_cam_now,
            &hint,
            &sc.spec,
            proposals.as_deref(),
            proposer_latency_s,
            &self.spec.tracker,
            teach.as_ref(),
        )?;
        k.stages.stop(TimedStage::Understand, clock);
        let u = &result.understanding;
        if let Some(det) = &u.detection {
            self.record_detection(det, s);
        }
        let mut status = match u.outcome {
            vg_core::UnderstandOutcome::Found => ObservationStatus::Valid,
            vg_core::UnderstandOutcome::Ambiguous => ObservationStatus::Ambiguous,
            vg_core::UnderstandOutcome::NotFound => ObservationStatus::Lost,
        };
        let (mut quality, mut payload) = (0.0, None);
        let resolution = assumed.inner().eye_in_hand.resolution;
        let mut overlay = OverlaySnapshot2D {
            width: resolution[0],
            height: resolution[1],
            polylines: std::mem::take(&mut self.candidate_outlines),
            points: Vec::new(),
        };
        if let Some(chosen) = u.chosen_camera_se3_object() {
            // Refine to a tracked state and covariance, as the cold start does.
            let clock = k.stages.start();
            let out = track_object_pose(&img, assumed, &self.model, &chosen, &self.spec.tracker)?;
            k.stages.stop(TimedStage::Track, clock);
            if out.state.is_usable() {
                quality = out.inlier_ratio;
                let fit = overlay_of(&out, resolution);
                overlay.polylines.splice(0..0, fit.polylines);
                overlay.points = fit.points;
                payload = Some(ObjectPoseObservation {
                    object_id: self.model.id.clone(),
                    camera_se3_object: out.camera_se3_object,
                    covariance: out.covariance,
                    inlier_ratio: out.inlier_ratio,
                    residual_px: out.residual_px,
                    n_samples: out.n_samples,
                    symmetry_index: 0,
                    track_state: out.state,
                });
                self.frames.tracked += 1;
            } else {
                status = ObservationStatus::Lost;
                self.frames.lost += 1;
            }
        } else {
            if u.outcome == vg_core::UnderstandOutcome::Ambiguous {
                self.frames.ambiguous += 1;
            }
            self.frames.lost += 1;
        }
        for r in &u.proposals {
            let [u0, v0, u1, v1] = r.proposal.box_px;
            overlay.polylines.push(OverlayPolyline2D {
                label: match r.verdict {
                    vg_core::ProposalVerdict::Chosen => "proposal_chosen",
                    _ => "proposal_rejected",
                }
                .to_owned(),
                points: vec![[u0, v0], [u1, v0], [u1, v1], [u0, v1]],
                closed: true,
            });
        }
        self.overlay = Some(overlay);
        let timing = understand_timing(&k.cfg.timing, result.modelled_latency_s);
        self.channel.push_with(
            &timing,
            &mut k.rng,
            Capture::eih(s.t_sim, s.assumed_cam_now, status, quality, payload),
        );
        let record = understanding_record(
            &source,
            attempt,
            s.t_sim,
            &s.assumed_cam_now,
            &result,
            self.detect_evidence.clone(),
        );
        if let Some(sc) = self.scene.as_mut() {
            sc.last_est = record.est_world_se3_object;
            sc.last_outcome = Some(record.outcome);
            sc.last_latency_s = record.modelled_latency_s;
            sc.capture_s = s.t_sim;
            sc.record = Some(Box::new(record));
            sc.stage = Stage::Understanding(attempt, s.t_sim);
            sc.attempts = attempt + 1;
        }
        Ok(())
    }

    /// Truth-side summary of the scene stage (cluttered runs).
    fn scene_report(&self, cell: &Workcell, cfg: &ScenarioConfig) -> Option<SceneRunReport> {
        let sc = self.scene.as_ref()?;
        let truth = self.true_object(cell, cfg, sc.capture_s);
        let distractors: Vec<Isometry3<f64>> =
            sc.distractors.iter().map(|d| d.world_se3_object).collect();
        let (score, error_mm_deg) = match sc.last_outcome {
            Some(o) => {
                let (score, err) =
                    score_understanding(o, sc.last_est.as_ref(), &self.model, &truth, &distractors);
                (Some(score), err)
            }
            None => (None::<SceneScore>, None),
        };
        Some(SceneRunReport {
            source: sc.spec.proposals.kind().to_owned(),
            layout: sc.layout.clone(),
            attempts: sc.attempts,
            score,
            error_mm_deg,
            result_arrival_s: sc.result_arrival_s,
            modelled_latency_s: sc.last_latency_s,
        })
    }

    /// The static-view record of this step and the run's static bookkeeping (G8). Truth is
    /// used here for scoring only.
    fn static_step(
        &mut self,
        k: &LoopKernel<'_>,
        s: &StepCtx,
        info: &vg_control::ObjectFollowStepInfo,
        tool_mm: f64,
        tool_deg: f64,
        locked: bool,
    ) -> Option<StaticViewStep> {
        let symmetry = self.symmetry.clone();
        let truth_at = |t: f64| self.true_object(k.cell, k.cfg, t);
        let est_truth = info.estimate.map(|e| (e, truth_at(e.t_s)));
        let st = self.stat.as_mut()?;
        let mut view = st.view.take().unwrap_or_default();
        view.goal_world_se3_tool = info.goal_world_se3_cam;
        view.tool_err_mm = Some(tool_mm);
        view.tool_err_deg = Some(tool_deg);
        st.final_tool = (tool_mm, tool_deg);
        if let Some((ambiguous, est)) = st.first_detection
            && st.cold_start.is_none()
        {
            let err = est.map(|e| {
                let cov = Matrix6Ext::identity();
                object_frame_error(s.t_sim, &e, &cov, None, &s.true_world_se3_object, &symmetry)
            });
            st.cold_start = Some(StaticColdStart {
                ambiguous,
                pos_mm: err.map(|e| e.pos_mm),
                rot_deg: err.map(|e| e.rot_deg),
            });
        }
        let truly_blind = view
            .true_hidden_fraction
            .is_some_and(|h| 1.0 - h < st.spec.mask.min_visible_fraction);
        if view.captured && locked {
            st.captures_after_lock += 1;
            if view.blind {
                st.blind_after_lock += 1;
            }
            if truly_blind {
                st.true_blind_after_lock += 1;
            }
            if let Some(sc) = st.capture_score {
                st.mask_score = st.mask_score + sc;
            }
        }
        st.capture_score = None;
        if view.captured {
            st.last_capture_blind = view.blind;
            st.last_capture_true_blind = truly_blind;
            st.last_hidden = (
                view.visible_fraction.map(|v| 1.0 - v),
                view.true_hidden_fraction,
            );
        }
        let fused = matches!(
            info.update,
            Some(
                Se3UpdateOutcome::Accepted { .. }
                    | Se3UpdateOutcome::Initialized
                    | Se3UpdateOutcome::Reinitialized { .. }
            )
        );
        if fused && let Some((est, truth)) = est_truth {
            let cov = est.pose_covariance()
                + st.spec.systematic_covariance(
                    &st.assumed_world_se3_cam,
                    &est.world_se3_object.translation.vector,
                );
            st.measured = Some(object_frame_error(
                est.t_s,
                &est.world_se3_object,
                &cov,
                Some(&est.pose_covariance()),
                &truth,
                &symmetry,
            ));
            st.last_visible_s = Some(s.t_sim);
        }
        Some(view)
    }

    fn lost_after_lock(&self, steps: &[StepRecord]) -> usize {
        let Some(t0) = self.lock_time_s else {
            return 0;
        };
        let mut seen = None;
        let mut lost = 0;
        for st in steps.iter().filter(|s| s.sim_time_s >= t0) {
            let o = &st.observation;
            if o.seq.is_some() && o.seq != seen {
                seen = o.seq;
                if !matches!(
                    o.status,
                    ObservationStatus::Valid
                        | ObservationStatus::Delayed
                        | ObservationStatus::Stale
                ) {
                    lost += 1;
                }
            }
        }
        lost
    }
}

type Matrix6Ext = nalgebra::Matrix6<f64>;

/// The predicted-robot mask of a static-camera capture (G8): the arm and plate at the
/// **encoder** joints through the nominal model, in the **assumed** camera frame. `None` when
/// the scenario turns the prediction off (the ablation).
fn static_mask(st: &StaticState, k: &LoopKernel<'_>) -> Option<OcclusionMask> {
    st.spec.mask.predict.then(|| OcclusionMask {
        occluders: predicted_occluders(k.cell, &k.q, st.plate.as_ref(), &st.assumed_world_se3_cam),
        margin_m: st.spec.mask.margin_mm * 1e-3,
        margin_px: st.spec.mask.margin_px,
        min_visible_fraction: st.spec.mask.min_visible_fraction,
    })
}

impl ObjectFollowMode<'_> {
    /// Truth-scored occlusion of this capture (G8 evaluation only; nothing here reaches
    /// perception or control): the true object's samples in the true camera against the robot
    /// at its true joints with no margin, and the predicted `mask` of this capture, as the
    /// tracker applied it, at the tracker's pose.
    fn score_static_occlusion(
        &mut self,
        k: &LoopKernel<'_>,
        s: &StepCtx,
        mask: Option<&OcclusionMask>,
        outcome: Option<&ObjectTrackOutcome>,
    ) {
        let Some(st) = self.stat.as_mut() else {
            return;
        };
        let true_cam_se3_obj = st.true_world_se3_cam.inverse() * s.true_world_se3_object;
        let samples = true_edge_samples(&st.true_proj, &self.model, &true_cam_se3_obj, &st.tracker);
        let truth = true_occluders(k.cell, &k.true_q, st.plate.as_ref(), &st.true_world_se3_cam);
        let at_est = mask.zip(outcome).map(|(m, o)| MaskAtEstimate {
            occluders: &m.occluders,
            margin_m: m.margin_m,
            margin_rad: st.mask_margin_rad,
            est_cam_se3_obj: o.camera_se3_object,
        });
        let score = score_occlusion(&samples, &true_cam_se3_obj, &truth, at_est.as_ref());
        if let Some(v) = st.view.as_mut() {
            v.true_hidden_fraction = score.true_hidden_fraction();
        }
        // Only a tracked capture has a mask placement to score.
        st.capture_score = outcome.is_some().then_some(score);
    }
}

/// Whether a static-camera capture is blind ("occluded by robot"): the tracker found the part
/// behind the predicted robot, or a (re-)search found no pose it could see because every
/// refinement was behind it (`search_blind`; a plain miss otherwise).
fn capture_blind(outcome: Option<&ObjectTrackOutcome>, search_blind: bool) -> bool {
    outcome.is_some_and(|o| o.occluded) || (outcome.is_none() && search_blind)
}

/// Truth-side report of the static camera (G8).
fn static_report(st: &StaticState) -> StaticGuideReport {
    #[allow(clippy::cast_precision_loss)]
    let blind_fraction = if st.captures_after_lock > 0 {
        st.blind_after_lock as f64 / st.captures_after_lock as f64
    } else {
        0.0
    };
    let mut r = StaticGuideReport {
        resolution: st.spec.resolution,
        focal_px: st.spec.focal_px,
        px_per_mm: st.spec.px_per_mm(),
        range_m: st.spec.range_m,
        elevation_deg: st.spec.elevation_deg,
        azimuth_deg: st.spec.azimuth_deg,
        assumed_world_se3_camera: st.assumed_world_se3_cam,
        true_world_se3_camera: st.true_world_se3_cam,
        tool0_se3_tool: st.tool0_se3_tool,
        object_se3_tool: st.object_se3_tool,
        plate_half_extents_mm: st.spec.held_tool.map(|h| h.half_extents_mm),
        tool0_se3_plate: st.plate.map(|p| p.tool0_se3_plate),
        guide: st.spec.guide,
        cold_start: st.cold_start,
        measured: st.measured,
        last_visible_s: st.last_visible_s,
        captures_after_lock: st.captures_after_lock,
        blind_after_lock: st.blind_after_lock,
        blind_fraction,
        hidden_at_end: st.last_capture_blind,
        true_blind_after_lock: st.true_blind_after_lock,
        true_blind_fraction: if st.captures_after_lock > 0 {
            st.true_blind_after_lock as f64 / st.captures_after_lock as f64
        } else {
            0.0
        },
        true_hidden_at_end: st.last_capture_true_blind,
        predicted_hidden_fraction_end: st.last_hidden.0,
        true_hidden_fraction_end: st.last_hidden.1,
        mask_score: st.mask_score,
        mask_recall: st.mask_score.recall(),
        mask_false_fraction: st.mask_score.false_mask_fraction(),
        final_tool_mm: st.final_tool.0,
        final_tool_deg: st.final_tool.1,
        failure_reasons: Vec::new(),
    };
    r.failure_reasons = r.gate_failures(&st.spec.gates);
    r
}

fn object_in_view(
    cal: &CameraCalibration,
    cam_se3_obj: &Isometry3<f64>,
    model: &ObjectModel,
) -> bool {
    let Ok(cam) = CalibrationBridge::to_calib_camera(&cal.params) else {
        return false;
    };
    let c = cam_se3_obj * model.center_obj_m();
    if c.z <= 1e-3 {
        return false;
    }
    let [w, h] = cal.resolution.map(f64::from);
    cam.project_point(&Point3::from(c.coords))
        .is_some_and(|p| p.x >= 0.0 && p.y >= 0.0 && p.x < w && p.y < h)
}

fn gate_failures(r: &ObjectFollowReport, g: &ObjectFollowGates) -> Vec<String> {
    let mut out = Vec::new();
    let mut check = |cond: bool, msg: String| {
        if cond {
            out.push(msg);
        }
    };
    let have_steady = r.follow.n > 0;
    if r.lock_time_s.is_none() {
        check(true, "object never acquired".to_owned());
    }
    if let Some(m) = g.max_lock_time_s {
        check(
            r.lock_time_s.is_none_or(|t| t > m),
            format!("lock-on {:?} s > {m} s", r.lock_time_s),
        );
    }
    if have_steady {
        if let Some(m) = g.max_follow_rms_mm {
            check(
                r.follow.rms_mm > m,
                format!("follow RMS {:.2} mm > {m} mm", r.follow.rms_mm),
            );
        }
        if let Some(m) = g.max_follow_rms_deg {
            check(
                r.follow.rms_deg > m,
                format!("follow RMS {:.2}° > {m}°", r.follow.rms_deg),
            );
        }
        if let Some(m) = g.max_follow_p95_mm {
            check(
                r.follow.p95_mm > m,
                format!("follow p95 {:.2} mm > {m} mm", r.follow.p95_mm),
            );
        }
        if let Some(m) = g.max_follow_p95_deg {
            check(
                r.follow.p95_deg > m,
                format!("follow p95 {:.2}° > {m}°", r.follow.p95_deg),
            );
        }
        if let Some(m) = g.max_est_rms_mm {
            check(
                r.estimate.rms_mm > m,
                format!("estimate RMS {:.2} mm > {m} mm", r.estimate.rms_mm),
            );
        }
        if let Some(m) = g.max_est_rms_deg {
            check(
                r.estimate.rms_deg > m,
                format!("estimate RMS {:.2}° > {m}°", r.estimate.rms_deg),
            );
        }
        if let (Some(m), Some(c)) = (g.min_coverage_95_pct, r.coverage_95_pct) {
            check(c < m, format!("covariance coverage {c:.1} % < {m} %"));
        }
    } else if r.lock_time_s.is_some() {
        check(true, "no steady-state window after lock-on".to_owned());
    }
    if let Some(m) = g.max_lost_frame_frac {
        #[allow(clippy::cast_precision_loss)]
        let frac = r.frames.lost_after_lock as f64 / r.frames.after_lock.max(1) as f64;
        check(
            frac > m,
            format!("lost frames {:.1} % > {:.1} %", frac * 100.0, m * 100.0),
        );
    }
    if let Some(m) = g.max_symmetry_flips {
        check(
            r.symmetry_flips > m,
            format!("{} symmetry flips > {m}", r.symmetry_flips),
        );
    }
    if let Some(m) = g.max_reacquire_s {
        check(
            r.reacquire_s.is_none_or(|t| t > m),
            format!("re-acquisition {:?} s > {m} s", r.reacquire_s),
        );
    }
    if g.forbid_stop {
        check(r.stopped, "controller stopped".to_owned());
    }
    if let Some(m) = g.max_fov_exit_steps {
        check(
            r.fov_exit_steps > m,
            format!("object left the view for {} steps", r.fov_exit_steps),
        );
    }
    out
}

#[cfg(test)]
mod tests {
    use nalgebra::{Isometry3, Translation3, UnitQuaternion, Vector3};
    use vg_core::{ObjectModel, OccluderBox, Occluders, WorkpieceAssetId};
    use vg_perception::{
        OcclusionMask, SupportPlaneHint, detect_object_pose_masked_in, track_object_pose_in,
        track_object_pose_masked_in,
    };
    use vision_metrology::Image;

    use super::{capture_blind, object_follow_workcell};
    use crate::{ScenarioConfig, ScenarioId};

    /// A re-search that finds the part only behind the predicted robot is a blind capture
    /// ("occluded by robot"), not a plain miss; a search that finds nothing with nothing
    /// occluded is a plain miss. On a featureless image a mask over the whole view makes every
    /// refinement occluded.
    #[test]
    fn a_search_blind_behind_the_robot_is_a_blind_capture() {
        let cfg = ScenarioConfig::preset(ScenarioId::G8StaticMeasure);
        let cell = object_follow_workcell(&cfg).unwrap();
        let cal = cell.assumed_calibration().inner().external.clone();
        let world_se3_cam = cal.parent_se3_camera;
        let tracker = cfg.object_follow.as_ref().unwrap().tracker;
        let model = ObjectModel::builtin(WorkpieceAssetId::TurnedHousing);
        let img = Image::from_fn(
            cal.resolution[0] as usize,
            cal.resolution[1] as usize,
            |_, _| 90_u8,
        );
        // The part 0.85 m in front of the camera, its top towards it.
        let cam_se3_obj = Isometry3::from_parts(
            Translation3::new(0.0, 0.0, 0.85),
            UnitQuaternion::from_axis_angle(&Vector3::x_axis(), std::f64::consts::PI),
        );
        // A plate halfway, wide enough to cover the whole view.
        let cover = OcclusionMask {
            occluders: Occluders {
                capsules: Vec::new(),
                boxes: vec![OccluderBox {
                    frame_se3_box: Isometry3::translation(0.0, 0.0, 0.4),
                    half_extents_m: [1.0, 1.0, 0.003],
                }],
            },
            margin_m: 0.005,
            margin_px: 24.0,
            min_visible_fraction: 0.4,
        };
        let covered =
            track_object_pose_masked_in(&img, &cal, model, &cam_se3_obj, &tracker, &cover).unwrap();
        let free = track_object_pose_in(&img, &cal, model, &cam_se3_obj, &tracker).unwrap();
        assert!(covered.occluded && !free.occluded);
        assert!(capture_blind(Some(&covered), false));
        assert!(!capture_blind(Some(&free), false));
        // A tracked outcome decides for itself.
        assert!(!capture_blind(Some(&free), true));

        let aim = world_se3_cam * nalgebra::Point3::from(cam_se3_obj.translation.vector);
        let hint = SupportPlaneHint {
            world_z_m: aim.z,
            search_center_m: [aim.x, aim.y],
            search_half_extent_m: [0.03, 0.03],
        };
        let blind = detect_object_pose_masked_in(
            &img,
            &cal,
            model,
            &world_se3_cam,
            &hint,
            &tracker,
            &cover,
        )
        .unwrap();
        assert!(blind.best.is_none());
        assert!(blind.refined > 0);
        assert_eq!(blind.occluded_refinements, blind.refined);
        assert!(blind.all_refinements_occluded());
        assert!(capture_blind(None, blind.all_refinements_occluded()));
        // With nothing predicted, nothing is occluded: a plain miss.
        let empty = OcclusionMask {
            occluders: Occluders::default(),
            ..cover
        };
        let miss = detect_object_pose_masked_in(
            &img,
            &cal,
            model,
            &world_se3_cam,
            &hint,
            &tracker,
            &empty,
        )
        .unwrap();
        assert_eq!(miss.occluded_refinements, 0);
        assert!(!miss.all_refinements_occluded());
        assert!(!capture_blind(None, miss.all_refinements_occluded()));
    }
}
