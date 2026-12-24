//! G7: detect, track and follow a moving 3D workpiece ([ADR 0016]).
//!
//! `ObjectFollowMode` runs on the shared loop core (`crate::sim_loop`). Each camera frame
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
use nalgebra::{Isometry3, Matrix6, Vector3, Vector6};
use serde::{Deserialize, Serialize};
use vg_control::{ObjectFollowConfig, ObjectFollowController, RefusedSearch};
use vg_core::{
    CameraCalibration, CameraProjection, DeterministicRng, FidelityTier, ObjectDetectEvidence,
    ObjectModel, ObjectPoseObservation, OverlayPolyline2D, OverlaySnapshot2D, Pose2D,
    StaticViewStep, WorkpieceAssetId, WorkpieceLibrary, WorkpieceRef,
};
use vg_perception::ObjectTrackerConfig;
use vg_sim::{
    Cell, HeldPlateSpec, MeshRenderConfig, Motion6Dof, ObjectMotion, PlatformSpec, RayCache,
    look_at,
};

use crate::frame_sink::RunOptions;
use crate::object_scene::{
    LOOP_SALT, PlacedDistractor, SceneLayout, SceneRunReport, SceneSpec, object_scene_layout,
    placed_distractors,
};
use crate::run_files::RunFiles;
use crate::scenarios::ScenarioConfig;
use crate::sim_loop::{LoopKernel, ObsChannel, run_loop};
use crate::static_camera::{
    ObjectFrameError, OcclusionScore, StaticCameraSpec, StaticColdStart, StaticGuideReport,
    ToolWithoutJointError,
};
use crate::wall_clock::WallClock;
use crate::workcell::scenario_workcell;

mod build;
mod gates;
mod loop_mode;
mod perceive;
mod setup;
mod static_cam;
mod survey;

pub use setup::{
    nominal_station, object_follow_model, object_follow_start_q, object_follow_true_pose,
    render_object_follow_view, render_object_follow_view_with_robot,
    render_object_follow_view_with_second_part,
};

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
    /// Wrist-camera resolution over that of the cell, in each direction, with the same field of
    /// view (2 = 640 × 480 in the built-in cell).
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
    /// Where the task expects the part at `t = 0` (table frame). The detector searches around
    /// it and the run starts with the camera over it. The part itself starts at
    /// `ScenarioConfig::initial_object_pose`, which perception and control never see. Absent:
    /// the part sits exactly on its station.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub station: Option<Pose2D>,
    /// Cluttered scene with a survey step before detection (ADR 0017). Absent: one part at
    /// the nominal station, detected from the start pose.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub scene: Option<SceneSpec>,
    /// G8: a static (eye-to-hand) camera measures the part and guides a tool frame to a goal
    /// relative to it (ADR 0018). Absent: the wrist camera follows the part (G7).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub static_camera: Option<StaticCameraSpec>,
    /// After a refused start, move the camera sideways once so that the whole part is in the image,
    /// and look again (ADR 0016). Only for one part at rest under the wrist camera. The move is not
    /// checked for collisions: the space beside the part must be free.
    #[serde(default, skip_serializing_if = "is_false")]
    pub look_again: bool,
}

#[allow(clippy::trivially_copy_pass_by_ref)]
const fn is_false(b: &bool) -> bool {
    !*b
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
            station: None,
            scene: None,
            static_camera: None,
            look_again: false,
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
    /// Mean 6-DoF NEES of the estimate the controller used, over the camera frames of the steady
    /// window: the prediction for the first control step that has the frame, not the state at the
    /// capture time (6 when the covariance is right). The errors of neighbouring frames are
    /// strongly correlated, so one run does not show whether the covariance is right. The
    /// covariance is the filter's alone: with a static camera it leaves out the declared
    /// calibration uncertainty.
    pub nees_mean: Option<f64>,
    /// Share of these frames with NEES under the χ²₆ 95 % quantile (%).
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
    /// The estimates behind [`ObjectFollowReport::nees_mean`], one per camera frame of the
    /// steady window.
    pub estimates: Vec<ScoredEstimate>,
    /// Camera frames that the schedule puts into the steady window, up to the planned end of the
    /// run. More than `estimates` when images were lost or the run ended early.
    pub window_frames: usize,
}

/// An estimate the controller used, against the truth. World axes, `[δp; δθ]` in metres and
/// radians.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ScoredEstimate {
    /// Truth minus estimate, for the nearest symmetric copy of the truth.
    pub error: Vector6<f64>,
    /// Covariance of the filter.
    pub filter_covariance: Matrix6<f64>,
    /// Covariance of the constant calibration and robot errors, reported beside the filter's
    /// (ADR 0021). `None`: the follower does not report one.
    pub constant_covariance: Option<Matrix6<f64>>,
    /// The part of `error` that a perfect measurement would have, because the camera was not
    /// where the robot and its calibration say: hand-eye, joint offsets and joint noise at the
    /// capture. `None` for a static camera.
    pub camera_error: Option<Vector6<f64>>,
}

/// Run one object-follow scenario in the built-in cell. `cfg.object_follow` must be set.
///
/// # Errors
/// Invalid configuration, start pose out of reach, or a perception setup error.
pub fn run_object_follow(cfg: &ScenarioConfig) -> Result<ObjectFollowOutcome> {
    run_object_follow_with(Cell::built_in(), cfg, RunOptions::default())
}

/// Same as [`run_object_follow`] in `cell` and with [`RunOptions`] (e.g. a passive frame sink for every
/// wrist image the tracker processes, or a [`WorkpieceLibrary`] with local workpieces).
///
/// # Errors
/// As [`run_object_follow`], plus an unknown or unreadable workpiece.
pub fn run_object_follow_with(
    cell: &Cell,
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
    let files = RunFiles::for_run(cfg, opts.files, Some(workpieces))?;
    let cell = scenario_workcell(cell, cfg)?;
    let layout = object_scene_layout(cfg)?;
    let distractors = match &layout {
        Some(l) => placed_distractors(cfg, &cell, workpieces, l)?,
        None => Vec::new(),
    };
    let mode = ObjectFollowMode::new(cfg, spec, &cell, motion, model, layout, distractors)?;
    let q0 = mode.initial_q(&cell, cfg)?;
    let rng = DeterministicRng::new(cfg.seed).fork(LOOP_SALT);
    let kernel = LoopKernel::new(cfg, &cell, files, rng, q0, run_clock);
    run_loop(kernel, mode, frame_sink, opts.step_sink)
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
    tool_left: Option<ToolWithoutJointError>,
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
    /// refinement occluded, [`ObjectDetectOutcome::all_refinements_occluded`](vg_perception::ObjectDetectOutcome::all_refinements_occluded)).
    search_blind: bool,
    detect_evidence: Option<ObjectDetectEvidence>,
    /// Why a search named no pose, with the time stamp of its image. Oldest first; an entry stays
    /// until a later observation is delivered.
    search_refusals: Vec<RefusedSearch>,
    candidate_outlines: Vec<OverlayPolyline2D>,
    // Accumulators.
    frames: FollowFrameCounts,
    lock_time_s: Option<f64>,
    est_symmetry: Option<usize>,
    symmetry_flips: usize,
    fov_exit_steps: usize,
    max_coast_s: f64,
    reacquire_s: Option<f64>,
    follow_cam_mm: Vec<f64>,
    /// One entry per step, `None` without an estimate.
    estimates: Vec<Option<ScoredEstimate>>,
    stopped: bool,
}
