//! Request and response types of the HTTP API (the JSON wire shape the Studio reads).

use nalgebra::Isometry3;
use serde::{Deserialize, Serialize};
use vg_control::GuidanceLawKind;
use vg_core::{CellId, ExperimentLog, OverlaySnapshot2D, StereoRigMode};
use vg_core::{ObjectModel, WorkpieceRef};
use vg_eval::{
    CellNotes, ComparisonReport, ControllerMode, KeptSettings, ObjectFollowReport, PanelPlace,
    PoseReachMetrics, PoseReachReport, PoseTolerance, ReadConfig, RunDescription, ScenarioConfig,
    ScenarioDescriptor, ScenarioEvent, ScenarioEventKind, ScenarioOverrides, ShapePreset,
    TaskChange,
};
use vg_sim::{ObjectMotion, PlatformSpec};

/// Where a served camera image came from.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum FrameSource {
    /// The exact image the tracker processed, captured during the run.
    TrackerInput,
    /// An illustrative image re-rendered on demand from the logged true poses.
    ReRender,
}

/// Request payload for `POST /api/run`.
#[derive(Clone, Debug, Deserialize)]
pub struct RunRequest {
    /// Scenario slug (`e4_eye_in_hand_contour_follow`, etc.).
    pub scenario: String,
    /// Optional RNG seed override.
    pub seed: Option<u64>,
    /// Optional shape preset override (`kidney`, `bracket_l`, etc.).
    pub shape_preset: Option<ShapePreset>,
    /// Optional controller mode override.
    pub controller: Option<ControllerMode>,
    /// Optional mid-run lateral step shift (mm).
    pub disturbance_mm: Option<f64>,
    /// Optional mid-run yaw step shift (deg).
    pub disturbance_yaw_deg: Option<f64>,
    /// Optional observation delay (ms), in place of the latency of the scenario.
    pub delay_ms: Option<f64>,
    /// Optional dropout window toggle.
    pub dropout_enabled: Option<bool>,
    /// Optional hand-eye calibration Y mismatch (mm).
    pub calib_mismatch_mm: Option<f64>,
    /// Optional hand-eye calibration yaw mismatch (deg).
    pub calib_mismatch_deg: Option<f64>,
    /// Optional contour offset (mm).
    pub contour_offset_mm: Option<f32>,
    /// Guidance law (`look_then_move`, `pbvs`, `ibvs`, `hybrid_2_5d`); pose-reach (G1)
    /// scenarios only.
    pub guidance_law: Option<GuidanceLawKind>,
    /// Put the target pose filter / delay compensation in the loop; pose-reach (G1)
    /// scenarios only. Has no effect on look-then-move.
    pub use_estimator: Option<bool>,
    /// Optional hand-eye calibration mismatch along the optical axis (mm).
    pub calib_mismatch_z_mm: Option<f64>,
    /// Optional stereo sensor architecture override.
    pub stereo_rig: Option<StereoRigMode>,
    /// Optional workpiece plane elevation above nominal table (mm).
    pub part_elevation_mm: Option<f64>,
    /// Optional workpiece plane roll,pitch tilt `[roll_deg, pitch_deg]`.
    pub part_tilt_deg: Option<[f64; 2]>,
    /// Enable the BoundMPC corridor speed governor; planar contour scenarios only.
    #[serde(default)]
    pub bound_mpc: Option<bool>,
    /// Enable the FOV-safe reference governor; pose-reach (G1) and object-follow (G7)
    /// scenarios only.
    #[serde(default)]
    pub fov_governor: Option<bool>,
    /// Velocity feedforward of the object follower; object-follow (G7) scenarios only.
    #[serde(default)]
    pub feedforward: Option<bool>,
    /// Workpiece (built-in asset or local slug, see `GET /api/workpieces`); object-follow
    /// (G7) scenarios only.
    #[serde(default)]
    pub asset: Option<WorkpieceRef>,
    /// Cell to run in, one of `GET /api/cells`. Absent: the one that the scenario names.
    #[serde(default)]
    pub cell: Option<CellId>,
}

/// Which cell a request without a body means: both fields of a [`CellId`], or neither.
#[derive(Clone, Debug, Default, Deserialize)]
pub struct CellQuery {
    /// Name of the cell.
    pub cell: Option<String>,
    /// Its content hash.
    pub content_hash: Option<String>,
}

/// Whether a cell of the list can be chosen.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum CellState {
    /// Checked; runs can use it.
    Ready,
    /// The file, or the robot it names, has errors.
    Invalid,
    /// The file is valid, but the simulator cannot run such a cell.
    Unsupported,
}

/// One cell of a [`CellList`].
#[derive(Clone, Debug, Serialize)]
pub struct CellInfo {
    /// File name without its extension.
    pub name: String,
    /// The cell is part of the program.
    pub built_in: bool,
    /// Whether it can be chosen.
    pub state: CellState,
    /// What a request names the cell by. `null` unless `state` is `ready`.
    pub id: Option<CellId>,
    /// Name of its robot. `null` unless `state` is `ready`.
    pub robot: Option<String>,
    /// Everything that is wrong with it, each text with the path of the field.
    pub problems: Vec<String>,
    /// What the user should know before choosing a task in it.
    pub notes: Vec<String>,
}

/// Response of `GET /api/cells`.
#[derive(Clone, Debug, Serialize)]
pub struct CellList {
    /// The built-in cells first, with the bench at the start, then the files of the cell folder by
    /// name.
    pub cells: Vec<CellInfo>,
    /// What the user should know about the folder itself.
    pub notes: Vec<String>,
}

/// Serialized stereo camera rig geometry (relative to primary EIH or world frame).
#[derive(Clone, Debug, Serialize)]
pub struct StereoRigWire {
    /// Active stereo rig configuration.
    pub mode: StereoRigMode,
    /// Left wrist eye pose expressed in the primary `eye_in_hand` camera frame.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub eih_left_in_cam: Option<Isometry3<f64>>,
    /// Right wrist eye pose expressed in the primary `eye_in_hand` camera frame.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub eih_right_in_cam: Option<Isometry3<f64>>,
    /// Wrist stereo baseline (mm).
    pub eih_baseline_mm: f64,
    /// Left ceiling eye pose in world coordinates.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub ext_left_world: Option<Isometry3<f64>>,
    /// Right ceiling eye pose in world coordinates.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub ext_right_world: Option<Isometry3<f64>>,
    /// Ceiling stereo baseline (mm).
    pub ext_baseline_mm: f64,
}

/// Complete run response consumed by the Guidance Studio.
#[derive(Clone, Debug, Serialize)]
pub struct RunResponse {
    /// Server-side cached run identifier (used by `/api/runs/:id/frame/:step`).
    pub run_id: String,
    /// Full deterministic experiment log.
    pub log: ExperimentLog,
    /// Nominal worktable centre in world coordinates (metres).
    pub table_centre_world_m: [f64; 3],
    /// External overhead camera pose in world frame.
    pub external_camera_pose: Isometry3<f64>,
    /// 4 corner rays `[dx/dz, dy/dz, 1.0]` for eye-in-hand camera frustum.
    pub eih_border_rays_z1: Vec<f32>,
    /// 4 corner rays `[dx/dz, dy/dz, 1.0]` for external camera frustum.
    pub ext_border_rays_z1: Vec<f32>,
    /// Sampled ground-truth outer contour in object frame (mm) for 3D visualization.
    pub true_contour_obj_mm: Vec<[f32; 2]>,
    /// Per-step origins `[x, y, z]` of the robot's links with a mesh and of its tool link, in
    /// world metres.
    pub link_keyframes: Vec<Vec<[f32; 3]>>,
    /// Per-step world pose of every robot link, for drawing the robot from its link meshes.
    pub link_frames: LinkFrames,
    /// Sim steps between eye-in-hand camera captures fed to the tracker
    /// (1 when the run has no image capture cadence, e.g. analytical or open-loop runs).
    pub capture_stride_steps: usize,
    /// Scheduled perturbations of this run on the simulation time axis.
    pub events: Vec<ScenarioEvent>,
    /// Pose-reach task, seeded draw, detected-vs-true part pose and metrics. Present only
    /// for pose-reach (G1) scenarios. Truth in here is for scoring and display.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub pose_reach: Option<PoseReachReport>,
    /// The 3D workpiece of an object-follow (G7) run: display mesh, tracking edges,
    /// carrier platform and goal camera. Its per-step poses are in the log.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub object_asset: Option<ObjectAssetWire>,
    /// Object-follow (G7) report: follow, estimate and NEES statistics, gates and per-step
    /// error series. Truth in here is for scoring and display.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub object_follow: Option<ObjectFollowReport>,
    /// Exact outlines of the workpiece and its distractors (object frame, mm), for drawing
    /// them as solid parts. Absent for the 3D laser-seam runs, whose part is a surface.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub workpiece: Option<WorkpieceWire>,
    /// Triangulated 3D surface mesh and target seam curve in surface-origin-local metres.
    /// Present only for E5 3D laser-seam runs.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub surface_mesh: Option<SurfaceMeshWire>,
    /// The cell the camera images are rendered in: floor, table, light, part material and
    /// robot pedestal (ADR 0012). The 3D view draws the same cell.
    pub cell: CellWire,
    /// What the user should know about this run in its cell. For a built-in cell only what does
    /// not fit it.
    pub cell_notes: CellNotes,
    /// What the run does, from its settings.
    pub description: RunDescription,
    /// The configuration of the run as this version reads it. Only there if the log has it in
    /// another form, as the log of an older version.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub config: Option<ScenarioConfig>,
    /// How the configuration of the run differs from the scenario that it names, one text for each
    /// value. Empty for a run of the scenario as it is. A long list is cut, and its last text says how
    /// many are missing.
    pub changes: Vec<String>,
    /// How many values differ, also those that `changes` leaves out.
    pub changes_total: usize,
    /// What an older configuration has and its run never used, one sentence each: the blocks that were
    /// left out, and an `external_prior_mode` that was replaced.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub left_out: Vec<String>,
    /// What a reader of the configuration may take for something else, one sentence each: such as a
    /// changed setting that the run did not read ([`ScenarioConfig::notes`]).
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub notes: Vec<String>,
    /// Active stereo camera rig extrinsics and baseline geometry (`F22`).
    pub stereo_rig: StereoRigWire,
}

/// A saved run of which only the log can be shown: its cell or its configuration is not to be
/// had, so nothing is drawn.
#[derive(Clone, Debug, Serialize)]
pub struct LoggedRun {
    /// Identifier of the run. The server has no images of it.
    pub run_id: String,
    /// The saved log.
    pub log: ExperimentLog,
    /// Scheduled perturbations, if the configuration in the log can be read.
    pub events: Vec<ScenarioEvent>,
    /// As in [`RunResponse`]. Absent if the configuration in the log cannot be read.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub description: Option<RunDescription>,
    /// As in [`RunResponse`]. Absent if the configuration in the log cannot be read.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub config: Option<ScenarioConfig>,
    /// As in [`RunResponse`]; empty if the configuration in the log cannot be read.
    pub changes: Vec<String>,
    /// As in [`RunResponse`]; 0 if the configuration in the log cannot be read.
    pub changes_total: usize,
    /// As in [`RunResponse`].
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub left_out: Vec<String>,
    /// As in [`RunResponse`]; empty if the configuration in the log cannot be read.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub notes: Vec<String>,
    /// Why there is no 3D scene and no camera image, and what to do about it.
    pub no_scene: String,
    /// As in [`DrawnRun`].
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub no_repeat: Vec<String>,
    /// As in [`DrawnRun`].
    #[serde(skip_serializing_if = "Option::is_none")]
    pub program_note: Option<String>,
}

/// A saved run in the cell that made it.
#[derive(Clone, Debug, Serialize)]
pub struct DrawnRun {
    /// The run, as `POST /api/run` returns one.
    #[serde(flatten)]
    pub run: RunResponse,
    /// Why a run with the configuration of the log can differ from this one or is refused, one
    /// sentence each. Absent if nothing in the log says so.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub no_repeat: Vec<String>,
    /// That another version of the program made the run, one that is not known, or the same one on
    /// another platform, so that a repeat can differ. No fault and no hint of one. Absent if it was
    /// this program on this platform.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub program_note: Option<String>,
    /// What the 3D view and the camera images can show wrongly, because the log does not hold it.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub scene_note: Option<String>,
}

/// The run that the server was started with (`GET /api/saved-run`).
#[derive(Clone, Debug, Serialize)]
#[serde(untagged)]
pub enum SavedRun {
    /// In the cell that made it.
    Drawn(Box<DrawnRun>),
    /// Without a scene. Only this one has the field `no_scene`.
    LogOnly(Box<LoggedRun>),
}

/// A 3D workpiece for the Studio: where to load its display mesh and how to place it.
#[derive(Clone, Debug, Serialize)]
pub struct ObjectAssetWire {
    /// Asset identifier: a built-in (`dome_fixture`, `bead_snowflake`, `turned_housing`) or a local slug.
    pub asset_id: WorkpieceRef,
    /// Human-readable name.
    pub title: String,
    /// URL of the full-resolution display GLB (Y-up glTF).
    pub glb_url: String,
    /// Pose of the GLB scene in the object frame (`Rx(+90°)`).
    pub object_se3_glb: Isometry3<f64>,
    /// Edges of the simplified model the tracker matches (object frame, metres), one
    /// polyline per chain. Drawn as the estimated-pose ghost.
    pub tracking_edges_obj_m: Vec<Vec<[f32; 3]>>,
    /// Centre of the model (object frame, metres).
    pub center_obj_m: [f64; 3],
    /// Carrier platform under the object (object frame: top face at `z = 0`).
    pub platform: PlatformSpec,
    /// Gap between the tabletop and the platform's underside at rest (mm): the stage the
    /// platform rides on. The renderer does not draw it; seen from the wrist camera it is
    /// hidden under the platform. Display only.
    pub stand_mm: f64,
    /// Desired camera pose in the object frame.
    pub object_se3_cam_goal: Isometry3<f64>,
    /// Static distractor instances of a cluttered scene (ADR 0017), each on a carrier plate
    /// like `platform`. Absent when the scenario has no scene.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub extra_instances: Vec<ObjectInstanceWire>,
}

/// A static workpiece instance placed in the scene for display (a distractor).
#[derive(Clone, Debug, Serialize)]
pub struct ObjectInstanceWire {
    /// Asset identifier (built-in or local slug).
    pub asset_id: WorkpieceRef,
    /// Human-readable name of the asset.
    pub title: String,
    /// URL of the display GLB.
    pub glb_url: String,
    /// Instance label (`<asset>`, plus `_x<scale>` / `_a<albedo>` for variants).
    pub label: String,
    /// Uniform scale applied to the GLB (and the instance's model).
    pub scale: f64,
    /// Albedo multiplier of the instance's finish (1 = as modelled).
    pub albedo_scale: f64,
    /// Pose of the object frame in the world (on the plate's top face); static.
    pub world_se3_object: Isometry3<f64>,
}

impl ObjectAssetWire {
    /// The wire form of `model` with its platform and goal.
    #[must_use]
    pub fn new(
        model: &ObjectModel,
        platform: PlatformSpec,
        stand_mm: f64,
        object_se3_cam_goal: Isometry3<f64>,
    ) -> Self {
        let asset = &model.id;
        let tracking_edges_obj_m = model
            .edges
            .iter()
            .map(|e| {
                let mut pts: Vec<[f32; 3]> = e
                    .points_obj_m
                    .iter()
                    .map(|p| [p.x as f32, p.y as f32, p.z as f32])
                    .collect();
                if e.closed
                    && let Some(&first) = pts.first()
                {
                    pts.push(first);
                }
                pts
            })
            .collect();
        let c = model.center_obj_m();
        Self {
            asset_id: asset.clone(),
            title: asset.title(),
            glb_url: format!("{WORKPIECE_ASSETS_URL}{}/model.glb", asset.slug()),
            object_se3_glb: ObjectModel::object_se3_glb(),
            tracking_edges_obj_m,
            center_obj_m: [c.x, c.y, c.z],
            platform,
            stand_mm,
            object_se3_cam_goal,
            extra_instances: Vec::new(),
        }
    }
}

/// URL prefix of the workpiece display meshes (`<prefix><asset>/model.glb`).
pub const WORKPIECE_ASSETS_URL: &str = "/api/workpieces/";

/// Triangulated 3D workpiece surface mesh in surface-origin-local metres.
#[derive(Clone, Debug, Serialize)]
pub struct SurfaceMeshWire {
    /// `"tilted_plane"` or `"cylindrical_fillet"`.
    pub kind: String,
    /// Vertex positions in surface-origin-local metres.
    pub positions: Vec<[f32; 3]>,
    /// Unit vertex normals.
    pub normals: Vec<[f32; 3]>,
    /// Counter-clockwise triangle indices.
    pub indices: Vec<u32>,
    /// Target seam centerline in surface-origin-local metres.
    pub seam_curve: Vec<[f32; 3]>,
}

/// One part outline: outer loop counter-clockwise, holes clockwise (object frame, mm).
#[derive(Clone, Debug, Serialize)]
pub struct OutlineWire {
    /// Outer boundary, counter-clockwise, first point not repeated.
    pub outer_mm: Vec<[f32; 2]>,
    /// Internal holes, each clockwise.
    pub holes_mm: Vec<Vec<[f32; 2]>>,
}

/// The workpiece and its distractors as exact outlines in the workpiece's object frame.
#[derive(Clone, Debug, Serialize)]
pub struct WorkpieceWire {
    /// The target part.
    pub primary: OutlineWire,
    /// Distractor parts, their offsets already applied.
    pub distractors: Vec<OutlineWire>,
}

/// The worktable top.
#[derive(Clone, Debug, Serialize)]
pub struct TableWire {
    /// Pose of the centre of the tabletop surface in the world (true table frame lowered by
    /// the part thickness).
    pub world_se3_top: Isometry3<f64>,
    /// Tabletop size along its X and Y (metres).
    pub size_m: [f64; 2],
    /// Mean albedo (the run's table grey level over the exposure scale).
    pub albedo: f64,
    /// Relative-albedo texture (grayscale PNG, 128 = mean): row 0 at table `+Y`, column 0
    /// at `-X`, covering the whole top.
    pub texture_url: String,
}

/// The overhead panel light.
#[derive(Clone, Debug, Serialize)]
pub struct LightWire {
    /// Pose of the panel centre in the world; it emits along its `-Z` axis.
    pub world_se3_light: Isometry3<f64>,
    /// Panel size along its X and Y (metres).
    pub size_m: [f64; 2],
    /// Share of the irradiance at the table centre that is room ambient.
    pub ambient_frac: f64,
}

/// The workpiece material.
#[derive(Clone, Debug, Serialize)]
pub struct PartWire {
    /// Plate thickness (metres); the top face is the object `z = 0` plane.
    pub thickness_m: f64,
    /// Mean albedo (the run's part grey level over the exposure scale).
    pub albedo: f64,
    /// GGX roughness along the brush (object X) and across it.
    pub roughness: [f64; 2],
    /// Relative-albedo brush texture (grayscale PNG, 128 = mean), centred on the object
    /// origin: row 0 at object `+Y`, column 0 at `-X`.
    pub texture_url: String,
    /// Size of the brush texture's square (metres).
    pub texture_size_m: f64,
}

/// The robot pedestal: its top is the robot base plane (world `z = 0`).
#[derive(Clone, Debug, Serialize)]
pub struct PedestalWire {
    /// Footprint along world X and Y (metres), centred under the robot base.
    pub size_m: [f64; 2],
}

/// The rendered cell, for the 3D view.
#[derive(Clone, Debug, Serialize)]
pub struct CellWire {
    /// Which cell this is; `GET /api/cells/{name}/{content_hash}/robot` describes its robot.
    pub id: CellId,
    /// World height of the floor (metres).
    pub floor_z_m: f64,
    /// Worktable top.
    pub table: TableWire,
    /// Overhead panel light.
    pub light: LightWire,
    /// Workpiece material.
    pub part: PartWire,
    /// Robot pedestal.
    pub pedestal: PedestalWire,
}

/// Number of values per pose in [`LinkFrames::samples`].
pub const LINK_POSE_STRIDE: usize = 7;

/// Per-step world poses of the robot's links: a baked scenario in the sense of
/// `@vitavision/three`'s `FrameTree` (`dt`, `frames`, one sample per step), with each
/// sample's poses packed as `f32` to keep the response small.
///
/// Visualisation only. The poses are forward kinematics
/// ([`Workcell::link_poses_world`](vg_sim::Workcell::link_poses_world)) of the true joint state as far as the log holds it:
/// the logged joint positions plus the scenario's hidden joint bias. Per-step
/// repeatability jitter is not logged and is therefore not included.
#[derive(Clone, Debug, Serialize)]
pub struct LinkFrames {
    /// Scene id of the robot; link frames are named `"<robot_id>/<link>"`.
    pub robot_id: String,
    /// Sample period (s): the simulation step.
    pub dt: f64,
    /// Frame names: `"world"` first, then every URDF link as `"<robot_id>/<link>"`.
    pub frames: Vec<String>,
    /// One entry per log step: `frames.len()` poses, each
    /// `[tx, ty, tz, qx, qy, qz, qw]` (`world_se3_frame`, metres, scalar-last quaternion).
    pub samples: Vec<Vec<f32>>,
}

/// Request payload for `POST /api/pose-reach/compare`: the fields of [`RunRequest`]
/// (scenario, seed and perturbation overrides; `guidance_law` is ignored) plus the laws.
#[derive(Clone, Debug, Deserialize)]
pub struct PoseReachCompareRequest {
    /// Scenario, seed and perturbation overrides shared by every law.
    #[serde(flatten)]
    pub run: RunRequest,
    /// Two to four distinct guidance laws.
    pub laws: Vec<GuidanceLawKind>,
}

/// One law's row in a [`PoseReachCompareResponse`].
#[derive(Clone, Debug, Serialize)]
pub struct PoseReachCompareRow {
    /// Guidance law.
    pub law: GuidanceLawKind,
    /// Display name.
    pub law_label: String,
    /// Estimator actually in the loop.
    pub estimator_applied: bool,
    /// Run identifier of the corresponding entry in `runs`.
    pub run_id: String,
    /// Metrics of the run.
    pub metrics: PoseReachMetrics,
}

/// Response of `POST /api/pose-reach/compare`.
#[derive(Clone, Debug, Serialize)]
pub struct PoseReachCompareResponse {
    /// Scenario slug.
    pub scenario: String,
    /// Seed shared by all runs.
    pub seed: u64,
    /// Declared final-pose tolerance.
    pub tolerance: PoseTolerance,
    /// One metrics row per law, in request order.
    pub rows: Vec<PoseReachCompareRow>,
    /// One full run per law, in request order.
    pub runs: Vec<RunResponse>,
    /// Wall-clock time of the whole comparison (ms).
    pub wall_time_ms: f64,
}

/// Which estimator variants a Monte Carlo batch runs for the closed-loop laws.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum EstimatorMode {
    /// Without the estimator only.
    #[default]
    Off,
    /// With the estimator only (look-then-move still runs without it).
    On,
    /// Both variants of every closed-loop law.
    Both,
}

/// Request payload for `POST /api/pose-reach/monte-carlo`: the fields of [`RunRequest`]
/// (scenario and perturbation overrides; `seed`, `guidance_law` and `use_estimator` are
/// ignored, another `cell` than the built-in one is an error) plus the batch parameters.
#[derive(Clone, Debug, Deserialize)]
pub struct PoseReachMonteCarloRequest {
    /// Scenario and perturbation overrides shared by every trial.
    #[serde(flatten)]
    pub run: RunRequest,
    /// Trials per law variant (1 ..= [`MAX_MC_TRIALS_TIER_A`](crate::MAX_MC_TRIALS_TIER_A) / [`MAX_MC_TRIALS_TIER_B`](crate::MAX_MC_TRIALS_TIER_B)).
    pub trials: usize,
    /// Seed of trial 0 (default 1000); trial `k` uses `base_seed + k`.
    pub base_seed: Option<u64>,
    /// Laws to run (default: all four).
    pub laws: Option<Vec<GuidanceLawKind>>,
    /// Estimator variants (default `off`).
    #[serde(default)]
    pub estimator: EstimatorMode,
}

/// Request payload for `POST /api/compare`.
#[derive(Clone, Debug, Deserialize)]
pub struct CompareRequest {
    /// Named comparison preset (`"e4_feedback_vs_open"`, `"e0_pbvs_vs_ibvs"`, `"e0_calib_mismatch"`).
    pub preset: Option<String>,
    /// Explicit baseline config (when `preset` is omitted).
    pub baseline: Option<RunRequest>,
    /// Explicit candidate config (when `preset` is omitted).
    pub candidate: Option<RunRequest>,
    /// Cell of both runs. Absent: for each run the one that its scenario names. `baseline.cell` or
    /// `candidate.cell` replaces it for that run.
    #[serde(default)]
    pub cell: Option<CellId>,
}

/// Paired comparison response.
#[derive(Clone, Debug, Serialize)]
pub struct CompareResponse {
    /// Baseline run response.
    pub baseline: RunResponse,
    /// Candidate run response.
    pub candidate: RunResponse,
    /// Quantitative metric deltas.
    pub comparison: ComparisonReport,
}

/// Request payload for `POST /api/sweep`.
#[derive(Clone, Debug, Deserialize)]
pub struct SweepRequest {
    /// Scenario slug.
    pub scenario: String,
    /// Delays in milliseconds to sweep.
    pub delays_ms: Vec<f64>,
    /// Optional RNG seed override.
    pub seed: Option<u64>,
    /// A sweep runs in the cell that the scenario names; stating another one is an error.
    #[serde(default)]
    pub cell: Option<CellId>,
}

/// Query params for `GET /api/runs/:run_id/frame/:step_index`.
#[derive(Clone, Debug, Deserialize)]
pub struct FrameQuery {
    /// `"eih"` (default), `"ext"`, `"eih_left"`, `"eih_right"`, `"ext_left"`, or `"ext_right"`.
    pub camera: Option<String>,
}

/// Query params for `GET /api/runs/:run_id/stereo-frame/:step_index`.
#[derive(Clone, Debug, Deserialize)]
pub struct StereoFrameQuery {
    /// `"eih"` (default) or `"ext"`.
    pub rig: Option<String>,
}

/// Synchronized left/right stereo pair response for the `L | R` viewport.
#[derive(Clone, Debug, Serialize)]
pub struct StereoFrameResponse {
    /// Run identifier.
    pub run_id: String,
    /// Synchronized capture/render step index shared by `left` and `right`.
    pub step_index: usize,
    /// Originally requested playhead step index.
    pub requested_step_index: usize,
    /// Simulation time of `step_index` (s).
    pub sim_time_s: f64,
    /// Which stereo rig produced this pair (`"eih"` or `"ext"`).
    pub rig: String,
    /// Physical baseline between left and right cameras (mm).
    pub baseline_mm: f64,
    /// Left camera image + overlays.
    pub left: FrameResponse,
    /// Right camera image + overlays.
    pub right: FrameResponse,
}

/// Rendered camera frame PNG + pixel overlays for a scrubbed simulation step.
#[derive(Clone, Debug, Serialize)]
pub struct FrameResponse {
    /// Run identifier.
    pub run_id: String,
    /// Step the returned image actually corresponds to: the capture step for
    /// `tracker_input` frames, the requested step for `re_render` frames.
    pub step_index: usize,
    /// Step index that was requested (overlays are carried forward up to this step).
    pub requested_step_index: usize,
    /// Simulation time of `step_index` (s).
    pub sim_time_s: f64,
    /// Whether the image is the tracker's actual input or an on-demand re-render.
    pub source: FrameSource,
    /// Camera selector (`"eih"` or `"ext"`).
    pub camera: String,
    /// Image width in pixels.
    pub width: u32,
    /// Image height in pixels.
    pub height: u32,
    /// Base64-encoded 8-bit grayscale PNG image.
    pub png_base64: String,
    /// Pixel-space overlays at this step.
    pub overlay: OverlaySnapshot2D,
}

/// Request payload for `POST /api/run-config`, `/api/preview-scene` and `/api/read-config`, and one
/// of `/api/live`.
#[derive(Clone, Debug, Deserialize)]
pub struct ConfigPayloadRequest<C = ReadConfig> {
    /// The configuration as sent: well-formed, but not yet validated.
    pub config: C,
    /// Cell to run in, one of `GET /api/cells`. Absent: the one that the scenario names.
    #[serde(default)]
    pub cell: Option<CellId>,
    /// Leave out the settings that this version does not know, instead of refusing the request.
    #[serde(default)]
    pub ignore_unknown_fields: bool,
}

/// Response of `POST /api/read-config`.
#[derive(Clone, Debug, Serialize)]
pub struct ReadConfigResponse {
    /// The configuration as the server reads it, complete.
    pub config: ScenarioConfig,
    /// As in [`RunResponse`], but always there.
    pub left_out: Vec<String>,
    /// As in [`RunResponse`], but always there.
    pub notes: Vec<String>,
}

/// Request payload for `POST /api/change-task`.
#[derive(Clone, Debug, Deserialize)]
pub struct ChangeTaskRequest {
    /// The configuration that the user is editing. It may be invalid.
    pub config: ReadConfig,
    /// What the user has chosen.
    pub change: TaskChange,
    /// What the answer to the change before had in `kept`.
    #[serde(default)]
    pub kept: KeptSettings,
    /// As in [`ConfigPayloadRequest`].
    #[serde(default)]
    pub cell: Option<CellId>,
}

/// Response of `POST /api/change-task`, see [`vg_eval::change_task`].
#[derive(Clone, Debug, Serialize)]
pub struct ChangeTaskResponse {
    /// The configuration with the change, complete.
    pub config: ScenarioConfig,
    /// The settings of the user that `config` has no place for.
    pub kept: KeptSettings,
}

/// Instantaneous `t = 0` scene preview response returned by `POST /api/preview-scene`.
#[derive(Clone, Debug, Serialize)]
pub struct PreviewSceneResponse {
    /// Nominal worktable centre in world coordinates (metres).
    pub table_centre_world_m: [f64; 3],
    /// External overhead camera pose in world frame.
    pub external_camera_pose: Isometry3<f64>,
    /// 4 corner rays `[dx/dz, dy/dz, 1.0]` for eye-in-hand camera frustum.
    pub eih_border_rays_z1: Vec<f32>,
    /// 4 corner rays `[dx/dz, dy/dz, 1.0]` for external camera frustum.
    pub ext_border_rays_z1: Vec<f32>,
    /// Single-step link frames of the robot at `t = 0`.
    pub link_frames: LinkFrames,
    /// True object frame in world at `t = 0`.
    pub true_world_se3_object: Isometry3<f64>,
    /// True TCP pose in world at `t = 0`.
    pub true_world_se3_tcp: Isometry3<f64>,
    /// True eye-in-hand camera pose in world at `t = 0`.
    pub true_world_se3_cam: Isometry3<f64>,
    /// Sampled ground-truth outer contour in object frame (mm) for 3D visualization.
    pub true_contour_obj_mm: Vec<[f32; 2]>,
    /// Planar workpiece and distractors (absent for E5 laser runs).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub workpiece: Option<WorkpieceWire>,
    /// 3D workpiece of an object-follow (G7) scenario.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub object_asset: Option<ObjectAssetWire>,
    /// Triangulated 3D surface mesh and target seam (E5 laser runs only).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub surface_mesh: Option<SurfaceMeshWire>,
    /// Cell layout and material properties.
    pub cell: CellWire,
    /// Initial `t = 0` eye-in-hand image PNG (base64, Tier B / E5 only).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub eih_png_base64: Option<String>,
    /// Initial `t = 0` external camera image PNG (base64, Tier B / E5 only).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub ext_png_base64: Option<String>,
    /// Preview camera resolution width (px).
    pub image_width: u32,
    /// Preview camera resolution height (px).
    pub image_height: u32,
    /// Non-fatal IK fallback notice if the start pose was unreachable.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub ik_warning: Option<String>,
    /// What the user should know about a run in this cell, as [`RunResponse::cell_notes`].
    pub cell_notes: CellNotes,
    /// As in [`RunResponse`].
    pub changes: Vec<String>,
    /// As in [`RunResponse`], but always there.
    pub notes: Vec<String>,
    /// The place of the scenario's laser panel on this cell's table, when `surface_3d` puts it
    /// elsewhere.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub panel_place: Option<PanelPlace>,
    /// Active stereo rig extrinsics and baseline geometry (`F22`).
    pub stereo_rig: StereoRigWire,
}

impl RunRequest {
    /// The request's knobs as [`ScenarioOverrides`] (everything but the scenario slug).
    #[must_use]
    pub fn overrides(&self) -> ScenarioOverrides {
        ScenarioOverrides {
            seed: self.seed,
            shape_preset: self.shape_preset,
            controller: self.controller,
            delay_ms: self.delay_ms,
            dropout_enabled: self.dropout_enabled,
            disturbance_mm: self.disturbance_mm,
            disturbance_yaw_deg: self.disturbance_yaw_deg,
            handeye_dy_mm: self.calib_mismatch_mm,
            handeye_dz_mm: self.calib_mismatch_z_mm,
            handeye_dyaw_deg: self.calib_mismatch_deg,
            contour_offset_mm: self.contour_offset_mm,
            stereo_rig: self.stereo_rig,
            part_elevation_mm: self.part_elevation_mm,
            part_tilt_deg: self.part_tilt_deg,
            guidance_law: self.guidance_law,
            use_estimator: self.use_estimator,
            fov_governor: self.fov_governor,
            bound_mpc: self.bound_mpc,
            feedforward: self.feedforward,
            asset: self.asset.clone(),
            ..ScenarioOverrides::default()
        }
    }
}

/// One scenario of `GET /api/scenarios`.
#[derive(Clone, Debug, Serialize)]
pub struct ScenarioEntry {
    /// What it is.
    #[serde(flatten)]
    pub scenario: ScenarioDescriptor,
    /// Its values for the settings of the Studio.
    pub settings: ScenarioSettings,
    /// The same after a request for each controller, which can lead to another task with other
    /// settings. Empty if a request cannot name a controller.
    pub with_controller: Vec<ScenarioSettings>,
}

impl ScenarioEntry {
    /// The entry of `scenario`.
    #[must_use]
    pub fn new(scenario: ScenarioDescriptor) -> Self {
        let preset = ScenarioConfig::preset(scenario.id);
        let settings = ScenarioSettings::of(&preset);
        let controllers = [
            ControllerMode::ContourClosedLoop,
            ControllerMode::OpenLoopBaseline,
            ControllerMode::Pbvs,
            ControllerMode::Ibvs,
        ];
        let with = |controller| {
            let mut cfg = preset.clone();
            let request = ScenarioOverrides {
                controller: Some(controller),
                ..ScenarioOverrides::default()
            };
            request.apply(&mut cfg).ok()?;
            Some(ScenarioSettings::of(&cfg))
        };
        let with_controller = settings
            .controller
            .map(|_| controllers.into_iter().filter_map(with).collect());
        Self {
            scenario,
            settings,
            with_controller: with_controller.unwrap_or_default(),
        }
    }
}

/// The values of a scenario for the fields of a [`RunRequest`] that the Studio offers as
/// settings, under the same names. Such a field with the value given here does not change the
/// scenario, except that `delay_ms` replaces staged latencies. `null`: the scenario refuses the
/// setting or has no use for it, so a request has to leave it out. Only a step of the part can be
/// `null` and still be asked for, see [`Self::takes_step`].
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct ScenarioSettings {
    /// Random seed.
    pub seed: u64,
    /// Workpiece of the planar scenarios with images.
    pub shape_preset: Option<ShapePreset>,
    /// Controller mode.
    pub controller: Option<ControllerMode>,
    /// Step shift of the part (mm).
    pub disturbance_mm: Option<f64>,
    /// Step rotation of the part (deg).
    pub disturbance_yaw_deg: Option<f64>,
    /// Whether a request can ask for a step of the part. It replaces another motion, for which
    /// `disturbance_mm` and `disturbance_yaw_deg` are `null`.
    pub takes_step: bool,
    /// How the part moves, in words. `null` for a part at rest.
    pub motion: Option<String>,
    /// Time from an exposure to its arrival (ms), the mean of staged latencies.
    pub delay_ms: f64,
    /// Whether the camera has a scheduled outage.
    pub dropout_enabled: bool,
    /// Hand-eye error along Y (mm).
    pub calib_mismatch_mm: f64,
    /// Hand-eye error in yaw (deg).
    pub calib_mismatch_deg: f64,
    /// Hand-eye error along the optical axis (mm).
    pub calib_mismatch_z_mm: f64,
    /// Stereo cameras.
    pub stereo_rig: Option<StereoRigMode>,
    /// Elevation of the part (mm).
    pub part_elevation_mm: Option<f64>,
    /// Roll and pitch of the part (deg).
    pub part_tilt_deg: Option<[f64; 2]>,
    /// Speed governor of the contour follower, which only the closed loop has.
    pub bound_mpc: Option<bool>,
    /// Guidance law of pose reaching.
    pub guidance_law: Option<GuidanceLawKind>,
    /// Target pose filter of pose reaching.
    pub use_estimator: Option<bool>,
    /// Field-of-view governor of pose reaching and object following.
    pub fov_governor: Option<bool>,
    /// Velocity feedforward of object following.
    pub feedforward: Option<bool>,
}

impl ScenarioSettings {
    /// The settings of `cfg`.
    #[must_use]
    pub fn of(cfg: &ScenarioConfig) -> Self {
        let step = match cfg.object_motion {
            ObjectMotion::Static => Some((0.0, 0.0)),
            ObjectMotion::StepShift {
                delta_y_mm,
                delta_yaw_deg,
                ..
            } => Some((delta_y_mm, delta_yaw_deg)),
            _ => None,
        };
        let moves = |k: ScenarioEventKind| {
            matches!(
                k,
                ScenarioEventKind::Motion | ScenarioEventKind::Disturbance
            )
        };
        let motion = cfg.scheduled_events().into_iter().find(|e| moves(e.kind));
        let t = &cfg.timing;
        let delay_s = t
            .pipeline_latency
            .map_or(t.delay_s, |p| p.stages(0.0).total_delay_s());
        let (pose_reach, object_follow) = (cfg.pose_reach(), cfg.object_follow());
        // An object-follow scenario has a motion and a camera of its own.
        let table = object_follow.is_none();
        let planar = cfg.planar();
        let raised = cfg.uses_part_plane();
        Self {
            seed: cfg.seed,
            shape_preset: planar
                .filter(|_| cfg.draws_shape_preset())
                .map(|run| run.shape_preset),
            controller: cfg.controller(),
            disturbance_mm: step.filter(|_| table).map(|s| s.0),
            disturbance_yaw_deg: step.filter(|_| table).map(|s| s.1),
            takes_step: table,
            motion: motion.map(|e| e.label),
            // Whole nanoseconds, so that 0.035 s is 35 ms.
            delay_ms: (delay_s * 1e9).round() * 1e-6,
            dropout_enabled: cfg.has_outage(),
            calib_mismatch_mm: cfg.calibration_mismatch.eih_dy_mm,
            calib_mismatch_deg: cfg.calibration_mismatch.eih_dyaw_deg,
            calib_mismatch_z_mm: cfg.calibration_mismatch.eih_dz_mm,
            stereo_rig: table.then_some(cfg.stereo_rig),
            part_elevation_mm: raised.then(|| cfg.part_plane().0),
            part_tilt_deg: raised.then(|| cfg.part_plane().1),
            bound_mpc: planar
                .filter(|run| run.is_closed_loop())
                .map(|run| run.contour.bound_mpc.enabled),
            guidance_law: pose_reach.map(|p| p.law),
            use_estimator: pose_reach.map(|p| p.use_estimator),
            fov_governor: pose_reach
                .map(|p| p.fov_governor.enabled)
                .or_else(|| object_follow.map(|o| o.follow.fov.enabled)),
            feedforward: object_follow.map(|o| o.follow.feedforward),
        }
    }
}

/// One link's visual mesh in a [`RobotInfo`].
#[derive(Clone, Debug, Serialize)]
pub struct RobotVisualInfo {
    /// URDF link name; the mesh is expressed in that link's frame.
    pub link: String,
    /// Mesh path relative to [`RobotInfo::assets_url`].
    pub mesh: String,
    /// Whether the mesh file exists on the server.
    pub available: bool,
    /// File size in bytes (0 when missing).
    pub bytes: u64,
}

/// Response of `GET /api/cells/{name}/{content_hash}/robot`, and of `GET /api/robot` for the
/// built-in cell: what a viewer needs to draw the robot from link meshes.
#[derive(Clone, Debug, Serialize)]
pub struct RobotInfo {
    /// Scene id; link frames are named `"<id>/<link>"`.
    pub id: String,
    /// Display name.
    pub name: String,
    /// Base link.
    pub base_link: String,
    /// TCP link.
    pub tcp_link: String,
    /// URL prefix of the manifest-relative files (`robot.json`, `LICENSE`, `meshes/*.glb`).
    pub assets_url: String,
    /// The manifest's `visuals`, each with whether its mesh file is present.
    pub visuals: Vec<RobotVisualInfo>,
    /// True when every mesh of `visuals` is present.
    pub meshes_available: bool,
    /// What to do when meshes are missing or do not load: whole sentences.
    pub meshes_hint: String,
    /// The manifest's `license` block (SPDX ids and evidence).
    pub license: serde_json::Value,
    /// The manifest's `source` block (upstream repository and pinned revision).
    pub source: serde_json::Value,
}
