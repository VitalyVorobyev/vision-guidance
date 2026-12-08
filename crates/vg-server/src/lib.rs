//! Axum HTTP/JSON server and static SPA host for the Vision Guidance Studio workbench.

pub mod ml_bridge;

use std::collections::{HashMap, VecDeque};
use std::path::PathBuf;
use std::sync::{Arc, Mutex, RwLock};

use axum::extract::{Path, Query, State};
use axum::http::{HeaderMap, HeaderValue, StatusCode, header};
use axum::response::{IntoResponse, Response};
use axum::routing::{get, post};
use axum::{Json, Router};
use base64::Engine;
use base64::engine::general_purpose::STANDARD as BASE64_STANDARD;
use nalgebra::{Isometry3, Point2};
use serde::{Deserialize, Serialize};
use tower_http::compression::CompressionLayer;
use tower_http::cors::CorsLayer;
use tower_http::services::{ServeDir, ServeFile};
use tower_http::trace::TraceLayer;
use vg_core::frames::m_to_mm;
use vg_core::{
    CalibrationBridge, DeterministicRng, ExperimentLog, OverlaySnapshot2D, StereoRigMode,
};
use vg_eval::{
    CapturedEihFrame, ComparisonReport, ControllerMode, ExternalPriorMode, GuidanceLawKind,
    L1MethodInspection, L1SceneInspection, L1StudyCatalog, L1StudyOptions, L4SceneInspection,
    L4StudyCatalog, LawVariant, MapMakerReport, MonteCarloReport, OverrideError, PoseReachMetrics,
    PoseReachReport, PoseTolerance, PriorProposal, ScenarioCategory, ScenarioConfig,
    ScenarioDescriptor, ScenarioEvent, ScenarioId, ScenarioOverrides, ShapePreset, SweepPoint,
    TaskPrompt, build_closed_loop_config_for_l1_scene, build_g6_run_config_for_l4_scene,
    build_mapmaker_report, compare_logs, editable_preset, evaluate_live_prior_on_l1_scene,
    extract_external_overlay_for_run, inspect_l1_scene, inspect_l4_scene, l1_study_catalog,
    l4_catalog, list_scenarios, load_frozen_l1_proposal, render_l1_scene_gray,
    resolve_initial_scene, run_pose_reach_monte_carlo, run_pose_reach_with_sink,
    run_scenario_with_frame_sink, run_sweep, scene_shape_for_config, surface_for_scenario,
};
use vg_sim::{
    CalibrationMismatch, ObjectMotion, PlanarShape, RayCache, RenderConfig, SceneShapeSpec,
    Shading, Surface3D, UR5E_MANIFEST_JSON, UR5E_ROBOT_ID, Workcell, build_ur5e_arm_capsules,
    render_laser_stripe_image_with_hazards, render_planar_image_with_occluders,
    render_surface_overhead_image, render_surface_stereo_view,
};

const UR5E_CHAIN_LINKS: [&str; 8] = [
    "base_link_inertia",
    "shoulder_link",
    "upper_arm_link",
    "forearm_link",
    "wrist_1_link",
    "wrist_2_link",
    "wrist_3_link",
    "tool0",
];

/// URL prefix under which the robot manifest, licence and link meshes are served.
pub const ROBOT_ASSETS_URL: &str = "/api/robot/assets/";

/// Command that provisions the (uncommitted) link meshes, relative to the repository root.
pub const ROBOT_MESH_SETUP_COMMAND: &str = "scripts/fetch-robot-meshes.sh";

/// Directory holding `<robot id>/meshes/` in a source checkout (`assets/robots`).
fn default_robot_assets_dir() -> PathBuf {
    PathBuf::from(concat!(env!("CARGO_MANIFEST_DIR"), "/../../assets/robots"))
}

/// Directory holding frozen learned-prior studies (`assets/priors/learned`).
fn default_learned_priors_dir() -> PathBuf {
    PathBuf::from(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../assets/priors/learned"
    ))
}

/// Directory holding L4 Tier C variant-transfer images & manifests (`assets/datasets/l4_variant_tier_c`).
fn default_l4_dataset_dir() -> PathBuf {
    PathBuf::from(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../assets/datasets/l4_variant_tier_c"
    ))
}

/// Directory holding frozen L4 correspondence proposals (`assets/priors/learned/l4_variant_tier_c`).
fn default_l4_priors_dir() -> PathBuf {
    PathBuf::from(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../assets/priors/learned/l4_variant_tier_c"
    ))
}

/// Maximum number of evictable runs kept in memory (a preloaded replay run is not counted).
pub const MAX_CACHED_RUNS: usize = 8;

/// Largest number of Monte Carlo trials per law variant on a tier A pose-reach scenario.
pub const MAX_MC_TRIALS_TIER_A: usize = 500;

/// Largest number of Monte Carlo trials per law variant on a tier B pose-reach scenario
/// (every run renders and processes ~125 images).
pub const MAX_MC_TRIALS_TIER_B: usize = 60;

/// Upper bound on encoded frame bytes cached per run before the oldest entries are dropped.
const FRAME_CACHE_BUDGET_BYTES: usize = 48 * 1024 * 1024;

/// Where a served camera image came from.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum FrameSource {
    /// The exact image the tracker processed, captured during the run.
    TrackerInput,
    /// An illustrative image re-rendered on demand from the logged true poses.
    ReRender,
}

/// A fully rendered and PNG-encoded camera image.
struct EncodedFrame {
    /// Step the image corresponds to.
    step_index: usize,
    sim_time_s: f64,
    source: FrameSource,
    width: u32,
    height: u32,
    png_base64: String,
}

/// Which camera channel a frame request selects.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
enum FrameCamera {
    Eih,
    Ext,
    EihLeft,
    EihRight,
    ExtLeft,
    ExtRight,
}

impl FrameCamera {
    fn parse(raw: Option<&str>) -> Result<Self, ApiError> {
        match raw.unwrap_or("eih") {
            "eih" => Ok(Self::Eih),
            "ext" => Ok(Self::Ext),
            "eih_left" => Ok(Self::EihLeft),
            "eih_right" => Ok(Self::EihRight),
            "ext_left" => Ok(Self::ExtLeft),
            "ext_right" => Ok(Self::ExtRight),
            other => Err(ApiError::bad_request(format!(
                "unknown camera `{other}` (expected eih, ext, eih_left, eih_right, ext_left, ext_right)"
            ))),
        }
    }

    const fn slug(self) -> &'static str {
        match self {
            Self::Eih => "eih",
            Self::Ext => "ext",
            Self::EihLeft => "eih_left",
            Self::EihRight => "eih_right",
            Self::ExtLeft => "ext_left",
            Self::ExtRight => "ext_right",
        }
    }

    const fn is_ext_family(self) -> bool {
        matches!(self, Self::Ext | Self::ExtLeft | Self::ExtRight)
    }
}

/// `(image step, camera, source)`.
type FrameKey = (usize, FrameCamera, FrameSource);

/// Bounded FIFO cache of encoded frames for one run.
#[derive(Default)]
struct FrameCache {
    frames: HashMap<FrameKey, Arc<EncodedFrame>>,
    order: VecDeque<FrameKey>,
    bytes: usize,
}

impl FrameCache {
    fn get(&self, key: &FrameKey) -> Option<Arc<EncodedFrame>> {
        self.frames.get(key).cloned()
    }

    fn insert(&mut self, key: FrameKey, frame: Arc<EncodedFrame>) {
        if self.frames.contains_key(&key) {
            return;
        }
        self.bytes += frame.png_base64.len();
        self.frames.insert(key, frame);
        self.order.push_back(key);
        while self.bytes > FRAME_CACHE_BUDGET_BYTES && self.order.len() > 1 {
            if let Some(old) = self.order.pop_front()
                && let Some(evicted) = self.frames.remove(&old)
            {
                self.bytes -= evicted.png_base64.len();
            }
        }
    }
}

/// Cached run artifacts kept in memory for frame serving.
struct CachedRun {
    cfg: ScenarioConfig,
    log: ExperimentLog,
    cell: Workcell,
    eih_cache: RayCache,
    ext_cache: RayCache,
    eih_stereo_caches: Option<(RayCache, RayCache)>,
    ext_stereo_caches: Option<(RayCache, RayCache)>,
    scene_shape: SceneShapeSpec,
    ext_overlay: Option<OverlaySnapshot2D>,
    surface_3d: Option<Surface3D>,
    /// Eye-in-hand images exactly as fed to perception, ordered by capture step.
    eih_frames: Vec<CapturedEihFrame>,
    /// Sim steps between consecutive eye-in-hand captures (1 when none were captured).
    capture_stride_steps: usize,
    /// Scheduled perturbations derived from `cfg`.
    events: Vec<ScenarioEvent>,
    /// Pose-reach task, draw and metrics (G1 scenarios only).
    pose_reach: Option<PoseReachReport>,
    frame_cache: Mutex<FrameCache>,
}

struct RunEntry {
    run: Arc<CachedRun>,
    last_used: u64,
    /// Pinned entries (the preloaded replay run) are never evicted.
    pinned: bool,
}

/// Run cache with least-recently-used eviction of unpinned entries.
#[derive(Default)]
struct RunStore {
    entries: HashMap<String, RunEntry>,
    clock: u64,
}

impl RunStore {
    fn insert(&mut self, id: String, run: Arc<CachedRun>, pinned: bool) {
        self.clock += 1;
        self.entries.insert(
            id,
            RunEntry {
                run,
                last_used: self.clock,
                pinned,
            },
        );
        while self.entries.values().filter(|e| !e.pinned).count() > MAX_CACHED_RUNS {
            let Some(oldest) = self
                .entries
                .iter()
                .filter(|(_, e)| !e.pinned)
                .min_by_key(|(_, e)| e.last_used)
                .map(|(k, _)| k.clone())
            else {
                break;
            };
            self.entries.remove(&oldest);
        }
    }

    /// Look up a run and mark it as most recently used.
    fn get(&mut self, id: &str) -> Option<Arc<CachedRun>> {
        self.clock += 1;
        let clock = self.clock;
        self.entries.get_mut(id).map(|e| {
            e.last_used = clock;
            Arc::clone(&e.run)
        })
    }
}

/// Shared application state.
#[derive(Clone)]
pub struct AppState {
    runs: Arc<Mutex<RunStore>>,
    next_id: Arc<RwLock<u64>>,
    /// Directory holding `<robot id>/{LICENSE,meshes/*.glb}`.
    robot_assets_dir: Arc<PathBuf>,
    /// Directory holding frozen learned-prior studies (`l1_clutter_lit`, `l1_clutter`).
    learned_priors_dir: Arc<PathBuf>,
    /// Directory holding L4 Tier C variant-transfer dataset (`scenes.json`, `frames/*.png`).
    l4_dataset_dir: Arc<PathBuf>,
    /// Directory holding frozen L4 correspondence proposals.
    l4_priors_dir: Arc<PathBuf>,
    /// Base HTTP URL of the optional local `vg-ml-server` sidecar.
    ml_url: Arc<String>,
}

impl Default for AppState {
    fn default() -> Self {
        Self::new()
    }
}

impl AppState {
    /// Create empty server state.
    #[must_use]
    pub fn new() -> Self {
        let ml_url =
            std::env::var("VG_ML_URL").unwrap_or_else(|_| "http://127.0.0.1:8765".to_owned());
        Self {
            runs: Arc::new(Mutex::new(RunStore::default())),
            next_id: Arc::new(RwLock::new(1)),
            robot_assets_dir: Arc::new(default_robot_assets_dir()),
            learned_priors_dir: Arc::new(default_learned_priors_dir()),
            l4_dataset_dir: Arc::new(default_l4_dataset_dir()),
            l4_priors_dir: Arc::new(default_l4_priors_dir()),
            ml_url: Arc::new(ml_url),
        }
    }

    /// Serve robot meshes from `dir` (which holds `<robot id>/meshes/`) instead of the
    /// source checkout's `assets/robots`.
    #[must_use]
    pub fn with_robot_assets_dir(mut self, dir: impl Into<PathBuf>) -> Self {
        self.robot_assets_dir = Arc::new(dir.into());
        self
    }

    /// Override the directory holding frozen learned-prior studies.
    #[must_use]
    pub fn with_learned_priors_dir(mut self, dir: impl Into<PathBuf>) -> Self {
        self.learned_priors_dir = Arc::new(dir.into());
        self
    }

    /// Override the directory holding the L4 Tier C dataset.
    #[must_use]
    pub fn with_l4_dataset_dir(mut self, dir: impl Into<PathBuf>) -> Self {
        self.l4_dataset_dir = Arc::new(dir.into());
        self
    }

    /// Override the directory holding frozen L4 correspondence proposals.
    #[must_use]
    pub fn with_l4_priors_dir(mut self, dir: impl Into<PathBuf>) -> Self {
        self.l4_priors_dir = Arc::new(dir.into());
        self
    }

    /// Override the optional local `vg-ml-server` HTTP URL.
    #[must_use]
    pub fn with_ml_url(mut self, url: impl Into<String>) -> Self {
        self.ml_url = Arc::new(url.into());
        self
    }

    /// Preload an offline [`ExperimentLog`] for replay under run ID `"replay-0"`.
    pub fn preload_log(&self, log: ExperimentLog) -> anyhow::Result<String> {
        let parsed_cfg: Option<ScenarioConfig> = serde_json::from_value(log.config.clone()).ok();
        let cfg_known = parsed_cfg.is_some();
        let cfg = parsed_cfg
            .unwrap_or_else(|| ScenarioConfig::preset(ScenarioId::E4EyeInHandContourFollow));
        let mut cached = build_cached_run(cfg, log, Vec::new())?;
        if !cfg_known {
            // The fallback preset only drives re-rendering; its schedule says nothing about this log.
            cached.events.clear();
        }
        let id = "replay-0".to_owned();
        self.runs
            .lock()
            .expect("runs lock")
            .insert(id.clone(), Arc::new(cached), true);
        Ok(id)
    }

    fn alloc_run_id(&self) -> String {
        let mut guard = self.next_id.write().expect("id lock");
        let id = *guard;
        *guard += 1;
        format!("run-{id}")
    }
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
    /// Optional observation delay override (ms).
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
    /// Enable the FOV-safe reference governor; pose-reach (G1) scenarios only.
    #[serde(default)]
    pub fov_governor: Option<bool>,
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
    /// Per-step UR5e kinematic joint positions `[[x, y, z]; 8]` in world metres.
    pub link_keyframes: Vec<Vec<[f32; 3]>>,
    /// Per-step world pose of every UR5e link, for drawing the robot from its link meshes.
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
    /// Active stereo camera rig extrinsics and baseline geometry (`F22`).
    pub stereo_rig: StereoRigWire,
}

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

/// Brush texture served at `/api/cell/textures/part.png`: texels and texel size.
const PART_TEXTURE_PX: usize = 512;
const PART_TEXTURE_TEXEL_MM: f64 = 0.5;

fn outline_wire(o: &vg_sim::ShapeOutline, offset_mm: [f64; 2]) -> OutlineWire {
    let conv = |pts: &[[f64; 2]]| -> Vec<[f32; 2]> {
        pts.iter()
            .map(|p| [(p[0] + offset_mm[0]) as f32, (p[1] + offset_mm[1]) as f32])
            .collect()
    };
    OutlineWire {
        outer_mm: conv(&o.outer),
        holes_mm: o.holes.iter().map(|h| conv(h)).collect(),
    }
}

fn cell_wire(cached: &CachedRun) -> CellWire {
    cell_wire_from_cell(&cached.cell, &cached.cfg)
}

fn cell_wire_from_cell(cell: &Workcell, cfg: &ScenarioConfig) -> CellWire {
    let ctx = cell.render_context();
    let app = ctx.appearance();
    let render = vg_eval::external_render_config(cfg);
    let k = app.exposure_dn_per_albedo;
    let top = ctx.world_se3_table() * Isometry3::translation(0.0, 0.0, -ctx.thickness_m());
    CellWire {
        floor_z_m: vg_sim::FLOOR_Z_WORLD_M,
        table: TableWire {
            world_se3_top: top,
            size_m: ctx.table_size_m(),
            albedo: render.bg_dn / k,
            texture_url: "/api/cell/textures/table.png".to_owned(),
        },
        light: LightWire {
            world_se3_light: ctx.world_se3_table() * app.light.table_se3_light,
            size_m: app.light.size_m,
            ambient_frac: app.ambient_frac,
        },
        part: PartWire {
            thickness_m: ctx.thickness_m(),
            albedo: render.fg_dn / k,
            roughness: app.part.roughness,
            texture_url: "/api/cell/textures/part.png".to_owned(),
            texture_size_m: PART_TEXTURE_PX as f64 * PART_TEXTURE_TEXEL_MM / 1000.0,
        },
        pedestal: PedestalWire {
            size_m: vg_sim::PEDESTAL_SIZE_M,
        },
    }
}

/// Encode a relative-albedo raster (mean 1) as 8-bit grayscale PNG bytes, 128 = 1.0.
fn encode_albedo_png(width: usize, height: usize, data: &[f32]) -> Result<Vec<u8>, ApiError> {
    let bytes: Vec<u8> = data
        .iter()
        .map(|&v| (f64::from(v) * 128.0).round().clamp(0.0, 255.0) as u8)
        .collect();
    let mut buf = Vec::with_capacity(bytes.len() / 2 + 128);
    {
        let mut encoder = png::Encoder::new(&mut buf, width as u32, height as u32);
        encoder.set_color(png::ColorType::Grayscale);
        encoder.set_depth(png::BitDepth::Eight);
        let mut writer = encoder.write_header().map_err(ApiError::internal)?;
        writer
            .write_image_data(&bytes)
            .map_err(ApiError::internal)?;
    }
    Ok(buf)
}

/// Encoded `(table, part)` texture PNGs, or why they could not be built.
type CellTextures = Result<(Vec<u8>, Vec<u8>), String>;

/// The cell textures, encoded once per process (the appearance is fixed).
fn cell_texture_png(name: &str) -> Result<&'static [u8], ApiError> {
    static TEXTURES: std::sync::OnceLock<CellTextures> = std::sync::OnceLock::new();
    let textures = TEXTURES.get_or_init(|| {
        let cell =
            Workcell::new(&vg_sim::CalibrationMismatch::default()).map_err(|e| e.to_string())?;
        let ctx = cell.render_context();
        let table = ctx.table_albedo();
        let table_png =
            encode_albedo_png(table.width(), table.height(), table.data()).map_err(|e| e.error)?;
        let part = ctx.part_albedo_raster(PART_TEXTURE_PX, PART_TEXTURE_TEXEL_MM);
        let part_png =
            encode_albedo_png(PART_TEXTURE_PX, PART_TEXTURE_PX, &part).map_err(|e| e.error)?;
        Ok((table_png, part_png))
    });
    let (table, part) = textures.as_ref().map_err(ApiError::internal)?;
    match name {
        "table.png" => Ok(table),
        "part.png" => Ok(part),
        other => Err(ApiError::not_found(format!("no cell texture `{other}`"))),
    }
}

async fn cell_texture_handler(
    Path(name): Path<String>,
    headers: HeaderMap,
) -> Result<Response, ApiError> {
    let png = cell_texture_png(&name)?;
    let etag = format!("\"cell-{}-{:x}\"", env!("CARGO_PKG_VERSION"), png.len());
    if headers
        .get(header::IF_NONE_MATCH)
        .is_some_and(|v| v.as_bytes() == etag.as_bytes())
    {
        return Ok(StatusCode::NOT_MODIFIED.into_response());
    }
    let etag_value = HeaderValue::from_str(&etag).map_err(ApiError::internal)?;
    Ok((
        [
            (header::CONTENT_TYPE, HeaderValue::from_static("image/png")),
            (header::CACHE_CONTROL, HeaderValue::from_static("no-cache")),
            (header::ETAG, etag_value),
        ],
        png,
    )
        .into_response())
}

/// Number of values per pose in [`LinkFrames::samples`].
pub const LINK_POSE_STRIDE: usize = 7;

/// Per-step world poses of the robot's links: a baked scenario in the sense of
/// `@vitavision/three`'s `FrameTree` (`dt`, `frames`, one sample per step), with each
/// sample's poses packed as `f32` to keep the response small.
///
/// Visualisation only. The poses are forward kinematics
/// ([`Workcell::link_poses_world`]) of the true joint state as far as the log holds it:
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
/// ignored) plus the batch parameters.
#[derive(Clone, Debug, Deserialize)]
pub struct PoseReachMonteCarloRequest {
    /// Scenario and perturbation overrides shared by every trial.
    #[serde(flatten)]
    pub run: RunRequest,
    /// Trials per law variant (1 ..= [`MAX_MC_TRIALS_TIER_A`] / [`MAX_MC_TRIALS_TIER_B`]).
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

/// Request payload for `POST /api/run-config` and `POST /api/preview-scene`.
#[derive(Clone, Debug, Deserialize)]
pub struct ConfigPayloadRequest {
    /// Complete validated simulation configuration.
    pub config: ScenarioConfig,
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
    /// Single-step UR5e link frames at `t = 0`.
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
    /// Active stereo rig extrinsics and baseline geometry (`F22`).
    pub stereo_rig: StereoRigWire,
}

/// Typed HTTP API error wrapper.
pub struct ApiError {
    status: StatusCode,
    error: String,
    validation_errors: Option<Vec<String>>,
}

impl ApiError {
    fn bad_request(msg: impl Into<String>) -> Self {
        Self {
            status: StatusCode::BAD_REQUEST,
            error: msg.into(),
            validation_errors: None,
        }
    }

    fn validation(errors: Vec<String>) -> Self {
        Self {
            status: StatusCode::BAD_REQUEST,
            error: errors.join("; "),
            validation_errors: Some(errors),
        }
    }

    fn not_found(msg: impl Into<String>) -> Self {
        Self {
            status: StatusCode::NOT_FOUND,
            error: msg.into(),
            validation_errors: None,
        }
    }

    fn bad_gateway(msg: impl Into<String>) -> Self {
        Self {
            status: StatusCode::BAD_GATEWAY,
            error: msg.into(),
            validation_errors: None,
        }
    }

    fn internal(err: impl std::fmt::Display) -> Self {
        Self {
            status: StatusCode::INTERNAL_SERVER_ERROR,
            error: err.to_string(),
            validation_errors: None,
        }
    }
}

impl IntoResponse for ApiError {
    fn into_response(self) -> Response {
        match self.validation_errors {
            Some(errs) => (
                self.status,
                Json(serde_json::json!({ "error": self.error, "validation_errors": errs })),
            )
                .into_response(),
            None => (
                self.status,
                Json(serde_json::json!({ "error": self.error })),
            )
                .into_response(),
        }
    }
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
            ..ScenarioOverrides::default()
        }
    }
}

impl From<OverrideError> for ApiError {
    fn from(err: OverrideError) -> Self {
        match err {
            OverrideError::Invalid(errors) => Self::validation(errors),
            OverrideError::NotApplicable(msg) => Self::bad_request(msg),
        }
    }
}

fn build_config_from_request(req: &RunRequest) -> Result<ScenarioConfig, ApiError> {
    let id = ScenarioId::from_slug(&req.scenario)
        .ok_or_else(|| ApiError::bad_request(format!("unknown scenario `{}`", req.scenario)))?;
    Ok(req.overrides().build(id)?)
}

fn stereo_rig_wire(cell: &Workcell, mode: StereoRigMode) -> StereoRigWire {
    let cal = cell.true_calibration().inner();
    let eih_rig = cal.stereo_eih.as_ref();
    let ext_rig = cal.stereo_ext.as_ref();
    let eih_baseline_mm =
        eih_rig.map_or(0.0, |r| m_to_mm(r.left_se3_right.translation.vector.norm()));
    let ext_baseline_mm =
        ext_rig.map_or(0.0, |r| m_to_mm(r.left_se3_right.translation.vector.norm()));
    let (eih_left_in_cam, eih_right_in_cam) =
        if matches!(mode, StereoRigMode::WristStereo | StereoRigMode::DualStereo) {
            let inv = cal.eye_in_hand.parent_se3_camera.inverse();
            (
                eih_rig.map(|r| inv * r.left.parent_se3_camera),
                eih_rig.map(|r| inv * r.right.parent_se3_camera),
            )
        } else {
            (None, None)
        };
    let (ext_left_world, ext_right_world) = if matches!(
        mode,
        StereoRigMode::CeilingStereo | StereoRigMode::DualStereo
    ) {
        (
            ext_rig.map(|r| r.left.parent_se3_camera),
            ext_rig.map(|r| r.right.parent_se3_camera),
        )
    } else {
        (None, None)
    };
    StereoRigWire {
        mode,
        eih_left_in_cam,
        eih_right_in_cam,
        eih_baseline_mm,
        ext_left_world,
        ext_right_world,
        ext_baseline_mm,
    }
}

fn border_rays_z1(
    params: &etendue_core::calibration::CameraParams,
    res: [u32; 2],
) -> Result<Vec<f32>, ApiError> {
    let model = CalibrationBridge::to_calib_camera(params).map_err(ApiError::internal)?;
    let w = f64::from(res[0]);
    let h = f64::from(res[1]);
    let corners = [[0.0, 0.0], [w, 0.0], [w, h], [0.0, h]];
    let mut out = Vec::with_capacity(12);
    for [u, v] in corners {
        let ray = model.backproject_pixel(&Point2::new(u, v));
        let dz = if ray.direction.z.abs() > 1e-9 {
            ray.direction.z
        } else {
            1.0
        };
        out.push((ray.direction.x / dz) as f32);
        out.push((ray.direction.y / dz) as f32);
        out.push(1.0_f32);
    }
    Ok(out)
}

/// Mean number of sim steps between consecutive captured frames (1 when fewer than two).
fn capture_stride_steps(frames: &[CapturedEihFrame]) -> usize {
    match (frames.first(), frames.last()) {
        (Some(first), Some(last)) if frames.len() >= 2 => {
            let span = last.step_index.saturating_sub(first.step_index) as f64;
            ((span / (frames.len() - 1) as f64).round() as usize).max(1)
        }
        _ => 1,
    }
}

fn build_cached_run(
    cfg: ScenarioConfig,
    log: ExperimentLog,
    eih_frames: Vec<CapturedEihFrame>,
) -> anyhow::Result<CachedRun> {
    build_cached_run_with_report(cfg, log, eih_frames, None)
}

fn scene_shape_for_cfg(cfg: &ScenarioConfig) -> SceneShapeSpec {
    if let Some(custom) = cfg.custom_scene.clone() {
        custom
    } else if let Some(pr) = cfg.pose_reach.as_ref() {
        SceneShapeSpec::single(pr.part.shape())
    } else if cfg.fidelity == vg_core::FidelityTier::SyntheticImage {
        scene_shape_for_config(cfg)
    } else {
        SceneShapeSpec::single(PlanarShape::StraightEdge {
            half_length_mm: 95.0,
            half_width_mm: 24.0,
        })
    }
}

fn pack_link_frames<'a, I>(cell: &Workcell, dt: f64, joint_states: I) -> LinkFrames
where
    I: IntoIterator<Item = &'a [f64]>,
{
    let robot = cell.robot();
    let mut frames = Vec::with_capacity(robot.links().len() + 1);
    frames.push("world".to_owned());
    frames.extend(
        robot
            .links()
            .iter()
            .map(|link| format!("{UR5E_ROBOT_ID}/{link}")),
    );
    let samples = joint_states
        .into_iter()
        .map(|q| {
            let mut packed = Vec::with_capacity(frames.len() * LINK_POSE_STRIDE);
            packed.extend_from_slice(&[0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0]);
            for pose in cell.link_poses_world(q) {
                let t = pose.world_se3_link.translation.vector;
                let r = pose.world_se3_link.rotation.coords;
                packed.extend_from_slice(&[
                    t.x as f32, t.y as f32, t.z as f32, r.x as f32, r.y as f32, r.z as f32,
                    r.w as f32,
                ]);
            }
            packed
        })
        .collect();
    LinkFrames {
        robot_id: UR5E_ROBOT_ID.to_owned(),
        dt,
        frames,
        samples,
    }
}

fn display_joint_positions_for_cell(cell: &Workcell, cfg: &ScenarioConfig, q: &[f64]) -> Vec<f64> {
    let bias = &cfg.actuator.joint_bias_rad;
    if bias.iter().all(|b| *b == 0.0) {
        return q.to_vec();
    }
    let active = cell.robot().active_joints();
    q.iter()
        .enumerate()
        .map(|(i, &qi)| {
            let biased = qi + bias.get(i).copied().unwrap_or(0.0);
            match active.get(i) {
                Some(joint) => biased.clamp(joint.lower, joint.upper),
                None => biased,
            }
        })
        .collect()
}

fn scene_geometry_wires(
    cfg: &ScenarioConfig,
    scene_shape: &SceneShapeSpec,
    surface_3d: Option<&Surface3D>,
) -> (
    Vec<[f32; 2]>,
    Option<WorkpieceWire>,
    Option<SurfaceMeshWire>,
) {
    let true_contour_obj_mm = if surface_3d.is_some() {
        Vec::new()
    } else if let Some(pr) = cfg.pose_reach.as_ref() {
        pr.part
            .outline_mm()
            .into_iter()
            .map(|[x, y]| [x as f32, y as f32])
            .collect()
    } else {
        scene_shape
            .primary
            .sample_true_boundary_mm(120)
            .into_iter()
            .map(|[x, y]| [x as f32, y as f32])
            .collect()
    };

    let workpiece = if surface_3d.is_some() {
        None
    } else {
        let mut outlines = scene_shape
            .outlines_mm(0.5)
            .into_iter()
            .map(|(o, offset)| outline_wire(&o, offset));
        outlines.next().map(|primary| WorkpieceWire {
            primary,
            distractors: outlines.collect(),
        })
    };

    let surface_mesh = surface_3d.map(|surf| {
        let mesh = surf.sample_mesh(48, 65, surf.panel_half_width_m());
        let kind = match surf {
            Surface3D::TiltedPlaneSeam { .. } => "tilted_plane",
            Surface3D::CylindricalFilletSeam { .. } => "cylindrical_fillet",
            Surface3D::LapJointSeam { .. } => "lap_joint",
            Surface3D::FilletCornerSeam { .. } => "fillet_corner",
            Surface3D::CurvedVariableGapSeam { .. } => "curved_variable_gap",
        }
        .to_owned();
        SurfaceMeshWire {
            kind,
            positions: mesh.positions_local_m,
            normals: mesh.normals_local,
            indices: mesh.indices,
            seam_curve: mesh.seam_curve_local_m,
        }
    });

    (true_contour_obj_mm, workpiece, surface_mesh)
}

fn build_cached_run_with_report(
    cfg: ScenarioConfig,
    log: ExperimentLog,
    eih_frames: Vec<CapturedEihFrame>,
    pose_reach: Option<PoseReachReport>,
) -> anyhow::Result<CachedRun> {
    let cell = Workcell::new_with_calibration(
        &cfg.calibration_mismatch,
        &cfg.laser_mismatch,
        &cfg.stereo_mismatch,
    )?;
    let true_cal = cell.true_calibration().inner();
    let eih = &true_cal.eye_in_hand;
    let ext = &true_cal.external;
    let eih_cache = RayCache::build(&eih.params, eih.resolution)?;
    let ext_cache = RayCache::build(&ext.params, ext.resolution)?;
    let eih_stereo_caches = if matches!(
        cfg.stereo_rig,
        StereoRigMode::WristStereo | StereoRigMode::DualStereo
    ) {
        let rig = true_cal
            .stereo_eih
            .as_ref()
            .ok_or_else(|| anyhow::anyhow!("missing true stereo_eih rig"))?;
        Some((
            RayCache::build(&rig.left.params, rig.left.resolution)?,
            RayCache::build(&rig.right.params, rig.right.resolution)?,
        ))
    } else {
        None
    };
    let ext_stereo_caches = if matches!(
        cfg.stereo_rig,
        StereoRigMode::CeilingStereo | StereoRigMode::DualStereo
    ) {
        let rig = true_cal
            .stereo_ext
            .as_ref()
            .ok_or_else(|| anyhow::anyhow!("missing true stereo_ext rig"))?;
        Some((
            RayCache::build(&rig.left.params, rig.left.resolution)?,
            RayCache::build(&rig.right.params, rig.right.resolution)?,
        ))
    } else {
        None
    };
    let surface_3d = if cfg.id.is_e5_laser() {
        Some(surface_for_scenario(&cfg, cell.table_centre_world_m()))
    } else {
        None
    };
    let scene_shape = scene_shape_for_cfg(&cfg);
    let ext_overlay = if cfg.fidelity == vg_core::FidelityTier::SyntheticImage
        && !cfg.id.is_e5_laser()
        && cfg.pose_reach.is_none()
    {
        extract_external_overlay_for_run(&cfg).ok()
    } else {
        None
    };
    let capture_stride_steps = capture_stride_steps(&eih_frames);
    let events = cfg.scheduled_events();
    Ok(CachedRun {
        cfg,
        log,
        cell,
        eih_cache,
        ext_cache,
        eih_stereo_caches,
        ext_stereo_caches,
        scene_shape,
        ext_overlay,
        surface_3d,
        eih_frames,
        capture_stride_steps,
        events,
        pose_reach,
        frame_cache: Mutex::new(FrameCache::default()),
    })
}

/// Joint state the robot is drawn at for a logged step: the logged (encoder-side) joint
/// positions plus the scenario's hidden joint bias, clamped to the joint limits as the
/// actuator does. This is the true joint state except for per-step repeatability jitter,
/// which the log does not record.
fn display_joint_positions(cached: &CachedRun, q: &[f64]) -> Vec<f64> {
    display_joint_positions_for_cell(&cached.cell, &cached.cfg, q)
}

/// Bake the world pose of every link at every logged step (see [`LinkFrames`]).
fn bake_link_frames(cached: &CachedRun) -> LinkFrames {
    let qs: Vec<Vec<f64>> = cached
        .log
        .steps
        .iter()
        .map(|s| display_joint_positions(cached, &s.q))
        .collect();
    let dt = match cached.log.steps.as_slice() {
        [first, second, ..] if second.sim_time_s > first.sim_time_s => {
            second.sim_time_s - first.sim_time_s
        }
        _ => cached.cfg.dt_s,
    };
    pack_link_frames(&cached.cell, dt, qs.iter().map(Vec::as_slice))
}

fn to_run_response(run_id: String, cached: &CachedRun) -> Result<RunResponse, ApiError> {
    let link_indices: Vec<usize> = UR5E_CHAIN_LINKS
        .iter()
        .filter_map(|name| cached.cell.robot().link_index(name))
        .collect();

    let link_keyframes: Vec<Vec<[f32; 3]>> = cached
        .log
        .steps
        .iter()
        .map(|s| {
            let q = display_joint_positions(cached, &s.q);
            let poses = cached.cell.robot().link_poses(&q);
            link_indices
                .iter()
                .map(|&idx| {
                    let t = poses[idx].translation.vector;
                    [t.x as f32, t.y as f32, t.z as f32]
                })
                .collect()
        })
        .collect();

    let (true_contour_obj_mm, workpiece, surface_mesh) =
        scene_geometry_wires(&cached.cfg, &cached.scene_shape, cached.surface_3d.as_ref());

    let true_cal = cached.cell.true_calibration().inner();
    let eih_border_rays_z1 = border_rays_z1(
        &true_cal.eye_in_hand.params,
        true_cal.eye_in_hand.resolution,
    )?;
    let ext_border_rays_z1 =
        border_rays_z1(&true_cal.external.params, true_cal.external.resolution)?;

    let stereo_rig = stereo_rig_wire(&cached.cell, cached.cfg.stereo_rig);

    Ok(RunResponse {
        run_id,
        log: cached.log.clone(),
        table_centre_world_m: cached.cell.table_centre_world_m(),
        external_camera_pose: true_cal.external.parent_se3_camera,
        eih_border_rays_z1,
        ext_border_rays_z1,
        true_contour_obj_mm,
        link_keyframes,
        link_frames: bake_link_frames(cached),
        capture_stride_steps: cached.capture_stride_steps,
        events: cached.events.clone(),
        pose_reach: cached.pose_reach.clone(),
        workpiece,
        surface_mesh,
        cell: cell_wire(cached),
        stereo_rig,
    })
}

fn execute_and_cache(state: &AppState, cfg: ScenarioConfig) -> Result<RunResponse, ApiError> {
    // Passive sink: records the exact eye-in-hand images the tracker processes.
    let mut eih_frames: Vec<CapturedEihFrame> = Vec::new();
    let (log, report) = if cfg.pose_reach.is_some() {
        let outcome =
            run_pose_reach_with_sink(&cfg, Some(&mut eih_frames)).map_err(ApiError::internal)?;
        (outcome.log, Some(outcome.report))
    } else {
        let log = run_scenario_with_frame_sink(&cfg, Some(&mut eih_frames))
            .map_err(ApiError::internal)?;
        (log, None)
    };
    let cached = Arc::new(
        build_cached_run_with_report(cfg, log, eih_frames, report).map_err(ApiError::internal)?,
    );
    let run_id = state.alloc_run_id();
    state
        .runs
        .lock()
        .expect("runs lock")
        .insert(run_id.clone(), Arc::clone(&cached), false);
    to_run_response(run_id, &cached)
}

fn encode_gray_png_base64(img: &vision_metrology::Image<u8>) -> Result<String, ApiError> {
    let mut buf = Vec::with_capacity(img.width() * img.height() + 128);
    {
        let mut encoder = png::Encoder::new(&mut buf, img.width() as u32, img.height() as u32);
        encoder.set_color(png::ColorType::Grayscale);
        encoder.set_depth(png::BitDepth::Eight);
        let mut writer = encoder.write_header().map_err(ApiError::internal)?;
        writer
            .write_image_data(img.data())
            .map_err(ApiError::internal)?;
    }
    Ok(BASE64_STANDARD.encode(buf))
}

async fn health() -> Json<serde_json::Value> {
    Json(serde_json::json!({
        "status": "ok",
        "service": "vg-server",
        "version": env!("CARGO_PKG_VERSION"),
    }))
}

/// Query of `GET /api/scenarios`.
#[derive(Debug, Default, Deserialize)]
struct ScenarioListQuery {
    /// `regression` also lists the regression-set presets hidden from the Studio.
    include: Option<String>,
}

async fn scenarios(Query(q): Query<ScenarioListQuery>) -> Json<Vec<ScenarioDescriptor>> {
    let with_regression = q.include.as_deref() == Some("regression");
    Json(
        list_scenarios()
            .into_iter()
            .filter(|d| with_regression || d.category == ScenarioCategory::Showcase)
            .collect(),
    )
}

async fn scenario_config_handler(
    Path(slug): Path<String>,
) -> Result<Json<ScenarioConfig>, ApiError> {
    let id = ScenarioId::from_slug(&slug)
        .ok_or_else(|| ApiError::not_found(format!("unknown scenario `{slug}`")))?;
    let cfg = editable_preset(id).map_err(ApiError::internal)?;
    Ok(Json(cfg))
}

async fn run_handler(
    State(state): State<AppState>,
    Json(req): Json<RunRequest>,
) -> Result<Json<RunResponse>, ApiError> {
    let cfg = build_config_from_request(&req)?;
    let resp = tokio::task::spawn_blocking(move || execute_and_cache(&state, cfg))
        .await
        .map_err(ApiError::internal)??;
    Ok(Json(resp))
}

async fn run_config_handler(
    State(state): State<AppState>,
    Json(req): Json<ConfigPayloadRequest>,
) -> Result<Json<RunResponse>, ApiError> {
    req.config.validate().map_err(ApiError::validation)?;
    let cfg = req.config;
    let resp = tokio::task::spawn_blocking(move || execute_and_cache(&state, cfg))
        .await
        .map_err(ApiError::internal)??;
    Ok(Json(resp))
}

fn build_preview_scene(cfg: &ScenarioConfig) -> Result<PreviewSceneResponse, ApiError> {
    let cell = Workcell::new_with_calibration(
        &cfg.calibration_mismatch,
        &cfg.laser_mismatch,
        &cfg.stereo_mismatch,
    )
    .map_err(ApiError::internal)?;
    let stereo_rig = stereo_rig_wire(&cell, cfg.stereo_rig);
    let true_cal = cell.true_calibration().inner();
    let scene_shape = scene_shape_for_cfg(cfg);
    let initial = resolve_initial_scene(&cell, cfg);

    let q_disp = display_joint_positions_for_cell(&cell, cfg, &initial.q0);
    let poses = cell.resolve_true_poses(&q_disp);
    let link_frames = pack_link_frames(&cell, cfg.dt_s, std::iter::once(q_disp.as_slice()));
    let (true_contour_obj_mm, workpiece, surface_mesh) =
        scene_geometry_wires(cfg, &scene_shape, initial.surface_3d.as_ref());
    let eih_border_rays_z1 = border_rays_z1(
        &true_cal.eye_in_hand.params,
        true_cal.eye_in_hand.resolution,
    )?;
    let ext_border_rays_z1 =
        border_rays_z1(&true_cal.external.params, true_cal.external.resolution)?;

    let mut eih_png_base64 = None;
    let mut ext_png_base64 = None;
    if cfg.fidelity == vg_core::FidelityTier::SyntheticImage || cfg.id.is_e5_laser() {
        let mut frame_rng = DeterministicRng::new(cfg.seed);
        if let Some(ref surf) = initial.surface_3d {
            let origin = surf.origin_world_m();
            let world_se3_origin = Isometry3::translation(origin[0], origin[1], origin[2]);
            let delta_inv = (initial.world_se3_object * world_se3_origin.inverse()).inverse();
            let noise_dn = cfg.render.noise_std_dn.min(3.5);
            let eih_img = render_laser_stripe_image_with_hazards(
                surf,
                &(delta_inv * poses.world_se3_cam_eih),
                &true_cal.eye_in_hand,
                &true_cal.laser_plane,
                noise_dn,
                &cfg.laser.hazards,
                &mut frame_rng,
            );
            let ext_img = render_surface_overhead_image(
                surf,
                &(delta_inv * true_cal.external.parent_se3_camera),
                &true_cal.external,
                Some(&(delta_inv * poses.world_se3_cam_eih)),
                Some(&true_cal.laser_plane),
                noise_dn,
                &mut frame_rng,
            );
            eih_png_base64 = Some(encode_gray_png_base64(&eih_img)?);
            ext_png_base64 = Some(encode_gray_png_base64(&ext_img)?);
        } else {
            let eih_cache = RayCache::build(
                &true_cal.eye_in_hand.params,
                true_cal.eye_in_hand.resolution,
            )
            .map_err(ApiError::internal)?;
            let ext_cache =
                RayCache::build(&true_cal.external.params, true_cal.external.resolution)
                    .map_err(ApiError::internal)?;
            let arm_capsules = if cfg.render.shading == Shading::Photometric
                && cfg.render.photometric.enable_arm_occlusion
            {
                build_ur5e_arm_capsules(&cell.link_poses_world(&q_disp))
            } else {
                Vec::new()
            };
            let eih_img = render_planar_image_with_occluders(
                &eih_cache,
                cell.render_context(),
                &poses.world_se3_cam_eih,
                &initial.world_se3_object,
                &scene_shape,
                &cfg.render,
                [0.0; 3],
                0.0,
                &arm_capsules,
                &mut frame_rng,
            );
            let ext_render = vg_eval::external_render_config(cfg);
            let ext_capsules = if ext_render.shading == Shading::Photometric
                && ext_render.photometric.enable_arm_occlusion
            {
                arm_capsules.as_slice()
            } else {
                &[]
            };
            let ext_img = render_planar_image_with_occluders(
                &ext_cache,
                cell.render_context(),
                &true_cal.external.parent_se3_camera,
                &initial.world_se3_object,
                &scene_shape,
                &ext_render,
                [0.0; 3],
                0.0,
                ext_capsules,
                &mut frame_rng,
            );
            eih_png_base64 = Some(encode_gray_png_base64(&eih_img)?);
            ext_png_base64 = Some(encode_gray_png_base64(&ext_img)?);
        }
    }

    Ok(PreviewSceneResponse {
        table_centre_world_m: cell.table_centre_world_m(),
        external_camera_pose: true_cal.external.parent_se3_camera,
        eih_border_rays_z1,
        ext_border_rays_z1,
        link_frames,
        true_world_se3_object: initial.world_se3_object,
        true_world_se3_tcp: poses.world_se3_tcp,
        true_world_se3_cam: poses.world_se3_cam_eih,
        true_contour_obj_mm,
        workpiece,
        surface_mesh,
        cell: cell_wire_from_cell(&cell, cfg),
        eih_png_base64,
        ext_png_base64,
        image_width: true_cal.eye_in_hand.resolution[0],
        image_height: true_cal.eye_in_hand.resolution[1],
        ik_warning: initial.ik_warning,
        stereo_rig,
    })
}

async fn preview_scene_handler(
    Json(req): Json<ConfigPayloadRequest>,
) -> Result<Json<PreviewSceneResponse>, ApiError> {
    req.config.validate().map_err(ApiError::validation)?;
    let cfg = req.config;
    let resp = tokio::task::spawn_blocking(move || build_preview_scene(&cfg))
        .await
        .map_err(ApiError::internal)??;
    Ok(Json(resp))
}

async fn compare_handler(
    State(state): State<AppState>,
    Json(req): Json<CompareRequest>,
) -> Result<Json<CompareResponse>, ApiError> {
    let (base_cfg, cand_cfg) = match req.preset.as_deref() {
        Some("e4_feedback_vs_open") => (
            ScenarioConfig::preset(ScenarioId::E4OpenLoopBaseline),
            ScenarioConfig::preset(ScenarioId::E4EyeInHandContourFollow),
        ),
        Some("e0_pbvs_vs_ibvs") => (
            ScenarioConfig::preset(ScenarioId::E0IbvsConverge),
            ScenarioConfig::preset(ScenarioId::E0PbvsConverge),
        ),
        Some("e0_calib_mismatch") => (
            ScenarioConfig::preset(ScenarioId::E0CalibrationMismatch),
            ScenarioConfig {
                calibration_mismatch: CalibrationMismatch::default(),
                ..ScenarioConfig::preset(ScenarioId::E0CalibrationMismatch)
            },
        ),
        Some("e3_ekf_vs_no_ekf") => {
            let mut base = ScenarioConfig::preset(ScenarioId::E3DynamicConstantVelocity);
            base.contour.use_delay_filter = false;
            (
                base,
                ScenarioConfig::preset(ScenarioId::E3DynamicConstantVelocity),
            )
        }
        Some("e2_coarse_vs_hybrid") => {
            let mut base = ScenarioConfig::preset(ScenarioId::E2HybridTexturedAblation);
            base.external_prior_mode = ExternalPriorMode::CoarseMaskOnly;
            (
                base,
                ScenarioConfig::preset(ScenarioId::E2HybridTexturedAblation),
            )
        }
        Some("e5_nominal_vs_calib_mismatch") => (
            ScenarioConfig::preset(ScenarioId::E5LaserCalibMismatch),
            ScenarioConfig::preset(ScenarioId::E5TiltedPlaneLaser),
        ),
        Some("contour_bound_mpc") => {
            let mut base = ScenarioConfig::preset(ScenarioId::E4EyeInHandContourFollow);
            base.object_motion = ObjectMotion::Static;
            base.contour.nominal_speed_m_s = 0.065;
            let mut cand = base.clone();
            cand.contour.bound_mpc.enabled = true;
            (base, cand)
        }
        Some("stereo_vs_mono_pose_reach") => {
            let mut base = ScenarioConfig::preset(ScenarioId::G1PoseReachNominal);
            base.part_elevation_mm = 60.0;
            base.part_tilt_deg = [6.0, -4.0];
            if let Some(pr) = base.pose_reach.as_mut() {
                pr.law = GuidanceLawKind::Pbvs;
            }
            let mut cand = base.clone();
            cand.stereo_rig = StereoRigMode::WristStereo;
            (base, cand)
        }
        Some("stereo_vs_mono_glare") => {
            let base = ScenarioConfig::preset(ScenarioId::E4SpecularGlare);
            let mut cand = base.clone();
            cand.stereo_rig = StereoRigMode::WristStereo;
            (base, cand)
        }
        Some("photometric_polarization") => (
            ScenarioConfig::preset(ScenarioId::E4PhotometricMetallicGlare),
            ScenarioConfig::preset(ScenarioId::E4PhotometricCrossPolarized),
        ),
        _ => {
            let b = req
                .baseline
                .as_ref()
                .ok_or_else(|| ApiError::bad_request("missing baseline config or preset"))?;
            let c = req
                .candidate
                .as_ref()
                .ok_or_else(|| ApiError::bad_request("missing candidate config or preset"))?;
            (build_config_from_request(b)?, build_config_from_request(c)?)
        }
    };

    let resp = tokio::task::spawn_blocking(move || -> Result<CompareResponse, ApiError> {
        let baseline = execute_and_cache(&state, base_cfg)?;
        let candidate = execute_and_cache(&state, cand_cfg)?;
        let comparison = compare_logs(&baseline.log, &candidate.log);
        Ok(CompareResponse {
            baseline,
            candidate,
            comparison,
        })
    })
    .await
    .map_err(ApiError::internal)??;
    Ok(Json(resp))
}

async fn pose_reach_compare_handler(
    State(state): State<AppState>,
    Json(req): Json<PoseReachCompareRequest>,
) -> Result<Json<PoseReachCompareResponse>, ApiError> {
    let base_cfg = build_config_from_request(&req.run)?;
    let Some(spec) = base_cfg.pose_reach.as_ref() else {
        return Err(ApiError::bad_request(format!(
            "`{}` is not a pose-reach (g1_*) scenario",
            req.run.scenario
        )));
    };
    let tolerance = spec.tolerance;
    let laws = req.laws.clone();
    let distinct = laws.iter().enumerate().all(|(i, l)| !laws[..i].contains(l));
    if !(2..=4).contains(&laws.len()) || !distinct {
        return Err(ApiError::bad_request(
            "`laws` must list 2 to 4 distinct guidance laws",
        ));
    }

    let resp =
        tokio::task::spawn_blocking(move || -> Result<PoseReachCompareResponse, ApiError> {
            let start = std::time::Instant::now();
            let mut rows = Vec::with_capacity(laws.len());
            let mut runs = Vec::with_capacity(laws.len());
            for law in laws {
                let mut cfg = base_cfg.clone();
                if let Some(pr) = cfg.pose_reach.as_mut() {
                    pr.law = law;
                }
                let run = execute_and_cache(&state, cfg)?;
                let report = run
                    .pose_reach
                    .as_ref()
                    .ok_or_else(|| ApiError::internal("pose-reach run produced no report"))?;
                rows.push(PoseReachCompareRow {
                    law,
                    law_label: report.law_label.clone(),
                    estimator_applied: report.estimator_applied,
                    run_id: run.run_id.clone(),
                    metrics: report.metrics.clone(),
                });
                runs.push(run);
            }
            Ok(PoseReachCompareResponse {
                scenario: base_cfg.id.slug().to_owned(),
                seed: base_cfg.seed,
                tolerance,
                rows,
                runs,
                wall_time_ms: start.elapsed().as_secs_f64() * 1000.0,
            })
        })
        .await
        .map_err(ApiError::internal)??;
    Ok(Json(resp))
}

async fn pose_reach_monte_carlo_handler(
    Json(req): Json<PoseReachMonteCarloRequest>,
) -> Result<Json<MonteCarloReport>, ApiError> {
    let cfg = build_config_from_request(&req.run)?;
    if cfg.pose_reach.is_none() {
        return Err(ApiError::bad_request(format!(
            "`{}` is not a pose-reach (g1_*) scenario",
            req.run.scenario
        )));
    }
    let max_trials = if cfg.fidelity == vg_core::FidelityTier::SyntheticImage {
        MAX_MC_TRIALS_TIER_B
    } else {
        MAX_MC_TRIALS_TIER_A
    };
    if req.trials == 0 || req.trials > max_trials {
        return Err(ApiError::bad_request(format!(
            "`trials` must be between 1 and {max_trials} for a tier {} scenario",
            cfg.fidelity.code()
        )));
    }
    let laws = req
        .laws
        .clone()
        .unwrap_or_else(|| GuidanceLawKind::ALL.to_vec());
    let mut variants: Vec<LawVariant> = Vec::new();
    for law in laws {
        let mut push = |use_estimator: bool| {
            let v = LawVariant { law, use_estimator };
            if !variants.contains(&v) {
                variants.push(v);
            }
        };
        if !law.supports_estimator() {
            push(false);
            continue;
        }
        match req.estimator {
            EstimatorMode::Off => push(false),
            EstimatorMode::On => push(true),
            EstimatorMode::Both => {
                push(false);
                push(true);
            }
        }
    }
    if variants.is_empty() {
        return Err(ApiError::bad_request("`laws` must not be empty"));
    }
    let base_seed = req.base_seed.unwrap_or(1000);
    let trials = req.trials;
    // CPU-bound batch: keep it off the async workers.
    let report = tokio::task::spawn_blocking(move || {
        run_pose_reach_monte_carlo(&cfg, &variants, trials, base_seed)
    })
    .await
    .map_err(ApiError::internal)?
    .map_err(ApiError::internal)?;
    Ok(Json(report))
}

async fn sweep_handler(Json(req): Json<SweepRequest>) -> Result<Json<Vec<SweepPoint>>, ApiError> {
    let id = ScenarioId::from_slug(&req.scenario)
        .ok_or_else(|| ApiError::bad_request(format!("unknown scenario `{}`", req.scenario)))?;
    let mut cfg = ScenarioConfig::preset(id);
    if let Some(seed) = req.seed {
        cfg.seed = seed;
    }
    let delays = if req.delays_ms.is_empty() {
        vec![0.0, 20.0, 40.0, 80.0, 120.0]
    } else {
        req.delays_ms
    };
    let points = run_sweep(&cfg, &delays).map_err(ApiError::internal)?;
    Ok(Json(points))
}

/// Render and PNG-encode the image for `step_index` from the logged true poses.
fn re_render_frame(
    cached: &CachedRun,
    step_index: usize,
    camera: FrameCamera,
) -> Result<EncodedFrame, ApiError> {
    let step = cached
        .log
        .steps
        .get(step_index)
        .ok_or_else(|| ApiError::not_found(format!("step {step_index} out of range")))?;
    let true_cal = cached.cell.true_calibration().inner();
    let eih_inv = true_cal.eye_in_hand.parent_se3_camera.inverse();
    let (cache, cam_pose, eye_cal) = match camera {
        FrameCamera::Eih => (
            &cached.eih_cache,
            step.true_world_se3_cam,
            &true_cal.eye_in_hand,
        ),
        FrameCamera::Ext => (
            &cached.ext_cache,
            true_cal.external.parent_se3_camera,
            &true_cal.external,
        ),
        FrameCamera::EihLeft | FrameCamera::EihRight => {
            let rig = true_cal
                .stereo_eih
                .as_ref()
                .ok_or_else(|| ApiError::bad_request("wrist stereo rig unavailable"))?;
            let caches = cached.eih_stereo_caches.as_ref().ok_or_else(|| {
                ApiError::bad_request("wrist stereo rig is not active for this run")
            })?;
            let (cache, eye) = if camera == FrameCamera::EihLeft {
                (&caches.0, &rig.left)
            } else {
                (&caches.1, &rig.right)
            };
            (
                cache,
                step.true_world_se3_cam * eih_inv * eye.parent_se3_camera,
                eye,
            )
        }
        FrameCamera::ExtLeft | FrameCamera::ExtRight => {
            let rig = true_cal
                .stereo_ext
                .as_ref()
                .ok_or_else(|| ApiError::bad_request("ceiling stereo rig unavailable"))?;
            let caches = cached.ext_stereo_caches.as_ref().ok_or_else(|| {
                ApiError::bad_request("ceiling stereo rig is not active for this run")
            })?;
            let (cache, eye) = if camera == FrameCamera::ExtLeft {
                (&caches.0, &rig.left)
            } else {
                (&caches.1, &rig.right)
            };
            (cache, eye.parent_se3_camera, eye)
        }
    };
    let res = eye_cal.resolution;
    let is_ext = camera.is_ext_family();

    let occluded = !is_ext
        && cached
            .cfg
            .render_occlusion_window
            .is_some_and(|(s, e)| step.sim_time_s >= s && step.sim_time_s <= e);
    // The external view shows the image external acquisition saw; the eye-in-hand view the
    // scenario's camera settings.
    let base_cfg = if is_ext {
        vg_eval::external_render_config(&cached.cfg)
    } else {
        cached.cfg.render.clone()
    };
    let render_cfg = RenderConfig {
        occlusion_rect_px: if occluded {
            Some([0, 0, res[0], res[1]])
        } else {
            base_cfg.occlusion_rect_px
        },
        ..base_cfg
    };

    let mut frame_rng =
        DeterministicRng::new(cached.cfg.seed ^ ((step_index as u64).wrapping_mul(0x9E37_79B9)));
    let img = if let Some(ref surf) = cached.surface_3d {
        let origin = surf.origin_world_m();
        let world_se3_origin = Isometry3::translation(origin[0], origin[1], origin[2]);
        let world_se3_delta = step.true_world_se3_object * world_se3_origin.inverse();
        let delta_inv = world_se3_delta.inverse();
        let noise_dn = cached.cfg.render.noise_std_dn.min(3.5);
        if camera == FrameCamera::Ext {
            render_surface_overhead_image(
                surf,
                &(delta_inv * cam_pose),
                eye_cal,
                Some(&(delta_inv * step.true_world_se3_cam)),
                Some(&true_cal.laser_plane),
                noise_dn,
                &mut frame_rng,
            )
        } else if matches!(
            camera,
            FrameCamera::ExtLeft
                | FrameCamera::ExtRight
                | FrameCamera::EihLeft
                | FrameCamera::EihRight
        ) && !occluded
        {
            render_surface_stereo_view(
                surf,
                &(delta_inv * cam_pose),
                eye_cal,
                noise_dn,
                &mut frame_rng,
            )
        } else if occluded {
            let w = res[0] as usize;
            let h = res[1] as usize;
            let mut data = vec![20u8; w * h];
            if noise_dn > 0.0 {
                for px in &mut data {
                    *px = (20.0 + frame_rng.normal(0.0, noise_dn))
                        .round()
                        .clamp(0.0, 255.0) as u8;
                }
            }
            vision_metrology::Image::from_vec(w, h, data).expect("valid occluded image dims")
        } else {
            render_laser_stripe_image_with_hazards(
                surf,
                &(delta_inv * cam_pose),
                eye_cal,
                &true_cal.laser_plane,
                noise_dn,
                &cached.cfg.laser.hazards,
                &mut frame_rng,
            )
        }
    } else {
        let arm_capsules = if render_cfg.shading == Shading::Photometric
            && render_cfg.photometric.enable_arm_occlusion
            && !step.q.is_empty()
        {
            build_ur5e_arm_capsules(&cached.cell.link_poses_world(&step.q))
        } else {
            Vec::new()
        };
        render_planar_image_with_occluders(
            cache,
            cached.cell.render_context(),
            &cam_pose,
            &step.true_world_se3_object,
            &cached.scene_shape,
            &render_cfg,
            [0.0; 3],
            0.0,
            &arm_capsules,
            &mut frame_rng,
        )
    };
    Ok(EncodedFrame {
        step_index,
        sim_time_s: step.sim_time_s,
        source: FrameSource::ReRender,
        width: img.width() as u32,
        height: img.height() as u32,
        png_base64: encode_gray_png_base64(&img)?,
    })
}

/// Resolve the encoded image for a frame request, using the per-run cache.
///
/// Eye-in-hand requests (and left wrist eye under active wrist stereo) use the tracker's
/// captured input when the run recorded one; everything else is re-rendered.
fn encoded_frame_for(
    cached: &CachedRun,
    step_index: usize,
    camera: FrameCamera,
    allow_snap: bool,
) -> Result<Arc<EncodedFrame>, ApiError> {
    let uses_captured_eih = camera == FrameCamera::Eih
        || (camera == FrameCamera::EihLeft
            && matches!(
                cached.cfg.stereo_rig,
                StereoRigMode::WristStereo | StereoRigMode::DualStereo
            ));
    let captured = if uses_captured_eih && !cached.eih_frames.is_empty() {
        if allow_snap {
            let n_before = cached
                .eih_frames
                .partition_point(|f| f.step_index <= step_index);
            n_before.checked_sub(1).map(|i| &cached.eih_frames[i])
        } else {
            cached
                .eih_frames
                .binary_search_by_key(&step_index, |f| f.step_index)
                .ok()
                .map(|i| &cached.eih_frames[i])
        }
    } else {
        None
    };
    let key: FrameKey = match captured {
        Some(frame) => (frame.step_index, camera, FrameSource::TrackerInput),
        None => (step_index, camera, FrameSource::ReRender),
    };
    if let Some(hit) = cached
        .frame_cache
        .lock()
        .expect("frame cache lock")
        .get(&key)
    {
        return Ok(hit);
    }
    let encoded = Arc::new(match captured {
        Some(frame) => EncodedFrame {
            step_index: frame.step_index,
            sim_time_s: frame.sim_time_s,
            source: FrameSource::TrackerInput,
            width: frame.image.width() as u32,
            height: frame.image.height() as u32,
            png_base64: encode_gray_png_base64(&frame.image)?,
        },
        None => re_render_frame(cached, step_index, camera)?,
    });
    cached
        .frame_cache
        .lock()
        .expect("frame cache lock")
        .insert(key, Arc::clone(&encoded));
    Ok(encoded)
}

fn overlay_for_step(
    cached: &CachedRun,
    step_index: usize,
    width: u32,
    height: u32,
    is_ext: bool,
) -> OverlaySnapshot2D {
    let empty_overlay = || OverlaySnapshot2D {
        width,
        height,
        polylines: Vec::new(),
        points: Vec::new(),
    };
    if !is_ext {
        cached.log.steps[..=step_index]
            .iter()
            .rev()
            .find_map(|s| s.overlay.clone())
            .unwrap_or_else(empty_overlay)
    } else {
        cached
            .ext_overlay
            .clone()
            .or_else(|| cached.log.steps.first().and_then(|s| s.overlay.clone()))
            .unwrap_or_else(empty_overlay)
    }
}

fn build_frame_response(
    cached: &CachedRun,
    run_id: String,
    step_index: usize,
    requested_step_index: usize,
    camera: FrameCamera,
    allow_snap: bool,
) -> Result<FrameResponse, ApiError> {
    if step_index >= cached.log.steps.len() {
        return Err(ApiError::not_found(format!(
            "step {step_index} out of range"
        )));
    }
    let frame = encoded_frame_for(cached, step_index, camera, allow_snap)?;
    let overlay = overlay_for_step(
        cached,
        step_index,
        frame.width,
        frame.height,
        camera.is_ext_family(),
    );

    Ok(FrameResponse {
        run_id,
        step_index: frame.step_index,
        requested_step_index,
        sim_time_s: frame.sim_time_s,
        source: frame.source,
        camera: camera.slug().to_owned(),
        width: frame.width,
        height: frame.height,
        png_base64: frame.png_base64.clone(),
        overlay,
    })
}

fn build_stereo_frame_response(
    cached: &CachedRun,
    run_id: String,
    requested_step_index: usize,
    rig: &str,
) -> Result<StereoFrameResponse, ApiError> {
    if requested_step_index >= cached.log.steps.len() {
        return Err(ApiError::not_found(format!(
            "step {requested_step_index} out of range"
        )));
    }
    let (left_cam, right_cam, baseline_mm, sync_step) = match rig {
        "eih" => {
            let sync_step = if !cached.eih_frames.is_empty() {
                let n_before = cached
                    .eih_frames
                    .partition_point(|f| f.step_index <= requested_step_index);
                n_before
                    .checked_sub(1)
                    .map_or(requested_step_index, |i| cached.eih_frames[i].step_index)
            } else {
                requested_step_index
            };
            let baseline = stereo_rig_wire(&cached.cell, cached.cfg.stereo_rig).eih_baseline_mm;
            (
                FrameCamera::EihLeft,
                FrameCamera::EihRight,
                baseline,
                sync_step,
            )
        }
        "ext" => {
            let baseline = stereo_rig_wire(&cached.cell, cached.cfg.stereo_rig).ext_baseline_mm;
            (
                FrameCamera::ExtLeft,
                FrameCamera::ExtRight,
                baseline,
                requested_step_index,
            )
        }
        other => {
            return Err(ApiError::bad_request(format!(
                "unknown stereo rig `{other}` (expected eih or ext)"
            )));
        }
    };

    let left = build_frame_response(
        cached,
        run_id.clone(),
        sync_step,
        requested_step_index,
        left_cam,
        false,
    )?;
    let right = build_frame_response(
        cached,
        run_id.clone(),
        sync_step,
        requested_step_index,
        right_cam,
        false,
    )?;
    Ok(StereoFrameResponse {
        run_id,
        step_index: left.step_index,
        requested_step_index,
        sim_time_s: left.sim_time_s,
        rig: rig.to_owned(),
        baseline_mm,
        left,
        right,
    })
}

async fn frame_handler(
    State(state): State<AppState>,
    Path((run_id, step_index)): Path<(String, usize)>,
    Query(query): Query<FrameQuery>,
) -> Result<Json<FrameResponse>, ApiError> {
    let cached = state
        .runs
        .lock()
        .expect("runs lock")
        .get(&run_id)
        .ok_or_else(|| ApiError::not_found(format!("unknown run_id `{run_id}`")))?;
    let camera = FrameCamera::parse(query.camera.as_deref())?;

    // Rendering and PNG encoding are CPU-bound: keep them off the async workers.
    let resp = tokio::task::spawn_blocking(move || {
        build_frame_response(&cached, run_id, step_index, step_index, camera, true)
    })
    .await
    .map_err(ApiError::internal)??;
    Ok(Json(resp))
}

async fn stereo_frame_handler(
    State(state): State<AppState>,
    Path((run_id, step_index)): Path<(String, usize)>,
    Query(query): Query<StereoFrameQuery>,
) -> Result<Json<StereoFrameResponse>, ApiError> {
    let cached = state
        .runs
        .lock()
        .expect("runs lock")
        .get(&run_id)
        .ok_or_else(|| ApiError::not_found(format!("unknown run_id `{run_id}`")))?;
    let rig = query.rig.unwrap_or_else(|| "eih".to_owned());

    let resp = tokio::task::spawn_blocking(move || {
        build_stereo_frame_response(&cached, run_id, step_index, &rig)
    })
    .await
    .map_err(ApiError::internal)??;
    Ok(Json(resp))
}

async fn mapmaker_handler(
    State(state): State<AppState>,
    Path(run_id): Path<String>,
) -> Result<Json<MapMakerReport>, ApiError> {
    let cached = state
        .runs
        .lock()
        .expect("runs lock")
        .get(&run_id)
        .ok_or_else(|| ApiError::not_found(format!("unknown run_id `{run_id}`")))?;
    let report = build_mapmaker_report(&cached.log);
    Ok(Json(report))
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

/// Response of `GET /api/robot`: what a viewer needs to draw the robot from link meshes.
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
    /// Command that provisions missing meshes (relative to the repository root).
    pub setup_command: String,
    /// The manifest's `license` block (SPDX ids and evidence).
    pub license: serde_json::Value,
    /// The manifest's `source` block (upstream repository and pinned revision).
    pub source: serde_json::Value,
}

/// `(link, manifest-relative mesh path)` of every visual in the bundled manifest.
fn manifest_visuals(manifest: &serde_json::Value) -> Vec<(String, String)> {
    manifest["visuals"]
        .as_array()
        .map(|visuals| {
            visuals
                .iter()
                .filter_map(|v| {
                    Some((
                        v["link"].as_str()?.to_owned(),
                        v["mesh"].as_str()?.to_owned(),
                    ))
                })
                .collect()
        })
        .unwrap_or_default()
}

fn robot_manifest() -> Result<serde_json::Value, ApiError> {
    serde_json::from_str(UR5E_MANIFEST_JSON).map_err(ApiError::internal)
}

async fn robot_info_handler(State(state): State<AppState>) -> Result<Response, ApiError> {
    let manifest = robot_manifest()?;
    let robot_dir = state.robot_assets_dir.join(UR5E_ROBOT_ID);
    let mut visuals = Vec::new();
    for (link, mesh) in manifest_visuals(&manifest) {
        let bytes = tokio::fs::metadata(robot_dir.join(&mesh))
            .await
            .ok()
            .filter(std::fs::Metadata::is_file)
            .map_or(0, |m| m.len());
        visuals.push(RobotVisualInfo {
            link,
            mesh,
            available: bytes > 0,
            bytes,
        });
    }
    let text = |key: &str| manifest[key].as_str().unwrap_or_default().to_owned();
    let info = RobotInfo {
        id: UR5E_ROBOT_ID.to_owned(),
        name: text("name"),
        base_link: text("base_link"),
        tcp_link: text("tcp_link"),
        assets_url: ROBOT_ASSETS_URL.to_owned(),
        meshes_available: !visuals.is_empty() && visuals.iter().all(|v| v.available),
        visuals,
        setup_command: ROBOT_MESH_SETUP_COMMAND.to_owned(),
        license: manifest["license"].clone(),
        source: manifest["source"].clone(),
    };
    // Availability changes when the meshes are provisioned: never cache it.
    Ok(([(header::CACHE_CONTROL, "no-store")], Json(info)).into_response())
}

/// Serve one manifest-relative robot file. Only `robot.json`, `LICENSE` and the meshes
/// named by the manifest's `visuals` are served: the request path is matched against that
/// list and never used to build a filesystem path, so it cannot escape the assets directory.
async fn robot_asset_handler(
    State(state): State<AppState>,
    Path(path): Path<String>,
    headers: HeaderMap,
) -> Result<Response, ApiError> {
    if path == "robot.json" {
        return Ok((
            [
                (header::CONTENT_TYPE, "application/json"),
                (header::CACHE_CONTROL, "no-cache"),
            ],
            UR5E_MANIFEST_JSON,
        )
            .into_response());
    }
    let manifest = robot_manifest()?;
    let (relative, content_type) = if path == "LICENSE" {
        ("LICENSE".to_owned(), "text/plain; charset=utf-8")
    } else if let Some((_, mesh)) = manifest_visuals(&manifest)
        .into_iter()
        .find(|(_, mesh)| *mesh == path)
    {
        (mesh, "model/gltf-binary")
    } else {
        return Err(ApiError::not_found(format!("no robot asset `{path}`")));
    };

    let file = state.robot_assets_dir.join(UR5E_ROBOT_ID).join(&relative);
    let missing = || {
        ApiError::not_found(format!(
            "robot asset `{relative}` is not on this server; run `{ROBOT_MESH_SETUP_COMMAND}`"
        ))
    };
    let meta = tokio::fs::metadata(&file).await.map_err(|_| missing())?;
    if !meta.is_file() {
        return Err(missing());
    }
    let modified_s = meta
        .modified()
        .ok()
        .and_then(|t| t.duration_since(std::time::UNIX_EPOCH).ok())
        .map_or(0, |d| d.as_secs());
    let etag = format!("\"{:x}-{:x}\"", meta.len(), modified_s);
    let etag_value = HeaderValue::from_str(&etag).map_err(ApiError::internal)?;
    // Stored by the browser, revalidated by ETag: a rebuilt mesh is picked up at once and
    // an unchanged one costs a 304 instead of megabytes.
    let caching = [
        (header::CACHE_CONTROL, HeaderValue::from_static("no-cache")),
        (header::ETAG, etag_value),
    ];
    let unchanged = headers
        .get(header::IF_NONE_MATCH)
        .and_then(|v| v.to_str().ok())
        .is_some_and(|v| v.split(',').any(|tag| tag.trim() == etag));
    if unchanged {
        return Ok((StatusCode::NOT_MODIFIED, caching).into_response());
    }
    let bytes = tokio::fs::read(&file).await.map_err(|_| missing())?;
    Ok((
        [(header::CONTENT_TYPE, HeaderValue::from_static(content_type))],
        caching,
        bytes,
    )
        .into_response())
}

/// Wire payload for `GET /api/learned/studies/{study}/scenes/{scene_id}`.
#[derive(Clone, Debug, Serialize)]
struct L1SceneInspectionWire {
    #[serde(flatten)]
    inspection: L1SceneInspection,
    png_base64: String,
}

#[derive(Clone, Debug, Deserialize)]
struct LiveProposeRequest {
    study: String,
    scene_id: String,
    backend: String,
    device: Option<String>,
    label: Option<String>,
    click_px: Option<[f32; 2]>,
}

#[derive(Clone, Debug, Serialize)]
struct LiveProposeResponse {
    proposal: PriorProposal,
    inspection: L1MethodInspection,
}

#[derive(Clone, Debug, Deserialize)]
struct RunLearnedGuidanceRequest {
    study: String,
    scene_id: String,
    method: Option<String>,
    proposal: Option<PriorProposal>,
}

fn learned_study_spec(
    study: &str,
) -> Result<(&'static str, &'static str, L1StudyOptions), ApiError> {
    match study {
        "l1_clutter_lit" => Ok((
            "l1_clutter_lit",
            "L1 Lit + Overlap (Shading::Lit, 65 scenes)",
            L1StudyOptions {
                shading: Shading::Lit,
                include_q1a: true,
                include_overlap: true,
            },
        )),
        "l1_clutter" => Ok((
            "l1_clutter",
            "L1 Flat Baseline (Shading::Flat, 49 scenes)",
            L1StudyOptions {
                shading: Shading::Flat,
                include_q1a: true,
                include_overlap: false,
            },
        )),
        other => Err(ApiError::not_found(format!(
            "unknown learned study `{other}`"
        ))),
    }
}

async fn ml_status_handler(State(state): State<AppState>) -> Json<ml_bridge::MlSidecarStatus> {
    Json(ml_bridge::probe_ml_health(&state.ml_url).await)
}

async fn learned_studies_handler(
    State(state): State<AppState>,
) -> Result<Json<Vec<L1StudyCatalog>>, ApiError> {
    let base_dir = state.learned_priors_dir.clone();
    let catalogs = tokio::task::spawn_blocking(move || -> Result<Vec<L1StudyCatalog>, ApiError> {
        let mut out = Vec::new();
        for slug in ["l1_clutter_lit", "l1_clutter"] {
            let dir = base_dir.join(slug);
            if dir.join("manifest.json").is_file() {
                let (id, label, opts) = learned_study_spec(slug)?;
                out.push(l1_study_catalog(id, label, &dir, opts).map_err(ApiError::internal)?);
            }
        }
        Ok(out)
    })
    .await
    .map_err(ApiError::internal)??;
    Ok(Json(catalogs))
}

async fn learned_scene_handler(
    State(state): State<AppState>,
    Path((study, scene_id)): Path<(String, String)>,
) -> Result<Json<L1SceneInspectionWire>, ApiError> {
    let (study_id, _label, opts) = learned_study_spec(&study)?;
    let priors_dir = state.learned_priors_dir.join(study_id);
    if !priors_dir.join("manifest.json").is_file() {
        return Err(ApiError::not_found(format!(
            "missing manifest for study `{study_id}`"
        )));
    }
    let wire = tokio::task::spawn_blocking(move || -> Result<L1SceneInspectionWire, ApiError> {
        let inspection = inspect_l1_scene(study_id, &priors_dir, opts, &scene_id)
            .map_err(|e| ApiError::not_found(e.to_string()))?;
        let png_base64 = encode_gray_png_base64(&inspection.image)?;
        Ok(L1SceneInspectionWire {
            inspection,
            png_base64,
        })
    })
    .await
    .map_err(ApiError::internal)??;
    Ok(Json(wire))
}

async fn learned_propose_handler(
    State(state): State<AppState>,
    Json(req): Json<LiveProposeRequest>,
) -> Result<Json<LiveProposeResponse>, ApiError> {
    let (_study_id, _label, opts) = learned_study_spec(&req.study)?;
    let scene_id = req.scene_id.clone();
    let (scene, img, default_click) =
        tokio::task::spawn_blocking(move || render_l1_scene_gray(opts, &scene_id))
            .await
            .map_err(ApiError::internal)?
            .map_err(|e| ApiError::not_found(e.to_string()))?;

    let use_click = req.click_px.is_some()
        || req.backend != "sam3"
        || req.label.as_deref().is_none_or(|s| s.trim().is_empty());
    let prompt = TaskPrompt {
        label: req
            .label
            .filter(|s| !s.trim().is_empty())
            .unwrap_or_else(|| scene.target.text_prompt().to_owned()),
        reference_hint_px: if use_click {
            Some(req.click_px.unwrap_or(default_click))
        } else {
            None
        },
        target_closed: true,
    };

    let proposal = ml_bridge::request_ml_proposal(
        &state.ml_url,
        img.width(),
        img.height(),
        img.data(),
        &prompt,
        Some(req.backend.as_str()),
        req.device.as_deref(),
    )
    .await
    .map_err(|e| ApiError::bad_gateway(e.to_string()))?;

    let scene_id_eval = req.scene_id;
    let prop_eval = proposal.clone();
    let inspection = tokio::task::spawn_blocking(move || {
        evaluate_live_prior_on_l1_scene(opts, &scene_id_eval, &prop_eval)
    })
    .await
    .map_err(ApiError::internal)?
    .map_err(ApiError::internal)?;

    Ok(Json(LiveProposeResponse {
        proposal,
        inspection,
    }))
}

async fn learned_run_guidance_handler(
    State(state): State<AppState>,
    Json(req): Json<RunLearnedGuidanceRequest>,
) -> Result<Json<RunResponse>, ApiError> {
    let (study_id, _label, opts) = learned_study_spec(&req.study)?;
    let priors_dir = state.learned_priors_dir.join(study_id);
    let proposal = match req.proposal {
        Some(p) => p,
        None => {
            let method = req.method.ok_or_else(|| {
                ApiError::bad_request("expected either `proposal` or `method` in request body")
            })?;
            let scene_id = req.scene_id.clone();
            tokio::task::spawn_blocking(move || {
                load_frozen_l1_proposal(&priors_dir, opts, &scene_id, &method)
            })
            .await
            .map_err(ApiError::internal)?
            .map_err(|e| ApiError::bad_request(e.to_string()))?
        }
    };
    let scene_id = req.scene_id;
    let cfg = tokio::task::spawn_blocking(move || {
        build_closed_loop_config_for_l1_scene(opts, &scene_id, proposal)
    })
    .await
    .map_err(ApiError::internal)?
    .map_err(|e| ApiError::bad_request(e.to_string()))?;

    let resp = tokio::task::spawn_blocking(move || execute_and_cache(&state, cfg))
        .await
        .map_err(ApiError::internal)??;
    Ok(Json(resp))
}

#[derive(Deserialize)]
struct RunL4GuidanceRequest {
    scene_id: String,
    method: String,
}

async fn l4_catalog_handler(
    State(state): State<AppState>,
) -> Result<Json<L4StudyCatalog>, ApiError> {
    let ds = state.l4_dataset_dir.clone();
    let pr = state.l4_priors_dir.clone();
    let cat = tokio::task::spawn_blocking(move || l4_catalog(&ds, &pr))
        .await
        .map_err(ApiError::internal)?
        .map_err(|e| ApiError::not_found(e.to_string()))?;
    Ok(Json(cat))
}

async fn l4_scene_handler(
    State(state): State<AppState>,
    Path(scene_id): Path<String>,
) -> Result<Json<L4SceneInspection>, ApiError> {
    let ds = state.l4_dataset_dir.clone();
    let pr = state.l4_priors_dir.clone();
    let insp = tokio::task::spawn_blocking(move || inspect_l4_scene(&ds, &pr, &scene_id))
        .await
        .map_err(ApiError::internal)?
        .map_err(|e| ApiError::not_found(e.to_string()))?;
    Ok(Json(insp))
}

async fn l4_image_handler(
    State(state): State<AppState>,
    Path(filename): Path<String>,
) -> Result<Response, ApiError> {
    if filename.contains("..")
        || filename.contains('/')
        || filename.contains('\\')
        || !filename.ends_with(".png")
    {
        return Err(ApiError::bad_request("invalid L4 frame filename"));
    }
    let img_path = state.l4_dataset_dir.join("frames").join(&filename);
    let bytes = std::fs::read(&img_path)
        .map_err(|_| ApiError::not_found(format!("missing L4 image {filename}")))?;
    let mut headers = HeaderMap::new();
    headers.insert(header::CONTENT_TYPE, HeaderValue::from_static("image/png"));
    headers.insert(
        header::CACHE_CONTROL,
        HeaderValue::from_static("public, max-age=300"),
    );
    Ok((StatusCode::OK, headers, bytes).into_response())
}

async fn l4_run_guidance_handler(
    State(state): State<AppState>,
    Json(req): Json<RunL4GuidanceRequest>,
) -> Result<Json<RunResponse>, ApiError> {
    let ds = state.l4_dataset_dir.clone();
    let pr = state.l4_priors_dir.clone();
    let cfg = tokio::task::spawn_blocking(move || {
        build_g6_run_config_for_l4_scene(&ds, &pr, &req.scene_id, &req.method)
    })
    .await
    .map_err(ApiError::internal)?
    .map_err(|e| ApiError::bad_request(e.to_string()))?;
    let resp = tokio::task::spawn_blocking(move || execute_and_cache(&state, cfg))
        .await
        .map_err(ApiError::internal)??;
    Ok(Json(resp))
}

/// Build the Axum [`Router`] with optional static SPA directory hosting.
pub fn build_router(state: AppState, static_dir: Option<PathBuf>) -> Router {
    let api = Router::new()
        .route("/api/health", get(health))
        .route("/api/ml/status", get(ml_status_handler))
        .route("/api/learned/studies", get(learned_studies_handler))
        .route(
            "/api/learned/studies/{study}/scenes/{scene_id}",
            get(learned_scene_handler),
        )
        .route("/api/learned/propose", post(learned_propose_handler))
        .route(
            "/api/learned/run-guidance",
            post(learned_run_guidance_handler),
        )
        .route("/api/learned/l4/catalog", get(l4_catalog_handler))
        .route("/api/learned/l4/scenes/{scene_id}", get(l4_scene_handler))
        .route("/api/learned/l4/images/{filename}", get(l4_image_handler))
        .route(
            "/api/learned/l4/run-guidance",
            post(l4_run_guidance_handler),
        )
        .route("/api/scenarios", get(scenarios))
        .route("/api/scenarios/{slug}/config", get(scenario_config_handler))
        .route("/api/run", post(run_handler))
        .route("/api/run-config", post(run_config_handler))
        .route("/api/preview-scene", post(preview_scene_handler))
        .route("/api/compare", post(compare_handler))
        .route("/api/sweep", post(sweep_handler))
        .route("/api/pose-reach/compare", post(pose_reach_compare_handler))
        .route(
            "/api/pose-reach/monte-carlo",
            post(pose_reach_monte_carlo_handler),
        )
        .route("/api/runs/{run_id}/frame/{step_index}", get(frame_handler))
        .route(
            "/api/runs/{run_id}/stereo-frame/{step_index}",
            get(stereo_frame_handler),
        )
        .route("/api/runs/{run_id}/mapmaker", get(mapmaker_handler))
        .route("/api/robot", get(robot_info_handler))
        .route("/api/robot/assets/{*path}", get(robot_asset_handler))
        .route("/api/cell/textures/{name}", get(cell_texture_handler))
        .with_state(state)
        .layer(CompressionLayer::new())
        .layer(CorsLayer::permissive())
        .layer(TraceLayer::new_for_http());

    if let Some(dir) = static_dir {
        let index = dir.join("index.html");
        api.fallback_service(ServeDir::new(dir).not_found_service(ServeFile::new(index)))
    } else {
        api
    }
}

#[cfg(test)]
mod request_compat_tests {
    //! The request → configuration mapping is pinned by
    //! `tests/fixtures/run_request_configs.jsonl`, generated at commit `990ea29` (before
    //! `ScenarioOverrides`): one line per request of [`request_battery`] with the FNV-1a hash
    //! of the resulting configuration JSON, or of the error status and message.

    use super::*;

    fn request_battery() -> Vec<serde_json::Value> {
        let combos: Vec<serde_json::Value> = vec![
            serde_json::json!({}),
            serde_json::json!({"seed": 7, "delay_ms": 35.0}),
            serde_json::json!({"delay_ms": -5.0}),
            serde_json::json!({"disturbance_mm": 3.0, "disturbance_yaw_deg": 1.0}),
            serde_json::json!({"disturbance_yaw_deg": 2.0}),
            serde_json::json!({"disturbance_mm": 0.0}),
            serde_json::json!({"dropout_enabled": true}),
            serde_json::json!({"dropout_enabled": false}),
            serde_json::json!({"calib_mismatch_mm": 1.5, "calib_mismatch_deg": 0.5, "calib_mismatch_z_mm": 2.0}),
            serde_json::json!({"contour_offset_mm": -2.0}),
            serde_json::json!({"controller": "open_loop_baseline"}),
            serde_json::json!({"controller": "contour_closed_loop", "shape_preset": "plate"}),
            serde_json::json!({"stereo_rig": "wrist_stereo", "part_elevation_mm": 40.0, "part_tilt_deg": [5.0, -3.0]}),
            serde_json::json!({"guidance_law": "ibvs", "use_estimator": true}),
            serde_json::json!({"use_estimator": false}),
            serde_json::json!({"fov_governor": true}),
            serde_json::json!({"bound_mpc": true}),
            serde_json::json!({"bound_mpc": false}),
            serde_json::json!({"part_tilt_deg": [50.0, 0.0]}),
            serde_json::json!({"part_tilt_deg": [50.0, 0.0], "bound_mpc": true}),
            serde_json::json!({"part_tilt_deg": [50.0, 0.0], "guidance_law": "pbvs"}),
            serde_json::json!({"part_elevation_mm": 500.0, "fov_governor": true}),
        ];
        let mut out = Vec::new();
        for d in list_scenarios() {
            for c in &combos {
                let mut r = c.clone();
                r["scenario"] = serde_json::Value::String(d.slug.clone());
                out.push(r);
            }
        }
        out.push(serde_json::json!({"scenario": "nope"}));
        out.push(serde_json::json!({"scenario": "e6_teach_repeat_rigid", "seed": 3}));
        out
    }

    fn outcome(req: &serde_json::Value) -> serde_json::Value {
        let parsed: RunRequest = serde_json::from_value(req.clone()).unwrap();
        match build_config_from_request(&parsed) {
            Ok(cfg) => serde_json::json!({"req": req, "ok": cfg}),
            Err(e) => serde_json::json!({
                "req": req,
                "status": e.status.as_u16(),
                "err": e.error,
                "validation_errors": e.validation_errors,
            }),
        }
    }

    fn fnv1a64(text: &str) -> String {
        let mut h: u64 = 0xcbf2_9ce4_8422_2325;
        for &b in text.as_bytes() {
            h ^= u64::from(b);
            h = h.wrapping_mul(0x0100_0000_01b3);
        }
        format!("{h:016x}")
    }

    #[test]
    fn run_requests_map_to_the_pinned_configurations_and_errors() {
        let pinned = include_str!("../tests/fixtures/run_request_configs.jsonl");
        let battery = request_battery();
        let lines: Vec<&str> = pinned.lines().collect();
        assert_eq!(lines.len(), battery.len(), "request battery changed");
        for (line, req) in lines.iter().zip(&battery) {
            let pinned: serde_json::Value = serde_json::from_str(line).unwrap();
            assert_eq!(&pinned["req"], req, "battery order changed");
            let got = serde_json::to_string(&outcome(req)).unwrap();
            assert_eq!(
                pinned["fnv"].as_str().unwrap(),
                fnv1a64(&got),
                "request {req} now gives {got}"
            );
        }
    }
}
