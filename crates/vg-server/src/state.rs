//! Server state: [`AppState`], the run store with LRU eviction, cached runs and their
//! per-run frame cache.

use std::collections::{HashMap, VecDeque};
use std::path::PathBuf;
use std::sync::atomic::AtomicBool;
use std::sync::{Arc, Mutex, RwLock};
use std::time::{Duration, Instant};

use vg_core::{ExperimentLog, OverlaySnapshot2D, StereoRigMode, WorkpieceLibrary};
use vg_eval::{
    CapturedEihFrame, ObjectFollowReport, PoseReachReport, RunOptions, ScenarioConfig,
    ScenarioEvent, ScenarioId, StepSink, extract_external_overlay_for_run, object_follow_workcell,
    run_object_follow_with, run_pose_reach_with, run_scenario_with, scene_shape_for_config,
    surface_for_scenario,
};
use vg_sim::{PlanarShape, RayCache, SceneShapeSpec, Surface3D, Workcell};

use crate::MAX_CACHED_RUNS;
use crate::error::ApiError;
use crate::guard::{JobGate, LOOPBACK_HOSTS, check_config_files};
use crate::scene::to_run_response;
use crate::wire::{FrameSource, RunResponse};

/// Directory holding `<robot id>/meshes/` in a source checkout (`assets/robots`).
pub(crate) fn default_robot_assets_dir() -> PathBuf {
    PathBuf::from(concat!(env!("CARGO_MANIFEST_DIR"), "/../../assets/robots"))
}

/// Directory holding `<asset>/<asset>.glb` workpiece display meshes (`assets/workpieces`).
pub(crate) fn default_workpiece_assets_dir() -> PathBuf {
    PathBuf::from(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../assets/workpieces"
    ))
}

/// Directory holding frozen learned-prior studies (`assets/priors/learned`).
pub(crate) fn default_learned_priors_dir() -> PathBuf {
    PathBuf::from(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../assets/priors/learned"
    ))
}

/// Directory holding L4 Tier C variant-transfer images & manifests (`assets/datasets/l4_variant_tier_c`).
pub(crate) fn default_l4_dataset_dir() -> PathBuf {
    PathBuf::from(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../assets/datasets/l4_variant_tier_c"
    ))
}

/// Directory holding frozen L4 correspondence proposals (`assets/priors/learned/l4_variant_tier_c`).
pub(crate) fn default_l4_priors_dir() -> PathBuf {
    PathBuf::from(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../assets/priors/learned/l4_variant_tier_c"
    ))
}

/// Upper bound on encoded frame bytes cached per run before the oldest entries are dropped.
pub(crate) const FRAME_CACHE_BUDGET_BYTES: usize = 48 * 1024 * 1024;

/// A fully rendered and PNG-encoded camera image.
pub(crate) struct EncodedFrame {
    /// Step the image corresponds to.
    pub(crate) step_index: usize,
    pub(crate) sim_time_s: f64,
    pub(crate) source: FrameSource,
    pub(crate) width: u32,
    pub(crate) height: u32,
    pub(crate) png_base64: String,
}

/// Which camera channel a frame request selects.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub(crate) enum FrameCamera {
    Eih,
    Ext,
    EihLeft,
    EihRight,
    ExtLeft,
    ExtRight,
}

impl FrameCamera {
    pub(crate) fn parse(raw: Option<&str>) -> Result<Self, ApiError> {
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

    pub(crate) const fn slug(self) -> &'static str {
        match self {
            Self::Eih => "eih",
            Self::Ext => "ext",
            Self::EihLeft => "eih_left",
            Self::EihRight => "eih_right",
            Self::ExtLeft => "ext_left",
            Self::ExtRight => "ext_right",
        }
    }

    pub(crate) const fn is_ext_family(self) -> bool {
        matches!(self, Self::Ext | Self::ExtLeft | Self::ExtRight)
    }
}

/// `(image step, camera, source)`.
pub(crate) type FrameKey = (usize, FrameCamera, FrameSource);

/// Bounded FIFO cache of encoded frames for one run.
#[derive(Default)]
pub(crate) struct FrameCache {
    pub(crate) frames: HashMap<FrameKey, Arc<EncodedFrame>>,
    pub(crate) order: VecDeque<FrameKey>,
    pub(crate) bytes: usize,
}

impl FrameCache {
    pub(crate) fn get(&self, key: &FrameKey) -> Option<Arc<EncodedFrame>> {
        self.frames.get(key).cloned()
    }

    pub(crate) fn insert(&mut self, key: FrameKey, frame: Arc<EncodedFrame>) {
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
pub(crate) struct CachedRun {
    pub(crate) cfg: ScenarioConfig,
    pub(crate) log: ExperimentLog,
    pub(crate) cell: Workcell,
    pub(crate) eih_cache: RayCache,
    pub(crate) ext_cache: RayCache,
    pub(crate) eih_stereo_caches: Option<(RayCache, RayCache)>,
    pub(crate) ext_stereo_caches: Option<(RayCache, RayCache)>,
    pub(crate) scene_shape: SceneShapeSpec,
    pub(crate) ext_overlay: Option<OverlaySnapshot2D>,
    pub(crate) surface_3d: Option<Surface3D>,
    /// Eye-in-hand images exactly as fed to perception, ordered by capture step.
    pub(crate) eih_frames: Vec<CapturedEihFrame>,
    /// Sim steps between consecutive eye-in-hand captures (1 when none were captured).
    pub(crate) capture_stride_steps: usize,
    /// Scheduled perturbations derived from `cfg`.
    pub(crate) events: Vec<ScenarioEvent>,
    /// Pose-reach task, draw and metrics (G1 scenarios only).
    pub(crate) pose_reach: Option<PoseReachReport>,
    /// Object-follow report (G7 scenarios only).
    pub(crate) object_follow: Option<ObjectFollowReport>,
    /// The library the run resolved its workpiece through (re-renders use the same model).
    pub(crate) workpieces: Arc<WorkpieceLibrary>,
    pub(crate) frame_cache: Mutex<FrameCache>,
}

pub(crate) struct RunEntry {
    pub(crate) run: Arc<CachedRun>,
    pub(crate) last_used: u64,
    /// Pinned entries (the preloaded replay run) are never evicted.
    pub(crate) pinned: bool,
}

/// Run cache with least-recently-used eviction of unpinned entries.
#[derive(Default)]
pub(crate) struct RunStore {
    pub(crate) entries: HashMap<String, RunEntry>,
    pub(crate) clock: u64,
}

impl RunStore {
    pub(crate) fn insert(&mut self, id: String, run: Arc<CachedRun>, pinned: bool) {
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
    pub(crate) fn get(&mut self, id: &str) -> Option<Arc<CachedRun>> {
        self.clock += 1;
        let clock = self.clock;
        self.entries.get_mut(id).map(|e| {
            e.last_used = clock;
            Arc::clone(&e.run)
        })
    }
}

/// One live run (`POST /api/live`): waiting for its event stream, or running.
pub(crate) struct LiveSlot {
    /// The configuration, until the first `GET .../events` takes it and starts the run.
    pub(crate) pending: Option<ScenarioConfig>,
    /// Set by `DELETE /api/live/{id}`; the running step sink breaks on it.
    pub(crate) cancel: Arc<AtomicBool>,
    /// When the run was registered.
    pub(crate) created: Instant,
}

/// How long a registered live run may wait for its event stream before its place is freed.
const LIVE_PENDING_TTL: Duration = Duration::from_secs(30);

/// Shared application state.
#[derive(Clone)]
pub struct AppState {
    pub(crate) runs: Arc<Mutex<RunStore>>,
    /// Live runs by id: present from `POST /api/live` until the run ended or was cancelled.
    pub(crate) lives: Arc<Mutex<HashMap<String, LiveSlot>>>,
    pub(crate) next_id: Arc<RwLock<u64>>,
    /// Directory holding `<robot id>/{LICENSE,meshes/*.glb}`.
    pub(crate) robot_assets_dir: Arc<PathBuf>,
    /// Directory holding `<asset>/<asset>.glb` built-in workpiece display meshes.
    pub(crate) workpiece_assets_dir: Arc<PathBuf>,
    /// Built-in workpieces plus the optional local workpiece directory.
    pub(crate) workpieces: Arc<WorkpieceLibrary>,
    /// Directory holding frozen learned-prior studies (`l1_clutter_lit`, `l1_clutter`).
    pub(crate) learned_priors_dir: Arc<PathBuf>,
    /// Directory holding L4 Tier C variant-transfer dataset (`scenes.json`, `frames/*.png`).
    pub(crate) l4_dataset_dir: Arc<PathBuf>,
    /// Directory holding frozen L4 correspondence proposals.
    pub(crate) l4_priors_dir: Arc<PathBuf>,
    /// Base HTTP URL of the optional local `vg-ml-server` sidecar.
    pub(crate) ml_url: Arc<String>,
    /// Host names the API answers to and accepts requests from.
    pub(crate) allowed_hosts: Arc<Vec<String>>,
    /// Admission of simulations.
    pub(crate) jobs: JobGate,
    pub(crate) live_pending_ttl: Duration,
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
            lives: Arc::new(Mutex::new(HashMap::new())),
            next_id: Arc::new(RwLock::new(1)),
            robot_assets_dir: Arc::new(default_robot_assets_dir()),
            workpiece_assets_dir: Arc::new(default_workpiece_assets_dir()),
            workpieces: Arc::new(WorkpieceLibrary::builtin_only()),
            learned_priors_dir: Arc::new(default_learned_priors_dir()),
            l4_dataset_dir: Arc::new(default_l4_dataset_dir()),
            l4_priors_dir: Arc::new(default_l4_priors_dir()),
            ml_url: Arc::new(ml_url),
            allowed_hosts: Arc::new(LOOPBACK_HOSTS.iter().map(|h| (*h).to_owned()).collect()),
            jobs: JobGate::new(),
            live_pending_ttl: LIVE_PENDING_TTL,
        }
    }

    /// Serve robot meshes from `dir` (which holds `<robot id>/meshes/`) instead of the
    /// source checkout's `assets/robots`.
    #[must_use]
    pub fn with_robot_assets_dir(mut self, dir: impl Into<PathBuf>) -> Self {
        self.robot_assets_dir = Arc::new(dir.into());
        self
    }

    /// Offer the local workpieces under `dir` (`<dir>/<slug>/model.json`, optional
    /// `<dir>/<slug>/<slug>.glb`) next to the built-ins. Without it only the built-ins exist.
    #[must_use]
    pub fn with_workpiece_dir(self, dir: impl Into<PathBuf>) -> Self {
        self.with_workpieces(WorkpieceLibrary::with_local_dir(dir))
    }

    /// Resolve workpieces through `library`.
    #[must_use]
    pub fn with_workpieces(mut self, library: WorkpieceLibrary) -> Self {
        self.workpieces = Arc::new(library);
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

    /// Answer to `host` (a name or address without a port) besides the loopback names.
    #[must_use]
    pub fn with_allowed_host(mut self, host: impl Into<String>) -> Self {
        Arc::make_mut(&mut self.allowed_hosts).push(host.into());
        self
    }

    /// Free the place of a live run whose event stream is not opened within `ttl`.
    #[must_use]
    pub fn with_live_pending_ttl(mut self, ttl: Duration) -> Self {
        self.live_pending_ttl = ttl;
        self
    }

    /// Preload an offline [`ExperimentLog`] for replay under run ID `"replay-0"`.
    pub fn preload_log(&self, log: ExperimentLog) -> anyhow::Result<String> {
        let parsed_cfg: Option<ScenarioConfig> = serde_json::from_value(log.config.clone()).ok();
        let cfg_known = parsed_cfg.is_some();
        let cfg = parsed_cfg
            .unwrap_or_else(|| ScenarioConfig::preset(ScenarioId::E4EyeInHandContourFollow));
        let mut cached = build_cached_run(cfg, log, Vec::new(), Arc::clone(&self.workpieces))?;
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

    pub(crate) fn alloc_run_id(&self) -> String {
        self.alloc_id("run")
    }

    /// A fresh `<prefix>-<n>` identifier (runs and live runs share the counter).
    pub(crate) fn alloc_id(&self, prefix: &str) -> String {
        let mut guard = self.next_id.write().expect("id lock");
        let id = *guard;
        *guard += 1;
        format!("{prefix}-{id}")
    }
}

/// Mean number of sim steps between consecutive captured frames (1 when fewer than two).
pub(crate) fn capture_stride_steps(frames: &[CapturedEihFrame]) -> usize {
    match (frames.first(), frames.last()) {
        (Some(first), Some(last)) if frames.len() >= 2 => {
            let span = last.step_index.saturating_sub(first.step_index) as f64;
            ((span / (frames.len() - 1) as f64).round() as usize).max(1)
        }
        _ => 1,
    }
}

pub(crate) fn build_cached_run(
    cfg: ScenarioConfig,
    log: ExperimentLog,
    eih_frames: Vec<CapturedEihFrame>,
    workpieces: Arc<WorkpieceLibrary>,
) -> anyhow::Result<CachedRun> {
    build_cached_run_with_report(cfg, log, eih_frames, RunReports::default(), workpieces)
}

/// Family reports kept next to a cached run.
#[derive(Default)]
pub(crate) struct RunReports {
    pub(crate) pose_reach: Option<PoseReachReport>,
    pub(crate) object_follow: Option<ObjectFollowReport>,
}

pub(crate) fn scene_shape_for_cfg(cfg: &ScenarioConfig) -> SceneShapeSpec {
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

pub(crate) fn build_cached_run_with_report(
    cfg: ScenarioConfig,
    log: ExperimentLog,
    eih_frames: Vec<CapturedEihFrame>,
    reports: RunReports,
    workpieces: Arc<WorkpieceLibrary>,
) -> anyhow::Result<CachedRun> {
    // Object following scales the wrist camera: draw and re-render with the run's cell.
    let cell = if cfg.object_follow.is_some() {
        object_follow_workcell(&cfg)?
    } else {
        Workcell::new_with_calibration(
            &cfg.calibration_mismatch,
            &cfg.laser_mismatch,
            &cfg.stereo_mismatch,
        )?
    };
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
        && cfg.object_follow.is_none()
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
        pose_reach: reports.pose_reach,
        object_follow: reports.object_follow,
        workpieces,
        frame_cache: Mutex::new(FrameCache::default()),
    })
}

/// Reject a configuration that names a file the server does not open for a client, or a
/// workpiece it cannot resolve: a configuration error (400), not a failed run.
pub(crate) fn check_config(state: &AppState, cfg: &ScenarioConfig) -> Result<(), ApiError> {
    check_config_files(cfg)?;
    if let Some(spec) = &cfg.object_follow {
        state
            .workpieces
            .model(&spec.asset)
            .map_err(|e| ApiError::bad_request(e.to_string()))?;
    }
    Ok(())
}

pub(crate) fn execute_and_cache(
    state: &AppState,
    cfg: ScenarioConfig,
) -> Result<RunResponse, ApiError> {
    let (run_id, cached) = run_and_cache(state, cfg, None)?;
    to_run_response(run_id, &cached)
}

/// Run `cfg`, cache the result under a fresh run id and return both. `step_sink` (live
/// streaming) observes every step and may cancel the run ([`RunFailure::Cancelled`]).
pub(crate) fn run_and_cache(
    state: &AppState,
    cfg: ScenarioConfig,
    step_sink: Option<&mut dyn StepSink>,
) -> Result<(String, Arc<CachedRun>), RunFailure> {
    check_config(state, &cfg).map_err(RunFailure::Api)?;
    let workpieces = Arc::clone(&state.workpieces);
    // Passive sink: records the exact eye-in-hand images the tracker processes.
    let mut eih_frames: Vec<CapturedEihFrame> = Vec::new();
    let mut reports = RunReports::default();
    let mut opts = RunOptions::with_frame_sink(&mut eih_frames).with_workpieces(&workpieces);
    if let Some(sink) = step_sink {
        opts = opts.and_step_sink(sink);
    }
    let log = if cfg.pose_reach.is_some() {
        let outcome = run_pose_reach_with(&cfg, opts).map_err(RunFailure::from_run)?;
        reports.pose_reach = Some(outcome.report);
        outcome.log
    } else if cfg.object_follow.is_some() {
        let outcome = run_object_follow_with(&cfg, opts).map_err(RunFailure::from_run)?;
        reports.object_follow = Some(outcome.report);
        outcome.log
    } else {
        run_scenario_with(&cfg, opts).map_err(RunFailure::from_run)?
    };
    let cached = Arc::new(
        build_cached_run_with_report(cfg, log, eih_frames, reports, workpieces)
            .map_err(|e| RunFailure::Api(ApiError::internal(e)))?,
    );
    let run_id = state.alloc_run_id();
    state
        .runs
        .lock()
        .expect("runs lock")
        .insert(run_id.clone(), Arc::clone(&cached), false);
    Ok((run_id, cached))
}

/// Why [`run_and_cache`] produced no run.
pub(crate) enum RunFailure {
    /// The step sink stopped the run.
    Cancelled,
    /// Anything else, as the HTTP error it maps to.
    Api(ApiError),
}

impl RunFailure {
    fn from_run(err: anyhow::Error) -> Self {
        if err.downcast_ref::<vg_eval::RunCancelled>().is_some() {
            Self::Cancelled
        } else {
            Self::Api(ApiError::internal(err))
        }
    }
}

impl From<RunFailure> for ApiError {
    fn from(f: RunFailure) -> Self {
        match f {
            RunFailure::Cancelled => ApiError::internal("run cancelled"),
            RunFailure::Api(e) => e,
        }
    }
}
