//! Server state: [`AppState`], the run store with LRU eviction, cached runs and their
//! per-run frame cache.

use std::collections::{HashMap, VecDeque};
use std::path::PathBuf;
use std::sync::{Arc, Mutex, OnceLock, RwLock};
use std::time::{Duration, Instant};

use vg_core::{
    CameraCalibration, CellId, ExperimentLog, OverlaySnapshot2D, StepRecord, WorkpieceLibrary,
};
use vg_eval::{
    CancelFlag, CapturedEihFrame, ObjectFollowReport, PlanarContourSpec, PoseReachReport,
    ReadConfig, RunFiles, RunOptions, RunnerKind, ScenarioConfig, ScenarioEvent, StepSink,
    extract_external_overlay_for_run, install_root, run_memory, run_object_follow_with,
    run_pose_reach_with, run_scenario_with, runner_kind, scenario_workcell, scene_shape_for_config,
    surface_for_scenario,
};
use vg_program::PROGRAM;
use vg_sim::{Cell, CellFolder, PlanarShape, RayCache, SceneShapeSpec, Surface3D, Workcell};

use crate::cells::{CellStore, StudioCell, own_cell};
use crate::error::ApiError;
use crate::guard::{JobGate, LOOPBACK_HOSTS, check_content};
use crate::saved_log::SavedLog;
use crate::scene::to_run_response;
use crate::wire::{FrameSource, RunResponse};
use crate::{MAX_CACHED_RUN_BYTES, MAX_CACHED_RUNS, MAX_RUN_BYTES, MAX_SEED};

/// `dir` in the unpacked release or the source checkout.
fn installed(dir: &str) -> Arc<PathBuf> {
    Arc::new(install_root().path().join(dir))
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
    const COUNT: usize = 6;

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
    /// What was left out of the configuration, see [`RunResponse::left_out`].
    pub(crate) left_out: Vec<String>,
    /// Whether the log is of an older version that stated the cell itself, in part. `cell` has that.
    pub(crate) states_its_cell: bool,
    pub(crate) log: ExperimentLog,
    pub(crate) cell: Workcell,
    /// Rays of each camera, by [`FrameCamera`]: built for its first image that is rendered
    /// again. They are the largest part of a run with large cameras.
    rays: [OnceLock<Result<RayCache, String>>; FrameCamera::COUNT],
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

impl CachedRun {
    /// Rays of `camera`, whose calibration is `eye`.
    pub(crate) fn rays(
        &self,
        camera: FrameCamera,
        eye: &CameraCalibration,
    ) -> Result<&RayCache, ApiError> {
        self.rays[camera as usize]
            .get_or_init(|| RayCache::build(&eye.params, eye.resolution).map_err(|e| e.to_string()))
            .as_ref()
            .map_err(ApiError::internal)
    }

    /// Memory of the run (bytes): rays, images, texture and log. It grows with the images that
    /// the Studio asks for.
    pub(crate) fn bytes(&self) -> usize {
        let rays = self.rays.iter().filter_map(OnceLock::get).flatten();
        let captured = self.eih_frames.iter().map(|f| f.image.data().len());
        let overlay = |o: &OverlaySnapshot2D| {
            let lines = o.polylines.iter().map(|l| size_of_val(l.points.as_slice()));
            lines.sum::<usize>() + size_of_val(o.points.as_slice())
        };
        let steps = &self.log.steps;
        rays.map(RayCache::heap_bytes).sum::<usize>()
            + captured.sum::<usize>()
            + self.frame_cache.lock().expect("frame cache lock").bytes
            + size_of_val(self.cell.render_context().table_albedo().data())
            + steps.len() * size_of::<StepRecord>()
            + steps
                .iter()
                .filter_map(|s| s.overlay.as_ref())
                .map(overlay)
                .sum::<usize>()
    }
}

pub(crate) struct RunEntry {
    pub(crate) run: Arc<CachedRun>,
    pub(crate) last_used: u64,
    /// Pinned entries (the saved run) are never evicted.
    pub(crate) pinned: bool,
}

/// Run cache with least-recently-used eviction of unpinned entries, limited in number and in
/// memory.
pub(crate) struct RunStore {
    pub(crate) entries: HashMap<String, RunEntry>,
    pub(crate) clock: u64,
    max_bytes: usize,
}

impl Default for RunStore {
    fn default() -> Self {
        Self {
            entries: HashMap::new(),
            clock: 0,
            max_bytes: MAX_CACHED_RUN_BYTES,
        }
    }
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
        self.evict();
    }

    /// Drop the runs that were not used for the longest time until both limits hold. The run
    /// used last stays, also when it is above the limit alone: the Studio is showing it.
    pub(crate) fn evict(&mut self) {
        loop {
            let unpinned = || self.entries.iter().filter(|(_, e)| !e.pinned);
            let bytes = self.entries.values().map(|e| e.run.bytes()).sum::<usize>();
            let count = unpinned().count();
            if count <= 1 || (count <= MAX_CACHED_RUNS && bytes <= self.max_bytes) {
                return;
            }
            let oldest = unpinned().min_by_key(|(_, e)| e.last_used);
            let Some(oldest) = oldest.map(|(id, _)| id.clone()) else {
                return;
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
    /// The configuration and its cell, until the first `GET .../events` takes it and starts the run.
    pub(crate) pending: Option<(ReadConfig, Arc<StudioCell>)>,
    /// Set by `DELETE /api/live/{id}`; the running step sink breaks on it.
    pub(crate) cancel: CancelFlag,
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
    /// The built-in cell and those of the cell folder.
    pub(crate) cells: Arc<CellStore>,
    /// Directory holding `<robot id>/{LICENSE,meshes/*.glb}` of the built-in cell's robot.
    pub(crate) robot_assets_dir: Arc<PathBuf>,
    /// Directory holding `<asset>/<asset>.glb` built-in workpiece display meshes.
    pub(crate) workpiece_assets_dir: Arc<PathBuf>,
    /// Built-in workpieces plus the optional local workpiece directory.
    pub(crate) workpieces: Arc<WorkpieceLibrary>,
    /// Directory holding frozen learned-prior studies (`l1_clutter_lit`, `l1_clutter`).
    pub(crate) learned_priors_dir: Arc<PathBuf>,
    /// Base HTTP URL of the optional local `vg-ml-server` sidecar.
    pub(crate) ml_url: Arc<String>,
    /// Host names the API answers to and accepts requests from.
    pub(crate) allowed_hosts: Arc<Vec<String>>,
    /// Admission of simulations.
    pub(crate) jobs: JobGate,
    /// Admission of scene previews, so that they do not wait for simulations.
    pub(crate) previews: JobGate,
    pub(crate) live_pending_ttl: Duration,
    /// The run that the Studio opens with ([`AppState::open_log`]).
    pub(crate) saved_log: Option<SavedLog>,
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
            cells: Arc::new(CellStore::new(CellFolder::open(&installed("assets")).ok())),
            robot_assets_dir: installed("assets/robots"),
            workpiece_assets_dir: installed("assets/workpieces"),
            workpieces: Arc::new(WorkpieceLibrary::builtin_only()),
            learned_priors_dir: installed("assets/priors/learned"),
            ml_url: Arc::new(ml_url),
            allowed_hosts: Arc::new(LOOPBACK_HOSTS.iter().map(|h| (*h).to_owned()).collect()),
            jobs: JobGate::new(),
            previews: JobGate::new(),
            live_pending_ttl: LIVE_PENDING_TTL,
            saved_log: None,
        }
    }

    /// Offer the cells of `folder` next to the built-in one, instead of those of the installed
    /// `assets`.
    #[must_use]
    pub fn with_cell_folder(mut self, folder: CellFolder) -> Self {
        self.cells = Arc::new(CellStore::new(Some(folder)));
        self
    }

    /// Serve the built-in cell's robot meshes from `dir` (which holds `<robot id>/meshes/`) instead of the
    /// installed `assets/robots`.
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

    /// The cell with this id ([`CellStore::get`]).
    pub(crate) async fn cell(&self, id: CellId) -> Result<Arc<StudioCell>, ApiError> {
        let cells = Arc::clone(&self.cells);
        tokio::task::spawn_blocking(move || cells.get(&id))
            .await
            .map_err(ApiError::internal)?
    }

    /// The cell for a run of `cfg`: `chosen`, which a request names, or the one that the scenario
    /// is made for.
    pub(crate) async fn cell_of_run(
        &self,
        chosen: Option<CellId>,
        cfg: &ScenarioConfig,
    ) -> Result<Arc<StudioCell>, ApiError> {
        let id = match chosen {
            Some(id) => id,
            None => own_cell(cfg)?.clone(),
        };
        self.cell(id).await
    }

    /// A cached run, marked as used.
    pub(crate) fn cached_run(&self, id: &str) -> Result<Arc<CachedRun>, ApiError> {
        let run = self.runs.lock().expect("runs lock").get(id);
        run.ok_or_else(|| {
            ApiError::not_found(format!(
                "the server no longer keeps the run `{id}`; run it again to see its images"
            ))
        })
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

/// Family reports kept next to a cached run.
#[derive(Default)]
pub(crate) struct RunReports {
    pub(crate) pose_reach: Option<PoseReachReport>,
    pub(crate) object_follow: Option<ObjectFollowReport>,
}

pub(crate) fn scene_shape_for_cfg(cfg: &ScenarioConfig) -> SceneShapeSpec {
    if let Some(pr) = cfg.pose_reach() {
        return SceneShapeSpec::single(pr.part.shape());
    }
    let drawn = |run: &&PlanarContourSpec| {
        run.custom_scene.is_some() || run.fidelity == vg_core::FidelityTier::SyntheticImage
    };
    // Without images there is only the computed line or the target.
    cfg.planar().filter(drawn).map_or_else(
        || {
            SceneShapeSpec::single(PlanarShape::StraightEdge {
                half_length_mm: 95.0,
                half_width_mm: 24.0,
            })
        },
        scene_shape_for_config,
    )
}

/// `cell` is the one of the run, without the deviations of `cfg`, and `files` are those that the run
/// has read.
pub(crate) fn build_cached_run(
    cell: &Cell,
    cfg: impl Into<ReadConfig>,
    log: ExperimentLog,
    files: &RunFiles,
    eih_frames: Vec<CapturedEihFrame>,
    reports: RunReports,
    workpieces: Arc<WorkpieceLibrary>,
) -> anyhow::Result<CachedRun> {
    let read = cfg.into();
    let left_out = read.notes();
    let states_its_cell = read.stated_cell.is_some();
    let cfg = read.config;
    // Draw and re-render with the workcell of the run.
    let given = cell;
    let cell = scenario_workcell(given, &cfg)?;
    let kind = runner_kind(&cfg);
    let table = cell.nominal_world_se3_table();
    let panel = cfg.seam().map(|seam| surface_for_scenario(seam, table));
    let surface_3d = panel.transpose()?;
    let scene_shape = scene_shape_for_cfg(&cfg);
    let ext_overlay = if kind == RunnerKind::Image {
        extract_external_overlay_for_run(given, &cfg, files).ok()
    } else {
        None
    };
    let capture_stride_steps = capture_stride_steps(&eih_frames);
    let events = cfg.scheduled_events();
    Ok(CachedRun {
        cfg,
        left_out,
        states_its_cell,
        log,
        cell,
        rays: std::array::from_fn(|_| OnceLock::new()),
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

/// Reject a configuration that names a file the server does not open for a client or a
/// workpiece it cannot resolve, whose seed the page cannot keep, or whose run in `cell` needs too
/// much memory: a configuration error (400), not a failed run. The same for one that does not fit
/// `cell`, with the status of [`ApiError::from_run`].
pub(crate) fn check_config(
    state: &AppState,
    cell: &Cell,
    cfg: &ScenarioConfig,
) -> Result<(), ApiError> {
    check_files_and_workpiece(state, cfg)?;
    check_seed("seed", cfg.seed)?;
    check_memory(cell, cfg)?;
    let fits = scenario_workcell(cell, cfg);
    fits.map(drop).map_err(|e| ApiError::from_run(&e))
}

/// Refuse a seed above [`MAX_SEED`]; `field` is its name in the request. The value is left out: a
/// request from the page has it rounded already.
pub(crate) fn check_seed(field: &str, seed: u64) -> Result<(), ApiError> {
    if seed <= MAX_SEED {
        return Ok(());
    }
    Err(ApiError::bad_request(format!(
        "{field} is above {MAX_SEED}, the largest seed that the page keeps exactly. Take a \
         smaller one, or run the configuration with `vg-cli run --config`, which takes any seed"
    )))
}

/// The part of [`check_config`] that does not depend on the cell.
pub(crate) fn check_files_and_workpiece(
    state: &AppState,
    cfg: &ScenarioConfig,
) -> Result<(), ApiError> {
    check_content(&state.workpieces, cfg)
}

fn check_memory(cell: &Cell, cfg: &ScenarioConfig) -> Result<(), ApiError> {
    let needed = run_memory(cell, cfg).map_err(|e| ApiError::from_run(&e))?;
    if needed.total() <= MAX_RUN_BYTES {
        return Ok(());
    }
    let gb = |bytes: u64| bytes as f64 / f64::from(1 << 30);
    // Rounded up, so that a refused run never seems to be as large as the limit.
    let total = (gb(needed.total()) * 10.0).ceil() / 10.0;
    let scale = cfg.object_follow();
    let scale = scale.map_or_else(String::new, |f| {
        format!(", task.eih_scale (now {})", f.eih_scale)
    });
    Err(ApiError::bad_request(format!(
        "this run can need {total:.1} GB of memory for camera images ({:.1} GB) and pixel rays \
         ({:.1} GB); at most {:.1} GB are allowed. Reduce duration_s (now {}), timing.camera_fps \
         (now {}){scale} or the resolution of the cameras in the cell file",
        gb(needed.images),
        gb(needed.rays),
        gb(MAX_RUN_BYTES),
        cfg.duration_s,
        cfg.timing.camera_fps,
    )))
}

/// [`run_and_cache`] for a request: `cancel` stops it when the client has gone away.
pub(crate) fn execute_and_cache(
    state: &AppState,
    cell: &Cell,
    cfg: impl Into<ReadConfig>,
    cancel: &CancelFlag,
) -> Result<RunResponse, ApiError> {
    let (run_id, cached) = run_and_cache(state, cell, cfg, &mut cancel.clone())?;
    to_run_response(run_id, &cached)
}

/// Run `cfg` in `cell`, cache the result under a fresh run id and return both. `step_sink`
/// observes every step and may cancel the run ([`RunFailure::Cancelled`]).
pub(crate) fn run_and_cache(
    state: &AppState,
    cell: &Cell,
    cfg: impl Into<ReadConfig>,
    step_sink: &mut dyn StepSink,
) -> Result<(String, Arc<CachedRun>), RunFailure> {
    let read = cfg.into();
    let cfg = &read.config;
    check_config(state, cell, cfg).map_err(RunFailure::Api)?;
    let workpieces = Arc::clone(&state.workpieces);
    // Kept for the outline that is drawn after the run.
    let files = RunFiles::of(cfg, Some(&workpieces)).map_err(RunFailure::from_run)?;
    // Passive sink: records the exact eye-in-hand images the tracker processes.
    let mut eih_frames: Vec<CapturedEihFrame> = Vec::new();
    let mut reports = RunReports::default();
    let opts = RunOptions::with_frame_sink(&mut eih_frames)
        .with_workpieces(&workpieces)
        .with_files(&files)
        .and_step_sink(step_sink);
    let mut log = match runner_kind(cfg) {
        RunnerKind::PoseReach => {
            let outcome = run_pose_reach_with(cell, cfg, opts).map_err(RunFailure::from_run)?;
            reports.pose_reach = Some(outcome.report);
            outcome.log
        }
        RunnerKind::ObjectFollow => {
            let outcome = run_object_follow_with(cell, cfg, opts).map_err(RunFailure::from_run)?;
            reports.object_follow = Some(outcome.report);
            outcome.log
        }
        RunnerKind::Laser | RunnerKind::Image | RunnerKind::Analytical => {
            run_scenario_with(cell, cfg, opts).map_err(RunFailure::from_run)?
        }
    };
    log.program = Some(PROGRAM.to_owned());
    let cached = Arc::new(
        build_cached_run(cell, read, log, &files, eih_frames, reports, workpieces)
            .map_err(RunFailure::from_run)?,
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
            Self::Api(ApiError::from_run(&err))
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

#[cfg(test)]
mod tests {
    use vg_eval::ScenarioId;

    use super::*;

    /// A run without steps, as a live run begins.
    fn run() -> Arc<CachedRun> {
        let cfg = ScenarioConfig::preset(ScenarioId::E4EyeInHandContourFollow);
        let log = ExperimentLog {
            schema_version: ExperimentLog::SCHEMA_VERSION,
            scenario_id: cfg.id.slug().to_owned(),
            fidelity: cfg.fidelity(),
            seed: cfg.seed,
            upstream_pins: String::new(),
            program: None,
            host_platform: None,
            cell: None,
            tool: None,
            config: serde_json::Value::Null,
            files: Vec::new(),
            steps: Vec::new(),
            summary: crate::routes::live::empty_summary(),
            planned_path_world_m: Vec::new(),
        };
        let library = Arc::new(WorkpieceLibrary::builtin_only());
        let reports = RunReports::default();
        Arc::new(
            build_cached_run(
                Cell::built_in(),
                cfg,
                log,
                &RunFiles::default(),
                Vec::new(),
                reports,
                library,
            )
            .unwrap(),
        )
    }

    fn look_through(run: &CachedRun, camera: FrameCamera) {
        let truth = run.cell.true_calibration().inner();
        let eye = match camera {
            FrameCamera::Ext => truth.external_camera().unwrap(),
            _ => truth.wrist_camera().unwrap(),
        };
        run.rays(camera, eye).map_err(|e| e.error).unwrap();
    }

    fn ids(store: &RunStore) -> Vec<&str> {
        let mut ids: Vec<&str> = store.entries.keys().map(String::as_str).collect();
        ids.sort_unstable();
        ids
    }

    #[test]
    fn a_run_counts_the_rays_it_holds() {
        let run = run();
        let before = run.bytes();
        look_through(&run, FrameCamera::Eih);
        // Three numbers of eight bytes per pixel.
        assert_eq!(run.bytes() - before, 320 * 240 * 24);
        look_through(&run, FrameCamera::Eih);
        assert_eq!(run.bytes() - before, 320 * 240 * 24, "built once");
        let truth = run.cell.true_calibration().inner();
        let rays = run.rays(FrameCamera::Eih, truth.wrist_camera().unwrap());
        let samples = rays.map_err(|e| e.error).unwrap().subpixel_rays(2).len();
        assert_eq!(samples, 320 * 240 * 4);
        assert!(run.bytes() - before >= 320 * 240 * (24 + 4 * 16));
    }

    #[test]
    fn old_runs_go_when_the_memory_limit_is_reached() {
        let one = run().bytes();
        let mut store = RunStore {
            max_bytes: 3 * one + one / 2,
            ..RunStore::default()
        };
        store.insert("replay".into(), run(), true);
        for id in ["a", "b", "c"] {
            store.insert(id.into(), run(), false);
        }
        // The pinned run counts, but it is never dropped.
        assert_eq!(ids(&store), ["b", "c", "replay"]);
        assert!(store.get("b").is_some());
        store.insert("d".into(), run(), false);
        assert_eq!(ids(&store), ["b", "d", "replay"], "`c` was not used last");
    }

    #[test]
    fn a_run_that_grows_makes_room_and_the_last_one_always_stays() {
        let one = run().bytes();
        let mut store = RunStore {
            max_bytes: 2 * one + one / 2,
            ..RunStore::default()
        };
        store.insert("a".into(), run(), false);
        store.insert("b".into(), run(), false);
        assert_eq!(ids(&store), ["a", "b"]);
        let shown = store.get("a").unwrap();
        look_through(&shown, FrameCamera::Ext);
        assert!(
            shown.bytes() > one * 3 / 2,
            "the test needs a run that grows"
        );
        store.evict();
        assert_eq!(ids(&store), ["a"]);
        store.max_bytes = 0;
        store.evict();
        assert_eq!(ids(&store), ["a"]);
    }

    #[test]
    fn small_runs_are_limited_by_number() {
        let (mut store, run) = (RunStore::default(), run());
        for i in 0..=MAX_CACHED_RUNS {
            store.insert(format!("run-{i}"), Arc::clone(&run), false);
        }
        assert_eq!(store.entries.len(), MAX_CACHED_RUNS);
        assert!(store.get("run-0").is_none());
    }
}
