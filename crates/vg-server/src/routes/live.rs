//! Live runs: the Studio watches a run while the server computes it (backlog F33).
//!
//! `POST /api/live` registers a run and returns its id; `GET /api/live/{id}/events` starts it
//! on a blocking thread and streams Server-Sent Events:
//!
//! | event | data |
//! |---|---|
//! | `start` | a [`RunResponse`] skeleton (scene, rays, workpiece; no steps yet) plus the run's step and camera period |
//! | `step` | the [`StepRecord`] with its arm link poses and the [`LiveStepStats`] |
//! | `frame` | the image the tracker processed (base64 PNG) with its overlay, at most every [`FRAME_MIN_INTERVAL_MS`] |
//! | `done` | the finished run's `run_id` (cached like any run) and its summary |
//! | `run_error` | a message; the stream ends (not `error`, which `EventSource` also uses for dropped connections) |
//!
//! Dropping the connection or `DELETE /api/live/{id}` cancels the run through the step sink.
//!
//! The simulation never reads the wall clock for anything but logging (AGENTS.md). Pacing only
//! delays *emission*: after step `i` the sink sleeps until the wall time since the stream started
//! reaches the end of that step in simulated time, so a pipeline that keeps up streams at
//! real-time factor 1.0; one that does not streams as fast as it computes and the factor drops.
//! PNG encoding runs on its own thread (its cost is reported in `frame.encode_ms`) and never
//! delays a step; the sink's own time is excluded from the run's logged wall times.

use std::convert::Infallible;
use std::ops::ControlFlow;
use std::sync::Arc;
use std::sync::atomic::{AtomicU64, AtomicUsize, Ordering};
use std::time::{Duration, Instant};

use axum::Json;
use axum::extract::{Path, State};
use axum::http::StatusCode;
use axum::response::sse::{Event, KeepAlive, Sse};
use futures_util::Stream;
use serde::de::Error as _;
use serde::{Deserialize, Deserializer, Serialize};
use tokio::sync::mpsc;
use vg_core::{ExperimentLog, OverlaySnapshot2D, RunSummary, StageWallMs, StepRecord};
use vg_eval::golden::GoldenHashes;
use vg_eval::{CancelFlag, ReadConfig, RunFiles, RunnerKind, StepSink, fit_to_tool, runner_kind};
use vg_program::PROGRAM;
use vg_sim::Cell;
use vision_metrology::Image;

use crate::error::{ApiError, ApiJson, read_json};
use crate::render::encode_gray_png_base64;
use crate::routes::runs::build_config_from_request;
use crate::scene::{link_keyframe, link_sample, to_run_response};
use crate::state::{
    AppState, CachedRun, LiveSlot, RunFailure, RunReports, build_cached_run, check_config,
    run_and_cache,
};
use crate::wire::{ConfigPayloadRequest, RunRequest, RunResponse};

/// Smallest wall time between two encoded `frame` events (about 15 frames per second). The
/// browser cannot show more, and PNG encoding at the tracker's resolution is not free.
pub const FRAME_MIN_INTERVAL_MS: f64 = 66.0;

/// Live runs allowed at once (each holds a blocking thread and a full simulation).
pub const MAX_LIVE_RUNS: usize = 2;

/// Body of `POST /api/live`: a run request (scenario slug plus overrides) or a full
/// configuration, exactly as `POST /api/run` and `POST /api/run-config` take them.
#[derive(Debug)]
pub(crate) enum LiveRequest {
    Config(Box<ConfigPayloadRequest>),
    Run(Box<RunRequest>),
}

/// By the field `config`, and not by trying one after the other, which would hide why a
/// configuration cannot be read.
impl<'de> Deserialize<'de> for LiveRequest {
    fn deserialize<D: Deserializer<'de>>(de: D) -> Result<Self, D::Error> {
        let sent = serde_json::Value::deserialize(de)?;
        let read = if sent.get("config").is_some() {
            read_json(&sent).map(Self::Config)
        } else {
            read_json(&sent).map(Self::Run)
        };
        read.map_err(D::Error::custom)
    }
}

/// Answer of `POST /api/live`.
#[derive(Debug, Serialize)]
pub(crate) struct LiveStarted {
    live_id: String,
    events_url: String,
}

pub(crate) async fn start_live_handler(
    State(state): State<AppState>,
    ApiJson(req): ApiJson<LiveRequest>,
) -> Result<Json<LiveStarted>, ApiError> {
    let from_preset = matches!(req, LiveRequest::Run(_));
    let (mut read, cell) = match req {
        LiveRequest::Config(c) => {
            c.config.config.validate().map_err(ApiError::validation)?;
            (c.config, c.cell)
        }
        LiveRequest::Run(r) => (build_config_from_request(&r)?.into(), r.cell),
    };
    let cell = state.cell_of_run(cell, &read.config).await?;
    if from_preset {
        read = fit_to_tool(&cell.cell, read.config).into();
    }
    check_config(&state, &cell.cell, &read.config)?;
    if runner_kind(&read.config) == RunnerKind::PoseReach {
        return Err(ApiError::bad_request(
            "live mode does not support pose-reach (G1) scenarios: their scene needs the seeded \
             draw, which is only known after the run; use Run simulation",
        ));
    }
    let live_id = {
        let mut lives = state.lives.lock().expect("lives lock");
        // A client that never opened its stream must not hold a place for ever.
        lives.retain(|_, slot| {
            slot.pending.is_none() || slot.created.elapsed() < state.live_pending_ttl
        });
        if lives.len() >= MAX_LIVE_RUNS {
            return Err(ApiError {
                status: StatusCode::TOO_MANY_REQUESTS,
                error: format!("{MAX_LIVE_RUNS} live runs are already open; stop one first"),
                validation_errors: None,
            });
        }
        let id = state.alloc_id("live");
        lives.insert(
            id.clone(),
            LiveSlot {
                pending: Some((read, cell)),
                cancel: CancelFlag::default(),
                created: Instant::now(),
            },
        );
        id
    };
    Ok(Json(LiveStarted {
        events_url: format!("/api/live/{live_id}/events"),
        live_id,
    }))
}

/// `DELETE /api/live/{id}`: cancel the run. A run that never started is dropped at once; a
/// running one stops at its next step and then frees its entry.
pub(crate) async fn cancel_live_handler(
    State(state): State<AppState>,
    Path(id): Path<String>,
) -> Result<StatusCode, ApiError> {
    let mut lives = state.lives.lock().expect("lives lock");
    let slot = lives
        .get(&id)
        .ok_or_else(|| ApiError::not_found(format!("unknown live run `{id}`")))?;
    slot.cancel.cancel();
    if slot.pending.is_some() {
        lives.remove(&id);
    }
    Ok(StatusCode::NO_CONTENT)
}

pub(crate) async fn live_events_handler(
    State(state): State<AppState>,
    Path(id): Path<String>,
) -> Result<Sse<impl Stream<Item = Result<Event, Infallible>>>, ApiError> {
    let ((cfg, cell), cancel) = {
        let mut lives = state.lives.lock().expect("lives lock");
        let slot = lives
            .get_mut(&id)
            .ok_or_else(|| ApiError::not_found(format!("unknown live run `{id}`")))?;
        let pending = slot.pending.take().ok_or_else(|| ApiError {
            status: StatusCode::CONFLICT,
            error: format!("live run `{id}` already has an event stream"),
            validation_errors: None,
        })?;
        (pending, slot.cancel.clone())
    };
    let (tx, rx) = mpsc::channel::<Event>(64);
    // The simulation is CPU-bound: a blocking thread, never an async worker. It ends when the
    // run does, or when the receiver is gone (client disconnected) or `cancel` is set.
    tokio::task::spawn_blocking(move || {
        let outcome = drive(&state, &id, &cell.cell, cfg, cancel, &tx);
        // Free the entry first so a client seeing the stream end can rely on it being gone.
        state.lives.lock().expect("lives lock").remove(&id);
        if let Err(message) = outcome {
            let _ = tx.blocking_send(json_event(
                "run_error",
                &serde_json::json!({ "error": message }),
            ));
        }
    });
    let stream = futures_util::stream::unfold(rx, |mut rx| async move {
        rx.recv().await.map(|ev| (Ok::<_, Infallible>(ev), rx))
    });
    Ok(Sse::new(stream).keep_alive(KeepAlive::default()))
}

fn json_event<T: Serialize>(name: &str, data: &T) -> Event {
    Event::default()
        .event(name)
        .json_data(data)
        .unwrap_or_else(|e| Event::default().event("run_error").data(e.to_string()))
}

/// `RunSummary` of a run with no steps yet (the `start` skeleton).
pub(crate) fn empty_summary() -> RunSummary {
    let zero = serde_json::json!({
        "total_steps": 0, "total_sim_time_s": 0.0, "total_wall_time_ms": 0.0,
        "saturation_fraction": 0.0, "min_manipulability": 0.0,
        "success": false, "failure_reasons": [],
    });
    serde_json::from_value(zero).expect("zero summary")
}

/// Scene and static geometry of the run, with no steps: what the Studio needs to draw the cell
/// before the first step arrives.
fn skeleton(
    state: &AppState,
    id: &str,
    cell: &Cell,
    read: &ReadConfig,
) -> Result<(Arc<CachedRun>, RunResponse), ApiError> {
    let cfg = &read.config;
    let log = ExperimentLog {
        schema_version: ExperimentLog::SCHEMA_VERSION,
        scenario_id: cfg.id.slug().to_owned(),
        fidelity: cfg.fidelity(),
        seed: cfg.seed,
        upstream_pins: String::new(),
        program: Some(PROGRAM.to_owned()),
        host_platform: Some(GoldenHashes::platform_key()),
        cell: Some(cell.id().clone()),
        tool: cell.tool().map(|t| t.id.clone()),
        config: serde_json::to_value(cfg.clone().with_stereo_height_limit())
            .map_err(ApiError::internal)?,
        files: Vec::new(),
        steps: Vec::new(),
        summary: empty_summary(),
        planned_path_world_m: Vec::new(),
    };
    let files = RunFiles::of(cfg, Some(&state.workpieces)).map_err(|e| ApiError::from_run(&e))?;
    let cached = build_cached_run(
        cell,
        read.clone(),
        log,
        &files,
        Vec::new(),
        RunReports::default(),
        Arc::clone(&state.workpieces),
    )
    .map_err(|e| ApiError::from_run(&e))?;
    let response = to_run_response(id.to_owned(), &cached)?;
    Ok((Arc::new(cached), response))
}

fn drive(
    state: &AppState,
    id: &str,
    cell: &Cell,
    read: ReadConfig,
    cancel: CancelFlag,
    tx: &mpsc::Sender<Event>,
) -> Result<(), String> {
    let (scene, response) = skeleton(state, id, cell, &read).map_err(|e| e.error)?;
    let cfg = &read.config;
    let dt_s = cfg.dt_s;
    let camera_period_ms = 1000.0 / cfg.timing.camera_fps.max(1.0);
    let start = serde_json::json!({
        "live_id": id,
        "response": response,
        "dt_s": dt_s,
        "n_steps": (cfg.duration_s / dt_s).round().max(1.0),
        "camera_period_ms": camera_period_ms,
        "frame_min_interval_ms": FRAME_MIN_INTERVAL_MS,
    });
    if tx.blocking_send(json_event("start", &start)).is_err() {
        return Ok(());
    }
    let mut sink = LiveSink {
        tx: tx.clone(),
        cancel,
        scene,
        live_id: id.to_owned(),
        clock: Instant::now(),
        dt_s,
        camera_period_ms,
        encode: Arc::new(EncodeStats::default()),
        encoder: None,
        last_frame_ms: None,
        over_budget_steps: 0,
        last_sim_end_ms: 0.0,
    };
    let result = run_and_cache(state, cell, read, &mut sink);
    // A frame still encoding belongs before `done`, not after it.
    sink.finish_encoding();
    match result {
        Ok((run_id, cached)) => {
            let done = serde_json::json!({
                "run_id": run_id,
                "summary": cached.log.summary,
                "steps": cached.log.steps.len(),
                "rtf": sink.rtf(sink.last_sim_end_ms),
                "over_budget_steps": sink.over_budget_steps,
                "encode_total_ms": sink.encode.total_ms(),
                "encoded_frames": sink.encode.frames.load(Ordering::SeqCst),
            });
            let _ = tx.blocking_send(json_event("done", &done));
            Ok(())
        }
        Err(RunFailure::Cancelled) => Ok(()),
        Err(RunFailure::Api(e)) => Err(e.error),
    }
}

/// Pipeline cost of one step, from its per-stage wall times: perception (understand, detect,
/// track) plus control. `None` when the step ran no perception stage or the runner does not
/// split it from the render (`capture`), where it cannot be told apart from the simulator.
pub fn pipeline_ms(t: &StageWallMs) -> Option<f64> {
    if t.capture.is_some() {
        return None;
    }
    let perception = [t.understand, t.detect, t.track];
    if perception.iter().all(Option::is_none) {
        return None;
    }
    Some(perception.iter().flatten().sum::<f64>() + t.control.unwrap_or(0.0))
}

/// Measured real-time standing of the run when a step was emitted.
#[derive(Debug, Serialize)]
pub(crate) struct LiveStepStats {
    /// Simulated seconds per wall second so far, at most 1.0 because a fast pipeline is
    /// paced down to real time.
    rtf: f64,
    /// How far emission runs behind simulated time (ms); 0 while the run keeps up.
    lag_ms: f64,
    /// Camera frame period of the scenario (ms).
    camera_period_ms: f64,
    /// Perception + control wall time of this step (ms), see [`pipeline_ms`].
    pipeline_ms: Option<f64>,
    /// Simulated camera render wall time of this step (ms): simulator cost, not pipeline.
    render_ms: Option<f64>,
    /// The step's perception + control time exceeded the camera period.
    over_budget: bool,
    /// Wall time spent PNG-encoding frames so far (ms). Encoding runs on its own thread, so
    /// it is in none of the figures above; it still shares the host's CPU.
    encode_total_ms: f64,
}

#[derive(Serialize)]
struct StepEvent<'a> {
    record: &'a StepRecord,
    link_keyframe: Vec<[f32; 3]>,
    link_sample: Vec<f32>,
    live: LiveStepStats,
}

#[derive(Serialize)]
struct FrameEvent<'a> {
    run_id: &'a str,
    step_index: usize,
    sim_time_s: f64,
    camera: &'static str,
    source: &'static str,
    width: u32,
    height: u32,
    png_base64: String,
    overlay: OverlaySnapshot2D,
    /// PNG encoding and base64 time of this frame (ms).
    encode_ms: f64,
}

/// Frames encoded so far and the time that took, shared with the encoder threads.
#[derive(Default)]
struct EncodeStats {
    micros: AtomicU64,
    frames: AtomicUsize,
}

impl EncodeStats {
    fn total_ms(&self) -> f64 {
        self.micros.load(Ordering::SeqCst) as f64 / 1000.0
    }
}

struct LiveSink {
    tx: mpsc::Sender<Event>,
    cancel: CancelFlag,
    scene: Arc<CachedRun>,
    live_id: String,
    clock: Instant,
    dt_s: f64,
    camera_period_ms: f64,
    encode: Arc<EncodeStats>,
    /// The thread encoding the latest frame; a new frame is skipped while it runs.
    encoder: Option<std::thread::JoinHandle<()>>,
    last_frame_ms: Option<f64>,
    over_budget_steps: usize,
    last_sim_end_ms: f64,
}

impl LiveSink {
    fn wall_ms(&self) -> f64 {
        self.clock.elapsed().as_secs_f64() * 1000.0
    }

    fn rtf(&self, sim_end_ms: f64) -> f64 {
        let wall = self.wall_ms();
        if wall <= 0.0 || sim_end_ms <= 0.0 {
            1.0
        } else {
            (sim_end_ms / wall).min(1.0)
        }
    }

    fn finish_encoding(&mut self) {
        if let Some(handle) = self.encoder.take() {
            let _ = handle.join();
        }
    }

    /// Encode `image` on its own thread so the simulation (and its pacing) never waits for
    /// PNG and base64 work; the thread sends the `frame` event itself.
    fn spawn_frame(&mut self, step: &StepRecord, image: &Image<u8>) {
        self.finish_encoding();
        let (width, height) = (image.width() as u32, image.height() as u32);
        let image = image.clone();
        let overlay = step.overlay.clone().unwrap_or(OverlaySnapshot2D {
            width,
            height,
            polylines: Vec::new(),
            points: Vec::new(),
        });
        let (tx, stats, live_id) = (
            self.tx.clone(),
            Arc::clone(&self.encode),
            self.live_id.clone(),
        );
        let (step_index, sim_time_s) = (step.step, step.sim_time_s);
        self.encoder = Some(std::thread::spawn(move || {
            let t0 = Instant::now();
            let Ok(png_base64) = encode_gray_png_base64(&image) else {
                return;
            };
            let encode_ms = t0.elapsed().as_secs_f64() * 1000.0;
            stats
                .micros
                .fetch_add((encode_ms * 1000.0) as u64, Ordering::SeqCst);
            stats.frames.fetch_add(1, Ordering::SeqCst);
            let frame = FrameEvent {
                run_id: &live_id,
                step_index,
                sim_time_s,
                camera: "eih",
                source: "tracker_input",
                width,
                height,
                png_base64,
                overlay,
                encode_ms,
            };
            let _ = tx.blocking_send(json_event("frame", &frame));
        }));
    }
}

impl StepSink for LiveSink {
    fn on_step(&mut self, step: &StepRecord, image: Option<&Image<u8>>) -> ControlFlow<()> {
        if self.cancel.is_cancelled() || self.tx.is_closed() {
            return ControlFlow::Break(());
        }
        // Emission follows simulated time: sleep until this step's simulated end has also
        // elapsed on the wall clock. Behind schedule, emit at once.
        let sim_end_ms = (step.sim_time_s + self.dt_s) * 1000.0;
        let ahead_ms = sim_end_ms - self.wall_ms();
        if ahead_ms > 0.0 {
            std::thread::sleep(Duration::from_secs_f64(ahead_ms / 1000.0));
        }
        self.last_sim_end_ms = sim_end_ms;
        let wall = self.wall_ms();

        let stages = step.timing.stage_wall_ms.as_ref();
        let pipeline = stages.and_then(pipeline_ms);
        let over_budget = pipeline.is_some_and(|p| p > self.camera_period_ms);
        self.over_budget_steps += usize::from(over_budget);
        let event = StepEvent {
            record: step,
            link_keyframe: link_keyframe(&self.scene, &step.q),
            link_sample: link_sample(&self.scene, &step.q),
            live: LiveStepStats {
                rtf: self.rtf(sim_end_ms),
                lag_ms: (wall - sim_end_ms).max(0.0),
                camera_period_ms: self.camera_period_ms,
                pipeline_ms: pipeline,
                render_ms: stages.and_then(|t| t.render),
                over_budget,
                encode_total_ms: self.encode.total_ms(),
            },
        };
        if self.tx.blocking_send(json_event("step", &event)).is_err() {
            return ControlFlow::Break(());
        }

        if let Some(image) = image {
            let due = self
                .last_frame_ms
                .is_none_or(|last| wall - last >= FRAME_MIN_INTERVAL_MS);
            let busy = self.encoder.as_ref().is_some_and(|h| !h.is_finished());
            if due && !busy {
                self.last_frame_ms = Some(wall);
                self.spawn_frame(step, image);
            }
        }
        ControlFlow::Continue(())
    }
}
