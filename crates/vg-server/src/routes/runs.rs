//! Scenarios, runs, scene preview and per-step frames.

use std::sync::Arc;

use axum::Json;
use axum::extract::{Path, Query, State};
use serde::Deserialize;
use vg_core::CellId;
use vg_eval::{
    ScenarioCategory, ScenarioConfig, ScenarioDescriptor, ScenarioId, editable_preset, fit_to_tool,
    list_scenarios, with_editable_fields,
};

use crate::cells::StudioCell;
use crate::error::{ApiError, ApiJson};
use crate::render::{build_frame_response, build_stereo_frame_response};
use crate::saved_log::SavedLog;
use crate::scene::build_preview_scene;
use crate::state::{AppState, FrameCamera, check_config, check_seed, execute_and_cache};
use crate::wire::{
    CellQuery, ConfigPayloadRequest, DrawnRun, FrameQuery, FrameResponse, LoggedRun,
    PreviewSceneResponse, RunRequest, RunResponse, SavedRun, StereoFrameQuery, StereoFrameResponse,
};

/// The preset that the request names, with its changes. The caller fits it to the tool of the cell
/// with [`fit_to_tool`] once it knows the cell.
pub(crate) fn build_config_from_request(req: &RunRequest) -> Result<ScenarioConfig, ApiError> {
    let id = ScenarioId::from_slug(&req.scenario)
        .ok_or_else(|| ApiError::bad_request(format!("unknown scenario `{}`", req.scenario)))?;
    Ok(req.overrides().build(id)?)
}

pub(crate) async fn health() -> Json<serde_json::Value> {
    Json(serde_json::json!({
        "status": "ok",
        "service": "vg-server",
        "version": env!("CARGO_PKG_VERSION"),
    }))
}

/// Query of `GET /api/scenarios`.
#[derive(Debug, Default, Deserialize)]
pub(crate) struct ScenarioListQuery {
    /// `regression` also lists the regression-set presets hidden from the Studio.
    include: Option<String>,
}

pub(crate) async fn scenarios(Query(q): Query<ScenarioListQuery>) -> Json<Vec<ScenarioDescriptor>> {
    let with_regression = q.include.as_deref() == Some("regression");
    Json(
        list_scenarios()
            .into_iter()
            .filter(|d| with_regression || d.category == ScenarioCategory::Showcase)
            .collect(),
    )
}

/// `GET /api/scenarios/{slug}/config`: the preset, with the geometry it gets in the cell of the
/// query ([`CellQuery`]) written out.
pub(crate) async fn scenario_config_handler(
    State(state): State<AppState>,
    Path(slug): Path<String>,
    Query(q): Query<CellQuery>,
) -> Result<Json<ScenarioConfig>, ApiError> {
    let id = ScenarioId::from_slug(&slug)
        .ok_or_else(|| ApiError::not_found(format!("unknown scenario `{slug}`")))?;
    let cell = match (q.cell, q.content_hash) {
        (Some(name), Some(content_hash)) => Some(CellId { name, content_hash }),
        (None, None) => None,
        _ => {
            return Err(ApiError::bad_request(
                "`cell` and `content_hash` belong together: give both or neither",
            ));
        }
    };
    let cell = state.cell(cell).await?;
    let cfg = editable_preset(&cell.cell, id).map_err(|e| ApiError::from_run(&e))?;
    Ok(Json(cfg))
}

pub(crate) async fn run_handler(
    State(state): State<AppState>,
    ApiJson(req): ApiJson<RunRequest>,
) -> Result<Json<RunResponse>, ApiError> {
    let cfg = build_config_from_request(&req)?;
    let cell = state.cell(req.cell).await?;
    let cfg = fit_to_tool(&cell.cell, cfg);
    run(state, cell, cfg).await
}

async fn run(
    state: AppState,
    cell: Arc<StudioCell>,
    cfg: ScenarioConfig,
) -> Result<Json<RunResponse>, ApiError> {
    let jobs = state.jobs.clone();
    let resp = jobs
        .run(move |cancel| execute_and_cache(&state, &cell.cell, cfg, cancel))
        .await?;
    Ok(Json(resp))
}

pub(crate) async fn run_config_handler(
    State(state): State<AppState>,
    ApiJson(req): ApiJson<ConfigPayloadRequest>,
) -> Result<Json<RunResponse>, ApiError> {
    req.config.validate().map_err(ApiError::validation)?;
    let cell = state.cell(req.cell).await?;
    run(state, cell, req.config).await
}

/// `GET /api/runs/{run_id}`: the full response of a cached run, as `POST /api/run` returned it.
/// The Studio fetches it when a live run ends.
pub(crate) async fn run_response_handler(
    State(state): State<AppState>,
    Path(run_id): Path<String>,
) -> Result<Json<RunResponse>, ApiError> {
    let cached = state.cached_run(&run_id)?;
    let resp = tokio::task::spawn_blocking(move || crate::scene::to_run_response(run_id, &cached))
        .await
        .map_err(ApiError::internal)??;
    Ok(Json(resp))
}

/// `GET /api/saved-run`: the run that the Studio opens with, or `null` if the server was started
/// without a log.
pub(crate) async fn saved_run_handler(
    State(state): State<AppState>,
) -> Result<Json<Option<SavedRun>>, ApiError> {
    let run = match state.saved_log.clone() {
        None => return Ok(Json(None)),
        Some(SavedLog::LogOnly(run)) => SavedRun::LogOnly(Box::new(LoggedRun::clone(&run))),
        Some(SavedLog::Drawn { run_id, no_repeat }) => {
            let Json(run) = run_response_handler(State(state), Path(run_id)).await?;
            SavedRun::Drawn(Box::new(DrawnRun { run, no_repeat }))
        }
    };
    Ok(Json(Some(run)))
}

/// `POST /api/read-config`: the configuration as the server reads it, with every omitted
/// optional field at its default and the geometry the runner would choose written out, as
/// [`scenario_config_handler`] does for a preset. Not validated: the Editor's form needs a complete
/// configuration, also one it is about to repair. Only a seed that the page would round is refused.
pub(crate) async fn read_config_handler(
    State(state): State<AppState>,
    ApiJson(req): ApiJson<ConfigPayloadRequest>,
) -> Result<Json<ScenarioConfig>, ApiError> {
    check_seed("seed", req.config.seed)?;
    let cell = state.cell(req.cell).await?;
    let cfg = with_editable_fields(&cell.cell, req.config).map_err(|e| ApiError::from_run(&e))?;
    Ok(Json(cfg))
}

pub(crate) async fn preview_scene_handler(
    State(state): State<AppState>,
    ApiJson(req): ApiJson<ConfigPayloadRequest>,
) -> Result<Json<PreviewSceneResponse>, ApiError> {
    req.config.validate().map_err(ApiError::validation)?;
    let cfg = req.config;
    let cell = state.cell(req.cell).await?;
    check_config(&state, &cell.cell, &cfg)?;
    let previews = state.previews.clone();
    let resp = previews
        .run(move |_| build_preview_scene(&cell.cell, &cfg, &state.workpieces))
        .await?;
    Ok(Json(resp))
}

pub(crate) async fn frame_handler(
    State(state): State<AppState>,
    Path((run_id, step_index)): Path<(String, usize)>,
    Query(query): Query<FrameQuery>,
) -> Result<Json<FrameResponse>, ApiError> {
    let cached = state.cached_run(&run_id)?;
    let camera = FrameCamera::parse(query.camera.as_deref())?;

    // Rendering and PNG encoding are CPU-bound: keep them off the async workers.
    let resp = tokio::task::spawn_blocking(move || {
        build_frame_response(&cached, run_id, step_index, step_index, camera, true)
    })
    .await
    .map_err(ApiError::internal)??;
    // The image may have made the run larger.
    state.runs.lock().expect("runs lock").evict();
    Ok(Json(resp))
}

pub(crate) async fn stereo_frame_handler(
    State(state): State<AppState>,
    Path((run_id, step_index)): Path<(String, usize)>,
    Query(query): Query<StereoFrameQuery>,
) -> Result<Json<StereoFrameResponse>, ApiError> {
    let cached = state.cached_run(&run_id)?;
    let rig = query.rig.unwrap_or_else(|| "eih".to_owned());

    let resp = tokio::task::spawn_blocking(move || {
        build_stereo_frame_response(&cached, run_id, step_index, &rig)
    })
    .await
    .map_err(ApiError::internal)??;
    state.runs.lock().expect("runs lock").evict();
    Ok(Json(resp))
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
        let pinned = include_str!("../../tests/fixtures/run_request_configs.jsonl");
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
