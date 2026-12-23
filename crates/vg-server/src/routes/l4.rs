//! L4 Tier C variant-transfer catalog, scenes, images and G6 handoff.

use axum::Json;
use axum::extract::{Path, State};
use axum::http::{HeaderMap, HeaderValue, StatusCode, header};
use axum::response::{IntoResponse, Response};
use serde::Deserialize;
use vg_core::CellId;
use vg_studies::{
    L4SceneInspection, L4StudyCatalog, build_g6_run_config_for_l4_scene, inspect_l4_scene,
    l4_catalog,
};

use crate::error::{ApiError, ApiJson};
use crate::state::{AppState, execute_and_cache};
use crate::wire::RunResponse;

#[derive(Deserialize)]
pub(crate) struct RunL4GuidanceRequest {
    scene_id: String,
    method: String,
    /// The study was made in the built-in cell; naming another one is an error.
    #[serde(default)]
    cell: Option<CellId>,
}

pub(crate) async fn l4_catalog_handler(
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

pub(crate) async fn l4_scene_handler(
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

pub(crate) async fn l4_image_handler(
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

pub(crate) async fn l4_run_guidance_handler(
    State(state): State<AppState>,
    ApiJson(req): ApiJson<RunL4GuidanceRequest>,
) -> Result<Json<RunResponse>, ApiError> {
    state
        .cells
        .require_built_in(req.cell.as_ref(), "A learned study")?;
    let ds = state.l4_dataset_dir.clone();
    let pr = state.l4_priors_dir.clone();
    let cfg = tokio::task::spawn_blocking(move || {
        build_g6_run_config_for_l4_scene(&ds, &pr, &req.scene_id, &req.method)
    })
    .await
    .map_err(ApiError::internal)?
    .map_err(|e| ApiError::bad_request(e.to_string()))?;
    let jobs = state.jobs.clone();
    let resp = jobs
        .run(move |cancel| execute_and_cache(&state, &state.cells.built_in().cell, cfg, cancel))
        .await?;
    Ok(Json(resp))
}
