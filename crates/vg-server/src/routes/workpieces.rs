//! Workpiece listing and display meshes: the built-ins (`assets/workpieces/<asset>/<asset>.glb`)
//! and the local workpieces of `--workpiece-dir` (`<dir>/<slug>/<slug>.glb`).

use axum::Json;
use axum::extract::{Path, State};
use axum::http::{HeaderMap, HeaderValue, StatusCode, header};
use axum::response::{IntoResponse, Response};
use vg_core::{WorkpieceEntry, WorkpieceRef};

use crate::error::ApiError;
use crate::state::AppState;

/// Serve `GET /api/workpieces`: the built-ins, then the local workpieces with a `model.json`.
/// The local directory may change while the server runs: never cache the list.
pub(crate) async fn workpieces_handler(State(state): State<AppState>) -> Response {
    let workpieces = std::sync::Arc::clone(&state.workpieces);
    let entries: Vec<WorkpieceEntry> = tokio::task::spawn_blocking(move || workpieces.entries())
        .await
        .unwrap_or_default();
    ([(header::CACHE_CONTROL, "no-store")], Json(entries)).into_response()
}

/// Serve `GET /api/workpieces/{asset}/model.glb`. The asset must be a built-in slug or a valid
/// local slug (`[a-z0-9_-]+`, never a path) and the file name is fixed, so the request never
/// builds a free path. Error messages name the slug, never a filesystem path.
pub(crate) async fn workpiece_asset_handler(
    State(state): State<AppState>,
    Path((asset, file)): Path<(String, String)>,
    headers: HeaderMap,
) -> Result<Response, ApiError> {
    let id = WorkpieceRef::parse(&asset).map_err(|e| ApiError::not_found(e.to_string()))?;
    if file != "model.glb" {
        return Err(ApiError::not_found(format!(
            "no workpiece file `{file}` (only `model.glb`)"
        )));
    }
    let missing = || ApiError::not_found(format!("workpiece mesh `{id}` is not on this server"));
    let path = match &id {
        WorkpieceRef::Builtin(b) => state
            .workpiece_assets_dir
            .join(b.slug())
            .join(format!("{}.glb", b.slug())),
        WorkpieceRef::Local(slug) => state.workpieces.local_glb_path(slug).ok_or_else(missing)?,
    };
    let meta = tokio::fs::metadata(&path).await.map_err(|_| missing())?;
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
    let bytes = tokio::fs::read(&path).await.map_err(|_| missing())?;
    Ok((
        [(
            header::CONTENT_TYPE,
            HeaderValue::from_static("model/gltf-binary"),
        )],
        caching,
        bytes,
    )
        .into_response())
}
