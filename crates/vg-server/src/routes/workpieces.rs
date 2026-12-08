//! Display meshes of the 3D workpieces (`assets/workpieces/<asset>/<asset>.glb`).

use axum::extract::{Path, State};
use axum::http::{HeaderMap, HeaderValue, StatusCode, header};
use axum::response::{IntoResponse, Response};
use vg_core::WorkpieceAssetId;

use crate::error::ApiError;
use crate::state::AppState;

/// Serve `GET /api/workpieces/{asset}/model.glb`. The asset is matched against the known
/// workpieces and the file name is fixed, so the request never builds a free path.
pub(crate) async fn workpiece_asset_handler(
    State(state): State<AppState>,
    Path((asset, file)): Path<(String, String)>,
    headers: HeaderMap,
) -> Result<Response, ApiError> {
    let id = WorkpieceAssetId::from_slug(&asset)
        .ok_or_else(|| ApiError::not_found(format!("no workpiece `{asset}`")))?;
    if file != "model.glb" {
        return Err(ApiError::not_found(format!(
            "no workpiece file `{file}` (only `model.glb`)"
        )));
    }
    let path = state
        .workpiece_assets_dir
        .join(id.slug())
        .join(format!("{}.glb", id.slug()));
    let missing = || {
        ApiError::not_found(format!(
            "workpiece mesh `{}` is not on this server",
            path.display()
        ))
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
