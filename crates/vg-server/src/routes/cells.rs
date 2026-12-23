//! The list of cells, and what belongs to one cell: its robot, link meshes and textures.
//!
//! The URL names the cell by name and content hash ([`crate::cells::cell_url`]). No path of a
//! request is ever made into a file path: cells and files are looked up among those that were
//! read and checked.

use std::path::Path as FsPath;
use std::sync::Arc;

use axum::Json;
use axum::extract::{Path, State};
use axum::http::{HeaderMap, HeaderValue, StatusCode, header};
use axum::response::{IntoResponse, Response};
use vg_core::CellId;
use vg_sim::{BUILT_IN_ROBOT_JSON, Cell};

use crate::ROBOT_MESH_SETUP_COMMAND;
use crate::cells::{StudioCell, cell_url};
use crate::error::ApiError;
use crate::state::AppState;
use crate::wire::{CellList, RobotInfo, RobotVisualInfo};

/// `GET /api/cells`: reads the cell folder again.
pub(crate) async fn cells_handler(
    State(state): State<AppState>,
) -> Result<([(header::HeaderName, &'static str); 1], Json<CellList>), ApiError> {
    let cells = Arc::clone(&state.cells);
    let list = tokio::task::spawn_blocking(move || cells.list())
        .await
        .map_err(ApiError::internal)?;
    Ok(([(header::CACHE_CONTROL, "no-store")], Json(list)))
}

/// The cell that a URL names. A cell that is not there is a missing page, not a wrong request.
async fn cell_of_url(
    state: &AppState,
    name: String,
    content_hash: String,
) -> Result<Arc<StudioCell>, ApiError> {
    let id = CellId { name, content_hash };
    state.cell(Some(id)).await.map_err(|e| ApiError {
        status: StatusCode::NOT_FOUND,
        ..e
    })
}

/// `GET /api/robot`: the robot of the built-in cell.
pub(crate) async fn built_in_robot_handler(
    State(state): State<AppState>,
) -> Result<Response, ApiError> {
    robot_info(&state, &state.cells.built_in().cell).await
}

/// `GET /api/cells/{name}/{content_hash}/robot`.
pub(crate) async fn robot_info_handler(
    State(state): State<AppState>,
    Path((name, hash)): Path<(String, String)>,
) -> Result<Response, ApiError> {
    let cell = cell_of_url(&state, name, hash).await?;
    robot_info(&state, &cell.cell).await
}

async fn robot_info(state: &AppState, cell: &Cell) -> Result<Response, ApiError> {
    let manifest = cell.robot_manifest();
    let mut visuals = Vec::new();
    for visual in &manifest.visuals {
        let file = state
            .cells
            .robot_file(cell, &visual.mesh, &state.robot_assets_dir);
        let bytes = match file {
            Some(file) => tokio::fs::metadata(file).await.map_or(0, |m| m.len()),
            None => 0,
        };
        visuals.push(RobotVisualInfo {
            link: visual.link.clone(),
            mesh: visual.mesh.clone(),
            available: bytes > 0,
            bytes,
        });
    }
    let meshes_available = !visuals.is_empty() && visuals.iter().all(|v| v.available);
    let info = RobotInfo {
        id: cell.spec().roles.robot.clone(),
        name: manifest.name.clone(),
        base_link: manifest.base_link.clone(),
        tcp_link: manifest.tcp_link.clone(),
        assets_url: format!("{}robot/assets/", cell_url(cell.id())),
        meshes_available,
        visuals,
        meshes_hint: meshes_hint(state, cell),
        license: serde_json::to_value(&manifest.license).map_err(ApiError::internal)?,
        source: serde_json::to_value(&manifest.source).map_err(ApiError::internal)?,
    };
    // Availability changes when the meshes are provisioned: never cache it.
    Ok(([(header::CACHE_CONTROL, "no-store")], Json(info)).into_response())
}

/// What to do when meshes of the robot of `cell` are missing or do not load.
fn meshes_hint(state: &AppState, cell: &Cell) -> String {
    if cell.id() == state.cells.built_in().cell.id() {
        format!("Run {ROBOT_MESH_SETUP_COMMAND} and reload.")
    } else if cell.robot_manifest().visuals.is_empty() {
        "The robot's manifest names none (`visuals`).".to_owned()
    } else {
        "Put the files that the robot's manifest names (`visuals`) into the cell folder and \
         reload."
            .to_owned()
    }
}

/// Serve one manifest-relative robot file. Only `robot.json`, `LICENSE` and the meshes
/// named by the manifest's `visuals` are served: the request path is matched against that
/// list and never used to build a filesystem path, so it cannot escape the robot's folder.
pub(crate) async fn robot_asset_handler(
    State(state): State<AppState>,
    Path((name, hash, path)): Path<(String, String, String)>,
    headers: HeaderMap,
) -> Result<Response, ApiError> {
    let cell = cell_of_url(&state, name, hash).await?;
    let cell = &cell.cell;
    let manifest = cell.robot_manifest();
    if path == "robot.json" {
        let text = if cell.id() == state.cells.built_in().cell.id() {
            BUILT_IN_ROBOT_JSON.to_owned()
        } else {
            serde_json::to_string_pretty(manifest).map_err(ApiError::internal)?
        };
        return Ok((
            [
                (header::CONTENT_TYPE, "application/json"),
                (header::CACHE_CONTROL, "no-cache"),
            ],
            text,
        )
            .into_response());
    }
    let content_type = if path == "LICENSE" {
        "text/plain; charset=utf-8"
    } else if manifest.visuals.iter().any(|v| v.mesh == path) {
        "model/gltf-binary"
    } else {
        return Err(ApiError::not_found(format!("no robot asset `{path}`")));
    };
    let file = state
        .cells
        .robot_file(cell, &path, &state.robot_assets_dir)
        .ok_or_else(|| {
            let hint = meshes_hint(&state, cell);
            ApiError::not_found(format!(
                "robot asset `{path}` is not on this server. {hint}"
            ))
        })?;
    send_file(&file, content_type, &headers).await
}

/// Stored by the browser, revalidated by ETag: a rebuilt mesh is picked up at once and an
/// unchanged one costs a 304 instead of megabytes.
async fn send_file(
    file: &FsPath,
    content_type: &'static str,
    headers: &HeaderMap,
) -> Result<Response, ApiError> {
    let unreadable = |_| ApiError::not_found("the robot asset cannot be read");
    let meta = tokio::fs::metadata(file).await.map_err(unreadable)?;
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
    let bytes = tokio::fs::read(file).await.map_err(unreadable)?;
    Ok((
        [(header::CONTENT_TYPE, HeaderValue::from_static(content_type))],
        caching,
        bytes,
    )
        .into_response())
}

/// `GET /api/cells/{name}/{content_hash}/textures/{file}`: albedo of the tabletop or the part.
pub(crate) async fn cell_texture_handler(
    State(state): State<AppState>,
    Path((name, hash, file)): Path<(String, String, String)>,
    headers: HeaderMap,
) -> Result<Response, ApiError> {
    let cell = cell_of_url(&state, name, hash).await?;
    let png = tokio::task::spawn_blocking(move || cell.texture_png(&file).map(<[u8]>::to_vec))
        .await
        .map_err(ApiError::internal)??;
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
