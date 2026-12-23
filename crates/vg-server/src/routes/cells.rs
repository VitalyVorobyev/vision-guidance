//! The list of cells, and what belongs to one cell: its robot, link meshes and textures.
//!
//! The URL names the cell by name and content hash ([`crate::cells::cell_url`]). No path of a
//! request is ever made into a file path: cells and files are looked up among those that were
//! read and checked.

use std::sync::Arc;

use axum::Json;
use axum::extract::{Path, State};
use axum::http::{HeaderMap, HeaderValue, StatusCode, header};
use axum::response::{IntoResponse, Response};
use vg_core::{CellId, fnv1a64};
use vg_eval::{InstallRoot, install_root};
use vg_sim::{BUILT_IN_ROBOT_JSON, Cell};

use crate::ROBOT_MESH_SETUP_COMMAND;
use crate::cells::{StudioCell, cell_url};
use crate::error::ApiError;
use crate::glb;
use crate::state::AppState;
use crate::wire::{CellList, RobotInfo, RobotVisualInfo};

/// Largest licence text of a robot that is sent.
const MAX_LICENSE_BYTES: u64 = 1024 * 1024;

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
    // The first mesh that is there and cannot be used.
    let mut unusable = None;
    for visual in &manifest.visuals {
        let file = state
            .cells
            .robot_file(cell, &visual.mesh, &state.robot_assets_dir);
        let bytes = match file {
            Some(file) => on_a_blocking_thread(move || glb::check_file(&file)).await?,
            None => Ok(0),
        };
        let bytes = bytes.unwrap_or_else(|why| {
            unusable.get_or_insert(mesh_problem(&visual.mesh, &why));
            0
        });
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
        meshes_hint: unusable.unwrap_or_else(|| meshes_hint(state, cell)),
        license: serde_json::to_value(&manifest.license).map_err(ApiError::internal)?,
        source: serde_json::to_value(&manifest.source).map_err(ApiError::internal)?,
    };
    // Availability changes when the meshes are provisioned: never cache it.
    Ok(([(header::CACHE_CONTROL, "no-store")], Json(info)).into_response())
}

fn mesh_problem(mesh: &str, why: &str) -> String {
    format!("The mesh `{mesh}` {why}.")
}

async fn on_a_blocking_thread<T: Send + 'static>(
    work: impl FnOnce() -> T + Send + 'static,
) -> Result<T, ApiError> {
    tokio::task::spawn_blocking(work)
        .await
        .map_err(ApiError::internal)
}

/// The same for the robot of the built-in cell, whose meshes a release has and a source checkout
/// fetches.
fn built_in_meshes_hint(root: &InstallRoot) -> String {
    match root {
        InstallRoot::Checkout(_) => format!("Run {ROBOT_MESH_SETUP_COMMAND} and reload."),
        InstallRoot::Package(_) | InstallRoot::Missing(_) => {
            "They come with the release: unpack it again and reload.".to_owned()
        }
    }
}

/// What to do when meshes of the robot of `cell` are missing or do not load.
fn meshes_hint(state: &AppState, cell: &Cell) -> String {
    if cell.id() == state.cells.built_in().cell.id() {
        built_in_meshes_hint(install_root())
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
    let license = path == "LICENSE";
    let content_type = if license {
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
    let read = move || {
        if license {
            glb::read_limited(&file, MAX_LICENSE_BYTES)
        } else {
            glb::read(&file)
        }
    };
    let content = on_a_blocking_thread(read).await?;
    let bytes = content.map_err(|why| ApiError::not_found(mesh_problem(&path, &why)))?;
    Ok(send(bytes, content_type, &headers))
}

/// Stored by the browser, revalidated by ETag: a rebuilt mesh is picked up at once and an
/// unchanged one costs a 304 instead of megabytes.
fn send(bytes: Vec<u8>, content_type: &'static str, headers: &HeaderMap) -> Response {
    let etag = format!("\"{:x}-{:016x}\"", bytes.len(), fnv1a64(&bytes));
    let unchanged = headers
        .get(header::IF_NONE_MATCH)
        .and_then(|v| v.to_str().ok())
        .is_some_and(|v| v.split(',').any(|tag| tag.trim() == etag));
    let caching = [
        (header::CACHE_CONTROL, "no-cache".to_owned()),
        (header::ETAG, etag),
    ];
    if unchanged {
        return (StatusCode::NOT_MODIFIED, caching).into_response();
    }
    ([(header::CONTENT_TYPE, content_type)], caching, bytes).into_response()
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_release_is_not_told_to_run_a_script_that_it_does_not_have() {
        let checkout = built_in_meshes_hint(&InstallRoot::Checkout("a".into()));
        assert!(checkout.contains(ROBOT_MESH_SETUP_COMMAND));
        let release = built_in_meshes_hint(&InstallRoot::Package("a".into()));
        assert!(!release.contains("scripts/"), "{release}");
    }
}
