//! Robot manifest and link-mesh assets.

use std::path::{Path as FsPath, PathBuf};

use axum::Json;
use axum::extract::{Path, State};
use axum::http::{HeaderMap, HeaderValue, StatusCode, header};
use axum::response::{IntoResponse, Response};
use vg_sim::{BUILT_IN_ROBOT_JSON, Cell};

use crate::error::ApiError;
use crate::state::AppState;
use crate::wire::{RobotInfo, RobotVisualInfo};
use crate::{ROBOT_ASSETS_URL, ROBOT_MESH_SETUP_COMMAND};

/// Folder of the robot's meshes within the server's robot assets: the folder that holds the
/// manifest named by the cell file.
fn robot_dir(assets: &FsPath, cell: &Cell) -> PathBuf {
    let manifest = FsPath::new(&cell.spec().scene.robots[0].manifest);
    let folder = manifest.parent().and_then(FsPath::file_name);
    assets.join(folder.unwrap_or_default())
}

pub(crate) async fn robot_info_handler(
    State(state): State<AppState>,
) -> Result<Response, ApiError> {
    let cell = Cell::built_in();
    let manifest = cell.robot_manifest();
    let robot_dir = robot_dir(&state.robot_assets_dir, cell);
    let mut visuals = Vec::new();
    for visual in &manifest.visuals {
        let bytes = tokio::fs::metadata(robot_dir.join(&visual.mesh))
            .await
            .ok()
            .filter(std::fs::Metadata::is_file)
            .map_or(0, |m| m.len());
        visuals.push(RobotVisualInfo {
            link: visual.link.clone(),
            mesh: visual.mesh.clone(),
            available: bytes > 0,
            bytes,
        });
    }
    let info = RobotInfo {
        id: cell.spec().roles.robot.clone(),
        name: manifest.name.clone(),
        base_link: manifest.base_link.clone(),
        tcp_link: manifest.tcp_link.clone(),
        assets_url: ROBOT_ASSETS_URL.to_owned(),
        meshes_available: !visuals.is_empty() && visuals.iter().all(|v| v.available),
        visuals,
        setup_command: ROBOT_MESH_SETUP_COMMAND.to_owned(),
        license: serde_json::to_value(&manifest.license).map_err(ApiError::internal)?,
        source: serde_json::to_value(&manifest.source).map_err(ApiError::internal)?,
    };
    // Availability changes when the meshes are provisioned: never cache it.
    Ok(([(header::CACHE_CONTROL, "no-store")], Json(info)).into_response())
}

/// Serve one manifest-relative robot file. Only `robot.json`, `LICENSE` and the meshes
/// named by the manifest's `visuals` are served: the request path is matched against that
/// list and never used to build a filesystem path, so it cannot escape the assets directory.
pub(crate) async fn robot_asset_handler(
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
            BUILT_IN_ROBOT_JSON,
        )
            .into_response());
    }
    let cell = Cell::built_in();
    let mut visuals = cell.robot_manifest().visuals.iter();
    let (relative, content_type) = if path == "LICENSE" {
        ("LICENSE".to_owned(), "text/plain; charset=utf-8")
    } else if let Some(visual) = visuals.find(|v| v.mesh == path) {
        (visual.mesh.clone(), "model/gltf-binary")
    } else {
        return Err(ApiError::not_found(format!("no robot asset `{path}`")));
    };

    let file = robot_dir(&state.robot_assets_dir, cell).join(&relative);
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
