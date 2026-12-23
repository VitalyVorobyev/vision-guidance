//! Robot manifest and link-mesh assets.

use axum::Json;
use axum::extract::{Path, State};
use axum::http::{HeaderMap, HeaderValue, StatusCode, header};
use axum::response::{IntoResponse, Response};
use vg_sim::{BUILT_IN_ROBOT_JSON, UR5E_ROBOT_ID};

use crate::error::ApiError;
use crate::state::AppState;
use crate::wire::{RobotInfo, RobotVisualInfo};
use crate::{ROBOT_ASSETS_URL, ROBOT_MESH_SETUP_COMMAND};

/// `(link, manifest-relative mesh path)` of every visual in the bundled manifest.
pub(crate) fn manifest_visuals(manifest: &serde_json::Value) -> Vec<(String, String)> {
    manifest["visuals"]
        .as_array()
        .map(|visuals| {
            visuals
                .iter()
                .filter_map(|v| {
                    Some((
                        v["link"].as_str()?.to_owned(),
                        v["mesh"].as_str()?.to_owned(),
                    ))
                })
                .collect()
        })
        .unwrap_or_default()
}

pub(crate) fn robot_manifest() -> Result<serde_json::Value, ApiError> {
    serde_json::from_str(BUILT_IN_ROBOT_JSON).map_err(ApiError::internal)
}

pub(crate) async fn robot_info_handler(
    State(state): State<AppState>,
) -> Result<Response, ApiError> {
    let manifest = robot_manifest()?;
    let robot_dir = state.robot_assets_dir.join(UR5E_ROBOT_ID);
    let mut visuals = Vec::new();
    for (link, mesh) in manifest_visuals(&manifest) {
        let bytes = tokio::fs::metadata(robot_dir.join(&mesh))
            .await
            .ok()
            .filter(std::fs::Metadata::is_file)
            .map_or(0, |m| m.len());
        visuals.push(RobotVisualInfo {
            link,
            mesh,
            available: bytes > 0,
            bytes,
        });
    }
    let text = |key: &str| manifest[key].as_str().unwrap_or_default().to_owned();
    let info = RobotInfo {
        id: UR5E_ROBOT_ID.to_owned(),
        name: text("name"),
        base_link: text("base_link"),
        tcp_link: text("tcp_link"),
        assets_url: ROBOT_ASSETS_URL.to_owned(),
        meshes_available: !visuals.is_empty() && visuals.iter().all(|v| v.available),
        visuals,
        setup_command: ROBOT_MESH_SETUP_COMMAND.to_owned(),
        license: manifest["license"].clone(),
        source: manifest["source"].clone(),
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
    let manifest = robot_manifest()?;
    let (relative, content_type) = if path == "LICENSE" {
        ("LICENSE".to_owned(), "text/plain; charset=utf-8")
    } else if let Some((_, mesh)) = manifest_visuals(&manifest)
        .into_iter()
        .find(|(_, mesh)| *mesh == path)
    {
        (mesh, "model/gltf-binary")
    } else {
        return Err(ApiError::not_found(format!("no robot asset `{path}`")));
    };

    let file = state.robot_assets_dir.join(UR5E_ROBOT_ID).join(&relative);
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
