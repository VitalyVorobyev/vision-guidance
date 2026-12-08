//! Local workpieces (`--workpiece-dir`): listing, display-mesh serving and a G7 run on a
//! temp-dir copy of the built-in dome model under another slug.

use std::path::PathBuf;

use axum::body::Body;
use axum::http::{Request, StatusCode};
use http_body_util::BodyExt;
use serde_json::{Value, json};
use tower::ServiceExt;
use vg_server::{AppState, build_router};

const SLUG: &str = "test_local_part";

/// `<tmp>/<SLUG>/model.json` (the dome model, `object_id` rewritten), removed on drop.
struct LocalDir(PathBuf);

impl LocalDir {
    fn new(tag: &str) -> Self {
        let root = std::env::temp_dir().join(format!(
            "vg-server-local-workpieces-{}-{tag}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&root);
        std::fs::create_dir_all(root.join(SLUG)).unwrap();
        let src = concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/../../assets/workpieces/dome_fixture/model.json"
        );
        let text = std::fs::read_to_string(src).unwrap().replace(
            "\"object_id\":\"dome_fixture\"",
            &format!("\"object_id\":\"{SLUG}\""),
        );
        std::fs::write(root.join(SLUG).join("model.json"), text).unwrap();
        Self(root)
    }

    fn path_text(&self) -> String {
        self.0.to_string_lossy().into_owned()
    }
}

impl Drop for LocalDir {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}

async fn send(app: &axum::Router, req: Request<Body>) -> (StatusCode, Vec<u8>) {
    let resp = app.clone().oneshot(req).await.unwrap();
    let status = resp.status();
    let body = resp
        .into_body()
        .collect()
        .await
        .unwrap()
        .to_bytes()
        .to_vec();
    (status, body)
}

async fn get(app: &axum::Router, uri: &str) -> (StatusCode, Vec<u8>) {
    send(app, Request::get(uri).body(Body::empty()).unwrap()).await
}

async fn post(app: &axum::Router, uri: &str, body: &Value) -> (StatusCode, Value) {
    let req = Request::post(uri)
        .header("content-type", "application/json")
        .body(Body::from(serde_json::to_vec(body).unwrap()))
        .unwrap();
    let (status, bytes) = send(app, req).await;
    (
        status,
        serde_json::from_slice(&bytes).unwrap_or(Value::Null),
    )
}

#[tokio::test]
async fn listing_names_builtins_and_local_models() {
    let dir = LocalDir::new("list");
    let app = build_router(AppState::new().with_workpiece_dir(&dir.0), None);
    let (status, body) = get(&app, "/api/workpieces").await;
    assert_eq!(status, StatusCode::OK);
    let list: Value = serde_json::from_slice(&body).unwrap();
    assert_eq!(
        list,
        json!([
            {"id": "dome_fixture", "title": "dome fixture", "builtin": true},
            {"id": "bead_snowflake", "title": "bead snowflake", "builtin": true},
            {"id": "turned_housing", "title": "turned housing", "builtin": true},
            {"id": SLUG, "title": "test local part", "builtin": false},
        ])
    );

    // Without a directory only the built-ins are listed.
    let app = build_router(AppState::new(), None);
    let (_, body) = get(&app, "/api/workpieces").await;
    let list: Value = serde_json::from_slice(&body).unwrap();
    assert_eq!(list.as_array().unwrap().len(), 3);
}

#[tokio::test]
async fn local_display_mesh_is_served_or_404_without_paths() {
    let dir = LocalDir::new("glb");
    let app = build_router(AppState::new().with_workpiece_dir(&dir.0), None);
    let uri = format!("/api/workpieces/{SLUG}/model.glb");
    let (status, body) = get(&app, &uri).await;
    assert_eq!(status, StatusCode::NOT_FOUND, "no GLB yet");
    let text = String::from_utf8(body).unwrap();
    assert!(text.contains(SLUG), "{text}");
    assert!(!text.contains(&dir.path_text()), "no path echo: {text}");

    std::fs::write(
        dir.0.join(SLUG).join(format!("{SLUG}.glb")),
        b"glTF-stand-in",
    )
    .unwrap();
    let (status, body) = get(&app, &uri).await;
    assert_eq!(status, StatusCode::OK);
    assert_eq!(body, b"glTF-stand-in");

    for bad in [
        "/api/workpieces/..%2Fx/model.glb",
        "/api/workpieces/Upper/model.glb",
        "/api/workpieces/other_part/model.glb",
        &format!("/api/workpieces/{SLUG}/model.json"),
    ] {
        let (status, body) = get(&app, bad).await;
        assert_eq!(status, StatusCode::NOT_FOUND, "{bad}");
        let text = String::from_utf8(body).unwrap();
        assert!(!text.contains(&dir.path_text()), "no path echo: {text}");
    }
}

#[tokio::test]
async fn g7_run_on_a_local_workpiece() {
    let dir = LocalDir::new("run");
    let app = build_router(AppState::new().with_workpiece_dir(&dir.0), None);
    let (_, body) = get(&app, "/api/scenarios/g7_dome_conveyor_wobble/config").await;
    let mut cfg: Value = serde_json::from_slice(&body).unwrap();
    cfg["duration_s"] = json!(0.2);
    cfg["object_follow"]["asset"] = json!(SLUG);

    let (status, preview) = post(&app, "/api/preview-scene", &json!({ "config": cfg })).await;
    assert_eq!(status, StatusCode::OK, "{preview}");
    assert_eq!(preview["object_asset"]["asset_id"], SLUG);

    let (status, run) = post(&app, "/api/run-config", &json!({ "config": cfg })).await;
    assert_eq!(status, StatusCode::OK, "{run}");
    let asset = &run["object_asset"];
    assert_eq!(asset["asset_id"], SLUG);
    assert_eq!(asset["title"], "test local part");
    assert_eq!(
        asset["glb_url"],
        format!("/api/workpieces/{SLUG}/model.glb")
    );
    assert!(!asset["tracking_edges_obj_m"].as_array().unwrap().is_empty());
    assert_eq!(run["object_follow"]["asset"], SLUG);
    assert_eq!(run["log"]["config"]["object_follow"]["asset"], SLUG);

    // Re-rendered frames resolve the same local model.
    let run_id = run["run_id"].as_str().unwrap();
    let (status, _) = get(&app, &format!("/api/runs/{run_id}/frame/3?camera=ext")).await;
    assert_eq!(status, StatusCode::OK);
}

#[tokio::test]
async fn unknown_or_misplaced_asset_requests_are_rejected() {
    let dir = LocalDir::new("reject");
    let local = build_router(AppState::new().with_workpiece_dir(&dir.0), None);
    let builtin_only = build_router(AppState::new(), None);
    for (app, req, needle) in [
        (
            &local,
            json!({"scenario": "g7_dome_conveyor_wobble", "asset": "absent_part"}),
            "unknown workpiece `absent_part`",
        ),
        (
            &builtin_only,
            json!({"scenario": "g7_dome_conveyor_wobble", "asset": SLUG}),
            "no local workpiece directory",
        ),
        (
            &local,
            json!({"scenario": "e4_eye_in_hand_contour_follow", "asset": SLUG}),
            "`asset` applies to object-follow",
        ),
    ] {
        let (status, body) = post(app, "/api/run", &req).await;
        assert_eq!(status, StatusCode::BAD_REQUEST, "{req}: {body}");
        let msg = body["error"].as_str().unwrap();
        assert!(msg.contains(needle), "{msg}");
        assert!(!msg.contains(&dir.path_text()), "no path echo: {msg}");
    }
    // A slug that is not a slug never reaches the filesystem.
    let (status, _) = post(
        &local,
        "/api/run",
        &json!({"scenario": "g7_dome_conveyor_wobble", "asset": "../etc"}),
    )
    .await;
    assert!(status.is_client_error());
}
