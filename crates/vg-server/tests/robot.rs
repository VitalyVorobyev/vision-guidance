//! Robot asset endpoints and the baked link poses of the run response (roadmap R1).

use std::path::{Path, PathBuf};

use axum::body::Body;
use axum::http::{Request, StatusCode, header};
use axum::response::Response;
use http_body_util::BodyExt;
use serde_json::Value;
use tower::ServiceExt;
use vg_server::{AppState, LINK_POSE_STRIDE, build_router};
use vg_sim::{BUILT_IN_ROBOT_JSON, Cell, Workcell};

/// A scratch `assets/robots`-like directory, removed on drop.
struct ScratchAssets(PathBuf);

impl ScratchAssets {
    fn new(tag: &str) -> Self {
        let dir =
            std::env::temp_dir().join(format!("vg-server-robot-{}-{tag}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(dir.join("ur5e")).unwrap();
        Self(dir)
    }

    fn write(&self, relative: &str, bytes: &[u8]) {
        let path = self.0.join(relative);
        std::fs::create_dir_all(path.parent().unwrap()).unwrap();
        std::fs::write(path, bytes).unwrap();
    }

    fn path(&self) -> &Path {
        &self.0
    }
}

impl Drop for ScratchAssets {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}

fn manifest_meshes() -> Vec<(String, String)> {
    let manifest: Value = serde_json::from_str(BUILT_IN_ROBOT_JSON).unwrap();
    manifest["visuals"]
        .as_array()
        .unwrap()
        .iter()
        .map(|v| {
            (
                v["link"].as_str().unwrap().to_owned(),
                v["mesh"].as_str().unwrap().to_owned(),
            )
        })
        .collect()
}

/// URL prefix of the built-in robot's files.
fn assets_url() -> String {
    let id = Cell::built_in().id();
    format!("/api/cells/{}/{}/robot/assets/", id.name, id.content_hash)
}

/// The smallest glTF binary file, with the name of the link in it.
fn fake_glb(link: &str) -> Vec<u8> {
    let json = format!("{{\"asset\":{{\"generator\":\"{link}\"}}}}");
    let length = json.len() as u32;
    let words = [2, 20 + length, length].map(u32::to_le_bytes).concat();
    [b"glTF", &words[..], b"JSON", json.as_bytes()].concat()
}

async fn get(app: &axum::Router, uri: &str, if_none_match: Option<&str>) -> Response {
    let mut req = Request::builder().uri(uri);
    if let Some(tag) = if_none_match {
        req = req.header(header::IF_NONE_MATCH, tag);
    }
    app.clone()
        .oneshot(req.body(Body::empty()).unwrap())
        .await
        .unwrap()
}

async fn body_bytes(resp: Response) -> Vec<u8> {
    resp.into_body()
        .collect()
        .await
        .unwrap()
        .to_bytes()
        .to_vec()
}

async fn post(app: &axum::Router, uri: &str, req: Value) -> Value {
    let resp = app
        .clone()
        .oneshot(
            Request::builder()
                .method("POST")
                .uri(uri)
                .header("content-type", "application/json")
                .body(Body::from(req.to_string()))
                .unwrap(),
        )
        .await
        .unwrap();
    assert_eq!(resp.status(), StatusCode::OK);
    serde_json::from_slice(&body_bytes(resp).await).unwrap()
}

fn header_str(resp: &Response, name: header::HeaderName) -> &str {
    resp.headers()
        .get(name)
        .map(|v| v.to_str().unwrap())
        .unwrap_or_default()
}

#[tokio::test]
async fn robot_info_and_assets_are_served_when_the_meshes_are_present() {
    let assets = ScratchAssets::new("present");
    for (link, mesh) in manifest_meshes() {
        assets.write(&format!("ur5e/{mesh}"), &fake_glb(&link));
    }
    assets.write("ur5e/LICENSE", b"BSD 3-Clause stand-in");
    let app = build_router(AppState::new().with_robot_assets_dir(assets.path()), None);

    let resp = get(&app, "/api/robot", None).await;
    assert_eq!(resp.status(), StatusCode::OK);
    assert_eq!(header_str(&resp, header::CACHE_CONTROL), "no-store");
    let info: Value = serde_json::from_slice(&body_bytes(resp).await).unwrap();
    assert_eq!(info["id"], "ur5e");
    assert_eq!(info["tcp_link"], "tool0");
    let base = assets_url();
    assert_eq!(info["assets_url"], base);
    assert_eq!(info["meshes_available"], true);
    let hint = info["meshes_hint"].as_str().unwrap();
    assert!(hint.contains("scripts/fetch-robot-meshes.sh"), "{hint}");
    assert_eq!(info["license"]["meshes"], "BSD-3-Clause");
    let visuals = info["visuals"].as_array().unwrap();
    assert_eq!(visuals.len(), manifest_meshes().len());
    for (visual, (link, mesh)) in visuals.iter().zip(manifest_meshes()) {
        assert_eq!(visual["link"], link.as_str());
        assert_eq!(visual["mesh"], mesh.as_str());
        assert_eq!(visual["available"], true);
        assert_eq!(visual["bytes"], fake_glb(&link).len() as u64);
    }

    // A mesh: exact bytes, glTF content type, revalidated caching.
    let (link, mesh) = manifest_meshes().remove(2);
    let uri = format!("{base}{mesh}");
    let resp = get(&app, &uri, None).await;
    assert_eq!(resp.status(), StatusCode::OK);
    assert_eq!(header_str(&resp, header::CONTENT_TYPE), "model/gltf-binary");
    assert_eq!(header_str(&resp, header::CACHE_CONTROL), "no-cache");
    let etag = header_str(&resp, header::ETAG).to_owned();
    assert!(etag.starts_with('"') && etag.len() > 2, "etag `{etag}`");
    assert_eq!(body_bytes(resp).await, fake_glb(&link));

    let resp = get(&app, &uri, Some(&etag)).await;
    assert_eq!(resp.status(), StatusCode::NOT_MODIFIED);
    assert_eq!(header_str(&resp, header::ETAG), etag);
    assert!(body_bytes(resp).await.is_empty());
    let resp = get(&app, &uri, Some("\"something-else\"")).await;
    assert_eq!(resp.status(), StatusCode::OK);
    // Another file of the same size, written in the same second.
    assets.write(&format!("ur5e/{mesh}"), &fake_glb(&link.to_uppercase()));
    let resp = get(&app, &uri, Some(&etag)).await;
    assert_eq!(resp.status(), StatusCode::OK);

    // The manifest (the one the kinematic model is built from) and the licence text.
    let resp = get(&app, &format!("{base}robot.json"), None).await;
    assert_eq!(resp.status(), StatusCode::OK);
    assert_eq!(header_str(&resp, header::CONTENT_TYPE), "application/json");
    assert_eq!(body_bytes(resp).await, BUILT_IN_ROBOT_JSON.as_bytes());
    let resp = get(&app, &format!("{base}LICENSE"), None).await;
    assert_eq!(resp.status(), StatusCode::OK);
    assert!(header_str(&resp, header::CONTENT_TYPE).starts_with("text/plain"));
    assert_eq!(body_bytes(resp).await, b"BSD 3-Clause stand-in");
}

#[tokio::test]
async fn missing_meshes_are_reported_and_answer_404() {
    let assets = ScratchAssets::new("missing");
    // One mesh present, the others not: the robot as a whole is not available.
    let (first_link, first_mesh) = manifest_meshes().remove(0);
    assets.write(&format!("ur5e/{first_mesh}"), &fake_glb(&first_link));
    let app = build_router(AppState::new().with_robot_assets_dir(assets.path()), None);

    let resp = get(&app, "/api/robot", None).await;
    assert_eq!(resp.status(), StatusCode::OK);
    let info: Value = serde_json::from_slice(&body_bytes(resp).await).unwrap();
    assert_eq!(info["meshes_available"], false);
    let visuals = info["visuals"].as_array().unwrap();
    assert_eq!(visuals[0]["available"], true);
    assert!(visuals[1..].iter().all(|v| v["available"] == false));
    assert!(visuals[1..].iter().all(|v| v["bytes"] == 0));

    let hint = info["meshes_hint"].as_str().unwrap();
    assert!(hint.contains("scripts/fetch-robot-meshes.sh"), "{hint}");

    let base = assets_url();
    let (_, missing_mesh) = manifest_meshes().remove(1);
    let resp = get(&app, &format!("{base}{missing_mesh}"), None).await;
    assert_eq!(resp.status(), StatusCode::NOT_FOUND);
    let err: Value = serde_json::from_slice(&body_bytes(resp).await).unwrap();
    assert!(
        err["error"]
            .as_str()
            .unwrap()
            .contains("scripts/fetch-robot-meshes.sh"),
        "{err}"
    );

    // No directory at all behaves the same.
    let nowhere = assets.path().join("does-not-exist");
    let app = build_router(AppState::new().with_robot_assets_dir(nowhere), None);
    let resp = get(&app, "/api/robot", None).await;
    let info: Value = serde_json::from_slice(&body_bytes(resp).await).unwrap();
    assert_eq!(info["meshes_available"], false);
    let resp = get(&app, &format!("{base}{first_mesh}"), None).await;
    assert_eq!(resp.status(), StatusCode::NOT_FOUND);
}

/// A page would load what a mesh refers to, so such a file never reaches it. The page says why it
/// draws the simplified arm.
#[tokio::test]
async fn a_mesh_that_refers_to_another_address_is_not_offered() {
    let assets = ScratchAssets::new("external");
    for (link, mesh) in manifest_meshes() {
        assets.write(&format!("ur5e/{mesh}"), &fake_glb(&link));
    }
    let app = build_router(AppState::new().with_robot_assets_dir(assets.path()), None);
    let mesh = manifest_meshes().remove(1).1;
    let external =
        "x\"},\"buffers\":[{\"uri\":\"https://example.com/a.bin\"}],\"extras\":{\"a\":\"";
    let not_a_mesh = b"glTF".to_vec();
    for (bytes, why) in [
        (
            fake_glb(external),
            "refers to another file or address (`buffers[0].uri`)",
        ),
        (not_a_mesh, "is not a complete glTF binary file"),
    ] {
        assets.write(&format!("ur5e/{mesh}"), &bytes);
        let resp = get(&app, "/api/robot", None).await;
        let info: Value = serde_json::from_slice(&body_bytes(resp).await).unwrap();
        assert_eq!(info["meshes_available"], false);
        assert_eq!(info["visuals"][1]["available"], false);
        let hint = info["meshes_hint"].as_str().unwrap();
        assert!(hint.contains(&format!("`{mesh}` {why}")), "{hint}");
        let resp = get(&app, &format!("{}{mesh}", assets_url()), None).await;
        assert_eq!(resp.status(), StatusCode::NOT_FOUND);
        let error = String::from_utf8(body_bytes(resp).await).unwrap();
        assert!(error.contains(why), "{error}");
    }
}

#[tokio::test]
async fn asset_requests_cannot_reach_files_outside_the_manifest() {
    let assets = ScratchAssets::new("traversal");
    for (link, mesh) in manifest_meshes() {
        assets.write(&format!("ur5e/{mesh}"), &fake_glb(&link));
    }
    // Files that exist next to the meshes but are not robot assets.
    assets.write("secret.txt", b"TOP-SECRET");
    assets.write("ur5e/secret.txt", b"TOP-SECRET");
    assets.write("ur5e/meshes/extra.glb", b"TOP-SECRET");
    let app = build_router(AppState::new().with_robot_assets_dir(assets.path()), None);

    let base = assets_url();
    let first_mesh = manifest_meshes().remove(0).1;
    let secret_abs = assets.path().join("secret.txt");
    let attempts = [
        format!("{base}../secret.txt"),
        format!("{base}..%2Fsecret.txt"),
        format!("{base}%2e%2e/secret.txt"),
        format!("{base}%2e%2e%2fsecret.txt"),
        format!("{base}meshes/../secret.txt"),
        format!("{base}meshes/..%2f..%2fsecret.txt"),
        format!("{base}meshes%2F..%2Fsecret.txt"),
        format!("{base}..\\secret.txt"),
        format!("{base}secret.txt"),
        format!("{base}meshes/extra.glb"),
        format!("{base}robot.urdf"),
        format!("{base}{first_mesh}/../../secret.txt"),
        format!("{base}{first_mesh}%00.txt"),
        format!("{base}{}", secret_abs.display()),
        format!("{base}/{}", secret_abs.display()),
        base.clone(),
    ];
    for uri in attempts {
        let Ok(request) = Request::builder().uri(&uri).body(Body::empty()) else {
            continue; // not a well-formed request target: cannot reach the server at all
        };
        let resp = app.clone().oneshot(request).await.unwrap();
        let status = resp.status();
        let body = body_bytes(resp).await;
        assert!(
            status == StatusCode::NOT_FOUND || status == StatusCode::BAD_REQUEST,
            "`{uri}` answered {status}"
        );
        assert!(
            !body.windows(10).any(|w| w == b"TOP-SECRET"),
            "`{uri}` leaked a file outside the manifest"
        );
    }
}

/// Pose `frame` of sample `step` as `([tx, ty, tz], [qx, qy, qz, qw])`.
fn baked_pose(link_frames: &Value, step: usize, frame: &str) -> ([f64; 3], [f64; 4]) {
    let index = link_frames["frames"]
        .as_array()
        .unwrap()
        .iter()
        .position(|f| f == frame)
        .unwrap_or_else(|| panic!("no frame `{frame}`"));
    let sample = link_frames["samples"][step].as_array().unwrap();
    let v: Vec<f64> = sample[index * LINK_POSE_STRIDE..(index + 1) * LINK_POSE_STRIDE]
        .iter()
        .map(|x| x.as_f64().unwrap())
        .collect();
    ([v[0], v[1], v[2]], [v[3], v[4], v[5], v[6]])
}

/// Largest absolute difference between a baked pose and an `Isometry3` (translation in
/// metres; quaternion compared up to sign).
fn pose_difference(baked: ([f64; 3], [f64; 4]), iso: &nalgebra::Isometry3<f64>) -> f64 {
    let t = iso.translation.vector;
    let r = iso.rotation.coords;
    let dt = (0..3)
        .map(|i| (baked.0[i] - t[i]).abs())
        .fold(0.0, f64::max);
    let dq = |sign: f64| {
        (0..4)
            .map(|i| (baked.1[i] - sign * r[i]).abs())
            .fold(0.0, f64::max)
    };
    dt.max(dq(1.0).min(dq(-1.0)))
}

/// Checks shared by every run response: frame names, one sample per step, packed length.
fn assert_link_frames_shape(run: &Value) {
    let link_frames = &run["link_frames"];
    let steps = run["log"]["steps"].as_array().unwrap();
    assert_eq!(link_frames["robot_id"], "ur5e");
    assert!(link_frames["dt"].as_f64().unwrap() > 0.0);
    let frames: Vec<&str> = link_frames["frames"]
        .as_array()
        .unwrap()
        .iter()
        .map(|f| f.as_str().unwrap())
        .collect();
    assert_eq!(frames[0], "world");
    assert!(frames.contains(&"ur5e/tool0"));
    for (link, _) in manifest_meshes() {
        assert!(
            frames.contains(&format!("ur5e/{link}").as_str()),
            "no frame for meshed link `{link}`"
        );
    }
    let samples = link_frames["samples"].as_array().unwrap();
    assert_eq!(samples.len(), steps.len());
    assert!(
        samples
            .iter()
            .all(|s| s.as_array().unwrap().len() == frames.len() * LINK_POSE_STRIDE)
    );
    // The fallback data is still there, one keyframe per step.
    assert_eq!(run["link_keyframes"].as_array().unwrap().len(), steps.len());
}

/// Every link pose of sample `step` equals `Workcell::link_poses_world` at the logged joint
/// state, and the flange (`tool0`) is where the log says the true TCP is.
fn assert_link_frames_match_kinematics(run: &Value, cell: &Workcell, step: usize) {
    let link_frames = &run["link_frames"];
    let record = &run["log"]["steps"][step];
    let q: Vec<f64> = serde_json::from_value(record["q"].clone()).unwrap();
    let poses = cell.link_poses_world(&q);
    assert_eq!(
        link_frames["frames"].as_array().unwrap().len(),
        poses.len() + 1
    );
    let world = baked_pose(link_frames, step, "world");
    assert_eq!(world, ([0.0; 3], [0.0, 0.0, 0.0, 1.0]));
    for pose in &poses {
        let baked = baked_pose(link_frames, step, &format!("ur5e/{}", pose.name));
        let diff = pose_difference(baked, &pose.world_se3_link);
        assert!(diff < 1e-6, "step {step} link {}: off by {diff}", pose.name);
    }
    let true_tcp: nalgebra::Isometry3<f64> =
        serde_json::from_value(record["true_world_se3_tcp"].clone()).unwrap();
    let diff = pose_difference(baked_pose(link_frames, step, "ur5e/tool0"), &true_tcp);
    assert!(
        diff < 1e-6,
        "step {step}: flange is {diff} from the true TCP"
    );
}

#[tokio::test]
async fn run_response_bakes_link_poses_that_match_the_kinematic_model() {
    let app = build_router(AppState::new(), None);
    let cell = Workcell::nominal(Cell::built_in()).unwrap();

    let run = post(
        &app,
        "/api/run",
        serde_json::json!({ "scenario": "e4_eye_in_hand_contour_follow" }),
    )
    .await;
    assert_link_frames_shape(&run);
    let last = run["log"]["steps"].as_array().unwrap().len() - 1;
    for step in [0, last / 3, last / 2, last] {
        assert_link_frames_match_kinematics(&run, &cell, step);
    }
    // The arm actually moves over the run.
    let first = baked_pose(&run["link_frames"], 0, "ur5e/tool0").0;
    let end = baked_pose(&run["link_frames"], last, "ur5e/tool0").0;
    let travelled = (0..3)
        .map(|i| (first[i] - end[i]).abs())
        .fold(0.0, f64::max);
    assert!(travelled > 0.01, "tool0 moved only {travelled} m");
}

#[tokio::test]
async fn pose_reach_run_and_law_comparison_carry_link_poses() {
    let app = build_router(AppState::new(), None);
    let cell = Workcell::nominal(Cell::built_in()).unwrap();

    let run = post(
        &app,
        "/api/run",
        serde_json::json!({ "scenario": "g1_pose_reach_reference", "guidance_law": "pbvs" }),
    )
    .await;
    assert!(run["pose_reach"].is_object());
    assert_link_frames_shape(&run);
    let last = run["log"]["steps"].as_array().unwrap().len() - 1;
    for step in [0, last / 2, last] {
        assert_link_frames_match_kinematics(&run, &cell, step);
    }

    let compare = post(
        &app,
        "/api/pose-reach/compare",
        serde_json::json!({
            "scenario": "g1_pose_reach_reference",
            "laws": ["look_then_move", "ibvs"],
        }),
    )
    .await;
    let runs = compare["runs"].as_array().unwrap();
    assert_eq!(runs.len(), 2);
    for run in runs {
        assert_link_frames_shape(run);
        let last = run["log"]["steps"].as_array().unwrap().len() - 1;
        assert_link_frames_match_kinematics(run, &cell, last);
    }
}
