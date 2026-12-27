//! Runs in the cells of the cell folder, and what a request can reach through them.

#[path = "../../vg-eval/tests/older_form/mod.rs"]
mod older_form;

use std::path::{Path, PathBuf};

use axum::Router;
use axum::body::Body;
use axum::http::{Request, StatusCode, header};
use http_body_util::BodyExt;
use nalgebra::Isometry3;
use serde_json::{Value, json};
use tower::ServiceExt;
use vg_eval::{ScenarioConfig, ScenarioId};
use vg_server::{AppState, LINK_POSE_STRIDE, build_router};
use vg_sim::{BUILT_IN_CELL_JSON, Cell, CellFolder, Workcell};

const SECRET: &str = "swordfish";
const SCENARIO: &str = "e4_eye_in_hand_contour_follow";
/// A name that needs escaping in a URL.
const NAME: &str = "long arm (ü) 50%";

/// `<scratch>/cells/` and `<scratch>/robots/arm/`: the built-in cell with a robot whose upper arm
/// is 25 mm longer and whose forearm is 20 mm shorter. `<scratch>-outside/` holds a file that no
/// request may reach.
struct Scratch(PathBuf);

impl Scratch {
    fn new(name: &str) -> Self {
        let dir = format!("vg-server-cells-{}-{name}", std::process::id());
        let scratch = Self(std::env::temp_dir().join(dir));
        let robot = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../assets/robots/ur5e");
        let read = |file: &str| std::fs::read_to_string(robot.join(file)).unwrap();
        let mut urdf = read("robot.urdf");
        for (from, to) in [
            ("xyz=\"-0.425 0 0\"", "xyz=\"-0.45 0 0\""),
            ("xyz=\"-0.3922 0 0.1333\"", "xyz=\"-0.3722 0 0.1333\""),
        ] {
            assert_eq!(urdf.matches(from).count(), 1);
            urdf = urdf.replace(from, to);
        }
        scratch.write("robots/arm/robot.urdf", &urdf);
        let manifest = read("robot.json").replace("Universal Robots UR5e", "Long arm");
        scratch.write("robots/arm/robot.json", &manifest);
        scratch.write("robots/arm/LICENSE", "terms of the arm");
        scratch.cell(NAME, |_| {});
        std::fs::create_dir_all(scratch.outside()).unwrap();
        std::fs::write(scratch.outside().join("secret.json"), SECRET).unwrap();
        std::fs::write(scratch.outside().join("base.glb"), SECRET).unwrap();
        scratch
    }

    fn outside(&self) -> PathBuf {
        let name = self.0.file_name().unwrap().to_str().unwrap();
        self.0.with_file_name(format!("{name}-outside"))
    }

    fn write(&self, file: &str, text: &str) {
        let path = self.0.join(file);
        std::fs::create_dir_all(path.parent().unwrap()).unwrap();
        std::fs::write(path, text).unwrap();
    }

    fn cell(&self, name: &str, edit: impl FnOnce(&mut Value)) {
        let mut cell: Value = serde_json::from_str(BUILT_IN_CELL_JSON).unwrap();
        cell["scene"]["robots"][0]["manifest"] = json!("../robots/arm/robot.json");
        edit(&mut cell);
        self.write(&format!("cells/{name}.json"), &cell.to_string());
    }

    fn state(&self) -> AppState {
        AppState::new().with_cell_folder(CellFolder::open(&self.0).unwrap())
    }

    fn app(&self) -> Router {
        build_router(self.state(), None)
    }

    /// What the page of a server started with `log` opens with.
    async fn saved_run(&self, log: &Value) -> Value {
        let log = vg_core::ExperimentLog::from_json(&log.to_string()).unwrap();
        let mut state = self.state();
        let why = state.open_log(log);
        let run = ok(&build_router(state, None), "/api/saved-run", None).await;
        assert_eq!(run["no_scene"].as_str(), why.as_deref());
        run
    }

    /// The same cell, read by the test itself.
    fn workcell(&self) -> Workcell {
        let cell = Cell::load(&self.0.join(format!("cells/{NAME}.json"))).unwrap();
        Workcell::nominal(&cell).unwrap()
    }
}

impl Drop for Scratch {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
        let _ = std::fs::remove_dir_all(self.outside());
    }
}

async fn call(app: &Router, uri: &str, body: Option<Value>) -> (StatusCode, Vec<u8>) {
    let method = if body.is_some() { "POST" } else { "GET" };
    let request = Request::builder()
        .method(method)
        .uri(uri)
        .header(header::CONTENT_TYPE, "application/json")
        .body(body.map_or_else(Body::empty, |b| Body::from(b.to_string())))
        .unwrap();
    let response = app.clone().oneshot(request).await.unwrap();
    let status = response.status();
    let bytes = response.into_body().collect().await.unwrap().to_bytes();
    (status, bytes.to_vec())
}

async fn ok(app: &Router, uri: &str, body: Option<Value>) -> Value {
    let (status, bytes) = call(app, uri, body).await;
    let text = String::from_utf8_lossy(&bytes);
    assert_eq!(status, StatusCode::OK, "{uri}: {text}");
    serde_json::from_slice(&bytes).unwrap()
}

/// The refusal of a request that should not run: 422, and its text.
async fn refused(app: &Router, uri: &str, body: Value) -> Value {
    let (status, bytes) = call(app, uri, Some(body)).await;
    let text = String::from_utf8_lossy(&bytes).into_owned();
    assert_eq!(status, StatusCode::UNPROCESSABLE_ENTITY, "{uri}: {text}");
    serde_json::from_str(&text).unwrap()
}

async fn listed(app: &Router, name: &str) -> Value {
    let list = ok(app, "/api/cells", None).await;
    let mut cells = list["cells"].as_array().unwrap().iter();
    cells.find(|c| c["name"] == name).unwrap().clone()
}

async fn id_of(app: &Router, name: &str) -> Value {
    let cell = listed(app, name).await;
    assert_eq!(cell["state"], "ready", "{cell}");
    cell["id"].clone()
}

/// Largest distance (m) between the links of `run` and those of `cell` at the logged joints.
fn off_by(run: &Value, cell: &Workcell, step: usize) -> f64 {
    let frames = run["link_frames"]["frames"].as_array().unwrap();
    let sample = run["link_frames"]["samples"][step].as_array().unwrap();
    let q: Vec<f64> = serde_json::from_value(run["log"]["steps"][step]["q"].clone()).unwrap();
    let mut worst = 0.0_f64;
    for link in cell.link_poses_world(&q) {
        let name = format!("ur5e/{}", link.name);
        let i = frames.iter().position(|f| *f == *name).unwrap() * LINK_POSE_STRIDE;
        for axis in 0..3 {
            let there = link.world_se3_link.translation.vector[axis];
            worst = worst.max((sample[i + axis].as_f64().unwrap() - there).abs());
        }
    }
    worst
}

#[tokio::test]
async fn the_list_has_every_cell_and_everything_that_is_wrong_with_it() {
    let scratch = Scratch::new("list");
    scratch.write("robots/ur5e/robot.json", vg_sim::BUILT_IN_ROBOT_JSON);
    let urdf = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../assets/robots/ur5e/robot.urdf");
    let urdf = std::fs::read_to_string(urdf).unwrap();
    scratch.write("robots/ur5e/robot.urdf", &urdf);
    scratch.write("cells/ur5e-bench.json", BUILT_IN_CELL_JSON);
    scratch.cell("broken", |c| {
        c["table_size_m"] = json!([-1.0, 0.8]);
        c["uncertainty"]["pixel_noise_floor_px"] = json!(-1.0);
    });
    scratch.cell("no camera", |c| {
        c["roles"]
            .as_object_mut()
            .unwrap()
            .remove("external_camera");
        let uncertainty = c["uncertainty"].as_object_mut().unwrap();
        uncertainty.remove("external_camera");
        let cameras = c["scene"]["cameras"].as_array_mut().unwrap();
        cameras.retain(|camera| camera["id"] != "cam_ext");
    });
    let secret = format!(
        "../../{}/secret.json",
        scratch.outside().file_name().unwrap().display()
    );
    scratch.cell("outside", |c| {
        c["scene"]["robots"][0]["manifest"] = json!(secret);
    });
    scratch.write("cells/text.json", SECRET);
    scratch.cell("camera beside", |c| {
        let cameras = c["scene"]["cameras"].as_array_mut().unwrap();
        let wrist = cameras.iter_mut().find(|camera| camera["id"] == "cam_eih");
        wrist.unwrap()["parent_se3_self"]["translation"][1] = json!(-0.01);
    });

    let app = scratch.app();
    let list = ok(&app, "/api/cells", None).await;
    let cells = list["cells"].as_array().unwrap();
    let names: Vec<&str> = cells.iter().map(|c| c["name"].as_str().unwrap()).collect();
    // The unchanged file of the built-in cell is not a second cell.
    let built_in: Vec<_> = Cell::built_in_names().collect();
    assert_eq!(names[..built_in.len()], built_in);
    let cells = &cells[built_in.len() - 1..];
    assert_eq!(
        names[built_in.len()..],
        [
            "broken",
            "camera beside",
            NAME,
            "no camera",
            "outside",
            "text"
        ]
    );
    let note = cells[2]["notes"][0].as_str().unwrap();
    assert!(note.contains("10.0 mm"), "{note}");
    // The last of the built-in cells.
    assert_eq!(cells[0]["notes"], json!([]));
    assert_eq!(cells[0]["built_in"], true);
    assert_eq!(cells[0]["state"], "ready");
    assert_eq!(cells[3]["built_in"], false);
    assert_eq!(cells[3]["robot"], "Long arm");
    assert_eq!(list["notes"], json!([]));

    for (index, state, fields) in [
        (
            1,
            "invalid",
            &["table_size_m", "uncertainty.pixel_noise"][..],
        ),
        (4, "unsupported", &["roles.external_camera"]),
        (5, "invalid", &["scene.robots[0].manifest", secret.as_str()]),
        (6, "invalid", &["document"]),
    ] {
        let cell = &cells[index];
        assert_eq!(cell["state"], state, "{cell}");
        assert_eq!(cell["id"], Value::Null, "it cannot be chosen");
        let problems = cell["problems"].to_string();
        for field in fields {
            assert!(problems.contains(field), "{field}: {problems}");
        }
        let root = scratch.0.canonicalize().unwrap();
        assert!(!problems.contains(root.to_str().unwrap()), "{problems}");
    }
    // The file outside holds the word; a file inside may be quoted.
    assert!(!cells[5].to_string().contains(SECRET));
}

#[tokio::test]
async fn a_run_uses_the_cell_and_the_robot_that_the_request_names() {
    let scratch = Scratch::new("run");
    let first = Cell::built_in().robot_manifest().visuals[0].mesh.clone();
    // The smallest glTF binary file: 20 bytes of head, then the JSON `{}`.
    let glb = "glTF\u{2}\0\0\0\u{16}\0\0\0\u{2}\0\0\0JSON{}";
    scratch.write(&format!("robots/arm/{first}"), glb);
    let app = scratch.app();
    let id = id_of(&app, NAME).await;
    let (long, built_in) = (
        scratch.workcell(),
        Workcell::nominal(Cell::built_in()).unwrap(),
    );

    let body = json!({ "scenario": SCENARIO, "cell": id });
    let run = ok(&app, "/api/run", Some(body)).await;
    assert_eq!(run["log"]["cell"], id);
    assert_eq!(run["cell"]["id"], id);
    let last = run["log"]["steps"].as_array().unwrap().len() - 1;
    for step in [0, last / 2, last] {
        assert!(off_by(&run, &long, step) < 1e-6);
        assert!(off_by(&run, &built_in, step) > 0.01, "another arm");
    }
    let tcp: Isometry3<f64> =
        serde_json::from_value(run["log"]["steps"][last]["true_world_se3_tcp"].clone()).unwrap();
    let q: Vec<f64> = serde_json::from_value(run["log"]["steps"][last]["q"].clone()).unwrap();
    let there = long.resolve_true_poses(&q).world_se3_tcp;
    assert!((tcp.translation.vector - there.translation.vector).norm() < 1e-9);
    let notes = &run["cell_notes"];
    let unused = notes["unused"].as_array().unwrap();
    assert!(unused.contains(&json!("pedestal_size_m")), "{notes}");
    assert_eq!(notes["ignored"].as_array().unwrap().len(), 1, "{notes}");
    assert_eq!(notes["mismatch"], json!([]));

    // Everything drawn comes from the same cell: robot, mesh, licence, textures, images.
    let assets = run["cell"]["table"]["texture_url"].as_str().unwrap();
    assert!(assets.is_ascii() && !assets.contains(' '), "{assets}");
    let (status, png) = call(&app, assets, None).await;
    assert_eq!((status, &png[1..4]), (StatusCode::OK, &b"PNG"[..]));
    let base = assets.strip_suffix("textures/table.png").unwrap();
    let robot = ok(&app, &format!("{base}robot"), None).await;
    assert_eq!(robot["name"], "Long arm");
    assert_eq!(robot["visuals"][0]["available"], true);
    assert_eq!(robot["meshes_available"], false);
    let hint = robot["meshes_hint"].as_str().unwrap();
    assert!(
        hint.contains("cell folder") && !hint.contains("fetch"),
        "{hint}"
    );
    let files = robot["assets_url"].as_str().unwrap();
    assert_eq!(files, format!("{base}robot/assets/"));
    let (_, bytes) = call(&app, &format!("{files}{first}"), None).await;
    assert_eq!(bytes, glb.as_bytes());
    let (_, bytes) = call(&app, &format!("{files}LICENSE"), None).await;
    assert_eq!(bytes, b"terms of the arm");
    let manifest = ok(&app, &format!("{files}robot.json"), None).await;
    assert_eq!(manifest["name"], "Long arm");
    let run_id = run["run_id"].as_str().unwrap();
    let frame = ok(
        &app,
        &format!("/api/runs/{run_id}/frame/0?camera=ext"),
        None,
    )
    .await;
    assert_eq!(frame["source"], "re_render");

    // Without a cell a request still means the built-in one.
    let run = ok(&app, "/api/run", Some(json!({ "scenario": SCENARIO }))).await;
    assert_eq!(run["log"]["cell"], json!(Cell::built_in().id()));
    assert!(off_by(&run, &built_in, last) < 1e-6);
    assert_eq!(run["cell_notes"]["unused"], json!([]));
}

#[tokio::test]
async fn every_way_to_run_or_draw_a_scenario_takes_the_cell() {
    let scratch = Scratch::new("routes");
    let app = scratch.app();
    let id = id_of(&app, NAME).await;
    let (name, hash) = (
        NAME.replace('%', "%25"),
        id["content_hash"].as_str().unwrap(),
    );
    let name = name.replace(' ', "%20").replace('ü', "%C3%BC");
    let uri = format!("/api/scenarios/{SCENARIO}/config?cell={name}&content_hash={hash}");
    let mut config = ok(&app, &uri, None).await;
    config["duration_s"] = json!(0.2);
    let payload = json!({ "config": config, "cell": id });

    for uri in ["/api/run-config", "/api/preview-scene"] {
        let answer = ok(&app, uri, Some(payload.clone())).await;
        assert_eq!(answer["cell"]["id"], id, "{uri}");
        assert_ne!(answer["cell_notes"]["unused"], json!([]), "{uri}");
    }
    ok(&app, "/api/read-config", Some(payload.clone())).await;

    let runs = json!({ "scenario": SCENARIO });
    let compare = json!({ "baseline": runs, "candidate": runs, "cell": id });
    let compare = ok(&app, "/api/compare", Some(compare)).await;
    assert_eq!(compare["baseline"]["log"]["cell"], id);
    assert_eq!(compare["candidate"]["log"]["cell"], id);
    let preset = json!({ "preset": "e0_pbvs_vs_ibvs", "cell": id });
    let compare = ok(&app, "/api/compare", Some(preset)).await;
    assert_eq!(compare["candidate"]["log"]["cell"], id);
    let laws = json!({
        "scenario": "g1_pose_reach_reference", "laws": ["pbvs", "ibvs"], "cell": id,
    });
    let laws = ok(&app, "/api/pose-reach/compare", Some(laws)).await;
    assert_eq!(laws["runs"][1]["log"]["cell"], id);

    let live = ok(&app, "/api/live", Some(payload)).await;
    let (_, events) = call(&app, live["events_url"].as_str().unwrap(), None).await;
    let events = String::from_utf8(events).unwrap();
    assert!(events.contains("event: done"), "{events}");
    let start = events
        .lines()
        .find_map(|l| l.strip_prefix("data: "))
        .unwrap();
    let start: Value = serde_json::from_str(start).unwrap();
    assert_eq!(start["response"]["log"]["cell"], id);
    assert_eq!(start["response"]["cell"]["id"], id);
}

/// Without a cell in the request, every preset is run and drawn in the cell that it names, by every
/// route. Only a run that says in which cell it was made shows that.
#[tokio::test]
async fn every_preset_runs_in_the_cell_that_it_names_by_every_route() {
    let app = build_router(AppState::new(), None);
    let made_for = |cfg: &ScenarioConfig| json!(cfg.own_cell().unwrap().id());
    let mut others = 0;
    for descriptor in vg_eval::list_scenarios() {
        let slug = descriptor.id.slug();
        let own = made_for(&ScenarioConfig::preset(descriptor.id));
        let mut config = ok(&app, &format!("/api/scenarios/{slug}/config"), None).await;
        config["duration_s"] = json!(0.2);
        let payload = json!({ "config": config });
        let drawn = ok(&app, "/api/preview-scene", Some(payload.clone())).await;
        assert_eq!(drawn["cell"]["id"], own, "{slug}");
        let read = ok(&app, "/api/read-config", Some(payload.clone())).await;
        assert_eq!(read["config"]["cell"], config["cell"], "{slug}");
        let run = ok(&app, "/api/run-config", Some(payload.clone())).await;
        assert_eq!(run["log"]["cell"], own, "{slug}");
        assert_eq!(run["cell"]["id"], own, "{slug}");
        if own == json!(Cell::built_in().id()) {
            continue;
        }
        others += 1;
        let live = ok(&app, "/api/live", Some(payload)).await;
        let (_, events) = call(&app, live["events_url"].as_str().unwrap(), None).await;
        let events = String::from_utf8(events).unwrap();
        assert!(events.contains("event: done"), "{slug}: {events}");
        let start = events.lines().find_map(|l| l.strip_prefix("data: "));
        let start: Value = serde_json::from_str(start.unwrap()).unwrap();
        assert_eq!(start["response"]["log"]["cell"], own, "{slug}");

        // Another task has the bench, and the one of the scenario brings its cell back.
        let mut changed = config.clone();
        let own_kind = config["task"]["kind"].clone();
        for (kind, cell) in [
            (json!("planar_contour"), &Value::Null),
            (own_kind, &config["cell"]),
        ] {
            let change = json!({ "config": changed, "change": { "kind": kind } });
            changed = ok(&app, "/api/change-task", Some(change)).await["config"].take();
            assert_eq!(changed["cell"], *cell, "{slug}");
        }
    }
    assert_eq!(others, 6);

    // The routes that take only the name of a scenario. This one stops as it must in its own cell
    // and does not in the bench.
    let id = ScenarioId::E5GrazingRayGuard;
    let own = made_for(&ScenarioConfig::preset(id));
    let named = json!({ "scenario": id.slug() });
    let run = ok(&app, "/api/run", Some(named.clone())).await;
    assert_eq!(run["log"]["cell"], own);
    let both = json!({ "baseline": named, "candidate": { "scenario": SCENARIO } });
    let both = ok(&app, "/api/compare", Some(both)).await;
    assert_eq!(both["baseline"]["log"]["cell"], own);
    assert_eq!(
        both["candidate"]["log"]["cell"],
        json!(Cell::built_in().id())
    );
    let sweep = json!({ "scenario": id.slug(), "delays_ms": [0.0] });
    let sweep = ok(&app, "/api/sweep", Some(sweep)).await;
    assert_eq!(sweep[0]["success"], json!(true), "{sweep}");
}

/// What was checked is what runs: the files may change or go away in between.
#[tokio::test]
async fn a_checked_cell_is_not_read_a_second_time() {
    let scratch = Scratch::new("once");
    let long = scratch.workcell();
    let app = scratch.app();
    let id = id_of(&app, NAME).await;
    std::fs::remove_dir_all(scratch.0.join("cells")).unwrap();
    std::fs::remove_dir_all(scratch.0.join("robots")).unwrap();
    let body = json!({ "scenario": SCENARIO, "cell": id });
    let run = ok(&app, "/api/run", Some(body.clone())).await;
    assert_eq!(run["log"]["cell"], id);
    assert!(off_by(&run, &long, 0) < 1e-6);

    // A server that has not read the cell finds it gone, and says what to do.
    let error = refused(&scratch.app(), "/api/run", body).await;
    let error = error["error"].as_str().unwrap();
    assert!(error.contains("load the list of cells again"), "{error}");
}

#[tokio::test]
async fn a_changed_file_is_not_run_under_the_old_hash() {
    let scratch = Scratch::new("changed");
    let id = id_of(&scratch.app(), NAME).await;
    let body = json!({ "scenario": SCENARIO, "cell": id });
    // Another server process knows the cell by its file only.
    ok(&scratch.app(), "/api/run", Some(body.clone())).await;
    scratch.cell(NAME, |c| c["floor_z_m"] = json!(-0.9));
    let app = scratch.app();
    let error = refused(&app, "/api/run", body.clone()).await;
    assert!(error["error"].as_str().unwrap().contains("has changed"));
    assert_ne!(id_of(&app, NAME).await, id);
    // An error in the file is reported with its field.
    scratch.cell(NAME, |c| c["floor_z_m"] = json!("low"));
    let error = refused(&scratch.app(), "/api/run", body).await;
    let problems = error["validation_errors"].to_string();
    assert!(problems.contains("floor_z_m"), "{error}");
}

#[tokio::test]
async fn studies_of_the_built_in_cell_refuse_another_one() {
    let scratch = Scratch::new("studies");
    let app = scratch.app();
    let id = id_of(&app, NAME).await;
    let sweep = json!({ "scenario": SCENARIO, "delays_ms": [0.0], "cell": id });
    for (uri, body) in [
        ("/api/sweep", sweep.clone()),
        (
            "/api/pose-reach/monte-carlo",
            json!({ "scenario": "g1_pose_reach_reference", "trials": 1, "cell": id }),
        ),
        (
            "/api/learned/run-guidance",
            json!({ "study": "l1_clutter", "scene_id": "x", "method": "x", "cell": id }),
        ),
    ] {
        let error = refused(&app, uri, body).await;
        let text = error["error"].as_str().unwrap();
        assert!(text.contains("can only use the built-in cell"), "{text}");
    }
    let mut sweep = sweep;
    sweep["cell"] = json!(Cell::built_in().id());
    ok(&app, "/api/sweep", Some(sweep)).await;
}

/// The cell is fine, but this scenario needs something that it does not have.
#[tokio::test]
async fn a_scenario_that_does_not_fit_the_cell_is_refused_with_the_field() {
    let scratch = Scratch::new("no-laser");
    scratch.cell("no extras", |c| {
        c.as_object_mut().unwrap().remove("laser_plane");
        let uncertainty = c["uncertainty"].as_object_mut().unwrap();
        uncertainty.remove("laser_plane");
        uncertainty.remove("wrist_stereo");
        c["roles"].as_object_mut().unwrap().remove("wrist_stereo");
        let scene = &mut c["scene"];
        let of_the_pair = |v: &Value| v.to_string().contains("rig_eih");
        for list in ["cameras", "rigs"] {
            scene[list]
                .as_array_mut()
                .unwrap()
                .retain(|item| !of_the_pair(&item["id"]));
        }
    });
    let app = scratch.app();
    let id = id_of(&app, "no extras").await;
    let body = json!({ "scenario": "e5_tilted_plane_laser", "cell": id });
    let error = refused(&app, "/api/run", body).await;
    let lacks = "the scenario needs it, but the cell does not have it";
    assert_eq!(
        error["validation_errors"],
        json!([{ "path": "", "text": format!("laser_plane: {lacks}") }])
    );
    let body = json!({ "scenario": SCENARIO, "stereo_rig": "wrist_stereo", "cell": id });
    let error = refused(&app, "/api/run", body).await;
    let text = error["error"].as_str().unwrap();
    assert!(
        text.contains(&format!("roles.wrist_stereo: {lacks}")),
        "{text}"
    );
    ok(
        &app,
        "/api/run",
        Some(json!({ "scenario": SCENARIO, "cell": id })),
    )
    .await;
}

/// The cell states the camera as exact and the configuration gives it an error. Each of them is
/// fine, so only the two together can be refused, and that before the run.
#[tokio::test]
async fn an_error_of_a_camera_that_the_cell_states_as_exact_is_refused_by_every_route() {
    let scratch = Scratch::new("exact-camera");
    scratch.cell("exact", |c| {
        for camera in ["wrist_camera", "external_camera"] {
            c["uncertainty"][camera]["position_sigma_mm"] = json!(0.0);
        }
    });
    let app = scratch.app();
    let id = id_of(&app, "exact").await;
    let mut config = ok(&app, &format!("/api/scenarios/{SCENARIO}/config"), None).await;
    config["duration_s"] = json!(0.2);
    let fine = json!({ "config": config, "cell": id });
    ok(&app, "/api/run-config", Some(fine)).await;
    for (camera, setting, error) in [
        ("wrist_camera", "eih_dy_mm", json!(1.25)),
        ("external_camera", "ext_d_mm", json!([0.0, 0.0, 2.5])),
    ] {
        let mut config = config.clone();
        config["calibration_mismatch"][setting] = error;
        let body = json!({ "config": config, "cell": id });
        for uri in ["/api/run-config", "/api/preview-scene", "/api/live"] {
            let refusal = refused(&app, uri, body.clone()).await;
            let text = refusal["error"].as_str().unwrap();
            for name in [
                format!("uncertainty.{camera}.position_sigma_mm"),
                format!("calibration_mismatch.{setting}"),
                "State an uncertainty".to_owned(),
            ] {
                assert!(text.contains(&name), "{uri}: {text}");
            }
        }
    }
    // A named scenario has such an error of its own.
    let named = json!({ "scenario": "e0_calibration_mismatch", "cell": id });
    for uri in ["/api/run", "/api/live"] {
        refused(&app, uri, named.clone()).await;
    }
}

/// An exported laser scenario states its panel in the world. In a cell with another table the
/// preview and the run say how far off it is, and the preview names its place there.
#[tokio::test]
async fn a_panel_from_another_cell_is_named_and_can_be_put_in_its_place() {
    let scratch = Scratch::new("panel");
    scratch.cell("other table", |c| {
        let pose = &mut c["scene"]["frames"][0]["parent_se3_self"];
        let z = pose["translation"][2].as_f64().unwrap();
        pose["translation"][2] = json!(z + 0.02);
        let half = 15_f64.to_radians();
        pose["rotation"] = json!([0.0, 0.0, half.sin(), half.cos()]);
    });
    let app = scratch.app();
    let id = id_of(&app, "other table").await;
    let mut config = ok(&app, "/api/scenarios/e5_tilted_plane_laser/config", None).await;
    config["duration_s"] = json!(0.2);
    let ask = async |uri: &str, config: &Value| {
        let body = json!({ "config": config, "cell": id });
        ok(&app, uri, Some(body)).await
    };

    let preview = ask("/api/preview-scene", &config).await;
    let run = ask("/api/run-config", &config).await;
    let said = preview["cell_notes"]["mismatch"].as_array().unwrap();
    assert_eq!(said.len(), 1, "{said:?}");
    for part in ["surface_3d", "20.0 mm in height", "30.0 deg"] {
        assert!(said[0].as_str().unwrap().contains(part), "{part}: {said:?}");
    }
    assert_eq!(
        run["cell_notes"]["mismatch"],
        preview["cell_notes"]["mismatch"]
    );

    let place = &preview["panel_place"];
    assert!(
        (place["yaw_deg"].as_f64().unwrap() - 30.0).abs() < 1e-9,
        "{place}"
    );
    for field in ["origin_world_m", "yaw_deg"] {
        config["task"]["surface_3d"][field] = place[field].clone();
    }
    let preview = ask("/api/preview-scene", &config).await;
    assert_eq!(preview["cell_notes"]["mismatch"], json!([]));
    assert_eq!(preview["panel_place"], Value::Null);
}

#[tokio::test]
async fn no_request_reaches_a_file_outside_the_folder() {
    let scratch = Scratch::new("reach");
    let app = scratch.app();
    let id = id_of(&app, NAME).await;
    let hash = id["content_hash"].as_str().unwrap();
    let outside = scratch.outside();
    let dir = outside.file_name().unwrap().to_str().unwrap();
    let absolute = outside.join("secret").display().to_string();

    for name in [
        format!("../../{dir}/secret"),
        format!("../{dir}/secret"),
        absolute.clone(),
        format!("../cells/{NAME}"),
    ] {
        let cell = json!({ "name": name, "content_hash": hash });
        let body = json!({ "scenario": SCENARIO, "cell": cell });
        let error = refused(&app, "/api/run", body).await.to_string();
        assert!(!error.contains(SECRET), "{error}");
        assert!(error.contains("no longer in the cell folder"), "{error}");
        let escaped = name
            .replace('%', "%25")
            .replace(' ', "%20")
            .replace('ü', "%C3%BC");
        let escaped = escaped.replace('/', "%2F");
        let (status, body) = call(&app, &format!("/api/cells/{escaped}/{hash}/robot"), None).await;
        assert_eq!(status, StatusCode::NOT_FOUND);
        assert!(!String::from_utf8_lossy(&body).contains(SECRET));
    }

    let run = json!({ "scenario": SCENARIO, "cell": id });
    let run = ok(&app, "/api/run", Some(run)).await;
    let url = run["cell"]["part"]["texture_url"].as_str().unwrap();
    let base = url.strip_suffix("textures/part.png").unwrap();
    for file in [
        format!("robot/assets/..%2F..%2F..%2F{dir}%2Fbase.glb"),
        format!("robot/assets/../../../{dir}/base.glb"),
        format!("robot/assets/{}", absolute.replace('/', "%2F")),
        "robot/assets/robot.urdf".to_owned(),
        "robot/assets/meshes%2F..%2Frobot.urdf".to_owned(),
        "textures/..%2Frobot".to_owned(),
    ] {
        let (status, body) = call(&app, &format!("{base}{file}"), None).await;
        assert_eq!(status, StatusCode::NOT_FOUND, "{file}");
        assert!(!String::from_utf8_lossy(&body).contains(SECRET), "{file}");
    }

    #[cfg(unix)]
    {
        // A mesh that becomes a link out of the folder after the cell was checked.
        let mesh = Cell::built_in().robot_manifest().visuals[0].mesh.clone();
        let path = scratch.0.join("robots/arm").join(&mesh);
        std::fs::create_dir_all(path.parent().unwrap()).unwrap();
        std::os::unix::fs::symlink(outside.join("base.glb"), path).unwrap();
        let (status, body) = call(&app, &format!("{base}robot/assets/{mesh}"), None).await;
        assert_eq!(status, StatusCode::NOT_FOUND);
        let body = String::from_utf8_lossy(&body);
        assert!(
            body.contains("is not on this server"),
            "not even read: {body}"
        );
        assert!(!body.contains(SECRET));
    }
}

/// A run that would not fit is refused at once, wherever it is started, and the message says what
/// to change. The rays alone of this camera take 0.3 GB, so the answer comes before them.
#[tokio::test]
async fn a_run_that_needs_too_much_memory_is_refused_before_it_starts() {
    let scratch = Scratch::new("memory");
    scratch.cell("wide", |c| {
        let cameras = c["scene"]["cameras"].as_array_mut().unwrap();
        let wrist = cameras.iter_mut().find(|c| c["id"] == "cam_eih").unwrap();
        wrist["resolution"] = json!([4096, 3072]);
        for value in wrist["params"]["intrinsics"]
            .as_object_mut()
            .unwrap()
            .values_mut()
        {
            *value = json!(value.as_f64().unwrap() * 12.8);
        }
    });
    let app = scratch.app();
    let cell = id_of(&app, "wide").await;
    let mut config = ok(&app, &format!("/api/scenarios/{SCENARIO}/config"), None).await;
    config["duration_s"] = json!(30.0);
    let request = json!({ "config": config, "cell": cell });
    for uri in ["/api/run-config", "/api/live", "/api/preview-scene"] {
        let (status, body) = call(&app, uri, Some(request.clone())).await;
        assert_eq!(status, StatusCode::BAD_REQUEST, "{uri}");
        let body: Value = serde_json::from_slice(&body).unwrap();
        let error = body["error"].as_str().unwrap();
        for part in [
            "at most 4.0 GB",
            "duration_s (now 30)",
            "timing.camera_fps (now 20)",
            "resolution of the cameras in the cell file",
        ] {
            assert!(error.contains(part), "{uri}: {error}");
        }
        assert!(!error.contains("eih_scale"), "only part following has it");
    }
    config["duration_s"] = json!(1.0);
    let (status, _) = call(
        &app,
        "/api/preview-scene",
        Some(json!({ "config": config, "cell": cell })),
    )
    .await;
    assert_eq!(status, StatusCode::OK, "a shorter run fits");
}

#[test]
fn every_preset_fits_into_the_memory_of_a_run() {
    for descriptor in vg_eval::list_scenarios() {
        let cfg = ScenarioConfig::preset(descriptor.id);
        let needed = vg_eval::run_memory(Cell::built_in(), &cfg).unwrap();
        assert!(
            needed.total() <= vg_server::MAX_RUN_BYTES / 10,
            "{}",
            cfg.id.slug()
        );
    }
}

/// A preset is made for the tool of the cell by every request that names it, so the user does not
/// read that a field must be removed which nobody has stated. A contour run steers the tip, a seam
/// run says that it does not.
#[tokio::test]
async fn a_preset_is_fitted_to_the_tool_of_the_cell() {
    let scratch = Scratch::new("tool");
    scratch.cell("torch", |c| {
        c["tools"] = json!([{
            "id": "torch",
            "parent_se3_self": {"rotation": [0.0, 0.0, 0.0, 1.0], "translation": [0.0, 0.0, 0.3]},
        }]);
        c["uncertainty"]["tools"] = json!({"torch": null});
    });
    let app = scratch.app();
    let id = id_of(&app, "torch").await;
    let (contour, seam) = ("e4_eye_in_hand_contour_follow", "e5_tilted_plane_laser");
    let of_cell = format!(
        "config?cell=torch&content_hash={}",
        id["content_hash"].as_str().unwrap()
    );
    let made = ok(&app, &format!("/api/scenarios/{contour}/{of_cell}"), None).await;
    assert_eq!(made["task"]["tool_gap_mm"], 5.0);
    // Reading a seam scenario without a panel puts one on the table of the cell, as its run does.
    let mut panel = ok(&app, &format!("/api/scenarios/{seam}/config"), None).await;
    let of_config = json!({ "config": panel, "cell": id });
    let without_panel = panel["task"].as_object_mut().unwrap();
    without_panel.remove("surface_3d").unwrap();
    let steers = |text: &str| {
        assert!(
            text.contains("does not steer the tip of a tool yet"),
            "{text}"
        )
    };
    for (uri, body) in [
        ("/api/run", json!({ "scenario": seam, "cell": id })),
        ("/api/run-config", of_config.clone()),
        ("/api/preview-scene", of_config.clone()),
        (
            "/api/compare",
            json!({ "preset": "e5_nominal_vs_calib_mismatch", "cell": id }),
        ),
    ] {
        steers(refused(&app, uri, body).await["error"].as_str().unwrap());
    }
    let (status, body) = call(&app, &format!("/api/scenarios/{seam}/{of_cell}"), None).await;
    assert_eq!(status, StatusCode::UNPROCESSABLE_ENTITY);
    steers(&String::from_utf8_lossy(&body));
    panel["task"]["seam_kind"] = "tilted_plane_seam".into();
    let older = older_form::without_task(&serde_json::from_value(panel.clone()).unwrap());
    for config in [panel, older] {
        let read = json!({ "config": config, "cell": id });
        let why = refused(&app, "/api/read-config", read).await;
        let why = why["error"].as_str().unwrap();
        assert!(why.contains("laser.control.desired_standoff_m"), "{why}");
        steers(why);
    }
    // A live run is refused before it starts, too.
    for body in [json!({ "scenario": seam, "cell": id }), of_config] {
        let why = refused(&app, "/api/live", body).await;
        steers(why["error"].as_str().unwrap());
    }
    let body = json!({ "scenario": "e0_pbvs_converge", "cell": id });
    let run = ok(&app, "/api/run", Some(body)).await;
    assert_eq!(run["log"]["tool"], "torch");
    // The contour runs steer it.
    for (uri, body) in [
        ("/api/run", json!({ "scenario": contour, "cell": id })),
        ("/api/run-config", json!({ "config": made, "cell": id })),
    ] {
        let run = ok(&app, uri, Some(body)).await;
        assert!(run["log"]["summary"]["tilt_max_deg"].is_f64(), "{uri}");
    }
}

/// In a cell with a tool the user goes from a contour to a set point and back, with a preset and
/// with changes of his own. What the user did not touch is refused at no step.
#[tokio::test]
async fn a_changed_task_fits_to_the_tool_of_the_cell() {
    let scratch = Scratch::new("change-task");
    scratch.cell("torch", |c| {
        c["tools"] = json!([{
            "id": "torch",
            "parent_se3_self": {"rotation": [0.0, 0.0, 0.0, 1.0], "translation": [0.0, 0.0, 0.3]},
        }]);
        c["uncertainty"]["tools"] = json!({"torch": null});
    });
    let app = scratch.app();
    let id = id_of(&app, "torch").await;
    let hash = id["content_hash"].as_str().unwrap();
    for (slug, setting) in [
        ("e0_line_follow_disturbance", "tool_gap_mm"),
        ("e4_eye_in_hand_contour_follow", "tool_gap_mm"),
        ("e0_pbvs_converge", "height_m"),
    ] {
        let uri = format!("/api/scenarios/{slug}/config?cell=torch&content_hash={hash}");
        let preset = ok(&app, &uri, None).await;
        let mut mine = preset.clone();
        let value = mine["task"][setting].as_f64().unwrap() * 1.2;
        mine["task"][setting] = value.into();
        for first in [preset, mine] {
            let home = &first["task"]["kind"];
            let away = if *home == "set_point" {
                "planar_contour"
            } else {
                "set_point"
            };
            let (mut config, mut kept) = (first.clone(), json!({}));
            for change in [json!({ "kind": away }), json!({ "kind": home })] {
                let body = json!({ "config": config, "kept": kept, "change": change, "cell": id });
                let changed = ok(&app, "/api/change-task", Some(body)).await;
                (config, kept) = (changed["config"].clone(), changed["kept"].clone());
                let body = json!({ "config": config, "cell": id });
                ok(&app, "/api/preview-scene", Some(body)).await;
            }
            assert_eq!(config, first, "{slug}");
        }
    }
}

/// A saved run is drawn in the cell that made it, by content, and in no other.
#[tokio::test]
async fn a_saved_log_is_drawn_in_its_own_cell_or_not_at_all() {
    let scratch = Scratch::new("log");
    let app = scratch.app();
    let cell = id_of(&app, NAME).await;
    let body = json!({ "scenario": SCENARIO, "cell": cell });
    let run = ok(&app, "/api/run", Some(body)).await;
    let log = &run["log"];

    let same = scratch.saved_run(log).await;
    assert_eq!(same["cell"]["id"], cell);
    assert_eq!(same["link_frames"], run["link_frames"]);
    assert!(off_by(&same, &scratch.workcell(), 5) < 1e-6);

    // The same content under another name.
    let file = |name: &str| scratch.0.join(format!("cells/{name}.json"));
    std::fs::rename(file(NAME), file("renamed")).unwrap();
    let renamed = scratch.saved_run(log).await;
    assert_eq!(renamed["cell"]["id"]["name"], "renamed");
    assert_eq!(renamed["link_frames"], run["link_frames"]);

    // No such content: the log is shown, and nothing is drawn.
    let steps = log["steps"].as_array().unwrap().len();
    std::fs::remove_file(file("renamed")).unwrap();
    let missing = scratch.saved_run(log).await;
    scratch.cell(NAME, |c| c["floor_z_m"] = json!(-0.9));
    let changed = scratch.saved_run(log).await;
    for (run, text) in [
        (missing, "This server has no such cell"),
        (changed, "has another content"),
    ] {
        let why = run["no_scene"].as_str().unwrap();
        assert!(why.contains(text) && why.contains(NAME), "{why}");
        assert!(
            why.contains(cell["content_hash"].as_str().unwrap()),
            "{why}"
        );
        assert_eq!(run["log"]["steps"].as_array().unwrap().len(), steps);
        for drawn in ["cell", "link_frames", "external_camera_pose", "workpiece"] {
            assert!(run.get(drawn).is_none(), "{drawn}");
        }
    }
}

/// A log is a file from elsewhere: the name of its cell is no path.
#[tokio::test]
async fn the_cell_of_a_saved_log_is_never_read_outside_the_folder() {
    let scratch = Scratch::new("escape");
    let app = scratch.app();
    let body = json!({ "scenario": SCENARIO });
    let mut log = ok(&app, "/api/run", Some(body)).await["log"].clone();
    let outside = scratch.outside();
    for name in [
        "../../secret".to_owned(),
        outside.join("secret").display().to_string(),
    ] {
        log["cell"] = json!({ "name": name, "content_hash": "0".repeat(16) });
        let run = scratch.saved_run(&log).await;
        assert!(run["no_scene"].as_str().unwrap().contains("no such cell"));
        assert!(!run.to_string().contains(SECRET));
    }
}
