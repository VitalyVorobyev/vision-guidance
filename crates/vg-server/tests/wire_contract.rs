//! Wire contract between the Rust `RunResponse` and the Studio's hand-written TypeScript types.
//!
//! Each case runs a scenario through the router, trims the response to a handful of steps
//! (the first step of every distinct observation / command / track state) and short lists,
//! and checks it against a generated TypeScript module in `web/src/types/__fixtures__/`:
//!
//! ```ts
//! import type { RunResponse } from "../api";
//! export default { …json… } satisfies RunResponse;
//! ```
//!
//! `bun run typecheck` then checks the literal against `web/src/types/api.ts` with excess
//! property and literal-union checks, so a field the Rust side sends that TypeScript does
//! not declare (or declares with another type) fails the web typecheck.
//!
//! This test fails when a checked-in fixture is stale. On the platform that generated it
//! (recorded in its header) the module must match byte for byte; elsewhere floating-point
//! results may differ (system `libm`), so only the JSON shape (keys and value kinds) must
//! match. Regenerate with:
//!
//! ```bash
//! VG_BLESS_WIRE=1 cargo test -p vg-server --test wire_contract
//! ```

use std::collections::{BTreeMap, BTreeSet};
use std::path::PathBuf;

use axum::body::Body;
use axum::http::{Request, StatusCode};
use http_body_util::BodyExt;
use serde_json::Value;
use tower::ServiceExt;
use vg_eval::{ScenarioConfig, list_scenarios, scenario_schema};
use vg_server::{AppState, build_router};

/// Name of the program in the fixtures.
const FIXTURE_PROGRAM: &str = "0.1.0 (0123456789ab)";
/// Host wall-clock fields, zeroed so the fixture is deterministic.
const WALL_KEYS: [&str; 3] = ["wall_step_ms", "total_wall_time_ms", "wall_time_ms"];
/// Per-stage timing keys: removed (not zeroed) so hashes of logs without them are unchanged.
const TIMING_KEYS: [&str; 3] = ["stage_wall_ms", "stage_wall_p50_ms", "stage_wall_p95_ms"];
/// Most steps kept in a fixture.
const MAX_STEPS: usize = 8;
/// Longest list of objects or arrays kept anywhere else (scalar arrays are tuples or short
/// series and are kept whole).
const MAX_LIST: usize = 3;
/// Per-step series of an object-follow report, trimmed with the steps.
const STEP_SERIES: [&str; 5] = [
    "time_s",
    "follow_pos_mm",
    "follow_rot_deg",
    "est_pos_mm",
    "est_rot_deg",
];

fn fixture_dir() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../web/src/types/__fixtures__")
}

fn platform_key() -> String {
    format!("{}-{}", std::env::consts::ARCH, std::env::consts::OS)
}

async fn request(app: &axum::Router, method: &str, uri: &str, body: Option<Value>) -> Value {
    answer(app, method, uri, body, StatusCode::OK).await
}

async fn answer(
    app: &axum::Router,
    method: &str,
    uri: &str,
    body: Option<Value>,
    status: StatusCode,
) -> Value {
    let builder = Request::builder()
        .method(method)
        .uri(uri)
        .header("content-type", "application/json");
    let body = body.map_or_else(Body::empty, |b| Body::from(b.to_string()));
    let resp = app
        .clone()
        .oneshot(builder.body(body).unwrap())
        .await
        .unwrap();
    assert_eq!(resp.status(), status, "{method} {uri}");
    let bytes = resp.into_body().collect().await.unwrap().to_bytes();
    serde_json::from_slice(&bytes).unwrap()
}

/// What makes a step worth keeping: its observation, command and object-track states.
fn step_key(step: &Value) -> String {
    let op = &step["object_pose"];
    [
        &step["observation"]["status"],
        &step["command"]["status"],
        &step["recovery_event"]["kind"],
        &op["track_state"],
        &op["update"],
        &op["detection"],
        &Value::Bool(op["scene"].is_object()),
        &Value::Bool(op["static_view"]["blind"] == true),
    ]
    .iter()
    .map(|v| v.to_string())
    .collect::<Vec<_>>()
    .join("|")
}

fn select<T: Clone>(items: &[T], keep: &[usize]) -> Vec<T> {
    keep.iter().filter_map(|&i| items.get(i).cloned()).collect()
}

fn select_in(v: &mut Value, keep: &[usize]) {
    if let Some(items) = v.as_array() {
        *v = Value::Array(select(items, keep));
    }
}

/// Zero the wall-clock fields and cut lists of objects or arrays to [`MAX_LIST`] entries.
fn trim(v: &mut Value) {
    match v {
        Value::Object(map) => {
            map.retain(|k, _| !TIMING_KEYS.contains(&k.as_str()));
            for (k, child) in map.iter_mut() {
                if WALL_KEYS.contains(&k.as_str()) {
                    *child = Value::from(0.0);
                } else {
                    trim(child);
                }
            }
        }
        Value::Array(items) => {
            if items.iter().any(|x| x.is_object() || x.is_array()) {
                items.truncate(MAX_LIST);
            }
            items.iter_mut().for_each(trim);
        }
        _ => {}
    }
}

/// Keep the first step of every distinct [`step_key`] (at most [`MAX_STEPS`]) and the
/// per-step arrays aligned with them, then [`trim`] the rest.
fn reduce(mut run: Value, run_id: &str) -> Value {
    run["run_id"] = Value::from(run_id);
    // This program has another name with every commit.
    if run["log"]["program"] == vg_program::PROGRAM {
        run["log"]["program"] = Value::from(FIXTURE_PROGRAM);
    }
    if run["log"]["host_platform"] == platform_key() {
        run["log"]["host_platform"] = Value::from("aarch64-macos");
    }
    if let Some(note) = run.get("program_note").and_then(Value::as_str) {
        run["program_note"] = note.replace(vg_program::PROGRAM, FIXTURE_PROGRAM).into();
    }
    let steps = run["log"]["steps"].as_array().unwrap().clone();
    let mut seen = BTreeSet::new();
    let keep: Vec<usize> = steps
        .iter()
        .enumerate()
        .filter(|(_, s)| seen.insert(step_key(s)))
        .map(|(i, _)| i)
        .take(MAX_STEPS)
        .collect();

    let mut kept_steps: Vec<Value> = select(&steps, &keep);
    kept_steps.iter_mut().for_each(trim);
    // A run of which only the log is here has no link poses.
    let drawn = run["link_keyframes"].is_array();
    let mut keyframes = Vec::new();
    if drawn {
        keyframes = select(run["link_keyframes"].as_array().unwrap(), &keep);
        keyframes.iter_mut().for_each(trim);
        select_in(&mut run["link_frames"]["samples"], &keep);
    }
    if run["object_follow"].is_object() {
        for key in STEP_SERIES {
            select_in(&mut run["object_follow"][key], &keep);
        }
    }

    // Trim everything else with the kept per-step lists taken out.
    run["log"]["steps"] = Value::Array(Vec::new());
    let mut samples = Value::Null;
    if drawn {
        run["link_keyframes"] = Value::Array(Vec::new());
        samples = run["link_frames"]["samples"].take();
    }
    trim(&mut run);
    run["log"]["steps"] = Value::Array(kept_steps);
    if drawn {
        run["link_keyframes"] = Value::Array(keyframes);
        run["link_frames"]["samples"] = samples;
    }
    run
}

/// Values whose compact JSON is at most this long are written on one line.
const INLINE_WIDTH: usize = 96;

/// Indented JSON with short values (most tuples and scalar lists) kept on one line.
fn pretty(v: &Value, indent: usize, out: &mut String) {
    let compact = v.to_string();
    if compact.len() <= INLINE_WIDTH {
        out.push_str(&compact);
        return;
    }
    let pad = "  ".repeat(indent + 1);
    match v {
        Value::Object(map) => {
            out.push_str("{\n");
            for (i, (k, x)) in map.iter().enumerate() {
                out.push_str(&pad);
                out.push_str(&Value::from(k.as_str()).to_string());
                out.push_str(": ");
                pretty(x, indent + 1, out);
                out.push_str(if i + 1 < map.len() { ",\n" } else { "\n" });
            }
            out.push_str(&"  ".repeat(indent));
            out.push('}');
        }
        Value::Array(items) => {
            out.push_str("[\n");
            for (i, x) in items.iter().enumerate() {
                out.push_str(&pad);
                pretty(x, indent + 1, out);
                out.push_str(if i + 1 < items.len() { ",\n" } else { "\n" });
            }
            out.push_str(&"  ".repeat(indent));
            out.push(']');
        }
        _ => out.push_str(&compact),
    }
}

fn render_module(ty: &str, json: &Value) -> String {
    let mut body = String::new();
    pretty(json, 0, &mut body);
    format!(
        "// Generated by crates/vg-server/tests/wire_contract.rs from a real response \
         (trimmed). Do not edit.\n\
         // Regenerate: VG_BLESS_WIRE=1 cargo test -p vg-server --test wire_contract\n\
         // Platform: {}\n\
         import type {{ {ty} }} from \"../api\";\n\
         \n\
         export default {body} satisfies {ty};\n",
        platform_key()
    )
}

/// The platform and JSON body of a fixture module written by [`render_module`].
fn parse_module(ty: &str, text: &str) -> (String, Value) {
    let platform = text
        .lines()
        .find_map(|l| l.strip_prefix("// Platform: "))
        .unwrap_or_default()
        .to_owned();
    let start = text.find("export default ").expect("export default") + 15;
    let end = text.rfind(&format!(" satisfies {ty};")).expect("satisfies");
    (platform, serde_json::from_str(&text[start..end]).unwrap())
}

/// Keys and value kinds of a JSON value, merged over every element of every array.
#[derive(Debug, Default, PartialEq)]
struct Shape {
    kinds: BTreeSet<&'static str>,
    fields: BTreeMap<String, Shape>,
    items: Option<Box<Shape>>,
}

impl Shape {
    fn of(v: &Value) -> Self {
        let mut s = Self::default();
        s.add(v);
        s
    }

    fn add(&mut self, v: &Value) {
        let kind = match v {
            Value::Null => "null",
            Value::Bool(_) => "bool",
            Value::Number(_) => "number",
            Value::String(_) => "string",
            Value::Array(items) => {
                let shape = self.items.get_or_insert_with(Box::default);
                items.iter().for_each(|x| shape.add(x));
                "array"
            }
            Value::Object(map) => {
                for (k, x) in map {
                    self.fields.entry(k.clone()).or_default().add(x);
                }
                "object"
            }
        };
        self.kinds.insert(kind);
    }
}

fn check_fixture(name: &str, run: Value) {
    check_typed_fixture(name, "RunResponse", &run);
}

fn check_typed_fixture(name: &str, ty: &str, run: &Value) {
    let path = fixture_dir().join(name);
    let module = render_module(ty, run);
    if std::env::var_os("VG_BLESS_WIRE").is_some() {
        std::fs::create_dir_all(fixture_dir()).unwrap();
        std::fs::write(&path, &module).unwrap();
        return;
    }
    let text = std::fs::read_to_string(&path)
        .unwrap_or_else(|e| panic!("{}: {e}; regenerate with VG_BLESS_WIRE=1", path.display()));
    let (platform, checked_in) = parse_module(ty, &text);
    let stale = if platform == platform_key() {
        text != module
    } else {
        Shape::of(&checked_in) != Shape::of(run)
    };
    assert!(
        !stale,
        "{} is stale (the wire shape changed); regenerate it with \
         `VG_BLESS_WIRE=1 cargo test -p vg-server --test wire_contract` and run \
         `bun run typecheck` in web/",
        path.display()
    );
}

#[tokio::test]
async fn object_follow_run_response_matches_the_typescript_fixture() {
    let app = build_router(AppState::new(), None);
    let slug = "g7_occlusion_reacquire";
    let mut cfg = request(&app, "GET", &format!("/api/scenarios/{slug}/config"), None).await;
    // A short run that still detects, tracks, loses the object behind the occluder and
    // re-acquires it.
    cfg["duration_s"] = Value::from(0.8);
    cfg["task"]["occluder"]["start_s"] = Value::from(0.35);
    cfg["task"]["occluder"]["end_s"] = Value::from(0.55);
    let run = request(
        &app,
        "POST",
        "/api/run-config",
        Some(serde_json::json!({ "config": cfg })),
    )
    .await;
    assert!(run["object_follow"].is_object() && run["object_asset"].is_object());
    check_fixture("runResponse.g7.ts", reduce(run, "wire-fixture-g7"));
}

/// A photometric mesh scene: the config carries the photometric settings, the
/// `object_material` override included.
#[tokio::test]
async fn photometric_object_follow_run_response_matches_the_typescript_fixture() {
    let app = build_router(AppState::new(), None);
    let slug = "g7_housing_turntable_photometric";
    let mut cfg = request(&app, "GET", &format!("/api/scenarios/{slug}/config"), None).await;
    cfg["duration_s"] = Value::from(0.2);
    let run = request(
        &app,
        "POST",
        "/api/run-config",
        Some(serde_json::json!({ "config": cfg })),
    )
    .await;
    assert_eq!(
        run["log"]["config"]["render"]["photometric"]["object_material"],
        "machined_aluminum"
    );
    check_fixture(
        "runResponse.g7Photometric.ts",
        reduce(run, "wire-fixture-g7-photometric"),
    );
}

#[tokio::test]
async fn static_camera_run_response_matches_the_typescript_fixture() {
    let app = build_router(AppState::new(), None);
    let slug = "g8_static_guide_occluded";
    let cfg = request(&app, "GET", &format!("/api/scenarios/{slug}/config"), None).await;
    // The plate starts hiding the part about 2.4 s in; 3.2 s covers detect, track, the
    // masked approach and the first blind captures.
    let mut cfg = cfg;
    cfg["duration_s"] = Value::from(3.2);
    let run = request(
        &app,
        "POST",
        "/api/run-config",
        Some(serde_json::json!({ "config": cfg })),
    )
    .await;
    assert!(run["object_follow"]["static_guide"].is_object());
    check_fixture("runResponse.g8.ts", reduce(run, "wire-fixture-g8"));
}

#[tokio::test]
async fn cluttered_object_follow_run_response_matches_the_typescript_fixture() {
    let app = build_router(AppState::new(), None);
    let slug = "g7_clutter_proposals";
    let mut cfg = request(&app, "GET", &format!("/api/scenarios/{slug}/config"), None).await;
    // Survey, the understand result after its modelled latency, approach.
    cfg["duration_s"] = Value::from(0.6);
    let run = request(
        &app,
        "POST",
        "/api/run-config",
        Some(serde_json::json!({ "config": cfg })),
    )
    .await;
    assert!(run["object_follow"]["scene"].is_object());
    assert!(run["object_asset"]["extra_instances"].is_array());
    check_fixture(
        "runResponse.g7Clutter.ts",
        reduce(run, "wire-fixture-g7-clutter"),
    );
}

#[tokio::test]
async fn contour_follow_run_response_matches_the_typescript_fixture() {
    let app = build_router(AppState::new(), None);
    let run = request(
        &app,
        "POST",
        "/api/run",
        Some(serde_json::json!({ "scenario": "e4_eye_in_hand_contour_follow" })),
    )
    .await;
    assert!(run["workpiece"].is_object() && run["object_follow"].is_null());
    check_fixture("runResponse.e4.ts", reduce(run, "wire-fixture-e4"));
}

/// A saved run whose cell is not here, with a seed that the page cannot keep: the page gets the
/// log, why nothing is drawn and why the run cannot be repeated.
#[tokio::test]
async fn a_saved_run_without_its_cell_matches_the_typescript_fixture() {
    let cfg = vg_eval::ScenarioConfig::preset(vg_eval::ScenarioId::E4EyeInHandContourFollow);
    let mut log = vg_eval::run_scenario(&cfg).unwrap();
    log.cell.as_mut().unwrap().content_hash = "0".repeat(16);
    log.seed = vg_server::MAX_SEED + 2;
    log.config["seed"] = log.seed.into();
    let mut state = AppState::new();
    state.open_log(log).expect("another cell");
    let run = request(&build_router(state, None), "GET", "/api/saved-run", None).await;
    let run = reduce(run, "wire-fixture-log-only");
    check_typed_fixture("savedRun.logOnly.ts", "LoggedRun", &run);
}

/// Every scenario with its settings. The page is tested with this list, so that each new preset is
/// too. The long texts are kept for the first one only.
#[tokio::test]
async fn the_list_of_scenarios_matches_the_typescript_fixture() {
    let app = build_router(AppState::new(), None);
    let mut list = request(&app, "GET", "/api/scenarios?include=regression", None).await;
    for scenario in list.as_array_mut().unwrap().iter_mut().skip(1) {
        let fields = scenario.as_object_mut().unwrap();
        for text in ["goal", "success_criteria", "pipeline", "fidelity_note"] {
            fields.remove(text);
        }
    }
    check_typed_fixture("scenarioList.ts", "ScenarioList", &list);
}

/// The preview of a laser panel that is not at its place on the table.
#[tokio::test]
async fn the_place_of_a_panel_matches_the_typescript_fixture() {
    let app = build_router(AppState::new(), None);
    let uri = "/api/scenarios/e5_tilted_plane_laser/config";
    let mut config = request(&app, "GET", uri, None).await;
    config["task"]["surface_3d"]["yaw_deg"] = Value::from(20.0);
    let body = serde_json::json!({ "config": config });
    let preview = request(&app, "POST", "/api/preview-scene", Some(body)).await;
    check_typed_fixture("panelPlace.ts", "PanelPlace", &preview["panel_place"]);
}

/// A setting out of its range and a rule between two settings.
#[tokio::test]
async fn a_refused_configuration_matches_the_typescript_fixture() {
    let app = build_router(AppState::new(), None);
    let uri = "/api/scenarios/e0_line_follow_disturbance/config";
    let mut config = request(&app, "GET", uri, None).await;
    config["dt_s"] = Value::from(1.0);
    config["task"]["part_elevation_mm"] = Value::from(10.0);
    let body = Some(serde_json::json!({ "config": config }));
    let refused = StatusCode::BAD_REQUEST;
    let error = answer(&app, "POST", "/api/run-config", body, refused).await;
    check_typed_fixture("configRefused.ts", "ApiErrorBody", &error);
}

/// A configuration with two remarks, and the same one with another task.
#[tokio::test]
async fn a_read_and_a_changed_configuration_match_the_typescript_fixtures() {
    let app = build_router(AppState::new(), None);
    let uri = "/api/scenarios/e4_photometric_metallic_glare/config";
    let mut config = request(&app, "GET", uri, None).await;
    config["task"]["controller"] = Value::from("pbvs");
    let body = serde_json::json!({ "config": config });
    let read = request(&app, "POST", "/api/read-config", Some(body)).await;
    assert_eq!(read["notes"].as_array().unwrap().len(), 2);
    check_typed_fixture("configRead.ts", "ReadConfigResponse", &read);
    let body = serde_json::json!({
        "config": read["config"],
        "change": { "kind": "part_following" },
    });
    let changed = request(&app, "POST", "/api/change-task", Some(body)).await;
    // A seam run has another renderer, so all three settings are kept.
    let body = serde_json::json!({
        "config": changed["config"],
        "kept": changed["kept"],
        "change": { "kind": "seam" },
    });
    let changed = request(&app, "POST", "/api/change-task", Some(body)).await;
    check_typed_fixture("taskChanged.ts", "ChangeTaskResponse", &changed);
}

/// Removes the explanations, so that the fixture changes with the settings only.
fn without_texts(schema: &mut Value) {
    match schema {
        Value::Object(map) => {
            map.retain(|key, x| key != "$schema" && !(key == "description" && x.is_string()));
            map.values_mut().for_each(without_texts);
        }
        Value::Array(items) => items.iter_mut().for_each(without_texts),
        _ => {}
    }
}

/// What the form of all settings is built from.
#[tokio::test]
async fn the_schema_of_a_scenario_matches_the_typescript_fixture() {
    let app = build_router(AppState::new(), None);
    let mut schema = request(&app, "GET", "/api/scenario-schema", None).await;
    without_texts(&mut schema);
    check_typed_fixture("scenarioSchema.ts", "JsonSchema", &schema);
}

/// A setting that only some tasks can have belongs into their blocks. The form would show it for
/// every task, and nothing takes it out when the task changes. The settings to try come from the
/// schema, so a new one fails here until it has a value.
#[test]
fn every_task_can_have_the_settings_that_stand_beside_it() {
    let presets: Vec<ScenarioConfig> = list_scenarios()
        .iter()
        .map(|scenario| ScenarioConfig::preset(scenario.id))
        .collect();
    // What no preset has.
    let values = BTreeMap::from([
        ("custom_title", Value::from("Mine")),
        ("cell", Value::from(vg_sim::FIXED_CAMERA_CELL)),
    ]);
    let written: Vec<Value> = presets
        .iter()
        .map(|cfg| serde_json::to_value(cfg).unwrap())
        .collect();
    let schema = scenario_schema();
    let can_be_off = |schema: &Value| {
        let is_null = |s: &Value| s["type"] == "null";
        let kinds = schema["type"].as_array();
        schema.get("default") == Some(&Value::Null)
            || kinds.is_some_and(|kinds| kinds.iter().any(|kind| kind == "null"))
            || schema["anyOf"]
                .as_array()
                .is_some_and(|of| of.iter().any(is_null))
    };
    let optional = schema["properties"].as_object().unwrap().iter();
    let settings: Vec<(&str, Value)> = optional
        .filter(|(_, schema)| can_be_off(schema))
        .map(|(name, _)| {
            let of_preset = written.iter().map(|cfg| &cfg[name]).find(|v| !v.is_null());
            let value = values.get(name.as_str()).or(of_preset);
            let value = value.unwrap_or_else(|| panic!("add a value of `{name}` to this test"));
            (name.as_str(), value.clone())
        })
        .collect();

    let mut tasks: Vec<Value> = Vec::new();
    for cfg in &written {
        if !tasks.contains(&cfg["task"]["kind"]) {
            tasks.push(cfg["task"]["kind"].clone());
        }
    }
    assert_eq!(tasks.len(), 5, "a preset of each task: {tasks:?}");
    for (name, value) in settings {
        for task in &tasks {
            let of_task = |cfg: &&Value| cfg["task"]["kind"] == *task;
            let mut cfg = written.iter().find(of_task).unwrap().clone();
            cfg[name] = value.clone();
            let cfg: ScenarioConfig = serde_json::from_value(cfg).unwrap();
            let errors = cfg.validate().err().unwrap_or_default();
            assert!(!errors.iter().any(|e| e.path == name), "{name}: {task}");
        }
    }
}

/// The built-in cell, one that can be chosen, one with errors and one that cannot be run.
#[tokio::test]
async fn the_cell_list_and_the_robot_match_the_typescript_fixtures() {
    let root = std::env::temp_dir().join(format!("vg-wire-cells-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&root);
    std::fs::create_dir_all(root.join("cells")).unwrap();
    std::fs::create_dir_all(root.join("robots/ur5e")).unwrap();
    let robot = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../assets/robots/ur5e");
    for file in ["robot.json", "robot.urdf"] {
        std::fs::copy(robot.join(file), root.join("robots/ur5e").join(file)).unwrap();
    }
    let write = |name: &str, edit: fn(&mut Value)| {
        let mut cell: Value = serde_json::from_str(vg_sim::BUILT_IN_CELL_JSON).unwrap();
        edit(&mut cell);
        let file = root.join(format!("cells/{name}.json"));
        std::fs::write(file, cell.to_string()).unwrap();
    };
    write("low-floor", |c| c["floor_z_m"] = Value::from(-0.9));
    write("no-table", |c| c["table_size_m"][0] = Value::from(-1.0));
    write("sigma", |c| {
        c["uncertainty"]["robot"] = serde_json::json!({
            "position_sigma_mm": 0.1,
            "rotation_sigma_deg": 0.02,
            "joint_noise_sigma_deg": 0.0,
        });
    });
    let folder = vg_sim::CellFolder::open(&root).unwrap();
    // No meshes here, whatever this checkout has.
    let state = AppState::new()
        .with_robot_assets_dir(&root)
        .with_cell_folder(folder);
    let app = build_router(state, None);
    let cells = request(&app, "GET", "/api/cells", None).await;
    let states: Vec<&Value> = cells["cells"]
        .as_array()
        .unwrap()
        .iter()
        .map(|c| &c["state"])
        .collect();
    let built_in = vg_sim::Cell::built_in_names().map(|_| "ready");
    let of_the_folder = ["ready", "invalid", "unsupported"];
    let expected: Vec<_> = built_in.chain(of_the_folder).collect();
    assert_eq!(states, expected);
    check_typed_fixture("cellList.ts", "CellList", &cells);
    let mut robot = request(&app, "GET", "/api/robot", None).await;
    trim(&mut robot);
    check_typed_fixture("robotInfo.ts", "RobotInfo", &robot);
    std::fs::remove_dir_all(&root).unwrap();
}
