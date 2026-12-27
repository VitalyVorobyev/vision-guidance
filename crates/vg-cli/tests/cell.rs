//! `vg-cli cell <file>`: the three answers and their exit codes. `vg-cli run --cell <file>`.

use std::path::{Path, PathBuf};
use std::process::Command;

use serde_json::{Value, json};

const CELLS: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/../../assets/cells");

/// Run the program on `file`; its exit code and what it prints.
fn check(file: &Path) -> (i32, String) {
    let program = env!("CARGO_BIN_EXE_vg-cli");
    let output = Command::new(program).arg("cell").arg(file).output();
    let output = output.expect("runs");
    let text = String::from_utf8(output.stdout).expect("text");
    (output.status.code().expect("exit code"), text)
}

/// The built-in cell after `edit`, in a folder of its own with the files of its robot.
fn edited(name: &str, edit: impl FnOnce(&mut Value)) -> PathBuf {
    let folder = Path::new(env!("CARGO_TARGET_TMPDIR")).join(name);
    std::fs::create_dir_all(&folder).expect("folder");
    let cells = Path::new(CELLS);
    let text = std::fs::read_to_string(cells.join("ur5e-bench.json")).expect("built-in cell");
    let mut document: Value = serde_json::from_str(&text).expect("JSON");
    let manifest = &mut document["scene"]["robots"][0]["manifest"];
    let robot = cells.join(manifest.as_str().expect("path"));
    let robot = robot.parent().expect("folder of the robot");
    for file in ["robot.json", "robot.urdf"] {
        std::fs::copy(robot.join(file), folder.join(file)).expect("copied");
    }
    *manifest = json!("robot.json");
    edit(&mut document);
    let file = folder.join("cell.json");
    std::fs::write(&file, document.to_string()).expect("written");
    file
}

#[test]
fn a_valid_cell_that_the_simulator_can_run() {
    for file in [
        Path::new(CELLS).join("ur5e-bench.json"),
        edited("copy", |_| {}),
    ] {
        let (code, text) = check(&file);
        assert_eq!(code, 0, "{text}");
        assert!(text.starts_with("valid: "), "{text}");
        assert!(text.contains("the simulator can run this cell"), "{text}");
        assert!(!text.contains("note: "), "{text}");
    }
    let (code, text) = check(&edited("camera-beside", |d| {
        let cameras = d["scene"]["cameras"].as_array_mut().expect("cameras");
        let wrist = cameras.iter_mut().find(|c| c["id"] == "cam_eih");
        wrist.expect("a wrist camera")["parent_se3_self"]["translation"][1] = json!(-0.01);
    }));
    assert_eq!(code, 0, "{text}");
    assert!(
        text.contains("note: the wrist camera is beside the tool"),
        "{text}"
    );
}

/// The built-in cell with a straight tool of 300 mm, `x_m` beside the axis of the tool link.
fn with_tool(name: &str, x_m: f64) -> PathBuf {
    edited(name, |d| {
        d["tools"] = json!([{
            "id": "torch",
            "parent_se3_self": {"rotation": [0.0, 0.0, 0.0, 1.0], "translation": [x_m, 0.0, 0.3]},
        }]);
        d["uncertainty"]["tools"] = json!({"torch": null});
    })
}

/// The controller decides whether a run without images brings the tool to an edge. A user who
/// changes only the controller does not have to know which settings belong to the tool.
#[test]
fn a_changed_controller_runs_in_a_cell_with_a_tool() {
    let cell = with_tool("tool-controller", 0.0);
    let bench = Path::new(CELLS).join("ur5e-bench.json");
    let log = cell.with_file_name("controller.log.json");
    let run = |cell: &Path, args: &[&str]| -> Value {
        let mut command = Command::new(env!("CARGO_BIN_EXE_vg-cli"));
        command.arg("run").args(args);
        command.arg("--out").arg(&log).arg("--cell").arg(cell);
        let output = command.output().expect("runs");
        let text = String::from_utf8(output.stderr).expect("text");
        assert!(output.status.success(), "{args:?}: {text}");
        let log = std::fs::read_to_string(&log).expect("log");
        serde_json::from_str(&log).expect("JSON")
    };
    let line = "e0_line_follow_disturbance";
    let point = "e0_pbvs_converge";
    for (scenario, controller, task, gap_mm) in [
        (line, "pbvs", "set_point", Value::Null),
        (point, "contour_closed_loop", "planar_contour", json!(5.0)),
    ] {
        // The scenario by its name, and the configurations of its runs in both cells.
        let of_cell = run(&cell, &[scenario])["config"].take();
        let of_bench = run(&bench, &[scenario])["config"].take();
        let mut sources = vec![vec![scenario.to_owned()]];
        for (name, config) in [("of-cell", of_cell), ("of-bench", of_bench)] {
            let file = cell.with_file_name(format!("{scenario}-{name}.json"));
            std::fs::write(&file, config.to_string()).expect("written");
            sources.push(vec!["--config".to_owned(), file.display().to_string()]);
        }
        for source in &sources {
            let mut args: Vec<&str> = source.iter().map(String::as_str).collect();
            args.extend(["--controller", controller]);
            let log = run(&cell, &args);
            assert_eq!(log["tool"], "torch");
            assert_eq!(log["config"]["task"]["kind"], task, "{args:?}");
            assert_eq!(log["config"]["task"]["tool_gap_mm"], gap_mm, "{args:?}");
        }
    }
}

/// The tool is printed for comparison with the robot controller, and the text says which tasks it
/// stops and what to do.
#[test]
fn a_cell_with_a_tool() {
    let (code, text) = check(&with_tool("tool", 0.0));
    assert_eq!(code, 0, "{text}");
    for part in [
        "z 300.000 mm; rotation about the fixed axes x 0.000, then y 0.000, then z 0.000 deg",
        "q1 to q4: 1.000000, 0.000000, 0.000000, 0.000000",
        "300.0 mm in front of the tool link; the tool points along +Z and travels along +X",
        "note: tools: the controller of the seam runs does not steer the tip",
        "Without `tools` and `uncertainty.tools`",
    ] {
        assert!(text.contains(part), "{part}: {text}");
    }
    // Inside the image, but less than the search window from its border.
    let (_, text) = check(&with_tool("tool-border", 0.075));
    assert!(text.contains("less 22 px on each side"), "{text}");
}

#[test]
fn a_cell_that_is_not_valid() {
    let file = edited("not-valid", |d| {
        for sigma in ["position_sigma_mm", "rotation_sigma_deg"] {
            for camera in ["wrist_camera", "external_camera"] {
                d["uncertainty"][camera][sigma] = json!(-1.0);
            }
        }
        for i in 0..4 {
            d["arm_capsules"][i]["radius_m"] = json!(5.0);
        }
        d["table_size_m"] = json!([99.0, 99.0]);
        d["pedestal_size_m"] = json!([99.0, 99.0]);
    });
    let (code, text) = check(&file);
    assert_eq!(code, 1, "{text}");
    assert!(text.starts_with("not valid: "), "{text}");
    assert!(text.contains("table_size_m[0]: must be"), "{text}");
    assert!(text.ends_with("  and 2 more\n"), "{text}");
    assert_eq!(text.lines().count(), 12, "{text}");
    assert!(!text.contains("simulator"), "{text}");

    let (code, text) = check(Path::new("no-such-cell.json"));
    assert_eq!(code, 1, "{text}");
    assert!(text.contains("cannot read"), "{text}");
}

#[test]
fn a_valid_cell_that_the_simulator_cannot_run_yet() {
    let file = edited("not-yet", |d| d["uncertainty"]["table"] = Value::Null);
    let (code, text) = check(&file);
    assert_eq!(code, 2, "{text}");
    assert!(text.starts_with("valid: "), "{text}");
    assert!(text.contains("cannot run this cell yet"), "{text}");
    assert!(text.contains("uncertainty.table: null"), "{text}");
}

/// Run a short scenario, in the cell of `cell` if there is one. The log, or what went wrong.
fn run(name: &str, cell: Option<&Path>) -> Result<Value, String> {
    let log = Path::new(env!("CARGO_TARGET_TMPDIR")).join(format!("{name}.log.json"));
    let mut command = Command::new(env!("CARGO_BIN_EXE_vg-cli"));
    command
        .args(["run", "g1_pose_reach_nominal", "--out"])
        .arg(&log);
    if let Some(cell) = cell {
        command.arg("--cell").arg(cell);
    }
    let output = command.output().expect("runs");
    if !output.status.success() {
        return Err(String::from_utf8(output.stderr).expect("text"));
    }
    let text = std::fs::read_to_string(log).expect("log");
    Ok(serde_json::from_str(&text).expect("JSON"))
}

/// Without `--cell`, every command takes the cell that the scenario names. `sweep` prints no cell, but
/// this scenario stops as it must in its own cell only.
#[test]
fn every_command_runs_a_scenario_in_the_cell_that_it_names() {
    let folder = Path::new(env!("CARGO_TARGET_TMPDIR"));
    let bench = Path::new(CELLS).join("ur5e-bench.json");
    let [bench, log, config] = [
        bench,
        folder.join("own-cell.log.json"),
        folder.join("own-cell.config.json"),
    ]
    .map(|p| p.to_str().expect("text").to_owned());
    let cell_of_log = || {
        let text = std::fs::read_to_string(&log).expect("log");
        let log: Value = serde_json::from_str(&text).expect("JSON");
        log["cell"]["name"].as_str().expect("a name").to_owned()
    };
    let mut others = 0;
    for descriptor in vg_eval::list_scenarios() {
        let cfg = vg_eval::ScenarioConfig::preset(descriptor.id);
        let Some(own) = &cfg.cell else {
            continue;
        };
        others += 1;
        output(&["export-config", cfg.id.slug(), "--out", &config]);
        let text = std::fs::read_to_string(&config).expect("a configuration");
        let mut short: Value = serde_json::from_str(&text).expect("JSON");
        assert_eq!(short["cell"], json!(own));
        short["duration_s"] = json!(0.2);
        std::fs::write(&config, short.to_string()).expect("written");
        output(&["run", "--config", &config, "--out", &log]);
        assert_eq!(cell_of_log(), *own, "{}", cfg.id.slug());
    }
    assert_eq!(others, 6);

    let guard = "e5_grazing_ray_guard";
    output(&["run", guard, "--out", &log]);
    assert_eq!(cell_of_log(), "ur5e-grazing-laser");
    let (_, notes) = output(&["run", guard, "--cell", &bench, "--out", &log]);
    assert_eq!(cell_of_log(), "ur5e-bench");
    assert!(notes.contains("is made for"), "{notes}");

    let (sweep, _) = output(&["sweep", guard, "--delays-ms", "0"]);
    assert!(sweep.contains("success=true"), "{sweep}");
    let (compare, _) = output(&["compare", guard, "g1_pose_reach_nominal"]);
    assert!(compare.contains("cell=ur5e-grazing-laser "), "{compare}");
    assert!(compare.contains("cell=ur5e-bench "), "{compare}");
}

/// The joints of every step of a log.
fn joints(log: &Value) -> Vec<&Value> {
    let steps = log["steps"].as_array().expect("steps");
    steps.iter().map(|s| &s["q"]).collect()
}

#[test]
fn a_scenario_runs_in_the_cell_of_a_file() {
    let built_in = run("built-in", None).expect("a run");
    assert_eq!(built_in["cell"]["name"], "ur5e-bench");

    let copy = run("copy", Some(&edited("run-copy", |_| {}))).expect("a run");
    assert_eq!(copy["cell"]["name"], "cell");
    assert_eq!(joints(&copy), joints(&built_in));

    let home = |d: &mut Value| d["scene"]["robots"][0]["initial_q"][0] = json!(0.05);
    let other = run("other", Some(&edited("run-other", home))).expect("a run");
    assert_ne!(other["cell"]["content_hash"], copy["cell"]["content_hash"]);
    assert_ne!(joints(&other), joints(&built_in));
}

/// `vg-cli` with `args`; standard output and standard error of a run that ends well.
fn output(args: &[&str]) -> (String, String) {
    let output = Command::new(env!("CARGO_BIN_EXE_vg-cli"))
        .args(args)
        .output()
        .expect("runs");
    let text = |bytes| String::from_utf8(bytes).expect("text");
    let (out, error) = (text(output.stdout), text(output.stderr));
    assert!(output.status.success(), "{args:?}: {error}");
    (out, error)
}

#[test]
fn a_run_in_a_cell_file_prints_the_values_it_does_not_use() {
    let file = edited("run-unused", |_| {});
    let file = file.to_str().expect("path");
    let notes = |args: &[&str]| {
        let (_, error) = output(args);
        let lines = error.lines().filter(|l| l.starts_with("note: "));
        lines.map(str::to_owned).collect::<Vec<_>>()
    };
    let scenario = "e0_line_follow_disturbance";
    let lines = notes(&["run", scenario, "--cell", file]);
    // First what a reader of the result would expect in it, then everything.
    assert_eq!(lines.len(), 2, "{lines:?}");
    assert!(lines[0].contains("focal_sigma_px") && !lines[0].contains("pedestal_size_m"));
    assert!(lines[1].contains("pedestal_size_m"), "{lines:?}");
    assert_eq!(notes(&["run", scenario]), Vec::<String>::new());
}

#[test]
fn an_exported_panel_lies_on_the_table_of_the_cell() {
    let file = edited("export-higher", |d| {
        let z = &mut d["scene"]["frames"][0]["parent_se3_self"]["translation"][2];
        *z = json!(z.as_f64().expect("number") + 0.02);
    });
    let cell = ["--cell", file.to_str().expect("path")];
    let scenario = "e5_tilted_plane_laser";
    let export = |more: &[&str]| output(&[&["export-config", scenario][..], more].concat()).0;
    let height = |text: &str| {
        let config: Value = serde_json::from_str(text).expect("JSON");
        let panel = config["task"]["surface_3d"].as_object().expect("a panel");
        let panel = panel.get("origin_world_m").or_else(|| {
            let mut variants = panel.values();
            variants.find_map(|v| v.get("origin_world_m"))
        });
        panel.expect("origin")[2].as_f64().expect("height")
    };
    let (here, there) = (export(&[]), export(&cell));
    assert!((height(&there) - height(&here) - 0.02).abs() < 1e-12);

    let config = file.with_file_name("built-in.json");
    std::fs::write(&config, here).expect("written");
    let config = config.to_str().expect("path");
    let (_, error) = output(&[&["run", "--config", config][..], &cell].concat());
    assert!(
        error.contains("surface_3d") && error.contains("20.0 mm"),
        "{error}"
    );
}

#[test]
fn a_cell_that_cannot_run_is_an_error_that_names_the_field() {
    let not_valid = edited("run-not-valid", |d| d["floor_z_m"] = json!(99.0));
    let error = run("not-valid", Some(&not_valid)).expect_err("not valid");
    assert!(error.contains("floor_z_m"), "{error}");

    let not_yet = edited("run-not-yet", |d| d["uncertainty"]["table"] = Value::Null);
    let error = run("not-yet", Some(&not_yet)).expect_err("cannot run");
    assert!(error.contains("uncertainty.table: null"), "{error}");
}

#[test]
fn an_error_of_a_camera_that_the_cell_states_as_exact_is_refused_before_the_run() {
    let exact = edited("run-exact", |d| {
        d["uncertainty"]["wrist_camera"]["position_sigma_mm"] = json!(0.0);
    });
    let config = exact.with_file_name("config.json");
    let mut cfg = vg_eval::ScenarioConfig::preset(vg_eval::ScenarioId::E4EyeInHandContourFollow);
    cfg.duration_s = 0.2;
    let log = exact.with_file_name("log.json");
    let run = |cfg: &vg_eval::ScenarioConfig| {
        std::fs::write(&config, serde_json::to_string(cfg).expect("JSON")).expect("written");
        let mut command = Command::new(env!("CARGO_BIN_EXE_vg-cli"));
        command.arg("run").arg("--config").arg(&config);
        command.arg("--cell").arg(&exact).arg("--out").arg(&log);
        let output = command.output().expect("runs");
        let text = String::from_utf8(output.stderr).expect("text");
        (std::fs::remove_file(&log).is_ok(), text)
    };
    let (is_run, error) = run(&cfg);
    assert!(is_run, "{error}");
    cfg.calibration_mismatch.eih_dx_mm = 0.75;
    let (is_run, error) = run(&cfg);
    assert!(!is_run);
    for name in [
        "uncertainty.wrist_camera.position_sigma_mm",
        "calibration_mismatch.eih_dx_mm = 0.75",
    ] {
        assert!(error.contains(name), "{error}");
    }
}
