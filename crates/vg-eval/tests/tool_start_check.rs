//! A run with the tool of the cell starts only if tool, scenario and cameras fit together.

use serde_json::{Value, json};
use vg_core::StereoRigMode;
use vg_eval::{
    RunOptions, ScenarioConfig, ScenarioId, cell_notes, preset_in, run_scenario_with,
    scenario_workcell,
};
use vg_sim::{BUILT_IN_CELL_JSON, Cell, SimError};

/// Read a cell file from a folder of its own, beside the robot of the built-in cell.
fn load(name: &str, edit: impl FnOnce(&mut Value)) -> Cell {
    let mut document: Value = serde_json::from_str(BUILT_IN_CELL_JSON).expect("built-in cell");
    let robot = concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../assets/robots/ur5e/robot.json"
    );
    let folder = std::path::Path::new(env!("CARGO_TARGET_TMPDIR")).join(name);
    std::fs::create_dir_all(&folder).expect("a folder for the cell");
    let up = "../".repeat(folder.components().count());
    document["scene"]["robots"][0]["manifest"] =
        json!(format!("{up}{}", robot.trim_start_matches('/')));
    edit(&mut document);
    let file = folder.join("cell.json");
    std::fs::write(&file, document.to_string()).expect("write the cell");
    Cell::load(&file).expect("a valid cell")
}

/// The built-in cell with a straight tool, `z_m` in front of the tool link.
fn with_tool(name: &str, x_m: f64, z_m: f64) -> Cell {
    load(name, |d| {
        d["tools"] = json!([{
            "id": "torch",
            "parent_se3_self": {"rotation": [0.0, 0.0, 0.0, 1.0], "translation": [x_m, 0.0, z_m]},
        }]);
        d["uncertainty"]["tools"] = json!({"torch": null});
    })
}

/// Why `cfg` does not start in `cell`. The type of the error puts the fault in the input.
#[track_caller]
fn refusal(cell: &Cell, cfg: &ScenarioConfig) -> String {
    match scenario_workcell(cell, cfg) {
        Ok(_) => panic!("{} starts", cfg.id.slug()),
        Err(error) => match error.downcast_ref() {
            Some(SimError::InvalidConfig(why)) => why.clone(),
            _ => panic!("not a refusal of the input: {error:#}"),
        },
    }
}

const CONTOUR: ScenarioId = ScenarioId::E4EyeInHandContourFollow;
const SEAM: ScenarioId = ScenarioId::E5TiltedPlaneLaser;

/// A preset for the cell passes every check and stops at the one that says that nothing steers
/// the tip yet. The same preset for a cell without a tool starts.
#[test]
fn a_preset_is_made_for_the_tool_of_its_cell() {
    let cell = with_tool("tool-fits", 0.0, 0.3);
    for id in [CONTOUR, SEAM] {
        let cfg = preset_in(&cell, id);
        assert_eq!(cfg.tool_gap_mm, Some(5.0));
        assert!(cfg.validate().is_ok());
        let why = refusal(&cell, &cfg);
        assert!(why.contains("no controller steers the tip"), "{why}");

        let bench = Cell::built_in();
        let plain = preset_in(bench, id);
        let written = |cfg: &ScenarioConfig| serde_json::to_string(cfg).expect("written");
        assert_eq!(written(&plain), written(&ScenarioConfig::preset(id)));
        scenario_workcell(bench, &plain).expect("starts");
    }
    // The goal of this task is a pose of the camera.
    let reach = preset_in(&cell, ScenarioId::G1PoseReachNominal);
    assert_eq!(reach.tool_gap_mm, None);
    let unused = cell_notes(&cell, &reach).unused;
    for field in ["tools", "uncertainty.tools"] {
        assert!(unused.iter().any(|f| f == field), "{field}: {unused:?}");
    }
    scenario_workcell(&cell, &reach).expect("starts");
}

/// A distance that the tool gives may not be stated a second time.
#[test]
fn a_distance_that_the_tool_gives_is_refused_by_name() {
    let cell = with_tool("tool-stated", 0.0, 0.3);
    let mut contour = preset_in(&cell, CONTOUR);
    contour.contour.desired_standoff_m = Some(0.35);
    let mut height = preset_in(&cell, SEAM);
    height.laser.control.desired_standoff_m = Some(0.35);
    let mut ahead = preset_in(&cell, SEAM);
    ahead.laser.control.tool_lookahead_m = Some(0.0);
    let mut no_gap = preset_in(&cell, CONTOUR);
    no_gap.tool_gap_mm = None;
    for (cfg, field) in [
        (contour, "contour.desired_standoff_m:"),
        (height, "laser.control.desired_standoff_m:"),
        (ahead, "laser.control.tool_lookahead_m:"),
        (no_gap, "tool_gap_mm: missing"),
    ] {
        let why = refusal(&cell, &cfg);
        assert!(why.starts_with(field), "{field} {why}");
    }
}

/// The fields of a tool belong to a run that uses one.
#[test]
fn a_gap_or_an_error_of_a_tool_that_the_run_does_not_have_is_refused() {
    let cell = with_tool("tool-unused", 0.0, 0.3);
    let gap = |mut cfg: ScenarioConfig| {
        cfg.tool_gap_mm = Some(5.0);
        cfg
    };
    let bench = Cell::built_in();
    let why = refusal(bench, &gap(ScenarioConfig::preset(CONTOUR)));
    assert!(
        why.starts_with("tool_gap_mm: the cell states no tool"),
        "{why}"
    );
    let why = refusal(
        &cell,
        &gap(preset_in(&cell, ScenarioId::G1PoseReachNominal)),
    );
    assert!(why.starts_with("tool_gap_mm: this run does not"), "{why}");
    let mut error = ScenarioConfig::preset(SEAM);
    error.tool_error_mm_deg = Some([1.0, 0.0, 0.0, 0.0, 0.0, 0.0]);
    let why = refusal(bench, &error);
    assert!(why.starts_with("tool_error_mm_deg: the cell"), "{why}");
}

/// The run says which pixel it would need. The built-in camera looks along the tool axis from
/// 40 mm in front of the tool link, with 520 px of focal length and 320 x 240 px. Worked out by
/// hand for a gap of 5 mm: a tip 80 mm to the side at 305 mm is seen 520 * 80 / 265 = 157 px beside
/// the centre.
#[test]
fn a_run_that_cannot_see_its_point_is_refused_with_the_pixel() {
    let cell = with_tool("tool-beside", 0.08, 0.3);
    let why = refusal(&cell, &preset_in(&cell, CONTOUR));
    assert!(
        why.contains("roles.wrist_camera does not see the edge under the tip"),
        "{why}"
    );
    assert!(
        why.contains("outside 320 x 240 less 22 px on each side"),
        "{why}"
    );
    let column = why.split("at (").nth(1).and_then(|t| t.split(',').next());
    let column: f64 = column.expect("a pixel").parse().expect("a number");
    assert!((column - 317.0).abs() < 3.0, "{why}");

    // The pair of the wrist has its own view.
    let mut pair = preset_in(&cell, CONTOUR);
    pair.stereo_rig = StereoRigMode::WristStereo;
    let why = refusal(&cell, &pair);
    assert!(why.contains("roles.wrist_stereo."), "{why}");

    // A run on a given path does not look at the edge.
    let blind = preset_in(&cell, ScenarioId::E4OpenLoopBaseline);
    let why = refusal(&cell, &blind);
    assert!(why.contains("no controller steers the tip"), "{why}");
}

/// The line crosses the axis of the built-in camera at a distance that a longer tool passes.
#[test]
fn a_laser_line_behind_the_tip_is_refused_with_the_distance() {
    let cell = with_tool("tool-long", 0.0, 0.6);
    let why = refusal(&cell, &preset_in(&cell, SEAM));
    assert!(why.contains("mm behind the tip of `torch`"), "{why}");
}

/// A small gap and an image scale that the trackers are not made for are worth a warning.
#[test]
fn a_small_gap_and_another_image_scale_are_named() {
    let cell = with_tool("tool-notes", 0.0, 0.38);
    let mut cfg = preset_in(&cell, CONTOUR);
    // 520 px / 345 mm = 1.51 px/mm.
    assert_eq!(cell_notes(&cell, &cfg).mismatch, Vec::<String>::new());
    // Three sigma of the table height are 0.6 mm.
    cfg.tool_gap_mm = Some(0.59);
    let notes = cell_notes(&cell, &cfg).mismatch;
    assert!(
        notes.len() == 1 && notes[0].starts_with("tool_gap_mm: 0.59 mm"),
        "{notes:?}"
    );

    let short = with_tool("tool-short", 0.0, 0.2);
    let notes = cell_notes(&short, &preset_in(&short, CONTOUR)).mismatch;
    assert!(
        notes.len() == 1 && notes[0].contains("165 mm above the part"),
        "{notes:?}"
    );
    assert!(notes[0].contains("3.15 px/mm"), "{notes:?}");
}

/// The run log names the tool of its cell, and has no such field without one.
#[test]
fn the_log_names_the_tool() {
    let cell = with_tool("tool-log", 0.0, 0.3);
    let run = |cell: &Cell| {
        let cfg = preset_in(cell, ScenarioId::E0PbvsConverge);
        let log = run_scenario_with(cell, &cfg, RunOptions::default()).expect("runs");
        serde_json::to_value(log).expect("written")
    };
    assert_eq!(run(&cell)["tool"], "torch");
    assert!(run(Cell::built_in()).get("tool").is_none());
}

/// The goal of a set-point run is a height of the camera, with a field of its own.
#[test]
fn a_set_point_run_has_its_own_height() {
    let bench = Cell::built_in();
    let end_height = |cfg: &ScenarioConfig| {
        assert!(cfg.validate().is_ok());
        let log = run_scenario_with(bench, cfg, RunOptions::default()).expect("runs");
        assert!(log.summary.success, "{:?}", log.summary.failure_reasons);
        let last = log.steps.last().expect("steps");
        last.true_world_se3_cam.translation.z
    };
    let mut cfg = preset_in(bench, ScenarioId::E0PbvsConverge);
    let preset = end_height(&cfg);
    cfg.contour.desired_standoff_m = Some(0.5);
    cfg.set_point_height_m = Some(0.40);
    assert!((end_height(&cfg) - preset - 0.05).abs() < 1e-3);

    let mut contour = preset_in(bench, CONTOUR);
    contour.set_point_height_m = Some(0.30);
    let errors = contour.validate().expect_err("no set point");
    assert!(
        errors[0].starts_with("set_point_height_m is only"),
        "{errors:?}"
    );
}
