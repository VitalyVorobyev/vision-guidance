//! A run with the tool of the cell starts only if tool, scenario and cameras fit together.

use serde_json::{Value, json};
use vg_core::StereoRigMode;
use vg_eval::{
    ControllerMode, RunOptions, ScenarioConfig, ScenarioId, cell_notes, describe_tool, preset_in,
    run_replay_dataset, run_scenario_with, scenario_workcell,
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

/// The built-in cell with a tool whose tip is at `tip_m` and turned by `rotation` (x, y, z, w).
fn with_turned_tool(name: &str, tip_m: [f64; 3], rotation: [f64; 4]) -> Cell {
    load(name, |d| {
        d["tools"] = json!([{
            "id": "torch",
            "parent_se3_self": {"rotation": rotation, "translation": tip_m},
        }]);
        d["uncertainty"]["tools"] = json!({"torch": null});
    })
}

/// The built-in cell with a straight tool, `z_m` in front of the tool link.
fn with_tool(name: &str, x_m: f64, z_m: f64) -> Cell {
    with_turned_tool(name, [x_m, 0.0, z_m], [0.0, 0.0, 0.0, 1.0])
}

/// Why `cfg` does not start in `cell`: the scenario does not belong there.
#[track_caller]
fn refusal(cell: &Cell, cfg: &ScenarioConfig) -> String {
    match scenario_workcell(cell, cfg) {
        Ok(_) => panic!("{} starts", cfg.id.slug()),
        Err(error) => match error.downcast_ref() {
            Some(SimError::InvalidConfig(why)) => why.clone(),
            _ => panic!("not a fault of the scenario: {error:#}"),
        },
    }
}

/// What does not fit in a run of `cfg` that brings the tool of `cell` to its goal. The refusal says
/// first that nothing steers the tip, and that is no fault of the scenario.
#[track_caller]
fn misfit(cell: &Cell, cfg: &ScenarioConfig) -> Option<String> {
    let error = match scenario_workcell(cell, cfg) {
        Ok(_) => panic!("{} starts", cfg.id.slug()),
        Err(error) => error,
    };
    let Some(SimError::Unsupported(why)) = error.downcast_ref() else {
        panic!("{error:#}");
    };
    assert!(
        why.starts_with("tools: no controller steers the tip"),
        "{why}"
    );
    assert!(why.contains("Without `tools` and"), "{why}");
    let (_, misfit) = why.split_once("The run also has this problem: ")?;
    Some(misfit.to_owned())
}

/// The pixel that a refusal names.
#[track_caller]
fn pixel(why: &str) -> [f64; 2] {
    let at = why
        .split("it is at (")
        .nth(1)
        .and_then(|t| t.split(')').next());
    let mut at = at.expect("a pixel").split(", ").map(|n| n.parse().unwrap());
    [(); 2].map(|()| at.next().expect("two numbers"))
}

const CONTOUR: ScenarioId = ScenarioId::E4EyeInHandContourFollow;
const SEAM: ScenarioId = ScenarioId::E5TiltedPlaneLaser;

/// A preset for the cell fits, and is refused because nothing steers the tip yet. The same preset for a cell without a tool starts.
#[test]
fn a_preset_is_made_for_the_tool_of_its_cell() {
    let cell = with_tool("tool-fits", 0.0, 0.3);
    for id in [CONTOUR, SEAM] {
        let cfg = preset_in(&cell, id);
        assert_eq!(cfg.tool_gap_mm, Some(5.0));
        assert!(cfg.validate().is_ok());
        assert_eq!(misfit(&cell, &cfg), None);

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
        let why = misfit(&cell, &cfg).expect("a misfit");
        assert!(why.contains(field), "{field} {why}");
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
    let why = misfit(&cell, &preset_in(&cell, CONTOUR)).expect("a misfit");
    assert!(
        why.contains("roles.wrist_camera does not see the edge under the tip"),
        "{why}"
    );
    assert!(
        why.contains("outside 320 x 240 less 22 px on each side"),
        "{why}"
    );
    assert!((pixel(&why)[0] - 317.0).abs() < 3.0, "{why}");

    // A run on a given path does not look at the edge.
    let blind = preset_in(&cell, ScenarioId::E4OpenLoopBaseline);
    assert_eq!(misfit(&cell, &blind), None);
}

/// Both eyes of the pair must see the edge. They are 40 mm to each side and turned inwards by
/// 6.52 deg. Worked out by hand for a tip 70 mm to the left at 305 mm: the right eye has it at
/// atan(110 / 265) - 6.52 = 16.0 deg, 149 px left of the centre, and the left eye at 13.0 deg, which
/// is inside.
#[test]
fn both_eyes_of_the_wrist_pair_must_see_the_edge() {
    let cell = with_tool("tool-pair", -0.07, 0.3);
    let mut cfg = preset_in(&cell, CONTOUR);
    for rig in [StereoRigMode::WristStereo, StereoRigMode::DualStereo] {
        cfg.stereo_rig = rig;
        let why = misfit(&cell, &cfg).expect("a misfit");
        assert!(why.contains("roles.wrist_stereo.right does not"), "{why}");
        assert!((pixel(&why)[0] - 11.0).abs() < 2.0, "{why}");
    }
    for rig in [StereoRigMode::Mono, StereoRigMode::CeilingStereo] {
        cfg.stereo_rig = rig;
        assert_eq!(misfit(&cell, &cfg), None, "{rig:?}");
    }
}

/// A seam run measures at the laser line, not under the tip. Worked out by hand from the light
/// sheet of the file: 285 mm in front of the tool link it is 91.5 mm ahead of a tip that the camera
/// sees in the middle of its image, 520 * 91.5 / 245 = 194 px beside the centre.
#[test]
fn a_seam_run_must_see_its_laser_line() {
    let cell = with_tool("tool-line", 0.0, 0.28);
    let why = misfit(&cell, &preset_in(&cell, SEAM)).expect("a misfit");
    assert!(why.contains("does not see the seam at the laser"), "{why}");
    assert!((pixel(&why)[0] - 354.0).abs() < 3.0, "{why}");
    assert_eq!(misfit(&cell, &preset_in(&cell, CONTOUR)), None);
}

/// No rotation in the order of an ABB controller, w first, is half a turn about X in the file: the
/// tool points back into the robot. So does a bent tool, here by 35 deg about X.
#[test]
fn a_rotation_with_w_first_is_named() {
    let (s, c) = 17.5_f64.to_radians().sin_cos();
    for (name, rotation) in [
        ("tool-abb", [1.0, 0.0, 0.0, 0.0]),
        ("tool-abb-bent", [c, s, 0.0, 0.0]),
    ] {
        let cell = with_turned_tool(name, [0.0, 0.0, 0.3], rotation);
        for id in [CONTOUR, SEAM, ScenarioId::E4OpenLoopBaseline] {
            let why = misfit(&cell, &preset_in(&cell, id)).expect("a misfit");
            assert!(why.contains("mm below the part"), "{why}");
            assert!(why.contains("shows w first"), "{why}");
        }
        let text = describe_tool(&cell).join("\n");
        assert!(text.contains("mm below the part"), "{text}");
        assert!(text.contains("the tool points along -Z"), "{text}");
    }
    let good = with_turned_tool("tool-bent", [0.0, 0.0, 0.3], [s, 0.0, 0.0, c]);
    let text = describe_tool(&good).join("\n");
    assert!(!text.contains("below the part"), "{text}");
    assert!(
        text.contains("points along (0.000, -0.574, 0.819) and"),
        "{text}"
    );
    assert!(text.contains("q1 to q4: 0.953717, 0.300706,"), "{text}");
}

/// A controller that a run gets instead of its own does not take the tool out of it.
#[test]
fn another_controller_does_not_lead_around_the_tool() {
    let cell = with_tool("tool-law", 0.0, 0.3);
    for law in [ControllerMode::Pbvs, ControllerMode::Ibvs] {
        let mut cfg = preset_in(&cell, CONTOUR);
        cfg.controller = law;
        assert_eq!(misfit(&cell, &cfg), None);
        cfg.set_point_height_m = Some(0.4);
        let errors = cfg.validate().expect_err("no set point");
        assert!(errors[0].starts_with("set_point_height_m"), "{errors:?}");
    }
    let no_file = std::path::Path::new("no-such-dataset.json");
    let error = run_replay_dataset(&cell, no_file).unwrap_err();
    assert!(error.to_string().contains("tools: a replay"), "{error}");
}

/// What the angles printed for `rotation` say, in degrees.
fn printed_angles(name: &str, rotation: [f64; 4]) -> [f64; 3] {
    let cell = with_turned_tool(name, [0.0, 0.0, 0.3], rotation);
    let line = describe_tool(&cell).remove(0);
    let (_, angles) = line.split_once("fixed axes x ").expect("angles");
    let angles = angles.trim_end_matches(" deg").replace(", then y ", " ");
    let angles = angles.replace(", then z ", " ");
    let mut angles = angles.split(' ').map(|a| a.parse().expect("a number"));
    [(); 3].map(|()| angles.next().expect("three angles"))
}

/// The user compares the printed angles with the controller, so they must give the same pose, also
/// for a tool bent by exactly 90 deg.
#[test]
fn the_printed_angles_are_the_rotation_of_the_tool() {
    let turn = |[roll, pitch, yaw]: [f64; 3]| {
        let half = |deg: f64| (0.5 * deg.to_radians()).sin_cos();
        let ((sr, cr), (sp, cp), (sy, cy)) = (half(roll), half(pitch), half(yaw));
        // The formulas of the book.
        [
            sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy,
            cr * cp * cy + sr * sp * sy,
        ]
    };
    assert_eq!(
        printed_angles("angles-plain", turn([10.0, 20.0, 30.0])),
        [10.0, 20.0, 30.0]
    );
    for (name, angles) in [
        ("angles-up", [20.0, 90.0, 50.0]),
        ("angles-down", [20.0, -90.0, 50.0]),
        ("angles-near", [-170.0, 89.9995, 100.0]),
    ] {
        let rotation = turn(angles);
        let back = turn(printed_angles(name, rotation));
        let same: f64 = rotation.iter().zip(back).map(|(a, b)| a * b).sum();
        let off_deg = 2.0 * same.abs().min(1.0).acos().to_degrees();
        assert!(off_deg < 2e-3, "{angles:?}: {off_deg} deg off");
    }
}

/// A tool that travels along the light sheet never has the seam in front of it.
#[test]
fn a_light_sheet_along_the_travel_is_named() {
    let half = std::f64::consts::FRAC_1_SQRT_2;
    let cell = with_turned_tool("tool-across", [0.0, 0.0, 0.3], [0.0, 0.0, half, half]);
    let text = describe_tool(&cell).join("\n");
    assert!(text.contains("travels along +Y of"), "{text}");
    let sheet = "sheet of the laser does not cross the direction of travel";
    assert!(text.contains(sheet), "{text}");
    let why = misfit(&cell, &preset_in(&cell, SEAM)).expect("a misfit");
    assert!(why.contains("does not cross the direction"), "{why}");
}

/// The line crosses the axis of the built-in camera at a distance that a longer tool passes.
#[test]
fn a_laser_line_behind_the_tip_is_refused_with_the_distance() {
    let cell = with_tool("tool-long", 0.0, 0.6);
    let why = misfit(&cell, &preset_in(&cell, SEAM)).expect("a misfit");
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
