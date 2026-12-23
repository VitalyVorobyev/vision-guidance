//! A cell with another robot than the built-in one runs without a change of the program.
//!
//! The robot's files are not committed: `python3 scripts/fetch_robot.py abb_irb1200_5_90` copies
//! them from the pinned `etendue`.

use std::path::Path;

use vg_core::StepRecord;
use vg_eval::{
    RunOptions, ScenarioConfig, ScenarioId, camera_mount_notes, preset_in, run_scenario_with,
};
use vg_sim::{Cell, Workcell};

fn cell(file: &str) -> Cell {
    let assets = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../assets");
    Cell::load(&assets.join("cells").join(file)).expect("a valid cell")
}

fn irb1200() -> Cell {
    cell("irb1200-bench.json")
}

/// The wrist camera starts where the built-in cell has it above the table, so both robots begin
/// a scenario with the same view.
#[test]
#[ignore = "needs scripts/fetch_robot.py abb_irb1200_5_90"]
fn the_wrist_camera_of_the_irb1200_starts_at_the_same_place_above_the_table() {
    let start = |cell: &Cell| {
        let workcell = Workcell::nominal(cell).expect("runs");
        let poses = workcell.resolve_true_poses(workcell.home_q());
        let table = workcell.assumed_calibration().inner().world_se3_table;
        table.inverse() * poses.world_se3_cam_eih
    };
    let error = start(Cell::built_in()).inverse() * start(&irb1200());
    assert!(error.translation.vector.norm() < 1e-6, "{error}");
    assert!(error.rotation.angle() < 1e-6, "{error}");
}

/// Pose reach, contour and part following, with the presets, gains and gates of the built-in cell.
#[test]
#[ignore = "needs scripts/fetch_robot.py abb_irb1200_5_90; use --release"]
fn the_irb1200_passes_pose_reach_contour_and_part_following() {
    let cell = irb1200();
    for id in [
        ScenarioId::G1PoseReachNominal,
        ScenarioId::E4EyeInHandContourFollow,
        ScenarioId::G7DomeConveyorWobble,
    ] {
        let log = run_scenario_with(&cell, &ScenarioConfig::preset(id), RunOptions::default());
        let summary = log.expect("runs").summary;
        assert!(
            summary.success,
            "{}: {:?}",
            id.slug(),
            summary.failure_reasons
        );
    }
}

/// While it tracks a seam, no joint of the ABB is asked for more than half of the acceleration
/// that its robot file states (5 rad/s² for every joint).
#[test]
#[ignore = "needs scripts/fetch_robot.py abb_irb1200_5_90; use --release"]
fn a_seam_run_of_the_irb1200_respects_its_joint_accelerations() {
    let cfg = ScenarioConfig::preset(ScenarioId::E5OverheadGuidedLaserLock);
    let log = run_scenario_with(&irb1200(), &cfg, RunOptions::default()).expect("runs");
    let following = |s: &StepRecord| s.command.status.is_following();
    let mut largest = 0.0_f64;
    for pair in log.steps.windows(2).filter(|p| p.iter().all(following)) {
        let dt_s = pair[1].sim_time_s - pair[0].sim_time_s;
        let [before, now] = [&pair[0], &pair[1]].map(|s| &s.command.joint_vel_rad_s);
        for (a, b) in before.iter().zip(now) {
            largest = largest.max((b - a).abs() / dt_s);
        }
    }
    assert!((0.1..=2.5 + 1e-6).contains(&largest), "{largest} rad/s²");
    assert!(log.summary.success, "{:?}", log.summary.failure_reasons);
}

/// The cell in `file` without its tool, written to a folder of its own.
fn without_tool(file: &str) -> Cell {
    let assets = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../assets");
    let text = std::fs::read_to_string(assets.join("cells").join(file)).expect("the cell file");
    let mut document: serde_json::Value = serde_json::from_str(&text).expect("JSON");
    document.as_object_mut().expect("a cell").remove("tools");
    let uncertainty = document["uncertainty"].as_object_mut();
    uncertainty.expect("uncertainties").remove("tools");
    let folder = Path::new(env!("CARGO_TARGET_TMPDIR")).join("without-tool");
    std::fs::create_dir_all(&folder).expect("a folder for the cell");
    let up = "../".repeat(folder.components().count());
    let robots = assets.join("robots/abb_irb1200_5_90/robot.json");
    let robots = robots.display().to_string();
    document["scene"]["robots"][0]["manifest"] =
        format!("{up}{}", robots.trim_start_matches('/')).into();
    let path = folder.join(file);
    std::fs::write(&path, document.to_string()).expect("write the cell");
    Cell::load(&path).expect("a valid cell")
}

/// `docs/dev/results/other-robots.md` explains which presets fail in this cell. Its wrist camera is
/// beside the tool and tilted, and the tool that the cell states makes up for it. Without the tool
/// the same run is refused.
#[test]
#[ignore = "needs scripts/fetch_robot.py abb_irb1200_5_90"]
fn the_cell_with_other_cameras_brings_its_tool_to_the_edge() {
    let with_tool = cell("irb1200-other-cameras.json");
    Workcell::nominal(&with_tool).expect("runs");
    let id = ScenarioId::E4EyeInHandContourFollow;
    let log = run_scenario_with(
        &with_tool,
        &preset_in(&with_tool, id),
        RunOptions::default(),
    );
    let summary = log.expect("runs").summary;
    assert!(summary.success, "{:?}", summary.failure_reasons);

    let bare = without_tool("irb1200-other-cameras.json");
    let notes = camera_mount_notes(&bare);
    assert_eq!(notes.len(), 2, "{notes:?}");
    assert!(notes[0].contains("59.0 mm"), "{notes:?}");
    assert!(notes[1].contains("9.0 deg"), "{notes:?}");
    let refused = run_scenario_with(&bare, &ScenarioConfig::preset(id), RunOptions::default());
    let why = refused.expect_err("no tool").to_string();
    assert!(why.contains("59.0 mm"), "{why}");
}
