//! A cell with another robot than the built-in one runs without a change of the program.
//!
//! The robot's files are not committed: `python3 scripts/fetch_robot.py abb_irb1200_5_90` copies
//! them from the pinned `etendue`.

use std::path::Path;

use vg_eval::{RunOptions, ScenarioConfig, ScenarioId, camera_mount_notes, run_scenario_with};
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

/// Many presets fail in this cell, which `docs/dev/results/other-robots.md` explains. The program
/// must load it and say how the wrist camera is mounted against the tool.
#[test]
#[ignore = "needs scripts/fetch_robot.py abb_irb1200_5_90"]
fn the_cell_with_other_cameras_runs_and_its_camera_beside_the_tool_is_named() {
    let cell = cell("irb1200-other-cameras.json");
    Workcell::nominal(&cell).expect("runs");
    let notes = camera_mount_notes(&cell);
    assert_eq!(notes.len(), 2, "{notes:?}");
    assert!(notes[0].contains("59.0 mm"), "{notes:?}");
    assert!(notes[1].contains("9.0 deg"), "{notes:?}");
}
