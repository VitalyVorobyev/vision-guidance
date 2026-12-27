//! A scenario can name the cell that it is made for. Whoever runs it without choosing another cell
//! gets that one, and never another one in silence.

use serde_json::json;
use vg_eval::{
    LawVariant, ReadConfig, ScenarioConfig, ScenarioId, cell_notes, run_laser_scenario,
    run_object_follow, run_pose_reach, run_pose_reach_analytical, run_pose_reach_monte_carlo,
    run_scenario, run_sweep,
};
use vg_sim::{Cell, FIXED_CAMERA_CELL, GRAZING_LASER_CELL};

mod older_form;

/// A short run of a preset, made for the cell `cell`.
fn made_for(id: ScenarioId, cell: &str) -> ScenarioConfig {
    let mut cfg = ScenarioConfig::preset(id);
    cfg.cell = Some(cell.to_owned());
    cfg.duration_s = 0.2;
    cfg
}

/// One scenario for each runner.
const ONE_OF_EACH: [ScenarioId; 5] = [
    ScenarioId::E0PbvsConverge,
    ScenarioId::E4EyeInHandContourFollow,
    ScenarioId::E5TiltedPlaneLaser,
    ScenarioId::G1PoseReachNominal,
    ScenarioId::G8StaticMeasure,
];

#[test]
fn a_run_is_made_in_the_cell_that_its_scenario_names() {
    for id in ONE_OF_EACH {
        for name in [FIXED_CAMERA_CELL, GRAZING_LASER_CELL] {
            let log = run_scenario(&made_for(id, name)).unwrap();
            let cell = Cell::built_in_with_name(name).unwrap();
            assert_eq!(log.cell.as_ref(), Some(cell.id()), "{}", id.slug());
        }
    }
}

/// Each function that takes only a configuration asks it for its cell: with a name that there is
/// not, none of them runs.
#[test]
fn no_run_takes_the_bench_in_place_of_a_cell_that_there_is_not() {
    let cfg = |id| made_for(id, "ur5e-other");
    let variants = [LawVariant {
        law: vg_control::GuidanceLawKind::Pbvs,
        use_estimator: false,
    }];
    let reach = cfg(ScenarioId::G1PoseReachReference);
    let refusals = [
        run_scenario(&cfg(ScenarioId::E4EyeInHandContourFollow)).err(),
        run_laser_scenario(&cfg(ScenarioId::E5TiltedPlaneLaser)).err(),
        run_object_follow(&cfg(ScenarioId::G7DomeConveyorWobble)).err(),
        run_pose_reach(&reach).err(),
        run_pose_reach_analytical(&reach).err(),
        run_pose_reach_monte_carlo(&reach, &variants, 1, 0).err(),
        run_sweep(&cfg(ScenarioId::E0LineFollowDisturbance), &[0.0]).err(),
    ];
    for refusal in refusals {
        let text = refusal.expect("refused").to_string();
        assert!(text.contains("not `ur5e-other`"), "{text}");
    }
    // The refusal of a configuration says where the setting is and what to do.
    let errors = reach.validate().unwrap_err();
    assert_eq!(errors.len(), 1, "{errors:?}");
    assert_eq!(errors[0].path, "cell");
    for word in [FIXED_CAMERA_CELL, "--cell", "cell folder"] {
        assert!(errors[0].text.contains(word), "{errors:?}");
    }
}

/// Every form of a file can state it, and a file without it does not get it.
#[test]
fn the_cell_of_a_scenario_is_read_and_written() {
    let id = ScenarioId::E4EyeInHandContourFollow;
    let plain = ScenarioConfig::preset(id);
    let named = made_for(id, GRAZING_LASER_CELL);
    let written = serde_json::to_value(&named).unwrap();
    assert_eq!(written["cell"], json!(GRAZING_LASER_CELL));
    assert!(serde_json::to_value(&plain).unwrap().get("cell").is_none());
    for form in [
        written,
        older_form::with_word(&named),
        older_form::without_task(&named),
    ] {
        let read: ReadConfig = serde_json::from_value(form.clone()).unwrap();
        assert_eq!(read.config.cell, named.cell);
        assert!(read.notes().is_empty(), "{:?}", read.notes());
        assert_eq!(vg_eval::refuse_unknown_fields(&form), Ok(()));
    }
}

/// The user can choose another cell and is told for which one the scenario is made.
#[test]
fn the_choice_of_the_user_comes_before_the_cell_of_the_scenario() {
    let cfg = made_for(ScenarioId::E4EyeInHandContourFollow, GRAZING_LASER_CELL);
    let bench = Cell::built_in();
    let run = vg_eval::run_scenario_with(bench, &cfg, vg_eval::RunOptions::default()).unwrap();
    assert_eq!(run.cell.as_ref(), Some(bench.id()));
    let about_the_cell = |cell: &Cell, cfg: &ScenarioConfig| {
        let notes = cell_notes(cell, cfg).mismatch;
        notes.into_iter().find(|n| n.contains("is made for"))
    };
    let note = about_the_cell(bench, &cfg).expect("a note");
    for name in [GRAZING_LASER_CELL, bench.id().name.as_str()] {
        assert!(note.contains(name), "{note}");
    }
    assert_eq!(about_the_cell(cfg.own_cell().unwrap(), &cfg), None);
    // Who names no cell has the bench in mind, or a cell of his own.
    let plain = ScenarioConfig::preset(cfg.id);
    let other = Cell::built_in_with_name(GRAZING_LASER_CELL).unwrap();
    let note = about_the_cell(other, &plain).expect("a note");
    for name in [GRAZING_LASER_CELL, bench.id().name.as_str()] {
        assert!(note.contains(name), "{note}");
    }
    assert_eq!(about_the_cell(bench, &plain), None);

    // A cell of the user, also with the name of one of the program.
    let own = |name: &str| {
        let robots = concat!(env!("CARGO_MANIFEST_DIR"), "/../../assets/robots/ur5e/");
        let folder = std::path::Path::new(env!("CARGO_TARGET_TMPDIR")).join("own-cell");
        for sub in ["robots/ur5e", "cells"] {
            std::fs::create_dir_all(folder.join(sub)).unwrap();
        }
        for file in ["robot.json", "robot.urdf"] {
            let copy = folder.join("robots/ur5e").join(file);
            std::fs::copy(format!("{robots}{file}"), copy).unwrap();
        }
        let mut spec = serde_json::to_value(bench.spec()).unwrap();
        spec["uncertainty"]["pixel_noise_floor_px"] = json!(0.16);
        let path = folder.join(format!("cells/{name}.json"));
        std::fs::write(&path, spec.to_string()).unwrap();
        Cell::load(&path).unwrap()
    };
    let bench_name = bench.id().name.as_str();
    for name in ["mine", bench_name, GRAZING_LASER_CELL] {
        assert_eq!(about_the_cell(&own(name), &plain), None, "{name}");
    }
    let note = about_the_cell(&own("mine"), &cfg).expect("a note");
    assert!(note.contains("in the cell `mine`"), "{note}");
    let note = about_the_cell(&own(GRAZING_LASER_CELL), &cfg).expect("a note");
    assert!(note.contains("content differs"), "{note}");
    assert_eq!(note.matches(GRAZING_LASER_CELL).count(), 1, "{note}");
}
