//! What a run does follows from its settings and not from the name of its scenario, and a file of an
//! older form still gives the run that it gave.

mod older_form;

use std::collections::BTreeSet;
use std::sync::atomic::{AtomicUsize, Ordering};

use serde_json::{Value, json};
use vg_eval::golden::{GoldenHashes, RunHashes, ScenarioRun};
use vg_eval::{
    ControllerMode, ExternalPriorMode, ReadConfig, RunnerKind, ScenarioConfig, ScenarioId,
    ScenarioOverrides, SeamKind, TaskKind, editable_preset, list_scenarios, runner_kind,
    unknown_fields,
};
use vg_sim::{Cell, GRAZING_LASER_CELL};

use older_form::{CELL_IN_TASK, TASK_AS_WORD, WITHOUT_TASK, with_word, without_task as old_form};

fn ids() -> Vec<ScenarioId> {
    list_scenarios().into_iter().map(|d| d.id).collect()
}

fn preset(id: ScenarioId) -> ScenarioConfig {
    ScenarioConfig::preset(id)
}

fn read(config: Value) -> ReadConfig {
    serde_json::from_value(config).expect("an older file is read")
}

/// Hashes of a run of `cfg` with the name of `id` in its log and in its report, where a run states
/// the scenario that it comes from.
fn hashes_named(cfg: &ScenarioConfig, id: ScenarioId) -> RunHashes {
    let mut run = ScenarioRun::run(cfg.own_cell().unwrap(), cfg).expect("the run is made");
    let name = id.slug().to_owned();
    match &mut run {
        ScenarioRun::PoseReach(out) => {
            out.report.scenario.clone_from(&name);
            out.log.scenario_id = name;
        }
        ScenarioRun::ObjectFollow(out) => {
            out.report.scenario.clone_from(&name);
            out.log.scenario_id = name;
        }
        ScenarioRun::Laser(out) => out.log.scenario_id = name,
        ScenarioRun::Log(log) => log.scenario_id = name,
    }
    run.golden_hashes().expect("the run has hashes")
}

/// Calls `check` for every scenario, on up to four cores: some runs use several threads themselves.
fn for_every_scenario(check: impl Fn(ScenarioId) + Sync) {
    let ids = ids();
    let next = AtomicUsize::new(0);
    let workers = std::thread::available_parallelism().map_or(1, std::num::NonZero::get);
    std::thread::scope(|scope| {
        for _ in 0..workers.min(4) {
            scope.spawn(|| {
                while let Some(&id) = ids.get(next.fetch_add(1, Ordering::Relaxed)) {
                    check(id);
                }
            });
        }
    });
}

/// The next scenario after `id` with the same task, and one of another task.
fn other_names(id: ScenarioId) -> [ScenarioId; 2] {
    let ids = ids();
    let at = ids.iter().position(|other| *other == id).unwrap();
    let task = preset(id).task.kind();
    let after = || ids.iter().cycle().skip(at + 1).take(ids.len() - 1).copied();
    let same = after().find(|other| preset(*other).task.kind() == task);
    let another = after().find(|other| preset(*other).task.kind() != task);
    [same.unwrap(), another.unwrap()]
}

/// The first steps, which hold the search for the path, the panel and the first images.
#[test]
fn a_preset_under_another_name_starts_the_same_run() {
    for_every_scenario(|id| {
        let mut cfg = preset(id);
        cfg.duration_s = 0.2;
        let own = hashes_named(&cfg, id);
        for other in other_names(id) {
            cfg.id = other;
            let renamed = hashes_named(&cfg, id);
            assert_eq!(renamed, own, "{} as {}", id.slug(), other.slug());
        }
    });
}

#[test]
#[ignore = "runs every preset, before a release; use --release and --ignored"]
fn a_preset_under_another_name_has_its_golden_log_hash() {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/golden/log_hashes.json");
    let golden = GoldenHashes::load(path.as_ref()).unwrap();
    let golden = &golden.0[&GoldenHashes::platform_key()];
    for_every_scenario(|id| {
        let mut cfg = preset(id);
        [cfg.id, _] = other_names(id);
        let name = cfg.id.slug();
        assert_eq!(
            hashes_named(&cfg, id),
            golden[id.slug()],
            "{} as {name}",
            id.slug()
        );
    });
}

/// Nothing was changed on purpose in a preset since version 0.2.0. A later change of one belongs in
/// a list here.
#[test]
fn every_preset_of_an_older_form_is_read_as_the_preset_of_today() {
    for (old, has_word) in [
        (WITHOUT_TASK, false),
        (TASK_AS_WORD, true),
        (CELL_IN_TASK, false),
    ] {
        let mut names = Vec::new();
        for line in old.lines() {
            assert_eq!(line.contains("\"task\":\""), has_word);
            let read: ReadConfig = serde_json::from_str(line).unwrap();
            // Nobody has chosen the values that its run never used.
            assert_eq!(read.notes(), [""; 0], "{}", read.config.id.slug());
            let config = read.config;
            let today = serde_json::to_string(&preset(config.id)).unwrap();
            assert_eq!(serde_json::to_string(&config).unwrap(), today);
            // Written and read again, it stays what it is.
            let again: ReadConfig = serde_json::from_str(&today).unwrap();
            assert_eq!(serde_json::to_string(&again.config).unwrap(), today);
            names.push(config.id);
        }
        let mut all = ids();
        if old == CELL_IN_TASK {
            let is_older = |id: &ScenarioId| {
                let cfg = preset(*id);
                cfg.seam().is_some() || cfg.cell.is_some()
            };
            all.retain(is_older);
        }
        assert_eq!(names, all);
    }
}

/// Settings that contradict each other, with the runner that version 0.2.0 took for them.
#[test]
fn an_older_file_with_blocks_of_several_tasks_keeps_its_run() {
    let laser = ScenarioId::E5LapJointLaser;
    let contour = ScenarioId::E4EyeInHandContourFollow;
    let reach = old_form(&preset(ScenarioId::G1PoseReachNominal));
    let follow = old_form(&preset(ScenarioId::G7DomeConveyorWobble));
    let panel = editable_preset(Cell::built_in(), laser).unwrap();
    let panel = serde_json::to_value(panel).unwrap()["task"]["surface_3d"].clone();
    let scene = json!({ "primary": { "kind": "straight_edge", "half_length_mm": 40, "half_width_mm": 9 }, "distractors": [] });
    let with = |id, blocks: &[(&str, &Value)]| {
        let mut config = old_form(&preset(id));
        for (block, value) in blocks {
            config[*block] = (*value).clone();
        }
        read(config)
    };
    let reach_block = ("pose_reach", &reach["pose_reach"]);
    let follow_block = ("object_follow", &follow["object_follow"]);
    // The preset has a value of its own.
    let lookahead = "laser.control.tool_lookahead_m";
    for (id, blocks, task, runner, left_out) in [
        // The block came before the name.
        (
            laser,
            vec![reach_block],
            TaskKind::PoseReach,
            RunnerKind::PoseReach,
            vec![lookahead],
        ),
        (
            laser,
            vec![follow_block],
            TaskKind::PartFollowing,
            RunnerKind::ObjectFollow,
            vec![lookahead],
        ),
        (
            contour,
            vec![reach_block],
            TaskKind::PoseReach,
            RunnerKind::PoseReach,
            vec![],
        ),
        (
            contour,
            vec![("surface_3d", &panel)],
            TaskKind::PlanarContour,
            RunnerKind::Image,
            vec!["surface_3d"],
        ),
        (
            laser,
            vec![
                reach_block,
                ("surface_3d", &panel),
                ("custom_scene", &scene),
            ],
            TaskKind::PoseReach,
            RunnerKind::PoseReach,
            vec!["custom_scene", "surface_3d", lookahead],
        ),
    ] {
        let got = with(id, &blocks);
        assert_eq!(
            (got.config.task.kind(), runner_kind(&got.config)),
            (task, runner)
        );
        assert_eq!(got.left_out, left_out);
        let named = match left_out.as_slice() {
            [] => vec![],
            [one] => vec![format!("{one} is left out: ")],
            [names @ .., last] => {
                let names = names.join(", ");
                vec![format!("{names} and {last} are left out: ")]
            }
        };
        let notes = got.notes();
        assert_eq!(notes.len(), named.len());
        for (note, start) in notes.iter().zip(&named) {
            assert!(note.starts_with(start), "{note}");
        }
        let written = serde_json::to_value(&got.config).unwrap();
        for block in left_out {
            assert!(written.get(block).is_none(), "{block}");
        }
    }

    // These two were refused, and still are.
    let mut both = old_form(&preset(contour));
    for (block, value) in [reach_block, follow_block] {
        both[block] = value.clone();
    }
    let error = serde_json::from_value::<ReadConfig>(both).unwrap_err();
    assert!(
        error
            .to_string()
            .starts_with("pose_reach and object_follow")
    );
}

#[test]
fn an_older_file_keeps_what_its_name_and_its_controller_meant() {
    let line = ScenarioId::E1ExternalLineOpenLoop;
    let with = |id, field: &str, value: Value| {
        let mut config = old_form(&preset(id));
        config[field] = value;
        read(config).config
    };
    // Every mode searched for a line; another one than `otsu` gave the image the look of `render`.
    for (mode, use_render) in [("otsu", false), ("coarse_mask_only", true)] {
        let read = with(line, "external_prior_mode", json!({ "mode": mode }));
        let expected = ExternalPriorMode::StraightLine { use_render };
        assert_eq!(read.planar().unwrap().external_prior_mode, expected);
    }
    // Written by hand into a file without a task, the search for a line is what it says.
    for use_render in [false, true] {
        let mode = json!({ "mode": "straight_line", "use_render": use_render });
        let read = with(line, "external_prior_mode", mode)
            .planar()
            .unwrap()
            .external_prior_mode
            .clone();
        assert_eq!(read, ExternalPriorMode::StraightLine { use_render });
    }
    // The name meant nothing in another kind of run.
    let mode = with(ScenarioId::E4OpenLoopBaseline, "seed", 1.into())
        .planar()
        .unwrap()
        .external_prior_mode
        .clone();
    assert_eq!(mode, ExternalPriorMode::Otsu);

    let contour = ScenarioId::E0LineFollowDisturbance;
    for (id, controller, task) in [
        (contour, "pbvs", TaskKind::SetPoint),
        (contour, "open_loop_baseline", TaskKind::PlanarContour),
        (
            ScenarioId::E0PbvsConverge,
            "contour_closed_loop",
            TaskKind::PlanarContour,
        ),
        // On images there are no target points: the run waits for a contour and stops.
        (
            ScenarioId::E4EyeInHandContourFollow,
            "pbvs",
            TaskKind::PlanarContour,
        ),
    ] {
        let read = with(id, "controller", controller.into());
        assert_eq!(read.task.kind(), task, "{} {controller}", id.slug());
        assert_eq!(read.validate(), Ok(()));
    }
    // Such a run says that it only stops.
    let waits = with(
        ScenarioId::E4EyeInHandContourFollow,
        "controller",
        "ibvs".into(),
    );
    assert!(waits.notes().iter().any(|n| n.contains("take no picture")));

    for (id, kind) in [
        (
            ScenarioId::E5CurvedSurfaceSeam,
            SeamKind::CylindricalFilletSeam,
        ),
        (ScenarioId::E5LapJointLaser, SeamKind::LapJointSeam),
        (ScenarioId::E5FilletCornerLaser, SeamKind::FilletCornerSeam),
        (
            ScenarioId::E5VariableGapAdaptiveSpeed,
            SeamKind::CurvedVariableGapSeam,
        ),
        (ScenarioId::E5GrazingRayGuard, SeamKind::TiltedPlaneSeam),
    ] {
        let read =
            |cfg: &ScenarioConfig| read(old_form(cfg)).config.seam().expect("a seam").clone();
        let kind_only = preset(id);
        assert_eq!(read(&kind_only).seam_kind, Some(kind));
        // With the panel written out, the name decided nothing.
        let full = editable_preset(Cell::built_in(), id).unwrap();
        let read = read(&full);
        assert!(read.seam_kind.is_none() && read.surface_3d.is_some());
        assert_eq!(Some(&read), full.seam());
    }
}

/// The search for a line replaces what the file says, so the file no longer says what the run does.
#[test]
fn a_replaced_way_to_find_the_path_is_named() {
    let notes = |id, mode: Value| {
        let mut config = old_form(&preset(id));
        config["external_prior_mode"] = mode;
        read(config).notes()
    };
    let line = ScenarioId::E1ExternalLineOpenLoop;
    let proposal = preset(ScenarioId::E6PriorGuidedAcquisitionScaled)
        .planar()
        .unwrap()
        .external_prior_mode
        .clone();
    let proposal = serde_json::to_value(proposal).unwrap();
    for mode in [
        json!({ "mode": "coarse_mask_only" }),
        json!({ "mode": "hybrid_subpixel_from_prior" }),
        proposal,
    ] {
        let name = mode["mode"].as_str().unwrap().to_owned();
        let notes = notes(line, mode.clone());
        assert_eq!(notes.len(), 1, "{notes:?}");
        let start = format!("external_prior_mode {name} is replaced by straight_line");
        assert!(notes[0].starts_with(&start), "{notes:?}");
    }
    // Nobody chose these: the first is the mode of the preset.
    assert_eq!(notes(line, json!({ "mode": "otsu" })), [""; 0]);
    assert_eq!(notes(line, json!({ "mode": "straight_line" })), [""; 0]);
    let other = ScenarioId::E4OpenLoopBaseline;
    assert_eq!(notes(other, json!({ "mode": "coarse_mask_only" })), [""; 0]);
}

/// `--controller` names one setting. Another one that does not fit the new task must not stop the
/// run.
#[test]
fn a_changed_controller_takes_out_what_its_task_cannot_have() {
    let scene = json!({
        "primary": { "kind": "straight_edge", "half_length_mm": 40, "half_width_mm": 9 },
        "distractors": [],
    });
    let with = |id, field: &str, value: Value| {
        let mut config = serde_json::to_value(preset(id)).unwrap();
        config["task"][field] = value;
        read(config).config
    };
    let line = ScenarioId::E0LineFollowDisturbance;
    let point = ScenarioId::E0PbvsConverge;
    let prior = json!({ "mode": "straight_line" });
    let prior = with(line, "external_prior_mode", prior);
    let scene = with(line, "custom_scene", scene);
    let height = with(point, "height_m", 0.4.into());
    let mut two = prior.clone();
    two.planar_mut().unwrap().contour.nominal_speed_m_s = 0.01;
    for (cfg, controller, task, left_out) in [
        (
            &prior,
            ControllerMode::Pbvs,
            TaskKind::SetPoint,
            "external_prior_mode is left out: ",
        ),
        (
            &scene,
            ControllerMode::Ibvs,
            TaskKind::SetPoint,
            "custom_scene is left out: ",
        ),
        (
            &two,
            ControllerMode::Ibvs,
            TaskKind::SetPoint,
            "contour.nominal_speed_m_s and external_prior_mode are left out: ",
        ),
        (
            &height,
            ControllerMode::ContourClosedLoop,
            TaskKind::PlanarContour,
            "height_m is left out: ",
        ),
    ] {
        let mut changed = cfg.clone();
        let overrides = ScenarioOverrides {
            controller: Some(controller),
            ..ScenarioOverrides::default()
        };
        let notes = overrides
            .apply(&mut changed)
            .expect("the user named only the controller");
        assert_eq!(changed.task.kind(), task);
        assert_eq!(changed.controller(), Some(controller));
        assert_eq!(changed.initial_object_pose(), cfg.initial_object_pose());
        assert_eq!(notes.len(), 1, "{notes:?}");
        assert!(notes[0].starts_with(left_out), "{notes:?}");

        // Nothing is taken out where the task stays, also if only the seed changes.
        for overrides in [
            ScenarioOverrides {
                controller: cfg.controller(),
                ..Default::default()
            },
            ScenarioOverrides {
                seed: Some(3),
                ..Default::default()
            },
        ] {
            let mut same = cfg.clone();
            assert_eq!(overrides.apply(&mut same).unwrap(), [""; 0]);
            same.seed = cfg.seed;
            let json = |c| serde_json::to_string(c).unwrap();
            assert_eq!(json(&same), json(cfg));
        }
    }
}

/// `ScenarioOverrides::build` has no place for a note, so no preset may need one.
#[test]
fn every_preset_takes_every_controller_without_losing_a_setting() {
    for id in ids() {
        for controller in [
            ControllerMode::Pbvs,
            ControllerMode::Ibvs,
            ControllerMode::ContourClosedLoop,
            ControllerMode::OpenLoopBaseline,
        ] {
            let mut cfg = preset(id);
            if cfg.task.kind() == TaskKind::PartFollowing {
                continue;
            }
            let overrides = ScenarioOverrides {
                controller: Some(controller),
                ..ScenarioOverrides::default()
            };
            assert_eq!(overrides.apply(&mut cfg).unwrap(), [""; 0], "{}", id.slug());
        }
    }
}

/// What a run without images does not read, and what `validate` accepts all the same.
#[test]
fn a_run_without_images_says_that_it_finds_no_path_in_one() {
    let mut cfg = preset(ScenarioId::E0LineFollowDisturbance);
    assert_eq!(cfg.notes(), [""; 0]);
    cfg.planar_mut().unwrap().external_prior_mode =
        ExternalPriorMode::StraightLine { use_render: false };
    let scene = json!({
        "primary": { "kind": "straight_edge", "half_length_mm": 40, "half_width_mm": 9 },
        "distractors": [],
    });
    cfg.planar_mut().unwrap().custom_scene = serde_json::from_value(scene).unwrap();
    assert_eq!(cfg.validate(), Ok(()));
    let notes = cfg.notes();
    assert_eq!(notes.len(), 2, "{notes:?}");
    assert!(
        notes[0].starts_with("custom_scene has no effect"),
        "{notes:?}"
    );
    let second = "external_prior_mode straight_line has no effect";
    assert!(notes[1].starts_with(second), "{notes:?}");
}

/// Each refusal names the setting that has to change.
#[test]
fn a_setting_that_contradicts_the_task_is_refused_at_its_path() {
    let analytical = ScenarioId::E0LineFollowDisturbance;
    let seam = ScenarioId::E5LapJointLaser;
    let panel = editable_preset(Cell::built_in(), ScenarioId::E5TiltedPlaneLaser).unwrap();
    let panel = serde_json::to_value(&panel.seam().unwrap().surface_3d).unwrap();
    for (id, field, value, path) in [
        // The panel of the preset of another kind.
        (seam, "surface_3d", panel, "task.seam_kind"),
        // What the task needs.
        (seam, "seam_kind", Value::Null, "task"),
        (
            analytical,
            "fidelity",
            "live_physical".into(),
            "task.fidelity",
        ),
        (analytical, "controller", "ibvs".into(), "task.controller"),
    ] {
        let mut config = serde_json::to_value(preset(id)).unwrap();
        config["task"][field] = value;
        let read: ReadConfig = serde_json::from_value(config).unwrap();
        // A file with a task is not repaired.
        assert_eq!(read.left_out, [""; 0]);
        let errors = read.config.validate().expect_err(field);
        let named = errors.iter().find(|e| e.path == path);
        let named = named.unwrap_or_else(|| panic!("{} {field}: {errors:?}", id.slug()));
        assert!(named.text.contains(path), "{named:?}");
    }
    // This task has no other controllers.
    let mut config = serde_json::to_value(preset(ScenarioId::E0PbvsConverge)).unwrap();
    config["task"]["controller"] = "contour_closed_loop".into();
    let error = serde_json::from_value::<ReadConfig>(config).unwrap_err();
    assert!(error.to_string().contains("contour_closed_loop"), "{error}");
}

/// Values of an older file that its run was never made with.
#[test]
fn an_older_file_that_never_ran_is_refused() {
    for (id, field, value) in [
        (ScenarioId::E5LapJointLaser, "fidelity", "analytical"),
        (ScenarioId::G7DomeConveyorWobble, "fidelity", "analytical"),
        (ScenarioId::E0PbvsConverge, "fidelity", "synthetic_image"),
        (
            ScenarioId::E0PbvsConverge,
            "controller",
            "contour_closed_loop",
        ),
    ] {
        let mut old = with_word(&preset(id));
        assert!(serde_json::from_value::<ReadConfig>(old.clone()).is_ok());
        old[field] = value.into();
        let error = serde_json::from_value::<ReadConfig>(old).unwrap_err();
        let start = format!("{field} must be ");
        assert!(error.to_string().starts_with(&start), "{error}");
    }
}

/// Settings that stood beside the task in an older form, with a task that has them now, their place
/// in it, and a scenario with a value that is not the default.
const MOVED: [(&str, TaskKind, &str, ScenarioId); 9] = [
    (
        "contour_offset_mm",
        TaskKind::PlanarContour,
        "task.contour_offset_mm",
        ScenarioId::E1ExternalLineOpenLoop,
    ),
    (
        "custom_scene",
        TaskKind::PlanarContour,
        "task.custom_scene",
        ScenarioId::E4EyeInHandContourFollow,
    ),
    (
        "set_point_height_m",
        TaskKind::SetPoint,
        "task.height_m",
        ScenarioId::E0PbvsConverge,
    ),
    (
        "seam_kind",
        TaskKind::Seam,
        "task.seam_kind",
        ScenarioId::E5LapJointLaser,
    ),
    (
        "surface_3d",
        TaskKind::Seam,
        "task.surface_3d",
        ScenarioId::E5LapJointLaser,
    ),
    (
        "laser",
        TaskKind::Seam,
        "task.laser",
        ScenarioId::E5BlindSearchAndLock,
    ),
    (
        "laser_mismatch",
        TaskKind::Seam,
        "task.laser_mismatch",
        ScenarioId::E5LaserCalibMismatch,
    ),
    (
        "pose_reach",
        TaskKind::PoseReach,
        "task",
        ScenarioId::G1PoseReachNominal,
    ),
    (
        "object_follow",
        TaskKind::PartFollowing,
        "task",
        ScenarioId::G7DomeConveyorWobble,
    ),
];

/// A setting of another task has no place in a configuration of today. An older file could have it
/// beside its task, where it changed nothing.
#[test]
fn a_setting_of_a_task_does_not_stand_beside_it() {
    let refusal = |config| {
        let error = serde_json::from_value::<ReadConfig>(config).unwrap_err();
        error.to_string()
    };
    let scene = json!({ "primary": { "kind": "straight_edge", "half_length_mm": 40, "half_width_mm": 9 }, "distractors": [] });
    for (setting, task, at, id) in MOVED {
        let value = match setting {
            "contour_offset_mm" => 7.0.into(),
            "custom_scene" => scene.clone(),
            "set_point_height_m" => 0.4.into(),
            _ => {
                let written_out = editable_preset(Cell::built_in(), id).unwrap();
                with_word(&written_out)[setting].take()
            }
        };
        assert!(!value.is_null(), "{setting}");
        let other = match task {
            TaskKind::Seam => ScenarioId::G1PoseReachNominal,
            _ => ScenarioId::E5TiltedPlaneLaser,
        };
        let mut config = serde_json::to_value(preset(other)).unwrap();
        config[setting] = value.clone();
        let error = refusal(config);
        assert!(
            error.starts_with(setting) && error.contains(task.slug()),
            "{error}"
        );
        assert!(error.contains("leave it out"), "{error}");

        let mut old = with_word(&preset(other));
        old[setting] = value.clone();
        let left_out = read(old).left_out;
        assert!(!left_out.is_empty(), "{setting}");
        assert!(
            left_out.iter().all(|name| name.starts_with(setting)),
            "{left_out:?}"
        );

        // At a run that can have it, the refusal names the place.
        let mut config = serde_json::to_value(preset(id)).unwrap();
        config[setting] = value;
        let place = format!("write it into the block, as {at}");
        assert!(refusal(config).ends_with(&place), "{setting}");
    }
    // The word alone does not say what to follow.
    for (setting, .., id) in &MOVED[7..] {
        let mut old = with_word(&preset(*id));
        old.as_object_mut().unwrap().remove(*setting);
        let error = refusal(old);
        assert!(error.contains(&format!("needs {setting}")), "{error}");
    }
}

/// A seam run took its safety monitor and its solver from the contour follower, and never read its
/// own. Both older forms give that run.
#[test]
fn an_older_seam_file_keeps_the_settings_that_its_run_took_from_the_contour() {
    for write in [with_word, old_form] {
        let mut old = write(&preset(ScenarioId::E5TiltedPlaneLaser));
        old["contour"]["safety"]["max_dropout_s"] = 0.2.into();
        old["contour"]["dls"]["lambda_max"] = 0.3.into();
        old["laser"]["control"]["safety"]["max_dropout_s"] = 0.9.into();
        old["laser"]["control"]["dls"]["lambda_min"] = 0.002.into();
        let read = read(old);
        let control = &read.config.seam().unwrap().laser.control;
        assert_eq!(control.safety.max_dropout_s, 0.2);
        assert_eq!(
            (control.dls.lambda_min, control.dls.lambda_max),
            (1e-3, 0.3)
        );
        let own = [
            "laser.control.safety.max_dropout_s",
            "laser.control.dls.lambda_min",
        ];
        assert_eq!(read.left_out, own);
    }
}

/// Every number of a task, also one that no preset has, has its way out of both older forms. The run
/// depends on nothing but the configuration, so it is the same.
#[test]
fn an_older_file_keeps_every_number_that_a_user_has_chosen() {
    fn change(value: &mut Value, changed: &mut usize) {
        match value {
            Value::Number(n) if !n.is_u64() => {
                *value = (n.as_f64().unwrap() * 1.01 + 1e-3).into();
                *changed += 1;
            }
            Value::Array(items) => items.iter_mut().for_each(|v| change(v, changed)),
            Value::Object(fields) => fields.values_mut().for_each(|v| change(v, changed)),
            _ => {}
        }
    }
    for id in ids() {
        let mut config = serde_json::to_value(preset(id)).unwrap();
        let mut changed = 0;
        change(&mut config["task"], &mut changed);
        assert!(changed > 20, "{id:?}: {changed}");
        if config["cell"] == GRAZING_LASER_CELL {
            // It had no effect with this laser.
            config["task"]["laser_mismatch"] = json!({ "normal_tilt_deg": 0.0, "offset_mm": 0.0 });
        }
        if let Some(camera) = config["task"].get_mut("static_camera") {
            // It was a part of the place of the camera, which is that of the cell.
            camera["search_center_mm"] = json!([0.0, 0.0, 40.0]);
        }
        let config: ScenarioConfig = serde_json::from_value(config).unwrap();
        for write in [with_word, old_form] {
            let read = read(write(&config));
            assert_eq!(read.left_out, Vec::<String>::new(), "{id:?}");
            let read = serde_json::to_value(read.config).unwrap();
            assert_eq!(read, serde_json::to_value(&config).unwrap(), "{id:?}");
        }
    }
}

/// The names in a block that is left out are still checked, and a block with known names is not
/// reported.
#[test]
fn a_wrong_name_is_found_in_an_older_file_too() {
    let mut config = old_form(&preset(ScenarioId::E4EyeInHandContourFollow));
    let laser = editable_preset(Cell::built_in(), ScenarioId::E5TiltedPlaneLaser).unwrap();
    config["surface_3d"] = serde_json::to_value(&laser.seam().unwrap().surface_3d).unwrap();
    assert_eq!(unknown_fields(&config), vg_eval::UnknownFields::default());
    config["surface_3d"]["radius_m"] = 0.2.into();
    let names = |config: &Value| -> Vec<String> {
        let unknown = unknown_fields(config);
        assert_eq!(unknown.unchecked, None);
        unknown.fields.into_iter().map(|f| f.name).collect()
    };
    assert_eq!(names(&config), ["surface_3d.radius_m"]);
    // A misspelled `task` does not pass as an older file.
    let mut config = serde_json::to_value(preset(ScenarioId::E5LapJointLaser)).unwrap();
    let task = config.as_object_mut().unwrap().remove("task").unwrap();
    config["tsak"] = task;
    assert_eq!(names(&config), ["tsak"]);
}

/// Every setting below `block`, as a dot path. Lists have none.
fn paths(block: &Value, at: &str, out: &mut BTreeSet<String>) {
    for (key, value) in block.as_object().into_iter().flatten() {
        let at = format!("{at}.{key}");
        paths(value, &at, out);
        out.insert(at);
    }
}

/// An older file cannot have a setting of today in its old block: the value would be lost, because
/// the one beside the block is taken.
#[test]
fn a_setting_of_today_in_the_block_of_an_older_form_is_found() {
    // The settings that the block of a task has now and never had in an older form.
    let mut added = BTreeSet::new();
    for line in TASK_AS_WORD.lines() {
        let old: Value = serde_json::from_str(line).unwrap();
        let config: ScenarioConfig = serde_json::from_value(old.clone()).unwrap();
        let task = serde_json::to_value(&config).unwrap()["task"].clone();
        let blocks: &[&str] = match config.task.kind() {
            TaskKind::PoseReach => &["pose_reach"],
            TaskKind::PartFollowing => &["object_follow"],
            TaskKind::PlanarContour => &["contour", "external_prior_mode", "custom_scene"],
            TaskKind::Seam => &["laser", "laser_mismatch", "surface_3d"],
            TaskKind::SetPoint => &["pbvs", "ibvs"],
        };
        for block in blocks {
            let whole = ["pose_reach", "object_follow"].contains(block);
            let today = if whole { &task } else { &task[block] };
            let [mut now, mut then] = [BTreeSet::new(), BTreeSet::new()];
            paths(today, block, &mut now);
            paths(&old[block], block, &mut then);
            let is_new = |at: &str| !then.contains(at) && !at.ends_with(".kind");
            // Of a new block only its own name.
            let is_first = |at: &str| {
                !at.rsplit_once('.')
                    .is_some_and(|(b, _)| b != *block && is_new(b))
            };
            let new = now.iter().filter(|at| is_new(at) && is_first(at));
            added.extend(new.cloned());
        }
    }
    let expected = [
        (
            "object_follow",
            "initial_object_pose",
            ScenarioId::G7DomeConveyorWobble,
        ),
        ("pose_reach", "fidelity", ScenarioId::G1PoseReachNominal),
        ("pose_reach", "ibvs", ScenarioId::G1PoseReachNominal),
        (
            "pose_reach",
            "part_elevation_mm",
            ScenarioId::G1PoseReachNominal,
        ),
        (
            "pose_reach",
            "part_tilt_deg",
            ScenarioId::G1PoseReachNominal,
        ),
        ("pose_reach", "pbvs", ScenarioId::G1PoseReachNominal),
    ];
    let names: Vec<_> = expected
        .iter()
        .map(|(block, key, _)| format!("{block}.{key}"))
        .collect();
    // Beside the older name of this one it is refused (`older_cell.rs`).
    assert!(added.remove("object_follow.static_camera.search_center_mm"));
    assert_eq!(added.into_iter().collect::<Vec<_>>(), names);

    for (block, key, id) in expected {
        for write in [with_word, old_form] {
            let mut config = write(&preset(id));
            assert_eq!(unknown_fields(&config), vg_eval::UnknownFields::default());
            config[block][key] = config[key].clone();
            let found = unknown_fields(&config);
            assert_eq!(found.unchecked, None);
            let found: Vec<_> = found.fields.into_iter().map(|f| f.pointer).collect();
            assert_eq!(found, [format!("/{block}/{key}")]);
        }
    }
}

/// What a detour over another representation would lose.
#[test]
fn errors_keep_their_line_and_a_field_given_twice_is_refused() {
    let text =
        serde_json::to_string_pretty(&old_form(&preset(ScenarioId::E0PbvsConverge))).unwrap();
    let error = |text: &str| {
        serde_json::from_str::<ScenarioConfig>(text)
            .unwrap_err()
            .to_string()
    };
    let twice = text.replacen('{', "{ \"seed\": 1,", 1);
    assert!(
        error(&twice).contains("duplicate field `seed`"),
        "{}",
        error(&twice)
    );
    let wrong = text.replacen("\"seed\": ", "\"seed\": -", 1);
    assert!(!error(&wrong).contains("line 1 "), "{}", error(&wrong));
    assert!(error("{}").contains("missing field `id`"));
    let unknown = text.replacen('{', "{ \"task\": \"weld\",", 1);
    assert!(error(&unknown).contains("unknown variant `weld`"));

    // The same in the block of a task.
    let follow = preset(ScenarioId::G7DomeConveyorWobble);
    let text = serde_json::to_string_pretty(&follow).unwrap();
    let line = |text: &str, part: &str| 1 + text.lines().position(|l| l.contains(part)).unwrap();
    let wrong = text.replacen("\"eih_scale\": 2.0", "\"eih_scale\": \"wide\"", 1);
    let expected = format!("at line {} ", line(&wrong, "wide"));
    assert!(error(&wrong).contains(&expected), "{}", error(&wrong));
    let twice = text.replacen("\"eih_scale\"", "\"eih_scale\": 1.0, \"eih_scale\"", 1);
    assert!(error(&twice).contains("duplicate field `eih_scale`"));
    // With `kind` in another place the setting is still named.
    let mut value: Value = serde_json::from_str(&wrong).unwrap();
    let e = serde_json::from_value::<ScenarioConfig>(value.clone()).unwrap_err();
    assert!(
        e.to_string().contains("task.eih_scale: invalid type"),
        "{e}"
    );
    value["task"].as_object_mut().unwrap().remove("kind");
    let e = serde_json::from_value::<ScenarioConfig>(value).unwrap_err();
    assert!(e.to_string().contains("missing field `kind`"), "{e}");
    let mut value = serde_json::to_value(preset(ScenarioId::E0PbvsConverge)).unwrap();
    value["task"].as_object_mut().unwrap().remove("pbvs");
    let e = serde_json::from_value::<ScenarioConfig>(value).unwrap_err();
    assert!(e.to_string().contains("task: missing field `pbvs`"), "{e}");
}
