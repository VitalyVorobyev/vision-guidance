//! What a run does follows from its settings and not from the name of its scenario, and a file from
//! before the setting `task` still gives the run that it gave.

use std::sync::atomic::{AtomicUsize, Ordering};

use serde_json::{Value, json};
use vg_eval::golden::{GoldenHashes, RunHashes, ScenarioRun};
use vg_eval::{
    ExternalPriorMode, ReadConfig, RunnerKind, ScenarioConfig, ScenarioId, SeamKind, Task,
    editable_preset, list_scenarios, runner_kind, unknown_fields,
};
use vg_sim::Cell;

fn ids() -> Vec<ScenarioId> {
    list_scenarios().into_iter().map(|d| d.id).collect()
}

fn preset(id: ScenarioId) -> ScenarioConfig {
    ScenarioConfig::preset(id)
}

/// `config` as version 0.2.0 wrote it.
fn old_form(config: &ScenarioConfig) -> Value {
    let mut old = serde_json::to_value(config).unwrap();
    let fields = old.as_object_mut().unwrap();
    fields.remove("task");
    fields.remove("seam_kind");
    if config.traces_a_line() {
        fields.insert("external_prior_mode".to_owned(), json!({ "mode": "otsu" }));
    }
    old
}

fn read(config: Value) -> ReadConfig {
    serde_json::from_value(config).expect("an older file is read")
}

/// Hashes of a run of `cfg` with the name of `id` in its log and in its report, where a run states
/// the scenario that it comes from.
fn hashes_named(cfg: &ScenarioConfig, id: ScenarioId) -> RunHashes {
    let mut run = ScenarioRun::run(Cell::built_in(), cfg).expect("the run is made");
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
    let task = preset(id).task;
    let after = || ids.iter().cycle().skip(at + 1).take(ids.len() - 1).copied();
    let same = after().find(|other| preset(*other).task == task);
    let another = after().find(|other| preset(*other).task != task);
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
fn every_preset_of_version_0_2_0_is_read_as_the_preset_of_today() {
    let old = include_str!("golden/preset_configs_v0.2.0.jsonl");
    let mut names = Vec::new();
    for line in old.lines() {
        assert!(!line.contains("\"task\""));
        let ReadConfig { config, left_out } = serde_json::from_str(line).unwrap();
        assert_eq!(left_out, [""; 0], "{}", config.id.slug());
        let today = serde_json::to_string(&preset(config.id)).unwrap();
        assert_eq!(serde_json::to_string(&config).unwrap(), today);
        // Written and read again, it stays what it is.
        let again: ReadConfig = serde_json::from_str(&today).unwrap();
        assert_eq!(serde_json::to_string(&again.config).unwrap(), today);
        names.push(config.id);
    }
    assert_eq!(names, ids());
}

/// Settings that contradict each other, with the runner that version 0.2.0 took for them.
#[test]
fn an_older_file_with_blocks_of_several_tasks_keeps_its_run() {
    let laser = ScenarioId::E5LapJointLaser;
    let contour = ScenarioId::E4EyeInHandContourFollow;
    let reach = old_form(&preset(ScenarioId::G1PoseReachNominal));
    let follow = old_form(&preset(ScenarioId::G7DomeConveyorWobble));
    let panel = editable_preset(Cell::built_in(), laser).unwrap();
    let panel = serde_json::to_value(panel).unwrap()["surface_3d"].clone();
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
    for (id, blocks, task, runner, left_out) in [
        // The block came before the name.
        (
            laser,
            vec![reach_block],
            Task::PoseReach,
            RunnerKind::PoseReach,
            vec![],
        ),
        (
            laser,
            vec![follow_block],
            Task::PartFollowing,
            RunnerKind::ObjectFollow,
            vec![],
        ),
        (
            contour,
            vec![reach_block],
            Task::PoseReach,
            RunnerKind::PoseReach,
            vec![],
        ),
        (
            contour,
            vec![("surface_3d", &panel)],
            Task::PlanarContour,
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
            Task::PoseReach,
            RunnerKind::PoseReach,
            vec!["surface_3d", "custom_scene"],
        ),
    ] {
        let got = with(id, &blocks);
        assert_eq!((got.config.task, runner_kind(&got.config)), (task, runner));
        assert_eq!(got.left_out, left_out);
        assert_eq!(got.notes().len(), left_out.len());
        for (note, block) in got.notes().iter().zip(&left_out) {
            assert!(note.starts_with(block), "{note}");
        }
        let written = serde_json::to_value(&got.config).unwrap();
        for block in left_out {
            assert!(written.get(block).is_none(), "{block}");
        }
    }

    // These two were refused, and still are.
    let both = with(contour, &[reach_block, follow_block]);
    let errors = both.config.validate().unwrap_err();
    assert!(errors.iter().any(|e| e.path == "pose_reach"), "{errors:?}");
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
        assert_eq!(read.external_prior_mode, expected);
    }
    // The name meant nothing in another kind of run.
    let mode = with(ScenarioId::E4OpenLoopBaseline, "seed", 1.into()).external_prior_mode;
    assert_eq!(mode, ExternalPriorMode::Otsu);

    let contour = ScenarioId::E0LineFollowDisturbance;
    for (id, controller, task) in [
        (contour, "pbvs", Task::SetPoint),
        (contour, "open_loop_baseline", Task::PlanarContour),
        (
            ScenarioId::E0PbvsConverge,
            "contour_closed_loop",
            Task::PlanarContour,
        ),
        // On images there are no target points: the run waits for a contour and stops.
        (
            ScenarioId::E4EyeInHandContourFollow,
            "pbvs",
            Task::PlanarContour,
        ),
    ] {
        let read = with(id, "controller", controller.into());
        assert_eq!(read.task, task, "{} {controller}", id.slug());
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
        assert_eq!(read(old_form(&preset(id))).config.seam_kind, Some(kind));
        // With the panel written out, the name decided nothing.
        let full = editable_preset(Cell::built_in(), id).unwrap();
        let read = read(old_form(&full)).config;
        assert_eq!((read.seam_kind, &read.surface_3d), (None, &full.surface_3d));
    }
}

/// Each refusal names the setting that has to change.
#[test]
fn a_setting_that_contradicts_the_task_is_refused_at_its_path() {
    let contour = ScenarioId::E4EyeInHandContourFollow;
    let analytical = ScenarioId::E0LineFollowDisturbance;
    let set_point = ScenarioId::E0PbvsConverge;
    let seam = ScenarioId::E5LapJointLaser;
    let reach = ScenarioId::G1PoseReachNominal;
    let follow = ScenarioId::G7DomeConveyorWobble;
    let block = |id, name: &str| serde_json::to_value(preset(id)).unwrap()[name].clone();
    let panel = editable_preset(Cell::built_in(), ScenarioId::E5TiltedPlaneLaser).unwrap();
    let panel = serde_json::to_value(panel.surface_3d).unwrap();
    let scene = json!({ "primary": { "kind": "straight_edge", "half_length_mm": 40, "half_width_mm": 9 }, "distractors": [] });
    let line = json!({ "mode": "straight_line" });
    for (id, field, value, path) in [
        (
            contour,
            "pose_reach",
            block(reach, "pose_reach"),
            "pose_reach",
        ),
        (
            contour,
            "object_follow",
            block(follow, "object_follow"),
            "object_follow",
        ),
        (contour, "surface_3d", panel.clone(), "surface_3d"),
        (contour, "seam_kind", "lap_joint_seam".into(), "seam_kind"),
        (seam, "custom_scene", scene, "custom_scene"),
        (
            seam,
            "external_prior_mode",
            line.clone(),
            "external_prior_mode",
        ),
        (reach, "external_prior_mode", line, "external_prior_mode"),
        // The panel of the preset of another kind.
        (seam, "surface_3d", panel, "seam_kind"),
        // What the task needs.
        (seam, "seam_kind", Value::Null, "task"),
        (reach, "pose_reach", Value::Null, "task"),
        (follow, "object_follow", Value::Null, "task"),
        (seam, "fidelity", "analytical".into(), "fidelity"),
        (set_point, "fidelity", "synthetic_image".into(), "fidelity"),
        (
            set_point,
            "controller",
            "contour_closed_loop".into(),
            "controller",
        ),
        (analytical, "controller", "ibvs".into(), "controller"),
        (
            contour,
            "set_point_height_m",
            0.3.into(),
            "set_point_height_m",
        ),
    ] {
        let mut config = serde_json::to_value(preset(id)).unwrap();
        config[field] = value;
        let read: ReadConfig = serde_json::from_value(config).unwrap();
        // A file with a task is not repaired.
        assert_eq!(read.left_out, [""; 0]);
        let errors = read.config.validate().expect_err(field);
        let named = errors.iter().find(|e| e.path == path);
        let named = named.unwrap_or_else(|| panic!("{} {field}: {errors:?}", id.slug()));
        assert!(named.text.contains(path), "{named:?}");
    }
}

/// The names in a block that is left out are still checked, and a block with known names is not
/// reported.
#[test]
fn a_wrong_name_is_found_in_an_older_file_too() {
    let mut config = old_form(&preset(ScenarioId::E4EyeInHandContourFollow));
    let laser = editable_preset(Cell::built_in(), ScenarioId::E5TiltedPlaneLaser).unwrap();
    config["surface_3d"] = serde_json::to_value(laser.surface_3d).unwrap();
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
}
