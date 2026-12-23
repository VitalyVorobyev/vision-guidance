//! A value of a cell file reaches the run, or the run says that it does not use it.

use std::path::Path;

use serde_json::{Value, json};
use vg_core::{ExperimentLog, FidelityTier, StereoRigMode};
use vg_eval::golden::ScenarioRun;
use vg_eval::{
    ScenarioConfig, ScenarioId, cell_notes, editable_preset, run_scenario_with, scenario_workcell,
};
use vg_sim::Cell;

const CELLS: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/../../assets/cells");

/// The built-in cell after `edit`, loaded from a file in a folder of its own with its robot.
fn edited(name: &str, edit: impl FnOnce(&mut Value)) -> Cell {
    let folder = Path::new(env!("CARGO_TARGET_TMPDIR")).join(format!("cell-values-{name}"));
    std::fs::create_dir_all(&folder).expect("folder");
    let cells = Path::new(CELLS);
    let text = std::fs::read_to_string(cells.join("ur5e-bench.json")).expect("built-in cell");
    let mut document: Value = serde_json::from_str(&text).expect("JSON");
    let manifest = &mut document["scene"]["robots"][0]["manifest"];
    let robot = cells.join(manifest.as_str().expect("path"));
    for file in ["robot.json", "robot.urdf"] {
        std::fs::copy(robot.with_file_name(file), folder.join(file)).expect("copied");
    }
    *manifest = json!("robot.json");
    edit(&mut document);
    let file = folder.join("cell.json");
    std::fs::write(&file, document.to_string()).expect("written");
    Cell::load(&file).expect("a valid cell")
}

fn run(cell: &Cell, cfg: &ScenarioConfig) -> anyhow::Result<ExperimentLog> {
    run_scenario_with(cell, cfg, vg_eval::RunOptions::default())
}

/// The preset, at most `seconds` long.
fn short(id: ScenarioId, seconds: f64) -> ScenarioConfig {
    let mut cfg = ScenarioConfig::preset(id);
    cfg.duration_s = cfg.duration_s.min(seconds);
    cfg
}

fn home_turned_to(q0: f64) -> Cell {
    edited(&format!("home-{q0}"), |d| {
        d["scene"]["robots"][0]["initial_q"][0] = json!(q0);
        // The table and what hangs above it turn with the first joint.
        let (s, c) = q0.sin_cos();
        let turn = |p: &mut Value| {
            let at = |v: &Value, i: usize| v[i].as_f64().expect("number");
            let (x, y) = (at(&p["translation"], 0), at(&p["translation"], 1));
            p["translation"][0] = json!(c * x - s * y);
            p["translation"][1] = json!(s * x + c * y);
            let (hs, hc) = (0.5 * q0).sin_cos();
            let q: Vec<f64> = (0..4).map(|i| at(&p["rotation"], i)).collect();
            p["rotation"] = json!([
                hc * q[0] - hs * q[1],
                hc * q[1] + hs * q[0],
                hc * q[2] + hs * q[3],
                hc * q[3] - hs * q[2]
            ]);
        };
        for list in ["frames", "rigs", "cameras"] {
            for item in d["scene"][list].as_array_mut().expect("list") {
                if item["parent"] == "world" {
                    turn(&mut item["parent_se3_self"]);
                }
            }
        }
    })
}

/// The first joint of the robot turns by 6.283 rad to each side.
#[test]
fn the_parked_arm_stays_within_its_joint_limits() {
    let cfg = short(ScenarioId::G8StaticGuide, 0.05);
    let start = |q0: f64| run(&home_turned_to(q0), &cfg).expect("runs").steps[0].q[0];
    assert!((start(0.0) - 1.1).abs() < 0.05);
    assert!((start(6.2) - 5.1).abs() < 0.05, "{}", start(6.2));
    assert!((start(-6.2) + 5.1).abs() < 0.05, "{}", start(-6.2));
}

#[test]
fn a_start_pose_outside_the_joint_limits_is_an_error_that_names_the_joint() {
    let mut cfg = short(ScenarioId::G8StaticGuide, 0.05);
    let follow = cfg.object_follow.as_mut().expect("G8");
    let camera = follow.static_camera.as_mut().expect("G8");
    camera.start_q = vec![1.1, -1.57, 3.5, -1.57, -1.57, 0.0];
    let error = run(Cell::built_in(), &cfg)
        .map(|_| ())
        .expect_err("joint 3")
        .to_string();
    for part in ["joint 3", "3.5", "3.14"] {
        assert!(error.contains(part), "{error}");
    }
}

#[test]
fn the_grazing_scenario_refuses_another_laser_plane() {
    let cfg = short(ScenarioId::E5GrazingRayGuard, 0.1);
    run(Cell::built_in(), &cfg).expect("runs in the built-in cell");
    for offset in [0.10, 0.215] {
        let cell = edited(&format!("laser-{offset}"), |d| {
            d["laser_plane"]["offset_m"] = json!(offset);
        });
        let error = format!(
            "{:#}",
            run(&cell, &cfg).map(|_| ()).expect_err("another plane")
        );
        for part in ["e5_grazing_ray_guard", "laser_plane"] {
            assert!(error.contains(part), "{error}");
        }
        run(&cell, &short(ScenarioId::E5TiltedPlaneLaser, 0.1)).expect("uses the plane");
    }
}

/// Median of the stated lateral uncertainty over a run.
fn stated_sigma(cell: &Cell, cfg: &ScenarioConfig) -> f64 {
    let log = run(cell, cfg).expect("runs");
    let steps = log.steps.iter();
    let mut sigma: Vec<f64> = steps.filter_map(|s| s.observation.sigma_lat_mm).collect();
    assert!(
        !sigma.is_empty(),
        "{} states no uncertainty",
        log.scenario_id
    );
    sigma.sort_by(f64::total_cmp);
    sigma[sigma.len() / 2]
}

/// The laser tracker states its uncertainty from `uncertainty.pixel_noise_floor_px`. The trackers
/// of the stereo pairs use the value for a diagnostic that a log does not hold.
#[test]
fn the_pixel_noise_of_the_cell_reaches_the_laser_tracker() {
    let noisy = edited("noisy", |d| {
        d["uncertainty"]["pixel_noise_floor_px"] = json!(1.5);
    });
    let cfg = short(ScenarioId::E5TiltedPlaneLaser, 0.6);
    let (before, after) = (
        stated_sigma(Cell::built_in(), &cfg),
        stated_sigma(&noisy, &cfg),
    );
    assert!(after > 2.0 * before, "{before} mm, then {after} mm");
}

/// A change of one value of a cell file.
type Edit = fn(&mut Value);

fn hash(cell: &Cell, cfg: &ScenarioConfig) -> String {
    let run = ScenarioRun::run(cell, cfg).expect("runs");
    run.golden_hash().expect("hash")
}

/// What the line names can change without a change in the run. The other values change it, but for
/// the floor: no camera of these runs sees past the table.
#[test]
fn a_run_names_the_values_of_the_cell_that_it_does_not_use() {
    let edits: [(&str, Edit); 11] = [
        ("pedestal_size_m", |d| {
            d["pedestal_size_m"] = json!([0.3, 0.4]);
        }),
        ("floor_z_m", |d| d["floor_z_m"] = json!(-0.3)),
        ("table_size_m", |d| d["table_size_m"] = json!([0.5, 0.4])),
        ("appearance", |d| {
            d["appearance"]["ambient_fraction"] = json!(0.5);
        }),
        ("arm_capsules", |d| {
            for capsule in d["arm_capsules"].as_array_mut().expect("list") {
                capsule["radius_m"] = json!(0.09);
            }
        }),
        ("roles.external_camera", |d| {
            d["scene"]["cameras"][1]["parent_se3_self"]["translation"][0] = json!(-0.45);
        }),
        ("uncertainty.wrist_stereo", |d| {
            d["uncertainty"]["wrist_stereo"]["baseline_sigma_mm"] = json!(0.5);
        }),
        ("roles.wrist_stereo", |d| {
            let cameras = d["scene"]["cameras"].as_array_mut().expect("list");
            let right = cameras.iter_mut().find(|c| c["id"] == "rig_eih_cam1");
            let x = &mut right.expect("right camera")["parent_se3_self"]["translation"][0];
            *x = json!(x.as_f64().expect("number") + 0.001);
        }),
        ("uncertainty.external_stereo", |d| {
            d["uncertainty"]["external_stereo"]["baseline_sigma_mm"] = json!(0.5);
        }),
        ("roles.external_stereo", |d| {
            let cameras = d["scene"]["cameras"].as_array_mut().expect("list");
            let right = cameras.iter_mut().find(|c| c["id"] == "rig_ext_cam1");
            let x = &mut right.expect("right camera")["parent_se3_self"]["translation"][0];
            *x = json!(x.as_f64().expect("number") + 0.001);
        }),
        ("laser_plane", |d| {
            d["laser_plane"]["offset_m"] = json!(0.21);
        }),
    ];
    let with = |id, fidelity, stereo_rig| ScenarioConfig {
        fidelity,
        stereo_rig,
        ..short(id, 0.1)
    };
    use FidelityTier::{Analytical, SyntheticImage};
    use StereoRigMode::{CeilingStereo, Mono, WristStereo};
    let pose = ScenarioId::G1PoseReachNominal;
    let bench = ["floor_z_m", "table_size_m", "appearance"];
    let guided = ScenarioId::E5OverheadGuidedLaserLock;
    for (cfg, used) in [
        (with(pose, Analytical, Mono), vec![]),
        (with(pose, SyntheticImage, Mono), bench.to_vec()),
        (
            with(pose, SyntheticImage, WristStereo),
            [&bench[..], &["roles.wrist_stereo"]].concat(),
        ),
        (
            with(pose, SyntheticImage, CeilingStereo),
            [&bench[..], &["roles.external_stereo"]].concat(),
        ),
        (
            with(ScenarioId::E4EyeInHandContourFollow, SyntheticImage, Mono),
            [&bench[..], &["roles.external_camera"]].concat(),
        ),
        (
            with(ScenarioId::E5TiltedPlaneLaser, SyntheticImage, Mono),
            vec!["laser_plane"],
        ),
        (
            with(guided, SyntheticImage, Mono),
            vec!["roles.external_camera", "laser_plane"],
        ),
        (
            with(ScenarioId::G7DomeConveyorWobble, SyntheticImage, Mono),
            bench.to_vec(),
        ),
        (
            with(ScenarioId::G8StaticGuideOccluded, SyntheticImage, Mono),
            [&bench[..], &["arm_capsules"]].concat(),
        ),
    ] {
        let contour = cfg.id == ScenarioId::E4EyeInHandContourFollow;
        let name = format!("{} {:?}", cfg.id.slug(), cfg.stereo_rig);
        let notes = cell_notes(Cell::built_in(), &cfg);
        assert_eq!(notes.len(), 1, "{notes:?}");
        let unused = |field: &str| notes[0].contains(field);
        let stated: Vec<_> = edits
            .iter()
            .map(|(f, _)| *f)
            .filter(|f| !unused(f))
            .collect();
        assert_eq!(stated, used, "{name}: {}", notes[0]);

        let before = hash(Cell::built_in(), &cfg);
        let all_unused = edited("unused", |d| {
            for (_, edit) in edits.iter().filter(|(f, _)| unused(f)) {
                edit(d);
            }
        });
        assert_eq!(hash(&all_unused, &cfg), before, "{name} uses one of them");
        // Table and light are the same code in every rendered run.
        let shared = |f: &str| bench.contains(&f) && !contour;
        for (field, edit) in edits.iter().filter(|(f, _)| !unused(f) && !shared(f)) {
            let changed = hash(&edited("used", edit), &cfg) != before;
            assert_eq!(changed, *field != "floor_z_m", "{name}: {field}");
        }
    }
}

#[test]
fn a_joint_error_list_of_another_length_is_named() {
    let mut cfg = ScenarioConfig::preset(ScenarioId::G8StaticGuideJointError);
    let mentions = |cfg: &ScenarioConfig| {
        let notes = cell_notes(Cell::built_in(), cfg);
        notes.iter().any(|n| n.contains("joint_bias_rad"))
    };
    assert!(!mentions(&cfg));
    cfg.actuator.joint_bias_rad.push(0.001);
    assert!(mentions(&cfg), "seven values");
    cfg.actuator.joint_bias_rad.truncate(5);
    assert!(mentions(&cfg), "five values");
    cfg.actuator.joint_bias_rad.clear();
    assert!(!mentions(&cfg), "no joint error");
}

/// The panel of an exported laser scenario is stated in the world, so it fits one cell.
#[test]
fn a_panel_from_another_cell_is_named() {
    let higher = edited("higher-table", |d| {
        let z = &mut d["scene"]["frames"][0]["parent_se3_self"]["translation"][2];
        *z = json!(z.as_f64().expect("number") + 0.02);
    });
    let panel = |cell: &Cell, cfg: &ScenarioConfig| {
        let notes = cell_notes(cell, cfg);
        notes.into_iter().find(|n| n.contains("surface_3d"))
    };
    let id = ScenarioId::E5TiltedPlaneLaser;
    let here = editable_preset(Cell::built_in(), id).expect("exported");
    assert_eq!(panel(Cell::built_in(), &here), None);
    let note = panel(&higher, &here).expect("the panel is at the old height");
    assert!(note.contains("20.0 mm"), "{note}");

    let there = editable_preset(&higher, id).expect("exported");
    assert_eq!(panel(&higher, &there), None);
    let cell = scenario_workcell(&higher, &there).expect("runs");
    let origin = there.surface_3d.expect("a panel").origin_world_m();
    assert!((origin[2] - cell.table_centre_world_m()[2] - 0.015).abs() < 1e-12);
}
