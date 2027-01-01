//! A value of a cell file reaches the run, or the run says that it does not use it.

use std::collections::{BTreeMap, BTreeSet};
use std::num::NonZero;
use std::path::Path;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::{Mutex, OnceLock};

use nalgebra::{Quaternion, Unit, UnitQuaternion, Vector3};
use serde_json::{Number, Value, json};
use vg_control::GuidanceLawKind;
use vg_core::{ExperimentLog, FidelityTier, StereoRigMode};
use vg_eval::golden::{RunHashes, ScenarioRun};
use vg_eval::{
    RunOptions, ScenarioConfig, ScenarioId, camera_mount_notes, cell_notes, editable_preset,
    list_scenarios, run_object_follow_with, run_scenario_with, scenario_workcell,
};
use vg_sim::{Cell, SimError, Surface3D, Workcell};

const CELLS: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/../../assets/cells");

/// The name of the bench, the cell of every scenario that names no other one.
const BENCH: &str = "ur5e-bench";

/// The name of the cell that `cfg` is made for.
fn own(cfg: &ScenarioConfig) -> &'static str {
    &cfg.own_cell().expect("a built-in cell").id().name
}

/// The built-in cell `of` after `edit`, loaded from a file in a folder of its own with its robot.
fn load_edited(of: &str, name: &str, edit: impl FnOnce(&mut Value)) -> Result<Cell, String> {
    load_edited_with_robot(of, name, |document, _| edit(document))
}

/// As [`load_edited`]; `edit` also gets the path of the copied URDF.
fn load_edited_with_robot(
    of: &str,
    name: &str,
    edit: impl FnOnce(&mut Value, &Path),
) -> Result<Cell, String> {
    // Tests run side by side, and two of them may use the same name.
    static NEXT: AtomicUsize = AtomicUsize::new(0);
    let n = NEXT.fetch_add(1, Ordering::Relaxed);
    let folder = Path::new(env!("CARGO_TARGET_TMPDIR")).join(format!("cell-values-{name}-{n}"));
    std::fs::create_dir_all(&folder).expect("folder");
    let cells = Path::new(CELLS);
    let text = std::fs::read_to_string(cells.join(format!("{of}.json"))).expect("built-in cell");
    let mut document: Value = serde_json::from_str(&text).expect("JSON");
    let manifest = &mut document["scene"]["robots"][0]["manifest"];
    let robot = cells.join(manifest.as_str().expect("path"));
    for file in ["robot.json", "robot.urdf"] {
        std::fs::copy(robot.with_file_name(file), folder.join(file)).expect("copied");
    }
    *manifest = json!("robot.json");
    edit(&mut document, &folder.join("robot.urdf"));
    let file = folder.join("cell.json");
    std::fs::write(&file, document.to_string()).expect("written");
    let cell = Cell::load(&file).map_err(|e| e.to_string());
    std::fs::remove_dir_all(&folder).expect("removed");
    cell
}

/// The bench after `edit`.
fn edited(name: &str, edit: impl FnOnce(&mut Value)) -> Cell {
    load_edited(BENCH, name, edit).expect("a valid cell")
}

fn run(cell: &Cell, cfg: &ScenarioConfig) -> anyhow::Result<ExperimentLog> {
    run_scenario_with(cell, cfg, RunOptions::default())
}

/// The preset, at most `seconds` long.
fn short(id: ScenarioId, seconds: f64) -> ScenarioConfig {
    let mut cfg = ScenarioConfig::preset(id);
    cfg.duration_s = cfg.duration_s.min(seconds);
    cfg
}

/// The built-in cell `of`, turned as a whole.
fn home_turned_to(of: &str, q0: f64) -> Cell {
    let edit = |d: &mut Value| {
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
    };
    load_edited(of, &format!("home-{q0}"), edit).expect("a valid cell")
}

/// The first joint of the robot turns by 6.283 rad to each side.
#[test]
fn the_parked_arm_stays_within_its_joint_limits() {
    let cfg = short(ScenarioId::G8StaticGuide, 0.05);
    let start = |q0: f64| {
        let cell = home_turned_to(own(&cfg), q0);
        run(&cell, &cfg).expect("runs").steps[0].q[0]
    };
    assert!((start(0.0) - 1.1).abs() < 0.05);
    assert!((start(6.2) - 5.1).abs() < 0.05, "{}", start(6.2));
    assert!((start(-6.2) + 5.1).abs() < 0.05, "{}", start(-6.2));
}

/// The actuator holds every joint 0.05 rad away from its limits, 6.283 rad for the first joint. A
/// start pose beyond that would jump in the first step.
#[test]
fn a_start_pose_within_the_margin_of_a_joint_limit_is_refused() {
    let mut cfg = short(ScenarioId::G8StaticGuide, 0.05);
    let mut start = |q0: f64| {
        let follow = cfg.object_follow_mut().expect("G8");
        let camera = follow.static_camera.as_mut().expect("G8");
        camera.start_q = Cell::built_in().home_q().to_vec();
        camera.start_q[0] = q0;
        run(cfg.own_cell().unwrap(), &cfg).map(|log| log.steps[0].q[0])
    };
    assert!((start(6.2).expect("runs") - 6.2).abs() < 0.01);
    let error = start(6.27).expect_err("within the margin").to_string();
    assert!(
        error.contains("joint 1") && error.contains("6.2332"),
        "{error}"
    );

    // The parked arm turns the other way when only the margin is in the way.
    let parked = short(ScenarioId::G8StaticGuide, 0.05);
    let log = run(&home_turned_to(own(&parked), 5.15), &parked).expect("runs");
    assert!(
        (log.steps[0].q[0] - 4.05).abs() < 0.05,
        "{}",
        log.steps[0].q[0]
    );
}

#[test]
fn a_start_pose_outside_the_joint_limits_is_an_error_that_names_the_joint() {
    let mut cfg = short(ScenarioId::G8StaticGuide, 0.05);
    let follow = cfg.object_follow_mut().expect("G8");
    let camera = follow.static_camera.as_mut().expect("G8");
    camera.start_q = vec![1.1, -1.57, 3.5, -1.57, -1.57, 0.0];
    let error = run(cfg.own_cell().unwrap(), &cfg)
        .map(|_| ())
        .expect_err("joint 3")
        .to_string();
    for part in ["joint 3", "3.5", "3.0916"] {
        assert!(error.contains(part), "{error}");
    }
}

/// The laser plane of the cell decides whether the stripe can be measured, and the scenario passes only
/// if it cannot.
#[test]
fn the_grazing_scenario_stops_with_the_laser_of_its_cell_only() {
    let cfg = ScenarioConfig::preset(ScenarioId::E5GrazingRayGuard);
    let own = run(cfg.own_cell().unwrap(), &cfg).expect("runs").summary;
    assert!(own.success, "{:?}", own.failure_reasons);
    let bench = run(Cell::built_in(), &cfg).expect("runs").summary;
    assert!(!bench.success);
    let reasons = bench.failure_reasons.join(", ");
    assert!(reasons.contains("did not stop"), "{reasons}");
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

/// The laser tracker states its uncertainty from `uncertainty.pixel_noise_floor_px`.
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

fn hash(cell: &Cell, cfg: &ScenarioConfig) -> RunHashes {
    let run = ScenarioRun::run(cell, cfg).expect("runs");
    run.golden_hashes().expect("hash")
}

#[test]
fn a_joint_error_list_of_another_length_is_named() {
    let mut cfg = ScenarioConfig::preset(ScenarioId::G8StaticGuideJointError);
    let mentions = |cfg: &ScenarioConfig| {
        let notes = cell_notes(Cell::built_in(), cfg).mismatch;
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

/// The sentences that are shown at once, not only in the list of unused fields.
#[test]
fn a_stated_value_that_a_reader_would_expect_in_the_result_gets_a_sentence() {
    let ignored = |cell: &Cell, id| cell_notes(cell, &ScenarioConfig::preset(id)).ignored;
    let built_in = Cell::built_in();
    // The camera is used and its uncertainty is not; the stereo pairs are not used at all.
    let contour = ignored(built_in, ScenarioId::E4EyeInHandContourFollow);
    assert_eq!(contour.len(), 1, "{contour:?}");
    assert!(contour[0].ends_with("for them: uncertainty.external_camera"));
    let reach = ignored(built_in, ScenarioId::G1PoseReachNominal);
    assert_eq!(
        reach,
        ["uncertainty: this run uses none of the uncertainties in the file"]
    );

    // Each of them is in the list as well.
    for descriptor in list_scenarios() {
        let notes = cell_notes(built_in, &ScenarioConfig::preset(descriptor.id));
        for note in &notes.ignored {
            if let Some((_, fields)) = note.split_once("for them: ") {
                assert!(
                    fields
                        .split(", ")
                        .all(|f| notes.unused.iter().any(|u| u == f))
                );
            }
        }
    }
}

/// Every camera and rig of the calibration follows the cell file in every preset. The cameras move along their view, because a contour run needs a tool if the wrist camera is beside
/// the tool link.
#[test]
fn every_run_has_the_cameras_of_its_cell() {
    let moved = edited("moved-cameras", |d| {
        for camera in d["scene"]["cameras"].as_array_mut().expect("cameras") {
            for path in [
                "/parent_se3_self/translation/2",
                "/params/intrinsics/fx",
                "/params/intrinsics/fy",
            ] {
                let value = camera.pointer_mut(path).expect(path);
                *value = json!(value.as_f64().expect("number") * 1.02 + 0.01);
            }
        }
    });
    let sensors = |cell: &Cell, cfg: &ScenarioConfig| {
        let cell = scenario_workcell(cell, cfg).expect("runs");
        let set = cell.true_calibration().inner();
        let pose = |p| serde_json::to_value(p).expect("a pose");
        let mut all = Vec::new();
        for (name, camera) in [
            ("wrist", set.wrist_camera().unwrap()),
            ("external", set.external_camera().unwrap()),
        ] {
            all.push((name, pose(camera.parent_se3_camera)));
            all.push((name, json!(camera.params.intrinsics.fx)));
        }
        for (name, rig) in [
            ("wrist", &set.wrist_stereo),
            ("ceiling", &set.external_stereo),
        ] {
            let rig = rig.as_ref().expect("a pair");
            for side in [&rig.left, &rig.right] {
                all.push((name, json!(side.params.intrinsics.fx)));
            }
        }
        all
    };
    for descriptor in list_scenarios() {
        let cfg = ScenarioConfig::preset(descriptor.id);
        let pairs = sensors(&moved, &cfg)
            .into_iter()
            .zip(sensors(Cell::built_in(), &cfg));
        let same: Vec<_> = pairs.filter(|(a, b)| a == b).map(|(a, _)| a.0).collect();
        assert!(same.is_empty(), "{:?}: {same:?}", descriptor.id);
    }
}

#[test]
fn a_panel_that_points_away_from_the_table_is_named_if_the_overhead_view_guides() {
    let note = |id: ScenarioId, turn_deg: f64| {
        let mut cfg = editable_preset(Cell::built_in(), id).expect("exported");
        match cfg
            .seam_mut()
            .unwrap()
            .surface_3d
            .as_mut()
            .expect("a panel")
        {
            Surface3D::TiltedPlaneSeam { yaw_deg, .. } => *yaw_deg = turn_deg,
            other => panic!("another panel: {other:?}"),
        }
        let notes = cell_notes(Cell::built_in(), &cfg);
        notes
            .mismatch
            .into_iter()
            .any(|n| n.contains("points the other way"))
    };
    for (turn_deg, expected) in [(0.0, false), (30.0, false), (91.0, true), (-180.0, true)] {
        let guided = note(ScenarioId::E5OverheadGuidedLaserLock, turn_deg);
        assert_eq!(guided, expected, "{turn_deg}");
        assert!(!note(ScenarioId::E5TiltedPlaneLaser, turn_deg));
    }
}

/// Part following scales the wrist camera of the cell; with the static camera it takes no image.
#[test]
fn a_run_with_another_resolution_than_the_cell_says_so() {
    let sentence = |cfg: &ScenarioConfig| {
        let notes = cell_notes(Cell::built_in(), cfg).ignored;
        notes.into_iter().find(|n| n.contains("eih_scale"))
    };
    for descriptor in list_scenarios() {
        let cfg = ScenarioConfig::preset(descriptor.id);
        let images = scenario_workcell(Cell::built_in(), &cfg).expect("runs");
        let images = images
            .true_calibration()
            .inner()
            .wrist_camera()
            .unwrap()
            .resolution;
        let stated = Workcell::nominal(Cell::built_in()).expect("runs");
        let stated = stated
            .true_calibration()
            .inner()
            .wrist_camera()
            .unwrap()
            .resolution;
        let blind = cfg.object_follow();
        let blind = blind.is_some_and(|f| f.static_camera.is_some());
        let said = sentence(&cfg);
        assert_eq!(said.is_some(), images != stated && !blind, "{:?}", cfg.id);
        if let Some(said) = said {
            let [w, h] = images;
            assert!(said.contains(&format!("{w} x {h} pixels")), "{said}");
        }
    }
    let mut cfg = ScenarioConfig::preset(ScenarioId::G7DomeConveyorWobble);
    assert!(sentence(&cfg).is_some());
    cfg.object_follow_mut().expect("follows").eih_scale = 1.0;
    assert_eq!(sentence(&cfg), None, "the camera of the cell");
}

/// The panel of an exported laser scenario is stated in the world, so it fits one cell.
#[test]
fn a_panel_from_another_cell_is_named() {
    let higher = edited("higher-table", |d| {
        let z = &mut d["scene"]["frames"][0]["parent_se3_self"]["translation"][2];
        *z = json!(z.as_f64().expect("number") + 0.02);
    });
    let panel = |cell: &Cell, cfg: &ScenarioConfig| {
        let notes = cell_notes(cell, cfg).mismatch;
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
    let origin = there
        .seam()
        .unwrap()
        .surface_3d
        .as_ref()
        .expect("a panel")
        .origin_world_m();
    assert!((origin[2] - cell.table_centre_world_m()[2] - 0.015).abs() < 1e-12);
}

/// The built-in cell with its wrist camera `beside_mm` from the tool axis, tilted by `tilt_deg` and
/// turned by `turn_deg` about its own axis. Without a distance the axis passes through the tool
/// link.
fn camera_mounted(beside_mm: f64, tilt_deg: f64, turn_deg: f64) -> Cell {
    edited(&format!("mount-{beside_mm}-{tilt_deg}-{turn_deg}"), |d| {
        let cameras = d["scene"]["cameras"].as_array_mut().expect("cameras");
        let wrist = cameras.iter_mut().find(|c| c["id"] == "cam_eih");
        let mount = &mut wrist.expect("a wrist camera")["parent_se3_self"];
        let (tilt, turn) = (tilt_deg.to_radians(), turn_deg.to_radians());
        let ((sy, cy), (sz, cz)) = ((tilt / 2.0).sin_cos(), (turn / 2.0).sin_cos());
        mount["rotation"] = json!([sy * sz, sy * cz, cy * sz, cy * cz]);
        mount["translation"] = json!([0.04 * tilt.sin(), -beside_mm * 1e-3, 0.04 * tilt.cos()]);
    })
}

const BESIDE: &str = "beside the tool";
const TILTED: &str = "tilted by";
const TURNED: &str = "about its axis";

/// The text on the mount of the wrist camera that holds `about` and belongs to a run of `cfg`.
fn mount_note(cell: &Cell, cfg: &ScenarioConfig, about: &str) -> Option<String> {
    let notes = cell_notes(cell, cfg).mismatch;
    notes
        .into_iter()
        .find(|n| n.starts_with("the wrist camera is") && n.contains(about))
}

/// The reason with `about` for which a run of `cfg` does not start because `cell` has no tool.
fn mount_refusal(cell: &Cell, cfg: &ScenarioConfig, about: &str) -> Option<String> {
    let error = scenario_workcell(cell, cfg).err()?;
    let Some(SimError::UnsupportedCell(error)) = error.downcast_ref() else {
        panic!("{error:#}");
    };
    let mut texts = error.issues.iter().map(|issue| {
        assert_eq!(issue.path, "tools");
        issue.message.clone()
    });
    texts.find(|text| text.contains(about))
}

/// A contour run without a tool brings the camera to the edge. A mount that leaves the tool link
/// beside the edge or turned against it is a reason to refuse the run, and one that only lets the
/// tool lean is a note. Each text comes only with its own cause.
#[test]
fn a_wrist_camera_that_does_not_look_along_the_tool_is_named() {
    let line = ScenarioConfig::preset(ScenarioId::E1ExternalLineOpenLoop);
    let laser = ScenarioConfig::preset(ScenarioId::E5TiltedPlaneLaser);
    let all = |cell: &Cell, cfg: &ScenarioConfig| {
        [BESIDE, TILTED, TURNED].map(|about| mount_note(cell, cfg, about).is_some())
    };
    let refused = |cell: &Cell, cfg: &ScenarioConfig| {
        [BESIDE, TILTED, TURNED].map(|about| mount_refusal(cell, cfg, about).is_some())
    };
    for info in list_scenarios() {
        let cfg = ScenarioConfig::preset(info.id);
        assert_eq!(all(Cell::built_in(), &cfg), [false; 3], "{:?}", info.id);
        assert_eq!(refused(Cell::built_in(), &cfg), [false; 3], "{:?}", info.id);
    }

    let (beside, tilted, turned) = (
        camera_mounted(10.0, 0.0, 0.0),
        camera_mounted(0.0, 5.0, 0.0),
        camera_mounted(0.0, 0.0, 2.0),
    );
    let everything = camera_mounted(10.0, 5.0, 2.0);
    for (cell, noted, stopped) in [
        (&beside, [false; 3], [true, false, false]),
        (&tilted, [false, true, false], [false; 3]),
        (&turned, [false; 3], [false, false, true]),
        (&everything, [false, true, false], [true, false, true]),
    ] {
        assert_eq!(all(cell, &line), noted);
        assert_eq!(refused(cell, &line), stopped);
    }
    // The seam follower turns the camera as well, but scores the camera and not the tool.
    assert_eq!(all(&beside, &laser), [true, false, false]);
    assert_eq!(all(&tilted, &laser), [false, true, false]);
    assert_eq!(all(&turned, &laser), [false; 3]);
    assert_eq!(refused(&everything, &laser), [false; 3]);

    let has = |cell: &Cell, about: &str, number: &str| {
        let text = mount_note(cell, &line, about).or_else(|| mount_refusal(cell, &line, about));
        let text = text.expect("a text");
        assert!(text.contains(number), "{text}");
        // A refusal says what to do.
        let what_to_do = "State the tool in `tools` of the cell file";
        assert_eq!(text.contains(what_to_do), about != TILTED, "{text}");
    };
    has(&beside, BESIDE, "at 10.0 mm");
    has(&tilted, TILTED, "by 5.0 deg");
    has(&turned, TURNED, "by 2.0 deg");

    // The goal of these tasks is a pose of the camera or of a tool that the scenario states.
    for id in [
        ScenarioId::E0PbvsConverge,
        ScenarioId::G1PoseReachNominal,
        ScenarioId::G8StaticGuide,
    ] {
        let cfg = ScenarioConfig::preset(id);
        assert_eq!(all(&everything, &cfg), [false; 3]);
        assert_eq!(refused(&everything, &cfg), [false; 3]);
    }
}

/// A tilted camera is not refused, and its text is true: the tool stays on the edge and leans by the
/// tilt, so the contour run fails the limit of that. Only a seam run says that its score leaves the
/// lean out.
#[test]
fn a_tilted_wrist_camera_fails_a_contour_run_by_the_tilt_of_the_tool() {
    let cell = camera_mounted(0.0, 5.0, 0.0);
    let line = ScenarioConfig::preset(ScenarioId::E1ExternalLineOpenLoop);
    let summary = run(&cell, &line).expect("runs").summary;
    let found = [
        summary.cross_track_rms_mm,
        summary.yaw_rms_deg,
        summary.tilt_rms_deg,
    ];
    let [mm, yaw, tilt] = found.map(|value| value.expect("a contour run"));
    let close = mm < 0.2 && yaw < 0.1 && (tilt - 5.0).abs() < 0.1;
    assert!(close, "{mm} mm, {yaw} deg and {tilt} deg");
    let reasons = summary.failure_reasons;
    assert!(
        matches!(&reasons[..], [only] if only.starts_with("tilt_rms_deg")),
        "{reasons:?}"
    );
    let laser = ScenarioConfig::preset(ScenarioId::E5TiltedPlaneLaser);
    for (cfg, scored) in [(line, true), (laser, false)] {
        let note = mount_note(&cell, &cfg, TILTED).expect("a text");
        assert_eq!(note.ends_with("counts as its tilt"), scored, "{note}");
        assert_eq!(
            note.ends_with("the score does not show it"),
            !scored,
            "{note}"
        );
    }
}

/// Notes and refusals start at a tenth of the limits of the run, here 0.5 mm and 1.5 deg.
#[test]
fn a_small_error_of_the_mount_is_not_named() {
    let line = ScenarioConfig::preset(ScenarioId::E1ExternalLineOpenLoop);
    for (below, above, about) in [
        ([0.049, 0.0, 0.0], [0.051, 0.0, 0.0], BESIDE),
        ([0.0, 0.149, 0.0], [0.0, 0.151, 0.0], TILTED),
        ([0.0, 0.0, 0.149], [0.0, 0.0, 0.151], TURNED),
        ([0.0, 0.0, -0.149], [0.0, 0.0, -0.151], TURNED),
    ] {
        let note = |[mm, tilt, turn]: [f64; 3]| {
            let cell = camera_mounted(mm, tilt, turn);
            mount_note(&cell, &line, about).is_some()
                || mount_refusal(&cell, &line, about).is_some()
        };
        assert!(!note(below), "{below:?}");
        assert!(note(above), "{above:?}");
    }
}

/// A scenario with wide limits does not make a mount fit: the widest limits of the presets count.
#[test]
fn a_wide_limit_does_not_hide_the_mount() {
    let widest = |limit: fn(&ScenarioConfig) -> Option<f64>| {
        let presets = list_scenarios().into_iter();
        let limits = presets.filter_map(|p| limit(&ScenarioConfig::preset(p.id)));
        limits.fold(0.0, f64::max)
    };
    let (mm, deg) = (
        widest(|cfg| cfg.gate.max_cross_track_rms_mm),
        widest(|cfg| cfg.gate.max_yaw_rms_deg),
    );
    let mut wide = ScenarioConfig::preset(ScenarioId::E1ExternalLineOpenLoop);
    wide.gate.max_cross_track_rms_mm = Some(900.0);
    wide.gate.max_yaw_rms_deg = Some(900.0);
    wide.gate.max_tilt_rms_deg = Some(900.0);
    for (share, named) in [(0.099, false), (0.101, true)] {
        let refused = |cell: &Cell, about: &str| mount_refusal(cell, &wide, about).is_some();
        let beside = camera_mounted(share * mm, 0.0, 0.0);
        assert_eq!(refused(&beside, BESIDE), named, "{share}");
        let turned = camera_mounted(0.0, 0.0, share * deg);
        assert_eq!(refused(&turned, TURNED), named, "{share}");
        let tilted = camera_mounted(0.0, share * deg, 0.0);
        assert_eq!(
            mount_note(&tilted, &wide, TILTED).is_some(),
            named,
            "{share}"
        );
    }
}

/// Before a task is chosen, each text says how many presets it concerns.
#[test]
fn a_cell_says_how_many_presets_its_camera_mount_concerns() {
    assert_eq!(camera_mount_notes(Cell::built_in()), Vec::<String>::new());
    let cell = camera_mounted(10.0, 5.0, 2.0);
    let notes = camera_mount_notes(&cell);
    let presets = list_scenarios();
    assert_eq!(notes.len(), 3, "{notes:?}");
    for (note, about) in notes.iter().zip([BESIDE, TILTED, TURNED]) {
        assert!(note.contains(about), "{note}");
        let share = |of: &dyn Fn(&ScenarioConfig) -> bool| {
            let n = presets
                .iter()
                .filter(|p| of(&ScenarioConfig::preset(p.id)))
                .count();
            (n > 0).then(|| format!("{n} of the {} presets", presets.len()))
        };
        for (share, then) in [
            (
                share(&|cfg| mount_refusal(&cell, cfg, about).is_some()),
                " follow a contour and are refused",
            ),
            (
                share(&|cfg| mount_note(&cell, cfg, about).is_some()),
                " steer by the camera",
            ),
        ] {
            match share {
                Some(share) => assert!(note.contains(&(share + then)), "{note}"),
                None => assert!(!note.contains(then), "{note}"),
            }
        }
    }
    let turned = camera_mount_notes(&camera_mounted(0.0, 0.0, 90.0));
    assert!(
        turned.len() == 1 && turned[0].contains("90.0 deg"),
        "{turned:?}"
    );
}

/// One value of a cell file and a change that a run which uses it has to show.
struct Leaf {
    path: String,
    /// JSON pointers, each with its new value.
    edits: Vec<(String, Value)>,
}

/// Every number of `value`. Numbers that cannot change one by one count as one: a rotation, a
/// direction, the radii of the arm (a camera seldom sees all its parts), and the lens sigmas of
/// the wrist camera, which the external camera has to repeat.
fn leaves(value: &Value, path: &str, pointer: &str, out: &mut Vec<Leaf>) {
    let name = pointer.rsplit('/').find(|p| p.parse::<usize>().is_err());
    let name = name.unwrap_or_default();
    let mut push = |edits| {
        out.push(Leaf {
            path: path.to_owned(),
            edits,
        });
    };
    let here = |changed| vec![(pointer.to_owned(), changed)];
    match value {
        Value::Array(q) if name.starts_with("rotation") => {
            // The table has to stay level.
            let axis = if path.contains("frames") {
                Vector3::z()
            } else {
                Vector3::new(1.0, 2.0, 3.0)
            };
            push(here(turned(q, axis)));
        }
        Value::Array(n) if name == "normal" => {
            let n = Vector3::from_iterator(n.iter().map(|v| v.as_f64().expect("number")));
            push(here(json!((n + Vector3::new(0.0, 0.02, 0.0)).normalize())));
        }
        Value::Array(capsules) if name == "arm_capsules" => {
            let radius = |c: &Value| json!(3.0 * c["radius_m"].as_f64().expect("number"));
            let all = capsules.iter().enumerate();
            push(
                all.map(|(i, c)| (format!("{pointer}/{i}/radius_m"), radius(c)))
                    .collect(),
            );
        }
        Value::Array(items) => {
            for (i, item) in items.iter().enumerate() {
                leaves(
                    item,
                    &format!("{path}[{i}]"),
                    &format!("{pointer}/{i}"),
                    out,
                );
            }
        }
        Value::Object(fields) => {
            for (key, item) in fields {
                let dot = if path.is_empty() { "" } else { "." };
                let (path, pointer) = (format!("{path}{dot}{key}"), format!("{pointer}/{key}"));
                leaves(item, &path, &pointer, out);
            }
        }
        Value::Number(n) => {
            let changed = other_number(name, n);
            let mut edits = here(changed.clone());
            let lens = ["focal_sigma_px", "principal_sigma_px"].contains(&name);
            if lens && path.starts_with("uncertainty.wrist_camera") {
                edits.push((pointer.replace("wrist_camera", "external_camera"), changed));
            }
            push(edits);
        }
        _ => {}
    }
}

/// The rotation after a further turn by 0.01 rad.
fn turned(q: &[Value], axis: Vector3<f64>) -> Value {
    let q: Vec<f64> = q.iter().map(|v| v.as_f64().expect("number")).collect();
    let q = UnitQuaternion::from_quaternion(Quaternion::new(q[3], q[0], q[1], q[2]));
    let q = q * UnitQuaternion::from_axis_angle(&Unit::new_normalize(axis), 0.01);
    json!([q.i, q.j, q.k, q.w])
}

/// Another value of the field `name`, far enough from `n` to change what is computed from it.
fn other_number(name: &str, n: &Number) -> Value {
    if let Some(n) = n.as_u64() {
        return match name {
            "resolution" => json!(n * 11 / 20),
            "iters" => json!(1),
            "scratches" => json!(3 * n),
            _ => json!(n + 1),
        };
    }
    let x = n.as_f64().expect("number");
    json!(match name {
        "translation" => x + 0.004,
        "initial_q" => x + 0.01,
        // Not a whole number of pixels, which would only shift the image.
        "fx" | "fy" | "cx" | "cy" => x - 37.3,
        _ if name.contains("sigma") || name.contains("noise") => 20.0 * x + 5.0,
        _ => 1.2 * x + 0.02,
    })
}

/// The names of the value at `path`: the path itself and, in a camera or a rig, the path from
/// each role that this item has.
fn names_of(path: &str, cell: &Value) -> Vec<String> {
    let mut names = vec![path.to_owned()];
    let Some((list, rest)) = path.strip_prefix("scene.").and_then(|p| p.split_once('[')) else {
        return names;
    };
    let (index, rest) = rest.split_once(']').expect("an index");
    let item = &cell["scene"][list][index.parse::<usize>().expect("an index")]["id"];
    let cameras = cell["scene"]["cameras"].as_array().expect("list");
    let is_it = |camera: &Value| {
        let camera = cameras.iter().find(|c| c["id"] == *camera);
        camera.is_some_and(|c| c["id"] == *item || c["parent"] == *item)
    };
    for (role, items) in cell["roles"].as_object().expect("roles") {
        for (eye, camera) in [
            ("", items),
            (".left", &items["left"]),
            (".right", &items["right"]),
        ] {
            if *camera == *item || is_it(camera) {
                names.push(format!("roles.{role}{eye}{rest}"));
            }
        }
    }
    names
}

/// Whether the unused fields have this value or something that contains it.
fn is_named(unused: &[String], names: &[String]) -> bool {
    let mut fields = unused
        .iter()
        .map(|f| f.split(" (").next().expect("a field"));
    fields.any(|field| {
        let within = |name: &String| {
            name.strip_prefix(field)
                .map(|r| r.starts_with(['.', '[']) || r.is_empty())
        };
        names.iter().any(|name| within(name) == Some(true))
    })
}

/// The runs of the test below: every runner, and what decides which values it reads.
fn one_run_of_each_kind() -> Vec<(ScenarioConfig, &'static str)> {
    use FidelityTier::{Analytical, SyntheticImage};
    use StereoRigMode::{CeilingStereo, Mono, WristStereo};
    // Rendering is slow, so these runs end soon after nearly every value has had its effect. What
    // changes nothing by then is tried again in the full length (`check_every_number`).
    let seconds = |id, fidelity| match (id, fidelity) {
        (ScenarioId::E4EyeInHandContourFollow, _) => 0.3,
        (ScenarioId::E5TiltedPlaneLaser | ScenarioId::E5OverheadGuidedLaserLock, _) => 0.3,
        (_, SyntheticImage) => 0.12,
        _ => 0.3,
    };
    let mut runs: Vec<_> = [
        (ScenarioId::E0PbvsConverge, Analytical, Mono),
        (ScenarioId::E0IbvsConverge, Analytical, Mono),
        (ScenarioId::E0LineFollowDisturbance, Analytical, Mono),
        (ScenarioId::G1PoseReachNominal, Analytical, Mono),
        (ScenarioId::G1PoseReachNominal, SyntheticImage, Mono),
        (ScenarioId::G1PoseReachNominal, SyntheticImage, WristStereo),
        (
            ScenarioId::G1PoseReachNominal,
            SyntheticImage,
            CeilingStereo,
        ),
        (ScenarioId::E1ExternalLineOpenLoop, SyntheticImage, Mono),
        (ScenarioId::E4EyeInHandContourFollow, SyntheticImage, Mono),
        (
            ScenarioId::E4EyeInHandContourFollow,
            SyntheticImage,
            WristStereo,
        ),
        (
            ScenarioId::E4EyeInHandContourFollow,
            SyntheticImage,
            CeilingStereo,
        ),
        (
            ScenarioId::E4PhotometricCrossPolarized,
            SyntheticImage,
            Mono,
        ),
        (ScenarioId::E5TiltedPlaneLaser, SyntheticImage, Mono),
        (ScenarioId::E5OverheadGuidedLaserLock, SyntheticImage, Mono),
        (
            ScenarioId::E5OverheadGuidedLaserLock,
            SyntheticImage,
            CeilingStereo,
        ),
        (ScenarioId::G7DomeConveyorWobble, SyntheticImage, Mono),
        (ScenarioId::G8StaticGuideOccluded, SyntheticImage, Mono),
    ]
    .into_iter()
    .map(|(id, fidelity, stereo_rig)| {
        let mut cfg = short(id, seconds(id, fidelity));
        cfg.stereo_rig = stereo_rig;
        if let Some(run) = cfg.planar_mut() {
            run.fidelity = fidelity;
        }
        if let Some(run) = cfg.pose_reach_mut() {
            run.fidelity = fidelity;
        }
        assert_eq!(cfg.fidelity(), fidelity, "{id:?}");
        (cfg, id.slug())
    })
    .collect();
    for law in GuidanceLawKind::ALL {
        for fidelity in [Analytical, SyntheticImage] {
            let id = ScenarioId::G1PoseReachNominal;
            let mut cfg = short(id, seconds(id, fidelity));
            let run = cfg.pose_reach_mut().expect("G1");
            (run.fidelity, run.law) = (fidelity, law);
            runs.insert(0, (cfg, law.slug()));
        }
    }
    let mut both = short(ScenarioId::E4EyeInHandContourFollow, 0.3);
    both.stereo_rig = StereoRigMode::DualStereo;
    runs.insert(0, (both, "both pairs"));
    // A platform smaller than the part, so that the part's edges are seen against the table.
    let follow = runs.last_mut().expect("G8").0.object_follow_mut();
    let platform = &mut follow.expect("G8").platform;
    (platform.half_x_mm, platform.half_y_mm) = (60.0, 60.0);
    runs
}

/// A number of the cell file that a valid cell can change.
struct Changed {
    leaf: Leaf,
    names: Vec<String>,
    /// The cell with this number changed.
    cell: Cell,
}

impl Changed {
    /// A sigma of the lenses changes for both cameras, so it is unused if neither uses it.
    fn is_named(&self, unused: &[String]) -> bool {
        let camera = |of| format!("uncertainty.{of}_camera");
        let lens = self.leaf.path.starts_with("uncertainty.") && self.leaf.edits.len() > 1;
        let other = lens.then(|| {
            self.leaf
                .path
                .replace(&camera("wrist"), &camera("external"))
        });
        is_named(unused, &self.names) && other.is_none_or(|o| is_named(unused, &[o]))
    }
}

fn change(d: &mut Value, leaf: &Leaf) {
    for (pointer, value) in &leaf.edits {
        *d.pointer_mut(pointer).expect("a value") = value.clone();
    }
}

/// The built-in cell `of` once for each number of its file, and the paths of the numbers whose change
/// makes the file invalid; the error then has to name them.
fn changed_one_by_one(of: &str, folder: &str) -> (Vec<Changed>, Vec<String>) {
    let mut document = Value::Null;
    load_edited(of, folder, |d| document = d.clone()).expect("a valid cell");
    let mut all = Vec::new();
    leaves(&document, "", "", &mut all);
    // The steps that remove the lens distortion change a result by so little that often only one
    // eye of a pair shows it, so they change for both eyes at once.
    let steps = |leaf: &Leaf| {
        let names = names_of(&leaf.path, &document);
        let field = names
            .last()
            .expect("a name")
            .strip_suffix(".params.distortion.iters");
        field
            .and_then(|f| f.strip_suffix(".right"))
            .map(str::to_owned)
    };
    let (right, mut all): (Vec<_>, Vec<_>) = all.into_iter().partition(|l| steps(l).is_some());
    for leaf in right {
        let left = steps(&leaf).expect("a pair") + ".left.params.distortion.iters";
        let mut leaves = all.iter_mut();
        let both = leaves.find(|l| names_of(&l.path, &document).contains(&left));
        both.expect("the left eye").edits.extend(leaf.edits);
    }
    let (mut cells, mut invalid) = (Vec::new(), Vec::new());
    for (i, leaf) in all.into_iter().enumerate() {
        let list = leaf.path.split('[').next().expect("a path");
        match load_edited(of, &format!("{folder}-{i}"), |d| change(d, &leaf)) {
            Ok(cell) => cells.push(Changed {
                names: names_of(&leaf.path, &document),
                leaf,
                cell,
            }),
            Err(e) if e.contains(list) => invalid.push(leaf.path),
            Err(e) => panic!("{}: {e}", leaf.path),
        }
    }
    (cells, invalid)
}

/// The places of a cell file that [`every_number_of_a_cell_changes_the_run_or_is_named`] does not
/// change, by reason and without the index in a list.
const NOT_CHANGED: [(&str, &[&str]); 7] = [
    (
        "not in the built-in cell; `tool_tip.rs` moves the tool in each direction",
        &["tools", "uncertainty.tools"],
    ),
    (
        "the base of the robot is the world frame",
        &[
            "scene.robots.parent_se3_self.rotation",
            "scene.robots.parent_se3_self.translation",
        ],
    ),
    (
        "a name or a reference to one; `renamed_robot.rs` renames every item",
        &[
            "scene.frames.id",
            "scene.frames.parent",
            "scene.robots.id",
            "scene.robots.parent",
            "scene.rigs.id",
            "scene.rigs.parent",
            "scene.cameras.id",
            "scene.cameras.parent",
            "roles.robot",
            "roles.table",
            "roles.wrist_camera",
            "roles.external_camera",
            "roles.wrist_stereo.left",
            "roles.wrist_stereo.right",
            "roles.external_stereo.left",
            "roles.external_stereo.right",
            "arm_capsules.name",
            "arm_capsules.from_link",
            "arm_capsules.to_link",
        ],
    ),
    (
        "labels, one of which the log repeats, and the file of the robot",
        &[
            "calibration_version",
            "scene.description",
            "scene.robots.manifest",
        ],
    ),
    (
        "only one value is accepted, by the file or by the simulator",
        &[
            "format",
            "scene.version",
            "scene.cameras.params.projection.type",
            "scene.cameras.params.distortion.type",
            "scene.cameras.params.sensor.type",
            "uncertainty.robot",
            "uncertainty.laser_plane",
        ],
    ),
    (
        "not in the built-in cell, and refused in every other",
        &[
            "scene.lasers",
            "scene.lights",
            "scene.ambient",
            "scene.targets",
            "scene.parts",
            "scene.enclosures",
            "scene.robots.reflectance",
            "scene.rigs.layout",
            "scene.cameras.optics",
            "scene.cameras.film",
            "roles.laser",
        ],
    ),
    (
        "names of parameters; it is always in the list of unused fields, and the test of every preset sets it",
        &["uncertainty.assumed_exact"],
    ),
];

/// Every place below `value` that is not a number: a text, an empty value, and a field that the
/// file may have and this one does not. The error for an unknown field lists the known ones.
fn other_places(value: &Value, path: &str, pointer: &str, out: &mut BTreeSet<String>) {
    match value {
        Value::Object(fields) => {
            let e = load_edited(BENCH, "unknown", |d| {
                let object = d.pointer_mut(pointer).expect("an object");
                object["unknown"] = Value::Null;
            });
            let e = e.err().expect("an unknown field is refused");
            // The types of a pose and of a camera model come from another library and give no list.
            let known = e.split_once("expected").map(|(_, known)| known);
            let foreign = path.contains("parent_se3_self") || path.contains("params");
            assert!(known.is_some() || foreign, "{path}: {e}");
            let known = known.unwrap_or_default().split('`').skip(1).step_by(2);
            let dot = if path.is_empty() { "" } else { "." };
            for key in known.filter(|key| !fields.contains_key(*key)) {
                out.insert(format!("{path}{dot}{key}"));
            }
            for (key, item) in fields {
                let pointer = format!("{pointer}/{key}");
                other_places(item, &format!("{path}{dot}{key}"), &pointer, out);
            }
        }
        Value::Array(items) if !items.is_empty() => {
            for (i, item) in items.iter().enumerate() {
                other_places(item, path, &format!("{pointer}/{i}"), out);
            }
        }
        Value::Number(_) => {}
        _ => {
            out.insert(path.to_owned());
        }
    }
}

#[test]
fn every_run_names_the_parameters_that_are_taken_as_exact() {
    let cell = edited("exact", |d| {
        d["uncertainty"]["assumed_exact"] = json!(["wrist_camera.k1"]);
    });
    let field = ["uncertainty.assumed_exact".to_owned()];
    for descriptor in list_scenarios() {
        let cfg = ScenarioConfig::preset(descriptor.id);
        let unused = &cell_notes(&cell, &cfg).unused;
        assert!(is_named(unused, &field), "{}: {unused:?}", cfg.id.slug());
    }
}

/// A new field of the cell file is a number that the tests below change, or it is in the list
/// above, and the list has nothing else.
#[test]
fn every_place_of_a_cell_file_is_changed_or_listed() {
    let mut document = Value::Null;
    edited("places", |d| document = d.clone());
    let mut places = BTreeSet::new();
    other_places(&document, "", "", &mut places);
    let (cells, invalid) = changed_one_by_one(BENCH, "places");
    println!(
        "{} numbers changed, {} not: {invalid:?}",
        cells.len(),
        invalid.len()
    );
    for path in invalid {
        let parts = path
            .split('[')
            .map(|p| p.split_once(']').map_or(p, |(_, rest)| rest));
        places.insert(parts.collect());
    }
    let listed = NOT_CHANGED.iter().flat_map(|(_, places)| *places);
    let listed: BTreeSet<String> = listed.map(|&p| p.to_owned()).collect();
    let new: Vec<_> = places.difference(&listed).collect();
    let gone: Vec<_> = listed.difference(&places).collect();
    assert!(
        new.is_empty() && gone.is_empty(),
        "new: {new:?}, gone: {gone:?}"
    );
}

/// The cell of `cfg` with every number changed that a run of it is said not to use, and with a
/// parameter of the wrist camera taken as exact. `cells` are the ones for this cell.
fn unused_changed(folder: &str, cells: &[Changed], cfg: &ScenarioConfig) -> Cell {
    let unused = &cell_notes(cfg.own_cell().unwrap(), cfg).unused;
    let edit = |d: &mut Value| {
        let exact = d["uncertainty"].get_mut("assumed_exact");
        let mut names = exact.map_or_else(|| json!([]), Value::take);
        names.as_array_mut().unwrap().push(json!("wrist_camera.k1"));
        d["uncertainty"]["assumed_exact"] = names;
        for c in cells.iter().filter(|c| c.is_named(unused)) {
            // Some of them the simulator does not accept at all.
            if scenario_workcell(&c.cell, cfg).is_ok() {
                change(d, &c.leaf);
            }
        }
    };
    load_edited(own(cfg), folder, edit).expect("a valid cell")
}

/// The built-in cells that these scenarios are made for, each once.
fn cells_of<'a>(runs: impl IntoIterator<Item = &'a ScenarioConfig>) -> BTreeSet<&'static str> {
    runs.into_iter().map(own).collect()
}

/// `work` for each item on every core.
fn on_all_cores<T: Sync>(items: &[T], work: impl Fn(&T) + Sync) {
    let next = AtomicUsize::new(0);
    let workers = std::thread::available_parallelism().map_or(1, NonZero::get);
    std::thread::scope(|scope| {
        for _ in 0..workers.min(items.len()) {
            scope.spawn(|| {
                while let Some(item) = items.get(next.fetch_add(1, Ordering::Relaxed)) {
                    work(item);
                }
            });
        }
    });
}

/// Every number of the cell file changes the run, or makes it fail with an error, or is named by
/// [`cell_notes`], and what is named changes nothing. A new field that nobody reads fails this
/// test; [`NOT_CHANGED`] lists the places that it does not try.
///
/// The runs are short. When a small effect shows depends on rounding, and so on the platform. A
/// number that changes nothing in the short run is therefore tried again in the full length of the
/// scenario, and only a number that changes nothing there either fails the test.
fn check_every_number(folder: &str, runs: Vec<(ScenarioConfig, &str)>) {
    let of = cells_of(runs.iter().map(|(cfg, _)| cfg)).into_iter();
    let changed: BTreeMap<_, _> = of
        .map(|of| (of, changed_one_by_one(of, folder).0))
        .collect();
    let found = Mutex::new(Vec::new());
    for (cfg, name) in runs {
        let (cell, cells) = (cfg.own_cell().unwrap(), &changed[own(&cfg)]);
        let unused = &cell_notes(cell, &cfg).unused;
        let before = hash(cell, &cfg);
        let all_unused = unused_changed(&format!("{folder}-unused"), cells, &cfg);
        let wrong = hash(&all_unused, &cfg) != before;
        // One run for each value that is not named, and for the others only to find a wrong one.
        let runs = cells.iter().filter(|c| wrong || !c.is_named(unused));
        let mut full = cfg.clone();
        full.duration_s = ScenarioConfig::preset(cfg.id).duration_s;
        let full_before = OnceLock::new();
        let changes_the_full_run = |cell: &Cell| {
            let before = full_before.get_or_init(|| hash(full.own_cell().unwrap(), &full));
            // As in the short run, an error counts as an effect.
            ScenarioRun::run(cell, &full)
                .map_or(true, |r| r.golden_hashes().expect("hash") != *before)
        };
        on_all_cores(&runs.collect::<Vec<_>>(), |c| {
            let run = ScenarioRun::run(&c.cell, &cfg).map(|r| r.golden_hashes().expect("hash"));
            let problem = match (c.is_named(unused), run) {
                (false, Ok(after)) if after == before => {
                    if changes_the_full_run(&c.cell) {
                        return;
                    }
                    "changes nothing, in the full length either, and is not named"
                }
                (true, Ok(after)) if after != before => "is named and changes the run",
                _ => return,
            };
            let field = c.names.last().expect("a name");
            let title = format!("{name} {:?} {:?}", cfg.fidelity(), cfg.stereo_rig);
            found
                .lock()
                .unwrap()
                .push(format!("{title}: {field} {problem}"));
        });
    }
    let mut found = found.into_inner().unwrap();
    found.sort();
    assert!(found.is_empty(), "\n{}", found.join("\n"));
}

/// The runs that take less than a tenth of a second.
#[test]
fn every_number_of_a_cell_changes_a_quick_run_or_is_named() {
    let quick = |cfg: &ScenarioConfig| {
        let laser = cfg.id == ScenarioId::E5TiltedPlaneLaser;
        laser || cfg.fidelity() == FidelityTier::Analytical
    };
    let mut runs = one_run_of_each_kind();
    runs.retain(|(cfg, _)| quick(cfg));
    assert_eq!(runs.len(), 9);
    check_every_number("quick", runs);
}

#[test]
#[ignore = "runs a scenario for each number of the cell file; use --release and --ignored"]
fn every_number_of_a_cell_changes_the_run_or_is_named() {
    check_every_number("slow", one_run_of_each_kind());
}

/// The other half of the claim, for whole runs: nothing that is named as unused changes a preset.
#[test]
#[ignore = "runs every preset, before a release; use --release and --ignored"]
fn every_preset_is_free_of_the_values_that_it_is_said_not_to_use() {
    let presets: Vec<_> = list_scenarios()
        .into_iter()
        .map(|d| ScenarioConfig::preset(d.id))
        .collect();
    let of = cells_of(&presets).into_iter();
    let changed: BTreeMap<_, _> = of
        .map(|of| (of, changed_one_by_one(of, "preset-leaf").0))
        .collect();
    let differ = Mutex::new(Vec::new());
    on_all_cores(&presets, |cfg| {
        let slug = cfg.id.slug();
        let cell = unused_changed(&format!("preset-{slug}"), &changed[own(cfg)], cfg);
        if hash(&cell, cfg) != hash(cfg.own_cell().unwrap(), cfg) {
            differ.lock().unwrap().push(slug);
        }
    });
    let differ = differ.into_inner().unwrap();
    assert!(differ.is_empty(), "{differ:?}");
}

/// The built-in cell `of` turned by 217 deg: no axis of the bench is near one of the world, and `+X`
/// points the other way. Robot, cameras, table and part turn together, so no run may change.
fn cell_turned_as_a_whole(of: &str) -> Cell {
    home_turned_to(of, 217.0_f64.to_radians())
}

/// The built-in cell `of` moved as a whole. The world frame of a cell is the base of its robot, so the
/// first joint of the robot description carries the way from there.
fn cell_moved_as_a_whole(of: &str) -> Cell {
    let by = [0.37, -0.61, 0.23];
    load_edited_with_robot(of, "moved", |d, robot| {
        for list in ["frames", "rigs", "cameras"] {
            for item in d["scene"][list].as_array_mut().expect("list") {
                if item["parent"] == "world" {
                    for (value, by) in item["parent_se3_self"]["translation"]
                        .as_array_mut()
                        .expect("a position")
                        .iter_mut()
                        .zip(by)
                    {
                        *value = json!(value.as_f64().expect("number") + by);
                    }
                }
            }
        }
        d["floor_z_m"] = json!(d["floor_z_m"].as_f64().expect("number") + by[2]);
        let urdf = std::fs::read_to_string(robot).expect("URDF");
        let (before, joint) = urdf
            .split_once(r#"<joint name="base_link-base_link_inertia""#)
            .expect("the first joint");
        // The frame of `base_link` is turned by 180 deg against the base of the robot.
        let way = format!(r#"xyz="{} {} {}""#, -by[0], -by[1], by[2]);
        let joint = joint.replacen(r#"xyz="0 0 0""#, &way, 1);
        let urdf = format!(r#"{before}<joint name="base_link-base_link_inertia"{joint}"#);
        std::fs::write(robot, urdf).expect("written");
    })
    .expect("a valid cell")
}

/// Every preset, and the overhead view of a laser run with the ceiling pair.
fn every_way_to_run() -> Vec<ScenarioConfig> {
    let ids = list_scenarios().into_iter().map(|d| d.id);
    let mut runs: Vec<_> = ids.map(ScenarioConfig::preset).collect();
    let mut pair = ScenarioConfig::preset(ScenarioId::E5OverheadGuidedLaserLock);
    pair.stereo_rig = StereoRigMode::CeilingStereo;
    runs.push(pair);
    runs
}

/// Largest difference (mm or deg) of the true errors in the first four steps. Later, rounding
/// can change which edge points pass a threshold.
fn difference_at_the_start(a: &ExperimentLog, b: &ExperimentLog) -> f64 {
    let numbers = |log: &ExperimentLog| -> Vec<f64> {
        let errors = log.steps.iter().take(4).map(|s| json!(s.error));
        let fields = errors.flat_map(|e| e.as_object().expect("fields").clone());
        fields.filter_map(|(_, v)| v.as_f64()).collect()
    };
    let (a, b) = (numbers(a), numbers(b));
    assert!(!a.is_empty() && a.len() == b.len());
    let differences = a.iter().zip(&b).map(|(x, y)| (x - y).abs());
    differences.fold(0.0, f64::max)
}

/// Runs every preset in its cell, in the turned one and in the moved one. The verdict and
/// what `differs` finds between two runs have to be the same.
fn check_turned_and_moved(
    seconds: f64,
    differs: impl Fn(&ExperimentLog, &ExperimentLog) -> Option<String> + Sync,
) {
    let runs = every_way_to_run();
    let others = cells_of(&runs).into_iter().map(|of| {
        let other = [
            ("turned", cell_turned_as_a_whole(of)),
            ("moved", cell_moved_as_a_whole(of)),
        ];
        (of, other)
    });
    let others: BTreeMap<_, _> = others.collect();
    let differ = Mutex::new(Vec::new());
    on_all_cores(&runs, |cfg| {
        let mut cfg = cfg.clone();
        cfg.duration_s = cfg.duration_s.min(seconds);
        let here = run(cfg.own_cell().unwrap(), &cfg).expect("runs");
        for (name, cell) in &others[own(&cfg)] {
            let there = run(cell, &cfg).expect("runs");
            let verdict = here.summary.success != there.summary.success;
            let verdict = verdict.then(|| "another verdict".to_owned());
            if let Some(what) = verdict.or_else(|| differs(&here, &there)) {
                let line = format!("{} {:?} {name}: {what}", cfg.id.slug(), cfg.stereo_rig);
                differ.lock().unwrap().push(line);
            }
        }
    });
    let differ = differ.into_inner().unwrap();
    assert!(differ.is_empty(), "\n{}", differ.join("\n"));
}

#[test]
#[ignore = "runs the start of every preset; use --release and --ignored"]
fn no_run_starts_differently_in_a_turned_or_moved_cell() {
    check_turned_and_moved(0.2, |here, there| {
        let by = difference_at_the_start(here, there);
        (by > 1e-4).then(|| format!("{by:.1e}"))
    });
}

/// Turns of the cell by 1e-9 to 0.01 deg change a whole run by rounding alone: the RMS error by
/// up to 0.013 mm and the RMS yaw error by up to 0.23 deg. The limits are near twice that.
///
/// `e6_prior_guided_acquisition_moved` has a limit of its own. Its run has exactly two results,
/// 0.2053 mm with 3.601 deg and 0.1674 mm with 3.432 deg, which are 0.038 mm apart. Turns of a few
/// 1e-9 deg already switch between them, and there is no trend up to 217 deg.
#[test]
#[ignore = "runs every preset, before a release; use --release and --ignored"]
fn no_whole_run_differs_in_a_turned_or_moved_cell() {
    check_turned_and_moved(f64::INFINITY, |here, there| {
        let rms = |log: &ExperimentLog| {
            let s = &log.summary;
            (s.cross_track_rms_mm.expect("an RMS error"), s.yaw_rms_deg)
        };
        let ((mm, yaw), (mm_there, yaw_there)) = (rms(here), rms(there));
        let by_mm = (mm - mm_there).abs();
        let by_deg = match (yaw, yaw_there) {
            (Some(a), Some(b)) => (a - b).abs(),
            (None, None) => 0.0,
            _ => f64::INFINITY,
        };
        let has_two_results = here.scenario_id == ScenarioId::E6PriorGuidedAcquisitionMoved.slug();
        let limit_mm = if has_two_results { 0.05 } else { 0.025 };
        (by_mm > limit_mm || by_deg > 0.5).then(|| format!("{by_mm:.4} mm, {by_deg:.3} deg"))
    });
}

/// The uncertainty of the fixed camera is that of the cell: with another one in the file, the same
/// measurement gets another standard deviation, and the images do not change.
#[test]
fn a_run_with_a_fixed_camera_reports_the_uncertainty_of_its_cell() {
    let cfg = short(ScenarioId::G8StaticMeasure, 0.5);
    let cell = |name: &str, position_mm: f64, rotation_deg: f64| {
        let edit = |d: &mut Value| {
            let camera = &mut d["uncertainty"]["external_camera"];
            camera["position_sigma_mm"] = json!(position_mm);
            camera["rotation_sigma_deg"] = json!(rotation_deg);
        };
        load_edited(own(&cfg), name, edit).expect("a valid cell")
    };
    let measured = |cell: &Cell| {
        let out = run_object_follow_with(cell, &cfg, RunOptions::default()).expect("runs");
        let report = out.report.static_guide.expect("a static camera");
        report.measured.expect("a measurement")
    };
    let of_the_cell = measured(cfg.own_cell().unwrap());
    let same = measured(&cell("sigma-same", 0.3, 0.02));
    assert_eq!(of_the_cell, same);
    let larger = measured(&cell("sigma-larger", 1.2, 0.02));
    let turned = measured(&cell("sigma-turned", 0.3, 0.2));
    for other in [larger, turned] {
        assert_eq!(other.pos_mm, same.pos_mm, "the measurement itself");
        let sigmas = other.sigma_pos_mm.unwrap().into_iter();
        for (other, same) in sigmas.zip(same.sigma_pos_mm.unwrap()) {
            assert!(other > 1.5 * same, "{other} {same}");
        }
        assert!(other.nees_pos_with_calibration < same.nees_pos_with_calibration);
    }
}

/// Without the size of an error of the camera the run measures the same part, says which error it
/// is and states no uncertainty. An `ignored` note is about exactly this cell and this scenario.
#[test]
fn a_run_states_no_uncertainty_that_leaves_out_an_error_of_its_camera() {
    let cfg = short(ScenarioId::G8StaticMeasure, 0.5);
    let note = |cell: &Cell, cfg: &ScenarioConfig| {
        let mut notes = cell_notes(cell, cfg).ignored.into_iter();
        notes.find(|n| n.starts_with("uncertainty.external_camera: "))
    };
    let measured = |cell: &Cell| {
        let out = run_object_follow_with(cell, &cfg, RunOptions::default()).expect("runs");
        let report = out.report.static_guide.expect("a static camera");
        report.measured.expect("a measurement")
    };
    let known = cfg.own_cell().unwrap();
    assert_eq!(note(known, &cfg), None);
    let known = measured(known);
    assert!(known.sigma_pos_mm.is_some() && known.nees_6_with_calibration.is_some());

    let not_exact = |d: &mut Value| {
        let names = d["uncertainty"]["assumed_exact"].as_array_mut().unwrap();
        names.retain(|name| name != "external_camera.k2");
    };
    let lens = |d: &mut Value| {
        for camera in ["wrist_camera", "external_camera"] {
            d["uncertainty"][camera]["principal_sigma_px"] = json!(0.4);
        }
    };
    let cells = [
        (
            load_edited(own(&cfg), "not-exact", not_exact),
            ": external_camera.k2. ",
        ),
        (
            load_edited(own(&cfg), "lens", lens),
            ": external_camera.cx, external_camera.cy. ",
        ),
    ];
    for (cell, names) in cells {
        let cell = cell.expect("a valid cell");
        let text = note(&cell, &cfg).expect("a note");
        assert!(text.contains(names), "{text}");
        let unknown = measured(&cell);
        assert_eq!(unknown.sigma_pos_mm, None);
        assert_eq!(unknown.nees_pos_with_calibration, None);
        assert_eq!(unknown.nees_6_with_calibration, None);
        assert_eq!(unknown.pos_mm, known.pos_mm);
        assert_eq!(unknown.nees_pos_filter_alone, known.nees_pos_filter_alone);
        // The camera guides nothing in the other runs.
        let wrist = ScenarioConfig::preset(ScenarioId::E4EyeInHandContourFollow);
        assert_eq!(note(&cell, &wrist), None);
    }
}
