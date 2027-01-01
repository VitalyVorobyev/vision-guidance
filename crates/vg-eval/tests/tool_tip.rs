//! Contour runs that bring the tip of the cell's tool to the edge. The expected numbers are worked
//! out by hand from the pose of the tool.

use nalgebra::{Point3, Rotation3, Vector3};
use serde_json::json;
use vg_core::{ControllerStatus, ExperimentLog, StereoRigMode};
use vg_eval::golden::{RunHashes, ScenarioRun};
use vg_eval::{RunOptions, ScenarioConfig, ScenarioId, run_scenario_with};
use vg_sim::Cell;

mod tool_cell;
use tool_cell::{load, with_tool, with_turned_tool};

/// Follows a given path along a straight edge.
const LINE: ScenarioId = ScenarioId::E1ExternalLineOpenLoop;
const CONTOUR: ScenarioId = ScenarioId::E4EyeInHandContourFollow;

/// The preset for `cell` with a seed of its own. A tool is judged by the seed of the preset, so no
/// test looks at that run.
fn preset_in(cell: &Cell, id: ScenarioId) -> ScenarioConfig {
    let mut cfg = vg_eval::preset_in(cell, id);
    cfg.seed = 1;
    cfg
}

fn run(cell: &Cell, cfg: &ScenarioConfig) -> ExperimentLog {
    run_scenario_with(cell, cfg, RunOptions::default()).expect("runs")
}

fn hashes(cell: &Cell, cfg: &ScenarioConfig) -> RunHashes {
    let run = ScenarioRun::run(cell, cfg).expect("runs");
    run.golden_hashes().expect("hashes")
}

fn mean(values: impl Iterator<Item = f64>) -> f64 {
    let values: Vec<f64> = values.collect();
    values.iter().sum::<f64>() / values.len() as f64
}

/// Mean cross-track error and height error (mm), yaw error and lean (deg) of a run.
fn errors(log: &ExperimentLog) -> [f64; 4] {
    let steps = || log.steps.iter();
    [
        mean(steps().map(|s| s.error.cross_track_mm.expect("a contour run"))),
        mean(steps().map(|s| s.error.standoff_mm.expect("a contour run"))),
        mean(steps().map(|s| s.error.yaw_deg.expect("a contour run"))),
        mean(steps().map(|s| s.error.tilt_deg().expect("a contour run"))),
    ]
}

/// The true tool moves the score by exactly its own error, and nothing else in the run. The tool
/// points down, `+X` is the direction of travel and so `+Y` the right-hand side of it, where the
/// cross-track error is negative.
#[test]
fn the_score_is_that_of_the_true_tip() {
    let cell = with_tool("tip-error", 0.0, 0.385);
    let cfg = preset_in(&cell, LINE);
    let motion = hashes(&cell, &cfg).motion;
    let exact = errors(&run(&cell, &cfg));
    let lean = 385.0 * 1.0_f64.to_radians().sin();
    let drop = 385.0 * (1.0 - 1.0_f64.to_radians().cos());
    for (error, change) in [
        ([1.0, 0.0, 0.0, 0.0, 0.0, 0.0], [0.0, 0.0, 0.0, 0.0]),
        ([-1.0, 0.0, 0.0, 0.0, 0.0, 0.0], [0.0, 0.0, 0.0, 0.0]),
        ([0.0, 1.0, 0.0, 0.0, 0.0, 0.0], [-1.0, 0.0, 0.0, 0.0]),
        ([0.0, -1.0, 0.0, 0.0, 0.0, 0.0], [1.0, 0.0, 0.0, 0.0]),
        ([0.0, 0.0, 1.0, 0.0, 0.0, 0.0], [0.0, -1.0, 0.0, 0.0]),
        ([0.0, 0.0, -1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0]),
        ([0.0, 0.0, 0.0, 0.0, 0.0, 1.0], [0.0, 0.0, -1.0, 0.0]),
        ([0.0, 0.0, 0.0, 0.0, 0.0, -1.0], [0.0, 0.0, 1.0, 0.0]),
        ([0.0, 0.0, 0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 0.0, 1.0]),
        ([0.0, 0.0, 0.0, 0.0, -1.0, 0.0], [0.0, 0.0, 0.0, 1.0]),
        // A tool that is mounted with a tilt of 1 deg about the X of the tool link.
        ([0.0, -lean, -drop, 1.0, 0.0, 0.0], [lean, drop, 0.0, 1.0]),
    ] {
        let mut wrong = cfg.clone();
        wrong.planar_mut().unwrap().tool_error_mm_deg = Some(error);
        assert_eq!(hashes(&cell, &wrong).motion, motion, "{error:?}");
        let found = errors(&run(&cell, &wrong));
        for (i, within) in [0.05, 0.05, 0.02, 0.02].into_iter().enumerate() {
            let off = found[i] - exact[i] - change[i];
            assert!(off.abs() < within, "{error:?}: {found:?} after {exact:?}");
        }
    }
}

/// The program and its images do not know the true tool in a run that measures the edge either.
#[test]
fn a_wrong_tool_does_not_change_the_motion_of_a_closed_loop() {
    let cell = with_tool("tip-blind", 0.0, 0.385);
    for (id, duration_s) in [(ScenarioId::E0LineFollowDisturbance, 3.0), (CONTOUR, 0.6)] {
        let mut cfg = preset_in(&cell, id);
        cfg.duration_s = duration_s;
        let exact = hashes(&cell, &cfg);
        cfg.planar_mut().unwrap().tool_error_mm_deg = Some([3.0, -2.0, 1.0, 1.0, -2.0, 3.0]);
        let wrong = hashes(&cell, &cfg);
        assert_eq!(wrong.motion, exact.motion, "{}", id.slug());
        assert_ne!(wrong.rest, exact.rest, "{}", id.slug());
    }
}

/// The tool goes where the wrist camera is not: beside it, and with the camera turned.
#[test]
fn the_tip_follows_the_edge_wherever_the_camera_is() {
    let mounted = |name: &str, beside_m: f64, turn_deg: f64| {
        load(name, |d| {
            let half = 0.5 * turn_deg.to_radians();
            let cameras = d["scene"]["cameras"].as_array_mut().expect("cameras");
            let wrist = cameras.iter_mut().find(|c| c["id"] == "cam_eih");
            let mount = &mut wrist.expect("a wrist camera")["parent_se3_self"];
            mount["translation"][1] = json!(-beside_m);
            mount["rotation"] = json!([0.0, 0.0, half.sin(), half.cos()]);
            d["tools"] = json!([{
                "id": "torch",
                "parent_se3_self": {"rotation": [0.0, 0.0, 0.0, 1.0], "translation": [0.0, 0.0, 0.385]},
            }]);
            d["uncertainty"]["tools"] = json!({"torch": null});
        })
    };
    let ids = [ScenarioId::E0LineFollowDisturbance, LINE];
    let on_axis = mounted("tip-axis", 0.0, 0.0);
    let reference = ids.map(|id| errors(&run(&on_axis, &preset_in(&on_axis, id))));
    for cell in [
        mounted("tip-beside", 0.059, 0.0),
        mounted("tip-turned", 0.0, 90.0),
    ] {
        for (id, reference) in ids.into_iter().zip(reference) {
            let log = run(&cell, &preset_in(&cell, id));
            assert!(log.summary.success, "{:?}", log.summary.failure_reasons);
            for (found, expected) in errors(&log).into_iter().zip(reference) {
                let off = (found - expected).abs();
                assert!(off < 0.03, "{}: {found} not {expected}", id.slug());
            }
        }
        // Without its tool the same cell has no point that belongs to the edge.
        let bare = load("tip-bare", |d| {
            d["scene"] = serde_json::to_value(&cell.spec().scene).expect("written");
        });
        let started = run_scenario_with(&bare, &preset_in(&bare, LINE), RunOptions::default());
        let error = started.expect_err("no tool").to_string();
        assert!(error.contains("the wrist camera is"), "{error}");
    }
}

/// All ways to measure the edge take the point nearest to the tip. With the point nearest to the
/// camera each of these runs exceeds the limits of its preset.
#[test]
fn every_tracker_measures_the_edge_under_the_tip() {
    let beside = |name: &str, frames: &str, id: &str, offset_m: [f64; 2]| {
        load(name, |d| {
            let frames = d["scene"][frames].as_array_mut().expect("frames");
            let camera = frames.iter_mut().find(|f| f["id"] == id);
            let mount = &mut camera.expect("on the wrist")["parent_se3_self"];
            mount["translation"][0] = json!(offset_m[0]);
            mount["translation"][1] = json!(offset_m[1]);
            d["tools"] = json!([{
                "id": "torch",
                "parent_se3_self": {"rotation": [0.0, 0.0, 0.0, 1.0], "translation": [0.0, 0.0, 0.385]},
            }]);
            d["uncertainty"]["tools"] = json!({"torch": null});
        })
    };
    let camera = beside("near-camera", "cameras", "cam_eih", [0.0, -0.059]);
    let pair = beside("near-pair", "rigs", "rig_eih", [-0.040, 0.0]);
    for (what, cell, id, rig) in [
        (
            "one camera",
            &camera,
            ScenarioId::E6PriorGuidedAcquisitionScaled,
            StereoRigMode::Mono,
        ),
        (
            "a proposal of the overhead camera",
            &camera,
            ScenarioId::E3MultirateOcclusionRecovery,
            StereoRigMode::Mono,
        ),
        ("the pair", &pair, CONTOUR, StereoRigMode::WristStereo),
    ] {
        let mut cfg = preset_in(cell, id);
        cfg.stereo_rig = rig;
        let summary = run(cell, &cfg).summary;
        assert!(summary.success, "{what}: {:?}", summary.failure_reasons);
    }
}

/// The robot program does not know that the wrist camera is not where the calibration says. So the
/// run starts with the tip at the edge and with the camera beside its place, in both runners. An
/// error of the tool itself puts the true tip beside the edge.
#[test]
fn a_run_starts_with_the_stated_tip_at_the_edge() {
    let cell = with_tool("tip-start", 0.0, 0.385);
    let start = |cfg: &ScenarioConfig| {
        let log = run(&cell, cfg);
        let first = &log.steps[0];
        let mount = first.true_world_se3_tcp.inverse() * first.true_world_se3_cam;
        let link_se3_cam = cell.assumed_calibration().expect("calibrated");
        let link_se3_cam = link_se3_cam.wrist_camera().unwrap().parent_se3_camera;
        let off = link_se3_cam.inverse() * mount;
        let errors = [
            first.error.cross_track_mm.expect("a contour run"),
            first.error.standoff_mm.expect("a contour run"),
            first.error.yaw_deg.expect("a contour run"),
            first.error.tilt_deg().expect("a contour run"),
        ];
        (
            errors,
            1e3 * off.translation.vector.norm(),
            off.rotation.angle().to_degrees(),
        )
    };
    for id in [ScenarioId::E0CalibrationMismatch, CONTOUR] {
        let mut cfg = preset_in(&cell, id);
        cfg.duration_s = 0.1;
        cfg.calibration_mismatch.eih_dy_mm = 3.0;
        cfg.calibration_mismatch.eih_dyaw_deg = 1.5;
        let (errors, camera_mm, camera_deg) = start(&cfg);
        assert!((camera_mm - 3.0).abs() < 1e-6, "{camera_mm}");
        assert!((camera_deg - 1.5).abs() < 1e-6, "{camera_deg}");
        // The path of the image run is measured, that of the other one is given.
        for (error, within) in errors.into_iter().zip([0.1, 0.01, 0.5, 0.01]) {
            assert!(error.abs() < within, "{}: {errors:?}", id.slug());
        }
        cfg.planar_mut().unwrap().tool_error_mm_deg = Some([0.0, 2.0, 0.0, 0.0, 0.0, 0.0]);
        let (wrong, ..) = start(&cfg);
        let moved = wrong[0] - errors[0];
        assert!((moved + 2.0).abs() < 0.05, "{}: {moved}", id.slug());
    }
}

/// A tool turned about its own axis turns the arm and stays on the edge.
#[test]
fn a_turned_tool_turns_the_arm() {
    let half = std::f64::consts::FRAC_1_SQRT_2;
    let straight = with_tool("tip-straight", 0.0, 0.385);
    let turned = with_turned_tool("tip-quarter", [0.0, 0.0, 0.385], [0.0, 0.0, half, half]);
    let logs = [&straight, &turned].map(|cell| run(cell, &preset_in(cell, LINE)));
    let [a, b] = [&logs[0], &logs[1]].map(errors);
    for (a, b) in a.into_iter().zip(b) {
        assert!((a - b).abs() < 1e-3, "{a} and {b}");
    }
    let [a, b] = [&logs[0], &logs[1]].map(|log| log.steps[100].true_world_se3_tcp);
    let quarter = Rotation3::from_axis_angle(&Vector3::z_axis(), std::f64::consts::FRAC_PI_2);
    let off = (a.rotation.inverse() * b.rotation * quarter).angle();
    assert!(off < 1e-3, "{off}");
}

/// The gap is that of the scenario, and a tip that is lower than the program thinks touches the
/// part.
#[test]
fn a_tip_that_touches_the_part_fails_the_run() {
    let cell = with_tool("tip-touch", 0.0, 0.385);
    let mut cfg = preset_in(&cell, LINE);
    let touched = |cfg: &ScenarioConfig| {
        let summary = run(&cell, cfg).summary;
        let texts = &summary.failure_reasons;
        texts.iter().any(|t| t.contains("touches the part")) && !summary.success
    };
    for (gap_mm, down_mm, expected) in [(5.0, 4.9, false), (5.0, 5.1, true), (8.0, 5.1, false)] {
        cfg.planar_mut().unwrap().tool_gap_mm = Some(gap_mm);
        cfg.planar_mut().unwrap().tool_error_mm_deg = Some([0.0, 0.0, down_mm, 0.0, 0.0, 0.0]);
        assert_eq!(touched(&cfg), expected, "{down_mm} of {gap_mm} mm");
    }
}

/// Tip of the tool of [`far_tool`], from the tool link.
const FAR_TIP_M: [f64; 3] = [0.150, -0.050, 0.360];

/// The built-in cell with a tool whose tip is far beside the tool link, and the camera with it.
fn far_tool(name: &str) -> Cell {
    load(name, |d| {
        let cameras = d["scene"]["cameras"].as_array_mut().expect("cameras");
        let wrist = cameras.iter_mut().find(|c| c["id"] == "cam_eih");
        wrist.expect("a wrist camera")["parent_se3_self"] = json!({
            "rotation": [0.0, 0.0, 0.0, 1.0],
            "translation": [0.100, -0.050, 0.040],
        });
        d["tools"] = json!([{
            "id": "torch",
            "parent_se3_self": {"rotation": [0.0, 0.0, 0.0, 1.0], "translation": FAR_TIP_M},
        }]);
        d["uncertainty"]["tools"] = json!({"torch": null});
    })
}

/// After the loss of the edge the arm turns while it brakes, so the tip goes further than the tool
/// link. This stop is short enough at the link and too long at the tip.
#[test]
fn the_way_after_a_stop_is_that_of_the_true_tip() {
    let cell = far_tool("tip-stop");
    let mut cfg = preset_in(&cell, ScenarioId::E0LostObservationStop);
    cfg.seed = 131;
    let lost_s = cfg.stop_events().expect("a stop").expect("judged")[0].lost_s;
    let way_mm = |log: &ExperimentLog, point_m: [f64; 3]| {
        let places: Vec<_> = log
            .steps
            .iter()
            .filter(|s| s.sim_time_s >= lost_s - 1e-9)
            .map(|s| s.true_world_se3_tcp * Point3::from(point_m))
            .collect();
        let way: f64 = places.windows(2).map(|w| (w[1] - w[0]).norm()).sum();
        1e3 * way
    };
    let log = run(&cell, &cfg);
    let found = log.summary.stop_travel_mm.expect("a stop");
    let (at_link, at_tip) = (way_mm(&log, [0.0; 3]), way_mm(&log, FAR_TIP_M));
    assert!(at_tip > at_link + 0.3, "{at_tip} and {at_link}");
    assert!((found - at_tip).abs() < 1e-9, "{found} and not {at_tip}");
    let reasons = &log.summary.failure_reasons;
    assert!(
        matches!(&reasons[..], [only] if only.starts_with("stop_travel_mm")),
        "{reasons:?}"
    );
    // The robot does not know that its tool is shorter, but the way that counts is that of the
    // true tool.
    cfg.planar_mut().unwrap().tool_error_mm_deg = Some([0.0, 0.0, -300.0, 0.0, 0.0, 0.0]);
    let log = run(&cell, &cfg);
    let found = log.summary.stop_travel_mm.expect("a stop");
    let short = way_mm(&log, [0.150, -0.050, 0.060]);
    assert!((found - short).abs() < 1e-9, "{found} and not {short}");
    assert!((short - at_tip).abs() > 0.1, "{short} and {at_tip}");
}

/// The limit of the way after a stop follows from the speed before the loss. On a curve the tool
/// link is three times as fast as the tip here, and its speed would allow twice the way.
#[test]
fn the_limit_of_the_way_after_a_stop_follows_from_the_speed_of_the_tip() {
    let cell = far_tool("tip-speed");
    let cfg = preset_in(&cell, ScenarioId::E4OcclusionHoldStop);
    let event = cfg.stop_events().expect("a stop").expect("judged")[0];
    let travel = event.travel.expect("a commanded speed");
    let log = run(&cell, &cfg);
    let limit_mm = |point_m: [f64; 3]| {
        let before: Vec<_> = log
            .steps
            .iter()
            .filter(|s| s.sim_time_s < event.lost_s - 1e-9)
            .map(|s| (s.sim_time_s, s.true_world_se3_tcp * Point3::from(point_m)))
            .collect();
        let last = &before[before.len() - 6..];
        let speeds = last
            .windows(2)
            .map(|w| (w[1].1 - w[0].1).norm() / (w[1].0 - w[0].0));
        travel.max_mm(speeds.fold(0.0, f64::max))
    };
    let (at_link, at_tip) = (limit_mm([0.0; 3]), limit_mm(FAR_TIP_M));
    assert!(at_link > at_tip + 0.5, "{at_link} and {at_tip}");
    let way = log.summary.stop_travel_mm.expect("a stop");
    let expected = format!("stop_travel_mm {way:.3} > gate {at_tip:.3}");
    let reasons = &log.summary.failure_reasons;
    assert!(
        reasons.contains(&expected),
        "{reasons:?} without {expected}"
    );
}

/// The uncertainty of the tool is one more constant error at the tip. If it is not known, no
/// number stands for it.
#[test]
fn the_sigma_at_the_tip_has_the_tool_in_it() {
    let id = ScenarioId::E0LineFollowDisturbance;
    let of_tool = |name: &str, sigma: serde_json::Value| {
        let with = with_tool(name, 0.0, 0.385);
        let cell = load(name, |d| {
            d["tools"] = serde_json::to_value(&with.spec().tools).expect("written");
            d["uncertainty"]["tools"] = json!({ "torch": sigma });
        });
        run(&cell, &preset_in(&cell, id))
    };
    let known = json!({"position_sigma_mm": 3.0, "rotation_sigma_deg": 2.0});
    let (known, unknown) = (
        of_tool("tip-sigma", known),
        of_tool("tip-no-sigma", json!(null)),
    );
    let (a, b) = (
        &known.steps[100].observation,
        &unknown.steps[100].observation,
    );
    let (mm, deg) = (a.sigma_lat_mm.unwrap(), a.sigma_yaw_deg.unwrap());
    let at_tip = (a.tip_sigma_lat_mm.unwrap(), a.tip_sigma_yaw_deg.unwrap());
    assert!((at_tip.0.powi(2) - mm.powi(2) - 9.0).abs() < 1e-9);
    assert!((at_tip.1.powi(2) - deg.powi(2) - 4.0).abs() < 1e-9);
    assert_eq!((b.sigma_lat_mm, b.sigma_yaw_deg), (Some(mm), Some(deg)));
    assert_eq!((b.tip_sigma_lat_mm, b.tip_sigma_yaw_deg), (None, None));
    // It is not in the check of the camera against the truth.
    assert_eq!(known.summary.nees_mean, unknown.summary.nees_mean);
    let coverage = |log: &ExperimentLog| log.summary.uncertainty_coverage_95_pct;
    assert_eq!(coverage(&known), coverage(&unknown));
}

/// The tilt is that of the true tip against its travel. Seen along the travel, `+Y` of the tip
/// points right and `+Z` down: with a pitch the upper end leans back, and with a roll to the right.
/// How the camera or the arm is turned does not matter.
#[test]
fn the_tilt_is_that_of_the_true_tip_along_its_travel() {
    let camera_turned = |name: &str, deg: f64| {
        load(name, |d| {
            let half = 0.5 * deg.to_radians();
            let cameras = d["scene"]["cameras"].as_array_mut().expect("cameras");
            let wrist = cameras.iter_mut().find(|c| c["id"] == "cam_eih");
            let mount = &mut wrist.expect("a wrist camera")["parent_se3_self"];
            mount["rotation"] = json!([0.0, 0.0, half.sin(), half.cos()]);
            d["tools"] = json!([{
                "id": "torch",
                "parent_se3_self": {"rotation": [0.0, 0.0, 0.0, 1.0], "translation": [0.0, 0.0, 0.385]},
            }]);
            d["uncertainty"]["tools"] = json!({"torch": null});
        })
    };
    let half_turn = [0.0, 0.0, 1.0, 0.0];
    for (what, cell) in [
        ("straight", with_tool("tilt-straight", 0.0, 0.385)),
        (
            "camera turned by 120 deg",
            camera_turned("tilt-camera", 120.0),
        ),
        (
            "camera turned by 180 deg",
            camera_turned("tilt-half", 180.0),
        ),
        (
            "tool turned by 180 deg",
            with_turned_tool("tilt-tool", [0.0, 0.0, 0.385], half_turn),
        ),
    ] {
        for id in [LINE, ScenarioId::E0LineFollowDisturbance, CONTOUR] {
            let mut cfg = preset_in(&cell, id);
            cfg.duration_s = cfg.duration_s.min(0.5);
            cfg.planar_mut().unwrap().tool_error_mm_deg = Some([0.0, 0.0, 0.0, 0.0, 4.0, 0.0]);
            let pitched = run(&cell, &cfg).summary;
            cfg.planar_mut().unwrap().tool_error_mm_deg = Some([0.0, 0.0, 0.0, 3.0, 0.0, 0.0]);
            let rolled = run(&cell, &cfg).summary;
            for (summary, along, across) in [(pitched, -4.0, 0.0), (rolled, 0.0, -3.0)] {
                let found = [
                    summary.final_tilt_along_deg,
                    summary.final_tilt_across_deg,
                    summary.tilt_rms_deg,
                ];
                let found = found.map(|deg| deg.expect("a contour run"));
                let expected = [along, across, f64::hypot(along, across)];
                // On a curve the measured direction is off by some degrees, and the two parts are
                // off by the sine of that.
                let within = if id == CONTOUR { 0.4 } else { 0.1 };
                let close = found
                    .iter()
                    .zip(expected)
                    .all(|(f, e)| (f - e).abs() < within);
                assert!(close, "{what}, {}: {found:?} not {expected:?}", id.slug());
            }
        }
    }
}

/// The limit of the tilt judges the tip. Without a tool a log has none of the fields of a tip.
#[test]
fn a_tip_that_leans_fails_the_limit_of_the_tilt() {
    let cell = with_tool("tip-lean", 0.0, 0.385);
    let mut cfg = preset_in(&cell, LINE);
    assert!(run(&cell, &cfg).summary.success);
    cfg.planar_mut().unwrap().tool_error_mm_deg = Some([0.0, 0.0, 0.0, 3.0, 4.0, 0.0]);
    let summary = run(&cell, &cfg).summary;
    // cos(3 deg) cos(4 deg) = cos(4.999 deg)
    assert!((summary.tilt_rms_deg.unwrap() - 4.999).abs() < 0.02);
    assert!((summary.tilt_max_deg.unwrap() - 4.999).abs() < 0.02);
    let reasons = summary.failure_reasons;
    assert!(
        matches!(&reasons[..], [only] if only.starts_with("tilt_rms_deg")),
        "{reasons:?}"
    );
    let plain = run(Cell::built_in(), &ScenarioConfig::preset(LINE));
    let plain = serde_json::to_string(&plain).expect("written");
    assert!(!plain.contains("\"tip_sigma"));
}

/// A run that loses the edge says that it was looking in the right place.
#[test]
fn a_stop_says_where_the_edge_was_expected() {
    let cell = with_tool("tip-lost", 0.0, 0.385);
    let mut cfg = preset_in(&cell, CONTOUR);
    cfg.duration_s = 1.6;
    cfg.render_occlusion_window = Some((0.3, 1.6));
    let log = run(&cell, &cfg);
    let last = log.steps.last().expect("steps");
    assert_eq!(last.command.status, ControllerStatus::Stopped);
    let why = last.command.reason.as_deref().expect("a reason");
    assert!(why.contains("without usable observation"), "{why}");
    // The point under the tip is at the centre of the image.
    assert!(why.contains("expected at (160, 120) px, inside"), "{why}");
}
