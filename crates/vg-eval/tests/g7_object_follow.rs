//! G7: closed-loop following of a moving 3D workpiece on Tier B mesh renders.
//!
//! The full presets take a few seconds each in release and minutes in debug, so they run
//! with `--ignored` (the CI job `whole-study` runs ignored tests).

use vg_core::{ControllerStatus, ObjectDetectRefusal};
use vg_eval::object_follow::{ObjectFollowReport, run_object_follow};
use vg_eval::scenarios::{ScenarioConfig, ScenarioId};
use vg_sim::{Motion6Dof, ObjectMotion};

fn run(cfg: &ScenarioConfig) -> (vg_core::ExperimentLog, ObjectFollowReport) {
    let out = run_object_follow(cfg).expect("object-follow run");
    (out.log, out.report)
}

fn print(r: &ObjectFollowReport) {
    eprintln!(
        "{}: lock {:?} s, follow {:.3} mm / {:.3} deg RMS (p95 {:.3} / {:.3}), camera {:.3} mm, estimate {:.3} mm / {:.3} deg, NEES {:?}, frames {:?}, flips {}, reacquire {:?}, coast {:.3} s, FOV exits {}, stopped {}, failures {:?}",
        r.scenario,
        r.lock_time_s,
        r.follow.rms_mm,
        r.follow.rms_deg,
        r.follow.p95_mm,
        r.follow.p95_deg,
        r.follow_camera.rms_mm,
        r.estimate.rms_mm,
        r.estimate.rms_deg,
        r.nees_mean,
        r.frames,
        r.symmetry_flips,
        r.reacquire_s,
        r.max_coast_s,
        r.fov_exit_steps,
        r.stopped,
        r.failure_reasons
    );
}

#[test]
fn short_run_locks_on_and_follows() {
    let mut cfg = ScenarioConfig::preset(ScenarioId::G7DomeConveyorWobble);
    cfg.duration_s = 0.5;
    let (log, r) = run(&cfg);
    assert_eq!(log.steps.len(), 50);
    assert_eq!(r.lock_time_s, Some(0.0), "detected on the first frame");
    let last = log.steps.last().unwrap();
    let op = last.object_pose.as_ref().expect("object-follow record");
    assert!(op.est_pos_err_mm.unwrap() < 1.5, "{op:?}");
    assert!(
        last.error.pose_pos_mm.unwrap() < log.steps[0].error.pose_pos_mm.unwrap(),
        "follow error shrinks"
    );
}

/// A start pose from which about two thirds of the part are in the image: the detector gives no
/// pose, and the robot does not move.
#[test]
fn a_run_does_not_start_on_a_part_partly_outside_the_image() {
    let mut cfg = ScenarioConfig::preset(ScenarioId::G7DomeConveyorWobble);
    cfg.duration_s = 0.3;
    // The reason arrives with its own image, by the time stamp of the camera.
    cfg.timing.delay_s = 0.05;
    cfg.timing.clock_offset_s = 0.004;
    let spec = cfg.object_follow.as_mut().unwrap();
    spec.start_offset_mm_deg = [75.0, 0.0, 0.0, 0.0];
    let (log, r) = run(&cfg);
    assert_eq!(r.lock_time_s, None);
    let q0 = &log.steps[0].q;
    let mut detections = 0;
    for step in &log.steps {
        assert_eq!(&step.q, q0, "at {} s", step.sim_time_s);
        if let Some(d) = step.object_pose.as_ref().and_then(|o| o.detect.as_ref()) {
            detections += 1;
            assert!(!d.candidates.is_empty(), "{d:?}");
            assert_eq!(d.refusal, Some(ObjectDetectRefusal::FitUnclear), "{d:?}");
            assert!(d.in_view_ratio.is_some_and(|share| share < 0.75), "{d:?}");
        }
    }
    assert!(detections > 3, "{detections}");
    // The hold says why it does not start.
    let reason = log.steps.last().unwrap().command.reason.as_deref();
    assert_eq!(
        reason,
        Some(
            "acquiring object: Too little of the part is in the image to be sure of its pose. \
             Bring the whole part into view."
        )
    );
}

/// The snowflake at rest, `beside_mm` beside the image centre, with its short end outside the image.
fn short_end_outside(beside_mm: [f64; 2]) -> ScenarioConfig {
    let mut cfg = ScenarioConfig::preset(ScenarioId::G7SnowflakeTurntableTilt);
    cfg.object_motion = ObjectMotion::Rigid6Dof(Motion6Dof::default());
    let spec = cfg.object_follow.as_mut().unwrap();
    spec.start_offset_mm_deg = [beside_mm[0], beside_mm[1], 0.0, 0.0];
    cfg
}

/// Without the short end in the image the start is refused. The robot moves once, sideways and
/// slowly, takes the next image at rest, and starts with the right pose.
#[test]
fn a_refused_start_looks_again_from_another_place() {
    let mut cfg = short_end_outside([0.0, 48.0]);
    cfg.duration_s = 0.3;
    let (log, r) = run(&cfg);
    assert_eq!(r.lock_time_s, None, "refused without the move");
    let q0 = &log.steps[0].q;
    assert!(log.steps.iter().all(|s| &s.q == q0));

    cfg.duration_s = 3.5;
    cfg.object_follow.as_mut().unwrap().look_again = true;
    let (log, r) = run(&cfg);
    let lock_s = r.lock_time_s.expect("starts after the move");
    let moving: Vec<_> = log
        .steps
        .iter()
        .filter(|s| s.command.status == ControllerStatus::Searching)
        .collect();
    let (first, last) = (moving[0].sim_time_s, moving[moving.len() - 1].sim_time_s);
    assert!(
        (last - first - 0.01 * (moving.len() - 1) as f64).abs() < 1e-6,
        "one move"
    );
    assert!(
        last - first < 5.0 && lock_s > last,
        "{first} {last} {lock_s}"
    );
    let start = log.steps[0].true_world_se3_cam;
    for s in &moving {
        let v = &s.command.tcp_twist_base;
        assert!(v[0].hypot(v[1]).hypot(v[2]) <= 0.05 + 1e-9, "{v:?}");
        assert_eq!(
            s.command.reason.as_deref(),
            Some("looks again from another place")
        );
        let way = s.true_world_se3_cam.translation.vector - start.translation.vector;
        assert!(way.norm() < 0.09 && way.z.abs() < 1e-3, "{way:?}");
        assert!(s.true_world_se3_cam.rotation.angle_to(&start.rotation) < 2e-3);
        // No image of the way is used.
        assert!(s.object_pose.as_ref().unwrap().detect.is_none());
    }
    let locked = log.steps.iter().find(|s| s.sim_time_s >= lock_s).unwrap();
    let op = locked.object_pose.as_ref().unwrap();
    assert!(
        op.est_pos_err_mm.unwrap() < 1.5 && op.est_rot_err_deg.unwrap() < 1.0,
        "{op:?}"
    );
}

/// The filter covariance is judged once per camera frame, on six degrees of freedom, and the
/// summary, the report and the scored estimates agree.
#[test]
fn covariance_consistency_counts_each_frame_once_on_six_degrees_of_freedom() {
    let mut cfg = ScenarioConfig::preset(ScenarioId::G7DomeConveyorWobble);
    cfg.duration_s = 0.8;
    cfg.object_follow.as_mut().unwrap().steady_after_lock_s = 0.2;
    let out = run_object_follow(&cfg).expect("object-follow run");
    let (log, r) = (out.log, out.report);
    let from = r.steady_from_s.unwrap();
    let mut seen = std::collections::HashSet::new();
    let frames: Vec<_> = log
        .steps
        .iter()
        .filter(|s| s.sim_time_s >= from && s.observation.status.is_usable())
        .filter(|s| seen.insert(s.observation.seq))
        .collect();
    let per_frame: Vec<f64> = frames.iter().filter_map(|s| s.nees).collect();
    let n = per_frame.len();
    assert!(n > 10 && n < 25, "{n} frames of a 30 fps camera in 0.6 s");
    let mean = per_frame.iter().sum::<f64>() / n as f64;
    let inside = per_frame.iter().filter(|&&x| x <= 12.592).count();
    let coverage = 100.0 * inside as f64 / n as f64;

    let s = &log.summary;
    assert!((r.nees_mean.unwrap() - mean).abs() < 1e-9, "{r:?}, {mean}");
    assert!((r.coverage_95_pct.unwrap() - coverage).abs() < 1e-9);
    assert_eq!(s.nees_mean, r.nees_mean);
    assert_eq!(s.joint_coverage_95_pct, r.coverage_95_pct);
    assert_eq!(s.uncertainty_frame_count, n);

    assert_eq!(out.estimates.len(), n);
    for (e, frame) in out.estimates.iter().zip(&frames) {
        let inverse = e.filter_covariance.try_inverse().unwrap();
        let nees = e.error.dot(&(inverse * e.error));
        assert!((nees - frame.nees.unwrap()).abs() < 1e-9);
        let logged = frame.object_pose.as_ref().unwrap().est_pos_err_mm.unwrap();
        assert!((e.error.fixed_rows::<3>(0).norm() * 1e3 - logged).abs() < 1e-9);
        assert!(e.constant_covariance.is_none());
        // The robot of this preset is exact.
        assert!(e.camera_error.unwrap().norm() < 1e-12);
    }
}

/// Between two frames the filter only predicts, so what it reports must not become more certain.
/// The NEES is scored at the first step of a frame and does not see the steps after it.
#[test]
fn the_reported_sigma_does_not_shrink_between_two_frames() {
    for delay_s in [0.0, 0.03] {
        let mut cfg = ScenarioConfig::preset(ScenarioId::G7DomeConveyorWobble);
        cfg.duration_s = 0.8;
        cfg.timing.delay_s = delay_s;
        let log = run(&cfg).0;
        let mut predicted = 0;
        for pair in log.steps.windows(2) {
            let sigma = |i: usize| pair[i].object_pose.as_ref()?.est_sigma_mm_deg;
            let (Some(before), Some(after)) = (sigma(0), sigma(1)) else {
                continue;
            };
            if pair[0].observation.seq != pair[1].observation.seq {
                continue;
            }
            predicted += 1;
            for (axis, (a, b)) in before.iter().zip(after).enumerate() {
                assert!(b >= *a, "{} s, axis {axis}: {a} to {b}", pair[1].sim_time_s);
            }
        }
        assert!(predicted > 40, "{predicted} steps without a new frame");
    }
}

/// With an unknown hand-eye error, what is left of the estimate's error after the camera's part
/// is that of the same run without the error. The robot's motion hardly depends on it.
#[test]
fn the_camera_error_is_the_part_of_the_error_that_the_hand_eye_causes() {
    let mut cfg = ScenarioConfig::preset(ScenarioId::G7DomeConveyorWobble);
    cfg.duration_s = 0.8;
    cfg.object_follow.as_mut().unwrap().steady_after_lock_s = 0.2;
    let exact = run_object_follow(&cfg).expect("object-follow run");
    cfg.calibration_mismatch.eih_dx_mm = 3.0;
    cfg.calibration_mismatch.eih_dtilt_deg = [0.1, 0.0];
    let off = run_object_follow(&cfg).expect("object-follow run");
    assert_eq!(off.estimates.len(), exact.estimates.len());
    for (a, b) in off.estimates.iter().zip(&exact.estimates) {
        let camera = a.camera_error.unwrap();
        assert!(camera.fixed_rows::<3>(0).norm() > 2.5e-3);
        assert!((camera.fixed_rows::<3>(3).norm().to_degrees() - 0.1).abs() < 1e-6);
        let rest = a.error - camera - b.error;
        assert!(rest.fixed_rows::<3>(0).norm() < 0.1e-3, "{rest}");
        assert!(rest.fixed_rows::<3>(3).norm() < 1e-3, "{rest}");
    }
}

/// Following has no path to complete and no planar yaw, so neither may look like a result.
#[test]
fn quantities_that_do_not_exist_are_absent() {
    let mut cfg = ScenarioConfig::preset(ScenarioId::G7DomeConveyorWobble);
    cfg.duration_s = 0.2;
    let json = serde_json::to_value(run(&cfg).0).unwrap();
    let error = json["steps"][5]["error"].as_object().unwrap();
    for key in ["yaw_deg", "progress_frac"] {
        assert!(!error.contains_key(key), "{key} = {}", error[key]);
    }
    let summary = json["summary"].as_object().unwrap();
    for key in [
        "yaw_rms_deg",
        "yaw_p95_deg",
        "yaw_max_deg",
        "final_progress_frac",
    ] {
        assert!(!summary.contains_key(key), "{key} = {}", summary[key]);
    }
}

/// The mesh-derived stand-in: occluding contours of the tracker mesh, image drawn from the
/// finer render mesh.
#[test]
fn mesh_derived_housing_locks_on_and_tracks() {
    let mut cfg = ScenarioConfig::preset(ScenarioId::G7HousingTurntable);
    cfg.duration_s = 0.4;
    let (log, r) = run(&cfg);
    assert_eq!(r.lock_time_s, Some(0.0), "detected on the first frame");
    let last = log.steps.last().unwrap();
    let op = last.object_pose.as_ref().expect("object-follow record");
    assert!(op.est_pos_err_mm.unwrap() < 1.0, "{op:?}");
    assert!(op.est_rot_err_deg.unwrap() < 1.0, "{op:?}");
}

#[test]
fn runs_are_deterministic() {
    let mut cfg = ScenarioConfig::preset(ScenarioId::G7SnowflakeTurntableTilt);
    cfg.duration_s = 0.3;
    let strip = |log: vg_core::ExperimentLog| {
        let mut v = serde_json::to_value(log).unwrap();
        for st in v["steps"].as_array_mut().unwrap() {
            st["wall_step_ms"] = 0.0.into();
            st.as_object_mut().unwrap().remove("stage_wall_ms");
        }
        v["summary"]["total_wall_time_ms"] = 0.0.into();
        let summary = v["summary"].as_object_mut().unwrap();
        summary.remove("stage_wall_p50_ms");
        summary.remove("stage_wall_p95_ms");
        v.to_string()
    };
    assert_eq!(strip(run(&cfg).0), strip(run(&cfg).0));
}

#[test]
#[ignore = "release: feedforward ablation"]
fn feedforward_is_what_keeps_the_camera_on_a_moving_object() {
    let on = ScenarioConfig::preset(ScenarioId::G7DomeConveyorWobble);
    let mut off = on.clone();
    off.object_follow.as_mut().unwrap().follow.feedforward = false;
    let (_, r_on) = run(&on);
    let (_, r_off) = run(&off);
    print(&r_on);
    print(&r_off);
    assert!(r_off.follow.rms_mm > 5.0 * r_on.follow.rms_mm);
    assert!(r_off.follow.rms_deg > 5.0 * r_on.follow.rms_deg);
}

/// Every step logs the stages it ran (render + a perception stage + control), each above
/// zero, and their sum never exceeds the step's wall time. Absent stages are `None`.
#[cfg(not(all(target_arch = "wasm32", target_os = "unknown")))]
#[test]
fn stage_timing_is_logged_per_step() {
    let mut cfg = ScenarioConfig::preset(ScenarioId::G7DomeConveyorWobble);
    cfg.duration_s = 0.5;
    let (log, _) = run(&cfg);
    let mut rendered = 0;
    for st in &log.steps {
        let t = st
            .timing
            .stage_wall_ms
            .expect("every step runs the controller");
        assert!(
            t.control.is_some_and(|c| c > 0.0),
            "step {}: {t:?}",
            st.step
        );
        assert!(t.capture.is_none(), "G7 splits its capture hook: {t:?}");
        if let Some(r) = t.render {
            rendered += 1;
            assert!(r > 0.0);
            assert!(
                t.detect.is_some() || t.track.is_some(),
                "a rendered frame is perceived: {t:?}"
            );
        } else {
            assert!(t.detect.is_none() && t.track.is_none(), "{t:?}");
        }
        for v in [t.render, t.understand, t.detect, t.track, t.control]
            .into_iter()
            .flatten()
        {
            assert!(v > 0.0, "{t:?}");
        }
        assert!(
            t.sum_ms() <= st.wall_step_ms + 1e-6,
            "step {}: stages {} ms > step {} ms",
            st.step,
            t.sum_ms(),
            st.wall_step_ms
        );
    }
    assert!(rendered > 0);
    let s = &log.summary;
    let (p50, p95) = (
        s.timing.stage_wall_p50_ms.expect("p50"),
        s.timing.stage_wall_p95_ms.expect("p95"),
    );
    assert!(p50.render.unwrap() <= p95.render.unwrap());
    assert!(p50.control.unwrap() <= p95.control.unwrap());
    assert!(p95.understand.is_none(), "no survey stage in this preset");
}

/// A log written before stage timing existed still parses, with no timing.
#[test]
fn log_without_stage_timing_deserializes() {
    let mut cfg = ScenarioConfig::preset(ScenarioId::G7DomeConveyorWobble);
    cfg.duration_s = 0.1;
    let (log, _) = run(&cfg);
    let mut v = serde_json::to_value(log).unwrap();
    for st in v["steps"].as_array_mut().unwrap() {
        st.as_object_mut().unwrap().remove("stage_wall_ms");
    }
    let summary = v["summary"].as_object_mut().unwrap();
    summary.remove("stage_wall_p50_ms");
    summary.remove("stage_wall_p95_ms");
    let back: vg_core::ExperimentLog = serde_json::from_value(v).unwrap();
    assert!(back.steps.iter().all(|s| s.timing.stage_wall_ms.is_none()));
    assert!(back.summary.timing.stage_wall_p95_ms.is_none());
}
