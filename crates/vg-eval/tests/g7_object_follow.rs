//! G7: closed-loop following of a moving 3D workpiece on Tier B mesh renders.
//!
//! The full presets take a few seconds each in release and minutes in debug, so they run
//! with `--ignored` (the release `regress` CI job runs ignored tests).

use vg_eval::object_follow::{ObjectFollowReport, run_object_follow};
use vg_eval::scenarios::{ScenarioConfig, ScenarioId};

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

const G7: [ScenarioId; 5] = [
    ScenarioId::G7DomeConveyorWobble,
    ScenarioId::G7SnowflakeTurntableTilt,
    ScenarioId::G7OcclusionReacquire,
    ScenarioId::G7DomeFastMotion,
    ScenarioId::G7HousingTurntable,
];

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
        last.error.pose_pos_mm < log.steps[0].error.pose_pos_mm,
        "follow error shrinks"
    );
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
        }
        v["summary"]["total_wall_time_ms"] = 0.0.into();
        v.to_string()
    };
    assert_eq!(strip(run(&cfg).0), strip(run(&cfg).0));
}

#[test]
#[ignore = "release: full G7 presets"]
fn presets_pass_their_gates() {
    let mut failures = Vec::new();
    for id in G7 {
        let (log, r) = run(&ScenarioConfig::preset(id));
        print(&r);
        if !log.summary.success {
            failures.push((id, log.summary.failure_reasons));
        }
    }
    assert!(failures.is_empty(), "{failures:?}");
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
