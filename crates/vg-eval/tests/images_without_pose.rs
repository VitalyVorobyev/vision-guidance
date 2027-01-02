//! An image that no guide can use has to appear in the log, whatever the task is.

use vg_core::RecoveryEventKind;
use vg_eval::{ScenarioConfig, ScenarioId, run_scenario};

/// The clock of the camera is 0.2 s ahead, and the angles of the robot are known for 0.15 s ahead at
/// most. Every image is left out for it, and the run says so once.
fn is_reported_once(id: ScenarioId) {
    let mut cfg = ScenarioConfig::preset(id);
    cfg.duration_s = 0.5;
    cfg.timing.clock_offset_s = 0.2;
    let log = run_scenario(&cfg).unwrap();
    let events = log.steps.iter().filter_map(|s| s.recovery_event.as_ref());
    let left_out: Vec<_> = events
        .filter(|event| event.kind == RecoveryEventKind::ImageWithoutPose)
        .collect();
    assert_eq!(left_out.len(), 1, "{id:?}: {left_out:?}");
    let detail = &left_out[0].detail;
    assert!(detail.contains("limit 150.0 ms"), "{id:?}: {detail}");
}

#[test]
fn in_a_run_to_a_set_point() {
    is_reported_once(ScenarioId::E0PbvsConverge);
}

#[test]
fn in_a_run_along_a_contour() {
    is_reported_once(ScenarioId::E4EyeInHandContourFollow);
}

#[test]
fn in_a_run_to_a_pose_over_a_part() {
    is_reported_once(ScenarioId::G1PoseReachReference);
    is_reported_once(ScenarioId::G1PoseReachNominal);
}

#[test]
fn in_a_run_that_follows_a_part() {
    is_reported_once(ScenarioId::G7DomeConveyorWobble);
    is_reported_once(ScenarioId::G8StaticGuideOccluded);
}
