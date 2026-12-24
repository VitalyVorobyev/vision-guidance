//! One rule for every limit of every gate: a value that was not measured does not pass.

use serde::Serialize;
use serde::de::DeserializeOwned;
use vg_core::{LaserStepExt, StopCause, TaskError};

use crate::metrics::summarize_run;
use crate::object_follow::{ObjectFollowGates, gates, run_object_follow};
use crate::scenarios::{AcceptanceGate, ScenarioConfig, ScenarioId};
use crate::sim_loop::lost_summary;
use crate::static_camera::{StaticGates, StaticGuideReport};

/// For each field of `all` a gate with only this one set. `all` has to set every field.
fn one_by_one<G: Serialize + DeserializeOwned>(all: &G, none: &G) -> Vec<(String, G)> {
    let none = serde_json::to_value(none).unwrap();
    let all = serde_json::to_value(all).unwrap();
    let fields = all.as_object().unwrap().clone();
    fields
        .into_iter()
        .map(|(name, value)| {
            assert!(Some(&value) != none.get(&name), "{name} is not set");
            let mut one = none.clone();
            one[&name] = value;
            (name, serde_json::from_value(one).unwrap())
        })
        .collect()
}

/// Every limit is as wide as it can be, so only the missing value can break it.
fn assert_each_fails<G>(all: &G, none: &G, no_limit: &[&str], failures: impl Fn(&G) -> Vec<String>)
where
    G: Serialize + DeserializeOwned,
{
    let before = failures(none).len();
    for (name, gate) in one_by_one(all, none) {
        let after = failures(&gate);
        if no_limit.contains(&name.as_str()) {
            continue;
        }
        assert!(after.len() > before, "{name}: {after:?}");
    }
}

const WIDE: Option<f64> = Some(1e9);
const LOW: Option<f64> = Some(1e-9);

#[test]
fn no_limit_of_a_run_passes_without_its_value() {
    let mut cfg = ScenarioConfig::preset(ScenarioId::E0LineFollowDisturbance);
    cfg.duration_s = 0.1;
    let mut steps = crate::run_scenario(&cfg).unwrap().steps;
    for step in &mut steps {
        step.error = TaskError::default();
        step.observation = lost_summary();
        step.laser = LaserStepExt::default();
        step.nees = None;
        step.min_joint_margin_rad = None;
        step.joint_limits = None;
    }
    let all = AcceptanceGate {
        max_cross_track_rms_mm: WIDE,
        max_final_pos_mm: WIDE,
        max_yaw_rms_deg: WIDE,
        max_tilt_rms_deg: WIDE,
        max_normal_rms_deg: WIDE,
        max_standoff_rms_mm: WIDE,
        max_final_standoff_mm: WIDE,
        max_height_approach_frac: WIDE,
        expect_stopped: Some(StopCause::ObservationLost),
        view_lost_from_start: true,
        max_cross_track_before_event_mm: WIDE,
        max_yaw_before_event_deg: WIDE,
        min_progress_frac: LOW,
        min_tracking_coverage_pct: LOW,
        min_watchdog_evaluated_frac: LOW,
        expect_calibration_fault: true,
    };
    // `view_lost_from_start` says when the expected stop is due; it limits nothing by itself.
    let no_limit = ["view_lost_from_start"];
    assert_each_fails(&all, &AcceptanceGate::NONE, &no_limit, |gate| {
        summarize_run(&steps, 0.0, gate).failure_reasons
    });
}

#[test]
fn no_limit_of_an_object_follow_run_passes_without_its_value() {
    let mut cfg = ScenarioConfig::preset(ScenarioId::G7ClutterClassical);
    cfg.duration_s = 0.1;
    let report = run_object_follow(&cfg).unwrap().report;
    assert_eq!(report.lock_time_s, None);
    let all = ObjectFollowGates {
        max_follow_rms_mm: WIDE,
        max_follow_rms_deg: WIDE,
        max_follow_p95_mm: WIDE,
        max_follow_p95_deg: WIDE,
        max_est_rms_mm: WIDE,
        max_est_rms_deg: WIDE,
        max_lock_time_s: WIDE,
        max_lost_frame_frac: WIDE,
        max_symmetry_flips: Some(1000),
        max_reacquire_s: WIDE,
        forbid_stop: true,
        max_fov_exit_steps: Some(1000),
        min_coverage_95_pct: LOW,
    };
    // Every run knows whether its controller stopped.
    let no_limit = ["forbid_stop"];
    assert_each_fails(&all, &ObjectFollowGates::default(), &no_limit, |gate| {
        gates::gate_failures(&report, gate)
    });
}

#[test]
fn no_limit_of_a_static_camera_run_passes_without_its_value() {
    let report = StaticGuideReport {
        measured: None,
        final_tool_mm: f64::NAN,
        final_tool_deg: f64::NAN,
        ..StaticGuideReport::default()
    };
    let all = StaticGates {
        max_object_pos_mm: WIDE,
        max_object_rot_deg: WIDE,
        max_final_tool_mm: WIDE,
        max_final_tool_deg: WIDE,
        max_tool_without_joint_error_mm: WIDE,
        max_tool_without_joint_error_deg: WIDE,
        require_hidden_at_end: true,
    };
    assert_each_fails(&all, &StaticGates::default(), &[], |gate| {
        report.gate_failures(gate)
    });
}
