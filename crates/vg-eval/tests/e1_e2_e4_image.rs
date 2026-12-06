use vg_core::{ControllerStatus, FidelityTier};
use vg_eval::{ScenarioConfig, ScenarioId, compare_logs, run_e2_contour_suite, run_scenario};

#[test]
fn e1_external_lsd_line_open_loop_succeeds() {
    let log = run_scenario(&ScenarioConfig::preset(ScenarioId::E1ExternalLineOpenLoop)).unwrap();
    assert_eq!(log.fidelity, FidelityTier::SyntheticImage);
    assert!(
        log.summary.success,
        "E1 failed: {:?}",
        log.summary.failure_reasons
    );
    assert!(log.summary.cross_track_rms_mm < 0.5);
}

#[test]
fn e2_unknown_contour_suite_refines_subpixel_detects_holes_distractors_and_folds() {
    let report = run_e2_contour_suite(202).unwrap();
    assert!(report.success, "E2 suite failed");
    assert_eq!(report.cases.len(), 4);

    let kidney = report
        .cases
        .iter()
        .find(|c| c.case_name == "kidney")
        .unwrap();
    assert!(
        kidney.refined_rms_mm < 0.15,
        "kidney refined RMS {} mm",
        kidney.refined_rms_mm
    );
    assert!(kidney.refined_rms_mm < kidney.staircase_rms_mm);
    assert!(kidney.offset_defect_detected_on_large_offset);

    let hole = report
        .cases
        .iter()
        .find(|c| c.case_name == "plate_with_hole")
        .unwrap();
    assert_eq!(hole.diagnostics.holes_detected, 1);
    assert!(hole.refined_rms_mm < 0.15);

    let dist = report
        .cases
        .iter()
        .find(|c| c.case_name == "plate_with_distractor")
        .unwrap();
    assert_eq!(dist.diagnostics.distractors_ignored, 1);
    assert!(dist.offset_defect_detected_on_large_offset);
    assert!(dist.refined_rms_mm < 0.15);

    let e2_run = run_scenario(&ScenarioConfig::preset(ScenarioId::E2UnknownContourSuite)).unwrap();
    assert!(
        e2_run.summary.success,
        "e2_unknown_contour_suite run failed gate: {:?}",
        e2_run.summary.failure_reasons
    );
}

#[test]
fn e4_eye_in_hand_contour_follow_beats_open_loop_under_disturbance() {
    let e4_closed = run_scenario(&ScenarioConfig::preset(
        ScenarioId::E4EyeInHandContourFollow,
    ))
    .unwrap();
    let e4_open = run_scenario(&ScenarioConfig::preset(ScenarioId::E4OpenLoopBaseline)).unwrap();

    assert_eq!(e4_closed.fidelity, FidelityTier::SyntheticImage);
    assert!(
        e4_open.summary.success,
        "open-loop baseline carries no gate"
    );
    assert!(
        e4_closed.summary.success,
        "E4 closed-loop failed: {:?}",
        e4_closed.summary.failure_reasons
    );
    assert!(
        e4_closed.summary.cross_track_rms_mm < 1.0,
        "E4 cross-track RMS {} mm >= 1.0 mm",
        e4_closed.summary.cross_track_rms_mm
    );
    assert!(
        e4_closed.summary.yaw_rms_deg < 3.5,
        "E4 yaw RMS {} deg >= 3.5 deg",
        e4_closed.summary.yaw_rms_deg
    );

    let cmp = compare_logs(&e4_open, &e4_closed);
    assert!(
        cmp.cross_track_improvement_factor > 2.5,
        "expected E4 closed-loop to substantially beat open-loop under disturbance, got {:.2}x (open={:.3}mm, closed={:.3}mm)",
        cmp.cross_track_improvement_factor,
        e4_open.summary.cross_track_rms_mm,
        e4_closed.summary.cross_track_rms_mm
    );
}

#[test]
fn e4_image_occlusion_triggers_hold_then_latched_stop() {
    let log = run_scenario(&ScenarioConfig::preset(ScenarioId::E4OcclusionHoldStop)).unwrap();
    assert!(
        log.summary.success,
        "E4 occlusion safety failed: {:?}",
        log.summary.failure_reasons
    );
    assert!(
        log.steps
            .iter()
            .any(|s| s.command.status == ControllerStatus::Hold)
    );
    let last = log.steps.last().unwrap();
    assert_eq!(last.command.status, ControllerStatus::Stopped);
    assert!(last.command.joint_vel_rad_s.iter().all(|&v| v == 0.0));
}
