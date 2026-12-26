use nalgebra::Vector2;
use vg_core::{ControllerStatus, FidelityTier, StereoRigMode};
use vg_eval::{ScenarioConfig, ScenarioId, compare_logs, run_e2_contour_suite, run_scenario};
use vg_sim::ObjectMotion;

#[test]
fn e1_external_lsd_line_open_loop_succeeds() {
    let log = run_scenario(&ScenarioConfig::preset(ScenarioId::E1ExternalLineOpenLoop)).unwrap();
    assert_eq!(log.fidelity, FidelityTier::SyntheticImage);
    assert!(
        log.summary.success,
        "E1 failed: {:?}",
        log.summary.failure_reasons
    );
    assert!(log.summary.cross_track_rms_mm.unwrap() < 0.5);
    assert_eq!(
        log.steps.last().unwrap().command.status,
        ControllerStatus::Converged,
        "the run is long enough to reach the end of the path"
    );
    assert_eq!(log.summary.tracking_coverage_pct, None);
}

#[test]
fn e2_unknown_contour_suite_refines_subpixel_detects_holes_distractors_and_folds() {
    let report = run_e2_contour_suite(vg_sim::Cell::built_in(), 202).unwrap();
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
        e4_closed.summary.cross_track_rms_mm.unwrap() < 1.0,
        "E4 cross-track RMS {} mm >= 1.0 mm",
        e4_closed.summary.cross_track_rms_mm.unwrap()
    );
    assert!(
        e4_closed.summary.yaw_rms_deg.unwrap() < 3.5,
        "E4 yaw RMS {} deg >= 3.5 deg",
        e4_closed.summary.yaw_rms_deg.unwrap()
    );

    // The open-loop run never uses the wrist camera, so it cannot claim to have seen the edge.
    let open = &e4_open.summary;
    assert_eq!((open.tracking_coverage_pct, open.lost_steps), (None, None));
    assert_eq!((open.mean_latency_ms, open.p95_latency_ms), (None, None));
    assert!(e4_closed.summary.tracking_coverage_pct.unwrap() > 90.0);

    let cmp = compare_logs(&e4_open, &e4_closed);
    assert!(
        cmp.cross_track_improvement_factor.unwrap() > 2.5,
        "expected E4 closed-loop to substantially beat open-loop under disturbance, got {:.2}x (open={:.3}mm, closed={:.3}mm)",
        cmp.cross_track_improvement_factor.unwrap(),
        e4_open.summary.cross_track_rms_mm.unwrap(),
        e4_closed.summary.cross_track_rms_mm.unwrap()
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

/// The proof of this preset is a stop because the covered camera sees nothing. A stop before
/// that, or for another reason, does not pass.
#[test]
fn e4_image_occlusion_fails_with_a_stop_that_the_cover_did_not_cause() {
    let run = |change: fn(&mut ScenarioConfig)| {
        let mut cfg = ScenarioConfig::preset(ScenarioId::E4OcclusionHoldStop);
        cfg.gate.min_progress_frac = None;
        change(&mut cfg);
        let s = run_scenario(&cfg).unwrap().summary;
        assert!(!s.success);
        s.failure_reasons
            .into_iter()
            .find(|r| r.contains("stopped unexpectedly"))
            .expect("a reason that names the stop")
    };
    let lost = run(|cfg| cfg.render.occlusion_rect_px = Some([0, 0, 4000, 4000]));
    assert!(
        lost.contains("at 0.50 s because of lost observations"),
        "{lost}"
    );
    assert!(lost.contains("at 1.31 to 1.33 s"), "{lost}");
    let clock = run(|cfg| cfg.timing.clock_offset_s = 0.08);
    assert!(clock.contains("because of a clock fault"), "{clock}");
    assert!(clock.contains("because of lost observations"), "{clock}");
}

/// Progress is where the tool truly got to on the true contour, whoever steers it: a run that
/// stands still has none, and one that follows the contour has the share it travelled.
#[test]
fn progress_is_the_true_travel_along_the_contour() {
    for id in [
        ScenarioId::E1ExternalLineOpenLoop,
        ScenarioId::E4OpenLoopBaseline,
        ScenarioId::E4EyeInHandContourFollow,
    ] {
        let mut cfg = ScenarioConfig::preset(id);
        cfg.duration_s = 1.0;
        cfg.planar_mut().unwrap().contour.nominal_speed_m_s = 0.0;
        for seed in 0..4 {
            cfg.seed = seed;
            let still = run_scenario(&cfg)
                .unwrap()
                .summary
                .final_progress_frac
                .unwrap();
            assert!(
                still < 0.01,
                "{id:?} seed {seed}: standing still gives {still}"
            );
        }
    }

    let cfg = ScenarioConfig::preset(ScenarioId::E4OpenLoopBaseline);
    let log = run_scenario(&cfg).unwrap();
    let in_part: Vec<_> = log
        .steps
        .iter()
        .map(|s| {
            (s.true_world_se3_object.inverse() * s.true_world_se3_tcp)
                .translation
                .vector
        })
        .collect();
    let travelled_mm: f64 = in_part
        .windows(2)
        .map(|w| 1000.0 * (w[1].xy() - w[0].xy()).norm())
        .sum();
    let outline = vg_eval::scene_shape_for_config(cfg.planar().unwrap())
        .primary
        .outline_mm(0.1)
        .outer;
    let length_mm: f64 = (0..outline.len())
        .map(|i| {
            let (a, b) = (outline[i], outline[(i + 1) % outline.len()]);
            (b[0] - a[0]).hypot(b[1] - a[1])
        })
        .sum();
    let progress = log.summary.final_progress_frac.unwrap();
    let expected = travelled_mm / length_mm;
    assert!(
        (progress - expected).abs() < 0.03,
        "progress {progress:.3}, but the tool travelled {travelled_mm:.0} of {length_mm:.0} mm"
    );
}

/// The hold-and-stop preset loses an edge that it tracked. A view that is blocked from the start
/// stops the robot as well, but shows nothing about losing an edge.
#[test]
fn a_view_that_is_blocked_from_the_start_does_not_pass_as_a_lost_edge() {
    let mut cfg = ScenarioConfig::preset(ScenarioId::E4OcclusionHoldStop);
    let progress = |cfg: &ScenarioConfig| {
        let s = run_scenario(cfg).unwrap().summary;
        println!(
            "progress {:?}, reasons {:?}",
            s.final_progress_frac, s.failure_reasons
        );
        (s.success, s.failure_reasons)
    };
    assert!(progress(&cfg).0);
    cfg.render_occlusion_window = Some((0.0, 2.5));
    let (success, reasons) = progress(&cfg);
    assert!(!success);
    let [cross_track, yaw, progress] = &reasons[..] else {
        panic!("{reasons:?}")
    };
    assert!(cross_track.starts_with("cross_track_before_event_mm not measured"));
    assert!(yaw.starts_with("yaw_before_event_deg not measured"));
    assert!(progress.starts_with("final_progress_frac"), "{progress}");
}

/// The camera is held level with the table, so the tool leans on a part that is tilted by 5°. One
/// camera does not see it, and the yaw does not show it.
#[test]
fn a_tool_that_leans_on_a_tilted_part_fails() {
    let mut cfg = ScenarioConfig::preset(ScenarioId::E4EyeInHandContourFollow);
    cfg.duration_s = 1.0;
    cfg.gate.min_progress_frac = None;
    let level = run_scenario(&cfg).unwrap().summary;
    assert!(level.success, "{:?}", level.failure_reasons);
    *cfg.part_plane_mut().unwrap().1 = [5.0, 0.0];
    let s = run_scenario(&cfg).unwrap().summary;
    let tilt = s.tilt_rms_deg.unwrap();
    assert!((tilt - 5.0).abs() < 0.5, "{tilt}");
    assert!(
        s.failure_reasons
            .iter()
            .any(|r| r.starts_with("tilt_rms_deg")),
        "{:?}",
        s.failure_reasons
    );
}

/// The explanation of `contour_offset_mm` and of `contour.desired_lateral_offset_mm` states the
/// side: the arm goes clockwise around a closed part, seen from above, and a positive offset lies
/// to the left of the travel, outside the part. Measured on the true tool and the true part, not
/// with the errors of the log, whose sign follows the same setting.
#[test]
fn a_positive_offset_lies_to_the_left_of_the_travel_and_outside_the_part() {
    for (id, rig) in [
        (ScenarioId::E2UnknownContourSuite, StereoRigMode::Mono),
        (
            ScenarioId::E2UnknownContourSuite,
            StereoRigMode::CeilingStereo,
        ),
        (ScenarioId::E4EyeInHandContourFollow, StereoRigMode::Mono),
        (
            ScenarioId::E4EyeInHandContourFollow,
            StereoRigMode::CeilingStereo,
        ),
        (
            ScenarioId::E4EyeInHandContourFollow,
            StereoRigMode::DualStereo,
        ),
        (
            ScenarioId::E6PriorGuidedAcquisitionMoved,
            StereoRigMode::Mono,
        ),
    ] {
        for offset_mm in [3.0_f32, -3.0] {
            let mut cfg = ScenarioConfig::preset(id);
            cfg.stereo_rig = rig;
            cfg.object_motion = ObjectMotion::Static;
            cfg.planar_mut().unwrap().contour_offset_mm = offset_mm;
            cfg.planar_mut().unwrap().contour.desired_lateral_offset_mm = f64::from(offset_mm);
            let log = run_scenario(&cfg).unwrap();
            let part = vg_eval::scene_shape_for_config(cfg.planar().unwrap()).primary;
            let tool_mm: Vec<_> = log
                .steps
                .iter()
                .map(|s| {
                    let tool = s.true_world_se3_object.inverse() * s.true_world_se3_tcp;
                    tool.translation.vector.xy() * 1000.0
                })
                .collect();
            let moves = tool_mm.windows(2).skip(tool_mm.len() / 2);
            let count = moves.len() as f64;
            let (mut left_mm, mut outside_mm, mut around) = (0.0, 0.0, 0.0);
            for step in moves {
                let travel = (step[1] - step[0]).normalize();
                let (edge, distance_mm, _) = part.nearest_boundary_and_tangent_mm(step[0].into());
                left_mm += travel.perp(&(step[0] - Vector2::from(edge))) / count;
                outside_mm += distance_mm / count;
                around += step[0].perp(&step[1]);
            }
            println!(
                "{id:?} {rig:?} {offset_mm:+}: left {left_mm:+.2}, outside {outside_mm:+.2} mm"
            );
            let set_mm = f64::from(offset_mm);
            assert!(
                (left_mm - set_mm).abs() < 1.0,
                "{id:?} {rig:?}: {left_mm} mm"
            );
            assert!(
                (outside_mm - set_mm).abs() < 1.0,
                "{id:?} {rig:?}: {outside_mm} mm"
            );
            assert!(
                around < 0.0,
                "{id:?} {rig:?}: the arm goes counter-clockwise"
            );
        }
    }
}

/// Without images the part has one straight edge along its `+X`, and the arm goes that way. The
/// offset lies to the left there too, which is `+Y` of the part.
#[test]
fn a_positive_offset_lies_to_the_left_of_the_travel_without_images() {
    for offset_mm in [3.0_f32, -3.0] {
        let mut cfg = ScenarioConfig::preset(ScenarioId::E0LineFollowDisturbance);
        cfg.object_motion = ObjectMotion::Static;
        cfg.planar_mut().unwrap().contour_offset_mm = offset_mm;
        cfg.planar_mut().unwrap().contour.desired_lateral_offset_mm = f64::from(offset_mm);
        let log = run_scenario(&cfg).unwrap();
        let at_mm = |step: &vg_core::StepRecord| {
            let tool = step.true_world_se3_object.inverse() * step.true_world_se3_tcp;
            tool.translation.vector.xy() * 1000.0
        };
        let (middle, last) = (
            &log.steps[log.steps.len() / 2],
            &log.steps[log.steps.len() - 1],
        );
        let (from, to) = (at_mm(middle), at_mm(last));
        println!("{offset_mm:+}: from {from:?} to {to:?} mm");
        assert!(to.x > from.x + 5.0, "the arm does not go along +X");
        assert!((to.y - f64::from(offset_mm)).abs() < 0.5, "{} mm", to.y);
    }
}
