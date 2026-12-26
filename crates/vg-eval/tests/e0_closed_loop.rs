use vg_core::ControllerStatus;
use vg_eval::{ControllerMode, ScenarioConfig, ScenarioId, compare_logs, run_scenario};

#[test]
fn e0_runs_are_bit_deterministic_for_identical_seed() {
    let cfg = ScenarioConfig::preset(ScenarioId::E0LineFollowDisturbance);
    let a = run_scenario(&cfg).unwrap();
    let b = run_scenario(&cfg).unwrap();

    assert_eq!(a.steps.len(), b.steps.len());
    for (sa, sb) in a.steps.iter().zip(&b.steps) {
        assert_eq!(sa.q.len(), sb.q.len());
        for (qa, qb) in sa.q.iter().zip(&sb.q) {
            assert_eq!(qa.to_bits(), qb.to_bits());
        }
        assert_eq!(
            sa.error.cross_track_mm.unwrap().to_bits(),
            sb.error.cross_track_mm.unwrap().to_bits()
        );
        assert_eq!(sa.command.status, sb.command.status);
    }
}

#[test]
fn e0_pbvs_and_ibvs_converge_below_half_mm_and_half_deg() {
    let pbvs_log = run_scenario(&ScenarioConfig::preset(ScenarioId::E0PbvsConverge)).unwrap();
    let pbvs_last = pbvs_log.steps.last().unwrap();
    assert!(
        pbvs_log.summary.success,
        "PBVS failed: {:?}",
        pbvs_log.summary.failure_reasons
    );
    assert!(
        pbvs_last.error.pose_pos_mm.unwrap() < 0.5,
        "PBVS final pos err {} mm",
        pbvs_last.error.pose_pos_mm.unwrap()
    );
    assert!(
        pbvs_last.error.pose_rot_deg.unwrap() < 0.5,
        "PBVS final rot err {} deg",
        pbvs_last.error.pose_rot_deg.unwrap()
    );

    let ibvs_log = run_scenario(&ScenarioConfig::preset(ScenarioId::E0IbvsConverge)).unwrap();
    let ibvs_last = ibvs_log.steps.last().unwrap();
    assert!(
        ibvs_log.summary.success,
        "IBVS failed: {:?}",
        ibvs_log.summary.failure_reasons
    );
    assert!(
        ibvs_last.error.pose_pos_mm.unwrap() < 0.5,
        "IBVS final pos err {} mm",
        ibvs_last.error.pose_pos_mm.unwrap()
    );
    assert!(
        ibvs_last.error.pose_rot_deg.unwrap() < 0.5,
        "IBVS final rot err {} deg",
        ibvs_last.error.pose_rot_deg.unwrap()
    );
}

#[test]
fn e0_closed_loop_beats_open_loop_under_step_disturbance() {
    let closed_cfg = ScenarioConfig::preset(ScenarioId::E0LineFollowDisturbance);
    let mut open_cfg = closed_cfg.clone();
    open_cfg.planar_mut().unwrap().controller = ControllerMode::OpenLoopBaseline;

    let closed_log = run_scenario(&closed_cfg).unwrap();
    let open_log = run_scenario(&open_cfg).unwrap();
    let cmp = compare_logs(&open_log, &closed_log);

    assert!(
        closed_log.summary.success,
        "closed-loop failed: {:?}",
        closed_log.summary.failure_reasons
    );
    assert!(
        cmp.cross_track_improvement_factor.unwrap() > 3.3,
        "expected >70% RMS reduction (>3.3x), got {:.2}x (open={:.3}mm, closed={:.3}mm)",
        cmp.cross_track_improvement_factor.unwrap(),
        open_log.summary.cross_track_rms_mm.unwrap(),
        closed_log.summary.cross_track_rms_mm.unwrap()
    );
}

#[test]
fn e0_delayed_observation_shifts_transient_without_diverging() {
    let mut zero_delay = ScenarioConfig::preset(ScenarioId::E0LineFollowDisturbance);
    zero_delay.timing.delay_s = 0.0;

    let mut delayed = zero_delay.clone();
    delayed.timing.delay_s = 0.08;

    let log0 = run_scenario(&zero_delay).unwrap();
    let log80 = run_scenario(&delayed).unwrap();

    assert!(log80.summary.mean_latency_ms.unwrap() > 70.0);
    assert!(
        (log80.summary.cross_track_rms_mm.unwrap() - log0.summary.cross_track_rms_mm.unwrap())
            .abs()
            > 0.05,
        "expected measurable transient shift from 80 ms delay"
    );
    assert!(
        log80.summary.cross_track_rms_mm.unwrap() < 2.5,
        "delayed controller diverged: {} mm",
        log80.summary.cross_track_rms_mm.unwrap()
    );
}

#[test]
fn e0_dropout_triggers_hold_and_prolonged_loss_latches_stop() {
    let mut hold_recover = ScenarioConfig::preset(ScenarioId::E0LineFollowDisturbance);
    hold_recover.timing.dropout_windows = vec![(0.5, 0.85)];
    let recover_log = run_scenario(&hold_recover).unwrap();
    assert!(
        recover_log
            .steps
            .iter()
            .any(|s| s.command.status == ControllerStatus::Hold),
        "expected Hold during 0.35s dropout window"
    );
    assert!(
        recover_log
            .steps
            .last()
            .is_some_and(|s| s.command.status.is_following()),
        "expected the robot to follow again after short dropout"
    );

    let stop_log =
        run_scenario(&ScenarioConfig::preset(ScenarioId::E0LostObservationStop)).unwrap();
    assert!(
        stop_log.summary.success,
        "prolonged loss failed: {:?}",
        stop_log.summary.failure_reasons
    );
    let last = stop_log.steps.last().unwrap();
    assert_eq!(last.command.status, ControllerStatus::Stopped);
    assert!(last.command.joint_vel_rad_s.iter().all(|&v| v == 0.0));
}

/// The start pose lies on the line, so a robot that stands still has no error either.
#[test]
fn a_robot_that_stands_still_does_not_pass_as_one_that_lost_the_line() {
    let mut cfg = ScenarioConfig::preset(ScenarioId::E0LostObservationStop);
    cfg.planar_mut().unwrap().contour.nominal_speed_m_s = 0.0001;
    let summary = run_scenario(&cfg).unwrap().summary;
    assert!(!summary.success);
    assert!(summary.failure_reasons[0].starts_with("final_progress_frac"));
}

/// A correct stop does not make up for a tool that was beside its path before the frames were lost.
#[test]
fn a_stop_after_a_wrong_path_fails() {
    let mut cfg = ScenarioConfig::preset(ScenarioId::E0LostObservationStop);
    cfg.calibration_mismatch.eih_dy_mm = 3.0;
    let summary = run_scenario(&cfg).unwrap().summary;
    let [reason] = &summary.failure_reasons[..] else {
        panic!("{:?}", summary.failure_reasons)
    };
    assert!(
        reason.starts_with("cross_track_before_event_mm") && reason.ends_with("> gate 1.600"),
        "{reason}"
    );
}

#[test]
fn e0_calibration_mismatch_produces_measurable_bias() {
    let log = run_scenario(&ScenarioConfig::preset(ScenarioId::E0CalibrationMismatch)).unwrap();
    assert!(log.summary.success);
    let last = log.steps.last().unwrap();
    // 3 mm hand-eye Y offset should manifest as ~3 mm steady-state cross-track bias.
    assert!(
        (last.error.cross_track_mm.unwrap().abs() - 3.0).abs() < 0.75,
        "expected ~3 mm steady-state bias, got {} mm",
        last.error.cross_track_mm.unwrap()
    );
    assert!(
        (last.error.yaw_deg.unwrap().abs() - 1.5).abs() < 0.5,
        "expected ~1.5 deg yaw bias, got {} deg",
        last.error.yaw_deg.unwrap()
    );
}

/// The line starts at −80 mm. A tool that starts 50 mm before it has made no progress until it
/// gets there, and progress is the covered part of the line.
#[test]
fn e0_the_way_to_the_start_of_the_line_is_no_progress() {
    let mut cfg = ScenarioConfig::preset(ScenarioId::E0CalibrationMismatch);
    cfg.planar_mut().unwrap().initial_offset_mm_deg[0] = -130.0;
    let log = run_scenario(&cfg).expect("line run");
    for s in &log.steps {
        let covered = ((s.error.along_track_mm + 80.0) / 160.0).clamp(0.0, 1.0);
        let frac = s.error.progress_frac.unwrap();
        assert!(
            (frac - covered).abs() < 1e-9,
            "{:.2} s: {frac}",
            s.sim_time_s
        );
    }
    let last = log.steps.last().unwrap().error.progress_frac.unwrap();
    assert!((0.5..0.9).contains(&last), "{last}");
}

/// A sweep sets the delay also of a scenario with staged latencies.
#[test]
fn a_sweep_of_a_scenario_with_staged_latency_sets_its_delay() {
    let mut cfg = ScenarioConfig::preset(ScenarioId::E0LineFollowDisturbance);
    cfg.timing.pipeline_latency = ScenarioConfig::preset(ScenarioId::E4ServoLagBurstLoss)
        .timing
        .pipeline_latency;
    let points = vg_eval::run_sweep(&cfg, &[0.0, 120.0]).unwrap();
    let rms = |i: usize| points[i].cross_track_rms_mm.unwrap();
    assert!(rms(1) > rms(0), "{} and {}", rms(0), rms(1));
}

/// A long delay makes the time of the stop unknown, and the points of a sweep say so.
#[test]
fn a_sweep_says_which_stop_was_not_judged() {
    let cfg = ScenarioConfig::preset(ScenarioId::E0LostObservationStop);
    let points = vg_eval::run_sweep(&cfg, &[0.0, 240.0]).unwrap();
    assert!(points[0].success && points[0].stop_not_judged.is_none());
    assert!(points[1].stop_not_judged.is_some());
}
