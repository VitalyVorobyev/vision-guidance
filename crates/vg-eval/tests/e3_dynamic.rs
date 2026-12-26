use vg_core::{RecoveryEvent, RecoveryEventKind};
use vg_eval::{ScenarioConfig, ScenarioId, run_scenario, summarize_run};

#[test]
fn ekf_reduces_dynamic_tracking_error_and_handles_sinusoidal_motion() {
    let ekf_cfg = ScenarioConfig::preset(ScenarioId::E3DynamicConstantVelocity);
    let mut no_filter_cfg = ekf_cfg.clone();
    no_filter_cfg.planar_mut().unwrap().contour.use_delay_filter = false;

    let with_ekf = run_scenario(&ekf_cfg).unwrap();
    let without_ekf = run_scenario(&no_filter_cfg).unwrap();

    eprintln!(
        "E3 const vel: EKF ct_rms={:.3}mm yaw={:.2}deg | No-EKF ct_rms={:.3}mm yaw={:.2}deg",
        with_ekf.summary.cross_track_rms_mm.unwrap(),
        with_ekf.summary.yaw_rms_deg.unwrap(),
        without_ekf.summary.cross_track_rms_mm.unwrap(),
        without_ekf.summary.yaw_rms_deg.unwrap(),
    );

    assert!(
        with_ekf.summary.success,
        "E3 constant-velocity EKF failed gate: {:?}",
        with_ekf.summary.failure_reasons
    );
    assert!(
        with_ekf.summary.cross_track_rms_mm.unwrap() * 1.4
            <= without_ekf.summary.cross_track_rms_mm.unwrap(),
        "expected EKF ({:.3}) to substantially beat non-EKF ({:.3})",
        with_ekf.summary.cross_track_rms_mm.unwrap(),
        without_ekf.summary.cross_track_rms_mm.unwrap()
    );

    let sin_log = run_scenario(&ScenarioConfig::preset(ScenarioId::E3DynamicSinusoidal)).unwrap();
    eprintln!(
        "E3 sinusoidal: ct_rms={:.3}mm yaw={:.2}deg success={}",
        sin_log.summary.cross_track_rms_mm.unwrap(),
        sin_log.summary.yaw_rms_deg.unwrap(),
        sin_log.summary.success
    );
    assert!(
        sin_log.summary.success,
        "E3 sinusoidal failed gate: {:?}",
        sin_log.summary.failure_reasons
    );
}

#[test]
fn multirate_shapematcher_recovers_after_occlusion_and_rejects_false_proposals() {
    let rec = run_scenario(&ScenarioConfig::preset(
        ScenarioId::E3MultirateOcclusionRecovery,
    ))
    .unwrap();
    let accepted_times: Vec<f64> = rec
        .steps
        .iter()
        .filter(|s| {
            s.recovery_event
                .as_ref()
                .is_some_and(|e| e.kind == RecoveryEventKind::Tier3GlobalProposalAccepted)
        })
        .map(|s| s.sim_time_s)
        .collect();
    let accepted = accepted_times.len();
    eprintln!(
        "E3 recovery: ct_rms={:.3}mm recoveries={} accepted_tier3={} ({:?}) mean_ttr={:?} success={}",
        rec.summary.cross_track_rms_mm.unwrap(),
        rec.summary.recovery_count,
        accepted,
        accepted_times,
        rec.summary.mean_time_to_recovery_s,
        rec.summary.success
    );
    assert!(rec.summary.recovery_count >= 1);
    assert!(accepted >= 1, "expected Tier-3 ShapeMatcher recovery");
    // H16: verified against a live post-occlusion frame (occlusion is [0.85, 1.35] s).
    assert!(
        accepted_times.iter().all(|&t| t > 1.35),
        "Tier-3 proposal cannot be verified against a pre-occlusion frame: {accepted_times:?}"
    );
    // Steady-state tracking after Tier-3 recovery (`t >= 2.2 s`) must return to precision bounds.
    let post_steps: Vec<_> = rec.steps.iter().filter(|s| s.sim_time_s >= 2.2).collect();
    assert!(!post_steps.is_empty());
    let post_ct_rms = (post_steps
        .iter()
        .map(|s| s.error.cross_track_mm.unwrap() * s.error.cross_track_mm.unwrap())
        .sum::<f64>()
        / post_steps.len() as f64)
        .sqrt();
    let post_yaw_rms = (post_steps
        .iter()
        .map(|s| s.error.yaw_deg.unwrap().powi(2))
        .sum::<f64>()
        / post_steps.len() as f64)
        .sqrt();
    eprintln!(
        "E3 post-recovery (t >= 2.2s): ct_rms={post_ct_rms:.3}mm yaw_rms={post_yaw_rms:.2}deg"
    );
    assert!(
        post_ct_rms < 0.6,
        "post-recovery cross-track RMS too high: {post_ct_rms:.3} mm"
    );
    assert!(
        post_yaw_rms < 3.5,
        "post-recovery yaw RMS too high: {post_yaw_rms:.2} deg"
    );
    assert!(
        rec.summary.success,
        "E3 recovery failed gate: {:?}",
        rec.summary.failure_reasons
    );

    let false_rej = run_scenario(&ScenarioConfig::preset(
        ScenarioId::E3FalseProposalRejection,
    ))
    .unwrap();
    let rejected = false_rej
        .steps
        .iter()
        .filter(|s| {
            s.recovery_event
                .as_ref()
                .is_some_and(|e| e.kind == RecoveryEventKind::Tier3GlobalProposalRejected)
        })
        .count();
    eprintln!(
        "E3 false proposal rejection: false_rec={} rejected={} ct_rms={:.3}mm success={}",
        false_rej.summary.false_recovery_count,
        rejected,
        false_rej.summary.cross_track_rms_mm.unwrap(),
        false_rej.summary.success
    );
    assert_eq!(false_rej.summary.false_recovery_count, 0);
    assert!(
        rejected >= 3,
        "expected all 3 adversarial proposals rejected"
    );
    assert!(false_rej.summary.success);

    // The gate must fail if a false proposal were ever accepted: re-score the same run
    // with one synthetic acceptance event injected into the log.
    let mut tampered = false_rej.steps.clone();
    tampered[10].recovery_event = Some(RecoveryEvent {
        kind: RecoveryEventKind::Tier3GlobalProposalAccepted,
        detail: "FALSE_PROPOSAL_ACCEPTED (injected by test)".to_owned(),
    });
    let gate = ScenarioConfig::preset(ScenarioId::E3FalseProposalRejection).gate;
    let rescored = summarize_run(&tampered, 0.0, &gate);
    assert_eq!(rescored.false_recovery_count, 1);
    assert!(!rescored.success, "gate must fail on a false recovery");
    assert!(
        rescored
            .failure_reasons
            .iter()
            .any(|r| r.contains("false_recovery_count"))
    );
}

#[test]
fn clock_sync_error_is_deterministic_and_affects_moving_tracking() {
    let base = ScenarioConfig::preset(ScenarioId::E3DynamicConstantVelocity);
    let log_a = run_scenario(&base).unwrap();
    let log_b = run_scenario(&base).unwrap();
    assert_eq!(log_a.steps.len(), log_b.steps.len());
    assert!(
        (log_a.summary.cross_track_rms_mm.unwrap() - log_b.summary.cross_track_rms_mm.unwrap())
            .abs()
            < 1e-12,
        "zero clock skew must be bit-identical across deterministic runs"
    );

    let mut skewed = base.clone();
    skewed.timing.clock_offset_s = 0.030;
    skewed.timing.clock_drift_ppm = 2500.0;
    let log_skew = run_scenario(&skewed).unwrap();
    let diff = (log_skew.summary.cross_track_rms_mm.unwrap()
        - log_a.summary.cross_track_rms_mm.unwrap())
    .abs();
    eprintln!(
        "F10 clock skew effect on E3 CV: nominal_ct={:.4}mm skewed_ct={:.4}mm (delta={diff:.4}mm)",
        log_a.summary.cross_track_rms_mm.unwrap(),
        log_skew.summary.cross_track_rms_mm.unwrap()
    );
    assert!(
        diff > 1e-3,
        "30 ms clock-sync error on a moving workpiece should measurably affect tracking"
    );
}
