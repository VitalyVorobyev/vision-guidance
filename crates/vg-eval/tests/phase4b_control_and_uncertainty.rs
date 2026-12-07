use vg_control::{AdaptiveIbvsConfig, BoundMpcConfig, FovGovernorConfig, GuidanceLawKind};
use vg_eval::{ScenarioConfig, ScenarioId, ShapePreset, run_pose_reach, run_scenario};

#[test]
fn t1_glare_covariance_is_well_calibrated_without_overconfidence() {
    let glare_cfg = ScenarioConfig::preset(ScenarioId::E4ActiveGlareAvoidance);
    let glare_log = run_scenario(&glare_cfg).unwrap();
    let glare_nees = glare_log.summary.nees_mean.expect("NEES populated");
    let glare_cov95 = glare_log
        .summary
        .uncertainty_coverage_95_pct
        .expect("Lat Cov95 populated");
    eprintln!(
        "E4 active_glare T1: nees={glare_nees:.3} lat_cov95={glare_cov95:.1}% ct_rms={:.3}mm",
        glare_log.summary.cross_track_rms_mm
    );
    assert!(
        glare_nees <= 1.2,
        "expected calibrated glare NEES <= 1.2, got {glare_nees:.3}"
    );
    assert!(
        glare_cov95 >= 80.0,
        "expected glare Lat Cov95 >= 80%, got {glare_cov95:.1}%"
    );
}

#[test]
fn f10_clock_sync_is_deterministic_and_zero_diff_when_zero() {
    let base = ScenarioConfig::preset(ScenarioId::E3DynamicConstantVelocity);
    let log_a = run_scenario(&base).unwrap();
    let log_b = run_scenario(&base).unwrap();
    assert_eq!(log_a.steps.len(), log_b.steps.len());
    assert!(
        (log_a.summary.cross_track_rms_mm - log_b.summary.cross_track_rms_mm).abs() < 1e-12,
        "zero clock skew must be bit-identical across deterministic runs"
    );

    let mut skewed = base.clone();
    skewed.timing.clock_offset_s = 0.030;
    skewed.timing.clock_drift_ppm = 2500.0;
    let log_skew = run_scenario(&skewed).unwrap();
    let diff = (log_skew.summary.cross_track_rms_mm - log_a.summary.cross_track_rms_mm).abs();
    eprintln!(
        "F10 clock skew effect on E3 CV: nominal_ct={:.4}mm skewed_ct={:.4}mm (delta={diff:.4}mm)",
        log_a.summary.cross_track_rms_mm, log_skew.summary.cross_track_rms_mm
    );
    assert!(
        diff > 1e-3,
        "30 ms clock-sync error on a moving workpiece should measurably affect tracking"
    );
}

#[test]
fn lit008_adaptive_ibvs_converges_under_uncalibrated_hand_eye_mismatch() {
    let mut cfg = ScenarioConfig::preset(ScenarioId::G1PoseReachCalibMismatch);
    cfg.calibration_mismatch.eih_dx_mm = 4.0;
    cfg.calibration_mismatch.eih_dy_mm = -3.0;
    cfg.calibration_mismatch.eih_dz_mm = 5.0;
    cfg.calibration_mismatch.eih_dyaw_deg = 65.0;
    let ibvs_gain = cfg.ibvs.gain;
    let ibvs_damp = cfg.ibvs.interaction_damping;
    if let Some(pr) = cfg.pose_reach.as_mut() {
        pr.law = GuidanceLawKind::Ibvs;
        pr.adaptive_ibvs = AdaptiveIbvsConfig {
            enabled: true,
            gain: ibvs_gain,
            interaction_damping: ibvs_damp,
            ..AdaptiveIbvsConfig::default()
        };
    }
    let out = run_pose_reach(&cfg).unwrap();
    let m = &out.report.metrics;
    eprintln!(
        "LIT-008 AdaptiveIBVS G1 65-deg mismatch: success={} pos={:.3}mm rot={:.3}deg",
        m.success, m.final_pos_err_mm, m.final_rot_err_deg
    );
    assert!(m.success, "Adaptive IBVS failed: {:?}", m.failure_reasons);
}

#[test]
fn lit009_bound_mpc_improves_corner_tracking_and_passes_gate() {
    let mut nom = ScenarioConfig::preset(ScenarioId::E4EyeInHandContourFollow);
    nom.object_motion = vg_sim::ObjectMotion::Static;
    nom.contour.nominal_speed_m_s = 0.065;
    let mut mpc = nom.clone();
    mpc.contour.bound_mpc = BoundMpcConfig {
        enabled: true,
        ..BoundMpcConfig::default()
    };

    let nom_log = run_scenario(&nom).unwrap();
    let mpc_log = run_scenario(&mpc).unwrap();
    eprintln!(
        "LIT-009 BoundMPC HighSpeed-Kidney: nom_ct={:.3}mm yaw={:.2}deg vs mpc_ct={:.3}mm yaw={:.2}deg",
        nom_log.summary.cross_track_rms_mm,
        nom_log.summary.yaw_rms_deg,
        mpc_log.summary.cross_track_rms_mm,
        mpc_log.summary.yaw_rms_deg,
    );
    assert!(
        mpc_log.summary.success,
        "BoundMPC E4 failed: {:?}",
        mpc_log.summary.failure_reasons
    );
    assert!(
        mpc_log.summary.cross_track_rms_mm < nom_log.summary.cross_track_rms_mm,
        "BoundMPC should reduce high-speed Kidney CT RMS ({:.3} vs {:.3})",
        mpc_log.summary.cross_track_rms_mm,
        nom_log.summary.cross_track_rms_mm
    );
    assert!(
        mpc_log.summary.yaw_rms_deg < nom_log.summary.yaw_rms_deg,
        "BoundMPC should reduce high-speed Kidney yaw RMS ({:.2} vs {:.2})",
        mpc_log.summary.yaw_rms_deg,
        nom_log.summary.yaw_rms_deg
    );

    let mut bracket_nom = ScenarioConfig::preset(ScenarioId::E4EyeInHandContourFollow);
    bracket_nom.shape_preset = ShapePreset::BracketL;
    let mut bracket_mpc = bracket_nom.clone();
    bracket_mpc.contour.bound_mpc = BoundMpcConfig {
        enabled: true,
        ..BoundMpcConfig::default()
    };
    let b_nom = run_scenario(&bracket_nom).unwrap();
    let b_mpc = run_scenario(&bracket_mpc).unwrap();
    eprintln!(
        "LIT-009 BoundMPC BracketL: nom_yaw={:.2}deg vs mpc_yaw={:.2}deg",
        b_nom.summary.yaw_rms_deg, b_mpc.summary.yaw_rms_deg,
    );
    assert!(
        b_mpc.summary.yaw_rms_deg < 0.75 * b_nom.summary.yaw_rms_deg,
        "BoundMPC should cut BracketL sharp-corner yaw RMS ({:.2} vs {:.2})",
        b_mpc.summary.yaw_rms_deg,
        b_nom.summary.yaw_rms_deg
    );
}

#[test]
fn lit010_fov_governor_runs_cleanly_on_wide_start() {
    let mut cfg = ScenarioConfig::preset(ScenarioId::G1PoseReachWideStart);
    if let Some(pr) = cfg.pose_reach.as_mut() {
        pr.law = GuidanceLawKind::Pbvs;
        pr.fov_governor = FovGovernorConfig {
            enabled: true,
            ..FovGovernorConfig::default()
        };
    }
    let out = run_pose_reach(&cfg).unwrap();
    let m = &out.report.metrics;
    eprintln!(
        "LIT-010 FOV governor G1 wide start: success={} fov_exits={} pos={:.3}mm",
        m.success, m.fov_exit_steps, m.final_pos_err_mm
    );
    assert!(
        m.success,
        "FOV-governed PBVS failed: {:?}",
        m.failure_reasons
    );
}
