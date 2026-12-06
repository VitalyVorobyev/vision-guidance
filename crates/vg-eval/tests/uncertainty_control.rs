use vg_control::UncertaintyPolicy;
use vg_eval::{ScenarioConfig, ScenarioId, run_scenario};

#[test]
fn covariance_aware_ablation_passes_on_glare_and_calibrates_nees() {
    // 1. Nominal run covariance calibration check (analytical + synthetic image)
    let nom_cfg = ScenarioConfig::preset(ScenarioId::E4EyeInHandContourFollow);
    let nom_log = run_scenario(&nom_cfg).unwrap();
    let nees = nom_log.summary.nees_mean.expect("NEES populated");
    let cov95 = nom_log
        .summary
        .uncertainty_coverage_95_pct
        .expect("95% coverage populated");
    eprintln!(
        "E4 nominal: frames={} nees={nees:.3} lat_cov95={cov95:.1}% yaw_cov95={:.1}% joint_cov95={:.1}% ct_rms={:.3}mm",
        nom_log.summary.uncertainty_frame_count,
        nom_log.summary.yaw_coverage_95_pct.unwrap_or(0.0),
        nom_log.summary.joint_coverage_95_pct.unwrap_or(0.0),
        nom_log.summary.cross_track_rms_mm
    );
    assert!(nom_log.summary.uncertainty_frame_count > 0);
    assert!(nom_log.summary.uncertainty_coverage_95_ci_pct.is_some());
    assert!(nom_log.summary.yaw_coverage_95_pct.is_some());
    assert!(nom_log.summary.joint_coverage_95_pct.is_some());
    assert!(
        (0.01..=3.5).contains(&nees),
        "unexpected NEES={nees:.3} outside [0.01, 3.5]"
    );
    assert!(cov95 >= 80.0, "expected >= 80% coverage, got {cov95:.1}%");

    // 1b. Calibrated hand-eye uncertainty run (0.25 mm shift)
    let mut cal_cfg = ScenarioConfig::preset(ScenarioId::E4EyeInHandContourFollow);
    cal_cfg.calibration_mismatch.eih_dy_mm = 0.25;
    cal_cfg.calibration_mismatch.eih_dyaw_deg = 0.15;
    let cal_log = run_scenario(&cal_cfg).unwrap();
    let cal_nees = cal_log.summary.nees_mean.expect("NEES populated");
    eprintln!(
        "E4 calibrated mismatch: nees={cal_nees:.3} cov95={:.1}%",
        cal_log.summary.uncertainty_coverage_95_pct.unwrap_or(0.0)
    );
    assert!(
        (0.05..=2.5).contains(&cal_nees),
        "mismatch NEES={cal_nees:.3} should be well-calibrated in [0.05, 2.5]"
    );

    // 2. Heavy boundary glare + low contrast ablation: Nominal vs Heuristic vs CovarianceAware
    //    (un-confounded: identical `reject_glare_stations` setting across all policies, H13)
    let mut cfg_nom = ScenarioConfig::preset(ScenarioId::E4UncertaintyAblation);
    cfg_nom.contour.uncertainty_policy = UncertaintyPolicy::Nominal;
    let glare_nom = run_scenario(&cfg_nom).unwrap();

    let mut cfg_heur = ScenarioConfig::preset(ScenarioId::E4UncertaintyAblation);
    cfg_heur.contour.uncertainty_policy = UncertaintyPolicy::HeuristicConfidenceGate;
    let glare_heur = run_scenario(&cfg_heur).unwrap();

    let cfg_cov = ScenarioConfig::preset(ScenarioId::E4UncertaintyAblation);
    assert_eq!(cfg_nom.reject_glare_stations, cfg_cov.reject_glare_stations);
    let glare_cov = run_scenario(&cfg_cov).unwrap();

    eprintln!(
        "Glare ablation: Nominal ct={:.3}/{:.3}mm jerk={:.1} prog={:.3} hold={:.3} | Heur ct={:.3}/{:.3}mm jerk={:.1} prog={:.3} hold={:.3} | CovAware ct={:.3}/{:.3}mm jerk={:.1} prog={:.3} hold={:.3}",
        glare_nom.summary.cross_track_rms_mm,
        glare_nom.summary.cross_track_max_mm,
        glare_nom.summary.control_jerk_rms_rad_s3,
        glare_nom.summary.final_progress_frac,
        glare_nom.summary.hold_fraction,
        glare_heur.summary.cross_track_rms_mm,
        glare_heur.summary.cross_track_max_mm,
        glare_heur.summary.control_jerk_rms_rad_s3,
        glare_heur.summary.final_progress_frac,
        glare_heur.summary.hold_fraction,
        glare_cov.summary.cross_track_rms_mm,
        glare_cov.summary.cross_track_max_mm,
        glare_cov.summary.control_jerk_rms_rad_s3,
        glare_cov.summary.final_progress_frac,
        glare_cov.summary.hold_fraction,
    );

    assert!(
        glare_cov.summary.success,
        "CovarianceAware must pass gate: {:?}",
        glare_cov.summary.failure_reasons
    );
    // No accuracy claim: over 10 seeds CovarianceAware beat Nominal on cross-track RMS in 5/10
    // (flat model, mean margin -0.010 mm) and 6/10 (lit model) — see
    // `seed_studies::active_view_and_covariance_aware_win_rates`. The single-seed "beats
    // Nominal" assertion this test used to make was seed luck.
    assert!(
        glare_cov.summary.control_jerk_rms_rad_s3
            <= glare_nom.summary.control_jerk_rms_rad_s3 * 1.15,
        "CovarianceAware jerk={:.1} exceeded 1.15x Nominal jerk={:.1}",
        glare_cov.summary.control_jerk_rms_rad_s3,
        glare_nom.summary.control_jerk_rms_rad_s3
    );
    assert!(glare_heur.summary.total_steps > 0);
}
