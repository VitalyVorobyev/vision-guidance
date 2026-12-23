use vg_eval::{ScenarioConfig, ScenarioId, run_scenario};

#[test]
fn contour_covariance_is_calibrated_on_nominal_and_small_mismatch() {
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
        nom_log.summary.cross_track_rms_mm.unwrap()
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
}

#[test]
fn glare_covariance_is_well_calibrated_without_overconfidence() {
    let glare_cfg = ScenarioConfig::preset(ScenarioId::E4SpecularGlare);
    let glare_log = run_scenario(&glare_cfg).unwrap();
    let glare_nees = glare_log.summary.nees_mean.expect("NEES populated");
    let glare_cov95 = glare_log
        .summary
        .uncertainty_coverage_95_pct
        .expect("Lat Cov95 populated");
    eprintln!(
        "E4 specular_glare T1: nees={glare_nees:.3} lat_cov95={glare_cov95:.1}% ct_rms={:.3}mm",
        glare_log.summary.cross_track_rms_mm.unwrap()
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
