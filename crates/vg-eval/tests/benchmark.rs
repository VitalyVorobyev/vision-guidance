use vg_eval::{BenchmarkTier, ScenarioConfig, ScenarioId, run_benchmark_suite, run_scenario};

#[test]
fn hidden_joint_bias_produces_uncompensated_offset() {
    let mut cfg = ScenarioConfig::preset(ScenarioId::E4EyeInHandContourFollow);
    cfg.duration_s = 1.5;
    cfg.actuator.joint_bias_rad = vec![0.015, 0.0, 0.0, 0.0, 0.0, 0.0];
    let biased = run_scenario(&cfg).unwrap();

    let mut clean_cfg = cfg.clone();
    clean_cfg.actuator.joint_bias_rad = Vec::new();
    let clean = run_scenario(&clean_cfg).unwrap();

    assert!(biased.summary.cross_track_rms_mm > clean.summary.cross_track_rms_mm + 2.0);
}

#[test]
#[ignore = "regression set: run in release by the CI `regress` job (`cargo test --release -- --ignored`)"]
fn benchmark_suite_runs_across_all_tiers_deterministically() {
    let r1 = run_benchmark_suite(BenchmarkTier::All, 2, 500).unwrap();
    let r2 = run_benchmark_suite(BenchmarkTier::All, 2, 500).unwrap();
    assert_eq!(r1.entries.len(), 4);
    for (a, b) in r1.entries.iter().zip(&r2.entries) {
        assert_eq!(a.scenario_id, b.scenario_id);
        assert_eq!(
            a.mean_cross_track_rms_mm.to_bits(),
            b.mean_cross_track_rms_mm.to_bits()
        );
        assert!(a.mean_jerk_rms_rad_s3.is_finite());
    }
}
