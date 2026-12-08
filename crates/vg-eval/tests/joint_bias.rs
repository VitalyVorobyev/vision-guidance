use vg_eval::{ScenarioConfig, ScenarioId, run_scenario};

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
