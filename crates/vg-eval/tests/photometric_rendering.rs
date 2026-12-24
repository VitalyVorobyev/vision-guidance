//! Integration tests for shared `calib-light-physics` photometric rendering (`F24` / `F16`)
//! inside the closed-loop UR5e simulation runner.

use vg_eval::{ScenarioConfig, ScenarioId, run_scenario};

#[test]
fn photometric_metallic_glare_and_cross_polarized_are_deterministic_and_safe() {
    let cfg_unpol = ScenarioConfig::preset(ScenarioId::E4PhotometricMetallicGlare);
    let log_a = run_scenario(&cfg_unpol).expect("run unpolarized scenario");
    let log_b = run_scenario(&cfg_unpol).expect("repeat unpolarized scenario");
    assert_eq!(log_a.steps.len(), log_b.steps.len());
    assert!(log_a.summary.cross_track_rms_mm.unwrap().is_finite());

    let cfg_cross = ScenarioConfig::preset(ScenarioId::E4PhotometricCrossPolarized);
    let log_cross = run_scenario(&cfg_cross).expect("run cross-polarized scenario");
    assert!(
        log_cross.summary.success,
        "cross-polarized gate failures: {:?}",
        log_cross.summary.failure_reasons
    );
    assert!(
        log_cross.summary.tracking_coverage_pct.unwrap() > 90.0,
        "expected >90% tracking coverage under cross-polarization, got {}%",
        log_cross.summary.tracking_coverage_pct.unwrap()
    );
    assert!(
        log_cross.summary.cross_track_rms_mm.unwrap()
            < log_a.summary.cross_track_rms_mm.unwrap() * 0.5,
        "expected cross-polarization to sharply improve RMS ({} vs unpol {})",
        log_cross.summary.cross_track_rms_mm.unwrap(),
        log_a.summary.cross_track_rms_mm.unwrap()
    );
}
