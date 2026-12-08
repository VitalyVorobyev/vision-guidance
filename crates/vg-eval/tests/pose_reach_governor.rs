//! `LIT-010` field-of-view reference governor on a G1 pose-reach run.

use vg_control::{FovGovernorConfig, GuidanceLawKind};
use vg_eval::{ScenarioConfig, ScenarioId, run_pose_reach};

#[test]
fn fov_governor_runs_cleanly_on_wide_start() {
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
