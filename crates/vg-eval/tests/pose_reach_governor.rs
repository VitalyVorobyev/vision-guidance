//! `LIT-010` field-of-view reference governor on a G1 pose-reach run.

use vg_control::{FovGovernorConfig, GuidanceLawKind};
use vg_core::ControllerStatus;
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

/// The law gives a motion in every step, and the governor makes a hold of it: its retreat speed is
/// not a number, and with this margin it acts on every view. That hold ends in a stop like one of
/// the law itself, 0.5 s after it began.
#[test]
fn a_hold_of_the_governor_ends_in_a_stop() {
    for law in GuidanceLawKind::ALL {
        let mut cfg = ScenarioConfig::preset(ScenarioId::G1PoseReachNominal);
        cfg.duration_s = 1.5;
        let pr = cfg.pose_reach.as_mut().unwrap();
        pr.law = law;
        pr.fov_governor = FovGovernorConfig {
            enabled: true,
            margin_px: 1e4,
            retreat_z_gain: f64::NAN,
            ..FovGovernorConfig::default()
        };
        let steps = run_pose_reach(&cfg).unwrap().log.steps;
        let first = |status| {
            let step = steps.iter().find(|s| s.command.status == status);
            step.map(|s| (s.sim_time_s, s.command.reason.clone().unwrap()))
        };
        assert!(first(ControllerStatus::Tracking).is_none(), "{law:?}");
        let (held_s, _) = first(ControllerStatus::Hold).unwrap();
        let (stopped_s, reason) = first(ControllerStatus::Stopped)
            .unwrap_or_else(|| panic!("{law:?}: held from {held_s} s to the end, without a stop"));
        assert!(
            (stopped_s - held_s - 0.5).abs() < 1e-9,
            "{law:?}: {stopped_s} s"
        );
        assert!(reason.contains("non-finite"), "{law:?}: {reason}");
    }
}
