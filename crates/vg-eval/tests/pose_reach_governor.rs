//! `LIT-010` field-of-view reference governor on a G1 pose-reach run.

use vg_control::{FovGovernorConfig, GuidanceLawKind};
use vg_core::ControllerStatus;
use vg_eval::{ScenarioConfig, ScenarioId, run_pose_reach};

#[test]
fn fov_governor_runs_cleanly_on_wide_start() {
    let mut cfg = ScenarioConfig::preset(ScenarioId::G1PoseReachWideStart);
    if let Some(pr) = cfg.pose_reach_mut() {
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
/// so large that the joint velocities are not finite, and with this margin it acts on every view. That hold ends in a stop like one of
/// the law itself, 0.5 s after it began.
#[test]
fn a_hold_of_the_governor_ends_in_a_stop() {
    for law in GuidanceLawKind::ALL {
        let mut cfg = ScenarioConfig::preset(ScenarioId::G1PoseReachNominal);
        cfg.duration_s = 1.5;
        let pr = cfg.pose_reach_mut().unwrap();
        pr.law = law;
        pr.fov_governor = FovGovernorConfig {
            enabled: true,
            margin_px: 1e4,
            retreat_z_gain: f64::MAX,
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

/// One image in 13 shows the part (25 images/s), and the pose filter bridges 0.25 s of each gap. A
/// law behind the filter gets an observation that looks good in every step, but only motion on an
/// image that shows the part takes away time on hold.
#[test]
fn the_pose_filter_does_not_hide_an_intermittent_view() {
    for law in [GuidanceLawKind::Pbvs, GuidanceLawKind::Ibvs] {
        let mut cfg = ScenarioConfig::preset(ScenarioId::G1PoseReachNominal);
        cfg.duration_s = 4.5;
        let gap = |k: u32| (f64::from(k) * 0.52 + 0.02, f64::from(k) * 0.52 + 0.51);
        cfg.timing.dropout_windows = (0..9).map(gap).collect();
        let pr = cfg.pose_reach_mut().unwrap();
        (pr.law, pr.use_estimator) = (law, true);
        let steps = run_pose_reach(&cfg).unwrap().log.steps;
        let stop = steps
            .iter()
            .find(|s| s.command.status == ControllerStatus::Stopped);
        let stop_s = stop.map(|s| s.sim_time_s);
        assert!(stop_s.is_some_and(|t| t < 1.6), "{law:?}: {stop_s:?}");
    }
}
