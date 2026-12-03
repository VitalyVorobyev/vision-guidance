use vg_core::FidelityTier;
use vg_eval::{
    EmbeddedParityReport, ParityTolerance, ScenarioConfig, ScenarioId, compare_desktop_vs_device,
    run_replay_dataset, run_scenario, write_synthetic_replay_dataset,
};

#[test]
fn active_viewpoint_reduces_glare_saturation_and_beats_fixed_view_baseline() {
    let mut fixed_cfg = ScenarioConfig::preset(ScenarioId::E5ActiveGlareAvoidance);
    fixed_cfg.contour.active_view.enabled = false;
    fixed_cfg.gate.max_cross_track_rms_mm = Some(2.5);

    let active_cfg = ScenarioConfig::preset(ScenarioId::E5ActiveGlareAvoidance);

    let fixed_log = run_scenario(&fixed_cfg).expect("fixed view baseline");
    let active_log = run_scenario(&active_cfg).expect("active view candidate");

    let mean_quality = |log: &vg_core::ExperimentLog| -> f64 {
        let vals: Vec<f64> = log
            .steps
            .iter()
            .filter(|s| s.observation.seq.is_some())
            .map(|s| s.observation.quality)
            .collect();
        vals.iter().sum::<f64>() / vals.len().max(1) as f64
    };
    let fixed_q = mean_quality(&fixed_log);
    let active_q = mean_quality(&active_log);

    println!(
        "Active glare avoidance: fixed_ct_rms={:.3}mm (quality={:.3}) vs active_ct_rms={:.3}mm (quality={:.3})",
        fixed_log.summary.cross_track_rms_mm,
        fixed_q,
        active_log.summary.cross_track_rms_mm,
        active_q,
    );

    assert!(
        active_log.summary.success,
        "Active viewpoint failed acceptance gate: {:?}",
        active_log.summary.failure_reasons
    );
    assert!(
        active_log.summary.cross_track_rms_mm < fixed_log.summary.cross_track_rms_mm,
        "expected active viewpoint ({:.3}) to beat fixed view ({:.3}) under directional glare",
        active_log.summary.cross_track_rms_mm,
        fixed_log.summary.cross_track_rms_mm
    );
    assert!(
        active_q > fixed_q,
        "expected higher glare-free observation quality ({active_q:.3} > {fixed_q:.3})"
    );
}

#[test]
fn mode_c_replay_dataset_and_embedded_imx95_parity_contract_work_end_to_end() {
    let tmp = std::env::temp_dir().join("vg_pr10_mode_c_replay_test");
    let _ = std::fs::remove_dir_all(&tmp);
    std::fs::create_dir_all(&tmp).expect("create tempdir");

    let mut src_cfg = ScenarioConfig::preset(ScenarioId::E4EyeInHandContourFollow);
    src_cfg.duration_s = 1.2;
    let manifest_path =
        write_synthetic_replay_dataset(&tmp, &src_cfg, FidelityTier::ReplayedReal, 15)
            .expect("write mode c dataset");

    let desktop_log = run_replay_dataset(&manifest_path).expect("run mode c replay");
    assert_eq!(desktop_log.fidelity, FidelityTier::ReplayedReal);
    assert_eq!(desktop_log.steps.len(), 15);
    assert!(
        desktop_log.summary.cross_track_rms_mm <= 0.80,
        "Mode C replay RMS too high: {:.3} mm",
        desktop_log.summary.cross_track_rms_mm
    );

    // 1) Parity passes for tiny within-tolerance embedded quantization jitter.
    let mut device_ok = desktop_log.clone();
    for s in &mut device_ok.steps {
        if let Some(ref mut v) = s.observation.observed_lateral_mm {
            *v += 0.012;
        }
        s.command.tcp_twist_base[0] += 0.001;
    }
    let ok_report: EmbeddedParityReport =
        compare_desktop_vs_device(&desktop_log, &device_ok, &ParityTolerance::default());
    assert!(
        ok_report.passed,
        "expected parity pass: {:?}",
        ok_report.failure_reasons
    );

    // 2) Parity fails loudly on calibration/quantization drift or status mismatch.
    let mut device_bad = desktop_log.clone();
    device_bad.steps[3].observation.observed_lateral_mm = Some(0.95);
    device_bad.steps[4].command.status = vg_core::ControllerStatus::Hold;
    let bad_report =
        compare_desktop_vs_device(&desktop_log, &device_bad, &ParityTolerance::default());
    assert!(!bad_report.passed, "expected parity violation to fail");
    assert_eq!(bad_report.mode_mismatches, 1);

    let _ = std::fs::remove_dir_all(&tmp);
}
