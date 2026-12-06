use vg_core::FidelityTier;
use vg_eval::{
    EmbeddedParityReport, ParityTolerance, ScenarioConfig, ScenarioId, compare_desktop_vs_device,
    run_replay_dataset, run_scenario, write_synthetic_replay_dataset,
};

/// The active viewpoint passes its gate and sees less glare than the fixed view.
///
/// It does **not** reliably track better: over 10 seeds it beat the fixed view on cross-track
/// RMS in 6/10 (flat model) and 1/10 (lit model, ADR 0012) — see
/// `seed_studies::active_view_and_covariance_aware_win_rates`. The single-seed "beats the
/// fixed view" claim this test used to assert was seed luck.
#[test]
fn active_viewpoint_reduces_glare_saturation() {
    let mut fixed_cfg = ScenarioConfig::preset(ScenarioId::E4ActiveGlareAvoidance);
    fixed_cfg.contour.active_view.enabled = false;
    fixed_cfg.gate.max_cross_track_rms_mm = Some(2.5);

    let active_cfg = ScenarioConfig::preset(ScenarioId::E4ActiveGlareAvoidance);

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
        active_q > fixed_q,
        "expected higher glare-free observation quality ({active_q:.3} > {fixed_q:.3})"
    );
}

/// Write a short tier B (synthetic image) run as a PNG replay dataset and replay it.
///
/// The replay manifest is an ingestion format; the frames here come from the tier B
/// rasteriser. No tier R (real) or tier C (physically rendered) data exists.
fn replay_synthetic_dataset(tag: &str) -> vg_core::ExperimentLog {
    let tmp = std::env::temp_dir().join(format!("vg_replay_ingestion_test_{tag}"));
    let _ = std::fs::remove_dir_all(&tmp);
    std::fs::create_dir_all(&tmp).expect("create tempdir");

    let mut src_cfg = ScenarioConfig::preset(ScenarioId::E4EyeInHandContourFollow);
    src_cfg.duration_s = 1.2;
    let manifest_path =
        write_synthetic_replay_dataset(&tmp, &src_cfg, 15).expect("write replay dataset");
    let log = run_replay_dataset(&manifest_path).expect("run replay dataset");
    let _ = std::fs::remove_dir_all(&tmp);
    log
}

/// Ingestion-path test on synthetic data: a PNG replay manifest round-trips through
/// `vg-perception` + `vg-control`, and the log keeps the tier the manifest declares.
#[test]
fn replay_manifest_ingestion_path_works_on_synthetic_frames() {
    let log = replay_synthetic_dataset("ingestion");
    assert_eq!(log.fidelity, FidelityTier::SyntheticImage);
    assert_eq!(log.steps.len(), 15);
    println!(
        "Replay ingestion (synthetic frames): steps={} ct_rms={:.3}mm usable={}",
        log.steps.len(),
        log.summary.cross_track_rms_mm,
        log.steps
            .iter()
            .filter(|st| st.observation.status.is_usable())
            .count()
    );
    assert!(
        log.summary.cross_track_rms_mm <= 0.80,
        "synthetic replay RMS too high: {:.3} mm",
        log.summary.cross_track_rms_mm
    );
}

/// Self-test of the log comparison contract (`compare_desktop_vs_device`).
///
/// Both logs are the same desktop run; the "device" log is a hand-perturbed copy. This
/// checks that the comparison accepts small differences and rejects large ones. It is
/// not evidence of desktop-vs-i.MX95 parity: no device has produced a log.
#[test]
fn parity_comparison_contract_self_test_on_perturbed_copy_of_desktop_log() {
    let desktop_log = replay_synthetic_dataset("parity_self_test");

    // 1) Within-tolerance differences pass.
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
        "expected comparison to pass: {:?}",
        ok_report.failure_reasons
    );

    // 2) Out-of-tolerance observation drift or a status mismatch fails.
    let mut device_bad = desktop_log.clone();
    device_bad.steps[3].observation.observed_lateral_mm = Some(0.95);
    device_bad.steps[4].command.status = vg_core::ControllerStatus::Hold;
    let bad_report =
        compare_desktop_vs_device(&desktop_log, &device_bad, &ParityTolerance::default());
    assert!(!bad_report.passed, "expected comparison to fail");
    assert_eq!(bad_report.mode_mismatches, 1);
}
