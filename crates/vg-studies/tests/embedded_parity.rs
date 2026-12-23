//! Desktop-vs-device log comparison contract (`vg_studies::embedded_contract`, ADR 0007).

use vg_eval::{ScenarioConfig, ScenarioId, run_replay_dataset, write_synthetic_replay_dataset};
use vg_studies::{EmbeddedParityReport, ParityTolerance, compare_desktop_vs_device};

/// Write a short tier B (synthetic image) run as a PNG replay dataset and replay it.
///
/// The replay manifest is an ingestion format; the frames here come from the tier B
/// rasteriser, so this tests the ingestion path, not rendered or real images.
fn replay_synthetic_dataset(tag: &str) -> vg_core::ExperimentLog {
    let tmp = std::env::temp_dir().join(format!("vg_replay_ingestion_test_{tag}"));
    let _ = std::fs::remove_dir_all(&tmp);
    std::fs::create_dir_all(&tmp).expect("create tempdir");

    let mut src_cfg = ScenarioConfig::preset(ScenarioId::E4EyeInHandContourFollow);
    src_cfg.duration_s = 1.2;
    let manifest_path =
        write_synthetic_replay_dataset(vg_sim::Cell::built_in(), &tmp, &src_cfg, 15)
            .expect("write replay dataset");
    let log =
        run_replay_dataset(vg_sim::Cell::built_in(), &manifest_path).expect("run replay dataset");
    let _ = std::fs::remove_dir_all(&tmp);
    log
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
