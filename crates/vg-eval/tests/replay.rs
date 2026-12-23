use vg_core::FidelityTier;
use vg_eval::scenarios::AcceptanceGate;
use vg_eval::{
    ScenarioConfig, ScenarioId, run_replay_dataset, summarize_run, write_synthetic_replay_dataset,
};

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

/// A replay has no truth for the stand-off and the orientation. The log leaves them out, and a
/// gate on one of them fails instead of passing on an error of zero.
#[test]
fn a_replay_leaves_out_the_errors_it_does_not_measure() {
    let log = replay_synthetic_dataset("unmeasured");
    let json = serde_json::to_value(&log).unwrap();
    for step in json["steps"].as_array().unwrap() {
        for key in ["standoff_mm", "pose_rot_deg", "yaw_deg", "progress_frac"] {
            assert!(step["error"].get(key).is_none(), "{key}: {}", step["error"]);
        }
    }
    assert!(json["summary"].get("standoff_rms_mm").is_none());

    let gate = AcceptanceGate {
        max_standoff_rms_mm: Some(1.0),
        ..AcceptanceGate::NONE
    };
    let summary = summarize_run(&log.steps, 0.0, &gate);
    assert_eq!(
        summary.failure_reasons,
        ["standoff_rms_mm not measured, gate 1.000"]
    );
}
