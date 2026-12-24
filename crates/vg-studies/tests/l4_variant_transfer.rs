use std::path::PathBuf;

use vg_eval::run_scenario;
use vg_studies::{
    L4CorrespondenceManifest, StudySplit, build_g6_run_config_for_l4_scene, evaluate_l4_study,
    format_l4_markdown, l4_catalog,
};

fn workspace_root() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .and_then(|p| p.parent())
        .expect("vg-studies lives under <root>/crates/vg-studies")
        .to_path_buf()
}

#[test]
fn l4_tier_c_variant_transfer_replays_deterministically_and_drives_g6() {
    let root = workspace_root();
    let dataset_dir = root.join("assets/datasets/l4_variant_tier_c");
    let priors_dir = root.join("assets/priors/learned/l4_variant_tier_c");

    let manifest_raw = std::fs::read_to_string(priors_dir.join("manifest.json"))
        .expect("L4 prior manifest must exist");
    let manifest: L4CorrespondenceManifest =
        serde_json::from_str(&manifest_raw).expect("parse L4 manifest");
    assert!(!manifest.dev_layer_sweep.is_empty());
    assert!(manifest.methods.contains_key("pe_core_s16_interm"));
    assert!(manifest.methods.contains_key("pe_core_s16_interm_roi"));
    assert!(manifest.methods.contains_key("pe_core_s16_final"));
    assert!(manifest.methods.contains_key("dinov3_vits16_interm"));
    assert!(manifest.methods.contains_key("dinov3_vits16_interm_roi"));
    assert!(manifest.methods.contains_key("dinov3_vits16_final"));

    let report_a = evaluate_l4_study(&dataset_dir, &priors_dir, Some(StudySplit::Heldout))
        .expect("evaluate heldout L4 split");
    let report_b = evaluate_l4_study(&dataset_dir, &priors_dir, Some(StudySplit::Heldout))
        .expect("repeatability evaluate heldout L4 split");
    assert_eq!(report_a.scene_count, 16);
    assert_eq!(report_a.summaries.len(), 7);
    assert_eq!(
        format_l4_markdown(&report_a),
        format_l4_markdown(&report_b),
        "L4 evaluation must be deterministic"
    );

    // LIT-002 empirical invariant: intermediate PE-Core block improves dramatically over final block.
    let pe_interm = report_a
        .summaries
        .iter()
        .find(|s| s.method == "pe_core_s16_interm")
        .unwrap();
    let pe_final = report_a
        .summaries
        .iter()
        .find(|s| s.method == "pe_core_s16_final")
        .unwrap();
    assert!(
        pe_interm.mean_raw_err_mm.unwrap() < pe_final.mean_raw_err_mm.unwrap() * 0.5,
        "PE-Core intermediate block ({:?} mm) should strongly outperform final block ({:?} mm)",
        pe_interm.mean_raw_err_mm,
        pe_final.mean_raw_err_mm
    );
    let dino_interm = report_a
        .summaries
        .iter()
        .find(|s| s.method == "dinov3_vits16_interm")
        .unwrap();
    let dino_roi = report_a
        .summaries
        .iter()
        .find(|s| s.method == "dinov3_vits16_interm_roi")
        .unwrap();
    assert!(
        dino_roi.mean_raw_err_mm.unwrap() < dino_interm.mean_raw_err_mm.unwrap(),
        "Stage-2 ROI zoom ({:?} mm) should reduce raw error vs Stage-1 ({:?} mm)",
        dino_roi.mean_raw_err_mm,
        dino_interm.mean_raw_err_mm
    );

    let catalog = l4_catalog(&dataset_dir, &priors_dir).expect("l4_catalog");
    assert_eq!(catalog.scenes.len(), 24);

    // Verify closed-loop G6 teach-and-repeat config executes cleanly in simulation.
    let cfg = build_g6_run_config_for_l4_scene(
        &dataset_dir,
        &priors_dir,
        "l4_appearance_shift_02",
        "dinov3_vits16_interm",
    )
    .expect("build G6 config from L4 transferred contour");
    // The run carries the model's own licence and confidence, not a constant or a truth score.
    let vg_eval::ExternalPriorMode::InlinePrior { proposal } = &cfg.external_prior_mode else {
        panic!("expected an inline prior");
    };
    assert_eq!(proposal.license, "DINOv3 License");
    assert!((0.9..1.0).contains(&proposal.confidence));
    let log = run_scenario(&cfg).expect("execute G6 closed-loop run");
    assert!(!log.steps.is_empty());
    assert!(
        log.summary.tracking_coverage_pct.unwrap() > 50.0,
        "G6 follow should track transferred contour cleanly, got {:.1}%",
        log.summary.tracking_coverage_pct.unwrap()
    );
}
