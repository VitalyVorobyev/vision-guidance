use std::path::PathBuf;

use vg_studies::{L3ProposalManifest, evaluate_l3_sequence, format_l3_markdown};

fn workspace_root() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .and_then(|p| p.parent())
        .expect("vg-studies lives under <root>/crates/vg-studies")
        .to_path_buf()
}

#[test]
fn l3_sequence_replay_is_deterministic_and_handles_occlusion_and_glare() {
    let root = workspace_root();
    let ds = root.join("assets/datasets/l3_occlusion_seq");
    let priors = root.join("assets/priors/learned/l3_occlusion_seq");

    let seq_raw = std::fs::read_to_string(ds.join("sequence.json")).expect("sequence.json");
    assert!(!seq_raw.contains("true_table_se3_object"));
    assert!(!seq_raw.contains("occluded"));

    let prop_raw = std::fs::read_to_string(priors.join("dinov3_vits16_l8_seq.json"))
        .expect("frozen DINOv3 seq proposal");
    let manifest: L3ProposalManifest = serde_json::from_str(&prop_raw).expect("parse L3 proposals");
    assert_eq!(manifest.frames.len(), 24);
    assert_eq!(manifest.layer_index, Some(8));

    let rep_a = evaluate_l3_sequence(&ds, Some(&priors)).expect("eval L3 seq");
    let rep_b = evaluate_l3_sequence(&ds, Some(&priors)).expect("repeat eval L3 seq");
    assert_eq!(rep_a.total_frames, 24);
    assert_eq!(rep_a.occluded_frames, 5);
    assert_eq!(rep_a.glare_frames, 3);
    for (a, b) in rep_a.summaries.iter().zip(&rep_b.summaries) {
        assert_eq!(a.method, b.method);
        assert_eq!(a.visible_tracked, b.visible_tracked);
        assert_eq!(a.mean_err_mm, b.mean_err_mm);
        assert_eq!(a.p95_err_mm, b.p95_err_mm);
        assert_eq!(a.occlusion_true_reject_pct, b.occlusion_true_reject_pct);
        assert_eq!(a.reacquire_frames, b.reacquire_frames);
    }
    assert!(format_l3_markdown(&rep_a).contains("l3_occlusion_seq"));

    let classical = rep_a
        .summaries
        .iter()
        .find(|s| s.method == "classical_template_seq")
        .unwrap();
    let dino = rep_a
        .summaries
        .iter()
        .find(|s| s.method == "dinov3_vits16_l8_seq")
        .unwrap();
    assert!((classical.occlusion_true_reject_pct.unwrap() - 100.0).abs() < 1e-6);
    assert!((dino.occlusion_true_reject_pct.unwrap() - 100.0).abs() < 1e-6);
    assert_eq!(dino.reacquire_frames, Some(1));
    assert!(
        dino.visible_coverage_pct >= 70.0,
        "expected DINOv3 Stage-2 ROI seq coverage >= 70%, got {:.1}%",
        dino.visible_coverage_pct
    );
}
