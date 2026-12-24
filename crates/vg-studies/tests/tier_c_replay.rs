use std::path::PathBuf;

use vg_core::FidelityTier;
use vg_eval::{
    ReplayDatasetManifest, ScenarioConfig, ScenarioId, compare_replay_logs, run_replay_dataset,
};
use vg_studies::export_blender_trajectory;

fn workspace_root() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .and_then(|p| p.parent())
        .expect("vg-studies lives under <root>/crates/vg-studies")
        .to_path_buf()
}

#[test]
fn tier_c_blender_cycles_fixture_replays_and_compares_with_tier_b() {
    let manifest_path = workspace_root().join("assets/datasets/e4_tier_c_cycles/manifest.json");
    let raw = std::fs::read_to_string(&manifest_path)
        .expect("committed e4_tier_c_cycles/manifest.json must exist");
    let manifest: ReplayDatasetManifest =
        serde_json::from_str(&raw).expect("parse Tier C manifest");

    assert_eq!(manifest.fidelity, FidelityTier::PhysicallyRendered);
    let prov = manifest
        .provenance
        .as_ref()
        .expect("Tier C fixture carries provenance");
    assert_eq!(prov.renderer, "blender_cycles");
    assert_eq!(prov.samples_per_pixel, Some(64));

    let tier_c_log = run_replay_dataset(vg_sim::Cell::built_in(), &manifest_path)
        .expect("replay Tier C Cycles fixture");
    assert_eq!(tier_c_log.fidelity, FidelityTier::PhysicallyRendered);
    assert_eq!(tier_c_log.steps.len(), 15);
    assert!(
        tier_c_log.summary.success,
        "Tier C Cycles fixture failed acceptance gate: {:?}",
        tier_c_log.summary.failure_reasons
    );
    assert!(
        tier_c_log.summary.tracking_coverage_pct.unwrap() >= 85.0,
        "expected >= 85% coverage on Tier C Cycles, got {:.1}%",
        tier_c_log.summary.tracking_coverage_pct.unwrap()
    );
    assert!(
        tier_c_log.summary.cross_track_rms_mm.unwrap() < 1.0,
        "expected cross_track_rms < 1.0 mm, got {:.4}",
        tier_c_log.summary.cross_track_rms_mm.unwrap()
    );

    let tmp_dir = std::env::temp_dir().join(format!("vg_tier_c_cmp_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&tmp_dir);

    let cfg = ScenarioConfig::preset(ScenarioId::E4EyeInHandContourFollow);
    let exported = export_blender_trajectory(&tmp_dir, &cfg, 15)
        .expect("export matched Tier B comparison datasets");
    let tier_b_lit_log =
        run_replay_dataset(vg_sim::Cell::built_in(), &exported.tier_b_lit_manifest)
            .expect("replay Tier B Lit");
    let tier_b_photo_log = run_replay_dataset(
        vg_sim::Cell::built_in(),
        &exported.tier_b_photometric_manifest,
    )
    .expect("replay Tier B Photometric");

    let cmp_lit = compare_replay_logs(&tier_b_lit_log, &tier_c_log);
    let cmp_photo = compare_replay_logs(&tier_b_photo_log, &tier_c_log);

    assert_eq!(cmp_lit.frames, 15);
    assert_eq!(cmp_photo.frames, 15);
    let c_err = cmp_lit
        .candidate_mean_perc_err_mm
        .expect("Tier C mean perception error should be finite");
    let lit_err = cmp_lit
        .baseline_mean_perc_err_mm
        .expect("Tier B Lit mean perception error should be finite");
    let photo_err = cmp_photo
        .baseline_mean_perc_err_mm
        .expect("Tier B Photometric mean perception error should be finite");

    assert!(
        c_err < 0.60,
        "Tier C perception error too large: {c_err:.4}"
    );
    assert!(
        lit_err < 0.60,
        "Tier B Lit perception error too large: {lit_err:.4}"
    );
    assert!(
        photo_err < 0.60,
        "Tier B Photometric perception error too large: {photo_err:.4}"
    );
    assert!(
        cmp_photo.candidate_coverage_pct >= 85.0 && cmp_photo.baseline_coverage_pct >= 85.0,
        "expected >= 85% coverage on both Tier B Photometric ({:.1}%) and Tier C ({:.1}%)",
        cmp_photo.baseline_coverage_pct,
        cmp_photo.candidate_coverage_pct
    );

    let _ = std::fs::remove_dir_all(&tmp_dir);
}

/// The export draws the arm at the logged encoder angles, so it takes no scenario whose arm is
/// somewhere else. A bias of zero is no joint error.
#[test]
fn a_scenario_with_joint_errors_is_not_exported() {
    let dir = std::env::temp_dir().join(format!("vg_joint_error_export_{}", std::process::id()));
    let mut cfg = ScenarioConfig::preset(ScenarioId::E4EyeInHandContourFollow);
    cfg.duration_s = 0.1;
    for (bias_rad, repeatability_rad) in [(1e-3, 0.0), (0.0, 1e-4)] {
        cfg.actuator.joint_bias_rad = vec![0.0, bias_rad, 0.0, 0.0, 0.0, 0.0];
        cfg.actuator.repeatability_std_rad = repeatability_rad;
        let err = export_blender_trajectory(&dir, &cfg, 2).unwrap_err();
        assert!(err.to_string().contains("encoder"), "{err}");
        assert!(!dir.exists(), "a refused export leaves no folder");
    }
    cfg.actuator.joint_bias_rad = vec![0.0; 6];
    cfg.actuator.repeatability_std_rad = 0.0;
    export_blender_trajectory(&dir, &cfg, 2).expect("no joint error");
    std::fs::remove_dir_all(&dir).unwrap();
}
