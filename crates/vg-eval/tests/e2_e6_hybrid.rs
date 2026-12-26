use vg_eval::{
    ControllerMode, ExternalPriorMode, ScenarioConfig, ScenarioId, TRUTH_PERTURBED_SIM_PROVIDER,
    generate_frozen_prior_assets, resolve_prior_path, run_e2_hybrid_ablation, run_scenario,
};
use vg_perception::PriorProposal;

#[test]
fn e2_hybrid_subpixel_beats_coarse_mask_and_supports_frozen_json() {
    let report = run_e2_hybrid_ablation(vg_sim::Cell::built_in(), 203).expect("e2 hybrid ablation");
    assert!(
        report.success,
        "E2 hybrid ablation failed: improvement={:.2}x cases={:?}",
        report.hybrid_vs_coarse_improvement_factor, report.cases
    );
    assert!(
        report.hybrid_vs_coarse_improvement_factor >= 2.5,
        "expected >= 2.5x improvement over coarse mask, got {:.2}x",
        report.hybrid_vs_coarse_improvement_factor
    );
    let frozen = report
        .cases
        .iter()
        .find(|c| c.strategy == "frozen_json_hybrid")
        .expect("frozen json row");
    assert!(
        frozen.run_cross_track_rms_mm.expect("rms") <= 0.55,
        "frozen JSON prior exceeded 0.55 mm gate: {:?}",
        frozen
    );
}

#[test]
fn e6_prior_guided_acquisition_handles_moved_and_scaled_part() {
    let rigid = run_scenario(&ScenarioConfig::preset(
        ScenarioId::E6PriorGuidedAcquisitionMoved,
    ))
    .expect("e6 moved");
    assert!(
        rigid.summary.success,
        "E6 moved-part acquisition failed: rms={:.3}mm reasons={:?}",
        rigid.summary.cross_track_rms_mm.unwrap(),
        rigid.summary.failure_reasons
    );
    assert!(
        rigid.summary.cross_track_rms_mm.unwrap() <= 0.55,
        "E6 moved-part RMS too high: {:.3}mm",
        rigid.summary.cross_track_rms_mm.unwrap()
    );
    let provenance = rigid
        .summary
        .prior_provenance
        .as_deref()
        .expect("expected prior_provenance on E6 moved-part summary");
    assert!(
        provenance.starts_with(TRUTH_PERTURBED_SIM_PROVIDER),
        "simulated prior must be labelled as simulation, got `{provenance}`"
    );

    let variant = run_scenario(&ScenarioConfig::preset(
        ScenarioId::E6PriorGuidedAcquisitionScaled,
    ))
    .expect("e6 scaled");
    assert!(
        variant.summary.success,
        "E6 scaled-part acquisition failed: rms={:.3}mm reasons={:?}",
        variant.summary.cross_track_rms_mm.unwrap(),
        variant.summary.failure_reasons
    );
    // The frozen fixture is the same simulated prior stored on disk and says so.
    let frozen_provenance = variant.summary.prior_provenance.as_deref().unwrap_or("");
    assert!(
        frozen_provenance.starts_with(TRUTH_PERTURBED_SIM_PROVIDER),
        "frozen fixture must be labelled as simulation, got `{frozen_provenance}`"
    );
    assert!(
        variant.summary.cross_track_rms_mm.unwrap() <= 0.60,
        "E6 scaled-part RMS too high: {:.3}mm",
        variant.summary.cross_track_rms_mm.unwrap()
    );

    // Deterministic replay check on FrozenJsonPrior mode.
    let mut cfg2 = ScenarioConfig::preset(ScenarioId::E2HybridTexturedAblation);
    cfg2.planar_mut().unwrap().external_prior_mode = ExternalPriorMode::FrozenJsonPrior {
        path: "assets/priors/e2_textured_prior.json".to_owned(),
    };
    cfg2.planar_mut().unwrap().controller = ControllerMode::OpenLoopBaseline;
    let frozen_a = run_scenario(&cfg2).expect("frozen a");
    let frozen_b = run_scenario(&cfg2).expect("frozen b");
    assert_eq!(
        frozen_a.summary.cross_track_rms_mm.unwrap().to_bits(),
        frozen_b.summary.cross_track_rms_mm.unwrap().to_bits()
    );
    assert_eq!(
        frozen_a.summary.prior_provenance,
        frozen_b.summary.prior_provenance
    );
    assert!(
        !frozen_a
            .summary
            .prior_provenance
            .as_deref()
            .unwrap_or("")
            .contains("ms"),
        "prior_provenance must not embed wall-clock time (H6): {:?}",
        frozen_a.summary.prior_provenance
    );
}

/// The bundled frozen priors must match what the generator writes, so files and code
/// cannot drift apart (and cannot carry labels the code does not produce).
///
/// Labels are compared exactly; vertices within 1e-3 px, because the generator uses
/// platform `sin`/`hypot` whose last bit may differ between machines.
#[test]
fn bundled_frozen_priors_match_the_generator_output() {
    let tmp = std::env::temp_dir().join("vg_frozen_prior_regen_test");
    let _ = std::fs::remove_dir_all(&tmp);
    generate_frozen_prior_assets(vg_sim::Cell::built_in(), &tmp).expect("generate priors");
    let load = |path: std::path::PathBuf| -> PriorProposal {
        serde_json::from_str(&std::fs::read_to_string(&path).expect("read prior"))
            .expect("parse prior")
    };
    for name in ["e2_textured_prior.json", "e6_variant_prior.json"] {
        let generated = load(tmp.join(name));
        let bundled = load(resolve_prior_path(&format!("assets/priors/{name}")));
        assert_eq!(bundled.provider, TRUTH_PERTURBED_SIM_PROVIDER, "{name}");
        assert_eq!(bundled.provider, generated.provider, "{name}");
        assert_eq!(bundled.model_version, generated.model_version, "{name}");
        assert_eq!(bundled.license, generated.license, "{name}");
        assert_eq!(
            bundled.wall_ms, 0.0,
            "{name}: fixture must not store wall time"
        );
        assert_eq!(bundled.closed, generated.closed, "{name}");
        assert!(
            (bundled.confidence - generated.confidence).abs() < 1e-4,
            "{name}: confidence {} != {}",
            bundled.confidence,
            generated.confidence
        );
        assert_eq!(
            bundled.boundary_px.len(),
            generated.boundary_px.len(),
            "{name}"
        );
        for (a, b) in bundled.boundary_px.iter().zip(&generated.boundary_px) {
            assert!(
                (a[0] - b[0]).abs() < 1e-3 && (a[1] - b[1]).abs() < 1e-3,
                "{name}: vertex {a:?} differs from generator output {b:?}"
            );
        }
    }
    let _ = std::fs::remove_dir_all(&tmp);
}
