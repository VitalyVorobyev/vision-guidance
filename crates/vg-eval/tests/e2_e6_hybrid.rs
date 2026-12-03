use vg_eval::{
    ControllerMode, ExternalPriorMode, ScenarioConfig, ScenarioId, run_e2_hybrid_ablation,
    run_scenario,
};

#[test]
fn e2_hybrid_subpixel_beats_coarse_mask_and_supports_frozen_json() {
    let report = run_e2_hybrid_ablation(203).expect("e2 hybrid ablation");
    assert!(
        report.success,
        "E2 hybrid ablation failed: improvement={:.2}x cases={:?}",
        report.hybrid_vs_coarse_improvement_factor, report.cases
    );
    assert!(
        report.hybrid_vs_coarse_improvement_factor >= 3.0,
        "expected >= 3.0x improvement over coarse mask, got {:.2}x",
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
fn e6_teach_and_repeat_transfers_to_rigid_shift_and_scaled_variant() {
    let rigid =
        run_scenario(&ScenarioConfig::preset(ScenarioId::E6TeachRepeatRigid)).expect("e6 rigid");
    assert!(
        rigid.summary.success,
        "E6 rigid transfer failed: rms={:.3}mm reasons={:?}",
        rigid.summary.cross_track_rms_mm, rigid.summary.failure_reasons
    );
    assert!(
        rigid.summary.cross_track_rms_mm <= 0.55,
        "E6 rigid RMS too high: {:.3}mm",
        rigid.summary.cross_track_rms_mm
    );
    assert!(
        rigid.summary.prior_provenance.is_some(),
        "expected prior_provenance on E6 rigid summary"
    );

    let variant = run_scenario(&ScenarioConfig::preset(ScenarioId::E6TeachRepeatVariant))
        .expect("e6 variant");
    assert!(
        variant.summary.success,
        "E6 scaled variant transfer failed: rms={:.3}mm reasons={:?}",
        variant.summary.cross_track_rms_mm, variant.summary.failure_reasons
    );
    assert!(
        variant.summary.cross_track_rms_mm <= 0.60,
        "E6 variant RMS too high: {:.3}mm",
        variant.summary.cross_track_rms_mm
    );

    // Deterministic replay check on FrozenJsonPrior mode.
    let mut cfg2 = ScenarioConfig::preset(ScenarioId::E2HybridTexturedAblation);
    cfg2.external_prior_mode = ExternalPriorMode::FrozenJsonPrior {
        path: "assets/priors/e2_textured_prior.json".to_owned(),
    };
    cfg2.controller = ControllerMode::OpenLoopBaseline;
    let frozen_a = run_scenario(&cfg2).expect("frozen a");
    let frozen_b = run_scenario(&cfg2).expect("frozen b");
    assert_eq!(
        frozen_a.summary.cross_track_rms_mm.to_bits(),
        frozen_b.summary.cross_track_rms_mm.to_bits()
    );
}
