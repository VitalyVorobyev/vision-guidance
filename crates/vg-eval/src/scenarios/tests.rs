use vg_sim::Surface3D;

use super::*;

#[test]
fn every_scenario_has_a_family_title_and_sensor_and_loop_tags() {
    let all = list_scenarios();
    for d in &all {
        assert!(!d.experiment_title.is_empty(), "{}", d.slug);
        assert!(d.tags.len() >= 2, "{}: {:?}", d.slug, d.tags);
        assert!(
            d.tags[1] == "open loop" || d.tags[1] == "closed loop",
            "{}",
            d.slug
        );
    }
    let tags = |slug: &str| all.iter().find(|d| d.slug == slug).unwrap().tags.clone();
    assert_eq!(
        tags("e1_external_line_open_loop")[..2],
        ["external camera", "open loop"]
    );
    assert_eq!(
        tags("e4_eye_in_hand_contour_follow")[..2],
        ["wrist camera", "closed loop"]
    );
    assert_eq!(
        tags("e2_unknown_contour_suite")[..2],
        ["external camera", "open loop"]
    );
    assert_eq!(tags("e5_tilted_plane_laser")[0], "laser stripe");
    assert_eq!(
        tags("g1_pose_reach_nominal")[..2],
        ["wrist camera", "closed loop"]
    );
    assert_eq!(tags("g1_pose_reach_reference")[0], "no image");
    assert!(tags("e0_lost_observation_stop").contains(&"safe stop".to_owned()));
}

#[test]
fn canonical_slugs_round_trip_and_match_serde_names() {
    for d in list_scenarios() {
        assert_eq!(d.slug, d.id.slug());
        assert_eq!(ScenarioId::from_slug(&d.slug), Some(d.id));
        let json = serde_json::to_string(&d.id).unwrap();
        assert_eq!(json, format!("\"{}\"", d.slug));
        assert!(
            d.slug.starts_with(&d.experiment.to_lowercase()),
            "{}: experiment {} does not match slug",
            d.slug,
            d.experiment
        );
    }
}

#[test]
fn legacy_slugs_are_accepted_on_input_and_never_emitted() {
    for (legacy, canonical) in ScenarioId::LEGACY_SLUGS {
        let id = ScenarioId::from_slug(legacy).expect("legacy slug parses");
        assert_eq!(id.slug(), canonical);
        let from_json: ScenarioId = serde_json::from_str(&format!("\"{legacy}\"")).unwrap();
        assert_eq!(from_json, id);
        assert_eq!(
            serde_json::to_string(&id).unwrap(),
            format!("\"{canonical}\"")
        );
        // A saved ScenarioConfig carrying the legacy ID still deserialises.
        let mut cfg = serde_json::to_value(ScenarioConfig::preset(id)).unwrap();
        cfg["id"] = serde_json::Value::String(legacy.to_owned());
        let parsed: ScenarioConfig = serde_json::from_value(cfg).unwrap();
        assert_eq!(parsed.id, id);
    }
}

#[test]
fn advertised_metadata_matches_the_preset_that_runs() {
    for d in list_scenarios() {
        let cfg = ScenarioConfig::preset(d.id);
        assert_eq!(
            d.default_controller, cfg.controller,
            "{}: advertised default controller differs from the preset",
            d.slug
        );
        assert_eq!(d.fidelity, cfg.fidelity, "{}: fidelity", d.slug);
    }
}

#[test]
fn removed_active_glare_ids_resolve_to_the_fixed_view_glare_scene() {
    for slug in ["e4_active_glare_avoidance", "e5_active_glare_avoidance"] {
        assert_eq!(
            ScenarioId::from_slug(slug),
            Some(ScenarioId::E4SpecularGlare)
        );
    }
    let id = ScenarioId::E4SpecularGlare;
    assert_eq!(id.experiment(), "E4");
    assert!(!id.is_e5_laser());
}

#[test]
fn false_proposal_scenario_advertises_its_zero_false_recovery_criterion() {
    let d = list_scenarios()
        .into_iter()
        .find(|d| d.id == ScenarioId::E3FalseProposalRejection)
        .unwrap();
    assert!(
        d.success_criteria
            .iter()
            .any(|c| c.contains("false relocalization"))
    );
}

#[test]
fn all_presets_pass_validation_and_category_partitions() {
    let all = list_scenarios();
    let mut n_showcase = 0usize;
    let mut n_regression = 0usize;
    for d in &all {
        let cfg = ScenarioConfig::preset(d.id);
        assert!(
            cfg.validate().is_ok(),
            "{}: preset failed validation",
            d.slug
        );
        match d.category {
            ScenarioCategory::Showcase => n_showcase += 1,
            ScenarioCategory::Regression => n_regression += 1,
        }
    }
    assert_eq!((n_showcase, n_regression), (19, 19));
    assert_eq!(
        ScenarioId::E5TiltedPlaneLaser.category(),
        ScenarioCategory::Showcase
    );
    assert_eq!(
        ScenarioId::E5GrazingRayGuard.category(),
        ScenarioCategory::Regression
    );
    assert_eq!(
        ScenarioId::E0PbvsConverge.category(),
        ScenarioCategory::Regression
    );
}

#[test]
fn validation_rejects_bad_intervals_bounds_and_surface() {
    let mut bad = ScenarioConfig::preset(ScenarioId::E5TiltedPlaneLaser);
    bad.dt_s = -0.01;
    bad.render_occlusion_window = Some((1.5, 1.0));
    bad.surface_3d = Some(Surface3D::CylindricalFilletSeam {
        origin_world_m: [0.5, 0.0, 0.02],
        radius_m: 0.005,
        roll_deg: 5.0,
        seam_half_length_m: 0.1,
        groove_depth_m: 0.003,
        groove_half_width_m: 0.005,
    });
    let errs = bad.validate().expect_err("expected validation errors");
    assert!(errs.iter().any(|e| e.contains("dt_s")));
    assert!(errs.iter().any(|e| e.contains("render_occlusion_window")));
    assert!(errs.iter().any(|e| e.contains("radius_m")));
}

#[test]
fn custom_surface_3d_round_trips_in_scenario_config() {
    let mut cfg = ScenarioConfig::preset(ScenarioId::E5TiltedPlaneLaser);
    cfg.custom_title = Some("Custom steep bevel".to_owned());
    cfg.surface_3d = Some(Surface3D::TiltedPlaneSeam {
        origin_world_m: [0.52, -0.02, 0.02],
        tilt_x_deg: 14.0,
        tilt_y_deg: -6.0,
        seam_half_length_m: 0.12,
        groove_depth_m: 0.004,
        groove_half_width_m: 0.006,
    });
    let json = serde_json::to_string(&cfg).unwrap();
    let back: ScenarioConfig = serde_json::from_str(&json).unwrap();
    assert_eq!(back.surface_3d, cfg.surface_3d);
    assert_eq!(back.custom_title.as_deref(), Some("Custom steep bevel"));
    assert!(back.validate().is_ok());
}

#[test]
fn registry_entries_are_unique_and_self_consistent() {
    let mut slugs = std::collections::HashSet::new();
    for spec in SCENARIOS {
        assert!(slugs.insert(spec.slug), "duplicate slug {}", spec.slug);
        assert!(
            std::ptr::eq(spec.id.spec(), spec),
            "{}: id resolves to another registry entry",
            spec.slug
        );
        assert_eq!(
            serde_json::to_string(&spec.id).unwrap(),
            format!("\"{}\"", spec.slug),
            "slug differs from the serde name"
        );
        assert_eq!(
            (spec.preset)().id,
            spec.id,
            "{}: preset carries another id",
            spec.slug
        );
        assert!(
            spec.slug.starts_with(&spec.family.code().to_lowercase()),
            "{}: family {:?}",
            spec.slug,
            spec.family
        );
        assert!(!spec.title.is_empty() && !spec.description.is_empty() && !spec.goal.is_empty());
    }
    assert_eq!(ScenarioId::all().count(), SCENARIOS.len());
}

#[test]
fn runner_family_predicates_follow_the_registry_family() {
    for spec in SCENARIOS {
        let cfg = (spec.preset)();
        assert_eq!(
            spec.id.is_pose_reach(),
            cfg.pose_reach.is_some(),
            "{}",
            spec.slug
        );
        assert_eq!(
            spec.id.is_e5_laser(),
            spec.family == ScenarioFamily::E5,
            "{}",
            spec.slug
        );
    }
}
