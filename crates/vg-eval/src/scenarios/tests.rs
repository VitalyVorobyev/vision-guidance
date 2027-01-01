use vg_core::{FidelityTier, StereoRigMode, StopCause};
use vg_sim::{Shading, Surface3D};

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
            d.default_controller,
            cfg.controller(),
            "{}: advertised default controller differs from the preset",
            d.slug
        );
        assert_eq!(d.fidelity, cfg.fidelity(), "{}: fidelity", d.slug);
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
    assert_eq!((n_showcase, n_regression), (30, 22));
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
    bad.seam_mut().unwrap().surface_3d = Some(Surface3D::CylindricalFilletSeam {
        origin_world_m: [0.5, 0.0, 0.02],
        yaw_deg: 0.0,
        radius_m: 0.005,
        roll_deg: 5.0,
        seam_half_length_m: 0.1,
        groove_depth_m: 0.003,
        groove_half_width_m: 0.005,
    });
    let errs = bad.validate().expect_err("expected validation errors");
    assert!(errs.iter().any(|e| e.text.contains("dt_s")));
    assert!(
        errs.iter()
            .any(|e| e.text.contains("render_occlusion_window"))
    );
    assert!(errs.iter().any(|e| e.text.contains("radius_m")));
}

#[test]
fn validation_limits_the_error_of_a_static_camera() {
    let refused = |mm: f64, deg: f64| {
        let mut cfg = ScenarioConfig::preset(ScenarioId::G8StaticGuideOccluded);
        cfg.calibration_mismatch.ext_d_mm = [0.0, mm, 0.0];
        cfg.calibration_mismatch.ext_drot_deg = [0.0, 0.0, -deg];
        let errors = cfg.validate().err().unwrap_or_default();
        errors.into_iter().map(|e| e.path).collect::<Vec<_>>()
    };
    assert!(refused(50.0, 5.0).is_empty());
    assert_eq!(refused(50.1, 5.0), ["calibration_mismatch.ext_d_mm"]);
    assert_eq!(refused(0.0, 5.1), ["calibration_mismatch.ext_drot_deg"]);
    assert_eq!(refused(f64::NAN, 0.0), ["calibration_mismatch"]);
}

/// The tier is copied into the log, so a configuration must not name one that its runner does
/// not produce.
#[test]
fn validation_refuses_a_tier_the_runner_does_not_produce() {
    for id in [
        ScenarioId::E0LineFollowDisturbance,
        ScenarioId::G1PoseReachNominal,
    ] {
        for tier in [
            FidelityTier::PhysicallyRendered,
            FidelityTier::ReplayedReal,
            FidelityTier::LivePhysical,
        ] {
            let mut cfg = ScenarioConfig::preset(id);
            match &mut cfg.task {
                Task::PlanarContour(run) => run.fidelity = tier,
                Task::PoseReach(run) => run.fidelity = tier,
                _ => unreachable!("the other tasks have no such setting"),
            }
            let errs = cfg.validate().expect_err("a simulated run is tier A or B");
            assert!(errs.iter().any(|e| e.text.contains("fidelity")), "{errs:?}");
        }
    }
}

/// Outside its range a share can never fail, or never pass.
#[test]
fn validation_refuses_a_gate_share_outside_its_range() {
    type Set = fn(&mut ScenarioConfig, f64);
    fn follow(cfg: &mut ScenarioConfig) -> &mut crate::object_follow::ObjectFollowGates {
        &mut cfg.object_follow_mut().expect("a G7 preset").gates
    }
    let shares: [(&str, f64, Set); 6] = [
        ("gate.min_progress_frac", 1.0, |c, v| {
            c.gate.min_progress_frac = Some(v);
        }),
        ("gate.max_height_approach_frac", 1.0, |c, v| {
            c.gate.max_height_approach_frac = Some(v);
        }),
        ("gate.min_tracking_coverage_pct", 100.0, |c, v| {
            c.gate.min_tracking_coverage_pct = Some(v);
        }),
        ("gate.min_watchdog_evaluated_frac", 1.0, |c, v| {
            c.gate.min_watchdog_evaluated_frac = Some(v);
        }),
        ("task.gates.max_lost_frame_frac", 1.0, |c, v| {
            follow(c).max_lost_frame_frac = Some(v);
        }),
        ("task.gates.min_coverage_95_pct", 100.0, |c, v| {
            follow(c).min_coverage_95_pct = Some(v);
        }),
    ];
    for (name, max, set) in shares {
        let check = |v: f64| {
            let mut cfg = ScenarioConfig::preset(ScenarioId::G7DomeFastMotion);
            set(&mut cfg, v);
            cfg.validate()
        };
        for v in [0.0, max] {
            assert_eq!(check(v), Ok(()), "{name} = {v}");
        }
        for v in [-0.01, max * 1.01, f64::NAN, f64::INFINITY] {
            let errs = check(v).expect_err("a share outside its range");
            assert_eq!(errs.len(), 1, "{errs:?}");
            assert!(
                errs[0].path == name && errs[0].text.starts_with(name),
                "{errs:?}"
            );
        }
    }
}

#[test]
fn validation_refuses_an_impossible_image_noise() {
    for noise in [-1.0, f64::NAN, f64::INFINITY] {
        let mut cfg = ScenarioConfig::preset(ScenarioId::E5TiltedPlaneLaser);
        cfg.render.noise_std_dn = noise;
        let errs = cfg.validate().expect_err("bad noise");
        assert!(
            errs.iter().any(|e| e.text.contains("noise_std_dn")),
            "{errs:?}"
        );
    }
}

#[test]
fn custom_surface_3d_round_trips_in_scenario_config() {
    let mut cfg = ScenarioConfig::preset(ScenarioId::E5TiltedPlaneLaser);
    cfg.custom_title = Some("Custom steep bevel".to_owned());
    cfg.seam_mut().unwrap().surface_3d = Some(Surface3D::TiltedPlaneSeam {
        origin_world_m: [0.52, -0.02, 0.02],
        yaw_deg: 0.0,
        tilt_x_deg: 14.0,
        tilt_y_deg: -6.0,
        seam_half_length_m: 0.12,
        groove_depth_m: 0.004,
        groove_half_width_m: 0.006,
    });
    let json = serde_json::to_string(&cfg).unwrap();
    let back: ScenarioConfig = serde_json::from_str(&json).unwrap();
    assert_eq!(
        back.seam().unwrap().surface_3d,
        cfg.seam().unwrap().surface_3d
    );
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
        // A title is for people who do not know the codes of the families.
        assert!(!spec.title.contains(':'), "{}", spec.title);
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
            cfg.pose_reach().is_some(),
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

#[test]
fn empty_overrides_build_the_preset() {
    for id in ScenarioId::all() {
        let built = ScenarioOverrides::default().build(id).unwrap();
        assert_eq!(
            serde_json::to_string(&built).unwrap(),
            serde_json::to_string(&ScenarioConfig::preset(id)).unwrap(),
            "{}",
            id.slug()
        );
    }
}

/// A frame is dated to the middle of its exposure, so only half of the exposure is latency.
#[test]
fn a_descriptor_names_the_latency_that_a_frame_has() {
    for (id, latency) in [
        (ScenarioId::E4ServoLagBurstLoss, "≈ 29.0 ms ± 4.0 ms"),
        (ScenarioId::G1PoseReachLatency, "≈ 118.0 ms ± 20.0 ms"),
    ] {
        let all = list_scenarios();
        let pipeline = &all.iter().find(|d| d.id == id).unwrap().pipeline;
        let named = pipeline.iter().any(|s| s.detail.contains(latency));
        assert!(named, "{pipeline:?}");
    }
}

#[test]
fn delay_override_clamps_negative_values_and_replaces_staged_latency() {
    let cfg = ScenarioOverrides {
        delay_ms: Some(-5.0),
        ..ScenarioOverrides::default()
    }
    .build(ScenarioId::E4EyeInHandContourFollow)
    .unwrap();
    assert_eq!(cfg.timing.delay_s, 0.0);

    for id in [
        ScenarioId::G1PoseReachLatency,
        ScenarioId::E4ServoLagBurstLoss,
    ] {
        let preset = ScenarioConfig::preset(id);
        assert!(preset.timing.pipeline_latency.is_some());
        let cfg = ScenarioOverrides {
            delay_ms: Some(40.0),
            ..ScenarioOverrides::default()
        }
        .build(id)
        .unwrap();
        assert!(cfg.timing.pipeline_latency.is_none());
        assert!((cfg.timing.delay_s - 0.04).abs() < 1e-12);
    }
}

#[test]
fn overrides_validate_first_then_reject_knobs_of_another_family() {
    let not_applicable = |o: ScenarioOverrides, id: ScenarioId| {
        matches!(o.build(id), Err(OverrideError::NotApplicable(_)))
    };
    // Validation errors win over family errors.
    let err = ScenarioOverrides {
        part_tilt_deg: Some([50.0, 0.0]),
        bound_mpc: Some(true),
        ..ScenarioOverrides::default()
    }
    .build(ScenarioId::G1PoseReachNominal)
    .unwrap_err();
    assert!(matches!(err, OverrideError::Invalid(ref e) if e[0].path == "task.part_tilt_deg"));

    let law = ScenarioOverrides {
        guidance_law: Some(vg_control::GuidanceLawKind::Ibvs),
        ..ScenarioOverrides::default()
    };
    assert!(not_applicable(
        law.clone(),
        ScenarioId::E4EyeInHandContourFollow
    ));
    assert_eq!(
        law.build(ScenarioId::G1PoseReachNominal)
            .unwrap()
            .pose_reach()
            .unwrap()
            .law,
        vg_control::GuidanceLawKind::Ibvs
    );
    let mpc = ScenarioOverrides {
        bound_mpc: Some(true),
        ..ScenarioOverrides::default()
    };
    assert!(not_applicable(mpc.clone(), ScenarioId::E5TiltedPlaneLaser));
    assert!(not_applicable(mpc.clone(), ScenarioId::G1PoseReachNominal));
    assert!(
        mpc.build(ScenarioId::E4EyeInHandContourFollow)
            .unwrap()
            .planar()
            .unwrap()
            .contour
            .bound_mpc
            .enabled
    );
    let filter = ScenarioOverrides {
        delay_filter: Some(true),
        ..ScenarioOverrides::default()
    };
    assert!(not_applicable(
        filter.clone(),
        ScenarioId::G1PoseReachNominal
    ));
    assert!(not_applicable(
        filter.clone(),
        ScenarioId::E1ExternalLineOpenLoop
    ));
    assert!(
        filter
            .build(ScenarioId::E4EyeInHandContourFollow)
            .unwrap()
            .planar()
            .unwrap()
            .contour
            .use_delay_filter
    );
}

#[test]
fn pose_reach_start_box_and_duration_are_checked_by_validate() {
    let bad_box = ScenarioOverrides {
        start_box: Some(crate::pose_reach::StartPoseBox {
            xy_mm: 10.0,
            z_mm: [30.0, -10.0],
            yaw_deg: 5.0,
            tilt_deg: 2.0,
        }),
        ..ScenarioOverrides::default()
    };
    let err = bad_box.build(ScenarioId::G1PoseReachReference).unwrap_err();
    assert!(err.to_string().contains("start_box.z_mm"), "{err}");
    for (duration_s, ok) in [(0.15, false), (0.2, true), (30.0, true), (30.5, false)] {
        let res = ScenarioOverrides {
            duration_s: Some(duration_s),
            ..ScenarioOverrides::default()
        }
        .build(ScenarioId::G1PoseReachReference);
        assert_eq!(res.is_ok(), ok, "duration {duration_s}");
    }
}

#[test]
fn set_point_controller_modes_map_to_guidance_laws_and_keep_their_wire_names() {
    use vg_control::GuidanceLawKind;
    for (json, mode, law) in [
        (
            r#""pbvs""#,
            ControllerMode::Pbvs,
            Some(GuidanceLawKind::Pbvs),
        ),
        (
            r#""ibvs""#,
            ControllerMode::Ibvs,
            Some(GuidanceLawKind::Ibvs),
        ),
        (
            r#""contour_closed_loop""#,
            ControllerMode::ContourClosedLoop,
            None,
        ),
        (
            r#""open_loop_baseline""#,
            ControllerMode::OpenLoopBaseline,
            None,
        ),
    ] {
        assert_eq!(serde_json::from_str::<ControllerMode>(json).unwrap(), mode);
        assert_eq!(serde_json::to_string(&mode).unwrap(), json);
        assert_eq!(mode.to_set_point().map(GuidanceLawKind::from), law);
    }
}

#[test]
fn no_preset_has_a_note() {
    for spec in SCENARIOS {
        assert_eq!(
            (spec.preset)().notes(),
            Vec::<String>::new(),
            "{:?}",
            spec.id
        );
    }
    let mut cfg = ScenarioConfig::preset(ScenarioId::E5TiltedPlaneLaser);
    cfg.gate.max_normal_rms_deg = None;
    assert!(
        cfg.notes()
            .concat()
            .contains("The normal error has no limit")
    );
    assert_eq!(cfg.validate(), Ok(()));
    cfg.gate.max_yaw_rms_deg = None;
    assert_eq!(cfg.notes(), Vec::<String>::new());
}

/// One sentence for each group of settings that the run does not read, and none for the same setting
/// in a run that does.
#[test]
fn a_changed_setting_that_the_run_does_not_read_has_a_note() {
    use ScenarioId as Id;
    type Edit = fn(&mut ScenarioConfig);
    let cases: &[(Id, Edit, Option<&str>)] = &[
        (
            Id::E0LineFollowDisturbance,
            |c| {
                c.render.fg_dn = 100.0;
                c.render_occlusion_window = Some((0.1, 0.2));
            },
            Some(
                "render.fg_dn and render_occlusion_window have no effect: this run takes no images",
            ),
        ),
        (
            Id::E4EyeInHandContourFollow,
            |c| c.render.fg_dn = 100.0,
            None,
        ),
        (
            Id::E5TiltedPlaneLaser,
            |c| {
                c.render.fg_dn = 100.0;
                c.render.noise_std_dn = 3.0;
            },
            Some("render.fg_dn has no effect: a seam run takes only noise_std_dn from render"),
        ),
        (
            Id::G7DomeConveyorWobble,
            |c| c.render.motion_blur_samples = 4,
            Some("render.motion_blur_samples has no effect: the images of a part_following run"),
        ),
        (
            Id::E4EyeInHandContourFollow,
            |c| c.render.photometric.exposure_ms *= 2.0,
            Some("render.photometric has no effect: only photometric shading uses it"),
        ),
        (
            Id::E4PhotometricCrossPolarized,
            |c| c.render.fg_dn = 100.0,
            Some("render.fg_dn has no effect: photometric shading takes the light"),
        ),
        (
            Id::E4EyeInHandContourFollow,
            |c| c.stereo_mismatch.eih_roll_deg = 0.1,
            Some("stereo_mismatch.eih_roll_deg has no effect: stereo_rig does not have this pair"),
        ),
        (
            Id::E4EyeInHandContourFollow,
            |c| {
                c.stereo_rig = StereoRigMode::WristStereo;
                c.stereo_mismatch.eih_roll_deg = 0.1;
            },
            None,
        ),
        (
            Id::E5TiltedPlaneLaser,
            |c| c.stereo_rig = StereoRigMode::CeilingStereo,
            Some("stereo_rig has no effect: a seam run uses only the overhead pair"),
        ),
        (
            Id::E5OverheadGuidedLaserLock,
            |c| c.stereo_rig = StereoRigMode::CeilingStereo,
            None,
        ),
        (
            Id::E0PbvsConverge,
            |c| c.calibration_mismatch.ext_d_mm = [1.0, 0.0, 0.0],
            Some("calibration_mismatch.ext_d_mm has no effect: this run does not use the overhead"),
        ),
        (
            Id::E0PbvsConverge,
            |c| c.set_point_mut().unwrap().ibvs.gain = 1.0,
            Some("task.ibvs.gain has no effect: pbvs guides the arm"),
        ),
        (
            Id::E0IbvsConverge,
            |c| c.set_point_mut().unwrap().ibvs.gain = 1.0,
            None,
        ),
        (
            Id::E0IbvsConverge,
            |c| c.set_point_mut().unwrap().pbvs.safety.max_stale_s = 0.1,
            Some("task.pbvs.safety.max_stale_s has no effect: ibvs guides the arm"),
        ),
        (
            Id::G1PoseReachNominal,
            |c| {
                let task = c.pose_reach_mut().unwrap();
                (task.law, task.pbvs.safety.max_stale_s) = (vg_control::GuidanceLawKind::Ibvs, 0.1);
            },
            Some("task.pbvs.safety.max_stale_s has no effect: ibvs guides the arm"),
        ),
        (
            Id::E0IbvsConverge,
            |c| c.set_point_mut().unwrap().ibvs.converge_pixel_rms = 1.0,
            None,
        ),
        (
            Id::E0IbvsConverge,
            |c| c.set_point_mut().unwrap().ibvs.assumed_depth_m = 1.0,
            Some("task.ibvs.assumed_depth_m has no effect: a run takes the depth from its goal"),
        ),
        (
            Id::E0PbvsConverge,
            |c| c.set_point_mut().unwrap().ibvs.converge_pixel_rms = 1.0,
            Some("task.ibvs.converge_pixel_rms has no effect: pbvs guides the arm"),
        ),
        (
            Id::E4EyeInHandContourFollow,
            |c| {
                c.stereo_rig = StereoRigMode::CeilingStereo;
                c.calibration_mismatch.ext_d_mm = [1.0, 0.0, 0.0];
            },
            Some("calibration_mismatch.ext_d_mm has no effect: the overhead pair"),
        ),
        (
            Id::E4EyeInHandContourFollow,
            |c| {
                c.stereo_rig = StereoRigMode::CeilingStereo;
                c.calibration_mismatch.ext_d_mm = [1.0, 0.0, 0.0];
                c.planar_mut().unwrap().global_reloc_fps = 5.0;
            },
            None,
        ),
        (
            Id::E5OverheadGuidedLaserLock,
            |c| {
                c.stereo_rig = StereoRigMode::CeilingStereo;
                c.calibration_mismatch.ext_drot_deg = [0.1, 0.0, 0.0];
            },
            Some("calibration_mismatch.ext_drot_deg has no effect: the overhead pair"),
        ),
        (
            Id::E1ExternalLineOpenLoop,
            |c| c.render.fg_dn = 100.0,
            Some("render.fg_dn has no effect: the wrist camera takes no image in this run, and"),
        ),
        (
            Id::G8StaticGuide,
            |c| c.object_follow_mut().unwrap().follow.fov.enabled = true,
            Some("task.follow.fov.enabled has no effect: a run with a fixed camera"),
        ),
        (
            Id::E0PbvsConverge,
            |c| c.gate.view_lost_from_start = true,
            Some("gate.view_lost_from_start has no effect: it belongs to gate.expect_stopped"),
        ),
        (
            Id::E0LineFollowDisturbance,
            |c| c.planar_mut().unwrap().inject_false_proposals = true,
            Some("inject_false_proposals has no effect with fidelity analytical"),
        ),
        (
            Id::E4EyeInHandContourFollow,
            |c| c.planar_mut().unwrap().initial_offset_mm_deg = [5.0; 4],
            Some("initial_offset_mm_deg has no effect with fidelity synthetic_image"),
        ),
    ];
    for (id, edit, expected) in cases {
        let mut cfg = ScenarioConfig::preset(*id);
        edit(&mut cfg);
        let notes = cfg.notes();
        assert_eq!(cfg.validate(), Ok(()), "{expected:?}");
        match expected {
            None => assert_eq!(notes, Vec::<String>::new(), "{id:?}"),
            Some(text) => {
                assert_eq!(notes.len(), 1, "{notes:?}");
                assert!(notes[0].starts_with(text), "{notes:?}");
            }
        }
    }
}

/// A preset without a limit on the error of the body that it scores can pass with the tool far
/// from its path. It has the limit or says in the catalogue why not, never both.
#[test]
fn every_preset_limits_the_scored_error_or_says_why_not() {
    for id in SCENARIOS.iter().map(|spec| spec.id) {
        let mut cfg = ScenarioConfig::preset(id);
        let why = super::catalog::why_no_error_limit(id);
        assert_eq!(
            cfg.limits_the_scored_error(),
            why.is_none(),
            "{}: limit or statement, not both",
            id.slug()
        );
        // The check finds a limit that is missing.
        cfg.gate = AcceptanceGate::NONE;
        if let Some(follow) = cfg.object_follow_mut() {
            follow.gates.max_follow_rms_mm = None;
            if let Some(camera) = &mut follow.static_camera {
                camera.gates.max_final_tool_mm = None;
                camera.gates.max_tool_without_joint_error_mm = None;
                if !camera.guide {
                    camera.gates.max_object_pos_mm = None;
                }
            }
        }
        assert!(!cfg.limits_the_scored_error(), "{}", id.slug());
    }
}

/// Every preset that has to stop names the reason, and the time is judged where the view is lost.
#[test]
fn every_preset_that_stops_names_the_reason() {
    let stops: Vec<_> = SCENARIOS
        .iter()
        .map(|spec| (spec.id, ScenarioConfig::preset(spec.id)))
        .filter(|(_, cfg)| cfg.gate.expect_stopped.is_some())
        .collect();
    assert_eq!(stops.len(), 5);
    for (id, cfg) in stops {
        let calibration = id == ScenarioId::E5CrossSensorCalibWatchdog;
        let expected = if calibration {
            StopCause::CalibrationFault
        } else {
            StopCause::ObservationLost
        };
        assert_eq!(cfg.gate.expect_stopped, Some(expected), "{}", id.slug());
        assert_eq!(
            matches!(cfg.stop_events(), Some(Ok(_))),
            !calibration,
            "{}",
            id.slug()
        );
    }
}

/// Files from before the reason was named: `false` still means no stop, `true` accepted every
/// reason and is refused with the way out.
#[test]
fn a_gate_that_accepts_every_stop_is_refused() {
    let mut json = serde_json::to_value(AcceptanceGate::NONE).unwrap();
    let mut read = |v: serde_json::Value| {
        json["expect_stopped"] = v;
        serde_json::from_value::<AcceptanceGate>(json.clone())
    };
    assert_eq!(read(false.into()).unwrap(), AcceptanceGate::NONE);
    let lost = read("observation_lost".into()).unwrap();
    assert_eq!(lost.expect_stopped, Some(StopCause::ObservationLost));
    let error = read(true.into()).unwrap_err().to_string();
    assert!(error.contains("no longer accepted"), "{error}");
    assert!(error.contains("observation_lost"), "{error}");
    let error = read("lost".into()).unwrap_err().to_string();
    for word in [
        "`lost`",
        "`observation_lost`",
        "`calibration_fault`",
        "`no_path`",
    ] {
        assert!(error.contains(word), "{error}");
    }
}

/// The tilt gets the limit of the yaw, but no more than the plain contour task allows: glare and
/// covers disturb the measured direction of the edge and not the tilt.
#[test]
fn every_planar_contour_preset_with_a_yaw_limit_limits_the_tilt() {
    let mut n = 0;
    for id in SCENARIOS.iter().map(|spec| spec.id) {
        let cfg = ScenarioConfig::preset(id);
        let planar = cfg.planar().is_some();
        let yaw = cfg.gate.max_yaw_rms_deg;
        let expected = yaw
            .or(cfg.gate.max_yaw_before_event_deg)
            .filter(|_| planar)
            .map(|deg| deg.min(3.5));
        assert_eq!(cfg.gate.max_tilt_rms_deg, expected, "{}", id.slug());
        n += u32::from(expected.is_some());
    }
    assert_eq!(n, 18);
}

/// A part that the runner places on its own would pass for a raised or tilted one.
#[test]
fn a_run_that_places_its_part_itself_refuses_a_raised_or_tilted_one() {
    for (id, refused) in [
        (ScenarioId::E0LineFollowDisturbance, true),
        (ScenarioId::E4EyeInHandContourFollow, false),
        (ScenarioId::G1PoseReachNominal, false),
    ] {
        for (elevation_mm, tilt_deg) in [(10.0, [0.0; 2]), (0.0, [5.0, 0.0]), (0.0, [0.0, 5.0])] {
            let mut cfg = ScenarioConfig::preset(id);
            assert_eq!(cfg.validate(), Ok(()));
            let (elevation, tilt) = cfg.part_plane_mut().unwrap();
            (*elevation, *tilt) = (elevation_mm, tilt_deg);
            let errors = cfg.validate().err().unwrap_or_default();
            assert_eq!(errors.len(), usize::from(refused), "{id:?}: {errors:?}");
            assert!(
                errors
                    .iter()
                    .all(|e| e.text.contains("pose reach use them"))
            );
        }
    }
}

/// The same request for a task that has no such setting. Zero is what the run has anyway.
#[test]
fn a_request_raises_or_tilts_only_a_part_on_a_plane() {
    for id in [ScenarioId::E0PbvsConverge, ScenarioId::E5TiltedPlaneLaser] {
        for (elevation_mm, tilt_deg, setting) in [
            (10.0, [0.0; 2], Some("part_elevation_mm")),
            (0.0, [5.0, 0.0], Some("part_tilt_deg")),
            (0.0, [0.0; 2], None),
        ] {
            let request = ScenarioOverrides {
                part_elevation_mm: Some(elevation_mm),
                part_tilt_deg: Some(tilt_deg),
                ..ScenarioOverrides::default()
            };
            let refused = match request.build(id) {
                Ok(_) => None,
                Err(OverrideError::Invalid(errors)) => {
                    assert!(errors[0].text.contains("pose reach use them"));
                    Some(errors[0].path.clone())
                }
                Err(other) => panic!("{other}"),
            };
            assert_eq!(refused.as_deref(), setting, "{id:?}");
        }
    }
}

/// One setting at a time, in a run that reads it and in one that does not.
#[test]
fn a_setting_that_the_runner_never_reads_is_refused() {
    type Change = fn(&mut ScenarioConfig);
    let pixels: Change = |c| c.timing.pixel_noise_std_px = 0.0;
    let photometric: Change = |c| c.render.shading = Shading::Photometric;
    let grey_levels: Change = |c| c.render.noise_std_dn = 5.0;
    let both: Change = |c| {
        c.render.shading = Shading::Photometric;
        c.render.noise_std_dn = 5.0;
    };
    let line = ScenarioId::E0LineFollowDisturbance;
    let contour = ScenarioId::E4EyeInHandContourFollow;
    let laser = ScenarioId::E5TiltedPlaneLaser;
    let part = ScenarioId::G7HousingTurntable;
    for (id, change, refused) in [
        (line, pixels, None),
        (contour, pixels, Some("timing.pixel_noise_std_px")),
        (laser, pixels, Some("timing.pixel_noise_std_px")),
        (part, pixels, Some("timing.pixel_noise_std_px")),
        (contour, photometric, None),
        (part, photometric, None),
        (laser, photometric, Some("render.shading")),
        (contour, grey_levels, None),
        (laser, grey_levels, None),
        (part, grey_levels, None),
        (contour, both, Some("render.noise_std_dn")),
        (part, both, Some("render.noise_std_dn")),
    ] {
        let mut cfg = ScenarioConfig::preset(id);
        change(&mut cfg);
        let errors = cfg.validate().err().unwrap_or_default();
        assert_eq!(
            errors.len(),
            usize::from(refused.is_some()),
            "{id:?}: {errors:?}"
        );
        for (error, name) in errors.iter().zip(refused) {
            assert_eq!(error.path, name, "{id:?}");
            assert!(error.text.contains("has no effect"), "{id:?}: {error:?}");
        }
    }
}

#[test]
fn only_the_wrist_pair_measures_the_height() {
    let mut cfg = ScenarioConfig::preset(ScenarioId::E4EyeInHandContourFollow);
    assert!(cfg.height_is_declared());
    for (rig, declared) in [
        (StereoRigMode::CeilingStereo, true),
        (StereoRigMode::WristStereo, false),
        (StereoRigMode::DualStereo, false),
    ] {
        cfg.stereo_rig = rig;
        assert_eq!(cfg.height_is_declared(), declared, "{rig:?}");
    }
    for id in [
        ScenarioId::E0PbvsConverge,
        ScenarioId::E5TiltedPlaneLaser,
        ScenarioId::G1PoseReachNominal,
        ScenarioId::G7DomeFastMotion,
    ] {
        assert!(!ScenarioConfig::preset(id).height_is_declared(), "{id:?}");
    }
    for d in list_scenarios() {
        let says = d
            .success_criteria
            .iter()
            .any(|c| c.contains("not measured during the run"));
        assert_eq!(
            says,
            ScenarioConfig::preset(d.id).height_is_declared(),
            "{}",
            d.slug
        );
    }
}
