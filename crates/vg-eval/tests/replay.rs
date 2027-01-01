use vg_core::FidelityTier;
use vg_eval::scenarios::AcceptanceGate;
use vg_eval::{
    ReplayDatasetManifest, ScenarioConfig, ScenarioId, load_gray_png, run_replay_dataset,
    save_gray_png, summarize_run, write_synthetic_replay_dataset,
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
        write_synthetic_replay_dataset(vg_sim::Cell::built_in(), &tmp, &src_cfg, 15)
            .expect("write replay dataset");
    let log =
        run_replay_dataset(vg_sim::Cell::built_in(), &manifest_path).expect("run replay dataset");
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
        log.summary.cross_track_rms_mm.unwrap(),
        log.steps
            .iter()
            .filter(|st| st.observation.status.is_usable())
            .count()
    );
    assert!(
        log.summary.cross_track_rms_mm.unwrap() <= 0.80,
        "synthetic replay RMS too high: {:.3} mm",
        log.summary.cross_track_rms_mm.unwrap()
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
        // It moves no joint either.
        assert!(step.get("min_joint_margin_rad").is_none());
    }
    for key in ["standoff_rms_mm", "min_joint_margin_rad"] {
        assert!(json["summary"].get(key).is_none(), "{key}");
    }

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

/// [`replay_with_grey`] without object truth and with one grey frame.
fn replay_without_truth(seen: usize, gate: AcceptanceGate) -> serde_json::Value {
    replay_with_grey(seen, 1, false, gate)
}

/// The first `seen` frames of the committed path-traced dataset as rendered, then `grey`
/// uniformly grey frames, with or without the object truth.
fn replay_with_grey(
    seen: usize,
    grey: usize,
    truth: bool,
    gate: AcceptanceGate,
) -> serde_json::Value {
    let source = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../../assets/datasets/e4_tier_c_cycles");
    let raw = std::fs::read_to_string(source.join("manifest.json")).unwrap();
    let mut manifest: ReplayDatasetManifest = serde_json::from_str(&raw).unwrap();
    let tmp = std::env::temp_dir().join(format!(
        "vg_replay_grey_{seen}_{grey}_{truth}_{}",
        std::process::id()
    ));
    std::fs::create_dir_all(&tmp).unwrap();

    manifest.gate = gate;
    manifest.frames.truncate(seen + grey);
    for (i, frame) in manifest.frames.iter_mut().enumerate() {
        let mut img = load_gray_png(&source.join(&frame.image_path)).unwrap();
        if i >= seen {
            let (w, h) = (img.width(), img.height());
            img = vision_metrology::Image::from_vec(w, h, vec![128; w * h]).unwrap();
        }
        frame.image_path = format!("{i}.png");
        save_gray_png(&tmp.join(&frame.image_path), &img).unwrap();
        if !truth {
            frame.optional_true_world_se3_object = None;
        }
    }
    let path = tmp.join("manifest.json");
    std::fs::write(&path, serde_json::to_string(&manifest).unwrap()).unwrap();
    let log = run_replay_dataset(vg_sim::Cell::built_in(), &path).unwrap();
    std::fs::remove_dir_all(&tmp).unwrap();
    serde_json::to_value(&log).unwrap()
}

#[test]
fn a_replay_of_frames_without_an_edge_has_no_cross_track_error() {
    let log = replay_without_truth(
        0,
        AcceptanceGate {
            max_cross_track_rms_mm: Some(1.0),
            max_final_pos_mm: Some(1.0),
            ..AcceptanceGate::NONE
        },
    );
    assert_eq!(log["summary"]["tracking_coverage_pct"], 0.0);
    assert_eq!(
        log["summary"]["failure_reasons"],
        serde_json::json!([
            "cross_track_rms_mm not measured, gate 1.000",
            "final pose_pos_mm not measured, gate 1.000",
            "tracking_coverage_pct 0.0 < gate 85.0"
        ]),
        "{}",
        log["summary"]
    );
    for key in ["cross_track_mm", "pose_pos_mm"] {
        assert!(log["steps"][0]["error"].get(key).is_none(), "{key}");
    }
    for key in [
        "cross_track_rms_mm",
        "mean_latency_ms",
        "p95_latency_ms",
        "control_jerk_rms_rad_s3",
    ] {
        assert!(log["summary"].get(key).is_none(), "{key}");
    }
}

/// A replay manifest is checked like a scenario file: outside its range the limit of the coverage
/// can never fail, or never pass.
#[test]
fn a_replay_refuses_a_coverage_limit_outside_its_range() {
    let source = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../../assets/datasets/e4_tier_c_cycles/manifest.json");
    let raw = std::fs::read_to_string(source).unwrap();
    for limit in [-5.0, 500.0] {
        let mut manifest: ReplayDatasetManifest = serde_json::from_str(&raw).unwrap();
        manifest.gate.min_tracking_coverage_pct = Some(limit);
        let path = std::env::temp_dir().join(format!(
            "vg_replay_limit_{limit}_{}.json",
            std::process::id()
        ));
        std::fs::write(&path, serde_json::to_string(&manifest).unwrap()).unwrap();
        let err = run_replay_dataset(vg_sim::Cell::built_in(), &path)
            .expect_err("a limit outside its range");
        std::fs::remove_file(&path).unwrap();
        assert!(
            err.to_string().contains("gate.min_tracking_coverage_pct"),
            "{err}"
        );
    }
}

/// The camera path of a replay is given, so its error can be small although the tracker saw
/// nothing. Too few tracked frames fail every replay, unless its manifest sets another limit.
#[test]
fn a_replay_with_too_few_tracked_frames_fails() {
    let gate = AcceptanceGate {
        max_cross_track_rms_mm: Some(1.0),
        ..AcceptanceGate::NONE
    };
    for (seen, grey, truth, coverage) in [
        (0, 2, true, "0.0"),
        (1, 2, true, "33.3"),
        (1, 2, false, "33.3"),
    ] {
        let log = replay_with_grey(seen, grey, truth, gate);
        assert_eq!(
            log["summary"]["failure_reasons"],
            serde_json::json!([format!("tracking_coverage_pct {coverage} < gate 85.0")]),
            "{seen} seen, {grey} grey, truth {truth}"
        );
    }
    let own_limit = AcceptanceGate {
        min_tracking_coverage_pct: Some(30.0),
        ..gate
    };
    assert_eq!(
        replay_with_grey(1, 2, false, own_limit)["summary"]["success"],
        true
    );
    let log = replay_with_grey(3, 0, true, gate);
    assert_eq!(log["summary"]["success"], true);
    assert_eq!(log["config"]["gate"]["min_tracking_coverage_pct"], 85.0);
}

#[test]
fn a_lost_frame_does_not_dilute_the_cross_track_error_of_a_replay() {
    let error = |log: &serde_json::Value, key: &str| log["summary"][key].as_f64().unwrap();
    let log = replay_without_truth(1, AcceptanceGate::NONE);
    let seen = log["steps"][0]["error"]["cross_track_mm"].as_f64().unwrap();
    assert!(seen.abs() > 0.0);
    assert!(log["steps"][1]["error"].get("cross_track_mm").is_none());
    assert_eq!(error(&log, "cross_track_rms_mm"), seen.abs());
}

/// A manifest of another version is refused by its version, before one of its fields is.
#[test]
fn a_manifest_of_another_version_is_refused_with_both_versions() {
    let source = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../../assets/datasets/e4_tier_c_cycles/manifest.json");
    let current: serde_json::Value =
        serde_json::from_str(&std::fs::read_to_string(source).unwrap()).unwrap();
    assert_eq!(current["schema_version"], 2);
    let dir = std::env::temp_dir().join(format!("vg_replay_version_{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let path = dir.join("manifest.json");
    for (version, found) in [
        (Some(1), "schema version 1"),
        (Some(3), "schema version 3"),
        (None, "no schema version"),
    ] {
        let mut other = current.clone();
        let fields = other.as_object_mut().unwrap();
        fields.remove("schema_version");
        if let Some(version) = version {
            fields.insert("schema_version".to_owned(), version.into());
        }
        // The name that the camera had in version 1.
        let cameras = fields["assumed_calibration"].as_object_mut().unwrap();
        let wrist = cameras.remove("wrist_camera").unwrap();
        cameras.insert("eye_in_hand".to_owned(), wrist);
        std::fs::write(&path, other.to_string()).unwrap();
        let error = run_replay_dataset(vg_sim::Cell::built_in(), &path).unwrap_err();
        let error = error.to_string();
        assert!(
            error.contains(found) && error.contains("version 2"),
            "{error}"
        );
    }
    std::fs::remove_dir_all(&dir).unwrap();
}
