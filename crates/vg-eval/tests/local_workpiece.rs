//! A G7 run on a local workpiece: a temp-dir copy of the built-in dome model under another
//! slug, selected with the `asset` override and resolved through a `WorkpieceLibrary`.

use std::path::PathBuf;

use vg_core::{WorkpieceAssetId, WorkpieceLibrary, WorkpieceRef};
use vg_eval::object_follow::run_object_follow_with;
use vg_eval::{OverrideError, RunOptions, ScenarioId, ScenarioOverrides, run_scenario_with};

const SLUG: &str = "test_local_part";

/// `<tmp>/<SLUG>/model.json`: the dome model with its `object_id` rewritten to `SLUG`.
fn local_dir(tag: &str) -> PathBuf {
    let root = std::env::temp_dir().join(format!(
        "vg-eval-local-workpiece-{}-{tag}",
        std::process::id()
    ));
    let _ = std::fs::remove_dir_all(&root);
    std::fs::create_dir_all(root.join(SLUG)).unwrap();
    let src = concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../assets/workpieces/dome_fixture/model.json"
    );
    let text = std::fs::read_to_string(src).unwrap().replace(
        "\"object_id\":\"dome_fixture\"",
        &format!("\"object_id\":\"{SLUG}\""),
    );
    std::fs::write(root.join(SLUG).join("model.json"), text).unwrap();
    root
}

fn overrides(asset: Option<&str>) -> ScenarioOverrides {
    ScenarioOverrides {
        duration_s: Some(0.3),
        asset: asset.map(|s| WorkpieceRef::parse(s).unwrap()),
        ..ScenarioOverrides::default()
    }
}

#[test]
fn local_copy_of_the_dome_follows_exactly_like_the_dome() {
    let root = local_dir("run");
    let library = WorkpieceLibrary::with_local_dir(&root);
    let cfg = overrides(Some(SLUG))
        .build(ScenarioId::G7DomeConveyorWobble)
        .unwrap();
    let spec = cfg.object_follow.as_ref().unwrap();
    assert_eq!(spec.asset.slug(), SLUG);
    let json = serde_json::to_value(&cfg).unwrap();
    assert_eq!(json["object_follow"]["asset"], SLUG);

    let local = run_object_follow_with(
        vg_sim::Cell::built_in(),
        &cfg,
        RunOptions::default().with_workpieces(&library),
    )
    .expect("local run");
    assert_eq!(local.report.asset.slug(), SLUG);
    assert!(!local.report.asset.is_builtin());

    // Same geometry, so the same images, estimates and motion as the built-in dome.
    let builtin_cfg = overrides(None)
        .build(ScenarioId::G7DomeConveyorWobble)
        .unwrap();
    let builtin = run_object_follow_with(
        vg_sim::Cell::built_in(),
        &builtin_cfg,
        RunOptions::default(),
    )
    .unwrap();
    assert_eq!(builtin.report.asset, WorkpieceAssetId::DomeFixture);
    assert_eq!(local.report.lock_time_s, builtin.report.lock_time_s);
    assert_eq!(local.report.follow_pos_mm, builtin.report.follow_pos_mm);
    assert_eq!(local.report.frames, builtin.report.frames);

    // The generic entry point takes the same library.
    let log = run_scenario_with(
        vg_sim::Cell::built_in(),
        &cfg,
        RunOptions::default().with_workpieces(&library),
    )
    .unwrap();
    assert_eq!(log.steps.len(), local.log.steps.len());
    let _ = std::fs::remove_dir_all(&root);
}

#[test]
fn unknown_local_slug_is_a_configuration_error() {
    let cfg = overrides(Some(SLUG))
        .build(ScenarioId::G7DomeConveyorWobble)
        .unwrap();
    // Built-ins only (the default options).
    let Err(err) = run_object_follow_with(vg_sim::Cell::built_in(), &cfg, RunOptions::default())
    else {
        panic!("no local directory, yet the run succeeded");
    };
    assert!(
        err.to_string()
            .contains(&format!("unknown workpiece `{SLUG}`")),
        "{err}"
    );
    // A local directory without that slug.
    let root = local_dir("missing");
    std::fs::remove_dir_all(root.join(SLUG)).unwrap();
    let library = WorkpieceLibrary::with_local_dir(&root);
    let Err(err) = run_scenario_with(
        vg_sim::Cell::built_in(),
        &cfg,
        RunOptions::default().with_workpieces(&library),
    ) else {
        panic!("slug not in the directory, yet the run succeeded");
    };
    let msg = err.to_string();
    assert!(
        msg.contains(&format!("unknown workpiece `{SLUG}`")),
        "{msg}"
    );
    assert!(!msg.contains(root.to_str().unwrap()), "no path echo: {msg}");
    let _ = std::fs::remove_dir_all(&root);
}

#[test]
fn asset_override_is_object_follow_only_and_absent_by_default() {
    let err = overrides(Some("dome_fixture"))
        .build(ScenarioId::E4EyeInHandContourFollow)
        .unwrap_err();
    assert!(matches!(err, OverrideError::NotApplicable(ref m) if m.contains("`asset`")));
    let json = serde_json::to_value(ScenarioOverrides::default()).unwrap();
    assert!(json.get("asset").is_none(), "skipped when unset");
    // A built-in override swaps the scenario's workpiece.
    let cfg = overrides(Some("bead_snowflake"))
        .build(ScenarioId::G7DomeConveyorWobble)
        .unwrap();
    assert_eq!(
        cfg.object_follow.unwrap().asset,
        WorkpieceAssetId::BeadSnowflake
    );
}
