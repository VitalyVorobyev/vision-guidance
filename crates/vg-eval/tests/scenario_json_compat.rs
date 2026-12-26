//! Wire-shape guard for the scenario catalog and presets.
//!
//! The fixtures were generated at commit `990ea29` (before the `scenarios/` module split and
//! the scenario registry) and must not be regenerated to make a refactor pass: the Studio,
//! stored logs (`log.config`) and CLI `--config` files read this JSON. Each line is the
//! compact `serde_json` serialization of one preset `ScenarioConfig` / one
//! `ScenarioDescriptor`, in `list_scenarios()` order. A deliberate schema or preset change
//! updates the affected line in the same commit and says so.

use std::path::PathBuf;

use vg_eval::{ScenarioConfig, ScenarioId, list_scenarios};

fn fixture(name: &str) -> Vec<String> {
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("tests/golden")
        .join(name);
    std::fs::read_to_string(&path)
        .unwrap_or_else(|e| panic!("read {}: {e}", path.display()))
        .lines()
        .map(str::to_owned)
        .collect()
}

fn assert_lines_identical(name: &str, expected: &[String], actual: &[String]) {
    assert_eq!(
        actual.len(),
        expected.len(),
        "{name}: number of scenarios changed"
    );
    for (i, (e, a)) in expected.iter().zip(actual).enumerate() {
        if e != a {
            let at = e
                .bytes()
                .zip(a.bytes())
                .position(|(x, y)| x != y)
                .unwrap_or(e.len().min(a.len()));
            let from = at.saturating_sub(80);
            panic!(
                "{name} line {i}: JSON differs at byte {at}\n  expected …{}\n  actual   …{}",
                &e[from..(at + 80).min(e.len())],
                &a[from..(at + 80).min(a.len())],
            );
        }
    }
}

#[test]
fn every_preset_serializes_byte_identically_to_the_pinned_fixture() {
    let actual: Vec<String> = list_scenarios()
        .iter()
        .map(|d| serde_json::to_string(&ScenarioConfig::preset(d.id)).unwrap())
        .collect();
    assert_lines_identical(
        "preset_configs.jsonl",
        &fixture("preset_configs.jsonl"),
        &actual,
    );
}

#[test]
fn scenario_catalog_serializes_byte_identically_to_the_pinned_fixture() {
    let actual: Vec<String> = list_scenarios()
        .iter()
        .map(|d| serde_json::to_string(d).unwrap())
        .collect();
    assert_lines_identical(
        "scenario_catalog.jsonl",
        &fixture("scenario_catalog.jsonl"),
        &actual,
    );
}

#[test]
fn pinned_preset_json_deserializes_and_reserializes_unchanged() {
    for line in fixture("preset_configs.jsonl") {
        let cfg: ScenarioConfig = serde_json::from_str(&line).expect("pinned preset parses");
        assert_eq!(serde_json::to_string(&cfg).unwrap(), line);
        assert_eq!(
            ScenarioId::from_slug(cfg.id.slug()),
            Some(cfg.id),
            "slug round trip"
        );
    }
}

/// A scenario may leave the camera's stand-off and the look-ahead of the tool to the program. It
/// then stays a scenario that does not state them.
#[test]
fn an_absent_standoff_stays_absent_and_means_the_default() {
    let without = |id, at: &str, fields: &[&str]| -> ScenarioConfig {
        let mut json = serde_json::to_value(ScenarioConfig::preset(id)).expect("preset is written");
        for field in fields {
            let block = json.pointer_mut(at).and_then(|b| b.as_object_mut());
            let given = block.expect("a block").remove(*field);
            assert!(given.is_some_and(|v| v.is_number()), "{at}/{field}");
        }
        let cfg = serde_json::from_value(json.clone()).expect("fields are optional");
        assert_eq!(serde_json::to_value(&cfg).expect("config is written"), json);
        cfg
    };
    let contour = ScenarioId::E4EyeInHandContourFollow;
    let cfg = without(contour, "/task/contour", &["desired_standoff_m"]);
    assert_eq!(cfg.planar().unwrap().standoff_m(), 0.35);
    let cfg = without(
        ScenarioId::E5FilletCornerLaser,
        "/task/laser/control",
        &["desired_standoff_m", "tool_lookahead_m"],
    );
    assert_eq!(cfg.seam().unwrap().laser.control.camera_standoff_m(), 0.35);
    assert_eq!(cfg.seam().unwrap().laser.control.lookahead_m(), 0.0);
}
