//! What the committed regression files may contain. `vg-cli regress --check` only compares a run
//! with them, so without this test a failing gate could be blessed into the baseline.

use std::collections::BTreeSet;
use std::path::PathBuf;

use vg_eval::golden::GoldenHashes;
use vg_eval::regression::{MC_CASE_PREFIX, REGRESSION_MC_SCENARIOS};
use vg_eval::{RegressionReport, ScenarioId, list_scenarios};

/// Presets that show a failure on purpose.
const FAIL_BY_DESIGN: [ScenarioId; 3] = [
    // Laser-plane error that nothing corrects: stand-off bias.
    ScenarioId::E5LaserCalibMismatch,
    // Default PBVS law under a hand-eye error; the Monte Carlo case shows the laws that pass.
    ScenarioId::G1PoseReachCalibMismatch,
    // Follows a twin of the same geometry; the proposal presets resolve it.
    ScenarioId::G7ClutterClassical,
];

/// Platforms whose golden hashes must be recorded: development and CI.
const PLATFORMS: [&str; 2] = ["aarch64-macos", "x86_64-linux"];

fn crate_file(path: &str) -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join(path)
}

fn preset_slugs() -> BTreeSet<String> {
    list_scenarios().into_iter().map(|d| d.slug).collect()
}

#[test]
fn every_baseline_case_passes_except_the_ones_that_fail_by_design() {
    let text = std::fs::read_to_string(crate_file("regression/baseline.json")).unwrap();
    let baseline: RegressionReport = serde_json::from_str(&text).unwrap();

    let failing: BTreeSet<&str> = baseline
        .cases
        .iter()
        .filter(|c| !c.passed)
        .map(|c| c.id.as_str())
        .collect();
    let by_design: BTreeSet<&str> = FAIL_BY_DESIGN.iter().map(|id| id.slug()).collect();
    assert_eq!(failing, by_design, "failing cases in the baseline");

    let mut expected = preset_slugs();
    expected.extend(REGRESSION_MC_SCENARIOS.map(|id| format!("{MC_CASE_PREFIX}{}", id.slug())));
    let recorded: BTreeSet<String> = baseline.cases.iter().map(|c| c.id.clone()).collect();
    assert_eq!(recorded, expected, "cases in the baseline");
}

/// A platform without hashes is skipped, so losing one of these would switch its check off.
#[test]
fn golden_hashes_cover_every_preset_on_the_checked_platforms() {
    let golden = GoldenHashes::load(&crate_file("tests/golden/log_hashes.json")).unwrap();
    for platform in PLATFORMS {
        let recorded: BTreeSet<String> = golden.0[platform].keys().cloned().collect();
        assert_eq!(recorded, preset_slugs(), "{platform}");
    }
}
