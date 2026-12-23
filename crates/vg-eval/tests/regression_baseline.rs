//! What the committed regression files may contain. `vg-cli regress --check` only compares a run
//! with them, so without this test a failing gate could be blessed into the baseline.

use std::collections::BTreeSet;
use std::path::PathBuf;

use vg_eval::golden::GoldenHashes;
use vg_eval::regression::{MC_CASE_PREFIX, REGRESSION_MC_SCENARIOS};
use vg_eval::{RegressionReport, ScenarioConfig, ScenarioId, list_scenarios, run_scenario};

/// Presets that show a failure on purpose.
const FAIL_BY_DESIGN: [ScenarioId; 3] = [
    // Laser-plane error that nothing corrects: the tool holds the seam, 16 mm too far away.
    ScenarioId::E5LaserCalibMismatch,
    // Default PBVS law under a hand-eye error; the Monte Carlo case shows the laws that pass.
    ScenarioId::G1PoseReachCalibMismatch,
    // Does not start: a second part has the same geometry. The proposal presets resolve it.
    ScenarioId::G7ClutterClassical,
];

/// A preset that fails because of a defect that is not fixed yet.
struct KnownDefect {
    id: ScenarioId,
    /// Every limit that is exceeded.
    exceeded: &'static [Exceeded],
    cause: &'static str,
}

struct Exceeded {
    /// Name in the failure reason and in the baseline.
    metric: &'static str,
    /// Value when the defect was recorded.
    recorded: f64,
    limit: f64,
}

const fn exceeded(metric: &'static str, recorded: f64, limit: f64) -> Exceeded {
    Exceeded {
        metric,
        recorded,
        limit,
    }
}

/// Unlike [`FAIL_BY_DESIGN`] these should pass. Remove an entry when its preset does.
const KNOWN_DEFECTS: [KnownDefect; 3] = [
    KnownDefect {
        id: ScenarioId::E5CurvedSurfaceSeam,
        exceeded: &[exceeded("normal_rms_deg", 3.642, 3.5)],
        cause: "for the first 14 mm the camera's x axis stands in for the seam direction, not \
                marked as unknown, so the tool does not turn with the panel until 1.0 s; after \
                that it turns too late, because the normal comes from the seam already passed and \
                there is no feedforward for it",
    },
    KnownDefect {
        id: ScenarioId::E5VariableGapAdaptiveSpeed,
        exceeded: &[exceeded("yaw_rms_deg", 7.042, 4.5)],
        cause: "the first 14 mm of seam get the camera's x axis as their direction, not marked \
                as unknown, and the tool, 18 mm behind the stripe, steers by those samples until \
                about 1.1 s while the seam turns by 16 degrees",
    },
    KnownDefect {
        id: ScenarioId::E5SpatterAndMovingSeam,
        exceeded: &[
            exceeded("cross_track_rms_mm", 2.966, 1.65),
            exceeded("yaw_rms_deg", 8.636, 3.5),
        ],
        cause: "the seam heading is fitted to history points that are fixed in the world while \
                the seam moves sideways, which turns the fitted line away from the seam",
    },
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
fn every_baseline_case_passes_except_the_listed_ones() {
    let text = std::fs::read_to_string(crate_file("regression/baseline.json")).unwrap();
    let baseline: RegressionReport = serde_json::from_str(&text).unwrap();

    let failing: BTreeSet<&str> = baseline
        .cases
        .iter()
        .filter(|c| !c.passed)
        .map(|c| c.id.as_str())
        .collect();
    let listed: BTreeSet<&str> = FAIL_BY_DESIGN
        .iter()
        .chain(KNOWN_DEFECTS.iter().map(|d| &d.id))
        .map(|id| id.slug())
        .collect();
    assert_eq!(failing, listed, "failing cases in the baseline");
    let explained: BTreeSet<String> = list_scenarios()
        .into_iter()
        .filter(|d| d.known_failure.is_some())
        .map(|d| d.slug)
        .collect();
    assert!(
        explained.iter().map(String::as_str).eq(listed),
        "the catalogue says of other scenarios that they fail: {explained:?}"
    );

    let mut expected = preset_slugs();
    expected.extend(REGRESSION_MC_SCENARIOS.map(|id| format!("{MC_CASE_PREFIX}{}", id.slug())));
    let recorded: BTreeSet<String> = baseline.cases.iter().map(|c| c.id.clone()).collect();
    assert_eq!(recorded, expected, "cases in the baseline");
}

/// Runs the presets, so a fix or a worse result shows here without a new baseline.
#[test]
fn a_known_defect_still_exceeds_its_limits_by_the_recorded_amount() {
    for d in KNOWN_DEFECTS {
        let slug = d.id.slug();
        let gate = ScenarioConfig::preset(d.id).gate;
        let s = run_scenario(&ScenarioConfig::preset(d.id)).unwrap().summary;
        assert!(
            !s.success,
            "{slug} passes now: remove it from KNOWN_DEFECTS ({})",
            d.cause
        );
        let reasons = &s.failure_reasons;
        assert_eq!(reasons.len(), d.exceeded.len(), "{slug}: {reasons:?}");
        for (reason, e) in reasons.iter().zip(d.exceeded) {
            assert!(reason.starts_with(e.metric), "{slug}: {reason}");
            let (measured, limit) = match e.metric {
                "cross_track_rms_mm" => (s.cross_track_rms_mm, gate.max_cross_track_rms_mm),
                "yaw_rms_deg" => (s.yaw_rms_deg, gate.max_yaw_rms_deg),
                "normal_rms_deg" => (s.laser.normal_rms_deg, gate.max_normal_rms_deg),
                other => panic!("{slug}: no such metric {other}"),
            };
            assert_eq!(limit, Some(e.limit), "{slug}");
            let measured = measured.unwrap();
            assert!(
                (measured / e.recorded - 1.0).abs() < 0.02,
                "{slug}: {} {measured:.3}, recorded {} ({})",
                e.metric,
                e.recorded,
                d.cause
            );
        }
    }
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
