//! Performance-regression set: every preset gate plus fixed-seed Monte Carlo summaries,
//! compared against a committed baseline (`crates/vg-eval/regression/baseline.json`).
//!
//! Showcases (listed in the Studio) and regression presets (hidden from it) are both run.
//! A case regresses when its pass/fail outcome differs from the baseline, when a tracked
//! metric leaves its tolerance band, or (opt-in) when its wall time exceeds the budget.

use std::collections::BTreeMap;

use anyhow::Result;
use serde::{Deserialize, Serialize};

use crate::pose_reach::{LawVariant, run_pose_reach, run_pose_reach_monte_carlo};
use crate::runner::{UPSTREAM_PINS, run_scenario};
use crate::scenarios::{ScenarioCategory, ScenarioConfig, ScenarioId, list_scenarios};

/// Schema tag written into every regression report.
pub const REGRESSION_SCHEMA: &str = "vg-regression/1";

/// Trials per law variant in the fixed-seed pose-reach Monte Carlo case.
pub const REGRESSION_MC_TRIALS: usize = 10;
/// Base seed of the pose-reach Monte Carlo case.
pub const REGRESSION_MC_BASE_SEED: u64 = 1000;

/// A Monte Carlo case passes when at least one law variant reaches this success rate, i.e.
/// the task is solvable; the per-law rates are tracked as metrics.
pub const REGRESSION_MC_MIN_SUCCESS: f64 = 0.9;

/// One measured regression case.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct RegressionCase {
    /// Case identifier (scenario slug, or `mc:<scenario>`).
    pub id: String,
    /// Studio showcase or regression-only preset.
    pub category: ScenarioCategory,
    /// Seed (base seed for Monte Carlo cases).
    pub seed: u64,
    /// Outcome of the scenario's own acceptance gate.
    pub passed: bool,
    /// Host wall time of the case (ms); informational unless a wall budget is requested.
    pub wall_ms: f64,
    /// Tracked metrics, keyed by a stable name.
    pub metrics: BTreeMap<String, f64>,
}

/// Full regression report (also the baseline file format).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct RegressionReport {
    /// Always [`REGRESSION_SCHEMA`].
    pub schema: String,
    /// Upstream library pins the numbers were measured with.
    pub upstream_pins: String,
    /// Measured cases, in catalogue order.
    pub cases: Vec<RegressionCase>,
}

/// Which cases to run.
#[derive(Clone, Debug, Default)]
pub struct RegressionOptions {
    /// Only run cases whose id contains this substring.
    pub filter: Option<String>,
    /// Skip the Monte Carlo cases.
    pub skip_monte_carlo: bool,
}

/// Absolute tolerance of a metric in millimetres or degrees (`_mm`, `_deg`). The general
/// [`RegressionTolerance::abs`] would let a 0.002 mm result triple unnoticed. Linux CI and an
/// Apple M4 agree to 1e-4 on these metrics, so this leaves a tenfold margin.
pub const ABS_TOL_MM_DEG: f64 = 0.001;

/// Tolerance band for metric comparison: `|cur - base| <= abs + rel * |base|`, with `abs`
/// capped at [`ABS_TOL_MM_DEG`] for metrics in millimetres and degrees.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RegressionTolerance {
    /// Relative tolerance.
    pub rel: f64,
    /// Absolute tolerance.
    pub abs: f64,
    /// Optional wall-time budget factor: fail when `wall > factor * baseline_wall + 200 ms`.
    /// Applies to single-threaded cases only ([`wall_time_scales_with_cores`]): Monte Carlo
    /// cases run their trials on every core and the G7 object-follow presets render on every
    /// core, so their wall time measures the machine's core count rather than the code.
    pub wall_factor: Option<f64>,
}

impl Default for RegressionTolerance {
    fn default() -> Self {
        Self {
            rel: 0.02,
            abs: 0.005,
            wall_factor: None,
        }
    }
}

/// A single difference between baseline and current report.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct RegressionDiff {
    /// Case identifier.
    pub id: String,
    /// What differs (`passed`, a metric name, `wall_ms`, `missing`, `new`).
    pub field: String,
    /// Baseline value (formatted).
    pub baseline: String,
    /// Current value (formatted).
    pub current: String,
}

fn insert_opt(m: &mut BTreeMap<String, f64>, key: &str, v: Option<f64>) {
    if let Some(v) = v.filter(|v| v.is_finite()) {
        m.insert(key.to_owned(), v);
    }
}

fn scenario_case(id: ScenarioId, category: ScenarioCategory) -> Result<RegressionCase> {
    let cfg = ScenarioConfig::preset(id);
    let mut metrics = BTreeMap::new();
    let (passed, wall_ms) = if cfg.pose_reach.is_some() {
        let out = run_pose_reach(&cfg)?;
        let m = &out.report.metrics;
        metrics.insert("final_pos_err_mm".into(), m.final_pos_err_mm);
        metrics.insert("final_rot_err_deg".into(), m.final_rot_err_deg);
        insert_opt(&mut metrics, "time_to_converge_s", m.time_to_converge_s);
        metrics.insert("lost_frames".into(), m.lost_frames as f64);
        metrics.insert("fov_exit_steps".into(), m.fov_exit_steps as f64);
        (m.success, out.log.summary.total_wall_time_ms)
    } else if cfg.object_follow.is_some() {
        let out = crate::object_follow::run_object_follow(&cfg)?;
        let r = &out.report;
        metrics.insert("follow_rms_mm".into(), r.follow.rms_mm);
        metrics.insert("follow_rms_deg".into(), r.follow.rms_deg);
        metrics.insert("follow_p95_mm".into(), r.follow.p95_mm);
        metrics.insert("estimate_rms_mm".into(), r.estimate.rms_mm);
        metrics.insert("estimate_rms_deg".into(), r.estimate.rms_deg);
        insert_opt(&mut metrics, "nees_mean", r.nees_mean);
        insert_opt(&mut metrics, "lock_time_s", r.lock_time_s);
        insert_opt(&mut metrics, "reacquire_s", r.reacquire_s);
        metrics.insert("lost_after_lock".into(), r.frames.lost_after_lock as f64);
        metrics.insert("symmetry_flips".into(), r.symmetry_flips as f64);
        metrics.insert("fov_exit_steps".into(), r.fov_exit_steps as f64);
        // Cluttered scenes only (absent otherwise, so other cases keep their metrics).
        if let Some(sc) = &r.scene {
            let correct = sc.score == Some(crate::object_scene::SceneScore::FoundCorrect);
            metrics.insert("scene_found_correct".into(), f64::from(u8::from(correct)));
            metrics.insert("understand_latency_s".into(), sc.modelled_latency_s);
        }
        // Static-camera runs only (G8, ADR 0018).
        if let Some(sg) = &r.static_guide {
            metrics.insert("final_tool_mm".into(), sg.final_tool_mm);
            metrics.insert("final_tool_deg".into(), sg.final_tool_deg);
            metrics.insert("blind_fraction".into(), sg.blind_fraction);
            metrics.insert("true_blind_fraction".into(), sg.true_blind_fraction);
            insert_opt(&mut metrics, "object_pos_mm", sg.measured.map(|m| m.pos_mm));
            insert_opt(
                &mut metrics,
                "object_rot_deg",
                sg.measured.map(|m| m.rot_deg),
            );
        }
        (out.log.summary.success, out.log.summary.total_wall_time_ms)
    } else {
        let log = run_scenario(&cfg)?;
        let s = &log.summary;
        metrics.insert("cross_track_rms_mm".into(), s.cross_track_rms_mm);
        metrics.insert("cross_track_p95_mm".into(), s.cross_track_p95_mm);
        metrics.insert("yaw_rms_deg".into(), s.yaw_rms_deg);
        metrics.insert("standoff_rms_mm".into(), s.standoff_rms_mm);
        metrics.insert("tracking_coverage_pct".into(), s.tracking_coverage_pct);
        metrics.insert("final_progress_frac".into(), s.final_progress_frac);
        metrics.insert("hold_fraction".into(), s.hold_fraction);
        metrics.insert("recovery_count".into(), s.recovery_count as f64);
        insert_opt(&mut metrics, "nees_mean", s.nees_mean);
        insert_opt(
            &mut metrics,
            "uncertainty_coverage_95_pct",
            s.uncertainty_coverage_95_pct,
        );
        insert_opt(&mut metrics, "lock_time_s", s.laser.lock_time_s);
        (s.success, s.total_wall_time_ms)
    };
    Ok(RegressionCase {
        id: id.slug().to_owned(),
        category,
        seed: cfg.seed,
        passed,
        wall_ms,
        metrics,
    })
}

/// Id prefix of the Monte Carlo cases (`mc:<scenario>`).
pub const MC_CASE_PREFIX: &str = "mc:";

/// Whether the wall time of the case `id` depends on the host's core count: Monte Carlo
/// cases (trials on every core) and presets whose mesh renderer uses every core
/// (`ObjectFollowSpec::render_threads == 0`). [`compare_regression`] does not budget them.
#[must_use]
pub fn wall_time_scales_with_cores(id: &str) -> bool {
    id.starts_with(MC_CASE_PREFIX)
        || ScenarioId::from_slug(id).is_some_and(|sid| {
            ScenarioConfig::preset(sid)
                .object_follow
                .is_some_and(|spec| spec.render_threads == 0)
        })
}

fn monte_carlo_case(id: ScenarioId) -> Result<RegressionCase> {
    let cfg = ScenarioConfig::preset(id);
    let report = run_pose_reach_monte_carlo(
        &cfg,
        &LawVariant::all(),
        REGRESSION_MC_TRIALS,
        REGRESSION_MC_BASE_SEED,
    )?;
    let mut metrics = BTreeMap::new();
    for law in &report.summary {
        metrics.insert(format!("{}.success_rate", law.label), law.success_rate);
        metrics.insert(
            format!("{}.final_pos_err_p50_mm", law.label),
            law.final_pos_err_mm.p50,
        );
        metrics.insert(
            format!("{}.final_rot_err_p50_deg", law.label),
            law.final_rot_err_deg.p50,
        );
    }
    Ok(RegressionCase {
        id: format!("{MC_CASE_PREFIX}{}", id.slug()),
        category: id.category(),
        seed: REGRESSION_MC_BASE_SEED,
        passed: report
            .summary
            .iter()
            .any(|law| law.success_rate >= REGRESSION_MC_MIN_SUCCESS),
        wall_ms: report.wall_time_ms,
        metrics,
    })
}

/// Pose-reach scenarios whose fixed-seed Monte Carlo summary is part of the regression set.
pub const REGRESSION_MC_SCENARIOS: [ScenarioId; 2] = [
    ScenarioId::G1PoseReachNominal,
    ScenarioId::G1PoseReachCalibMismatch,
];

/// Run the regression set.
///
/// # Errors
/// Returns an error if any scenario fails to run (as opposed to failing its gate).
pub fn run_regression(opts: &RegressionOptions) -> Result<RegressionReport> {
    let keep = |id: &str| opts.filter.as_deref().is_none_or(|f| id.contains(f));
    let mut cases = Vec::new();
    for d in list_scenarios() {
        if keep(&d.slug) {
            cases.push(scenario_case(d.id, d.category)?);
        }
    }
    if !opts.skip_monte_carlo {
        for id in REGRESSION_MC_SCENARIOS {
            if keep(&format!("mc:{}", id.slug())) {
                cases.push(monte_carlo_case(id)?);
            }
        }
    }
    Ok(RegressionReport {
        schema: REGRESSION_SCHEMA.to_owned(),
        upstream_pins: UPSTREAM_PINS.to_owned(),
        cases,
    })
}

fn within(key: &str, base: f64, cur: f64, tol: &RegressionTolerance) -> bool {
    let abs = if key.ends_with("_mm") || key.ends_with("_deg") {
        tol.abs.min(ABS_TOL_MM_DEG)
    } else {
        tol.abs
    };
    (cur - base).abs() <= abs + tol.rel * base.abs()
}

/// Compare `current` against `baseline`. Cases absent from `current` are ignored when the
/// current run was filtered; pass `require_all = true` to report them as `missing`.
#[must_use]
pub fn compare_regression(
    baseline: &RegressionReport,
    current: &RegressionReport,
    tol: &RegressionTolerance,
    require_all: bool,
) -> Vec<RegressionDiff> {
    let mut diffs = Vec::new();
    let diff = |id: &str, field: &str, b: String, c: String| RegressionDiff {
        id: id.to_owned(),
        field: field.to_owned(),
        baseline: b,
        current: c,
    };
    for base in &baseline.cases {
        let Some(cur) = current.cases.iter().find(|c| c.id == base.id) else {
            if require_all {
                diffs.push(diff(&base.id, "missing", "present".into(), "absent".into()));
            }
            continue;
        };
        if cur.passed != base.passed {
            diffs.push(diff(
                &base.id,
                "passed",
                base.passed.to_string(),
                cur.passed.to_string(),
            ));
        }
        let keys: std::collections::BTreeSet<&String> =
            base.metrics.keys().chain(cur.metrics.keys()).collect();
        for key in keys {
            match (base.metrics.get(key), cur.metrics.get(key)) {
                (Some(&b), Some(&c)) if !within(key, b, c, tol) => {
                    diffs.push(diff(&base.id, key, format!("{b:.6}"), format!("{c:.6}")));
                }
                (Some(&b), None) => diffs.push(diff(&base.id, key, format!("{b:.6}"), "—".into())),
                (None, Some(&c)) => diffs.push(diff(&base.id, key, "—".into(), format!("{c:.6}"))),
                _ => {}
            }
        }
        if let Some(f) = tol.wall_factor
            && !wall_time_scales_with_cores(&base.id)
            && cur.wall_ms > f * base.wall_ms + 200.0
        {
            diffs.push(diff(
                &base.id,
                "wall_ms",
                format!("{:.1}", base.wall_ms),
                format!("{:.1}", cur.wall_ms),
            ));
        }
    }
    for cur in &current.cases {
        if !baseline.cases.iter().any(|b| b.id == cur.id) {
            diffs.push(diff(&cur.id, "new", "absent".into(), "present".into()));
        }
    }
    diffs
}

/// Markdown table of a regression report.
#[must_use]
pub fn format_regression_markdown(r: &RegressionReport) -> String {
    let mut out = String::from(
        "| Case | Category | Seed | Gate | Key metric | Wall (ms) |\n|---|---|---:|---|---|---:|\n",
    );
    for c in &r.cases {
        let key = ["cross_track_rms_mm", "final_pos_err_mm"]
            .iter()
            .find_map(|k| c.metrics.get(*k).map(|v| format!("{k} = {v:.4}")))
            .unwrap_or_else(|| format!("{} metrics", c.metrics.len()));
        let cat = match c.category {
            ScenarioCategory::Showcase => "showcase",
            ScenarioCategory::Regression => "regression",
        };
        out.push_str(&format!(
            "| {} | {} | {} | {} | {} | {:.1} |\n",
            c.id,
            cat,
            c.seed,
            if c.passed { "pass" } else { "fail" },
            key,
            c.wall_ms
        ));
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn case(id: &str, passed: bool, v: f64, wall: f64) -> RegressionCase {
        RegressionCase {
            id: id.to_owned(),
            category: ScenarioCategory::Regression,
            seed: 1,
            passed,
            wall_ms: wall,
            metrics: BTreeMap::from([("cross_track_rms_mm".to_owned(), v)]),
        }
    }

    fn report(cases: Vec<RegressionCase>) -> RegressionReport {
        RegressionReport {
            schema: REGRESSION_SCHEMA.to_owned(),
            upstream_pins: String::new(),
            cases,
        }
    }

    #[test]
    fn compare_flags_outcome_metric_and_wall_changes_only_outside_tolerance() {
        let base = report(vec![
            case("a", true, 0.400, 100.0),
            case("b", false, 1.0, 50.0),
        ]);
        let tol = RegressionTolerance {
            wall_factor: Some(2.0),
            ..RegressionTolerance::default()
        };
        let same = report(vec![
            case("a", true, 0.408, 150.0),
            case("b", false, 1.0, 50.0),
        ]);
        assert!(compare_regression(&base, &same, &tol, true).is_empty());

        let worse = report(vec![case("a", false, 0.500, 900.0)]);
        let d = compare_regression(&base, &worse, &tol, true);
        let fields: Vec<&str> = d.iter().map(|x| x.field.as_str()).collect();
        assert_eq!(
            fields,
            ["passed", "cross_track_rms_mm", "wall_ms", "missing"]
        );
        assert!(compare_regression(&base, &worse, &tol, false).len() == 3);
    }

    #[test]
    fn a_small_millimetre_metric_may_not_triple() {
        let tol = RegressionTolerance::default();
        assert!(!within("final_pos_err_mm", 0.0019, 0.0060, &tol));
        assert!(within("final_pos_err_mm", 0.0019, 0.0021, &tol));
        assert!(within("hold_fraction", 0.0019, 0.0060, &tol));
        assert!(!within("final_pos_err_mm", 0.0019, f64::NAN, &tol));
    }

    #[test]
    fn wall_budget_skips_the_parallel_monte_carlo_cases() {
        let tol = RegressionTolerance {
            wall_factor: Some(2.0),
            ..RegressionTolerance::default()
        };
        let base = report(vec![case("mc:g1_x", true, 0.4, 1000.0)]);
        let slow = report(vec![case("mc:g1_x", true, 0.4, 9000.0)]);
        assert!(compare_regression(&base, &slow, &tol, true).is_empty());
    }

    #[test]
    fn wall_budget_skips_the_all_core_g7_and_g8_renders_only() {
        let tol = RegressionTolerance {
            wall_factor: Some(2.0),
            ..RegressionTolerance::default()
        };
        for id in list_scenarios().iter().map(|d| d.slug.as_str()) {
            let g7 = id.starts_with("g7_") || id.starts_with("g8_");
            assert_eq!(wall_time_scales_with_cores(id), g7, "{id}");
            let base = report(vec![case(id, true, 0.4, 1000.0)]);
            let slow = report(vec![case(id, true, 0.4, 9000.0)]);
            assert_eq!(
                compare_regression(&base, &slow, &tol, true).is_empty(),
                g7,
                "{id}"
            );
        }
    }
}
