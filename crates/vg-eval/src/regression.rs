//! Performance-regression set: every preset gate plus fixed-seed Monte Carlo summaries,
//! compared against a committed baseline (`crates/vg-eval/regression/baseline.json`).
//!
//! Showcases (listed in the Studio) and regression presets (hidden from it) are both run.
//! A case regresses when its pass/fail outcome differs from the baseline, when a tracked
//! metric leaves its tolerance band, or (opt-in) when its wall time exceeds the budget.
//! Each preset runs once and that run also yields its golden log hash ([`crate::golden`]).

use std::collections::{BTreeMap, BTreeSet};
use std::sync::Mutex;
use std::sync::atomic::{AtomicUsize, Ordering};

use anyhow::{Context, Result, ensure};
use serde::{Deserialize, Serialize};

use vg_sim::Cell;

use crate::golden::{PlatformHashes, RunHashes, ScenarioRun};
use crate::image_runner::run_e2_contour_suite;
use crate::pose_reach::{LawVariant, run_pose_reach_monte_carlo};
use crate::runner::UPSTREAM_PINS;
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

/// Which cases to run, and how.
#[derive(Clone, Debug, Default)]
pub struct RegressionOptions {
    /// Only run cases whose id contains this substring.
    pub filter: Option<String>,
    /// Skip the Monte Carlo cases.
    pub skip_monte_carlo: bool,
    /// Only run these cases, e.g. one shard of the set ([`shard_cases`]).
    pub only: Option<BTreeSet<String>>,
    /// Run the single-threaded cases on all cores at once. Results are the same, but wall times
    /// are then upper bounds: confirm a case that exceeds its budget with
    /// [`RegressionRun::remeasure`]. The cases that use every core themselves
    /// ([`wall_time_scales_with_cores`]) always run one after another.
    pub parallel: bool,
}

impl RegressionOptions {
    /// Whether these options run the case `id`.
    #[must_use]
    pub fn selects(&self, id: &str) -> bool {
        self.filter.as_deref().is_none_or(|f| id.contains(f))
            && !(self.skip_monte_carlo && id.starts_with(MC_CASE_PREFIX))
            && self.only.as_ref().is_none_or(|ids| ids.contains(id))
    }
}

/// A measured regression set with the golden log hash of every preset in it.
#[derive(Clone, Debug)]
pub struct RegressionRun {
    /// Measured cases.
    pub report: RegressionReport,
    /// Golden log hashes per preset (Monte Carlo cases have none).
    pub log_hashes: PlatformHashes,
}

impl RegressionRun {
    /// Run the case `id` again with nothing beside it and take over its wall time. The outcome,
    /// metrics and hash stay those of the first run.
    ///
    /// # Errors
    /// Returns an error if the case is not part of this run, fails to run, or gives another
    /// outcome, metric or golden log hash than the first time. The first measurement then stays
    /// as it was.
    pub fn remeasure(&mut self, id: &str) -> Result<()> {
        let job = all_jobs()
            .into_iter()
            .find(|j| j.id == id)
            .with_context(|| format!("no regression case {id}"))?;
        let (case, hash) = job.run()?;
        self.take_wall_time(&case, hash.as_ref())
    }

    /// Take over the wall time of `again`, a second run of a case of this set.
    fn take_wall_time(&mut self, again: &RegressionCase, hash: Option<&RunHashes>) -> Result<()> {
        let id = &again.id;
        let first = self
            .report
            .cases
            .iter_mut()
            .find(|c| c.id == *id)
            .with_context(|| format!("case {id} is not part of this run"))?;
        let same = RegressionCase {
            wall_ms: first.wall_ms,
            ..again.clone()
        };
        ensure!(
            *first == same,
            "{id}: a second run gave another result\n  first:  {first:?}\n  second: {again:?}"
        );
        let first_hash = self.log_hashes.get(id);
        ensure!(
            first_hash == hash,
            "{id}: a second run gave another golden log hash: {first_hash:?}, then {hash:?}"
        );
        first.wall_ms = again.wall_ms;
        Ok(())
    }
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

/// Metrics of one preset run in `cell` and its golden log hashes.
fn scenario_case(
    cell: &Cell,
    id: ScenarioId,
    category: ScenarioCategory,
) -> Result<(RegressionCase, RunHashes)> {
    let cfg = ScenarioConfig::preset(id);
    let run = ScenarioRun::run(cell, &cfg)?;
    let summary = &run.log().summary;
    let mut metrics = BTreeMap::new();
    let mut passed = summary.success;
    if let ScenarioRun::PoseReach(out) = &run {
        let m = &out.report.metrics;
        metrics.insert("final_pos_err_mm".into(), m.final_pos_err_mm);
        metrics.insert("final_rot_err_deg".into(), m.final_rot_err_deg);
        insert_opt(&mut metrics, "time_to_converge_s", m.time_to_converge_s);
        metrics.insert("lost_frames".into(), m.lost_frames as f64);
        metrics.insert("fov_exit_steps".into(), m.fov_exit_steps as f64);
        passed = m.success;
    } else if let ScenarioRun::ObjectFollow(out) = &run {
        let r = &out.report;
        for (key, value) in [
            ("follow_rms_mm", r.follow.map(|e| e.rms_mm)),
            ("follow_rms_deg", r.follow.map(|e| e.rms_deg)),
            ("follow_p95_mm", r.follow.map(|e| e.p95_mm)),
            ("estimate_rms_mm", r.estimate.map(|e| e.rms_mm)),
            ("estimate_rms_deg", r.estimate.map(|e| e.rms_deg)),
            ("symmetry_flips", r.symmetry_flips.map(|n| n as f64)),
            ("fov_exit_steps", r.fov_exit_steps.map(|n| n as f64)),
        ] {
            insert_opt(&mut metrics, key, value);
        }
        insert_opt(&mut metrics, "nees_mean", r.nees_mean);
        insert_opt(&mut metrics, "lock_time_s", r.lock_time_s);
        insert_opt(&mut metrics, "reacquire_s", r.reacquire_s);
        metrics.insert("lost_after_lock".into(), r.frames.lost_after_lock as f64);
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
            let left = sg.tool_without_joint_error;
            insert_opt(
                &mut metrics,
                "tool_without_joint_error_mm",
                left.map(|t| t.pos_mm),
            );
            insert_opt(
                &mut metrics,
                "tool_without_joint_error_deg",
                left.map(|t| t.rot_deg),
            );
            insert_opt(&mut metrics, "blind_fraction", sg.blind_fraction);
            insert_opt(&mut metrics, "true_blind_fraction", sg.true_blind_fraction);
            insert_opt(&mut metrics, "object_pos_mm", sg.measured.map(|m| m.pos_mm));
            insert_opt(
                &mut metrics,
                "object_rot_deg",
                sg.measured.map(|m| m.rot_deg),
            );
        }
    } else {
        let s = summary;
        insert_opt(&mut metrics, "cross_track_rms_mm", s.cross_track_rms_mm);
        insert_opt(&mut metrics, "cross_track_p95_mm", s.cross_track_p95_mm);
        insert_opt(&mut metrics, "yaw_rms_deg", s.yaw_rms_deg);
        insert_opt(&mut metrics, "tilt_rms_deg", s.tilt_rms_deg);
        insert_opt(&mut metrics, "standoff_rms_mm", s.standoff_rms_mm);
        insert_opt(
            &mut metrics,
            "tracking_coverage_pct",
            s.tracking_coverage_pct,
        );
        insert_opt(&mut metrics, "final_progress_frac", s.final_progress_frac);
        metrics.insert("hold_fraction".into(), s.hold_fraction);
        metrics.insert("recovery_count".into(), s.recovery_count as f64);
        insert_opt(&mut metrics, "nees_mean", s.nees_mean);
        insert_opt(
            &mut metrics,
            "uncertainty_coverage_95_pct",
            s.uncertainty_coverage_95_pct,
        );
        insert_opt(&mut metrics, "lock_time_s", s.laser.lock_time_s);
        insert_opt(&mut metrics, "normal_rms_deg", s.laser.normal_rms_deg);
    }
    if id == ScenarioId::E2UnknownContourSuite {
        // The run traces the outline of one part, the kidney. The case also needs the outlines of
        // all four parts of `vg-cli e2-suite`, of which the kidney is one.
        passed &= run_e2_contour_suite(cell, cfg.seed)?.success;
    }
    let case = RegressionCase {
        id: id.slug().to_owned(),
        category,
        seed: cfg.seed,
        passed,
        wall_ms: summary.total_wall_time_ms,
        metrics,
    };
    Ok((case, run.golden_hashes()?))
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
                .object_follow()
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

/// One case to run.
struct Job {
    id: String,
    scenario: ScenarioId,
    monte_carlo: bool,
}

impl Job {
    /// The measured case, with the golden log hash of a preset.
    fn run(&self) -> Result<(RegressionCase, Option<RunHashes>)> {
        if self.monte_carlo {
            return Ok((monte_carlo_case(self.scenario)?, None));
        }
        let cell = ScenarioConfig::preset(self.scenario).own_cell()?;
        let (case, hash) = scenario_case(cell, self.scenario, self.scenario.category())?;
        Ok((case, Some(hash)))
    }
}

/// Every regression case, in catalogue order.
fn all_jobs() -> Vec<Job> {
    let presets = list_scenarios().into_iter().map(|d| Job {
        id: d.slug,
        scenario: d.id,
        monte_carlo: false,
    });
    let monte_carlo = REGRESSION_MC_SCENARIOS.into_iter().map(|id| Job {
        id: format!("{MC_CASE_PREFIX}{}", id.slug()),
        scenario: id,
        monte_carlo: true,
    });
    presets.chain(monte_carlo).collect()
}

/// Cores assumed when shards are balanced: single-threaded cases share them.
const SHARD_CORES: f64 = 4.0;

/// The cases of shard `index` (from 1) of `count`, for machines that split the set.
///
/// Every case that the code defines or `baseline` records is in exactly one shard, so a case
/// missing from either side is reported by the shard that holds it. The split puts the case
/// with the longest baseline wall time first, always into the shard with the least time so far.
///
/// # Errors
/// Returns an error unless `1 <= index <= count`.
pub fn shard_cases(
    baseline: &RegressionReport,
    index: usize,
    count: usize,
) -> Result<BTreeSet<String>> {
    ensure!(
        (1..=count).contains(&index),
        "no shard {index} of {count}: shards are numbered from 1"
    );
    // A case that the baseline does not know has no measured time.
    let mut cost: BTreeMap<String, f64> = all_jobs().into_iter().map(|j| (j.id, 0.0)).collect();
    for case in &baseline.cases {
        let share = if wall_time_scales_with_cores(&case.id) {
            1.0
        } else {
            1.0 / SHARD_CORES
        };
        cost.insert(case.id.clone(), case.wall_ms * share);
    }
    let mut by_cost: Vec<(String, f64)> = cost.into_iter().collect();
    by_cost.sort_by(|a, b| b.1.total_cmp(&a.1).then_with(|| a.0.cmp(&b.0)));

    let mut shards = vec![(0.0_f64, BTreeSet::new()); count];
    for (id, ms) in by_cost {
        let shortest = shards
            .iter_mut()
            .min_by(|a, b| a.0.total_cmp(&b.0))
            .context("at least one shard")?;
        shortest.0 += ms;
        shortest.1.insert(id);
    }
    Ok(shards.swap_remove(index - 1).1)
}

/// Run the cases that `opts` selects.
///
/// # Errors
/// Returns an error if any scenario fails to run (as opposed to failing its gate).
pub fn run_regression(opts: &RegressionOptions) -> Result<RegressionRun> {
    let jobs: Vec<Job> = all_jobs()
        .into_iter()
        .filter(|j| opts.selects(&j.id))
        .collect();
    let mut results = BTreeMap::new();
    if opts.parallel {
        let single: Vec<usize> = (0..jobs.len())
            .filter(|&i| !wall_time_scales_with_cores(&jobs[i].id))
            .collect();
        let workers = std::thread::available_parallelism().map_or(1, std::num::NonZero::get);
        let next = AtomicUsize::new(0);
        let done = Mutex::new(BTreeMap::new());
        std::thread::scope(|scope| {
            for _ in 0..workers.min(single.len()) {
                scope.spawn(|| {
                    while let Some(&i) = single.get(next.fetch_add(1, Ordering::Relaxed)) {
                        let result = jobs[i].run();
                        done.lock().expect("no worker panicked").insert(i, result);
                    }
                });
            }
        });
        results = done.into_inner().expect("no worker panicked");
    }
    let mut cases = Vec::with_capacity(jobs.len());
    let mut log_hashes = PlatformHashes::new();
    for (i, job) in jobs.iter().enumerate() {
        let (case, hash) = results.remove(&i).unwrap_or_else(|| job.run())?;
        if let Some(hash) = hash {
            log_hashes.insert(job.id.clone(), hash);
        }
        cases.push(case);
    }
    Ok(RegressionRun {
        report: RegressionReport {
            schema: REGRESSION_SCHEMA.to_owned(),
            upstream_pins: UPSTREAM_PINS.to_owned(),
            cases,
        },
        log_hashes,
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

/// Compare `current`, measured with `opts`, against `baseline`. A baseline case that `opts`
/// selects but `current` does not hold is reported as `missing`.
#[must_use]
pub fn compare_regression(
    baseline: &RegressionReport,
    current: &RegressionReport,
    tol: &RegressionTolerance,
    opts: &RegressionOptions,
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
            if opts.selects(&base.id) {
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
        let keys: BTreeSet<&String> = base.metrics.keys().chain(cur.metrics.keys()).collect();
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
        let all = RegressionOptions::default();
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
        assert!(compare_regression(&base, &same, &tol, &all).is_empty());

        let worse = report(vec![case("a", false, 0.500, 900.0)]);
        let d = compare_regression(&base, &worse, &tol, &all);
        let fields: Vec<&str> = d.iter().map(|x| x.field.as_str()).collect();
        assert_eq!(
            fields,
            ["passed", "cross_track_rms_mm", "wall_ms", "missing"]
        );
        // A run that does not select `b` does not miss it; one that selects it does.
        let only = |f: &str| RegressionOptions {
            filter: Some(f.to_owned()),
            ..RegressionOptions::default()
        };
        assert_eq!(compare_regression(&base, &worse, &tol, &only("a")).len(), 3);
        let none = report(vec![]);
        assert_eq!(compare_regression(&base, &none, &tol, &only("b")).len(), 1);
    }

    /// The E2 case fails if the outlines of the suite are not accurate enough, although its run
    /// passes. Here the overhead camera hangs so high that a pixel covers several times as much of
    /// the table.
    #[test]
    fn the_e2_case_needs_the_outlines_of_all_four_parts() {
        let id = ScenarioId::E2UnknownContourSuite;
        let cell = Cell::built_in();
        let set = cell.assumed_calibration().unwrap();
        let camera = set.external_camera().unwrap();
        let raised = |factor: f64| {
            let mut table_se3_camera =
                set.world_se3_table().unwrap().inverse() * camera.parent_se3_camera;
            table_se3_camera.translation.z *= factor;
            cell.with_external_camera(&vg_sim::ExternalCameraOverride {
                params: camera.params.clone(),
                resolution: camera.resolution,
                table_se3_camera,
            })
            .unwrap()
        };
        for (factor, passes) in [(1.0, true), (3.0, false)] {
            let cell = raised(factor);
            let run = ScenarioRun::run(&cell, &ScenarioConfig::preset(id)).unwrap();
            assert!(run.log().summary.success, "the run, at {factor}");
            let (case, _) = scenario_case(&cell, id, id.category()).unwrap();
            assert_eq!(case.passed, passes, "the case, at {factor}");
        }
    }

    /// Measuring a slow case again must not hide what its first run found.
    #[test]
    fn a_second_run_only_replaces_the_wall_time() {
        let hash = RunHashes {
            motion: "00ff".to_owned(),
            rest: "1234".to_owned(),
        };
        let first = RegressionRun {
            report: report(vec![
                case("a", false, 0.5, 900.0),
                case("b", true, 1.0, 5.0),
            ]),
            log_hashes: BTreeMap::from([("a".to_owned(), hash.clone())]),
        };

        let mut run = first.clone();
        run.take_wall_time(&case("a", false, 0.5, 100.0), Some(&hash))
            .unwrap();
        assert_eq!(run.report.cases[0], case("a", false, 0.5, 100.0));
        assert_eq!(run.report.cases[1], first.report.cases[1]);
        run.take_wall_time(&case("b", true, 1.0, 4.0), None)
            .unwrap();
        assert_eq!(run.report.cases[1].wall_ms, 4.0);

        let other = RunHashes {
            rest: "ffff".to_owned(),
            ..hash.clone()
        };
        for (what, again, hash) in [
            ("outcome", case("a", true, 0.5, 100.0), Some(&hash)),
            ("metric", case("a", false, 0.4, 100.0), Some(&hash)),
            ("hash", case("a", false, 0.5, 100.0), Some(&other)),
            ("no hash", case("a", false, 0.5, 100.0), None),
            ("unknown case", case("c", false, 0.5, 100.0), None),
        ] {
            let mut run = first.clone();
            let err = run.take_wall_time(&again, hash).expect_err(what);
            assert!(err.to_string().contains(&again.id), "{what}: {err}");
            assert_eq!(run.report, first.report, "{what}");
        }
    }

    /// However many shards CI uses, each case of the code and of the baseline is in exactly one,
    /// and the shard that holds a case missing from the run reports it.
    #[test]
    fn every_case_is_in_exactly_one_shard() {
        let mut base: RegressionReport =
            serde_json::from_str(include_str!("../regression/baseline.json")).unwrap();
        base.cases.push(case("removed_preset", true, 0.4, 100.0));
        base.cases.retain(|c| c.id != "e0_pbvs_converge"); // a preset without a baseline
        let mut expected: BTreeSet<String> = all_jobs().into_iter().map(|j| j.id).collect();
        expected.insert("removed_preset".to_owned());

        for count in 1..=5 {
            let shards: Vec<BTreeSet<String>> = (1..=count)
                .map(|i| shard_cases(&base, i, count).unwrap())
                .collect();
            let total: usize = shards.iter().map(BTreeSet::len).sum();
            let union: BTreeSet<String> = shards.iter().flatten().cloned().collect();
            assert_eq!(union, expected, "{count} shards");
            assert_eq!(total, expected.len(), "{count} shards overlap");

            let nothing_ran = report(vec![]);
            let missing: usize = shards
                .into_iter()
                .map(|only| {
                    let opts = RegressionOptions {
                        only: Some(only),
                        ..RegressionOptions::default()
                    };
                    let tol = RegressionTolerance::default();
                    compare_regression(&base, &nothing_ran, &tol, &opts).len()
                })
                .sum();
            assert_eq!(missing, base.cases.len(), "{count} shards");
        }
        assert!(shard_cases(&base, 0, 2).is_err());
        assert!(shard_cases(&base, 3, 2).is_err());
    }

    /// Running the cheap analytical presets at once gives the metrics and hashes of running
    /// them alone, in the same order.
    #[test]
    fn a_parallel_run_measures_the_same_cases() {
        let opts = |parallel| RegressionOptions {
            filter: Some("e0_".to_owned()),
            parallel,
            ..RegressionOptions::default()
        };
        let strip = |mut run: RegressionRun| {
            for c in &mut run.report.cases {
                c.wall_ms = 0.0;
            }
            (run.report, run.log_hashes)
        };
        let alone = strip(run_regression(&opts(false)).unwrap());
        assert_eq!(alone.0.cases.len(), 5);
        assert_eq!(alone.1.len(), 5);
        assert_eq!(alone, strip(run_regression(&opts(true)).unwrap()));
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
        let all = RegressionOptions::default();
        let tol = RegressionTolerance {
            wall_factor: Some(2.0),
            ..RegressionTolerance::default()
        };
        let base = report(vec![case("mc:g1_x", true, 0.4, 1000.0)]);
        let slow = report(vec![case("mc:g1_x", true, 0.4, 9000.0)]);
        assert!(compare_regression(&base, &slow, &tol, &all).is_empty());
    }

    #[test]
    fn wall_budget_skips_the_all_core_g7_and_g8_renders_only() {
        let all = RegressionOptions::default();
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
                compare_regression(&base, &slow, &tol, &all).is_empty(),
                g7,
                "{id}"
            );
        }
    }
}
