//! Multi-seed Monte Carlo benchmark harness across perturbation tiers.

use anyhow::{Result, bail};
use serde::{Deserialize, Serialize};
use vg_core::FidelityTier;

use vg_eval::run_scenario;
use vg_eval::{ScenarioConfig, ScenarioId};

/// Standard perturbation tier filter for headless benchmarks.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum BenchmarkTier {
    /// Nominal E0 analytical and E4 synthetic-image scenarios.
    Nominal,
    /// Photometric stress scenarios (low contrast, texture, glare, motion blur).
    Photometric,
    /// Timing and actuation stress scenarios (servo lag, FIFO delay, burst loss).
    Timing,
    /// All benchmark tiers combined.
    All,
}

impl BenchmarkTier {
    /// Parse tier slug (`all`, `nominal`, `photometric`, `timing`).
    pub fn parse(s: &str) -> Result<Self> {
        match s {
            "all" => Ok(Self::All),
            "nominal" => Ok(Self::Nominal),
            "photometric" => Ok(Self::Photometric),
            "timing" => Ok(Self::Timing),
            other => {
                bail!("unknown benchmark tier `{other}` (expected all|nominal|photometric|timing)")
            }
        }
    }

    fn scenarios(self) -> Vec<(BenchmarkTier, ScenarioId)> {
        let mut out = Vec::new();
        if matches!(self, Self::Nominal | Self::All) {
            out.push((Self::Nominal, ScenarioId::E0LineFollowDisturbance));
            out.push((Self::Nominal, ScenarioId::E4EyeInHandContourFollow));
        }
        if matches!(self, Self::Photometric | Self::All) {
            out.push((Self::Photometric, ScenarioId::E4HarshPhotometric));
        }
        if matches!(self, Self::Timing | Self::All) {
            out.push((Self::Timing, ScenarioId::E4ServoLagBurstLoss));
        }
        out
    }
}

/// Aggregated statistics across `n_seeds` seeded runs of a scenario.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct BenchmarkEntry {
    /// Perturbation tier.
    pub tier: BenchmarkTier,
    /// Scenario identifier slug.
    pub scenario_id: String,
    /// Evidence fidelity tier.
    pub fidelity: FidelityTier,
    /// Deterministic seeds executed.
    pub seeds: Vec<u64>,
    /// Mean cross-track RMS across seeds (mm).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mean_cross_track_rms_mm: Option<f64>,
    /// Worst-seed peak cross-track error (mm).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub worst_cross_track_max_mm: Option<f64>,
    /// Mean yaw RMS across the seeds with a yaw error (deg).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mean_yaw_rms_deg: Option<f64>,
    /// Mean joint jerk RMS across the seeds that measured it (rad/s^3).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mean_jerk_rms_rad_s3: Option<f64>,
    /// Mean observation coverage percentage across seeds. Absent in an open-loop scenario, which
    /// uses no observation.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mean_coverage_pct: Option<f64>,
    /// Total recovery events observed across seeds.
    pub total_recoveries: usize,
    /// Fraction of seeds passing the scenario's declared gate in `[0.0, 1.0]`.
    pub pass_rate: f64,
    /// Total wall execution time across all seeds (ms).
    pub total_wall_time_ms: f64,
}

/// Complete report produced by [`run_benchmark_suite`].
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct BenchmarkReport {
    /// Selected benchmark tier filter.
    pub tier: BenchmarkTier,
    /// Base seed used to derive per-run seeds.
    pub base_seed: u64,
    /// Number of deterministic seeds run per scenario.
    pub num_seeds: usize,
    /// Per-scenario aggregated entries.
    pub entries: Vec<BenchmarkEntry>,
}

/// Mean of the seeds that have a value.
fn mean(values: &[f64]) -> Option<f64> {
    (!values.is_empty()).then(|| values.iter().sum::<f64>() / values.len() as f64)
}

/// Execute multi-seed Monte Carlo evaluation over the requested `tier`.
pub fn run_benchmark_suite(
    tier: BenchmarkTier,
    num_seeds: usize,
    base_seed: u64,
) -> Result<BenchmarkReport> {
    let n = num_seeds.max(1);
    let specs = tier.scenarios();
    let mut entries = Vec::with_capacity(specs.len());

    for (entry_tier, id) in specs {
        let base_cfg = ScenarioConfig::preset(id);
        let mut seeds = Vec::with_capacity(n);
        let mut ct_rms = Vec::new();
        let mut ct_max = Vec::new();
        let mut yaw_rms = Vec::new();
        let mut jerk = Vec::new();
        let mut coverage = Vec::new();
        let mut total_recoveries = 0usize;
        let mut pass_count = 0usize;
        let mut wall_sum = 0.0;

        for k in 0..n {
            let seed = base_seed + k as u64 * 17;
            seeds.push(seed);
            let mut cfg = base_cfg.clone();
            cfg.seed = seed;
            let log = run_scenario(&cfg)?;
            let s = &log.summary;
            ct_rms.extend(s.cross_track_rms_mm);
            ct_max.extend(s.cross_track_max_mm);
            yaw_rms.extend(s.yaw_rms_deg);
            jerk.extend(s.control_jerk_rms_rad_s3);
            coverage.extend(s.tracking_coverage_pct);
            total_recoveries += s.recovery_count;
            if s.success {
                pass_count += 1;
            }
            wall_sum += s.total_wall_time_ms;
        }

        let inv_n = 1.0 / n as f64;
        entries.push(BenchmarkEntry {
            tier: entry_tier,
            scenario_id: id.slug().to_owned(),
            fidelity: base_cfg.fidelity(),
            seeds,
            mean_cross_track_rms_mm: mean(&ct_rms),
            worst_cross_track_max_mm: ct_max.iter().copied().reduce(f64::max),
            mean_yaw_rms_deg: mean(&yaw_rms),
            mean_jerk_rms_rad_s3: mean(&jerk),
            mean_coverage_pct: mean(&coverage),
            total_recoveries,
            pass_rate: pass_count as f64 * inv_n,
            total_wall_time_ms: wall_sum,
        });
    }

    Ok(BenchmarkReport {
        tier,
        base_seed,
        num_seeds: n,
        entries,
    })
}

/// Format [`BenchmarkReport`] as a GitHub-flavored Markdown summary table.
#[must_use]
pub fn format_benchmark_markdown(report: &BenchmarkReport) -> String {
    let mut out = String::from(
        "| Tier | Scenario | Fidelity | Seeds | Mean CT RMS (mm) | Worst Max (mm) | Mean Yaw RMS (deg) | Mean Jerk (rad/s^3) | Coverage | Recoveries | Pass Rate | Wall (ms) |\n|---|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|\n",
    );
    let fixed = |v: Option<f64>, decimals: usize| {
        v.map_or_else(|| "—".to_owned(), |v| format!("{v:.decimals$}"))
    };
    let opt = |v| fixed(v, 3);
    for e in &report.entries {
        out.push_str(&format!(
            "| `{:?}` | `{}` | `{:?}` | {} | {} | {} | {} | {} | {} | {} | {:.0}% | {:.1} |\n",
            e.tier,
            e.scenario_id,
            e.fidelity,
            e.num_seeds_display(),
            opt(e.mean_cross_track_rms_mm),
            opt(e.worst_cross_track_max_mm),
            opt(e.mean_yaw_rms_deg),
            fixed(e.mean_jerk_rms_rad_s3, 2),
            e.mean_coverage_pct
                .map_or_else(|| "—".to_owned(), |v| format!("{v:.1}%")),
            e.total_recoveries,
            e.pass_rate * 100.0,
            e.total_wall_time_ms,
        ));
    }
    out
}

impl BenchmarkEntry {
    fn num_seeds_display(&self) -> usize {
        self.seeds.len()
    }
}
