//! `vg-cli regress`: the performance-regression set against the committed baseline.

use std::fs;
use std::path::PathBuf;

use anyhow::{Context, Result, bail};
use clap::Args;
use vg_eval::{
    RegressionOptions, RegressionReport, RegressionTolerance, compare_regression,
    format_regression_markdown, run_regression,
};

#[derive(Args, Debug)]
pub struct RegressArgs {
    /// Compare against the baseline and exit non-zero on any difference.
    #[arg(long, conflicts_with = "bless")]
    pub check: bool,
    /// Overwrite the baseline with this run (full runs only, release build expected).
    #[arg(long)]
    pub bless: bool,
    /// Only run cases whose id contains this substring.
    #[arg(long)]
    pub filter: Option<String>,
    /// Skip the Monte Carlo cases.
    #[arg(long)]
    pub skip_mc: bool,
    /// Baseline file.
    #[arg(long, default_value = "crates/vg-eval/regression/baseline.json")]
    pub baseline: PathBuf,
    /// Relative metric tolerance.
    #[arg(long, default_value_t = 0.02)]
    pub rel_tol: f64,
    /// Absolute metric tolerance.
    #[arg(long, default_value_t = 0.005)]
    pub abs_tol: f64,
    /// Fail when a case's wall time exceeds `factor * baseline + 200 ms` (not applied to the
    /// cases that run on every core: Monte Carlo and the G7 renders).
    #[arg(long)]
    pub wall_factor: Option<f64>,
    /// Also write the full report as JSON.
    #[arg(long)]
    pub out: Option<PathBuf>,
}

pub fn run(args: RegressArgs) -> Result<()> {
    let RegressArgs {
        check,
        bless,
        filter,
        skip_mc,
        baseline,
        rel_tol,
        abs_tol,
        wall_factor,
        out,
    } = args;
    if bless && (filter.is_some() || skip_mc) {
        bail!("--bless needs a full run (no --filter / --skip-mc)");
    }
    let report = run_regression(&RegressionOptions {
        filter: filter.clone(),
        skip_monte_carlo: skip_mc,
    })?;
    print!("{}", format_regression_markdown(&report));
    let json = serde_json::to_string_pretty(&report)?;
    if let Some(path) = out {
        fs::write(&path, format!("{json}\n"))?;
        println!("wrote {}", path.display());
    }
    if bless {
        if let Some(dir) = baseline.parent() {
            fs::create_dir_all(dir)?;
        }
        fs::write(&baseline, format!("{json}\n"))?;
        println!("blessed {}", baseline.display());
    } else if check {
        let base: RegressionReport = serde_json::from_str(
            &fs::read_to_string(&baseline)
                .with_context(|| format!("read baseline {}", baseline.display()))?,
        )?;
        let tol = RegressionTolerance {
            rel: rel_tol,
            abs: abs_tol,
            wall_factor,
        };
        let full = filter.is_none() && !skip_mc;
        let diffs = compare_regression(&base, &report, &tol, full);
        if diffs.is_empty() {
            println!(
                "\nregression check: {} cases match the baseline",
                report.cases.len()
            );
        } else {
            println!("\n| Case | Field | Baseline | Current |\n|---|---|---:|---:|");
            for d in &diffs {
                println!(
                    "| {} | {} | {} | {} |",
                    d.id, d.field, d.baseline, d.current
                );
            }
            bail!("regression check failed: {} difference(s)", diffs.len());
        }
    }
    Ok(())
}
