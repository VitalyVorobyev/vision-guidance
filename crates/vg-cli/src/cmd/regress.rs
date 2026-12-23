//! `vg-cli regress`: the performance-regression set against the committed baseline.

use std::fs;
use std::path::{Path, PathBuf};

use anyhow::{Context, Result, bail};
use clap::Args;
use vg_eval::golden::{GoldenHashes, PlatformHashes};
use vg_eval::{
    RegressionOptions, RegressionReport, RegressionTolerance, compare_regression,
    format_regression_markdown, run_regression, shard_cases,
};

#[derive(Args, Debug)]
pub struct RegressArgs {
    /// Compare with the baseline and the golden log hashes and exit non-zero on any
    /// difference. Runs the single-threaded cases on all cores, so their wall times are upper
    /// bounds; a case over its `--wall-factor` budget is measured again on its own.
    #[arg(long, conflicts_with = "bless")]
    pub check: bool,
    /// Overwrite the baseline and this platform's golden log hashes with this run (full runs
    /// only, release build expected).
    #[arg(long)]
    pub bless: bool,
    /// Only run cases whose id contains this substring.
    #[arg(long)]
    pub filter: Option<String>,
    /// Skip the Monte Carlo cases.
    #[arg(long)]
    pub skip_mc: bool,
    /// With `--check`: run only part K of N, written `K/N`. Each case is in exactly one part,
    /// and a case missing from its part fails the check.
    #[arg(long, value_name = "K/N", value_parser = parse_shard, requires = "check",
          conflicts_with_all = ["filter", "skip_mc"])]
    pub shard: Option<(usize, usize)>,
    /// Baseline file.
    #[arg(long, default_value = "crates/vg-eval/regression/baseline.json")]
    pub baseline: PathBuf,
    /// Golden log hashes, per platform.
    #[arg(long, default_value = "crates/vg-eval/tests/golden/log_hashes.json")]
    pub hashes: PathBuf,
    /// With `--check`: do not compare the golden log hashes. For work on a platform that has
    /// none recorded, where the check fails otherwise.
    #[arg(long, requires = "check")]
    pub skip_hashes: bool,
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

fn parse_shard(s: &str) -> Result<(usize, usize), String> {
    let err = || format!("`{s}` is not of the form K/N");
    let (k, n) = s.split_once('/').ok_or_else(err)?;
    Ok((k.parse().map_err(|_| err())?, n.parse().map_err(|_| err())?))
}

pub fn run(args: RegressArgs) -> Result<()> {
    let RegressArgs {
        check,
        bless,
        filter,
        skip_mc,
        shard,
        baseline,
        hashes,
        skip_hashes,
        rel_tol,
        abs_tol,
        wall_factor,
        out,
    } = args;
    if bless && (filter.is_some() || skip_mc) {
        bail!("--bless needs a full run (no --filter / --skip-mc)");
    }
    let base: Option<RegressionReport> = if check {
        let text = fs::read_to_string(&baseline)
            .with_context(|| format!("read baseline {}", baseline.display()))?;
        Some(serde_json::from_str(&text)?)
    } else {
        None
    };
    let only = match (&base, shard) {
        (Some(base), Some((k, n))) => Some(shard_cases(base, k, n)?),
        _ => None,
    };
    let opts = RegressionOptions {
        filter,
        skip_monte_carlo: skip_mc,
        only,
        parallel: check,
    };
    let mut run = run_regression(&opts)?;
    let mut diffs = Vec::new();
    let mut not_repeated = Vec::new();
    if let Some(base) = &base {
        let tol = RegressionTolerance {
            rel: rel_tol,
            abs: abs_tol,
            wall_factor,
        };
        diffs = compare_regression(base, &run.report, &tol, &opts);
        let slow: Vec<String> = diffs
            .iter()
            .filter(|d| d.field == "wall_ms")
            .map(|d| d.id.clone())
            .collect();
        for id in &slow {
            if let Err(e) = run.remeasure(id) {
                not_repeated.push(format!("{e:#}"));
            }
        }
        if !slow.is_empty() {
            println!("measured again on their own: {}\n", slow.join(", "));
            diffs = compare_regression(base, &run.report, &tol, &opts);
        }
    }
    print!("{}", format_regression_markdown(&run.report));
    let json = serde_json::to_string_pretty(&run.report)?;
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
        GoldenHashes::load(&hashes)?.bless(&hashes, run.log_hashes)?;
        println!(
            "blessed {} for {}",
            hashes.display(),
            GoldenHashes::platform_key()
        );
    } else if check {
        if diffs.is_empty() {
            println!(
                "\nregression check: {} cases match the baseline",
                run.report.cases.len()
            );
        } else {
            println!("\n| Case | Field | Baseline | Current |\n|---|---|---:|---:|");
            for d in &diffs {
                println!(
                    "| {} | {} | {} | {} |",
                    d.id, d.field, d.baseline, d.current
                );
            }
        }
        let hash_diffs = if skip_hashes {
            println!("golden log hashes: NOT CHECKED (--skip-hashes)");
            0
        } else {
            check_hashes(&hashes, &run.log_hashes, &opts)?
        };
        for e in &not_repeated {
            println!("not repeatable: {e}");
        }
        if !diffs.is_empty() || hash_diffs > 0 || !not_repeated.is_empty() {
            bail!(
                "regression check failed: {} metric difference(s), {hash_diffs} golden hash difference(s), {} case(s) not repeatable",
                diffs.len(),
                not_repeated.len()
            );
        }
    }
    Ok(())
}

/// Compare the golden log hashes of a run with the recorded ones and return the number of
/// differences; a platform without recorded hashes is one. The measured values are printed with
/// the differences, so that they can be copied into the file.
fn check_hashes(path: &Path, current: &PlatformHashes, opts: &RegressionOptions) -> Result<usize> {
    if current.is_empty() {
        println!("golden log hashes: none to check, no preset ran");
        return Ok(0);
    }
    let key = GoldenHashes::platform_key();
    let diffs = GoldenHashes::load(path)?.compare(current, |slug| opts.selects(slug));
    if diffs.is_empty() {
        println!(
            "golden log hashes: {} presets match on {key}",
            current.len()
        );
    } else {
        println!(
            "golden log hashes differ on {key}:\n{}\nmeasured hashes for \"{key}\":\n{}",
            diffs.join("\n"),
            serde_json::to_string_pretty(current)?
        );
    }
    Ok(diffs.len())
}

#[cfg(test)]
mod tests {
    use std::collections::BTreeMap;

    use vg_eval::golden::RunHashes;

    use super::*;

    #[test]
    fn a_platform_without_recorded_hashes_fails_the_check() {
        let current = PlatformHashes::from([(
            "e0_pbvs_converge".to_owned(),
            RunHashes {
                motion: "1".to_owned(),
                rest: "2".to_owned(),
            },
        )]);
        let path = std::env::temp_dir().join(format!("vg-hashes-{}.json", std::process::id()));
        let check = |golden: &GoldenHashes| {
            fs::write(&path, serde_json::to_string(golden).unwrap()).unwrap();
            check_hashes(&path, &current, &RegressionOptions::default()).unwrap()
        };
        let platform = |key: String| GoldenHashes(BTreeMap::from([(key, current.clone())]));
        assert_eq!(check(&platform(GoldenHashes::platform_key())), 0);
        assert_eq!(check(&platform("no-such-platform".to_owned())), 1);
        fs::remove_file(&path).unwrap();
    }
}
