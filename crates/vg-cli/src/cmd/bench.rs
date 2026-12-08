//! `vg-cli bench`: multi-seed Monte Carlo benchmark across perturbation tiers.

use std::fs;
use std::path::PathBuf;

use anyhow::Result;
use clap::Args;
use vg_studies::{BenchmarkTier, format_benchmark_markdown, run_benchmark_suite};

use crate::args::parse_tier;

#[derive(Args, Debug)]
pub struct BenchArgs {
    /// Benchmark tier (`all`, `nominal`, `photometric`, `timing`).
    #[arg(long, default_value = "all", value_parser = parse_tier)]
    pub tier: BenchmarkTier,
    /// Number of deterministic seeds per scenario.
    #[arg(long, default_value_t = 3)]
    pub seeds: usize,
    /// Starting base RNG seed.
    #[arg(long, default_value_t = 500)]
    pub base_seed: u64,
    /// Optional JSON output path for the benchmark report.
    #[arg(long)]
    pub out: Option<PathBuf>,
}

pub fn run(args: BenchArgs) -> Result<()> {
    let report = run_benchmark_suite(args.tier, args.seeds, args.base_seed)?;
    println!("{}", format_benchmark_markdown(&report));
    if let Some(path) = args.out {
        fs::write(&path, serde_json::to_string_pretty(&report)?)?;
        println!("wrote {}", path.display());
    }
    Ok(())
}
