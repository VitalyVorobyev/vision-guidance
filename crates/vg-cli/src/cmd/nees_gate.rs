//! `vg-cli nees-gate`: does the reported covariance of a part's pose match the error (ADR 0021)?

use std::fs;
use std::path::PathBuf;

use anyhow::{Result, bail};
use clap::Args;
use vg_studies::{NeesVerdict, SeedSet, format_nees_gate_markdown, run_nees_gate};

use crate::args::parse_seed_set;

#[derive(Args, Debug)]
pub struct NeesGateArgs {
    /// Seeds: `pilot` (3 runs per cell, decides nothing), `baseline`, `gate`,
    /// `gate-after-fix` or `gate-after-second-fix` (60 or 120 runs per cell, each used once).
    #[arg(value_parser = parse_seed_set)]
    pub seeds: SeedSet,
    /// Runs at a time.
    #[arg(long, default_value_t = 1)]
    pub threads: usize,
    /// Optional JSON output path for the report (reproducible: wall times are left out).
    #[arg(long)]
    pub out: Option<PathBuf>,
}

pub fn run(args: NeesGateArgs) -> Result<()> {
    let report = run_nees_gate(args.seeds, args.threads)?;
    println!("{}", format_nees_gate_markdown(&report));
    if let Some(path) = args.out {
        fs::write(&path, serde_json::to_string_pretty(&report)?)?;
        println!("wrote {}", path.display());
    }
    match report.verdict() {
        None | Some(NeesVerdict::Pass) => Ok(()),
        Some(NeesVerdict::Fail) => bail!("the gate failed"),
        Some(NeesVerdict::Undecided) => bail!("the gate is undecided, so it is not passed"),
    }
}
