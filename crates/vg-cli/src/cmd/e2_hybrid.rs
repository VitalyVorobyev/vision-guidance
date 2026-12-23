//! `vg-cli e2-hybrid`: the E2 simulated-coarse-prior vs subpixel-refined ablation.

use std::path::PathBuf;

use anyhow::Result;
use clap::Args;
use vg_eval::{generate_frozen_prior_assets, run_e2_hybrid_ablation};

#[derive(Args, Debug)]
pub struct E2HybridArgs {
    /// Deterministic RNG seed.
    #[arg(long, default_value_t = 203)]
    pub seed: u64,
    /// Optionally regenerate frozen JSON prior assets into directory.
    #[arg(long)]
    pub write_assets: Option<PathBuf>,
}

pub fn run(args: E2HybridArgs) -> Result<()> {
    if let Some(dir) = args.write_assets {
        generate_frozen_prior_assets(vg_sim::Cell::built_in(), &dir)?;
        println!(
            "generated frozen simulated-prior JSON fixtures in {}",
            dir.display()
        );
    }
    let report = run_e2_hybrid_ablation(vg_sim::Cell::built_in(), args.seed)?;
    println!(
        "E2 Coarse-Prior-to-Subpixel Ablation, simulated prior (seed={}, improvement={:.2}x, success={})",
        report.seed, report.hybrid_vs_coarse_improvement_factor, report.success
    );
    for c in &report.cases {
        println!(
            "  {:<24} acq_rms={:?} run_rms={:?} run_max={:?}",
            c.strategy, c.initial_acq_rms_mm, c.run_cross_track_rms_mm, c.run_cross_track_max_mm
        );
    }
    Ok(())
}
