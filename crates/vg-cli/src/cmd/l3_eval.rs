//! `vg-cli l3-eval`: classical and frozen sequence proposals on an L3/Q3a sequence.

use std::path::PathBuf;

use anyhow::Result;
use clap::Args;
use vg_studies::{evaluate_l3_sequence, format_l3_markdown};

#[derive(Args, Debug)]
pub struct L3EvalArgs {
    /// Dataset directory containing `sequence.json`, `ground_truth.json`, and `frames/`.
    #[arg(long, default_value = "assets/datasets/l3_occlusion_seq")]
    pub dataset: PathBuf,
    /// Optional directory of frozen L3 proposal JSON files (`vg-l3-proposals/1`).
    #[arg(long)]
    pub priors: Option<PathBuf>,
}

pub fn run(args: L3EvalArgs) -> Result<()> {
    let report = evaluate_l3_sequence(&args.dataset, args.priors.as_deref())?;
    println!("{}", format_l3_markdown(&report));
    Ok(())
}
