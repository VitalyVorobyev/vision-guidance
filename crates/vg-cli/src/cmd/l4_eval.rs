//! `vg-cli l4-eval`: L4 part-variant correspondence on a dataset split.

use std::fs;
use std::path::PathBuf;

use anyhow::Result;
use clap::Args;
use vg_studies::{evaluate_l4_study, format_l4_markdown};

use crate::args::SplitArg;

#[derive(Args, Debug)]
pub struct L4EvalArgs {
    /// Dataset directory containing `scenes.json`, `ground_truth.json`, and `frames/`.
    #[arg(long, default_value = "assets/datasets/l4_variant_tier_c")]
    pub dataset: PathBuf,
    /// Directory containing frozen L4 prior proposals (`manifest.json` + `<method>/<scene>.json`).
    #[arg(long, default_value = "assets/priors/learned/l4_variant_tier_c")]
    pub priors: PathBuf,
    /// Subset to score.
    #[arg(long, value_enum, default_value = "heldout")]
    pub split: SplitArg,
    /// Optional JSON output path for the L4 report.
    #[arg(long)]
    pub out: Option<PathBuf>,
}

pub fn run(args: L4EvalArgs) -> Result<()> {
    let report = evaluate_l4_study(&args.dataset, &args.priors, args.split.study_split())?;
    println!("{}", format_l4_markdown(&report));
    if let Some(path) = args.out {
        fs::write(&path, serde_json::to_string_pretty(&report)?)?;
        println!("wrote {}", path.display());
    }
    Ok(())
}
