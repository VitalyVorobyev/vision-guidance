//! `vg-cli learned-eval`: score the L1 clutter/texture study.

use std::fs;
use std::path::PathBuf;

use anyhow::Result;
use clap::Args;
use vg_studies::{
    L1StudyOptions, format_l1_gate_markdown, format_l1_markdown, l1_gate, l1_gate_best_classical,
    run_l1_study_with_options,
};

use crate::args::{ShadingArg, SplitArg};

#[derive(Args, Debug)]
pub struct LearnedEvalArgs {
    /// Frozen learned-prior directory containing `manifest.json`.
    #[arg(long)]
    pub priors: Option<PathBuf>,
    /// Scene subset.
    #[arg(long, value_enum, default_value = "all")]
    pub split: SplitArg,
    /// Tier B shading model (`flat` is the L1 baseline, `lit` is ADR 0012 / C10).
    #[arg(long, value_enum, default_value = "flat")]
    pub shading: ShadingArg,
    /// Include the M2 `overlap` family (16 touching/overlapping multi-part scenes, Q1b).
    #[arg(long, default_value_t = false)]
    pub include_overlap: bool,
    /// Include the M2 `Q1a` classical glare-remedy baselines and compare against the
    /// strongest classical baseline per input kind.
    #[arg(long, default_value_t = false)]
    pub q1a: bool,
    /// Write the full report as JSON.
    #[arg(long)]
    pub json: Option<PathBuf>,
    /// Write the gate outcomes of this subset as JSON.
    #[arg(long)]
    pub gate_json: Option<PathBuf>,
}

pub fn run(args: LearnedEvalArgs) -> Result<()> {
    let opts = L1StudyOptions {
        shading: args.shading.into(),
        include_q1a: args.q1a,
        include_overlap: args.include_overlap,
    };
    let report = run_l1_study_with_options(args.priors.as_deref(), args.split.study_split(), opts)?;
    println!("{}", format_l1_markdown(&report));
    let gate = if args.q1a {
        l1_gate_best_classical(&report)
    } else {
        l1_gate(&report)
    };
    if !gate.is_empty() {
        println!(
            "L1 gate on this subset{}\n\n{}",
            if args.q1a {
                " (vs strongest classical)"
            } else {
                ""
            },
            format_l1_gate_markdown(&gate)
        );
    }
    if let Some(path) = args.json {
        fs::write(
            &path,
            format!("{}\n", serde_json::to_string_pretty(&report)?),
        )?;
        println!("saved report to {}", path.display());
    }
    if let Some(path) = args.gate_json {
        fs::write(&path, format!("{}\n", serde_json::to_string_pretty(&gate)?))?;
        println!("saved gate outcomes to {}", path.display());
    }
    Ok(())
}
