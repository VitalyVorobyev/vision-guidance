//! `vg-cli real-eval`: the tier R evaluation on images from real robot arms (ADR 0019).

use std::fs;
use std::path::PathBuf;

use anyhow::Result;
use clap::Args;
use vg_studies::{format_real_robot_markdown, run_real_robot_eval};

#[derive(Args, Debug)]
pub struct RealEvalArgs {
    /// Dataset folders (`views.json`, calibration export, images).
    #[arg(default_value = "assets/real/ds8")]
    pub datasets: Vec<PathBuf>,
    /// Optional JSON output path for the reports.
    #[arg(long)]
    pub out: Option<PathBuf>,
}

pub fn run(args: RealEvalArgs) -> Result<()> {
    let mut reports = Vec::new();
    for dir in &args.datasets {
        let report = run_real_robot_eval(dir)?;
        println!("{}", format_real_robot_markdown(&report));
        reports.push(report);
    }
    if let Some(path) = args.out {
        fs::write(&path, serde_json::to_string_pretty(&reports)?)?;
        println!("wrote {}", path.display());
    }
    Ok(())
}
