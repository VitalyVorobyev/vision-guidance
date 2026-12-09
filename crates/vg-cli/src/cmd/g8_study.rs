//! `vg-cli g8-study`: the pre-registered G8 static-camera guidance study (ADR 0018).

use std::fs;
use std::path::PathBuf;

use anyhow::Result;
use clap::Args;
use vg_eval::ScenarioId;
use vg_studies::{StaticStudyConfig, format_static_study_markdown, run_static_camera_study};

use crate::args::parse_scenario;

#[derive(Args, Debug)]
pub struct G8StudyArgs {
    /// G8 scenario slug run in every trial.
    #[arg(value_parser = parse_scenario, default_value = "g8_static_guide_occluded")]
    pub scenario: ScenarioId,
    /// Number of seeded trials.
    #[arg(long, default_value_t = 50)]
    pub trials: usize,
    /// Seed of trial 0; trial k uses base_seed + k.
    #[arg(long, default_value_t = 8800)]
    pub base_seed: u64,
    /// Half extent of the random placement around the camera's aim point (mm).
    #[arg(long, default_value_t = 50.0)]
    pub placement_mm: f64,
    /// Keep the static camera exactly where its calibration says (no drawn error).
    #[arg(long)]
    pub no_calibration_error: bool,
    /// Optional JSON output path for the report.
    #[arg(long)]
    pub out: Option<PathBuf>,
}

pub fn run(args: G8StudyArgs) -> Result<()> {
    let report = run_static_camera_study(&StaticStudyConfig {
        trials: args.trials,
        base_seed: args.base_seed,
        placement_half_mm: args.placement_mm,
        draw_calibration_error: !args.no_calibration_error,
        ..StaticStudyConfig::new(args.scenario)
    })?;
    println!("{}", format_static_study_markdown(&report));
    if let Some(path) = args.out {
        fs::write(&path, serde_json::to_string_pretty(&report)?)?;
        println!("wrote {}", path.display());
    }
    Ok(())
}
