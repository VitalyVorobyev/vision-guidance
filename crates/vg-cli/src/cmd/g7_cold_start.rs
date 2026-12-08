//! `vg-cli g7-cold-start`: cold-start detection Monte Carlo on a G7 object-follow scenario.

use std::fs;
use std::path::PathBuf;

use anyhow::Result;
use clap::Args;
use vg_eval::ScenarioId;
use vg_studies::{ColdStartConfig, format_cold_start_markdown, run_cold_start_study};

use crate::args::parse_scenario;

#[derive(Args, Debug)]
pub struct G7ColdStartArgs {
    /// G7 scenario slug whose workpiece, camera and tracker are used.
    #[arg(value_parser = parse_scenario, default_value = "g7_snowflake_turntable_tilt")]
    pub scenario: ScenarioId,
    /// Number of seeded placements.
    #[arg(long, default_value_t = 50)]
    pub trials: usize,
    /// Seed of trial 0; trial k uses base_seed + k.
    #[arg(long, default_value_t = 6700)]
    pub base_seed: u64,
    /// Half extent of the random placement around the station (mm).
    #[arg(long, default_value_t = 25.0)]
    pub placement_mm: f64,
    /// Optional JSON output path for the report.
    #[arg(long)]
    pub out: Option<PathBuf>,
}

pub fn run(args: G7ColdStartArgs) -> Result<()> {
    let report = run_cold_start_study(&ColdStartConfig {
        trials: args.trials,
        base_seed: args.base_seed,
        placement_half_mm: args.placement_mm,
        ..ColdStartConfig::new(args.scenario)
    })?;
    println!("{}", format_cold_start_markdown(&report));
    if let Some(path) = args.out {
        fs::write(&path, serde_json::to_string_pretty(&report)?)?;
        println!("wrote {}", path.display());
    }
    Ok(())
}
