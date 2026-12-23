//! `vg-cli g7-cold-start`: cold-start detection Monte Carlo on a G7 object-follow scenario.

use std::fs;
use std::path::PathBuf;

use anyhow::Result;
use clap::Args;
use vg_core::{WorkpieceLibrary, WorkpieceRef};
use vg_eval::ScenarioId;
use vg_studies::{ColdStartConfig, format_cold_start_markdown, run_cold_start_study};

use crate::args::{parse_scenario, parse_share_range, parse_workpiece};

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
    /// Move the camera sideways until a random share of the part's visible edges in this range is
    /// in the image, for example `0.4,0.9`.
    #[arg(long, value_parser = parse_share_range)]
    pub in_view: Option<[f64; 2]>,
    /// Put a second part of the same shape beside the first, 0 to 10 mm apart. The value scales its
    /// albedo: 1 is the same finish, 1.5 the bright twin of the clutter scenario.
    #[arg(long)]
    pub second_part: Option<f64>,
    /// Workpiece to use instead of the scenario's: a built-in asset or a local slug.
    #[arg(long, value_parser = parse_workpiece)]
    pub asset: Option<WorkpieceRef>,
    /// Local workpiece directory holding `<slug>/model.json` (default:
    /// `$VG_LOCAL_WORKPIECES_DIR`, else built-ins only).
    #[arg(long)]
    pub workpiece_dir: Option<PathBuf>,
    /// Optional JSON output path for the report.
    #[arg(long)]
    pub out: Option<PathBuf>,
}

pub fn run(args: G7ColdStartArgs) -> Result<()> {
    let workpieces = WorkpieceLibrary::from_dir_or_env(args.workpiece_dir);
    let report = run_cold_start_study(
        &ColdStartConfig {
            trials: args.trials,
            base_seed: args.base_seed,
            placement_half_mm: args.placement_mm,
            in_view: args.in_view,
            second_part: args.second_part,
            asset: args.asset,
            ..ColdStartConfig::new(args.scenario)
        },
        &workpieces,
    )?;
    println!("{}", format_cold_start_markdown(&report));
    if let Some(path) = args.out {
        fs::write(&path, serde_json::to_string_pretty(&report)?)?;
        println!("wrote {}", path.display());
    }
    Ok(())
}
