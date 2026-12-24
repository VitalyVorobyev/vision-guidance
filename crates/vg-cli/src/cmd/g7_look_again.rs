//! `vg-cli g7-look-again`: closed-loop starts of a G7 object-follow scenario at the image edge.

use std::fs;
use std::path::PathBuf;

use anyhow::Result;
use clap::Args;
use vg_core::WorkpieceLibrary;
use vg_eval::ScenarioId;
use vg_studies::{LookAgainConfig, format_look_again_markdown, run_look_again_study};

use crate::args::{parse_scenario, parse_share_range};

#[derive(Args, Debug)]
pub struct G7LookAgainArgs {
    /// G7 scenario slug whose workpiece, camera and tracker are used. Its part is at rest.
    #[arg(value_parser = parse_scenario, default_value = "g7_snowflake_turntable_tilt")]
    pub scenario: ScenarioId,
    /// Number of seeded placements.
    #[arg(long, default_value_t = 20)]
    pub trials: usize,
    /// Seed of trial 0; trial k uses base_seed + k.
    #[arg(long, default_value_t = 6700)]
    pub base_seed: u64,
    /// Range of the share of the part's visible edges in the first image.
    #[arg(long, value_parser = parse_share_range, default_value = "0.4,0.9")]
    pub in_view: [f64; 2],
    /// Do not look again after a refused start.
    #[arg(long)]
    pub stay: bool,
    /// The camera is this much farther along its axis than its calibration says (mm).
    #[arg(long, default_value_t = 0.0, allow_negative_numbers = true)]
    pub camera_dz_mm: f64,
    /// Local workpiece directory holding `<slug>/model.json` (default:
    /// `$VG_LOCAL_WORKPIECES_DIR`, else built-ins only).
    #[arg(long)]
    pub workpiece_dir: Option<PathBuf>,
    /// Optional JSON output path for the report.
    #[arg(long)]
    pub out: Option<PathBuf>,
}

pub fn run(args: G7LookAgainArgs) -> Result<()> {
    let report = run_look_again_study(
        &LookAgainConfig {
            scenario: args.scenario,
            trials: args.trials,
            base_seed: args.base_seed,
            placement_half_mm: 25.0,
            in_view: args.in_view,
            look_again: !args.stay,
            camera_dz_mm: args.camera_dz_mm,
        },
        &WorkpieceLibrary::from_dir_or_env(args.workpiece_dir),
    )?;
    println!("{}", format_look_again_markdown(&report));
    if let Some(path) = args.out {
        fs::write(&path, serde_json::to_string_pretty(&report)?)?;
        println!("wrote {}", path.display());
    }
    Ok(())
}
