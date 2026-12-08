//! `vg-cli export-blender`: geometry, poses and matched tier B datasets for Blender Cycles.

use std::path::PathBuf;

use anyhow::Result;
use clap::Args;
use vg_eval::{ScenarioConfig, ScenarioId};
use vg_studies::export_blender_trajectory;

use crate::args::parse_scenario;

#[derive(Args, Debug)]
pub struct ExportBlenderArgs {
    /// Scenario slug (e.g. `e4_eye_in_hand_contour_follow`).
    #[arg(value_parser = parse_scenario)]
    pub scenario: ScenarioId,
    /// Number of evenly sampled frames to export.
    #[arg(long, default_value_t = 15)]
    pub frames: usize,
    /// Output directory for `blender_scene.json` and matched Tier B datasets.
    #[arg(long)]
    pub out: PathBuf,
}

pub fn run(args: ExportBlenderArgs) -> Result<()> {
    let cfg = ScenarioConfig::preset(args.scenario);
    let paths = export_blender_trajectory(&args.out, &cfg, args.frames)?;
    println!("wrote {}", paths.scene_json.display());
    println!("wrote {}", paths.tier_b_lit_manifest.display());
    println!("wrote {}", paths.tier_b_photometric_manifest.display());
    Ok(())
}
