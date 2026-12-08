//! `vg-cli l4-export-spec`: the L4 Tier C variant-transfer specification.

use std::path::PathBuf;

use anyhow::Result;
use clap::Args;
use vg_studies::write_l4_variant_spec;

#[derive(Args, Debug)]
pub struct L4ExportSpecArgs {
    /// Output directory (e.g. `assets/datasets/l4_variant_tier_c`).
    #[arg(long)]
    pub out: PathBuf,
}

pub fn run(args: L4ExportSpecArgs) -> Result<()> {
    write_l4_variant_spec(&args.out)?;
    println!(
        "wrote L4 spec to {} (scenes.json, blender_spec.json, ground_truth.json)",
        args.out.display()
    );
    Ok(())
}
