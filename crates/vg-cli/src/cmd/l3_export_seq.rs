//! `vg-cli l3-export-seq`: the L3/Q3a sequence-tracking dataset.

use std::path::PathBuf;

use anyhow::Result;
use clap::Args;
use vg_studies::export_l3_occlusion_sequence;

#[derive(Args, Debug)]
pub struct L3ExportSeqArgs {
    /// Output directory (e.g. `assets/datasets/l3_occlusion_seq`).
    #[arg(long)]
    pub out: PathBuf,
}

pub fn run(args: L3ExportSeqArgs) -> Result<()> {
    export_l3_occlusion_sequence(&args.out)?;
    println!(
        "wrote L3 sequence to {} (sequence.json, ground_truth.json, frames/)",
        args.out.display()
    );
    Ok(())
}
