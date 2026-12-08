//! `vg-cli learned-scenes`: write the L1 learned-prior study scenes for the sidecar.

use std::path::PathBuf;

use anyhow::Result;
use clap::Args;
use vg_studies::{L1StudyOptions, write_l1_scenes_with_options};

use crate::args::ShadingArg;

#[derive(Args, Debug)]
pub struct LearnedScenesArgs {
    /// Output directory (not committed; regenerate from seeds).
    #[arg(long, default_value = "runs/learned/l1_clutter")]
    pub out: PathBuf,
    /// Tier B shading model (`flat` is the L1 baseline, `lit` is ADR 0012 / C10).
    #[arg(long, value_enum, default_value = "flat")]
    pub shading: ShadingArg,
    /// Append the M2 `overlap` family (16 touching/overlapping multi-part scenes, Q1b).
    #[arg(long, default_value_t = false)]
    pub include_overlap: bool,
}

pub fn run(args: LearnedScenesArgs) -> Result<()> {
    let opts = L1StudyOptions {
        shading: args.shading.into(),
        include_q1a: false,
        include_overlap: args.include_overlap,
    };
    let index = write_l1_scenes_with_options(&args.out, opts)?;
    println!(
        "wrote {} tier B scenes ({}) and {} teach images to {} (scenes.json carries no ground truth)",
        index.scenes.len(),
        args.shading.as_str(),
        index.references.len(),
        args.out.display()
    );
    Ok(())
}
