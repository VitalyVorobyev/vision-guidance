//! `vg-cli study`: a reproducible multi-seed statistical study.

use std::fs;
use std::path::PathBuf;

use anyhow::Result;
use clap::Args;
use vg_studies::{SceneSampling, StudyConfig, StudyKind, format_study_markdown, run_study};

use crate::args::{ShadingArg, parse_study_kind};

#[derive(Args, Debug)]
pub struct StudyArgs {
    /// Study kind: `dynamic-estimator`, `stereo-pose-reach`, `stereo-glare`, `photometric-polarization`, `bound-mpc`, `fov-governor`, `g7-feedforward`, `g7-photometric`, or `g7-realistic`.
    #[arg(value_parser = parse_study_kind)]
    pub kind: StudyKind,
    /// Number of deterministic seeds (`N`).
    #[arg(long, default_value_t = 30)]
    pub seeds: usize,
    /// Base RNG seed (defaults to the study preset's seed when omitted).
    #[arg(long)]
    pub base_seed: Option<u64>,
    /// Tier B shading model.
    #[arg(long, value_enum, default_value = "lit")]
    pub shading: ShadingArg,
    /// Contour studies: repeat the preset's one scene and change only the noise, as the results
    /// published before 2026-12-22 did. Without it every seed gets a new part, pose, motion and
    /// glare placement.
    #[arg(long)]
    pub fixed_scene: bool,
    /// Optional JSON output path for the study report.
    #[arg(long)]
    pub out: Option<PathBuf>,
}

pub fn run(args: StudyArgs) -> Result<()> {
    let report = run_study(&StudyConfig {
        kind: args.kind,
        seeds: args.seeds,
        base_seed: args
            .base_seed
            .unwrap_or_else(|| StudyConfig::default_base_seed(args.kind)),
        seed_stride: 7919,
        shading: args.shading.into(),
        scenes: if args.fixed_scene {
            SceneSampling::Fixed
        } else {
            SceneSampling::PerSeed
        },
    })?;
    println!("{}", format_study_markdown(&report));
    if let Some(path) = args.out {
        fs::write(&path, serde_json::to_string_pretty(&report)?)?;
        println!("wrote {}", path.display());
    }
    Ok(())
}
