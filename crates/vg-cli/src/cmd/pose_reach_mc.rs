//! `vg-cli pose-reach-mc`: seeded Monte Carlo comparison of guidance laws.

use std::fs;
use std::path::PathBuf;

use anyhow::{Result, bail};
use clap::Args;
use vg_control::GuidanceLawKind;
use vg_eval::{
    LawVariant, RunnerKind, ScenarioConfig, ScenarioId, ScenarioOverrides,
    format_monte_carlo_markdown, run_pose_reach_monte_carlo, runner_kind,
};

use crate::args::{EstimatorVariants, StereoArg, parse_law, parse_scenario, parse_tilt_deg};

#[derive(Args, Debug)]
pub struct PoseReachMcArgs {
    /// G1 scenario slug (e.g. g1_pose_reach_nominal).
    #[arg(value_parser = parse_scenario)]
    pub scenario: ScenarioId,
    /// Number of random (part pose, start pose) draws per law.
    #[arg(long, default_value_t = 50)]
    pub trials: usize,
    /// Seed of trial 0; trial k uses base_seed + k.
    #[arg(long, default_value_t = 1000)]
    pub base_seed: u64,
    /// Comma-separated laws (default: all four).
    #[arg(long, value_delimiter = ',', value_parser = parse_law)]
    pub laws: Vec<GuidanceLawKind>,
    /// Estimator variants to run for the closed-loop laws.
    #[arg(long, value_enum, default_value = "both")]
    pub estimator: EstimatorVariants,
    /// Stereo camera configuration.
    #[arg(long, value_enum)]
    pub stereo: Option<StereoArg>,
    /// Workpiece plane elevation above nominal table in millimetres.
    #[arg(long)]
    pub elevation_mm: Option<f64>,
    /// Workpiece plane roll,pitch tilt in degrees (`roll,pitch`, e.g. `6,-4`).
    #[arg(long, value_parser = parse_tilt_deg, allow_hyphen_values = true)]
    pub tilt_deg: Option<[f64; 2]>,
    /// Optional JSON output path for the Monte Carlo report.
    #[arg(long)]
    pub out: Option<PathBuf>,
}

pub fn run(args: PoseReachMcArgs) -> Result<()> {
    let mut cfg = ScenarioConfig::preset(args.scenario);
    if runner_kind(&cfg) != RunnerKind::PoseReach {
        bail!("`{}` is not a G1 pose-reach scenario", args.scenario.slug());
    }
    ScenarioOverrides {
        stereo_rig: args.stereo.map(Into::into),
        part_elevation_mm: args.elevation_mm,
        part_tilt_deg: args.tilt_deg,
        ..ScenarioOverrides::default()
    }
    .apply(&mut cfg)?;
    let laws = if args.laws.is_empty() {
        GuidanceLawKind::ALL.to_vec()
    } else {
        args.laws
    };
    let (off, on) = match args.estimator {
        EstimatorVariants::Off => (true, false),
        EstimatorVariants::On => (false, true),
        EstimatorVariants::Both => (true, true),
    };
    let mut variants = Vec::new();
    for law in laws {
        if off || !law.supports_estimator() {
            variants.push(LawVariant {
                law,
                use_estimator: false,
            });
        }
        if on && law.supports_estimator() {
            variants.push(LawVariant {
                law,
                use_estimator: true,
            });
        }
    }
    let report = run_pose_reach_monte_carlo(&cfg, &variants, args.trials, args.base_seed)?;
    println!("{}", format_monte_carlo_markdown(&report));
    if let Some(path) = args.out {
        fs::write(&path, serde_json::to_string_pretty(&report)?)?;
        println!("wrote {}", path.display());
    }
    Ok(())
}
