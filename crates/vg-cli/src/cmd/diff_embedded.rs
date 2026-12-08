//! `vg-cli diff-embedded`: desktop-vs-embedded log parity.

use std::fs;
use std::path::PathBuf;

use anyhow::{Result, bail};
use clap::Args;
use vg_core::ExperimentLog;
use vg_studies::{ParityTolerance, compare_desktop_vs_device};

#[derive(Args, Debug)]
pub struct DiffEmbeddedArgs {
    /// Desktop reference ExperimentLog JSON path.
    #[arg(long)]
    pub desktop: PathBuf,
    /// Embedded device ExperimentLog JSON path.
    #[arg(long)]
    pub device: PathBuf,
}

pub fn run(args: DiffEmbeddedArgs) -> Result<()> {
    let desktop_log: ExperimentLog = serde_json::from_str(&fs::read_to_string(&args.desktop)?)?;
    let device_log: ExperimentLog = serde_json::from_str(&fs::read_to_string(&args.device)?)?;
    let report = compare_desktop_vs_device(&desktop_log, &device_log, &ParityTolerance::default());
    println!(
        "Log parity comparison (linear twist only): steps={} max_obs_lat_diff={:.4}mm max_sigma_diff={:.4}mm max_twist_diff={:.5}m/s status_mismatches={} mode_mismatches={} passed={}",
        report.steps_compared,
        report.max_obs_lat_diff_mm,
        report.max_sigma_diff_mm,
        report.max_twist_diff_mps,
        report.status_mismatches,
        report.mode_mismatches,
        report.passed
    );
    if !report.passed {
        bail!("Log parity comparison failed: {:?}", report.failure_reasons);
    }
    Ok(())
}
