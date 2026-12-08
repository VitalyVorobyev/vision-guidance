//! `vg-cli replay`: summarize a saved ExperimentLog.

use std::fs;
use std::path::PathBuf;

use anyhow::Result;
use clap::Args;
use vg_core::ExperimentLog;

use crate::print::print_summary;

#[derive(Args, Debug)]
pub struct ReplayArgs {
    /// Path to ExperimentLog JSON.
    pub log: PathBuf,
}

pub fn run(args: ReplayArgs) -> Result<()> {
    let parsed: ExperimentLog = serde_json::from_str(&fs::read_to_string(&args.log)?)?;
    print_summary(&parsed);
    Ok(())
}
