//! `vg-cli export-config`: an editable ScenarioConfig template.

use std::fs;
use std::path::PathBuf;

use anyhow::Result;
use clap::Args;
use vg_eval::{ScenarioId, editable_preset};

use crate::args::parse_scenario;

#[derive(Args, Debug)]
pub struct ExportConfigArgs {
    /// Scenario slug.
    #[arg(value_parser = parse_scenario)]
    pub scenario: ScenarioId,
    /// Optional output JSON file path (writes to stdout when omitted).
    #[arg(long)]
    pub out: Option<PathBuf>,
}

pub fn run(args: ExportConfigArgs) -> Result<()> {
    let cfg = editable_preset(vg_sim::Cell::built_in(), args.scenario)?;
    let json = serde_json::to_string_pretty(&cfg)?;
    if let Some(path) = args.out {
        fs::write(&path, format!("{json}\n"))?;
        println!("wrote {}", path.display());
    } else {
        println!("{json}");
    }
    Ok(())
}
