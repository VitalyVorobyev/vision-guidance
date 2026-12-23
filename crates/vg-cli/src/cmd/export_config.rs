//! `vg-cli export-config`: an editable ScenarioConfig template.

use std::fs;
use std::path::PathBuf;

use anyhow::Result;
use clap::Args;
use vg_eval::{ScenarioId, editable_preset};

use crate::args::{load_cell, parse_scenario};

#[derive(Args, Debug)]
pub struct ExportConfigArgs {
    /// Scenario slug.
    #[arg(value_parser = parse_scenario)]
    pub scenario: ScenarioId,
    /// Cell file (`vg-cell/1`) that the scenario is meant for (default: the built-in cell). The
    /// panel of a laser scenario is written where the table of this cell is.
    #[arg(long)]
    pub cell: Option<PathBuf>,
    /// Optional output JSON file path (writes to stdout when omitted).
    #[arg(long)]
    pub out: Option<PathBuf>,
}

pub fn run(args: ExportConfigArgs) -> Result<()> {
    let cfg = editable_preset(&load_cell(args.cell.as_deref())?, args.scenario)?;
    let json = serde_json::to_string_pretty(&cfg)?;
    if let Some(path) = args.out {
        fs::write(&path, format!("{json}\n"))?;
        println!("wrote {}", path.display());
    } else {
        println!("{json}");
    }
    Ok(())
}
