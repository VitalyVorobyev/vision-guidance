//! `vg-cli compare`: two scenarios (or one with another controller) side by side.

use anyhow::Result;
use clap::Args;
use vg_eval::{ScenarioConfig, ScenarioId, ScenarioOverrides, compare_logs, run_scenario};

use crate::args::{ControllerArg, parse_scenario};
use crate::print::{measured, print_summary};

#[derive(Args, Debug)]
pub struct CompareArgs {
    /// Baseline scenario slug.
    #[arg(value_parser = parse_scenario)]
    pub baseline: ScenarioId,
    /// Candidate scenario slug.
    #[arg(value_parser = parse_scenario)]
    pub candidate: ScenarioId,
    /// Override controller for baseline (optional).
    #[arg(long, value_enum)]
    pub baseline_controller: Option<ControllerArg>,
}

pub fn run(args: CompareArgs) -> Result<()> {
    let base_cfg = ScenarioOverrides {
        controller: args.baseline_controller.map(Into::into),
        ..ScenarioOverrides::default()
    }
    .build(args.baseline)?;
    let cand_cfg = ScenarioConfig::preset(args.candidate);
    let base_log = run_scenario(&base_cfg)?;
    let cand_log = run_scenario(&cand_cfg)?;
    let cmp = compare_logs(&base_log, &cand_log);
    println!("--- Baseline ---");
    print_summary(&base_log);
    println!("--- Candidate ---");
    print_summary(&cand_log);
    println!(
        "Delta: cross_track_rms={} ({} improvement), yaw_rms={}",
        cmp.delta_cross_track_rms_mm
            .map_or_else(|| "-".to_owned(), |d| format!("{d:+.4}mm")),
        measured(cmp.cross_track_improvement_factor, 2, "x"),
        cmp.delta_yaw_rms_deg
            .map_or_else(|| "-".to_owned(), |d| format!("{d:+.4}deg"))
    );
    Ok(())
}
