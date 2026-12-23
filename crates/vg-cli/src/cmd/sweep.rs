//! `vg-cli sweep`: a latency sweep on one scenario.

use anyhow::Result;
use clap::Args;
use vg_eval::{ScenarioConfig, ScenarioId, run_sweep};

use crate::args::parse_scenario;
use crate::print::{measured, success_text};

#[derive(Args, Debug)]
pub struct SweepArgs {
    /// Scenario slug.
    #[arg(value_parser = parse_scenario)]
    pub scenario: ScenarioId,
    /// Comma-separated delays in ms (e.g. 0,20,40,80,120).
    #[arg(long, default_value = "0,20,40,80,120")]
    pub delays_ms: String,
}

pub fn run(args: SweepArgs) -> Result<()> {
    let cfg = ScenarioConfig::preset(args.scenario);
    let values: Vec<f64> = args
        .delays_ms
        .split(',')
        .map(|s| s.trim().parse::<f64>())
        .collect::<std::result::Result<Vec<_>, _>>()?;
    for p in run_sweep(&cfg, &values)? {
        println!(
            "delay_ms={:<6.1} rms={} max={} yaw_rms={} wall={:.2}ms success={}",
            p.param_value,
            measured(p.cross_track_rms_mm, 4, "mm"),
            measured(p.cross_track_max_mm, 4, "mm"),
            measured(p.yaw_rms_deg, 4, "deg"),
            p.wall_time_ms,
            success_text(p.success, p.stop_not_judged.as_deref())
        );
        if let Some(why) = &p.stop_not_judged {
            println!("  {why}");
        }
    }
    Ok(())
}
