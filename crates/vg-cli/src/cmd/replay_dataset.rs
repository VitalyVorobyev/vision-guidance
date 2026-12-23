//! `vg-cli replay-dataset`: replay a PNG dataset manifest.

use std::fs;
use std::path::PathBuf;

use anyhow::Result;
use clap::Args;
use vg_eval::{compare_replay_logs, run_replay_dataset};
use vg_program::PROGRAM;

use crate::print::print_summary;

#[derive(Args, Debug)]
pub struct ReplayDatasetArgs {
    /// Path to `manifest.json`.
    #[arg(long)]
    pub manifest: PathBuf,
    /// Optional baseline `manifest.json` to compare perception error & coverage against (e.g., Tier B vs Tier C).
    #[arg(long)]
    pub compare: Option<PathBuf>,
    /// Optional JSON output path for the emitted ExperimentLog.
    #[arg(long)]
    pub out: Option<PathBuf>,
}

pub fn run(args: ReplayDatasetArgs) -> Result<()> {
    let mut log = run_replay_dataset(vg_sim::Cell::built_in(), &args.manifest)?;
    log.program = Some(PROGRAM.to_owned());
    print_summary(&log);
    if let Some(base_manifest) = &args.compare {
        let base_log = run_replay_dataset(vg_sim::Cell::built_in(), base_manifest)?;
        println!("--- Baseline ({}) ---", base_manifest.display());
        print_summary(&base_log);
        let cmp = compare_replay_logs(&base_log, &log);
        let fmt_opt = |o: Option<f64>| o.map_or_else(|| "n/a".to_owned(), |v| format!("{v:.3}"));
        let fmt_delta = |o: Option<f64>| o.map_or_else(|| "n/a".to_owned(), |v| format!("{v:+.3}"));
        println!(
            "Replay comparison ({:?} -> {:?}, N={}): coverage {:.1}% -> {:.1}% | mean_perc_err={} -> {} mm (delta={} mm) | ct_rms {} -> {} mm",
            cmp.baseline_fidelity,
            cmp.candidate_fidelity,
            cmp.frames,
            cmp.baseline_coverage_pct,
            cmp.candidate_coverage_pct,
            fmt_opt(cmp.baseline_mean_perc_err_mm),
            fmt_opt(cmp.candidate_mean_perc_err_mm),
            fmt_delta(cmp.perc_err_delta_mm),
            fmt_opt(cmp.baseline_ct_rms_mm),
            fmt_opt(cmp.candidate_ct_rms_mm),
        );
    }
    if let Some(path) = args.out {
        fs::write(&path, serde_json::to_string_pretty(&log)?)?;
        println!("wrote {}", path.display());
    }
    Ok(())
}
