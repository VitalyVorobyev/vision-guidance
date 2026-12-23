//! `vg-cli e2-suite`: the E2 unknown-contour extraction benchmark.

use anyhow::Result;
use clap::Args;
use vg_eval::run_e2_contour_suite;

#[derive(Args, Debug)]
pub struct E2SuiteArgs {
    /// Deterministic RNG seed.
    #[arg(long, default_value_t = 202)]
    pub seed: u64,
}

pub fn run(args: E2SuiteArgs) -> Result<()> {
    let report = run_e2_contour_suite(vg_sim::Cell::built_in(), args.seed)?;
    println!(
        "E2 Unknown Contour Suite (seed={}, success={})",
        report.seed, report.success
    );
    for c in &report.cases {
        println!(
            "  {:<22} stair_rms={:.4}mm refined_rms={:.4}mm max={:.4}mm holes={} distractors_ignored={} offset_defect={}",
            c.case_name,
            c.staircase_rms_mm,
            c.refined_rms_mm,
            c.refined_max_mm,
            c.diagnostics.holes_detected,
            c.diagnostics.distractors_ignored,
            c.offset_defect_detected_on_large_offset
        );
    }
    Ok(())
}
