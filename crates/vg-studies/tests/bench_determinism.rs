//! The multi-seed benchmark suite is bit-deterministic across runs.

use vg_studies::{BenchmarkTier, run_benchmark_suite};

#[test]
#[ignore = "whole study: run in release by the CI `whole-study` job (`cargo test --release -- --ignored`)"]
fn benchmark_suite_runs_across_all_tiers_deterministically() {
    let r1 = run_benchmark_suite(BenchmarkTier::All, 2, 500).unwrap();
    let r2 = run_benchmark_suite(BenchmarkTier::All, 2, 500).unwrap();
    assert_eq!(r1.entries.len(), 4);
    for (a, b) in r1.entries.iter().zip(&r2.entries) {
        assert_eq!(a.scenario_id, b.scenario_id);
        assert_eq!(
            a.mean_cross_track_rms_mm.map(f64::to_bits),
            b.mean_cross_track_rms_mm.map(f64::to_bits)
        );
        assert!(a.mean_jerk_rms_rad_s3.is_some_and(f64::is_finite));
    }
}
