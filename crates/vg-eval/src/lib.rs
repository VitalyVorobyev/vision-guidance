//! Deterministic headless experiment runner, independent ground-truth evaluator,
//! and parameter sweeps for `vision-guidance`.

pub mod benchmark;
pub mod image_runner;
pub mod metrics;
pub mod runner;
pub mod scenarios;

pub use benchmark::{
    BenchmarkEntry, BenchmarkReport, BenchmarkTier, format_benchmark_markdown, run_benchmark_suite,
};
pub use image_runner::{
    E2ShapeResult, E2SuiteReport, run_e2_contour_suite, run_image_scenario, scene_shape_for_preset,
};
pub use metrics::{ComparisonReport, SweepPoint, compare_logs, summarize_run};
pub use runner::{UPSTREAM_PINS, run_scenario, run_sweep};
pub use scenarios::{
    ControllerMode, ScenarioConfig, ScenarioDescriptor, ScenarioId, ShapePreset, list_scenarios,
};
pub use vg_control::UncertaintyPolicy;
