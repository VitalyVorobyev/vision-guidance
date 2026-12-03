//! Deterministic headless experiment runner, independent ground-truth evaluator,
//! and parameter sweeps for `vision-guidance`.

pub mod metrics;
pub mod runner;
pub mod scenarios;

pub use metrics::{ComparisonReport, SweepPoint, compare_logs, summarize_run};
pub use runner::{UPSTREAM_PINS, run_scenario, run_sweep};
pub use scenarios::{
    ControllerMode, ScenarioConfig, ScenarioDescriptor, ScenarioId, list_scenarios,
};
