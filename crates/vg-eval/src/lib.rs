//! Deterministic headless experiment runner, independent ground-truth evaluator,
//! and parameter sweeps for `vision-guidance`.

pub mod benchmark;
pub mod embedded_contract;
pub mod frame_sink;
pub mod hybrid_eval;
pub mod image_runner;
pub mod laser_runner;
pub mod metrics;
pub mod replay_dataset;
pub mod runner;
pub mod scenarios;

pub use benchmark::{
    BenchmarkEntry, BenchmarkReport, BenchmarkTier, format_benchmark_markdown, run_benchmark_suite,
};
pub use embedded_contract::{EmbeddedParityReport, ParityTolerance, compare_desktop_vs_device};
pub use frame_sink::{CapturedEihFrame, EihFrameSink};
pub use hybrid_eval::{
    E2HybridAblationCase, E2HybridAblationReport, extract_external_overlay_for_run,
    generate_frozen_prior_assets, resolve_prior_path, run_e2_hybrid_ablation,
};
pub use image_runner::{
    E2ShapeResult, E2SuiteReport, run_e2_contour_suite, run_image_scenario,
    run_image_scenario_with_sink, scene_shape_for_preset,
};
pub use laser_runner::{
    E5RunDiagnostics, run_laser_scenario, run_laser_scenario_with_diagnostics,
    run_laser_scenario_with_sink, surface_for_scenario,
};
pub use metrics::{ComparisonReport, SweepPoint, compare_logs, summarize_run};
pub use replay_dataset::{
    ReplayDatasetManifest, ReplayFrameEntry, run_replay_dataset, write_synthetic_replay_dataset,
};
pub use runner::{UPSTREAM_PINS, run_scenario, run_scenario_with_frame_sink, run_sweep};
pub use scenarios::{
    AcceptanceGate, ControllerMode, ExternalPriorMode, PipelineStage, PipelineStageKind,
    ScenarioConfig, ScenarioDescriptor, ScenarioEvent, ScenarioId, ShapePreset, list_scenarios,
};
pub use vg_control::UncertaintyPolicy;
