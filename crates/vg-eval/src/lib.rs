//! Deterministic headless experiment runner, independent ground-truth evaluator,
//! and parameter sweeps for `vision-guidance`.

pub mod frame_sink;
pub mod hybrid_eval;
pub mod image_runner;
pub mod laser_runner;
pub mod metrics;
pub mod pose_reach;
pub mod regression;
pub mod replay_dataset;
pub mod runner;
pub mod scenarios;
mod sim_loop;
mod wall_clock;

pub use frame_sink::{CapturedEihFrame, EihFrameSink};
pub use hybrid_eval::{
    E2HybridAblationCase, E2HybridAblationReport, PerturbedMaskPriorProvider,
    TRUTH_PERTURBED_SIM_LICENSE, TRUTH_PERTURBED_SIM_PROVIDER, TRUTH_PERTURBED_SIM_VERSION,
    e2_cluttered_scene_and_render, extract_external_overlay_for_run, generate_frozen_prior_assets,
    resolve_prior_path, run_e2_hybrid_ablation,
};
pub use image_runner::{
    E2ShapeResult, E2SuiteReport, external_render_config, run_e2_contour_suite, run_image_scenario,
    run_image_scenario_with_sink, scene_shape_for_config, scene_shape_for_preset,
};
pub use laser_runner::{
    E5RunDiagnostics, initial_wrist_camera_pose, panel_base_delta_iso, run_laser_scenario,
    run_laser_scenario_with_diagnostics, run_laser_scenario_with_sink, surface_for_scenario,
};
pub use metrics::{
    ComparisonReport, SweepPoint, compare_logs, summarize_run, wilson_interval_95,
    wilson_lower_95_one_sided,
};
pub use pose_reach::{
    DetectionStats, LawSummary, LawVariant, MonteCarloReport, PartDetection, PartPoseBox, PartSpec,
    PoseReachDraw, PoseReachMetrics, PoseReachOutcome, PoseReachReport, PoseReachSpec,
    PoseTolerance, Quantiles, StartPoseBox, TrialRecord, format_monte_carlo_markdown,
    run_pose_reach, run_pose_reach_monte_carlo, run_pose_reach_with_sink, sample_draw,
};
pub use regression::{
    REGRESSION_SCHEMA, RegressionCase, RegressionDiff, RegressionOptions, RegressionReport,
    RegressionTolerance, compare_regression, format_regression_markdown, run_regression,
};
pub use replay_dataset::{
    ReplayComparisonSummary, ReplayDatasetManifest, ReplayDatasetProvenance, ReplayFrameEntry,
    compare_replay_logs, load_gray_png, run_replay_dataset, save_gray_png,
    write_synthetic_replay_dataset,
};
pub use runner::{
    InitialSceneState, RunnerKind, UPSTREAM_PINS, editable_preset, resolve_initial_scene,
    run_scenario, run_scenario_with_frame_sink, run_sweep, runner_kind,
};
pub use scenarios::{
    AcceptanceGate, ControllerMode, ExternalPriorMode, GuidanceLawInfo, LaserRunConfig,
    LaserSensorMode, OverrideError, PipelineStage, PipelineStageKind, SCENARIOS, ScenarioCategory,
    ScenarioConfig, ScenarioDescriptor, ScenarioEvent, ScenarioFamily, ScenarioId,
    ScenarioOverrides, ScenarioSpec, ShapePreset, guidance_law_catalog, list_scenarios,
};
pub use vg_control::GuidanceLawKind;
pub use vg_core::StereoRigMode;
pub use vg_perception::{PriorProposal, TaskPrompt};
pub use vg_sim::{Shading, StereoCalibrationMismatch};
