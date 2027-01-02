//! Deterministic headless experiment runner, independent ground-truth evaluator,
//! and parameter sweeps for `vision-guidance`.

mod calibration_fault;
mod contour_host;
mod contour_travel;
mod delivery;
pub mod frame_sink;
#[cfg(test)]
mod gate_tests;
pub mod golden;
pub mod hybrid_eval;
pub mod image_runner;
pub mod install;
mod joint_limits;
pub mod laser_runner;
mod memory;
pub mod metrics;
pub mod object_follow;
pub mod object_scene;
mod part_follow_host;
pub mod pose_reach;
mod pose_reach_host;
pub mod regression;
pub mod replay_dataset;
mod run_files;
pub mod runner;
pub mod scenarios;
mod seam_host;
mod seam_travel;
mod sim_loop;
pub mod static_camera;
mod task_change;
mod tip;
mod wall_clock;
mod workcell;

pub use frame_sink::{
    CancelFlag, CapturedEihFrame, EihFrameSink, RunCancelled, RunOptions, StepSink,
};
pub use hybrid_eval::{
    E2HybridAblationCase, E2HybridAblationReport, PerturbedMaskPriorProvider,
    TRUTH_PERTURBED_SIM_LICENSE, TRUTH_PERTURBED_SIM_PROVIDER, TRUTH_PERTURBED_SIM_VERSION,
    e2_cluttered_scene_and_render, extract_external_overlay_for_run, generate_frozen_prior_assets,
    run_e2_hybrid_ablation,
};
pub use image_runner::{
    E2ShapeResult, E2SuiteReport, external_render_config, run_e2_contour_suite,
    scene_shape_for_config,
};
pub use install::{InstallRoot, install_root, resolve_prior_path};
pub use joint_limits::joint_was_held;
pub use laser_runner::{
    E5RunDiagnostics, run_laser_scenario, run_laser_scenario_with, seam_surface,
    surface_for_scenario,
};
pub use memory::{RunMemory, run_memory};
pub use metrics::{
    ComparisonReport, SweepPoint, compare_logs, summarize_run, wilson_interval_95,
    wilson_lower_95_one_sided,
};
pub use object_follow::{
    ObjectFollowOutcome, ObjectFollowReport, ObjectFollowSpec, ScoredEstimate, object_follow_model,
    object_follow_true_pose, render_object_follow_view, render_object_follow_view_with_robot,
    render_object_follow_view_with_second_part, run_object_follow, run_object_follow_with,
};
pub use pose_reach::{
    DetectionStats, LawSummary, LawVariant, MonteCarloReport, PartDetection, PartPoseBox, PartSpec,
    PoseReachDraw, PoseReachMetrics, PoseReachOutcome, PoseReachReport, PoseReachSpec,
    PoseTolerance, Quantiles, StartPoseBox, TrialRecord, format_monte_carlo_markdown,
    run_pose_reach, run_pose_reach_analytical, run_pose_reach_monte_carlo,
    run_pose_reach_monte_carlo_with, run_pose_reach_with, sample_draw,
};
pub use regression::{
    REGRESSION_SCHEMA, RegressionCase, RegressionDiff, RegressionOptions, RegressionReport,
    RegressionRun, RegressionTolerance, compare_regression, format_regression_markdown,
    run_regression, shard_cases,
};
pub use replay_dataset::{
    MIN_REPLAY_COVERAGE_PCT, ReplayComparisonSummary, ReplayDatasetManifest,
    ReplayDatasetProvenance, ReplayFrameEntry, compare_replay_logs, load_gray_png,
    run_replay_dataset, save_gray_png, write_synthetic_replay_dataset,
};
pub use run_files::{
    FileDoubt, MAX_CONFIG_FILE_BYTES, RunFiles, content_hash_here, doubtful_files, file_note,
    program_note,
};
pub use runner::{
    InitialSceneState, RunnerKind, UPSTREAM_CRATE_PINS, UPSTREAM_GIT_PINS, UPSTREAM_PINS,
    editable_preset, resolve_initial_scene, run_scenario, run_scenario_with, run_sweep,
    run_sweep_with, runner_kind, with_editable_fields,
};
pub use scenarios::{
    AcceptanceGate, ConfigError, ContentRef, ControllerMode, ExternalPriorMode, GuidanceLawInfo,
    KnownFailure, LaserRunConfig, LaserSensorMode, LoggedConfig, MAX_RUN_STEPS, OverrideError,
    PipelineStage, PipelineStageKind, PlanarContourSpec, ReadConfig, RunDescription, SCENARIOS,
    ScenarioCategory, ScenarioConfig, ScenarioDescriptor, ScenarioEvent, ScenarioEventKind,
    ScenarioFamily, ScenarioId, ScenarioOverrides, ScenarioSpec, SeamKind, SeamSpec,
    SetPointController, SetPointSpec, ShapePreset, StatedCell, Task, TaskKind, UnknownField,
    UnknownFields, can_be_in_a_line, guidance_law_catalog, list_scenarios, title_in_one_line,
    unknown_fields,
};
#[cfg(feature = "schema")]
pub use scenarios::{refuse_unknown_fields, scenario_schema};
pub use static_camera::{
    HeldToolSpec, MaskAtEstimate, ObjectFrameError, OcclusionMaskSpec, OcclusionScore, PoseMmDeg,
    StaticCameraError, StaticCameraSpec, StaticColdStart, StaticGates, StaticGuideReport,
    StaticView, ToolWithoutJointError, object_frame_error, predicted_occluders, score_occlusion,
    true_occluders,
};
pub use task_change::{KeptSettings, TaskChange, change_task};
pub use tip::{PRESET_TOOL_GAP_MM, describe_tool, fit_to_tool, preset_in};
pub use workcell::{
    CellNotes, PanelPlace, camera_mount_notes, cell_notes, panel_place, scenario_workcell,
};
