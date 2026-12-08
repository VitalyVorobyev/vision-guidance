//! Deterministic headless experiment runner, independent ground-truth evaluator,
//! and parameter sweeps for `vision-guidance`.

pub mod benchmark;
pub mod blender_export;
pub mod embedded_contract;
pub mod frame_sink;
pub mod hybrid_eval;
pub mod image_runner;
pub mod laser_runner;
pub mod learned_study;
pub mod mapmaker;
pub mod metrics;
pub mod pose_reach;
pub mod regression;
pub mod replay_dataset;
pub mod runner;
pub mod scenarios;
pub mod sequence_tracking;
mod sim_loop;
pub mod studies;
pub mod variant_transfer;
mod wall_clock;

pub use benchmark::{
    BenchmarkEntry, BenchmarkReport, BenchmarkTier, format_benchmark_markdown, run_benchmark_suite,
};
pub use blender_export::{
    BlenderCameraSpec, BlenderCellSpec, BlenderDistortionSpec, BlenderExportPaths,
    BlenderFrameSpec, BlenderSceneExport, export_blender_trajectory,
};
pub use embedded_contract::{EmbeddedParityReport, ParityTolerance, compare_desktop_vs_device};
pub use frame_sink::{CapturedEihFrame, EihFrameSink};
pub use hybrid_eval::{
    E2HybridAblationCase, E2HybridAblationReport, PerturbedMaskPriorProvider,
    TRUTH_PERTURBED_SIM_LICENSE, TRUTH_PERTURBED_SIM_PROVIDER, TRUTH_PERTURBED_SIM_VERSION,
    extract_external_overlay_for_run, generate_frozen_prior_assets, resolve_prior_path,
    run_e2_hybrid_ablation,
};
pub use image_runner::{
    E2ShapeResult, E2SuiteReport, external_render_config, run_e2_contour_suite, run_image_scenario,
    run_image_scenario_with_sink, scene_shape_for_config, scene_shape_for_preset,
};
pub use laser_runner::{
    E5RunDiagnostics, initial_wrist_camera_pose, panel_base_delta_iso, run_laser_scenario,
    run_laser_scenario_with_diagnostics, run_laser_scenario_with_sink, surface_for_scenario,
};
pub use learned_study::{
    AcquisitionStatus, L1GateOutcome, L1MethodInspection, L1MethodSummary, L1Scene,
    L1SceneCatalogEntry, L1SceneInspection, L1ScenesIndex, L1StudyCatalog, L1StudyOptions,
    L1StudyReport, L1StudySummaryRow, LearnedPriorManifest, StudySplit, TargetKind,
    build_closed_loop_config_for_l1_scene, evaluate_live_prior_on_l1_scene,
    format_l1_gate_markdown, format_l1_markdown, inspect_l1_scene, l1_gate, l1_gate_best_classical,
    l1_scenes_with_options, l1_study_catalog, load_frozen_l1_proposal, render_l1_scene_gray,
    run_l1_study, run_l1_study_with_options, write_l1_scenes, write_l1_scenes_with_options,
};
pub use mapmaker::{
    MAPMAKER_SCHEMA, MapMakerFinding, MapMakerReport, MapMakerSeverity, MapMakerTelemetryDigest,
    SupervisorAction, build_mapmaker_report,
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
    compare_replay_logs, run_replay_dataset, write_synthetic_replay_dataset,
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
pub use sequence_tracking::{
    L3_PROPOSAL_SCHEMA, L3_SEQUENCE_SCHEMA, L3FrameProposal, L3FrameSpec, L3MethodSummary,
    L3ProposalManifest, L3SequenceManifest, L3SequenceReport, evaluate_l3_sequence,
    export_l3_occlusion_sequence, format_l3_markdown,
};
pub use studies::{
    PairedStudyComparison, StudyArmSummary, StudyConfig, StudyKind, StudyReport,
    exact_sign_test_p_value, format_study_markdown, mean_ci_95, run_study,
};
pub use variant_transfer::{
    CanonicalKeypointParam, L4BlenderItemSpec, L4BlenderSpec, L4CameraSpec, L4CatalogScene,
    L4CorrespondenceManifest, L4DistractorSpec, L4GroundTruthFile, L4LayerSweepPoint,
    L4MaterialPreset, L4MethodInspection, L4MethodSummary, L4ReferencePrompt, L4SceneInspection,
    L4SceneMeta, L4SceneProposal, L4SceneTruth, L4ScenesIndex, L4StudyCatalog, L4StudyReport,
    L4VariantFamily, LBracketSpec, build_g6_run_config_for_l4_scene, canonical_l_bracket_params,
    evaluate_l4_study, format_l4_markdown, inspect_l4_scene, l4_catalog, l4_reference_and_variants,
    write_l4_variant_spec,
};
pub use vg_control::GuidanceLawKind;
pub use vg_core::StereoRigMode;
pub use vg_perception::{PriorProposal, TaskPrompt};
pub use vg_sim::{Shading, StereoCalibrationMismatch};
