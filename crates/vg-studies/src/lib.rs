//! Research studies over the `vg-eval` scenario runners.
//!
//! The scenario catalogue, the closed-loop runners, metrics, the regression set and replay
//! live in `vg-eval`; this crate holds the offline studies built on top of them:
//!
//! | Module | Study |
//! |---|---|
//! | `learned_study` | L1 learned-prior study: scene family, frozen-prior replay, gate. |
//! | `sequence_tracking` | L3 occlusion-sequence tracking benchmark (`vg-l3-sequence/1`). |
//! | `variant_transfer` | L4 / G6 part-variant correspondence and teach-and-repeat. |
//! | `blender_export` | Tier C Blender scene export with matched tier B datasets. |
//! | `embedded_contract` | Desktop-vs-device log comparison contract (ADR 0007). |
//! | `benchmark` | Multi-seed benchmark suite across tiers. |
//! | `studies` | Paired multi-seed statistical studies (`vg-cli study`). |
//! | `mapmaker` | MEANDER MapMaker truth-free supervisory digest. |
//! | `nees_gate` | Does the reported pose covariance match the error (ADR 0021)? |
//! | `look_again_study` | G7 starts of the closed loop at the image edge, with one look from another place. |
//! | `object_follow_study` | G7 cold-start detection study. |
//! | `real_robot` | Tier R: tracker, stereo and uncertainty on real robot images (ADR 0019). |
//! | `scene_study` | G7 scene-understanding study (ADR 0017). |
//! | `static_camera_study` | G8 static-camera guidance study (ADR 0018). |

pub mod benchmark;
pub mod blender_export;
pub mod embedded_contract;
mod g7_realistic;
pub mod learned_study;
pub mod look_again_study;
pub mod mapmaker;
pub mod nees_gate;
pub mod object_follow_study;
pub mod real_robot;
pub mod scene_draw;
pub mod scene_study;
pub mod sequence_tracking;
pub mod static_camera_study;
pub mod studies;
pub mod variant_transfer;

pub use benchmark::{
    BenchmarkEntry, BenchmarkReport, BenchmarkTier, format_benchmark_markdown, run_benchmark_suite,
};
pub use blender_export::{
    BlenderCameraSpec, BlenderCellSpec, BlenderDistortionSpec, BlenderExportPaths,
    BlenderFrameSpec, BlenderSceneExport, export_blender_trajectory,
};
pub use embedded_contract::{EmbeddedParityReport, ParityTolerance, compare_desktop_vs_device};
pub use learned_study::{
    AcquisitionStatus, L1GateOutcome, L1MethodInspection, L1MethodSummary, L1Scene,
    L1SceneCatalogEntry, L1SceneInspection, L1ScenesIndex, L1StudyCatalog, L1StudyOptions,
    L1StudyReport, L1StudySummaryRow, LearnedPriorManifest, StudySplit, TargetKind,
    build_closed_loop_config_for_l1_scene, evaluate_live_prior_on_l1_scene,
    format_l1_gate_markdown, format_l1_markdown, inspect_l1_scene, l1_gate, l1_gate_best_classical,
    l1_study_catalog, load_frozen_l1_proposal, render_l1_scene_gray, run_l1_study, write_l1_scenes,
};
pub use look_again_study::{
    LookAgainConfig, LookAgainReport, LookAgainTrial, MoveRecord, StartOutcome,
    format_look_again_markdown, run_look_again_study,
};
pub use mapmaker::{
    MAPMAKER_SCHEMA, MapMakerFinding, MapMakerReport, MapMakerSeverity, MapMakerTelemetryDigest,
    SupervisorAction, build_mapmaker_report,
};
pub use nees_gate::{
    MeanNees, NeesCell, NeesCheck, NeesGateReport, NeesRun, NeesVerdict, SeedSet,
    format_nees_gate_markdown, run_nees_gate,
};
pub use object_follow_study::{
    COLD_START_RIGHT_DEG, COLD_START_RIGHT_MM, ColdStartConfig, ColdStartOutcome, ColdStartReport,
    ColdStartTrial, format_cold_start_markdown, run_cold_start_study,
};
pub use real_robot::{RealRobotReport, format_real_robot_markdown, run_real_robot_eval};
pub use scene_draw::{RobotErrorLevel, SceneSampling, draw_planar_scene};
pub use scene_study::{
    MARKED_TWIN_STRIPES, Rate, SceneGateResult, SceneGateSpec, SceneStudyArm, SceneStudyArmSummary,
    SceneStudyConfig, SceneStudyReport, SceneStudyTrial, apply_twin_condition, default_arms,
    format_scene_study_markdown, identity_design, run_scene_study, sign_test_one_sided,
};
pub use sequence_tracking::{
    L3_PROPOSAL_SCHEMA, L3_SEQUENCE_SCHEMA, L3FrameProposal, L3FrameSpec, L3MethodSummary,
    L3ProposalManifest, L3SequenceManifest, L3SequenceReport, evaluate_l3_sequence,
    export_l3_occlusion_sequence, format_l3_markdown,
};
pub use static_camera_study::{
    G8_WRONG_DEG, G8_WRONG_MM, PairedOutcome, StaticStudyComparison, StaticStudyConfig,
    StaticStudyGate, StaticStudyReport, StaticStudyTrial, compare_static_studies,
    format_static_comparison_markdown, format_static_study_markdown, run_static_camera_study,
};
pub use studies::{
    PairedStudyComparison, StudyArmSummary, StudyConfig, StudyKind, StudyReport, StudyTrialRow,
    exact_sign_test_p_value, format_study_markdown, run_study,
};
pub use variant_transfer::{
    CanonicalKeypointParam, L4BlenderItemSpec, L4BlenderSpec, L4CameraSpec, L4CatalogScene,
    L4CorrespondenceManifest, L4DistractorSpec, L4GroundTruthFile, L4LayerSweepPoint,
    L4MaterialPreset, L4MethodInspection, L4MethodSummary, L4ReferencePrompt, L4SceneInspection,
    L4SceneMeta, L4SceneProposal, L4SceneTruth, L4ScenesIndex, L4StudyCatalog, L4StudyReport,
    L4VariantFamily, LBracketSpec, build_g6_run_config_for_l4_scene, evaluate_l4_study,
    format_l4_markdown, inspect_l4_scene, l4_catalog, write_l4_variant_spec,
};
