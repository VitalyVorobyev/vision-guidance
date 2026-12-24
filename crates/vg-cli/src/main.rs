//! Headless CLI for running, comparing, sweeping, and replaying `vision-guidance` experiments.
//!
//! | Module | Holds |
//! |---|---|
//! | `cmd::<name>` | one subcommand: its `clap` arguments and `run` |
//! | `args` | typed flag values shared by subcommands (`ValueEnum`s, value parsers) |
//! | `print` | run-summary printing |

mod args;
mod cmd;
mod print;

use std::process::ExitCode;

use anyhow::Result;
use clap::{Parser, Subcommand};

use cmd::{
    bench, cell, compare, diff_embedded, e2_hybrid, e2_suite, export_blender, export_config,
    g7_cold_start, g7_look_again, g7_scene, g8_study, l3_eval, l3_export_seq, l4_eval,
    l4_export_spec, learned_eval, learned_scenes, list, nees_gate, pose_reach_mc, real_eval,
    regress, replay, replay_dataset, run, study, sweep,
};

#[derive(Parser)]
#[command(
    name = "vg-cli",
    about = "Headless runner for vision-guidance experiments"
)]
struct Cli {
    #[command(subcommand)]
    cmd: Command,
}

#[derive(Subcommand)]
enum Command {
    /// List available built-in experiment scenarios.
    List,
    /// Run a scenario or custom JSON config deterministically and optionally save its ExperimentLog JSON.
    Run(run::RunArgs),
    /// Check a cell file: exit code 0 valid and the simulator can run it, 1 not valid, 2 valid
    /// but the simulator cannot run it yet.
    Cell(cell::CellArgs),
    /// Export an editable ScenarioConfig JSON template for any built-in scenario.
    ExportConfig(export_config::ExportConfigArgs),
    /// Tier R: the edge tracker, stereo and uncertainty on images from real robot arms (ADR 0019).
    RealEval(real_eval::RealEvalArgs),
    /// Performance-regression set: every preset gate (showcase and regression) plus fixed-seed
    /// pose-reach Monte Carlo summaries, optionally compared against the committed baseline.
    Regress(regress::RegressArgs),
    /// Seeded Monte Carlo comparison of guidance laws on a G1 pose-reach scenario:
    /// prints a Markdown table and optionally writes the full report as JSON.
    PoseReachMc(pose_reach_mc::PoseReachMcArgs),
    /// G7 cold-start detection Monte Carlo: seeded placements of the workpiece, one image
    /// each; counts right, ambiguous and confidently wrong detections with Wilson bounds.
    G7ColdStart(g7_cold_start::G7ColdStartArgs),
    /// Closed-loop starts on a part partly outside the image, with one look from another place
    G7LookAgain(g7_look_again::G7LookAgainArgs),
    /// G7 scene-understanding study: seeded cluttered scenes, one survey frame each; per
    /// proposal source, found-correct, wrong-object, ambiguous and not-found rates with Wilson
    /// intervals, pose error and cost.
    G7SceneStudy(g7_scene::G7SceneStudyArgs),
    /// G8 static-camera guidance study (ADR 0018): seeded placements and calibration errors,
    /// one closed-loop run each; the pre-registered gates with Wilson intervals.
    G8Study(g8_study::G8StudyArgs),
    /// Does the reported covariance of a part's pose match the error (ADR 0021)? Seeded runs
    /// with hidden calibration and robot errors, scored against fixed limits.
    NeesGate(nees_gate::NeesGateArgs),
    /// Paired comparison of two `g8-study --out` reports at the same seeds: per outcome the
    /// mean difference with its 95 % interval, worse / better counts and the exact sign test.
    G8Compare(g8_study::G8CompareArgs),
    /// Write the survey frames of a cluttered G7 scene set (PNG) and a truth-free
    /// `scenes.json` for the Python sidecar; optionally the simulated proposals as a frozen file.
    G7SceneExport(g7_scene::G7SceneExportArgs),
    /// Compare closed-loop vs open-loop (or two scenarios) side-by-side.
    Compare(compare::CompareArgs),
    /// Run a latency sweep on a scenario.
    Sweep(sweep::SweepArgs),
    /// Replay and summarize a saved ExperimentLog JSON file.
    Replay(replay::ReplayArgs),
    /// Run the E2 unknown-contour extraction benchmark suite across all shapes.
    E2Suite(e2_suite::E2SuiteArgs),
    /// Run the E2 simulated-coarse-prior vs subpixel-refined ablation benchmark (no learned model).
    E2Hybrid(e2_hybrid::E2HybridArgs),
    /// Write the L1 learned-prior study scenes (tier B PNG files, teach images and a
    /// truth-free `scenes.json`) for the Python sidecar to run real models on.
    LearnedScenes(learned_scenes::LearnedScenesArgs),
    /// Evaluate the L1 clutter/texture study: classical baselines, the simulated prior and,
    /// when `--priors` is given, frozen learned-model priors. No model runs here.
    LearnedEval(learned_eval::LearnedEvalArgs),
    /// Run a multi-seed Monte Carlo benchmark across perturbation tiers.
    Bench(bench::BenchArgs),
    /// Replay a PNG dataset manifest (ingestion format for tier B, C or R images).
    ReplayDataset(replay_dataset::ReplayDatasetArgs),
    /// Export exact workcell geometry, robot link poses, camera intrinsics/distortion, and
    /// matched Tier B reference datasets (`Lit` & `Photometric`) for offline Blender Cycles rendering (`R2` / `T6`).
    ExportBlender(export_blender::ExportBlenderArgs),
    /// Export L4 Tier C variant-transfer specification (`scenes.json`, `blender_spec.json`, `ground_truth.json`).
    L4ExportSpec(l4_export_spec::L4ExportSpecArgs),
    /// Evaluate L4 part-variant correspondence (`PE-Core`, `DINOv3`, `classical_similarity`) on a dataset split.
    L4Eval(l4_eval::L4EvalArgs),
    /// Export L3/Q3a sequence tracking dataset (`sequence.json`, `ground_truth.json`, PNG frames).
    L3ExportSeq(l3_export_seq::L3ExportSeqArgs),
    /// Evaluate classical & frozen sequence proposals on an L3/Q3a sequence.
    L3Eval(l3_eval::L3EvalArgs),
    /// Run a reproducible multi-seed statistical study (T9 / C9).
    Study(study::StudyArgs),
    /// Compare two ExperimentLog files against the desktop-vs-embedded parity tolerances
    /// (linear twist, lateral observation, sigma, statuses). No device log exists yet.
    DiffEmbedded(diff_embedded::DiffEmbeddedArgs),
}

fn main() -> Result<ExitCode> {
    match Cli::parse().cmd {
        Command::Cell(a) => return Ok(cell::run(&a)),
        Command::List => {
            list::run();
            Ok(())
        }
        Command::Run(a) => run::run(a),
        Command::ExportConfig(a) => export_config::run(a),
        Command::RealEval(a) => real_eval::run(a),
        Command::Regress(a) => regress::run(a),
        Command::PoseReachMc(a) => pose_reach_mc::run(a),
        Command::G7ColdStart(a) => g7_cold_start::run(a),
        Command::G7LookAgain(a) => g7_look_again::run(a),
        Command::G7SceneStudy(a) => g7_scene::run_study(a),
        Command::G7SceneExport(a) => g7_scene::run_export(a),
        Command::G8Study(a) => g8_study::run(a),
        Command::NeesGate(a) => nees_gate::run(a),
        Command::G8Compare(a) => g8_study::compare(a),
        Command::Compare(a) => compare::run(a),
        Command::Sweep(a) => sweep::run(a),
        Command::Replay(a) => replay::run(a),
        Command::E2Suite(a) => e2_suite::run(a),
        Command::E2Hybrid(a) => e2_hybrid::run(a),
        Command::LearnedScenes(a) => learned_scenes::run(a),
        Command::LearnedEval(a) => learned_eval::run(a),
        Command::Bench(a) => bench::run(a),
        Command::ReplayDataset(a) => replay_dataset::run(a),
        Command::ExportBlender(a) => export_blender::run(a),
        Command::L4ExportSpec(a) => l4_export_spec::run(a),
        Command::L4Eval(a) => l4_eval::run(a),
        Command::L3ExportSeq(a) => l3_export_seq::run(a),
        Command::L3Eval(a) => l3_eval::run(a),
        Command::Study(a) => study::run(a),
        Command::DiffEmbedded(a) => diff_embedded::run(a),
    }?;
    Ok(ExitCode::SUCCESS)
}

#[cfg(test)]
mod tests {
    use clap::ValueEnum;
    use vg_control::GuidanceLawKind;
    use vg_core::StereoRigMode;
    use vg_eval::{ControllerMode, ScenarioId};
    use vg_sim::Shading;
    use vg_studies::StudyKind;

    use super::*;
    use crate::args::{
        ControllerArg, EstimatorVariants, ShadingArg, StereoArg, Switch, parse_tilt_deg,
    };

    fn parse(argv: &[&str]) -> Command {
        Cli::try_parse_from(argv).expect("parses").cmd
    }

    #[test]
    fn cli_parses_estimator_switch_and_study_command() {
        let Command::Run(bare) = parse(&["vg-cli", "run", "e3_dynamic_sinusoidal", "--estimator"])
        else {
            panic!("expected Run")
        };
        assert_eq!(bare.estimator, Some(Switch::On));

        for (spelling, expected) in [
            ("off", Switch::Off),
            ("false", Switch::Off),
            ("on", Switch::On),
            ("true", Switch::On),
        ] {
            let Command::Run(run) = parse(&[
                "vg-cli",
                "run",
                "e3_dynamic_sinusoidal",
                "--estimator",
                spelling,
            ]) else {
                panic!("expected Run")
            };
            assert_eq!(run.estimator, Some(expected), "{spelling}");
        }
        assert!(
            Cli::try_parse_from([
                "vg-cli",
                "run",
                "e3_dynamic_sinusoidal",
                "--estimator",
                "maybe"
            ])
            .is_err()
        );

        let Command::Study(st) = parse(&[
            "vg-cli",
            "study",
            "bound-mpc",
            "--seeds",
            "10",
            "--shading",
            "lit",
        ]) else {
            panic!("expected Study")
        };
        assert_eq!(st.kind, StudyKind::BoundMpc);
        assert_eq!(st.seeds, 10);
        assert_eq!(st.shading, ShadingArg::Lit);
    }

    #[test]
    fn cli_parses_stereo_flags_and_study_kinds() {
        let Command::Run(run) = parse(&[
            "vg-cli",
            "run",
            "g1_pose_reach_nominal",
            "--stereo",
            "wrist",
            "--elevation-mm",
            "60.0",
            "--tilt-deg",
            "6,-4",
        ]) else {
            panic!("expected Run")
        };
        assert_eq!(run.scenario, Some(ScenarioId::G1PoseReachNominal));
        assert_eq!(run.stereo, Some(StereoArg::Wrist));
        assert_eq!(run.elevation_mm, Some(60.0));
        assert_eq!(run.tilt_deg, Some([6.0, -4.0]));
        for (spelling, mode) in [
            ("mono", StereoRigMode::Mono),
            ("wrist_stereo", StereoRigMode::WristStereo),
            ("ceiling", StereoRigMode::CeilingStereo),
            ("ceiling_stereo", StereoRigMode::CeilingStereo),
            ("dual", StereoRigMode::DualStereo),
            ("dual_stereo", StereoRigMode::DualStereo),
        ] {
            let arg = StereoArg::from_str(spelling, false).expect(spelling);
            assert_eq!(StereoRigMode::from(arg), mode, "{spelling}");
        }
        assert_eq!(parse_tilt_deg("6,-4").unwrap(), [6.0, -4.0]);
        assert!(parse_tilt_deg("6").is_err());
        assert_eq!(
            StudyKind::parse("stereo-pose-reach"),
            Some(StudyKind::StereoPoseReach)
        );
        assert_eq!(
            StudyKind::parse("stereo-glare"),
            Some(StudyKind::StereoGlare)
        );
        assert_eq!(StudyKind::parse("adaptive-ibvs"), None);
        assert_eq!(StudyKind::parse("bound-mpc"), Some(StudyKind::BoundMpc));
        assert_eq!(
            StudyKind::parse("fov-governor"),
            Some(StudyKind::FovGovernor)
        );
    }

    #[test]
    fn cli_value_enums_keep_the_documented_spellings() {
        for (spelling, mode) in [
            ("pbvs", ControllerMode::Pbvs),
            ("ibvs", ControllerMode::Ibvs),
            ("contour_closed_loop", ControllerMode::ContourClosedLoop),
            ("open_loop_baseline", ControllerMode::OpenLoopBaseline),
        ] {
            let arg = ControllerArg::from_str(spelling, false).expect(spelling);
            assert_eq!(ControllerMode::from(arg), mode);
        }
        for (spelling, shading) in [
            ("lit", Shading::Lit),
            ("flat", Shading::Flat),
            ("photometric", Shading::Photometric),
        ] {
            let arg = ShadingArg::from_str(spelling, false).expect(spelling);
            assert_eq!(arg.as_str(), spelling);
            assert_eq!(Shading::from(arg), shading);
        }
        let Command::PoseReachMc(mc) = parse(&[
            "vg-cli",
            "pose-reach-mc",
            "g1_pose_reach_nominal",
            "--laws",
            "pbvs,ibvs",
            "--estimator",
            "off",
        ]) else {
            panic!("expected PoseReachMc")
        };
        assert_eq!(mc.laws, [GuidanceLawKind::Pbvs, GuidanceLawKind::Ibvs]);
        assert_eq!(mc.estimator, EstimatorVariants::Off);
        let Command::PoseReachMc(mc) = parse(&["vg-cli", "pose-reach-mc", "g1_pose_reach_nominal"])
        else {
            panic!("expected PoseReachMc")
        };
        assert!(mc.laws.is_empty());
        assert_eq!(mc.estimator, EstimatorVariants::Both);
        assert!(Cli::try_parse_from(["vg-cli", "run", "no_such_scenario"]).is_err());
        assert!(
            Cli::try_parse_from(["vg-cli", "run", "e0_pbvs_converge", "--controller", "x"])
                .is_err()
        );
    }
}
