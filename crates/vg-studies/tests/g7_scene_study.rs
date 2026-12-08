//! G7 scene-understanding study (ADR 0017): a small smoke run in the normal suite, the whole
//! pre-registered design behind `--ignored` (release).

use vg_core::WorkpieceLibrary;
use vg_eval::ScenarioId;
use vg_eval::object_scene::{ProposalSource, SimulatedProposals};
use vg_studies::{SceneStudyArm, SceneStudyConfig, format_scene_study_markdown, run_scene_study};

#[test]
fn scene_study_smoke_is_paired_and_deterministic() {
    let cfg = SceneStudyConfig {
        scenes: 2,
        arms: vec![
            SceneStudyArm {
                label: "classical".into(),
                source: ProposalSource::None,
            },
            SceneStudyArm {
                label: "sim".into(),
                source: ProposalSource::Simulated(SimulatedProposals::default()),
            },
        ],
        threads: 2,
        ..SceneStudyConfig::new(ScenarioId::G7ClutterClassical)
    };
    let lib = WorkpieceLibrary::builtin_only();
    let a = run_scene_study(&cfg, &lib).expect("study");
    assert_eq!(a.trials.len(), 4);
    assert_eq!(a.arms.len(), 2);
    // Each scene is scored once per arm, on the same frame.
    for k in 0..2 {
        let twins: Vec<bool> = a
            .trials
            .iter()
            .filter(|t| t.scene == k)
            .map(|t| t.twin_in_view)
            .collect();
        assert_eq!(twins.len(), 2);
        assert_eq!(twins[0], twins[1]);
    }
    // The simulated proposals cut the search by an order of magnitude.
    assert!(a.arms[1].hypotheses_mean * 5.0 < a.arms[0].hypotheses_mean);
    let b = run_scene_study(&cfg, &lib).expect("study");
    let strip = |r: &vg_studies::SceneStudyReport| {
        r.trials
            .iter()
            .map(|t| (t.score, t.error_mm_deg, t.hypotheses, t.refined))
            .collect::<Vec<_>>()
    };
    assert_eq!(strip(&a), strip(&b));
    assert!(format_scene_study_markdown(&a).contains("| sim |"));
}

#[test]
fn scene_study_rejects_scenarios_without_a_scene() {
    let cfg = SceneStudyConfig {
        scenes: 1,
        ..SceneStudyConfig::new(ScenarioId::G7DomeConveyorWobble)
    };
    assert!(run_scene_study(&cfg, &WorkpieceLibrary::builtin_only()).is_err());
}

/// The pre-registered study (ADR 0017): 200 scenes, every default arm. About 2 min on 8
/// threads in release. Prints the table recorded in `docs/dev/status.md`.
#[test]
#[ignore = "whole study; run with --release --ignored"]
fn scene_study_full() {
    let cfg = SceneStudyConfig {
        threads: std::thread::available_parallelism().map_or(1, usize::from),
        ..SceneStudyConfig::new(ScenarioId::G7ClutterClassical)
    };
    let r = run_scene_study(&cfg, &WorkpieceLibrary::builtin_only()).expect("study");
    eprintln!("{}", format_scene_study_markdown(&r));
    // Nominal simulated proposals beat the classical search on found-correct (paired).
    let (wins, losses, p) = r.arms[1].vs_first;
    assert!(wins > losses && p < 0.05, "{:?}", r.arms[1]);
}
